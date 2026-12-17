use std::collections::HashMap;

use glam::{Affine3A, Quat, Vec2, Vec3};
use rrender_model::Rng;

use super::{BUDGET, FASTENERS, pick, scatter};
use crate::assembly::Assembly;
use crate::families::packaging::{AssortmentBox, AssortmentInsert, BlisterTray, FoamInsert, Footprint, KittingTray, Layout, Outline};
use crate::mesh::{convex_hull, offset};
use crate::metric::MM;
use crate::{Part, hull};

const KIT_FAMILIES: &[&str] = &["transmission", "bearings", "motion", "handling", "pneumatics", "fluid", "printing", "springs"];

const KIT_TRAYS: &[((f32, f32), &[f32])] =
    &[((300.0, 200.0), &[50.0, 75.0, 120.0]), ((400.0, 300.0), &[75.0, 120.0]), ((600.0, 400.0), &[75.0, 120.0])];

struct Item {
    part: Part,
    turn: Quat,
    size: Vec3,
    count: u32,
}

pub fn kit_tray(rng: &mut Rng) -> Assembly {
    let mut items = Vec::new();
    for _ in 0..rng.count(&(2..5)) {
        let (part, turn, size) = pick(rng, KIT_FAMILIES, 25.0 * MM..150.0 * MM, 60.0 * MM, 150_000);
        items.push(Item { part, turn, size, count: if rng.chance(0.2) { 2 } else { 1 } });
    }
    for _ in 0..rng.count(&(1..4)) {
        let (part, turn, size) = pick(rng, FASTENERS, 6.0 * MM..45.0 * MM, 20.0 * MM, 60_000);
        items.push(Item { part, turn, size, count: rng.count(&(2..7)) });
    }
    let mut left = BUDGET;
    for item in &mut items {
        let tris = item.part.triangle_count().max(1);
        item.count = item.count.min((left / tris).max(1) as u32);
        left = left.saturating_sub(item.count as usize * tris);
    }
    if rng.chance(0.55) { foam_kit(items, rng) } else { blister_kit(items, rng) }
}

fn foam_kit(items: Vec<Item>, rng: &mut Rng) -> Assembly {
    let clearance = rng.range(&(1.0..2.0)) * MM;
    let mut outlines = Vec::new();
    let mut owner = Vec::new();
    for (i, item) in items.iter().enumerate() {
        let points: Vec<Vec2> = item
            .part
            .pieces
            .iter()
            .flat_map(|p| p.positions())
            .map(|v| {
                let w = item.turn * v;
                Vec2::new(w.x, w.z)
            })
            .collect();
        let shadow = offset(&convex_hull(&points), clearance);
        let depth = (item.size.y * rng.range(&(0.6..0.95))).max(4.0 * MM);
        for _ in 0..item.count {
            outlines.push((Outline::Polygon(shadow.clone()), depth));
            owner.push(i);
        }
    }
    let deepest = outlines.iter().map(|(_, d)| *d).fold(0.0, f32::max);
    let thick = ((deepest + rng.range(&(6.0..15.0)) * MM) / (5.0 * MM)).ceil() * 5.0 * MM;
    let proud = items.iter().map(|i| i.size.y).fold(0.0, f32::max) - deepest;
    let mut chosen = None;
    'search: for &((x, z), heights) in KIT_TRAYS {
        for &h in heights {
            let tray = KittingTray::new(Vec2::new(x, z) * MM, h * MM, rng);
            if tray.floor() + thick + proud.max(0.0) > h * MM {
                continue;
            }
            let (insert, placed) = FoamInsert::kit(tray.inner() - Vec2::splat(2.0 * MM), thick, &outlines, rng);
            let all = placed.iter().all(Option::is_some);
            chosen = Some((tray, insert, placed));
            if all {
                break 'search;
            }
            break;
        }
    }
    let (tray, insert, placed) = chosen.expect("a kitting tray");
    let name = format!(
        "Kit of {} parts in a {} foam insert, kitting tray {:.0}×{:.0}",
        placed.iter().filter(|p| p.is_some()).count(),
        insert.top.name,
        tray.size.x / MM,
        tray.size.y / MM
    );
    let mut a = Assembly::new("kit_tray", name);
    let floor = tray.floor();
    let t = a.part(tray.build(rng));
    let tray_m = a.place(t, Affine3A::IDENTITY, &[]);
    let f = a.part(insert.build(rng));
    let insert_m = a.place(f, Affine3A::from_translation(Vec3::Y * floor), &[tray_m]);
    let held: Vec<(usize, Quat, Vec3)> = items.into_iter().map(|i| (a.part(i.part), i.turn, i.size)).collect();
    for (j, slot) in placed.iter().enumerate() {
        let Some(c) = *slot else { continue };
        let (p, turn, size) = held[owner[j]];
        let center = insert.cutouts[c].center;
        let at = Vec3::new(center.x, floor + insert.floor(c) + 0.5 * size.y, center.y);
        let m = a.place(p, Affine3A::from_rotation_translation(turn, at), &[insert_m]);
        if at.y + 0.5 * size.y > floor + insert.height + 3.0 * MM {
            a.collide(m, vec![hull::cuboid(at - 0.5 * size, at + 0.5 * size)]);
        } else {
            a.uncollided(m);
        }
    }
    a
}

fn blister_kit(items: Vec<Item>, rng: &mut Rng) -> Assembly {
    let gap = 2.0 * MM;
    let footprints: Vec<Footprint> = items
        .iter()
        .map(|i| Footprint {
            size: Vec2::new(i.size.x, i.count as f32 * i.size.z + (i.count - 1) as f32 * gap),
            depth: i.size.y + 1.0 * MM,
            round: false,
        })
        .collect();
    let tray = BlisterTray::kit(&footprints, rng);
    let count: u32 = items.iter().map(|i| i.count).sum();
    let mut a = Assembly::new(
        "kit_tray",
        format!("Kit of {count} parts in a blister tray {:.0}×{:.0}, {}", tray.size.x / MM, tray.size.y / MM, tray.sheet.name),
    );
    let t = a.part(tray.build(rng));
    let base = a.place(t, Affine3A::IDENTITY, &[]);
    for (i, item) in items.into_iter().enumerate() {
        let floor = tray.floor(i);
        let row = footprints[i].size.y;
        let p = a.part(item.part);
        let frames: Vec<Affine3A> = (0..item.count)
            .map(|k| {
                let z = floor.z - 0.5 * row + 0.5 * item.size.z + k as f32 * (item.size.z + gap);
                Affine3A::from_rotation_translation(item.turn, Vec3::new(floor.x, floor.y + 0.5 * item.size.y, z))
            })
            .collect();
        for m in a.place_all(p, &frames, &[base]) {
            a.uncollided(m);
        }
    }
    a
}

struct Spot {
    center: Vec2,
    room: Vec2,
    floor: f32,
    tall: f32,
    after: usize,
}

pub fn assortment_case(rng: &mut Rng) -> Assembly {
    let spec = AssortmentBox::sample(rng);
    let mut a = Assembly::new("assortment_case", String::new());
    let box_part = a.part(spec.build(rng));
    let case = a.place(box_part, Affine3A::IDENTITY, &[]);
    let tall = spec.base_height - spec.floor() - 2.0 * MM;
    let mut spots = Vec::new();
    match spec.layout.clone() {
        Layout::Fixed(_) => {
            for (center, size) in spec.compartments() {
                spots.push(Spot { center, room: size - Vec2::splat(2.0 * MM), floor: spec.floor(), tall, after: case });
            }
        }
        Layout::Inserts(nx, nz) => {
            let cells = spec.compartments();
            let unit = cells[0].1;
            let height = tall + 0.5 * MM;
            let resin = AssortmentInsert::for_cells(unit, (1, 1), height, rng).resin;
            let scoop = rng.chance(0.7);
            let mut built: HashMap<(u32, u32), (AssortmentInsert, usize)> = HashMap::new();
            let mut used = vec![false; (nx * nz) as usize];
            for r in 0..nz {
                for c in 0..nx {
                    if used[(r * nx + c) as usize] {
                        continue;
                    }
                    let free = |w: u32, d: u32| {
                        c + w <= nx && r + d <= nz && (r..r + d).all(|rr| (c..c + w).all(|cc| !used[(rr * nx + cc) as usize]))
                    };
                    let options: Vec<(u32, u32)> =
                        [(1, 1), (1, 1), (2, 1), (2, 1), (1, 2), (2, 2), (3, 1)].into_iter().filter(|&(w, d)| free(w, d)).collect();
                    let (w, d) = *rng.choose(&options);
                    let mut center = Vec2::ZERO;
                    for rr in r..r + d {
                        for cc in c..c + w {
                            used[(rr * nx + cc) as usize] = true;
                            center += cells[(rr * nx + cc) as usize].0;
                        }
                    }
                    center /= (w * d) as f32;
                    let (insert, part) = match built.get(&(w, d)) {
                        Some(&(s, p)) => (s, p),
                        None => {
                            let s = AssortmentInsert { resin, scoop, ..AssortmentInsert::for_cells(unit, (w, d), height, rng) };
                            let p = a.part(s.build(rng));
                            built.insert((w, d), (s, p));
                            (s, p)
                        }
                    };
                    let at = Vec3::new(center.x, spec.floor(), center.y);
                    let m = a.place(part, Affine3A::from_translation(at), &[case]);
                    let h = 0.5 * insert.size;
                    a.collide(m, vec![hull::cuboid(at - Vec3::new(h.x, 0.0, h.y), at + Vec3::new(h.x, insert.height, h.y))]);
                    let back = if scoop { 0.25 * insert.size.y } else { 0.0 };
                    spots.push(Spot {
                        center: center - Vec2::new(0.0, 0.5 * back),
                        room: insert.size - Vec2::splat(2.0 * (insert.wall + 2.0 * MM)) - Vec2::new(0.0, back),
                        floor: spec.floor() + insert.floor(),
                        tall: insert.height - insert.floor() - 1.0 * MM,
                        after: m,
                    });
                }
            }
        }
    }
    let mut plans = Vec::new();
    for spot in &spots {
        let longest = (0.85 * spot.room.min_element()).min(70.0 * MM);
        if longest < 6.0 * MM {
            continue;
        }
        let (part, turn, size) = pick(rng, FASTENERS, 4.0 * MM..longest, spot.tall, 30_000);
        let cover = rng.range(&(0.35..0.6));
        let wanted = ((spot.room.x * spot.room.y * cover / (size.x * size.z)) as usize).clamp(1, 60);
        plans.push((spot, part, turn, size, wanted));
    }
    let total: usize = plans.iter().map(|(_, p, _, _, n)| n * p.triangle_count()).sum();
    let scale = (CASE_BUDGET as f32 / total.max(1) as f32).min(1.0);
    let mut kinds = Vec::new();
    for (spot, part, turn, size, wanted) in plans {
        let count = ((wanted as f32 * scale) as usize).max(1);
        let frames = scatter(rng, turn, size, count, spot.center, spot.room, spot.floor);
        if frames.is_empty() {
            continue;
        }
        kinds.push(part.kind);
        let p = a.part(part);
        for m in a.place_all(p, &frames, &[spot.after]) {
            a.uncollided(m);
        }
    }
    kinds.sort();
    kinds.dedup();
    a.name = format!(
        "Assortment case {:.0}×{:.0}, {} kinds of fasteners{}",
        spec.size.x / MM,
        spec.size.y / MM,
        kinds.len(),
        if matches!(spec.layout, Layout::Inserts(..)) { " in insert boxes" } else { "" }
    );
    a
}

const CASE_BUDGET: usize = 1_250_000;
