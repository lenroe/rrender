use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;

use super::clamping::{Grid, Work, strap, toggle};
use super::custom::stock_block;
use crate::Part;
use crate::assemblies::fasteners;
use crate::assemblies::lying;
use crate::assembly::Assembly;
use crate::families::handling::LocatingPin;
use crate::families::workholding::{FixturePlate, GridHole, RestButton, RestHead};
use crate::metric::MM;

const FLAT_WORK: &[&str] = &["hydraulic_manifold", "base_plate", "laser_plate"];

pub fn modular_fixture(rng: &mut Rng) -> Assembly {
    let (pitch, thread, dowel) = *rng.choose(&[(25.0f32, 8.0f32, 8.0f32), (40.0, 10.0, 10.0), (50.0, 12.0, 12.0), (50.0, 10.0, 10.0)]);
    let scale = (pitch / 50.0).sqrt();
    let plate = FixturePlate::modular(pitch, thread, dowel, rng.range(&(350.0..620.0)) * scale, rng.range(&(280.0..450.0)) * scale, rng);
    let mut a = Assembly::new("modular_fixture", String::new());
    let p = a.part(plate.build(rng));
    let base = a.place(p, Affine3A::IDENTITY, &[]);
    let ready = rng.chance(0.85) && set_up(&mut a, &plate, base, rng);
    let size = plate.size();
    a.name = format!(
        "Modular fixture plate {:.0}×{:.0}, M{} on {}{}",
        size.x / MM,
        size.y / MM,
        thread,
        pitch,
        if ready { ", set up with a workpiece" } else { "" }
    );
    a
}

fn set_up(a: &mut Assembly, plate: &FixturePlate, base: usize, rng: &mut Rng) -> bool {
    let holes = plate.holes();
    let tapped: Vec<Vec2> = holes.iter().filter(|(_, h)| matches!(h, GridHole::Tapped(_))).map(|(c, _)| *c).collect();
    let dowels: Vec<(Vec2, f32)> = holes
        .iter()
        .filter_map(|(c, h)| match h {
            GridHole::Dowel(d) | GridHole::Bushed(d, _) => Some((*c, *d)),
            _ => None,
        })
        .collect();
    let (thread, dowel) = match holes.iter().find(|(_, h)| matches!(h, GridHole::Tapped(_))).map(|(_, h)| *h) {
        Some(GridHole::Tapped(d)) => (d, dowels.first().map_or(10.0, |d| d.1)),
        _ => return false,
    };
    let top = plate.top();
    let half = 0.5 * plate.size();
    let pin_d = match thread as u32 {
        0..=8 => 16.0,
        9..=10 => 18.0,
        _ => 20.0,
    };
    let mut pin = LocatingPin::sample(rng);
    (pin.diameter, pin.threaded, pin.diamond) = (pin_d, true, false);
    let pin_r = 0.5 * pin_d * MM;
    let (_, collar_h) = pin.collar();
    let mut xs: Vec<f32> = tapped.iter().map(|p| p.x).collect();
    let mut zs: Vec<f32> = tapped.iter().map(|p| p.y).collect();
    for v in [&mut xs, &mut zs] {
        v.sort_by(f32::total_cmp);
        v.dedup_by(|a, b| (*a - *b).abs() < 1e-4);
    }
    if xs.len() < 4 || zs.len() < 3 {
        return false;
    }
    let corner = Vec2::new(xs[0] + pin_r, zs[0] + pin_r);
    let margin = (8.0 * thread + 25.0) * MM;
    let room = Vec2::new(half.x - margin - corner.x, half.y - margin - corner.y);
    let rest_h = (collar_h / MM + rng.range(&(3.0..8.0))).round() * MM;
    let reach = |lo: f32, lines: &[f32], room: f32, out: f32| lines.iter().rev().map(|&c| c - out - lo).find(|&e| e <= room);
    let room =
        match (reach(corner.x, &xs, room.x, rng.range(&(25.0..40.0)) * MM), reach(corner.y, &zs, room.y, rng.range(&(25.0..40.0)) * MM)) {
            (Some(x), Some(z)) => Vec2::new(x, z),
            _ => return false,
        };
    let (work_part, local, foot, height) = workpiece(room, rng);
    if foot.x < 2.0 * (xs[1] - xs[0]) || foot.y < (zs[1] - zs[0]) + 2.0 * pin_r + 5.0 * MM {
        return false;
    }
    let min = corner;
    let max = corner + foot;
    let bottom = top + rest_h;
    let head = 2.0 * dowel;
    let button = RestButton {
        head: if rng.chance(0.7) { RestHead::Flat } else { RestHead::Serrated },
        diameter: head,
        height: rest_h / MM,
        thread: None,
    };
    let inset = 0.5 * head * MM + 2.0 * MM;
    let under: Vec<Vec2> = dowels
        .iter()
        .map(|d| d.0)
        .filter(|c| c.x > min.x + inset && c.x < max.x - inset && c.y > min.y + inset && c.y < max.y - inset)
        .collect();
    if under.len() < 3 {
        return false;
    }
    let corners = [Vec2::new(min.x, min.y), Vec2::new(max.x, min.y), Vec2::new(max.x, max.y), Vec2::new(min.x, max.y)];
    let count = if rng.chance(0.5) { 3 } else { 4 };
    let mut rests: Vec<Vec2> = Vec::new();
    for (k, c) in corners.iter().enumerate() {
        if count == 3 && k == 3 {
            break;
        }
        let near = under.iter().copied().min_by(|a, b| a.distance(*c).total_cmp(&b.distance(*c))).expect("rests");
        if !rests.contains(&near) {
            rests.push(near);
        }
    }
    let zs_in: Vec<f32> = zs.iter().copied().filter(|&z| z > min.y + pin_r && z < max.y - pin_r).collect();
    let xs_in: Vec<f32> = xs.iter().copied().filter(|&x| x > min.x + pin_r && x < max.x - pin_r).collect();
    if zs_in.len() < 2 || xs_in.is_empty() {
        return false;
    }
    let bp = a.part(button.build(rng));
    let seats: Vec<Affine3A> = rests.iter().map(|r| Affine3A::from_translation(Vec3::new(r.x, top, r.y))).collect();
    let rest_members = fasteners::place_all(a, 0, bp, &seats, &[base]);
    let pp = a.part(pin.build(rng));
    let seats: Vec<Affine3A> =
        [Vec2::new(xs[0], zs_in[0]), Vec2::new(xs[0], *zs_in.last().expect("rows")), Vec2::new(xs_in[xs_in.len() / 2], zs[0])]
            .iter()
            .map(|c| Affine3A::from_translation(Vec3::new(c.x, top, c.y)))
            .collect();
    let pins = fasteners::place_all(a, 0, pp, &seats, &[base]);
    let mut after = rest_members.clone();
    after.extend(&pins);
    let work_pose = Affine3A::from_translation(Vec3::new(0.5 * (min.x + max.x), bottom, 0.5 * (min.y + max.y))) * local;
    let wp = a.part(work_part);
    let w = a.place(wp, work_pose, &after);
    a.collide(w, vec![crate::hull::cuboid(Vec3::new(min.x, bottom, min.y), Vec3::new(max.x, bottom + height, max.y))]);
    let work = Work { min, max, bottom, top: bottom + height, member: w };
    let grid = Grid { tapped: &tapped, thread, top, member: base, half };
    let mut held = false;
    let mut toggles = 0;
    for dir in [Vec2::NEG_X, Vec2::NEG_Y] {
        for _ in 0..if rng.chance(0.5) { 2 } else { 1 } {
            let fitted = if toggles < 2 && rng.chance(0.4) {
                let push = rng.chance(0.35);
                let ok = toggle(a, &grid, &work, dir, push, rng).is_some();
                toggles += ok as u32;
                ok || strap(a, &grid, &work, dir, rng).is_some()
            } else {
                strap(a, &grid, &work, dir, rng).is_some()
            };
            held |= fitted;
        }
    }
    held
}

fn workpiece(room: Vec2, rng: &mut Rng) -> (Part, Affine3A, Vec2, f32) {
    if rng.chance(0.35) {
        for _ in 0..6 {
            let kind = crate::find(rng.choose(FLAT_WORK)).expect("flat work kind");
            let part = kind.generate(rng);
            let (turn, turned) = lying(&part);
            if turned.x > room.x || turned.z > room.y || turned.x < 0.4 * room.x || turned.y > 0.12 {
                continue;
            }
            let pose = Affine3A::from_translation(Vec3::new(0.0, 0.5 * turned.y, 0.0)) * Affine3A::from_quat(turn);
            return (part, pose, Vec2::new(turned.x, turned.z), turned.y);
        }
    }
    let foot = room;
    let height = rng.range(&(15.0..60.0)) * MM;
    (stock_block(Vec3::new(foot.x, height, foot.y), rng), Affine3A::IDENTITY, foot, height)
}
