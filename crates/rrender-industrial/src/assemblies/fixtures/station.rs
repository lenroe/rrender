use std::f32::consts::FRAC_PI_2;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;

use super::clamping::{Grid, Work, strap};
use super::custom::{JigHole, JigPlate, stock_block};
use super::kit;
use super::vise::vise_assembly;
use crate::assemblies::fasteners::{self, screw_at};
use crate::assembly::Assembly;
use crate::families::fluid::{PushInFitting, PushInStyle};
use crate::families::screws::length_into;
use crate::families::workholding::{ClampingPin, MachineVise, ViseStyle, ZeroPointModule, ZeroPointPallet, ZeroPointSize};
use crate::finish;
use crate::mesh::{circle, rounded_rect};
use crate::metric::{self, MM, Metric, mm};

#[derive(Clone, Copy, PartialEq, Eq)]
enum Payload {
    Nothing,
    Workpiece,
    Vise,
}

pub fn zero_point_station(rng: &mut Rng) -> Assembly {
    let payload = match rng.below(10) {
        0..=1 => Payload::Nothing,
        2..=6 => Payload::Workpiece,
        _ => Payload::Vise,
    };
    let (size, pins) = if payload == Payload::Vise {
        (if rng.chance(0.7) { ZeroPointSize::Standard } else { ZeroPointSize::Large }, (2, 1))
    } else {
        let size = ZeroPointSize::sample(rng);
        let pins = if size == ZeroPointSize::Mini && rng.chance(0.4) { (2, 2) } else { *rng.choose(&[(1u32, 1u32), (2, 1), (2, 1)]) };
        (size, pins)
    };
    let pallet = ZeroPointPallet::new(size, pins, rng);
    let module = ZeroPointModule { size, square: rng.chance(0.35), built_in: rng.chance(0.4) };
    let outline = pallet.outline();
    let margin = rng.range(&(30.0..70.0)) * MM;
    let base_size = outline + Vec2::splat(2.0 * margin);
    let positions = pallet.pin_positions();
    let (screw_d, screw_pts, seat) = module.screws();
    let sm = Metric::of(screw_d);
    let pocket = module.pocket();
    let base_t = match pocket {
        Some((_, depth)) => (depth / MM + 15.0).round() * MM,
        None => *rng.choose(&[20.0f32, 25.0, 30.0]) * MM,
    };
    let floor = base_t - pocket.map_or(0.0, |p| p.1);
    let what = match payload {
        Payload::Nothing => "",
        Payload::Workpiece => ", workpiece strapped on the pallet",
        Payload::Vise => ", vise on the pallet",
    };
    let mut a = Assembly::new(
        "zero_point_station",
        format!(
            "Zero-point clamping station, {} {} module{}{what}",
            positions.len(),
            if module.built_in { "built-in" } else { "surface" },
            if positions.len() > 1 { "s" } else { "" }
        ),
    );

    let mut base = JigPlate::new(base_size, base_t);
    base.corner = 4.0 * MM;
    let pocket_r = pocket.map(|(rb, _)| rb.max(screw_pts.iter().map(|p| p.length()).fold(0.0, f32::max) + 0.7 * sm.d * MM) + 0.5 * MM);
    for &p in &positions {
        if let (Some((_, depth)), Some(r)) = (pocket, pocket_r) {
            let shape = if module.square { rounded_rect(Vec2::splat(2.0 * r), 0.24 * r) } else { circle(r, 96) };
            base.hole(p, JigHole::Pocket(shape, depth));
        }
        for s in &screw_pts {
            let in_pocket = pocket_r.is_some_and(|r| (s.abs().max_element() + 0.5 * sm.d * MM) < r);
            let bore = if in_pocket {
                JigHole::Floor(screw_d, floor, 2.0 * screw_d * MM)
            } else {
                JigHole::BlindTapped(screw_d, (2.0 * screw_d * MM).min(base_t - 3.0 * MM))
            };
            base.hole(p + *s, bore);
        }
    }
    let bolt = if base_size.max_element() > 0.45 { 16.0 } else { 12.0 };
    let bm = Metric::of(bolt);
    let (cb, cb_h) = bm.counterbore();
    for sx in [-1.0f32, 1.0] {
        for sz in [-1.0f32, 1.0] {
            base.hole(
                Vec2::new(sx * (0.5 * base_size.x - 0.6 * margin.min(40.0 * MM)), sz * (0.5 * base_size.y - 0.6 * margin.min(40.0 * MM))),
                JigHole::Counterbored {
                    r: 0.5 * bm.clearance_hole(metric::Fit::Medium),
                    cb: 0.5 * cb + 0.3 * MM,
                    depth: (cb_h + 0.5 * MM).min(0.6 * base_t),
                },
            );
        }
    }
    let (base_name, base_material) = if rng.chance(0.5) {
        ("S355, black oxide", finish::black_oxide(rng))
    } else {
        ("S355, ground", finish::machined_steel(rng, finish::Grain::V))
    };
    let bp = a.part(base.build(
        "base_plate",
        format!("Zero-point base plate {}×{}×{}, {base_name}", mm(base_size.x, 1), mm(base_size.y, 1), mm(base_t, 1)),
        base_material,
    ));
    let base_m = a.place(bp, Affine3A::IDENTITY, &[]);
    let top = base_t;

    let mp = a.part(module.build(rng));
    let fitting = (!module.built_in && rng.chance(0.7)).then(|| a.part(PushInFitting::new(6.0, PushInStyle::Male, rng).build(rng)));
    let mut modules = Vec::new();
    for &p in &positions {
        let m = a.place(mp, Affine3A::from_translation(Vec3::new(p.x, top, p.y)), &[base_m]);
        modules.push(m);
        for s in &screw_pts {
            let in_pocket = pocket_r.is_some_and(|r| (s.abs().max_element() + 0.5 * sm.d * MM) < r);
            let grip = if in_pocket { seat + (top - floor) } else { seat };
            let part = kit().cap_screw(&mut a, rng, sm, length_into(sm, grip, 1.5));
            fasteners::place(&mut a, 0, part, screw_at(Vec3::new(p.x + s.x, top + seat, p.y + s.y), Vec3::NEG_Y), &[m]);
        }
        if let Some(f) = fitting {
            let port = Vec3::new(p.x + module.radius(), top + 0.4 * module.top(), p.y);
            let fm = a.place(f, Affine3A::from_translation(port) * Affine3A::from_rotation_z(-FRAC_PI_2), &[m]);
            a.uncollided(fm);
        }
    }

    let y_pallet = top + module.top();
    let pp = a.part(pallet.build(rng));
    let pallet_m = a.place(pp, Affine3A::from_translation(Vec3::new(0.0, y_pallet, 0.0)), &modules);
    let pin = ClampingPin { size, relieved: false };
    let pin_part = a.part(pin.build(rng));
    let (pin_screw, pin_seat, longest) = pin.screw();
    let pin_len = metric::lengths(10.0, longest / MM).last().copied().unwrap_or(10.0);
    let ps = kit().cap_screw(&mut a, rng, Metric::of(pin_screw), pin_len);
    for &p in &positions {
        let at = Vec3::new(p.x, y_pallet, p.y);
        let pm = fasteners::place(&mut a, 0, pin_part, Affine3A::from_translation(at), &[pallet_m]);
        fasteners::place(&mut a, 0, ps, screw_at(at + Vec3::Y * pin_seat, Vec3::Y), &[pm]);
    }

    let pallet_top = y_pallet + pallet.top();
    let tapped = pallet.tapped_holes();
    let grid = Grid { tapped: &tapped, thread: pallet.thread, top: pallet_top, member: pallet_m, half: 0.5 * outline };
    match payload {
        Payload::Nothing => {}
        Payload::Workpiece => {
            let mut xs: Vec<f32> = tapped.iter().map(|p| p.x).collect();
            xs.sort_by(f32::total_cmp);
            xs.dedup_by(|a, b| (*a - *b).abs() < 1e-4);
            let out = rng.range(&(22.0..35.0)) * MM;
            if xs.len() >= 4 {
                let (x0, x1) = (xs[1] + out, xs[xs.len() - 2] - out);
                let half_z = 0.5 * outline.y * rng.range(&(0.35..0.6));
                if x1 - x0 > 40.0 * MM {
                    let height = rng.range(&(20.0..(8.0 * pallet.thread).min(80.0))) * MM;
                    let wp = a.part(stock_block(Vec3::new(x1 - x0, height, 2.0 * half_z), rng));
                    let w = a.place(wp, Affine3A::from_translation(Vec3::new(0.5 * (x0 + x1), pallet_top, 0.0)), &[pallet_m]);
                    let work = Work {
                        min: Vec2::new(x0, -half_z),
                        max: Vec2::new(x1, half_z),
                        bottom: pallet_top,
                        top: pallet_top + height,
                        member: w,
                    };
                    for dir in [Vec2::X, Vec2::NEG_X] {
                        strap(&mut a, &grid, &work, dir, rng);
                    }
                }
            }
        }
        Payload::Vise => {
            let width = if size == ZeroPointSize::Standard { 100.0 } else { *rng.choose(&[100.0, 125.0]) };
            let v = MachineVise::new(ViseStyle::Precision, width, rng);
            let sub = vise_assembly(&v, false, rng.chance(0.5), rng);
            let center = 0.5 * (v.rear() + v.front());
            let ids = a.insert(sub, Affine3A::from_translation(Vec3::new(-center, pallet_top, 0.0)), 0, &[pallet_m]);
            let reach = 0.5 * v.width() + v.ledge_width();
            let work = Work {
                min: Vec2::new(v.rear() - center, -reach),
                max: Vec2::new(v.front() - center, reach),
                bottom: pallet_top,
                top: pallet_top + v.hold_down_height(),
                member: ids[0],
            };
            for dir in [Vec2::Y, Vec2::NEG_Y] {
                strap(&mut a, &grid, &work, dir, rng);
            }
        }
    }
    a
}
