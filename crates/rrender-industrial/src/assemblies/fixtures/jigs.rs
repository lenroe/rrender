use std::f32::consts::FRAC_PI_2;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;

use super::clamping::{Grid, Work, toggle};
use super::custom::{JigHole, JigPlate, pillar, plate_metal, rhs_tube};
use super::{facing, kit};
use crate::Part;
use crate::assemblies::fasteners::{self, screw_at};
use crate::assembly::Assembly;
use crate::families::handling::{DrillBushing, LocatingPin};
use crate::families::pins::{DowelForm, DowelPin};
use crate::families::screws::{Coating, length_into};
use crate::families::workholding::{LocatingBlock, LocatorForm};
use crate::finish::{self, Grain};
use crate::metric::{self, MM, Metric, mm};

pub fn welding_jig(rng: &mut Rng) -> Assembly {
    let (tw, th, wall) = *rng.choose(&[
        (40.0f32, 40.0f32, 3.0f32),
        (50.0, 30.0, 3.0),
        (60.0, 40.0, 4.0),
        (30.0, 30.0, 2.5),
        (80.0, 40.0, 4.0),
        (50.0, 50.0, 4.0),
    ]);
    let (tw, th, wall) = (tw * MM, th * MM, wall * MM);
    let la = rng.range(&(240.0..380.0)) * MM;
    let lb = rng.range(&(160.0..300.0)) * MM;
    let tee = rng.chance(0.4);
    let margin = 115.0 * MM;
    let plate_t = *rng.choose(&[15.0f32, 20.0, 25.0]) * MM;
    let size = Vec2::new(la + 2.0 * margin, tw + lb + 2.0 * margin);
    let half = 0.5 * size;
    let za = -0.5 * (tw + lb);
    let xb = if tee { -0.5 * tw } else { -0.5 * la };
    let mut a = Assembly::new(
        "welding_jig",
        format!(
            "Welding jig for a {} of tube {}×{}, plate {}×{}",
            if tee { "T" } else { "L" },
            mm(tw, 1),
            mm(th, 1),
            mm(size.x, 1),
            mm(size.y, 1)
        ),
    );
    let base_part = a.part(Part::new("jig_plate", "pending"));
    let base = a.place(base_part, Affine3A::IDENTITY, &[]);
    let mut holes: Vec<(Vec2, JigHole)> = Vec::new();
    let top = plate_t;

    let stop_h = (0.7 * th / MM).max(15.0).round();
    let mut stops = Vec::new();
    let back = [(Vec2::new(-0.3 * la, za), Vec2::Y), (Vec2::new(0.3 * la, za), Vec2::Y), (Vec2::new(-0.5 * la, za + 0.5 * tw), Vec2::X)];
    let side_x = if tee { -0.5 * tw } else { -0.5 * la };
    let second = [(Vec2::new(side_x, za + tw + 0.6 * lb), Vec2::X), (Vec2::new(xb + 0.5 * tw, za + tw + lb), Vec2::NEG_Y)];
    let block = {
        let mut b = LocatingBlock::sample(rng);
        b.height = stop_h;
        if b.form == LocatorForm::Adjustable && rng.chance(0.5) {
            b.form = LocatorForm::Angle;
        }
        b
    };
    let block_part = a.part(block.build(rng));
    let (screw_d, screw_at_local, seat, pins) = block.fastening();
    let sm = Metric::of(screw_d);
    let screw_len = length_into(sm, seat, 1.5);
    let screw_part = kit().cap_screw(&mut a, rng, sm, screw_len);
    let dowel = DowelPin {
        d: screw_d,
        length: metric::lengths(block.base_height() / MM + 1.5 * screw_d, 100.0)[0],
        form: DowelForm::Hardened,
        vent: false,
        coating: Coating::Ground,
    };
    let dowel_part = a.part(dowel.build(rng));
    let standoff = block.adjusting_screw().map_or(0.0, |(_, tip)| tip);
    for (face, n) in back.into_iter().chain(second) {
        let pose = Affine3A::from_translation(Vec3::new(face.x, top, face.y) - Vec3::new(n.x, 0.0, n.y) * standoff) * facing(n);
        let s = a.place(block_part, pose, &[base]);
        stops.push(s);
        for p in screw_at_local {
            let w = pose.transform_point3(Vec3::new(p.x, 0.0, p.y));
            holes.push((Vec2::new(w.x, w.z), JigHole::BlindTapped(screw_d, (2.0 * screw_d * MM).min(plate_t - 3.0 * MM))));
            fasteners::place(&mut a, 0, screw_part, pose * screw_at(Vec3::new(p.x, seat, p.y), Vec3::NEG_Y), &[s]);
        }
        for p in pins {
            let w = pose.transform_point3(Vec3::new(p.x, 0.0, p.y));
            holes.push((Vec2::new(w.x, w.z), JigHole::Through(0.5 * screw_d * MM)));
            let bottom = block.base_height() - dowel.length * MM;
            fasteners::place(&mut a, 0, dowel_part, pose * Affine3A::from_translation(Vec3::new(p.x, bottom, p.y)), &[s]);
        }
    }

    let first = a.part(rhs_tube(tw, th, wall, la, rng));
    let pose_a = Affine3A::from_translation(Vec3::new(-0.5 * la, top, za + 0.5 * tw)) * Affine3A::from_rotation_y(FRAC_PI_2);
    let tube_a = a.place(first, pose_a, &stops[..3]);
    let second_part = a.part(rhs_tube(tw, th, wall, lb, rng));
    let pose_b = Affine3A::from_translation(Vec3::new(xb + 0.5 * tw, top, za + tw));
    let tube_b = a.place(second_part, pose_b, &[stops[3], stops[4], tube_a]);

    let thread = if th > 35.0 * MM { 10.0 } else { 8.0 };
    let foot_a = (Vec2::new(-0.5 * la, za), Vec2::new(0.5 * la, za + tw));
    let foot_b = (Vec2::new(xb, za + tw), Vec2::new(xb + tw, za + tw + lb));
    let clear = |p: Vec2| {
        [foot_a, foot_b]
            .iter()
            .all(|(lo, hi)| p.x < lo.x - 45.0 * MM || p.x > hi.x + 45.0 * MM || p.y < lo.y - 45.0 * MM || p.y > hi.y + 45.0 * MM)
            && p.x.abs() < half.x - 30.0 * MM
            && p.y.abs() < half.y - 30.0 * MM
    };
    let lattice: Vec<Vec2> = (0..((size.x / (5.0 * MM)) as i32))
        .flat_map(|i| (0..((size.y / (5.0 * MM)) as i32)).map(move |j| Vec2::new(i as f32 * 5.0 * MM, j as f32 * 5.0 * MM)))
        .map(|p| p - half)
        .filter(|&p| clear(p))
        .collect();
    let grid = Grid { tapped: &lattice, thread, top, member: base, half };
    let work_a = Work { min: foot_a.0, max: foot_a.1, bottom: top, top: top + th, member: tube_a };
    let work_b = Work { min: foot_b.0, max: foot_b.1, bottom: top, top: top + th, member: tube_b };
    let mut tapped = Vec::new();
    let push = rng.chance(0.4);
    let second = if push { (work_a, Vec2::NEG_X, true) } else { (work_b, Vec2::NEG_X, false) };
    for (work, dir, push) in [(work_a, Vec2::NEG_Y, false), second] {
        if let Some(h) = toggle(&mut a, &grid, &work, dir, push, rng) {
            tapped.push(h);
        }
    }
    for h in tapped {
        holes.push((h, JigHole::BlindTapped(thread, (2.0 * thread * MM).min(plate_t - 3.0 * MM))));
    }

    let m12 = Metric::of(12.0);
    let (cb, cb_h) = m12.counterbore();
    for sx in [-1.0f32, 1.0] {
        for sz in [-1.0f32, 1.0] {
            holes.push((
                Vec2::new(sx * (half.x - 25.0 * MM), sz * (half.y - 25.0 * MM)),
                JigHole::Counterbored {
                    r: 0.5 * m12.clearance_hole(metric::Fit::Medium),
                    cb: 0.5 * cb + 0.3 * MM,
                    depth: (cb_h + 0.5 * MM).min(0.6 * plate_t),
                },
            ));
        }
    }
    let mut plate = JigPlate::new(size, plate_t);
    plate.corner = 4.0 * MM;
    plate.holes = holes;
    let (name, material) = if rng.chance(0.6) {
        ("S355, ground", finish::machined_steel(rng, Grain::V))
    } else {
        ("S355, black oxide", finish::black_oxide(rng))
    };
    a.set_part(
        base_part,
        plate.build("jig_plate", format!("Welding jig plate {}×{}×{}, {name}", mm(size.x, 1), mm(size.y, 1), mm(plate_t, 1)), material),
    );
    a
}

pub fn drill_jig(rng: &mut Rng) -> Assembly {
    let work = Vec2::new(rng.range(&(90.0..220.0)), rng.range(&(70.0..160.0))) * MM;
    let work_t = rng.range(&(8.0..25.0)).round() * MM;
    let pin_d = *rng.choose(&[8.0f32, 10.0, 12.0]);
    let mut pin = LocatingPin::sample(rng);
    (pin.diameter, pin.threaded, pin.diamond) = (pin_d, false, false);
    let mut diamond = pin.clone();
    diamond.diamond = true;
    let (collar_r, collar_h) = pin.collar();
    let inset = (collar_r + 6.0 * MM).max(14.0 * MM);
    let pins = [Vec2::new(-0.5 * work.x + inset, -0.5 * work.y + inset), Vec2::new(0.5 * work.x - inset, 0.5 * work.y - inset)];
    let pillar_d = *rng.choose(&[20.0f32, 25.0, 30.0]) * MM;
    let pillar_thread = if pillar_d < 28.0 * MM { 8.0 } else { 10.0 };
    let off = 0.5 * pillar_d + rng.range(&(8.0..20.0)) * MM;
    let corners: Vec<Vec2> = [(-1.0f32, -1.0f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
        .iter()
        .map(|&(sx, sz)| Vec2::new(sx * (0.5 * work.x + off), sz * (0.5 * work.y + off)))
        .collect();
    let size = 2.0 * (0.5 * work + Vec2::splat(off + 0.5 * pillar_d + 12.0 * MM));
    let base_t = *rng.choose(&[15.0f32, 20.0]) * MM;
    let bore = rng.range(&(4.0..12.0)).round();
    let mut bushing = DrillBushing::for_bore(bore, rng).expect("bushing for the bore");
    for _ in 0..8 {
        let body = bushing.length * MM - bushing.head().map_or(0.0, |h| h.1);
        if (10.0 * MM..=26.0 * MM).contains(&body) {
            break;
        }
        bushing = DrillBushing::for_bore(bore, rng).expect("bushing for the bore");
    }
    let jig_t = (bushing.length * MM - bushing.head().map_or(0.0, |h| h.1)).max(8.0 * MM);
    let spots = bushing_pattern(work, &pins, inset, 0.5 * bushing.outer * MM, rng);
    let gap = work_t.max(pin.tip()) + rng.range(&(1.5..4.0)) * MM;

    let (metal, material) = plate_metal(rng);
    let mut a = Assembly::new(
        "drill_jig",
        format!(
            "Drill jig, {} bushings Ø{} over a plate {}×{}×{}",
            spots.len(),
            mm(bore * MM, 1),
            mm(work.x, 1),
            mm(work.y, 1),
            mm(work_t, 1)
        ),
    );
    let pm = Metric::of(pillar_thread);
    let (cb, cb_h) = pm.counterbore();
    let cb_depth = cb_h + 0.5 * MM;
    let clear = 0.5 * pm.clearance_hole(metric::Fit::Medium);
    let mut base_plate = JigPlate::new(size, base_t);
    base_plate.corner = 3.0 * MM;
    for p in pins {
        base_plate.hole(p, JigHole::Counterbored { r: 0.5 * pin.shank_diameter(), cb: collar_r + 0.2 * MM, depth: collar_h });
    }
    for &c in &corners {
        base_plate.hole(c, JigHole::CounterboredBelow { r: clear, cb: 0.5 * cb + 0.3 * MM, depth: cb_depth });
    }
    let bp = a.part(base_plate.build(
        "jig_plate",
        format!("Drill jig base plate {}×{}×{}, {metal}", mm(size.x, 1), mm(size.y, 1), mm(base_t, 1)),
        material.clone(),
    ));
    let base = a.place(bp, Affine3A::IDENTITY, &[]);
    let top = base_t;
    let below = Affine3A::from_translation(Vec3::new(0.0, top - collar_h, 0.0));
    let round = a.part(pin.build(rng));
    let flat = a.part(diamond.build(rng));
    let mut pin_members = Vec::new();
    for (k, p) in pins.iter().enumerate() {
        let turn = if k == 1 { facing(pins[1] - pins[0]) } else { Affine3A::IDENTITY };
        let at = Affine3A::from_translation(Vec3::new(p.x, 0.0, p.y)) * below * turn;
        pin_members.push(fasteners::place(&mut a, 0, if k == 0 { round } else { flat }, at, &[base]));
    }
    let pil = a.part(pillar(pillar_d, gap, pillar_thread, (metal, material.clone())));
    let screw_len = length_into(pm, base_t - cb_depth, 1.5);
    let screw = kit().cap_screw(&mut a, rng, pm, screw_len);
    let mut pillars = Vec::new();
    for &c in &corners {
        let p = a.place(pil, Affine3A::from_translation(Vec3::new(c.x, top, c.y)), &[base]);
        pillars.push(p);
        fasteners::place(&mut a, 0, screw, screw_at(Vec3::new(c.x, cb_depth, c.y), Vec3::Y), &[p]);
    }
    let mut work_plate = JigPlate::new(work, work_t);
    for p in pins {
        work_plate.hole(p, JigHole::Through(0.5 * pin_d * MM + 0.02 * MM));
    }
    let (work_metal, work_material) = if rng.chance(0.5) {
        ("EN AW-6082", finish::aluminium(rng, Grain::U))
    } else {
        ("S235, blasted", finish::machined_steel(rng, Grain::V))
    };
    if rng.chance(0.85) {
        let wp = a.part(work_plate.build(
            "workpiece",
            format!("Workpiece plate {}×{}×{}, {work_metal}", mm(work.x, 1), mm(work.y, 1), mm(work_t, 1)),
            work_material,
        ));
        a.place(wp, Affine3A::from_translation(Vec3::new(0.0, top, 0.0)), &pin_members);
    }
    let mut jig = JigPlate::new(size, jig_t);
    jig.corner = 3.0 * MM;
    for &s in &spots {
        jig.hole(s, JigHole::Through(0.5 * bushing.outer * MM + 0.01 * MM));
    }
    for &c in &corners {
        jig.hole(c, JigHole::Counterbored { r: clear, cb: 0.5 * cb + 0.3 * MM, depth: cb_depth.min(0.6 * jig_t) });
    }
    let (jig_metal, jig_material) = plate_metal(rng);
    let jp = a.part(jig.build(
        "jig_plate",
        format!("Drill jig plate {}×{}×{}, {jig_metal}", mm(size.x, 1), mm(size.y, 1), mm(jig_t, 1)),
        jig_material,
    ));
    let y_jig = top + gap;
    let jig_m = a.place(jp, Affine3A::from_translation(Vec3::new(0.0, y_jig, 0.0)), &pillars);
    let top_len = length_into(pm, jig_t - cb_depth.min(0.6 * jig_t), 1.5);
    let top_screw = kit().cap_screw(&mut a, rng, pm, top_len);
    let seats: Vec<Affine3A> =
        corners.iter().map(|c| screw_at(Vec3::new(c.x, y_jig + jig_t - cb_depth.min(0.6 * jig_t), c.y), Vec3::NEG_Y)).collect();
    fasteners::place_all(&mut a, 0, top_screw, &seats, &[jig_m]);
    let bp = a.part(bushing.build(rng));
    let pressed: Vec<Affine3A> = spots.iter().map(|s| Affine3A::from_translation(Vec3::new(s.x, y_jig, s.y))).collect();
    for m in a.place_all(bp, &pressed, &[jig_m]) {
        a.uncollided(m);
    }
    a
}

fn bushing_pattern(size: Vec2, pins: &[Vec2; 2], inset: f32, r: f32, rng: &mut Rng) -> Vec<Vec2> {
    let room = 0.5 * size - Vec2::splat(r + 6.0 * MM);
    let spots: Vec<Vec2> = match rng.below(3) {
        0 => {
            let n = rng.count(&(2..5));
            (0..n).map(|k| Vec2::new(room.x * 0.8 * (2.0 * k as f32 / (n - 1) as f32 - 1.0), 0.0)).collect()
        }
        1 => [(-1.0f32, -1.0f32), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
            .iter()
            .map(|&(sx, sz)| Vec2::new(sx * 0.45 * room.x, sz * 0.45 * room.y))
            .collect(),
        _ => {
            let n = rng.count(&(3..7));
            let radius = 0.6 * room.min_element();
            (0..n).map(|k| Vec2::from_angle(std::f32::consts::TAU * k as f32 / n as f32) * radius).collect()
        }
    };
    let keep = |p: &Vec2| pins.iter().all(|q| p.distance(*q) > r + inset);
    let kept: Vec<Vec2> = spots.into_iter().filter(keep).collect();
    if kept.is_empty() { vec![Vec2::ZERO] } else { kept }
}
