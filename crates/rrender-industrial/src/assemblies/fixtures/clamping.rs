use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;

use super::custom::{JigHole, JigPlate, plate_metal};
use super::{facing, kit};
use crate::assemblies::fasteners::{self, screw_at};
use crate::assembly::Assembly;
use crate::families::handling::{ToggleClamp, ToggleKind};
use crate::families::nuts::ClampingNut;
use crate::families::screws::{Coating, Stud, length_into};
use crate::families::workholding::{StepBlock, StrapClamp, StrapForm};
use crate::hull;
use crate::metric::{self, MM, Metric, mm};

#[derive(Clone, Copy, Debug)]
pub struct Work {
    pub min: Vec2,
    pub max: Vec2,
    pub bottom: f32,
    pub top: f32,
    pub member: usize,
}

pub struct Grid<'a> {
    pub tapped: &'a [Vec2],
    pub thread: f32,
    pub top: f32,
    pub member: usize,
    pub half: Vec2,
}

fn at(p: Vec2, y: f32) -> Vec3 {
    Vec3::new(p.x, y, p.y)
}

fn candidates(grid: &Grid, work: &Work, dir: Vec2) -> Vec<(Vec2, f32)> {
    let center = 0.5 * (work.min + work.max);
    let half = 0.5 * (work.max - work.min);
    let across = Vec2::new(-dir.y, dir.x);
    let reach = half.dot(dir.abs());
    let width = half.dot(across.abs());
    grid.tapped
        .iter()
        .filter_map(|&h| {
            let rel = h - center;
            let out = -rel.dot(dir) - reach;
            let side = rel.dot(across).abs();
            (out > 10.0 * MM && out < 90.0 * MM && side < 0.6 * width).then_some((h, out))
        })
        .collect()
}

pub fn strap(a: &mut Assembly, grid: &Grid, work: &Work, dir: Vec2, rng: &mut Rng) -> Option<Vec2> {
    let mut options = candidates(grid, work, dir);
    rng.shuffle(&mut options);
    let inset = rng.range(&(6.0..14.0)) * MM;
    for (hole, out) in options {
        for length in [80.0f32, 100.0, 125.0, 160.0, 200.0].into_iter().filter(|&l| l >= 7.0 * grid.thread) {
            let mut strap = StrapClamp::new(StrapForm::Serrated, grid.thread, rng);
            strap.length = length;
            let (s0, s1) = strap.slot();
            let r = 0.5 * (grid.thread + 2.0) * MM;
            let s = strap.nose().x - (out + inset);
            if s < s0 + 0.5 * r || s > s1 - 0.5 * r {
                continue;
            }
            let origin = hole - dir * s;
            let turn = facing(dir);
            let top = work.top;
            let (tail, _) = strap.ends();
            let tail_end = origin + dir * tail;
            let rise = *rng.choose(&[12.0f32, 16.0, 20.0]);
            let base = (top - grid.top) / MM;
            if base < 0.6 * rise {
                continue;
            }
            let block = StepBlock { steps: rng.count(&(2..4)), rise, tread: rise + 8.0, width: (strap.width + 4.0).max(25.0), base };
            let start = tail_end + dir * (block.tread * MM - 3.0 * MM);
            let far = start - dir * block.treads().last().map_or(0.0, |t| t.1);
            if far.x.abs() > grid.half.x - 3.0 * MM || far.y.abs() > grid.half.y - 3.0 * MM {
                continue;
            }
            let step_part = a.part_keyed(format!("step block {block:?}"), || block.build(rng));
            let block_pose = Affine3A::from_translation(at(start, grid.top)) * facing(-dir);
            let b = a.place(step_part, block_pose, &[grid.member]);
            let hi = block.treads().last().map_or(0.0, |t| t.2);
            let w = 0.5 * block.width * MM;
            a.collide(
                b,
                vec![hull::transformed(
                    &hull::cuboid(Vec3::new(0.0, 0.0, -w), Vec3::new(block.treads().last().map_or(0.0, |t| t.1), hi, w)),
                    block_pose,
                )],
            );
            let m = Metric::of(grid.thread);
            let nut = ClampingNut::new(grid.thread);
            let t = strap.thickness * MM;
            let need = (top + t + nut.height() - grid.top) / MM + 2.0 * m.pitch;
            let stud_length = metric::lengths(need, 400.0).first().copied().unwrap_or(need);
            let stud = Stud { size: m, length: stud_length, metal_end: 1.25, coating: Coating::BlackOxide };
            let stud = a.part_keyed(format!("{stud:?}"), || stud.build(rng));
            let st = fasteners::place(a, 0, stud, Affine3A::from_translation(at(hole, grid.top)), &[grid.member]);
            let sp = a.part_keyed(format!("strap {} {length}", grid.thread), || strap.build(rng));
            let sm = a.place(sp, Affine3A::from_translation(at(origin, top)) * turn, &[st, b, work.member]);
            let np = a.part_keyed(format!("clamping nut {}", grid.thread), || nut.build(rng));
            fasteners::place(a, 0, np, Affine3A::from_translation(at(hole, top + t)), &[sm]);
            return Some(hole);
        }
    }
    None
}

pub fn toggle(a: &mut Assembly, grid: &Grid, work: &Work, dir: Vec2, push: bool, rng: &mut Rng) -> Option<Vec2> {
    let mut options = candidates(grid, work, dir);
    rng.shuffle(&mut options);
    for (hole, out) in options {
        for _ in 0..4 {
            let mut clamp = ToggleClamp::sample(rng);
            if push != (clamp.kind == ToggleKind::PushPull) {
                clamp.kind = if push { ToggleKind::PushPull } else { ToggleKind::Vertical };
            }
            let holes = clamp.holes();
            let center = holes.iter().sum::<Vec3>() / 4.0;
            let cp = clamp.clamp_point();
            let reach = cp.x - center.x;
            let inside = reach - out;
            let fits = if push {
                (-12.0 * MM..=0.0).contains(&inside)
            } else {
                inside > 5.0 * MM && inside < 0.4 * (work.max - work.min).dot(dir.abs())
            };
            if !fits {
                continue;
            }
            let target = if push { 0.5 * (work.bottom + work.top) } else { work.top };
            let rise = target - grid.top - cp.y;
            let m = Metric::of(grid.thread);
            let (cb, cb_h) = m.counterbore();
            let cb_depth = cb_h + 0.5 * MM;
            if rise < cb_depth + 8.0 * MM {
                continue;
            }
            let hx = holes.iter().map(|h| (h.x - center.x).abs()).fold(0.0, f32::max);
            let hz = holes.iter().map(|h| h.z.abs()).fold(0.0, f32::max);
            let hr = 0.5 * clamp.hole_diameter();
            let size = Vec2::new(2.0 * (hx + 2.2 * hr) + 6.0 * MM, 2.0 * (hz + 2.0 * hr) + 6.0 * MM);
            let clear = (hx * hx + hz * hz).sqrt() - hr - 1.0 * MM;
            if 0.5 * cb + 0.3 * MM > clear {
                continue;
            }
            let mut riser = JigPlate::new(size, rise);
            riser.corner = 2.0 * MM;
            riser.hole(
                Vec2::ZERO,
                JigHole::Counterbored { r: 0.5 * m.clearance_hole(metric::Fit::Medium), cb: 0.5 * cb + 0.3 * MM, depth: cb_depth },
            );
            for h in &holes {
                riser.hole(
                    Vec2::new(h.x - center.x, h.z),
                    JigHole::BlindTapped(clamp.thread().d, (2.2 * clamp.thread().d * MM).min(rise - 2.0 * MM)),
                );
            }
            let (metal, material) = plate_metal(rng);
            let riser_part = a.part(riser.build(
                "riser_block",
                format!("Riser block {}×{}×{}, {metal}", mm(size.x, 1), mm(size.y, 1), mm(rise, 1)),
                material,
            ));
            let turn = facing(dir);
            let riser_pose = Affine3A::from_translation(at(hole, grid.top)) * turn;
            let rm = a.place(riser_part, riser_pose, &[grid.member]);
            let length = length_into(m, rise - cb_depth, 1.5);
            let screw = kit().cap_screw(a, rng, m, length);
            let sm = fasteners::place(a, 0, screw, riser_pose * screw_at(Vec3::new(0.0, rise - cb_depth, 0.0), Vec3::NEG_Y), &[rm]);
            let clamp_pose = riser_pose * Affine3A::from_translation(Vec3::new(-center.x, rise, 0.0));
            let cp_part = a.part(clamp.build(rng));
            let c = a.place(cp_part, clamp_pose, &[sm]);
            let tm = clamp.thread();
            let length = length_into(tm, clamp.thickness(), 2.0);
            let fastener = kit().with_coating(Coating::Zinc).cap_screw(a, rng, tm, length);
            let seats: Vec<Affine3A> = holes.iter().map(|&h| clamp_pose * screw_at(h + Vec3::Y * clamp.thickness(), Vec3::NEG_Y)).collect();
            fasteners::place_all(a, 0, fastener, &seats, &[c]);
            return Some(hole);
        }
    }
    None
}
