use std::f32::consts::PI;

use glam::{Quat, Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::{MM, Resin, add_split, date_stamp, ejector_mark, gate_vestige};
use crate::Part;
use crate::families::housings::PlasticHousing;
use crate::sdf::{Axis, Sdf, Sdf2};

fn slab(y0: f32, y1: f32) -> Sdf {
    Sdf::cuboid(Vec3::new(-1.0, y0, -1.0), Vec3::new(1.0, y1, 1.0))
}

pub fn drafted_body(size: Vec2, corner: f32, edge: f32, height: f32, extra: f32, draft: f32) -> Sdf {
    let outline = Sdf2::rect(Vec2::ZERO, size - 2.0 * edge, (corner - edge).max(0.0));
    Sdf::extrude_drafted(outline, Axis::Y, height + extra - edge, edge, draft).offset(edge)
}

#[allow(clippy::too_many_arguments)]
pub fn screw_boss(at: Vec2, y0: f32, top: f32, r: f32, hole: f32, gussets: (u32, f32), thick: f32, reach: f32, rise: f32) -> (Sdf, Sdf) {
    let base = Vec3::new(at.x, y0, at.y);
    let mut boss = Sdf::cylinder(base, Vec3::new(at.x, top, at.y), r);
    let (gussets, turn) = gussets;
    if gussets > 0 {
        let web = Sdf2::polygon(&[Vec2::new(r - 0.5 * MM, 0.0), Vec2::new(r + reach, 0.0), Vec2::new(r - 0.5 * MM, rise)]);
        let gusset = Sdf::extrude(web, Axis::Z, -0.5 * thick, 0.5 * thick).polar(gussets);
        boss = boss | gusset.rotate(Quat::from_rotation_y(turn)).translate(base);
    }
    let bore = Sdf::cylinder(Vec3::new(at.x, y0 + 1.5 * hole, at.y), Vec3::new(at.x, top + MM, at.y), hole)
        | Sdf::cone(Vec3::new(at.x, top - 0.6 * MM, at.y), Vec3::new(at.x, top + 0.01 * MM, at.y), hole, hole + 0.6 * MM);
    (boss, bore)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Parting {
    Plain,
    Lip,
    Groove,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Snaps {
    None,
    Windows,
    Hooks,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Opening {
    None,
    Window,
    Entries,
    Glands,
}

#[derive(Clone, Copy, Debug)]
pub struct HousingHalf {
    pub resin: Resin,
    pub width: f32,
    pub depth: f32,
    pub height: f32,
    pub wall: f32,
    pub corner: f32,
    pub edge: f32,
    pub draft: f32,
    pub parting: Parting,
    pub snaps: Snaps,
    pub opening: Opening,
    pub vents: bool,
    pub ears: bool,
    pub screw: f32,
    pub boss_radius: f32,
    pub boss_gap: f32,
    pub boss_recess: f32,
}

impl HousingHalf {
    pub fn sample(rng: &mut Rng) -> Self {
        let resin = Resin::housing(rng);
        let width = rng.log_range(&(55.0..190.0)) * MM;
        let depth = (width * rng.range(&(0.45..0.9))).max(40.0 * MM);
        let height = (rng.range(&(0.15..0.4)) * width).clamp(18.0 * MM, 70.0 * MM);
        let wall = (width * rng.range(&(0.011..0.018))).clamp(1.5 * MM, 3.2 * MM);
        let corner = rng.range(&(0.05..0.18)) * depth + 1.5 * wall;
        let edge = (rng.range(&(1.4..3.0)) * wall).min(corner - 0.5 * MM).min(0.3 * height);
        let draft = rng.range(&(0.5f32..1.5)).to_radians();
        let parting = [Parting::Plain, Parting::Lip, Parting::Groove][rng.below(3)];
        let screw = *rng.choose(&[2.5f32, 2.9, 3.0, 3.5, 4.0]) * MM;
        let boss_radius = rng.range(&(1.0..1.25)) * screw;
        let boss_gap = rng.range(&(0.0..4.0)) * MM;
        let boss_recess = rng.range(&(0.0..2.5)) * MM;
        let snaps = [Snaps::None, Snaps::Windows, Snaps::Hooks][rng.below(3)];
        let opening = [Opening::None, Opening::Window, Opening::Entries, Opening::Glands][rng.below(4)];
        let vents = rng.chance(0.4);
        let ears = rng.chance(0.3);
        Self {
            resin,
            width,
            depth,
            height,
            wall,
            corner,
            edge,
            draft,
            parting,
            snaps,
            opening,
            vents,
            ears,
            screw,
            boss_radius,
            boss_gap,
            boss_recess,
        }
    }

    fn boss_inset(&self) -> f32 {
        let (t, r, corner) = (self.wall, self.boss_radius, self.corner);
        (t + r + 0.3 * MM).max(corner - (corner - t - 0.3 * MM - r) / 2f32.sqrt()) + self.boss_gap + self.height * self.draft.tan()
    }

    pub fn bosses(&self) -> [Vec3; 4] {
        let inset = self.boss_inset();
        let y = self.height - self.boss_recess;
        [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)]
            .map(|(sx, sz)| Vec3::new(sx * (0.5 * self.width - inset), y, sz * (0.5 * self.depth - inset)))
    }

    pub fn core_hole(&self) -> f32 {
        0.84 * self.screw
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let HousingHalf { resin, width: w, depth: d, height: h, wall: t, corner, edge, draft, .. } = *self;
        let fillet = rng.range(&(0.25..0.4)) * t;
        let body = drafted_body(Vec2::new(w, d), corner, edge, h, 2.0 * edge, draft);
        let cavity = body.clone().offset(-t);
        let mut shell = body.clone().shell(t) - Sdf::half_space(Vec3::NEG_Y, -h);
        let ring = |a: f32, b: f32| body.clone().offset(-a) - body.clone().offset(-b);
        let parting = match self.parting {
            Parting::Plain => "",
            Parting::Lip => {
                shell = shell | (ring(0.35 * t, 0.75 * t) & slab(h - MM, h + rng.range(&(1.0..2.2)) * MM));
                ", lip"
            }
            Parting::Groove => {
                shell = shell - (ring(0.3 * t, 0.7 * t) & slab(h - rng.range(&(1.0..2.0)) * MM, h + MM));
                ", groove"
            }
        };
        let floor = 0.9 * t;
        let inner = Vec2::new(w, d) * 0.5 - Vec2::splat(t + h * draft.tan());
        let mut symmetric = true;

        let rib_t = rng.range(&(0.5..0.7)) * t;
        let rib_h = rng.range(&(0.25..0.6)) * h;
        let (nx, nz) = (rng.below(4) as u32, rng.below(3) as u32);
        let mut features: Vec<Sdf> = Vec::new();
        for k in 0..nx {
            let x = (k as f32 + 1.0) / (nx + 1) as f32 * 2.0 * inner.x - inner.x;
            features.push(Sdf::rounded_box(
                Vec3::new(x, 0.5 * (floor + rib_h), 0.0),
                Vec3::new(rib_t, rib_h - floor, 2.0 * inner.y + 2.0 * t),
                0.3 * rib_t,
            ));
        }
        for k in 0..nz {
            let z = (k as f32 + 1.0) / (nz + 1) as f32 * 2.0 * inner.y - inner.y;
            features.push(Sdf::rounded_box(
                Vec3::new(0.0, 0.5 * (floor + rib_h), z),
                Vec3::new(2.0 * inner.x + 2.0 * t, rib_h - floor, rib_t),
                0.3 * rib_t,
            ));
        }

        let hole = 0.5 * self.core_hole();
        let boss_r = self.boss_radius;
        let gap = self.boss_gap;
        let inset = self.boss_inset();
        let boss_top = h - self.boss_recess;
        let gussets = *rng.choose(&[0u32, 3, 4]);
        let mut bores: Vec<Sdf> = Vec::new();
        let reach = self.bosses().iter().map(|_| rng.range(&(1.5..3.0)) * boss_r).sum::<f32>() / 4.0;
        for c in self.bosses() {
            let at = Vec2::new(c.x, c.z);
            let (sx, sz) = (c.x.signum(), c.z.signum());
            let turn = if sx < 0.0 { PI } else { 0.0 };
            let (boss, bore) = screw_boss(at, floor, boss_top, boss_r, hole, (gussets, turn), rib_t, reach, 0.6 * (boss_top - floor));
            features.push(boss);
            bores.push(bore);
            if gap > 0.5 * MM {
                let tie_h = 0.6 * boss_top;
                features.push(Sdf::cuboid(
                    Vec3::new(at.x.min(sx * w), floor, at.y - 0.5 * rib_t),
                    Vec3::new(at.x.max(sx * w), tie_h, at.y + 0.5 * rib_t),
                ));
                features.push(Sdf::cuboid(
                    Vec3::new(at.x - 0.5 * rib_t, floor, at.y.min(sz * d)),
                    Vec3::new(at.x + 0.5 * rib_t, tie_h, at.y.max(sz * d)),
                ));
            }
        }
        let mut sdf = shell.smooth_union(Sdf::union_all(features) & body.clone().offset(-0.45 * t), fillet);

        let snap_w = rng.range(&(6.0..10.0)) * MM;
        let inner_top = 0.5 * d - t;
        if self.snaps == Snaps::Windows {
            let y = h - rng.range(&(3.5..6.0)) * MM;
            let window = Sdf::rounded_box(Vec3::new(0.25 * w, y, 0.5 * d), Vec3::new(snap_w, 2.5 * MM, 4.0 * t), 0.4 * MM);
            sdf = sdf - window.mirror(Vec3::X).mirror(Vec3::Z);
        } else if self.snaps == Snaps::Hooks {
            let (arm, tip, nose) = (0.8 * t, h + rng.range(&(4.0..7.0)) * MM, 1.2 * t);
            let (x0, x1) = (0.25 * w - 0.5 * snap_w, 0.25 * w + 0.5 * snap_w);
            let arm = Sdf::rounded_box(
                Vec3::new(0.25 * w, 0.5 * (h - 8.0 * MM + tip), inner_top - 0.5 * arm + 0.15 * t),
                Vec3::new(snap_w, tip - h + 8.0 * MM, arm + 0.3 * t),
                0.3 * MM,
            );
            let barb = Sdf::extrude(
                Sdf2::polygon(&[
                    Vec2::new(tip - 0.4 * nose, inner_top - 0.1 * MM),
                    Vec2::new(tip - 1.4 * nose, inner_top + nose),
                    Vec2::new(tip - 2.2 * nose, inner_top + nose),
                    Vec2::new(tip - 2.2 * nose, inner_top - 0.1 * MM),
                ]),
                Axis::X,
                x0,
                x1,
            );
            sdf = sdf | (arm | barb).mirror(Vec3::X).mirror(Vec3::Z);
        }

        let end = 0.5 * w;
        let entry = (rng.range(&(0.12..0.22)) * h).clamp(3.0 * MM, 12.0 * MM);
        let entry_y = (0.5 * h).max(edge + entry + MM);
        let entries = (rng.below(3) + 1).min(((d - 2.0 * inset) / (3.0 * entry)) as usize).max(1);
        let entry_z = |k: usize| (k as f32 - 0.5 * (entries - 1) as f32) * 3.0 * entry;
        match self.opening {
            Opening::Window => {
                let size = Vec3::new(4.0 * t + 2.0 * MM, rng.range(&(0.3..0.5)) * h, rng.range(&(0.25..0.5)) * d);
                sdf = sdf - Sdf::rounded_box(Vec3::new(end, (0.5 * h).max(edge + 0.5 * size.y + MM), 0.0), size, MM);
                symmetric = false;
            }
            Opening::Entries => {
                for k in 0..entries {
                    let c = Vec3::new(end, entry_y, entry_z(k));
                    sdf = sdf - Sdf::cylinder(c - Vec3::X * 4.0 * t, c + Vec3::X * MM, entry);
                }
                symmetric = false;
            }
            Opening::Glands => {
                let long = rng.range(&(3.0..6.0)) * MM;
                for k in 0..entries {
                    let c = Vec3::new(end - h * draft.tan(), entry_y, entry_z(k));
                    let boss = Sdf::cylinder(c - Vec3::X * t, c + Vec3::X * long, entry + 2.0 * t);
                    sdf = sdf.smooth_union(boss, fillet) - Sdf::cylinder(c - Vec3::X * 4.0 * t, c + Vec3::X * (long + MM), entry);
                }
                symmetric = false;
            }
            Opening::None => {}
        }

        if self.vents {
            let (n, slot_w) = (rng.count(&(5..14)), rng.range(&(1.5..2.5)) * MM);
            let pitch = rng.range(&(2.2..3.0)) * slot_w;
            let n = n.min(((w - 2.0 * inset - 4.0 * MM) / pitch) as u32).max(2);
            let x0 = -0.5 * (n - 1) as f32 * pitch;
            let vents = if rng.chance(0.6) {
                let (y0, y1) = ((edge + t).max(0.3 * h), 0.75 * h - 0.5 * slot_w);
                Sdf::extrude(
                    Sdf2::slot(Vec2::new(x0, y0), Vec2::new(x0, y1.max(y0 + MM)), 0.5 * slot_w),
                    Axis::Z,
                    -0.5 * d - MM,
                    -0.5 * d + 4.0 * t,
                )
            } else {
                let z = 0.5 * inner.y;
                Sdf::extrude(Sdf2::slot(Vec2::new(x0, -z), Vec2::new(x0, z), 0.5 * slot_w), Axis::Y, -MM, 2.0 * t)
            };
            sdf = sdf - vents.repeat(Vec3::X * pitch, n);
            symmetric = false;
        }

        if self.ears {
            let (len, width, thick) = (rng.range(&(9.0..15.0)) * MM, rng.range(&(14.0..22.0)) * MM, rng.range(&(1.2..1.6)) * t);
            let r_hole = rng.range(&(2.0..2.8)) * MM;
            let x = end + 0.5 * len - 2.0 * MM;
            let plate = Sdf2::rect(Vec2::new(x, 0.0), Vec2::new(len + 4.0 * MM, width), 3.0 * MM);
            let hole = if rng.chance(0.5) {
                Sdf2::circle(Vec2::new(end + 0.55 * len, 0.0), r_hole)
            } else {
                Sdf2::slot(Vec2::new(end + 0.45 * len, 0.0), Vec2::new(end + 0.7 * len, 0.0), r_hole)
            };
            let ear = Sdf::extrude(plate.subtract(hole), Axis::Y, 0.0, thick);
            sdf = sdf | ear.mirror(Vec3::X);
        }

        sdf = sdf - Sdf::union_all(bores);
        let cells: Vec<Vec2> = (0..=nx)
            .flat_map(|i| (0..=nz).map(move |j| (i, j)))
            .map(|(i, j)| {
                Vec2::new((2.0 * i as f32 + 1.0) / (nx + 1) as f32 - 1.0, (2.0 * j as f32 + 1.0) / (nz + 1) as f32 - 1.0) * inner * 0.9
            })
            .collect();
        let pin = rng.range(&(3.0..5.0)) * MM;
        let marks: Vec<Sdf> =
            cells.iter().map(|c| ejector_mark(Vec3::new(c.x, t, c.y), Vec3::Y, pin, rng.range(&(0.12..0.2)) * MM)).collect();
        sdf = sdf - Sdf::union_all(marks);

        let mut part = Part::new(
            "plastic_housing",
            format!("housing half {:.0}×{:.0}×{:.0}{parting}, {}", w / MM, d / MM, h / MM, resin.designation()),
        );
        let outside = part.material(resin.textured(rng));
        let inside = part.material(resin.polished(rng));
        add_split(&mut part, &sdf, w, t, outside, inside, |c| cavity.eval(c) < 0.1 * MM);
        part.add(outside, &gate_vestige(Vec3::new(0.0, 0.0, 0.0), Vec3::NEG_Y, rng.range(&(1.5..3.0)) * MM, 0.3 * MM));
        if rng.chance(0.6) {
            let c = cells[0] + Vec2::new(0.0, 0.5 * pin + 6.0 * MM);
            part.add(
                inside,
                &date_stamp(
                    Vec3::new(c.x, t, c.y),
                    Vec3::Y,
                    rng.range(&(6.0..9.0)) * MM,
                    rng.range(&(0.0..std::f32::consts::TAU)),
                    0.15 * MM,
                ),
            );
        }
        part.hulls(sdf.hulls(12));
        part.symmetry(if symmetric { Symmetry::cyclic(Vec3::Y, 2) } else { Symmetry::none() });
        part
    }
}

pub fn plastic_housing(rng: &mut Rng) -> Part {
    if rng.chance(0.55) { HousingHalf::sample(rng).build(rng) } else { PlasticHousing::sample(rng).build(rng) }
}

pub fn plate(size: Vec2, corner: f32, edge: f32, t: f32) -> Sdf {
    let edge = edge.min(0.45 * t);
    Sdf::extrude(Sdf2::rect(Vec2::ZERO, size - 2.0 * edge, (corner - edge).max(0.0)), Axis::Y, edge, t - edge).offset(edge)
}

fn snap_leg(at: Vec3, len: f32, width: f32, thick: f32, barb: f32) -> Sdf {
    let arm = Sdf::rounded_box(at + Vec3::new(0.0, -0.5 * len + 0.5 * thick, 0.0), Vec3::new(width, len + thick, thick), 0.25 * thick);
    let (y0, z0) = (at.y - len, at.z + 0.5 * thick - 0.1 * MM);
    let catch = Sdf2::polygon(&[
        Vec2::new(y0 + 0.3 * barb, z0),
        Vec2::new(y0 + 2.5 * barb, z0 + barb),
        Vec2::new(y0 + 3.2 * barb, z0 + barb),
        Vec2::new(y0 + 3.2 * barb, z0),
    ]);
    arm | Sdf::extrude(catch, Axis::X, at.x - 0.5 * width, at.x + 0.5 * width)
}

#[derive(Clone, Copy, Debug)]
pub struct Lid {
    pub resin: Resin,
    pub width: f32,
    pub depth: f32,
    pub thickness: f32,
    pub corner: f32,
    pub edge: f32,
    pub skirt: bool,
    pub box_wall: f32,
    pub skirt_height: f32,
    pub screws: bool,
    pub counterbore: bool,
    pub screw_hole: f32,
    pub grip: bool,
}

impl Lid {
    pub fn sample(rng: &mut Rng) -> Self {
        let resin = Resin::housing(rng);
        let width = rng.log_range(&(50.0..180.0)) * MM;
        let depth = (width * rng.range(&(0.45..1.0))).max(35.0 * MM);
        let thickness = (width * rng.range(&(0.012..0.02))).clamp(1.6 * MM, 3.5 * MM);
        let corner = rng.range(&(0.04..0.2)) * depth + thickness;
        let edge = rng.range(&(0.2..0.45)) * thickness;
        let box_wall = rng.range(&(1.5..3.0)) * MM + 0.3 * MM;
        let skirt_height = rng.range(&(3.0..8.0)) * MM;
        let skirt = rng.chance(0.7);
        let screws = rng.chance(0.6);
        let screw_hole = 2.0 * rng.range(&(1.6..2.2)) * MM;
        let counterbore = rng.chance(0.5) && thickness > 2.4 * MM;
        let grip = rng.chance(0.35);
        Self { resin, width, depth, thickness, corner, edge, skirt, box_wall, skirt_height, screws, counterbore, screw_hole, grip }
    }

    pub fn screw_holes(&self) -> [Vec3; 4] {
        let (t, hole) = (self.thickness, 0.5 * self.screw_hole);
        let inset = (self.box_wall + 0.8 * t + hole + 2.5 * MM).max(0.35 * self.corner + hole + 2.0 * MM);
        [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)]
            .map(|(sx, sz)| Vec3::new(sx * (0.5 * self.width - inset), t, sz * (0.5 * self.depth - inset)))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let Lid { resin, width: w, depth: d, thickness: t, corner, edge, box_wall: wall, skirt_height: skirt_h, skirt, screws, .. } = *self;
        let size = Vec2::new(w, d);
        let mut sdf = plate(size, corner, edge, t);
        let fillet = 0.35 * t;
        let skirt_t = 0.8 * t;
        let mut under: Vec<Sdf> = Vec::new();
        if skirt {
            let ring = Sdf2::rect(Vec2::ZERO, size - 2.0 * wall, corner - wall).subtract(Sdf2::rect(
                Vec2::ZERO,
                size - 2.0 * (wall + skirt_t),
                (corner - wall - skirt_t).max(0.5 * MM),
            ));
            under.push(Sdf::extrude(ring, Axis::Y, -skirt_h, 0.5 * t));
        }
        let inner = 0.5 * size - Vec2::splat(wall + skirt_t);
        let rib_t = 0.6 * t;
        let rib_h = rng.range(&(0.4..0.9)) * skirt_h;
        let (nx, nz) = (rng.below(4) as u32, rng.below(3) as u32);
        for k in 0..nx {
            let x = (k as f32 + 1.0) / (nx + 1) as f32 * 2.0 * inner.x - inner.x;
            under.push(Sdf::cuboid(
                Vec3::new(x - 0.5 * rib_t, -rib_h, -inner.y - 0.3 * MM),
                Vec3::new(x + 0.5 * rib_t, 0.5 * t, inner.y + 0.3 * MM),
            ));
        }
        for k in 0..nz {
            let z = (k as f32 + 1.0) / (nz + 1) as f32 * 2.0 * inner.y - inner.y;
            under.push(Sdf::cuboid(
                Vec3::new(-inner.x - 0.3 * MM, -rib_h, z - 0.5 * rib_t),
                Vec3::new(inner.x + 0.3 * MM, 0.5 * t, z + 0.5 * rib_t),
            ));
        }
        let mut cuts: Vec<Sdf> = Vec::new();
        let hole = 0.5 * self.screw_hole;
        if screws {
            let counterbore = self.counterbore;
            let at = self.screw_holes()[0] - Vec3::Y * t;
            under.push(Sdf::cylinder(at - Vec3::Y * 2.0 * MM, at + Vec3::Y * 0.5 * t, hole + 1.5 * MM).mirror(Vec3::X).mirror(Vec3::Z));
            let mut cut = Sdf::cylinder(at - Vec3::Y * 3.0 * MM, at + Vec3::Y * (t + MM), hole);
            cut = if counterbore {
                cut | Sdf::cylinder(at + Vec3::Y * 0.45 * t, at + Vec3::Y * (t + MM), 1.8 * hole)
            } else {
                cut | Sdf::cone(at + Vec3::Y * (t - 0.8 * hole), at + Vec3::Y * (t + 0.01 * MM), hole, 1.8 * hole)
            };
            cuts.push(cut.mirror(Vec3::X).mirror(Vec3::Z));
        } else {
            let at = Vec3::new(0.25 * w, 0.5 * t, if skirt { 0.5 * d - wall - skirt_t - 0.4 * t } else { 0.5 * d - wall - 0.4 * t });
            under.push(
                snap_leg(at, skirt_h + rng.range(&(3.0..6.0)) * MM, rng.range(&(6.0..10.0)) * MM, 0.8 * t, 0.7 * t)
                    .mirror(Vec3::X)
                    .mirror(Vec3::Z),
            );
        }
        sdf = sdf.smooth_union(Sdf::union_all(under), fillet);
        let grip = self.grip;
        if grip {
            let r = rng.range(&(10.0..16.0)) * MM;
            let depth = 0.45 * t;
            cuts.push(Sdf::sphere(Vec3::new(0.0, t + r - depth, 0.5 * d - rng.range(&(5.0..9.0)) * MM), r));
        } else if rng.chance(0.4) {
            let pad = Sdf2::rect(Vec2::ZERO, size * Vec2::new(rng.range(&(0.3..0.6)), rng.range(&(0.25..0.5))), 1.5 * MM);
            if rng.chance(0.5) {
                sdf = sdf | Sdf::extrude(pad, Axis::Y, 0.5 * t, t + 0.3 * MM);
            } else {
                cuts.push(Sdf::extrude(pad, Axis::Y, t - 0.3 * MM, t + MM));
            }
        }
        let pin = rng.range(&(3.0..5.0)) * MM;
        for i in 0..=nx {
            for j in 0..=nz {
                let c = Vec2::new((2.0 * i as f32 + 1.0) / (nx + 1) as f32 - 1.0, (2.0 * j as f32 + 1.0) / (nz + 1) as f32 - 1.0)
                    * inner
                    * 0.85;
                cuts.push(ejector_mark(Vec3::new(c.x, 0.0, c.y), Vec3::NEG_Y, pin, 0.15 * MM));
            }
        }
        sdf = sdf - Sdf::union_all(cuts);
        let mut part = Part::new(
            "molded_lid",
            format!("lid {:.0}×{:.0}, {}, {}", w / MM, d / MM, if screws { "screwed" } else { "snap-fit" }, resin.designation()),
        );
        let top = part.material(resin.textured(rng));
        let below = part.material(resin.polished(rng));
        let outline = Sdf2::rect(Vec2::ZERO, size - Vec2::splat(2.0 * edge), corner);
        add_split(&mut part, &sdf, w, t, top, below, |c| c.y < 0.5 * t && outline.eval(Vec2::new(c.x, c.z)) < 0.0);
        part.add(below, &gate_vestige(Vec3::new(0.0, 0.0, 0.0), Vec3::NEG_Y, 2.0 * MM, 0.3 * MM));
        part.hulls(sdf.hulls(10));
        part.symmetry(if grip { Symmetry::none() } else { Symmetry::cyclic(Vec3::Y, 2) });
        part
    }
}

pub fn lid(rng: &mut Rng) -> Part {
    Lid::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug)]
pub struct BatteryCover {
    pub resin: Resin,
    pub width: f32,
    pub depth: f32,
    pub thickness: f32,
    pub corner: f32,
    pub rails: bool,
}

impl BatteryCover {
    pub fn sample(rng: &mut Rng) -> Self {
        let resin = Resin { color: super::Color::mostly(rng, 0.5, "black", Vec3::splat(0.025)), ..Resin::housing(rng) };
        let width = rng.range(&(30.0..90.0)) * MM;
        let depth = (width * rng.range(&(0.5..0.9))).clamp(20.0 * MM, 60.0 * MM);
        let thickness = rng.range(&(1.2..1.8)) * MM;
        let corner = rng.range(&(1.5..6.0)) * MM;
        let rails = rng.chance(0.5);
        Self { resin, width, depth, thickness, corner, rails }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let BatteryCover { resin, width: w, depth: d, thickness: t, corner, rails } = *self;
        let mut sdf = plate(Vec2::new(w, d), corner, 0.4 * t, t);
        let (tongue_w, tongue_l) = (rng.range(&(0.25..0.45)) * d, rng.range(&(0.2..0.35)) * w);
        let reach = rng.range(&(2.0..4.0)) * MM;
        let x1 = 0.5 * w + reach;
        sdf = sdf
            | Sdf::extrude(
                Sdf2::rect(Vec2::new(0.5 * w + 0.5 * reach - 1.0 * MM, 0.0), Vec2::new(reach + 2.0 * MM, tongue_w), 1.0 * MM),
                Axis::Y,
                0.0,
                t,
            );
        let slit = |z: f32| Sdf::cuboid(Vec3::new(0.5 * w - tongue_l, -MM, z - 0.3 * MM), Vec3::new(w, t + MM, z + 0.3 * MM));
        sdf = sdf - (slit(0.5 * tongue_w + 0.3 * MM) | slit(-0.5 * tongue_w - 0.3 * MM));
        let ridge = Sdf::capsule(Vec3::new(x1 - 1.8 * MM, t, -0.4 * tongue_w), Vec3::new(x1 - 1.8 * MM, t, 0.4 * tongue_w), 0.8 * MM);
        let hook = Sdf::extrude(
            Sdf2::polygon(&[
                Vec2::new(x1 - 3.0 * MM, 0.1 * MM),
                Vec2::new(x1 - 0.6 * MM, 0.1 * MM),
                Vec2::new(x1 - 0.6 * MM, -1.6 * MM),
                Vec2::new(x1 - 1.6 * MM, -1.6 * MM),
            ]),
            Axis::Z,
            -0.4 * tongue_w,
            0.4 * tongue_w,
        );
        sdf = sdf | ridge | hook;
        let tab = Sdf::rounded_box(
            Vec3::new(-0.5 * w - 0.8 * MM, 0.35 * t, 0.28 * d),
            Vec3::new(5.0 * MM, 0.7 * t, rng.range(&(4.0..8.0)) * MM),
            0.25 * t,
        );
        sdf = sdf | tab.mirror(Vec3::Z);
        if rails {
            let rail = Sdf::extrude(
                Sdf2::polygon(
                    &[
                        Vec2::new(0.5 * d - 1.6 * MM, 0.2 * MM),
                        Vec2::new(0.5 * d - 0.6 * MM, 0.2 * MM),
                        Vec2::new(0.5 * d - 0.6 * MM, -2.2 * MM),
                        Vec2::new(0.5 * d + 0.3 * MM, -2.2 * MM),
                        Vec2::new(0.5 * d + 0.3 * MM, -3.0 * MM),
                        Vec2::new(0.5 * d - 1.6 * MM, -3.0 * MM),
                    ]
                    .map(|p| Vec2::new(p.y, p.x)),
                ),
                Axis::X,
                -0.5 * w + 3.0 * MM,
                0.5 * w - tongue_l - 2.0 * MM,
            );
            sdf = sdf | rail.mirror(Vec3::Z);
        }
        let ridges = rng.count(&(3..7));
        let ridge = Sdf::capsule(
            Vec3::new(0.5 * w - tongue_l - 3.0 * MM, t - 0.15 * MM, -0.3 * d),
            Vec3::new(0.5 * w - tongue_l - 3.0 * MM, t - 0.15 * MM, 0.3 * d),
            0.45 * MM,
        );
        sdf = sdf | ridge.repeat(Vec3::NEG_X * 1.6 * MM, ridges);
        let mut part = Part::new("battery_cover", format!("battery cover {:.0}×{:.0}, {}", w / MM, d / MM, resin.designation()));
        let top = part.material(resin.textured(rng));
        let below = part.material(resin.polished(rng));
        add_split(&mut part, &sdf, w, t, top, below, |c| c.y < 0.5 * t);
        let a = rng.range(&(0.12..0.2)) * d;
        let arrow = [
            Vec2::new(-a, -0.18 * a),
            Vec2::new(0.2 * a, -0.18 * a),
            Vec2::new(0.2 * a, -0.5 * a),
            Vec2::new(a, 0.0),
            Vec2::new(0.2 * a, 0.5 * a),
            Vec2::new(0.2 * a, 0.18 * a),
            Vec2::new(-a, 0.18 * a),
        ];
        let flat = glam::Affine3A::from_translation(Vec3::new(-0.1 * w, t, 0.0)) * crate::mesh::LAY_FLAT;
        part.add(top, &crate::mesh::prism(&arrow, &[], -0.3 * MM, 0.25 * MM, 0.08 * MM).transformed(flat));
        part.hulls(sdf.hulls(6));
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn battery_cover(rng: &mut Rng) -> Part {
    BatteryCover::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug)]
pub struct Bezel {
    pub resin: Resin,
    pub round: bool,
    pub width: f32,
    pub depth: f32,
    pub border: f32,
    pub face: f32,
    pub wall: f32,
    pub corner: f32,
    pub inset: f32,
    pub skirt_height: f32,
    pub legs: u32,
    pub side_legs: bool,
    pub gloss: bool,
}

impl Bezel {
    pub fn sample(rng: &mut Rng) -> Self {
        let resin = Resin::housing(rng);
        let round = rng.chance(0.3);
        let width = rng.log_range(&(30.0..120.0)) * MM;
        let depth = if round { width } else { (width * rng.range(&(0.5..1.0))).max(24.0 * MM) };
        let border = rng.range(&(0.08..0.18)) * depth.min(width) + 2.0 * MM;
        let face = rng.range(&(2.0..4.5)) * MM;
        let wall = rng.range(&(1.5..2.5)) * MM;
        let corner = if round { 0.5 * width } else { rng.range(&(0.05..0.2)) * depth + MM };
        let inset = rng.range(&(0.3..0.6)) * border;
        let skirt_height = rng.range(&(4.0..10.0)) * MM;
        let legs = if round { *rng.choose(&[3u32, 4]) } else { 4 };
        let side_legs = !round && rng.chance(0.5);
        let gloss = !resin.filled && !resin.color.translucent && rng.chance(0.3);
        Self { resin, round, width, depth, border, face, wall, corner, inset, skirt_height, legs, side_legs, gloss }
    }

    pub fn window(&self) -> Vec2 {
        Vec2::new(self.width, self.depth) - Vec2::splat(2.0 * self.border)
    }

    pub fn cutout(&self) -> Vec2 {
        Vec2::new(self.width, self.depth) - Vec2::splat(2.0 * self.inset)
    }

    pub fn panel_thickness(&self) -> f32 {
        self.skirt_height + 4.0 * MM - 2.24 * self.wall
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let Bezel { resin, round, width: w, depth: d, border, face: f, wall: t, corner, inset, skirt_height: skirt_h, legs, gloss, .. } =
            *self;
        let chamfer = rng.range(&(0.3..0.7)) * f;
        let window = self.window();
        let wcorner = if round { 0.5 * window.x } else { (corner - border).max(0.5 * MM) };
        let face = plate(Vec2::new(w, d), corner, rng.range(&(0.3..0.45)) * f, f);
        let outer = self.cutout();
        let ring = Sdf2::rect(Vec2::ZERO, outer, (corner - inset).max(0.5 * MM)).subtract(Sdf2::rect(
            Vec2::ZERO,
            outer - Vec2::splat(2.0 * t),
            (corner - inset - t).max(0.3 * MM),
        ));
        let mut sdf = face.smooth_union(Sdf::extrude(ring, Axis::Y, -skirt_h, 0.5 * f), 0.4 * t);
        let leg_w = rng.range(&(5.0..9.0)) * MM;
        if round {
            let leg = snap_leg(Vec3::new(0.0, 0.0, 0.5 * outer.y - 0.5 * t), skirt_h + 4.0 * MM, leg_w, t, 0.7 * t);
            sdf = sdf | leg.rotate(Quat::from_rotation_y(-std::f32::consts::FRAC_PI_2)).polar(legs);
        } else {
            let leg = snap_leg(Vec3::new(0.0, 0.0, 0.5 * outer.y - 0.5 * t), skirt_h + 4.0 * MM, leg_w, t, 0.7 * t);
            sdf = sdf | leg.mirror(Vec3::Z);
            if self.side_legs {
                let side = snap_leg(Vec3::new(0.0, 0.0, 0.5 * outer.x - 0.5 * t), skirt_h + 4.0 * MM, leg_w, t, 0.7 * t);
                sdf = sdf | side.rotate(Quat::from_rotation_y(-std::f32::consts::FRAC_PI_2)).mirror(Vec3::X);
            }
        }
        let opening = Sdf2::rect(Vec2::ZERO, window, wcorner);
        let bevel = Sdf::extrude_drafted(
            Sdf2::rect(Vec2::ZERO, window + Vec2::splat(2.0 * chamfer + 0.02 * MM), wcorner + chamfer),
            Axis::Y,
            f + 0.01 * MM,
            f - chamfer - 0.01 * MM,
            std::f32::consts::FRAC_PI_4,
        );
        sdf = sdf - (Sdf::extrude(opening, Axis::Y, -skirt_h - MM, f + MM) | bevel);
        let mut part = Part::new(
            "bezel",
            format!(
                "{} bezel {:.0}×{:.0}{}, {}",
                if round { "round" } else { "rectangular" },
                w / MM,
                d / MM,
                if gloss { ", high gloss" } else { "" },
                resin.designation()
            ),
        );
        let front = part.material(if gloss { resin.polished(rng).clearcoat(1.0, 0.05) } else { resin.textured(rng) });
        let back = part.material(resin.polished(rng));
        add_split(&mut part, &sdf, w, t, front, back, |c| c.y < 0.3 * f);
        part.hulls(sdf.hulls(10));
        part.symmetry(if round { Symmetry::cyclic(Vec3::Y, legs) } else { Symmetry::cyclic(Vec3::Y, 2) });
        part
    }
}

pub fn bezel(rng: &mut Rng) -> Part {
    Bezel::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug)]
pub struct VentGrille {
    pub resin: Resin,
    pub fan: bool,
    pub width: f32,
    pub depth: f32,
    pub border: f32,
    pub frame: f32,
    pub slat: f32,
    pub corner: f32,
    pub louvers: bool,
    pub pitch: f32,
    pub screws: bool,
    pub screw_hole: f32,
}

impl VentGrille {
    pub fn sample(rng: &mut Rng) -> Self {
        let resin = Resin { color: super::Color::mostly(rng, 0.4, "RAL 7035", Vec3::new(0.62, 0.64, 0.62)), ..Resin::housing(rng) };
        let fan = rng.chance(0.4);
        let width = if fan { *rng.choose(&[92.0f32, 120.0, 148.0, 204.0]) * MM } else { rng.log_range(&(60.0..200.0)) * MM };
        let depth = if fan { width } else { (width * rng.range(&(0.4..0.8))).max(35.0 * MM) };
        let border = rng.range(&(0.07..0.12)) * depth.min(width) + 2.0 * MM;
        let frame = rng.range(&(3.0..6.0)) * MM;
        let slat = rng.range(&(1.4..2.2)) * MM;
        let corner = rng.range(&(1.5..6.0)) * MM;
        let louvers = rng.chance(0.6);
        let pitch = rng.range(&(4.0..8.0)) * MM;
        let screws = fan || rng.chance(0.4);
        let screw_hole = 2.0 * rng.range(&(2.2..2.7)) * MM;
        Self { resin, fan, width, depth, border, frame, slat, corner, louvers, pitch, screws, screw_hole }
    }

    pub fn for_fan(width: f32, rng: &mut Rng) -> Self {
        let s = Self::sample(rng);
        let border = rng.range(&(0.07..0.12)) * width + 2.0 * MM;
        Self { fan: true, width, depth: width, border, screws: true, ..s }
    }

    pub fn field(&self) -> Vec2 {
        Vec2::new(self.width, self.depth) - Vec2::splat(2.0 * self.border)
    }

    pub fn screw_holes(&self) -> [Vec3; 4] {
        let (x, z) = (0.5 * (self.width - self.border), 0.5 * (self.depth - self.border));
        [Vec3::new(x, 0.0, z), Vec3::new(-x, 0.0, z), Vec3::new(-x, 0.0, -z), Vec3::new(x, 0.0, -z)]
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let VentGrille { resin, fan, width: w, depth: d, border, frame: f, slat: t, corner, louvers, pitch, screws, .. } = *self;
        let field = Vec2::new(w, d) - Vec2::splat(2.0 * border);
        let mut sdf =
            plate(Vec2::new(w, d), corner, 0.4 * f, f) - Sdf::extrude(Sdf2::rect(Vec2::ZERO, field, 1.0 * MM), Axis::Y, -MM, f + MM);
        let n = ((field.y / pitch).floor() as u32).max(1);
        let z0 = -0.5 * (n - 1) as f32 * pitch;
        let mut grid = if louvers {
            let angle = rng.range(&(35.0f32..50.0)).to_radians();
            let width = (pitch / angle.cos()).min(f / angle.sin()) * 1.05;
            let slat = Sdf::rounded_box(Vec3::ZERO, Vec3::new(field.x + 2.0 * MM, t, width), 0.4 * t).rotate(Quat::from_rotation_x(angle));
            slat.translate(Vec3::new(0.0, 0.5 * f, z0)).repeat(Vec3::Z * pitch, n)
        } else {
            let bar = Sdf::cuboid(Vec3::new(-0.5 * field.x - MM, 0.0, -0.5 * t), Vec3::new(0.5 * field.x + MM, f, 0.5 * t));
            bar.translate(Vec3::Z * (z0 + 0.5 * pitch)).repeat(Vec3::Z * pitch, n.saturating_sub(1).max(1))
                | Sdf::cuboid(Vec3::new(-0.6 * t, 0.0, -0.5 * field.y - MM), Vec3::new(0.6 * t, f, 0.5 * field.y + MM))
        };
        grid = grid
            & Sdf::cuboid(
                Vec3::new(-0.5 * field.x - 0.5 * MM, 0.0, -0.5 * field.y - 0.5 * MM),
                Vec3::new(0.5 * field.x + 0.5 * MM, f, 0.5 * field.y + 0.5 * MM),
            );
        sdf = sdf | grid;
        if screws {
            let hole = 0.5 * self.screw_hole;
            let at = self.screw_holes()[0];
            let cut = Sdf::cylinder(at - Vec3::Y * MM, at + Vec3::Y * (f + MM), hole)
                | Sdf::cylinder(at + Vec3::Y * 0.5 * f, at + Vec3::Y * (f + MM), 2.0 * hole);
            sdf = sdf - cut.mirror(Vec3::X).mirror(Vec3::Z);
        } else {
            let leg = snap_leg(Vec3::new(0.25 * w, 0.0, 0.5 * d - border + 0.5 * t), rng.range(&(6.0..10.0)) * MM, 8.0 * MM, t, 0.7 * t);
            sdf = sdf | leg.mirror(Vec3::X).mirror(Vec3::Z);
        }
        let mut part = Part::new(
            "vent_grille",
            format!(
                "{} {:.0}×{:.0}, {}, {}",
                if fan { "fan grille" } else { "vent grille" },
                w / MM,
                d / MM,
                if louvers { "louvered" } else { "slotted" },
                resin.designation()
            ),
        );
        let front = part.material(resin.textured(rng));
        let back = part.material(resin.polished(rng));
        add_split(&mut part, &sdf, w, t, front, back, |c| c.y < 0.3 * f);
        part.hulls(vec![crate::hull::cuboid(Vec3::new(-0.5 * w, 0.0, -0.5 * d), Vec3::new(0.5 * w, f, 0.5 * d))]);
        if !screws {
            part.hulls(sdf.hulls(12).into_iter().filter(|h| h.iter().any(|p| p.y < -0.5 * MM)));
        }
        part.symmetry(if louvers { Symmetry::none() } else { Symmetry::cyclic(Vec3::Y, 2) });
        part
    }
}

pub fn vent_grille(rng: &mut Rng) -> Part {
    VentGrille::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug)]
pub struct InstallationBox {
    pub resin: Resin,
    pub gangs: u32,
    pub wall: f32,
    pub depth: f32,
    pub draft: f32,
    pub entry: f32,
    pub entries: u32,
    pub knockouts: u32,
}

impl InstallationBox {
    pub const INSIDE: f32 = 60.0 * MM;
    pub const PITCH: f32 = 71.0 * MM;
    pub const SCREWS: f32 = 60.0 * MM;

    pub fn sample(rng: &mut Rng) -> Self {
        let color = *rng.choose(&[
            super::Color { name: "orange", rgb: Vec3::new(0.75, 0.3, 0.05), translucent: false },
            super::Color { name: "RAL 7035", rgb: Vec3::new(0.62, 0.64, 0.62), translucent: false },
            super::Color { name: "blue", rgb: Vec3::new(0.05, 0.2, 0.55), translucent: false },
            super::Color { name: "green", rgb: Vec3::new(0.1, 0.4, 0.15), translucent: false },
            super::Color { name: "red", rgb: Vec3::new(0.55, 0.06, 0.04), translucent: false },
        ]);
        let resin = Resin { name: rng.choose(&["PP", "PE", "PC"]), color, filled: false };
        let gangs = if rng.chance(0.3) { 2 } else { 1 };
        let wall = rng.range(&(1.4..2.0)) * MM;
        let depth = *rng.choose(&[40.0f32, 47.0, 61.0]) * MM;
        let draft = rng.range(&(0.5f32..1.2)).to_radians();
        let entry = *rng.choose(&[10.5f32, 13.0]) * MM;
        let entries = *rng.choose(&[2u32, 4]);
        let knockouts = rng.count(&(1..3));
        Self { resin, gangs, wall, depth, draft, entry, entries, knockouts }
    }

    pub fn centers(&self) -> Vec<f32> {
        (0..self.gangs).map(|k| (k as f32 - 0.5 * (self.gangs - 1) as f32) * Self::PITCH).collect()
    }

    pub fn device_screws(&self) -> Vec<Vec3> {
        self.centers()
            .into_iter()
            .flat_map(|x| [-1.0f32, 1.0].map(|s| Vec3::new(x + s * 0.5 * Self::SCREWS, self.depth - 2.0 * MM, 0.0)))
            .collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let InstallationBox { resin, gangs, wall: t, depth, draft, entry, entries, knockouts: rings } = *self;
        let r = 0.5 * Self::INSIDE + t;
        let pitch = Self::PITCH;
        let centers = self.centers();
        let edge = 2.0 * t;
        let body =
            Sdf::union_all(centers.iter().map(|&x| {
                Sdf::extrude_drafted(Sdf2::circle(Vec2::new(x, 0.0), r - edge), Axis::Y, depth + edge, edge, draft).offset(edge)
            }));
        let body = if gangs == 2 {
            body | Sdf::extrude(Sdf2::rect(Vec2::ZERO, Vec2::new(pitch, 2.0 * r * 0.75), MM), Axis::Y, edge, depth + edge)
        } else {
            body
        };
        let cavity = body.clone().offset(-t);
        let mut sdf = body.clone().shell(t) - Sdf::half_space(Vec3::NEG_Y, -depth);
        let mut bosses = Vec::new();
        let mut holes = Vec::new();
        for &x in &centers {
            for s in [-1.0f32, 1.0] {
                let at = Vec3::new(x + s * 0.5 * Self::SCREWS, t, 0.0);
                bosses.push(Sdf::cylinder(at, at + Vec3::Y * (depth - t - 2.0 * MM), 3.2 * MM));
                holes.push(Sdf::cylinder(at + Vec3::Y * 8.0 * MM, at + Vec3::Y * depth, 1.25 * MM));
            }
        }
        sdf = sdf.smooth_union(Sdf::union_all(bosses) & body.clone().offset(-0.4 * t), 0.4 * t) - Sdf::union_all(holes);
        let y = 0.45 * depth;
        let stub_len = rng.range(&(1.5..3.0)) * MM;
        let mut stubs = Vec::new();
        let mut recesses = Vec::new();
        for (k, &x) in centers.iter().enumerate() {
            for e in 0..entries {
                let a = std::f32::consts::FRAC_PI_4 + std::f32::consts::TAU * e as f32 / entries as f32;
                let dir = Vec3::new(a.cos(), 0.0, a.sin());
                if gangs == 2 && dir.x * (k as f32 - 0.5) < 0.0 {
                    continue;
                }
                let c = Vec3::new(x, y, 0.0) + dir * (r - t);
                stubs.push(Sdf::cylinder(c, c + dir * (t + stub_len), entry + 1.5 * MM));
                recesses.push(Sdf::cylinder(c + dir * (t + 0.6 * MM), c + dir * (t + stub_len + MM), entry));
            }
        }
        sdf = sdf.smooth_union(Sdf::union_all(stubs), 0.5 * t) - Sdf::union_all(recesses);
        let mut grooves = Vec::new();
        for &x in &centers {
            for k in 0..rings {
                let rr = (8.0 + 5.0 * k as f32) * MM;
                grooves.push(Sdf::torus(Vec3::new(x, t, 0.0), Vec3::Y, rr, 0.5 * t));
            }
        }
        sdf = sdf - Sdf::union_all(grooves);
        let mut part = Part::new(
            "installation_box",
            format!("installation box {}{} mm deep, {}", if gangs == 2 { "two-gang, " } else { "" }, depth / MM, resin.designation()),
        );
        let outer = part.material(resin.textured(rng));
        let inner = part.material(resin.polished(rng));
        add_split(&mut part, &sdf, r * 2.0 * gangs as f32, t, outer, inner, |c| cavity.eval(c) < 0.1 * MM);
        part.hulls(sdf.hulls(12));
        part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
        part
    }
}

pub fn installation_box(rng: &mut Rng) -> Part {
    InstallationBox::sample(rng).build(rng)
}
