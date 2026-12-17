use std::f32::consts::PI;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::{Material, Rng, Symmetry};

use super::grip::{Grip, GripStock, Mount};
use super::metal::{self, Plating};
use super::shape::{Curve, Ease, Layout, SMOOTH_CREASE, Surface, body_rows, extend_span, hulls_of, path_rows, pillow, rounded_end, skin};
use crate::finish::{self, Grain};
use crate::metric::MM;
use crate::{Part, hull, mesh};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TurnerStyle {
    SlottedSteel,
    Fish,
    Offset,
    Nylon,
    SiliconeHead,
    WoodSpatula,
    Slice,
}

impl TurnerStyle {
    fn name(self) -> &'static str {
        match self {
            Self::SlottedSteel => "Slotted turner",
            Self::Fish => "Fish turner",
            Self::Offset => "Offset spatula",
            Self::Nylon => "Nylon turner",
            Self::SiliconeHead => "Silicone turner",
            Self::WoodSpatula => "Wooden spatula",
            Self::Slice => "Fish slice",
        }
    }
}

#[derive(Clone, Debug)]
pub struct Turner {
    pub style: TurnerStyle,
    pub blade: Vec3,
    pub taper: f32,
    pub slant: f32,
    pub slots: u32,
    pub slot_width: f32,
    pub handle: f32,
    pub neck: f32,
    pub rise: f32,
    pub grip: Option<Grip>,
    pub round_handle: bool,
    pub corner: f32,
}

impl Turner {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = rng.weighted(&[
            (TurnerStyle::SlottedSteel, 3.0),
            (TurnerStyle::Fish, 2.5),
            (TurnerStyle::Offset, 2.0),
            (TurnerStyle::Nylon, 2.0),
            (TurnerStyle::SiliconeHead, 1.5),
            (TurnerStyle::WoodSpatula, 2.0),
            (TurnerStyle::Slice, 1.2),
        ]);
        let (lb, wb, th) = match style {
            TurnerStyle::Fish => (rng.range(&(140.0..215.0)), rng.range(&(68.0..105.0)), rng.range(&(0.9..1.4))),
            TurnerStyle::Offset => (rng.range(&(100.0..180.0)), rng.range(&(30.0..105.0)), rng.range(&(0.9..1.4))),
            TurnerStyle::SlottedSteel => (rng.range(&(90.0..135.0)), rng.range(&(70.0..100.0)), rng.range(&(1.0..1.6))),
            TurnerStyle::Nylon => (rng.range(&(90.0..135.0)), rng.range(&(72.0..105.0)), rng.range(&(2.8..4.5))),
            TurnerStyle::SiliconeHead => (rng.range(&(80.0..120.0)), rng.range(&(55.0..90.0)), rng.range(&(5.0..8.0))),
            TurnerStyle::WoodSpatula => (rng.range(&(70.0..110.0)), rng.range(&(45.0..75.0)), rng.range(&(5.0..9.0))),
            TurnerStyle::Slice => (rng.range(&(110.0..155.0)), rng.range(&(55.0..90.0)), rng.range(&(0.8..1.3))),
        };
        let slots = match style {
            TurnerStyle::SlottedSteel | TurnerStyle::Nylon => *rng.choose(&[3, 4, 5, 6]),
            TurnerStyle::Fish => *rng.choose(&[4, 5, 6, 7, 8]),
            TurnerStyle::Offset | TurnerStyle::SiliconeHead | TurnerStyle::WoodSpatula | TurnerStyle::Slice => *rng.choose(&[0, 0, 3]),
        };
        let handle = rng.range(&(125.0..180.0)) * MM;
        let round_handle =
            style == TurnerStyle::SiliconeHead || (matches!(style, TurnerStyle::SlottedSteel | TurnerStyle::Fish) && rng.chance(0.35));
        let grip =
            if matches!(style, TurnerStyle::SlottedSteel | TurnerStyle::Fish | TurnerStyle::Offset | TurnerStyle::Slice) && !round_handle {
                let (stock, mount) = if style == TurnerStyle::Slice {
                    (*rng.choose(&[GripStock::Bone, GripStock::Ebony, GripStock::Horn]), Mount::Collar)
                } else {
                    (
                        *rng.choose(&[GripStock::Pakka, GripStock::Wood, GripStock::Wood, GripStock::Ebony, GripStock::Resin]),
                        Mount::Rivets(*rng.choose(&[2, 3])),
                    )
                };
                let (w, t) = (rng.range(&(20.0..29.0)) * MM, rng.range(&(12.0..18.0)) * MM);
                Some(Grip::sample(rng, stock, mount, handle, w, t))
            } else {
                None
            };
        Self {
            style,
            blade: Vec3::new(lb, wb, th) * MM,
            taper: rng.range(&(0.45..0.75)),
            slant: if rng.chance(0.3) { rng.range(&(0.05..0.22)) } else { 0.0 },
            slots,
            slot_width: rng.range(&(3.0..5.5)) * MM,
            handle,
            neck: rng.range(&(35.0..65.0)) * MM,
            rise: rng.range(&(18.0..34.0)) * MM,
            grip,
            round_handle,
            corner: rng.range(&(4.0..14.0)) * MM,
        }
    }

    fn outline(&self) -> Vec<Vec2> {
        let (bl, bw) = (self.blade.x, self.blade.y);
        let tip_z = self.slant * bw;
        match self.style {
            TurnerStyle::Slice => mesh::densify(
                &mesh::rounded(
                    &[
                        Vec2::new(0.0, 0.0),
                        Vec2::new(0.2 * bl, -0.46 * bw),
                        Vec2::new(bl, -0.1 * bw + tip_z),
                        Vec2::new(0.2 * bl, 0.52 * bw),
                    ],
                    &[
                        mesh::Corner::Fillet(6.0 * MM),
                        mesh::Corner::Fillet(0.25 * bl),
                        mesh::Corner::Fillet(10.0 * MM),
                        mesh::Corner::Fillet(0.25 * bl),
                    ],
                    true,
                ),
                4.0 * MM,
                true,
            ),
            _ => {
                let back = self.taper * 0.5 * bw;
                let front = 0.5 * bw;
                mesh::rounded(
                    &[Vec2::new(0.0, -back), Vec2::new(bl, -front + tip_z), Vec2::new(bl, front), Vec2::new(0.0, back)],
                    &[
                        mesh::Corner::Fillet(self.corner),
                        mesh::Corner::Fillet(self.corner.min(0.25 * bw)),
                        mesh::Corner::Fillet(self.corner.min(0.25 * bw)),
                        mesh::Corner::Fillet(self.corner),
                    ],
                    true,
                )
            }
        }
    }

    fn holes(&self) -> Vec<Vec<Vec2>> {
        let (bl, bw) = (self.blade.x, self.blade.y);
        if self.style == TurnerStyle::Slice {
            return piercing(bl, bw);
        }
        if self.slots == 0 {
            return Vec::new();
        }
        let n = self.slots as f32;
        let fan = if self.style == TurnerStyle::Fish { 0.14 } else { 0.05 };
        (0..self.slots)
            .map(|k| {
                let z = (k as f32 - 0.5 * (n - 1.0)) * 0.72 * bw / n;
                let (near, far) = (0.28 * bl, 0.9 * bl);
                mesh::slot(Vec2::new(near, z * (1.0 - fan)), Vec2::new(far, z * (1.0 + fan)), 0.5 * self.slot_width, 8)
            })
            .collect()
    }

    fn shank_path(&self) -> Vec<Vec3> {
        let (t, rise, neck) = (self.blade.z, self.rise, self.neck);
        let pts = [
            Vec2::new(12.0 * MM, 0.5 * t),
            Vec2::new(-0.35 * neck, 0.5 * t),
            Vec2::new(-neck, rise),
            Vec2::new(-neck - self.handle, rise + 0.02 * self.handle),
        ];
        let corners = [mesh::Corner::Sharp, mesh::Corner::Fillet(0.5 * neck), mesh::Corner::Fillet(0.7 * neck), mesh::Corner::Sharp];
        mesh::densify(&mesh::rounded(&pts, &corners, false), 2.0 * MM, false).into_iter().map(|p| p.extend(0.0)).collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (name, blade_mat, handle_mat) = self.materials(rng);
        let mut part =
            Part::new("turner", format!("{} blade {:.0}x{:.0} mm, {name}", self.style.name(), self.blade.x / MM, self.blade.y / MM));
        let m = part.material(blade_mat.clone());
        if self.style == TurnerStyle::WoodSpatula {
            self.build_spatula(&mut part, m);
            part.symmetry(Symmetry::none());
            return part;
        }
        let t = self.blade.z;
        let chamfer = if matches!(self.style, TurnerStyle::Nylon | TurnerStyle::SiliconeHead) {
            (0.32 * t).min(1.2 * MM)
        } else {
            (0.3 * t).min(0.35 * MM)
        };
        let bl = self.blade.x;
        let thin_front = if matches!(self.style, TurnerStyle::Nylon | TurnerStyle::SiliconeHead) { 0.68 } else { 0.0 };
        let plate = mesh::plate(&self.outline(), &self.holes(), 0.0, t, chamfer)
            .deform(move |p| Vec3::new(p.x, p.y * (1.0 - thin_front * (p.x / bl).clamp(0.0, 1.0)), p.z));
        part.add_creased(m, &plate, 40.0);
        let outline = self.outline();
        let (lo, hi) = outline.iter().fold((Vec2::MAX, Vec2::MIN), |(lo, hi), p| (lo.min(*p), hi.max(*p)));
        part.hull(hull::cuboid(Vec3::new(lo.x, 0.0, -hi.y), Vec3::new(hi.x, t, -lo.y)));
        let path = self.shank_path();
        self.add_shank(&mut part, m, &path);
        self.add_handle(&mut part, m, handle_mat, &path, rng);
        part.symmetry(Symmetry::none());
        part
    }

    fn add_shank(&self, part: &mut Part, m: usize, path: &[Vec3]) {
        let n = path.len();
        let half = 0.5 * self.blade.y * 0.3;
        let width = Curve::new(&[(0.0, 1.0), (0.3, 0.7), (1.0, 0.4)]);
        let thick = 0.5 * self.blade.z.clamp(1.6 * MM, 3.0 * MM);
        let grip_start = n - 1;
        let shank_end = self.grip.map_or(grip_start, |_| path.iter().position(|p| p.x < -self.neck + 6.0 * MM).unwrap_or(n / 2));
        let rows = path_rows(&path[..=shank_end], Vec3::Z, |i| {
            let s = i as f32 / shank_end.max(1) as f32;
            pillow(half.max(6.0 * MM) * width.at(s), thick, 2.8, 20)
        });
        part.add_creased(m, &skin(&rows, true, true).outward(), SMOOTH_CREASE);
        part.hulls(hulls_of(&rows, 10));
    }

    fn add_handle(&self, part: &mut Part, m: usize, handle: Material, path: &[Vec3], rng: &mut Rng) {
        let last = *path.last().expect("path");
        match (&self.grip, self.style) {
            (Some(grip), _) => {
                let at = Affine3A::from_translation(last) * Affine3A::from_rotation_y(0.0);
                let mut sub = Part::new("turner", "grip".to_string());
                let metal_slot = sub.material(handle.clone());
                let stock = grip.stock.material(rng);
                grip.build(&mut sub, stock, metal_slot);
                sub.pieces[metal_slot].material = part.pieces[m].material.clone();
                part.append(&sub, at, 0);
            }
            _ => {
                let slot = part.material(handle);
                let start = path.iter().position(|p| p.x < -self.neck + 10.0 * MM).unwrap_or(0);
                let round = self.round_handle;
                let r = 8.0 * MM;
                let rows = path_rows(&path[start..], Vec3::Z, |i| {
                    let s = i as f32 / (path.len() - 1 - start) as f32;
                    let swell = 1.0 - ((s - 0.72) / 0.28).max(0.0).powi(2) * 0.25;
                    let tip = (1.0 - ((s - 0.965) / 0.035).max(0.0).powi(2)).max(0.08).sqrt();
                    if round {
                        pillow(r * swell * tip, r * swell * tip, 2.0, 24)
                    } else {
                        pillow(11.0 * MM * swell * tip, 7.5 * MM * swell * tip, 2.6, 24)
                    }
                });
                part.add_creased(slot, &skin(&rows, true, true).outward(), SMOOTH_CREASE);
                part.hulls(hulls_of(&rows, 14));
            }
        }
    }

    fn build_spatula(&self, part: &mut Part, m: usize) {
        let surface = SpatulaSurface { turner: self, total: self.blade.x + self.handle };
        let layout = Layout::new(21, 6, 0.3);
        let mut xs = Vec::new();
        let total = surface.total;
        extend_span(&mut xs, 0.0, 0.06 * total, 14, Ease::Start);
        extend_span(&mut xs, 0.06 * total, 0.94 * total, 90, Ease::Even);
        extend_span(&mut xs, 0.94 * total, total - 1e-5, 16, Ease::End);
        let rows = body_rows(&surface, &xs, &layout);
        part.add_creased(m, &skin(&rows, true, true).outward(), SMOOTH_CREASE);
        part.hulls(hulls_of(&rows, 14));
    }

    fn materials(&self, rng: &mut Rng) -> (String, Material, Material) {
        match self.style {
            TurnerStyle::Nylon => {
                let c = Vec3::splat(rng.range(&(0.02..0.05)));
                let m = finish::molded(rng, c);
                ("black nylon".to_string(), m.clone(), m)
            }
            TurnerStyle::SiliconeHead => {
                let c =
                    *rng.choose(&[Vec3::new(0.6, 0.05, 0.04), Vec3::new(0.05, 0.3, 0.32), Vec3::splat(0.03), Vec3::new(0.88, 0.5, 0.05)]);
                let blade = Material::plastic(c, rng.range(&(0.3..0.45))).sheen(Vec3::splat(0.08), 0.5);
                let steel = metal::plating(rng, Plating::SatinStainless, Grain::V);
                ("silicone head, steel shaft".to_string(), blade, steel)
            }
            TurnerStyle::WoodSpatula => {
                let (name, m) = metal::pale_wood(rng, Grain::V);
                (name.to_string(), m.clone(), m)
            }
            TurnerStyle::Slice => {
                let p = if rng.chance(0.6) { Plating::SilverPlate } else { Plating::AgedSilver };
                let steel = metal::plating(rng, p, Grain::V);
                (p.name().to_string(), steel.clone(), steel)
            }
            _ => {
                let p = if rng.chance(0.65) { Plating::SatinStainless } else { Plating::MirrorStainless };
                let steel = metal::plating(rng, p, Grain::U);
                (p.name().to_string(), steel.clone(), steel)
            }
        }
    }
}

fn piercing(bl: f32, bw: f32) -> Vec<Vec<Vec2>> {
    let mut holes = Vec::new();
    for row in 0..5 {
        for k in -3i32..=3 {
            let x = (0.3 + 0.12 * row as f32) * bl;
            let z = k as f32 * 0.09 * bw * (1.0 - 0.1 * row as f32);
            if k.abs() as f32 > 3.0 - row as f32 * 0.4 {
                continue;
            }
            holes.push(mesh::circle_at(Vec2::new(x, z), 1.6 * MM, 10));
        }
    }
    holes
}

pub fn turner(rng: &mut Rng) -> Part {
    Turner::sample(rng).build(rng)
}

struct SpatulaSurface<'a> {
    turner: &'a Turner,
    total: f32,
}

impl Surface for SpatulaSurface<'_> {
    fn half_width(&self, x: f32) -> f32 {
        let t = self.turner;
        let blade_start = self.total - t.blade.x;
        let plan = Curve::new(&[
            (0.0, 11.0 * MM),
            (0.45 * blade_start, 12.5 * MM),
            (blade_start - 0.25 * t.blade.x, 15.0 * MM),
            (blade_start + 0.4 * t.blade.x, 0.97 * t.blade.y),
            (self.total, t.blade.y),
        ]);
        0.5 * plan.at(x) * rounded_end(x, 12.0 * MM, 2.2).max(0.02) * rounded_end(self.total - x, 6.0 * MM, 3.0).max(0.05)
    }

    fn center(&self, x: f32) -> f32 {
        let t = self.turner;
        t.slant * t.blade.y * ((x - (self.total - t.blade.x)) / t.blade.x).clamp(0.0, 1.0)
    }

    fn mid(&self, x: f32, _z: f32) -> f32 {
        -5.0 * MM * ((x / self.total) * PI).sin()
    }

    fn thick(&self, x: f32, z: f32) -> f32 {
        let t = self.turner;
        let h = self.half_width(x).max(1e-5);
        let s = ((z - self.center(x)) / h).abs().min(1.0);
        let along = (x / self.total).min(1.0);
        let base = if along > 0.65 { t.blade.z * (1.0 - 0.55 * (along - 0.65) / 0.35) } else { t.blade.z.max(8.0 * MM) };
        base * (1.0 - 0.22 * s * s)
    }

    fn edge(&self, x: f32) -> f32 {
        (2.2 * MM).min(self.half_width(x))
    }
}
