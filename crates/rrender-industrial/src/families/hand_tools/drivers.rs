use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::{FinishLayer, Joint, Mask, Material, Rng, Symmetry};

use super::forging::rounded_extrude;
use super::{flat_bar, grip_color, slab};
use crate::families::handling::shapes::loft;
use crate::finish::{self, Grain};
use crate::mesh::{Shape, bezier, lerp};
use crate::metric::MM;
use crate::sdf::{Axis, Mesher, Sdf, Sdf2};
use crate::{Part, hull, mesh, text};

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Tip {
    Slotted(f32),
    Phillips(u32),
    Pozidriv(u32),
    Torx(u32),
    Hex(f32),
    Square(u32),
    Nut(f32),
}

impl Tip {
    pub fn order(self) -> u32 {
        match self {
            Self::Slotted(_) => 2,
            Self::Phillips(_) | Self::Pozidriv(_) | Self::Square(_) => 4,
            Self::Torx(_) | Self::Hex(_) | Self::Nut(_) => 6,
        }
    }

    fn name(self) -> String {
        match self {
            Self::Slotted(w) => format!("slotted {:.1} mm", w / MM),
            Self::Phillips(n) => format!("PH{n}"),
            Self::Pozidriv(n) => format!("PZ{n}"),
            Self::Torx(n) => format!("T{n}"),
            Self::Hex(af) => format!("hex {:.1} mm", af / MM),
            Self::Square(n) => format!("square R{n}"),
            Self::Nut(af) => format!("nut driver {:.1} mm", af / MM),
        }
    }

    fn short(self) -> String {
        match self {
            Self::Slotted(w) => format!("{:.1}", w / MM),
            Self::Hex(af) => format!("H{:.1}", af / MM),
            Self::Square(n) => format!("R{n}"),
            Self::Nut(af) => format!("{:.0}", af / MM),
            other => other.name(),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum DriverHandle {
    Fluted,
    TwoComponent,
    Wood,
    Stubby,
    Insulated,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HandleShape {
    pub belly: f32,
    pub waist: f32,
    pub dome: f32,
    pub neck: f32,
    pub flute_depth: f32,
    pub band: Vec2,
    pub rib_pitch: f32,
}

#[derive(Clone, Debug)]
pub struct Screwdriver {
    pub tip: Tip,
    pub form: DriverHandle,
    pub blade: f32,
    pub length: f32,
    pub handle: Vec2,
    pub flutes: u32,
    pub color: Vec3,
    pub accent: Vec3,
    pub clear: bool,
    pub shape: HandleShape,
    pub tip_length: f32,
    pub tip_thickness: f32,
    pub bolster: Option<f32>,
    pub black_tip: bool,
    pub marked: bool,
}

const SLOTTED_ISO_2380: &[(f32, f32, f32)] = &[
    (0.4, 2.5, 2.5),
    (0.5, 3.0, 3.0),
    (0.6, 3.5, 3.5),
    (0.8, 4.0, 4.0),
    (1.0, 5.5, 5.0),
    (1.2, 6.5, 6.0),
    (1.2, 8.0, 7.0),
    (1.6, 10.0, 8.0),
];
const PHILLIPS_BLADES: &[f32] = &[3.0, 4.5, 6.0, 8.0];
const TORX_LOBES: &[(u32, f32)] = &[(6, 1.70), (8, 2.31), (10, 2.74), (15, 3.27), (20, 3.86), (25, 4.43), (30, 5.52), (40, 6.65)];
const NUT_AF: &[f32] = &[5.0, 5.5, 6.0, 7.0, 8.0, 10.0, 13.0];
const HEX_AF: &[f32] = &[2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 8.0];

fn nut_depth(af: f32) -> f32 {
    (1.6 * af).max(8.0 * MM)
}

fn socket_radius(af: f32) -> f32 {
    0.5 * (1.45 * af + 2.0 * MM)
}

fn sample_tip_length(tip: Tip, blade: f32, shaft: f32, rng: &mut Rng) -> f32 {
    let length = match tip {
        Tip::Phillips(_) | Tip::Pozidriv(_) => rng.range(&(1.5..2.3)) * blade + 2.0 * MM,
        Tip::Nut(af) => nut_depth(af) + rng.range(&(4.0..10.0)) * MM,
        _ => rng.range(&(6.0..14.0)) * MM + 1.4 * blade,
    };
    length.min(0.8 * shaft)
}

fn sample_tip(rng: &mut Rng) -> (Tip, f32, f32) {
    match rng.weighted(&[(0u32, 4.0), (1, 4.0), (2, 1.5), (3, 2.0), (4, 1.0), (5, 0.6), (6, 1.0)]) {
        0 => {
            let (t, w, d) = *rng.choose(SLOTTED_ISO_2380);
            (Tip::Slotted(w * MM), d * MM, t * MM)
        }
        1 | 2 => {
            let size = rng.below(4);
            let blade = PHILLIPS_BLADES[size] * MM;
            let tip = if rng.chance(0.75) { Tip::Phillips(size as u32) } else { Tip::Pozidriv(size.max(1) as u32) };
            (tip, blade, 0.0)
        }
        3 => {
            let (n, a) = *rng.choose(TORX_LOBES);
            (Tip::Torx(n), (a + 1.2 * a.sqrt()) * MM, a * MM)
        }
        4 => {
            let af = *rng.choose(HEX_AF);
            (Tip::Hex(af * MM), (af * 1.3 + 0.8) * MM, af * MM)
        }
        5 => {
            let n = rng.below(3) as u32 + 1;
            (Tip::Square(n), (3.5 + n as f32 * 1.4) * MM, (1.6 + n as f32 * 0.8) * MM)
        }
        _ => {
            let af = *rng.choose(NUT_AF);
            (Tip::Nut(af * MM), (af * 0.62 + 2.5) * MM, af * MM)
        }
    }
}

impl Screwdriver {
    pub fn sample(rng: &mut Rng) -> Self {
        let (tip, blade, tip_thickness) = sample_tip(rng);
        let form = rng.weighted(&[
            (DriverHandle::Fluted, 3.0),
            (DriverHandle::TwoComponent, 4.0),
            (DriverHandle::Wood, 1.5),
            (DriverHandle::Stubby, 1.5),
            (DriverHandle::Insulated, 1.2),
        ]);
        let (hl, hd, length) = match form {
            DriverHandle::Stubby => (rng.range(&(36.0..52.0)), rng.range(&(28.0..38.0)), rng.range(&(22.0..45.0))),
            DriverHandle::Wood => {
                (rng.range(&(85.0..125.0)), rng.range(&(24.0..34.0)), (blade / MM * 14.0 + 40.0) * rng.range(&(0.8..1.3)))
            }
            _ => {
                let diameter = if blade < 4.5 * MM { rng.range(&(19.0..28.0)) } else { rng.range(&(26.0..38.0)) };
                (
                    lerp(70.0, 120.0, (diameter - 19.0) / 19.0) * rng.range(&(0.92..1.08)),
                    diameter,
                    (blade / MM * 15.0 + 35.0).clamp(60.0, 250.0) * rng.range(&(0.75..1.35)),
                )
            }
        };
        let clear = form == DriverHandle::Fluted && rng.chance(0.5);
        let flutes = match tip.order() {
            2 => *rng.choose(&[6, 8]),
            4 => 8,
            _ => 6,
        };
        let shape = HandleShape {
            belly: rng.range(&(0.25..0.5)),
            waist: rng.range(&(0.0..1.0)),
            dome: rng.range(&(0.3..0.9)),
            neck: rng.range(&(0.1..0.2)),
            flute_depth: rng.range(&(0.06..0.15)),
            band: Vec2::new(rng.range(&(0.14..0.26)), rng.range(&(0.62..0.82))),
            rib_pitch: rng.range(&(2.2..4.5)) * MM,
        };
        let mut color = grip_color(rng);
        if clear {
            color = *rng.choose(&[
                Vec3::new(0.85, 0.5, 0.1),
                Vec3::new(0.8, 0.12, 0.05),
                Vec3::new(0.25, 0.45, 0.8),
                Vec3::new(0.75, 0.75, 0.2),
            ]);
        }
        if form == DriverHandle::Wood {
            color = *rng.choose(&[
                Vec3::new(0.34, 0.15, 0.06),
                Vec3::new(0.5, 0.28, 0.1),
                Vec3::new(0.2, 0.08, 0.04),
                Vec3::new(0.58, 0.36, 0.16),
            ]);
        }
        Self {
            tip,
            form,
            blade,
            length: length.clamp(20.0, 300.0) * MM,
            handle: Vec2::new(hl, hd) * MM,
            flutes,
            color,
            accent: if form == DriverHandle::Insulated {
                Vec3::new(0.75, 0.6, 0.02)
            } else {
                *rng.choose(&[
                    Vec3::splat(0.02),
                    Vec3::splat(0.02),
                    Vec3::splat(0.035),
                    Vec3::new(0.6, 0.38, 0.02),
                    Vec3::new(0.02, 0.2, 0.08),
                ])
            },
            clear,
            shape,
            tip_length: sample_tip_length(tip, blade, length.clamp(20.0, 300.0) * MM, rng),
            tip_thickness,
            bolster: (blade >= 5.0 * MM && form != DriverHandle::Insulated && rng.chance(0.4)).then(|| rng.range(&(1.2..1.5)) * blade),
            black_tip: rng.chance(0.45),
            marked: rng.chance(0.7),
        }
    }

    fn describe(&self) -> String {
        let form = match self.form {
            DriverHandle::Fluted if self.clear => "acetate handle",
            DriverHandle::Fluted => "fluted handle",
            DriverHandle::TwoComponent => "two-component handle",
            DriverHandle::Wood => "wooden handle",
            DriverHandle::Stubby => "stubby handle",
            DriverHandle::Insulated => "insulated VDE handle",
        };
        format!("Screwdriver {} × {:.0} mm, {form}", self.tip.name(), self.length / MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mut part = Part::new("screwdriver", self.describe());
        let steel = part.material(Material::metal(Vec3::new(0.58, 0.6, 0.62), rng.range(&(0.12..0.32))).with_finish(finish::blotches(
            0.012,
            0.25,
            None,
            Some(0.42),
        )));
        let (hl, bl) = (self.handle.x, self.length);
        self.add_handle(&mut part, rng);
        self.add_shank(&mut part, rng, steel, hl, hl + bl);
        self.add_tip(&mut part, rng, steel, hl + bl);
        self.add_marks(&mut part, rng, hl);
        let r = 0.5 * self.handle.y;
        part.hull(hull::frustum(0.8 * r, 0.0, r, 0.3 * hl));
        part.hull(hull::frustum(r, 0.3 * hl, 0.55 * r, hl));
        part.hull(hull::cylinder(0.5 * self.blade.max(self.bolster.unwrap_or(0.0)), hl, hl + bl));
        if let Tip::Nut(af) = self.tip {
            part.hull(hull::cylinder(socket_radius(af), hl + bl - self.tip_length, hl + bl));
        }
        if let Tip::Slotted(w) = self.tip {
            part.hull(hull::cuboid(
                Vec3::new(-0.5 * w, hl + bl - self.tip_length, -0.5 * self.blade),
                Vec3::new(0.5 * w, hl + bl, 0.5 * self.blade),
            ));
        }
        let order = mesh::gcd(mesh::gcd(self.tip.order(), self.flutes), if self.bolster.is_some() { 6 } else { self.tip.order() });
        part.symmetry(if self.marked { Symmetry::none() } else { Symmetry::cyclic(Vec3::Y, order) });
        part.transform(Affine3A::from_rotation_z(-FRAC_PI_2));
        part
    }

    fn handle_profile(&self) -> Vec<Vec2> {
        let (hl, r) = (self.handle.x, 0.5 * self.handle.y);
        let HandleShape { belly, waist, dome, neck, .. } = self.shape;
        let n = 56;
        let mut out = vec![Vec2::new(0.0, 0.0)];
        for i in 1..=n {
            let s = i as f32 / n as f32;
            let swell = (-((s - belly) / 0.36).powi(2)).exp();
            let tail = (1.0 - (s / 0.06).min(1.0)).powi(2) * (1.0 - 0.72 * dome);
            let waist_dip = 0.12 * waist * (-((s - 0.78) / 0.14).powi(2)).exp();
            let neck_taper = ((s - (1.0 - neck)) / neck).clamp(0.0, 1.0).powi(2);
            let radius = r * (0.74 + 0.26 * swell - tail - waist_dip) * lerp(1.0, 0.52, neck_taper);
            out.push(Vec2::new(radius, hl * s));
        }
        out.push(Vec2::new(0.0, hl));
        out
    }

    fn add_handle(&self, part: &mut Part, rng: &mut Rng) {
        let profile = self.handle_profile();
        match self.form {
            DriverHandle::Wood => self.wood_handle(part, rng, &profile),
            DriverHandle::TwoComponent | DriverHandle::Stubby | DriverHandle::Insulated => self.overmolded_handle(part, rng, &profile),
            DriverHandle::Fluted => self.fluted_handle(part, rng, &profile),
        }
    }

    fn fluted_handle(&self, part: &mut Part, rng: &mut Rng, profile: &[Vec2]) {
        let material = if self.clear {
            Material::glass(1.49).absorption(self.color, 0.02).roughness(0.015)
        } else {
            Material::plastic(self.color, rng.range(&(0.18..0.34))).clearcoat(0.7, 0.08)
        };
        let m = part.material(material);
        let shape = self.flute(profile, self.shape.flute_depth * 0.5 * self.handle.y, 0.1, 0.84);
        part.add_creased(m, &shape, 60.0);
    }

    fn flute(&self, profile: &[Vec2], depth: f32, from: f32, to: f32) -> Shape {
        let (n, hl) = (self.flutes, self.handle.x);
        let p = profile.to_vec();
        mesh::radial(p.len(), n * 8, false, move |theta, i| {
            let q = p[i];
            let s = q.y / hl;
            let band = ((s - from) / 0.08).clamp(0.0, 1.0) * ((to - s) / 0.08).clamp(0.0, 1.0);
            Vec2::new(q.x - depth * band * (0.5 + 0.5 * (n as f32 * theta).cos()).powi(2), q.y)
        })
    }

    fn overmolded_handle(&self, part: &mut Part, rng: &mut Rng, profile: &[Vec2]) {
        let hard = part.material(Material::plastic(self.color, rng.range(&(0.28..0.42))).clearcoat(0.4, 0.2));
        part.add(hard, &self.flute(profile, 0.05 * self.handle.y, 0.05, 0.92));
        let (hl, band) = (self.handle.x, self.shape.band);
        let (from, to) = (band.x * hl, band.y * hl);
        let pitch = self.shape.rib_pitch;
        let soft = part.material(finish::rubber(rng, self.accent));
        let rings = profile.iter().filter(|p| p.y > from && p.y < to).copied().collect::<Vec<_>>();
        let n = self.flutes * 12;
        let rows = rings.len().max(2);
        let inlay = move |theta: f32, i: usize| {
            let q = rings[i.min(rows - 1)];
            let s = ((q.y - from) / (to - from)).clamp(0.0, 1.0);
            let edge = (s / 0.08).min(1.0) * ((1.0 - s) / 0.08).min(1.0);
            let lobes = 0.6 + 0.4 * (self.flutes as f32 * theta).cos().abs();
            let rib = 0.13 * MM * (0.5 + 0.5 * (TAU * q.y / pitch).cos());
            Vec2::new(q.x * (1.0 - 0.02 * (1.0 - lobes)) + (0.55 * MM + rib) * edge * lobes, q.y)
        };
        part.add(soft, &mesh::radial(rows, n, false, inlay));
    }

    fn wood_handle(&self, part: &mut Part, rng: &mut Rng, profile: &[Vec2]) {
        let wood = hardwood(rng, self.color);
        let m = part.material(wood);
        let hl = self.handle.x;
        let stretch = rng.range(&(1.0..1.22));
        let mut body: Vec<Vec2> = profile.iter().copied().filter(|p| p.y <= 0.88 * hl).collect();
        body.push(Vec2::new(0.0, 0.88 * hl));
        let shape = mesh::radial(body.len(), 72, false, |theta, i| {
            let q = body[i];
            let oval = lerp(1.0, 1.0 / stretch, (0.5 - 0.5 * (2.0 * theta).cos()).powi(2));
            Vec2::new(q.x * oval, q.y)
        });
        part.add(m, &shape);
        let ferrule = part.material(finish::brass(rng, Grain::U));
        let r = profile.iter().find(|p| p.y > 0.88 * hl).map_or(0.4 * self.handle.y, |p| p.x);
        let f = mesh::revolve(
            &mesh::rounded(
                &[
                    Vec2::new(0.0, 0.86 * hl),
                    Vec2::new(r * 1.01, 0.86 * hl),
                    Vec2::new(r * 1.01, 0.965 * hl),
                    Vec2::new(0.42 * r, hl),
                    Vec2::new(0.0, hl),
                ],
                &[mesh::Corner::Sharp, mesh::Corner::Fillet(0.6 * MM), mesh::Corner::Fillet(1.0 * MM), mesh::Corner::Sharp],
                false,
            ),
            48,
        );
        part.add(ferrule, &f);
    }

    fn add_shank(&self, part: &mut Part, rng: &mut Rng, steel: usize, y0: f32, y1: f32) {
        let br = 0.5 * self.blade;
        let tip_start = y1 - self.tip_length;
        part.add(steel, &mesh::cylinder(br, y0 - 12.0 * MM, tip_start, 0.0, 40));
        if self.form == DriverHandle::Insulated {
            let sleeve = part.material(Material::plastic(self.accent, 0.42));
            let collar = part.material(Material::plastic(self.color, 0.42));
            let end = y1 - 0.75 * self.tip_length;
            part.add(sleeve, &mesh::cylinder(br + 0.85 * MM, y0, end, 0.4 * MM, 40));
            part.add(collar, &mesh::cylinder(0.32 * self.handle.y, y0, y0 + 2.4 * MM, 0.5 * MM, 48));
        }
        if let Some(af) = self.bolster {
            let at = y0 + rng.range(&(6.0..18.0)) * MM;
            let h = rng.range(&(7.0..12.0)) * MM;
            let shape = mesh::radial(2, 48, false, |theta, i| {
                let y = if i == 0 { at } else { at + h };
                Vec2::new(mesh::polygon_radius(6, 0.5 * af, 0.0, theta), y)
            });
            part.add(steel, &shape);
            part.add(steel, &mesh::revolve(&[Vec2::new(0.0, at), Vec2::new(0.5 * af * 1.15, at)], 48));
            part.add(steel, &mesh::revolve(&[Vec2::new(0.5 * af * 1.15, at + h), Vec2::new(0.0, at + h)], 48));
        }
    }

    fn add_tip(&self, part: &mut Part, rng: &mut Rng, steel: usize, y1: f32) {
        let mat = if self.black_tip { part.material(finish::black_oxide(rng)) } else { steel };
        let br = 0.5 * self.blade;
        let tip_len = self.tip_length;
        let y0 = y1 - tip_len;
        let n = 20;
        let row = |k: u32| y0 + tip_len * k as f32 / n as f32;
        match self.tip {
            Tip::Slotted(w) => {
                let t = self.tip_thickness;
                let path: Vec<Vec3> = (0..=n).map(|k| Vec3::new(0.0, row(k), 0.0)).collect();
                let half: Vec<Vec2> = (0..=n)
                    .map(|k| {
                        let s = k as f32 / n as f32;
                        let flat = (s / 0.72).min(1.0).powf(1.4);
                        let width = lerp(br, 0.5 * w, (s / 0.55).min(1.0).powf(0.7));
                        Vec2::new(width, lerp(br, 0.5 * t, flat))
                    })
                    .collect();
                part.add(mat, &loft(&path, &half, 2.6, Vec3::X, 40));
            }
            Tip::Phillips(_) | Tip::Pozidriv(_) => {
                let poz = matches!(self.tip, Tip::Pozidriv(_));
                let rows: Vec<Vec2> = (0..=n)
                    .map(|k| Vec2::new(br * lerp(1.0, 0.36, (k as f32 / n as f32).powf(1.25)), row(k)))
                    .chain([Vec2::new(0.0, y1)])
                    .collect();
                let shape = mesh::radial(rows.len(), 112, false, |theta, i| {
                    let q = rows[i];
                    let s = ((q.y - y0) / tip_len).clamp(0.0, 1.0);
                    let wing = (0.5 + 0.5 * (4.0 * theta).cos()).powf(1.4);
                    let tick = if poz { 0.12 * (0.5 + 0.5 * (8.0 * theta).cos()).powi(4) } else { 0.0 };
                    let cut = 0.62 * q.x * s.powf(0.4) * (1.0 - wing) - tick * q.x * s;
                    Vec2::new((q.x - cut).max(0.0), q.y)
                });
                part.add_creased(mat, &shape, 40.0);
            }
            Tip::Torx(_) => {
                let a = 0.5 * self.tip_thickness;
                let rows: Vec<Vec2> = (0..=n)
                    .map(|k| Vec2::new(lerp(br, a, (k as f32 / (n / 3) as f32).min(1.0)), row(k)))
                    .chain([Vec2::new(0.0, y1)])
                    .collect();
                let shape = mesh::radial(rows.len(), 120, false, |theta, i| {
                    let q = rows[i];
                    let s = (((q.y - y0) / tip_len - 0.33) / 0.1).clamp(0.0, 1.0);
                    Vec2::new(q.x * (1.0 - s * 0.22 * (0.5 + 0.5 * (6.0 * theta).cos()).powi(2)), q.y)
                });
                part.add_creased(mat, &shape, 40.0);
            }
            Tip::Hex(_) | Tip::Square(_) => {
                let sides = self.tip.order();
                let a = 0.5 * self.tip_thickness;
                let rows: Vec<Vec2> = (0..=n).map(|k| Vec2::new(k as f32 / n as f32, row(k))).chain([Vec2::new(-1.0, y1)]).collect();
                let shape = mesh::radial(rows.len(), sides * 16, false, |theta, i| {
                    let q = rows[i];
                    if q.x < 0.0 {
                        return Vec2::new(0.0, q.y);
                    }
                    let poly = mesh::polygon_radius(sides, a, 0.0, theta);
                    let blend = (q.x / 0.3).min(1.0);
                    let chamfer = ((q.x - 0.93) / 0.07).clamp(0.0, 1.0) * 0.3 * a;
                    Vec2::new(lerp(br, poly, blend) - chamfer, q.y)
                });
                part.add_creased(mat, &shape, 30.0);
            }
            Tip::Nut(af) => {
                let bore = 0.5 * af;
                let depth = nut_depth(af).min(tip_len - 2.0 * MM);
                let socket = socket_radius(af);
                let shape = mesh::radial(7, 96, false, move |theta, i| match i {
                    0 => Vec2::new(br, y0),
                    1 => Vec2::new(socket, y0 + 1.5 * MM),
                    2 => Vec2::new(socket, y1 - 0.4 * MM),
                    3 => Vec2::new(socket - 0.4 * MM, y1),
                    4 => Vec2::new(mesh::polygon_radius(6, bore, 0.0, theta), y1),
                    5 => Vec2::new(mesh::polygon_radius(6, bore, 0.0, theta), y1 - depth),
                    _ => Vec2::new(0.0, y1 - depth),
                });
                part.add_creased(mat, &shape, 30.0);
            }
        }
    }

    fn add_marks(&self, part: &mut Part, rng: &mut Rng, hl: f32) {
        if !self.marked {
            return;
        }
        let mark = part.material(Material::plastic(Vec3::splat(if self.clear { 0.75 } else { 0.03 }), 0.55));
        let label = format!("{} CR-V", self.tip.short());
        let r = 0.5 * self.blade + 0.02 * MM;
        let along = hl + rng.range(&(0.3..0.55)) * self.length.min(120.0 * MM);
        let at = mesh::basis(Vec3::Y, Vec3::X, Vec3::new(r, along, 0.0));
        part.add(mark, &text::marking(&[label], (0.42 * self.blade).clamp(0.9 * MM, 1.8 * MM), at));
    }
}

fn hardwood(rng: &mut Rng, color: Vec3) -> Material {
    let m = Material::plastic(color, rng.range(&(0.25..0.5))).clearcoat(rng.range(&(0.5..1.0)), rng.range(&(0.05..0.18)));
    let lines = FinishLayer {
        color: Some(color * rng.range(&(0.4..0.6))),
        threshold: rng.range(&(0.52..0.66)),
        softness: 0.22,
        ..FinishLayer::new(Mask::Grooves, rng.log_range(&(0.0008..0.002)))
    };
    finish::grained(m, Grain::V, 0.15).with_finish(lines).with_finish(finish::blotches(
        0.02,
        0.35,
        Some((color * 1.25).min(Vec3::ONE)),
        None,
    ))
}

pub fn screwdriver(rng: &mut Rng) -> Part {
    Screwdriver::sample(rng).build(rng)
}

const HEAD_CELL: f32 = 0.42 * MM;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum HammerForm {
    Claw,
    Framing,
    BallPeen,
    CrossPeen,
    Club,
    RubberMallet,
    DeadBlow,
    SoftFace,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Haft {
    Hickory,
    Fiberglass,
    SteelTube,
    OnePiece,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum HeadFinish {
    Polished,
    Painted(Vec3),
    Dark,
}

#[derive(Clone, Debug)]
pub struct Hammer {
    pub form: HammerForm,
    pub grams: f32,
    pub length: f32,
    pub head_length: f32,
    pub face: f32,
    pub haft: Haft,
    pub finish: HeadFinish,
    pub grip: Vec3,
    pub tip: Vec3,
    pub milled: bool,
    pub shape: HeadShape,
    pub section: Vec2,
    pub grip_fraction: f32,
    pub rib_pitch: f32,
    pub rib_depth: f32,
    pub bend: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HeadShape {
    pub face_share: f32,
    pub neck: f32,
    pub cheek: f32,
    pub height: f32,
    pub claw_drop: f32,
    pub claw_reach: f32,
    pub claw_split: f32,
    pub ball: f32,
    pub peen_share: f32,
    pub chamfer: f32,
    pub crown: f32,
    pub waist: f32,
    pub recess: bool,
}

fn interpolate(rows: &[HeadRow], rng: &mut Rng) -> HeadRow {
    let t = rng.f32() * (rows.len() - 1) as f32;
    let (i, f) = (t.floor() as usize, t.fract());
    let (a, b) = (&rows[i], &rows[(i + 1).min(rows.len() - 1)]);
    row(lerp(a.grams, b.grams, f), lerp(a.head_length, b.head_length, f), lerp(a.face, b.face, f), lerp(a.length, b.length, f))
}

impl HeadShape {
    fn sample(form: HammerForm, rng: &mut Rng) -> Self {
        let (face_share, neck, cheek, height) = match form {
            HammerForm::Claw => (rng.range(&(0.37..0.43)), rng.range(&(0.76..0.9)), rng.range(&(0.17..0.21)), rng.range(&(0.92..1.12))),
            HammerForm::Framing => (rng.range(&(0.33..0.39)), rng.range(&(0.72..0.86)), rng.range(&(0.17..0.2)), rng.range(&(0.9..1.08))),
            HammerForm::BallPeen => (rng.range(&(0.42..0.5)), rng.range(&(0.54..0.72)), rng.range(&(0.8..0.95)), rng.range(&(0.96..1.14))),
            HammerForm::CrossPeen => (rng.range(&(0.38..0.46)), 1.0, 1.0, 1.0),
            _ => (0.5, 1.0, 1.0, 1.0),
        };
        Self {
            face_share,
            neck,
            cheek,
            height,
            claw_drop: if form == HammerForm::Framing { rng.range(&(0.75..1.3)) } else { rng.range(&(0.8..1.2)) },
            claw_reach: rng.range(&(0.92..1.1)),
            claw_split: rng.range(&(0.42..0.66)),
            ball: rng.range(&(0.62..0.85)),
            peen_share: rng.range(&(0.38..0.54)),
            chamfer: rng.range(&(0.08..0.15)),
            crown: rng.range(&(0.3..1.1)) * MM,
            waist: rng.range(&(0.0..1.0)),
            recess: rng.chance(0.6),
        }
    }
}

struct HeadRow {
    grams: f32,
    head_length: f32,
    face: f32,
    length: f32,
}

const fn row(grams: f32, head_length: f32, face: f32, length: f32) -> HeadRow {
    HeadRow { grams, head_length, face, length }
}

const CLAW_ROWS: &[HeadRow] =
    &[row(285.0, 115.0, 24.0, 300.0), row(450.0, 130.0, 29.0, 330.0), row(570.0, 140.0, 32.0, 340.0), row(680.0, 150.0, 34.0, 345.0)];
const FRAMING_ROWS: &[HeadRow] = &[row(570.0, 155.0, 33.0, 400.0), row(680.0, 165.0, 36.0, 420.0), row(800.0, 175.0, 39.0, 455.0)];
const BALL_PEEN_ROWS: &[HeadRow] = &[
    row(225.0, 92.0, 24.0, 290.0),
    row(340.0, 105.0, 28.0, 320.0),
    row(450.0, 112.0, 31.0, 340.0),
    row(680.0, 128.0, 37.0, 370.0),
    row(900.0, 142.0, 41.0, 390.0),
];
const CROSS_PEEN_ROWS: &[HeadRow] = &[
    row(200.0, 90.0, 20.0, 280.0),
    row(300.0, 100.0, 23.0, 300.0),
    row(500.0, 115.0, 27.0, 320.0),
    row(800.0, 128.0, 32.0, 350.0),
    row(1000.0, 135.0, 36.0, 360.0),
];
const CLUB_ROWS: &[HeadRow] =
    &[row(1000.0, 95.0, 40.0, 260.0), row(1250.0, 100.0, 43.0, 260.0), row(1500.0, 110.0, 46.0, 280.0), row(2000.0, 120.0, 50.0, 300.0)];
const MALLET_ROWS: &[HeadRow] =
    &[row(225.0, 90.0, 50.0, 300.0), row(450.0, 110.0, 60.0, 330.0), row(680.0, 125.0, 70.0, 350.0), row(900.0, 135.0, 80.0, 370.0)];
const DEAD_BLOW_ROWS: &[HeadRow] =
    &[row(450.0, 105.0, 48.0, 300.0), row(680.0, 120.0, 56.0, 330.0), row(1100.0, 138.0, 66.0, 370.0), row(1500.0, 150.0, 72.0, 390.0)];
const SOFT_FACE_ROWS: &[HeadRow] =
    &[row(300.0, 95.0, 30.0, 280.0), row(500.0, 110.0, 36.0, 300.0), row(800.0, 125.0, 42.0, 330.0), row(1000.0, 135.0, 48.0, 350.0)];

fn hammer_paint(rng: &mut Rng) -> Vec3 {
    *rng.choose(&[
        Vec3::splat(0.018),
        Vec3::splat(0.018),
        Vec3::new(0.03, 0.09, 0.3),
        Vec3::new(0.45, 0.04, 0.03),
        Vec3::new(0.05, 0.18, 0.08),
        Vec3::new(0.32, 0.32, 0.3),
    ])
}

fn hickory(rng: &mut Rng) -> Material {
    let tone = rng.range(&(0.0..1.0f32));
    let color = Vec3::new(0.56, 0.36, 0.17).lerp(Vec3::new(0.34, 0.19, 0.08), tone * tone) * rng.range(&(0.9..1.08));
    let m = Material::plastic(color.min(Vec3::ONE), rng.range(&(0.38..0.62)));
    let m = if rng.chance(0.55) { m.clearcoat(rng.range(&(0.3..0.8)), rng.range(&(0.12..0.28))) } else { m };
    let streaks = FinishLayer {
        color: Some(color * rng.range(&(0.52..0.7))),
        threshold: rng.range(&(0.52..0.68)),
        softness: 0.3,
        ..FinishLayer::new(Mask::Grooves, rng.log_range(&(0.0007..0.0018)))
    };
    finish::grained(m, Grain::V, 0.15).with_finish(streaks).with_finish(finish::blotches(
        0.025,
        0.5,
        Some((color * 1.2).min(Vec3::ONE)),
        None,
    ))
}

fn revolved_z(profile: &[Vec2]) -> Sdf {
    Sdf::revolve(Sdf2::polygon(profile)).transform(Affine3A::from_rotation_x(FRAC_PI_2))
}

fn bevel_cylinder(radius: f32, half: f32, chamfer: f32, steps: u32) -> Sdf {
    let mut p = vec![Vec2::new(0.0, -half)];
    for t in 0..=steps {
        let a = FRAC_PI_2 * t as f32 / steps as f32;
        p.push(Vec2::new(radius - chamfer + chamfer * a.sin(), -half + chamfer * (1.0 - a.cos())));
    }
    for t in (0..=steps).rev() {
        let a = FRAC_PI_2 * t as f32 / steps as f32;
        p.push(Vec2::new(radius - chamfer + chamfer * a.sin(), half - chamfer * (1.0 - a.cos())));
    }
    p.push(Vec2::new(0.0, half));
    revolved_z(&p)
}

fn crowned_face(radius: f32, chamfer: f32, z: f32, crown: f32) -> Vec<Vec2> {
    let rim = radius - chamfer;
    (0..=8)
        .map(|k| {
            let t = 1.0 - k as f32 / 8.0;
            Vec2::new(rim * t, z + crown * (1.0 - t * t))
        })
        .collect()
}

struct ForgedHead {
    solid: Sdf,
    top: f32,
    bottom: f32,
    front: f32,
    back: f32,
    eye: Vec2,
}

impl Hammer {
    pub fn sample(rng: &mut Rng) -> Self {
        let form = rng.weighted(&[
            (HammerForm::Claw, 3.0),
            (HammerForm::Framing, 1.5),
            (HammerForm::BallPeen, 2.5),
            (HammerForm::CrossPeen, 2.5),
            (HammerForm::Club, 1.5),
            (HammerForm::RubberMallet, 1.5),
            (HammerForm::DeadBlow, 1.0),
            (HammerForm::SoftFace, 1.0),
        ]);
        let rows = match form {
            HammerForm::Claw => CLAW_ROWS,
            HammerForm::Framing => FRAMING_ROWS,
            HammerForm::BallPeen => BALL_PEEN_ROWS,
            HammerForm::CrossPeen => CROSS_PEEN_ROWS,
            HammerForm::Club => CLUB_ROWS,
            HammerForm::RubberMallet => MALLET_ROWS,
            HammerForm::DeadBlow => DEAD_BLOW_ROWS,
            HammerForm::SoftFace => SOFT_FACE_ROWS,
        };
        let row = interpolate(rows, rng);
        let haft = match form {
            HammerForm::DeadBlow => Haft::OnePiece,
            HammerForm::Claw | HammerForm::Framing => {
                rng.weighted(&[(Haft::Hickory, 3.0), (Haft::Fiberglass, 3.0), (Haft::OnePiece, 2.5), (Haft::SteelTube, 1.5)])
            }
            HammerForm::RubberMallet => rng.weighted(&[(Haft::Hickory, 3.0), (Haft::Fiberglass, 2.0), (Haft::SteelTube, 2.0)]),
            _ => rng.weighted(&[(Haft::Hickory, 6.0), (Haft::Fiberglass, 2.0)]),
        };
        let finish = match form {
            HammerForm::RubberMallet | HammerForm::DeadBlow | HammerForm::SoftFace => HeadFinish::Polished,
            _ => match rng.below(10) {
                0..=3 => HeadFinish::Polished,
                4..=7 => HeadFinish::Painted(hammer_paint(rng)),
                _ => HeadFinish::Dark,
            },
        };
        let grip = *rng.choose(&[
            Vec3::splat(0.02),
            Vec3::splat(0.02),
            Vec3::new(0.45, 0.04, 0.03),
            Vec3::new(0.75, 0.3, 0.02),
            Vec3::new(0.05, 0.22, 0.08),
        ]);
        let tip =
            *rng.choose(&[Vec3::new(0.78, 0.75, 0.68), Vec3::new(0.7, 0.5, 0.05), Vec3::new(0.55, 0.05, 0.03), Vec3::new(0.05, 0.15, 0.4)]);
        Self {
            form,
            grams: row.grams,
            length: row.length * rng.range(&(0.95..1.06)) * MM,
            head_length: row.head_length * rng.range(&(0.95..1.05)) * MM,
            face: row.face * rng.range(&(0.95..1.05)) * MM,
            haft,
            finish,
            grip,
            tip,
            milled: form == HammerForm::Framing && rng.chance(0.6),
            shape: HeadShape::sample(form, rng),
            section: Vec2::new(rng.range(&(12.5..16.5)), rng.range(&(18.0..25.0))) * MM,
            grip_fraction: rng.range(&(0.4..0.56)),
            rib_pitch: rng.range(&(4.5..9.0)) * MM,
            rib_depth: rng.range(&(0.3..0.7)) * MM,
            bend: rng.range(&(-2.5..2.5)) * MM,
        }
    }

    fn describe(&self) -> String {
        let form = match self.form {
            HammerForm::Claw => "Claw hammer",
            HammerForm::Framing => "Framing hammer",
            HammerForm::BallPeen => "Ball-peen hammer",
            HammerForm::CrossPeen => "Cross-peen hammer",
            HammerForm::Club => "Club hammer",
            HammerForm::RubberMallet => "Rubber mallet",
            HammerForm::DeadBlow => "Dead-blow hammer",
            HammerForm::SoftFace => "Soft-face hammer",
        };
        let haft = match self.haft {
            Haft::Hickory => "hickory handle",
            Haft::Fiberglass => "fiberglass handle",
            Haft::SteelTube => "steel tube handle",
            Haft::OnePiece => "one-piece",
        };
        format!("{form} {:.0} g, {:.0} mm, {haft}", (self.grams / 5.0).round() * 5.0, self.length / MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mut part = Part::new("hammer", self.describe());
        match self.form {
            HammerForm::RubberMallet | HammerForm::DeadBlow | HammerForm::SoftFace => self.soft_head(&mut part, rng),
            _ => self.forged_head(&mut part, rng),
        }
        part.symmetry(Symmetry::none());
        part
    }

    fn forged_head(&self, part: &mut Part, rng: &mut Rng) {
        let head = match self.form {
            HammerForm::Claw => self.claw_solid(false),
            HammerForm::Framing => self.claw_solid(true),
            HammerForm::BallPeen => self.ball_peen_solid(),
            HammerForm::CrossPeen => self.cross_peen_solid(),
            _ => self.club_solid(),
        };
        let x = self.length - head.top;
        let at = Affine3A::from_translation(Vec3::new(x, 0.0, 0.0));
        self.add_forged_materials(part, rng, &head, at);
        self.add_face_pattern(part, rng, &head, at);
        let pocket = head.top - 0.55 * MM;
        self.add_handle(part, rng, x + head.bottom, x + head.top, head.eye, pocket + x);
        self.add_wedges(part, rng, x, &head);
        self.add_stamp(part, rng, x, &head);
    }

    fn add_forged_materials(&self, part: &mut Part, rng: &mut Rng, head: &ForgedHead, at: Affine3A) {
        let cap = 3.2 * MM + 0.05 * self.face;
        let cut = head.front - cap;
        let front = head.solid.clone().intersect(Sdf::half_space(Vec3::NEG_Z, -cut));
        let rear = (!self.is_claw()).then_some(head.back + cap);
        let mut body = head.solid.clone().intersect(Sdf::half_space(Vec3::Z, cut));
        let mut poll = None;
        if let Some(z) = rear {
            poll = Some(head.solid.clone().intersect(Sdf::half_space(Vec3::Z, z)));
            body = body.intersect(Sdf::half_space(Vec3::NEG_Z, -z));
        }
        let cell = Mesher { cell: HEAD_CELL, tolerance: 0.15 };
        let shiny = polished_steel(rng);
        let main = match self.finish {
            HeadFinish::Polished => shiny.clone(),
            HeadFinish::Painted(c) => finish::paint(rng, c),
            HeadFinish::Dark => forged_black(rng),
        };
        let body_slot = part.material(main);
        part.add(body_slot, &cell.mesh(&body).transformed(at));
        let cap_slot = part.material(shiny);
        part.add(cap_slot, &cell.mesh(&front).transformed(at));
        if let Some(p) = poll {
            part.add(cap_slot, &cell.mesh(&p).transformed(at));
        }
        part.hulls(head.solid.hulls(10).into_iter().map(|h| hull::transformed(&h, at)));
    }

    fn add_face_pattern(&self, part: &mut Part, rng: &mut Rng, head: &ForgedHead, at: Affine3A) {
        if !self.milled {
            return;
        }
        let waffle = part.material(polished_steel(rng));
        let radius = 0.5 * self.face - 0.8 * MM;
        let pitch = 2.2 * MM;
        let steps = (radius / pitch) as i32 + 1;
        let mut shape = Shape::new();
        for i in -steps..=steps {
            for j in -steps..=steps {
                let c = Vec2::new(i as f32, j as f32) * pitch;
                if c.length() > radius {
                    continue;
                }
                shape.append(&pyramid(Vec3::new(c.x, c.y, head.front + 0.05 * MM), 0.42 * pitch, 0.5 * MM));
            }
        }
        part.add_creased(waffle, &shape.transformed(at), 20.0);
    }

    fn add_stamp(&self, part: &mut Part, rng: &mut Rng, x: f32, head: &ForgedHead) {
        if rng.chance(0.25) {
            return;
        }
        let nominal = (self.grams / 10.0).round() * 10.0;
        let lines = vec![format!("{nominal:.0} G"), (*rng.choose(&["FORGED", "C45", "HARDENED", "TEMPERED"])).to_string()];
        let side = 0.5 * self.cheek_width() + 0.04 * MM - if self.shape.recess && self.is_claw() { 0.6 * MM } else { 0.0 };
        let at = mesh::basis(Vec3::Z, Vec3::Y, Vec3::new(x + 0.25 * (head.top + head.bottom), side, 0.0));
        let color = if matches!(self.finish, HeadFinish::Polished) { Vec3::splat(0.05) } else { Vec3::splat(0.55) };
        let mark = part.material(Material::plastic(color, 0.6));
        part.add(mark, &text::marking(&lines, (0.085 * self.face).clamp(1.8 * MM, 3.2 * MM), at));
    }

    fn is_claw(&self) -> bool {
        matches!(self.form, HammerForm::Claw | HammerForm::Framing)
    }

    fn cheek_width(&self) -> f32 {
        match self.form {
            HammerForm::Claw | HammerForm::Framing => self.shape.cheek * self.head_length,
            HammerForm::BallPeen => self.shape.cheek * self.face,
            _ => self.face,
        }
    }

    fn add_wedges(&self, part: &mut Part, rng: &mut Rng, x: f32, head: &ForgedHead) {
        if self.haft != Haft::Hickory {
            return;
        }
        let top = x + head.top - 0.7 * MM;
        let wedge = part.material(hickory(rng));
        let (ey, ez) = (0.5 * head.eye.x, 0.5 * head.eye.y);
        part.add(
            wedge,
            &mesh::rounded_box(
                Vec3::new(top - 0.2 * MM, -0.7 * MM, -0.82 * ez),
                Vec3::new(top + 0.25 * MM, 0.7 * MM, 0.82 * ez),
                0.15 * MM,
            ),
        );
        let steel = part.material(if rng.chance(0.5) { finish::black_oxide(rng) } else { finish::zinc_plated(rng) });
        if rng.chance(0.65) {
            let (w, l) = (2.2 * MM, 0.72 * ey);
            part.add(steel, &mesh::rounded_box(Vec3::new(top - 0.2 * MM, -l, -0.5 * w), Vec3::new(top + 0.55 * MM, l, 0.5 * w), 0.25 * MM));
        } else {
            for sz in [-0.32f32, 0.32] {
                let at = Affine3A::from_translation(Vec3::new(top - 0.2 * MM, 0.0, sz * ez * 1.3)) * Affine3A::from_rotation_z(-FRAC_PI_2);
                part.add(steel, &mesh::cylinder(0.32 * ey.min(ez), 0.0, 0.75 * MM, 0.3 * MM, 24).transformed(at));
            }
        }
    }

    fn claw_solid(&self, rip: bool) -> ForgedHead {
        let k = self.head_length / 130.0;
        let radius = 0.5 * self.face;
        let (eye_z, half_w) = (26.0, 0.5 * self.cheek_width());
        let (top, bottom) = (20.0 * k * self.shape.height, if rip { -28.0 } else { -32.0 } * k * self.shape.height);
        let profile: Vec<Vec2> = claw_outline(rip, self.shape).iter().map(|p| Vec2::new(p.x * self.shape.height, p.y) * k).collect();
        let body = rounded_extrude(&profile, Axis::Y, -half_w, half_w, 2.4 * MM);
        let zf = self.shape.face_share * self.head_length;
        let neck = self.shape.neck * radius;
        let rim = 1.8 * MM;
        let mut front = vec![Vec2::new(0.0, 8.0 * k), Vec2::new(neck, 8.0 * k), Vec2::new(neck, zf - 0.34 * self.face)];
        front.push(Vec2::new(radius * 0.98, zf - 0.22 * self.face));
        front.push(Vec2::new(radius, zf - rim));
        front.extend(crowned_face(radius, rim, zf, self.shape.crown));
        let face = revolved_z(&mesh::rounded(
            &front,
            &[
                mesh::Corner::Sharp,
                mesh::Corner::Sharp,
                mesh::Corner::Fillet(10.0 * k),
                mesh::Corner::Fillet(5.0 * k),
                mesh::Corner::Fillet(1.5 * MM),
            ],
            false,
        ));
        let mut solid = body.smooth_union(face, 6.0 * k);
        let plan = plan_cuts(rip, k, half_w, self.shape.claw_split, self.shape.claw_reach);
        for cut in plan {
            solid = solid.smooth_subtract(cut, 1.2 * MM);
        }
        let recess = Sdf::rounded_box(
            Vec3::new(0.0, half_w + 2.4 * MM, 0.0),
            Vec3::new(if rip { 36.0 } else { 40.0 } * k, 6.0 * MM, 22.0 * k),
            2.0 * MM,
        );
        let solid = if self.shape.recess { solid.smooth_subtract(recess.mirror(Vec3::Y), 1.2 * MM) } else { solid };
        let eye = Vec2::new(0.09 * self.head_length, eye_z * k);
        let back = profile.iter().map(|p| p.y).fold(0.0, f32::min);
        let pocket = eye_pocket(eye, top);
        ForgedHead { solid: solid.subtract(pocket), top, bottom, front: zf + self.shape.crown, back, eye }
    }

    fn ball_peen_solid(&self) -> ForgedHead {
        let l = self.head_length;
        let r = 0.5 * self.face;
        let (zf, zb) = (self.shape.face_share * l, -(1.0 - self.shape.face_share) * l);
        let ball = self.shape.ball * r;
        let (ch, neck) = (1.4 * MM, self.shape.neck * r);
        let mut p = vec![Vec2::new(0.0, zf + self.shape.crown)];
        p.extend(crowned_face(r, ch, zf, self.shape.crown).into_iter().rev());
        p.push(Vec2::new(r, zf - ch));
        p.push(Vec2::new(r * 0.97, zf - 0.22 * l));
        p.push(Vec2::new(neck, 0.08 * l));
        p.push(Vec2::new(neck, -0.08 * l));
        p.push(Vec2::new(ball * 0.92, zb + 1.5 * ball));
        for k in 0..=12 {
            let a = FRAC_PI_2 * k as f32 / 12.0;
            p.push(Vec2::new(ball * a.cos(), zb + ball - ball * a.sin()));
        }
        let shape = mesh::rounded(
            &p,
            &p.iter()
                .enumerate()
                .map(|(i, _)| if (11..=14).contains(&i) { mesh::Corner::Fillet(0.15 * l) } else { mesh::Corner::Sharp })
                .collect::<Vec<_>>(),
            false,
        );
        let body = revolved_z(&shape);
        let eye = Vec2::new(0.48 * self.face, 0.75 * self.face);
        let (top, bottom) = (0.53 * self.face * self.shape.height, -0.55 * self.face * self.shape.height);
        let cheek = Sdf::rounded_box(
            Vec3::new(0.5 * (top + bottom), 0.0, 0.0),
            Vec3::new(top - bottom, self.cheek_width(), 1.05 * self.face),
            3.5 * MM,
        );
        let solid = body.smooth_union(cheek, 5.0 * MM);
        let pocket = eye_pocket(eye, top);
        ForgedHead { solid: solid.subtract(pocket), top, bottom, front: zf + self.shape.crown, back: zb, eye }
    }

    fn cross_peen_solid(&self) -> ForgedHead {
        let l = self.head_length;
        let a = self.face;
        let (zf, zb) = (self.shape.face_share * l, -(1.0 - self.shape.face_share) * l);
        let ch = self.shape.chamfer * a;
        let octagon = |half: f32| {
            let c = half - ch;
            vec![
                Vec2::new(c, half),
                Vec2::new(half, c),
                Vec2::new(half, -c),
                Vec2::new(c, -half),
                Vec2::new(-c, -half),
                Vec2::new(-half, -c),
                Vec2::new(-half, c),
                Vec2::new(-c, half),
            ]
        };
        let bar = Sdf::extrude(Sdf2::polygon(&octagon(0.5 * a)), Axis::Z, zb, zf);
        let peen_len = self.shape.peen_share * l;
        let tip = (0.1 * a).max(1.1 * MM);
        let outline = [
            Vec2::new(0.55 * a, zf + 1.0 * MM),
            Vec2::new(0.55 * a, zb + peen_len),
            Vec2::new(tip, zb),
            Vec2::new(-tip, zb),
            Vec2::new(-0.55 * a, zb + peen_len),
            Vec2::new(-0.55 * a, zf + 1.0 * MM),
        ];
        let side = Sdf::extrude(Sdf2::polygon(&outline), Axis::Y, -a, a);
        let bevel = bevel_cylinder(0.72 * a, 0.5 * (zf - zb), 0.14 * a, 8).translate(Vec3::new(0.0, 0.0, 0.5 * (zf + zb)));
        let solid = bar.intersect(side).intersect(bevel);
        let eye = Vec2::new(0.48 * a, 0.78 * a);
        let top = 0.5 * a;
        let pocket = eye_pocket(eye, top);
        ForgedHead { solid: solid.subtract(pocket), top, bottom: -top, front: zf, back: zb, eye }
    }

    fn club_solid(&self) -> ForgedHead {
        let l = self.head_length;
        let a = self.face;
        let (zf, zb) = (0.5 * l, -0.5 * l);
        let ch = self.shape.chamfer * a;
        let c = 0.5 * a - ch;
        let h = 0.5 * a;
        let octagon = [
            Vec2::new(c, h),
            Vec2::new(h, c),
            Vec2::new(h, -c),
            Vec2::new(c, -h),
            Vec2::new(-c, -h),
            Vec2::new(-h, -c),
            Vec2::new(-h, c),
            Vec2::new(-c, h),
        ];
        let bar = Sdf::extrude(Sdf2::polygon(&octagon).offset(-0.6 * MM), Axis::Z, zb + 0.6 * MM, zf - 0.6 * MM).offset(0.6 * MM);
        let solid = bar.intersect(bevel_cylinder(0.72 * a, 0.5 * l, (0.7 * self.shape.chamfer + 0.02) * a, 6));
        let eye = Vec2::new(0.42 * a, 0.72 * a);
        let top = 0.5 * a;
        let pocket = eye_pocket(eye, top);
        ForgedHead { solid: solid.subtract(pocket), top, bottom: -top, front: zf, back: zb, eye }
    }

    fn soft_head(&self, part: &mut Part, rng: &mut Rng) {
        let half = 0.5 * self.head_length;
        let r = 0.5 * self.face;
        let x = self.length - r;
        let at = Affine3A::from_translation(Vec3::new(x, 0.0, 0.0)) * Affine3A::from_rotation_x(FRAC_PI_2);
        match self.form {
            HammerForm::RubberMallet => {
                let shade = *rng.choose(&[Vec3::splat(0.02), Vec3::splat(0.02), Vec3::new(0.82, 0.8, 0.74)]);
                let m = part.material(finish::rubber(rng, shade));
                let edge = (0.08 + 0.1 * self.shape.waist) * r;
                let belly = 1.0 + 0.06 * self.shape.waist;
                let p = mesh::rounded(
                    &[
                        Vec2::new(0.0, -half),
                        Vec2::new(r, -half),
                        Vec2::new(belly * r, -0.12 * half),
                        Vec2::new(belly * r, 0.12 * half),
                        Vec2::new(r, half),
                        Vec2::new(0.0, half),
                    ],
                    &[
                        mesh::Corner::Sharp,
                        mesh::Corner::Fillet(edge),
                        mesh::Corner::Fillet(6.0 * r),
                        mesh::Corner::Fillet(6.0 * r),
                        mesh::Corner::Fillet(edge),
                    ],
                    false,
                );
                part.add(m, &mesh::revolve(&mesh::densify(&p, 2.0 * MM, false), 96).transformed(at));
            }
            HammerForm::DeadBlow => {
                let m = part.material(finish::molded(rng, self.grip));
                let band = (0.14 + 0.14 * self.shape.waist) * half;
                let p = mesh::rounded(
                    &[
                        Vec2::new(0.0, -half),
                        Vec2::new(0.9 * r, -half),
                        Vec2::new(r, -half + 0.04 * half),
                        Vec2::new(r, -half + band),
                        Vec2::new(0.92 * r, -half + 1.1 * band),
                        Vec2::new(0.92 * r, half - 1.1 * band),
                        Vec2::new(r, half - band),
                        Vec2::new(r, half - 0.04 * half),
                        Vec2::new(0.9 * r, half),
                        Vec2::new(0.0, half),
                    ],
                    &[
                        mesh::Corner::Sharp,
                        mesh::Corner::Fillet(0.05 * r),
                        mesh::Corner::Fillet(0.06 * r),
                        mesh::Corner::Fillet(0.05 * r),
                        mesh::Corner::Fillet(0.3 * r),
                        mesh::Corner::Fillet(0.3 * r),
                        mesh::Corner::Fillet(0.05 * r),
                        mesh::Corner::Fillet(0.06 * r),
                        mesh::Corner::Fillet(0.05 * r),
                    ],
                    false,
                );
                part.add(m, &mesh::revolve(&mesh::densify(&p, 1.2 * MM, false), 96).transformed(at));
            }
            _ => {
                let body = part.material(finish::cast_aluminium(rng));
                let insert = part.material(Material::plastic(self.tip, rng.range(&(0.28..0.42))).clearcoat(0.3, 0.2));
                let rim = (0.6 + 0.16 * self.shape.waist) * half;
                part.add(
                    body,
                    &mesh::revolve(
                        &mesh::rounded(
                            &[
                                Vec2::new(0.0, -rim),
                                Vec2::new(0.76 * r, -rim),
                                Vec2::new(0.68 * r, -0.3 * half),
                                Vec2::new(0.68 * r, 0.3 * half),
                                Vec2::new(0.76 * r, rim),
                                Vec2::new(0.0, rim),
                            ],
                            &[
                                mesh::Corner::Sharp,
                                mesh::Corner::Fillet(1.2 * MM),
                                mesh::Corner::Fillet(0.3 * r),
                                mesh::Corner::Fillet(0.3 * r),
                                mesh::Corner::Fillet(1.2 * MM),
                            ],
                            false,
                        ),
                        72,
                    )
                    .transformed(at),
                );
                for sign in [-1.0f32, 1.0] {
                    let tip = mesh::rounded(
                        &[
                            Vec2::new(0.0, sign * half),
                            Vec2::new(0.98 * r, sign * half),
                            Vec2::new(r, sign * (half - 0.03 * half)),
                            Vec2::new(r, sign * rim),
                            Vec2::new(0.0, sign * rim),
                        ],
                        &[mesh::Corner::Sharp, mesh::Corner::Fillet(0.16 * r), mesh::Corner::Fillet(0.05 * r), mesh::Corner::Sharp],
                        false,
                    );
                    let mut tip = mesh::densify(&tip, 2.0 * MM, false);
                    if sign > 0.0 {
                        tip.reverse();
                    }
                    part.add(insert, &mesh::revolve(&tip, 72).transformed(at));
                }
            }
        }
        part.hull(hull::transformed(&hull::cylinder(r, -half, half), at));
        let eye = Vec2::new(0.62 * r, 0.9 * r);
        let bottom = x - r;
        let top = x + r;
        self.add_handle(part, rng, bottom, top, eye, x + 0.3 * r);
    }

    fn add_handle(&self, part: &mut Part, rng: &mut Rng, head_bottom: f32, top: f32, eye: Vec2, end: f32) {
        match self.haft {
            Haft::Hickory => self.wooden_handle(part, rng, head_bottom, eye, end),
            Haft::Fiberglass => self.fiberglass_handle(part, rng, head_bottom, eye, end),
            Haft::SteelTube => self.tube_handle(part, rng, end),
            Haft::OnePiece => self.steel_shank(part, rng, head_bottom, top, eye, end),
        }
    }

    fn wooden_handle(&self, part: &mut Part, rng: &mut Rng, head_bottom: f32, eye: Vec2, end: f32) {
        let wood = part.material(hickory(rng));
        let n = 70;
        let (grip_y, grip_z) = (self.section.x, self.section.y);
        let (top_y, top_z) = (0.5 * eye.x, 0.5 * eye.y);
        let bend = self.bend;
        let path: Vec<Vec3> = (0..=n)
            .map(|i| {
                let s = i as f32 / n as f32;
                Vec3::new(end * s, 0.0, bend * (PI * s).sin() - 3.0 * MM * (1.0 - s).powi(6))
            })
            .collect();
        let half: Vec<Vec2> = (0..=n)
            .map(|i| {
                let s = i as f32 / n as f32;
                let waist = (-((s - 0.72) / 0.14).powi(2)).exp();
                let belly = (-((s - 0.2) / 0.2).powi(2)).exp();
                let flare = (1.0 - s / 0.09).max(0.0).powi(2);
                let y = lerp(0.8 * grip_y, grip_y, belly) * (1.0 - 0.14 * waist) + 2.4 * MM * flare;
                let z = lerp(0.8 * grip_z, grip_z, belly) * (1.0 - 0.14 * waist) + 3.6 * MM * flare;
                let butt = (s / 0.006).min(1.0).sqrt();
                let below = below_head(end * s, head_bottom, end);
                Vec2::new(lerp(top_y, y, below), lerp(top_z, z, below)) * butt
            })
            .collect();
        let (shape, hulls) = flat_bar(&path, &half, 2.3, 8);
        part.add(wood, &shape);
        part.hulls(hulls);
    }

    fn fiberglass_handle(&self, part: &mut Part, rng: &mut Rng, head_bottom: f32, eye: Vec2, end: f32) {
        let core_color = *rng.choose(&[
            Vec3::new(0.75, 0.5, 0.03),
            Vec3::new(0.05, 0.05, 0.06),
            Vec3::new(0.58, 0.05, 0.03),
            Vec3::new(0.05, 0.18, 0.08),
        ]);
        let core = part.material(Material::plastic(core_color, 0.22).clearcoat(1.0, 0.04));
        let grip = part.material(finish::rubber(rng, self.grip));
        let n = 60;
        let path: Vec<Vec3> = (0..=n).map(|i| Vec3::new(end * i as f32 / n as f32, 0.0, 0.0)).collect();
        let half: Vec<Vec2> = (0..=n)
            .map(|i| {
                let s = i as f32 / n as f32;
                let butt = (s / 0.005).min(1.0).sqrt();
                let below = below_head(end * s, head_bottom, end);
                Vec2::new(lerp(0.5 * eye.x, 8.2 * MM, below), lerp(0.5 * eye.y, 15.5 * MM, below)) * butt
            })
            .collect();
        let (shape, hulls) = flat_bar(&path, &half, 2.2, 8);
        part.add(core, &shape);
        part.hulls(hulls);
        part.add(grip, &self.ribbed_grip(end, self.grip_fraction));
        let collar_x = head_bottom - 22.0 * MM;
        let collar = grip_collar(eye, collar_x, head_bottom + 5.0 * MM);
        part.add(grip, &collar);
    }

    fn ribbed_grip(&self, end: f32, fraction: f32) -> Shape {
        let n = 120;
        let sides = 48;
        let len = fraction * end;
        let (y0, z0) = (self.section.x, self.section.y);
        let (pitch, depth) = (self.rib_pitch, self.rib_depth);
        let rows: Vec<Vec<Vec3>> = (0..=n)
            .map(|i| {
                let s = i as f32 / n as f32;
                let x = len * s;
                let ribs = 0.5 + 0.5 * (TAU * x / pitch).cos();
                let collar = ((s - 0.9) / 0.1).clamp(0.0, 1.0);
                let butt = (s / 0.012).min(1.0).sqrt();
                let flare = (1.0 - s / 0.16).max(0.0).powi(2);
                let taper = lerp(1.05, 0.86, s);
                (0..sides)
                    .map(|j| {
                        let theta = TAU * j as f32 / sides as f32;
                        let ribbed = depth * ribs * (1.0 - collar);
                        let r = superellipse_at(Vec2::new(y0 * taper, z0 * taper) + Vec2::splat(ribbed + 4.0 * MM * flare), 2.4, theta)
                            * butt
                            * lerp(1.0, 0.72, collar);
                        Vec3::new(x, r.x, r.y)
                    })
                    .collect()
            })
            .collect();
        mesh::loft(&rows)
    }

    fn tube_handle(&self, part: &mut Part, rng: &mut Rng, end: f32) {
        let tube = part.material(if rng.chance(0.5) { finish::chrome(rng) } else { finish::black_oxide(rng) });
        let grip = part.material(finish::rubber(rng, self.grip));
        let r = 0.82 * self.section.x;
        let along = Affine3A::from_rotation_z(-FRAC_PI_2);
        part.add(tube, &mesh::cylinder(r, 0.0, end, 0.5 * MM, 48).transformed(along));
        part.hull(hull::transformed(&hull::cylinder(r, 0.0, end), along));
        part.add(grip, &self.ribbed_grip(end, self.grip_fraction));
    }

    fn steel_shank(&self, part: &mut Part, rng: &mut Rng, head_bottom: f32, top: f32, eye: Vec2, end: f32) {
        let shank = if self.form == HammerForm::DeadBlow { finish::molded(rng, self.grip) } else { polished_steel(rng) };
        let steel = part.material(shank);
        let grip = part.material(finish::rubber(rng, self.grip));
        let n = 60;
        let body_end = top - 2.0 * MM;
        let path: Vec<Vec3> = (0..=n).map(|i| Vec3::new(body_end * i as f32 / n as f32, 0.0, 0.0)).collect();
        let half: Vec<Vec2> = (0..=n)
            .map(|i| {
                let s = i as f32 / n as f32;
                let below = below_head(body_end * s, head_bottom, body_end);
                Vec2::new(lerp(0.45 * eye.x, 7.0 * MM, below), lerp(0.48 * eye.y, 12.0 * MM, below))
            })
            .collect();
        let (shape, hulls) = flat_bar(&path, &half, 2.0, 8);
        part.add(steel, &shape);
        part.hulls(hulls);
        if rng.chance(0.5) || self.form == HammerForm::DeadBlow {
            part.add(grip, &self.ribbed_grip(end, self.grip_fraction));
        } else {
            self.stacked_leather(part, rng, end * self.grip_fraction);
        }
    }

    fn stacked_leather(&self, part: &mut Part, rng: &mut Rng, length: f32) {
        let leather = part.material(Material::plastic(Vec3::new(0.35, 0.18, 0.09), 0.58));
        let spacer = part.material(Material::plastic(Vec3::new(0.5, 0.08, 0.05), 0.45));
        let mut x = 2.0 * MM;
        let along = |y: f32| Affine3A::from_translation(Vec3::new(y, 0.0, 0.0)) * Affine3A::from_rotation_z(-FRAC_PI_2);
        let mut i = 0;
        while x < length {
            let t = rng.range(&(2.8..3.4)) * MM;
            let width = |x: f32| 13.0 * MM + 1.8 * MM * (PI * x / length).sin();
            let (slot, r) = if i % 11 == 0 { (spacer, width(x) + 0.1 * MM) } else { (leather, width(x) * rng.range(&(0.985..1.012))) };
            let ring = mesh::rounded(
                &[
                    Vec2::new(0.0, 0.0),
                    Vec2::new(r - 0.4 * MM, 0.0),
                    Vec2::new(r, 0.4 * MM),
                    Vec2::new(r, t - 0.4 * MM),
                    Vec2::new(r - 0.4 * MM, t),
                    Vec2::new(0.0, t),
                ],
                &[mesh::Corner::Sharp; 6],
                false,
            );
            let stretch = Affine3A::from_scale(Vec3::new(1.0, 1.0, 1.4));
            part.add(slot, &mesh::revolve(&ring, 40).transformed(along(x) * stretch));
            x += t;
            i += 1;
        }
        part.hull(hull::transformed(&hull::frustum(14.0 * MM, 0.0, 14.0 * MM, length), along(0.0)));
    }
}

fn eye_pocket(eye: Vec2, top: f32) -> Sdf {
    Sdf::extrude(Sdf2::rect(Vec2::ZERO, eye + Vec2::splat(0.9 * MM), 0.47 * eye.min_element()), Axis::X, top - 0.7 * MM, top + 1.0 * MM)
}

fn below_head(x: f32, head_bottom: f32, length: f32) -> f32 {
    ((head_bottom - x) / (0.16 * length)).clamp(0.0, 1.0)
}

fn grip_collar(eye: Vec2, from: f32, to: f32) -> Shape {
    let n = 24;
    let path: Vec<Vec3> = (0..=n).map(|i| Vec3::new(lerp(from, to, i as f32 / n as f32), 0.0, 0.0)).collect();
    let half: Vec<Vec2> = (0..=n)
        .map(|i| {
            let s = i as f32 / n as f32;
            let swell = (PI * s).sin();
            Vec2::new(0.5 * eye.x + (1.4 + 1.6 * swell) * MM, 0.5 * eye.y + (1.4 + 1.6 * swell) * MM)
        })
        .collect();
    flat_bar(&path, &half, 2.2, 6).0
}

fn pyramid(base: Vec3, half: f32, height: f32) -> Shape {
    let apex = Vec3::new(base.x, base.y, base.z + height);
    let corners = [
        Vec3::new(base.x - half, base.y - half, base.z),
        Vec3::new(base.x + half, base.y - half, base.z),
        Vec3::new(base.x + half, base.y + half, base.z),
        Vec3::new(base.x - half, base.y + half, base.z),
    ];
    let mut shape = Shape::new();
    for k in 0..4 {
        let (a, b) = (corners[k], corners[(k + 1) % 4]);
        shape.face([(a, Vec2::ZERO), (b, Vec2::ZERO), (apex, Vec2::ZERO)], &[[0, 1, 2]], true);
    }
    shape
}

fn polished_steel(rng: &mut Rng) -> Material {
    let r = rng.range(&(0.1..0.24));
    Material::metal(Vec3::new(0.6, 0.61, 0.63) * rng.range(&(0.94..1.02)), r)
        .with_finish(finish::blotches(rng.log_range(&(0.004..0.02)), 0.35, None, Some((r * 2.0).min(0.7))))
        .with_finish(FinishLayer {
            roughness: Some((r * 1.6).min(0.8)),
            ..FinishLayer::new(Mask::Scratches, rng.log_range(&(0.001..0.004))).strength(rng.range(&(0.3..0.7)))
        })
}

fn forged_black(rng: &mut Rng) -> Material {
    let shade = rng.range(&(0.05..0.1));
    Material::metal(Vec3::splat(shade), rng.range(&(0.45..0.62))).with_finish(finish::blotches(
        rng.log_range(&(0.006..0.02)),
        0.5,
        Some(Vec3::new(0.14, 0.1, 0.07)),
        Some(0.75),
    ))
}

fn superellipse_at(half: Vec2, power: f32, theta: f32) -> Vec2 {
    let (c, s) = (theta.cos(), theta.sin());
    let k = (c.abs().powf(power) + s.abs().powf(power)).powf(-1.0 / power);
    Vec2::new(k * c * half.x, k * s * half.y)
}

fn claw_outline(rip: bool, shape: HeadShape) -> Vec<Vec2> {
    let root = -22.0;
    let warp = |p: Vec2| {
        if p.y >= root {
            return p;
        }
        let along = (root - p.y) / 62.0;
        Vec2::new(p.x + (p.x - 17.0) * (shape.claw_drop - 1.0) * along.min(1.0), root + (p.y - root) * shape.claw_reach)
    };
    let mut p = vec![Vec2::new(20.0, 14.0), Vec2::new(21.0, -2.0), Vec2::new(19.0, -14.0)];
    let claw: Vec<Vec2> = if rip {
        let mut c = bezier(Vec2::new(16.0, -22.0), Vec2::new(2.0, -46.0), Vec2::new(-4.5, -101.0), 16);
        c.extend([Vec2::new(-6.5, -102.0), Vec2::new(-9.0, -98.0)]);
        c.extend(bezier(Vec2::new(-9.0, -98.0), Vec2::new(-14.0, -50.0), Vec2::new(-19.0, -22.0), 16));
        c
    } else {
        let mut c = bezier(Vec2::new(17.0, -20.0), Vec2::new(14.0, -68.0), Vec2::new(-40.0, -84.0), 18);
        c.extend([Vec2::new(-44.0, -83.0), Vec2::new(-44.0, -78.0)]);
        c.extend(bezier(Vec2::new(-44.0, -78.0), Vec2::new(-14.0, -58.0), Vec2::new(-21.0, -22.0), 18));
        c
    };
    p.extend(claw.into_iter().map(warp));
    p.extend([
        Vec2::new(-32.0, -14.0),
        Vec2::new(-34.0, -8.0),
        Vec2::new(-34.0, 12.0),
        Vec2::new(-27.0, 15.0),
        Vec2::new(-14.0, 16.0),
        Vec2::new(18.0, 16.0),
    ]);
    p
}

fn plan_cuts(rip: bool, k: f32, half_w: f32, split: f32, reach: f32) -> Vec<Sdf> {
    let (root, tip) = if rip { (-30.0 * k, (-22.0 - 81.0 * reach) * k) } else { (-26.0 * k, (-22.0 - 64.0 * reach) * k) };
    let w = half_w;
    let slot_end = split * w;
    let v = [Vec2::new(0.0, root), Vec2::new(slot_end, tip - 2.0 * MM), Vec2::new(-slot_end, tip - 2.0 * MM)];
    let vee = Sdf::extrude(Sdf2::polygon(&v), Axis::X, -60.0 * k, 40.0 * k);
    let waist = 1.12 * w;
    let side_cut = |sign: f32| {
        let outline = [
            Vec2::new(sign * w, root + 8.0 * k),
            Vec2::new(sign * 0.9 * w, 0.5 * (root + tip)),
            Vec2::new(sign * 0.98 * w, tip - 3.0 * MM),
            Vec2::new(sign * waist * 2.0, tip - 3.0 * MM),
            Vec2::new(sign * waist * 2.0, root + 8.0 * k),
        ];
        Sdf::extrude(Sdf2::polygon(&outline), Axis::X, -60.0 * k, 40.0 * k)
    };
    vec![vee, side_cut(1.0), side_cut(-1.0)]
}

pub fn hammer(rng: &mut Rng) -> Part {
    Hammer::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum KnifeForm {
    SnapOff,
    Retractable,
    Fixed,
    BoxCutter,
}

#[derive(Clone, Debug)]
pub struct UtilityKnife {
    pub form: KnifeForm,
    pub length: f32,
    pub height: f32,
    pub thick: f32,
    pub reach: f32,
    pub color: Vec3,
    pub accent: Vec3,
    pub die_cast: bool,
    pub blade_height: f32,
    pub blade_thick: f32,
    pub segment: f32,
    pub angle: f32,
    pub belly: f32,
    pub nose: f32,
    pub tail: f32,
    pub inlay: Option<f32>,
    pub screws: u32,
    pub cap: f32,
    pub track: Vec2,
    pub tooth: f32,
}

const TRAPEZOID_LENGTH: f32 = 61.0 * MM;

impl UtilityKnife {
    pub fn sample(rng: &mut Rng) -> Self {
        let form =
            rng.weighted(&[(KnifeForm::SnapOff, 4.0), (KnifeForm::Retractable, 4.0), (KnifeForm::Fixed, 1.5), (KnifeForm::BoxCutter, 1.5)]);
        let (blade_height, blade_thick, segment, length, height, thick) = match form {
            KnifeForm::SnapOff => {
                let (bh, bt, seg, lr): (f32, f32, f32, (f32, f32)) =
                    *rng.choose(&[(9.0, 0.38, 7.0, (125.0, 150.0)), (18.0, 0.5, 13.0, (155.0, 185.0)), (25.0, 0.7, 15.0, (175.0, 215.0))]);
                (bh, bt, seg, rng.range(&(lr.0..lr.1)), bh + rng.range(&(6.0..12.0)), bh * 0.3 + rng.range(&(9.0..14.0)))
            }
            KnifeForm::Retractable | KnifeForm::Fixed => {
                (19.0, rng.range(&(0.55..0.68)), 0.0, rng.range(&(140.0..185.0)), rng.range(&(27.0..38.0)), rng.range(&(15.0..23.0)))
            }
            KnifeForm::BoxCutter => {
                (19.0, rng.range(&(0.4..0.6)), 0.0, rng.range(&(120.0..155.0)), rng.range(&(22.0..30.0)), rng.range(&(8.0..11.0)))
            }
        };
        let reach = match form {
            KnifeForm::Fixed => rng.range(&(16.0..30.0)),
            KnifeForm::SnapOff => rng.range(&(30.0..70.0)),
            _ => rng.range(&(20.0..40.0)),
        };
        let color = *rng.choose(&[
            Vec3::new(0.75, 0.55, 0.02),
            Vec3::new(0.78, 0.3, 0.02),
            Vec3::new(0.03, 0.12, 0.45),
            Vec3::new(0.5, 0.03, 0.02),
            Vec3::new(0.05, 0.28, 0.08),
            Vec3::splat(0.03),
        ]);
        let die_cast = match form {
            KnifeForm::Fixed => rng.chance(0.75),
            KnifeForm::Retractable => rng.chance(0.55),
            _ => false,
        };
        let metal_box = form == KnifeForm::BoxCutter;
        Self {
            form,
            length: length * MM,
            height: height * MM,
            thick: thick * MM,
            reach: reach * MM,
            color: if metal_box { Vec3::splat(0.7) } else { color },
            accent: *rng.choose(&[
                Vec3::splat(0.025),
                Vec3::splat(0.025),
                Vec3::splat(0.04),
                Vec3::new(0.32, 0.32, 0.3),
                Vec3::new(0.7, 0.45, 0.02),
            ]),
            die_cast,
            blade_height: blade_height * MM,
            blade_thick: blade_thick * MM,
            segment: segment * MM,
            angle: rng.range(&(55.0..62.0f32)).to_radians(),
            belly: rng.range(&(0.0..1.0)),
            nose: rng.range(&(0.0..1.0)),
            tail: rng.range(&(0.2..1.0)),
            inlay: (!metal_box && form != KnifeForm::SnapOff && rng.chance(0.75)).then(|| rng.range(&(0.45..0.75))),
            cap: rng.range(&(0.08..0.16)),
            track: Vec2::new(rng.range(&(0.25..0.4)), rng.range(&(0.86..0.94))),
            tooth: rng.range(&(1.8..3.2)) * MM,
            screws: if die_cast || metal_box { rng.below(3) as u32 + 1 } else { 0 },
        }
    }

    fn describe(&self) -> String {
        let form = match self.form {
            KnifeForm::SnapOff => format!("snap-off {:.0} mm", self.blade_height / MM),
            KnifeForm::Retractable => "retractable".to_string(),
            KnifeForm::Fixed => "fixed-blade".to_string(),
            KnifeForm::BoxCutter => "box cutter".to_string(),
        };
        let body = if self.die_cast {
            "die-cast"
        } else if self.form == KnifeForm::BoxCutter {
            "pressed steel"
        } else {
            "plastic"
        };
        format!("Utility knife {form} {:.0} mm, {body} body", self.length / MM)
    }

    fn outline(&self) -> Vec<Vec2> {
        let (l, h) = (self.length, self.height);
        let (belly, nose, tail) = (self.belly, self.nose, self.tail);
        let pts = match self.form {
            KnifeForm::SnapOff => vec![
                Vec2::new(0.0, 0.0),
                Vec2::new(0.92 * l, 0.0),
                Vec2::new(l, 0.08 * h),
                Vec2::new(l, 0.72 * h),
                Vec2::new(0.9 * l, h),
                Vec2::new(0.0, h),
            ],
            KnifeForm::BoxCutter => vec![
                Vec2::new(0.0, 0.0),
                Vec2::new(0.88 * l, 0.0),
                Vec2::new(l, 0.2 * h),
                Vec2::new(l, 0.82 * h),
                Vec2::new(0.9 * l, h),
                Vec2::new(0.0, h),
            ],
            _ => {
                let drop = (0.1 + 0.16 * belly) * h;
                vec![
                    Vec2::new(0.0, (0.12 + 0.1 * tail) * h),
                    Vec2::new(0.3 * l, -drop),
                    Vec2::new(0.78 * l, 0.02 * h),
                    Vec2::new(l, (0.16 + 0.1 * nose) * h),
                    Vec2::new(l, (0.8 - 0.12 * nose) * h),
                    Vec2::new(0.72 * l, h),
                    Vec2::new(0.1 * l, h + 0.05 * h * belly),
                    Vec2::new(0.0, (0.72 + 0.12 * tail) * h),
                ]
            }
        };
        let radii = match self.form {
            KnifeForm::SnapOff => vec![0.45 * h, 0.2 * h, 1.2 * MM, 0.2 * h, 0.2 * h, 0.45 * h],
            KnifeForm::BoxCutter => vec![0.12 * h, 0.3 * h, 1.2 * MM, 0.2 * h, 0.2 * h, 0.12 * h],
            _ => vec![0.3 * h, 0.8 * l, 0.5 * l, 1.5 * MM, 2.0 * MM, 0.5 * l, 0.3 * l, 0.3 * h],
        };
        let corners: Vec<mesh::Corner> = radii.into_iter().map(mesh::Corner::Fillet).collect();
        mesh::densify(&mesh::rounded(&pts, &corners, true), 2.0 * MM, true)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mut part = Part::new("utility_knife", self.describe());
        self.add_body(&mut part, rng);
        let retracts = self.form != KnifeForm::Fixed;
        let link =
            if retracts { part.joint("blade", Joint::prismatic("blade", 0, 0, Vec3::X, 0.0..self.reach).held().at_rest(0.35)) } else { 0 };
        self.add_blade(&mut part, rng, link);
        if retracts {
            self.add_slider(&mut part, rng, link);
        }
        part.symmetry(Symmetry::none());
        part
    }

    fn add_body(&self, part: &mut Part, rng: &mut Rng) {
        let outline = self.outline();
        let t = self.thick;
        let metal_box = self.form == KnifeForm::BoxCutter;
        let material = if metal_box {
            finish::zinc_plated(rng)
        } else if self.die_cast {
            finish::powder_coat(rng, self.color)
        } else {
            finish::molded(rng, self.color)
        };
        let slot = part.material(material);
        let edge = if metal_box { 0.4 * MM } else { (0.24 * t).min(0.22 * self.height) };
        let mesher = Mesher { cell: 0.42 * MM, tolerance: 0.15 };
        part.add(slot, &mesher.mesh(&rounded_extrude(&outline, Axis::Y, -0.5 * t, 0.5 * t, edge)));
        if !metal_box {
            let seam = part.material(Material::plastic(Vec3::splat(0.02), 0.6));
            part.add(seam, &mesh::plate_xz(&mesh::offset(&outline, 0.05 * MM), &[], -0.07 * MM, 0.07 * MM, 0.0));
        }
        part.hull(outline.iter().flat_map(|p| [Vec3::new(p.x, -0.5 * t, p.y), Vec3::new(p.x, 0.5 * t, p.y)]).collect());
        if let Some(share) = self.inlay {
            let rubber = part.material(finish::rubber(rng, self.accent));
            let inset = mesh::offset(&outline, -(edge + 1.0 * MM));
            let cut = inset.iter().copied().filter(|p| p.x < share * self.length).collect::<Vec<_>>();
            for sign in [-1.0f32, 1.0] {
                let (y0, y1) =
                    if sign > 0.0 { (0.5 * t - 0.2 * MM, 0.5 * t + 0.55 * MM) } else { (-0.5 * t - 0.55 * MM, -0.5 * t + 0.2 * MM) };
                part.add(rubber, &mesh::plate_xz(&cut, &[], y0, y1, 0.35 * MM));
            }
        }
        if self.form == KnifeForm::SnapOff {
            self.add_snap_details(part, rng);
        }
        self.add_nose(part, rng);
        self.add_screws(part, rng);
    }

    fn add_snap_details(&self, part: &mut Part, rng: &mut Rng) {
        let (l, h, t) = (self.length, self.height, self.thick);
        let edge = (0.24 * t).min(0.22 * h);
        let (x0, x1) = (self.track.x * l, self.track.y * l);
        let (z0, z1) = (edge + 0.6 * MM, h - edge - 0.6 * MM);
        let teeth = ((x1 - x0) / self.tooth) as u32;
        let mut rack = vec![Vec2::new(x0, z0), Vec2::new(x1, z0)];
        for k in (0..teeth).rev() {
            let x = x0 + (k + 1) as f32 * self.tooth;
            rack.extend([Vec2::new(x, z1), Vec2::new(x - 0.5 * self.tooth, z1 - 0.9 * MM)]);
        }
        rack.push(Vec2::new(x0, z1));
        let steel = part.material(finish::black_oxide(rng));
        for (y0, y1) in [(0.5 * t - 0.03 * MM, 0.5 * t + 0.22 * MM), (-0.5 * t - 0.22 * MM, -0.5 * t + 0.03 * MM)] {
            part.add(steel, &mesh::plate_xz(&rack, &[], y0, y1, 0.08 * MM));
        }
        let pad = 0.2 * MM;
        let tail = mesh::rounded(
            &[Vec2::new(-pad, -pad), Vec2::new(self.cap * l, -pad), Vec2::new(self.cap * l, h + pad), Vec2::new(-pad, h + pad)],
            &[
                mesh::Corner::Fillet(0.42 * h),
                mesh::Corner::Fillet(1.0 * MM),
                mesh::Corner::Fillet(1.0 * MM),
                mesh::Corner::Fillet(0.42 * h),
            ],
            true,
        );
        let cap = part.material(Material::plastic(self.accent, rng.range(&(0.35..0.55))));
        let mesher = Mesher { cell: 0.42 * MM, tolerance: 0.15 };
        part.add(cap, &mesher.mesh(&rounded_extrude(&tail, Axis::Y, -0.5 * t - pad, 0.5 * t + pad, edge)));
    }

    fn add_nose(&self, part: &mut Part, rng: &mut Rng) {
        let (l, h, t) = (self.length, self.height, self.thick);
        let m = part.material(finish::machined_steel(rng, Grain::None));
        let z0 = 0.5 * (h - self.blade_height) + 0.02 * h;
        let w = (0.09 * t).max(1.3 * MM);
        part.add(
            m,
            &mesh::rounded_box(
                Vec3::new(l - 2.5 * MM, -w, z0 - 0.6 * MM),
                Vec3::new(l + 1.2 * MM, w, z0 + self.blade_height + 0.6 * MM),
                0.45 * MM,
            ),
        );
    }

    fn add_screws(&self, part: &mut Part, rng: &mut Rng) {
        if self.screws == 0 {
            return;
        }
        let m = part.material(finish::black_oxide(rng));
        for k in 0..self.screws {
            let f = 0.25 + 0.5 * (k as f32 + 0.5) / self.screws as f32;
            let centre = Vec3::new(f * self.length, 0.5 * self.thick, 0.45 * self.height);
            let at = Affine3A::from_translation(centre);
            part.add(m, &mesh::cylinder(2.8 * MM, 0.0, 0.5 * MM, 0.15 * MM, 24).transformed(at));
            part.add(m, &mesh::cuboid(Vec3::new(-2.0 * MM, 0.5 * MM, -0.3 * MM), Vec3::new(2.0 * MM, 0.55 * MM, 0.3 * MM)).transformed(at));
        }
    }

    fn blade_outline(&self, tip: f32, z0: f32) -> Vec<Vec2> {
        let bh = self.blade_height;
        let lean = bh / self.angle.tan();
        match self.form {
            KnifeForm::SnapOff => {
                let n = 8.0;
                vec![
                    Vec2::new(tip - n * self.segment - lean, z0),
                    Vec2::new(tip, z0),
                    Vec2::new(tip - lean, z0 + bh),
                    Vec2::new(tip - n * self.segment - lean, z0 + bh),
                ]
            }
            _ => {
                let rear = tip - TRAPEZOID_LENGTH;
                let slope = lean;
                let notch = |x: f32| {
                    vec![
                        Vec2::new(x - 2.5 * MM, z0 + bh),
                        Vec2::new(x - 1.2 * MM, z0 + bh - 2.3 * MM),
                        Vec2::new(x + 1.2 * MM, z0 + bh - 2.3 * MM),
                        Vec2::new(x + 2.5 * MM, z0 + bh),
                    ]
                };
                let mut p = vec![Vec2::new(rear, z0), Vec2::new(tip, z0), Vec2::new(tip - slope, z0 + bh)];
                p.extend(notch(tip - 0.62 * TRAPEZOID_LENGTH));
                p.extend(notch(tip - 0.28 * TRAPEZOID_LENGTH));
                p.push(Vec2::new(rear + slope, z0 + bh));
                p
            }
        }
    }

    fn add_blade(&self, part: &mut Part, rng: &mut Rng, link: usize) {
        let retracts = link != 0;
        let tip = if retracts { self.length - 2.0 * MM } else { self.length + self.reach };
        let z0 = 0.5 * (self.height - self.blade_height) + 0.02 * self.height;
        let steel = part.material_on(link, finish::ground_steel(rng, Grain::U));
        let half = 0.5 * self.blade_thick;
        let mut outline = self.blade_outline(tip, z0);
        outline.reverse();
        if mesh::area2(&outline) < 0.0 {
            outline.reverse();
        }
        let (shape, hull) = slab(&outline, &[], -half, half, 0.12 * MM);
        part.add(steel, &shape);
        part.hull_on(link, hull);
        let score = part.material_on(link, Material::metal(Vec3::splat(0.22), 0.4));
        if self.form == KnifeForm::SnapOff {
            self.add_score_lines(part, score, tip, z0, half);
        } else {
            let x = tip - 0.5 * TRAPEZOID_LENGTH;
            for y in [-half - 0.01 * MM, half + 0.005 * MM] {
                let line = [
                    Vec2::new(x - 0.15 * MM, z0),
                    Vec2::new(x + 0.15 * MM, z0),
                    Vec2::new(x + 0.15 * MM, z0 + self.blade_height),
                    Vec2::new(x - 0.15 * MM, z0 + self.blade_height),
                ];
                part.add(score, &mesh::plate_xz(&line, &[], y, y + 0.005 * MM, 0.0));
            }
        }
    }

    fn add_score_lines(&self, part: &mut Part, score: usize, tip: f32, z0: f32, half: f32) {
        let bh = self.blade_height;
        let lean = bh / self.angle.tan();
        for k in 1..9 {
            let x = tip - k as f32 * self.segment;
            let band = [
                Vec2::new(x - 0.12 * MM, z0),
                Vec2::new(x + 0.12 * MM, z0),
                Vec2::new(x + 0.12 * MM - lean, z0 + bh),
                Vec2::new(x - 0.12 * MM - lean, z0 + bh),
            ];
            for y in [-half - 0.01 * MM, half + 0.005 * MM] {
                part.add(score, &mesh::plate_xz(&band, &[], y, y + 0.005 * MM, 0.0));
            }
        }
    }

    fn add_slider(&self, part: &mut Part, rng: &mut Rng, link: usize) {
        let button = part.material_on(link, Material::plastic(self.accent, 0.42));
        let (l, h) = (self.length, self.height);
        let top = h + if self.form == KnifeForm::BoxCutter { 0.0 } else { 0.04 * h };
        let width = 0.42 * self.thick;
        let bx = l * rng.range(&(0.42..0.62));
        let long = 18.0 * MM * (0.8 + 0.5 * self.thick / (18.0 * MM));
        part.add(button, &mesh::rounded_box(Vec3::new(bx, -width, top - 2.5 * MM), Vec3::new(bx + long, width, top + 3.5 * MM), 1.3 * MM));
        let ridges = ((long - 4.0 * MM) / (3.0 * MM)) as u32;
        for k in 0..ridges {
            let rx = bx + 2.5 * MM + 3.0 * MM * k as f32;
            part.add(
                button,
                &mesh::rounded_box(
                    Vec3::new(rx, -0.9 * width, top + 3.2 * MM),
                    Vec3::new(rx + 1.4 * MM, 0.9 * width, top + 4.2 * MM),
                    0.35 * MM,
                ),
            );
        }
        part.hull_on(link, hull::cuboid(Vec3::new(bx, -width, top - 2.5 * MM), Vec3::new(bx + long, width, top + 4.2 * MM)));
    }
}

pub fn utility_knife(rng: &mut Rng) -> Part {
    UtilityKnife::sample(rng).build(rng)
}
