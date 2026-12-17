use std::f32::consts::{FRAC_PI_2, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::{Material, Rng, Symmetry};

use super::lathe::{self, Body, Decor, Lip, Motif, Paint, Relief, Tint, Turned, Wall};
use crate::metric::{MM, range_mm};
use crate::{Part, finish, mesh};

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MugForm {
    Seidel,
    Dimple,
    Mass,
    Paneled,
    Footed,
    Stoneware,
    Tankard,
    Copper,
}

impl MugForm {
    pub const ALL: [Self; 8] =
        [Self::Seidel, Self::Dimple, Self::Mass, Self::Paneled, Self::Footed, Self::Stoneware, Self::Tankard, Self::Copper];

    pub fn name(self) -> &'static str {
        match self {
            Self::Seidel => "Straight beer seidel",
            Self::Dimple => "Dimpled pint mug",
            Self::Mass => "Thumbprint litre mug",
            Self::Paneled => "Paneled beer mug",
            Self::Footed => "Footed beer mug",
            Self::Stoneware => "Stoneware beer stein",
            Self::Tankard => "Metal tankard",
            Self::Copper => "Hammered copper mug",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MugMaterial {
    Glass(Tint),
    Stoneware(Vec3),
    Pewter,
    Stainless,
    Copper,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum HandleShape {
    D,
    Ear,
    Pulled,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Handle {
    pub shape: HandleShape,
    pub top: f32,
    pub bottom: f32,
    pub reach: f32,
    pub width: f32,
    pub thick: f32,
    pub flare: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lid {
    pub overhang: f32,
    pub seat: f32,
    pub rise: f32,
    pub thumb: f32,
}

impl Lid {
    fn sample(rng: &mut Rng) -> Self {
        Self {
            overhang: range_mm(rng, 1.0, 3.5),
            seat: range_mm(rng, 2.0, 4.5),
            rise: range_mm(rng, 5.0, 14.0),
            thumb: range_mm(rng, 3.5, 7.0),
        }
    }
}

#[derive(Clone, Debug)]
pub struct BeerMug {
    pub form: MugForm,
    pub height: f32,
    pub rim: f32,
    pub base: f32,
    pub wall: f32,
    pub wall_low: f32,
    pub bottom: f32,
    pub heel: f32,
    pub kick: f32,
    pub foot: Option<(f32, f32)>,
    pub belly: f32,
    pub lid: Option<Lid>,
    pub lip: Lip,
    pub material: MugMaterial,
    pub relief: Relief,
    pub decors: Vec<Decor>,
    pub handle: Handle,
    pub fill: Option<(f32, String, Vec3)>,
}

impl BeerMug {
    pub fn sample(rng: &mut Rng) -> Self {
        let form = *rng.choose(&MugForm::ALL);
        Self::new(form, rng)
    }

    pub fn new(form: MugForm, rng: &mut Rng) -> Self {
        let mut s = match form {
            MugForm::Seidel => Self::glass_body(form, rng, (122.0, 168.0), (70.0, 92.0), 0.9, (2.8, 4.4), (9.0, 16.0)),
            MugForm::Dimple => Self::glass_body(form, rng, (118.0, 142.0), (86.0, 98.0), 0.88, (3.0, 4.2), (10.0, 16.0)),
            MugForm::Mass => Self::glass_body(form, rng, (190.0, 212.0), (98.0, 112.0), 0.97, (4.0, 6.0), (14.0, 24.0)),
            MugForm::Paneled => Self::glass_body(form, rng, (120.0, 172.0), (76.0, 96.0), 0.92, (3.2, 5.0), (10.0, 18.0)),
            MugForm::Footed => Self::glass_body(form, rng, (135.0, 185.0), (68.0, 88.0), 0.82, (2.6, 4.0), (10.0, 18.0)),
            MugForm::Stoneware => Self::thick_body(form, rng),
            MugForm::Tankard | MugForm::Copper => Self::metal_body(form, rng),
        };
        s.apply_style(rng);
        s
    }

    fn glass_body(form: MugForm, rng: &mut Rng, h: (f32, f32), d: (f32, f32), taper: f32, wall: (f32, f32), bottom: (f32, f32)) -> Self {
        let height = range_mm(rng, h.0, h.1);
        let rim = range_mm(rng, d.0, d.1);
        let base = rim * rng.range(&(taper - 0.05..taper + 0.04)).min(1.0);
        let wall_rim = range_mm(rng, wall.0, wall.1);
        let tint = if rng.chance(0.82) { Tint::Clear } else { *rng.choose(&[Tint::Amber, Tint::Smoke, Tint::Emerald, Tint::Cobalt]) };
        Self {
            form,
            height,
            rim,
            base,
            wall: wall_rim,
            wall_low: wall_rim * rng.range(&(1.1..1.45)),
            bottom: range_mm(rng, bottom.0, bottom.1),
            heel: range_mm(rng, 3.0, 7.0),
            kick: range_mm(rng, 0.4, 1.4),
            foot: None,
            belly: 0.0,
            lid: None,
            lip: Lip::FirePolished,
            material: MugMaterial::Glass(tint),
            relief: Relief::Plain,
            decors: Vec::new(),
            handle: Handle { shape: HandleShape::D, top: 0.0, bottom: 0.0, reach: 0.0, width: 0.0, thick: 0.0, flare: 0.0 },
            fill: None,
        }
    }

    fn thick_body(form: MugForm, rng: &mut Rng) -> Self {
        let (_, color) = *rng.choose(&[
            ("salt glaze grey", Vec3::new(0.46, 0.46, 0.44)),
            ("cream", Vec3::new(0.76, 0.7, 0.56)),
            ("brown", Vec3::new(0.26, 0.15, 0.08)),
            ("slate blue", Vec3::new(0.18, 0.24, 0.32)),
        ]);
        let height = range_mm(rng, 130.0, 205.0);
        let rim = range_mm(rng, 80.0, 106.0);
        Self {
            form,
            height,
            rim,
            base: rim * rng.range(&(0.92..1.08)),
            wall: range_mm(rng, 4.5, 7.0),
            wall_low: range_mm(rng, 5.5, 8.5),
            bottom: range_mm(rng, 7.0, 12.0),
            heel: range_mm(rng, 3.0, 6.0),
            kick: range_mm(rng, 0.5, 1.5),
            foot: None,
            belly: 0.0,
            lid: None,
            lip: Lip::Bead(range_mm(rng, 0.4, 1.3)),
            material: MugMaterial::Stoneware(color),
            relief: Relief::Plain,
            decors: Vec::new(),
            handle: Handle { shape: HandleShape::Ear, top: 0.0, bottom: 0.0, reach: 0.0, width: 0.0, thick: 0.0, flare: 0.0 },
            fill: None,
        }
    }

    fn metal_body(form: MugForm, rng: &mut Rng) -> Self {
        let (h, d, material) = match form {
            MugForm::Copper => ((84.0, 108.0), (78.0, 96.0), MugMaterial::Copper),
            _ => ((105.0, 152.0), (74.0, 92.0), if rng.chance(0.5) { MugMaterial::Pewter } else { MugMaterial::Stainless }),
        };
        let height = range_mm(rng, h.0, h.1);
        let rim = range_mm(rng, d.0, d.1);
        let wall = range_mm(rng, 0.8, 1.6);
        let relief = if form == MugForm::Copper {
            let depth = range_mm(rng, 0.25, 0.6);
            Relief::hammered(rng, 0.5 * rim, 6.0 * MM, height - 5.0 * MM, depth)
        } else {
            Relief::Plain
        };
        Self {
            form,
            height,
            rim,
            base: rim * rng.range(&(0.92..1.1)),
            wall,
            wall_low: wall,
            bottom: range_mm(rng, 1.2, 3.0),
            heel: range_mm(rng, 1.5, 4.0),
            kick: range_mm(rng, 0.8, 2.5),
            foot: None,
            belly: 0.0,
            lid: None,
            lip: Lip::Bead(range_mm(rng, 0.5, 1.1)),
            material,
            relief,
            decors: Vec::new(),
            handle: Handle { shape: HandleShape::Pulled, top: 0.0, bottom: 0.0, reach: 0.0, width: 0.0, thick: 0.0, flare: 0.0 },
            fill: None,
        }
    }

    fn apply_style(&mut self, rng: &mut Rng) {
        let h = self.height;
        match self.form {
            MugForm::Seidel => {
                self.fill = self.fill_mark(rng);
                self.lid = rng.chance(0.25).then(|| Lid::sample(rng));
            }
            MugForm::Dimple => {
                let (y0, y1) = (range_mm(rng, 8.0, 14.0), h * rng.range(&(0.8..0.9)));
                let count = rng.count(&(10..15));
                let pitch = TAU * 0.5 * self.rim / count as f32;
                let rows = (((y1 - y0) / (pitch * 0.92)) as u32).clamp(3, 9);
                self.relief = Relief::Dimples { count, rows, y0, y1, depth: range_mm(rng, 1.4, 2.4) };
            }
            MugForm::Mass => {
                let (y0, y1) = (range_mm(rng, 14.0, 26.0), h * rng.range(&(0.78..0.88)));
                self.relief =
                    Relief::Dimples { count: rng.count(&(7..12)), rows: rng.count(&(2..4)), y0, y1, depth: range_mm(rng, 2.0, 3.6) };
                self.fill = self.fill_mark(rng);
            }
            MugForm::Paneled => {
                self.relief = Relief::Panels {
                    count: rng.count(&(8..15)),
                    y0: range_mm(rng, 8.0, 16.0),
                    y1: h * rng.range(&(0.78..0.92)),
                    arch: range_mm(rng, 0.0, 9.0),
                    soft: range_mm(rng, 0.1, 0.5),
                };
                self.fill = rng.chance(0.4).then(|| self.fill_mark(rng)).flatten();
            }
            MugForm::Footed => {
                self.heel = range_mm(rng, 2.0, 4.0);
                self.foot = Some((range_mm(rng, 4.0, 10.0), range_mm(rng, 3.0, 7.0)));
                self.relief = if rng.chance(0.5) {
                    Relief::Flutes {
                        count: rng.count(&(16..30)),
                        y0: range_mm(rng, 14.0, 24.0),
                        y1: h * rng.range(&(0.45..0.72)),
                        depth: range_mm(rng, 0.8, 1.6),
                    }
                } else {
                    Relief::Plain
                };
            }
            MugForm::Stoneware => {
                if rng.chance(0.65) {
                    self.stoneware_bands(rng);
                }
                self.belly = range_mm(rng, 0.0, 6.0);
                self.foot = rng.chance(0.6).then(|| (range_mm(rng, 2.0, 5.0), range_mm(rng, 4.0, 9.0)));
                self.lid = rng.chance(0.55).then(|| Lid::sample(rng));
            }
            MugForm::Tankard => {
                if rng.chance(0.5) {
                    self.foot = Some((range_mm(rng, 2.0, 7.0), range_mm(rng, 3.0, 8.0)));
                }
                if rng.chance(0.6) {
                    let y0 = self.foot.map_or(range_mm(rng, 4.0, 10.0), |(_, step)| step + range_mm(rng, 8.0, 14.0));
                    self.relief = Relief::Rings {
                        pitch: range_mm(rng, 4.0, 8.0),
                        y0,
                        y1: y0 + range_mm(rng, 8.0, 16.0),
                        depth: range_mm(rng, 0.3, 0.7),
                    };
                }
            }
            MugForm::Copper => {
                if rng.chance(0.5) {
                    self.foot = Some((range_mm(rng, 2.0, 5.0), range_mm(rng, 2.5, 6.0)));
                }
                if rng.chance(0.5) {
                    self.belly = range_mm(rng, 4.0, 10.0);
                    self.base = self.rim * rng.range(&(0.9..1.0));
                }
            }
        }
        self.handle = self.sample_handle(rng);
    }

    fn fill_mark(&self, rng: &mut Rng) -> Option<(f32, String, Vec3)> {
        let capacity = self.capacity();
        let nominal =
            [0.25e-3, 0.3e-3, 0.4e-3, 0.5e-3, 0.568e-3, 1.0e-3].into_iter().filter(|v| *v < 0.93 * capacity).fold(0.0f32, f32::max);
        if nominal <= 0.0 {
            return None;
        }
        let text =
            if (nominal - 0.568e-3).abs() < 1e-6 { "568ML".to_string() } else { format!("{:.2}L", nominal * 1000.0).replace("0L", "L") };
        let ink = if rng.chance(0.75) { Vec3::new(0.85, 0.85, 0.82) } else { Vec3::new(0.05, 0.05, 0.05) };
        Some((nominal, text, ink))
    }

    fn stoneware_bands(&mut self, rng: &mut Rng) {
        let h = self.height;
        let blue = Vec3::new(0.05, 0.12, 0.42);
        let (ya, yb) = (h * rng.range(&(0.25..0.4)), h * rng.range(&(0.55..0.72)));
        let motif = match rng.below(3) {
            0 => Motif::Leaves(rng.count(&(8..16))),
            1 => Motif::Scales(rng.count(&(10..20))),
            _ => Motif::Zigzag(rng.count(&(8..16))),
        };
        self.decors.push(Decor { y0: ya, y1: yb, paint: Paint::Enamel(blue), motif });
        let line = range_mm(rng, 1.5, 3.5);
        for y in [ya - 2.5 * line, yb + 1.5 * line] {
            self.decors.push(Decor::band(y, y + line, Paint::Enamel(blue)));
        }
        if rng.chance(0.5) {
            self.relief = Relief::Rings {
                pitch: range_mm(rng, 4.5, 8.0),
                y0: h - range_mm(rng, 18.0, 30.0),
                y1: h - range_mm(rng, 3.0, 8.0),
                depth: range_mm(rng, 0.7, 1.4),
            };
        }
    }

    fn sample_handle(&self, rng: &mut Rng) -> Handle {
        let h = self.height;
        let (shape, reach, width, thick) = match self.form {
            MugForm::Mass => (HandleShape::D, range_mm(rng, 40.0, 54.0), range_mm(rng, 18.0, 28.0), range_mm(rng, 13.0, 20.0)),
            MugForm::Dimple => (HandleShape::Ear, range_mm(rng, 30.0, 42.0), range_mm(rng, 13.0, 20.0), range_mm(rng, 8.0, 12.0)),
            MugForm::Stoneware => (HandleShape::Ear, range_mm(rng, 30.0, 46.0), range_mm(rng, 15.0, 24.0), range_mm(rng, 8.0, 13.0)),
            MugForm::Tankard => (HandleShape::Pulled, range_mm(rng, 26.0, 38.0), range_mm(rng, 11.0, 18.0), range_mm(rng, 2.5, 5.0)),
            MugForm::Copper => (HandleShape::Pulled, range_mm(rng, 24.0, 34.0), range_mm(rng, 10.0, 16.0), range_mm(rng, 2.0, 3.5)),
            _ => (
                *rng.choose(&[HandleShape::D, HandleShape::Ear]),
                range_mm(rng, 32.0, 46.0),
                range_mm(rng, 12.0, 20.0),
                range_mm(rng, 8.0, 13.0),
            ),
        };
        let margin = (0.13 * h).clamp(16.0 * MM, 34.0 * MM);
        Handle {
            shape,
            top: h - margin * rng.range(&(0.9..1.2)),
            bottom: (self.bottom + rng.range(&(12.0..26.0)) * MM).min(0.4 * h),
            reach,
            width,
            thick,
            flare: rng.range(&(0.25..0.7)),
        }
    }

    fn radius_at(&self, y: f32) -> f32 {
        let (rb, rr) = (0.5 * self.base, 0.5 * self.rim);
        let t = (y / self.height).clamp(0.0, 1.0);
        rb + (rr - rb) * t + self.belly * (std::f32::consts::PI * t).sin()
    }

    fn outer(&self) -> Vec<Vec2> {
        let (mut points, mut corners) = lathe::base_points(self.radius_at(0.0), mm_ring(self.heel), self.heel, self.kick);
        let mut first = (2.4 * self.heel).max(3.0 * MM);
        if let Some((extra, step)) = self.foot {
            let edge = self.radius_at(0.0) + extra;
            points[3] = Vec2::new(edge, 0.0);
            points.push(Vec2::new(edge, step));
            corners.push(mesh::Corner::Fillet(0.4 * step));
            let shoulder = step + 5.0 * MM;
            points.push(Vec2::new(self.radius_at(shoulder), shoulder));
            corners.push(mesh::Corner::Fillet(0.85 * step));
            first = shoulder + 4.0 * MM;
        }
        for k in 0..=32 {
            let y = first + (self.height - first) * k as f32 / 32.0;
            points.push(Vec2::new(self.radius_at(y), y));
            corners.push(mesh::Corner::Sharp);
        }
        mesh::rounded(&points, &corners, false)
    }

    fn fine_band(&self) -> Option<(f32, f32)> {
        let decor = self.decors.iter().filter(|d| d.motif != Motif::Solid).map(|d| (d.y0, d.y1));
        self.relief.band().into_iter().chain(decor).reduce(|a, b| (a.0.min(b.0), a.1.max(b.1)))
    }

    pub fn turned(&self) -> Turned {
        let step = match self.relief {
            Relief::Dimples { .. } | Relief::Hammered { .. } => 0.85 * MM,
            Relief::Rings { .. } => 0.5 * MM,
            Relief::Plain => 0.8 * MM,
            _ => 1.0 * MM,
        };
        let outer = lathe::refine(&self.outer(), self.fine_band(), step, 3.0 * MM);
        let wall = |y: f32| self.wall + (self.wall_low - self.wall) * crate::mesh::ease(1.0 - y / self.height);
        let fillet = (0.5 * self.bottom).clamp(2.0 * MM, 7.0 * MM);
        let inner = lathe::cup_floor(lathe::inner_wall(&outer, self.bottom + fillet, wall), self.bottom, fillet, 0.0);
        Turned { outer, inner, lip: self.lip }
    }

    pub fn capacity(&self) -> f32 {
        self.turned().capacity()
    }

    pub fn handle_path(&self) -> Vec<Vec3> {
        let handle = self.handle;
        let (top_x, bottom_x) = (self.radius_at(handle.top), self.radius_at(handle.bottom));
        let into = 0.45 * self.wall;
        let out = top_x.max(bottom_x) + handle.reach;
        let span = handle.top - handle.bottom;
        let keys: Vec<Vec2> = match handle.shape {
            HandleShape::D => vec![
                Vec2::new(top_x - into, handle.top),
                Vec2::new(top_x + 0.42 * handle.reach, handle.top + 0.03 * span),
                Vec2::new(out - 0.1 * handle.reach, handle.top - 0.08 * span),
                Vec2::new(out, handle.top - 0.5 * span),
                Vec2::new(out - 0.12 * handle.reach, handle.bottom + 0.08 * span),
                Vec2::new(bottom_x + 0.42 * handle.reach, handle.bottom - 0.02 * span),
                Vec2::new(bottom_x - into, handle.bottom),
            ],
            HandleShape::Ear => vec![
                Vec2::new(top_x - into, handle.top),
                Vec2::new(top_x + 0.4 * handle.reach, handle.top + 0.05 * span),
                Vec2::new(out, handle.top - 0.33 * span),
                Vec2::new(out - 0.08 * handle.reach, handle.bottom + 0.3 * span),
                Vec2::new(bottom_x + 0.3 * handle.reach, handle.bottom + 0.02 * span),
                Vec2::new(bottom_x - into, handle.bottom),
            ],
            HandleShape::Pulled => vec![
                Vec2::new(top_x - into, handle.top),
                Vec2::new(top_x + 0.55 * handle.reach, handle.top + 0.08 * span),
                Vec2::new(out, handle.top - 0.3 * span),
                Vec2::new(out - 0.2 * handle.reach, handle.bottom + 0.14 * span),
                Vec2::new(bottom_x + 0.15 * handle.reach, handle.bottom - 0.05 * span),
                Vec2::new(bottom_x - into, handle.bottom + 0.02 * span),
            ],
        };
        lathe::spline(&keys, 8).into_iter().map(|p| p.extend(0.0)).collect()
    }

    fn handle_half(&self, t: f32) -> Vec2 {
        let h = self.handle;
        let end = (-(t / 0.08).powi(2)).exp() + (-((1.0 - t) / 0.08).powi(2)).exp();
        Vec2::new(0.5 * h.thick * (1.0 + h.flare * end), 0.5 * h.width * (1.0 + 0.3 * h.flare * end))
    }

    fn material(&self, rng: &mut Rng) -> Material {
        match self.material {
            MugMaterial::Glass(tint) => lathe::glass(rng, tint),
            MugMaterial::Stoneware(color) => {
                let wear = rng.range(&(0.0..0.5));
                finish::glaze(rng, color, wear)
            }
            MugMaterial::Pewter => Material::metal(Vec3::new(0.56, 0.56, 0.54), rng.range(&(0.25..0.42))).worn(
                rng.range(&(0.0..0.06)),
                rng.range(&(0.1..0.4)),
                0.0,
            ),
            MugMaterial::Stainless => finish::kitchen_stainless(rng, finish::Grain::V).1,
            MugMaterial::Copper => {
                let aged = rng.range(&(0.0..1.0));
                let color = Vec3::new(0.82, 0.47, 0.27).lerp(Vec3::new(0.56, 0.29, 0.16), aged);
                Material::metal(color, rng.range(&(0.16..0.34))).worn(rng.range(&(0.0..0.05)), rng.range(&(0.05..0.3)), 0.0)
            }
        }
    }

    fn add_rivets(&self, part: &mut Part, slot: usize, rng: &mut Rng) {
        if !matches!(self.form, MugForm::Tankard | MugForm::Copper) {
            return;
        }
        let path = self.handle_path();
        let r = rng.range(&(1.8..3.2)) * MM;
        let head = mesh::sphere(r, 16).transformed(Affine3A::from_scale(Vec3::new(0.5, 1.0, 1.0)));
        for (at, radius) in [(path[0], self.radius_at(self.handle.top)), (path[path.len() - 1], self.radius_at(self.handle.bottom))] {
            for z in [-0.28, 0.28] {
                let p = Vec3::new(radius + self.handle.thick * 0.8, at.y, z * self.handle.width);
                part.add(slot, &head.clone().transformed(Affine3A::from_translation(p)));
            }
        }
    }

    fn add_lid(&self, part: &mut Part, rng: &mut Rng) {
        let Some(lid) = self.lid else { return };
        let (radius, top) = (0.5 * self.rim + lid.overhang, self.height + lid.seat);
        let pewter = Material::metal(Vec3::new(0.58, 0.58, 0.56), rng.range(&(0.22..0.4))).worn(
            rng.range(&(0.0..0.08)),
            rng.range(&(0.1..0.5)),
            0.0,
        );
        let slot = part.material(pewter);
        let crown = top + lid.rise;
        let profile = mesh::rounded(
            &[
                Vec2::new(0.0, crown),
                Vec2::new(0.42 * radius, crown - 0.15 * lid.rise),
                Vec2::new(0.84 * radius, top + 0.28 * lid.rise),
                Vec2::new(radius, top + 0.5 * MM),
                Vec2::new(radius, top - 2.0 * MM),
                Vec2::new(0.5 * self.rim - self.wall, top - 2.0 * MM),
                Vec2::new(0.0, top - 2.0 * MM),
            ],
            &[
                mesh::Corner::Sharp,
                mesh::Corner::Fillet(0.5 * radius),
                mesh::Corner::Fillet(0.3 * radius),
                mesh::Corner::Fillet(1.0 * MM),
                mesh::Corner::Fillet(0.6 * MM),
                mesh::Corner::Sharp,
                mesh::Corner::Sharp,
            ],
            false,
        );
        part.add(slot, &mesh::revolve(&lathe::refine(&profile, None, 1.0 * MM, 3.0 * MM), 96));
        part.hull(crate::hull::frustum(radius, top - 2.0 * MM, 0.5 * radius, crown));
        let hinge = 0.5 * self.rim + lid.overhang + 2.5 * MM;
        let knuckle = mesh::sphere(3.2 * MM, 16).transformed(Affine3A::from_scale(Vec3::new(1.0, 1.0, 2.6)));
        part.add(slot, &knuckle.transformed(Affine3A::from_translation(Vec3::new(hinge, top + 1.0 * MM, 0.0))));
        let thumb = mesh::sphere(lid.thumb, 16).transformed(Affine3A::from_scale(Vec3::new(1.0, 1.4, 0.8)));
        let thumb_at = Vec3::new(hinge + 1.5 * MM, top + 2.0 * MM + 1.3 * lid.thumb, 0.0);
        part.add(slot, &thumb.transformed(Affine3A::from_translation(thumb_at)));
        part.hull(crate::hull::cuboid(
            Vec3::new(hinge - 4.0 * MM, top - 2.0 * MM, -8.0 * MM),
            Vec3::new(hinge + 5.0 * MM, thumb_at.y + 1.3 * lid.thumb, 8.0 * MM),
        ));
    }

    fn add_fill(&self, part: &mut Part, turned: &Turned, rng: &mut Rng) {
        let Some((volume, text, ink)) = &self.fill else { return };
        let wall = Wall { turned, lift: 0.05 * MM, base: -0.02 * MM };
        let reference = 0.5 * self.rim;
        let center = FRAC_PI_2 * reference;
        let y = turned.level(*volume);
        let span = rng.range(&(0.4..0.75)) * reference;
        let mut shape = mesh::Shape::new();
        wall.arc(&mut shape, center - span, center + span, y, 0.7 * MM, reference);
        wall.text(&mut shape, text, Vec2::new(center, y + 7.0 * MM), 8.0 * MM, 0.5 * MM, reference);
        lathe::with_ink(part, Material::plastic(*ink, rng.range(&(0.25..0.4))), &shape);
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let turned = self.turned();
        let ml = turned.capacity() * 1e6;
        let extra = if self.relief == Relief::Plain { String::new() } else { format!(", {}", self.relief.name()) };
        let mut part = Part::new("beer_mug", format!("{} {ml:.0} ml{extra}", self.form.name()));
        let slot = part.material(self.material(rng));
        let radius = 0.5 * self.rim.max(self.base);
        let base_segments = mesh::segments_for(radius).max(96);
        let tint = if let MugMaterial::Glass(t) = self.material { t } else { Tint::Clear };
        let reliefs = [self.relief];
        let body = Body {
            turned: &turned,
            reliefs: &reliefs,
            decors: &self.decors,
            tint,
            wobble: None,
            seams: None,
            warp: None,
            crease: if matches!(self.relief, Relief::Panels { .. }) { 35.0 } else { 75.0 },
            segments: lathe::decor_segments(&self.decors, radius, self.relief.segments(radius, base_segments)),
        };
        body.add_to(&mut part, slot, rng);
        let path = self.handle_path();
        let half = |t: f32| self.handle_half(t);
        let handle_slot = if self.form == MugForm::Copper { part.material(brass_handle(rng)) } else { slot };
        part.add(handle_slot, &lathe::strap(&path, half, 3.2, 24));
        part.hulls(lathe::strap_hulls(&path, half, 5));
        self.add_rivets(&mut part, slot, rng);
        self.add_fill(&mut part, &turned, rng);
        self.add_lid(&mut part, rng);
        part.hulls(turned.hulls(self.bottom, 1.2 * self.wall_low, 3, 10));
        part.symmetry(Symmetry::none());
        part
    }
}

fn brass_handle(rng: &mut Rng) -> Material {
    if rng.chance(0.6) { finish::brass(rng, finish::Grain::U) } else { finish::copper(rng) }
}

fn mm_ring(heel: f32) -> f32 {
    (0.8 * heel).max(2.0 * MM)
}

pub fn beer_mug(rng: &mut Rng) -> Part {
    BeerMug::sample(rng).build(rng)
}
