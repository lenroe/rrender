use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Vec2, Vec3};
use rrender_model::{FinishLayer, Mask, Material, Rng, Symmetry};

use super::label::{self, Art, Ink, Outline, Placement, invented_word};
use super::shell::{self, Hue, Relief, Shell, Wobble, columns, outline, radial_at, wall_profile};
use crate::finish;
use crate::mesh::ease;
use crate::mesh::{self, Shape};
use crate::metric::{MM, range_mm};
use crate::vessel;
use crate::{Part, hull};

const FRONT: f32 = -FRAC_PI_2;
const BACK: f32 = FRAC_PI_2;
const STEEL_LID: f32 = 22.0 * MM;
const STEEL_LOOP: f32 = 18.0 * MM;

fn lacquer(rng: &mut Rng, color: Vec3) -> Material {
    Material::plastic(color, rng.range(&(0.25..0.42))).clearcoat(rng.range(&(0.6..1.0)), rng.range(&(0.04..0.12)))
}

fn natural_cork(rng: &mut Rng) -> Material {
    let c = Vec3::new(0.56, 0.4, 0.24) * rng.range(&(0.85..1.1));
    let pores = FinishLayer {
        color: Some(c * 0.35),
        threshold: 0.78,
        softness: 0.1,
        bump: 0.2,
        ..FinishLayer::new(Mask::Cells, rng.range(&(0.0006..0.001)))
    };
    let blotch = FinishLayer { color: Some(c * 0.7), threshold: 0.5, softness: 0.3, ..FinishLayer::new(Mask::Noise, 0.006) };
    Material::plastic(c, rng.range(&(0.7..0.9))).with_finish(pores).with_finish(blotch)
}

fn turned(profile: &[Vec2], segments: u32, f: impl Fn(f32, usize, Vec2) -> Vec2) -> Shape {
    mesh::radial(profile.len(), segments, false, |theta, i| f(theta, i, profile[i]))
}

fn hulls_up(outside: &[Vec2], top: f32, foot: f32, flatten: f32) -> Vec<crate::hull::Hull> {
    let n = 10;
    let mut profile = outside.to_vec();
    if profile[0].x < 1e-6 {
        profile.remove(0);
    }
    profile.insert(0, Vec2::new(foot, 0.0));
    let heights: Vec<f32> = (0..=n).map(|k| top * k as f32 / n as f32).collect();
    let mut out = vessel::turned_hulls(&profile, &heights);
    if flatten < 1.0 {
        for h in &mut out {
            for p in h.iter_mut() {
                p.z *= flatten;
            }
        }
    }
    out
}

fn capsule_shell(rings: &[Vec2], wrinkle: f32, drip: Option<&Wobble>) -> Shape {
    let bottom = rings[0].y;
    let top = rings.last().expect("rings").y;
    turned(rings, 128, |theta, _, p| {
        let t = ((p.y - bottom) / (top - bottom)).clamp(0.0, 1.0);
        let crease = wrinkle * (1.0 - t).powi(2) * ((23.0 * theta + 40.0 * p.y).sin() * (7.0 * theta + 91.0 * p.y).cos());
        let y = match drip {
            Some(w) => p.y + (w.at(theta, 0.0) - 0.5 * w.at(theta, 0.03).abs()) * (1.0 - t).powi(3),
            None => p.y,
        };
        Vec2::new(p.x + if p.x > 1.0 * MM { crease } else { 0.0 }, y)
    })
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BottleClosure {
    Cork { proud: f32, capsule: bool },
    ScrewCap,
    Wax,
    Foiled,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum WineShape {
    Bordeaux,
    Burgundy,
    Flute,
    Champagne,
    Bocksbeutel,
}

impl WineShape {
    fn name(self) -> &'static str {
        match self {
            Self::Bordeaux => "Bordeaux",
            Self::Burgundy => "Burgundy",
            Self::Flute => "flute",
            Self::Champagne => "sparkling",
            Self::Bocksbeutel => "bocksbeutel",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Wine {
    Red,
    White,
    Rose,
    Sparkling,
}

impl Wine {
    fn material(self, rng: &mut Rng) -> Material {
        let (c, d) = match self {
            Self::Red => (Vec3::new(0.38, 0.02, 0.05), 0.014),
            Self::White => (Vec3::new(0.86, 0.8, 0.4), 0.05),
            Self::Rose => (Vec3::new(0.82, 0.36, 0.3), 0.03),
            Self::Sparkling => (Vec3::new(0.88, 0.76, 0.36), 0.06),
        };
        Material::glass(1.34).absorption(c, d * rng.range(&(0.8..1.25)))
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LabelStyle {
    Chateau,
    Modern,
    Colored,
    Kraft,
}

#[derive(Clone, Debug)]
pub struct WineBottle {
    pub shape: WineShape,
    pub ml: f32,
    pub diameter: f32,
    pub height: f32,
    pub punt: f32,
    pub heel: f32,
    pub wall: f32,
    pub base: f32,
    pub shoulder: f32,
    pub neck_start: f32,
    pub neck_radius: f32,
    pub collar_radius: f32,
    pub collar_height: f32,
    pub flatten: f32,
    pub neck_bulge: f32,
    pub shoulder_round: f32,
    pub bore: f32,
    pub lean: f32,
    pub lean_phase: f32,
    pub hue: Hue,
    pub frosted: bool,
    pub closure: BottleClosure,
    pub cap_color: Option<Vec3>,
    pub wine: Option<Wine>,
    pub fill: f32,
    pub label: Option<LabelStyle>,
    pub label_size: Vec2,
    pub label_height: f32,
    pub back_label: bool,
    pub embossed: Option<String>,
}

impl WineBottle {
    pub fn sample(rng: &mut Rng) -> Self {
        let shape = rng.weighted(&[
            (WineShape::Bordeaux, 4.0),
            (WineShape::Burgundy, 3.0),
            (WineShape::Flute, 1.5),
            (WineShape::Champagne, 1.5),
            (WineShape::Bocksbeutel, 0.5),
        ]);
        let ml = match shape {
            WineShape::Bocksbeutel => *rng.choose(&[375.0, 750.0, 750.0]),
            _ => rng.weighted(&[(187.0, 0.4), (375.0, 1.2), (500.0, 0.6), (750.0, 8.0), (1500.0, 0.6)]),
        };
        let scale = (ml / 750.0f32).cbrt();
        let (d, h, punt, wall, base) = match shape {
            WineShape::Bordeaux => (
                rng.range(&(73.0..79.0)),
                rng.range(&(295.0..316.0)),
                rng.range(&(12.0..34.0)),
                rng.range(&(2.6..3.8)),
                rng.range(&(5.0..11.0)),
            ),
            WineShape::Burgundy => (
                rng.range(&(78.0..84.5)),
                rng.range(&(288.0..306.0)),
                rng.range(&(16.0..36.0)),
                rng.range(&(2.8..4.0)),
                rng.range(&(5.0..12.0)),
            ),
            WineShape::Flute => (
                rng.range(&(68.0..75.0)),
                rng.range(&(325.0..358.0)),
                rng.range(&(3.0..12.0)),
                rng.range(&(2.2..3.2)),
                rng.range(&(3.5..6.0)),
            ),
            WineShape::Champagne => (
                rng.range(&(86.0..92.0)),
                rng.range(&(295.0..318.0)),
                rng.range(&(22.0..40.0)),
                rng.range(&(4.2..6.5)),
                rng.range(&(10.0..16.0)),
            ),
            WineShape::Bocksbeutel => (
                rng.range(&(140.0..152.0)),
                rng.range(&(195.0..215.0)),
                rng.range(&(5.0..12.0)),
                rng.range(&(3.0..4.2)),
                rng.range(&(5.0..9.0)),
            ),
        };
        let (shoulder, neck_start) = match shape {
            WineShape::Bordeaux => (rng.range(&(0.58..0.66)), rng.range(&(0.7..0.78))),
            WineShape::Burgundy => (rng.range(&(0.4..0.52)), rng.range(&(0.74..0.82))),
            WineShape::Flute => (rng.range(&(0.4..0.54)), rng.range(&(0.78..0.86))),
            WineShape::Champagne => (rng.range(&(0.42..0.52)), rng.range(&(0.73..0.8))),
            WineShape::Bocksbeutel => (rng.range(&(0.5..0.6)), rng.range(&(0.72..0.78))),
        };
        let hue = match shape {
            WineShape::Champagne => rng.weighted(&[(Hue::Antique, 6.0), (Hue::Olive, 2.0), (Hue::Flint, 1.2), (Hue::Black, 0.8)]),
            WineShape::Flute => rng.weighted(&[(Hue::Antique, 3.0), (Hue::Amber, 3.0), (Hue::Flint, 2.0), (Hue::Cobalt, 1.0)]),
            WineShape::Bocksbeutel => rng.weighted(&[(Hue::Antique, 5.0), (Hue::Olive, 2.0), (Hue::Flint, 1.5)]),
            _ => rng.weighted(&[(Hue::Antique, 5.0), (Hue::Olive, 2.5), (Hue::Flint, 2.0), (Hue::Amber, 0.5), (Hue::Black, 0.8)]),
        };
        let closure = if shape == WineShape::Champagne {
            BottleClosure::Foiled
        } else {
            let proud = range_mm(rng, 2.0, 12.0);
            rng.weighted(&[
                (BottleClosure::Cork { proud: 0.0, capsule: true }, 5.0),
                (BottleClosure::Cork { proud, capsule: false }, 1.2),
                (BottleClosure::ScrewCap, 3.0),
                (BottleClosure::Wax, 0.9),
            ])
        };
        let wine = rng.chance(0.85).then(|| match hue {
            Hue::Flint => *rng.choose(&[Wine::White, Wine::Rose, Wine::Rose, Wine::Red]),
            _ if shape == WineShape::Champagne => Wine::Sparkling,
            _ => *rng.choose(&[Wine::Red, Wine::Red, Wine::White]),
        });
        let cap_color = rng.chance(0.82).then(|| {
            *rng.choose(&[
                Vec3::new(0.35, 0.02, 0.05),
                Vec3::new(0.58, 0.05, 0.12),
                Vec3::splat(0.03),
                Vec3::new(0.65, 0.5, 0.15),
                Vec3::new(0.05, 0.15, 0.09),
                Vec3::new(0.8, 0.79, 0.74),
                Vec3::new(0.18, 0.05, 0.2),
                Vec3::new(0.05, 0.1, 0.32),
            ])
        });
        let label = rng.chance(0.9).then(|| {
            rng.weighted(&[(LabelStyle::Chateau, 4.0), (LabelStyle::Modern, 3.0), (LabelStyle::Colored, 1.5), (LabelStyle::Kraft, 1.0)])
        });
        let flatten = if shape == WineShape::Bocksbeutel { rng.range(&(0.52..0.6)) } else { 1.0 };
        let neck_radius = rng.range(&(13.4..15.2)) * MM;
        let collar_radius = neck_radius + rng.range(&(0.9..2.3)) * MM;
        let label_size = Vec2::new(rng.range(&(68.0..112.0)) * MM, rng.range(&(58.0..125.0)) * MM);
        let label_height = rng.range(&(0.32..0.5));
        let collar_height = rng.range(&(9.0..16.0)) * MM;
        Self {
            shape,
            ml,
            diameter: d * scale * MM,
            height: h * scale * MM,
            punt: punt * scale * MM,
            heel: rng.range(&(4.5..9.0)) * MM,
            wall: wall * MM,
            base: base * MM,
            shoulder,
            neck_start,
            neck_radius: neck_radius * scale.max(0.82),
            collar_radius: collar_radius * scale.max(0.82),
            collar_height: collar_height * scale.max(0.75),
            flatten,
            neck_bulge: if shape == WineShape::Bordeaux && rng.chance(0.12) { rng.range(&(1.5..4.5)) * MM } else { 0.0 },
            bore: rng.range(&(8.9..9.5)) * MM,
            lean: rng.range(&(0.1..0.6)) * MM,
            lean_phase: rng.range(&(0.0..TAU)),
            shoulder_round: rng.range(&(0.75..1.25)),
            hue,
            frosted: hue != Hue::Black && rng.chance(0.06),
            closure,
            cap_color,
            wine,
            fill: rng.range(&(0.88..0.96)),
            label,
            label_size: label_size * scale.max(0.7),
            label_height,
            back_label: rng.chance(0.55),
            embossed: (shape != WineShape::Bocksbeutel && rng.chance(0.14)).then(|| invented_word(rng, 2)),
        }
    }

    fn emboss_y(&self) -> f32 {
        0.5 * (self.shoulder + self.neck_start) * self.height
    }

    fn relief(&self, shell: &Shell) -> Option<Relief> {
        let y = self.emboss_y();
        self.embossed.as_ref().map(|word| Relief::lettering(word, FRONT, shell.radius_at(y), y, 9.0 * MM, 1.6 * MM, 0.5 * MM))
    }

    fn outside(&self) -> Vec<Vec2> {
        let (r, h, n) = (0.5 * self.diameter, self.height, self.neck_radius);
        let (ys, yn) = (self.shoulder * h, self.neck_start * h);
        let sr = self.shoulder_round;
        let heel = self.heel;
        let mut p: Vec<(Vec2, f32)> = vec![
            (Vec2::new(0.0, self.punt), 0.0),
            (Vec2::new(0.42 * r, 0.82 * self.punt), 0.4 * r),
            (Vec2::new(r - 1.05 * heel, 0.0), 0.5 * heel),
            (Vec2::new(r, 0.95 * heel), 0.9 * heel),
        ];
        match self.shape {
            WineShape::Bordeaux => {
                p.push((Vec2::new(r, ys), 0.55 * r * sr));
                p.push((Vec2::new(n + 3.0 * MM, ys + 0.75 * (r - n)), 0.35 * r * sr));
                if self.neck_bulge > 0.0 {
                    let mid = 0.5 * (yn + h - self.collar_height);
                    p.push((Vec2::new(n + 0.5 * MM, yn), 0.6 * n));
                    p.push((Vec2::new(n + self.neck_bulge, mid), 8.0 * MM));
                }
                p.push((Vec2::new(n, yn), 0.2 * n));
            }
            WineShape::Burgundy | WineShape::Champagne | WineShape::Flute => {
                let slope = if self.shape == WineShape::Flute { 0.42 } else { 0.32 };
                p.push((Vec2::new(r, ys), slope * h * sr));
                p.push((Vec2::new(n, yn), 0.18 * h * sr));
            }
            WineShape::Bocksbeutel => {
                let belly = r * 1.0;
                p.push((Vec2::new(belly, 0.42 * h * sr), 0.42 * h));
                p.push((Vec2::new(n, yn), 0.2 * h * sr));
            }
        }
        let collar = self.collar_height;
        let ring = 0.4 * collar;
        p.extend([
            (Vec2::new(n, h - collar - ring), 0.5 * MM),
            (Vec2::new(n + 0.45 * (self.collar_radius - n), h - collar - 0.55 * ring), 0.5 * MM),
            (Vec2::new(n + 0.45 * (self.collar_radius - n), h - collar - 0.15 * ring), 0.4 * MM),
            (Vec2::new(self.collar_radius, h - collar), 0.8 * MM),
            (Vec2::new(self.collar_radius, h - 1.2 * MM), 1.1 * MM),
            (Vec2::new(self.collar_radius - 1.4 * MM, h), 0.0),
        ]);
        let mut points = outline(&p, 4.0 * MM);
        shell::fair(&mut points, 3.0 * self.heel, h - self.collar_height - 2.0 * MM, 30);
        if self.embossed.is_some() {
            let y = self.emboss_y();
            return shell::densify_band(&points, (y - 9.0 * MM, y + 9.0 * MM), 0.6 * MM);
        }
        points
    }

    fn shell(&self) -> Shell {
        let bore = Some((self.neck_start * self.height, self.bore));
        Shell::new(self.outside(), wall_profile(self.base, self.wall, 3.0 * self.heel), bore)
    }

    pub fn height(&self) -> f32 {
        match self.closure {
            BottleClosure::Cork { proud, capsule } => self.height + if capsule { proud.max(0.0) + 0.7 * MM } else { proud.max(0.45 * MM) },
            BottleClosure::ScrewCap => self.height + 1.5 * MM,
            BottleClosure::Wax => self.height + 3.5 * MM,
            BottleClosure::Foiled => self.height + 22.0 * MM,
        }
    }

    fn deform(&self, p: Vec2, theta: f32) -> Vec2 {
        if self.flatten >= 1.0 {
            return p;
        }
        let k = 1.0 - (1.0 - self.flatten) * theta.sin().powi(2) * ease((self.neck_start * self.height - p.y) / (0.1 * self.height));
        Vec2::new(p.x * k, p.y)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let closure = match self.closure {
            BottleClosure::Cork { capsule: true, .. } => "cork and capsule",
            BottleClosure::Cork { .. } => "bare cork",
            BottleClosure::ScrewCap => "screw cap",
            BottleClosure::Wax => "wax dip",
            BottleClosure::Foiled => "foil and muselet",
        };
        let mut part =
            Part::new("wine_bottle", format!("Wine bottle {:.0} ml, {}, {} glass, {closure}", self.ml, self.shape.name(), self.hue.name()));
        let shell = self.shell();
        let wobble = Wobble::new(rng, 0.09 * MM, &[1, 2, 3], 7.0);
        self.add_glass(rng, &mut part, &shell, &wobble);
        self.add_wine(rng, &mut part, &shell);
        self.add_closure(rng, &mut part, &shell);
        self.add_labels(rng, &mut part, &shell, &wobble);
        let top = self.height();
        let foot = 0.5 * self.diameter - self.heel;
        part.hulls(hulls_up(&shell.outside, top, foot, self.flatten));
        part.symmetry(if self.label.is_some() || self.embossed.is_some() {
            Symmetry::none()
        } else if self.flatten < 1.0 {
            Symmetry::cyclic(Vec3::Y, 2)
        } else {
            Symmetry::revolution(Vec3::Y)
        });
        part
    }

    fn add_glass(&self, rng: &mut Rng, part: &mut Part, shell: &Shell, wobble: &Wobble) {
        let glass = part.material(self.hue.material(rng, self.frosted));
        let relief = self.relief(shell);
        let mut refine = vec![(0.0, 0.04, 0.006), (PI, 0.04, 0.006)];
        refine.extend(relief.iter().map(|r| r.refine(0.6 * MM)));
        let thetas = columns(136, &refine);
        let shape = radial_at(&thetas, shell.section.len(), |theta, i| {
            let q = shell.section[i];
            let mut x = q.x;
            if shell.is_outside(i) {
                if q.y > 2.0 * MM {
                    x += 0.14 * MM * shell::seam(theta, 0.5 * self.diameter, 0.7 * MM);
                }
                x += wobble.at(theta, q.y) * ease(q.x / (0.5 * self.diameter));
                if let Some(r) = &relief {
                    x += r.height(theta, q.y);
                }
            } else {
                x = self.leaned(theta, q.x);
            }
            self.deform(Vec2::new(x, q.y), theta)
        });
        part.add(glass, &shape);
    }

    fn leaned(&self, theta: f32, x: f32) -> f32 {
        (x + self.lean * (theta - self.lean_phase).cos() * (x / (0.5 * self.diameter)).min(1.0)).max(0.0)
    }

    fn add_wine(&self, rng: &mut Rng, part: &mut Part, shell: &Shell) {
        let Some(wine) = self.wine else { return };
        let material = part.material(wine.material(rng));
        let level = (self.neck_start + (0.97 - self.neck_start) * self.fill.min(0.98)) * self.height;
        let liquid = shell.liquid(level, 0.8 * MM);
        let shape = radial_at(&columns(72, &[]), liquid.len(), |theta, i| {
            let q = liquid[i];
            self.deform(Vec2::new(self.leaned(theta, q.x), q.y), theta)
        });
        part.add(material, &shape);
    }

    fn foil_material(&self, rng: &mut Rng) -> Material {
        match self.cap_color {
            Some(c) => Material::metal(c * 1.1, rng.range(&(0.18..0.34))).clearcoat(0.7, rng.range(&(0.08..0.2))),
            None => Material::metal(Vec3::new(0.76, 0.75, 0.73), rng.range(&(0.15..0.3))),
        }
    }

    fn add_closure(&self, rng: &mut Rng, part: &mut Part, shell: &Shell) {
        let h = self.height;
        let neck = |y: f32| shell.radius_at(y.min(h - 0.2 * MM));
        match self.closure {
            BottleClosure::Cork { proud, capsule } => {
                let c = part.material(natural_cork(rng));
                part.add(c, &mesh::cylinder(self.bore + 0.1 * MM, h - 44.0 * MM, h + proud, 0.8 * MM, 48));
                if capsule {
                    let m = part.material(self.foil_material(rng));
                    let bottom = h - range_mm(rng, 42.0, 62.0);
                    let mut rings: Vec<Vec2> = (0..=46)
                        .map(|k| {
                            let y = bottom + (h - bottom) * k as f32 / 46.0;
                            Vec2::new(neck(y) + 0.25 * MM, y)
                        })
                        .collect();
                    rings.push(Vec2::new(self.collar_radius - 1.1 * MM, h + 0.7 * MM));
                    rings.push(Vec2::new(0.0, h + 0.7 * MM));
                    part.add(m, &capsule_shell(&rings, rng.range(&(0.04..0.14)) * MM, None));
                }
            }
            BottleClosure::ScrewCap => self.add_screw_cap(rng, part),
            BottleClosure::Wax => {
                let color = self.cap_color.unwrap_or(Vec3::new(0.35, 0.02, 0.05));
                let m = part.material(Material::plastic(color, rng.range(&(0.25..0.5))).clearcoat(0.6, 0.15));
                let bottom = h - range_mm(rng, 30.0, 62.0);
                let drip = Wobble::new(rng, 4.0 * MM, &[3, 5, 7, 11, 13], 0.0);
                let coat = range_mm(rng, 0.9, 1.4);
                let mut rings: Vec<Vec2> = (0..=40)
                    .map(|k| {
                        let y = bottom + (h + 1.5 * MM - bottom) * k as f32 / 40.0;
                        Vec2::new(neck(y) + coat, y)
                    })
                    .collect();
                rings.push(Vec2::new(self.collar_radius - 0.2 * MM, h + 3.0 * MM));
                rings.push(Vec2::new(0.0, h + 3.5 * MM));
                part.add(m, &capsule_shell(&rings, 0.0, Some(&drip)));
                let c = part.material(natural_cork(rng));
                part.add(c, &mesh::cylinder(self.bore + 0.1 * MM, h - 40.0 * MM, h - 1.0 * MM, 0.8 * MM, 32));
            }
            BottleClosure::Foiled => self.add_foiled_top(rng, part, shell),
        }
    }

    fn add_screw_cap(&self, rng: &mut Rng, part: &mut Part) {
        let h = self.height;
        let color = self.cap_color.unwrap_or(Vec3::new(0.72, 0.72, 0.7));
        let m = part.material(if self.cap_color.is_some() { lacquer(rng, color) } else { finish_aluminium(rng) });
        let r = self.collar_radius.max(14.5 * MM) + 0.55 * MM;
        let skirt = range_mm(rng, 44.0, 60.0);
        let band = range_mm(rng, 6.0, 10.0);
        let bottom = h - skirt;
        let groove = bottom + range_mm(rng, 13.0, 22.0);
        let knurl_low = h - band;
        let section: Vec<Vec2> = (0..=90)
            .map(|k| {
                let y = bottom + (h + 1.5 * MM - bottom) * k as f32 / 90.0;
                let dent = 0.45 * MM * (1.0 - ease((y - groove).abs() / (0.35 * MM)));
                let flare = 0.3 * MM * ease((bottom + 1.6 * MM - y) / (1.6 * MM));
                Vec2::new(r - dent + flare, y)
            })
            .chain([Vec2::new(r - 1.2 * MM, h + 1.5 * MM), Vec2::new(0.0, h + 1.5 * MM)])
            .collect();
        let knurl = rng.count(&(72..120)) as f32;
        part.add(
            m,
            &mesh::radial(section.len(), 264, false, |theta, i| {
                let p = section[i];
                let ridge = if p.x > r - 0.6 * MM && p.y > knurl_low { 0.2 * MM * (0.5 + 0.5 * (knurl * theta).cos()) } else { 0.0 };
                Vec2::new(p.x + ridge, p.y)
            }),
        );
    }

    fn add_foiled_top(&self, rng: &mut Rng, part: &mut Part, shell: &Shell) {
        let h = self.height;
        let neck = |y: f32| shell.radius_at(y.min(h - 0.2 * MM));
        let cork = part.material(natural_cork(rng));
        part.add(cork, &mesh::cylinder(self.bore + 0.1 * MM, h - 30.0 * MM, h + 2.0 * MM, 0.8 * MM, 32));
        let foil = part.material(self.foil_material(rng));
        let bottom = h - range_mm(rng, 80.0, 135.0);
        let mut rings: Vec<Vec2> = (0..=70)
            .map(|k| {
                let y = bottom + (h + 2.0 * MM - bottom) * k as f32 / 70.0;
                Vec2::new(neck(y) + 0.35 * MM, y)
            })
            .collect();
        let dome = [(1.0, 4.0), (1.02, 10.0), (1.0, 17.0), (0.93, 20.4), (0.72, 21.8), (0.0, 22.0)];
        let head = self.collar_radius.max(15.0 * MM) + 1.5 * MM;
        rings.extend(dome.iter().map(|&(f, dy)| Vec2::new(head * f, h + dy * MM)));
        part.add(foil, &capsule_shell(&rings, rng.range(&(0.08..0.22)) * MM, None));
    }

    fn add_labels(&self, rng: &mut Rng, part: &mut Part, shell: &Shell, wobble: &Wobble) {
        let Some(style) = self.label else { return };
        let (w, label_h) = (self.label_size.x.min(0.95 * PI * self.diameter * 0.5), self.label_size.y);
        let h = self.height;
        let y0 = (self.label_height * self.shoulder * h - 0.5 * label_h * 0.2).max(0.1 * h);
        let y1 = (y0 + label_h).min(self.shoulder * h - 6.0 * MM).max(y0 + 30.0 * MM);
        let art = wine_label(rng, style, w / (y1 - y0), &self.ml);
        let thickness = 0.12 * MM;
        let surface =
            |theta: f32, y: f32| self.deform(Vec2::new(shell.radius_at(y) + wobble.at(theta, y).max(0.0) + 0.15 * MM, y), theta).x;
        let grain = Some(rng.range(&(0.0..0.05)));
        let material = art.material(part, grain);
        let outline = *rng.choose(&[Outline::Rect, Outline::Rect, Outline::Rounded, Outline::Notched]);
        label::add(part, material, Vec3::new(0.86, 0.84, 0.78), surface, Placement { theta: FRONT, width: w, y0, y1, outline }, thickness);
        if self.back_label {
            let back = back_label(rng, 0.8);
            let material = back.material(part, None);
            let bw = rng.range(&(0.6..0.8)) * w;
            let bh = (0.7 * (y1 - y0)).min(95.0 * MM);
            label::add(
                part,
                material,
                Vec3::new(0.86, 0.84, 0.78),
                surface,
                Placement { theta: BACK, width: bw, y0, y1: y0 + bh, outline: Outline::Rect },
                thickness,
            );
        }
    }
}

fn finish_aluminium(rng: &mut Rng) -> Material {
    Material::metal(Vec3::new(0.86, 0.85, 0.82) * rng.range(&(0.9..1.0)), rng.range(&(0.2..0.4)))
}

fn paper(rng: &mut Rng) -> Ink {
    let tone = *rng.choose(&[[243u8, 236, 218], [236, 228, 208], [248, 245, 236], [226, 215, 190]]);
    Ink { color: tone, roughness: rng.range(&(0.55..0.8)), metal: false }
}

pub fn wine_label(rng: &mut Rng, style: LabelStyle, aspect: f32, ml: &f32) -> Art {
    let h = 720u32;
    let w = (h as f32 * aspect).clamp(320.0, 1100.0) as u32;
    let syllables = 2 + rng.below(2);
    let name = invented_word(rng, syllables);
    let vintage = format!("{}", 2003 + rng.below(21));
    let foil = Ink::foil(*rng.choose(&[[204u8, 168, 96], [190, 190, 188], [176, 120, 70]]));
    let dark = *rng.choose(&[[26u8, 22, 20], [70, 18, 26], [20, 30, 56], [30, 56, 40]]);
    let ink = Ink::flat(dark);
    let (wf, hf) = (w as f32, h as f32);
    let mut art;
    match style {
        LabelStyle::Chateau => {
            art = Art::new(w, h, paper(rng));
            art.frame(wf.min(hf) * 0.03, 3.0, ink);
            art.frame(wf.min(hf) * 0.046, 1.5, ink);
            art.write_fit(&name, 0.5 * wf, 0.8 * hf, 0.82 * wf, 0.085 * hf, 5.0, ink);
            vignette(&mut art, rng, Vec2::new(0.5 * wf, 0.56 * hf), 0.36 * wf, 0.21 * hf, ink);
            art.write_fit("GRAND VIN", 0.5 * wf, 0.33 * hf, 0.5 * wf, 0.04 * hf, 2.4, ink);
            art.write(&vintage, 0.5 * wf, 0.235 * hf, 0.055 * hf, 3.2, foil);
            let line = format!("{:.0} ML", *ml);
            art.write_fit(&line, 0.5 * wf, 0.125 * hf, 0.4 * wf, 0.028 * hf, 1.6, ink);
        }
        LabelStyle::Modern => {
            art = Art::new(w, h, Ink { color: [247, 246, 240], roughness: 0.72, metal: false });
            let accent = Ink::flat(*rng.choose(&[[180u8, 36, 40], [30, 70, 120], [210, 150, 40], [40, 100, 70], [20, 20, 22]]));
            art.band(0.72, 0.8, accent);
            art.write_fit(&name, 0.5 * wf, 0.56 * hf, 0.84 * wf, 0.12 * hf, 6.5, Ink::flat([20, 20, 22]));
            art.lines(0.14 * wf, 0.86 * wf, 0.35 * hf, 4, 0.05 * hf, 0.018 * hf, Ink::flat([70, 70, 72]), rng);
            art.write(&vintage, 0.5 * wf, 0.12 * hf, 0.05 * hf, 2.8, Ink::flat([20, 20, 22]));
        }
        LabelStyle::Colored => {
            let ground = *rng.choose(&[[116u8, 16, 26], [14, 30, 66], [18, 46, 34], [32, 30, 28], [120, 90, 40]]);
            art = Art::new(w, h, Ink { color: ground, roughness: 0.5, metal: false });
            art.frame(wf.min(hf) * 0.04, 2.5, foil);
            art.write_fit(&name, 0.5 * wf, 0.62 * hf, 0.8 * wf, 0.09 * hf, 4.5, foil);
            art.circle(Vec2::new(0.5 * wf, 0.32 * hf), 0.13 * hf, 2.5, foil);
            art.write(&vintage, 0.5 * wf, 0.32 * hf, 0.06 * hf, 3.0, foil);
        }
        LabelStyle::Kraft => {
            art = Art::new(w, h, Ink { color: [170, 132, 90], roughness: 0.85, metal: false });
            let ink = Ink::flat([34, 26, 18]);
            art.band(0.08, 0.14, ink);
            art.band(0.86, 0.92, ink);
            art.write_fit(&name, 0.5 * wf, 0.6 * hf, 0.86 * wf, 0.14 * hf, 7.5, ink);
            art.write_fit("SMALL LOT", 0.5 * wf, 0.42 * hf, 0.5 * wf, 0.05 * hf, 3.0, ink);
            art.write(&vintage, 0.5 * wf, 0.28 * hf, 0.07 * hf, 3.8, ink);
        }
    }
    art
}

fn vignette(art: &mut Art, rng: &mut Rng, c: Vec2, w: f32, h: f32, ink: Ink) {
    let hw = 0.5 * w;
    let house_w = hw * rng.range(&(0.55..0.8));
    let eave = c.y + 0.1 * h;
    let top = c.y + 0.55 * h * rng.range(&(0.7..1.0));
    let base = c.y - 0.42 * h;
    for k in 0..28 {
        let t = k as f32 / 27.0;
        let x = c.x - hw + w * t;
        let height = 0.08 * h * (0.5 + 0.5 * (t * 30.0 + 1.3).sin()) * (0.6 + 0.4 * (t * 11.0).sin().abs());
        art.capsule(Vec2::new(x, base), Vec2::new(x, base + height), 0.9, ink);
    }
    art.capsule(Vec2::new(c.x - hw, base), Vec2::new(c.x + hw, base), 1.4, ink);
    let lines = 22;
    for row in 0..lines {
        let t = row as f32 / lines as f32;
        let y = base + (eave - base) * t;
        art.capsule(Vec2::new(c.x - house_w, y), Vec2::new(c.x + house_w, y), 0.55, ink);
    }
    for k in 0..12 {
        let t = k as f32 / 11.0;
        let x = c.x - house_w + 2.0 * house_w * t;
        art.capsule(Vec2::new(x, eave), Vec2::new(c.x, top), 0.6, ink);
    }
    art.capsule(Vec2::new(c.x - house_w, eave), Vec2::new(c.x, top), 1.3, ink);
    art.capsule(Vec2::new(c.x + house_w, eave), Vec2::new(c.x, top), 1.3, ink);
    for k in -2..=2 {
        let x = c.x + k as f32 * 0.32 * house_w;
        art.band_rect(x - 0.05 * house_w, x + 0.05 * house_w, base + 0.1 * h, eave - 0.1 * h, Ink::flat([240, 234, 214]));
        art.capsule(Vec2::new(x, base + 0.1 * h), Vec2::new(x, eave - 0.1 * h), 0.6, ink);
    }
}

fn back_label(rng: &mut Rng, aspect: f32) -> Art {
    let h = 512u32;
    let w = (h as f32 * aspect) as u32;
    let mut art = Art::new(w, h, Ink { color: [244, 240, 228], roughness: 0.75, metal: false });
    let (wf, hf) = (w as f32, h as f32);
    let ink = Ink::flat([34, 32, 30]);
    art.write_fit("ESTATE WINE", 0.5 * wf, 0.9 * hf, 0.7 * wf, 0.05 * hf, 2.0, ink);
    art.lines(0.1 * wf, 0.9 * wf, 0.8 * hf, 7, 0.065 * hf, 0.02 * hf, ink, rng);
    let (x0, y0, x1, y1) = (0.6 * wf, 0.08 * hf, 0.92 * wf, 0.24 * hf);
    let mut x = x0;
    while x < x1 {
        let bar = rng.range(&(1.2..4.0));
        art.band_rect(x, (x + bar).min(x1), y0, y1, ink);
        x += bar + rng.range(&(1.2..3.5));
    }
    art.write_fit("13.5 VOL", 0.3 * wf, 0.16 * hf, 0.36 * wf, 0.04 * hf, 1.8, ink);
    art
}

pub fn wine_bottle(rng: &mut Rng) -> Part {
    WineBottle::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BeerShape {
    Longneck,
    Steinie,
    Euro,
    Stubby,
    SwingTop,
    Belgian,
}

impl BeerShape {
    fn name(self) -> &'static str {
        match self {
            Self::Longneck => "longneck",
            Self::Steinie => "steinie",
            Self::Euro => "euro",
            Self::Stubby => "stubby",
            Self::SwingTop => "swing-top",
            Self::Belgian => "abbey",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BeerLabel {
    Banner,
    Oval,
    Retro,
    Painted,
}

#[derive(Clone, Debug)]
pub struct BeerBottle {
    pub shape: BeerShape,
    pub ml: f32,
    pub diameter: f32,
    pub height: f32,
    pub punt: f32,
    pub heel: f32,
    pub wall: f32,
    pub base: f32,
    pub shoulder: f32,
    pub neck_start: f32,
    pub neck_radius: f32,
    pub bead_radius: f32,
    pub hue: Hue,
    pub scuffed: bool,
    pub cap: Vec3,
    pub fill: f32,
    pub beer: Vec3,
    pub label: Option<BeerLabel>,
    pub label_size: Vec2,
    pub neck_label: bool,
    pub embossed: Option<String>,
    pub foil_neck: Option<Vec3>,
    pub foil_length: f32,
    pub stopper_height: f32,
    pub shoulder_round: f32,
}

impl BeerBottle {
    pub fn sample(rng: &mut Rng) -> Self {
        let shape = rng.weighted(&[
            (BeerShape::Longneck, 4.0),
            (BeerShape::Euro, 3.0),
            (BeerShape::Steinie, 2.0),
            (BeerShape::Stubby, 1.0),
            (BeerShape::SwingTop, 1.5),
            (BeerShape::Belgian, 1.5),
        ]);
        let (ml, d, h, shoulder, neck_start) = match shape {
            BeerShape::Longneck => (
                *rng.choose(&[330.0, 355.0, 355.0]),
                rng.range(&(57.5..62.5)),
                rng.range(&(222.0..236.0)),
                rng.range(&(0.44..0.54)),
                rng.range(&(0.76..0.84)),
            ),
            BeerShape::Steinie => {
                (330.0, rng.range(&(63.0..69.0)), rng.range(&(176.0..196.0)), rng.range(&(0.52..0.62)), rng.range(&(0.74..0.84)))
            }
            BeerShape::Euro => (
                *rng.choose(&[330.0, 500.0, 500.0]),
                rng.range(&(67.0..73.0)),
                rng.range(&(218.0..262.0)),
                rng.range(&(0.54..0.64)),
                rng.range(&(0.78..0.86)),
            ),
            BeerShape::Stubby => (
                *rng.choose(&[330.0, 355.0, 375.0]),
                rng.range(&(61.0..68.0)),
                rng.range(&(148.0..170.0)),
                rng.range(&(0.58..0.68)),
                rng.range(&(0.78..0.88)),
            ),
            BeerShape::SwingTop => (
                *rng.choose(&[330.0, 500.0, 500.0, 750.0]),
                rng.range(&(60.0..74.0)),
                rng.range(&(205.0..275.0)),
                rng.range(&(0.5..0.62)),
                rng.range(&(0.72..0.82)),
            ),
            BeerShape::Belgian => (
                *rng.choose(&[330.0, 750.0]),
                rng.range(&(62.0..84.0)),
                rng.range(&(208.0..300.0)),
                rng.range(&(0.5..0.6)),
                rng.range(&(0.74..0.84)),
            ),
        };
        let hue = rng.weighted(&[(Hue::Amber, 6.0), (Hue::Antique, 2.2), (Hue::Flint, 1.2), (Hue::Cobalt, 0.2), (Hue::Black, 0.25)]);
        let beer =
            *rng.choose(&[Vec3::new(0.8, 0.52, 0.12), Vec3::new(0.62, 0.3, 0.06), Vec3::new(0.3, 0.12, 0.05), Vec3::new(0.86, 0.68, 0.22)]);
        let cap = *rng.choose(&[
            Vec3::new(0.72, 0.58, 0.25),
            Vec3::new(0.7, 0.7, 0.68),
            Vec3::new(0.5, 0.03, 0.03),
            Vec3::splat(0.03),
            Vec3::new(0.03, 0.2, 0.08),
            Vec3::new(0.03, 0.1, 0.4),
            Vec3::new(0.82, 0.8, 0.74),
            Vec3::new(0.7, 0.32, 0.05),
        ]);
        let label = rng
            .chance(0.9)
            .then(|| rng.weighted(&[(BeerLabel::Banner, 3.0), (BeerLabel::Oval, 2.5), (BeerLabel::Retro, 2.0), (BeerLabel::Painted, 0.8)]));
        let neck_label = rng.chance(0.5);
        let foiled = shape != BeerShape::SwingTop && rng.chance(0.18);
        let embossed = (!neck_label && !foiled && rng.chance(0.32)).then(|| invented_word(rng, 2));
        let neck_radius = rng.range(&(11.0..12.1)) * MM;
        Self {
            shape,
            ml,
            diameter: d * MM,
            height: h * MM,
            punt: range_mm(rng, 1.5, 5.0),
            heel: range_mm(rng, 3.5, 6.5),
            wall: range_mm(rng, 2.0, 3.2),
            base: range_mm(rng, 3.5, 6.5),
            shoulder,
            neck_start,
            neck_radius,
            bead_radius: neck_radius + range_mm(rng, 1.6, 2.2),
            hue,
            scuffed: rng.chance(0.3),
            cap,
            fill: rng.range(&(0.82..0.94)),
            beer,
            label,
            label_size: Vec2::new(range_mm(rng, 50.0, 85.0), range_mm(rng, 45.0, 95.0)),
            neck_label: neck_label && !foiled,
            embossed,
            foil_neck: foiled.then(|| {
                *rng.choose(&[
                    Vec3::new(0.78, 0.6, 0.22),
                    Vec3::new(0.72, 0.72, 0.7),
                    Vec3::new(0.42, 0.04, 0.05),
                    Vec3::new(0.05, 0.14, 0.38),
                    Vec3::new(0.06, 0.2, 0.1),
                ])
            }),
            foil_length: rng.range(&(0.2..0.34)),
            stopper_height: range_mm(rng, 9.0, 12.5),
            shoulder_round: rng.range(&(0.75..1.25)),
        }
    }

    fn relief_band(&self) -> Option<(f32, f32)> {
        self.embossed.as_ref().map(|_| {
            let y = self.emboss_y();
            (y - 8.0 * MM, y + 8.0 * MM)
        })
    }

    fn emboss_y(&self) -> f32 {
        0.5 * (self.shoulder + self.neck_start) * self.height - 0.02 * self.height
    }

    fn outside(&self) -> Vec<Vec2> {
        let (r, h, n) = (0.5 * self.diameter, self.height, self.neck_radius);
        let (ys, yn) = (self.shoulder * h, self.neck_start * h);
        let sr = self.shoulder_round;
        let heel = self.heel;
        let mut p: Vec<(Vec2, f32)> = vec![
            (Vec2::new(0.0, self.punt), 0.0),
            (Vec2::new(0.5 * r, 0.7 * self.punt), 0.35 * r),
            (Vec2::new(r - 1.05 * heel, 0.0), 0.5 * heel),
            (Vec2::new(r, 0.95 * heel), 0.9 * heel),
        ];
        match self.shape {
            BeerShape::Longneck | BeerShape::SwingTop => {
                p.push((Vec2::new(r, ys), 0.42 * h * sr));
                p.push((Vec2::new(n, yn), 0.2 * h * sr));
            }
            BeerShape::Steinie | BeerShape::Stubby => {
                p.push((Vec2::new(r, ys), 0.55 * r * sr));
                p.push((Vec2::new(n + 1.5 * MM, yn), 0.14 * h * sr));
                p.push((Vec2::new(n, 0.5 * (yn + h)), 0.03 * h));
            }
            BeerShape::Euro => {
                p.push((Vec2::new(r, ys), 0.5 * r));
                p.push((Vec2::new(n * 1.28, 0.5 * (ys + yn) + 0.1 * (yn - ys)), 0.2 * h * sr));
                p.push((Vec2::new(n, yn), 0.1 * h * sr));
            }
            BeerShape::Belgian => {
                p.push((Vec2::new(r, ys), 0.34 * h * sr));
                p.push((Vec2::new(n, yn), 0.14 * h * sr));
            }
        }
        if self.shape == BeerShape::SwingTop {
            let (groove, lip) = (h - 20.0 * MM, n + 3.2 * MM);
            p.extend([
                (Vec2::new(n, groove - 4.0 * MM), 0.6 * MM),
                (Vec2::new(n - 0.6 * MM, groove), 0.6 * MM),
                (Vec2::new(n + 1.6 * MM, groove + 2.5 * MM), 0.7 * MM),
                (Vec2::new(n + 1.6 * MM, h - 9.0 * MM), 0.8 * MM),
                (Vec2::new(lip, h - 6.5 * MM), 0.9 * MM),
                (Vec2::new(lip, h - 1.0 * MM), 0.9 * MM),
                (Vec2::new(lip - 1.5 * MM, h), 0.0),
            ]);
        } else {
            p.extend([
                (Vec2::new(n, h - 14.0 * MM), 0.6 * MM),
                (Vec2::new(self.bead_radius - 0.5 * MM, h - 12.5 * MM), 0.5 * MM),
                (Vec2::new(self.bead_radius - 0.5 * MM, h - 10.8 * MM), 0.4 * MM),
                (Vec2::new(n, h - 9.4 * MM), 0.4 * MM),
                (Vec2::new(n, h - 7.8 * MM), 0.4 * MM),
                (Vec2::new(self.bead_radius, h - 6.6 * MM), 0.6 * MM),
                (Vec2::new(self.bead_radius, h - 1.4 * MM), 1.0 * MM),
                (Vec2::new(self.bead_radius - 1.4 * MM, h), 0.0),
            ]);
        }
        let mut points = outline(&p, 4.0 * MM);
        shell::fair(&mut points, 3.0 * self.heel, h - 16.0 * MM, 30);
        match self.relief_band() {
            Some(band) => shell::densify_band(&points, band, 0.45 * MM),
            None => points,
        }
    }

    pub fn top(&self) -> f32 {
        match self.shape {
            BeerShape::SwingTop => self.height + self.stopper_height,
            _ => self.height + 0.6 * MM,
        }
    }

    fn shell(&self) -> Shell {
        Shell::new(self.outside(), wall_profile(self.base, self.wall, 3.0 * self.heel), Some((self.neck_start * self.height, 8.4 * MM)))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let closure = if self.shape == BeerShape::SwingTop { "swing top" } else { "crown cap" };
        let mut part =
            Part::new("beer_bottle", format!("Beer bottle {:.0} ml, {}, {} glass, {closure}", self.ml, self.shape.name(), self.hue.name()));
        let shell = self.shell();
        let wobble = Wobble::new(rng, 0.08 * MM, &[1, 2, 3], 9.0);
        self.add_glass(rng, &mut part, &shell, &wobble);
        self.add_beer(rng, &mut part, &shell);
        if self.shape == BeerShape::SwingTop {
            self.add_swing_top(rng, &mut part, &shell);
        } else if let Some(color) = self.foil_neck {
            self.add_foil_neck(rng, &mut part, &shell, color);
        } else {
            crown_cap(rng, &mut part, self.height, self.bead_radius, self.cap);
        }
        self.add_labels(rng, &mut part, &shell, &wobble);
        let top = self.top();
        let mut outside = shell.outside.clone();
        outside.push(Vec2::new(self.bead_radius + 1.2 * MM, top));
        part.hulls(hulls_up(&outside, top, 0.5 * self.diameter - self.heel, 1.0));
        let marked = self.label.is_some() || self.embossed.is_some() || self.shape == BeerShape::SwingTop;
        part.symmetry(if marked { Symmetry::none() } else { Symmetry::revolution(Vec3::Y) });
        part
    }

    fn add_glass(&self, rng: &mut Rng, part: &mut Part, shell: &Shell, wobble: &Wobble) {
        let glass = part.material(self.hue.material(rng, false));
        let relief = self
            .embossed
            .as_ref()
            .map(|word| Relief::lettering(word, FRONT, shell.radius_at(self.emboss_y()), self.emboss_y(), 8.0 * MM, 1.5 * MM, 0.5 * MM));
        let mut refine = vec![(0.0, 0.05, 0.006), (PI, 0.05, 0.006)];
        refine.extend(relief.iter().map(|r| r.refine(0.45 * MM)));
        let thetas = columns(120, &refine);
        let r_body = 0.5 * self.diameter;
        let shape = radial_at(&thetas, shell.section.len(), |theta, i| {
            let q = shell.section[i];
            if !shell.is_outside(i) {
                return q;
            }
            let mut x = q.x + 0.15 * MM * shell::seam(theta, r_body, 0.7 * MM) * ease(q.y / (2.0 * MM));
            x += wobble.at(theta, q.y) * ease(q.x / r_body);
            if let Some(r) = &relief {
                x += r.height(theta, q.y);
            }
            Vec2::new(x, q.y)
        });
        part.add(glass, &shape);
    }

    fn add_beer(&self, rng: &mut Rng, part: &mut Part, shell: &Shell) {
        let m = part.material(Material::glass(1.34).absorption(self.beer, rng.range(&(0.02..0.05))));
        let level = (self.neck_start + (0.97 - self.neck_start) * self.fill) * self.height;
        let liquid = shell.liquid(level, 0.8 * MM);
        part.add(m, &radial_at(&columns(64, &[]), liquid.len(), |_, i| liquid[i]));
    }

    fn add_foil_neck(&self, rng: &mut Rng, part: &mut Part, shell: &Shell, color: Vec3) {
        let (h, top) = (self.height, self.top());
        let foil = part.material(Material::metal(color, rng.range(&(0.2..0.36))).clearcoat(0.6, 0.12));
        let bottom = h * (1.0 - self.foil_length);
        let mut rings: Vec<Vec2> = (0..=60)
            .map(|k| {
                let y = bottom + (h - bottom) * k as f32 / 60.0;
                Vec2::new(shell.radius_at(y) + 0.4 * MM, y)
            })
            .collect();
        rings.extend([
            Vec2::new(self.bead_radius + 0.7 * MM, top - 1.0 * MM),
            Vec2::new(self.bead_radius - 0.2 * MM, top),
            Vec2::new(0.0, top),
        ]);
        part.add(foil, &capsule_shell(&rings, rng.range(&(0.1..0.3)) * MM, None));
    }

    fn add_swing_top(&self, rng: &mut Rng, part: &mut Part, shell: &Shell) {
        let h = self.height;
        let porcelain = rng.chance(0.65);
        let body = if porcelain {
            Material::plastic(Vec3::new(0.86, 0.85, 0.8), rng.range(&(0.15..0.3))).clearcoat(1.0, 0.03)
        } else {
            Material::plastic(
                *rng.choose(&[Vec3::new(0.86, 0.85, 0.8), Vec3::splat(0.04), Vec3::new(0.6, 0.06, 0.05), Vec3::new(0.05, 0.12, 0.35)]),
                rng.range(&(0.25..0.45)),
            )
        };
        let stopper = part.material(body);
        let rs = shell.radius_at(h - 2.0 * MM) - 0.2 * MM;
        let cap_h = self.stopper_height;
        let profile = shell::outline(
            &[
                (Vec2::new(0.0, h + 1.0 * MM), 0.0),
                (Vec2::new(rs, h + 1.0 * MM), 0.6 * MM),
                (Vec2::new(rs, h + 0.45 * cap_h), 1.5 * MM),
                (Vec2::new(0.84 * rs, h + 0.8 * cap_h), 2.5 * MM),
                (Vec2::new(0.0, h + cap_h), 0.0),
            ],
            0.6 * MM,
        );
        part.add(stopper, &mesh::revolve(&profile, 64));
        let gasket = part.material(rrender_rubber(rng));
        part.add(
            gasket,
            &mesh::torus(rs - 2.2 * MM, 1.1 * MM, 48, 12).transformed(glam::Affine3A::from_translation(Vec3::Y * (h + 0.9 * MM))),
        );
        let wire = part.material(Material::metal(Vec3::new(0.78, 0.77, 0.74), rng.range(&(0.15..0.3))));
        let neck_y = h - range_mm(rng, 19.0, 23.0);
        let neck_r = shell.radius_at(neck_y) + 0.9 * MM;
        part.add(wire, &mesh::torus(neck_r, 0.85 * MM, 64, 10).transformed(glam::Affine3A::from_translation(Vec3::Y * neck_y)));
        let pivot = h + 0.45 * cap_h;
        for sign in [1.0f32, -1.0] {
            let path = [
                Vec3::new(sign * neck_r, neck_y, 0.0),
                Vec3::new(sign * (rs + 1.8 * MM), 0.5 * (neck_y + pivot), 0.0),
                Vec3::new(sign * (rs + 1.2 * MM), pivot, 0.0),
                Vec3::new(sign * rs, pivot, 0.0),
            ];
            part.add(wire, &mesh::sweep(&path, &mesh::circle(0.85 * MM, 8), false, true, Vec3::Z));
        }
        let (lever_y, lever_r) = (neck_y - range_mm(rng, 12.0, 22.0), neck_r + 2.0 * MM);
        let lever = [
            Vec3::new(rs + 1.2 * MM, pivot, 0.0),
            Vec3::new(rs + 1.6 * MM, pivot, 3.0 * MM),
            Vec3::new(lever_r, lever_y, rs + 3.0 * MM),
            Vec3::new(0.0, lever_y - 3.0 * MM, lever_r + 2.0 * MM),
            Vec3::new(-lever_r, lever_y, rs + 3.0 * MM),
            Vec3::new(-rs - 1.6 * MM, pivot, 3.0 * MM),
            Vec3::new(-rs - 1.2 * MM, pivot, 0.0),
        ];
        part.add(wire, &mesh::sweep(&lever, &mesh::circle(0.85 * MM, 8), false, true, Vec3::Y));
    }

    fn add_labels(&self, rng: &mut Rng, part: &mut Part, shell: &Shell, wobble: &Wobble) {
        let surface = |theta: f32, y: f32| shell.radius_at(y) + wobble.at(theta, y).max(0.0) + 0.15 * MM;
        let h = self.height;
        let Some(style) = self.label else {
            return;
        };
        let body_top = self.shoulder * h - 3.0 * MM;
        let lh = self.label_size.y.min(body_top - 12.0 * MM);
        let y0 = 0.5 * (body_top + 6.0 * MM) - 0.5 * lh;
        let w = self.label_size.x.min(0.92 * PI * 0.5 * self.diameter);
        let outline = match style {
            BeerLabel::Oval => Outline::Oval,
            BeerLabel::Retro => *rng.choose(&[Outline::Shield, Outline::Notched]),
            _ => *rng.choose(&[Outline::Rect, Outline::Rounded]),
        };
        let art = beer_label(rng, style, w / lh);
        let gloss = if style == BeerLabel::Painted { None } else { Some(rng.range(&(0.0..0.04))) };
        let material = art.material(part, gloss);
        label::add(
            part,
            material,
            Vec3::new(0.82, 0.8, 0.74),
            surface,
            Placement { theta: FRONT, width: w, y0, y1: y0 + lh, outline },
            0.1 * MM,
        );
        if self.neck_label {
            let yn = self.neck_start * h;
            let (ny0, ny1) = (yn - 22.0 * MM, yn + 6.0 * MM);
            let ring = 2.0 * PI * shell.radius_at(ny0) * rng.range(&(0.72..0.98));
            let art = neck_band(rng, ring / (ny1 - ny0));
            let material = art.material(part, None);
            label::add(
                part,
                material,
                Vec3::new(0.82, 0.8, 0.74),
                surface,
                Placement { theta: FRONT, width: ring, y0: ny0, y1: ny1, outline: Outline::Rect },
                0.1 * MM,
            );
        }
    }
}

fn rrender_rubber(rng: &mut Rng) -> Material {
    let c = *rng.choose(&[Vec3::new(0.55, 0.08, 0.05), Vec3::new(0.78, 0.5, 0.35), Vec3::splat(0.05)]);
    crate::finish::rubber(rng, c)
}

fn crown_cap(rng: &mut Rng, part: &mut Part, h: f32, bead: f32, color: Vec3) {
    let cap = part.material(lacquer(rng, color));
    let r = bead + rng.range(&(0.95..1.25)) * MM;
    let skirt = range_mm(rng, 5.4, 6.4);
    let top = h + 0.6 * MM;
    let rows = 26;
    let section: Vec<Vec2> = (0..=rows)
        .map(|k| {
            let t = k as f32 / rows as f32;
            let y = top - skirt * t;
            let corner = (1.0 - ease(t / 0.28)) * 0.9 * MM;
            Vec2::new(r - corner - 0.25 * MM * t, y)
        })
        .collect();
    let flute = rng.range(&(0.55..0.85)) * MM;
    let mut outer: Vec<Vec2> = section.iter().rev().copied().collect();
    outer.push(Vec2::new(0.0, top));
    let cols = 21 * 8;
    let n = outer.len();
    let skirt_rows = rows + 1;
    part.add(
        cap,
        &mesh::radial(n, cols, false, |theta, i| {
            let p = outer[i];
            if i >= skirt_rows {
                return Vec2::new(p.x.min(r - 0.9 * MM), p.y);
            }
            let t = 1.0 - i as f32 / rows as f32;
            let tooth = (0.5 + 0.5 * (21.0 * theta).cos()).powf(0.7);
            Vec2::new(p.x - flute * ease((t - 0.22) / 0.5) * (1.0 - tooth), p.y)
        }),
    );
    let print = crown_art(rng, color);
    let material = print.material(part, None);
    let m = part.material(material);
    part.add(m, &label::disc(r - 1.4 * MM, top + 0.02 * MM));
}

fn srgb(c: Vec3) -> [u8; 3] {
    let f = |v: f32| ((if v <= 0.0031308 { v * 12.92 } else { 1.055 * v.powf(1.0 / 2.4) - 0.055 }).clamp(0.0, 1.0) * 255.0) as u8;
    [f(c.x), f(c.y), f(c.z)]
}

fn crown_art(rng: &mut Rng, color: Vec3) -> Art {
    let ground = srgb(color);
    let luminance = ground[0] as f32 * 0.3 + ground[1] as f32 * 0.59 + ground[2] as f32 * 0.11;
    let ink = Ink::flat(if luminance > 130.0 { [40, 24, 18] } else { [235, 228, 210] });
    let mut art = Art::new(256, 256, Ink { color: ground, roughness: 0.3, metal: false });
    let c = Vec2::splat(128.0);
    art.circle(c, 108.0, 3.0, ink);
    art.write_fit(&invented_word(rng, 2), 128.0, 128.0, 170.0, 44.0, 6.0, ink);
    art
}

fn beer_label(rng: &mut Rng, style: BeerLabel, aspect: f32) -> Art {
    let h = 560u32;
    let w = (h as f32 * aspect).clamp(280.0, 960.0) as u32;
    let (wf, hf) = (w as f32, h as f32);
    let name = invented_word(rng, 2);
    let kind = *rng.choose(&["PILSNER", "LAGER", "PALE ALE", "STOUT", "HELL", "WEIZEN", "DUNKEL", "BOCK"]);
    let foil = Ink::foil(*rng.choose(&[[210u8, 170, 90], [195, 195, 192]]));
    let mut art;
    match style {
        BeerLabel::Banner => {
            let ground = *rng.choose(&[[34u8, 62, 110], [120, 24, 28], [30, 90, 60], [235, 225, 196], [28, 28, 30]]);
            art = Art::new(w, h, Ink { color: ground, roughness: 0.42, metal: false });
            let ink = Ink::flat(if ground[0] > 180 { [32, 24, 18] } else { [240, 232, 212] });
            art.band(0.72, 0.78, foil);
            art.band(0.26, 0.32, foil);
            art.write_fit(&name, 0.5 * wf, 0.52 * hf, 0.86 * wf, 0.24 * hf, 10.0, ink);
            art.write_fit(kind, 0.5 * wf, 0.16 * hf, 0.56 * wf, 0.08 * hf, 4.5, ink);
            art.write_fit("BREWED WITH CARE", 0.5 * wf, 0.87 * hf, 0.6 * wf, 0.05 * hf, 2.6, ink);
        }
        BeerLabel::Oval => {
            let ground = *rng.choose(&[[244u8, 238, 220], [210, 180, 120], [120, 28, 30], [24, 56, 44]]);
            art = Art::new(w, h, Ink { color: ground, roughness: 0.48, metal: false });
            let ink = Ink::flat(if ground[0] > 180 { [90, 24, 26] } else { [240, 232, 212] });
            art.circle(Vec2::new(0.5 * wf, 0.5 * hf), 0.44 * hf, 4.0, ink);
            art.write_fit(&name, 0.5 * wf, 0.5 * hf, 0.78 * wf, 0.2 * hf, 9.0, ink);
            art.write_fit(kind, 0.5 * wf, 0.27 * hf, 0.46 * wf, 0.07 * hf, 3.6, foil);
        }
        BeerLabel::Retro => {
            art = Art::new(w, h, Ink { color: [232, 214, 170], roughness: 0.7, metal: false });
            let ink = Ink::flat([96, 30, 22]);
            art.frame(0.05 * hf, 4.0, ink);
            art.band(0.68, 0.74, ink);
            art.write_fit(&name, 0.5 * wf, 0.52 * hf, 0.8 * wf, 0.22 * hf, 10.0, ink);
            art.write_fit(kind, 0.5 * wf, 0.84 * hf, 0.5 * wf, 0.08 * hf, 4.0, ink);
            art.write_fit("EST 1890", 0.5 * wf, 0.2 * hf, 0.4 * wf, 0.06 * hf, 3.0, ink);
        }
        BeerLabel::Painted => {
            art = Art::new(w, h, Ink { color: [238, 234, 224], roughness: 0.35, metal: false });
            let ink = Ink::flat(*rng.choose(&[[210u8, 40, 30], [30, 60, 130], [20, 20, 20]]));
            art.write_fit(&name, 0.5 * wf, 0.58 * hf, 0.86 * wf, 0.28 * hf, 12.0, ink);
            art.write_fit(kind, 0.5 * wf, 0.28 * hf, 0.6 * wf, 0.09 * hf, 4.5, ink);
        }
    }
    art
}

fn neck_band(rng: &mut Rng, aspect: f32) -> Art {
    let h = 160u32;
    let w = (h as f32 * aspect).clamp(320.0, 1024.0) as u32;
    let (wf, hf) = (w as f32, h as f32);
    let ground = *rng.choose(&[[210u8, 174, 96], [190, 190, 186], [120, 24, 28], [28, 56, 110], [244, 238, 222]]);
    let metal = ground[0] == ground[1] || ground[0] == 210;
    let mut art = Art::new(w, h, Ink { color: ground, roughness: if metal { 0.28 } else { 0.5 }, metal });
    let ink = Ink::flat(if ground[0] > 180 && ground[2] > 150 { [40, 30, 24] } else { [28, 22, 18] });
    art.band(0.0, 0.1, ink);
    art.band(0.9, 1.0, ink);
    let word = invented_word(rng, 2);
    let mut x = 0.14 * wf;
    while x < wf {
        art.write_fit(&word, x, 0.5 * hf, 0.2 * wf, 0.5 * hf, 4.5, ink);
        x += 0.3 * wf;
    }
    art
}

pub fn beer_bottle(rng: &mut Rng) -> Part {
    BeerBottle::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum WaterForm {
    Ribbed,
    Smooth,
    Grip,
    Sport,
    Eco,
    Glass,
    Steel,
    Squeeze,
}

impl WaterForm {
    fn name(self) -> &'static str {
        match self {
            Self::Ribbed => "ribbed PET",
            Self::Smooth => "smooth PET",
            Self::Grip => "waisted PET",
            Self::Sport => "sport-cap PET",
            Self::Eco => "ultralight PET",
            Self::Glass => "glass",
            Self::Steel => "stainless",
            Self::Squeeze => "soft squeeze",
        }
    }

    fn is_pet(self) -> bool {
        !matches!(self, Self::Glass | Self::Steel | Self::Squeeze)
    }
}

#[derive(Clone, Debug)]
pub struct WaterBottle {
    pub form: WaterForm,
    pub ml: f32,
    pub diameter: f32,
    pub height: f32,
    pub wall: f32,
    pub petaloid: bool,
    pub feet: u32,
    pub shoulder: f32,
    pub waist: f32,
    pub ribs: f32,
    pub rib_depth: f32,
    pub label_center: f32,
    pub label_height: f32,
    pub neck_radius: f32,
    pub dents: f32,
    pub fill: f32,
    pub shoulder_round: f32,
    pub dome: f32,
    pub foot_ratio: f32,
    pub cap: Vec3,
    pub hue: Hue,
    pub labelled: bool,
    pub powder: Option<Vec3>,
}

impl WaterBottle {
    pub fn sample(rng: &mut Rng) -> Self {
        let form = rng.weighted(&[
            (WaterForm::Ribbed, 3.5),
            (WaterForm::Eco, 1.5),
            (WaterForm::Smooth, 1.5),
            (WaterForm::Grip, 1.2),
            (WaterForm::Sport, 1.0),
            (WaterForm::Glass, 1.2),
            (WaterForm::Steel, 1.1),
            (WaterForm::Squeeze, 1.0),
        ]);
        let ml: f32 = match form {
            WaterForm::Ribbed => *rng.choose(&[330.0, 500.0, 500.0, 750.0, 1000.0]),
            WaterForm::Eco => *rng.choose(&[350.0, 500.0, 500.0, 600.0]),
            WaterForm::Smooth => *rng.choose(&[500.0, 1000.0, 1500.0]),
            WaterForm::Grip => *rng.choose(&[1000.0, 1500.0, 2000.0]),
            WaterForm::Sport => *rng.choose(&[500.0, 750.0, 1000.0]),
            WaterForm::Glass => *rng.choose(&[330.0, 500.0, 750.0, 1000.0]),
            WaterForm::Steel => *rng.choose(&[350.0, 500.0, 750.0, 1000.0]),
            WaterForm::Squeeze => *rng.choose(&[500.0, 620.0, 750.0, 950.0]),
        };
        let k = (ml / 500.0).cbrt();
        let (d0, h0) = match form {
            WaterForm::Ribbed | WaterForm::Eco => (rng.range(&(60.0..68.0)), rng.range(&(190.0..225.0))),
            WaterForm::Smooth | WaterForm::Sport => (rng.range(&(63.0..71.0)), rng.range(&(195.0..225.0))),
            WaterForm::Grip => (rng.range(&(66.0..73.0)), rng.range(&(205.0..230.0))),
            WaterForm::Glass => (rng.range(&(58.0..72.0)), rng.range(&(195.0..240.0))),
            WaterForm::Steel => (rng.range(&(65.0..76.0)), rng.range(&(185.0..225.0))),
            WaterForm::Squeeze => (rng.range(&(68.0..76.0)), rng.range(&(150.0..185.0))),
        };
        let hue = match form {
            WaterForm::Smooth => rng.weighted(&[(Hue::Flint, 4.0), (Hue::Antique, 1.0), (Hue::Cobalt, 0.8)]),
            WaterForm::Glass => rng.weighted(&[(Hue::Flint, 4.0), (Hue::Antique, 2.0), (Hue::Cobalt, 1.5), (Hue::Amber, 0.3)]),
            _ => Hue::Flint,
        };
        let cap = *rng.choose(&[
            Vec3::new(0.03, 0.12, 0.55),
            Vec3::new(0.85, 0.85, 0.83),
            Vec3::new(0.05, 0.35, 0.12),
            Vec3::new(0.6, 0.04, 0.04),
            Vec3::new(0.35, 0.6, 0.85),
            Vec3::new(0.02, 0.02, 0.02),
            Vec3::new(0.55, 0.75, 0.9),
        ]);
        let ribbed = matches!(form, WaterForm::Ribbed | WaterForm::Eco) || (form == WaterForm::Sport && rng.chance(0.5));
        let tinted = form == WaterForm::Squeeze || (form == WaterForm::Steel && rng.chance(0.6));
        let powder = tinted.then(|| {
            *rng.choose(&[
                Vec3::new(0.05, 0.3, 0.45),
                Vec3::new(0.05, 0.05, 0.06),
                Vec3::new(0.6, 0.12, 0.1),
                Vec3::new(0.55, 0.62, 0.55),
                Vec3::new(0.82, 0.8, 0.74),
                Vec3::new(0.12, 0.3, 0.2),
            ])
        });
        Self {
            form,
            ml,
            diameter: d0 * k * MM,
            height: h0 * k * MM,
            wall: match form {
                WaterForm::Eco => range_mm(rng, 0.14, 0.24),
                WaterForm::Glass => range_mm(rng, 2.2, 3.6),
                _ => range_mm(rng, 0.25, 0.45),
            },
            petaloid: form == WaterForm::Smooth || (form.is_pet() && rng.chance(0.45)),
            feet: *rng.choose(&[5, 5, 6]),
            shoulder: rng.range(&(0.58..0.72)),
            waist: if matches!(form, WaterForm::Grip | WaterForm::Squeeze) { rng.range(&(0.06..0.13)) } else { 0.0 },
            ribs: if ribbed { range_mm(rng, 5.0, 10.0) } else { 0.0 },
            rib_depth: if form == WaterForm::Eco { range_mm(rng, 1.5, 2.8) } else { range_mm(rng, 0.8, 1.7) },
            label_center: rng.range(&(0.42..0.62)),
            label_height: range_mm(rng, 34.0, 72.0) * k.min(1.15),
            shoulder_round: rng.range(&(0.75..1.3)),
            dome: range_mm(rng, 2.5, 6.0),
            foot_ratio: rng.range(&(0.66..0.8)),
            neck_radius: range_mm(rng, 12.3, 13.1),
            dents: if form.is_pet() { rng.range(&(0.0..0.8)) * MM } else { 0.0 },
            fill: match form {
                WaterForm::Steel | WaterForm::Squeeze => 0.0,
                _ if rng.chance(0.12) => rng.range(&(0.15..0.5)),
                _ => rng.range(&(0.86..0.97)),
            },
            cap,
            hue,
            labelled: rng.chance(0.85),
            powder,
        }
    }

    pub fn height(&self) -> f32 {
        self.height + self.cap_rise()
    }

    fn cap_rise(&self) -> f32 {
        match self.form {
            WaterForm::Sport | WaterForm::Squeeze => 28.0 * MM,
            WaterForm::Steel => STEEL_LID + STEEL_LOOP + 1.5 * MM,
            WaterForm::Glass => 1.5 * MM,
            _ => 1.0 * MM,
        }
    }

    fn label_band(&self) -> (f32, f32) {
        let center = self.label_center * self.shoulder * self.height;
        let half = 0.5 * self.label_height.min(0.72 * self.shoulder * self.height);
        (center - half, center + half)
    }

    fn rib_mask(&self, y: f32) -> f32 {
        if self.ribs <= 0.0 {
            return 0.0;
        }
        let h = self.height;
        let (lo, hi) = (0.1 * h, 0.94 * self.shoulder * h);
        let fade = |a: f32, b: f32| ease((y - a) / (2.5 * MM)) * ease((b - y) / (2.5 * MM));
        if self.labelled {
            let (l0, l1) = self.label_band();
            fade(lo, l0) + fade(l1, hi)
        } else {
            fade(lo, hi)
        }
    }

    fn base_points(&self) -> Vec<(Vec2, f32)> {
        let (r, h) = (0.5 * self.diameter, self.height);
        if self.petaloid {
            let (dome, foot) = (self.dome, self.foot_ratio * r);
            vec![
                (Vec2::new(0.0, dome), 0.0),
                (Vec2::new(0.4 * foot, 0.95 * dome), 0.4 * r),
                (Vec2::new(foot, 0.0), 1.5 * MM),
                (Vec2::new(r, 0.12 * h), 0.14 * h * self.shoulder_round),
            ]
        } else {
            let dome = 2.0 * MM;
            vec![
                (Vec2::new(0.0, dome), 0.0),
                (Vec2::new(0.8 * r, 0.9 * dome), 4.0 * MM),
                (Vec2::new(r - 3.0 * MM, 0.0), 2.0 * MM),
                (Vec2::new(r, 7.0 * MM), 5.5 * MM),
            ]
        }
    }

    fn outside(&self) -> Vec<Vec2> {
        let (r, h, neck) = (0.5 * self.diameter, self.height, self.neck_radius);
        let shoulder = self.shoulder * h;
        let mut p = self.base_points();
        if self.form == WaterForm::Grip {
            let (y0, y1) = (0.42 * h, 0.6 * h);
            p.push((Vec2::new(r, y0 - 12.0 * MM), 8.0 * MM));
            p.push((Vec2::new(r * (1.0 - self.waist), 0.5 * (y0 + y1)), 16.0 * MM));
            p.push((Vec2::new(r, y1 + 12.0 * MM), 8.0 * MM));
        }
        p.push((Vec2::new(r, shoulder), 0.28 * h * self.shoulder_round));
        if self.form == WaterForm::Glass {
            let n = neck + 1.2 * MM;
            p.push((Vec2::new(n, h - 38.0 * MM), 0.12 * h));
            p.extend([
                (Vec2::new(n, h - 22.0 * MM), 0.6 * MM),
                (Vec2::new(n + 1.6 * MM, h - 20.5 * MM), 0.6 * MM),
                (Vec2::new(n + 1.6 * MM, h - 18.5 * MM), 0.6 * MM),
                (Vec2::new(n + 0.6 * MM, h - 17.0 * MM), 0.5 * MM),
                (Vec2::new(n + 0.6 * MM, h - 1.0 * MM), 0.8 * MM),
                (Vec2::new(n - 0.5 * MM, h), 0.0),
            ]);
        } else {
            p.push((Vec2::new(neck + 1.5 * MM, h - 24.0 * MM), 7.0 * MM));
            p.extend([
                (Vec2::new(neck + 0.7 * MM, h - 22.0 * MM), 0.4 * MM),
                (Vec2::new(neck + 4.0 * MM, h - 21.5 * MM), 0.4 * MM),
                (Vec2::new(neck + 4.0 * MM, h - 20.0 * MM), 0.4 * MM),
                (Vec2::new(neck, h - 19.5 * MM), 0.4 * MM),
                (Vec2::new(neck, h), 0.0),
            ]);
        }
        let points = outline(&p, 3.0 * MM);
        if self.ribs <= 0.0 {
            return points;
        }
        shell::densify_band(&points, (0.08 * h, 0.96 * shoulder), 1.1 * MM)
            .into_iter()
            .map(|q| {
                let phase = q.y / self.ribs * TAU;
                let cut = self.rib_depth * (0.5 + 0.5 * phase.cos()).powi(3) * self.rib_mask(q.y).min(1.0);
                Vec2::new(q.x - cut, q.y)
            })
            .collect()
    }

    fn shell(&self) -> Shell {
        let bore = match self.form {
            WaterForm::Glass => Some((self.height - 36.0 * MM, 10.2 * MM)),
            _ => Some((self.height - 26.0 * MM, 10.8 * MM)),
        };
        let base = self.wall * if self.form == WaterForm::Glass { 2.2 } else { 3.0 };
        Shell::new(self.outside(), wall_profile(base, self.wall, 6.0 * MM), bore)
    }

    fn deform(&self, theta: f32, p: Vec2, dents: &Wobble) -> Vec2 {
        let mut x = p.x;
        if self.petaloid && p.y < 0.13 * self.height {
            let valley = (0.5 - 0.5 * (self.feet as f32 * theta).cos()).powi(2);
            x *= 1.0 - 0.27 * valley * (1.0 - p.y / (0.13 * self.height)).powi(2);
        }
        let body = ease(p.y / (0.08 * self.height)) * ease((0.86 * self.height - p.y) / (0.1 * self.height));
        Vec2::new(x + dents.at(theta, p.y) * body, p.y)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mut part = Part::new("water_bottle", format!("Water bottle {:.0} ml, {}", self.ml, self.form.name()));
        match self.form {
            WaterForm::Steel => self.add_steel(rng, &mut part),
            WaterForm::Squeeze => self.add_squeeze(rng, &mut part),
            _ => self.add_clear(rng, &mut part),
        }
        part.symmetry(self.symmetry());
        part
    }

    pub fn symmetry(&self) -> Symmetry {
        if self.form == WaterForm::Steel {
            Symmetry::cyclic(Vec3::Y, 2)
        } else if self.labelled || self.dents > 0.25 * MM {
            Symmetry::none()
        } else if self.petaloid {
            Symmetry::cyclic(Vec3::Y, self.feet)
        } else {
            Symmetry::revolution(Vec3::Y)
        }
    }

    fn add_clear(&self, rng: &mut Rng, part: &mut Part) {
        let shell = self.shell();
        let dents = if self.dents > 0.0 { Wobble::new(rng, self.dents, &[2, 3, 4], 8.0) } else { Wobble::none() };
        let material = if self.form == WaterForm::Glass { self.hue.material(rng, false) } else { pet_material(rng, self.hue) };
        let body = part.material(material);
        let thetas = columns(if self.petaloid { 132 } else { 96 }, &[]);
        part.add(body, &radial_at(&thetas, shell.section.len(), |theta, i| self.deform(theta, shell.section[i], &dents)));
        if self.fill > 0.0 {
            let water = part.material(Material::glass(1.333).absorption(Vec3::new(0.82, 0.93, 0.96), 0.6));
            let level = (self.fill * (self.height - 30.0 * MM)).max(20.0 * MM);
            let liquid = shell.liquid(level, 0.9 * MM);
            part.add(water, &radial_at(&columns(72, &[]), liquid.len(), |theta, i| self.deform(theta, liquid[i], &dents)));
        }
        match self.form {
            WaterForm::Glass => ropp_cap(rng, part, self.height, self.neck_radius + 1.8 * MM, self.cap),
            WaterForm::Sport => {
                let radius = range_mm(rng, 15.0, 17.0);
                sport_cap(rng, part, self.height, self.cap, radius);
            }
            _ => pco_cap(rng, part, self.height, self.cap),
        }
        if self.labelled {
            self.add_label(rng, part, &shell, &dents);
        }
        let top = self.height();
        let mut outside = shell.outside.clone();
        outside.push(Vec2::new(16.5 * MM, top));
        part.hulls(hulls_up(&outside, top, 0.45 * self.diameter, 1.0));
    }

    fn add_label(&self, rng: &mut Rng, part: &mut Part, shell: &Shell, dents: &Wobble) {
        let (y0, y1) = self.label_band();
        let surface = |theta: f32, y: f32| self.deform(theta, Vec2::new(shell.radius_at(y), y), dents).x + 0.14 * MM;
        let wrap = if self.form == WaterForm::Glass { rng.range(&(0.42..0.62)) } else { 1.0 };
        let width = TAU * shell.radius_at(0.5 * (y0 + y1)) * wrap;
        let art = water_label(rng, width / (y1 - y0), self.form);
        let grain = (self.form == WaterForm::Glass).then_some(0.03);
        let material = art.material(part, grain);
        let at = Placement { theta: FRONT, width, y0, y1, outline: Outline::Rect };
        label::add(part, material, Vec3::new(0.9, 0.9, 0.86), surface, at, 0.09 * MM);
    }

    fn add_squeeze(&self, rng: &mut Rng, part: &mut Part) {
        let (r, h) = (0.5 * self.diameter, self.height);
        let color = self.powder.unwrap_or(Vec3::new(0.86, 0.86, 0.84));
        let body = part.material(Material::plastic(color, rng.range(&(0.45..0.68))));
        let throat = r * (1.0 - self.waist);
        let collar = r * rng.range(&(0.78..0.88));
        let outer = outline(
            &[
                (Vec2::new(0.0, 1.5 * MM), 0.0),
                (Vec2::new(r - 4.0 * MM, 0.0), 2.0 * MM),
                (Vec2::new(r, 4.0 * MM), 3.0 * MM),
                (Vec2::new(r, 0.36 * h), 10.0 * MM),
                (Vec2::new(throat, 0.54 * h), 14.0 * MM),
                (Vec2::new(r * 0.98, 0.72 * h), 10.0 * MM),
                (Vec2::new(collar, h - 4.0 * MM), 5.0 * MM),
                (Vec2::new(collar, h), 0.0),
            ],
            4.0 * MM,
        );
        part.add(body, &mesh::revolve(&outer, 128));
        sport_cap(rng, part, h, self.cap, collar + 0.6 * MM);
        if self.labelled {
            let (y0, y1) = (0.08 * h, 0.32 * h);
            let surface = |_: f32, y: f32| vessel::radius_at(&outer, y) + 0.05 * MM;
            let width = TAU * r * rng.range(&(0.35..0.7));
            let art = water_label(rng, width / (y1 - y0), self.form);
            let material = art.material(part, None);
            let at = Placement { theta: FRONT, width, y0, y1, outline: Outline::Rounded };
            label::add(part, material, color, surface, at, 0.04 * MM);
        }
        let top = self.height();
        let mut profile = outer.clone();
        profile.push(Vec2::new(collar + 1.6 * MM, top));
        part.hulls(hulls_up(&profile, top, r - 4.0 * MM, 1.0));
    }

    fn add_steel(&self, rng: &mut Rng, part: &mut Part) {
        let (r, h) = (0.5 * self.diameter, self.height);
        let (neck, shoulder) = (r * rng.range(&(0.62..0.78)), self.shoulder * h);
        let body = match self.powder {
            Some(c) => finish::powder_coat(rng, c),
            None => finish::kitchen_stainless(rng, finish::Grain::U).1,
        };
        let m = part.material(body);
        let outer = outline(
            &[
                (Vec2::new(0.0, 0.0), 0.0),
                (Vec2::new(r - 1.5 * MM, 0.0), 2.0 * MM),
                (Vec2::new(r, 2.5 * MM), 2.0 * MM),
                (Vec2::new(r, shoulder), 0.2 * h),
                (Vec2::new(neck, h - 14.0 * MM), 5.0 * MM),
                (Vec2::new(neck, h), 0.0),
            ],
            3.0 * MM,
        );
        part.add(m, &mesh::revolve(&outer, 128));
        let lid = part.material(lacquer(rng, self.powder.unwrap_or(Vec3::splat(0.04))));
        let rise = STEEL_LID;
        let profile = outline(
            &[
                (Vec2::new(0.0, h - 2.0 * MM), 0.0),
                (Vec2::new(neck + 2.5 * MM, h - 2.0 * MM), 0.0),
                (Vec2::new(neck + 2.5 * MM, h + 1.0 * MM), 1.0 * MM),
                (Vec2::new(neck + 1.5 * MM, h + rise), 2.0 * MM),
                (Vec2::new(0.0, h + rise), 0.0),
            ],
            1.5 * MM,
        );
        part.add(lid, &mesh::revolve(&profile, 96));
        let y = h + rise - 2.0 * MM;
        let path = [
            Vec3::new(-neck * 0.72, y, 0.0),
            Vec3::new(-neck * 0.6, y + 13.0 * MM, 0.0),
            Vec3::new(0.0, y + STEEL_LOOP, 0.0),
            Vec3::new(neck * 0.6, y + 13.0 * MM, 0.0),
            Vec3::new(neck * 0.72, y, 0.0),
        ];
        part.add(lid, &mesh::sweep(&path, &mesh::rounded_rect(Vec2::new(2.6 * MM, 7.0 * MM), 1.2 * MM), false, true, Vec3::Z));
        part.hulls([
            hull::frustum(r, 0.0, r, shoulder),
            hull::frustum(r, shoulder, neck + 2.5 * MM, h - 2.0 * MM),
            hull::frustum(neck + 2.5 * MM, h - 2.0 * MM, neck + 1.5 * MM, y + STEEL_LOOP),
        ]);
    }
}

fn pet_material(rng: &mut Rng, hue: Hue) -> Material {
    let (color, distance) = match hue {
        Hue::Antique => (Vec3::new(0.42, 0.72, 0.5), 0.012),
        Hue::Cobalt => (Vec3::new(0.4, 0.58, 0.95), 0.014),
        _ => (if rng.chance(0.3) { Vec3::new(0.84, 0.91, 0.97) } else { Vec3::new(0.97, 0.98, 0.98) }, 0.02),
    };
    Material::glass(1.575).absorption(color, distance).roughness(rng.range(&(0.0..0.02)))
}

fn pco_cap(rng: &mut Rng, part: &mut Part, h: f32, color: Vec3) {
    let cap = part.material(finish::molded(rng, color));
    let (bottom, top) = (h - range_mm(rng, 16.0, 18.5), h + 1.0 * MM);
    let r = range_mm(rng, 15.0, 16.2);
    let profile = outline(
        &[
            (Vec2::new(r - 0.5 * MM, bottom), 0.0),
            (Vec2::new(r, bottom + 0.7 * MM), 0.4 * MM),
            (Vec2::new(r + 0.15 * MM, top - 1.2 * MM), 1.0 * MM),
            (Vec2::new(r - 1.3 * MM, top), 0.9 * MM),
            (Vec2::new(0.0, top), 0.0),
        ],
        0.5 * MM,
    );
    let flutes = rng.count(&(80..140)) as f32;
    part.add(
        cap,
        &mesh::radial(profile.len(), 240, false, |theta, i| {
            let p = profile[i];
            let grip = p.y > bottom + 2.2 * MM && p.y < top - 1.6 * MM && p.x > r - 0.5 * MM;
            Vec2::new(p.x + if grip { 0.28 * MM * (0.5 + 0.5 * (flutes * theta).cos()) } else { 0.0 }, p.y)
        }),
    );
    part.add(cap, &mesh::tube(r - 1.6 * MM, r - 0.2 * MM, bottom - 3.5 * MM, bottom - 0.9 * MM, 0.3 * MM, 72));
}

fn ropp_cap(rng: &mut Rng, part: &mut Part, h: f32, r: f32, color: Vec3) {
    let m = part.material(lacquer(rng, color));
    let bottom = h - range_mm(rng, 18.0, 25.0);
    let top = h + 1.5 * MM;
    let profile: Vec<Vec2> = (0..=44)
        .map(|k| Vec2::new(r + 0.35 * MM, bottom + (top - bottom) * k as f32 / 44.0))
        .chain([Vec2::new(r - 0.7 * MM, top), Vec2::new(0.0, top)])
        .collect();
    let ridges = rng.count(&(60..90)) as f32;
    part.add(
        m,
        &mesh::radial(profile.len(), 240, false, |theta, i| {
            let p = profile[i];
            let groove = (p.y - bottom).rem_euclid(3.2 * MM);
            let thread = if p.y < h - 6.0 * MM && p.x > r { -0.3 * MM * (1.0 - ease((groove - 1.2 * MM).abs() / (0.6 * MM))) } else { 0.0 };
            let knurl = if p.y > top - 6.0 * MM && p.x > r { 0.18 * MM * (0.5 + 0.5 * (ridges * theta).cos()) } else { 0.0 };
            Vec2::new(p.x + thread + knurl, p.y)
        }),
    );
}

fn sport_cap(rng: &mut Rng, part: &mut Part, h: f32, color: Vec3, r: f32) {
    let base = part.material(finish::molded(rng, color));
    let profile = outline(
        &[
            (Vec2::new(r - 0.4 * MM, h - 17.0 * MM), 0.0),
            (Vec2::new(r, h - 16.0 * MM), 0.4 * MM),
            (Vec2::new(r + 1.0 * MM, h + 1.0 * MM), 1.2 * MM),
            (Vec2::new(0.55 * r, h + 8.0 * MM), 3.0 * MM),
            (Vec2::new(0.42 * r, h + 11.0 * MM), 0.0),
            (Vec2::new(0.0, h + 11.0 * MM), 0.0),
        ],
        0.8 * MM,
    );
    part.add(base, &mesh::revolve(&profile, 128));
    let tint = *rng.choose(&[Vec3::new(0.9, 0.9, 0.88), Vec3::new(0.15, 0.5, 0.85), Vec3::new(0.04, 0.04, 0.05)]);
    let tip = part.material(Material::plastic(tint, rng.range(&(0.35..0.6))));
    let nozzle = outline(
        &[
            (Vec2::new(0.4 * r, h + 9.0 * MM), 0.0),
            (Vec2::new(0.4 * r, h + 22.0 * MM), 0.4 * MM),
            (Vec2::new(0.52 * r, h + 24.0 * MM), 0.6 * MM),
            (Vec2::new(0.48 * r, h + 28.0 * MM), 1.2 * MM),
            (Vec2::new(0.0, h + 28.0 * MM), 0.0),
        ],
        0.8 * MM,
    );
    part.add(tip, &mesh::revolve(&nozzle, 64));
}

fn water_label(rng: &mut Rng, aspect: f32, form: WaterForm) -> Art {
    let h = 480u32;
    let w = (h as f32 * aspect).clamp(360.0, 1800.0) as u32;
    let (wf, hf) = (w as f32, h as f32);
    let panel = wf.min(1.4 * hf);
    let name = invented_word(rng, 2);
    let (top, bottom) = *rng.choose(&[
        ([40u8, 110, 190], [190, 230, 245]),
        ([18, 66, 120], [80, 170, 210]),
        ([235, 242, 248], [150, 200, 235]),
        ([70, 140, 90], [200, 228, 200]),
    ]);
    let mut art = Art::new(w, h, Ink { color: bottom, roughness: 0.35, metal: false });
    art.gradient(0.0, 1.0, bottom, top, 0.35);
    let light = Ink::flat([248, 250, 252]);
    let peaks = rng.count(&(3..7));
    for k in 0..peaks {
        let x = wf * (k as f32 + 0.5) / peaks as f32;
        let s = rng.range(&(0.12..0.22)) * hf;
        let (l, c, e) = (Vec2::new(x - 2.2 * s, 0.22 * hf), Vec2::new(x, 0.22 * hf + s), Vec2::new(x + 2.2 * s, 0.22 * hf));
        art.capsule(l, c, 3.5, light);
        art.capsule(c, e, 3.5, light);
    }
    let dark = Ink::flat([16, 36, 74]);
    let cx = 0.5 * wf;
    art.write_fit(&name, cx, 0.68 * hf, 0.9 * panel, 0.3 * hf, 12.0, light);
    let kind = if form == WaterForm::Glass { "MINERAL WATER" } else { "NATURAL SPRING WATER" };
    art.write_fit(kind, cx, 0.42 * hf, 0.7 * panel, 0.07 * hf, 3.2, dark);
    art.lines(cx - 0.45 * panel, cx + 0.45 * panel, 0.12 * hf, 3, 0.05 * hf, 0.018 * hf, dark, rng);
    art
}

pub fn water_bottle(rng: &mut Rng) -> Part {
    WaterBottle::sample(rng).build(rng)
}
