use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Vec2, Vec3};
use rrender_model::{Joint, Material, Rng, Symmetry};

use super::label::{self, Art, Ink, Outline, Placement, invented_word};
use super::shell::{self, Hue, Relief, Shell, Wobble, columns, outline, radial_at, wall_profile};
use super::{Pattern, glass_name};
use crate::finish::{self, GlassTint};
use crate::mesh::ease;
use crate::mesh::{self, Shape};
use crate::metric::{MM, range_mm};
use crate::vessel;
use crate::{Part, hull};

pub const JAR_FINISHES: [f32; 7] = [43.0, 53.0, 58.0, 63.0, 70.0, 77.0, 82.0];

const FRONT: f32 = -FRAC_PI_2;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum JarForm {
    Straight,
    Shouldered,
    Mason,
    Quilted,
    Hexagonal,
    Squat,
    Tall,
}

impl JarForm {
    fn name(self) -> &'static str {
        match self {
            Self::Straight => "straight",
            Self::Shouldered => "shouldered",
            Self::Mason => "canning",
            Self::Quilted => "quilted",
            Self::Hexagonal => "hexagonal",
            Self::Squat => "squat",
            Self::Tall => "tall",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LidStyle {
    Twist,
    Band,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Contents {
    Empty,
    Honey,
    Jam,
    Sauce,
    Butter,
    Brine,
    Pickles,
}

impl Contents {
    fn material(self, rng: &mut Rng) -> Option<Material> {
        Some(match self {
            Self::Empty => return None,
            Self::Honey => Material::glass(1.49).absorption(Vec3::new(0.82, 0.46, 0.08), rng.range(&(0.012..0.03))),
            Self::Brine | Self::Pickles => Material::glass(1.34).absorption(Vec3::new(0.86, 0.84, 0.5), rng.range(&(0.06..0.15))),
            Self::Jam => {
                let c = *rng.choose(&[
                    Vec3::new(0.32, 0.02, 0.05),
                    Vec3::new(0.5, 0.05, 0.03),
                    Vec3::new(0.12, 0.02, 0.14),
                    Vec3::new(0.72, 0.34, 0.05),
                ]);
                Material::plastic(c, rng.range(&(0.12..0.3))).clearcoat(0.8, 0.05)
            }
            Self::Sauce => Material::plastic(Vec3::new(0.46, 0.05, 0.02) * rng.range(&(0.8..1.15)), rng.range(&(0.3..0.5))),
            Self::Butter => Material::plastic(Vec3::new(0.56, 0.36, 0.17) * rng.range(&(0.85..1.1)), rng.range(&(0.4..0.65))),
        })
    }
}

#[derive(Clone, Debug)]
pub struct ScrewJar {
    pub form: JarForm,
    pub diameter: f32,
    pub height: f32,
    pub finish: f32,
    pub hexagonal: bool,
    pub corner: f32,
    pub wall: f32,
    pub base: f32,
    pub heel: f32,
    pub shoulder: f32,
    pub neck: f32,
    pub thread_turns: f32,
    pub quilt_pitch: f32,
    pub quilt_depth: f32,
    pub hue: Hue,
    pub lid_style: LidStyle,
    pub lid: Option<Vec3>,
    pub button: bool,
    pub lid_height: f32,
    pub printed_lid: bool,
    pub contents: Contents,
    pub fill: f32,
    pub labelled: bool,
    pub label_size: Vec2,
    pub embossed: Option<String>,
    pub emboss_height: f32,
    pub emboss_depth: f32,
}

impl ScrewJar {
    pub fn sample(rng: &mut Rng) -> Self {
        let form = rng.weighted(&[
            (JarForm::Straight, 3.0),
            (JarForm::Shouldered, 2.5),
            (JarForm::Mason, 2.5),
            (JarForm::Quilted, 1.0),
            (JarForm::Hexagonal, 1.5),
            (JarForm::Squat, 1.2),
            (JarForm::Tall, 1.2),
        ]);
        let (d0, ratio) = match form {
            JarForm::Straight => (rng.range(&(58.0..84.0)), rng.range(&(1.1..1.7))),
            JarForm::Shouldered => (rng.range(&(62.0..92.0)), rng.range(&(1.2..1.7))),
            JarForm::Mason => (rng.range(&(68.0..98.0)), rng.range(&(1.25..1.9))),
            JarForm::Quilted => (rng.range(&(62.0..82.0)), rng.range(&(0.95..1.45))),
            JarForm::Hexagonal => (rng.range(&(55.0..78.0)), rng.range(&(0.95..1.5))),
            JarForm::Squat => (rng.range(&(66.0..100.0)), rng.range(&(0.62..0.95))),
            JarForm::Tall => (rng.range(&(62.0..92.0)), rng.range(&(1.9..2.6))),
        };
        let diameter = d0 * MM;
        let hexagonal = form == JarForm::Hexagonal;
        let limit = if hexagonal { 0.86 * diameter } else { diameter } - 5.0 * MM;
        let finish = JAR_FINISHES.iter().copied().filter(|f| f * MM < limit).fold(43.0, f32::max) * MM;
        let lid_style =
            if form == JarForm::Mason || (form == JarForm::Quilted && rng.chance(0.7)) { LidStyle::Band } else { LidStyle::Twist };
        let lid = rng.chance(0.74).then(|| {
            *rng.choose(&[
                Vec3::new(0.75, 0.6, 0.25),
                Vec3::new(0.85, 0.85, 0.82),
                Vec3::splat(0.03),
                Vec3::new(0.5, 0.04, 0.04),
                Vec3::new(0.05, 0.2, 0.1),
                Vec3::new(0.08, 0.12, 0.42),
                Vec3::new(0.62, 0.32, 0.08),
            ])
        });
        let contents = rng.weighted(&[
            (Contents::Empty, 3.0),
            (Contents::Honey, 1.4),
            (Contents::Jam, 2.0),
            (Contents::Sauce, 1.0),
            (Contents::Butter, 0.8),
            (Contents::Brine, 0.5),
            (Contents::Pickles, 1.1),
        ]);
        let hue = match form {
            JarForm::Squat if rng.chance(0.45) => *rng.choose(&[Hue::Amber, Hue::Amber, Hue::Antique, Hue::Cobalt]),
            JarForm::Mason if rng.chance(0.4) => Hue::Aqua,
            _ => Hue::Flint,
        };
        let shoulder = match form {
            JarForm::Straight | JarForm::Hexagonal => range_mm(rng, 3.0, 9.0),
            JarForm::Squat => range_mm(rng, 6.0, 14.0),
            _ => range_mm(rng, 11.0, 26.0),
        };
        let embossed = matches!(form, JarForm::Mason).then(|| invented_word(rng, 2));
        let printed_lid = lid_style == LidStyle::Twist && rng.chance(0.35);
        Self {
            form,
            diameter,
            height: diameter * ratio,
            finish,
            hexagonal,
            corner: rng.range(&(0.06..0.2)) * diameter,
            wall: range_mm(rng, 2.2, 3.8),
            base: range_mm(rng, 4.5, 8.5),
            heel: range_mm(rng, 2.5, 6.5),
            shoulder,
            neck: range_mm(rng, 10.0, 15.0),
            thread_turns: rng.range(&(1.1..1.9)),
            quilt_pitch: range_mm(rng, 11.0, 18.0),
            quilt_depth: range_mm(rng, 0.8, 1.6),
            hue,
            lid_style,
            lid,
            button: !printed_lid && rng.chance(0.55),
            lid_height: range_mm(rng, 8.5, 13.5),
            printed_lid,
            contents,
            fill: rng.range(&(0.72..0.95)),
            labelled: form != JarForm::Quilted && rng.chance(0.62),
            label_size: Vec2::new(rng.range(&(0.55..1.2)) * diameter, rng.range(&(0.3..0.62)) * diameter),
            embossed,
            emboss_height: rng.range(&(0.11..0.17)) * diameter,
            emboss_depth: range_mm(rng, 0.3, 0.55),
        }
    }

    fn neck_radius(&self) -> f32 {
        0.5 * self.finish - 1.4 * MM
    }

    fn shoulder_start(&self) -> f32 {
        self.height - self.neck - self.shoulder
    }

    fn quilted_band(&self) -> (f32, f32) {
        (self.heel + 6.0 * MM, self.shoulder_start() - 2.0 * MM)
    }

    fn emboss_y(&self) -> f32 {
        0.56 * self.shoulder_start()
    }

    fn outside(&self) -> Vec<Vec2> {
        let (r, h, rn) = (0.5 * self.diameter, self.height, self.neck_radius());
        let ys = self.shoulder_start();
        let p = [
            (Vec2::new(0.0, 1.4 * MM), 0.0),
            (Vec2::new(0.72 * r, 1.0 * MM), 2.0 * MM),
            (Vec2::new(r - 1.1 * self.heel, 0.0), 0.5 * self.heel),
            (Vec2::new(r, 0.95 * self.heel), 0.9 * self.heel),
            (Vec2::new(r, ys), 0.6 * self.shoulder.max(4.0 * MM)),
            (Vec2::new(rn + 1.8 * MM, h - self.neck), 0.45 * self.shoulder.max(3.0 * MM)),
            (Vec2::new(rn, h - self.neck + 2.0 * MM), 0.8 * MM),
            (Vec2::new(rn, h - 1.0 * MM), 0.8 * MM),
            (Vec2::new(rn - 0.8 * MM, h), 0.0),
        ];
        let mut points = outline(&p, 6.0 * MM);
        points = shell::densify_band(&points, (h - self.neck, h), 0.4 * MM);
        if self.form == JarForm::Quilted {
            points = shell::densify_band(&points, self.quilted_band(), 0.8 * MM);
        }
        if self.embossed.is_some() {
            let y = self.emboss_y();
            let half = 0.5 * self.emboss_height + 2.0 * MM;
            points = shell::densify_band(&points, (y - half, y + half), 0.5 * MM);
        }
        points
    }

    fn shell(&self) -> Shell {
        Shell::new(self.outside(), wall_profile(self.base, self.wall, 3.0 * self.heel), None)
    }

    fn hex_radius(&self, theta: f32, x: f32, y: f32) -> f32 {
        if !self.hexagonal || x < 1.0 * MM {
            return x;
        }
        let apothem = x * (PI / 6.0).cos();
        let corner = self.corner * (x / (0.5 * self.diameter)).min(1.0);
        let flat = shell::rounded_polygon_radius(6, apothem, corner, theta);
        let weight = ease((self.shoulder_start() - y) / (0.8 * self.shoulder.max(3.0 * MM)));
        x + (flat.min(x) - x) * weight
    }

    pub fn lid_pitch(&self) -> f32 {
        4.0 * MM
    }

    fn surface(&self, theta: f32, x: f32, y: f32) -> f32 {
        self.hex_radius(theta, x, y)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let shell = self.shell();
        let ml = shell.volume(self.height) * 1e6;
        let mut part = Part::new("screw_jar", format!("Glass jar {ml:.0} ml, {}, {:.0} mm lid", self.form.name(), self.finish / MM));
        self.add_glass(rng, &mut part, &shell);
        self.add_contents(rng, &mut part, &shell);
        self.add_label(rng, &mut part, &shell);
        let top = self.height;
        let shoulder = self.shoulder_start();
        part.hulls(vessel::turned_hulls(&shell.outside, &[0.0, 0.5 * shoulder, shoulder, top - self.neck, top]));
        self.add_lid(rng, &mut part);
        part.symmetry(if self.labelled || self.embossed.is_some() || self.printed_lid || self.contents == Contents::Pickles {
            Symmetry::none()
        } else if self.form == JarForm::Quilted {
            Symmetry::cyclic(Vec3::Y, self.quilt_cells())
        } else if self.hexagonal {
            Symmetry::cyclic(Vec3::Y, 6)
        } else {
            Symmetry::revolution(Vec3::Y)
        });
        part
    }

    fn add_glass(&self, rng: &mut Rng, part: &mut Part, shell: &Shell) {
        let glass = part.material(self.hue.material(rng, false));
        let relief = self.embossed.as_ref().map(|word| {
            let radius = shell.radius_at(self.emboss_y());
            Relief::lettering(word, FRONT, radius, self.emboss_y(), self.emboss_height, 0.15 * self.emboss_height, self.emboss_depth)
        });
        let refine: Vec<_> = relief.iter().map(|r| r.refine(0.5 * MM)).collect();
        let mut thetas = columns(
            if self.form == JarForm::Quilted {
                320
            } else if self.hexagonal {
                144
            } else {
                112
            },
            &refine,
        );
        thetas.dedup_by(|a, b| (*a - *b).abs() < 1e-5);
        let neck_low = self.height - self.neck;
        let shape = radial_at(&thetas, shell.section.len(), |theta, i| {
            let q = shell.section[i];
            let mut x = self.surface(theta, q.x, q.y);
            if shell.is_outside(i) {
                x += shell::thread(q.y, theta, neck_low + 2.0 * MM, self.lid_pitch(), 1.1 * MM, 1.4 * MM, self.thread_turns);
                if self.form == JarForm::Quilted {
                    x -= self.quilt_cut(theta, q.y);
                }
                if let Some(r) = &relief {
                    x += r.height(theta, q.y);
                }
            }
            Vec2::new(x, q.y)
        });
        part.add(glass, &shape);
    }

    fn quilt_cells(&self) -> u32 {
        (TAU * 0.5 * self.diameter / self.quilt_pitch).round().max(6.0) as u32
    }

    fn quilt_cut(&self, theta: f32, y: f32) -> f32 {
        let (lo, hi) = self.quilted_band();
        let fade = ease((y - lo) / (2.0 * MM)) * ease((hi - y) / (2.0 * MM));
        if fade <= 0.0 {
            return 0.0;
        }
        let cells = self.quilt_cells() as f32;
        let (u, v) = (theta / TAU * cells, y / self.quilt_pitch);
        let line = |t: f32| 1.0 - (2.0 * (t - t.floor() - 0.5)).abs();
        let d = line(u + v).min(line(u - v));
        self.quilt_depth * fade * (1.0 - ease(d / 0.22))
    }

    fn add_contents(&self, rng: &mut Rng, part: &mut Part, shell: &Shell) {
        let Some(material) = self.contents.material(rng) else { return };
        let slot = part.material(material);
        let level = self.shoulder_start() * self.fill.max(0.4);
        let meniscus = if matches!(self.contents, Contents::Honey | Contents::Brine) { 1.0 * MM } else { 0.4 * MM };
        let liquid = shell.liquid(level, meniscus);
        let lumps = if matches!(self.contents, Contents::Jam | Contents::Butter) {
            Wobble::new(rng, 0.9 * MM, &[3, 5, 7], 40.0)
        } else {
            Wobble::none()
        };
        let rings = liquid.len();
        let top = rings - 19;
        let shape = radial_at(&columns(if self.hexagonal { 120 } else { 80 }, &[]), rings, |theta, i| {
            let q = liquid[i];
            let y = if i >= top { q.y + lumps.at(theta, q.x) * ease((rings - i) as f32 / 12.0) } else { q.y };
            Vec2::new(self.surface(theta, q.x, q.y), y)
        });
        part.add(slot, &shape);
        if self.contents == Contents::Pickles {
            self.add_pickles(rng, part, shell, level);
        }
    }

    fn add_pickles(&self, rng: &mut Rng, part: &mut Part, shell: &Shell, level: f32) {
        let skin = rng.range(&(0.8..1.15)) * Vec3::new(0.22, 0.3, 0.07);
        let spots = finish::blotches(rng.log_range(&(0.003..0.009)), 0.7, Some(skin * 0.45), Some(0.5));
        let slot = part.material(Material::plastic(skin, rng.range(&(0.35..0.55))).with_finish(spots));
        let floor = shell.inside[0].y + 6.0 * MM;
        let across = if self.hexagonal { 0.43 * self.diameter } else { 0.5 * self.diameter };
        let reach = across - self.wall;
        let most = 0.5 * (level - floor) - 2.0 * MM;
        if most < 9.0 * MM {
            return;
        }
        for k in 0..rng.count(&(5..11)) {
            let radius = range_mm(rng, 7.0, (0.13 * self.diameter / MM + 6.5).max(9.0)).min(0.7 * most);
            let length = (rng.range(&(1.8..3.0)) * radius).min(most);
            let y = rng.range(&(floor + length..(level - length).max(floor + length + 1.0 * MM)));
            let around = TAU * k as f32 * 0.382 + rng.range(&(0.0..0.5));
            let out = (reach - 1.1 * radius - 1.0 * MM).max(0.0) * rng.range(&(0.55..1.0));
            let at = Vec3::new(out * around.cos(), y, -out * around.sin());
            let tilt = rng.range(&(-0.35..0.35));
            let shape = mesh::sphere(1.0, 20).deform(|p| {
                let q = Vec3::new(p.x * radius, p.y * length, p.z * radius);
                at + Vec3::new(q.x + tilt * q.y, q.y, q.z)
            });
            part.add(slot, &shape);
        }
    }

    fn add_label(&self, rng: &mut Rng, part: &mut Part, shell: &Shell) {
        if !self.labelled {
            return;
        }
        let top = self.shoulder_start() - 3.0 * MM;
        let lh = self.label_size.y.min(top - 12.0 * MM);
        let y0 = 0.5 * (top + 6.0 * MM) - 0.5 * lh;
        let radius = 0.5 * self.diameter;
        let w = self.label_size.x.min(if self.hexagonal { 0.92 * radius } else { 0.95 * PI * radius });
        let surface = |theta: f32, y: f32| self.surface(theta, shell.radius_at(y), y);
        let art = jar_label(rng, w / lh);
        let grain = rng.range(&(0.0..0.05));
        let material = art.material(part, Some(grain));
        let outline = *rng.choose(&[Outline::Rect, Outline::Rounded, Outline::Oval, Outline::Notched]);
        label::add(
            part,
            material,
            Vec3::new(0.86, 0.84, 0.78),
            surface,
            Placement { theta: FRONT, width: w, y0, y1: y0 + lh, outline },
            0.1 * MM,
        );
    }

    fn add_lid(&self, rng: &mut Rng, part: &mut Part) {
        let lid = part.joint("lid", Joint::screw("lid", 0, 0, Vec3::Y, Vec3::ZERO, self.lid_pitch(), 0.0..1.25 * TAU).held().at_rest(0.6));
        let metal = part.material_on(lid, finish::tinplate(rng, self.lid));
        let rl = 0.5 * self.finish + 0.3 * MM;
        let (y0, top) = (self.height - self.lid_height, self.height + 0.9 * MM);
        match self.lid_style {
            LidStyle::Twist => {
                part.add(metal, &twist_lid(rl, y0, top, self.button));
                if self.printed_lid {
                    let art = lid_print(rng, self.lid);
                    let printed = art.material(part, None);
                    let m = part.material_on(lid, printed);
                    part.add(m, &label::disc(rl - 3.6 * MM, top + 0.03 * MM));
                }
            }
            LidStyle::Band => {
                part.add(metal, &band_ring(rl, y0, top));
                let inner = part.material_on(lid, finish::tinplate(rng, None));
                part.add(inner, &flat_lid(rl - 1.2 * MM, top - 1.0 * MM, self.button));
            }
        }
        part.hull_on(lid, hull::cylinder(rl + 0.4 * MM, y0, top + 1.2 * MM));
    }
}

fn twist_lid(rl: f32, y0: f32, top: f32, button: bool) -> Shape {
    let t = 0.3 * MM;
    let dome = if button { 0.8 * MM } else { 0.0 };
    let face: Vec<Vec2> = (0..=24)
        .map(|k| {
            let x = (rl - 0.9 * MM) * (1.0 - k as f32 / 24.0);
            let groove = 0.9 * MM * (1.0 - ease((x - (rl - 4.2 * MM)).abs() / (1.2 * MM)));
            Vec2::new(x, top - groove + dome * (1.0 - (x / (0.42 * rl)).powi(2)).max(0.0))
        })
        .collect();
    let mut s = vec![
        Vec2::new(rl - 0.5 * MM, y0),
        Vec2::new(rl + 0.5 * MM, y0 + 0.5 * MM),
        Vec2::new(rl + 0.5 * MM, y0 + 1.6 * MM),
        Vec2::new(rl + 0.15 * MM, y0 + 2.4 * MM),
        Vec2::new(rl + 0.15 * MM, top - 1.0 * MM),
        Vec2::new(rl - 0.3 * MM, top - 0.25 * MM),
    ];
    s.extend(&face);
    s.extend(face.iter().rev().map(|p| *p - Vec2::Y * t));
    s.extend([Vec2::new(rl - t, top - 0.9 * MM - t), Vec2::new(rl - t, y0 + 0.9 * MM)]);
    mesh::revolve_closed(&s, 128)
}

fn band_ring(rl: f32, y0: f32, top: f32) -> Shape {
    let t = 0.3 * MM;
    let opening = rl - 7.5 * MM;
    let section = [
        Vec2::new(rl - 0.4 * MM, y0),
        Vec2::new(rl + 0.5 * MM, y0 + 0.5 * MM),
        Vec2::new(rl + 0.5 * MM, y0 + 1.8 * MM),
        Vec2::new(rl + 0.15 * MM, y0 + 2.6 * MM),
        Vec2::new(rl + 0.15 * MM, top - 1.0 * MM),
        Vec2::new(rl - 0.5 * MM, top),
        Vec2::new(opening + 0.6 * MM, top),
        Vec2::new(opening, top - 0.7 * MM),
        Vec2::new(opening + t, top - 0.7 * MM - t),
        Vec2::new(opening + 0.6 * MM, top - t),
        Vec2::new(rl - 0.6 * MM, top - t),
        Vec2::new(rl - t, top - 1.0 * MM - t),
        Vec2::new(rl - t, y0 + 0.9 * MM),
    ];
    let dense = mesh::densify(&section, 1.5 * MM, true);
    mesh::revolve_closed(&dense, 128)
}

fn flat_lid(r: f32, y: f32, button: bool) -> Shape {
    let dome = if button { 0.9 * MM } else { 0.2 * MM };
    let profile: Vec<Vec2> = (0..=20)
        .rev()
        .map(|k| {
            let x = r * k as f32 / 20.0;
            let groove = 0.7 * MM * (1.0 - ease((x - 0.85 * r).abs() / (1.0 * MM)));
            Vec2::new(x, y - groove + dome * (1.0 - (x / (0.45 * r)).powi(2)).max(0.0))
        })
        .collect();
    let mut s: Vec<Vec2> = vec![Vec2::new(r, y - 2.5 * MM), Vec2::new(r, y)];
    s.extend(profile.iter().skip(1));
    mesh::revolve(&s, 96)
}

fn lid_print(rng: &mut Rng, base: Option<Vec3>) -> Art {
    let ground = base.map_or([210u8, 180, 110], |c| {
        let f = |v: f32| (v.powf(1.0 / 2.2) * 255.0) as u8;
        [f(c.x), f(c.y), f(c.z)]
    });
    let mut art = Art::new(256, 256, Ink { color: ground, roughness: 0.3, metal: false });
    let center = Vec2::splat(128.0);
    let tone: u32 = ground.iter().map(|&c| c as u32).sum();
    let ink = Ink::flat(if tone > 400 { [52, 34, 24] } else { [240, 232, 212] });
    for k in 0..rng.count(&(1..4)) {
        art.circle(center, 112.0 - 11.0 * k as f32, 2.5, ink);
    }
    let spokes = rng.count(&(0..25));
    for k in 0..spokes {
        let dir = Vec2::from_angle(TAU * k as f32 / spokes as f32);
        art.capsule(center + dir * 74.0, center + dir * 84.0, 1.4, ink);
    }
    art.write_fit(&invented_word(rng, 2), 128.0, 128.0, 116.0, 36.0, 5.0, ink);
    art
}

fn jar_label(rng: &mut Rng, aspect: f32) -> Art {
    let h = 460u32;
    let w = (h as f32 * aspect).clamp(300.0, 960.0) as u32;
    let (wf, hf) = (w as f32, h as f32);
    let name = invented_word(rng, 2);
    let what = *rng.choose(&["STRAWBERRY", "APRICOT", "PLUM", "RASPBERRY", "ORANGE", "FOREST HONEY", "GARDEN PICKLES", "TOMATO"]);
    match rng.below(4) {
        0 => {
            let mut art = Art::new(w, h, Ink { color: [172, 136, 96], roughness: 0.85, metal: false });
            let ink = Ink::flat([38, 28, 20]);
            art.frame(0.05 * hf, 3.0, ink);
            art.write_fit(&name, 0.5 * wf, 0.66 * hf, 0.8 * wf, 0.2 * hf, 9.0, ink);
            art.write_fit(what, 0.5 * wf, 0.34 * hf, 0.7 * wf, 0.11 * hf, 5.0, ink);
            art
        }
        1 => {
            let mut art = Art::new(w, h, Ink { color: [246, 240, 224], roughness: 0.72, metal: false });
            let red = Ink::flat(*rng.choose(&[[172u8, 34, 40], [40, 86, 140], [60, 110, 60]]));
            let mut x = 0.0;
            while x < wf {
                art.band_rect(x, x + 16.0, 0.82 * hf, hf, red);
                x += 32.0;
            }
            art.write_fit(what, 0.5 * wf, 0.56 * hf, 0.82 * wf, 0.2 * hf, 8.5, red);
            art.lines(0.14 * wf, 0.86 * wf, 0.28 * hf, 2, 0.08 * hf, 0.025 * hf, Ink::flat([80, 70, 60]), rng);
            art
        }
        2 => {
            let ground = *rng.choose(&[[30u8, 30, 34], [22, 54, 44], [112, 26, 32]]);
            let mut art = Art::new(w, h, Ink { color: ground, roughness: 0.5, metal: false });
            let foil = Ink::foil([206, 170, 98]);
            art.frame(0.06 * hf, 2.5, foil);
            art.write_fit(&name, 0.5 * wf, 0.6 * hf, 0.78 * wf, 0.2 * hf, 8.0, foil);
            art.write_fit(what, 0.5 * wf, 0.3 * hf, 0.6 * wf, 0.08 * hf, 3.6, Ink::flat([232, 226, 206]));
            art
        }
        _ => {
            let mut art = Art::new(w, h, Ink { color: [250, 248, 240], roughness: 0.6, metal: false });
            let ink = Ink::flat([30, 30, 32]);
            art.write_fit(what, 0.5 * wf, 0.62 * hf, 0.86 * wf, 0.22 * hf, 7.5, ink);
            art.band(0.36, 0.385, ink);
            art.write_fit(&name, 0.5 * wf, 0.22 * hf, 0.4 * wf, 0.08 * hf, 3.4, ink);
            art
        }
    }
}

pub fn screw_jar(rng: &mut Rng) -> Part {
    ScrewJar::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum VaseForm {
    Cylinder,
    Bud,
    Bulb,
    Flared,
    Trumpet,
    Ginger,
    Tapered,
    Organic,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum VaseSurface {
    Smooth,
    Cut,
    Swirl,
    Hobnail,
    Pressed,
    Ruffled,
}

#[derive(Clone, Debug)]
pub struct Vase {
    pub form: VaseForm,
    pub surface: VaseSurface,
    pub height: f32,
    pub body: f32,
    pub base: f32,
    pub rim: f32,
    pub belly_at: f32,
    pub neck_at: f32,
    pub wall: f32,
    pub bottom: f32,
    pub pattern: Pattern,
    pub lobes: u32,
    pub relief: f32,
    pub twist: f32,
    pub rim_wave: f32,
    pub irregularity: f32,
    pub pontil: f32,
    pub tint: GlassTint,
    pub frosted: bool,
    pub opaque: Option<Vec3>,
    pub iridescent: bool,
    pub film: f32,
    pub foot: f32,
    pub cut_pitch: f32,
    pub nail_pitch: f32,
}

impl Vase {
    pub fn sample(rng: &mut Rng) -> Self {
        let form = rng.weighted(&[
            (VaseForm::Cylinder, 2.0),
            (VaseForm::Bud, 1.5),
            (VaseForm::Bulb, 1.5),
            (VaseForm::Flared, 1.2),
            (VaseForm::Trumpet, 1.5),
            (VaseForm::Ginger, 1.2),
            (VaseForm::Tapered, 1.5),
            (VaseForm::Organic, 1.3),
        ]);
        let r = |rng: &mut Rng, lo: f32, hi: f32| rng.range(&(lo..hi)) * MM;
        let (height, body, base, rim) = match form {
            VaseForm::Cylinder => {
                let d = r(rng, 75.0, 155.0);
                (r(rng, 150.0, 320.0), d, d, d)
            }
            VaseForm::Bud => (r(rng, 110.0, 200.0), r(rng, 55.0, 90.0), r(rng, 42.0, 66.0), r(rng, 20.0, 34.0)),
            VaseForm::Bulb => (r(rng, 140.0, 260.0), r(rng, 115.0, 190.0), r(rng, 70.0, 110.0), r(rng, 55.0, 105.0)),
            VaseForm::Flared => (r(rng, 180.0, 300.0), r(rng, 70.0, 110.0), r(rng, 70.0, 110.0), r(rng, 120.0, 200.0)),
            VaseForm::Trumpet => (r(rng, 200.0, 350.0), r(rng, 55.0, 90.0), r(rng, 80.0, 120.0), r(rng, 115.0, 190.0)),
            VaseForm::Ginger => (r(rng, 150.0, 280.0), r(rng, 110.0, 180.0), r(rng, 70.0, 110.0), r(rng, 60.0, 90.0)),
            VaseForm::Tapered => (r(rng, 170.0, 310.0), r(rng, 90.0, 150.0), r(rng, 58.0, 90.0), r(rng, 90.0, 150.0)),
            VaseForm::Organic => (r(rng, 130.0, 280.0), r(rng, 80.0, 170.0), r(rng, 55.0, 100.0), r(rng, 50.0, 130.0)),
        };
        let surface = match form {
            VaseForm::Bud => rng.weighted(&[(VaseSurface::Smooth, 6.0), (VaseSurface::Swirl, 2.0)]),
            VaseForm::Organic => rng.weighted(&[(VaseSurface::Smooth, 5.0), (VaseSurface::Swirl, 2.0), (VaseSurface::Ruffled, 3.0)]),
            VaseForm::Trumpet | VaseForm::Flared => rng.weighted(&[
                (VaseSurface::Smooth, 3.0),
                (VaseSurface::Ruffled, 2.0),
                (VaseSurface::Pressed, 2.0),
                (VaseSurface::Cut, 1.5),
                (VaseSurface::Swirl, 1.2),
            ]),
            _ => rng.weighted(&[
                (VaseSurface::Smooth, 3.5),
                (VaseSurface::Cut, 2.5),
                (VaseSurface::Pressed, 2.0),
                (VaseSurface::Hobnail, 1.3),
                (VaseSurface::Swirl, 1.5),
            ]),
        };
        let pattern = match surface {
            VaseSurface::Pressed => {
                let sides = *rng.choose(&[8u32, 10, 12, 16]);
                Pattern::Faceted(sides)
            }
            VaseSurface::Cut => Pattern::Fluted(*rng.choose(&[12u32, 16, 20])),
            _ => Pattern::Plain,
        };
        let opaque =
            (matches!(surface, VaseSurface::Hobnail | VaseSurface::Smooth | VaseSurface::Ruffled) && rng.chance(0.26)).then(|| {
                *rng.choose(&[
                    Vec3::new(0.88, 0.88, 0.84),
                    Vec3::new(0.8, 0.83, 0.78),
                    Vec3::new(0.32, 0.6, 0.52),
                    Vec3::new(0.82, 0.62, 0.72),
                    Vec3::new(0.75, 0.22, 0.03),
                    Vec3::new(0.42, 0.48, 0.36),
                    Vec3::splat(0.03),
                ])
            });
        let scalloped = surface == VaseSurface::Pressed && rng.chance(0.55);
        let lobes = if let Pattern::Faceted(sides) = pattern { sides } else { *rng.choose(&[3u32, 4, 5, 6, 7, 8, 10]) };
        let wave_limit = 0.35 * PI * rim / lobes as f32;
        let tint = if rng.chance(0.5) {
            GlassTint::Clear
        } else {
            *rng.choose(&[GlassTint::Smoke, GlassTint::Blue, GlassTint::Green, GlassTint::Amber])
        };
        Self {
            form,
            surface,
            height,
            body,
            base,
            rim,
            belly_at: rng.range(&(0.28..0.5)),
            neck_at: rng.range(&(0.68..0.86)),
            wall: r(rng, 2.6, 6.0),
            bottom: r(rng, 8.0, 22.0),
            pattern,
            lobes,
            relief: r(rng, 1.0, 2.6),
            twist: rng.range(&(6.0..18.0)) * if rng.chance(0.5) { 1.0 } else { -1.0 },
            rim_wave: if surface == VaseSurface::Ruffled {
                r(rng, 6.0, 20.0).min(wave_limit)
            } else if scalloped {
                r(rng, 1.5, 4.5)
            } else {
                0.0
            },
            irregularity: if form == VaseForm::Organic { r(rng, 1.0, 4.0) } else { r(rng, 0.0, 0.5) },
            pontil: if form == VaseForm::Organic || rng.chance(0.3) { r(rng, 0.8, 2.2) } else { 0.0 },
            tint,
            frosted: opaque.is_none() && surface == VaseSurface::Smooth && rng.chance(0.2),
            iridescent: opaque.is_some() && rng.chance(0.3),
            film: rng.range(&(280.0..520.0)),
            foot: r(rng, 2.5, 6.0),
            cut_pitch: r(rng, 14.0, 26.0),
            nail_pitch: r(rng, 16.0, 28.0),
            opaque,
        }
    }

    fn outside(&self) -> Vec<Vec2> {
        let (h, rw, rb, rr) = (self.height, 0.5 * self.body, 0.5 * self.base, 0.5 * self.rim);
        let foot = self.foot;
        let (yb, yn) = (self.belly_at * h, self.neck_at * h);
        let mut p: Vec<(Vec2, f32)> = vec![
            (Vec2::new(0.0, self.pontil), 0.0),
            (Vec2::new(0.6 * rb, 0.5 * self.pontil), 4.0 * MM),
            (Vec2::new(rb - foot, 0.0), 2.0 * MM),
            (Vec2::new(rb, foot), 3.0 * MM),
        ];
        match self.form {
            VaseForm::Cylinder => {}
            VaseForm::Bud => p.extend([(Vec2::new(rw, yb), 0.5 * rw), (Vec2::new(0.8 * rr, yn), 0.18 * h)]),
            VaseForm::Bulb => p.extend([(Vec2::new(rw, yb), 0.75 * rw), (Vec2::new(0.55 * rr.max(0.4 * rw), yn), 0.16 * h)]),
            VaseForm::Flared => p.push((Vec2::new(rb * 1.05, yb), 0.25 * h)),
            VaseForm::Trumpet => p.extend([(Vec2::new(rw, 0.2 * h), 0.16 * h), (Vec2::new(rw * 1.08, yn), 0.28 * h)]),
            VaseForm::Ginger => p.extend([(Vec2::new(rw, yb), 0.65 * rw), (Vec2::new(rr, yn), 0.1 * h)]),
            VaseForm::Tapered => p.push((Vec2::new(rw, yb), 0.25 * h)),
            VaseForm::Organic => p.extend([(Vec2::new(rw, yb), 0.6 * rw), (Vec2::new(0.7 * rr + 0.3 * rw, yn), 0.2 * h)]),
        }
        p.push((Vec2::new(rr, h), 0.0));
        let mut points = outline(&p, 4.0 * MM);
        let passes = if self.form == VaseForm::Cylinder { 0 } else { 160 };
        shell::fair(&mut points, 8.0 * MM, 0.995 * h, passes);
        match self.surface {
            VaseSurface::Smooth => points,
            _ => shell::densify_band(&points, (self.bottom, h), 1.2 * MM),
        }
    }

    fn shell(&self) -> Shell {
        Shell::new(self.outside(), wall_profile(self.bottom, self.wall, 24.0 * MM), None)
    }

    fn surface_cut(&self, theta: f32, x: f32, y: f32) -> f32 {
        let band = (self.bottom + 4.0 * MM, self.height - 10.0 * MM);
        let fade = ease((y - band.0) / (6.0 * MM)) * ease((band.1 - y) / (6.0 * MM));
        match self.surface {
            VaseSurface::Smooth | VaseSurface::Ruffled => 0.0,
            VaseSurface::Pressed => x - self.pattern.radius(x, theta, y, band, 0.5 * self.wall),
            VaseSurface::Swirl => self.relief * fade * (0.5 + 0.5 * (self.lobes as f32 * 3.0 * theta + self.twist * y).cos()).powi(2),
            VaseSurface::Cut => {
                let cells = (TAU * x / self.cut_pitch).round().max(8.0);
                let (u, v) = (theta / TAU * cells, y / self.cut_pitch);
                let line = |t: f32| 1.0 - (2.0 * (t - t.floor() - 0.5)).abs();
                self.relief * fade * (1.0 - ease(line(u + v).min(line(u - v)) / 0.3))
            }
            VaseSurface::Hobnail => {
                let cells = (TAU * x / self.nail_pitch).round().max(8.0);
                let (u, v) = (theta / TAU * cells, y / self.nail_pitch);
                let row = v.floor();
                let shifted = u + 0.5 * (row as i32 % 2) as f32;
                let d = ((shifted - shifted.floor() - 0.5).powi(2) + (v - row - 0.5).powi(2)).sqrt() / 0.36;
                -self.relief * fade * (1.0 - d.min(1.0).powi(2)).max(0.0)
            }
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let finish_name = match self.opaque {
            Some(_) if self.iridescent => "iridescent art glass".to_string(),
            Some(_) => "opaque glass".to_string(),
            None => glass_name(self.tint, self.frosted),
        };
        let mut part = Part::new(
            "vase",
            format!("Glass vase {:.0} mm, {:?} {:?}, {finish_name}", self.height / MM, self.form, self.surface).to_lowercase(),
        );
        let material = match self.opaque {
            Some(c) if self.iridescent => {
                Material::plastic(c * 0.6, rng.range(&(0.15..0.3))).clearcoat(1.0, 0.03).thin_film(self.film, 1.7)
            }
            Some(c) => Material::plastic(c, rng.range(&(0.12..0.28))).clearcoat(1.0, 0.03),
            None => finish::glass(rng, self.tint, self.frosted),
        };
        let glass = part.material(material);
        let shell = self.shell();
        let wobble = Wobble::new(rng, self.irregularity, &[2, 3, 5], 10.0);
        let segments = match self.surface {
            VaseSurface::Cut | VaseSurface::Hobnail => 288,
            VaseSurface::Pressed | VaseSurface::Swirl | VaseSurface::Ruffled => 192,
            VaseSurface::Smooth => 128,
        };
        let rim_y = self.height - 0.15 * self.height;
        let shape = radial_at(&columns(segments, &[]), shell.section.len(), |theta, i| {
            let q = shell.section[i];
            let (x, mut y) = (q.x, q.y);
            let lean = wobble.at(theta, y) * ease(q.x / (0.5 * self.base));
            let waver = ease((y - rim_y) / (0.15 * self.height));
            y += self.rim_wave * (self.lobes as f32 * theta).cos() * waver;
            let flare = 0.4 * self.rim_wave * (self.lobes as f32 * theta).cos() * waver;
            let x = if shell.is_outside(i) { x - self.surface_cut(theta, x, q.y) } else { x };
            Vec2::new((x + lean + flare).max(0.0), y)
        });
        part.add(glass, &shape);
        part.hulls(self.hulls(&shell, &shape));
        part.symmetry(self.symmetry());
        part
    }

    fn hulls(&self, shell: &Shell, shape: &Shape) -> Vec<hull::Hull> {
        if self.rim_wave <= 3.0 * MM && self.irregularity <= 0.35 * MM {
            let v = vessel::Vessel { outside: shell.outside.clone(), wall: self.wall, floor: self.bottom, fillet: 0.0, bore: None };
            return v.hulls(4, 10);
        }
        let (lo, hi) = shape.positions.iter().fold((f32::MAX, f32::MIN), |(l, h), p| (l.min(p.y), h.max(p.y)));
        let bands = 8usize;
        let step = (hi - lo) / bands as f32;
        (0..bands).map(|k| Self::band_hull(shape, lo + k as f32 * step, lo + (k + 1) as f32 * step)).collect()
    }

    fn band_hull(shape: &Shape, y0: f32, y1: f32) -> hull::Hull {
        const SECTORS: usize = 24;
        let mid = 0.5 * (y0 + y1);
        let mut farthest = [[None::<Vec3>; 2]; SECTORS];
        for &p in shape.positions.iter().filter(|p| p.y >= y0 && p.y <= y1) {
            let sector = ((p.z.atan2(p.x) / TAU + 1.0) * SECTORS as f32) as usize % SECTORS;
            let slot = &mut farthest[sector][usize::from(p.y > mid)];
            let radial = |q: Vec3| Vec2::new(q.x, q.z).length();
            if slot.is_none_or(|q| radial(p) > radial(q)) {
                *slot = Some(p);
            }
        }
        let in_band = || shape.positions.iter().copied().filter(|p| p.y >= y0 && p.y <= y1);
        let lowest = in_band().min_by(|a, b| a.y.total_cmp(&b.y));
        let highest = in_band().max_by(|a, b| a.y.total_cmp(&b.y));
        farthest.iter().flatten().flatten().copied().chain(lowest).chain(highest).collect()
    }

    fn symmetry(&self) -> Symmetry {
        if self.irregularity > 0.35 * MM || self.surface == VaseSurface::Swirl {
            return Symmetry::none();
        }
        match self.surface {
            VaseSurface::Ruffled => Symmetry::cyclic(Vec3::Y, self.lobes),
            VaseSurface::Pressed => self.pattern.symmetry(),
            VaseSurface::Cut | VaseSurface::Hobnail => Symmetry::none(),
            _ => Symmetry::revolution(Vec3::Y),
        }
    }
}

pub fn vase(rng: &mut Rng) -> Part {
    Vase::sample(rng).build(rng)
}
