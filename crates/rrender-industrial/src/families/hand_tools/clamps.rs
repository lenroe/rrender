use std::f32::consts::{FRAC_PI_2, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::{Joint, Material, Rng, Symmetry};

use super::forging::rounded_extrude;
use super::{flat_bar, grip_color};
use crate::finish::{self, Grain};
use crate::mesh::{Shape, bezier, lerp};
use crate::metric::MM;
use crate::sdf::{Axis, Mesher, Sdf, Sdf2};
use crate::{Part, hull, mesh, text};

const SOLID: Mesher = Mesher { cell: 0.45 * MM, tolerance: 0.15 };

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SpringForm {
    Molded,
    Windowed,
    Strip,
}

#[derive(Clone, Debug)]
pub struct SpringClamp {
    pub form: SpringForm,
    pub length: f32,
    pub opening: f32,
    pub thick: f32,
    pub jaw_share: f32,
    pub spread: f32,
    pub neck: f32,
    pub bow: f32,
    pub handle_taper: f32,
    pub rib_pitch: f32,
    pub pocket: f32,
    pub ribs: u32,
    pub holes: u32,
    pub inlay: Vec2,
    pub pad: Vec2,
    pub pad_notch: f32,
    pub color: Vec3,
    pub tip: Vec3,
    pub wire: f32,
    pub dipped: bool,
}

const PLASTIC_BODIES: &[Vec3] = &[
    Vec3::new(0.02, 0.02, 0.022),
    Vec3::new(0.02, 0.02, 0.022),
    Vec3::new(0.05, 0.05, 0.055),
    Vec3::new(0.03, 0.1, 0.42),
    Vec3::new(0.72, 0.3, 0.02),
    Vec3::new(0.5, 0.05, 0.03),
];
const SOFT_INLAYS: &[Vec3] =
    &[Vec3::new(0.78, 0.6, 0.02), Vec3::new(0.05, 0.42, 0.4), Vec3::new(0.75, 0.25, 0.02), Vec3::new(0.55, 0.05, 0.03), Vec3::splat(0.04)];

fn ribbon(path: &[Vec2], half: &[f32], range: std::ops::Range<usize>, side: f32) -> Vec<Vec2> {
    let normal = |i: usize| {
        let (a, b) = (path[i.saturating_sub(1)], path[(i + 1).min(path.len() - 1)]);
        (b - a).normalize_or(Vec2::X).perp()
    };
    let left = range.clone().map(|i| path[i] + normal(i) * half[i]);
    let right = range.clone().rev().map(|i| path[i] - normal(i) * half[i]);
    left.chain(right).map(|p| Vec2::new(p.x, side * p.y)).collect()
}

fn fraction_index(n: usize, s: f32) -> usize {
    ((n - 1) as f32 * s).round() as usize
}

impl SpringClamp {
    pub fn sample(rng: &mut Rng) -> Self {
        let form = rng.weighted(&[(SpringForm::Molded, 4.0), (SpringForm::Windowed, 2.0), (SpringForm::Strip, 3.5)]);
        let length = match form {
            SpringForm::Strip => rng.range(&(95.0..210.0)),
            _ => rng.range(&(100.0..235.0)),
        } * MM;
        let plastic = form != SpringForm::Strip;
        Self {
            form,
            length,
            opening: rng.range(&(0.16..0.26)) * length,
            thick: if plastic { rng.range(&(0.09..0.13)) * length } else { rng.range(&(0.1..0.15)) * length },
            jaw_share: rng.range(&(0.37..0.46)),
            spread: rng.range(&(0.16..0.27)),
            neck: rng.range(&(0.0..1.0)),
            bow: rng.range(&(0.14..0.25)),
            handle_taper: rng.range(&(0.5..0.82)),
            rib_pitch: rng.range(&(4.0..8.0)) * MM,
            pocket: rng.range(&(0.16..0.3)),
            ribs: rng.below(6) as u32 + 4,
            holes: rng.below(3) as u32 + 3,
            inlay: Vec2::new(rng.range(&(0.58..0.68)), rng.range(&(0.9..0.98))),
            pad: Vec2::new(rng.range(&(0.09..0.15)), rng.range(&(0.1..0.16))) * length,
            pad_notch: rng.range(&(0.1..0.34)),
            color: if plastic { *rng.choose(PLASTIC_BODIES) } else { grip_color(rng) },
            tip: if plastic { *rng.choose(SOFT_INLAYS) } else { grip_color(rng) },
            wire: rng.range(&(0.009..0.016)) * length,
            dipped: rng.chance(0.8),
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let what = match self.form {
            SpringForm::Molded => "ribbed nylon",
            SpringForm::Windowed => "windowed nylon",
            SpringForm::Strip => "steel strip",
        };
        let mut part = Part::new("spring_clamp", format!("Spring clamp {:.0} mm, {what}", self.length / MM));
        let open = (self.opening / (self.jaw_share * self.length)).atan();
        let jaw = part.joint("jaw", Joint::revolute("jaw", 0, 0, Vec3::Y, Vec3::ZERO, 0.0..open).held().at_rest(0.5));
        for (link, side) in [(0usize, 1.0f32), (jaw, -1.0)] {
            match self.form {
                SpringForm::Strip => self.strip_arm(&mut part, rng, link, side),
                _ => self.molded_arm(&mut part, rng, link, side),
            }
        }
        self.add_spring(&mut part, rng);
        part.symmetry(Symmetry::none());
        part
    }

    fn arm_path(&self) -> Vec<Vec2> {
        let l = self.length;
        let tip = self.jaw_share * l;
        let reach = (1.0 - self.jaw_share) * l;
        let spread = self.spread * l;
        let strip = self.form == SpringForm::Strip;
        let (jaw_steps, handle_steps) = if strip { (20, 24) } else { (40, 48) };
        let bow = if strip { 0.1 + 0.05 * self.neck } else { self.bow };
        let pivot = (0.075 + 0.03 * self.neck) * l;
        let mut pts = bezier(Vec2::new(tip, 0.035 * l), Vec2::new(0.45 * tip, bow * l), Vec2::new(0.0, pivot), jaw_steps);
        pts.extend(
            bezier(Vec2::new(0.0, pivot), Vec2::new(-0.35 * reach, 0.16 * l), Vec2::new(-reach, spread), handle_steps).into_iter().skip(1),
        );
        pts
    }

    fn half_widths(&self, n: usize) -> Vec<f32> {
        (0..n)
            .map(|i| {
                let s = i as f32 / (n - 1) as f32;
                let knuckle = (-((s - 0.46) / 0.13).powi(2)).exp();
                let handle = ((s - 0.46) / 0.54).clamp(0.0, 1.0);
                let end = ((1.0 - s) / 0.25).min(1.0);
                let base = lerp(0.021, 0.034, (s / 0.2).min(1.0)) + 0.014 * knuckle + 0.024 * handle;
                base * lerp(self.handle_taper, 1.0, end) * self.length
            })
            .collect()
    }

    fn pockets(&self, path: &[Vec2], half: &[f32], side: f32) -> Sdf {
        let n = path.len();
        let (t, depth) = (self.thick, self.pocket * self.thick);
        let inset: Vec<f32> = half.iter().map(|h| (h - (1.3 * MM).max(0.28 * h)).max(0.4 * MM)).collect();
        let ranges = [(0.09, 0.36), (0.58, 0.95)];
        let mut cuts = Vec::new();
        for (from, to) in ranges {
            let (a, b) = (fraction_index(n, from), fraction_index(n, to));
            let cells = self.ribs.max(2) as usize;
            for k in 0..cells {
                let i0 = a + (b - a) * k / cells + 1;
                let i1 = (a + (b - a) * (k + 1) / cells).max(i0 + 2);
                let outline = ribbon(path, &inset, i0..i1.min(n), side);
                cuts.push(Sdf::extrude(Sdf2::polygon(&outline), Axis::Y, 0.5 * t - depth, 0.5 * t + 1.0 * MM));
            }
        }
        Sdf::union_all(cuts).mirror(Vec3::Y)
    }

    fn windows(&self, path: &[Vec2], half: &[f32], side: f32) -> Sdf {
        let n = path.len();
        let t = self.thick;
        let bands = [(0.12, 0.36), (0.6, 0.9)];
        let cuts = bands.iter().flat_map(|&(a, b)| {
            (0..self.holes).map(move |k| {
                let i = fraction_index(n, lerp(a, b, (k as f32 + 0.5) / self.holes as f32));
                let p = Vec3::new(path[i].x, 0.0, side * path[i].y);
                let r = 0.56 * half[i];
                Sdf::cylinder(p - Vec3::Y * t, p + Vec3::Y * t, r)
            })
        });
        Sdf::union_all(cuts)
    }

    fn molded_arm(&self, part: &mut Part, rng: &mut Rng, link: usize, side: f32) {
        let t = self.thick;
        let path2 = self.arm_path();
        let n = path2.len();
        let half = self.half_widths(n);
        let outline = ribbon(&path2, &half, 0..n, side);
        let edge = (0.16 * t).min(2.2 * MM);
        let mut solid = rounded_extrude(&outline, Axis::Y, -0.5 * t, 0.5 * t, edge);
        solid = match self.form {
            SpringForm::Windowed => solid.subtract(self.windows(&path2, &half, side)),
            _ => solid.subtract(self.pockets(&path2, &half, side)),
        };
        let body = part.material_on(link, finish::molded(rng, self.color));
        part.add(body, &Mesher { cell: 0.62 * MM, tolerance: 0.15 }.mesh(&solid));
        let path: Vec<Vec3> = path2.iter().map(|p| Vec3::new(p.x, 0.0, side * p.y)).collect();
        let hull_half: Vec<Vec2> = half.iter().map(|h| Vec2::new(0.5 * t, *h)).collect();
        for h in flat_bar(&path, &hull_half, 3.0, 10).1 {
            part.hull_on(link, h);
        }
        self.add_inlay(part, rng, link, side, &path2, &half);
        self.add_pad(part, rng, link, side, path2[0]);
        let knuckle = mesh::cylinder(0.11 * t + 0.06 * self.length, -0.5 * t, 0.5 * t, 1.5 * MM, 48);
        let slot = part.material_on(link, finish::molded(rng, self.color * 0.82));
        let lug = if side > 0.0 { 0.0 } else { 0.28 * t };
        part.add(slot, &knuckle.transformed(Affine3A::from_translation(Vec3::new(0.0, lug - 0.14 * t, side * 0.012 * self.length))));
    }

    fn add_inlay(&self, part: &mut Part, rng: &mut Rng, link: usize, side: f32, path: &[Vec2], half: &[f32]) {
        let n = path.len();
        let t = self.thick;
        let slim: Vec<f32> = half.iter().map(|h| (h - 1.2 * MM).max(0.5 * MM)).collect();
        let (a, b) = (fraction_index(n, self.inlay.x), fraction_index(n, self.inlay.y));
        let grip = ribbon(path, &slim, a..b, side);
        let soft = part.material_on(link, finish::rubber(rng, self.tip));
        for sign in [-1.0f32, 1.0] {
            let (y0, y1) = if sign > 0.0 { (0.5 * t - 0.1 * MM, 0.5 * t + 0.45 * MM) } else { (-0.5 * t - 0.45 * MM, -0.5 * t + 0.1 * MM) };
            part.add(soft, &mesh::plate_xz(&grip, &[], y0, y1, 0.18 * MM));
        }
    }

    fn pad_outline(&self) -> Vec<Vec2> {
        let (hl, hw) = (0.5 * self.pad.x, 0.5 * self.pad.y);
        let (waist, notch) = (0.2 * self.pad.x, self.pad_notch * self.pad.y);
        let points = [
            Vec2::new(-hl, -hw),
            Vec2::new(-waist, -hw),
            Vec2::new(-waist, -hw + notch),
            Vec2::new(waist, -hw + notch),
            Vec2::new(waist, -hw),
            Vec2::new(hl, -hw),
            Vec2::new(hl, hw),
            Vec2::new(waist, hw),
            Vec2::new(waist, hw - notch),
            Vec2::new(-waist, hw - notch),
            Vec2::new(-waist, hw),
            Vec2::new(-hl, hw),
        ];
        mesh::rounded(&points, &[mesh::Corner::Fillet(0.8 * MM); 12], true)
    }

    fn add_pad(&self, part: &mut Part, rng: &mut Rng, link: usize, side: f32, tip: Vec2) {
        let l = self.length;
        let boss = part.material_on(link, finish::molded(rng, self.color));
        let at = Affine3A::from_translation(Vec3::new(tip.x, 0.0, side * tip.y));
        part.add(boss, &mesh::cylinder(0.03 * l, -0.34 * self.thick, 0.34 * self.thick, 0.8 * MM, 32).transformed(at));
        let pad = part.material_on(link, finish::rubber(rng, self.tip));
        let (near, far) = ((0.0015 * l).max(0.5 * MM), 0.024 * l);
        let (z0, z1) = if side > 0.0 { (near, far) } else { (-far, -near) };
        let center = Vec3::new(tip.x - 0.02 * l, 0.0, 0.0);
        let plate = mesh::prism(&self.pad_outline(), &[], z0, z1, 0.5 * MM).transformed(Affine3A::from_translation(center));
        part.add(pad, &plate);
        let ribs = ((self.pad.x / (2.6 * MM)) as i32).clamp(3, 7);
        let face = if side > 0.0 { near } else { -near };
        for k in 0..ribs {
            let x = center.x + self.pad.x * ((k as f32 + 0.5) / ribs as f32 - 0.5);
            let (a, b) = (face, face - side * 0.3 * MM);
            let (lo, hi) = (a.min(b), a.max(b));
            let half_y = 0.46 * self.pad.y;
            part.add(pad, &mesh::rounded_box(Vec3::new(x - 0.45 * MM, -half_y, lo), Vec3::new(x + 0.45 * MM, half_y, hi), 0.1 * MM));
        }
        let (hl, hw) = (0.5 * self.pad.x, 0.5 * self.pad.y);
        part.hull_on(link, hull::cuboid(center + Vec3::new(-hl, -hw, z0), center + Vec3::new(hl, hw, z1)));
    }

    fn strip_arm(&self, part: &mut Part, rng: &mut Rng, link: usize, side: f32) {
        let l = self.length;
        let path2 = self.arm_path();
        let n = path2.len();
        let path: Vec<Vec3> = path2.iter().map(|p| Vec3::new(p.x, 0.0, side * p.y)).collect();
        let (t, width) = (0.012 * l, 0.5 * self.thick);
        let half: Vec<Vec2> = (0..n)
            .map(|i| {
                let s = i as f32 / (n - 1) as f32;
                let taper = lerp(0.72, 1.0, (s / 0.25).min(1.0));
                Vec2::new(width * taper, t)
            })
            .collect();
        let strip = part.material_on(link, finish::zinc_plated(rng));
        let (shape, hulls) = flat_bar(&path, &half, 4.0, 5);
        part.add(strip, &shape);
        for hull in hulls {
            part.hull_on(link, hull);
        }
        let dip = part.material_on(link, finish::rubber(rng, self.tip));
        if self.dipped {
            let handle_from = n * 11 / 20;
            let sleeve: Vec<Vec2> = half[handle_from..].iter().map(|h| *h + Vec2::splat(1.0 * MM)).collect();
            let (shape, _) = flat_bar(&path[handle_from..], &sleeve, 3.0, 6);
            part.add(dip, &shape);
        }
        let tip_end = 6;
        let tip_cover: Vec<Vec2> = half[..tip_end].iter().map(|h| *h + Vec2::splat(0.7 * MM)).collect();
        let (shape, _) = flat_bar(&path[..tip_end], &tip_cover, 3.0, 4);
        part.add(dip, &shape);
    }

    fn add_spring(&self, part: &mut Part, rng: &mut Rng) {
        let l = self.length;
        let wire = self.wire;
        let m = part.material(finish::spring_steel(rng, Grain::U));
        let pin = part.material(finish::zinc_plated(rng));
        let radius = 0.055 * l;
        let y0 = -0.5 * self.thick + 0.7 * wire;
        let pitch = 1.05 * wire * 2.0;
        let turns = ((self.thick - 1.4 * wire) / pitch).floor().max(2.0);
        let coil = mesh::helix(radius, pitch, y0, turns, 28);
        part.add(m, &mesh::sweep(&coil, &mesh::circle(wire, 10), false, true, Vec3::Y));
        let rivet = 0.018 * l;
        let head = mesh::cylinder(1.5 * rivet, -0.5 * self.thick - 1.5 * MM, -0.5 * self.thick, 0.5 * MM, 32);
        part.add(pin, &head);
        part.add(pin, &mesh::cylinder(1.5 * rivet, 0.5 * self.thick, 0.5 * self.thick + 1.5 * MM, 0.5 * MM, 32));
        part.add(pin, &mesh::cylinder(rivet, -0.5 * self.thick, 0.5 * self.thick, 0.0, 24));
        part.hull(hull::cylinder(radius + wire, -0.5 * self.thick, 0.5 * self.thick));
    }
}

pub fn spring_clamp(rng: &mut Rng) -> Part {
    SpringClamp::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BarForm {
    FClamp,
    QuickGrip,
    Pipe,
}

#[derive(Clone, Debug)]
pub struct BarClamp {
    pub form: BarForm,
    pub length: f32,
    pub reach: f32,
    pub bar: Vec2,
    pub spindle_d: f32,
    pub thread_pitch: f32,
    pub paint: Vec3,
    pub wood: bool,
    pub serrated: bool,
    pub handle: Vec2,
    pub pad: f32,
    pub web: f32,
}

impl BarClamp {
    pub fn sample(rng: &mut Rng) -> Self {
        let form = rng.weighted(&[(BarForm::FClamp, 5.0), (BarForm::QuickGrip, 3.0), (BarForm::Pipe, 2.0)]);
        let (length, reach, bar) = match form {
            BarForm::FClamp => {
                (rng.range(&(150.0..800.0)), rng.range(&(50.0..120.0)), Vec2::new(rng.range(&(16.0..30.0)), rng.range(&(5.0..9.0))))
            }
            BarForm::QuickGrip => {
                (rng.range(&(150.0..900.0)), rng.range(&(60.0..95.0)), Vec2::new(rng.range(&(14.0..24.0)), rng.range(&(5.0..8.0))))
            }
            BarForm::Pipe => (rng.range(&(450.0..1200.0)), rng.range(&(55.0..75.0)), Vec2::new(*rng.choose(&[21.3, 26.9]), 0.0)),
        };
        let paint = *rng.choose(&[
            Vec3::new(0.5, 0.04, 0.03),
            Vec3::new(0.03, 0.12, 0.45),
            Vec3::splat(0.03),
            Vec3::new(0.7, 0.5, 0.02),
            Vec3::new(0.05, 0.2, 0.08),
        ]);
        Self {
            form,
            length: length * MM,
            reach: reach * MM,
            bar: bar * MM,
            spindle_d: rng.range(&(9.0..14.0)) * MM,
            thread_pitch: rng.range(&(2.5..4.0)) * MM,
            paint,
            wood: rng.chance(0.5),
            serrated: rng.chance(0.65),
            handle: Vec2::new(rng.range(&(85.0..130.0)), rng.range(&(24.0..34.0))) * MM,
            pad: rng.range(&(20.0..30.0)) * MM,
            web: rng.range(&(0.4..0.7)),
        }
    }

    pub fn pitch(&self) -> f32 {
        self.thread_pitch
    }

    pub fn stroke(&self) -> f32 {
        0.75 * self.reach
    }

    pub fn rest(&self) -> f32 {
        0.6 * self.length
    }

    fn describe(&self) -> String {
        let (l, r) = (self.length / MM, self.reach / MM);
        match self.form {
            BarForm::FClamp => format!("F-clamp {l:.0} × {r:.0} mm, {} handle", if self.wood { "wooden" } else { "plastic" }),
            BarForm::QuickGrip => format!("Quick-release bar clamp {l:.0} × {r:.0} mm"),
            BarForm::Pipe => format!("Pipe clamp {:.0} mm pipe, {l:.0} mm", self.bar.x / MM),
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mut part = Part::new("bar_clamp", self.describe());
        match self.form {
            BarForm::FClamp => self.f_clamp(&mut part, rng),
            BarForm::QuickGrip => self.quick_grip(&mut part, rng),
            BarForm::Pipe => self.pipe_clamp(&mut part, rng),
        }
        part.symmetry(Symmetry::none());
        part
    }

    fn cast_arm(&self, x: f32, near: f32, far: f32, reach: f32, thickness: f32) -> (Sdf, Vec<Vec2>) {
        let b = self.bar;
        let throat = 0.5 * b.x + 7.0 * MM;
        let outline = mesh::rounded(
            &[
                Vec2::new(x - near, -throat),
                Vec2::new(x + far, -throat),
                Vec2::new(x + lerp(far, near, 0.65), reach),
                Vec2::new(x - lerp(near, far, 0.65), reach),
            ],
            &[mesh::Corner::Fillet(4.0 * MM); 4],
            true,
        );
        let mut solid = rounded_extrude(&outline, Axis::Y, -0.5 * thickness, 0.5 * thickness, 1.2 * MM);
        let pocket = rounded_extrude(
            &[
                Vec2::new(x - 0.55 * near, throat + 6.0 * MM),
                Vec2::new(x + 0.55 * far, throat + 6.0 * MM),
                Vec2::new(x + 0.35 * near, reach - 8.0 * MM),
                Vec2::new(x - 0.35 * near, reach - 8.0 * MM),
            ],
            Axis::Y,
            0.5 * self.web * thickness,
            0.5 * thickness + 1.0 * MM,
            0.6 * MM,
        );
        solid = solid.subtract(pocket.mirror(Vec3::Y));
        (solid, outline)
    }

    fn serrated_bar(&self, x0: f32, x1: f32, pitch: f32) -> Shape {
        let b = self.bar;
        let top = 0.5 * b.x;
        let bottom = -0.5 * b.x;
        let mut outline = vec![Vec2::new(x0, bottom), Vec2::new(x1, bottom)];
        if self.serrated {
            let n = ((x1 - x0) / pitch) as i32;
            for i in (0..n).rev() {
                let x = x0 + (i as f32 + 1.0) * pitch;
                outline.push(Vec2::new(x, top));
                outline.push(Vec2::new(x - 0.5 * pitch, top - 0.6 * MM));
            }
            outline.push(Vec2::new(x0, top));
        } else {
            outline.extend([Vec2::new(x1, top), Vec2::new(x0, top)]);
        }
        mesh::plate_xz(&outline, &[], -0.5 * b.y, 0.5 * b.y, 0.25 * MM)
    }

    fn f_clamp(&self, part: &mut Part, rng: &mut Rng) {
        let (l, r, b) = (self.length, self.reach, self.bar);
        let steel = part.material(finish::zinc_plated(rng));
        part.add(steel, &self.serrated_bar(-0.02 * l, l, 3.0 * MM));
        part.hull(hull::cuboid(Vec3::new(-0.02 * l, -0.5 * b.y, -0.5 * b.x), Vec3::new(l, 0.5 * b.y, 0.5 * b.x)));
        let cast = part.material(cast_paint(rng, self.paint));
        let t = b.x + 2.0 * MM;
        let (fixed, outline) = self.cast_arm(-12.0 * MM, 12.0 * MM, 13.0 * MM, r, t);
        part.add(cast, &SOLID.mesh(&fixed));
        part.hull(outline.iter().flat_map(|p| [Vec3::new(p.x, -0.5 * t, p.y), Vec3::new(p.x, 0.5 * t, p.y)]).collect());
        let z = r - 14.0 * MM;
        part.add(
            cast,
            &mesh::cylinder(0.55 * self.pad, 0.0, 4.0 * MM, 1.0 * MM, 40).transformed(mesh::along(Vec3::new(-4.0 * MM, 0.0, z), Vec3::X)),
        );
        let x0 = self.rest();
        let arm_link = part.joint("arm", Joint::prismatic("arm", 0, 0, Vec3::X, -(x0 - 40.0 * MM)..(l - 30.0 * MM - x0)).held());
        let arm_m = part.material_on(arm_link, cast_paint(rng, self.paint));
        let (arm_solid, arm_outline) = self.cast_arm(x0, 12.0 * MM, 13.0 * MM, r, t);
        part.add(arm_m, &SOLID.mesh(&arm_solid));
        part.hull_on(arm_link, arm_outline.iter().flat_map(|p| [Vec3::new(p.x, -0.5 * t, p.y), Vec3::new(p.x, 0.5 * t, p.y)]).collect());
        self.add_spindle(part, rng, arm_link, x0, z);
        self.add_marks(part, rng, x0, r);
    }

    fn add_marks(&self, part: &mut Part, rng: &mut Rng, x0: f32, r: f32) {
        if rng.chance(0.3) {
            return;
        }
        let mark = part.material(Material::plastic(Vec3::splat(0.75), 0.5));
        let label = format!("{:.0} MM", self.length / MM);
        let at = mesh::basis(Vec3::X, Vec3::Y, Vec3::new(x0 + 1.0 * MM, 0.5 * self.bar.y + 0.04 * MM, 0.42 * r - 0.5 * self.bar.x));
        part.add(mark, &text::marking(&[label], 2.6 * MM, at));
    }

    fn add_spindle(&self, part: &mut Part, rng: &mut Rng, arm_link: usize, x0: f32, z: f32) {
        let pitch = self.pitch();
        let spindle = part.joint(
            "spindle",
            Joint::screw("spindle", arm_link, 0, Vec3::NEG_X, Vec3::new(0.0, 0.0, z), pitch, 0.0..self.stroke() / pitch * TAU).held(),
        );
        let thread = part.material_on(spindle, finish::machined_steel(rng, Grain::None));
        let (front, back) = (x0 - 8.0 * MM - 0.15 * self.stroke(), x0 + 12.0 * MM + 1.05 * self.stroke());
        let along = mesh::along(Vec3::new(front, 0.0, z), Vec3::X);
        let rm = 0.5 * self.spindle_d;
        let minor = rm - 0.5 * pitch;
        let shape = mesh::helical(pitch, 0.0, back - front, 6, 36, false, |phase, _| lerp(minor, rm, 1.0 - (2.0 * phase - 1.0).abs()));
        part.add(thread, &shape.transformed(along));
        part.hull_on(spindle, hull::transformed(&hull::cylinder(rm, 0.0, back - front), along));
        self.add_pad(part, rng, spindle, front, z);
        self.add_grip(part, rng, spindle, back, z);
    }

    fn add_pad(&self, part: &mut Part, rng: &mut Rng, spindle: usize, front: f32, z: f32) {
        let cap = part.material_on(spindle, Material::plastic(Vec3::splat(0.03), 0.5));
        let steel = part.material_on(spindle, finish::zinc_plated(rng));
        let r = 0.5 * self.pad;
        let at = mesh::along(Vec3::new(front - 7.0 * MM, 0.0, z), Vec3::X);
        let cup = mesh::rounded(
            &[Vec2::new(0.0, 0.0), Vec2::new(r, 0.0), Vec2::new(r, 2.5 * MM), Vec2::new(0.55 * r, 7.0 * MM), Vec2::new(0.0, 7.0 * MM)],
            &[mesh::Corner::Sharp, mesh::Corner::Fillet(1.0 * MM), mesh::Corner::Fillet(2.0 * MM), mesh::Corner::Sharp],
            false,
        );
        part.add(steel, &mesh::revolve(&cup, 40).transformed(at));
        part.add(cap, &mesh::cylinder(0.92 * r, -1.2 * MM, 0.0, 0.5 * MM, 36).transformed(at));
        part.hull_on(spindle, hull::transformed(&hull::cylinder(r, -1.2 * MM, 7.0 * MM), at));
    }

    fn add_tommy_bar(&self, part: &mut Part, rng: &mut Rng, spindle: usize, back: f32, z: f32) {
        let m = part.material_on(spindle, finish::zinc_plated(rng));
        let half = 0.5 * self.handle.x;
        let r = rng.range(&(3.5..5.0)) * MM;
        let at = Affine3A::from_translation(Vec3::new(back + 6.0 * MM, 0.0, z));
        part.add(m, &mesh::cylinder(r, -half, half, 0.0, 24).transformed(at));
        for sign in [-1.0f32, 1.0] {
            let end = Affine3A::from_translation(Vec3::new(back + 6.0 * MM, sign * half, z));
            part.add(m, &mesh::sphere(1.5 * r, 24).transformed(end));
        }
        part.add(
            m,
            &mesh::cylinder(0.5 * self.spindle_d + 2.0 * MM, -6.0 * MM, 8.0 * MM, 0.6 * MM, 32)
                .transformed(mesh::along(Vec3::new(back + 2.0 * MM, 0.0, z), Vec3::X)),
        );
        part.hull_on(spindle, hull::transformed(&hull::cylinder(1.5 * r, -half - 1.5 * r, half + 1.5 * r), at));
    }

    fn add_grip(&self, part: &mut Part, rng: &mut Rng, spindle: usize, back: f32, z: f32) {
        if self.form == BarForm::Pipe {
            self.add_tommy_bar(part, rng, spindle, back, z);
            return;
        }
        let m = if self.wood {
            finish::wood(rng, Grain::V).1
        } else {
            Material::plastic(*rng.choose(&[Vec3::splat(0.03), Vec3::new(0.5, 0.04, 0.03), Vec3::new(0.7, 0.45, 0.02)]), 0.4)
                .clearcoat(0.3, 0.2)
        };
        let slot = part.material_on(spindle, m);
        let (hl, hd) = (self.handle.x, self.handle.y);
        let r = 0.5 * hd;
        let profile = mesh::densify(
            &mesh::rounded(
                &[Vec2::new(0.0, 0.0), Vec2::new(0.65 * r, 0.0), Vec2::new(r, 0.35 * hl), Vec2::new(0.9 * r, hl), Vec2::new(0.0, hl)],
                &[mesh::Corner::Sharp, mesh::Corner::Fillet(3.0 * MM), mesh::Corner::Fillet(0.5 * hl), mesh::Corner::Fillet(5.0 * MM)],
                false,
            ),
            2.0 * MM,
            false,
        );
        let flutes = if self.wood { 0 } else { 6 };
        let handle_at = mesh::along(Vec3::new(back, 0.0, z), Vec3::X);
        let shape = mesh::radial(profile.len(), 72, false, |theta, i| {
            let p = profile[i];
            let flute = if flutes > 0 && p.x > 0.7 * r { 0.9 * MM * (0.5 + 0.5 * (flutes as f32 * theta).cos()) } else { 0.0 };
            Vec2::new(p.x - flute, p.y)
        });
        part.add(slot, &shape.transformed(handle_at));
        part.hull_on(spindle, hull::transformed(&hull::frustum(r, 0.0, r, hl), handle_at));
        let ferrule = part.material_on(spindle, finish::brass(rng, Grain::U));
        part.add(ferrule, &mesh::tube(0.45 * r, 0.7 * r, -8.0 * MM, 0.0, 0.5 * MM, 32).transformed(handle_at));
    }

    fn quick_grip(&self, part: &mut Part, rng: &mut Rng) {
        let (l, r, b) = (self.length, self.reach, self.bar);
        let steel = part.material(finish::zinc_plated(rng));
        part.add(steel, &mesh::rounded_box(Vec3::new(-0.02 * l, -0.5 * b.y, -0.5 * b.x), Vec3::new(l, 0.5 * b.y, 0.5 * b.x), 0.8 * MM));
        part.hull(hull::cuboid(Vec3::new(-0.02 * l, -0.5 * b.y, -0.5 * b.x), Vec3::new(l, 0.5 * b.y, 0.5 * b.x)));
        let body_color = self.paint;
        let body = part.material(Material::plastic(body_color, 0.42));
        let soft = part.material(finish::rubber(rng, Vec3::splat(0.03)));
        let jaw = |x: f32, dir: f32, r: f32| {
            mesh::rounded(
                &[
                    Vec2::new(x - dir * 16.0 * MM, -0.5 * b.x - 10.0 * MM),
                    Vec2::new(x + dir * 14.0 * MM, -0.5 * b.x - 10.0 * MM),
                    Vec2::new(x + dir * 12.0 * MM, r),
                    Vec2::new(x - dir * 12.0 * MM, r),
                ],
                &[
                    mesh::Corner::Fillet(6.0 * MM),
                    mesh::Corner::Fillet(6.0 * MM),
                    mesh::Corner::Fillet(4.0 * MM),
                    mesh::Corner::Fillet(4.0 * MM),
                ],
                true,
            )
        };
        let (fx, sx) = (-6.0 * MM, 0.62 * l);
        let t = 0.6 * b.x + 10.0 * MM;
        let fixed = rounded_extrude(&jaw(fx, -1.0, r), Axis::Y, -0.5 * t, 0.5 * t, 2.0 * MM);
        part.add(body, &SOLID.mesh(&fixed));
        part.hull(jaw(fx, -1.0, r).iter().flat_map(|p| [Vec3::new(p.x, -0.5 * t, p.y), Vec3::new(p.x, 0.5 * t, p.y)]).collect());
        self.add_quick_pad(part, soft, fx + 6.0 * MM, r, Vec3::X, 0);
        let arm_link = part.joint("arm", Joint::prismatic("arm", 0, 0, Vec3::X, -(sx - 50.0 * MM)..(l - 40.0 * MM - sx)).held());
        let moving = part.material_on(arm_link, Material::plastic(body_color, 0.42));
        let slide_soft = part.material_on(arm_link, finish::rubber(rng, Vec3::splat(0.03)));
        let grip_depth = rng.range(&(80.0..105.0)) * MM;
        let pistol = mesh::rounded(
            &[
                Vec2::new(sx - 20.0 * MM, -0.5 * b.x - 8.0 * MM),
                Vec2::new(sx + 28.0 * MM, -0.5 * b.x - 8.0 * MM),
                Vec2::new(sx + 34.0 * MM, -grip_depth),
                Vec2::new(sx + 6.0 * MM, -grip_depth - 4.0 * MM),
                Vec2::new(sx - 14.0 * MM, -0.5 * b.x - 22.0 * MM),
            ],
            &[
                mesh::Corner::Fillet(5.0 * MM),
                mesh::Corner::Fillet(4.0 * MM),
                mesh::Corner::Fillet(14.0 * MM),
                mesh::Corner::Fillet(10.0 * MM),
                mesh::Corner::Fillet(16.0 * MM),
            ],
            true,
        );
        let solid = rounded_extrude(&jaw(sx - 12.0 * MM, 1.0, r), Axis::Y, -0.5 * t, 0.5 * t, 2.0 * MM)
            .smooth_union(rounded_extrude(&pistol, Axis::Y, -0.5 * t, 0.5 * t, 3.0 * MM), 5.0 * MM);
        part.add(moving, &SOLID.mesh(&solid));
        part.hull_on(
            arm_link,
            jaw(sx - 12.0 * MM, 1.0, r).iter().flat_map(|p| [Vec3::new(p.x, -0.5 * t, p.y), Vec3::new(p.x, 0.5 * t, p.y)]).collect(),
        );
        part.hull_on(arm_link, pistol.iter().flat_map(|p| [Vec3::new(p.x, -0.5 * t, p.y), Vec3::new(p.x, 0.5 * t, p.y)]).collect());
        self.add_quick_pad(part, slide_soft, sx - 18.0 * MM, r, Vec3::NEG_X, arm_link);
        let trigger = part.material_on(arm_link, Material::plastic(Vec3::splat(0.04), 0.5));
        let tr = mesh::rounded(
            &[
                Vec2::new(sx - 44.0 * MM, -0.5 * b.x - 10.0 * MM),
                Vec2::new(sx - 26.0 * MM, -0.5 * b.x - 12.0 * MM),
                Vec2::new(sx - 4.0 * MM, -grip_depth + 18.0 * MM),
                Vec2::new(sx - 20.0 * MM, -grip_depth + 8.0 * MM),
            ],
            &[
                mesh::Corner::Fillet(3.0 * MM),
                mesh::Corner::Fillet(3.0 * MM),
                mesh::Corner::Fillet(8.0 * MM),
                mesh::Corner::Fillet(4.0 * MM),
            ],
            true,
        );
        part.add(trigger, &SOLID.mesh(&rounded_extrude(&tr, Axis::Y, -0.3 * t, 0.3 * t, 2.0 * MM)));
    }

    fn add_quick_pad(&self, part: &mut Part, slot: usize, x: f32, r: f32, facing: Vec3, link: usize) {
        let w = 0.5 * self.pad.max(20.0 * MM) + 4.0 * MM;
        let h = r * 0.45;
        let dir = facing.x.signum();
        let outline = mesh::rounded(
            &[
                Vec2::new(x, r - 2.0 * h),
                Vec2::new(x + dir * 7.0 * MM, r - 1.8 * h),
                Vec2::new(x + dir * 7.0 * MM, r + 1.0 * MM),
                Vec2::new(x, r + 1.0 * MM),
            ],
            &[mesh::Corner::Fillet(2.0 * MM); 4],
            true,
        );
        part.add(slot, &SOLID.mesh(&rounded_extrude(&outline, Axis::Y, -w, w, 1.0 * MM)));
        part.hull_on(link, outline.iter().flat_map(|p| [Vec3::new(p.x, -w, p.y), Vec3::new(p.x, w, p.y)]).collect());
    }

    fn pipe_clamp(&self, part: &mut Part, rng: &mut Rng) {
        let (l, r) = (self.length, self.reach);
        let d = self.bar.x;
        let pipe = part.material(Material::metal(Vec3::splat(0.14), rng.range(&(0.4..0.65))).with_finish(finish::blotches(
            0.03,
            0.5,
            Some(Vec3::new(0.2, 0.13, 0.08)),
            Some(0.8),
        )));
        let along = Affine3A::from_rotation_z(-FRAC_PI_2);
        part.add(pipe, &mesh::tube(0.5 * d - 2.8 * MM, 0.5 * d, -0.02 * l, l, 0.4 * MM, 48).transformed(along));
        part.hull(hull::transformed(&hull::cylinder(0.5 * d, -0.02 * l, l), along));
        let paint = part.material(cast_paint(rng, self.paint));
        let width = d + 14.0 * MM;
        let (head, outline) = self.pipe_jaw(-14.0 * MM, width, r);
        part.add(paint, &SOLID.mesh(&head));
        part.hull(outline.iter().flat_map(|p| [Vec3::new(p.x, -0.5 * width, p.y), Vec3::new(p.x, 0.5 * width, p.y)]).collect());
        let z = r - 16.0 * MM;
        let x0 = self.rest();
        let arm_link = part.joint("arm", Joint::prismatic("arm", 0, 0, Vec3::X, -(x0 - 60.0 * MM)..(l - 50.0 * MM - x0)).held());
        let arm_m = part.material_on(arm_link, cast_paint(rng, self.paint));
        let (arm, arm_outline) = self.pipe_jaw(x0, width, r);
        part.add(arm_m, &SOLID.mesh(&arm));
        part.hull_on(
            arm_link,
            arm_outline.iter().flat_map(|p| [Vec3::new(p.x, -0.5 * width, p.y), Vec3::new(p.x, 0.5 * width, p.y)]).collect(),
        );
        self.add_clutch(part, rng, arm_link, x0, d);
        self.add_spindle(part, rng, arm_link, x0, z);
    }

    fn pipe_jaw(&self, x: f32, width: f32, r: f32) -> (Sdf, Vec<Vec2>) {
        let d = self.bar.x;
        let outline = mesh::rounded(
            &[
                Vec2::new(x - 16.0 * MM, -0.5 * d - 7.0 * MM),
                Vec2::new(x + 16.0 * MM, -0.5 * d - 7.0 * MM),
                Vec2::new(x + 12.0 * MM, r),
                Vec2::new(x - 12.0 * MM, r),
            ],
            &[
                mesh::Corner::Fillet(6.0 * MM),
                mesh::Corner::Fillet(6.0 * MM),
                mesh::Corner::Fillet(4.0 * MM),
                mesh::Corner::Fillet(4.0 * MM),
            ],
            true,
        );
        (rounded_extrude(&outline, Axis::Y, -0.5 * width, 0.5 * width, 2.0 * MM), outline)
    }

    fn add_clutch(&self, part: &mut Part, rng: &mut Rng, arm_link: usize, x0: f32, d: f32) {
        let m = part.material_on(arm_link, finish::zinc_plated(rng));
        for k in 0..rng.below(3) + 3 {
            let x = x0 - 22.0 * MM - 3.5 * MM * k as f32;
            let plate = mesh::cylinder(0.5 * d + 6.0 * MM, 0.0, 1.8 * MM, 0.2 * MM, 32);
            let at =
                Affine3A::from_translation(Vec3::new(x, 0.0, 0.0)) * Affine3A::from_rotation_z(-FRAC_PI_2) * Affine3A::from_rotation_x(0.2);
            part.add(m, &plate.transformed(at));
        }
    }
}

fn cast_paint(rng: &mut Rng, color: Vec3) -> Material {
    finish::powder_coat(rng, color).with_finish(finish::blotches(rng.log_range(&(0.008..0.03)), 0.3, Some(color * 0.8), None))
}

pub fn bar_clamp(rng: &mut Rng) -> Part {
    BarClamp::sample(rng).build(rng)
}
