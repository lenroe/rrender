use std::f32::consts::PI;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::{Joint, Material, Rng, Symmetry};

use super::forging::{blank, cut_through, meshed, prism_hull, ribbon, split_by};
use super::{flat_bar, grip_color, grip_plastic};
use crate::finish;
use crate::mesh::{self, Shape, bezier, lerp, smoothstep};
use crate::metric::MM;
use crate::sdf::{Axis, Sdf, Sdf2};
use crate::{Part, hull, text};

const ISO_5746: [(f32, f32, f32, f32, f32); 7] = [
    (125.0, 28.0, 20.0, 5.0, 9.0),
    (140.0, 30.0, 23.0, 5.6, 10.0),
    (160.0, 32.0, 25.0, 6.3, 11.2),
    (180.0, 36.0, 28.0, 7.1, 12.5),
    (200.0, 40.0, 32.0, 8.0, 14.0),
    (220.0, 45.0, 36.0, 9.0, 16.0),
    (250.0, 50.0, 40.0, 10.0, 18.0),
];

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PliersForm {
    Combination,
    Lineman,
    NeedleNose,
    Diagonal,
    SlipJoint,
    GrooveJoint,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum GripKind {
    Dipped,
    TwoComponent,
    Bare,
}

#[derive(Clone, Debug)]
pub struct Pliers {
    pub form: PliersForm,
    pub grip_kind: GripKind,
    pub length: f32,
    pub pivot_to_tip: f32,
    pub head_width: f32,
    pub tip_width: f32,
    pub thick: f32,
    pub tip_thick: f32,
    pub boss: f32,
    pub handle_gap: f32,
    pub handle_root: f32,
    pub handle_end: f32,
    pub handle_thick: f32,
    pub handle_bow: f32,
    pub grip_from: f32,
    pub serration: f32,
    pub cutter: f32,
    pub pipe_grip: f32,
    pub nose_angle: f32,
    pub rivet: f32,
    pub grip: Vec3,
    pub second: Option<Vec3>,
    pub size_mark: &'static str,
}

impl Pliers {
    pub fn sample(rng: &mut Rng) -> Self {
        let form = *rng.choose(&[
            PliersForm::Combination,
            PliersForm::Combination,
            PliersForm::Lineman,
            PliersForm::NeedleNose,
            PliersForm::Diagonal,
            PliersForm::SlipJoint,
            PliersForm::GrooveJoint,
        ]);
        let sizes: &[usize] = match form {
            PliersForm::Combination => &[2, 3, 4, 5],
            PliersForm::Lineman => &[3, 4, 5, 6],
            PliersForm::NeedleNose => &[1, 2, 4],
            PliersForm::Diagonal => &[0, 1, 2, 3],
            PliersForm::SlipJoint => &[1, 2, 3, 4],
            PliersForm::GrooveJoint => &[4, 5, 6],
        };
        let (nominal, l3, w3, w4, t1) = ISO_5746[*rng.choose(sizes)];
        let length = nominal * MM * rng.range(&(0.97..1.05));
        let (tip_factor, jaw_factor, thick_factor) = match form {
            PliersForm::Combination => (rng.range(&(0.8..1.05)), rng.range(&(1.2..1.45)), rng.range(&(0.88..1.0))),
            PliersForm::Lineman => (rng.range(&(1.5..2.3)), rng.range(&(1.15..1.35)), rng.range(&(0.95..1.05))),
            PliersForm::NeedleNose => (rng.range(&(0.28..0.42)), rng.range(&(2.0..2.6)), rng.range(&(0.72..0.9))),
            PliersForm::Diagonal => (rng.range(&(0.45..0.75)), rng.range(&(0.85..1.1)), rng.range(&(0.85..1.0))),
            PliersForm::SlipJoint => (rng.range(&(0.9..1.2)), rng.range(&(1.25..1.55)), rng.range(&(0.62..0.78))),
            PliersForm::GrooveJoint => (rng.range(&(1.7..2.3)), rng.range(&(1.1..1.4)), rng.range(&(0.62..0.8))),
        };
        let head_factor = rng.range(&(0.84..1.02));
        let thick = t1 * thick_factor * MM;
        let head_width = w3 * head_factor * MM;
        let grip_kind = *rng.choose(&[GripKind::Dipped, GripKind::Dipped, GripKind::TwoComponent, GripKind::TwoComponent, GripKind::Bare]);
        let second = (grip_kind == GripKind::TwoComponent).then(|| grip_color(rng));
        let handle_root = head_width * rng.range(&(0.2..0.26));
        Self {
            form,
            grip_kind,
            length,
            pivot_to_tip: l3 * jaw_factor * MM,
            head_width,
            tip_width: w4 * tip_factor * MM,
            thick,
            tip_thick: thick * if form == PliersForm::NeedleNose { rng.range(&(0.4..0.55)) } else { rng.range(&(0.7..0.9)) },
            boss: head_width * rng.range(&(0.42..0.5)),
            handle_gap: if form == PliersForm::GrooveJoint { rng.range(&(58.0..78.0)) } else { rng.range(&(44.0..64.0)) } * MM,
            handle_root,
            handle_end: handle_root * rng.range(&(0.72..0.9)),
            handle_thick: thick * rng.range(&(0.62..0.78)),
            handle_bow: rng.range(&(0.0..0.1)),
            grip_from: rng.range(&(0.28..0.42)),
            serration: (0.85 + 0.0025 * nominal) * rng.range(&(0.85..1.15)) * MM,
            cutter: rng.range(&(0.22..0.36)),
            pipe_grip: rng.range(&(0.07..0.13)),
            nose_angle: if form == PliersForm::GrooveJoint { rng.range(&(38.0f32..50.0)).to_radians() } else { 0.0 },
            rivet: head_width * rng.range(&(0.1..0.16)),
            grip: grip_color(rng),
            second,
            size_mark: *rng.choose(&["CR-V", "C.V.", "CR-MO", "FORGED"]),
        }
    }

    pub fn jaw(&self) -> f32 {
        self.pivot_to_tip
    }

    fn front_x(&self) -> f32 {
        [self.nose_angle, -self.nose_angle].iter().flat_map(|&a| self.jaw_outline(a)).map(|p| p.x).fold(0.0, f32::max)
    }

    fn reach(&self) -> f32 {
        self.length - self.front_x()
    }

    fn serrations(&self, from: f32, to: f32) -> Vec<Vec2> {
        let pitch = self.serration;
        let teeth = ((to - from) / pitch).floor().max(1.0) as usize;
        let step = (to - from) / teeth as f32;
        let depth = 0.5 * pitch;
        (0..teeth)
            .flat_map(|k| {
                let x = from + k as f32 * step;
                [Vec2::new(x, depth), Vec2::new(x + 0.5 * step, 0.0)]
            })
            .chain([Vec2::new(to, 0.0)])
            .collect()
    }

    fn jaw_outline(&self, angle: f32) -> Vec<Vec2> {
        let (j, w, tw) = (self.pivot_to_tip, 0.5 * self.head_width, 0.5 * self.tip_width);
        let start = Vec2::new(0.3 * self.boss, 0.0);
        let outer_tail = |shoulder: f32| bezier(Vec2::new(j, tw), Vec2::new(shoulder * j, 1.08 * w), Vec2::new(0.08 * j, w), 10);
        let mut face = vec![start];
        match self.form {
            PliersForm::Combination | PliersForm::SlipJoint | PliersForm::Lineman => {
                let cut_end = self.cutter * j;
                face.push(Vec2::new(cut_end, 0.0));
                let radius = self.pipe_grip * j * if self.form == PliersForm::SlipJoint { 1.5 } else { 1.0 };
                let (c0, c1) = (cut_end + 0.05 * j, cut_end + 0.05 * j + 2.0 * radius);
                let middle = 0.5 * (c0 + c1);
                face.push(Vec2::new(c0, 0.0));
                face.extend((0..=12).map(|k| Vec2::new(middle, 0.0) + Vec2::from_angle(PI - PI * k as f32 / 12.0) * radius));
                face.extend(self.serrations(c1, j));
            }
            PliersForm::NeedleNose => {
                face.push(Vec2::new(0.14 * j, 0.0));
                face.extend(self.serrations(0.2 * j, 0.92 * j));
                face.push(Vec2::new(j, 0.0));
            }
            PliersForm::Diagonal => {
                face.push(Vec2::new(j, 0.0));
            }
            PliersForm::GrooveJoint => {
                let (x0, x1) = (0.06 * j, 0.5 * j);
                face.push(Vec2::new(x0, 0.0));
                face.extend((0..=8).map(|k| Vec2::new(0.28 * j, 0.0) + Vec2::from_angle(PI - PI * k as f32 / 8.0) * (0.22 * j)));
                face.extend(self.serrations(x1, j));
            }
        }
        let shoulder = match self.form {
            PliersForm::NeedleNose => 0.24,
            PliersForm::Diagonal => 0.5,
            PliersForm::Lineman => 0.72,
            _ => 0.55,
        };
        face.extend(outer_tail(shoulder));
        face.push(Vec2::new(0.0, 0.92 * w));
        let turn = Vec2::from_angle(angle);
        face.iter().map(|p| turn.rotate(*p)).collect()
    }

    fn handle_path(&self) -> (Vec<Vec2>, Vec<f32>) {
        let (reach, gap, r) = (self.reach(), 0.5 * self.handle_gap, self.boss);
        let bow = self.handle_bow * gap;
        let mid = Vec2::new(-0.58 * reach, -0.68 * gap);
        let first = bezier(Vec2::new(0.25 * r, 0.1 * r), Vec2::new(-0.28 * reach, 0.04 * gap), mid, 34);
        let second = bezier(mid, Vec2::new(-0.82 * reach, -1.04 * gap - bow), Vec2::new(-reach, -gap + bow), 34);
        let mut path = first;
        path.extend(second.into_iter().skip(1));
        let n = path.len() as f32 - 1.0;
        let halves = (0..path.len())
            .map(|i| {
                let f = i as f32 / n;
                let flare = lerp(1.9, 1.0, (f / 0.14).min(1.0));
                lerp(self.handle_root, self.handle_end, f) * flare
            })
            .collect();
        (path, halves)
    }

    fn half_solid(&self, angle: f32) -> Sdf {
        let (t, tt, r) = (self.thick, self.tip_thick, self.boss);
        let ht = self.handle_thick;
        let jaw_plate = blank(Sdf2::polygon(&self.jaw_outline(angle)), -0.5 * t, 0.5 * t, 0.14 * t);
        let head = blank(Sdf2::circle(Vec2::ZERO, r), -0.5 * t, 0.5 * t, 0.14 * t);
        let (path, halves) = self.handle_path();
        let handle = blank(Sdf2::polygon(&ribbon(&path, &halves)), -0.5 * ht, 0.5 * ht, 0.36 * ht);
        let nose = self.nose_profile(t, tt);
        let mut solid = (jaw_plate & nose).smooth_union(head, 0.2 * t).smooth_union(handle, 0.32 * t);
        if let Some(bevels) = self.cutter_bevels() {
            solid = solid - bevels;
        }
        match self.form {
            PliersForm::SlipJoint => {
                solid = solid - cut_through(Sdf2::slot(Vec2::new(-0.28 * r, 0.0), Vec2::new(0.28 * r, 0.0), 0.62 * self.rivet), -t, t);
            }
            PliersForm::GrooveJoint => {
                solid = solid - cut_through(Sdf2::slot(Vec2::new(-0.28 * r, 0.0), Vec2::new(-0.95 * r, 0.0), 0.2 * r), -t, t);
            }
            _ => {}
        }
        solid - blank(Sdf2::circle(Vec2::ZERO, r + 0.15 * MM), -t, 0.0, 0.01 * MM)
    }

    fn nose_profile(&self, t: f32, tt: f32) -> Sdf {
        let (j, w) = (self.pivot_to_tip, self.head_width);
        let shoulder = 0.45 * j;
        let extent = 1.3 * j + w;
        let outline = Sdf2::polygon(&[
            Vec2::new(-extent, 0.5 * t),
            Vec2::new(shoulder, 0.5 * t),
            Vec2::new(1.2 * extent, lerp(0.5 * t, 0.5 * tt, (1.2 * extent - shoulder) / (j - shoulder))),
            Vec2::new(1.2 * extent, -lerp(0.5 * t, 0.5 * tt, (1.2 * extent - shoulder) / (j - shoulder))),
            Vec2::new(shoulder, -0.5 * t),
            Vec2::new(-extent, -0.5 * t),
        ]);
        Sdf::extrude(outline, Axis::Z, -extent, extent)
    }

    fn cutter_bevels(&self) -> Option<Sdf> {
        let (j, t) = (self.pivot_to_tip, self.thick);
        let x0 = 0.32 * self.boss;
        let x1 = match self.form {
            PliersForm::Diagonal => j,
            PliersForm::NeedleNose => 0.14 * j,
            PliersForm::GrooveJoint | PliersForm::SlipJoint => return None,
            _ => self.cutter * j,
        };
        if x1 <= x0 {
            return None;
        }
        let rise = t * if self.form == PliersForm::Diagonal { 0.75 } else { 0.42 };
        let wedge = |sign: f32| Sdf2::polygon(&[Vec2::new(0.0, 0.0), Vec2::new(sign * 0.6 * t, 0.0), Vec2::new(sign * 0.6 * t, rise)]);
        Some(Sdf::extrude(wedge(1.0), Axis::X, x0, x1) | Sdf::extrude(wedge(-1.0), Axis::X, x0, x1))
    }

    fn half_hulls(&self, angle: f32) -> Vec<Vec<Vec3>> {
        let t = self.thick;
        let mut hulls =
            vec![prism_hull(&self.jaw_outline(angle), -0.5 * t, 0.5 * t), prism_hull(&mesh::circle(self.boss, 16), -0.5 * t, 0.5 * t)];
        let (path, halves) = self.handle_path();
        for k in (0..path.len() - 1).step_by(12) {
            let j = (k + 12).min(path.len() - 1);
            hulls.push(prism_hull(&ribbon(&path[k..=j], &halves[k..=j]), -0.5 * self.handle_thick, 0.5 * self.handle_thick));
        }
        hulls
    }

    fn grip_sleeves(&self) -> (Shape, Vec<Vec<Vec3>>, Option<Shape>) {
        let (path, halves) = self.handle_path();
        let from = ((path.len() - 1) as f32 * self.grip_from) as usize;
        let span = path.len() - 1 - from;
        let thick = 0.5 * self.handle_thick + 1.2 * MM;
        let section = |f: f32, extra: f32, i: usize, rib: f32| {
            let root = 1.0 + 0.32 * (-(f / 0.05).powi(2)).exp();
            let tip = ((1.0 - f) / 0.05).clamp(0.0, 1.0).sqrt() * 0.34 + 0.66;
            let ripple = 1.0 + rib * (i as f32 * 1.1).cos().powi(2);
            Vec2::new((thick + extra) * root * tip, (halves[i] + 1.3 * MM + extra) * root * tip * ripple)
        };
        let path3: Vec<Vec3> = path[from..].iter().map(|p| Vec3::new(p.x, 0.0, p.y)).collect();
        let half: Vec<Vec2> = (0..=span).map(|k| section(k as f32 / span as f32, 0.0, from + k, 0.0)).collect();
        let (sleeve, hulls) = flat_bar(&path3, &half, 3.2, 8);
        let accent = self.second.map(|_| {
            let a = span / 5;
            let b = span - span / 7;
            let accent_half: Vec<Vec2> = (a..=b).map(|k| section(k as f32 / span as f32, 0.7 * MM, from + k, 0.05)).collect();
            flat_bar(&path3[a..=b], &accent_half, 3.0, 8).0
        });
        (sleeve, hulls, accent)
    }

    fn rivet_shape(&self) -> Shape {
        let (r, dome, t) = (self.rivet, 0.28 * self.rivet, self.thick);
        let profile = [
            Vec2::new(0.0, -0.5 * t - dome),
            Vec2::new(0.62 * r, -0.5 * t - 0.8 * dome),
            Vec2::new(r, -0.5 * t - 0.15 * dome),
            Vec2::new(r, 0.5 * t + 0.15 * dome),
            Vec2::new(0.62 * r, 0.5 * t + 0.8 * dome),
            Vec2::new(0.0, 0.5 * t + dome),
        ];
        mesh::revolve(&profile, 36)
    }

    fn steel(&self, rng: &mut Rng) -> (&'static str, Material, Option<Material>) {
        match rng.below(5) {
            0 => {
                ("black oxide with polished head", finish::black_oxide(rng), Some(finish::chrome(rng).roughness(rng.range(&(0.12..0.24)))))
            }
            1 => ("chrome-plated", finish::chrome(rng).worn(0.3, 0.3, 0.0), None),
            2 => ("satin nickel", Material::metal(Vec3::new(0.66, 0.62, 0.55), rng.range(&(0.25..0.4))), None),
            3 => ("black oxide", finish::black_oxide(rng), None),
            _ => (
                "phosphated with polished jaws",
                finish::phosphated(rng),
                Some(Material::metal(finish::f0::STEEL * 1.02, rng.range(&(0.1..0.2)))),
            ),
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let form = match self.form {
            PliersForm::Combination => "Combination pliers",
            PliersForm::Lineman => "Lineman's pliers",
            PliersForm::NeedleNose => "Needle-nose pliers",
            PliersForm::Diagonal => "Diagonal cutters",
            PliersForm::SlipJoint => "Slip-joint pliers",
            PliersForm::GrooveJoint => "Groove-joint pliers",
        };
        let (steel_name, body, polish) = self.steel(rng);
        let grips = match self.grip_kind {
            GripKind::Dipped => "dipped grips",
            GripKind::TwoComponent => "two-component grips",
            GripKind::Bare => "bare handles",
        };
        let mut part = Part::new("pliers", format!("{form} {:.0} mm, {steel_name}, {grips}", self.length / MM));
        let jaw = part.joint("jaw", Joint::revolute("jaw", 0, 0, Vec3::Y, Vec3::ZERO, 0.0..0.5));
        let flip = Affine3A::from_rotation_x(PI);
        let cell = (self.length / 850.0).clamp(0.14 * MM, 0.3 * MM);
        let (grip_shape, grip_hulls, accent) = match self.grip_kind {
            GripKind::Bare => (Shape::new(), Vec::new(), None),
            _ => self.grip_sleeves(),
        };
        let grip_m = grip_plastic(rng, self.grip);
        let accent_m = self.second.map(|c| grip_plastic(rng, c));
        let boundary = -1.25 * self.boss;
        for (link, placed, angle) in [(0usize, Affine3A::IDENTITY, self.nose_angle), (jaw, flip, -self.nose_angle)] {
            let shape = meshed(&self.half_solid(angle), cell);
            let hulls = self.half_hulls(angle);
            let body_slot = part.material_on(link, body.clone());
            match &polish {
                Some(m) => {
                    let polish_slot = part.material_on(link, m.clone());
                    let (head, shaft) = split_by(&shape, |p| p.x > boundary);
                    part.add(polish_slot, &head.transformed(placed));
                    part.add(body_slot, &shaft.transformed(placed));
                }
                None => part.add(body_slot, &shape.clone().transformed(placed)),
            }
            if !grip_shape.is_empty() {
                let g = part.material_on(link, grip_m.clone());
                part.add(g, &grip_shape.clone().transformed(placed));
            }
            if let (Some(a), Some(m)) = (&accent, &accent_m) {
                let g2 = part.material_on(link, m.clone());
                part.add(g2, &a.clone().transformed(placed));
            }
            for h in hulls.iter().chain(&grip_hulls) {
                part.hull_on(link, hull::transformed(h, placed));
            }
        }
        let rivet = part.material(finish::polished_stainless(rng));
        part.add(rivet, &self.rivet_shape());
        let ink = part.material(Material::metal(Vec3::splat(0.2), 0.65));
        let at = Affine3A::from_translation(Vec3::new(-0.2 * self.boss, 0.5 * self.thick + 0.012 * MM, 0.62 * self.boss));
        part.add(ink, &text::marking(&[format!("{:.0}", self.length / MM), self.size_mark.to_string()], 0.12 * self.boss, at));
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn pliers(rng: &mut Rng) -> Part {
    Pliers::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ScissorsForm {
    Kitchen,
    Tailor,
    Office,
    Safety,
    Embroidery,
}

#[derive(Clone, Debug)]
pub struct Scissors {
    pub form: ScissorsForm,
    pub length: f32,
    pub blade: f32,
    pub width: f32,
    pub thickness: f32,
    pub tip_round: f32,
    pub spine_bow: f32,
    pub grind: f32,
    pub serrated: bool,
    pub loop_thumb: Vec2,
    pub loop_finger: Vec2,
    pub loop_stroke: f32,
    pub loop_thick: f32,
    pub handle_drop: f32,
    pub tang_gap: f32,
    pub screw: f32,
    pub blade_mark: &'static str,
    pub handle: Vec3,
}

impl Scissors {
    pub fn sample(rng: &mut Rng) -> Self {
        let form = *rng.choose(&[
            ScissorsForm::Kitchen,
            ScissorsForm::Kitchen,
            ScissorsForm::Tailor,
            ScissorsForm::Office,
            ScissorsForm::Office,
            ScissorsForm::Safety,
            ScissorsForm::Embroidery,
        ]);
        let length = match form {
            ScissorsForm::Kitchen => rng.range(&(195.0..235.0)),
            ScissorsForm::Tailor => rng.range(&(205.0..300.0)),
            ScissorsForm::Office => rng.range(&(150.0..220.0)),
            ScissorsForm::Safety => rng.range(&(118.0..145.0)),
            ScissorsForm::Embroidery => rng.range(&(92.0..125.0)),
        } * MM;
        let blade = match form {
            ScissorsForm::Kitchen => rng.range(&(0.44..0.52)),
            ScissorsForm::Tailor => rng.range(&(0.5..0.58)),
            ScissorsForm::Office => rng.range(&(0.46..0.54)),
            ScissorsForm::Safety => rng.range(&(0.36..0.44)),
            ScissorsForm::Embroidery => rng.range(&(0.34..0.42)),
        };
        let width = length
            * match form {
                ScissorsForm::Kitchen => rng.range(&(0.1..0.13)),
                ScissorsForm::Tailor => rng.range(&(0.085..0.11)),
                ScissorsForm::Office => rng.range(&(0.08..0.1)),
                ScissorsForm::Safety => rng.range(&(0.11..0.14)),
                ScissorsForm::Embroidery => rng.range(&(0.05..0.08)),
            };
        let thickness = match form {
            ScissorsForm::Kitchen => rng.range(&(2.2..3.0)),
            ScissorsForm::Tailor => rng.range(&(2.4..3.6)),
            ScissorsForm::Office => rng.range(&(1.4..2.0)),
            ScissorsForm::Safety => rng.range(&(1.3..1.8)),
            ScissorsForm::Embroidery => rng.range(&(1.2..1.7)),
        } * MM;
        let reach = (1.0 - blade) * length;
        let (thumb, finger, stroke, loop_thick) = match form {
            ScissorsForm::Kitchen => (
                Vec2::new(rng.range(&(0.34..0.42)), rng.range(&(0.28..0.34))) * reach,
                Vec2::new(rng.range(&(0.46..0.58)), rng.range(&(0.3..0.36))) * reach,
                rng.range(&(5.5..7.5)) * MM,
                rng.range(&(5.0..7.0)) * MM,
            ),
            ScissorsForm::Tailor => (
                Vec2::new(rng.range(&(0.3..0.36)), rng.range(&(0.27..0.31))) * reach,
                Vec2::new(rng.range(&(0.58..0.72)), rng.range(&(0.28..0.33))) * reach,
                rng.range(&(3.6..5.0)) * MM,
                rng.range(&(4.0..5.0)) * MM,
            ),
            ScissorsForm::Office => (
                Vec2::new(rng.range(&(0.3..0.36)), rng.range(&(0.26..0.3))) * reach,
                Vec2::new(rng.range(&(0.38..0.46)), rng.range(&(0.28..0.33))) * reach,
                rng.range(&(4.0..5.5)) * MM,
                rng.range(&(3.5..5.0)) * MM,
            ),
            ScissorsForm::Safety => (
                Vec2::new(rng.range(&(0.36..0.42)), rng.range(&(0.34..0.4))) * reach,
                Vec2::new(rng.range(&(0.38..0.44)), rng.range(&(0.36..0.42))) * reach,
                rng.range(&(5.0..7.0)) * MM,
                rng.range(&(4.0..5.5)) * MM,
            ),
            ScissorsForm::Embroidery => (
                Vec2::new(rng.range(&(0.28..0.34)), rng.range(&(0.28..0.34))) * reach,
                Vec2::new(rng.range(&(0.28..0.34)), rng.range(&(0.28..0.34))) * reach,
                rng.range(&(2.2..3.0)) * MM,
                rng.range(&(2.4..3.2)) * MM,
            ),
        };
        Self {
            form,
            length,
            blade,
            width,
            thickness,
            tip_round: match form {
                ScissorsForm::Safety => rng.range(&(0.35..0.48)),
                ScissorsForm::Kitchen => rng.range(&(0.04..0.12)),
                _ => rng.range(&(0.02..0.08)),
            },
            spine_bow: rng.range(&(0.05..0.25)),
            grind: rng.range(&(0.08..0.18)),
            serrated: form == ScissorsForm::Kitchen && rng.chance(0.6),
            loop_thumb: thumb,
            loop_finger: finger,
            loop_stroke: stroke,
            loop_thick,
            handle_drop: if form == ScissorsForm::Tailor { rng.range(&(0.07..0.13)) * length } else { 0.0 },
            tang_gap: width * rng.range(&(0.28..0.42)),
            screw: width * rng.range(&(0.12..0.17)),
            blade_mark: *rng.choose(&["STAINLESS", "INOX", "TEMPERED", "STAINLESS STEEL"]),
            handle: grip_color(rng),
        }
    }

    fn blade_length(&self) -> f32 {
        self.length * self.blade
    }

    fn blade_outline(&self, serrated: bool) -> Vec<Vec2> {
        let (l, w) = (self.blade_length(), self.width);
        let radius = self.tip_round * w;
        let tip_center = Vec2::new(l - radius, 0.02 * w + radius);
        let mut outline = vec![Vec2::new(-0.6 * w, 0.02 * w)];
        if serrated {
            let pitch = 1.1 * MM;
            let teeth = (l / pitch) as usize;
            outline
                .extend((0..teeth).flat_map(|k| [Vec2::new(k as f32 * pitch, 0.08 * MM), Vec2::new((k as f32 + 0.5) * pitch, 0.55 * MM)]));
        } else {
            outline.push(Vec2::new(0.5 * l, 0.02 * w));
        }
        let arc: Vec<Vec2> =
            (0..=12).map(|k| tip_center + Vec2::from_angle(lerp(-0.5 * PI, 0.35 * PI, k as f32 / 12.0)) * radius).collect();
        let nose = *arc.last().unwrap();
        outline.extend(arc);
        outline
            .extend(bezier(nose, Vec2::new(0.55 * l, (0.42 + 0.5 * self.spine_bow) * w), Vec2::new(0.0, 0.86 * w), 14).into_iter().skip(1));
        outline.push(Vec2::new(-0.6 * w, 0.72 * w));
        outline
    }

    fn blade_solid(&self, serrated: bool) -> Sdf {
        let t = self.thickness;
        let plate = blank(Sdf2::polygon(&self.blade_outline(serrated)), 0.0, t, 0.14 * MM);
        (plate & self.grind_plane()) - cut_through(Sdf2::circle(Vec2::ZERO, 0.6 * self.screw), -t, 2.0 * t)
    }

    fn grind_plane(&self) -> Sdf {
        let w = self.width;
        let t = self.thickness;
        let gw = self.grind * w;
        let n = Vec3::new(0.0, gw, -(t - 0.3 * MM)).normalize();
        let a = Vec3::new(0.0, 0.3 * MM, 0.02 * w);
        Sdf::half_space(n, n.dot(a))
    }

    fn tang_path(&self, finger: bool) -> Vec<Vec2> {
        let reach = (1.0 - self.blade) * self.length;
        let (center, size) = (self.loop_center(finger), self.loop_size(finger));
        bezier(
            Vec2::new(-0.45 * self.width, 0.15 * self.width),
            Vec2::new(-0.4 * reach, -0.05 * self.width),
            center + Vec2::new(0.35 * size.x, 0.35 * size.y),
            16,
        )
    }

    fn loop_size(&self, finger: bool) -> Vec2 {
        if finger { self.loop_finger } else { self.loop_thumb }
    }

    fn loop_center(&self, finger: bool) -> Vec2 {
        let reach = (1.0 - self.blade) * self.length;
        let size = self.loop_size(finger);
        Vec2::new(-reach + 0.5 * size.x, -0.5 * size.y - self.tang_gap)
    }

    fn handle_solid(&self, finger: bool) -> (Sdf, Vec<Vec<Vec3>>) {
        let (size, center) = (self.loop_size(finger), self.loop_center(finger));
        let h = 0.5 * self.loop_thick;
        let outer: Vec<Vec2> = (0..64).map(|k| center + Vec2::from_angle(std::f32::consts::TAU * k as f32 / 64.0) * 0.5 * size).collect();
        let hole: Vec<Vec2> = mesh::offset(&outer, -self.loop_stroke);
        let ring = blank(Sdf2::polygon(&outer), -h, h, 0.8 * h) - cut_through(Sdf2::polygon(&hole), -2.0 * h, 2.0 * h);
        let tang = self.tang_path(finger);
        let half: Vec<f32> = (0..tang.len())
            .map(|i| lerp(0.3 * self.width, 0.2 * self.width.min(0.6 * size.y), i as f32 / (tang.len() - 1) as f32))
            .collect();
        let shank = blank(Sdf2::polygon(&ribbon(&tang, &half)), -h, h, 0.8 * h);
        let mut hulls = vec![prism_hull(&outer, -h, h)];
        hulls.push(prism_hull(&ribbon(&tang, &half), -h, h));
        (ring.smooth_union(shank, 2.0 * h), hulls)
    }

    fn surface(&self, rng: &mut Rng) -> (&'static str, Material, Material) {
        let steel = finish::stainless(rng, finish::Grain::U).worn(rng.range(&(0.0..0.3)), rng.range(&(0.0..0.3)), 0.0);
        match self.form {
            ScissorsForm::Tailor => ("black-japanned forged handles", steel, finish::black_paint(rng)),
            ScissorsForm::Embroidery => {
                ("gold-plated handles", steel, Material::metal(finish::f0::GOLD * rng.range(&(0.8..0.98)), rng.range(&(0.15..0.3))))
            }
            _ => ("molded handles", steel, finish::molded(rng, self.handle)),
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let label = match self.form {
            ScissorsForm::Kitchen => "Kitchen shears",
            ScissorsForm::Tailor => "Tailor's shears",
            ScissorsForm::Office => "Office scissors",
            ScissorsForm::Safety => "Safety scissors",
            ScissorsForm::Embroidery => "Embroidery scissors",
        };
        let (finish_name, steel, handle_m) = self.surface(rng);
        let mut part = Part::new("scissors", format!("{label} {:.0} mm, stainless blades, {finish_name}", self.length / MM));
        let blade = part.joint("blade", Joint::revolute("blade", 0, 0, Vec3::Y, Vec3::ZERO, 0.0..1.2).spread(0.6));
        let flip = Affine3A::from_rotation_x(PI);
        let cell = (self.length / 750.0).clamp(0.14 * MM, 0.3 * MM);
        let reach = (1.0 - self.blade) * self.length;
        for (link, finger, serrated, placed, drop_sign) in
            [(0usize, true, self.serrated, Affine3A::IDENTITY, -1.0f32), (blade, false, false, flip, 1.0)]
        {
            let blade_m = part.material_on(link, steel.clone());
            let handle_slot = part.material_on(link, handle_m.clone());
            part.add(blade_m, &meshed(&self.blade_solid(serrated), cell).transformed(placed));
            let (handle_solid, hulls) = self.handle_solid(finger);
            let lower = |p: Vec3| Vec3::new(p.x, p.y + drop_sign * self.handle_drop * smoothstep(0.1 * reach, reach, -p.x), p.z);
            part.add(handle_slot, &meshed(&handle_solid, cell).deform(lower).transformed(placed));
            for h in &hulls {
                let lowered: Vec<Vec3> = h.iter().copied().map(lower).collect();
                part.hull_on(link, hull::transformed(&lowered, placed));
            }
            part.hull_on(link, hull::transformed(&prism_hull(&self.blade_outline(false), 0.0, self.thickness), placed));
        }
        self.add_pivot(&mut part, rng);
        let ink = part.material(Material::metal(Vec3::splat(0.22), 0.7));
        let height = (0.1 * self.width).min(0.28 * self.blade_length() / (self.blade_mark.chars().count() as f32 * 0.86));
        let at = Affine3A::from_translation(Vec3::new(0.26 * self.blade_length(), self.thickness + 0.012 * MM, 0.42 * self.width));
        part.add(ink, &text::marking(&[self.blade_mark.to_string()], height, at));
        part.symmetry(Symmetry::none());
        part
    }

    fn add_pivot(&self, part: &mut Part, rng: &mut Rng) {
        let slot = part.material(finish::polished_stainless(rng));
        let (r, t, head) = (self.screw, self.thickness, 0.9 * MM);
        let cap = Sdf::cylinder(Vec3::new(0.0, -t - head, 0.0), Vec3::new(0.0, t + head, 0.0), r).offset(0.1 * MM);
        let groove = Sdf::cuboid(Vec3::new(-2.0 * r, t + 0.5 * head, -0.18 * r), Vec3::new(2.0 * r, t + 2.0 * head, 0.18 * r));
        part.add(slot, &meshed(&(cap - groove), (r / 12.0).max(0.08 * MM)));
    }
}

pub fn scissors(rng: &mut Rng) -> Part {
    Scissors::sample(rng).build(rng)
}
