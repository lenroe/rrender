use std::f32::consts::{PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::shafts::{Keyway, keyed_shaft};
use super::tools::{din6885, plate_hulls};
use super::wheel::dedup;
use super::{MM, cast_bronze};
use crate::finish::{self, Grain};
use crate::mesh::{Corner, Shape, circle, circle_at, helical, plate, revolve, rounded, segments_for, sweep, tube};
use crate::{Joint, Part, hull};

pub fn trapezoid_thread(u: f32, pitch: f32, rp: f32, lo: f32, hi: f32, flank: f32, k: f32) -> f32 {
    let x = (u - 0.5).abs() * pitch;
    let r = rp + (0.25 * pitch - x) / flank.tan();
    let smooth_max = |a: f32, b: f32| {
        let h = (0.5 + 0.5 * (a - b) / k).clamp(0.0, 1.0);
        b + (a - b) * h + k * h * (1.0 - h)
    };
    -smooth_max(-smooth_max(r, lo), -hi)
}

pub const TR: [(f32, f32); 9] =
    [(10.0, 2.0), (12.0, 3.0), (14.0, 4.0), (16.0, 4.0), (18.0, 4.0), (20.0, 4.0), (24.0, 5.0), (28.0, 5.0), (30.0, 6.0)];

fn threaded(lead: f32, y0: f32, y1: f32, rows: u32, root: f32, r: impl Fn(f32) -> f32) -> Shape {
    let (rows, segments) = if crate::detail::Detail::ambient().coarse() { ((rows / 2).max(4), 24) } else { (rows, 48) };
    helical(lead, y0, y1, rows, segments, false, |phase, y| r(phase).min(root + (y - y0) * 1.7).min(root + (y1 - y) * 1.7))
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Journal {
    pub diameter: f32,
    pub length: f32,
    pub keyed: bool,
}

impl Journal {
    pub fn sample(root: f32, drive: bool, rng: &mut Rng) -> Self {
        let rj = (root * rng.range(&(0.6..0.85))).max(3.0 * MM).min(0.9 * root);
        let len = rj * if drive { rng.range(&(3.0..6.0)) } else { rng.range(&(1.5..3.0)) };
        Self { diameter: 2.0 * rj / MM, length: len / MM, keyed: drive && rj > 3.5 * MM }
    }

    fn shape(&self, root: f32, at: f32, down: bool) -> Shape {
        let (rj, len) = (0.5 * self.diameter * MM, self.length * MM);
        let e = (0.08 * rj).clamp(0.3 * MM, 1.0 * MM);
        let skin = 0.01 * MM;
        let s = if down { -1.0 } else { 1.0 };
        let up = [
            (Vec2::new(0.0, -skin), Corner::Sharp),
            (Vec2::new(root, -skin), Corner::Sharp),
            (Vec2::new(root, 0.0), Corner::Sharp),
            (Vec2::new(rj, 0.0), Corner::Fillet(0.4 * MM)),
            (Vec2::new(rj, len), Corner::Chamfer(e)),
            (Vec2::new(0.0, len), Corner::Sharp),
        ];
        let (p, c): (Vec<Vec2>, Vec<Corner>) = up.iter().copied().unzip();
        let mut profile: Vec<Vec2> = dedup(rounded(&p, &c, false)).into_iter().map(|q| Vec2::new(q.x, at + s * q.y)).collect();
        if down {
            profile.reverse();
        }
        let keyways = if self.keyed {
            let (b, _, t1, _) = din6885(2.0 * rj / MM);
            let (k0, k1) = (at + s * (0.25 * len), at + s * (len - e - 1.0 * MM));
            vec![Keyway { radius: rj, y0: k0.min(k1), y1: k0.max(k1), width: b * MM, depth: t1 * MM }]
        } else {
            Vec::new()
        };
        keyed_shaft(&profile, false, &keyways)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LeadScrewSteel {
    Stainless,
    BlackOxide,
    Rolled,
}

impl LeadScrewSteel {
    pub fn sample(rng: &mut Rng) -> Self {
        match rng.below(4) {
            0 => Self::Stainless,
            1 => Self::BlackOxide,
            _ => Self::Rolled,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Stainless => "1.4305 stainless",
            Self::BlackOxide => "C15, black oxide",
            Self::Rolled => "C15, rolled",
        }
    }

    fn material(self, rng: &mut Rng) -> Material {
        match self {
            Self::Stainless => finish::stainless(rng, Grain::U),
            Self::BlackOxide => finish::black_oxide(rng),
            Self::Rolled => finish::machined_steel(rng, Grain::U),
        }
    }
}

fn mesh_pose(lead: f32, at: f32, start: f32) -> Affine3A {
    Affine3A::from_translation(Vec3::new(0.0, at, 0.0)) * Affine3A::from_rotation_y(TAU * (at + start) / lead)
}

fn with_nut(mut screw: Part, nut: Part, at: Affine3A, lead: f32, travel: (f32, f32), held: bool) -> Part {
    let to_angle = |d: f32| TAU * d / lead;
    let (a, b) = (to_angle(travel.0), to_angle(travel.1));
    let mut joint = Joint::screw("nut", 0, 0, Vec3::Y, Vec3::ZERO, lead, a.min(b).min(0.0)..a.max(b).max(0.0));
    if held {
        joint = joint.held();
    }
    let link = screw.joint("nut", joint);
    screw.append(&nut, at, link);
    screw.name = format!("{} with {}", screw.name, nut.name);
    screw.symmetry(Symmetry::none());
    screw
}

#[derive(Clone, Copy, Debug)]
pub struct LeadScrew {
    pub diameter: f32,
    pub pitch: f32,
    pub starts: u32,
    pub left: bool,
    pub length: f32,
    pub ends: Option<(Journal, Journal)>,
    pub steel: LeadScrewSteel,
}

impl LeadScrew {
    pub fn sample(rng: &mut Rng) -> Self {
        let (d, p) = TR[rng.below(TR.len())];
        let starts = if rng.chance(0.2) { 2 } else { 1 };
        let left = rng.chance(0.12);
        let length = rng.range(&(80.0..260.0));
        let mut s = Self { diameter: d, pitch: p, starts, left, length, ends: None, steel: LeadScrewSteel::Rolled };
        if rng.chance(0.55) {
            s.ends = Some(s.sample_ends(rng));
        }
        s.steel = LeadScrewSteel::sample(rng);
        s
    }

    pub fn tr(d: f32, p: f32, length: f32, rng: &mut Rng) -> Option<Self> {
        TR.iter().any(|&(td, tp)| td == d && tp == p).then(|| Self::new(d, p, 1, length, rng))
    }

    pub fn new(d: f32, p: f32, starts: u32, length: f32, rng: &mut Rng) -> Self {
        let mut s = Self { diameter: d, pitch: p, starts: starts.max(1), left: false, length, ends: None, steel: LeadScrewSteel::Rolled };
        if rng.chance(0.55) {
            s.ends = Some(s.sample_ends(rng));
        }
        s.steel = LeadScrewSteel::sample(rng);
        s
    }

    pub fn sample_ends(&self, rng: &mut Rng) -> (Journal, Journal) {
        let root = self.minor_radius();
        (Journal::sample(root, false, rng), Journal::sample(root, true, rng))
    }

    pub fn major_radius(&self) -> f32 {
        0.5 * self.diameter * MM
    }

    pub fn minor_radius(&self) -> f32 {
        self.major_radius() - 0.5 * self.pitch * MM - 0.25 * MM
    }

    pub fn lead(&self) -> f32 {
        let lead = self.starts as f32 * self.pitch * MM;
        if self.left { -lead } else { lead }
    }

    pub fn journals(&self) -> Option<[(f32, f32, f32); 2]> {
        let (a, b) = self.ends?;
        let l = self.length * MM;
        Some([(-a.length * MM, 0.0, 0.5 * a.diameter * MM), (l, l + b.length * MM, 0.5 * b.diameter * MM)])
    }

    pub fn bounds(&self) -> (f32, f32) {
        match self.journals() {
            Some([a, b]) => (a.0, b.1),
            None => (0.0, self.length * MM),
        }
    }

    pub fn nut_pose(&self, at: f32) -> Affine3A {
        mesh_pose(self.lead(), at, 0.0)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (d, p, starts, left) = (self.diameter, self.pitch, self.starts, self.left);
        let (major, pitch) = (self.major_radius(), p * MM);
        let minor = self.minor_radius();
        let rp = major - 0.25 * pitch;
        let lead = starts as f32 * pitch;
        let length = self.length * MM;
        let k = 0.06 * pitch;
        let thread = |phase: f32| trapezoid_thread((phase * starts as f32).fract(), pitch, rp, minor, major, 15f32.to_radians(), k);
        let mut shape = threaded(self.lead(), 0.0, length, 6 * starts, minor, thread);
        let bounds = self.bounds();
        if let Some((a, b)) = self.ends {
            shape.append(&a.shape(minor, 0.0, true));
            shape.append(&b.shape(minor, length, false));
        } else {
            shape.append(&crate::metric::annulus(0.0, minor, 0.0, false, 72));
            shape.append(&crate::metric::annulus(0.0, minor, length, true, 72));
        }
        let name = if starts > 1 { format!("Tr{d:.0}×{:.0}(P{p:.0})", lead / MM) } else { format!("Tr{d:.0}×{p:.0}") };
        let mut part = Part::new(
            "lead_screw",
            format!(
                "Lead screw {name}{} L={:.0}{}, {}",
                if left { " LH" } else { "" },
                (bounds.1 - bounds.0) / MM,
                if self.ends.is_some() { ", machined ends" } else { "" },
                self.steel.name()
            ),
        );
        let slot = part.material(self.steel.material(rng));
        part.add(slot, &shape);
        part.hull(hull::cylinder(major, 0.0, length));
        if self.ends.is_some() {
            part.hull(hull::cylinder(minor, bounds.0, 0.0));
            part.hull(hull::cylinder(minor, length, bounds.1));
        }
        part.symmetry(Symmetry::none());
        part
    }

    pub fn build_with_nut(&self, nut: &LeadScrewNut, at: f32, rng: &mut Rng) -> Part {
        let screw = self.build(rng);
        let n = nut.build(rng);
        let travel = (-at, self.length * MM - nut.length * MM - at);
        with_nut(screw, n, self.nut_pose(at), self.lead(), travel, true)
    }
}

pub fn lead_screw(rng: &mut Rng) -> Part {
    LeadScrew::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NutStyle {
    Flanged,
    Cylindrical,
    Hexagon,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NutMaterial {
    Bronze,
    PomBlack,
    PomNatural,
    PaGf,
}

#[derive(Clone, Copy, Debug)]
pub struct LeadScrewNut {
    pub diameter: f32,
    pub pitch: f32,
    pub starts: u32,
    pub left: bool,
    pub style: NutStyle,
    pub material: NutMaterial,
    pub body: f32,
    pub length: f32,
    pub holes: u32,
}

impl LeadScrewNut {
    pub fn sample(rng: &mut Rng) -> Self {
        let (d, p) = TR[rng.below(TR.len())];
        Self::sample_thread(d, p, 1, false, rng)
    }

    pub fn for_screw(screw: &LeadScrew, rng: &mut Rng) -> Self {
        Self::sample_thread(screw.diameter, screw.pitch, screw.starts, screw.left, rng)
    }

    fn sample_thread(d: f32, p: f32, starts: u32, left: bool, rng: &mut Rng) -> Self {
        let major = 0.5 * d;
        let style = rng.below(10);
        let plastic = style >= 7;
        let flanged = style < 5 || plastic;
        let hex = !flanged && style >= 6;
        let body_r = major * rng.range(&(1.45..1.8)) + 2.0;
        let length = (2.0 * d).max(1.6 * body_r) * rng.range(&(0.9..1.2));
        let holes = if rng.chance(0.5) { 4 } else { 6 };
        let material =
            if plastic { *rng.choose(&[NutMaterial::PomBlack, NutMaterial::PomNatural, NutMaterial::PaGf]) } else { NutMaterial::Bronze };
        let style = if flanged {
            NutStyle::Flanged
        } else if hex {
            NutStyle::Hexagon
        } else {
            NutStyle::Cylindrical
        };
        Self { diameter: d, pitch: p, starts, left, style, material, body: 2.0 * body_r, length, holes }
    }

    pub fn flange(&self) -> Option<(f32, f32)> {
        (self.style == NutStyle::Flanged).then(|| (0.5 * self.body * MM * 1.65, (0.22 * self.length * MM).max(5.0 * MM)))
    }

    pub fn bolt_holes(&self) -> Option<(f32, f32, Vec<Vec2>)> {
        let (flange_r, _) = self.flange()?;
        let body_r = 0.5 * self.body * MM;
        let at = 0.5 * (body_r + flange_r);
        let hole_r = (0.28 * (flange_r - body_r)).max(1.6 * MM);
        let centres = (0..self.holes)
            .map(|k| {
                let p = Vec2::from_angle(TAU * (k as f32 + 0.5) / self.holes as f32) * at;
                Vec2::new(p.x, -p.y)
            })
            .collect();
        Some((at, hole_r, centres))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (d, p) = (self.diameter, self.pitch);
        let (major, pitch) = (0.5 * d * MM, p * MM);
        let starts = self.starts.max(1);
        let lead = starts as f32 * pitch * if self.left { -1.0 } else { 1.0 };
        let hex = self.style == NutStyle::Hexagon;
        let body_r = 0.5 * self.body * MM;
        let length = self.length * MM;
        let (r_min, r_max) = (major - 0.5 * pitch + 0.05 * pitch, major + 0.12 * pitch);
        let rp = major - 0.25 * pitch;
        let sink = |y: f32| (r_max + 0.4 * MM - y).max(r_max + 0.4 * MM - (length - y));
        let k = 0.06 * pitch;
        let mut shape = helical(lead, 0.0, length, 8 * starts, 72, true, |phase, y| {
            let screw = trapezoid_thread((phase * starts as f32).fract(), pitch, rp + 0.08 * pitch, r_min, r_max, 15f32.to_radians(), k);
            screw.max(sink(y))
        });
        let e = 0.6 * MM;
        let face_r = r_max + 0.4 * MM;
        let body = if hex {
            let s = 2.0 * body_r * 0.93;
            let profile = crate::mesh::densify(
                &[
                    Vec2::new(face_r, 0.0),
                    Vec2::new(body_r * 1.12 - e, 0.0),
                    Vec2::new(body_r * 1.12, e * 3.0),
                    Vec2::new(body_r * 1.12, length - 3.0 * e),
                    Vec2::new(body_r * 1.12 - e, length),
                    Vec2::new(face_r, length),
                ],
                0.04 * s,
                false,
            );
            crate::mesh::radial(profile.len(), 96, false, |theta, i| {
                let q = profile[i];
                Vec2::new(q.x.min(crate::mesh::polygon_radius(6, 0.5 * s, 0.0, theta)), q.y)
            })
        } else {
            let mut pts = vec![(Vec2::new(face_r, 0.0), Corner::Sharp)];
            if let Some((_, flange_t)) = self.flange() {
                pts.push((Vec2::new(body_r + 1.0 * MM, 0.0), Corner::Sharp));
                pts.push((Vec2::new(body_r + 1.0 * MM, flange_t), Corner::Sharp));
                pts.push((Vec2::new(body_r, flange_t + 1.0 * MM), Corner::Sharp));
            } else {
                pts.push((Vec2::new(body_r, 0.0), Corner::Chamfer(e)));
            }
            pts.push((Vec2::new(body_r, length), Corner::Chamfer(e)));
            pts.push((Vec2::new(face_r, length), Corner::Sharp));
            let (q, c): (Vec<Vec2>, Vec<Corner>) = pts.into_iter().unzip();
            revolve(&dedup(rounded(&q, &c, false)), segments_for(body_r))
        };
        shape.append(&body);
        if let (Some((flange_r, flange_t)), Some((_, hole_r, centres))) = (self.flange(), self.bolt_holes()) {
            let n = segments_for(flange_r);
            let mut cut = vec![circle(body_r - 0.5 * MM, n)];
            cut.extend(centres.iter().map(|c| circle_at(Vec2::new(c.x, -c.y), hole_r, 24)));
            shape.append(&plate(&circle(flange_r, n), &cut, 0.02 * MM, flange_t, e));
        }
        let (material, finish) = match self.material {
            NutMaterial::Bronze => ("CuSn7Zn4Pb7 bronze", cast_bronze(rng)),
            NutMaterial::PomBlack => ("POM", finish::molded(rng, Vec3::splat(0.025))),
            NutMaterial::PomNatural => ("POM", finish::molded(rng, Vec3::new(0.82, 0.82, 0.78))),
            NutMaterial::PaGf => ("PA-GF", finish::molded(rng, Vec3::splat(0.03))),
        };
        let style_name = match self.style {
            NutStyle::Hexagon => "hexagon",
            NutStyle::Flanged => "flanged",
            NutStyle::Cylindrical => "cylindrical",
        };
        let thread = if starts > 1 { format!("Tr{d:.0}×{:.0}(P{p:.0})", starts as f32 * p) } else { format!("Tr{d:.0}×{p:.0}") };
        let hand = if self.left { " LH" } else { "" };
        let mut part = Part::new("lead_screw_nut", format!("Lead screw nut {thread}{hand} {style_name}, {material}"));
        let slot = part.material(finish);
        part.add(slot, &shape);
        if hex {
            let corner = (1.12 * body_r).min(2.0 * body_r * 0.93 / 3f32.sqrt());
            part.hulls((0..6).map(|k| {
                let at = |r: f32, j: u32, y: f32| {
                    let a = TAU * j as f32 / 6.0;
                    Vec3::new(r * a.cos(), y, -r * a.sin())
                };
                [0.0, length]
                    .iter()
                    .flat_map(|&y| [at(corner, k, y), at(corner, k + 1, y), at(r_min, k, y), at(r_min, k + 1, y)])
                    .collect::<Vec<_>>()
            }));
        } else {
            part.hulls(hull::ring(r_min, body_r, 0.0, length, 8));
        }
        if let Some((flange_r, flange_t)) = self.flange() {
            part.hulls(hull::ring(body_r, flange_r, 0.0, flange_t, 8));
        }
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn lead_screw_nut(rng: &mut Rng) -> Part {
    LeadScrewNut::sample(rng).build(rng)
}

pub const BALL_SCREWS: [(f32, f32, f32); 9] = [
    (12.0, 4.0, 2.5),
    (16.0, 5.0, 3.175),
    (16.0, 10.0, 3.175),
    (20.0, 5.0, 3.175),
    (20.0, 20.0, 3.969),
    (25.0, 5.0, 3.175),
    (25.0, 10.0, 6.35),
    (32.0, 5.0, 3.175),
    (32.0, 10.0, 6.35),
];

fn ball_groove(u: f32, lead: f32, center: f32, ball: f32, land: f32) -> f32 {
    let rho = 0.52 * ball;
    let off = (rho - 0.5 * ball) * std::f32::consts::FRAC_1_SQRT_2;
    let x = (u - 0.5).abs() * lead + off;
    if x >= rho {
        return land;
    }
    (center + off - (rho * rho - x * x).sqrt()).min(land)
}

fn ball_row(d: f32, lead: f32) -> Option<(f32, f32, f32)> {
    BALL_SCREWS.iter().copied().find(|r| r.0 == d && r.1 == lead)
}

#[derive(Clone, Copy, Debug)]
pub struct BallScrew {
    pub diameter: f32,
    pub lead: f32,
    pub ball: f32,
    pub length: f32,
    pub ends: (Journal, Journal),
    pub ground: bool,
}

impl BallScrew {
    pub fn sample(rng: &mut Rng) -> Self {
        let (d, lead, _) = BALL_SCREWS[rng.below(BALL_SCREWS.len())];
        let length = rng.range(&(100.0..260.0));
        Self::sized(d, lead, length, rng).expect("a row of BALL_SCREWS")
    }

    pub fn sized(d: f32, lead: f32, length: f32, rng: &mut Rng) -> Option<Self> {
        let (_, _, ball) = ball_row(d, lead)?;
        let root = 0.5 * d * MM - 0.52 * ball * MM;
        let ends = (Journal::sample(root, false, rng), Journal::sample(root, true, rng));
        Some(Self { diameter: d, lead, ball, length, ends, ground: rng.chance(0.6) })
    }

    pub fn ball_radius(&self) -> f32 {
        0.5 * self.diameter * MM
    }

    pub fn journals(&self) -> [(f32, f32, f32); 2] {
        let (a, b) = self.ends;
        let l = self.length * MM;
        [(-a.length * MM, 0.0, 0.5 * a.diameter * MM), (l, l + b.length * MM, 0.5 * b.diameter * MM)]
    }

    pub fn nut_pose(&self, nut: &BallNut, at: f32) -> Affine3A {
        mesh_pose(self.lead * MM, at, nut.seal())
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (d, lead, ball) = (self.diameter, self.lead, self.ball);
        let (center, lead, ball) = (0.5 * d * MM, lead * MM, ball * MM);
        let land = center - 0.12 * ball;
        let root = center - 0.52 * ball;
        let length = self.length * MM;
        let shape_r = |phase: f32| ball_groove(phase, lead, center, ball, land);
        let mut shape = threaded(lead, 0.0, length, 16, root, shape_r);
        let (bottom, top) = self.ends;
        shape.append(&bottom.shape(root, 0.0, true));
        shape.append(&top.shape(root, length, false));
        let (l0, l1) = (bottom.length * MM, top.length * MM);
        let (material, finish) = if self.ground {
            ("Cf53, induction hardened and ground", finish::ground_steel(rng, Grain::U))
        } else {
            ("Cf53, rolled", finish::machined_steel(rng, Grain::U))
        };
        let mut part = Part::new(
            "ball_screw",
            format!("Ball screw {d:.0}×{:.0} L={:.0}, ball Ø{:.3}, {material}", lead / MM, (length + l0 + l1) / MM, ball / MM),
        );
        let slot = part.material(finish);
        part.add(slot, &shape);
        part.hull(hull::cylinder(land, 0.0, length));
        part.hull(hull::cylinder(root, -l0, 0.0));
        part.hull(hull::cylinder(root, length, length + l1));
        part.symmetry(Symmetry::none());
        part
    }

    pub fn build_with_nut(&self, nut: &BallNut, at: f32, rng: &mut Rng) -> Part {
        let screw = self.build(rng);
        let n = nut.build(rng);
        let travel = (-at, self.length * MM - nut.length * MM - at);
        with_nut(screw, n, self.nut_pose(nut, at), self.lead * MM, travel, false)
    }
}

pub fn ball_screw(rng: &mut Rng) -> Part {
    BallScrew::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug)]
pub struct BallNut {
    pub diameter: f32,
    pub lead: f32,
    pub ball: f32,
    pub length: f32,
    pub flats: u32,
    pub tubes: bool,
}

impl BallNut {
    pub fn sample(rng: &mut Rng) -> Self {
        let (d, lead, ball) = BALL_SCREWS[rng.below(BALL_SCREWS.len())];
        Self::sample_size(d, lead, ball, rng)
    }

    pub fn for_screw(screw: &BallScrew, rng: &mut Rng) -> Self {
        Self::sample_size(screw.diameter, screw.lead, screw.ball, rng)
    }

    fn sample_size(d: f32, lead: f32, ball: f32, rng: &mut Rng) -> Self {
        let length = (lead * rng.range(&(3.5..5.5))).max(1.6 * d).min(5.0 * d);
        let tubes = rng.chance(0.5);
        Self { diameter: d, lead, ball, length, flats: rng.below(3) as u32, tubes }
    }

    pub fn body_radius(&self) -> f32 {
        let center = 0.5 * self.diameter * MM;
        center + 1.4 * self.ball * MM + 4.0 * MM + 0.15 * center
    }

    pub fn flange(&self) -> (f32, f32) {
        let body_r = self.body_radius();
        (body_r + (0.45 * body_r).max(7.0 * MM), (0.3 * body_r).clamp(8.0 * MM, 16.0 * MM))
    }

    fn seal(&self) -> f32 {
        (0.12 * self.length * MM).clamp(3.0 * MM, 7.0 * MM)
    }

    fn flat_at(&self) -> f32 {
        let body_r = self.body_radius();
        body_r + 0.55 * (self.flange().0 - body_r)
    }

    pub fn bolt_holes(&self) -> (f32, f32, Vec<Vec2>) {
        let (flange_r, _) = self.flange();
        let body_r = self.body_radius();
        let at = 0.5 * (body_r + flange_r) + 0.5 * MM;
        let hole_r = (0.22 * (flange_r - body_r)).clamp(2.25 * MM, 7.0 * MM);
        let flat_at = self.flat_at();
        let centres = [0.0f32, 30.0, -30.0, 180.0, 150.0, 210.0]
            .iter()
            .map(|a| Vec2::from_angle(a.to_radians()) * at)
            .filter(|p| !(p.y.abs() + hole_r > flat_at && self.flats > 0))
            .map(|p| Vec2::new(p.x, -p.y))
            .collect();
        (at, hole_r, centres)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (d, lead) = (self.diameter, self.lead);
        let (center, lead_m, ball_m) = (0.5 * d * MM, lead * MM, self.ball * MM);
        let body_r = self.body_radius();
        let length = self.length * MM;
        let (flange_r, flange_t) = self.flange();
        let seal = self.seal();
        let tubes = self.tubes;
        let bore_r = center + 0.12 * ball_m + 0.1 * MM;
        let groove = |phase: f32, _y: f32| {
            let screw = ball_groove(phase, lead_m, center, ball_m, center + ball_m);
            (2.0 * center - screw).max(bore_r)
        };
        let mut shape = helical(lead_m, seal, length - seal, 16, 72, true, groove);
        let e = 0.6 * MM;
        let body = dedup(rounded(
            &[
                Vec2::new(bore_r, seal),
                Vec2::new(bore_r + 0.6 * ball_m, seal),
                Vec2::new(bore_r + 0.6 * ball_m, 0.0),
                Vec2::new(body_r, 0.0),
                Vec2::new(body_r, length),
                Vec2::new(bore_r + 0.6 * ball_m, length),
                Vec2::new(bore_r + 0.6 * ball_m, length - seal),
                Vec2::new(bore_r, length - seal),
            ],
            &[
                Corner::Sharp,
                Corner::Sharp,
                Corner::Sharp,
                Corner::Chamfer(e),
                Corner::Chamfer(e),
                Corner::Sharp,
                Corner::Sharp,
                Corner::Sharp,
            ],
            false,
        ));
        shape.append(&revolve(&body, segments_for(body_r)));
        let flats = self.flats;
        let flat_at = self.flat_at();
        let n = segments_for(flange_r);
        let outline: Vec<Vec2> = circle(flange_r, n)
            .into_iter()
            .map(|p| {
                let mut q = p;
                if flats >= 1 && q.y > flat_at {
                    q.y = flat_at;
                }
                if flats == 2 && q.y < -flat_at {
                    q.y = -flat_at;
                }
                q
            })
            .collect();
        let (_, hole_r, centres) = self.bolt_holes();
        let mut cut = vec![circle(body_r - 0.6 * MM, n)];
        cut.extend(centres.iter().map(|c| circle_at(Vec2::new(c.x, -c.y), hole_r, 24)));
        shape.append(&plate(&outline, &cut, 0.02 * MM, flange_t, e));
        let (material, finish) = ("100Cr6, hardened", finish::ground_steel(rng, Grain::U));
        let mut part = Part::new(
            "ball_nut",
            format!("Ball nut DIN 69051-B {d:.0}×{lead:.0}, {}, {material}", if tubes { "return tubes" } else { "end caps" }),
        );
        let slot = part.material(finish);
        let black = part.material(finish::rubber(rng, Vec3::splat(0.03)));
        part.add(slot, &shape);
        for (y0, y1) in [(0.15 * MM, seal), (length - seal, length - 0.15 * MM)] {
            part.add(black, &tube(center - 0.12 * ball_m, bore_r + 0.6 * ball_m + 0.01 * MM, y0, y1, 0.3 * MM, segments_for(bore_r)));
        }
        if tubes {
            let tube_slot = part.material(finish::stainless(rng, Grain::U));
            let tr = (0.45 * ball_m + 0.6 * MM).max(1.6 * MM);
            let span = (2.0 * lead_m).min(length - 2.0 * seal - 2.0 * tr).max(lead_m);
            for side in [-1.0f32, 1.0] {
                let y_mid = flange_t + 0.5 * (length - flange_t) + side * 0.22 * (length - flange_t);
                let x = body_r + 0.6 * tr;
                let path: Vec<Vec3> = (0..=16)
                    .map(|k| {
                        let t = k as f32 / 16.0;
                        let a = PI * t;
                        let y = y_mid - 0.5 * span * a.cos();
                        let out = (body_r - 2.0 * tr) + (x + tr - (body_r - 2.0 * tr)) * (a.sin().powf(0.3));
                        Vec3::new(out, y, side * 0.5 * span * 0.4 * (t - 0.5))
                    })
                    .collect();
                part.add(tube_slot, &sweep(&path, &circle(tr, 16), false, true, Vec3::Y));
            }
            let clamp = part.material(finish::zinc_plated(rng));
            let cx = body_r + 1.8 * tr;
            part.add(
                clamp,
                &crate::mesh::cuboid(
                    Vec3::new(body_r - 0.5 * MM, flange_t + 2.0 * MM, -2.2 * tr),
                    Vec3::new(cx + 0.8 * MM, length - seal - 1.0 * MM, 2.2 * tr),
                ),
            );
        } else {
            let color = *rng.choose(&[Vec3::splat(0.03), Vec3::new(0.05, 0.15, 0.4), Vec3::new(0.5, 0.05, 0.04)]);
            let caps = part.material(finish::molded(rng, color));
            let cap_t = (0.1 * length).max(3.0 * MM);
            part.add(
                caps,
                &tube(bore_r + 0.6 * ball_m, body_r + 0.4 * MM, length - cap_t, length + 0.4 * MM, 0.5 * MM, segments_for(body_r)),
            );
        }
        part.hulls(hull::ring(bore_r, body_r, 0.0, length, 8));
        part.hulls(plate_hulls(&outline, 0.0, flange_t));
        if tubes {
            part.hull(hull::cuboid(
                Vec3::new(body_r - 1.0 * MM, flange_t, -0.4 * body_r),
                Vec3::new(body_r + 3.0 * (0.45 * ball_m + 0.6 * MM) + 1.0 * MM, length, 0.4 * body_r),
            ));
        }
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn ball_nut(rng: &mut Rng) -> Part {
    BallNut::sample(rng).build(rng)
}
