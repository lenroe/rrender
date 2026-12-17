use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Affine3A, Mat3, Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::block::slotted_hex_head;
use super::lathe::{Lathe, Thread, bands_at, segments, up};
use super::{Finish, PIPES, PipeThread, Port};
use crate::finish::{self, Grain};
use crate::mesh::{self, Corner, Shape, along, circle, circle_at, rounded, rounded_rect, segments_for, sweep, torus, tube};
use crate::metric::{MM, Metric};
use crate::{Part, hull};

type Flange = (u32, f32, f32, u32, f32, f32, f32);

const PN6: [Flange; 11] = [
    (15, 80.0, 55.0, 4, 11.0, 12.0, 40.0),
    (20, 90.0, 65.0, 4, 11.0, 14.0, 50.0),
    (25, 100.0, 75.0, 4, 11.0, 14.0, 60.0),
    (32, 120.0, 90.0, 4, 14.0, 14.0, 70.0),
    (40, 130.0, 100.0, 4, 14.0, 14.0, 80.0),
    (50, 140.0, 110.0, 4, 14.0, 14.0, 90.0),
    (65, 160.0, 130.0, 4, 14.0, 14.0, 110.0),
    (80, 190.0, 150.0, 4, 18.0, 16.0, 128.0),
    (100, 210.0, 170.0, 4, 18.0, 16.0, 148.0),
    (125, 240.0, 200.0, 8, 18.0, 18.0, 178.0),
    (150, 265.0, 225.0, 8, 18.0, 18.0, 202.0),
];
const PN16: [Flange; 12] = [
    (15, 95.0, 65.0, 4, 14.0, 16.0, 45.0),
    (20, 105.0, 75.0, 4, 14.0, 18.0, 58.0),
    (25, 115.0, 85.0, 4, 14.0, 18.0, 68.0),
    (32, 140.0, 100.0, 4, 18.0, 18.0, 78.0),
    (40, 150.0, 110.0, 4, 18.0, 18.0, 88.0),
    (50, 165.0, 125.0, 4, 18.0, 18.0, 102.0),
    (65, 185.0, 145.0, 8, 18.0, 18.0, 122.0),
    (80, 200.0, 160.0, 8, 18.0, 20.0, 138.0),
    (100, 220.0, 180.0, 8, 18.0, 20.0, 158.0),
    (125, 250.0, 210.0, 8, 18.0, 22.0, 188.0),
    (150, 285.0, 240.0, 8, 22.0, 22.0, 212.0),
    (200, 340.0, 295.0, 12, 22.0, 24.0, 268.0),
];
const PN40: [Flange; 11] = [
    (15, 95.0, 65.0, 4, 14.0, 16.0, 45.0),
    (20, 105.0, 75.0, 4, 14.0, 18.0, 58.0),
    (25, 115.0, 85.0, 4, 14.0, 18.0, 68.0),
    (32, 140.0, 100.0, 4, 18.0, 18.0, 78.0),
    (40, 150.0, 110.0, 4, 18.0, 18.0, 88.0),
    (50, 165.0, 125.0, 4, 18.0, 20.0, 102.0),
    (65, 185.0, 145.0, 8, 18.0, 22.0, 122.0),
    (80, 200.0, 160.0, 8, 18.0, 24.0, 138.0),
    (100, 235.0, 190.0, 8, 22.0, 24.0, 162.0),
    (125, 270.0, 220.0, 8, 26.0, 26.0, 188.0),
    (150, 300.0, 250.0, 8, 26.0, 28.0, 218.0),
];
const PIPE_OD: [f32; 12] = [21.3, 26.9, 33.7, 42.4, 48.3, 60.3, 76.1, 88.9, 114.3, 139.7, 168.3, 219.1];

pub fn pipe_flange(rng: &mut Rng) -> Part {
    PipeFlange::sample(rng).build(rng)
}

pub const FLANGE_TYPES: [u32; 5] = [11, 1, 12, 13, 5];

#[derive(Clone, Debug)]
pub struct PipeFlange {
    pub pn: u32,
    pub dn: u32,
    pub style: u32,
    pub raised: bool,
    pub finish: Finish,
}

impl PipeFlange {
    pub fn sample(rng: &mut Rng) -> Self {
        let pn = [6, 16, 40][rng.weighted_index(&[1.5, 6.0, 2.5])];
        let table = Self::table_of(pn);
        let weights = [3.0, 3.0, 3.0, 2.5, 2.5, 2.5, 1.5, 1.2, 0.8, 0.3, 0.2, 0.1];
        let dn = table[rng.weighted_index(&weights[..table.len()])].0;
        let style = if dn <= 50 && rng.chance(0.12) { 13 } else { *rng.choose(&[11, 11, 11, 1, 1, 12, 5, 5]) };
        let raised = style != 1 || rng.chance(0.5);
        let finish = match rng.below(10) {
            0..=3 => ("steel, varnished", finish::machined_steel(rng, Grain::U).clearcoat(rng.range(&(0.5..1.0)), rng.range(&(0.05..0.2)))),
            4..=5 => ("stainless 1.4571", finish::stainless(rng, Grain::U)),
            6..=7 => {
                let black = Vec3::splat(rng.range(&(0.02..0.05)));
                ("steel, black painted", finish::paint(rng, black))
            }
            _ => ("hot-dip galvanized", finish::galvanized(rng)),
        }
        .into();
        Self { pn, dn, style, raised, finish }
    }

    pub fn new(pn: u32, dn: u32, style: u32, rng: &mut Rng) -> Self {
        let pn = if [6, 40].contains(&pn) { pn } else { 16 };
        let dn = Self::table_of(pn).iter().min_by_key(|r| r.0.abs_diff(dn)).expect("a size").0;
        let style = if style == 13 && dn > 50 { 12 } else { style };
        Self { pn, dn, style, raised: style != 1 || rng.chance(0.5), ..Self::sample(rng) }
    }

    fn table_of(pn: u32) -> &'static [Flange] {
        match pn {
            6 => &PN6,
            40 => &PN40,
            _ => &PN16,
        }
    }

    fn row(&self) -> (usize, Flange) {
        let table = Self::table_of(self.pn);
        let i = table.iter().position(|r| r.0 == self.dn).unwrap_or(0);
        (i, table[i])
    }

    pub fn dimensions(&self) -> (f32, f32, f32, f32, u32) {
        let (_, (_, d, k, n, l, c, _)) = self.row();
        (d * MM, k * MM, l * MM, c * MM, n)
    }

    pub fn pipe_od(&self) -> f32 {
        PIPE_OD[self.row().0] * MM
    }

    pub fn face(&self) -> f32 {
        self.dimensions().3 + if self.raised { 2.0 * MM } else { 0.0 }
    }

    pub fn bolt_holes(&self) -> Vec<Vec3> {
        let (_, k, _, _, n) = self.dimensions();
        (0..n)
            .map(|j| {
                let at = Vec2::from_angle(TAU * (j as f32 + 0.5) / n as f32) * 0.5 * k;
                Vec3::new(at.x, 0.0, -at.y)
            })
            .collect()
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let pn = self.pn;
        let (i, (dn, d, k, n, l, c, d1)) = self.row();
        let a = 0.5 * PIPE_OD[i] * MM;
        let (style, raised) = (self.style, self.raised);
        let (finish_name, material) = (self.finish.name, self.finish.material.clone());
        let mut part = Part::new("pipe_flange", String::new());
        let slot = part.material(material);
        let (r, k, l, c, r1) = (0.5 * d * MM, 0.5 * k * MM, 0.5 * l * MM, c * MM, 0.5 * d1 * MM);
        let f = if raised { 2.0 * MM } else { 0.0 };
        let segs = segments(r);
        let wall = (2.0 + 0.02 * PIPE_OD[i]) * MM;
        let pipe = &PIPES[(i + 3).min(8)];
        let thread = pipe.thread(PipeThread::Rp, false, 0.0, -1.0);
        let bore = match style {
            11 => a - wall,
            13 => Lathe::drill(&thread, 0.0),
            5 => 0.0,
            _ => a + 0.5 * MM,
        };

        let holes: Vec<Vec<Vec2>> = (0..n)
            .map(|j| {
                let at = Vec2::from_angle(TAU * (j as f32 + 0.5) / n as f32) * k;
                circle_at(at, l, 24)
            })
            .chain((bore > 0.0).then(|| circle(bore, segs)))
            .collect();
        part.add(slot, &mesh::plate(&circle(r, segs), &holes, 0.0, c, (0.08 * c).min(1.5 * MM)));
        if raised {
            let mut face = Lathe::at(r1, c);
            face.bevel(r1, c + f, 0.4 * MM).to(bore, c + f).to(bore, c);
            part.add(slot, &face.shape(segs));
        }
        let h = (35.0 + 0.13 * dn as f32) * MM * if style == 11 { 1.0 } else { 0.55 };
        let hub_r = a + 0.35 * (r1 - a);
        let hub = match style {
            11 => {
                let mut hub = Lathe::at(bore, -h);
                hub.to(bore + 0.3 * wall, -h).to(a, -h + 0.9 * wall).to(a, -h + 0.25 * h).to(hub_r, -0.3 * hub_r.min(h)).round(
                    hub_r + 0.12 * h,
                    0.0,
                    0.1 * h,
                );
                hub.cut(Shape::new(), Vec2::new(bore, 0.0)).to(bore, -h);
                Some(hub)
            }
            12 | 13 => {
                let hub_r = hub_r.max(if style == 13 { thread.major(0.0) + 4.0 * MM } else { 0.0 });
                let mut hub = Lathe::at(if style == 13 { Lathe::mouth(&thread, -h) } else { bore }, -h);
                hub.bevel(hub_r, -h, 0.8 * MM).to(hub_r, -0.08 * h).round(hub_r + 0.08 * h, 0.0, 0.06 * h);
                hub.cut(Shape::new(), Vec2::new(bore, 0.0));
                if style == 13 {
                    let t = Thread { gauge_y: -h, ..thread };
                    let deep = (pipe.length * MM).min(h + c - 2.0 * MM) - h;
                    hub.female(&t, -h, deep, Lathe::mouth(&t, -h));
                } else {
                    hub.to(bore, -h);
                }
                Some(hub)
            }
            _ => None,
        };
        if let Some(hub) = &hub {
            let shape = hub.shape(segs);
            part.hulls(hull::ring(bore, hub_r, -h, 0.0, 8));
            part.add(slot, &shape);
        }
        if bore > 0.0 {
            part.hulls(hull::ring(bore, r, 0.0, c + f, 10));
        } else {
            part.hull(hull::cylinder(r, 0.0, c + f));
        }
        part.symmetry(if style == 1 && !raised {
            Symmetry::dihedral(Vec3::Y, n, Vec3::X).transformed(up(0.5 * c))
        } else {
            Symmetry::cyclic(Vec3::Y, n)
        });
        let kind = match style {
            11 => "weld neck",
            1 => "plate slip-on",
            12 => "hubbed slip-on",
            13 => "threaded",
            _ => "blind",
        };
        let thread_name = if style == 13 { format!(" {}", pipe.designation(PipeThread::Rp)) } else { String::new() };
        let face_name = if raised { "B1" } else { "A" };
        part.name = format!("EN 1092-1/{style:02}/{face_name} DN{dn} PN{pn} {kind}{thread_name}, {finish_name}");
        part
    }
}

const CODE_61: [(&str, f32, f32, f32, f32); 6] = [
    ("1/2", 30.2, 38.1, 17.5, 8.0),
    ("3/4", 38.1, 47.6, 22.2, 10.0),
    ("1", 44.5, 52.4, 26.2, 10.0),
    ("1-1/4", 50.8, 58.7, 30.2, 10.0),
    ("1-1/2", 60.3, 69.9, 35.7, 12.0),
    ("2", 71.4, 77.8, 42.9, 12.0),
];
const CODE_62: [(&str, f32, f32, f32, f32); 6] = [
    ("1/2", 31.8, 40.5, 18.2, 8.0),
    ("3/4", 41.3, 50.8, 23.8, 10.0),
    ("1", 47.6, 57.2, 27.8, 12.0),
    ("1-1/4", 54.0, 66.7, 31.8, 14.0),
    ("1-1/2", 63.5, 79.4, 36.5, 16.0),
    ("2", 79.4, 96.8, 44.5, 20.0),
];

pub fn sae_flange(rng: &mut Rng) -> Part {
    SaeFlange::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct SaeFlange {
    pub heavy: bool,
    pub size: usize,
    pub style: &'static str,
    pub finish: Finish,
    pub width: f32,
    pub height: f32,
    pub thickness: f32,
}

impl SaeFlange {
    pub fn sample(rng: &mut Rng) -> Self {
        let heavy = rng.chance(0.4);
        let size = rng.weighted_index(&[3.0, 3.0, 2.5, 1.5, 1.2, 0.8]);
        let style = *rng.choose(&["threaded", "threaded", "clamp", "split", "split"]);
        let finish = match rng.below(10) {
            0..=3 => ("zinc plated", finish::zinc_plated(rng)),
            4..=5 => ("zinc-nickel", finish::zinc_nickel(rng, false)),
            6..=7 => ("phosphated", finish::phosphated(rng)),
            _ => ("yellow zinc", finish::yellow_zinc(rng)),
        }
        .into();
        let (width, height, thickness) = (rng.range(&(0.9..1.15)), rng.range(&(0.9..1.15)), rng.range(&(0.95..1.1)));
        Self { heavy, size, style, finish, width, height, thickness }
    }

    fn row(&self) -> (&'static str, f32, f32, f32, f32) {
        if self.heavy { CODE_62[self.size] } else { CODE_61[self.size] }
    }

    pub fn bolt(&self) -> f32 {
        self.row().4 * MM
    }

    pub fn plate(&self) -> f32 {
        let (bolt, pipe) = (self.bolt(), &PIPES[self.size + 3]);
        self.thickness
            * match self.style {
                "threaded" => pipe.length * MM + 8.0 * MM,
                "clamp" => 0.8 * bolt + 14.0 * MM,
                _ => 0.8 * bolt + 12.0 * MM,
            }
    }

    pub fn bolt_holes(&self) -> Vec<Vec3> {
        let (_, _, l1, l2, _) = self.row();
        let (x, z) = (0.5 * l1 * MM, 0.5 * l2 * MM);
        if self.style == "split" {
            vec![Vec3::new(-x, 0.0, -z), Vec3::new(x, 0.0, -z)]
        } else {
            vec![Vec3::new(-x, 0.0, z), Vec3::new(x, 0.0, z), Vec3::new(x, 0.0, -z), Vec3::new(-x, 0.0, -z)]
        }
    }

    pub fn port(&self) -> Option<Port> {
        let pipe = &PIPES[self.size + 3];
        (self.style == "threaded")
            .then(|| Port::female(Vec3::ZERO, Vec3::NEG_Y, pipe.designation(PipeThread::G), &pipe.thread(PipeThread::G, false, 0.0, -1.0)))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (heavy, i, style) = (self.heavy, self.size, self.style);
        let (size, head, l1, l2, bolt) = self.row();
        let (finish_name, material) = (self.finish.name, self.finish.material.clone());
        let mut part = Part::new("sae_flange", String::new());
        let slot = part.material(material);
        let (head, l1, l2, bolt) = (0.5 * head * MM, l1 * MM, l2 * MM, bolt * MM);
        let w = l1 + (2.0 * bolt + 4.0 * MM) * self.width;
        let hgt = (l2 + (2.2 * bolt + 4.0 * MM) * self.height).max(2.0 * head + 8.0 * MM);
        let pocket = if heavy { 7.8 * MM } else { 6.8 * MM };
        let tube_r = head - 4.0 * MM - 0.06 * head;
        let fillet = 1.1 * bolt;
        let chamfer = 0.8 * MM;
        let segs = segments(head);
        let bolt_hole = |x: f32, y: f32| -> Vec<Vec2> { circle_at(Vec2::new(x, y), 0.5 * bolt + 0.3 * MM, 24) };
        let pipe = &PIPES[i + 3];

        match style {
            "threaded" | "clamp" => {
                let t = self.plate();
                let outline = rounded_rect(Vec2::new(w, hgt), fillet);
                let holes = |r: f32| -> Vec<Vec<Vec2>> {
                    [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
                        .iter()
                        .map(|(sx, sy)| bolt_hole(sx * 0.5 * l1, sy * 0.5 * l2))
                        .chain(std::iter::once(circle(r, segs)))
                        .collect()
                };
                if style == "threaded" {
                    let thread = pipe.thread(PipeThread::G, false, 0.0, -1.0);
                    let mouth = Lathe::mouth(&thread, 0.0);
                    part.add(slot, &mesh::plate(&outline, &holes(mouth), 0.0, t, chamfer));
                    let spigot = 1.2 * MM;
                    let bore = 0.5 * pipe.g * MM * 0.72;
                    let mut lining = Lathe::at(mouth, 0.0);
                    lining.female(&thread, 0.0, -pipe.length * MM, mouth).to(bore, -pipe.length * MM - 1.0 * MM).to(bore, -t - spigot);
                    part.add(slot, &lining.shape(segs).transformed(along(Vec3::ZERO, Vec3::NEG_Y)));
                    let mut face = Lathe::at(head, t - 0.5 * MM);
                    face.bevel(head, t + spigot, 0.3 * MM).to(bore, t + spigot);
                    part.add(slot, &face.shape(segs));
                    let groove = 0.5 * (head + bore);
                    let rubber = part.material(finish::black_rubber(rng));
                    part.add(rubber, &torus(groove, 1.3 * MM, segs, 16).transformed(up(t + spigot - 0.9 * MM)));
                    part.hull(hull::cylinder(head, t, t + spigot));
                } else {
                    part.add(slot, &mesh::plate(&outline, &holes(tube_r), 0.0, t - pocket, chamfer));
                    part.add(slot, &mesh::plate(&outline, &holes(head + 0.2 * MM), t - pocket - 2.0 * chamfer, t, chamfer));
                }
                let half = Vec3::new(0.5 * w, 0.0, 0.5 * hgt);
                part.hull(hull::cuboid(-half, half + Vec3::new(0.0, t, 0.0)));
                part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
            }
            _ => {
                let t = self.plate();
                let outline = |r: f32| -> Vec<Vec2> {
                    let mut pts = vec![Vec2::new(-0.5 * w, 0.0)];
                    pts.extend((0..=24).map(|j| Vec2::from_angle(PI - PI * j as f32 / 24.0) * r));
                    pts.extend([Vec2::new(0.5 * w, 0.0), Vec2::new(0.5 * w, 0.5 * hgt), Vec2::new(-0.5 * w, 0.5 * hgt)]);
                    let mut corners = vec![Corner::Chamfer(0.5 * MM)];
                    corners.extend(std::iter::repeat_n(Corner::Sharp, 25));
                    corners.extend([Corner::Chamfer(0.5 * MM), Corner::Fillet(fillet), Corner::Fillet(fillet)]);
                    rounded(&pts, &corners, true)
                };
                let holes = vec![bolt_hole(-0.5 * l1, 0.5 * l2), bolt_hole(0.5 * l1, 0.5 * l2)];
                part.add(slot, &mesh::plate(&outline(tube_r), &holes, 0.0, t - pocket, chamfer));
                part.add(slot, &mesh::plate(&outline(head + 0.2 * MM), &holes, t - pocket - 2.0 * chamfer, t, chamfer));
                part.hull(hull::cuboid(Vec3::new(-0.5 * w, 0.0, -0.5 * hgt), Vec3::new(0.5 * w, t, 0.0)));
            }
        }
        let code = if heavy { "code 62 (ISO 6162-2)" } else { "code 61 (ISO 6162-1)" };
        let what = match style {
            "threaded" => format!("flange {}", pipe.designation(PipeThread::G)),
            "clamp" => "flange clamp".to_string(),
            _ => "split flange half".to_string(),
        };
        part.name = format!("SAE {size}\" {code} {what}, M{} bolts, {finish_name}", (bolt / MM) as u32);
        part
    }
}

fn on_circle(r: f32, theta: f32) -> Affine3A {
    let radial = Vec3::new(theta.cos(), 0.0, -theta.sin());
    Affine3A::from_mat3_translation(Mat3::from_cols(radial, Vec3::Y, radial.cross(Vec3::Y)), radial * r)
}

pub fn hose_clamp(rng: &mut Rng) -> Part {
    HoseClamp::sample(rng).build(rng)
}

pub const CLAMP_RANGES: [(f32, f32); 12] = [
    (8.0, 12.0),
    (10.0, 16.0),
    (12.0, 22.0),
    (16.0, 27.0),
    (20.0, 32.0),
    (25.0, 40.0),
    (32.0, 50.0),
    (40.0, 60.0),
    (50.0, 70.0),
    (60.0, 80.0),
    (70.0, 90.0),
    (80.0, 100.0),
];

#[derive(Clone, Debug)]
pub struct HoseClamp {
    pub range: (f32, f32),
    pub width: f32,
    pub grade: &'static str,
    pub diameter: f32,
    pub tail: f32,
}

impl HoseClamp {
    pub fn sample(rng: &mut Rng) -> Self {
        let range = CLAMP_RANGES[rng.weighted_index(&[1.0, 2.0, 2.5, 2.5, 2.5, 2.0, 1.5, 1.2, 0.8, 0.6, 0.4, 0.3])];
        let width = if range.1 > 30.0 && rng.chance(0.6) { 12.0 * MM } else { 9.0 * MM };
        let grade = *rng.choose(&["W1", "W1", "W2", "W4", "W4"]);
        let diameter = rng.range(&(range.0..range.1));
        Self { range, width, grade, diameter, tail: rng.range(&(4.0..20.0)) }
    }

    pub fn new(diameter: f32, rng: &mut Rng) -> Self {
        let diameter = diameter.clamp(8.0, 100.0);
        let range = *CLAMP_RANGES.iter().find(|r| r.1 >= diameter).expect("a range");
        let s = Self::sample(rng);
        Self { range, diameter, width: if range.1 > 30.0 { s.width } else { 9.0 * MM }, ..s }
    }

    pub fn band(&self) -> f32 {
        0.6 * MM + 0.02 * self.width
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let ((lo, hi), w, grade) = (self.range, self.width, self.grade);
        let band_material = if grade == "W1" { finish::zinc_plated(rng) } else { finish::stainless(rng, Grain::U) };
        let screw_material = if grade == "W4" { finish::stainless(rng, Grain::None) } else { finish::zinc_plated(rng) };
        let mut part = Part::new("hose_clamp", format!("DIN 3017 {}–{} mm × {} mm {grade}", lo as u32, hi as u32, (w / MM) as u32));
        let band = part.material(band_material);
        let screw = part.material(screw_material);

        let t = self.band();
        let r0 = 0.5 * self.diameter * MM + 0.5 * t;
        let radius = |theta: f32| r0 + t * theta / TAU;
        let point = |theta: f32| {
            let r = radius(theta);
            Vec3::new(r * theta.cos(), 0.0, -r * theta.sin())
        };
        let housing_len = (if w > 10.0 * MM { 17.0 } else { 14.0 }) * MM;
        let half_angle = 0.5 * housing_len / r0;
        let start = -0.8 * half_angle;
        let tail = TAU + half_angle + self.tail * MM / r0;
        let path = |a: f32, b: f32| -> Vec<Vec3> {
            let steps = (((b - a) * r0 / (1.0 * MM)).ceil() as usize).clamp(2, 400);
            (0..=steps).map(|k| point(a + (b - a) * k as f32 / steps as f32)).collect()
        };
        let rect =
            |x0: f32, x1: f32| vec![Vec2::new(x0, -0.5 * t), Vec2::new(x1, -0.5 * t), Vec2::new(x1, 0.5 * t), Vec2::new(x0, 0.5 * t)];
        let full = rect(-0.5 * w, 0.5 * w);
        let slot_len = 0.45 * w;
        let (pitch, slot_w) = (2.5 * MM, 1.3 * MM);
        let perforated = PI;
        part.add(band, &sweep(&path(start, perforated), &full, false, true, Vec3::Y));
        for (x0, x1) in [(-0.5 * w, -0.5 * slot_len), (0.5 * slot_len, 0.5 * w)] {
            part.add(band, &sweep(&path(perforated, tail), &rect(x0, x1), false, true, Vec3::Y));
        }
        let bridge = rect(-0.5 * slot_len - 0.01 * MM, 0.5 * slot_len + 0.01 * MM);
        let mut a = perforated;
        while a < tail - (pitch - slot_w) / r0 {
            let b = a + (pitch - slot_w) / radius(a);
            part.add(band, &sweep(&path(a, b), &bridge, false, true, Vec3::Y));
            a = b + slot_w / radius(b);
        }
        part.hulls(hull::ring(r0 - t, r0 + 2.0 * t, -0.5 * w, 0.5 * w, 12));

        let screw_r = 2.6 * MM + 0.02 * w;
        let sheet = 0.6 * MM;
        let a_out = 0.5 * w + sheet + 0.2 * MM;
        let top = r0 + 2.0 * t + screw_r + 0.3 * MM;
        let arch = |r: f32, flip: bool| -> Vec<Vec2> {
            let pts: Vec<Vec2> = (0..=16).map(|j| Vec2::new(top, 0.0) + Vec2::from_angle(-FRAC_PI_2 + PI * j as f32 / 16.0) * r).collect();
            if flip { pts.into_iter().rev().collect() } else { pts }
        };
        let mut outline = vec![Vec2::new(r0 - t - 0.2 * MM, -a_out)];
        outline.extend(arch(a_out, false));
        outline.push(Vec2::new(r0 - t - 0.2 * MM, a_out));
        outline.push(Vec2::new(r0 - t - 0.2 * MM, a_out - sheet));
        outline.extend(arch(a_out - sheet, true));
        outline.push(Vec2::new(r0 - t - 0.2 * MM, -a_out + sheet));
        let housing = crate::mesh::prism(&outline, &[], -0.5 * housing_len, 0.5 * housing_len, 0.15 * MM);
        let place = on_circle(0.0, 0.0);
        part.add(band, &housing.transformed(place));
        part.hull(hull::transformed(
            &hull::cuboid(Vec3::new(r0 - t, -a_out, -0.5 * housing_len), Vec3::new(top + a_out, a_out, 0.5 * housing_len)),
            place,
        ));

        let sw = if w > 10.0 * MM { 8.0 * MM } else { 7.0 * MM };
        let screw_len = housing_len + 3.0 * MM;
        let axis = place * Affine3A::from_translation(Vec3::new(top, 0.0, 0.5 * housing_len + 0.2 * MM)) * along(Vec3::ZERO, Vec3::NEG_Z);
        let head_h = 0.55 * sw;
        let head = slotted_hex_head(sw, head_h, (0.62 * sw, 0.12 * sw), (0.18 * sw, 0.35 * sw));
        part.add(screw, &head.transformed(axis * Affine3A::from_rotation_x(PI)));
        let thread = Thread { pitch: 1.4 * MM, ..Thread::metric(2.0 * screw_r / MM, 1.4) };
        let tip = screw_len;
        let mut l = Lathe::at(0.0, -0.1 * MM);
        l.to(thread.minor(0.0) - 0.1 * MM, -0.1 * MM).male(&thread, 0.0, tip).to(0.0, tip);
        let shape = l.shape(segments(screw_r));
        part.hulls(bands_at(&shape, &[0.0, tip], axis));
        part.add(screw, &shape.transformed(axis));
        part.hull(hull::transformed(&hull::cylinder(0.62 * sw, -head_h, 0.0), axis));
        part
    }
}

pub fn tube_clamp(rng: &mut Rng) -> Part {
    TubeClamp::sample(rng).build(rng)
}

pub const CLAMP_TUBES: [f32; 16] = [6.0, 8.0, 10.0, 12.0, 14.0, 15.0, 16.0, 18.0, 20.0, 22.0, 25.0, 28.0, 30.0, 35.0, 38.0, 42.0];

#[derive(Clone, Debug)]
pub struct TubeClamp {
    pub tube: f32,
    pub body: Finish,
    pub with_tube: Option<f32>,
}

impl TubeClamp {
    pub fn sample(rng: &mut Rng) -> Self {
        let tube = CLAMP_TUBES[rng.weighted_index(&[1.5, 2.0, 2.5, 3.0, 1.5, 1.5, 2.0, 1.5, 1.5, 1.5, 1.2, 1.0, 0.8, 0.6, 0.5, 0.5])];
        let body = match rng.below(10) {
            0..=4 => ("PP", finish::molded(rng, Vec3::new(0.05, 0.16, 0.06))),
            5..=6 => ("PP", finish::molded(rng, Vec3::splat(0.32))),
            7..=8 => ("PA", finish::molded(rng, Vec3::splat(0.02))),
            _ => ("aluminium", finish::cast_aluminium(rng)),
        }
        .into();
        let with_tube = rng.chance(0.3).then(|| rng.range(&(10.0..60.0)) * MM);
        Self { tube, body, with_tube }
    }

    pub fn bolt(&self) -> f32 {
        if self.tube > 20.0 { 8.0 * MM } else { 6.0 * MM }
    }

    pub fn size(&self) -> (f32, f32) {
        let d = self.tube * MM;
        (1.25 * d + 22.0 * MM + 2.0 * self.bolt(), d + 14.0 * MM + 0.3 * d)
    }

    pub fn base(&self) -> f32 {
        -0.5 * self.size().1 - 5.0 * MM
    }

    pub fn bolt_holes(&self) -> Vec<Vec3> {
        let spacing = 0.5 * self.size().0 - 0.9 * self.bolt() - 2.0 * MM;
        [-spacing, spacing].iter().map(|&x| Vec3::new(x, self.base(), 0.0)).collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let d_mm = self.tube;
        let (body_name, body_material) = (self.body.name, self.body.material.clone());
        let with_tube = self.with_tube.is_some();
        let mut part =
            Part::new("tube_clamp", format!("DIN 3015-1 clamp {d_mm} mm, {body_name}{}", if with_tube { ", with tube" } else { "" }));
        let body = part.material(body_material);
        let steel = part.material(finish::zinc_plated(rng));
        let tube_slot =
            part.material(if rng.chance(0.5) { finish::machined_steel(rng, Grain::V) } else { finish::stainless(rng, Grain::V) });

        let d = d_mm * MM;
        let bolt = self.bolt();
        let (len, height) = self.size();
        let width = if d_mm > 20.0 { 36.0 * MM } else { 30.0 * MM };
        let gap = 0.8 * MM;
        let spacing = 0.5 * len - 0.9 * bolt - 2.0 * MM;
        let half_outline = || -> Vec<Vec2> {
            let r = 0.5 * d;
            let ribs = 14;
            let mut pts = vec![Vec2::new(-0.5 * len, 0.5 * gap)];
            let n = ribs * 4;
            for j in 0..=n {
                let a = PI - PI * j as f32 / n as f32;
                let rib = if (j / 2) % 2 == 1 && j > 1 && j < n - 1 { 0.6 * MM } else { 0.0 };
                pts.push(Vec2::from_angle(a) * (r - rib) + Vec2::new(0.0, 0.5 * gap));
            }
            pts.extend([Vec2::new(0.5 * len, 0.5 * gap), Vec2::new(0.5 * len, 0.5 * height), Vec2::new(-0.5 * len, 0.5 * height)]);
            let mut corners = vec![Corner::Chamfer(0.6 * MM)];
            corners.extend(std::iter::repeat_n(Corner::Sharp, n + 1));
            corners.extend([Corner::Chamfer(0.6 * MM), Corner::Fillet(0.18 * height), Corner::Fillet(0.18 * height)]);
            rounded(&pts, &corners, true)
        };
        let outline = half_outline();
        let half = crate::mesh::prism(&outline, &[], -0.5 * width, 0.5 * width, 0.5 * MM);
        let flip = Affine3A::from_rotation_z(PI);
        part.add(body, &half);
        part.add(body, &half.clone().transformed(flip));
        part.hull(hull::cuboid(Vec3::new(-0.5 * len, 0.5 * gap, -0.5 * width), Vec3::new(0.5 * len, 0.5 * height, 0.5 * width)));
        part.hull(hull::cuboid(Vec3::new(-0.5 * len, -0.5 * height, -0.5 * width), Vec3::new(0.5 * len, -0.5 * gap, 0.5 * width)));

        let plate = |y0: f32, thick: f32, wide: f32| {
            let outline = rounded_rect(Vec2::new(len - 2.0 * MM, wide), 0.45 * wide);
            let holes: Vec<Vec<Vec2>> =
                [-spacing, spacing].iter().map(|&x| circle_at(Vec2::new(x, 0.0), 0.5 * bolt + 0.4 * MM, 20)).collect();
            mesh::plate(&outline, &holes, y0, y0 + thick, 0.4 * MM)
        };
        let cover = 3.0 * MM;
        let weld = 5.0 * MM;
        let strip = 0.62 * width;
        let top = 0.5 * height;
        part.add(steel, &plate(top, cover, strip));
        part.add(steel, &plate(-top - weld, weld, strip));
        part.hull(hull::cuboid(Vec3::new(-0.5 * len, -top - weld, -0.5 * strip), Vec3::new(0.5 * len, -top, 0.5 * strip)));
        part.hull(hull::cuboid(Vec3::new(-0.5 * len, top, -0.5 * strip), Vec3::new(0.5 * len, top + cover, 0.5 * strip)));

        let size = Metric::of(bolt / MM);
        let hex = size.hex * MM;
        let k = size.hex_head * MM;
        let shank_bottom = -top - weld - rng.range(&(0.0..1.5)) * size.pitch * MM;
        for x in [-spacing, spacing] {
            let at = Affine3A::from_translation(Vec3::new(x, top + cover, 0.0));
            let mut b = Lathe::at(0.0, shank_bottom - (top + cover));
            let thread = Thread::metric(size.d, size.pitch);
            b.male(&thread, -0.5 * (top + cover), shank_bottom - (top + cover))
                .to(0.5 * bolt, -0.5 * (top + cover))
                .to(0.5 * bolt, 0.0)
                .to(0.5 * hex * 0.95, 0.0)
                .hex(hex, 0.0, k)
                .to(0.0, k);
            let shape = b.shape(segments(0.6 * hex));
            part.hulls(bands_at(&shape, &[0.0, k], at));
            part.add(steel, &shape.transformed(at));
        }
        if let Some(out) = self.with_tube {
            let reach = width + out;
            let wall = (0.1 * d).max(1.0 * MM);
            let pipe = tube(0.5 * d - wall, 0.5 * d - 0.05 * MM, -0.5 * reach, 0.5 * reach, 0.2 * MM, segments_for(0.5 * d));
            let along = Affine3A::from_rotation_x(FRAC_PI_2);
            part.add(tube_slot, &pipe.transformed(along));
            part.hull(hull::transformed(&hull::cylinder(0.5 * d, -0.5 * reach, 0.5 * reach), along));
        }
        part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
        part
    }
}
