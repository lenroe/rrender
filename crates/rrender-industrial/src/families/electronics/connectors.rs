use std::f32::consts::FRAC_PI_2;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use super::{LEAD_BELOW, OnBoard};
use crate::cabling::{Cable, CableExit, Outlet};
use crate::families::electrical::{ral, slotted_head};
use crate::finish::gold;
use crate::mesh::{Shape, circle, circle_at, cuboid, cylinder, extrude_x, loft, plate_xz, prism, rounded_box, sweep, tube};
use crate::metric::{self, MM};
use crate::{Part, finish, hull};

fn square_pin(a: f32, y0: f32, y1: f32) -> Shape {
    let tip = (0.6 * a).min(0.4 * (y1 - y0));
    let sq = |s: f32, y: f32| vec![Vec3::new(-s, y, -s), Vec3::new(s, y, -s), Vec3::new(s, y, s), Vec3::new(-s, y, s)];
    loft(&[sq(0.2 * a, y0), sq(0.5 * a, y0 + tip), sq(0.5 * a, y1 - tip), sq(0.2 * a, y1)])
}

fn cavity() -> Material {
    Material::plastic(Vec3::splat(0.01), 0.9)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum HeaderStyle {
    Male,
    Female,
    Box,
}

#[derive(Clone, Debug)]
pub struct PinHeader {
    pub style: HeaderStyle,
    pub pitch: f32,
    pub rows: u32,
    pub pins: u32,
    pub angled: bool,
    pub color: Vec3,
}

impl PinHeader {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = *rng.choose(&[HeaderStyle::Male, HeaderStyle::Male, HeaderStyle::Female, HeaderStyle::Box]);
        Self::new(style, rng)
    }

    pub fn new(style: HeaderStyle, rng: &mut Rng) -> Self {
        let pitch = if style == HeaderStyle::Box { 2.54 } else { *rng.choose(&[2.54, 2.54, 2.54, 2.0, 1.27]) } * MM;
        let rows = if style == HeaderStyle::Box { 2 } else { *rng.choose(&[1, 1, 2]) };
        let pins = if style == HeaderStyle::Box { *rng.choose(&[3, 5, 7, 8, 10, 13, 17, 20]) } else { rng.count(&(2..21)) };
        let color = if style == HeaderStyle::Box && rng.chance(0.3) { Vec3::splat(0.3) } else { Vec3::splat(0.02) };
        Self { style, pitch, rows, pins, angled: style == HeaderStyle::Male && rng.chance(0.25), color }
    }

    pub fn male(rows: u32, pins: u32, rng: &mut Rng) -> Self {
        let color = if rng.chance(0.15) { Vec3::splat(0.3) } else { Vec3::splat(0.02) };
        Self { style: HeaderStyle::Male, pitch: 2.54 * MM, rows, pins, angled: false, color }
    }

    pub fn pin_centers(&self) -> Vec<Vec2> {
        let p = self.pitch;
        let mut out = Vec::new();
        for i in 0..self.pins {
            for j in 0..self.rows {
                let x = (i as f32 - 0.5 * (self.pins as f32 - 1.0)) * p;
                let z = if self.angled { j as f32 * p } else { (j as f32 - 0.5 * (self.rows as f32 - 1.0)) * p };
                out.push(Vec2::new(x, z));
            }
        }
        out
    }

    fn proportions(&self) -> (f32, f32, f32) {
        let k = self.pitch / (2.54 * MM);
        if k > 0.9 {
            (2.5 * MM, 0.64 * MM, 6.0 * MM)
        } else if k > 0.7 {
            (2.0 * MM, 0.5 * MM, 4.0 * MM)
        } else {
            (1.5 * MM, 0.4 * MM, 3.0 * MM)
        }
    }

    fn shroud(&self) -> Vec2 {
        Vec2::new(self.pins as f32 * self.pitch + 7.62 * MM, 8.85 * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let what = match (self.style, self.angled) {
            (HeaderStyle::Male, false) => "Pin header",
            (HeaderStyle::Male, true) => "Pin header, right angle",
            (HeaderStyle::Female, _) => "Socket header",
            (HeaderStyle::Box, _) => "Box header",
        };
        let mut part = Part::new("pin_header", format!("{what} {}×{}, {} mm", self.rows, self.pins, metric::mm(self.pitch, 2)));
        let body_m = part.material(finish::textured(rng, self.color));
        let gold_m = part.material(gold());
        let (ins, a, mate) = self.proportions();
        let p = self.pitch;
        let (l, w) = (self.pins as f32 * p, self.rows as f32 * p);
        let centers = self.pin_centers();
        match self.style {
            HeaderStyle::Male if !self.angled => {
                let ch = 0.25 * p;
                let block = extrude_x(
                    &[Vec2::new(-0.5 * w, 0.0), Vec2::new(0.5 * w, 0.0), Vec2::new(0.5 * w, ins), Vec2::new(-0.5 * w, ins)],
                    &[],
                    -0.5 * p,
                    0.5 * p,
                    0.0,
                );
                let mut body = Shape::new();
                for i in 0..self.pins {
                    let x = (i as f32 - 0.5 * (self.pins as f32 - 1.0)) * p;
                    body.append_at(&block, Affine3A::from_translation(Vec3::X * x));
                }
                part.add(body_m, &body);
                let notch_m = part.material(cavity());
                let mut notches = Shape::new();
                for i in 1..self.pins {
                    let x = (i as f32 - 0.5 * self.pins as f32) * p;
                    let v = prism(
                        &[Vec2::new(-0.5 * ch, ins + 0.005 * MM), Vec2::new(0.0, ins - 0.6 * ch), Vec2::new(0.5 * ch, ins + 0.005 * MM)],
                        &[],
                        -0.5 * w - 0.005 * MM,
                        0.5 * w + 0.005 * MM,
                        0.0,
                    );
                    notches.append_at(&v, Affine3A::from_translation(Vec3::X * x));
                }
                part.add(notch_m, &notches);
                let one = square_pin(a, -LEAD_BELOW + 0.6 * MM, ins + mate);
                let mut pins = Shape::new();
                for c in &centers {
                    pins.append_at(&one, Affine3A::from_translation(Vec3::new(c.x, 0.0, c.y)));
                }
                part.add(gold_m, &pins);
                part.hull(hull::cuboid(Vec3::new(-0.5 * l, 0.0, -0.5 * w), Vec3::new(0.5 * l, ins, 0.5 * w)));
                part.hull(hull::cuboid(
                    Vec3::new(-0.5 * l + 0.2 * p, -LEAD_BELOW, -0.5 * w + 0.2 * p),
                    Vec3::new(0.5 * l - 0.2 * p, ins + mate, 0.5 * w - 0.2 * p),
                ));
            }
            HeaderStyle::Male => {
                let top = 1.5 * MM + (self.rows as f32 - 0.5) * p;
                part.add(body_m, &cuboid(Vec3::new(-0.5 * l, 0.0, -ins - 0.5 * p), Vec3::new(0.5 * l, top, -0.5 * p)));
                let section = [
                    Vec2::new(-0.5 * a, -0.5 * a),
                    Vec2::new(0.5 * a, -0.5 * a),
                    Vec2::new(0.5 * a, 0.5 * a),
                    Vec2::new(-0.5 * a, 0.5 * a),
                ];
                let mut pins = Shape::new();
                for c in &centers {
                    let j = (c.y / p).round();
                    let y = 1.5 * MM + j * p;
                    let r = 0.5 * MM;
                    let mut path = vec![Vec3::new(c.x, y, -ins - 0.5 * p - mate)];
                    for k in 0..=6 {
                        let t = FRAC_PI_2 * k as f32 / 6.0;
                        path.push(Vec3::new(c.x, y - r + r * t.cos(), c.y - r + r * t.sin()));
                    }
                    path.push(Vec3::new(c.x, -LEAD_BELOW + 0.3 * MM, c.y));
                    pins.append(&sweep(&path, &section, false, true, Vec3::X));
                }
                part.add(gold_m, &pins);
                part.hull(hull::cuboid(Vec3::new(-0.5 * l, 0.0, -ins - 0.5 * p), Vec3::new(0.5 * l, top, -0.5 * p)));
                part.hull(hull::cuboid(
                    Vec3::new(-0.5 * l, 0.5 * MM, -ins - 0.5 * p - mate),
                    Vec3::new(0.5 * l, top - 0.3 * MM, (self.rows as f32 - 1.0) * p + 0.4 * MM),
                ));
                part.hull(hull::cuboid(
                    Vec3::new(-0.5 * l, -LEAD_BELOW, -0.5 * a),
                    Vec3::new(0.5 * l, 0.5 * MM, (self.rows as f32 - 1.0) * p + 0.5 * a),
                ));
            }
            HeaderStyle::Female => {
                let h = if p > 2.2 * MM {
                    8.5 * MM
                } else if p > 1.6 * MM {
                    6.4 * MM
                } else {
                    4.4 * MM
                };
                let open = 0.4 * p;
                let holes: Vec<Vec<Vec2>> = centers
                    .iter()
                    .map(|c| crate::mesh::rounded_rect(Vec2::splat(2.0 * open), 0.0).into_iter().map(|q| q + *c).collect())
                    .collect();
                let outline = crate::mesh::rounded_rect(Vec2::new(l, w), 0.1 * MM);
                part.add(body_m, &plate_xz(&outline, &holes, h - 1.0 * MM, h, 0.1 * MM));
                part.add(body_m, &cuboid(Vec3::new(-0.5 * l, 0.0, -0.5 * w), Vec3::new(0.5 * l, h - 1.0 * MM, 0.5 * w)));
                let dark_m = part.material(cavity());
                let mut dark = Shape::new();
                for c in &centers {
                    dark.append(&cuboid(Vec3::new(c.x - open, h - 1.6 * MM, c.y - open), Vec3::new(c.x + open, h - 0.9 * MM, c.y + open)));
                }
                if !dark.is_empty() {
                    part.add(dark_m, &dark);
                }
                let tin_m = part.material(finish::tin(rng));
                let mut tails = Shape::new();
                for c in &centers {
                    tails.append(&cuboid(
                        Vec3::new(c.x - 0.3 * a, -LEAD_BELOW, c.y - 0.2 * a),
                        Vec3::new(c.x + 0.3 * a, 0.1 * MM, c.y + 0.2 * a),
                    ));
                }
                part.add(tin_m, &tails);
                part.hull(hull::cuboid(Vec3::new(-0.5 * l, 0.0, -0.5 * w), Vec3::new(0.5 * l, h, 0.5 * w)));
                part.hull(hull::cuboid(
                    Vec3::new(-0.5 * l + 0.3 * p, -LEAD_BELOW, -0.5 * w + 0.3 * p),
                    Vec3::new(0.5 * l - 0.3 * p, 0.0, 0.5 * w - 0.3 * p),
                ));
            }
            HeaderStyle::Box => {
                let s = self.shroud();
                let (h, wall, floor) = (9.0 * MM, 0.9 * MM, 2.5 * MM);
                let (hx, hz) = (0.5 * s.x, 0.5 * s.y);
                let mut shroud = cuboid(Vec3::new(-hx, 0.0, -hz), Vec3::new(hx, floor, hz));
                shroud.append(&cuboid(Vec3::new(-hx, floor, hz - wall), Vec3::new(hx, h, hz)));
                for sx in [-1.0f32, 1.0] {
                    shroud.append_at(
                        &cuboid(Vec3::new(hx - wall, floor, -hz + wall), Vec3::new(hx, h, hz - wall)),
                        Affine3A::from_scale(Vec3::new(sx, 1.0, 1.0)),
                    );
                }
                let key = 2.25 * MM;
                shroud.append(&cuboid(Vec3::new(-hx, floor, -hz), Vec3::new(hx, floor + 1.5 * MM, -hz + wall)));
                for sx in [-1.0f32, 1.0] {
                    shroud.append_at(
                        &cuboid(Vec3::new(key, floor + 1.5 * MM, -hz), Vec3::new(hx, h, -hz + wall)),
                        Affine3A::from_scale(Vec3::new(sx, 1.0, 1.0)),
                    );
                }
                part.add(body_m, &shroud);
                let tri_m = part.material(Material::plastic(self.color + Vec3::splat(0.08), 0.6));
                let tri = [Vec2::new(-0.6 * MM, 0.0), Vec2::new(0.6 * MM, 0.0), Vec2::new(0.0, -0.7 * MM)];
                part.add(
                    tri_m,
                    &plate_xz(&tri, &[], h - 0.01 * MM, h + 0.02 * MM, 0.0).transformed(Affine3A::from_translation(Vec3::new(
                        -0.5 * l + 0.5 * p,
                        0.0,
                        hz - 0.15 * MM,
                    ))),
                );
                let one = square_pin(a, -LEAD_BELOW + 0.6 * MM, floor + 6.0 * MM);
                let mut pins = Shape::new();
                for c in &centers {
                    pins.append_at(&one, Affine3A::from_translation(Vec3::new(c.x, 0.0, c.y)));
                }
                part.add(gold_m, &pins);
                part.hull(hull::cuboid(Vec3::new(-hx, 0.0, -hz), Vec3::new(hx, floor, hz)));
                part.hull(hull::cuboid(Vec3::new(-hx, floor, hz - wall), Vec3::new(hx, h, hz)));
                part.hull(hull::cuboid(Vec3::new(-hx, floor, -hz), Vec3::new(hx, h, -hz + wall)));
                part.hull(hull::cuboid(Vec3::new(-hx, floor, -hz), Vec3::new(-hx + wall, h, hz)));
                part.hull(hull::cuboid(Vec3::new(hx - wall, floor, -hz), Vec3::new(hx, h, hz)));
                part.hull(hull::cuboid(Vec3::new(-0.5 * l, -LEAD_BELOW, -0.5 * w), Vec3::new(0.5 * l, 0.0, 0.5 * w)));
            }
        }
        part
    }
}

impl OnBoard for PinHeader {
    fn extent(&self) -> (Vec2, Vec2) {
        let (ins, _, mate) = self.proportions();
        let (l, w) = (self.pins as f32 * self.pitch, self.rows as f32 * self.pitch);
        match (self.style, self.angled) {
            (HeaderStyle::Box, _) => (-0.5 * self.shroud(), 0.5 * self.shroud()),
            (HeaderStyle::Male, true) => {
                (Vec2::new(-0.5 * l, -ins - 0.5 * self.pitch - mate), Vec2::new(0.5 * l, (self.rows as f32 - 0.5) * self.pitch))
            }
            _ => (-0.5 * Vec2::new(l, w), 0.5 * Vec2::new(l, w)),
        }
    }
    fn height(&self) -> f32 {
        let (ins, _, mate) = self.proportions();
        match (self.style, self.angled) {
            (HeaderStyle::Box, _) => 9.0 * MM,
            (HeaderStyle::Female, _) => 8.5 * MM * self.pitch / (2.54 * MM),
            (HeaderStyle::Male, true) => 1.5 * MM + (self.rows as f32 - 0.5) * self.pitch,
            _ => ins + mate,
        }
    }
    fn holes(&self) -> Vec<(Vec2, f32)> {
        let d = self.proportions().1 + 0.4 * MM;
        self.pin_centers().into_iter().map(|c| (c, d)).collect()
    }
}

pub fn pin_header(rng: &mut Rng) -> Part {
    PinHeader::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum UsbStyle {
    A,
    AStacked,
    B,
    MicroB,
    C,
}

#[derive(Clone, Debug)]
pub struct UsbConnector {
    pub style: UsbStyle,
    pub tongue: Vec3,
    pub nickel: bool,
}

impl UsbConnector {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::new(
            *rng.choose(&[UsbStyle::A, UsbStyle::A, UsbStyle::AStacked, UsbStyle::B, UsbStyle::MicroB, UsbStyle::C, UsbStyle::C]),
            rng,
        )
    }

    pub fn new(style: UsbStyle, rng: &mut Rng) -> Self {
        let tongue = match style {
            UsbStyle::A | UsbStyle::AStacked => *rng.choose(&[Vec3::splat(0.02), Vec3::splat(0.75), Vec3::new(0.01, 0.08, 0.5)]),
            UsbStyle::B => *rng.choose(&[Vec3::splat(0.02), Vec3::splat(0.75)]),
            _ => Vec3::splat(0.02),
        };
        Self { style, tongue, nickel: rng.chance(0.5) }
    }

    pub fn shell(&self) -> Vec3 {
        (match self.style {
            UsbStyle::A => Vec3::new(13.15, 5.7, 14.0),
            UsbStyle::AStacked => Vec3::new(13.15, 15.6, 14.0),
            UsbStyle::B => Vec3::new(12.0, 10.9, 16.3),
            UsbStyle::MicroB => Vec3::new(7.5, 2.6, 5.0),
            UsbStyle::C => Vec3::new(8.94, 3.26, 7.35),
        }) * MM
    }

    fn legs(&self) -> Vec<(Vec2, f32)> {
        let s = self.shell();
        match self.style {
            UsbStyle::A | UsbStyle::AStacked => {
                let mut v: Vec<(Vec2, f32)> =
                    [-1.0, 1.0].iter().map(|&k| (Vec2::new(k * (0.5 * s.x - 0.3 * MM), 4.0 * MM), 2.3 * MM)).collect();
                let n = if self.style == UsbStyle::AStacked { 8 } else { 4 };
                for i in 0..n {
                    let x = (i % 4) as f32 * 2.5 * MM - 3.75 * MM;
                    let z = s.z - 2.5 * MM - (i / 4) as f32 * 2.0 * MM;
                    v.push((Vec2::new(x, z), 0.95 * MM));
                }
                v
            }
            UsbStyle::B => {
                let mut v: Vec<(Vec2, f32)> = [-1.0, 1.0].iter().map(|&k| (Vec2::new(k * 6.0 * MM, 4.7 * MM), 2.3 * MM)).collect();
                for (x, z) in [(-1.25, 13.7), (1.25, 13.7), (-1.25, 11.7), (1.25, 11.7)] {
                    v.push((Vec2::new(x, z) * MM, 0.95 * MM));
                }
                v
            }
            UsbStyle::MicroB => Vec::new(),
            UsbStyle::C => {
                [(-4.32, 1.4), (4.32, 1.4), (-4.32, 5.6), (4.32, 5.6)].iter().map(|&(x, z)| (Vec2::new(x, z) * MM, 1.25 * MM)).collect()
            }
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let name = match self.style {
            UsbStyle::A => "USB type A receptacle",
            UsbStyle::AStacked => "USB type A receptacle, stacked",
            UsbStyle::B => "USB type B receptacle",
            UsbStyle::MicroB => "USB micro-B receptacle",
            UsbStyle::C => "USB type C receptacle",
        };
        let tongue = if self.tongue.z > 0.3 {
            "USB 3, blue"
        } else if self.tongue.x > 0.5 {
            "white"
        } else {
            "black"
        };
        let plating = if self.nickel { "nickel" } else { "tin" };
        let mut part = Part::new("usb_connector", format!("{name}, {tongue} insert, {plating}-plated shell"));
        let shell_m = part.material(if self.nickel { finish::nickel(rng) } else { finish::tin(rng) });
        let tongue_m = part.material(finish::textured(rng, self.tongue));
        let gold_m = part.material(gold());
        let dark_m = part.material(cavity());
        let s = self.shell();
        let t = if s.x > 10.0 * MM { 0.3 * MM } else { 0.25 * MM };
        let rect = |w: f32, h: f32, y0: f32| {
            vec![Vec2::new(-0.5 * w, y0), Vec2::new(0.5 * w, y0), Vec2::new(0.5 * w, y0 + h), Vec2::new(-0.5 * w, y0 + h)]
        };
        match self.style {
            UsbStyle::A | UsbStyle::AStacked => {
                let ports = if self.style == UsbStyle::AStacked { 2 } else { 1 };
                let (iw, ih) = (12.0 * MM, 4.5 * MM);
                let holes: Vec<Vec<Vec2>> = (0..ports).map(|k| rect(iw, ih, 0.6 * MM + k as f32 * 7.9 * MM)).collect();
                part.add(shell_m, &prism(&rect(s.x, s.y, 0.0), &holes, 0.0, s.z, 0.05 * MM));
                for k in 0..ports {
                    let y0 = 0.6 * MM + k as f32 * 7.9 * MM;
                    part.add(dark_m, &cuboid(Vec3::new(-0.5 * iw, y0, s.z - 2.0 * MM), Vec3::new(0.5 * iw, y0 + ih, s.z - 1.8 * MM)));
                    part.add(tongue_m, &cuboid(Vec3::new(-0.5 * iw, y0, s.z - 1.8 * MM), Vec3::new(0.5 * iw, y0 + ih, s.z - t)));
                    part.add(shell_m, &cuboid(Vec3::new(-0.5 * iw, y0 + 1.4 * MM, s.z - t), Vec3::new(0.5 * iw, y0 + ih, s.z)));
                    let tongue_y = y0 + ih - 1.6 * MM - 1.84 * MM;
                    part.add(
                        tongue_m,
                        &rounded_box(
                            Vec3::new(-5.5 * MM, tongue_y, 1.2 * MM),
                            Vec3::new(5.5 * MM, tongue_y + 1.84 * MM, s.z - 1.8 * MM),
                            0.15 * MM,
                        ),
                    );
                    for x in [-3.5f32, -1.0, 1.0, 3.5] {
                        part.add(
                            gold_m,
                            &cuboid(
                                Vec3::new(x * MM - 0.5 * MM, tongue_y - 0.08 * MM, 2.0 * MM),
                                Vec3::new(x * MM + 0.5 * MM, tongue_y + 0.02 * MM, s.z - 3.0 * MM),
                            ),
                        );
                    }
                    for (y, dir) in [(y0 + ih, -1.0f32), (y0, 1.0)] {
                        for x in [-3.0f32, 3.0] {
                            let tab = cuboid(Vec3::new(-0.75 * MM, 0.0, 0.0), Vec3::new(0.75 * MM, t, 2.2 * MM));
                            let at = Affine3A::from_translation(Vec3::new(x * MM, y + if dir < 0.0 { -t } else { 0.0 }, 3.0 * MM))
                                * Affine3A::from_rotation_x(dir * 0.12);
                            part.add(shell_m, &tab.transformed(at));
                            part.add(
                                dark_m,
                                &cuboid(
                                    Vec3::new(x * MM - 0.8 * MM, y - 0.6 * t, 2.8 * MM),
                                    Vec3::new(x * MM + 0.8 * MM, y + 1.05 * t, 3.1 * MM),
                                ),
                            );
                        }
                    }
                }
            }
            UsbStyle::B => {
                let opening = [
                    Vec2::new(-4.22, 1.6),
                    Vec2::new(4.22, 1.6),
                    Vec2::new(4.22, 7.98),
                    Vec2::new(2.8, 9.38),
                    Vec2::new(-2.8, 9.38),
                    Vec2::new(-4.22, 7.98),
                ]
                .map(|p| p * MM)
                .to_vec();
                part.add(shell_m, &prism(&rect(s.x, s.y, 0.0), &[crate::mesh::offset(&opening, 0.3 * MM)], 0.0, s.z, 0.05 * MM));
                let insert_m = part.material(finish::textured(rng, self.tongue));
                part.add(
                    insert_m,
                    &prism(&crate::mesh::offset(&opening, 0.31 * MM), std::slice::from_ref(&opening), 0.2 * MM, s.z - 0.3 * MM, 0.0),
                );
                part.add(dark_m, &cuboid(Vec3::new(-4.3 * MM, 1.5 * MM, s.z - 1.0 * MM), Vec3::new(4.3 * MM, 9.4 * MM, s.z - 0.8 * MM)));
                part.add(insert_m, &prism(&crate::mesh::offset(&opening, 0.31 * MM), &[], s.z - 0.8 * MM, s.z, 0.0));
                part.add(
                    tongue_m,
                    &rounded_box(Vec3::new(-2.5 * MM, 3.9 * MM, 1.5 * MM), Vec3::new(2.5 * MM, 7.2 * MM, s.z - 0.8 * MM), 0.2 * MM),
                );
                for (x, y) in [(-1.25f32, 7.2f32), (1.25, 7.2), (-1.25, 3.9), (1.25, 3.9)] {
                    part.add(
                        gold_m,
                        &cuboid(
                            Vec3::new((x - 0.4) * MM, (y - 0.06) * MM, 2.5 * MM),
                            Vec3::new((x + 0.4) * MM, (y + 0.06) * MM, s.z - 2.5 * MM),
                        ),
                    );
                }
            }
            UsbStyle::MicroB => {
                let opening = [
                    Vec2::new(-2.7, 0.35),
                    Vec2::new(2.7, 0.35),
                    Vec2::new(3.45, 1.1),
                    Vec2::new(3.45, 2.2),
                    Vec2::new(-3.45, 2.2),
                    Vec2::new(-3.45, 1.1),
                ]
                .map(|p| p * MM)
                .to_vec();
                let outer = crate::mesh::offset(&opening, t);
                part.add(shell_m, &prism(&outer, std::slice::from_ref(&opening), 0.0, s.z, 0.0));
                part.add(dark_m, &cuboid(Vec3::new(-3.4 * MM, 0.3 * MM, s.z - 0.6 * MM), Vec3::new(3.4 * MM, 2.2 * MM, s.z - 0.4 * MM)));
                part.add(tongue_m, &prism(&opening, &[], s.z - 0.4 * MM, s.z, 0.0));
                part.add(tongue_m, &cuboid(Vec3::new(-2.0 * MM, 1.3 * MM, 0.8 * MM), Vec3::new(2.0 * MM, 1.9 * MM, s.z - 0.5 * MM)));
                for i in 0..5 {
                    let x = (i as f32 - 2.0) * 0.65 * MM;
                    part.add(
                        gold_m,
                        &cuboid(Vec3::new(x - 0.15 * MM, 1.25 * MM, 1.2 * MM), Vec3::new(x + 0.15 * MM, 1.32 * MM, s.z - 1.0 * MM)),
                    );
                    part.add(
                        shell_m,
                        &cuboid(Vec3::new(x - 0.2 * MM, 0.0, s.z - 0.5 * MM), Vec3::new(x + 0.2 * MM, 0.1 * MM, s.z + 0.6 * MM)),
                    );
                }
                for k in [-1.0f32, 1.0] {
                    part.add(
                        shell_m,
                        &cuboid(Vec3::new(3.45 * MM, 0.0, 0.8 * MM), Vec3::new(4.3 * MM, 0.15 * MM, 2.6 * MM))
                            .transformed(Affine3A::from_scale(Vec3::new(k, 1.0, 1.0))),
                    );
                }
            }
            UsbStyle::C => {
                let (ow, oh) = (s.x, s.y - 0.1 * MM);
                let outer = crate::mesh::rounded_rect(Vec2::new(ow, oh), 0.499 * oh)
                    .into_iter()
                    .map(|p| p + Vec2::Y * 0.5 * s.y)
                    .collect::<Vec<_>>();
                let inner = crate::mesh::offset(&outer, -t);
                part.add(shell_m, &prism(&outer, std::slice::from_ref(&inner), 0.0, s.z, 0.04 * MM));
                part.add(dark_m, &prism(&inner, &[], s.z - 0.6 * MM, s.z - 0.4 * MM, 0.0));
                part.add(tongue_m, &prism(&inner, &[], s.z - 0.4 * MM, s.z, 0.0));
                let ty = 0.5 * s.y;
                part.add(
                    tongue_m,
                    &rounded_box(
                        Vec3::new(-3.35 * MM, ty - 0.35 * MM, 0.9 * MM),
                        Vec3::new(3.35 * MM, ty + 0.35 * MM, s.z - 0.5 * MM),
                        0.1 * MM,
                    ),
                );
                for i in 0..12 {
                    let x = (i as f32 - 5.5) * 0.5 * MM;
                    for y in [ty + 0.35 * MM, ty - 0.37 * MM] {
                        part.add(
                            gold_m,
                            &cuboid(Vec3::new(x - 0.125 * MM, y - 0.01 * MM, 1.3 * MM), Vec3::new(x + 0.125 * MM, y + 0.02 * MM, 3.8 * MM)),
                        );
                    }
                }
            }
        }
        let tin_m = part.material(finish::tin(rng));
        for (c, d) in self.legs() {
            if d > 2.0 * MM {
                part.add(
                    shell_m,
                    &cuboid(Vec3::new(c.x - 0.15 * MM, -LEAD_BELOW, c.y - 0.9 * MM), Vec3::new(c.x + 0.15 * MM, 0.5 * MM, c.y + 0.9 * MM)),
                );
            } else if self.style == UsbStyle::C && d > 1.2 * MM {
                part.add(
                    shell_m,
                    &cuboid(Vec3::new(c.x - 0.3 * MM, -LEAD_BELOW, c.y - 0.5 * MM), Vec3::new(c.x + 0.3 * MM, 0.5 * MM, c.y + 0.5 * MM)),
                );
            } else {
                part.add(
                    tin_m,
                    &cylinder(0.3 * MM, -LEAD_BELOW, 0.3 * MM, 0.1 * MM, 10)
                        .transformed(Affine3A::from_translation(Vec3::new(c.x, 0.0, c.y))),
                );
            }
        }
        part.hull(hull::cuboid(Vec3::new(-0.5 * s.x, 0.0, 0.0), Vec3::new(0.5 * s.x, s.y, s.z)));
        if !self.legs().is_empty() {
            part.hull(hull::cuboid(Vec3::new(-0.5 * s.x, -LEAD_BELOW, 0.5 * MM), Vec3::new(0.5 * s.x, 0.0, s.z - 0.5 * MM)));
        }
        part
    }
}

impl OnBoard for UsbConnector {
    fn extent(&self) -> (Vec2, Vec2) {
        let s = self.shell();
        if self.style == UsbStyle::MicroB {
            return (Vec2::new(-4.3 * MM, 0.0), Vec2::new(4.3 * MM, s.z + 0.6 * MM));
        }
        (Vec2::new(-0.5 * s.x, 0.0), Vec2::new(0.5 * s.x, s.z))
    }
    fn height(&self) -> f32 {
        self.shell().y
    }
    fn holes(&self) -> Vec<(Vec2, f32)> {
        self.legs()
    }
}

pub fn usb_connector(rng: &mut Rng) -> Part {
    UsbConnector::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct Rj45Jack {
    pub shielded: bool,
    pub tab_down: bool,
    pub leds: Option<(Vec3, Vec3)>,
    pub magnetics: bool,
}

impl Rj45Jack {
    pub fn sample(rng: &mut Rng) -> Self {
        let leds = rng.chance(0.6).then(|| {
            (
                *rng.choose(&[Vec3::new(0.1, 0.9, 0.2), Vec3::new(1.0, 0.75, 0.1)]),
                *rng.choose(&[Vec3::new(1.0, 0.75, 0.1), Vec3::new(0.1, 0.9, 0.2)]),
            )
        });
        Self { shielded: rng.chance(0.7), tab_down: rng.chance(0.6), leds, magnetics: rng.chance(0.4) }
    }

    pub fn size(&self) -> Vec3 {
        Vec3::new(15.9, 13.4, if self.magnetics { 21.3 } else { 16.0 }) * MM
    }

    pub fn plug_port(&self) -> Affine3A {
        let at = Affine3A::from_translation(Vec3::new(0.0, 2.2 * MM + 0.5 * 6.6 * MM, 0.0));
        at * if self.tab_down { Affine3A::from_rotation_x(std::f32::consts::PI) } else { Affine3A::from_rotation_y(std::f32::consts::PI) }
    }

    fn pins(&self) -> Vec<(Vec2, f32)> {
        let s = self.size();
        let mut v: Vec<(Vec2, f32)> = (0..8)
            .map(|i| (Vec2::new((i as f32 - 3.5) * 1.02 * MM, s.z - 3.0 * MM - if i % 2 == 0 { 0.0 } else { 2.54 * MM }), 0.9 * MM))
            .collect();
        v.extend([-1.0, 1.0].iter().map(|&k| (Vec2::new(k * 5.715 * MM, s.z - 9.0 * MM), 3.25 * MM)));
        if self.shielded {
            v.extend([-1.0, 1.0].iter().map(|&k| (Vec2::new(k * 7.75 * MM, 3.0 * MM), 1.6 * MM)));
        }
        v
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mut part = Part::new(
            "rj45_jack",
            format!(
                "RJ45 jack 8P8C, {}, tab {}{}{}",
                if self.shielded { "shielded" } else { "unshielded" },
                if self.tab_down { "down" } else { "up" },
                if self.leds.is_some() { ", LEDs" } else { "" },
                if self.magnetics { ", magnetics" } else { "" }
            ),
        );
        let body_m = part.material(finish::textured(rng, Vec3::splat(0.02)));
        let dark_m = part.material(cavity());
        let gold_m = part.material(gold());
        let s = self.size();
        let sh = if self.shielded { 0.25 * MM } else { 0.0 };
        let (w, h) = (s.x - 2.0 * sh, s.y - sh);
        let (ow, oh) = (11.7 * MM, 6.6 * MM);
        let y_open = 2.2 * MM;
        let (slot_w, slot_h) = (6.2 * MM, 1.7 * MM);
        let opening = if self.tab_down {
            vec![
                Vec2::new(-0.5 * slot_w, y_open - slot_h),
                Vec2::new(0.5 * slot_w, y_open - slot_h),
                Vec2::new(0.5 * slot_w, y_open),
                Vec2::new(0.5 * ow, y_open),
                Vec2::new(0.5 * ow, y_open + oh),
                Vec2::new(-0.5 * ow, y_open + oh),
                Vec2::new(-0.5 * ow, y_open),
                Vec2::new(-0.5 * slot_w, y_open),
            ]
        } else {
            let top = y_open + oh;
            vec![
                Vec2::new(-0.5 * ow, y_open),
                Vec2::new(0.5 * ow, y_open),
                Vec2::new(0.5 * ow, top),
                Vec2::new(0.5 * slot_w, top),
                Vec2::new(0.5 * slot_w, top + slot_h),
                Vec2::new(-0.5 * slot_w, top + slot_h),
                Vec2::new(-0.5 * slot_w, top),
                Vec2::new(-0.5 * ow, top),
            ]
        };
        let outer = vec![Vec2::new(-0.5 * w, 0.0), Vec2::new(0.5 * w, 0.0), Vec2::new(0.5 * w, h), Vec2::new(-0.5 * w, h)];
        let depth = 13.0 * MM;
        let holes: Vec<Vec<Vec2>> = vec![opening.clone()];
        part.add(body_m, &prism(&outer, &holes, 0.0, depth, 0.1 * MM));
        part.add(body_m, &cuboid(Vec3::new(-0.5 * w, 0.0, depth), Vec3::new(0.5 * w, h, s.z - sh)));
        part.add(dark_m, &prism(&opening, &[], depth - 0.2 * MM, depth + 0.05 * MM, 0.0));
        let contact_top = if self.tab_down { y_open + oh } else { y_open };
        let dir = if self.tab_down { -1.0 } else { 1.0 };
        for i in 0..8 {
            let x = (i as f32 - 3.5) * 1.02 * MM;
            let path = [
                Vec3::new(x, contact_top, depth - 0.3 * MM),
                Vec3::new(x, contact_top + dir * 2.3 * MM, depth - 6.0 * MM),
                Vec3::new(x, contact_top + dir * 1.2 * MM, depth - 8.5 * MM),
            ];
            part.add(gold_m, &sweep(&path, &circle(0.2 * MM, 6), false, true, Vec3::X));
        }
        if let Some((a, b)) = self.leds {
            let y = if self.tab_down { 0.8 * MM } else { h - 2.6 * MM };
            for (x, color) in [(-0.5 * w + 1.3 * MM, a), (0.5 * w - 3.3 * MM, b)] {
                let lens = part.material(Material::glass(1.5).tint(color.lerp(Vec3::ONE, 0.3)).roughness(0.35));
                part.add(lens, &cuboid(Vec3::new(x, y, -0.05 * MM), Vec3::new(x + 2.0 * MM, y + 1.8 * MM, 1.5 * MM)));
            }
        }
        let tin_m = part.material(finish::tin(rng));
        if self.shielded {
            let shield_m = part.material(if rng.chance(0.5) { finish::nickel(rng) } else { finish::tin(rng) });
            let path = [
                Vec2::new(-0.5 * s.x + 0.5 * sh, 0.6 * MM),
                Vec2::new(-0.5 * s.x + 0.5 * sh, s.y - 0.5 * sh),
                Vec2::new(0.5 * s.x - 0.5 * sh, s.y - 0.5 * sh),
                Vec2::new(0.5 * s.x - 0.5 * sh, 0.6 * MM),
            ];
            let u = crate::mesh::strip(&path, sh);
            part.add(shield_m, &prism(&u, &[], 0.0, s.z, 0.0));
            part.add(shield_m, &cuboid(Vec3::new(-0.5 * s.x, 0.6 * MM, s.z - sh), Vec3::new(0.5 * s.x, s.y, s.z)));
            for x in [-4.0f32, 0.0, 4.0] {
                part.add(
                    shield_m,
                    &cuboid(Vec3::new((x - 0.6) * MM, 0.0, 0.0), Vec3::new((x + 0.6) * MM, sh, 3.0 * MM))
                        .transformed(Affine3A::from_translation(Vec3::new(0.0, s.y, 1.5 * MM)) * Affine3A::from_rotation_x(-0.1)),
                );
            }
            for k in [-1.0f32, 1.0] {
                part.add(
                    shield_m,
                    &cuboid(Vec3::new(-sh, 4.0 * MM, 0.0), Vec3::new(0.0, 6.0 * MM, 3.0 * MM)).transformed(
                        Affine3A::from_scale(Vec3::new(k, 1.0, 1.0))
                            * Affine3A::from_translation(Vec3::new(0.5 * s.x, 0.0, 1.5 * MM))
                            * Affine3A::from_rotation_y(0.07),
                    ),
                );
            }
        }
        for (c, d) in self.pins() {
            if d > 3.0 * MM {
                part.add(
                    body_m,
                    &cylinder(0.5 * d - 0.05 * MM, -3.2 * MM, 0.05 * MM, 0.4 * MM, 20)
                        .transformed(Affine3A::from_translation(Vec3::new(c.x, 0.0, c.y))),
                );
            } else if d > 1.2 * MM {
                part.add(
                    tin_m,
                    &cuboid(Vec3::new(c.x - 0.15 * MM, -LEAD_BELOW, c.y - 0.6 * MM), Vec3::new(c.x + 0.15 * MM, 0.7 * MM, c.y + 0.6 * MM)),
                );
            } else {
                part.add(
                    tin_m,
                    &cylinder(0.25 * MM, -LEAD_BELOW, 0.2 * MM, 0.08 * MM, 8)
                        .transformed(Affine3A::from_translation(Vec3::new(c.x, 0.0, c.y))),
                );
            }
        }
        part.hull(hull::cuboid(Vec3::new(-0.5 * s.x, 0.0, 0.0), s * Vec3::new(0.5, 1.0, 1.0)));
        part.hull(hull::cuboid(Vec3::new(-0.5 * s.x, -LEAD_BELOW, 2.0 * MM), Vec3::new(0.5 * s.x, 0.0, s.z - 1.0 * MM)));
        part
    }
}

impl OnBoard for Rj45Jack {
    fn extent(&self) -> (Vec2, Vec2) {
        let s = self.size();
        (Vec2::new(-0.5 * s.x, 0.0), Vec2::new(0.5 * s.x, s.z))
    }
    fn height(&self) -> f32 {
        self.size().y
    }
    fn holes(&self) -> Vec<(Vec2, f32)> {
        self.pins()
    }
}

pub fn rj45_jack(rng: &mut Rng) -> Part {
    Rj45Jack::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TerminalStyle {
    Screw,
    Spring,
    Header,
    Plug,
    Barrier,
}

#[derive(Clone, Debug)]
pub struct PcbTerminal {
    pub style: TerminalStyle,
    pub pitch: f32,
    pub poles: u32,
    pub color: Vec3,
}

impl PcbTerminal {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::new(
            *rng.choose(&[
                TerminalStyle::Screw,
                TerminalStyle::Screw,
                TerminalStyle::Spring,
                TerminalStyle::Header,
                TerminalStyle::Plug,
                TerminalStyle::Barrier,
            ]),
            rng,
        )
    }

    pub fn new(style: TerminalStyle, rng: &mut Rng) -> Self {
        let pitch = *rng.choose(&[5.08, 5.08, 5.0, 3.81, 3.5]) * MM;
        let color = *rng.choose(&[
            Vec3::new(0.03, 0.25, 0.08),
            Vec3::new(0.03, 0.25, 0.08),
            ral::BLUE,
            Vec3::splat(0.3),
            Vec3::splat(0.02),
            Vec3::new(0.7, 0.2, 0.02),
        ]);
        if style == TerminalStyle::Barrier {
            return Self::barrier(rng.count(&(3..10)), rng);
        }
        Self { style, pitch, poles: rng.count(&(2..9)), color }
    }

    pub fn barrier(poles: u32, rng: &mut Rng) -> Self {
        Self { style: TerminalStyle::Barrier, pitch: *rng.choose(&[7.62, 8.25, 9.5, 9.5]) * MM, poles, color: Vec3::splat(0.02) }
    }

    pub fn mating(&self) -> Self {
        let style = match self.style {
            TerminalStyle::Header => TerminalStyle::Plug,
            TerminalStyle::Plug => TerminalStyle::Header,
            s => s,
        };
        Self { style, ..self.clone() }
    }

    fn k(&self) -> f32 {
        if self.pitch > 4.5 * MM { 1.0 } else { 0.78 }
    }

    fn dims(&self) -> (f32, f32) {
        let k = self.k();
        match self.style {
            TerminalStyle::Screw => (8.0 * MM * k, 10.0 * MM * k),
            TerminalStyle::Spring => (11.0 * MM * k, 12.5 * MM * k),
            TerminalStyle::Header | TerminalStyle::Plug => (12.0 * MM * k, 11.0 * MM * k),
            TerminalStyle::Barrier => (12.5 * MM, 14.0 * MM),
        }
    }

    fn pin_centers(&self) -> Vec<Vec2> {
        let z = match self.style {
            TerminalStyle::Header | TerminalStyle::Plug => 3.0 * MM * self.k(),
            TerminalStyle::Barrier => 3.5 * MM,
            _ => 0.0,
        };
        (0..self.poles).map(|i| Vec2::new((i as f32 - 0.5 * (self.poles as f32 - 1.0)) * self.pitch, z)).collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let what = match self.style {
            TerminalStyle::Screw => "PCB screw terminal",
            TerminalStyle::Spring => "PCB push-in terminal",
            TerminalStyle::Header => "Pluggable terminal header",
            TerminalStyle::Plug => "Pluggable terminal plug",
            TerminalStyle::Barrier => "Barrier terminal strip",
        };
        let mut part = Part::new("pcb_terminal", format!("{what} {}-pole, {} mm", self.poles, metric::mm(self.pitch, 2)));
        let body_m = part.material(finish::textured(rng, self.color));
        let dark_m = part.material(cavity());
        let tin_m = part.material(finish::tin(rng));
        let k = self.k();
        let p = self.pitch;
        let l = self.poles as f32 * p;
        let (d, h) = self.dims();
        let wall = 0.75 * MM * k;
        let mut body = Shape::new();
        let mut dark = Shape::new();
        match self.style {
            TerminalStyle::Barrier => {
                let seat = 6.0 * MM;
                let bw = 1.2 * MM;
                let screw_m = part.material(finish::nickel(rng));
                let washer = cuboid(Vec3::new(-2.9 * MM, 0.0, -2.9 * MM), Vec3::new(2.9 * MM, 0.5 * MM, 2.9 * MM));
                body.append(&cuboid(Vec3::new(-0.5 * l, 0.0, -0.5 * d), Vec3::new(0.5 * l, seat, 0.5 * d)));
                body.append(&cuboid(Vec3::new(-0.5 * l, 0.0, 0.5 * d - 2.0 * MM), Vec3::new(0.5 * l, seat + 3.0 * MM, 0.5 * d)));
                let barrier = extrude_x(
                    &[
                        Vec2::new(-0.5 * d, 0.0),
                        Vec2::new(0.5 * d, 0.0),
                        Vec2::new(0.5 * d, h),
                        Vec2::new(-0.5 * d + 2.0 * MM, h),
                        Vec2::new(-0.5 * d, h - 3.0 * MM),
                    ],
                    &[],
                    -0.5 * bw,
                    0.5 * bw,
                    0.2 * MM,
                );
                for i in 0..=self.poles {
                    body.append_at(&barrier, Affine3A::from_translation(Vec3::X * ((i as f32 - 0.5 * self.poles as f32) * p)));
                }
                for c in self.pin_centers() {
                    let at = Affine3A::from_translation(Vec3::new(c.x, seat, -0.5 * MM));
                    part.add(
                        tin_m,
                        &cuboid(Vec3::new(-0.5 * p + bw, -0.2 * MM, -0.5 * d + 0.5 * MM), Vec3::new(0.5 * p - bw, 0.02 * MM, 3.0 * MM))
                            .transformed(at),
                    );
                    part.add(tin_m, &washer.clone().transformed(at * Affine3A::from_translation(Vec3::Y * 1.2 * MM)));
                    part.add(
                        screw_m,
                        &slotted_head(2.9 * MM, 2.0 * MM, true).transformed(at * Affine3A::from_translation(Vec3::Y * 1.7 * MM)),
                    );
                    part.add(tin_m, &cylinder(1.75 * MM, 0.0, 1.7 * MM, 0.0, 16).transformed(at));
                    let pin = cuboid(Vec3::new(-0.5 * MM, -LEAD_BELOW, -0.4 * MM), Vec3::new(0.5 * MM, 0.5 * MM, 0.4 * MM));
                    part.add(tin_m, &pin.transformed(Affine3A::from_translation(Vec3::new(c.x, 0.0, c.y))));
                }
                part.hull(hull::cuboid(Vec3::new(-0.5 * l - 0.5 * bw, 0.0, -0.5 * d), Vec3::new(0.5 * l + 0.5 * bw, h, 0.5 * d)));
                part.hull(hull::cuboid(
                    Vec3::new(-0.5 * l, -LEAD_BELOW, c_z(self) - 0.5 * MM),
                    Vec3::new(0.5 * l, 0.0, c_z(self) + 0.5 * MM),
                ));
            }
            TerminalStyle::Screw | TerminalStyle::Spring | TerminalStyle::Plug => {
                let spring = self.style == TerminalStyle::Spring;
                let (z0, y0) = if self.style == TerminalStyle::Plug { (-0.5 * d - 0.5 * MM, 1.2 * MM * k) } else { (-0.5 * d, 0.0) };
                let (z1, y1) =
                    if self.style == TerminalStyle::Plug { (0.5 * d - 2.6 * MM * k, y0 + h - 1.2 * MM * k) } else { (0.5 * d, h) };
                let front_top = y0 + 0.62 * (y1 - y0);
                let full = [
                    Vec2::new(z0, y0),
                    Vec2::new(z1, y0),
                    Vec2::new(z1, y1),
                    Vec2::new(z0 + 0.45 * (z1 - z0), y1),
                    Vec2::new(z0, front_top),
                ];
                let entry = (y0 + 1.2 * MM * k, y0 + 4.4 * MM * k);
                let well = (z0 + 0.5 * (z1 - z0) - 1.7 * MM * k, z0 + 0.5 * (z1 - z0) + 1.7 * MM * k);
                let screw_y = y1 - 2.2 * MM * k;
                let notched = [
                    Vec2::new(z0, y0),
                    Vec2::new(z1, y0),
                    Vec2::new(z1, y1),
                    Vec2::new(well.1, y1),
                    Vec2::new(well.1, screw_y),
                    Vec2::new(well.0, screw_y),
                    Vec2::new(well.0, front_top + (y1 - front_top) * ((well.0 - z0) / (0.45 * (z1 - z0))).min(1.0)),
                    Vec2::new(z0, front_top),
                    Vec2::new(z0, entry.1),
                    Vec2::new(z0 + 3.5 * MM * k, entry.1),
                    Vec2::new(z0 + 3.5 * MM * k, entry.0),
                    Vec2::new(z0, entry.0),
                ];
                let screw_m = part.material(finish::nickel(rng));
                let button_m = part.material(finish::textured(rng, if self.color.x > 0.5 { Vec3::splat(0.75) } else { ral::ORANGE }));
                for i in 0..self.poles {
                    let x = (i as f32 - 0.5 * (self.poles as f32 - 1.0)) * p;
                    body.append(&extrude_x(&full, &[], x - 0.5 * p, x - 0.5 * p + wall, 0.1 * MM));
                    body.append(&extrude_x(&notched, &[], x - 0.5 * p + wall - 0.01 * MM, x + 0.5 * p - wall + 0.01 * MM, 0.0));
                    body.append(&extrude_x(&full, &[], x + 0.5 * p - wall, x + 0.5 * p, 0.1 * MM));
                    dark.append(&cuboid(
                        Vec3::new(x - 0.5 * p + wall, entry.0, z0 + 3.4 * MM * k),
                        Vec3::new(x + 0.5 * p - wall, entry.1, z0 + 3.6 * MM * k),
                    ));
                    part.add(
                        tin_m,
                        &cuboid(
                            Vec3::new(x - 0.5 * p + wall + 0.1 * MM, entry.0 - 0.3 * MM, z0 + 1.0 * MM),
                            Vec3::new(x + 0.5 * p - wall - 0.1 * MM, entry.0, z0 + 3.4 * MM * k),
                        ),
                    );
                    let well_center = 0.5 * (well.0 + well.1);
                    if spring {
                        part.add(
                            button_m,
                            &rounded_box(
                                Vec3::new(x - 0.5 * p + wall + 0.15 * MM, screw_y, well.0 + 0.2 * MM),
                                Vec3::new(x + 0.5 * p - wall - 0.15 * MM, y1 + 0.6 * MM, well.1 - 0.2 * MM),
                                0.3 * MM,
                            ),
                        );
                    } else {
                        part.add(
                            screw_m,
                            &slotted_head(1.5 * MM * k, 1.0 * MM * k, true).transformed(Affine3A::from_translation(Vec3::new(
                                x,
                                screw_y,
                                well_center,
                            ))),
                        );
                        dark.append(&cuboid(
                            Vec3::new(x - 0.5 * p + wall, screw_y - 0.3 * MM, well.0),
                            Vec3::new(x + 0.5 * p - wall, screw_y - 0.05 * MM, well.1),
                        ));
                    }
                }
                if self.style != TerminalStyle::Plug {
                    let one = cuboid(Vec3::new(-0.5 * MM * k, -LEAD_BELOW, -0.4 * MM), Vec3::new(0.5 * MM * k, 0.5 * MM, 0.4 * MM));
                    for c in self.pin_centers() {
                        part.add(tin_m, &one.clone().transformed(Affine3A::from_translation(Vec3::new(c.x, 0.0, c.y))));
                    }
                    part.hull(hull::cuboid(Vec3::new(-0.5 * l, -LEAD_BELOW, -0.5 * MM), Vec3::new(0.5 * l, 0.0, 0.5 * MM)));
                }
                part.hull(hull::cuboid(Vec3::new(-0.5 * l, y0, z0), Vec3::new(0.5 * l, y1, z1)));
            }
            TerminalStyle::Header => {
                let (z0, z1) = (-0.5 * d, 0.5 * d);
                let back = z1 - 2.6 * MM * k;
                let floor = 1.2 * MM * k;
                let ends = 0.9 * MM * k;
                body.append(&cuboid(Vec3::new(-0.5 * l - ends, 0.0, z0), Vec3::new(0.5 * l + ends, floor, z1)));
                body.append(&cuboid(Vec3::new(-0.5 * l - ends, floor, back), Vec3::new(0.5 * l + ends, h, z1)));
                for s in [-1.0f32, 1.0] {
                    body.append_at(
                        &cuboid(Vec3::new(0.5 * l, floor, z0), Vec3::new(0.5 * l + ends, h, back)),
                        Affine3A::from_scale(Vec3::new(s, 1.0, 1.0)),
                    );
                }
                let pin_m = part.material(finish::tin(rng));
                let a = 1.0 * MM * k;
                let y = floor + 3.0 * MM * k;
                let section = [
                    Vec2::new(-0.5 * a, -0.5 * a),
                    Vec2::new(0.5 * a, -0.5 * a),
                    Vec2::new(0.5 * a, 0.5 * a),
                    Vec2::new(-0.5 * a, 0.5 * a),
                ];
                for c in self.pin_centers() {
                    let r = 0.8 * MM;
                    let mut path = vec![Vec3::new(c.x, y, z0 + 2.5 * MM * k)];
                    for k in 0..=5 {
                        let t = FRAC_PI_2 * k as f32 / 5.0;
                        path.push(Vec3::new(c.x, y - r + r * t.cos(), c.y - r + r * t.sin()));
                    }
                    path.push(Vec3::new(c.x, -LEAD_BELOW + 0.3 * MM, c.y));
                    part.add(pin_m, &sweep(&path, &section, false, true, Vec3::X));
                }
                part.hull(hull::cuboid(Vec3::new(-0.5 * l - ends, 0.0, z0), Vec3::new(0.5 * l + ends, floor, z1)));
                part.hull(hull::cuboid(Vec3::new(-0.5 * l - ends, floor, back), Vec3::new(0.5 * l + ends, h, z1)));
                part.hull(hull::cuboid(
                    Vec3::new(-0.5 * l, -LEAD_BELOW, c_z(self) - 0.5 * MM),
                    Vec3::new(0.5 * l, 0.0, c_z(self) + 0.5 * MM),
                ));
            }
        }
        part.add(body_m, &body);
        if !dark.is_empty() {
            part.add(dark_m, &dark);
        }
        part
    }
}

fn c_z(t: &PcbTerminal) -> f32 {
    t.pin_centers()[0].y
}

impl OnBoard for PcbTerminal {
    fn extent(&self) -> (Vec2, Vec2) {
        let (d, _) = self.dims();
        let l = self.poles as f32 * self.pitch;
        match self.style {
            TerminalStyle::Header => {
                (Vec2::new(-0.5 * l - 0.9 * MM * self.k(), -0.5 * d), Vec2::new(0.5 * l + 0.9 * MM * self.k(), 0.5 * d))
            }
            TerminalStyle::Plug => (Vec2::new(-0.5 * l, -0.5 * d - 0.5 * MM), Vec2::new(0.5 * l, 0.5 * d - 2.6 * MM * self.k())),
            TerminalStyle::Barrier => (Vec2::new(-0.5 * l - 0.6 * MM, -0.5 * d), Vec2::new(0.5 * l + 0.6 * MM, 0.5 * d)),
            _ => (Vec2::new(-0.5 * l, -0.5 * d), Vec2::new(0.5 * l, 0.5 * d)),
        }
    }
    fn height(&self) -> f32 {
        self.dims().1 + if self.style == TerminalStyle::Spring { 0.6 * MM } else { 0.0 }
    }
    fn holes(&self) -> Vec<(Vec2, f32)> {
        if self.style == TerminalStyle::Plug {
            return Vec::new();
        }
        self.pin_centers().into_iter().map(|c| (c, 1.5 * MM)).collect()
    }
}

pub fn pcb_terminal(rng: &mut Rng) -> Part {
    PcbTerminal::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct DipSocket {
    pub pins: u32,
    pub row: f32,
    pub turned: bool,
}

impl DipSocket {
    pub fn sample(rng: &mut Rng) -> Self {
        let pins = *rng.choose(&[8, 14, 16, 18, 20, 24, 28, 40]);
        let row = if pins >= 28 || (pins == 24 && rng.chance(0.5)) { 15.24 } else { 7.62 } * MM;
        Self { pins, row, turned: rng.chance(0.4) }
    }

    pub fn for_dip(pins: u32, row: f32, turned: bool) -> Self {
        Self { pins, row, turned }
    }

    fn height(&self) -> f32 {
        if self.turned { 3.0 * MM } else { 4.2 * MM }
    }

    pub fn seat(&self) -> Vec3 {
        Vec3::Y * self.height()
    }

    fn pin_centers(&self) -> Vec<Vec2> {
        let n = self.pins / 2;
        let x = |k: u32| (k as f32 - 0.5 * (n as f32 - 1.0)) * 2.54 * MM;
        (0..n).flat_map(|k| [Vec2::new(x(k), -0.5 * self.row), Vec2::new(x(k), 0.5 * self.row)]).collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mut part = Part::new(
            "dip_socket",
            format!(
                "DIP socket {}-pin, {} mil, {}",
                self.pins,
                (self.row / (0.0254 * MM)).round(),
                if self.turned { "turned pins" } else { "dual wipe" }
            ),
        );
        let body_m = part.material(finish::textured(rng, Vec3::splat(0.02)));
        let dark_m = part.material(cavity());
        let tin_m = part.material(finish::tin(rng));
        let contact_m = part.material(if self.turned { gold() } else { finish::tin(rng) });
        let n = self.pins / 2;
        let l = n as f32 * 2.54 * MM + 0.6 * MM;
        let h = self.height();
        let rail = 2.5 * MM;
        let centers = self.pin_centers();
        let hz = 0.5 * self.row + 0.5 * rail;
        let mut holes: Vec<Vec<Vec2>> = Vec::new();
        for c in &centers {
            let o: Vec<Vec2> =
                if self.turned { circle(0.8 * MM, 16) } else { crate::mesh::rounded_rect(Vec2::new(0.9 * MM, 1.4 * MM), 0.1 * MM) };
            holes.push(o.into_iter().map(|q| q + *c).collect());
        }
        let bar = 1.4 * MM;
        let window_x = 0.5 * l - bar;
        let window_z = 0.5 * self.row - 0.5 * rail;
        let notch = 0.6 * MM;
        let outline = vec![
            Vec2::new(-0.5 * l, -hz),
            Vec2::new(0.5 * l, -hz),
            Vec2::new(0.5 * l, hz),
            Vec2::new(-0.5 * l, hz),
            Vec2::new(-0.5 * l, notch),
            Vec2::new(-0.5 * l + notch, 0.0),
            Vec2::new(-0.5 * l, -notch),
        ];
        let mut windows = Vec::new();
        if n >= 10 {
            for s in [-1.0f32, 1.0] {
                let (a, b) = (if s < 0.0 { -window_x } else { 0.6 * MM }, if s < 0.0 { -0.6 * MM } else { window_x });
                windows.push(vec![Vec2::new(a, -window_z), Vec2::new(b, -window_z), Vec2::new(b, window_z), Vec2::new(a, window_z)]);
            }
        } else {
            windows.push(vec![
                Vec2::new(-window_x, -window_z),
                Vec2::new(window_x, -window_z),
                Vec2::new(window_x, window_z),
                Vec2::new(-window_x, window_z),
            ]);
        }
        let all: Vec<Vec<Vec2>> = holes.iter().cloned().chain(windows.iter().cloned()).collect();
        part.add(body_m, &plate_xz(&outline, &all, 0.4 * MM, h, 0.1 * MM));
        for s in [-1.0f32, 1.0] {
            part.add(
                body_m,
                &cuboid(
                    Vec3::new(-0.5 * l + 0.3 * MM, 0.0, s * 0.5 * self.row - 0.5 * MM),
                    Vec3::new(0.5 * l - 0.3 * MM, 0.45 * MM, s * 0.5 * self.row + 0.5 * MM),
                ),
            );
        }
        let mut contacts = Shape::new();
        let mut tails = Shape::new();
        for c in &centers {
            let at = Affine3A::from_translation(Vec3::new(c.x, 0.0, c.y));
            if self.turned {
                contacts.append_at(&tube(0.35 * MM, 0.8 * MM, 0.2 * MM, h - 0.05 * MM, 0.1 * MM, 16), at);
                part.add(dark_m, &cylinder(0.36 * MM, h - 2.0 * MM, h - 1.0 * MM, 0.0, 12).transformed(at));
                tails.append_at(&cylinder(0.25 * MM, -LEAD_BELOW, 0.3 * MM, 0.1 * MM, 10), at);
            } else {
                for s in [-1.0f32, 1.0] {
                    contacts.append_at(
                        &cuboid(
                            Vec3::new(-0.35 * MM, 0.8 * MM, s * 0.25 * MM - 0.08 * MM),
                            Vec3::new(0.35 * MM, h - 0.6 * MM, s * 0.25 * MM + 0.08 * MM),
                        ),
                        at,
                    );
                }
                part.add(
                    dark_m,
                    &cuboid(Vec3::new(-0.45 * MM, 0.6 * MM, -0.7 * MM), Vec3::new(0.45 * MM, 0.8 * MM, 0.7 * MM)).transformed(at),
                );
                tails.append_at(&cuboid(Vec3::new(-0.25 * MM, -LEAD_BELOW, -0.13 * MM), Vec3::new(0.25 * MM, 0.6 * MM, 0.13 * MM)), at);
            }
        }
        part.add(contact_m, &contacts);
        part.add(tin_m, &tails);
        for s in [-1.0f32, 1.0] {
            part.hull(hull::cuboid(
                Vec3::new(-0.5 * l, 0.0, s * 0.5 * self.row - 0.5 * rail),
                Vec3::new(0.5 * l, h, s * 0.5 * self.row + 0.5 * rail),
            ));
        }
        part.hull(hull::cuboid(
            Vec3::new(-0.5 * l, -LEAD_BELOW, -0.5 * self.row - 0.5 * MM),
            Vec3::new(0.5 * l, 0.0, 0.5 * self.row + 0.5 * MM),
        ));
        part
    }
}

impl OnBoard for DipSocket {
    fn extent(&self) -> (Vec2, Vec2) {
        let h = Vec2::new(0.5 * (self.pins / 2) as f32 * 2.54 * MM + 0.3 * MM, 0.5 * self.row + 1.25 * MM);
        (-h, h)
    }
    fn height(&self) -> f32 {
        DipSocket::height(self)
    }
    fn holes(&self) -> Vec<(Vec2, f32)> {
        self.pin_centers().into_iter().map(|c| (c, 0.8 * MM)).collect()
    }
}

pub fn dip_socket(rng: &mut Rng) -> Part {
    DipSocket::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DSubSize {
    pub name: &'static str,
    pub positions: u32,
    pub rows: u32,
    pub d_top: f32,
    pub d_height: f32,
    pub flange: f32,
    pub holes: f32,
    pub pitch: f32,
    pub row: f32,
}

#[allow(clippy::too_many_arguments)]
const fn dsub(name: &'static str, positions: u32, rows: u32, d_top: f32, flange: f32, holes: f32, pitch: f32, row: f32) -> DSubSize {
    DSubSize { name, positions, rows, d_top, d_height: 7.9, flange, holes, pitch, row }
}

pub const DSUB_SIZES: [DSubSize; 5] = [
    dsub("DE-9", 9, 2, 16.92, 30.81, 24.99, 2.77, 2.84),
    dsub("DA-15", 15, 2, 25.25, 39.14, 33.32, 2.77, 2.84),
    dsub("DB-25", 25, 2, 38.96, 53.04, 47.04, 2.77, 2.84),
    dsub("DC-37", 37, 2, 55.42, 69.32, 63.50, 2.77, 2.84),
    dsub("DD-44 HD", 44, 3, 38.96, 53.04, 47.04, 2.41, 1.98),
];

#[derive(Clone, Debug)]
pub struct DSub {
    pub size: DSubSize,
    pub male: bool,
    pub hood: bool,
    pub color: Vec3,
}

impl DSub {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::new(DSUB_SIZES[[0, 0, 1, 2, 2, 3, 4][rng.below(7)]], rng.chance(0.5), rng.chance(0.4), rng)
    }

    pub fn new(size: DSubSize, male: bool, hood: bool, rng: &mut Rng) -> Self {
        let color =
            if hood { *rng.choose(&[Vec3::splat(0.03), Vec3::splat(0.35), Vec3::new(0.55, 0.55, 0.52)]) } else { Vec3::splat(0.02) };
        Self { size, male, hood, color }
    }

    pub fn contacts(&self) -> Vec<Vec2> {
        let s = &self.size;
        let mut out = Vec::new();
        let per = if s.rows == 3 { [15, 15, 14] } else { [s.positions.div_ceil(2), s.positions / 2, 0] };
        for r in 0..s.rows as usize {
            let offset = if s.rows == 3 { [0.0, 0.5, 0.0][r] } else { 0.5 * r as f32 };
            for k in 0..per[r] {
                let x = (k as f32 - 0.5 * (per[0] as f32 - 1.0) + offset) * s.pitch;
                let y = (0.5 * (s.rows as f32 - 1.0) - r as f32) * s.row;
                out.push(Vec2::new(x, y) * MM);
            }
        }
        out
    }

    fn d_outline(&self, grow: f32) -> Vec<Vec2> {
        let s = &self.size;
        let h = 0.5 * s.d_height * MM + grow;
        let top = 0.5 * s.d_top * MM + grow;
        let bottom = top - 2.0 * h * 10f32.to_radians().tan();
        crate::mesh::rounded(
            &[Vec2::new(-bottom, -h), Vec2::new(bottom, -h), Vec2::new(top, h), Vec2::new(-top, h)],
            &[crate::mesh::Corner::Fillet(1.0 * MM); 4],
            true,
        )
    }

    pub fn axis(&self) -> f32 {
        6.5 * MM
    }

    fn hood_length(&self) -> f32 {
        (self.size.flange * 0.55 + 12.0) * MM
    }

    pub fn cable_exit(&self) -> Option<CableExit> {
        self.hood.then(|| CableExit::new(Vec3::new(0.0, self.axis(), 6.8 * MM + self.hood_length()), Vec3::Z, 7.0 * MM))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let s = self.size;
        let mut part = Part::new(
            "dsub_connector",
            format!(
                "D-sub {} {}, {}",
                s.name,
                if self.male { "male" } else { "female" },
                if self.hood { "cable plug with hood" } else { "PCB right angle" }
            ),
        );
        let shell_m = part.material(if rng.chance(0.6) { finish::tin(rng) } else { finish::nickel(rng) });
        let ins_m = part.material(finish::textured(rng, Vec3::splat(0.02)));
        let gold_m = part.material(gold());
        let dark_m = part.material(cavity());
        let y = self.axis();
        let depth = 6.0 * MM;
        let at = Affine3A::from_translation(Vec3::Y * y);
        let (outer, inner) = if self.male {
            (self.d_outline(0.0), self.d_outline(-0.3 * MM))
        } else {
            (self.d_outline(-0.6 * MM), self.d_outline(-0.9 * MM))
        };
        part.add(shell_m, &prism(&outer, std::slice::from_ref(&inner), 0.0, depth, 0.1 * MM).transformed(at));
        let fh = 12.55 * MM;
        let flange = crate::mesh::rounded_rect(Vec2::new(s.flange * MM, fh), 0.8 * MM);
        let mut cuts: Vec<Vec<Vec2>> = [-0.5f32, 0.5].iter().map(|&k| circle_at(Vec2::new(k * s.holes * MM, 0.0), 1.55 * MM, 16)).collect();
        cuts.push(self.d_outline(-0.2 * MM));
        part.add(shell_m, &prism(&flange, &cuts, depth, depth + 0.8 * MM, 0.0).transformed(at));
        let face = if self.male { 4.0 * MM } else { 0.3 * MM };
        part.add(ins_m, &prism(&inner, &[], face, depth + 0.5 * MM, 0.0).transformed(at));
        for c in self.contacts() {
            let p = at * Affine3A::from_translation(Vec3::new(c.x, c.y, 0.0)) * Affine3A::from_rotation_x(-FRAC_PI_2);
            if self.male {
                part.add(gold_m, &cylinder(0.5 * MM, -face, -1.2 * MM, 0.2 * MM, 12).transformed(p));
            } else {
                part.add(dark_m, &cylinder(0.55 * MM, -0.32 * MM, -0.28 * MM, 0.0, 12).transformed(p));
            }
        }
        let back = depth + 0.8 * MM;
        if self.hood {
            let hood_m = part.material(finish::textured(rng, self.color));
            let len = self.hood_length();
            let w = s.flange * MM - 2.0 * MM;
            part.add(
                hood_m,
                &crate::mesh::loft(&[
                    rect_section(Vec2::new(w, fh), 1.0 * MM, back, y),
                    rect_section(Vec2::new(w, fh + 1.5 * MM), 2.0 * MM, back + 0.3 * len, y),
                    rect_section(Vec2::new(0.6 * w, fh), 3.0 * MM, back + 0.8 * len, y),
                    rect_section(Vec2::new(14.0 * MM, 11.0 * MM), 4.0 * MM, back + len, y),
                ]),
            );
            let screw_m = part.material(finish::nickel(rng));
            for k in [-0.5f32, 0.5] {
                let p = Affine3A::from_translation(Vec3::new(k * s.holes * MM, y, back)) * Affine3A::from_rotation_x(FRAC_PI_2);
                part.add(screw_m, &cylinder(1.3 * MM, -MM, 0.0, 0.0, 12).transformed(p));
                part.add(screw_m, &crate::families::electrical::knurled_ring(0.0, 3.0 * MM, 0.0, 9.0 * MM, 30, 0.4 * MM).transformed(p));
            }
            part.hull(hull::cuboid(
                Vec3::new(-0.5 * s.flange * MM, y - 0.5 * fh - 0.75 * MM, 0.0),
                Vec3::new(0.5 * s.flange * MM, y + 0.5 * fh + 0.75 * MM, back + len),
            ));
        } else {
            let body_d = 9.0 * MM;
            let w = s.flange * MM - 8.0 * MM;
            part.add(
                ins_m,
                &rounded_box(Vec3::new(-0.5 * w, 0.0, back), Vec3::new(0.5 * w, y + 0.5 * fh - 1.0 * MM, back + body_d), 0.5 * MM),
            );
            part.add(shell_m, &cuboid(Vec3::new(-0.5 * s.flange * MM, 0.0, back), Vec3::new(0.5 * s.flange * MM, 1.0 * MM, back + body_d)));
            let jack_m = part.material(finish::nickel(rng));
            for k in [-0.5f32, 0.5] {
                let x = k * s.holes * MM;
                let p = Affine3A::from_translation(Vec3::new(x, y, 0.0)) * Affine3A::from_rotation_x(FRAC_PI_2);
                part.add(
                    jack_m,
                    &crate::families::electrical::hex_ring(4.8 * MM, -depth + 1.0 * MM, depth + 0.8 * MM, 1.4 * MM, 0.0).transformed(p),
                );
                part.add(
                    shell_m,
                    &cylinder(1.6 * MM, -LEAD_BELOW, 0.5 * MM, 0.3 * MM, 12).transformed(Affine3A::from_translation(Vec3::new(
                        x,
                        0.0,
                        back + 4.5 * MM,
                    ))),
                );
            }
            let tin_m = part.material(finish::tin(rng));
            for (c, _) in self.holes().iter().filter(|(_, d)| *d < 2.0 * MM) {
                part.add(
                    tin_m,
                    &cylinder(0.35 * MM, -LEAD_BELOW, 1.0 * MM, 0.1 * MM, 8)
                        .transformed(Affine3A::from_translation(Vec3::new(c.x, 0.0, c.y))),
                );
            }
            part.hull(hull::cuboid(
                Vec3::new(-0.5 * s.flange * MM, 0.0, -depth + 1.0 * MM),
                Vec3::new(0.5 * s.flange * MM, y + 0.5 * fh, back + body_d),
            ));
            part.hull(hull::cuboid(
                Vec3::new(-0.5 * s.holes * MM - 1.6 * MM, -LEAD_BELOW, back),
                Vec3::new(0.5 * s.holes * MM + 1.6 * MM, 0.0, back + body_d),
            ));
        }
        part
    }
}

fn rect_section(size: Vec2, r: f32, z: f32, y: f32) -> Vec<Vec3> {
    crate::mesh::rounded_rect(size, r).into_iter().map(|p| Vec3::new(p.x, y + p.y, z)).collect()
}

impl OnBoard for DSub {
    fn extent(&self) -> (Vec2, Vec2) {
        let half = 0.5 * self.size.flange * MM;
        if self.hood {
            return (Vec2::new(-half, 0.0), Vec2::new(half, 6.8 * MM + self.hood_length()));
        }
        (Vec2::new(-half, -5.0 * MM), Vec2::new(half, 15.8 * MM))
    }
    fn height(&self) -> f32 {
        self.axis() + 0.5 * 12.55 * MM + if self.hood { 0.75 * MM } else { 0.0 }
    }
    fn holes(&self) -> Vec<(Vec2, f32)> {
        if self.hood {
            return Vec::new();
        }
        let back = 6.8 * MM;
        let rows = self.size.rows as usize;
        let mut v: Vec<(Vec2, f32)> = self
            .contacts()
            .iter()
            .enumerate()
            .map(|(i, c)| (Vec2::new(c.x, back + 2.0 * MM + (i % rows) as f32 * 2.54 * MM), 1.0 * MM))
            .collect();
        v.extend([-0.5f32, 0.5].iter().map(|&k| (Vec2::new(k * self.size.holes * MM, back + 4.5 * MM), 3.4 * MM)));
        v
    }
}

pub fn dsub_connector(rng: &mut Rng) -> Part {
    let s = DSub::sample(rng);
    let mut part = s.build(rng);
    if let Some(exit) = s.cable_exit() {
        let cable = Cable { diameter: exit.diameter, ..Cable::multicore(9, 0.25, rng) };
        part.outlet(Outlet::new(exit, cable).length(0.3..1.8).carried(0.75).mate("dsub_connector"));
    }
    part
}
