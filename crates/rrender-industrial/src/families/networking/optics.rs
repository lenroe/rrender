use std::f32::consts::PI;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use super::{Port, PortKind, black_plastic, cavity, label_face, label_texture, led};
use crate::cabling::{Cable, CableExit, Outlet};
use crate::finish::gold;
use crate::mesh::{Corner, Shape, circle, cuboid, cylinder, loft, offset, prism, rect, rounded, rounded_box, rounded_rect, sweep, tube};
use crate::metric::MM;
use crate::{Joint, Part, finish, hull};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum FormFactor {
    Sfp,
    SfpPlus,
    Sfp28,
    Qsfp28,
    QsfpDd,
}

impl FormFactor {
    pub fn name(self) -> &'static str {
        match self {
            FormFactor::Sfp => "SFP",
            FormFactor::SfpPlus => "SFP+",
            FormFactor::Sfp28 => "SFP28",
            FormFactor::Qsfp28 => "QSFP28",
            FormFactor::QsfpDd => "QSFP-DD",
        }
    }

    pub fn port(self) -> PortKind {
        match self {
            FormFactor::Sfp | FormFactor::SfpPlus | FormFactor::Sfp28 => PortKind::Sfp,
            FormFactor::Qsfp28 => PortKind::Qsfp,
            FormFactor::QsfpDd => PortKind::QsfpDd,
        }
    }

    fn small(self) -> bool {
        matches!(self, FormFactor::Sfp | FormFactor::SfpPlus | FormFactor::Sfp28)
    }

    pub fn body(self) -> Vec2 {
        if self.small() { Vec2::new(13.4, 8.5) * MM } else { Vec2::new(18.35, 8.5) * MM }
    }

    pub fn inside(self) -> f32 {
        match self {
            FormFactor::Qsfp28 => 55.0 * MM,
            FormFactor::QsfpDd => 60.0 * MM,
            _ => 44.0 * MM,
        }
    }

    pub fn opening(self) -> Vec2 {
        self.body() + Vec2::new(0.45, 0.4) * MM
    }

    pub fn cage_depth(self) -> f32 {
        self.inside() + 5.0 * MM
    }

    pub fn pitch(self) -> f32 {
        if self.small() { 14.25 * MM } else { 21.0 * MM }
    }

    pub fn row_pitch(self) -> f32 {
        if self.small() { 13.3 * MM } else { 15.2 * MM }
    }

    pub fn rate(self) -> &'static str {
        match self {
            FormFactor::Sfp => "1G",
            FormFactor::SfpPlus => "10G",
            FormFactor::Sfp28 => "25G",
            FormFactor::Qsfp28 => "100G",
            FormFactor::QsfpDd => "400G",
        }
    }

    fn contacts(self) -> u32 {
        if self.small() { 10 } else { 19 }
    }

    pub fn sample(rng: &mut Rng) -> Self {
        rng.weighted(&[
            (FormFactor::SfpPlus, 4.0),
            (FormFactor::Sfp, 2.0),
            (FormFactor::Sfp28, 2.0),
            (FormFactor::Qsfp28, 2.0),
            (FormFactor::QsfpDd, 1.0),
        ])
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Media {
    DuplexLc,
    Mpo { fibers: u32 },
    Rj45,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Latch {
    Bail(Vec3),
    PullTab(Vec3),
}

fn latch_color(wavelength: u32, rng: &mut Rng) -> Vec3 {
    match wavelength {
        850 => *rng.choose(&[Vec3::new(0.62, 0.52, 0.36), Vec3::splat(0.02)]),
        1310 => Vec3::new(0.03, 0.12, 0.6),
        1550 => Vec3::new(0.6, 0.03, 0.02),
        _ => Vec3::splat(0.02),
    }
}

#[derive(Clone, Debug)]
pub struct Transceiver {
    pub form: FormFactor,
    pub media: Media,
    pub latch: Latch,
    pub interface: &'static str,
    pub wavelength: u32,
    pub reach: &'static str,
    pub serial: u32,
}

impl Transceiver {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::of(FormFactor::sample(rng), rng)
    }

    pub fn of(form: FormFactor, rng: &mut Rng) -> Self {
        let copper = form.small() && form != FormFactor::Sfp28 && rng.chance(0.15);
        type Row = (&'static str, u32, &'static str, Media);
        let lc = Media::DuplexLc;
        let choices: &[Row] = match form {
            _ if copper && form == FormFactor::Sfp => &[("1000BASE-T", 0, "100m", Media::Rj45)],
            _ if copper => &[("10GBASE-T", 0, "30m", Media::Rj45)],
            FormFactor::Sfp => &[("1000BASE-SX", 850, "550m", lc), ("1000BASE-LX", 1310, "10km", lc)],
            FormFactor::SfpPlus => &[
                ("10GBASE-SR", 850, "300m", lc),
                ("10GBASE-SR", 850, "300m", lc),
                ("10GBASE-LR", 1310, "10km", lc),
                ("10GBASE-ER", 1550, "40km", lc),
            ],
            FormFactor::Sfp28 => &[("25GBASE-SR", 850, "100m", lc), ("25GBASE-LR", 1310, "10km", lc)],
            FormFactor::Qsfp28 => &[
                ("100GBASE-SR4", 850, "100m", Media::Mpo { fibers: 12 }),
                ("100GBASE-LR4", 1310, "10km", lc),
                ("100G-CWDM4", 1310, "2km", lc),
            ],
            FormFactor::QsfpDd => &[
                ("400GBASE-SR8", 850, "100m", Media::Mpo { fibers: 16 }),
                ("400GBASE-DR4", 1310, "500m", Media::Mpo { fibers: 12 }),
                ("400GBASE-FR4", 1310, "2km", lc),
            ],
        };
        let &(interface, wavelength, reach, media) = rng.choose(choices);
        let color = latch_color(wavelength, rng);
        let tab = match form {
            FormFactor::QsfpDd => rng.chance(0.85),
            FormFactor::Qsfp28 => rng.chance(0.5),
            _ => false,
        };
        let latch = if tab { Latch::PullTab(color) } else { Latch::Bail(color) };
        Self { form, media, latch, interface, wavelength, reach, serial: rng.below(1 << 30) as u32 }
    }

    pub fn nose(&self) -> f32 {
        match (self.form, self.media) {
            (_, Media::Rj45) => 25.0 * MM,
            (FormFactor::Qsfp28, _) => 17.4 * MM,
            (FormFactor::QsfpDd, _) => 29.4 * MM,
            _ => 12.5 * MM,
        }
    }

    pub fn receptacle(&self) -> Affine3A {
        let y = if self.media == Media::Rj45 { -1.2 * MM } else { 0.0 };
        Affine3A::from_translation(Vec3::new(0.0, y, self.nose()))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let media = match self.media {
            Media::DuplexLc => "duplex LC".to_string(),
            Media::Mpo { fibers } => format!("MPO-{fibers}"),
            Media::Rj45 => "RJ45".to_string(),
        };
        let latch = match self.latch {
            Latch::Bail(_) => "bail",
            Latch::PullTab(_) => "pull tab",
        };
        let light = if self.wavelength > 0 { format!("{} nm, ", self.wavelength) } else { String::new() };
        let mut part = Part::new(
            "transceiver",
            format!("{} transceiver {}, {light}{}, {media}, {latch}", self.form.name(), self.interface, self.reach),
        );
        let lines = [
            format!("{} {}", self.form.rate(), self.interface),
            format!("{}{}", if self.wavelength > 0 { format!("{}NM ", self.wavelength) } else { String::new() }, self.reach.to_uppercase()),
            format!("SN {:08}", self.serial),
        ];
        let shell = part.material(shell_metal(rng));
        module_body(&mut part, shell, self.form, &lines, self.serial);
        let size = self.form.body();
        let (w, h) = (size.x, size.y);
        let nose = self.nose();
        let dark = part.material(cavity());
        match self.media {
            Media::DuplexLc | Media::Mpo { .. } => {
                let outline = nose_outline(w, h);
                let openings: Vec<Vec<Vec2>> = match self.media {
                    Media::DuplexLc => [-3.125, 3.125]
                        .iter()
                        .map(|&x| rounded_rect(Vec2::splat(4.7 * MM), 0.3 * MM).into_iter().map(|p| p + Vec2::X * x * MM).collect())
                        .collect(),
                    _ => vec![rounded_rect(Vec2::new(12.7, 7.6) * MM, 0.5 * MM)],
                };
                let depth = 8.5 * MM;
                part.add(shell, &prism_yz(&outline, &[], 0.0, nose - depth));
                part.add(shell, &prism_yz(&outline, &openings, nose - depth, nose));
                let insert = part.material(black_plastic(rng));
                for o in &openings {
                    part.add(insert, &prism(o, &[offset(o, -0.35 * MM)], nose - depth, nose - 0.2 * MM, 0.0));
                    part.add(dark, &prism(o, &[], nose - depth - 0.01 * MM, nose - depth + 0.2 * MM, 0.0));
                }
                let ceramic = part.material(Material::plastic(Vec3::new(0.85, 0.84, 0.8), 0.3));
                match self.media {
                    Media::DuplexLc => {
                        for x in [-3.125 * MM, 3.125 * MM] {
                            part.add(
                                ceramic,
                                &tube(0.65 * MM, 0.9 * MM, 0.0, 2.6 * MM, 0.05 * MM, 16).transformed(along_z(Vec3::new(
                                    x,
                                    0.0,
                                    nose - depth,
                                ))),
                            );
                        }
                    }
                    _ => {
                        let pin = part.material(finish::stainless(rng, finish::Grain::None));
                        part.add(
                            ceramic,
                            &cuboid(
                                Vec3::new(-3.2 * MM, -1.25 * MM, nose - depth),
                                Vec3::new(3.2 * MM, 1.25 * MM, nose - depth + 3.0 * MM),
                            ),
                        );
                        for x in [-2.3 * MM, 2.3 * MM] {
                            part.add(
                                pin,
                                &cylinder(0.35 * MM, 0.0, 4.5 * MM, 0.1 * MM, 12).transformed(along_z(Vec3::new(x, 0.0, nose - depth))),
                            );
                        }
                    }
                }
                part.hull(hull::cuboid(Vec3::new(-0.5 * w, -0.5 * h, 0.0), Vec3::new(0.5 * w, 0.5 * h, nose)));
            }
            Media::Rj45 => {
                let (nw, nh) = (w + 0.4 * MM, 14.6 * MM);
                let y0 = -0.5 * h - 1.0 * MM;
                let body = part.material(black_plastic(rng));
                let opening = super::copper::jack_opening(Vec2::new(0.0, -1.2 * MM), true);
                let outer =
                    rounded_rect(Vec2::new(nw, nh), 0.8 * MM).into_iter().map(|p| p + Vec2::new(0.0, y0 + 0.5 * nh)).collect::<Vec<_>>();
                part.add(shell, &prism_yz(&rect(Vec2::new(-0.5 * w, -0.5 * h), Vec2::new(0.5 * w, 0.5 * h)), &[], 0.0, 4.0 * MM));
                part.add(body, &prism(&outer, std::slice::from_ref(&opening), nose - 14.0 * MM, nose, 0.4 * MM));
                part.add(body, &prism(&outer, &[], 3.5 * MM, nose - 14.0 * MM, 0.4 * MM));
                part.add(dark, &prism(&opening, &[], nose - 14.05 * MM, nose - 13.8 * MM, 0.0));
                let gold_m = part.material(gold());
                super::copper::jack_contacts(&mut part, gold_m, Vec2::new(0.0, -1.2 * MM), true, nose - 14.0 * MM);
                for (x, color) in [(-0.5 * nw + 1.0 * MM, Vec3::new(0.1, 0.9, 0.2)), (0.5 * nw - 3.0 * MM, Vec3::new(1.0, 0.6, 0.05))] {
                    let lens = part.material(led(color, rng.chance(0.5)));
                    part.add(
                        lens,
                        &cuboid(
                            Vec3::new(x, y0 + nh - 2.6 * MM, nose - 0.5 * MM),
                            Vec3::new(x + 2.0 * MM, y0 + nh - 1.0 * MM, nose + 0.05 * MM),
                        ),
                    );
                }
                part.hull(hull::cuboid(Vec3::new(-0.5 * nw, y0, 0.0), Vec3::new(0.5 * nw, y0 + nh, nose)));
            }
        }
        match self.latch {
            Latch::Bail(color) => {
                let top = if self.media == Media::Rj45 { -0.5 * h - 1.0 * MM + 14.6 * MM } else { 0.5 * h };
                let pivot = Vec3::new(0.0, top - 4.75 * MM, nose - 3.0 * MM);
                let r = top + 0.5 * MM - pivot.y;
                bail(&mut part, color, pivot, r, 0.5 * w + 0.45 * MM, rng);
            }
            Latch::PullTab(color) => pull_tab(&mut part, color, Vec3::new(0.0, 0.5 * h, nose - 10.0 * MM), w, rng),
        }
        part
    }
}

pub fn transceiver(rng: &mut Rng) -> Part {
    Transceiver::sample(rng).build(rng)
}

fn along_z(at: Vec3) -> Affine3A {
    Affine3A::from_translation(at) * Affine3A::from_rotation_x(PI / 2.0)
}

fn prism_yz(outline: &[Vec2], holes: &[Vec<Vec2>], z0: f32, z1: f32) -> Shape {
    prism(outline, holes, z0, z1, 0.0)
}

fn nose_outline(w: f32, h: f32) -> Vec<Vec2> {
    rounded(
        &[Vec2::new(-0.5 * w, -0.5 * h), Vec2::new(0.5 * w, -0.5 * h), Vec2::new(0.5 * w, 0.5 * h), Vec2::new(-0.5 * w, 0.5 * h)],
        &[Corner::Fillet(0.4 * MM), Corner::Fillet(0.4 * MM), Corner::Fillet(0.8 * MM), Corner::Fillet(0.8 * MM)],
        true,
    )
}

fn shell_metal(rng: &mut Rng) -> Material {
    let base = Vec3::new(0.63, 0.61, 0.58) * rng.range(&(0.9..1.02));
    Material::metal(base, rng.range(&(0.3..0.45)))
}

fn module_body(part: &mut Part, shell: usize, form: FormFactor, lines: &[String], serial: u32) {
    let size = form.body();
    let (w, h, inside) = (size.x, size.y, form.inside());
    part.add(shell, &rounded_box(Vec3::new(-0.5 * w, -0.5 * h, -inside + 1.5 * MM), Vec3::new(0.5 * w, 0.5 * h, 0.0), 0.4 * MM));
    let boss = [Vec2::new(-14.0 * MM, -0.5 * h), Vec2::new(-10.5 * MM, -0.5 * h), Vec2::new(-10.5 * MM, -0.5 * h - 0.9 * MM)];
    part.add(shell, &crate::mesh::extrude_x(&boss, &[], -1.5 * MM, 1.5 * MM, 0.0));
    let board_w = if form == FormFactor::Sfp || form == FormFactor::SfpPlus || form == FormFactor::Sfp28 { 9.6 * MM } else { 16.0 * MM };
    let pcb = part.material(Material::plastic(Vec3::new(0.03, 0.17, 0.08), 0.35).clearcoat(0.6, 0.1));
    let z_end = -inside - 0.8 * MM;
    part.add(pcb, &cuboid(Vec3::new(-0.5 * board_w, -0.5 * MM, z_end), Vec3::new(0.5 * board_w, 0.5 * MM, -inside + 4.0 * MM)));
    let fingers = part.material(gold());
    let n = form.contacts();
    let pitch = 0.8 * MM;
    let rows = if form == FormFactor::QsfpDd { 2 } else { 1 };
    for row in 0..rows {
        let (za, zb) = (z_end + 0.4 * MM + row as f32 * 2.6 * MM, z_end + 2.2 * MM + row as f32 * 2.6 * MM);
        for k in 0..n {
            let x = (k as f32 - 0.5 * (n - 1) as f32) * pitch;
            for y in [0.5 * MM, -0.5 * MM - 0.01 * MM] {
                part.add(fingers, &cuboid(Vec3::new(x - 0.25 * MM, y, za), Vec3::new(x + 0.25 * MM, y + 0.01 * MM, zb)));
            }
        }
    }
    let texture = label_texture(lines, 256, 64, Some(serial as u64), Vec3::splat(0.02), Vec3::splat(0.9));
    let id = part.texture(texture);
    let label = part.material(Material::plastic(Vec3::ONE, 0.45).base_texture(id));
    let (lz0, lz1) = (-inside + 8.0 * MM, -6.0 * MM);
    let face =
        label_face(Vec3::new(-0.5 * w + 1.0 * MM, -0.5 * (lz1 - lz0), -0.03 * MM), Vec3::new(0.5 * w - 1.0 * MM, 0.5 * (lz1 - lz0), 0.0));
    let turn = Affine3A::from_translation(Vec3::new(0.0, 0.5 * h, 0.5 * (lz0 + lz1)))
        * Affine3A::from_cols(Vec3::NEG_X.into(), Vec3::Z.into(), Vec3::Y.into(), glam::Vec3A::ZERO)
        * Affine3A::from_rotation_z(PI);
    part.add(label, &face.transformed(turn * Affine3A::from_translation(Vec3::Z * 0.01 * MM)));
    part.hull(hull::cuboid(Vec3::new(-0.5 * w, -0.5 * h - 0.9 * MM, z_end), Vec3::new(0.5 * w, 0.5 * h, 0.0)));
}

fn bail(part: &mut Part, color: Vec3, pivot: Vec3, r: f32, half: f32, rng: &mut Rng) {
    let pins = part.material(shell_metal(rng));
    for side in [-1.0f32, 1.0] {
        part.add(
            pins,
            &cylinder(0.7 * MM, 0.0, 0.6 * MM, 0.1 * MM, 12).transformed(
                Affine3A::from_translation(pivot + Vec3::X * side * (half - 0.6 * MM)) * Affine3A::from_rotation_z(-side * PI / 2.0),
            ),
        );
    }
    let link = part.joint("bail", Joint::revolute("bail", 0, 0, Vec3::X, pivot, 0.0..1.9).held());
    let m = part.material_on(link, crate::finish::molded(rng, color));
    let s = 0.55 * MM;
    let corners =
        [Vec3::new(-half, 0.0, -0.4 * MM), Vec3::new(-half, r, 0.6 * MM), Vec3::new(half, r, 0.6 * MM), Vec3::new(half, 0.0, -0.4 * MM)];
    let path: Vec<Vec3> = crate::cabling::path::rounded(&corners, 1.5 * MM).into_iter().map(|p| p + pivot).collect();
    let section = rounded_rect(Vec2::new(2.0 * s, 3.2 * s), 0.4 * s);
    part.add(m, &sweep(&path, &section, false, true, Vec3::Z));
    part.add(
        m,
        &rounded_box(
            pivot + Vec3::new(-0.35 * half, r - 0.6 * MM, -0.3 * MM),
            pivot + Vec3::new(0.35 * half, r + 0.9 * MM, 2.0 * MM),
            0.4 * MM,
        ),
    );
    part.hull_on(link, hull::cuboid(pivot + Vec3::new(-half - s, -s, -MM), pivot + Vec3::new(half + s, r + 0.9 * MM, 2.0 * MM)));
}

fn pull_tab(part: &mut Part, color: Vec3, root: Vec3, w: f32, rng: &mut Rng) {
    let m = part.material(crate::finish::molded(rng, color));
    let length = rng.range(&(40.0..60.0)) * MM;
    let t = 0.8 * MM;
    let strip = rounded_rect(Vec2::new(0.55 * w, length), 1.0 * MM);
    let tab = crate::mesh::plate_xz(&strip, &[], root.y, root.y + t, 0.0).transformed(Affine3A::from_translation(Vec3::new(
        root.x,
        0.0,
        root.z + 0.5 * length,
    )));
    part.add(m, &tab);
    let grip_z = root.z + length;
    part.add(
        m,
        &rounded_box(Vec3::new(-0.45 * w, root.y - 1.0 * MM, grip_z - 9.0 * MM), Vec3::new(0.45 * w, root.y + 2.2 * MM, grip_z), 1.2 * MM),
    );
    part.hull(hull::cuboid(Vec3::new(-0.45 * w, root.y - 1.0 * MM, root.z), Vec3::new(0.45 * w, root.y + 2.2 * MM, grip_z)));
}

#[derive(Clone, Debug)]
pub struct TransceiverCage {
    pub form: FormFactor,
    pub columns: u32,
    pub rows: u32,
    pub light_pipes: bool,
    pub heatsink: bool,
}

impl TransceiverCage {
    pub fn sample(rng: &mut Rng) -> Self {
        let form = if rng.chance(0.65) { FormFactor::SfpPlus } else { FormFactor::Qsfp28 };
        Self::of(form, rng)
    }

    pub fn of(form: FormFactor, rng: &mut Rng) -> Self {
        let rows = if rng.chance(0.4) { 2 } else { 1 };
        let columns = *rng.choose(&[1, 2, 4, 4, 6]);
        Self { form, columns, rows, light_pipes: rng.chance(0.6), heatsink: !form.small() && rows == 1 && rng.chance(0.6) }
    }

    fn wall(&self) -> f32 {
        0.3 * MM
    }

    pub fn size(&self) -> Vec2 {
        let o = self.form.opening();
        let w = (self.columns - 1) as f32 * self.form.pitch() + o.x + 2.0 * self.wall();
        let h = (self.rows - 1) as f32 * self.form.row_pitch() + o.y + 2.0 * self.wall();
        Vec2::new(w, h)
    }

    pub fn ports(&self) -> Vec<Port> {
        let o = self.form.opening();
        let size = self.size();
        let mut ports = Vec::new();
        for row in 0..self.rows {
            let y = self.wall() + 0.5 * o.y + row as f32 * self.form.row_pitch();
            for c in 0..self.columns {
                let x = -0.5 * size.x + self.wall() + 0.5 * o.x + c as f32 * self.form.pitch();
                let up = self.rows == 1 || row == 1;
                ports.push(Port::facing_front(self.form.port(), Vec3::new(x, y, 0.0), up));
            }
        }
        ports
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mut part = Part::new(
            "transceiver_cage",
            format!(
                "{} cage {}×{}{}{}{}",
                if self.form.small() { "SFP+" } else { "QSFP28" },
                self.rows,
                self.columns,
                if self.rows == 2 {
                    ", stacked"
                } else if self.columns > 1 {
                    ", ganged"
                } else {
                    ""
                },
                if self.light_pipes { ", light pipes" } else { "" },
                if self.heatsink { ", heat sink" } else { "" },
            ),
        );
        let steel = part.material(finish::tin(rng));
        let dark = part.material(cavity());
        let t = self.wall();
        let size = self.size();
        let depth = self.form.cage_depth();
        let o = self.form.opening();
        let ports = self.ports();
        let openings: Vec<Vec<Vec2>> = ports
            .iter()
            .map(|p| {
                let c = p.at.translation;
                rect(Vec2::new(c.x - 0.5 * o.x, c.y - 0.5 * o.y), Vec2::new(c.x + 0.5 * o.x, c.y + 0.5 * o.y))
            })
            .collect();
        let outer = rect(Vec2::new(-0.5 * size.x, 0.0), Vec2::new(0.5 * size.x, size.y));
        part.add(steel, &prism(&outer, &openings, -depth, 0.0, 0.0));
        part.add(dark, &prism(&outer, &[], -depth - t, -depth + 4.0 * MM, 0.0));
        let connector = part.material(black_plastic(rng));
        for (p, opening) in ports.iter().zip(&openings) {
            let c = p.at.translation;
            let slot = rect(Vec2::new(c.x - 0.36 * o.x, c.y - 0.6 * MM), Vec2::new(c.x + 0.36 * o.x, c.y + 0.6 * MM));
            part.add(connector, &prism(opening, &[slot], -depth + 4.0 * MM, -depth + 9.0 * MM, 0.0));
        }
        let fingers_per = (size.x / (2.2 * MM)).floor() as u32;
        for k in 0..fingers_per {
            let x = -0.5 * size.x + (k as f32 + 0.5) * size.x / fingers_per as f32;
            for (y, dir) in [(size.y, 1.0f32), (0.0, -1.0)] {
                let finger = cuboid(Vec3::new(-0.6 * MM, 0.0, -4.0 * MM), Vec3::new(0.6 * MM, t, 0.0));
                let tilt = Affine3A::from_translation(Vec3::new(x, y, 0.0)) * Affine3A::from_rotation_x(-dir * 0.18);
                if dir > 0.0 || self.rows == 2 || k % 2 == 0 {
                    part.add(steel, &finger.transformed(tilt));
                }
            }
        }
        for side in [-1.0f32, 1.0] {
            for k in 0..((size.y / (2.2 * MM)).floor() as u32) {
                let y = (k as f32 + 0.5) * 2.2 * MM;
                let finger = cuboid(Vec3::new(0.0, -0.6 * MM, -4.0 * MM), Vec3::new(t, 0.6 * MM, 0.0));
                part.add(
                    steel,
                    &finger.transformed(
                        Affine3A::from_translation(Vec3::new(side * 0.5 * size.x - if side > 0.0 { 0.0 } else { t }, y, 0.0))
                            * Affine3A::from_rotation_y(side * 0.18),
                    ),
                );
            }
        }
        let pins = (size.x / (8.0 * MM)).ceil() as u32 + 1;
        for k in 0..pins {
            let x = -0.5 * size.x + 1.0 * MM + (size.x - 2.0 * MM) * k as f32 / (pins - 1) as f32;
            for z in [-3.0 * MM, -depth + 4.0 * MM] {
                part.add(steel, &cuboid(Vec3::new(x - 0.4 * MM, -1.8 * MM, z - 0.25 * MM), Vec3::new(x + 0.4 * MM, 0.0, z + 0.25 * MM)));
            }
        }
        if self.light_pipes {
            let pipe = part.material(Material::glass(1.49).roughness(0.15).tint(Vec3::splat(0.95)));
            let mut lit: Vec<Material> = Vec::new();
            for color in [Vec3::new(0.1, 0.9, 0.2), Vec3::new(1.0, 0.6, 0.05)] {
                lit.push(led(color, rng.chance(0.5)));
            }
            let lit: Vec<usize> = lit.into_iter().map(|m| part.material(m)).collect();
            for p in ports.iter().filter(|p| self.rows == 1 || p.at.translation.y < size.y * 0.5) {
                let c = p.at.translation;
                let y =
                    if self.rows == 2 { c.y + 0.5 * o.y + t + 0.5 * (self.form.row_pitch() - o.y - 2.0 * t) } else { size.y + 0.9 * MM };
                for (k, dx) in [-0.25, 0.25].iter().enumerate() {
                    let x = c.x + dx * o.x;
                    part.add(
                        pipe,
                        &cuboid(
                            Vec3::new(x - 0.75 * MM, y - 0.75 * MM, -depth + 2.0 * MM),
                            Vec3::new(x + 0.75 * MM, y + 0.75 * MM, -0.4 * MM),
                        ),
                    );
                    part.add(
                        lit[k],
                        &cuboid(Vec3::new(x - 0.75 * MM, y - 0.75 * MM, -0.4 * MM), Vec3::new(x + 0.75 * MM, y + 0.75 * MM, 0.3 * MM)),
                    );
                }
            }
        }
        if self.heatsink {
            let fins_m = part.material(finish::anodized(rng, Some(Vec3::splat(0.02))));
            let base_t = 1.5 * MM;
            let len = 0.75 * depth;
            let (z0, z1) = (-depth + 3.0 * MM, -depth + 3.0 * MM + len);
            part.add(
                fins_m,
                &cuboid(Vec3::new(-0.5 * size.x + 1.0 * MM, size.y, z0), Vec3::new(0.5 * size.x - 1.0 * MM, size.y + base_t, z1)),
            );
            let n = ((size.x - 2.0 * MM) / (2.0 * MM)).floor() as u32;
            let fin_h = rng.range(&(6.0..12.0)) * MM;
            for k in 0..n {
                let x = -0.5 * size.x + 1.0 * MM + (k as f32 + 0.5) * (size.x - 2.0 * MM) / n as f32;
                part.add(
                    fins_m,
                    &cuboid(Vec3::new(x - 0.35 * MM, size.y + base_t, z0), Vec3::new(x + 0.35 * MM, size.y + base_t + fin_h, z1)),
                );
            }
            let clip = part.material(finish::stainless(rng, finish::Grain::None));
            let zc = 0.5 * (z0 + z1);
            let path = [
                Vec3::new(-0.5 * size.x - 0.3 * MM, 2.0 * MM, zc),
                Vec3::new(-0.5 * size.x - 0.3 * MM, size.y + base_t + 0.4 * MM, zc),
                Vec3::new(0.5 * size.x + 0.3 * MM, size.y + base_t + 0.4 * MM, zc),
                Vec3::new(0.5 * size.x + 0.3 * MM, 2.0 * MM, zc),
            ];
            part.add(clip, &crate::cabling::path::round(&crate::cabling::path::rounded(&path, 0.8 * MM), 0.4 * MM));
            part.hull(hull::cuboid(Vec3::new(-0.5 * size.x, size.y, z0), Vec3::new(0.5 * size.x, size.y + base_t + fin_h, z1)));
        }
        part.hull(hull::cuboid(
            Vec3::new(-0.5 * size.x - 0.8 * MM, -1.8 * MM, -depth - t),
            Vec3::new(0.5 * size.x + 0.8 * MM, size.y + if self.light_pipes { 1.7 * MM } else { 0.8 * MM }, 0.3 * MM),
        ));
        part
    }
}

pub fn transceiver_cage(rng: &mut Rng) -> Part {
    TransceiverCage::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct CableEnd {
    pub form: FormFactor,
    pub active: bool,
    pub jacket: Vec3,
    pub tab: Vec3,
    pub cable: f32,
}

impl CableEnd {
    pub fn sample(rng: &mut Rng) -> Self {
        let form =
            rng.weighted(&[(FormFactor::SfpPlus, 4.0), (FormFactor::Sfp28, 2.0), (FormFactor::Qsfp28, 3.0), (FormFactor::QsfpDd, 1.0)]);
        Self::of(form, rng)
    }

    pub fn of(form: FormFactor, rng: &mut Rng) -> Self {
        let active = rng.chance(0.3);
        let jacket = if active {
            *rng.choose(&[Vec3::new(0.0, 0.45, 0.5), Vec3::new(0.7, 0.2, 0.01), Vec3::new(0.0, 0.45, 0.5)])
        } else {
            Vec3::splat(0.02)
        };
        let cable = if active {
            3.0 * MM
        } else if form.small() {
            rng.range(&(4.2..5.5)) * MM
        } else {
            rng.range(&(6.0..8.5)) * MM
        };
        Self { form, active, jacket, tab: *rng.choose(&[Vec3::splat(0.02), Vec3::new(0.03, 0.12, 0.6), Vec3::new(0.5, 0.5, 0.5)]), cable }
    }

    pub fn cable_start(&self) -> Vec3 {
        Vec3::new(0.0, 0.0, if self.form.small() { 32.0 * MM } else { 40.0 * MM })
    }

    pub fn cable_exit(&self) -> CableExit {
        CableExit::new(self.cable_start(), Vec3::Z, self.cable)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mut part = Part::new(
            "dac_cable_end",
            format!(
                "{} {} cable end, {:.1} mm cable",
                self.form.name(),
                if self.active { "active optical" } else { "direct-attach copper" },
                self.cable / MM,
            ),
        );
        let shell = part.material(shell_metal(rng));
        let lines = [
            format!("{} {}", self.form.rate(), if self.active { "AOC" } else { "DAC" }),
            format!("{} {}M", if self.active { "OM3" } else { "30AWG" }, *rng.choose(&[1, 2, 3, 5])),
            format!("SN {:08}", rng.below(1 << 30)),
        ];
        let serial = rng.below(1 << 30) as u32;
        module_body(&mut part, shell, self.form, &lines, serial);
        let size = self.form.body();
        let (w, h) = (size.x, size.y);
        let metal_nose = 8.0 * MM;
        part.add(shell, &prism_yz(&nose_outline(w, h), &[], 0.0, metal_nose));
        let mold = part.material(black_plastic(rng));
        let end = self.cable_start();
        let n = 32;
        let section = |size: Vec2, r: f32, round: f32, z: f32| -> Vec<Vec3> {
            let rect_pts = resample(&rounded_rect(size, r), n);
            let circ = circle(0.5 * self.cable + 0.6 * MM, n as u32);
            rect_pts
                .iter()
                .zip(circ.iter().map(|p| Vec2::new(p.x, p.y)))
                .map(|(a, c)| {
                    let p = a.lerp(c, round);
                    Vec3::new(p.x, p.y, z)
                })
                .collect()
        };
        let rows = vec![
            section(Vec2::new(w - 0.2 * MM, h - 0.2 * MM), 1.0 * MM, 0.0, metal_nose - 0.5 * MM),
            section(Vec2::new(w + 0.8 * MM, h + 0.8 * MM), 1.2 * MM, 0.0, metal_nose + 4.0 * MM),
            section(Vec2::new(w, h), 1.5 * MM, 0.3, metal_nose + 0.45 * (end.z - metal_nose)),
            section(Vec2::new(w, h), 1.5 * MM, 0.85, end.z - 3.0 * MM),
            section(Vec2::new(w, h), 1.5 * MM, 1.0, end.z),
        ];
        part.add(mold, &loft(&rows));
        part.hull(hull::cuboid(
            Vec3::new(-0.5 * w - 0.4 * MM, -0.5 * h - 0.4 * MM, 0.0),
            Vec3::new(0.5 * w + 0.4 * MM, 0.5 * h + 0.4 * MM, end.z),
        ));
        pull_tab(&mut part, self.tab, Vec3::new(0.0, 0.5 * h + 0.4 * MM, metal_nose - 4.0 * MM), w, rng);
        part
    }
}

pub(super) fn resample(outline: &[Vec2], n: usize) -> Vec<Vec2> {
    let m = outline.len();
    let lengths: Vec<f32> = (0..m).map(|i| outline[i].distance(outline[(i + 1) % m])).collect();
    let total: f32 = lengths.iter().sum();
    let mut out = Vec::with_capacity(n);
    let (mut i, mut acc) = (0usize, 0.0f32);
    for k in 0..n {
        let s = total * k as f32 / n as f32;
        while acc + lengths[i] < s && i + 1 < m {
            acc += lengths[i];
            i += 1;
        }
        let t = ((s - acc) / lengths[i].max(1e-9)).clamp(0.0, 1.0);
        out.push(outline[i].lerp(outline[(i + 1) % m], t));
    }
    out
}

pub fn dac_cable_end(rng: &mut Rng) -> Part {
    let s = CableEnd::sample(rng);
    let mut part = s.build(rng);
    let cable = if s.active { Cable::fiber(false, s.cable, s.jacket) } else { Cable::twinax(s.cable, s.jacket) };
    part.outlet(Outlet::new(s.cable_exit(), cable).length(0.5..2.0).carried(0.9).mate("dac_cable_end"));
    part
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum FiberStyle {
    LcSimplex,
    LcDuplex,
    LcUniboot,
    ScSimplex,
    ScDuplex,
    Mpo { fibers: u32 },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum FiberGrade {
    Os2,
    Om2,
    Om3,
    Om4,
    Om5,
}

impl FiberGrade {
    pub fn name(self) -> &'static str {
        match self {
            FiberGrade::Os2 => "OS2",
            FiberGrade::Om2 => "OM2",
            FiberGrade::Om3 => "OM3",
            FiberGrade::Om4 => "OM4",
            FiberGrade::Om5 => "OM5",
        }
    }

    pub fn jacket(self) -> Vec3 {
        match self {
            FiberGrade::Os2 => Vec3::new(0.85, 0.6, 0.02),
            FiberGrade::Om2 => Vec3::new(0.85, 0.25, 0.02),
            FiberGrade::Om3 | FiberGrade::Om4 => Vec3::new(0.02, 0.5, 0.55),
            FiberGrade::Om5 => Vec3::new(0.35, 0.75, 0.05),
        }
    }

    pub fn housing(self, apc: bool) -> Vec3 {
        match self {
            FiberGrade::Os2 if apc => Vec3::new(0.02, 0.4, 0.08),
            FiberGrade::Os2 => Vec3::new(0.02, 0.12, 0.55),
            FiberGrade::Om2 => Vec3::new(0.7, 0.62, 0.45),
            FiberGrade::Om3 | FiberGrade::Om4 => Vec3::new(0.02, 0.5, 0.55),
            FiberGrade::Om5 => Vec3::new(0.35, 0.75, 0.05),
        }
    }
}

#[derive(Clone, Debug)]
pub struct FiberConnector {
    pub style: FiberStyle,
    pub grade: FiberGrade,
    pub apc: bool,
    pub boot: Vec3,
}

impl FiberConnector {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = match rng.below(9) {
            0 => FiberStyle::LcSimplex,
            1..=3 => FiberStyle::LcDuplex,
            4 => FiberStyle::LcUniboot,
            5 => FiberStyle::ScSimplex,
            6 => FiberStyle::ScDuplex,
            _ => FiberStyle::Mpo { fibers: if rng.chance(0.7) { 12 } else { 24 } },
        };
        Self::of(style, rng)
    }

    pub fn of(style: FiberStyle, rng: &mut Rng) -> Self {
        let grade = rng.weighted(&[
            (FiberGrade::Os2, 3.0),
            (FiberGrade::Om3, 2.0),
            (FiberGrade::Om4, 2.0),
            (FiberGrade::Om2, 0.7),
            (FiberGrade::Om5, 0.7),
        ]);
        let apc = grade == FiberGrade::Os2 && rng.chance(0.3);
        let boot = match rng.below(4) {
            0 => Vec3::splat(0.85),
            1 => Vec3::splat(0.02),
            _ => grade.housing(apc),
        };
        Self { style, grade, apc, boot }
    }

    pub fn cable_exits(&self) -> Vec<CableExit> {
        let exit = |x: f32, z: f32, d: f32| CableExit::new(Vec3::new(x * MM, 0.0, z * MM), Vec3::Z, d * MM);
        match self.style {
            FiberStyle::LcSimplex => vec![exit(0.0, 21.0, 2.0)],
            FiberStyle::LcDuplex => vec![exit(-3.125, 21.0, 2.0), exit(3.125, 21.0, 2.0)],
            FiberStyle::LcUniboot => vec![exit(0.0, 31.0, 3.0)],
            FiberStyle::ScSimplex => vec![exit(0.0, 30.0, 3.0)],
            FiberStyle::ScDuplex => vec![exit(-6.35, 30.0, 3.0), exit(6.35, 30.0, 3.0)],
            FiberStyle::Mpo { .. } => vec![exit(0.0, 39.0, 3.0)],
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let style = match self.style {
            FiberStyle::LcSimplex => "LC simplex".to_string(),
            FiberStyle::LcDuplex => "LC duplex".to_string(),
            FiberStyle::LcUniboot => "LC duplex uniboot".to_string(),
            FiberStyle::ScSimplex => "SC simplex".to_string(),
            FiberStyle::ScDuplex => "SC duplex".to_string(),
            FiberStyle::Mpo { fibers } => format!("MPO-{fibers}"),
        };
        let polish = if self.apc { "APC" } else { "UPC" };
        let mut part = Part::new("fiber_connector", format!("{style} {polish} connector, {} cord", self.grade.name()));
        let housing = part.material(finish::molded(rng, self.grade.housing(self.apc)));
        let boot = part.material(finish::rubber(rng, self.boot));
        let ceramic = part.material(Material::plastic(Vec3::new(0.88, 0.87, 0.83), 0.25));
        match self.style {
            FiberStyle::LcSimplex => lc(&mut part, housing, boot, ceramic, Vec3::ZERO, true),
            FiberStyle::LcDuplex | FiberStyle::LcUniboot => {
                let uni = self.style == FiberStyle::LcUniboot;
                for x in [-3.125 * MM, 3.125 * MM] {
                    lc(&mut part, housing, boot, ceramic, Vec3::X * x, !uni);
                }
                let clip_color = if rng.chance(0.5) { self.grade.housing(self.apc) } else { Vec3::splat(0.85) };
                let clip = part.material(finish::molded(rng, clip_color));
                part.add(clip, &rounded_box(Vec3::new(-6.0 * MM, 1.6 * MM, 3.5 * MM), Vec3::new(6.0 * MM, 4.4 * MM, 8.5 * MM), 0.6 * MM));
                part.add(clip, &rounded_box(Vec3::new(-6.4 * MM, -2.3 * MM, 4.5 * MM), Vec3::new(-5.5 * MM, 2.4 * MM, 8.0 * MM), 0.3 * MM));
                part.add(clip, &rounded_box(Vec3::new(5.5 * MM, -2.3 * MM, 4.5 * MM), Vec3::new(6.4 * MM, 2.4 * MM, 8.0 * MM), 0.3 * MM));
                if uni {
                    let n = 32;
                    let row = |size: Vec2, round: f32, z: f32| -> Vec<Vec3> {
                        let a = resample(&rounded_rect(size, 1.2 * MM), n);
                        let c = circle(1.7 * MM, n as u32);
                        a.iter().zip(&c).map(|(p, q)| p.lerp(*q, round).extend(z)).collect()
                    };
                    let rows = vec![
                        row(Vec2::new(11.2, 5.0) * MM, 0.0, 8.0 * MM),
                        row(Vec2::new(10.0, 4.6) * MM, 0.2, 14.0 * MM),
                        row(Vec2::new(8.0, 4.0) * MM, 0.7, 24.0 * MM),
                        row(Vec2::new(8.0, 4.0) * MM, 1.0, 32.0 * MM),
                    ];
                    part.add(boot, &loft(&rows));
                    part.hull(hull::cuboid(Vec3::new(-5.6 * MM, -2.5 * MM, 8.0 * MM), Vec3::new(5.6 * MM, 2.5 * MM, 32.0 * MM)));
                }
                part.hull(hull::cuboid(Vec3::new(-6.4 * MM, -2.3 * MM, 3.5 * MM), Vec3::new(6.4 * MM, 4.4 * MM, 8.5 * MM)));
            }
            FiberStyle::ScSimplex => sc(&mut part, housing, boot, ceramic, Vec3::ZERO),
            FiberStyle::ScDuplex => {
                for x in [-6.35 * MM, 6.35 * MM] {
                    sc(&mut part, housing, boot, ceramic, Vec3::X * x);
                }
                let clip = part.material(finish::molded(rng, self.grade.housing(self.apc)));
                part.add(
                    clip,
                    &rounded_box(Vec3::new(-11.0 * MM, -4.4 * MM, 6.0 * MM), Vec3::new(11.0 * MM, -3.4 * MM, 14.0 * MM), 0.3 * MM),
                );
                part.add(
                    clip,
                    &rounded_box(Vec3::new(-11.0 * MM, 3.4 * MM, 6.0 * MM), Vec3::new(11.0 * MM, 4.4 * MM, 14.0 * MM), 0.3 * MM),
                );
            }
            FiberStyle::Mpo { fibers } => mpo(&mut part, housing, boot, ceramic, fibers, rng),
        }
        part
    }
}

fn lc(part: &mut Part, housing: usize, boot: usize, ceramic: usize, at: Vec3, own_boot: bool) {
    let s = 4.4 * MM;
    let body = rounded_rect(Vec2::splat(s), 0.4 * MM).into_iter().map(|p| p + Vec2::new(at.x, at.y)).collect::<Vec<_>>();
    let mouth = rounded_rect(Vec2::splat(2.4 * MM), 0.3 * MM).into_iter().map(|p| p + Vec2::new(at.x, at.y)).collect::<Vec<_>>();
    part.add(housing, &prism(&body, std::slice::from_ref(&mouth), -7.5 * MM, -6.0 * MM, 0.2 * MM));
    part.add(housing, &prism(&body, &[], -6.0 * MM, 5.0 * MM, 0.2 * MM));
    part.add(
        ceramic,
        &cylinder(0.625 * MM, 0.0, 2.0 * MM, 0.15 * MM, 16)
            .transformed(Affine3A::from_translation(at + Vec3::Z * -6.2 * MM) * Affine3A::from_rotation_x(-PI / 2.0)),
    );
    let latch = [
        Vec2::new(-6.8 * MM, 0.5 * s),
        Vec2::new(-6.8 * MM, 0.5 * s + 0.8 * MM),
        Vec2::new(1.5 * MM, 0.5 * s + 2.6 * MM),
        Vec2::new(4.0 * MM, 0.5 * s + 2.8 * MM),
        Vec2::new(4.0 * MM, 0.5 * s + 2.1 * MM),
        Vec2::new(1.5 * MM, 0.5 * s + 1.9 * MM),
        Vec2::new(-5.5 * MM, 0.5 * s),
    ];
    let latch: Vec<Vec2> = latch.iter().map(|p| Vec2::new(p.x + at.z, p.y + at.y)).collect();
    part.add(housing, &crate::mesh::extrude_x(&latch, &[], at.x - 1.3 * MM, at.x + 1.3 * MM, 0.0));
    if own_boot {
        let rows: Vec<Vec<Vec3>> = [(5.0, 4.2, 0.0), (8.0, 3.8, 0.3), (15.0, 3.0, 0.8), (21.0, 2.4, 1.0)]
            .iter()
            .map(|&(z, size, round)| {
                let a = resample(&rounded_rect(Vec2::splat(size * MM), 0.5 * MM), 24);
                let c = circle(0.5 * size * MM, 24);
                a.iter().zip(&c).map(|(p, q)| (p.lerp(*q, round) + Vec2::new(at.x, at.y)).extend(z * MM)).collect()
            })
            .collect();
        part.add(boot, &loft(&rows));
        part.hull(hull::cuboid(at + Vec3::new(-0.5 * s, -0.5 * s, -7.5 * MM), at + Vec3::new(0.5 * s, 0.5 * s + 2.8 * MM, 21.0 * MM)));
    } else {
        part.hull(hull::cuboid(at + Vec3::new(-0.5 * s, -0.5 * s, -7.5 * MM), at + Vec3::new(0.5 * s, 0.5 * s + 2.8 * MM, 5.0 * MM)));
    }
}

fn sc(part: &mut Part, housing: usize, boot: usize, ceramic: usize, at: Vec3) {
    let (w, h) = (7.4 * MM, 9.0 * MM);
    let grip = rounded_rect(Vec2::new(w, h), 0.5 * MM).into_iter().map(|p| p + Vec2::new(at.x, at.y)).collect::<Vec<_>>();
    let mouth = rounded_rect(Vec2::new(5.2 * MM, 6.0 * MM), 0.4 * MM).into_iter().map(|p| p + Vec2::new(at.x, at.y)).collect::<Vec<_>>();
    part.add(housing, &prism(&grip, std::slice::from_ref(&mouth), -10.0 * MM, -7.0 * MM, 0.2 * MM));
    part.add(housing, &prism(&grip, &[], -7.0 * MM, 14.0 * MM, 0.2 * MM));
    for k in 0..5 {
        let z = 3.0 * MM + k as f32 * 2.0 * MM;
        for side in [-1.0f32, 1.0] {
            part.add(
                housing,
                &cuboid(
                    at + Vec3::new(side * 0.5 * w - 0.3 * MM, -2.5 * MM, z),
                    at + Vec3::new(side * 0.5 * w + 0.3 * MM, 2.5 * MM, z + 0.8 * MM),
                ),
            );
        }
    }
    part.add(housing, &cuboid(at + Vec3::new(-MM, 0.5 * h, -9.0 * MM), at + Vec3::new(1.0 * MM, 0.5 * h + 0.8 * MM, 2.0 * MM)));
    part.add(
        ceramic,
        &cylinder(1.25 * MM, 0.0, 3.0 * MM, 0.2 * MM, 20)
            .transformed(Affine3A::from_translation(at + Vec3::Z * -8.5 * MM) * Affine3A::from_rotation_x(-PI / 2.0)),
    );
    let rows: Vec<Vec<Vec3>> = [(14.0, 5.5, 0.0), (18.0, 4.8, 0.4), (30.0, 3.4, 1.0)]
        .iter()
        .map(|&(z, size, round)| {
            let a = resample(&rounded_rect(Vec2::splat(size * MM), 0.6 * MM), 24);
            let c = circle(0.5 * size * MM, 24);
            a.iter().zip(&c).map(|(p, q)| (p.lerp(*q, round) + Vec2::new(at.x, at.y)).extend(z * MM)).collect()
        })
        .collect();
    part.add(boot, &loft(&rows));
    part.hull(hull::cuboid(at + Vec3::new(-0.5 * w, -0.5 * h, -10.0 * MM), at + Vec3::new(0.5 * w, 0.5 * h + 0.8 * MM, 30.0 * MM)));
}

fn mpo(part: &mut Part, housing: usize, boot: usize, ceramic: usize, fibers: u32, rng: &mut Rng) {
    let (w, h) = (12.4 * MM, 7.4 * MM);
    let sleeve = rounded_rect(Vec2::new(w, h), 0.8 * MM);
    let inner = rounded_rect(Vec2::new(10.6 * MM, 6.0 * MM), 0.5 * MM);
    let inner_m = part.material(black_plastic(rng));
    part.add(inner_m, &prism(&inner, &[], -9.0 * MM, 0.0, 0.3 * MM));
    part.add(housing, &prism(&sleeve, std::slice::from_ref(&inner), -2.0 * MM, 14.0 * MM, 0.3 * MM));
    part.add(housing, &prism(&sleeve, &[], 14.0 * MM, 20.0 * MM, 0.3 * MM));
    for k in 0..6 {
        let z = 3.0 * MM + k as f32 * 1.6 * MM;
        part.add(housing, &cuboid(Vec3::new(-0.5 * w - 0.25 * MM, -2.2 * MM, z), Vec3::new(-0.5 * w + 0.2 * MM, 2.2 * MM, z + 0.7 * MM)));
        part.add(housing, &cuboid(Vec3::new(0.5 * w - 0.2 * MM, -2.2 * MM, z), Vec3::new(0.5 * w + 0.25 * MM, 2.2 * MM, z + 0.7 * MM)));
    }
    part.add(housing, &cuboid(Vec3::new(-1.5 * MM, 0.5 * h - 0.2 * MM, -2.0 * MM), Vec3::new(1.5 * MM, 0.5 * h + 0.9 * MM, 10.0 * MM)));
    part.add(ceramic, &cuboid(Vec3::new(-3.2 * MM, -1.25 * MM, -10.0 * MM), Vec3::new(3.2 * MM, 1.25 * MM, -8.5 * MM)));
    let glass = part.material(Material::glass(1.46).roughness(0.05));
    let rows = if fibers > 12 { 2 } else { 1 };
    for row in 0..rows {
        for k in 0..12 {
            let x = (k as f32 - 5.5) * 0.25 * MM;
            let y = (row as f32 - 0.5 * (rows - 1) as f32) * 0.5 * MM;
            part.add(
                glass,
                &cuboid(Vec3::new(x - 0.06 * MM, y - 0.06 * MM, -10.02 * MM), Vec3::new(x + 0.06 * MM, y + 0.06 * MM, -9.9 * MM)),
            );
        }
    }
    let dot = part.material(Material::plastic(Vec3::splat(0.9), 0.5));
    part.add(
        dot,
        &cylinder(0.7 * MM, 0.0, 0.05 * MM, 0.0, 12)
            .transformed(Affine3A::from_translation(Vec3::new(-0.5 * w - 0.01 * MM, 0.0, 6.0 * MM)) * Affine3A::from_rotation_z(PI / 2.0)),
    );
    let n = 32;
    let row = |size: Vec2, round: f32, z: f32| -> Vec<Vec3> {
        let a = resample(&rounded_rect(size, 1.0 * MM), n);
        let c = circle(1.8 * MM, n as u32);
        a.iter().zip(&c).map(|(p, q)| p.lerp(*q, round).extend(z)).collect()
    };
    let rows_b = vec![
        row(Vec2::new(9.0, 5.6) * MM, 0.0, 19.0 * MM),
        row(Vec2::new(8.0, 5.0) * MM, 0.3, 26.0 * MM),
        row(Vec2::new(6.0, 4.4) * MM, 0.8, 36.0 * MM),
        row(Vec2::new(6.0, 4.4) * MM, 1.0, 40.0 * MM),
    ];
    part.add(boot, &loft(&rows_b));
    part.hull(hull::cuboid(Vec3::new(-0.5 * w, -0.5 * h, -10.0 * MM), Vec3::new(0.5 * w, 0.5 * h + 0.9 * MM, 40.0 * MM)));
}

pub fn fiber_connector(rng: &mut Rng) -> Part {
    let s = FiberConnector::sample(rng);
    let mut part = s.build(rng);
    let exits = s.cable_exits();
    let (first, last) = (exits[0], exits[exits.len() - 1]);
    let mut cord = Cable::fiber(exits.len() == 2, first.diameter, s.grade.jacket());
    let split = last.point().x - first.point().x;
    if split > 0.0 {
        cord.section = crate::cabling::kinds::Section::Twin { split: [split, 0.0] };
    }
    let exit = CableExit::new(0.5 * (first.point() + last.point()), first.dir(), first.diameter);
    part.outlet(Outlet::new(exit, cord).length(0.5..2.0).carried(0.85).mate("fiber_connector"));
    part
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fiber_cords_leave_where_the_connectors_say() {
        let mut rng = Rng::new(1);
        let styles = [
            FiberStyle::LcSimplex,
            FiberStyle::LcDuplex,
            FiberStyle::LcUniboot,
            FiberStyle::ScSimplex,
            FiberStyle::ScDuplex,
            FiberStyle::Mpo { fibers: 12 },
        ];
        for style in styles {
            let spec = FiberConnector::of(style, &mut rng);
            let exits = spec.cable_exits();
            let b = spec.build(&mut rng).bounds();
            let z = exits.iter().map(|e| e.point().z).fold(0.0, f32::max);
            assert!(b.max.z >= z - 1e-4 && b.max.z < z + 1.5 * MM, "{style:?}: {b:?}");
            assert!(exits.iter().all(|e| e.point().x > b.min.x && e.point().x < b.max.x && e.dir() == Vec3::Z), "{style:?}");
        }
    }
}
