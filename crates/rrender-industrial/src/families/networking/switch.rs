use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use super::copper::{jack_contacts, jack_opening};
use super::optics::FormFactor;
use super::power::Coupler;
use super::{
    PANEL_CLEARANCE, PANEL_WIDTH, Port, PortKind, RackFinish, black_plastic, cavity, ear_holes, label_face, label_texture, led, perforated,
    print_ink,
};
use crate::finish::gold;
use crate::mesh::{Shape, circle_at, cuboid, cylinder, prism, rect, rounded_box, rounded_rect, slot};
use crate::metric::MM;
use crate::{Part, finish, hull, text};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Uplinks {
    pub count: u32,
    pub form: FormFactor,
}

type Mouth = (Vec2, bool);

type Span = (f32, f32);

#[derive(Clone, Debug)]
pub struct NetworkSwitch {
    pub access: u32,
    pub access_form: Option<FormFactor>,
    pub uplinks: Uplinks,
    pub depth: f32,
    pub console: bool,
    pub modular_psu: bool,
    pub fans: u32,
    pub chassis: RackFinish,
    pub front: Vec3,
    pub lit: f32,
    pub model: String,
}

impl NetworkSwitch {
    pub fn sample(rng: &mut Rng) -> Self {
        let access = *rng.choose(&[8, 16, 24, 24, 48, 48, 48]);
        Self::with_ports(access, rng)
    }

    pub fn with_ports(access: u32, rng: &mut Rng) -> Self {
        let spine = access == 32;
        let access_form = if spine {
            Some(FormFactor::Qsfp28)
        } else if access >= 24 && rng.chance(0.25) {
            Some(if rng.chance(0.6) { FormFactor::SfpPlus } else { FormFactor::Sfp28 })
        } else {
            None
        };
        let uplinks = if spine {
            Uplinks { count: 0, form: FormFactor::SfpPlus }
        } else if access_form.is_some() {
            Uplinks { count: if access >= 48 { 4 } else { *rng.choose(&[4, 6, 8]) }, form: FormFactor::Qsfp28 }
        } else {
            let form = *rng.choose(&[FormFactor::SfpPlus, FormFactor::SfpPlus, FormFactor::Sfp28, FormFactor::Qsfp28, FormFactor::Sfp]);
            let count = if access <= 8 {
                2
            } else if form == FormFactor::Qsfp28 {
                *rng.choose(&[2, 4])
            } else {
                *rng.choose(&[2, 4, 4, 6])
            };
            Uplinks { count, form }
        };
        let small = access <= 16 && access_form.is_none();
        let depth = if small { rng.range(&(220.0..300.0)) } else { rng.range(&(280.0..480.0)) } * MM;
        let front = match rng.below(10) {
            0..=5 => Vec3::splat(rng.range(&(0.012..0.03))),
            6..=8 => Vec3::splat(rng.range(&(0.08..0.18))),
            _ => Vec3::splat(rng.range(&(0.65..0.8))),
        };
        let letters = ["SW", "NX", "GS", "XS", "TX", "DC", "LS"];
        let model = format!(
            "{}-{}{}{}{}",
            rng.choose(&letters),
            access,
            match access_form {
                None => "T",
                Some(FormFactor::Qsfp28) => "Q",
                Some(_) => "S",
            },
            if uplinks.count > 0 { uplinks.count.to_string() } else { String::new() },
            match uplinks.form {
                _ if uplinks.count == 0 => "",
                FormFactor::Qsfp28 => "Q",
                FormFactor::Sfp28 => "Y",
                FormFactor::Sfp => "G",
                _ => "X",
            }
        );
        Self {
            access,
            access_form,
            uplinks,
            depth: (depth / (5.0 * MM)).round() * 5.0 * MM,
            console: !small || rng.chance(0.5),
            modular_psu: !small && rng.chance(0.4),
            fans: if small && rng.chance(0.6) { 0 } else { rng.count(&(2..5)) },
            chassis: if rng.chance(0.6) { RackFinish::Zinc } else { RackFinish::Black },
            front,
            lit: rng.range(&(0.0..0.9)),
            model,
        }
    }

    pub fn width(&self) -> f32 {
        440.0 * MM
    }

    pub fn height(&self) -> f32 {
        43.6 * MM
    }

    pub fn units(&self) -> u32 {
        1
    }

    pub fn holes(&self) -> Vec<Vec2> {
        ear_holes(1)
    }

    fn y0(&self) -> f32 {
        0.5 * PANEL_CLEARANCE
    }

    fn t(&self) -> f32 {
        1.5 * MM
    }

    fn access_layout(&self) -> (Vec<Mouth>, Vec<Span>) {
        let cy = self.y0() + 0.5 * self.height();
        let (pitch, row, group, gap) = match self.access_form {
            None => (14.0 * MM, 13.2 * MM, if self.access <= 16 { 4 } else { 6 }, 5.0 * MM),
            Some(f) => (f.pitch(), f.row_pitch(), if f == FormFactor::Qsfp28 { 8 } else { 6 }, 4.0 * MM),
        };
        let columns = self.access / 2;
        let groups = columns.div_ceil(group);
        let x0 = self.ports_left();
        let mut ports = Vec::new();
        let mut extents = Vec::new();
        for c in 0..columns {
            let g = c / group;
            let x = x0 + (c as f32 + 0.5) * pitch + g as f32 * gap;
            ports.push((Vec2::new(x, cy + 0.5 * row), true));
            ports.push((Vec2::new(x, cy - 0.5 * row), false));
        }
        for g in 0..groups {
            let first = g * group;
            let last = ((g + 1) * group).min(columns) - 1;
            let a = x0 + first as f32 * pitch + g as f32 * gap;
            let b = x0 + (last + 1) as f32 * pitch + g as f32 * gap;
            extents.push((a, b));
        }
        (ports, extents)
    }

    fn ports_left(&self) -> f32 {
        -0.5 * self.width() + if self.access <= 16 { 70.0 * MM } else { 38.0 * MM }
    }

    fn uplink_layout(&self) -> (Vec<Mouth>, Option<Span>) {
        if self.uplinks.count == 0 {
            return (Vec::new(), None);
        }
        let f = self.uplinks.form;
        let (_, extents) = self.access_layout();
        let start = extents.last().map_or(self.ports_left(), |e| e.1) + 10.0 * MM;
        let cy = self.y0() + 0.5 * self.height();
        let stacked = self.uplinks.count >= 4 || f != FormFactor::Qsfp28;
        let columns = if stacked { self.uplinks.count.div_ceil(2) } else { self.uplinks.count };
        let mut ports = Vec::new();
        for c in 0..columns {
            let x = start + (c as f32 + 0.5) * f.pitch();
            if stacked {
                ports.push((Vec2::new(x, cy + 0.5 * f.row_pitch()), true));
                ports.push((Vec2::new(x, cy - 0.5 * f.row_pitch()), false));
            } else {
                ports.push((Vec2::new(x, cy), true));
            }
        }
        (ports, Some((start, start + columns as f32 * f.pitch())))
    }

    fn service_layout(&self) -> Vec<(PortKind, Vec2)> {
        let (_, extents) = self.access_layout();
        let right = self.uplink_layout().1.or(extents.last().copied()).map_or(0.0, |e| e.1);
        if !self.console || right > 0.5 * self.width() - 44.0 * MM {
            return Vec::new();
        }
        let cy = self.y0() + 0.5 * self.height();
        let x = 0.5 * self.width() - 14.0 * MM;
        vec![
            (PortKind::Rj45, Vec2::new(x, cy + 6.6 * MM)),
            (PortKind::Rj45, Vec2::new(x, cy - 6.6 * MM)),
            (PortKind::UsbA, Vec2::new(x - 22.0 * MM, cy - 8.0 * MM)),
        ]
    }

    pub fn ports(&self) -> Vec<Port> {
        let z = self.t();
        let mut out = Vec::new();
        let (access, _) = self.access_layout();
        let kind = self.access_form.map_or(PortKind::Rj45, |f| f.port());
        for (c, up) in access {
            out.push(Port::facing_front(kind, c.extend(z), up));
        }
        let (up_ports, _) = self.uplink_layout();
        for (c, up) in up_ports {
            out.push(Port::facing_front(self.uplinks.form.port(), c.extend(z), up));
        }
        for (kind, c) in self.service_layout() {
            out.push(Port::facing_front(kind, c.extend(z), kind != PortKind::Rj45 || c.y > self.y0() + 0.5 * self.height()));
        }
        for c in self.inlets() {
            out.push(Port { kind: PortKind::C14, at: Affine3A::from_translation(c) * Affine3A::from_rotation_y(std::f32::consts::PI) });
        }
        out
    }

    fn inlets(&self) -> Vec<Vec3> {
        let cy = self.y0() + 0.5 * self.height();
        let back = -self.depth;
        if self.modular_psu {
            self.psu_bays().iter().map(|&(x0, x1)| Vec3::new(0.5 * (x0 + x1) + 0.2 * (x1 - x0), cy, back - 1.0 * MM)).collect()
        } else {
            vec![Vec3::new(0.5 * self.width() - 40.0 * MM, cy, back)]
        }
    }

    fn psu_bays(&self) -> Vec<(f32, f32)> {
        let w = 72.0 * MM;
        let right = 0.5 * self.width() - 8.0 * MM;
        vec![(right - 2.0 * w - 4.0 * MM, right - w - 4.0 * MM), (right - w, right)]
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let access = match self.access_form {
            None => format!("{} RJ45", self.access),
            Some(f) => format!("{} {}", self.access, f.name()),
        };
        let uplinks =
            if self.uplinks.count > 0 { format!(", {} {} uplinks", self.uplinks.count, self.uplinks.form.name()) } else { String::new() };
        let mut part = Part::new(
            "network_switch",
            format!(
                "1U switch {}, {access}{uplinks}{}, {}",
                self.model,
                if self.modular_psu { ", dual PSU" } else { "" },
                if self.fans == 0 { "fanless" } else { "fans" }
            ),
        );
        let (w, h, t) = (self.width(), self.height(), self.t());
        let y0 = self.y0();
        let y1 = y0 + h;
        let cy = y0 + 0.5 * h;
        let depth = self.depth;
        let chassis_m = self.chassis.material(rng);
        let chassis = part.material(chassis_m.clone());
        let front_m = part.material(finish::paint(rng, self.front));
        let dark = part.material(cavity());
        let gold_m = part.material(gold());
        let tin = part.material(finish::tin(rng));
        let light_ink = self.front.max_element() < 0.4;
        let ink = part.material(print_ink(if light_ink { Vec3::splat(0.85) } else { Vec3::splat(0.03) }));

        let (access, extents) = self.access_layout();
        let (up_ports, up_extent) = self.uplink_layout();
        let rows_h = |form: Option<FormFactor>| match form {
            None => 2.0 * 13.2 * MM + 1.0 * MM,
            Some(f) => 2.0 * f.row_pitch() - 0.5 * MM,
        };
        let mut cutouts: Vec<Vec<Vec2>> = extents
            .iter()
            .map(|&(a, b)| {
                rect(
                    Vec2::new(a - 0.3 * MM, cy - 0.5 * rows_h(self.access_form)),
                    Vec2::new(b + 0.3 * MM, cy + 0.5 * rows_h(self.access_form)),
                )
            })
            .collect();
        if let Some((a, b)) = up_extent {
            let stacked = up_ports.len() as u32 > (b - a).div_euclid(self.uplinks.form.pitch() - 0.01 * MM) as u32;
            let hh = if stacked { 0.5 * rows_h(Some(self.uplinks.form)) } else { 0.5 * self.uplinks.form.opening().y + 1.0 * MM };
            cutouts.push(rect(Vec2::new(a - 0.3 * MM, cy - hh), Vec2::new(b + 0.3 * MM, cy + hh)));
        }
        let services = self.service_layout();
        for &(kind, c) in &services {
            match kind {
                PortKind::UsbA => cutouts.push(rect(c - Vec2::new(7.0, 3.3) * MM, c + Vec2::new(7.0, 3.3) * MM)),
                _ => cutouts.push(rect(c - Vec2::new(8.0, 6.3) * MM, c + Vec2::new(8.0, 6.3) * MM)),
            }
        }
        let face = rect(Vec2::new(-0.5 * w, y0), Vec2::new(0.5 * w, y1));
        part.add(front_m, &prism(&face, &cutouts, 0.0, t, 0.2 * MM));
        for side in [-1.0f32, 1.0] {
            let (a, b) = (side * 0.5 * w, side * 0.5 * PANEL_WIDTH);
            let holes: Vec<Vec<Vec2>> = ear_holes(1)
                .into_iter()
                .filter(|p| p.x * side > 0.0)
                .map(|c| slot(c - Vec2::X * 1.8 * MM, c + Vec2::X * 1.8 * MM, 3.3 * MM, 4))
                .collect();
            part.add(chassis, &prism(&rect(Vec2::new(a.min(b), y0), Vec2::new(a.max(b), y1)), &holes, 0.0, t, 0.0));
            let x = side * (0.5 * w + 0.75 * MM);
            part.add(chassis, &cuboid(Vec3::new(x - 0.75 * MM, y0 + 3.0 * MM, -45.0 * MM), Vec3::new(x + 0.75 * MM, y1 - 3.0 * MM, 0.0)));
            let screw = part.material(finish::black_oxide(rng));
            for z in [-12.0 * MM, -32.0 * MM] {
                part.add(
                    screw,
                    &cylinder(2.6 * MM, 0.0, 1.2 * MM, 0.4 * MM, 16).transformed(
                        Affine3A::from_translation(Vec3::new(x + side * 0.75 * MM, cy, z))
                            * Affine3A::from_rotation_z(-side * std::f32::consts::FRAC_PI_2),
                    ),
                );
            }
        }
        let wall = 1.0 * MM;
        for (lo, hi) in [
            (Vec3::new(-0.5 * w, y0, -depth), Vec3::new(0.5 * w, y0 + wall, 0.0)),
            (Vec3::new(-0.5 * w, y1 - wall, -depth), Vec3::new(0.5 * w, y1, 0.0)),
            (Vec3::new(-0.5 * w, y0, -depth), Vec3::new(-0.5 * w + wall, y1, 0.0)),
            (Vec3::new(0.5 * w - wall, y0, -depth), Vec3::new(0.5 * w, y1, 0.0)),
        ] {
            part.add(chassis, &cuboid(lo, hi));
        }
        let fan_d = 40.0 * MM;
        let psu_left = if self.modular_psu { self.psu_bays()[0].0 } else { 0.5 * w - 70.0 * MM };
        let fans: Vec<Vec2> = (0..self.fans).map(|k| Vec2::new(psu_left - 30.0 * MM - k as f32 * (fan_d + 8.0 * MM), cy)).collect();
        let mut back_holes: Vec<Vec<Vec2>> = fans.iter().map(|&c| circle_at(c, 0.5 * fan_d, 40)).collect();
        if !self.modular_psu {
            back_holes.extend(self.inlets().iter().map(|c| inlet_recess(*c)));
        }
        part.add(
            chassis,
            &prism(
                &rect(Vec2::new(-0.5 * w + wall, y0 + wall), Vec2::new(0.5 * w - wall, y1 - wall)),
                &back_holes,
                -depth,
                -depth + wall,
                0.0,
            ),
        );
        let vents = perforated(&mut part, chassis_m.clone(), 3.0 * MM, 0.6);
        let vents = part.material(vents);
        for side in [-1.0f32, 1.0] {
            let x = side * (0.5 * w + 0.02 * MM);
            for (za, zb) in [(-60.0 * MM, -20.0 * MM), (-depth + 15.0 * MM, -depth + 55.0 * MM)] {
                let field = crate::mesh::extrude_x(
                    &rect(Vec2::new(za, y0 + 8.0 * MM), Vec2::new(zb, y1 - 8.0 * MM)),
                    &[],
                    x - 0.01 * MM,
                    x + 0.01 * MM,
                    0.0,
                );
                part.add(vents, &field);
                part.add(
                    dark,
                    &crate::mesh::extrude_x(
                        &rect(Vec2::new(za, y0 + 8.0 * MM), Vec2::new(zb, y1 - 8.0 * MM)),
                        &[],
                        x - side * 1.0 * MM - 0.01 * MM,
                        x - side * 1.0 * MM + 0.01 * MM,
                        0.0,
                    ),
                );
            }
        }
        let rating = label_texture(
            &[format!("MODEL {}", self.model), "100-240V~ 50/60HZ 2A".to_string(), format!("SN {:010}", rng.below(1 << 30))],
            256,
            96,
            Some(rng.below(1 << 30) as u64),
            Vec3::splat(0.02),
            Vec3::splat(0.85),
        );
        let id = part.texture(rating);
        let label = part.material(Material::plastic(Vec3::ONE, 0.4).base_texture(id));
        let lw = 80.0 * MM;
        let shape = label_face(Vec3::new(-0.5 * lw, -15.0 * MM, 0.0), Vec3::new(0.5 * lw, 15.0 * MM, 0.05 * MM));
        part.add(
            label,
            &shape.transformed(
                Affine3A::from_translation(Vec3::new(0.25 * w, y1, -0.5 * depth)) * Affine3A::from_rotation_x(-std::f32::consts::FRAC_PI_2),
            ),
        );

        let face_z = t;
        let lit = |rng: &mut Rng| rng.f32() < self.lit;
        let led_green = part.material(led(Vec3::new(0.1, 0.9, 0.2), true));
        let led_amber = part.material(led(Vec3::new(1.0, 0.55, 0.05), true));
        let led_off = part.material(led(Vec3::new(0.3, 0.8, 0.3), false));
        let rj45_depth = 16.0 * MM;
        match self.access_form {
            None => {
                for &(a, b) in &extents {
                    let mouths: Vec<Vec<Vec2>> =
                        access.iter().filter(|(c, _)| c.x > a && c.x < b).map(|(c, up)| jack_opening(*c, *up)).collect();
                    let block = rect(Vec2::new(a, cy - 0.5 * rows_h(None)), Vec2::new(b, cy + 0.5 * rows_h(None)));
                    part.add(tin, &prism(&block, &mouths, -rj45_depth, face_z - 0.3 * MM, 0.0));
                    part.add(dark, &prism(&block, &[], -rj45_depth - 1.0 * MM, -rj45_depth + 0.2 * MM, 0.0));
                }
                for (c, up) in &access {
                    jack_contacts(&mut part, gold_m, *c, *up, -rj45_depth);
                    let s = if *up { 1.0 } else { -1.0 };
                    for (k, dx) in [-4.6 * MM, 4.6 * MM].iter().enumerate() {
                        let p = *c + Vec2::new(*dx, s * 4.4 * MM);
                        let m = if lit(rng) { if k == 0 { led_green } else { led_amber } } else { led_off };
                        part.add(
                            m,
                            &cuboid(
                                Vec3::new(p.x - 0.9 * MM, p.y - 0.6 * MM, face_z - 0.5 * MM),
                                Vec3::new(p.x + 0.9 * MM, p.y + 0.6 * MM, face_z - 0.25 * MM),
                            ),
                        );
                    }
                }
            }
            Some(f) => cage_fronts(&mut part, (tin, dark), &access, f, face_z, (led_green, led_off), &extents, cy, rng, self.lit),
        }
        if let Some(extent) = up_extent {
            cage_fronts(&mut part, (tin, dark), &up_ports, self.uplinks.form, face_z, (led_green, led_off), &[extent], cy, rng, self.lit);
        }
        let black = part.material(black_plastic(rng));
        for &(kind, c) in &services {
            match kind {
                PortKind::UsbA => {
                    let shell = rect(c - Vec2::new(6.6, 2.9) * MM, c + Vec2::new(6.6, 2.9) * MM);
                    let mouth = rect(c - Vec2::new(6.0, 2.5) * MM, c + Vec2::new(6.0, 2.5) * MM);
                    part.add(tin, &prism(&shell, std::slice::from_ref(&mouth), -12.0 * MM, face_z - 0.2 * MM, 0.0));
                    part.add(dark, &prism(&mouth, &[], -12.05 * MM, -11.8 * MM, 0.0));
                    part.add(
                        black,
                        &cuboid(
                            Vec3::new(c.x - 5.6 * MM, c.y - 2.5 * MM, -11.8 * MM),
                            Vec3::new(c.x + 5.6 * MM, c.y - 0.6 * MM, -2.0 * MM),
                        ),
                    );
                }
                _ => {
                    let up = c.y > cy;
                    let body = rect(c - Vec2::new(7.9, 6.2) * MM, c + Vec2::new(7.9, 6.2) * MM);
                    let mouth = jack_opening(c, up);
                    let m = if up { part.material(finish::molded(rng, Vec3::new(0.05, 0.2, 0.55))) } else { black };
                    part.add(m, &prism(&body, std::slice::from_ref(&mouth), -rj45_depth, face_z - 0.2 * MM, 0.0));
                    part.add(dark, &prism(&mouth, &[], -rj45_depth - 0.05 * MM, -rj45_depth + 0.2 * MM, 0.0));
                    jack_contacts(&mut part, gold_m, c, up, -rj45_depth);
                }
            }
        }
        let face = |at: Vec3| Affine3A::from_cols(Vec3::X.into(), Vec3::Z.into(), Vec3::NEG_Y.into(), at.into());
        let mut legends = Shape::new();
        let all: Vec<(Vec2, bool)> = access.iter().chain(&up_ports).copied().collect();
        let (top_off, bottom_off) = match self.access_form {
            None => (6.4 * MM, 6.4 * MM),
            Some(f) => (0.5 * f.opening().y + 2.0 * MM, 0.5 * f.opening().y + 2.0 * MM),
        };
        for (i, (c, _)) in all.iter().enumerate() {
            let above = c.y >= cy;
            let y = if above { c.y + top_off + 1.0 * MM } else { c.y - bottom_off - 1.0 * MM };
            if y < y1 - 1.2 * MM && y > y0 + 1.2 * MM {
                legends.append(&text::marking(&[format!("{}", i + 1)], 1.4 * MM, face(Vec3::new(c.x, y, face_z))));
            }
        }
        let left = -0.5 * w + 6.0 * MM;
        legends.append(&text::marking(
            std::slice::from_ref(&self.model),
            2.4 * MM,
            face(Vec3::new(left + 0.5 * text::stroke_width(&self.model, 0.0) + 14.0 * MM, y1 - 6.0 * MM, face_z)),
        ));
        let status = ["PWR", "SYS", "FAN"];
        for (k, name) in status.iter().enumerate() {
            let y = y1 - 14.0 * MM - k as f32 * 7.5 * MM;
            legends.append(&text::marking(&[name.to_string()], 1.5 * MM, face(Vec3::new(left + 9.0 * MM, y, face_z))));
            let m = if k == 0 || rng.chance(0.8) { led_green } else { led_amber };
            part.add(
                m,
                &cylinder(1.1 * MM, 0.0, 0.6 * MM, 0.2 * MM, 12).transformed(
                    Affine3A::from_translation(Vec3::new(left + 1.5 * MM, y, face_z - 0.2 * MM))
                        * Affine3A::from_rotation_x(std::f32::consts::FRAC_PI_2),
                ),
            );
        }
        if self.console {
            let x = 0.5 * w - 14.0 * MM;
            legends.append(&text::marking(&["CON".to_string()], 1.4 * MM, face(Vec3::new(x, y1 - 1.8 * MM, face_z))));
            legends.append(&text::marking(&["MGMT".to_string()], 1.4 * MM, face(Vec3::new(x, y0 + 1.8 * MM, face_z))));
        }
        part.add(ink, &legends);

        let back = -depth;
        let grille = perforated(&mut part, chassis_m, 2.6 * MM, 0.7);
        let grille = part.material(grille);
        let fan_m = part.material(black_plastic(rng));
        for &c in &fans {
            let x = c.x;
            part.add(grille, &prism(&circle_at(c, 0.5 * fan_d, 40), &[], back - 0.06 * MM, back - 0.02 * MM, 0.0));
            part.add(
                fan_m,
                &cylinder(9.0 * MM, 0.0, 4.0 * MM, 0.5 * MM, 24).transformed(
                    Affine3A::from_translation(Vec3::new(x, cy, back + 5.0 * MM)) * Affine3A::from_rotation_x(-std::f32::consts::FRAC_PI_2),
                ),
            );
            for b in 0..7 {
                let a = b as f32 * std::f32::consts::TAU / 7.0;
                let blade = cuboid(Vec3::new(8.0 * MM, -3.5 * MM, -0.5 * MM), Vec3::new(19.0 * MM, 3.5 * MM, 0.5 * MM));
                part.add(
                    fan_m,
                    &blade.transformed(
                        Affine3A::from_translation(Vec3::new(x, cy, back + 3.0 * MM))
                            * Affine3A::from_rotation_z(a)
                            * Affine3A::from_rotation_x(0.5),
                    ),
                );
            }
        }
        if self.modular_psu {
            for (x0, x1) in self.psu_bays() {
                let face_r = rect(Vec2::new(x0, y0 + 2.0 * MM), Vec2::new(x1, y1 - 2.0 * MM));
                let holes: Vec<Vec<Vec2>> = self.inlets().iter().filter(|c| c.x > x0 && c.x < x1).map(|c| inlet_recess(*c)).collect();
                part.add(dark, &prism(&face_r, &holes, back - 1.0 * MM, back - 0.05 * MM, 0.0));
                let field = rect(Vec2::new(x0 + 3.0 * MM, y0 + 5.0 * MM), Vec2::new(x0 + 0.45 * (x1 - x0), y1 - 5.0 * MM));
                part.add(grille, &prism(&field, &[], back - 1.2 * MM, back - 1.05 * MM, 0.0));
                let handle_m = part.material(black_plastic(rng));
                let path = [
                    Vec3::new(x0 + 6.0 * MM, cy - 9.0 * MM, back),
                    Vec3::new(x0 + 6.0 * MM, cy - 9.0 * MM, back - 14.0 * MM),
                    Vec3::new(x0 + 6.0 * MM, cy + 9.0 * MM, back - 14.0 * MM),
                    Vec3::new(x0 + 6.0 * MM, cy + 9.0 * MM, back),
                ];
                part.add(handle_m, &crate::cabling::path::round(&crate::cabling::path::rounded(&path, 3.0 * MM), 2.0 * MM));
                let latch = part.material(finish::molded(rng, Vec3::new(0.02, 0.15, 0.6)));
                part.add(
                    latch,
                    &rounded_box(
                        Vec3::new(x1 - 9.0 * MM, y0 + 4.0 * MM, back - 2.5 * MM),
                        Vec3::new(x1 - 3.0 * MM, y0 + 12.0 * MM, back),
                        0.5 * MM,
                    ),
                );
                part.add(
                    led_green,
                    &cylinder(1.0 * MM, 0.0, 0.5 * MM, 0.1 * MM, 12).transformed(
                        Affine3A::from_translation(Vec3::new(x1 - 6.0 * MM, y1 - 6.0 * MM, back))
                            * Affine3A::from_rotation_x(-std::f32::consts::FRAC_PI_2),
                    ),
                );
            }
            part.hull(hull::cuboid(
                Vec3::new(self.psu_bays()[0].0 + 4.0 * MM, cy - 11.0 * MM, back - 16.0 * MM),
                Vec3::new(self.psu_bays()[1].0 + 8.0 * MM, cy + 11.0 * MM, back),
            ));
        }
        for c in self.inlets() {
            inlet(&mut part, c, rng);
        }
        let stud = part.material(finish::brass(rng, finish::Grain::None));
        part.add(
            stud,
            &cylinder(2.0 * MM, 0.0, 8.0 * MM, 0.3 * MM, 16).transformed(
                Affine3A::from_translation(Vec3::new(-0.5 * w + 15.0 * MM, cy, back))
                    * Affine3A::from_rotation_x(-std::f32::consts::FRAC_PI_2),
            ),
        );

        part.hull(hull::cuboid(Vec3::new(-0.5 * w, y0, back - 8.0 * MM), Vec3::new(0.5 * w, y1, t)));
        for side in [-1.0f32, 1.0] {
            let (a, b) = (side * 0.5 * w, side * 0.5 * PANEL_WIDTH);
            part.hull(hull::cuboid(Vec3::new(a.min(b), y0, 0.0), Vec3::new(a.max(b), y1, t)));
        }
        part
    }
}

#[allow(clippy::too_many_arguments)]
fn cage_fronts(
    part: &mut Part,
    (tin, dark): (usize, usize),
    ports: &[(Vec2, bool)],
    form: FormFactor,
    face_z: f32,
    (on, off): (usize, usize),
    extents: &[(f32, f32)],
    cy: f32,
    rng: &mut Rng,
    lit: f32,
) {
    let o = form.opening();
    let depth = form.cage_depth();
    for &(a, b) in extents {
        let inside: Vec<&(Vec2, bool)> = ports.iter().filter(|(c, _)| c.x > a && c.x < b).collect();
        let ys: Vec<f32> = inside.iter().map(|(c, _)| c.y).collect();
        let lo = ys.iter().copied().fold(f32::MAX, f32::min) - 0.5 * o.y - 0.5 * MM;
        let hi = ys.iter().copied().fold(f32::MIN, f32::max) + 0.5 * o.y + 0.5 * MM;
        let mouths: Vec<Vec<Vec2>> = inside.iter().map(|(c, _)| rect(*c - 0.5 * o, *c + 0.5 * o)).collect();
        let block = rect(Vec2::new(a, lo), Vec2::new(b, hi));
        part.add(tin, &prism(&block, &mouths, -depth, face_z - 0.3 * MM, 0.0));
        part.add(dark, &prism(&block, &[], -depth - 0.5 * MM, -depth + 6.0 * MM, 0.0));
        for (c, _) in &inside {
            let stacked = ys.iter().any(|&y| (y - c.y).abs() > 1.0 * MM);
            if stacked && c.y < cy {
                continue;
            }
            let y = if stacked { cy } else { c.y + 0.5 * o.y + 1.4 * MM };
            for dx in [-0.25 * o.x, 0.25 * o.x] {
                let m = if rng.f32() < lit { on } else { off };
                part.add(
                    m,
                    &cuboid(
                        Vec3::new(c.x + dx - 0.8 * MM, y - 0.7 * MM, face_z - 0.4 * MM),
                        Vec3::new(c.x + dx + 0.8 * MM, y + 0.7 * MM, face_z + 0.1 * MM),
                    ),
                );
            }
        }
    }
}

fn inlet_recess(c: Vec3) -> Vec<Vec2> {
    Coupler::C13.outline().iter().map(|p| Vec2::new(c.x - 1.02 * p.x, c.y + 1.02 * p.y)).collect()
}

pub(super) fn inlet(part: &mut Part, c: Vec3, rng: &mut Rng) {
    let body = part.material(black_plastic(rng));
    let dark = part.material(cavity());
    let pins = part.material(finish::nickel(rng));
    let recess = inlet_recess(c);
    let flange = rounded_rect(Vec2::new(32.0, 24.0) * MM, 1.5 * MM).into_iter().map(|p| p + Vec2::new(c.x, c.y)).collect::<Vec<_>>();
    let sleeve = crate::mesh::offset(&recess, 1.2 * MM);
    part.add(body, &prism(&flange, std::slice::from_ref(&recess), c.z - 1.5 * MM, c.z, 0.3 * MM));
    part.add(body, &prism(&sleeve, std::slice::from_ref(&recess), c.z, c.z + 8.0 * MM, 0.0));
    part.add(dark, &prism(&sleeve, &[], c.z + 8.0 * MM, c.z + 8.5 * MM, 0.0));
    for (p, size) in Coupler::C14.pins() {
        let q = Vec2::new(c.x - p.x, c.y + p.y);
        part.add(
            pins,
            &cuboid(
                Vec3::new(q.x - 0.5 * size.x, q.y - 0.5 * size.y, c.z + 1.0 * MM),
                Vec3::new(q.x + 0.5 * size.x, q.y + 0.5 * size.y, c.z + 8.0 * MM),
            ),
        );
    }
}

pub fn network_switch(rng: &mut Rng) -> Part {
    NetworkSwitch::sample(rng).build(rng)
}
