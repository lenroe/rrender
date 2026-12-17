use std::f32::consts::PI;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use super::{OPENING, PANEL_WIDTH, Port, PortKind, RackFinish, U, black_plastic, cavity, front_panel, panel_height, print_ink};
use crate::cabling::{CableExit, Outlet};
use crate::finish::gold;
use crate::mesh::{Corner, Shape, circle, cuboid, cylinder, extrude_x, loft, prism, rect, rounded, rounded_box, rounded_rect, sweep};
use crate::metric::MM;
use crate::{Joint, Part, finish, hull, text};

const PLUG: Vec2 = Vec2::new(11.6 * MM, 6.5 * MM);
const CONTACT_PITCH: f32 = 1.02 * MM;

pub(super) fn jack_opening(at: Vec2, latch_up: bool) -> Vec<Vec2> {
    let (ow, oh) = (0.5 * 11.7 * MM, 0.5 * 6.6 * MM);
    let (sw, sh) = (0.5 * 6.2 * MM, 1.7 * MM);
    let s = if latch_up { 1.0 } else { -1.0 };
    let pts = [
        Vec2::new(-ow, -oh),
        Vec2::new(ow, -oh),
        Vec2::new(ow, oh),
        Vec2::new(sw, oh),
        Vec2::new(sw, oh + sh),
        Vec2::new(-sw, oh + sh),
        Vec2::new(-sw, oh),
        Vec2::new(-ow, oh),
    ];
    pts.iter().map(|p| at + Vec2::new(p.x, s * p.y)).collect()
}

pub(super) fn jack_contacts(part: &mut Part, gold_m: usize, at: Vec2, latch_up: bool, z_back: f32) {
    let s = if latch_up { -1.0 } else { 1.0 };
    let edge = at.y + s * 3.3 * MM;
    for i in 0..8 {
        let x = at.x + (i as f32 - 3.5) * CONTACT_PITCH;
        let path = [
            Vec3::new(x, edge, z_back + 0.2 * MM),
            Vec3::new(x, edge - s * 2.0 * MM, z_back + 5.0 * MM),
            Vec3::new(x, edge - s * 1.1 * MM, z_back + 7.5 * MM),
        ];
        part.add(gold_m, &sweep(&path, &circle(0.2 * MM, 6), false, true, Vec3::X));
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Category {
    Cat5e,
    Cat6,
    Cat6a,
}

impl Category {
    pub fn name(self) -> &'static str {
        match self {
            Category::Cat5e => "Cat5e",
            Category::Cat6 => "Cat6",
            Category::Cat6a => "Cat6A",
        }
    }

    pub fn sample(rng: &mut Rng) -> Self {
        rng.weighted(&[(Category::Cat5e, 2.0), (Category::Cat6, 4.0), (Category::Cat6a, 2.0)])
    }
}

pub fn cord_color(rng: &mut Rng) -> Vec3 {
    *rng.choose(&[
        Vec3::new(0.02, 0.12, 0.5),
        Vec3::new(0.02, 0.12, 0.5),
        Vec3::splat(0.35),
        Vec3::new(0.8, 0.6, 0.02),
        Vec3::new(0.55, 0.02, 0.02),
        Vec3::new(0.02, 0.35, 0.06),
        Vec3::new(0.8, 0.25, 0.02),
        Vec3::splat(0.02),
        Vec3::splat(0.8),
        Vec3::new(0.25, 0.04, 0.4),
    ])
}

#[derive(Clone, Debug)]
pub struct Rj45Plug {
    pub category: Category,
    pub shielded: bool,
    pub boot: Option<Vec3>,
    pub jacket: Vec3,
    pub cable: f32,
}

impl Rj45Plug {
    pub fn sample(rng: &mut Rng) -> Self {
        let category = Category::sample(rng);
        let color = cord_color(rng);
        let boot = rng.chance(0.85).then_some(color);
        let cable = match category {
            Category::Cat5e => rng.range(&(5.2..5.8)),
            Category::Cat6 => rng.range(&(5.8..6.4)),
            Category::Cat6a => rng.range(&(6.2..7.5)),
        } * MM;
        Self { category, shielded: category == Category::Cat6a && rng.chance(0.7), boot, jacket: color, cable }
    }

    pub fn insertion(&self) -> f32 {
        14.5 * MM
    }

    pub fn cable_start(&self) -> Vec3 {
        Vec3::new(0.0, 0.0, if self.boot.is_some() { 30.0 * MM } else { 9.0 * MM })
    }

    pub fn cable_exit(&self) -> CableExit {
        let at = if self.boot.is_some() { self.cable_start() } else { Vec3::Z * 7.0 * MM };
        CableExit::new(at, Vec3::Z, self.cable)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mut part = Part::new(
            "rj45_plug",
            format!(
                "RJ45 plug {}{}, {}",
                self.category.name(),
                if self.shielded { " shielded" } else { "" },
                if self.boot.is_some() { "snagless boot" } else { "bare" },
            ),
        );
        let clear = part.material(Material::glass(1.58).roughness(rng.range(&(0.05..0.2))).tint(Vec3::new(0.96, 0.97, 0.98)));
        let gold_m = part.material(gold());
        let (z0, z1) = (-self.insertion(), 7.0 * MM);
        let (hw, hh) = (0.5 * PLUG.x, 0.5 * PLUG.y);
        let body = rounded_rect(PLUG, 0.5 * MM);
        let slot_zone = -10.5 * MM;
        part.add(clear, &prism(&body, &[], slot_zone, z1, 0.3 * MM));
        let mut front = vec![Vec2::new(-hw + 0.5 * MM, hh), Vec2::new(-hw, hh - 0.5 * MM), Vec2::new(-hw, -hh)];
        for i in 0..8 {
            let x = (i as f32 - 3.5) * CONTACT_PITCH;
            front.extend([
                Vec2::new(x - 0.3 * MM, -hh),
                Vec2::new(x - 0.3 * MM, -hh + 0.9 * MM),
                Vec2::new(x + 0.3 * MM, -hh + 0.9 * MM),
                Vec2::new(x + 0.3 * MM, -hh),
            ]);
        }
        front.extend([Vec2::new(hw, -hh), Vec2::new(hw, hh - 0.5 * MM), Vec2::new(hw - 0.5 * MM, hh)]);
        part.add(clear, &prism(&front, &[], z0, slot_zone, 0.15 * MM));
        for i in 0..8 {
            let x = (i as f32 - 3.5) * CONTACT_PITCH;
            part.add(
                gold_m,
                &cuboid(Vec3::new(x - 0.18 * MM, -hh + 0.15 * MM, z0 + 0.3 * MM), Vec3::new(x + 0.18 * MM, -hh + 0.85 * MM, z0 + 4.0 * MM)),
            );
        }
        let colors = [
            Vec3::new(0.85, 0.6, 0.4),
            Vec3::new(0.8, 0.25, 0.02),
            Vec3::new(0.6, 0.8, 0.6),
            Vec3::new(0.02, 0.1, 0.5),
            Vec3::new(0.6, 0.65, 0.85),
            Vec3::new(0.02, 0.35, 0.06),
            Vec3::new(0.75, 0.65, 0.55),
            Vec3::new(0.25, 0.12, 0.04),
        ];
        for (i, c) in colors.iter().enumerate() {
            let x = (i as f32 - 3.5) * CONTACT_PITCH;
            let wire = part.material(Material::plastic(*c, 0.4));
            let start = Vec3::new(0.25 * x, 0.6 * MM * ((i % 2) as f32 - 0.5), z1 - 0.5 * MM);
            let path = [start, Vec3::new(0.9 * x, -0.6 * MM, -MM), Vec3::new(x, -hh + 1.6 * MM, z0 + 3.0 * MM)];
            part.add(wire, &sweep(&path, &circle(0.42 * MM, 8), false, true, Vec3::Y));
        }
        let latch = [
            Vec2::new(z0 + 1.0 * MM, hh - 0.2 * MM),
            Vec2::new(z0 + 1.0 * MM, hh + 0.6 * MM),
            Vec2::new(z0 + 4.0 * MM, hh + 1.4 * MM),
            Vec2::new(z0 + 4.5 * MM, hh + 2.1 * MM),
            Vec2::new(z0 + 5.5 * MM, hh + 2.1 * MM),
            Vec2::new(-MM, hh + 3.1 * MM),
            Vec2::new(-MM, hh + 2.4 * MM),
            Vec2::new(z0 + 4.0 * MM, hh + 0.5 * MM),
        ];
        part.add(clear, &extrude_x(&latch, &[], -3.0 * MM, 3.0 * MM, 0.0));
        let mut top = hh + 3.1 * MM;
        if self.shielded {
            let shell = part.material(finish::nickel(rng));
            let outer = rounded_rect(PLUG + Vec2::splat(0.5 * MM), 0.7 * MM);
            part.add(shell, &prism(&outer, std::slice::from_ref(&body), z0 + 5.0 * MM, z1, 0.0));
        }
        part.hull(hull::cuboid(Vec3::new(-hw - 0.25 * MM, -hh - 0.25 * MM, z0), Vec3::new(hw + 0.25 * MM, hh + 0.25 * MM, z1)));
        part.hull(hull::cuboid(Vec3::new(-3.0 * MM, hh, z0 + 1.0 * MM), Vec3::new(3.0 * MM, top, -MM)));
        let start = self.cable_start();
        if let Some(color) = self.boot {
            let boot = part.material(finish::rubber(rng, color));
            let n = 32;
            let r = 0.5 * self.cable + 0.6 * MM;
            let row = |size: Vec2, round: f32, z: f32| -> Vec<Vec3> {
                let a = super::optics::resample(&rounded_rect(size, 1.0 * MM), n);
                let c = circle(r, n as u32);
                a.iter().zip(&c).map(|(p, q)| p.lerp(*q, round).extend(z)).collect()
            };
            let rows = vec![
                row(PLUG + Vec2::splat(1.0 * MM), 0.0, 5.0 * MM),
                row(PLUG + Vec2::splat(1.2 * MM), 0.15, 9.0 * MM),
                row(PLUG + Vec2::new(0.0, 0.5 * MM), 0.6, 18.0 * MM),
                row(PLUG, 1.0, start.z),
            ];
            part.add(boot, &loft(&rows));
            let hood = [
                Vec2::new(-2.5 * MM, hh + 3.4 * MM),
                Vec2::new(-2.0 * MM, hh + 4.0 * MM),
                Vec2::new(8.0 * MM, hh + 2.4 * MM),
                Vec2::new(8.0 * MM, hh),
                Vec2::new(0.0, hh),
            ];
            part.add(
                boot,
                &extrude_x(
                    &rounded(&hood, &[Corner::Sharp, Corner::Fillet(0.5 * MM), Corner::Fillet(2.0 * MM)], true),
                    &[],
                    -3.8 * MM,
                    3.8 * MM,
                    0.3 * MM,
                ),
            );
            top = top.max(hh + 4.0 * MM);
            part.hull(hull::cuboid(
                Vec3::new(-0.5 * PLUG.x - 0.6 * MM, -0.5 * PLUG.y - 0.6 * MM, 5.0 * MM),
                Vec3::new(0.5 * PLUG.x + 0.6 * MM, hh + 2.4 * MM, start.z),
            ));
            part.hull(hull::cuboid(Vec3::new(-3.8 * MM, hh, -2.5 * MM), Vec3::new(3.8 * MM, top, 8.0 * MM)));
        } else {
            let relief = part.material(Material::glass(1.58).roughness(0.15));
            part.add(relief, &cuboid(Vec3::new(-2.5 * MM, hh - 0.3 * MM, 1.0 * MM), Vec3::new(2.5 * MM, hh + 0.4 * MM, 6.0 * MM)));
        }
        part
    }
}

pub fn rj45_plug(rng: &mut Rng) -> Part {
    let s = Rj45Plug::sample(rng);
    let mut part = s.build(rng);
    let cord = crate::cabling::Cable::patch(s.category.name(), s.cable, s.jacket);
    part.outlet(Outlet::new(s.cable_exit(), cord).length(0.3..2.0).carried(0.8).mate("rj45_plug"));
    part
}

pub const KEYSTONE_OPENING: Vec2 = Vec2::new(14.9 * MM, 19.6 * MM);

#[derive(Clone, Debug)]
pub struct KeystoneJack {
    pub category: Category,
    pub shielded: bool,
    pub color: Vec3,
    pub shutter: bool,
}

impl KeystoneJack {
    pub fn sample(rng: &mut Rng) -> Self {
        let category = Category::sample(rng);
        let color = *rng.choose(&[
            Vec3::splat(0.8),
            Vec3::splat(0.02),
            Vec3::splat(0.02),
            Vec3::new(0.02, 0.12, 0.5),
            Vec3::new(0.55, 0.02, 0.02),
            Vec3::new(0.8, 0.6, 0.02),
            Vec3::new(0.02, 0.35, 0.06),
            Vec3::new(0.8, 0.25, 0.02),
            Vec3::splat(0.35),
        ]);
        Self { category, shielded: category == Category::Cat6a && rng.chance(0.6), color, shutter: rng.chance(0.25) }
    }

    pub fn port(&self) -> Port {
        Port::facing_front(PortKind::Rj45, Vec3::new(0.0, self.mouth_y(), 0.3 * MM), false)
    }

    fn mouth_y(&self) -> f32 {
        1.2 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mut part = Part::new(
            "keystone_jack",
            format!(
                "Keystone jack {} {}{}",
                self.category.name(),
                if self.shielded { "shielded" } else { "unshielded" },
                if self.shutter { ", dust shutter" } else { "" }
            ),
        );
        let body_m = if self.shielded { part.material(finish::nickel(rng)) } else { part.material(finish::molded(rng, self.color)) };
        let dark = part.material(cavity());
        let gold_m = part.material(gold());
        let (w, h) = (KEYSTONE_OPENING.x - 0.2 * MM, KEYSTONE_OPENING.y - 0.2 * MM);
        let face = rounded_rect(Vec2::new(w, h), 0.4 * MM);
        let my = self.mouth_y();
        let mouth = jack_opening(Vec2::new(0.0, my), false);
        let front = 0.3 * MM;
        let depth = 15.0 * MM;
        part.add(body_m, &prism(&face, std::slice::from_ref(&mouth), -2.2 * MM, front, 0.2 * MM));
        let body = rounded_rect(Vec2::new(w - 0.4 * MM, 16.5 * MM), 0.6 * MM)
            .into_iter()
            .map(|p| p + Vec2::new(0.0, -0.5 * (h - 16.5 * MM)))
            .collect::<Vec<_>>();
        part.add(body_m, &prism(&body, std::slice::from_ref(&mouth), -depth, -2.2 * MM, 0.2 * MM));
        part.add(dark, &prism(&mouth, &[], -depth - 0.05 * MM, -depth + 0.3 * MM, 0.0));
        jack_contacts(&mut part, gold_m, Vec2::new(0.0, my), false, -depth);
        let back = -26.0 * MM;
        part.add(body_m, &prism(&body, &[], back, -depth, 0.3 * MM));
        let arm = [
            Vec2::new(-2.2 * MM, 0.5 * h - 2.0 * MM),
            Vec2::new(-2.2 * MM, 0.5 * h - 0.4 * MM),
            Vec2::new(-4.0 * MM, 0.5 * h + 0.6 * MM),
            Vec2::new(-12.0 * MM, 0.5 * h - 1.8 * MM),
            Vec2::new(-12.0 * MM, 0.5 * h - 2.6 * MM),
        ];
        part.add(body_m, &extrude_x(&arm, &[], -3.5 * MM, 3.5 * MM, 0.0));
        part.add(
            body_m,
            &cuboid(Vec3::new(-0.5 * w + 0.2 * MM, -0.5 * h, -4.0 * MM), Vec3::new(0.5 * w - 0.2 * MM, -0.5 * h + 1.6 * MM, -2.2 * MM)),
        );
        let block = part.material(finish::molded(rng, if self.shielded { Vec3::splat(0.02) } else { self.color * 0.9 }));
        let (bz0, bz1) = (back - 8.0 * MM, back);
        part.add(
            block,
            &rounded_box(Vec3::new(-0.5 * w + 0.4 * MM, -6.5 * MM, bz0), Vec3::new(0.5 * w - 0.4 * MM, 5.5 * MM, bz1), 0.6 * MM),
        );
        let idc = part.material(finish::tin(rng));
        let codes = [Vec3::new(0.02, 0.1, 0.5), Vec3::new(0.8, 0.25, 0.02), Vec3::new(0.02, 0.35, 0.06), Vec3::new(0.25, 0.12, 0.04)];
        for k in 0..2 {
            for (i, &color) in codes.iter().enumerate() {
                let x = (i as f32 - 1.5) * 3.3 * MM;
                let z = bz0 + 2.0 * MM + 4.0 * MM * k as f32;
                for dx in [-0.9 * MM, 0.45 * MM] {
                    part.add(
                        block,
                        &cuboid(Vec3::new(x + dx, 5.5 * MM, z - 1.2 * MM), Vec3::new(x + dx + 0.45 * MM, 8.5 * MM, z + 1.2 * MM)),
                    );
                }
                part.add(idc, &cuboid(Vec3::new(x - 0.45 * MM, 6.0 * MM, z - 0.8 * MM), Vec3::new(x - 0.4 * MM, 8.0 * MM, z + 0.8 * MM)));
                let code = part.material(Material::plastic(color, 0.5));
                part.add(code, &cuboid(Vec3::new(x - 1.2 * MM, 5.5 * MM, z + 1.3 * MM), Vec3::new(x + 1.2 * MM, 5.52 * MM, z + 1.9 * MM)));
            }
        }
        part.hull(hull::cuboid(Vec3::new(-0.5 * w, -0.5 * h, -depth), Vec3::new(0.5 * w, 0.5 * h + 0.6 * MM, front)));
        part.hull(hull::cuboid(Vec3::new(-0.5 * w + 0.4 * MM, -6.5 * MM, bz0), Vec3::new(0.5 * w - 0.4 * MM, 8.5 * MM, -depth)));
        if self.shutter {
            let axis = Vec3::new(0.0, my + 4.4 * MM, front + 0.5 * MM);
            let link = part.joint("shutter", Joint::revolute("shutter", 0, 0, Vec3::NEG_X, axis, 0.0..1.7));
            let flap = part.material_on(link, finish::molded(rng, if self.shielded { Vec3::splat(0.02) } else { self.color }));
            part.add(
                flap,
                &rounded_box(
                    Vec3::new(-6.6 * MM, my - 4.6 * MM, front),
                    Vec3::new(6.6 * MM, axis.y + 0.5 * MM, front + 0.9 * MM),
                    0.3 * MM,
                ),
            );
            part.add(
                flap,
                &cylinder(0.6 * MM, -7.0 * MM, 7.0 * MM, 0.1 * MM, 12)
                    .transformed(Affine3A::from_translation(axis) * Affine3A::from_rotation_z(PI / 2.0)),
            );
            part.hull_on(
                link,
                hull::cuboid(Vec3::new(-7.0 * MM, my - 4.6 * MM, front), Vec3::new(7.0 * MM, axis.y + 0.6 * MM, front + 1.1 * MM)),
            );
        }
        part
    }
}

pub fn keystone_jack(rng: &mut Rng) -> Part {
    KeystoneJack::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PatchPanelStyle {
    Keystone,
    Fixed,
}

#[derive(Clone, Debug)]
pub struct PatchPanel {
    pub ports: u32,
    pub units: u32,
    pub style: PatchPanelStyle,
    pub category: Category,
    pub support_bar: bool,
    pub finish: RackFinish,
}

impl PatchPanel {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = if rng.chance(0.5) { PatchPanelStyle::Keystone } else { PatchPanelStyle::Fixed };
        let ports = if rng.chance(0.65) { 24 } else { 48 };
        let units =
            if ports == 24 || (style == PatchPanelStyle::Keystone) { if ports == 48 { 2 } else { 1 } } else { *rng.choose(&[1, 2]) };
        Self {
            ports,
            units,
            style,
            category: Category::sample(rng),
            support_bar: rng.chance(0.6),
            finish: if rng.chance(0.9) { RackFinish::Black } else { RackFinish::Gray },
        }
    }

    pub fn with_ports(ports: u32, rng: &mut Rng) -> Self {
        let mut p = Self::sample(rng);
        p.ports = if ports > 24 { 48 } else { 24 };
        p.units = if p.ports == 24 {
            1
        } else if p.style == PatchPanelStyle::Keystone {
            2
        } else {
            p.units
        };
        p
    }

    fn rows(&self) -> u32 {
        self.ports / 24
    }

    fn pitch(&self) -> f32 {
        16.2 * MM
    }

    fn centers(&self) -> Vec<Vec2> {
        let rows = self.rows();
        let row_y = |r: u32| -> f32 {
            if self.units == 1 && rows == 2 {
                0.5 * U + if r == 0 { 7.6 * MM } else { -7.6 * MM }
            } else if self.units == 2 && rows == 1 {
                U
            } else if rows == 2 {
                0.5 * U + (1 - r) as f32 * U
            } else {
                0.5 * U - 1.5 * MM
            }
        };
        let gap = 6.0 * MM;
        let mut out = Vec::new();
        for r in 0..rows {
            for i in 0..24u32 {
                let group = i / 6;
                let x = (i as f32 - 11.5) * self.pitch() + (group as f32 - 1.5) * gap;
                out.push(Vec2::new(x, row_y(r)));
            }
        }
        out
    }

    pub fn keystone_seats(&self) -> Vec<Affine3A> {
        if self.style != PatchPanelStyle::Keystone {
            return Vec::new();
        }
        let t = self.thickness();
        self.centers().into_iter().map(|c| Affine3A::from_translation(c.extend(t))).collect()
    }

    pub fn ports(&self) -> Vec<Port> {
        if self.style != PatchPanelStyle::Fixed {
            return Vec::new();
        }
        let z = self.thickness() + 2.0 * MM;
        self.centers().into_iter().map(|c| Port::facing_front(PortKind::Rj45, c.extend(z), false)).collect()
    }

    pub fn thickness(&self) -> f32 {
        1.5 * MM
    }

    pub fn back(&self) -> f32 {
        match self.style {
            PatchPanelStyle::Keystone => -36.0 * MM,
            PatchPanelStyle::Fixed => -24.6 * MM,
        }
    }

    pub fn lacing_bar(&self) -> Option<(f32, f32, f32)> {
        self.support_bar.then(|| (self.back() - 60.0 * MM, 0.5 * super::PANEL_CLEARANCE + 6.0 * MM, 20.0 * MM))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let style = match self.style {
            PatchPanelStyle::Keystone => "keystone",
            PatchPanelStyle::Fixed => "fixed",
        };
        let mut part = Part::new(
            "patch_panel",
            format!(
                "Patch panel {} ports {}, {}U, {style}{}, {}",
                self.ports,
                self.category.name(),
                self.units,
                if self.support_bar { ", lacing bar" } else { "" },
                self.finish.name()
            ),
        );
        let sheet = part.material(self.finish.material(rng));
        let t = self.thickness();
        let centers = self.centers();
        let module = 6.0 * self.pitch() + 1.0 * MM;
        let mh = if self.units == 1 && self.rows() == 2 { 7.3 * MM } else { 8.2 * MM };
        let cutouts: Vec<Vec<Vec2>> = match self.style {
            PatchPanelStyle::Keystone => centers.iter().map(|c| rect(*c - 0.5 * KEYSTONE_OPENING, *c + 0.5 * KEYSTONE_OPENING)).collect(),
            PatchPanelStyle::Fixed => centers
                .chunks(6)
                .map(|g| {
                    let c = 0.5 * (g[0] + g[5]);
                    rect(c - Vec2::new(0.5 * module, mh), c + Vec2::new(0.5 * module, mh))
                })
                .collect(),
        };
        part.add(sheet, &front_panel(self.units, t, &cutouts, 0.0));
        let h = panel_height(self.units);
        let y0 = 0.5 * super::PANEL_CLEARANCE;
        let reach = 0.5 * OPENING - 3.0 * MM;
        for (lo, hi) in [(y0, y0 + t), (y0 + h - t, y0 + h)] {
            part.add(sheet, &cuboid(Vec3::new(-reach, lo, -12.0 * MM), Vec3::new(reach, hi, 0.0)));
        }
        let ink_color = if self.finish == RackFinish::Black { Vec3::splat(0.85) } else { Vec3::splat(0.03) };
        let ink = part.material(print_ink(ink_color));
        let face = |at: Vec3| Affine3A::from_cols(Vec3::X.into(), Vec3::Z.into(), Vec3::NEG_Y.into(), at.into());
        let mut numbers = Shape::new();
        let label_off = match self.style {
            PatchPanelStyle::Keystone => 0.5 * KEYSTONE_OPENING.y + 1.6 * MM,
            PatchPanelStyle::Fixed => 9.6 * MM,
        };
        for (i, c) in centers.iter().enumerate() {
            let row_top = i < 24 || self.units == 2;
            let y = if row_top || self.rows() == 1 { c.y + label_off } else { c.y - label_off };
            if y + 1.0 * MM < y0 + h && y - 1.0 * MM > y0 {
                numbers.append(&text::marking(&[format!("{}", i + 1)], 1.8 * MM, face(Vec3::new(c.x, y, t))));
            }
        }
        part.add(ink, &numbers);
        if self.style == PatchPanelStyle::Fixed {
            let face_m = part.material(black_plastic(rng));
            let dark = part.material(cavity());
            let gold_m = part.material(gold());
            let pcb = part.material(Material::plastic(Vec3::new(0.03, 0.17, 0.08), 0.35).clearcoat(0.6, 0.1));
            let idc = part.material(finish::molded(rng, Vec3::new(0.85, 0.85, 0.82)));
            let depth = 16.0 * MM;
            for g in centers.chunks(6) {
                let c = 0.5 * (g[0] + g[5]);
                let outline =
                    rect(c - Vec2::new(0.5 * module - 0.1 * MM, mh - 0.1 * MM), c + Vec2::new(0.5 * module - 0.1 * MM, mh - 0.1 * MM));
                let mouths: Vec<Vec<Vec2>> = g.iter().map(|p| jack_opening(*p, false)).collect();
                part.add(face_m, &prism(&outline, &mouths, -depth, t + 2.0 * MM, 0.2 * MM));
                for p in g {
                    part.add(dark, &prism(&jack_opening(*p, false), &[], -depth - 0.05 * MM, -depth + 0.3 * MM, 0.0));
                    jack_contacts(&mut part, gold_m, *p, false, -depth);
                }
                let (bz0, bz1) = (-depth - 1.6 * MM, -depth);
                part.add(pcb, &cuboid(Vec3::new(c.x - 0.5 * module, c.y - mh, bz0), Vec3::new(c.x + 0.5 * module, c.y + mh, bz1)));
                for p in g {
                    for dy in [-5.0 * MM, 5.0 * MM] {
                        part.add(
                            idc,
                            &cuboid(
                                Vec3::new(p.x - 6.5 * MM, c.y + dy - 2.2 * MM, bz0 - 7.0 * MM),
                                Vec3::new(p.x + 6.5 * MM, c.y + dy + 2.2 * MM, bz0),
                            ),
                        );
                    }
                }
            }
            part.hull(hull::cuboid(Vec3::new(-reach, y0, self.back()), Vec3::new(reach, y0 + h, 0.0)));
        }
        part.hull(hull::cuboid(Vec3::new(-0.5 * PANEL_WIDTH, y0, -12.0 * MM), Vec3::new(0.5 * PANEL_WIDTH, y0 + h, t + 2.0 * MM)));
        if let Some((z, top, w)) = self.lacing_bar() {
            let bar_m = part.material(self.finish.material(rng));
            let bt = 2.0 * MM;
            let y = top - bt;
            let slots: Vec<Vec<Vec2>> = (0..20)
                .map(|k| {
                    let x = -reach + 20.0 * MM + (2.0 * reach - 40.0 * MM) * k as f32 / 19.0;
                    rect(Vec2::new(x - 2.5 * MM, -z - 0.6 * w), Vec2::new(x + 2.5 * MM, -z - 0.6 * w + 4.0 * MM))
                })
                .collect();
            part.add(bar_m, &crate::mesh::plate(&rect(Vec2::new(-reach, -z - w), Vec2::new(reach, -z)), &slots, y, y + bt, 0.0));
            part.add(bar_m, &cuboid(Vec3::new(-reach, y, z), Vec3::new(reach, y + 12.0 * MM, z + bt)));
            for x in [-reach, reach - bt] {
                part.add(bar_m, &cuboid(Vec3::new(x, y, z), Vec3::new(x + bt, y + 20.0 * MM, 0.0)));
            }
            part.hull(hull::cuboid(Vec3::new(-reach, y, z), Vec3::new(reach, y + 20.0 * MM, 0.0)));
        }
        part
    }
}

pub fn patch_panel(rng: &mut Rng) -> Part {
    PatchPanel::sample(rng).build(rng)
}
