use std::f32::consts::FRAC_PI_2;

use glam::{Affine3A, Quat, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use crate::cabling::{Cable, CableExit, Outlet};
use crate::families::electrical::knurled_ring;
use crate::families::molded::{Color, Resin};
use crate::finish::{self, Grain};
use crate::mesh::{circle, circle_at, cuboid, cylinder, extrude_x, plate_xz, rounded_box, rounded_rect, tube};
use crate::metric::{self, MM};
use crate::{Joint, Part, hull};

fn mask(rng: &mut Rng) -> Vec3 {
    *rng.choose(&[Vec3::new(0.35, 0.02, 0.02), Vec3::new(0.02, 0.2, 0.06), Vec3::splat(0.015), Vec3::new(0.01, 0.06, 0.28)])
}

fn board_material(color: Vec3, rng: &mut Rng) -> Material {
    Material::plastic(color * rng.range(&(0.9..1.1)), rng.range(&(0.2..0.35))).clearcoat(0.6, 0.1)
}

fn jst_xh(part: &mut Part, body: usize, pins_m: usize, pins: u32, at: Vec3) {
    let l = 2.5 * MM * pins as f32 + 2.4 * MM;
    part.add(body, &cuboid(at + Vec3::new(-0.5 * l, 0.0, -2.9 * MM), at + Vec3::new(0.5 * l, 7.0 * MM, 2.9 * MM)));
    for k in 0..pins {
        let x = (k as f32 - 0.5 * (pins - 1) as f32) * 2.5 * MM;
        part.add(pins_m, &cuboid(at + Vec3::new(x - 0.32 * MM, 1.0 * MM, -0.32 * MM), at + Vec3::new(x + 0.32 * MM, 6.4 * MM, 0.32 * MM)));
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DisplayStyle {
    Graphic12864,
    Character2004,
    Touch,
}

#[derive(Clone, Copy, Debug)]
pub struct DisplayUnit {
    pub style: DisplayStyle,
    pub case: bool,
    pub lit: bool,
    pub color: Vec3,
    pub backlight: (&'static str, Vec3),
}

impl DisplayUnit {
    pub fn sample(rng: &mut Rng) -> Self {
        let style =
            *rng.choose(&[DisplayStyle::Graphic12864, DisplayStyle::Graphic12864, DisplayStyle::Character2004, DisplayStyle::Touch]);
        Self::new(style, rng)
    }

    pub fn new(style: DisplayStyle, rng: &mut Rng) -> Self {
        let case = style == DisplayStyle::Touch || rng.chance(0.65);
        let color = if rng.chance(0.8) { Vec3::splat(0.025) } else { Vec3::new(0.62, 0.64, 0.62) };
        let backlight = *rng.choose(&[
            ("blue", Vec3::new(0.15, 0.35, 1.0)),
            ("white", Vec3::new(0.85, 0.9, 1.0)),
            ("yellow-green", Vec3::new(0.55, 0.9, 0.2)),
        ]);
        Self { style, case, lit: rng.chance(0.5), color, backlight }
    }

    pub fn size(&self) -> Vec3 {
        match (self.style, self.case) {
            (DisplayStyle::Touch, _) => Vec3::new(110.0, 76.0, 16.0) * MM,
            (DisplayStyle::Character2004, true) => Vec3::new(112.0, 70.0, 26.0) * MM,
            (_, true) => Vec3::new(110.0, 66.0, 26.0) * MM,
            (DisplayStyle::Character2004, false) => Vec3::new(98.0, 60.0, 22.0) * MM,
            (_, false) => Vec3::new(93.0, 87.0, 22.0) * MM,
        }
    }

    fn screen(&self) -> (Vec2, Vec2) {
        let s = self.size();
        match self.style {
            DisplayStyle::Graphic12864 => {
                (Vec2::new(70.0, 39.0) * MM, Vec2::new(-0.5 * s.x + 42.0 * MM, if self.case { 4.0 * MM } else { 14.0 * MM }))
            }
            DisplayStyle::Character2004 => {
                (Vec2::new(77.0, 26.0) * MM, Vec2::new(-0.5 * s.x + 45.0 * MM, if self.case { 8.0 * MM } else { 6.0 * MM }))
            }
            DisplayStyle::Touch => (Vec2::new(76.0, 57.0) * MM, Vec2::new(-6.0 * MM, 0.0)),
        }
    }

    pub fn knob(&self) -> Option<Vec2> {
        let s = self.size();
        (self.style != DisplayStyle::Touch).then(|| Vec2::new(0.5 * s.x - 15.0 * MM, if self.case { 4.0 * MM } else { -24.0 * MM }))
    }

    pub fn cable_exits(&self) -> Vec<CableExit> {
        let s = self.size();
        let (y, z) = (-0.5 * s.y + 12.0 * MM, if self.case { 0.0 } else { -9.0 * MM });
        if self.case && self.style == DisplayStyle::Touch {
            return vec![CableExit::framed(Vec3::new(0.25 * s.x, y, z), Vec3::NEG_Z, Vec3::X, 3.2 * MM)];
        }
        [-12.0, 12.0].map(|x| CableExit::framed(Vec3::new(x * MM, y, z), Vec3::NEG_Z, Vec3::X, 0.9 * MM)).to_vec()
    }

    pub fn mount_holes(&self) -> Vec<Vec3> {
        let s = self.size();
        let (hx, hy) = (0.5 * s.x - 4.0 * MM, 0.5 * s.y - 4.0 * MM);
        if self.case {
            vec![Vec3::new(-0.3 * s.x, 0.0, 0.0), Vec3::new(0.3 * s.x, 0.0, 0.0)]
        } else {
            vec![Vec3::new(-hx, -hy, 0.0), Vec3::new(hx, -hy, 0.0), Vec3::new(hx, hy, 0.0), Vec3::new(-hx, hy, 0.0)]
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let what = match self.style {
            DisplayStyle::Graphic12864 => "128×64 graphic LCD controller",
            DisplayStyle::Character2004 => "20×4 character LCD controller",
            DisplayStyle::Touch => "3.5\" touch screen",
        };
        let mut part = Part::new(
            "display_unit",
            format!(
                "{what}{}{}",
                match (self.case, self.color.x > 0.3) {
                    (true, true) => ", in gray case",
                    (true, false) => ", in black case",
                    _ => ", bare board",
                },
                if self.lit { format!(", {} backlight on", self.backlight.0) } else { String::new() }
            ),
        );
        let s = self.size();
        let (area, center) = self.screen();
        let backlight = self.backlight.1;
        let glass = if self.lit {
            Material::emissive(backlight, rng.range(&(0.6..1.5))).clearcoat(1.0, 0.02)
        } else if self.style == DisplayStyle::Touch {
            Material::plastic(Vec3::splat(0.01), 0.05).clearcoat(1.0, 0.02)
        } else {
            Material::plastic(Vec3::new(0.12, 0.16, 0.12), 0.1).clearcoat(1.0, 0.03)
        };
        let glass = part.material(glass);
        let black = part.material(Material::plastic(Vec3::splat(0.02), 0.45));
        let screen_z;
        if self.case {
            let resin = Resin { name: "ABS", color: Color { name: "case", rgb: self.color, translucent: false }, filled: false };
            let shell = part.material(resin.textured(rng));
            let r = 3.0 * MM;
            part.add(shell, &rounded_box(Vec3::new(-0.5 * s.x, -0.5 * s.y, 0.0), Vec3::new(0.5 * s.x, 0.5 * s.y, s.z), r));
            screen_z = s.z + 0.05 * MM;
            let bezel = part.material(Material::plastic(self.color * 0.6, 0.3));
            let frame = rounded_rect(area + Vec2::splat(6.0 * MM), 1.5 * MM);
            let hole = rounded_rect(area, 0.5 * MM);
            let ring = crate::mesh::prism(
                &frame.iter().map(|p| *p + center).collect::<Vec<_>>(),
                &[hole.iter().map(|p| *p + center).collect()],
                s.z - 0.2 * MM,
                s.z + 0.3 * MM,
                0.2 * MM,
            );
            part.add(bezel, &ring);
            part.hull(hull::cuboid(Vec3::new(-0.5 * s.x, -0.5 * s.y, 0.0), Vec3::new(0.5 * s.x, 0.5 * s.y, s.z)));
            if self.style != DisplayStyle::Touch {
                part.add(
                    black,
                    &cuboid(
                        Vec3::new(-0.5 * s.x - 0.1 * MM, -0.3 * s.y, 0.4 * s.z),
                        Vec3::new(-0.5 * s.x + 0.2 * MM, -0.3 * s.y + 26.0 * MM, 0.4 * s.z + 2.5 * MM),
                    ),
                );
            }
            for h in self.mount_holes() {
                part.add(
                    shell,
                    &tube(1.3 * MM, 3.5 * MM, -3.0 * MM, 0.5 * MM, 0.3 * MM, 24)
                        .transformed(Affine3A::from_rotation_translation(Quat::from_rotation_x(FRAC_PI_2), h + Vec3::Z * 0.5 * MM)),
                );
            }
        } else {
            let board = part.material(board_material(mask(rng), rng));
            let t = 1.6 * MM;
            let holes: Vec<Vec<Vec2>> = self.mount_holes().iter().map(|h| circle_at(h.truncate(), 1.6 * MM, 16)).collect();
            part.add(board, &crate::mesh::prism(&rounded_rect(s.truncate(), 1.0 * MM), &holes, 0.0, t, 0.1 * MM));
            let lcd_size = area + Vec2::new(20.0, 22.0) * MM;
            let module_m = part.material(board_material(Vec3::new(0.02, 0.2, 0.06), rng));
            let lcd_z = 10.0 * MM;
            part.add(
                module_m,
                &crate::mesh::prism(
                    &rounded_rect(lcd_size, 0.5 * MM).iter().map(|p| *p + center).collect::<Vec<_>>(),
                    &[],
                    lcd_z - 1.6 * MM,
                    lcd_z,
                    0.1 * MM,
                ),
            );
            let steel = part.material(finish::tin(rng));
            let frame = rounded_rect(area + Vec2::new(8.0, 10.0) * MM, 0.3 * MM).iter().map(|p| *p + center).collect::<Vec<_>>();
            let window = rounded_rect(area, 0.2 * MM).iter().map(|p| *p + center).collect::<Vec<_>>();
            part.add(black, &crate::mesh::prism(&frame, &[], lcd_z, lcd_z + 6.0 * MM, 0.0));
            part.add(
                steel,
                &crate::mesh::prism(
                    &frame.iter().map(|p| *p * 1.0).collect::<Vec<_>>(),
                    &[window],
                    lcd_z + 6.0 * MM,
                    lcd_z + 6.4 * MM,
                    0.0,
                ),
            );
            screen_z = lcd_z + 6.05 * MM;
            for c in [Vec2::new(-1.0, -1.0), Vec2::new(1.0, -1.0), Vec2::new(1.0, 1.0), Vec2::new(-1.0, 1.0)] {
                let at = center + c * (0.5 * lcd_size - Vec2::splat(2.5 * MM));
                part.add(
                    steel,
                    &crate::mesh::prism(&circle(1.8 * MM, 6), &[], t, lcd_z - 1.6 * MM, 0.0)
                        .transformed(Affine3A::from_translation(at.extend(0.0))),
                );
            }
            let knob_at = self.knob().unwrap_or(Vec2::ZERO);
            part.add(
                black,
                &crate::mesh::cylinder(6.0 * MM, 0.0, 9.0 * MM, 0.5 * MM, 40).transformed(Affine3A::from_rotation_translation(
                    Quat::from_rotation_x(FRAC_PI_2),
                    Vec3::new(knob_at.x - 28.0 * MM, knob_at.y, t),
                )),
            );
            part.add(
                black,
                &cuboid(
                    Vec3::new(knob_at.x - 3.0 * MM, knob_at.y + 14.0 * MM, t),
                    Vec3::new(knob_at.x + 3.0 * MM, knob_at.y + 20.0 * MM, t + 3.5 * MM),
                ),
            );
            let pins = part.material(Material::metal(finish::f0::GOLD, 0.3));
            for x in [-12.0, 12.0] {
                let at = Vec3::new(x * MM, -0.5 * s.y + 12.0 * MM, 0.0);
                part.add(black, &cuboid(at + Vec3::new(-10.0 * MM, -4.4 * MM, -9.0 * MM), at + Vec3::new(10.0 * MM, 4.4 * MM, 0.0)));
                part.add(pins, &cuboid(at + Vec3::new(-7.0 * MM, -2.0 * MM, -8.0 * MM), at + Vec3::new(7.0 * MM, 2.0 * MM, -0.5 * MM)));
            }
            part.hull(hull::cuboid(Vec3::new(-0.5 * s.x, -0.5 * s.y, -9.0 * MM), Vec3::new(0.5 * s.x, 0.5 * s.y, t)));
            part.hull(hull::cuboid((center - 0.5 * lcd_size).extend(t), (center + 0.5 * lcd_size).extend(lcd_z + 6.4 * MM)));
        }
        let pane = rounded_rect(area, 0.3 * MM).iter().map(|p| *p + center).collect::<Vec<_>>();
        part.add(glass, &crate::mesh::prism(&pane, &[], screen_z - 0.5 * MM, screen_z, 0.0));
        if let Some(k) = self.knob() {
            let knob_m =
                part.material(if rng.chance(0.6) { Material::plastic(Vec3::splat(0.02), 0.35) } else { finish::aluminium(rng, Grain::U) });
            let base_z = if self.case { s.z } else { 1.6 * MM + 7.0 * MM };
            let at = Affine3A::from_rotation_translation(Quat::from_rotation_x(FRAC_PI_2), Vec3::new(k.x, k.y, base_z));
            let knob = knurled_ring(0.0, 7.5 * MM, 0.0, 11.0 * MM, 30, 0.8 * MM);
            part.add(knob_m, &knob.transformed(at * Affine3A::from_scale(Vec3::new(1.0, -1.0, 1.0))));
            part.hull(hull::transformed(&hull::cylinder(7.5 * MM, -11.0 * MM, 0.0), at));
            if !self.case {
                part.add(
                    black,
                    &cuboid(
                        Vec3::new(k.x - 6.0 * MM, k.y - 6.5 * MM, 1.6 * MM),
                        Vec3::new(k.x + 6.0 * MM, k.y + 6.5 * MM, 1.6 * MM + 7.0 * MM),
                    ),
                );
            }
        }
        part
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EndstopStyle {
    SwitchBoard,
    Housed,
    Optical,
}

#[derive(Clone, Copy, Debug)]
pub struct Endstop {
    pub style: EndstopStyle,
    pub roller: bool,
    pub lever: f32,
    pub board: (&'static str, Vec3),
}

impl Endstop {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = *rng.choose(&[EndstopStyle::SwitchBoard, EndstopStyle::SwitchBoard, EndstopStyle::Housed, EndstopStyle::Optical]);
        Self::new(style, rng)
    }

    pub fn new(style: EndstopStyle, rng: &mut Rng) -> Self {
        let board = *rng.choose(&[
            ("red", Vec3::new(0.35, 0.02, 0.02)),
            ("green", Vec3::new(0.02, 0.2, 0.06)),
            ("black", Vec3::splat(0.015)),
            ("blue", Vec3::new(0.01, 0.06, 0.28)),
        ]);
        Self { style, roller: rng.chance(0.25), lever: *rng.choose(&[13.0, 16.5, 16.5, 20.0, 28.0]) * MM, board }
    }

    pub fn size(&self) -> Vec3 {
        match self.style {
            EndstopStyle::SwitchBoard => Vec3::new(40.0, 13.0, 16.0) * MM,
            EndstopStyle::Housed => Vec3::new(26.0, 12.5, 18.0) * MM,
            EndstopStyle::Optical => Vec3::new(33.0, 10.5, 13.0) * MM,
        }
    }

    pub fn cable_exit(&self) -> CableExit {
        let s = self.size();
        match self.style {
            EndstopStyle::Housed => CableExit::new(Vec3::new(-0.5 * s.x - 4.0 * MM, 4.0 * MM, 0.0), Vec3::NEG_X, 3.6 * MM),
            _ => CableExit::new(Vec3::new(-0.5 * s.x + 13.5 * MM, 1.6 * MM + 9.0 * MM, 0.0), Vec3::Y, 2.4 * MM),
        }
    }

    pub fn holes(&self) -> [Vec3; 2] {
        let s = self.size();
        match self.style {
            EndstopStyle::Housed => [Vec3::new(-5.0 * MM, 0.0, 0.0), Vec3::new(5.0 * MM, 0.0, 0.0)],
            _ => [Vec3::new(-0.5 * s.x + 4.0 * MM, 0.0, 0.0), Vec3::new(-0.5 * s.x + 23.0 * MM, 0.0, 0.0)]
                .map(|p| if self.style == EndstopStyle::Optical { Vec3::new(p.x - 1.0 * MM, 0.0, 0.0) } else { p }),
        }
    }

    pub fn trigger(&self) -> Vec3 {
        let s = self.size();
        match self.style {
            EndstopStyle::Optical => Vec3::new(0.5 * s.x - 7.0 * MM, s.y - 3.0 * MM, 0.0),
            _ => {
                let (.., tip) = self.switch();
                if self.roller { tip + Vec3::new(-2.5 * MM, 4.8 * MM, 0.0) } else { tip }
            }
        }
    }

    fn switch(&self) -> ((f32, f32, f32), Vec3, Vec3) {
        let s = self.size();
        let base_y = if self.style == EndstopStyle::Housed { s.y - 10.0 * MM } else { 1.6 * MM };
        let (x0, x1) = (0.5 * s.x - 21.0 * MM, 0.5 * s.x - 1.0 * MM);
        let pivot = Vec3::new(x0 + 1.5 * MM, base_y + 10.5 * MM, 0.0);
        ((x0, x1, base_y), pivot, Vec3::new(pivot.x + self.lever, base_y + 11.5 * MM, 0.0))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let what = match self.style {
            EndstopStyle::SwitchBoard => "Mechanical endstop board",
            EndstopStyle::Housed => "Mechanical endstop, housed",
            EndstopStyle::Optical => "Optical endstop, slotted",
        };
        let mut part = Part::new(
            "endstop",
            match self.style {
                EndstopStyle::Optical => format!("{what}, {} board", self.board.0),
                EndstopStyle::Housed => {
                    format!("{what}, {} mm {}lever", metric::mm(self.lever, 2), if self.roller { "roller " } else { "" })
                }
                EndstopStyle::SwitchBoard => {
                    format!(
                        "{what}, {} board, {} mm {}lever",
                        self.board.0,
                        metric::mm(self.lever, 2),
                        if self.roller { "roller " } else { "" }
                    )
                }
            },
        );
        let s = self.size();
        let black = part.material(Material::plastic(Vec3::splat(0.02), 0.4));
        let white = part.material(Material::plastic(Vec3::new(0.85, 0.85, 0.82), 0.4));
        let pins = part.material(finish::tin(rng));
        let holes: Vec<Vec<Vec2>> = self.holes().iter().map(|h| circle_at(Vec2::new(h.x, h.z), 1.6 * MM, 16)).collect();
        let switch_top;
        match self.style {
            EndstopStyle::SwitchBoard | EndstopStyle::Optical => {
                let board = part.material(board_material(self.board.1, rng));
                let t = 1.6 * MM;
                part.add(board, &plate_xz(&rounded_rect(Vec2::new(s.x, s.z), 0.5 * MM), &holes, 0.0, t, 0.1 * MM));
                jst_xh(&mut part, white, pins, 3, Vec3::new(-0.5 * s.x + 13.5 * MM, t, 0.0));
                let led = part.material(Material::plastic(Vec3::new(0.6, 0.03, 0.02), 0.2).clearcoat(1.0, 0.05));
                part.add(
                    led,
                    &cuboid(Vec3::new(-0.5 * s.x + 18.5 * MM, t, 3.0 * MM), Vec3::new(-0.5 * s.x + 20.1 * MM, t + 0.6 * MM, 3.8 * MM)),
                );
                part.hull(hull::cuboid(Vec3::new(-0.5 * s.x, 0.0, -0.5 * s.z), Vec3::new(0.5 * s.x, t + 7.0 * MM, 0.5 * s.z)));
                if self.style == EndstopStyle::Optical {
                    let x0 = 0.5 * s.x - 12.0 * MM;
                    let slot = 3.1 * MM;
                    let body = [
                        Vec2::new(-6.3 * MM, t),
                        Vec2::new(6.3 * MM, t),
                        Vec2::new(6.3 * MM, t + 10.8 * MM),
                        Vec2::new(0.5 * slot, t + 10.8 * MM),
                        Vec2::new(0.5 * slot, t + 4.0 * MM),
                        Vec2::new(-0.5 * slot, t + 4.0 * MM),
                        Vec2::new(-0.5 * slot, t + 10.8 * MM),
                        Vec2::new(-6.3 * MM, t + 10.8 * MM),
                    ];
                    let u = crate::mesh::prism(&body.map(|p| p + Vec2::new(x0 + 5.0 * MM, 0.0)), &[], -3.15 * MM, 3.15 * MM, 0.2 * MM);
                    part.add(black, &u);
                    switch_top = t + 10.8 * MM;
                    part.hull(hull::cuboid(Vec3::new(x0 - 1.3 * MM, t, -3.15 * MM), Vec3::new(x0 + 11.3 * MM, switch_top, 3.15 * MM)));
                    return part;
                }
            }
            EndstopStyle::Housed => {
                let housing = part.material(
                    Resin { name: "PA66", color: Color { name: "black", rgb: Vec3::splat(0.025), translucent: false }, filled: false }
                        .textured(rng),
                );
                let shell = rounded_box(Vec3::new(-0.5 * s.x, 0.0, -0.5 * s.z), Vec3::new(0.5 * s.x, s.y - 4.0 * MM, 0.5 * s.z), 1.0 * MM);
                part.add(housing, &shell);
                for h in self.holes() {
                    part.add(
                        black,
                        &cylinder(1.6 * MM, s.y - 4.05 * MM, s.y - 3.95 * MM, 0.0, 16).transformed(Affine3A::from_translation(h)),
                    );
                }
                let grommet = part.material(Material::plastic(Vec3::splat(0.03), 0.5));
                part.add(
                    grommet,
                    &cylinder(2.4 * MM, -MM, 4.0 * MM, 0.6 * MM, 24).transformed(Affine3A::from_rotation_translation(
                        Quat::from_rotation_z(FRAC_PI_2),
                        Vec3::new(-0.5 * s.x, 4.0 * MM, 0.0),
                    )),
                );
                part.hull(hull::cuboid(Vec3::new(-0.5 * s.x, 0.0, -0.5 * s.z), Vec3::new(0.5 * s.x, s.y - 4.0 * MM, 0.5 * s.z)));
                part.hull(hull::cuboid(Vec3::new(-0.5 * s.x - 4.0 * MM, 1.6 * MM, -2.4 * MM), Vec3::new(-0.5 * s.x, 6.4 * MM, 2.4 * MM)));
            }
        }
        let ((x0, x1, base_y), pivot, end) = self.switch();
        let body_m = part.material(Material::plastic(Vec3::splat(0.03), 0.35));
        part.add(body_m, &cuboid(Vec3::new(x0, base_y, -3.2 * MM), Vec3::new(x1, base_y + 10.0 * MM, 3.2 * MM)));
        switch_top = base_y + 10.0 * MM;
        part.add(
            white,
            &cuboid(Vec3::new(x1 - 9.0 * MM, switch_top - 0.1 * MM, -MM), Vec3::new(x1 - 7.0 * MM, switch_top + 0.8 * MM, 1.0 * MM)),
        );
        part.hull(hull::cuboid(Vec3::new(x0, base_y, -3.2 * MM), Vec3::new(x1, switch_top, 3.2 * MM)));
        let lever = part.joint("lever", Joint::revolute("lever", 0, 0, Vec3::Z, pivot, -0.12..0.0).held());
        let steel = part.material_on(lever, finish::stainless(rng, Grain::U));
        let lever_outline = [
            Vec2::new(pivot.x - 0.5 * MM, pivot.y - 0.3 * MM),
            Vec2::new(end.x, end.y - 0.3 * MM),
            Vec2::new(end.x, end.y + 0.3 * MM),
            Vec2::new(pivot.x - 0.5 * MM, pivot.y + 0.3 * MM),
        ];
        part.add(steel, &crate::mesh::prism(&lever_outline, &[], -2.0 * MM, 2.0 * MM, 0.0));
        if self.roller {
            let roller = part.material_on(lever, Material::plastic(Vec3::new(0.85, 0.85, 0.82), 0.35));
            part.add(
                roller,
                &crate::mesh::tube(0.6 * MM, 2.4 * MM, -1.5 * MM, 1.5 * MM, 0.2 * MM, 24).transformed(Affine3A::from_rotation_translation(
                    Quat::from_rotation_x(FRAC_PI_2),
                    end + Vec3::new(-2.5 * MM, 2.4 * MM, -1.5 * MM + 1.5 * MM),
                )),
            );
        }
        part.hull_on(
            lever,
            hull::cuboid(
                Vec3::new(pivot.x - 0.5 * MM, pivot.y - 0.3 * MM, -2.0 * MM),
                Vec3::new(end.x, end.y + if self.roller { 4.8 * MM } else { 0.3 * MM }, 2.0 * MM),
            ),
        );
        part
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PsuModel {
    W150,
    W350,
    W360Fan,
}

#[derive(Clone, Copy, Debug)]
pub struct EnclosedPsu {
    pub model: PsuModel,
    pub cover: bool,
    pub volts: u32,
}

impl EnclosedPsu {
    pub fn sample(rng: &mut Rng) -> Self {
        let model = *rng.choose(&[PsuModel::W150, PsuModel::W350, PsuModel::W350, PsuModel::W360Fan]);
        Self { model, cover: rng.chance(0.6), volts: if rng.chance(0.75) { 24 } else { 12 } }
    }

    pub fn size(&self) -> Vec3 {
        match self.model {
            PsuModel::W150 => Vec3::new(159.0, 30.0, 97.0) * MM,
            PsuModel::W350 => Vec3::new(215.0, 30.0, 115.0) * MM,
            PsuModel::W360Fan => Vec3::new(215.0, 50.0, 115.0) * MM,
        }
    }

    pub fn mount_holes(&self) -> Vec<(Vec3, Vec3)> {
        let s = self.size();
        let (a, b) = (0.5 * s.x - 32.5 * MM, 0.5 * s.z - 25.0 * MM);
        let mut v: Vec<(Vec3, Vec3)> = [(-a, -b), (a, -b), (a, b), (-a, b)].iter().map(|&(x, z)| (Vec3::new(x, 0.0, z), Vec3::Y)).collect();
        v.extend([-a, a].iter().map(|&x| (Vec3::new(x, 0.5 * s.y, -0.5 * s.z), Vec3::Z)));
        v
    }

    pub fn wire_exits(&self, diameter: f32) -> Vec<CableExit> {
        let x = -0.5 * self.size().x;
        self.terminals().iter().map(|c| CableExit::new(Vec3::new(x, c.y - 2.0 * MM + 0.5 * diameter, c.z), Vec3::NEG_X, diameter)).collect()
    }

    pub fn terminals(&self) -> Vec<Vec3> {
        let s = self.size();
        let n = if self.model == PsuModel::W150 { 7 } else { 9 };
        let pitch = 9.5 * MM;
        (0..n).map(|k| Vec3::new(-0.5 * s.x + 7.0 * MM, 0.5 * s.y + 2.0 * MM, (k as f32 - 0.5 * (n - 1) as f32) * pitch)).collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let watts = match self.model {
            PsuModel::W150 => 150,
            PsuModel::W350 => 350,
            PsuModel::W360Fan => 360,
        };
        let mut part = Part::new(
            "enclosed_psu",
            format!("Enclosed power supply {} V {watts} W{}", self.volts, if self.cover { ", terminal cover" } else { "" }),
        );
        let s = self.size();
        let h = 0.5 * s;
        let base_m = part.material(finish::aluminium(rng, Grain::U));
        let cover_m = part.material(finish::zinc_plated(rng));
        let t = 1.0 * MM;
        let block_len = 14.0 * MM;
        part.add(base_m, &cuboid(Vec3::new(-h.x, 0.0, -h.z), Vec3::new(h.x, 2.0 * MM, h.z)));
        for z in [-h.z, h.z - 2.0 * MM] {
            part.add(base_m, &cuboid(Vec3::new(-h.x, 0.0, z), Vec3::new(h.x, 0.45 * s.y, z + 2.0 * MM)));
        }
        let x0 = -h.x + block_len;
        let mut slots = Vec::new();
        let rows = ((s.z - 30.0 * MM) / (6.0 * MM)) as u32;
        let slot_len = 0.28 * (h.x - x0);
        for col in 0..3 {
            let cx = x0 + (col as f32 + 0.5) * (h.x - x0) / 3.0;
            for r in 0..rows {
                let cz = -h.z + 15.0 * MM + (r as f32 + 0.5) * (s.z - 30.0 * MM) / rows as f32;
                slots.push(rounded_rect(Vec2::new(slot_len, 2.6 * MM), 1.2 * MM).into_iter().map(|p| p + Vec2::new(cx, cz)).collect());
            }
        }
        if self.model == PsuModel::W360Fan {
            slots.clear();
            slots.push(circle_at(Vec2::new(0.25 * s.x, 0.0), 28.0 * MM, 64));
        }
        part.add(
            cover_m,
            &plate_xz(
                &rounded_rect(Vec2::new(h.x - x0, s.z).max(Vec2::ZERO), 0.5 * MM)
                    .into_iter()
                    .map(|p| p + Vec2::new(0.5 * (x0 + h.x), 0.0))
                    .collect::<Vec<_>>(),
                &slots,
                s.y - t,
                s.y,
                0.0,
            ),
        );
        for z in [-h.z, h.z - t] {
            part.add(cover_m, &cuboid(Vec3::new(x0, 0.3 * s.y, z), Vec3::new(h.x, s.y, z + t)));
        }
        part.add(cover_m, &cuboid(Vec3::new(h.x - t, 2.0 * MM, -h.z), Vec3::new(h.x, s.y, h.z)));
        let inside = part.material(Material::plastic(Vec3::splat(0.03), 0.6));
        part.add(
            inside,
            &cuboid(Vec3::new(x0 + 2.0 * MM, 2.0 * MM, -h.z + 2.0 * MM), Vec3::new(h.x - 2.0 * MM, 0.55 * s.y, h.z - 2.0 * MM)),
        );
        if self.model == PsuModel::W360Fan {
            let fan_m = part.material(Material::plastic(Vec3::splat(0.02), 0.4));
            let at = Vec3::new(0.25 * s.x, s.y - 12.0 * MM, 0.0);
            part.add(
                fan_m,
                &tube(4.0 * MM, 29.5 * MM, at.y, s.y - t, 0.0, 64).transformed(Affine3A::from_translation(Vec3::new(at.x, 0.0, 0.0))),
            );
            part.add(
                fan_m,
                &cylinder(12.0 * MM, at.y, s.y - 2.0 * MM, 0.5 * MM, 48).transformed(Affine3A::from_translation(Vec3::new(at.x, 0.0, 0.0))),
            );
            let grille = part.material(finish::zinc_plated(rng));
            for r in [10.0, 18.0, 26.0] {
                part.add(
                    grille,
                    &crate::mesh::torus(r * MM, 0.6 * MM, 64, 8).transformed(Affine3A::from_translation(Vec3::new(
                        at.x,
                        s.y + 0.6 * MM,
                        0.0,
                    ))),
                );
            }
        }
        let block = part.material(Material::plastic(Vec3::splat(0.03), 0.45));
        part.add(block, &cuboid(Vec3::new(-h.x, 2.0 * MM, -h.z + 2.0 * MM), Vec3::new(x0, 0.5 * s.y, h.z - 2.0 * MM)));
        let terms = self.terminals();
        let pitch = 9.5 * MM;
        for (k, &c) in terms.iter().enumerate() {
            if k + 1 < terms.len() {
                part.add(
                    block,
                    &cuboid(
                        Vec3::new(-h.x, 0.5 * s.y - 0.1 * MM, c.z + 0.5 * pitch - 0.6 * MM),
                        Vec3::new(x0, c.y + 5.0 * MM, c.z + 0.5 * pitch + 0.6 * MM),
                    ),
                );
            }
            part.add(
                cover_m,
                &cuboid(
                    Vec3::new(c.x - 3.5 * MM, 0.5 * s.y - 0.1 * MM, c.z - 3.5 * MM),
                    Vec3::new(c.x + 3.5 * MM, c.y - 1.0 * MM, c.z + 3.5 * MM),
                ),
            );
            part.add(
                cover_m,
                &crate::families::electrical::slotted_head(2.8 * MM, 2.2 * MM, true)
                    .transformed(Affine3A::from_translation(c - Vec3::Y * 1.0 * MM)),
            );
        }
        let pot = part.material(Material::plastic(Vec3::new(0.7, 0.6, 0.15), 0.4));
        part.add(
            pot,
            &cylinder(2.0 * MM, 0.5 * s.y - 0.1 * MM, 0.5 * s.y + 1.2 * MM, 0.0, 16).transformed(Affine3A::from_translation(Vec3::new(
                x0 - 4.0 * MM,
                0.0,
                terms[terms.len() - 1].z + 7.5 * MM,
            ))),
        );
        let led = part.material(Material::plastic(Vec3::new(0.05, 0.4, 0.05), 0.2).clearcoat(1.0, 0.05));
        part.add(
            led,
            &cylinder(1.5 * MM, 0.5 * s.y - 0.1 * MM, 0.5 * s.y + 1.0 * MM, 0.0, 12).transformed(Affine3A::from_translation(Vec3::new(
                x0 - 9.0 * MM,
                0.0,
                terms[terms.len() - 1].z + 7.5 * MM,
            ))),
        );
        if self.cover {
            let flap = part.material(Material::thin_glass(Vec3::new(0.92, 0.93, 0.95)));
            part.add(
                flap,
                &extrude_x(
                    &rounded_rect(Vec2::new(s.z - 6.0 * MM, 1.2 * MM), 0.3 * MM)
                        .into_iter()
                        .map(|p| p + Vec2::new(0.0, terms[0].y + 6.0 * MM))
                        .collect::<Vec<_>>(),
                    &[],
                    -h.x - 0.5 * MM,
                    x0 + 1.0 * MM,
                    0.0,
                ),
            );
        }
        part.hull(hull::cuboid(
            Vec3::new(-h.x, 0.0, -h.z),
            Vec3::new(h.x, s.y + if self.model == PsuModel::W360Fan { 1.2 * MM } else { 0.0 }, h.z),
        ));
        part
    }
}

pub fn display_unit(rng: &mut Rng) -> Part {
    DisplayUnit::sample(rng).build(rng)
}

pub fn endstop(rng: &mut Rng) -> Part {
    let s = Endstop::sample(rng);
    let mut part = s.build(rng);
    let exit = s.cable_exit();
    part.outlet(Outlet::new(exit, Cable::lead(exit.diameter, Vec3::splat(0.02))).length(0.2..1.0).carried(0.6));
    part
}

pub fn enclosed_psu(rng: &mut Rng) -> Part {
    EnclosedPsu::sample(rng).build(rng)
}
