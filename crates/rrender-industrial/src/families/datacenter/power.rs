use std::f32::consts::{FRAC_PI_2, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use super::{SheetFinish, Touch, barcode, black_plastic, board_green, gold, label, light_pipe, matrix_code, solder_mask, srgb};
use crate::families::electrical::AxialFan;
use crate::families::housings::build::perforated;
use crate::finish;
use crate::mesh::{Shape, circle, cuboid, cylinder, extrude_x, prism, rect, rounded_box, rounded_rect, sweep, torus};
use crate::metric::MM;
use crate::text::Canvas;
use crate::text::code;
use crate::{Joint, Part, hull};

#[derive(Clone, Debug)]
pub struct ServerPsu {
    pub crps: bool,
    pub watts: u32,
    pub c20: bool,
    pub latch: Touch,
    pub black: bool,
}

impl ServerPsu {
    pub fn sample(rng: &mut Rng) -> Self {
        if rng.chance(0.6) { Self::crps(rng) } else { Self::slim(rng) }
    }

    pub fn crps(rng: &mut Rng) -> Self {
        Self::with(true, *rng.choose(&[800, 1300, 1600, 2000, 2400, 3200]), rng)
    }

    pub fn slim(rng: &mut Rng) -> Self {
        Self::with(false, *rng.choose(&[495, 750, 1100, 1400, 1600]), rng)
    }

    fn with(crps: bool, watts: u32, rng: &mut Rng) -> Self {
        let latch = match rng.below(4) {
            0 | 1 => Touch::Release,
            2 => Touch::HotSwap,
            _ => Touch::ColdSwap,
        };
        Self { crps, watts, c20: watts >= 2000, latch, black: rng.chance(0.35) }
    }

    pub fn size(&self) -> Vec3 {
        if self.crps { Vec3::new(73.5 * MM, 39.0 * MM, 185.0 * MM) } else { Vec3::new(54.5 * MM, 40.5 * MM, 220.0 * MM) }
    }

    pub fn connector(&self) -> Vec3 {
        let s = self.size();
        Vec3::new(-0.5 * s.x + 0.3 * s.x, 0.35 * s.y, -s.z - 6.0 * MM)
    }

    pub fn inlet(&self) -> Affine3A {
        let s = self.size();
        let ih = if self.c20 { 16.0 * MM } else { 15.8 * MM };
        Affine3A::from_translation(Vec3::new(0.5 * s.x - 0.5 * ih - 4.0 * MM, 0.5 * s.y, 0.0)) * Affine3A::from_rotation_z(FRAC_PI_2)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let s = self.size();
        let (w, h, l) = (s.x, s.y, s.z);
        let mut part = Part::new(
            "server_psu",
            format!(
                "{} hot-swap PSU {} W, IEC {} inlet",
                if self.crps { "CRPS" } else { "1U" },
                self.watts,
                if self.c20 { "C20" } else { "C14" }
            ),
        );
        let housing = part.material(if self.black { SheetFinish::Black.material(rng) } else { SheetFinish::Zinc.material(rng) });
        let t = 0.8 * MM;
        let vent_l = 0.3 * l;
        part.add(housing, &cuboid(Vec3::new(-0.5 * w, 0.0, -l + vent_l), Vec3::new(0.5 * w, h - t, -6.0 * MM)));
        part.add(housing, &cuboid(Vec3::new(-0.5 * w, 0.0, -l), Vec3::new(0.5 * w, h - t - 3.0 * MM, -l + vent_l)));
        for x in [-0.5 * w, 0.5 * w - t] {
            part.add(housing, &cuboid(Vec3::new(x, h - t - 3.0 * MM, -l), Vec3::new(x + t, h - t, -l + vent_l)));
        }
        part.add(housing, &cuboid(Vec3::new(-0.5 * w, h - t - 3.0 * MM, -l), Vec3::new(0.5 * w, h - t, -l + t)));
        let inside = part.material(Material::plastic(Vec3::splat(0.01), 0.8));
        part.add(
            inside,
            &cuboid(Vec3::new(-0.5 * w + t, h - t - 3.05 * MM, -l + t), Vec3::new(0.5 * w - t, h - t - 3.0 * MM, -l + vent_l)),
        );
        let top_outline = rect(Vec2::new(-0.5 * w, 6.0 * MM), Vec2::new(0.5 * w, l));
        let pitch = 4.5 * MM;
        let (nx, nz) = (((w - 10.0 * MM) / pitch) as u32, (vent_l / pitch) as u32);
        let top = perforated(&top_outline, &[], Vec2::new(0.0, l - 4.0 * MM - 0.5 * nz as f32 * pitch), nx, nz, pitch, 1.1 * MM, h - t, h);
        part.add(housing, &top.transformed(crate::mesh::LAY_FLAT));
        let (lw, lh) = (0.45 * l, h - 8.0 * MM);
        let mut c = Canvas::new((lw / MM * 4.0) as u32, (lh / MM * 4.0) as u32, srgb(Vec3::splat(0.85)));
        let ink = [12, 12, 12];
        let (cw, ch) = (c.w as i32, c.h as i32);
        c.text(0.3 * cw as f32, 0.8 * ch as f32, 0.18 * ch as f32, 0.55 * cw as f32, &format!("{} W", self.watts), ink);
        let lines = [
            format!("AC 100-240V {}A", if self.watts > 1500 { 16 } else { 10 }),
            format!("DC 12V {}A", self.watts / 12),
            format!("P/N {}", code(rng, 3, 5)),
        ];
        for (k, line) in lines.iter().enumerate() {
            c.small_text(6, (0.55 * ch as f32) as i32 - 14 * k as i32, 2, line, ink);
        }
        barcode(&mut c, rng, 6, 4, cw / 2, ch / 6, ink);
        matrix_code(&mut c, rng, cw - ch / 3 - 6, 4, ch / 3, ink);
        let at = Affine3A::from_cols(Vec3::NEG_Z.into(), Vec3::Y.into(), Vec3::X.into(), Vec3::new(0.5 * w, 4.0 * MM, -0.35 * l).into());
        label(&mut part, &c, Vec2::new(lw, lh), at, 0.4);

        let face = part.material(black_plastic(rng));
        part.add(face, &rounded_box(Vec3::new(-0.5 * w, 0.0, -6.5 * MM), Vec3::new(0.5 * w, h, -0.5 * MM), 1.0 * MM));
        let fan_r = 0.5 * (h - 4.0 * MM).min(0.55 * w);
        let fan_c = Vec2::new(-0.5 * w + fan_r + 2.5 * MM, 0.5 * h);
        let grille = part.material(finish::black_paint(rng));
        let mut g = Shape::new();
        for k in 1..4 {
            let r = fan_r * k as f32 / 3.5;
            g.append(&torus(r, 0.5 * MM, 48, 6));
        }
        for k in 0..4 {
            let a = TAU * k as f32 / 4.0 + 0.4;
            let dir = Vec3::new(a.cos(), 0.0, -a.sin());
            g.append(&sweep(&[dir * 2.0 * MM, dir * fan_r], &circle(0.45 * MM, 6), false, true, Vec3::Y));
        }
        g.append(&cylinder(0.25 * fan_r, -0.6 * MM, 0.6 * MM, 0.2 * MM, 24));
        part.add(
            grille,
            &g.transformed(Affine3A::from_translation(Vec3::new(fan_c.x, fan_c.y, -0.2 * MM)) * Affine3A::from_rotation_x(FRAC_PI_2)),
        );
        let dark = part.material(Material::plastic(Vec3::splat(0.008), 0.8));
        part.add(
            dark,
            &cylinder(fan_r, -MM, 0.0, 0.0, 48)
                .transformed(Affine3A::from_translation(Vec3::new(fan_c.x, fan_c.y, -0.9 * MM)) * Affine3A::from_rotation_x(FRAC_PI_2)),
        );
        let inlet = part.material(black_plastic(rng));
        let (iw, ih) = if self.c20 { (19.6 * MM, 16.0 * MM) } else { (24.0 * MM, 15.8 * MM) };
        let ic = Vec2::new(0.5 * w - 0.5 * ih - 4.0 * MM, 0.5 * h);
        let (sx, sy) = (ih, iw.min(h - 3.0 * MM));
        let mouth = rect(Vec2::new(-0.5 * sx + 1.2 * MM, -0.5 * sy + 1.2 * MM), Vec2::new(0.5 * sx - 1.2 * MM, 0.5 * sy - 1.2 * MM));
        let shroud = prism(&rounded_rect(Vec2::new(sx + 2.4 * MM, sy + 2.0 * MM), 1.0 * MM), &[mouth], 0.0, 1.5 * MM, 0.3 * MM);
        part.add(inlet, &shroud.transformed(Affine3A::from_translation(Vec3::new(ic.x, ic.y, -0.5 * MM))));
        part.add(
            inlet,
            &cuboid(Vec3::new(ic.x - 0.5 * sx, ic.y - 0.5 * sy, -9.0 * MM), Vec3::new(ic.x + 0.5 * sx, ic.y + 0.5 * sy, -8.0 * MM)),
        );
        let pins = part.material(finish::nickel(rng));
        for k in [-1.0f32, 0.0, 1.0] {
            let p = Vec3::new(ic.x + if k == 0.0 { -0.28 * sx } else { 0.15 * sx }, ic.y + k * 0.25 * sy, -8.0 * MM);
            let (a, b) = if self.c20 {
                (Vec3::new(0.4, 2.4, 0.0), Vec3::new(2.4, 0.4, 0.0))
            } else {
                (Vec3::new(0.8, 2.0, 0.0), Vec3::new(0.8, 2.0, 0.0))
            };
            let half = if k == 0.0 { a } else { b } * MM;
            part.add(pins, &cuboid(p - Vec3::new(half.x, half.y, 0.0), p + Vec3::new(half.x, half.y, 6.5 * MM)));
        }
        let (led_c, led_on) = (Vec3::new(0.1, 0.9, 0.15), rng.chance(0.6));
        let led = part.material(light_pipe(rng, led_c, led_on));
        part.add(
            led,
            &cylinder(1.2 * MM, -0.6 * MM, 0.4 * MM, 0.2 * MM, 12)
                .transformed(Affine3A::from_translation(Vec3::new(ic.x, h - 3.0 * MM, 0.0)) * Affine3A::from_rotation_x(FRAC_PI_2)),
        );

        let green = board_green(rng);
        let pcb = part.material(solder_mask(rng, green));
        let con = self.connector();
        let (cw2, ct) = (0.42 * w, 1.6 * MM);
        part.add(
            pcb,
            &cuboid(
                Vec3::new(con.x - 0.5 * cw2, con.y - 0.5 * ct, -l - 6.0 * MM),
                Vec3::new(con.x + 0.5 * cw2, con.y + 0.5 * ct, -l + 2.0 * MM),
            ),
        );
        let fingers = part.material(gold());
        let mut f = Shape::new();
        let n = (cw2 / (1.27 * MM)) as u32;
        for k in 0..n {
            let x = con.x - 0.5 * cw2 + (k as f32 + 0.5) * cw2 / n as f32;
            let width = if k % 6 < 2 { 1.0 } else { 0.6 } * MM;
            for (y0, y1) in [(con.y + 0.5 * ct, con.y + 0.5 * ct + 0.03 * MM), (con.y - 0.5 * ct - 0.03 * MM, con.y - 0.5 * ct)] {
                f.append(&cuboid(Vec3::new(x - 0.5 * width, y0, -l - 5.6 * MM), Vec3::new(x + 0.5 * width, y1, -l - 0.5 * MM)));
            }
        }
        part.add(fingers, &f);
        part.hull(hull::cuboid(Vec3::new(-0.5 * w, 0.0, -l - 6.0 * MM), Vec3::new(0.5 * w, h, 0.0)));

        let pivot = Vec3::new(0.0, 4.0 * MM, 2.0 * MM);
        let handle = part.joint("handle", Joint::revolute("handle", 0, 0, Vec3::X, pivot, 0.0..FRAC_PI_2).spread(0.5));
        let hm = part.material_on(handle, black_plastic(rng));
        let hw = 0.55 * w;
        let hx = if self.crps { 0.1 * w } else { 0.0 };
        let (x0, x1) = (hx - 0.5 * hw, hx + 0.5 * hw);
        let reach = (h - 9.0 * MM).min(26.0 * MM);
        let arm = rect(Vec2::new(0.0, 0.0), Vec2::new(4.0 * MM, reach));
        part.add(
            hm,
            &extrude_x(&arm, &[], x0, x0 + 3.5 * MM, 0.4 * MM).transformed(Affine3A::from_translation(Vec3::new(
                0.0,
                pivot.y - 2.0 * MM,
                0.0,
            ))),
        );
        part.add(
            hm,
            &extrude_x(&arm, &[], x1 - 3.5 * MM, x1, 0.4 * MM).transformed(Affine3A::from_translation(Vec3::new(
                0.0,
                pivot.y - 2.0 * MM,
                0.0,
            ))),
        );
        part.add(
            hm,
            &rounded_box(Vec3::new(x0, pivot.y + reach - 8.0 * MM, 0.0), Vec3::new(x1, pivot.y + reach - 2.0 * MM, 6.0 * MM), 2.0 * MM),
        );
        part.add(
            hm,
            &cylinder(2.5 * MM, x0, x1, 0.3 * MM, 16)
                .transformed(Affine3A::from_translation(Vec3::new(0.0, pivot.y, pivot.z)) * Affine3A::from_rotation_z(-FRAC_PI_2)),
        );
        part.hull_on(
            handle,
            hull::cuboid(Vec3::new(x0, pivot.y - 2.5 * MM, -0.5 * MM), Vec3::new(x1, pivot.y + reach - 2.0 * MM, 6.0 * MM)),
        );

        let latch = part.joint("latch", Joint::prismatic("latch", 0, 0, Vec3::X, 0.0..3.0 * MM).spread(0.4));
        let lm = part.material_on(latch, self.latch.material(rng));
        let lx = if self.crps { -0.5 * w + 1.0 * MM } else { 0.5 * w - 9.0 * MM };
        let (ly0, ly1) = (h - 14.0 * MM, h - 2.0 * MM);
        part.add(lm, &rounded_box(Vec3::new(lx, ly0, -2.0 * MM), Vec3::new(lx + 8.0 * MM, ly1, 4.0 * MM), 1.2 * MM));
        part.hull_on(latch, hull::cuboid(Vec3::new(lx, ly0, -2.0 * MM), Vec3::new(lx + 8.0 * MM, ly1, 4.0 * MM)));
        part
    }
}

pub fn server_psu(rng: &mut Rng) -> Part {
    ServerPsu::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct FanModule {
    pub fan: u32,
    pub dual: bool,
    pub touch: Touch,
    pub color: Vec3,
}

impl FanModule {
    pub fn sample(rng: &mut Rng) -> Self {
        let fan = *rng.choose(&[40, 40, 60, 60, 80]);
        Self::new(fan, rng)
    }

    pub fn new(fan: u32, rng: &mut Rng) -> Self {
        Self {
            fan,
            dual: fan == 40 && rng.chance(0.7) || fan == 60 && rng.chance(0.3),
            touch: if rng.chance(0.75) { Touch::HotSwap } else { Touch::ColdSwap },
            color: if rng.chance(0.85) { Vec3::splat(0.02) } else { Vec3::splat(0.35) },
        }
    }

    fn fan_depth(&self) -> f32 {
        match self.fan {
            40 => 28.0 * MM,
            60 => 38.0 * MM,
            _ => 38.0 * MM,
        }
    }

    pub fn size(&self) -> Vec3 {
        let side = self.fan as f32 * MM;
        let depth = if self.dual { 2.0 * self.fan_depth() } else { self.fan_depth() };
        Vec3::new(side + 6.0 * MM, side + 14.0 * MM, depth + 6.0 * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let s = self.size();
        let (w, h, d) = (s.x, s.y, s.z);
        let side = self.fan as f32 * MM;
        let mut part = Part::new(
            "fan_module",
            format!(
                "Hot-swap fan module, {} mm{}, {} carrier, {} handle",
                self.fan,
                if self.dual { " dual rotor" } else { "" },
                if self.color.x > 0.1 { "gray" } else { "black" },
                if self.touch == Touch::HotSwap { "blue" } else { "terracotta" }
            ),
        );
        let sizes = &crate::families::electrical::FAN_SIZES;
        let size = (0..sizes.len())
            .filter(|&i| sizes[i].0 == self.fan as f32)
            .max_by(|&a, &b| sizes[a].1.total_cmp(&sizes[b].1))
            .expect("fan size");
        let mut spec = AxialFan::side(self.fan, rng);
        spec.size = size;
        spec.guard = false;
        spec.color = Vec3::splat(0.02);
        let fan_d = spec.frame().1;
        let mut fan = spec.build(rng);
        fan.hulls.clear();
        fan.hull_links.clear();
        let count = if self.dual { 2 } else { 1 };
        let pitch = (d - 6.0 * MM) / count as f32;
        for k in 0..count {
            let z_in = -3.0 * MM - k as f32 * pitch;
            let at =
                Affine3A::from_translation(Vec3::new(0.0, 10.0 * MM + 0.5 * side, z_in - fan_d)) * Affine3A::from_rotation_x(FRAC_PI_2);
            part.append(&fan, at, 0);
        }
        let body = part.material(finish::molded_batch(rng, self.color));
        let wall = 2.5 * MM;
        part.add(body, &cuboid(Vec3::new(-0.5 * w, 0.0, -d), Vec3::new(-0.5 * w + wall, h - 4.0 * MM, 0.0)));
        part.add(body, &cuboid(Vec3::new(0.5 * w - wall, 0.0, -d), Vec3::new(0.5 * w, h - 4.0 * MM, 0.0)));
        part.add(body, &cuboid(Vec3::new(-0.5 * w, 0.0, -d), Vec3::new(0.5 * w, 10.0 * MM, 0.0)));
        part.add(body, &rounded_box(Vec3::new(-0.5 * w, h - 8.0 * MM, -d), Vec3::new(0.5 * w, h - 3.0 * MM, 0.0), 1.0 * MM));
        let guard = part.material(black_plastic(rng));
        let ring = rect(Vec2::new(-0.5 * w, 10.0 * MM), Vec2::new(0.5 * w, h - 8.0 * MM));
        let holes: Vec<Vec<Vec2>> = (0..3)
            .flat_map(|i| (0..3).map(move |j| (i, j)))
            .map(|(i, j)| {
                let c = Vec2::new((i as f32 - 1.0) * side / 3.0, 10.0 * MM + 0.5 * side + (j as f32 - 1.0) * side / 3.0);
                rounded_rect(Vec2::splat(side / 3.0 - 2.5 * MM), 1.5 * MM).into_iter().map(|p| p + c).collect()
            })
            .collect();
        part.add(guard, &prism(&ring, &holes, -1.5 * MM, 0.0, 0.2 * MM));
        let conn = part.material(black_plastic(rng));
        part.add(conn, &cuboid(Vec3::new(-8.0 * MM, -0.0, -0.6 * d), Vec3::new(8.0 * MM, 1.5 * MM, -0.4 * d)));
        let pins = part.material(gold());
        for k in 0..6 {
            let x = -6.0 * MM + k as f32 * 2.4 * MM;
            part.add(pins, &cuboid(Vec3::new(x - 0.4 * MM, -0.05 * MM, -0.58 * d), Vec3::new(x + 0.4 * MM, 0.0, -0.42 * d)));
        }
        part.hull(hull::cuboid(Vec3::new(-0.5 * w, 0.0, -d), Vec3::new(0.5 * w, h - 3.0 * MM, 0.0)));

        let pivot = Vec3::new(0.0, h - 3.0 * MM, -d + 4.0 * MM);
        let handle = part.joint("handle", Joint::revolute("handle", 0, 0, Vec3::NEG_X, pivot, 0.0..FRAC_PI_2).spread(0.4));
        let hm = part.material_on(handle, self.touch.material(rng));
        let hw = 0.7 * w;
        let (y0, y1) = (pivot.y - 0.5 * MM, pivot.y + 3.5 * MM);
        for x in [-0.5 * hw, 0.5 * hw - 3.0 * MM] {
            part.add(hm, &rounded_box(Vec3::new(x, y0, pivot.z - 2.0 * MM), Vec3::new(x + 3.0 * MM, y1, -8.0 * MM), 1.0 * MM));
        }
        part.add(hm, &rounded_box(Vec3::new(-0.5 * hw, y0, -14.0 * MM), Vec3::new(0.5 * hw, y1 + 1.0 * MM, -6.0 * MM), 1.5 * MM));
        part.hull_on(
            handle,
            hull::cuboid(
                Vec3::new(-0.5 * hw - 2.0 * MM, pivot.y - 0.5 * MM, pivot.z - 2.0 * MM),
                Vec3::new(0.5 * hw + 2.0 * MM, pivot.y + 3.5 * MM, -6.0 * MM),
            ),
        );
        part
    }
}

pub fn fan_module(rng: &mut Rng) -> Part {
    FanModule::sample(rng).build(rng)
}
