use std::f32::consts::{FRAC_PI_2, PI};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use super::{
    SheetFinish, Touch, barcode, black_plastic, board_green, epoxy, gold, label, light_pipe, matrix_code, solder_mask, srgb, status_color,
};
use crate::families::electronics::Rj45Jack;
use crate::families::housings::build::{Frame, Sheet};
use crate::finish::{self, Grain};
use crate::mesh::{circle_at, cuboid, cylinder, extrude_x, prism, rect, rounded_box, slot};
use crate::metric::MM;
use crate::text::Canvas;
use crate::{Joint, Part, hull};

fn standing_board(outline: &[Vec2], holes: &[Vec<Vec2>], thickness: f32) -> crate::mesh::Shape {
    prism(outline, holes, -0.5 * thickness, 0.5 * thickness, 0.0)
}

#[allow(clippy::too_many_arguments)]
fn fingers(part: &mut Part, slot: usize, count: u32, pitch: f32, x: f32, y0: f32, height: f32, thickness: f32, key: Option<(f32, f32)>) {
    let width = 0.62 * pitch;
    let mut both = crate::mesh::Shape::new();
    for k in 0..count {
        let px = x + (k as f32 - 0.5 * (count - 1) as f32) * pitch;
        if let Some((kx, gap)) = key
            && (px - kx).abs() < gap
        {
            continue;
        }
        for (z0, z1) in [(0.5 * thickness, 0.5 * thickness + 0.03 * MM), (-0.5 * thickness - 0.03 * MM, -0.5 * thickness)] {
            both.append(&cuboid(Vec3::new(px - 0.5 * width, y0, z0), Vec3::new(px + 0.5 * width, y0 + height, z1)));
        }
    }
    part.add(slot, &both);
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DimmGeneration {
    Ddr4,
    Ddr5,
}

impl DimmGeneration {
    pub fn key(self) -> f32 {
        match self {
            DimmGeneration::Ddr4 => -3.85 * MM,
            DimmGeneration::Ddr5 => -1.65 * MM,
        }
    }
}

#[derive(Clone, Debug)]
pub struct Dimm {
    pub generation: DimmGeneration,
    pub height: f32,
    pub dual_sided: bool,
    pub spreader: Option<Vec3>,
    pub capacity: u32,
    pub mask: Vec3,
}

impl Dimm {
    pub fn sample(rng: &mut Rng) -> Self {
        if rng.chance(0.5) { Self::ddr4(rng) } else { Self::ddr5(rng) }
    }

    pub fn ddr4(rng: &mut Rng) -> Self {
        Self::new(DimmGeneration::Ddr4, rng)
    }

    pub fn ddr5(rng: &mut Rng) -> Self {
        Self::new(DimmGeneration::Ddr5, rng)
    }

    pub fn new(generation: DimmGeneration, rng: &mut Rng) -> Self {
        let spreader = match rng.below(10) {
            0..=5 => None,
            6 | 7 => Some(Vec3::splat(0.6)),
            8 => Some(Vec3::splat(0.03)),
            _ => Some(Vec3::new(0.03, 0.08, 0.3)),
        };
        Self {
            generation,
            height: if rng.chance(0.85) { 31.25 * MM } else { 18.75 * MM },
            dual_sided: rng.chance(0.6),
            spreader,
            capacity: *rng.choose(&[16, 32, 32, 64, 64, 128]),
            mask: board_green(rng),
        }
    }

    pub fn length(&self) -> f32 {
        133.35 * MM
    }

    pub fn thickness(&self) -> f32 {
        if self.spreader.is_some() {
            6.6 * MM
        } else if self.dual_sided {
            4.0 * MM
        } else {
            2.6 * MM
        }
    }

    pub fn latch_notch(&self) -> f32 {
        (0.55 * self.height).min(17.0 * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (l, h, t) = (self.length(), self.height, 1.27 * MM);
        let ddr = if self.generation == DimmGeneration::Ddr4 { "DDR4" } else { "DDR5" };
        let mut part = Part::new(
            "dimm",
            format!(
                "{ddr} RDIMM {} GB, {}{}{}",
                self.capacity,
                if self.dual_sided { "2Rx4" } else { "1Rx8" },
                if h < 20.0 * MM { ", VLP" } else { "" },
                if self.spreader.is_some() { ", heat spreader" } else { "" }
            ),
        );
        let pcb = part.material(solder_mask(rng, self.mask));
        let key = self.generation.key();
        let notch_y = self.latch_notch();
        let hl = 0.5 * l;
        let bow = if self.generation == DimmGeneration::Ddr4 { 0.5 * MM } else { 0.0 };
        let mut outline = vec![Vec2::new(-hl + 1.0 * MM, bow)];
        for k in 1..8 {
            let x = -hl + 1.0 * MM + (key - 0.6 * MM + hl - 1.0 * MM) * k as f32 / 8.0;
            outline.push(Vec2::new(x, bow * (x / hl).powi(2)));
        }
        outline.extend([
            Vec2::new(key - 0.6 * MM, 0.0),
            Vec2::new(key - 0.6 * MM, 4.0 * MM),
            Vec2::new(key + 0.6 * MM, 4.0 * MM),
            Vec2::new(key + 0.6 * MM, 0.0),
        ]);
        for k in 1..8 {
            let x = key + 0.6 * MM + (hl - 1.0 * MM - key - 0.6 * MM) * k as f32 / 8.0;
            outline.push(Vec2::new(x, bow * (x / hl).powi(2)));
        }
        outline.extend([
            Vec2::new(hl - 1.0 * MM, bow),
            Vec2::new(hl, 3.0 * MM),
            Vec2::new(hl, notch_y - 1.5 * MM),
            Vec2::new(hl - 1.5 * MM, notch_y - 0.8 * MM),
            Vec2::new(hl - 1.5 * MM, notch_y + 0.8 * MM),
            Vec2::new(hl, notch_y + 1.5 * MM),
            Vec2::new(hl, h - 1.0 * MM),
            Vec2::new(hl - 1.0 * MM, h),
            Vec2::new(-hl + 1.0 * MM, h),
            Vec2::new(-hl, h - 1.0 * MM),
            Vec2::new(-hl, notch_y + 1.5 * MM),
            Vec2::new(-hl + 1.5 * MM, notch_y + 0.8 * MM),
            Vec2::new(-hl + 1.5 * MM, notch_y - 0.8 * MM),
            Vec2::new(-hl, notch_y - 1.5 * MM),
            Vec2::new(-hl, 3.0 * MM),
        ]);
        part.add(pcb, &standing_board(&outline, &[], t));
        let gold_m = part.material(gold());
        fingers(&mut part, gold_m, 144, 0.85 * MM, 0.0, 0.6 * MM, 3.4 * MM, t, Some((key, 0.9 * MM)));

        let dram = part.material(epoxy(rng));
        let per_side = if self.generation == DimmGeneration::Ddr4 { 9 } else { 10 };
        let (pw, ph, pt) = (if per_side == 9 { 9.0 * MM } else { 8.4 * MM }, (11.0 * MM).min(h - 9.0 * MM), 1.1 * MM);
        let row_y = 6.5 * MM + 0.5 * ph + if h > 25.0 * MM { 3.5 * MM } else { 0.0 };
        let rcd_w = 13.0 * MM;
        let usable = l - 8.0 * MM - rcd_w;
        let pitch = usable / per_side as f32;
        let xs: Vec<f32> = (0..per_side)
            .map(|k| {
                let x = -0.5 * l + 4.0 * MM + (k as f32 + 0.5) * pitch;
                if k >= per_side / 2 { x + rcd_w } else { x }
            })
            .collect();
        let sides: &[f32] = if self.dual_sided { &[1.0, -1.0] } else { &[1.0] };
        for &side in sides {
            for &x in &xs {
                let (z0, z1) = if side > 0.0 { (0.5 * t, 0.5 * t + pt) } else { (-0.5 * t - pt, -0.5 * t) };
                part.add(dram, &cuboid(Vec3::new(x - 0.5 * pw, row_y - 0.5 * ph, z0), Vec3::new(x + 0.5 * pw, row_y + 0.5 * ph, z1)));
            }
        }
        let rcd_c = Vec2::new(-0.5 * l + 4.0 * MM + (per_side / 2) as f32 * pitch + 0.5 * rcd_w, row_y);
        part.add(
            dram,
            &cuboid(
                Vec3::new(rcd_c.x - 5.5 * MM, rcd_c.y - 4.0 * MM, 0.5 * t),
                Vec3::new(rcd_c.x + 5.5 * MM, rcd_c.y + 4.0 * MM, 0.5 * t + 1.3 * MM),
            ),
        );
        if self.generation == DimmGeneration::Ddr5 {
            part.add(
                dram,
                &cuboid(
                    Vec3::new(-0.5 * l + 6.0 * MM, h - 7.0 * MM, 0.5 * t),
                    Vec3::new(-0.5 * l + 11.0 * MM, h - 2.5 * MM, 0.5 * t + 0.9 * MM),
                ),
            );
            part.add(
                dram,
                &cuboid(
                    Vec3::new(0.5 * l - 9.0 * MM, h - 6.0 * MM, 0.5 * t),
                    Vec3::new(0.5 * l - 6.0 * MM, h - 3.0 * MM, 0.5 * t + 0.8 * MM),
                ),
            );
        }
        let passives = part.material(Material::plastic(Vec3::new(0.42, 0.32, 0.2), 0.5));
        let mut caps = crate::mesh::Shape::new();
        for k in 0..36 {
            let x = -0.5 * l + 6.0 * MM + k as f32 * (l - 12.0 * MM) / 35.0;
            if (x - key).abs() < 2.0 * MM {
                continue;
            }
            caps.append(&cuboid(Vec3::new(x - 0.5 * MM, 4.6 * MM, 0.5 * t), Vec3::new(x + 0.5 * MM, 5.1 * MM, 0.5 * t + 0.5 * MM)));
        }
        part.add(passives, &caps);

        if let Some(color) = self.spreader {
            let spreader = part.material(if color.x > 0.3 { finish::aluminium(rng, Grain::U) } else { finish::anodized(rng, Some(color)) });
            let (y0, y1) = (5.0 * MM, h - 0.8 * MM);
            for side in [1.0f32, -1.0] {
                let z = side * 0.5 * t;
                let z1 = side * (0.5 * self.thickness());
                let (a, b) = (z.min(z1), z.max(z1));
                part.add(
                    spreader,
                    &cuboid(
                        Vec3::new(-0.5 * l + 3.5 * MM, y0, if side > 0.0 { b - 0.6 * MM } else { a }),
                        Vec3::new(0.5 * l - 3.5 * MM, y1, if side > 0.0 { b } else { a + 0.6 * MM }),
                    ),
                );
                part.add(spreader, &cuboid(Vec3::new(-0.5 * l + 3.5 * MM, y1 - 0.6 * MM, a), Vec3::new(0.5 * l - 3.5 * MM, y1, b)));
            }
            let clip = part.material(finish::stainless(rng, Grain::None));
            for x in [-0.25 * l, 0.25 * l] {
                part.add(
                    clip,
                    &cuboid(
                        Vec3::new(x - 2.5 * MM, y0 + 2.0 * MM, -0.5 * self.thickness() - 0.4 * MM),
                        Vec3::new(x + 2.5 * MM, y1 + 0.4 * MM, 0.5 * self.thickness() + 0.4 * MM),
                    ),
                );
            }
        } else {
            let (lw, lh) = (24.0 * MM, (h - row_y - 0.5 * ph - 1.5 * MM).max(6.0 * MM));
            let mut c = Canvas::new(240, (lh / lw * 240.0) as u32, srgb(Vec3::splat(0.85)));
            let ink = [12, 12, 12];
            let ch = c.h as i32;
            c.small_text(6, ch - 14, 2, &format!("{} GB {ddr}", self.capacity), ink);
            c.small_text(
                6,
                ch - 28,
                2,
                &format!("PC{}-{}", if ddr == "DDR4" { 4 } else { 5 }, if ddr == "DDR4" { "3200" } else { "4800" }),
                ink,
            );
            barcode(&mut c, rng, 6, 4, 150, (ch - 36).max(4), ink);
            matrix_code(&mut c, rng, 170, 4, 60.min(ch - 6), ink);
            let at = Affine3A::from_translation(Vec3::new(-0.5 * l + 6.0 * MM, h - lh - 0.8 * MM, 0.5 * t));
            if self.dual_sided || lh > 6.0 * MM {
                label(&mut part, &c, Vec2::new(lw, lh), at, 0.45);
            }
        }
        part.hull(hull::cuboid(Vec3::new(-0.5 * l, 0.0, -0.5 * self.thickness()), Vec3::new(0.5 * l, h, 0.5 * self.thickness())));
        part
    }
}

pub fn dimm(rng: &mut Rng) -> Part {
    Dimm::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct DimmSlot {
    pub generation: DimmGeneration,
    pub two_latches: bool,
    pub color: Vec3,
    pub latch_color: Vec3,
}

const SLOT_COLORS: [Vec3; 5] = [
    Vec3::new(0.02, 0.02, 0.02),
    Vec3::new(0.02, 0.02, 0.02),
    Vec3::new(0.75, 0.75, 0.72),
    Vec3::new(0.03, 0.12, 0.45),
    Vec3::new(0.3, 0.3, 0.3),
];

impl DimmSlot {
    pub fn sample(rng: &mut Rng) -> Self {
        let generation = if rng.chance(0.5) { DimmGeneration::Ddr4 } else { DimmGeneration::Ddr5 };
        Self::new(generation, rng)
    }

    pub fn new(generation: DimmGeneration, rng: &mut Rng) -> Self {
        let color = *rng.choose(&SLOT_COLORS);
        let latch_color = if rng.chance(0.5) { color } else { *rng.choose(&SLOT_COLORS) };
        Self { generation, two_latches: generation == DimmGeneration::Ddr4 || rng.chance(0.6), color, latch_color }
    }

    pub fn size(&self) -> Vec3 {
        Vec3::new(142.0 * MM, 6.6 * MM, 9.0 * MM)
    }

    pub fn seat(&self) -> Affine3A {
        Affine3A::from_translation(Vec3::new(0.0, 1.6 * MM, 0.0))
    }

    pub fn pitch(&self) -> f32 {
        7.6 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let s = self.size();
        let (l, w, h) = (s.x, s.y, s.z);
        let ddr = if self.generation == DimmGeneration::Ddr4 { "DDR4" } else { "DDR5" };
        let color = |c: Vec3| {
            if c.z > 2.0 * c.x {
                "blue"
            } else if c.x > 0.5 {
                "white"
            } else if c.x > 0.1 {
                "gray"
            } else {
                "black"
            }
        };
        let mut part = Part::new(
            "dimm_slot",
            format!(
                "{ddr} DIMM socket, 288 pins, {}, {} with {} latches",
                if self.two_latches { "two latches" } else { "one latch" },
                color(self.color),
                color(self.latch_color)
            ),
        );
        let body = part.material(finish::molded_batch(rng, self.color));
        let groove = 1.6 * MM;
        let (wall_lo, wall_hi) = (-0.5 * w, -0.5 * groove);
        let inner = 0.5 * l - 6.0 * MM;
        part.add(body, &cuboid(Vec3::new(-inner, 0.0, wall_lo), Vec3::new(inner, h, wall_hi)));
        part.add(body, &cuboid(Vec3::new(-inner, 0.0, -wall_hi), Vec3::new(inner, h, -wall_lo)));
        part.add(body, &cuboid(Vec3::new(-inner, 0.0, wall_hi), Vec3::new(inner, 1.6 * MM, -wall_hi)));
        let key = self.generation.key();
        part.add(body, &cuboid(Vec3::new(key - 0.5 * MM, 0.0, wall_hi), Vec3::new(key + 0.5 * MM, 5.4 * MM, -wall_hi)));
        for side in [-1.0f32, 1.0] {
            let (x0, x1) = (side * inner, side * (0.5 * l - 1.0 * MM));
            let (a, b) = (x0.min(x1), x0.max(x1));
            part.add(body, &cuboid(Vec3::new(a, 0.0, -0.5 * w), Vec3::new(b, h + 2.0 * MM, wall_hi)));
            part.add(body, &cuboid(Vec3::new(a, 0.0, -wall_hi), Vec3::new(b, h + 2.0 * MM, 0.5 * w)));
        }
        let tin = part.material(finish::tin(rng));
        let mut combs = crate::mesh::Shape::new();
        for k in 0..72 {
            let x = -inner + 2.0 * MM + k as f32 * (2.0 * inner - 4.0 * MM) / 71.0;
            if (x - key).abs() < 1.2 * MM {
                continue;
            }
            for z in [wall_hi, -wall_hi - 0.12 * MM] {
                combs.append(&cuboid(Vec3::new(x - 0.25 * MM, 3.0 * MM, z), Vec3::new(x + 0.25 * MM, 6.5 * MM, z + 0.12 * MM)));
            }
        }
        part.add(tin, &combs);
        part.hull(hull::cuboid(Vec3::new(-0.5 * l, 0.0, -0.5 * w), Vec3::new(0.5 * l, h, 0.5 * w)));

        let sides: &[f32] = if self.two_latches { &[1.0, -1.0] } else { &[1.0] };
        for &side in sides {
            let pivot = Vec3::new(side * (0.5 * l - 2.5 * MM), 2.0 * MM, 0.0);
            let name = if side > 0.0 { "latch" } else { "latch_left" };
            let link = part.joint(name, Joint::revolute(name, 0, 0, Vec3::Z * -side, pivot, 0.0..0.35));
            let m = part.material_on(link, finish::molded_batch(rng, self.latch_color));
            let (x0, x1) = (side * (0.5 * l - 4.5 * MM), side * (0.5 * l + 2.0 * MM));
            let (a, b) = (x0.min(x1), x0.max(x1));
            let lw = 0.8 * w;
            part.add(m, &cuboid(Vec3::new(a, 1.0 * MM, -0.5 * lw), Vec3::new(b, h + 6.0 * MM, 0.5 * lw)));
            let tab = cuboid(Vec3::new(-1.5 * MM, 0.0, -0.5 * lw), Vec3::new(1.5 * MM, 6.0 * MM, 0.5 * lw));
            let at = Affine3A::from_translation(Vec3::new(side * (0.5 * l + 1.5 * MM), h + 4.5 * MM, 0.0))
                * Affine3A::from_rotation_z(-side * 0.5);
            part.add(m, &tab.transformed(at));
            let (h0, h1) = (side * (0.5 * l - 6.0 * MM), side * (0.5 * l - 4.0 * MM));
            part.add(m, &cuboid(Vec3::new(h0.min(h1), h + 1.0 * MM, -0.3 * lw), Vec3::new(h0.max(h1), h + 3.0 * MM, 0.3 * lw)));
            part.hull_on(
                link,
                hull::cuboid(Vec3::new(a.min(h0.min(h1)), 1.0 * MM, -0.5 * lw), Vec3::new(b.max(h0.max(h1)), h + 8.0 * MM, 0.5 * lw)),
            );
        }
        part
    }
}

pub fn dimm_slot(rng: &mut Rng) -> Part {
    DimmSlot::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct PcieSlot {
    pub lanes: u32,
    pub latch: bool,
    pub color: Vec3,
}

impl PcieSlot {
    pub fn sample(rng: &mut Rng) -> Self {
        let lanes = *rng.choose(&[4, 8, 16, 16, 16]);
        Self::new(lanes, rng)
    }

    pub fn new(lanes: u32, rng: &mut Rng) -> Self {
        let color = *rng.choose(&[Vec3::splat(0.02), Vec3::splat(0.02), Vec3::splat(0.75), Vec3::new(0.03, 0.1, 0.4)]);
        Self { lanes, latch: lanes >= 8 && rng.chance(0.6), color }
    }

    pub fn length(&self) -> f32 {
        match self.lanes {
            4 => 39.0 * MM,
            8 => 56.0 * MM,
            _ => 89.0 * MM,
        }
    }

    pub fn height(&self) -> f32 {
        11.25 * MM
    }

    pub fn seat(&self) -> Affine3A {
        Affine3A::from_translation(Vec3::new(0.0, 3.0 * MM, 0.0))
    }

    pub fn key(&self) -> f32 {
        -0.5 * self.length() + 1.8 * MM + 11.65 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (l, w, h) = (self.length(), 7.5 * MM, self.height());
        let color = if self.color.z > 2.0 * self.color.x {
            "blue"
        } else if self.color.x > 0.5 {
            "white"
        } else {
            "black"
        };
        let mut part =
            Part::new("pcie_slot", format!("PCIe x{} slot, {color}{}", self.lanes, if self.latch { ", retention latch" } else { "" }));
        let body = part.material(finish::molded_batch(rng, self.color));
        let groove = 1.9 * MM;
        part.add(body, &cuboid(Vec3::new(-0.5 * l, 0.0, -0.5 * w), Vec3::new(0.5 * l, h, -0.5 * groove)));
        part.add(body, &cuboid(Vec3::new(-0.5 * l, 0.0, 0.5 * groove), Vec3::new(0.5 * l, h, 0.5 * w)));
        part.add(body, &cuboid(Vec3::new(-0.5 * l, 0.0, -0.5 * groove), Vec3::new(0.5 * l, 3.0 * MM, 0.5 * groove)));
        for x in [-0.5 * l, 0.5 * l - 1.8 * MM, self.key() - 0.6 * MM] {
            part.add(
                body,
                &cuboid(
                    Vec3::new(x, 0.0, -0.5 * groove),
                    Vec3::new(x + if x == self.key() - 0.6 * MM { 1.2 * MM } else { 1.8 * MM }, h, 0.5 * groove),
                ),
            );
        }
        let tin = part.material(gold());
        let mut combs = crate::mesh::Shape::new();
        let n = ((l - 6.0 * MM) / (1.0 * MM)) as u32;
        for k in 0..n {
            let x = -0.5 * l + 2.5 * MM + k as f32 * 1.0 * MM;
            if (x - self.key()).abs() < 1.0 * MM {
                continue;
            }
            for z in [-0.5 * groove, 0.5 * groove - 0.1 * MM] {
                combs.append(&cuboid(Vec3::new(x - 0.25 * MM, 4.0 * MM, z), Vec3::new(x + 0.25 * MM, 9.5 * MM, z + 0.1 * MM)));
            }
        }
        part.add(tin, &combs);
        if self.latch {
            let latch = part.material(finish::molded_batch(rng, if self.color.x > 0.5 { Vec3::splat(0.02) } else { Vec3::splat(0.75) }));
            part.add(latch, &cuboid(Vec3::new(0.5 * l, 0.0, -0.5 * w), Vec3::new(0.5 * l + 9.0 * MM, h - 1.0 * MM, 0.5 * w)));
            part.add(
                latch,
                &cuboid(Vec3::new(0.5 * l + 5.0 * MM, h - 1.0 * MM, -0.5 * w), Vec3::new(0.5 * l + 9.0 * MM, h + 3.0 * MM, 0.5 * w)),
            );
        }
        part.hull(hull::cuboid(
            Vec3::new(-0.5 * l, 0.0, -0.5 * w),
            Vec3::new(0.5 * l + if self.latch { 9.0 * MM } else { 0.0 }, h, 0.5 * w),
        ));
        part
    }
}

pub fn pcie_slot(rng: &mut Rng) -> Part {
    PcieSlot::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CardKind {
    Nic { ports: u32, rj45: bool },
    Hba { external: bool },
    Gpu,
}

#[derive(Clone, Debug)]
pub struct PcieCard {
    pub kind: CardKind,
    pub low_profile: bool,
    pub length: f32,
    pub lanes: u32,
    pub mask: Vec3,
    pub bracket_black: bool,
}

impl PcieCard {
    pub fn sample(rng: &mut Rng) -> Self {
        match rng.below(10) {
            0..=4 => Self::nic(rng),
            5..=7 => Self::hba(rng),
            _ => Self::gpu(rng),
        }
    }

    pub fn nic(rng: &mut Rng) -> Self {
        let rj45 = rng.chance(0.35);
        let ports = if rj45 { *rng.choose(&[2, 4]) } else { *rng.choose(&[2, 2, 4]) };
        let low_profile = rng.chance(0.65);
        let length = if low_profile { rng.range(&(120.0..168.0)) } else { rng.range(&(140.0..168.0)) } * MM;
        Self::with(CardKind::Nic { ports, rj45 }, low_profile, length, 8, rng)
    }

    pub fn hba(rng: &mut Rng) -> Self {
        let low_profile = rng.chance(0.7);
        Self::with(CardKind::Hba { external: rng.chance(0.3) }, low_profile, rng.range(&(140.0..168.0)) * MM, 8, rng)
    }

    pub fn gpu(rng: &mut Rng) -> Self {
        let low_profile = rng.chance(0.35);
        let length = if low_profile { 168.0 * MM } else { *rng.choose(&[267.0, 267.0, 312.0]) * MM };
        Self::with(CardKind::Gpu, low_profile, length, 16, rng)
    }

    fn with(kind: CardKind, low_profile: bool, length: f32, lanes: u32, rng: &mut Rng) -> Self {
        let mask = match rng.below(5) {
            0 | 1 => board_green(rng),
            2 => Vec3::new(0.01, 0.06, 0.28),
            _ => Vec3::splat(0.012),
        };
        Self { kind, low_profile, length, lanes, mask, bracket_black: rng.chance(0.25) }
    }

    pub fn height(&self) -> f32 {
        if self.low_profile { 68.9 * MM } else { 111.15 * MM }
    }

    pub fn bracket_height(&self) -> f32 {
        if self.low_profile { 79.2 * MM } else { 120.02 * MM }
    }

    pub fn width_slots(&self) -> u32 {
        if self.kind == CardKind::Gpu && !self.low_profile { 2 } else { 1 }
    }

    pub fn finger_length(&self) -> f32 {
        if self.lanes >= 16 { 82.0 * MM } else { 49.0 * MM }
    }

    pub fn bracket_face(&self) -> f32 {
        -0.5 * self.finger_length() - 14.0 * MM
    }

    pub fn qsfp(&self) -> bool {
        matches!(self.kind, CardKind::Nic { ports: 2, rj45: false }) && self.length > 160.0 * MM && !self.low_profile
    }

    pub fn tab_top(&self) -> f32 {
        self.height() + 2.5 * MM
    }

    fn bracket_width(&self) -> f32 {
        18.42 * MM + (self.width_slots() - 1) as f32 * 20.32 * MM
    }

    pub fn bracket_screw(&self) -> Vec3 {
        let xb = self.bracket_face() + 0.86 * MM;
        Vec3::new(xb - 0.86 * MM - 7.0 * MM, self.tab_top(), -3.2 * MM + 0.5 * self.bracket_width() + 4.0 * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (h, t) = (self.height(), 1.57 * MM);
        let xb = self.bracket_face() + 0.86 * MM;
        let x_end = xb + self.length;
        let fl = self.finger_length();
        let what = match self.kind {
            CardKind::Nic { ports, rj45 } => format!(
                "{ports}-port {} NIC",
                if rj45 {
                    "10GBASE-T"
                } else if self.qsfp() {
                    "100GbE QSFP28"
                } else {
                    "25GbE SFP28"
                }
            ),
            CardKind::Hba { external } => format!("SAS HBA, {} mini-SAS HD", if external { "external" } else { "internal" }),
            CardKind::Gpu => "passive GPU".to_string(),
        };
        let mut part = Part::new(
            "pcie_card",
            format!(
                "PCIe x{} {what}, {}, {:.0} mm",
                self.lanes,
                if self.low_profile { "low profile" } else { "full height" },
                self.length / MM
            ),
        );
        let pcb = part.material(solder_mask(rng, self.mask));
        let key = -0.5 * fl + 11.65 * MM;
        let step = 4.5 * MM;
        let outline = vec![
            Vec2::new(xb, step + 3.0 * MM),
            Vec2::new(-0.5 * fl - 2.0 * MM, step + 3.0 * MM),
            Vec2::new(-0.5 * fl - 2.0 * MM, step),
            Vec2::new(-0.5 * fl, step),
            Vec2::new(-0.5 * fl, 0.5 * MM),
            Vec2::new(-0.5 * fl + 0.5 * MM, 0.0),
            Vec2::new(key - 0.9 * MM, 0.0),
            Vec2::new(key - 0.9 * MM, 7.5 * MM),
            Vec2::new(key + 0.9 * MM, 7.5 * MM),
            Vec2::new(key + 0.9 * MM, 0.0),
            Vec2::new(0.5 * fl - 0.5 * MM, 0.0),
            Vec2::new(0.5 * fl, 0.5 * MM),
            Vec2::new(0.5 * fl, step),
            Vec2::new(x_end, step),
            Vec2::new(x_end, h),
            Vec2::new(xb, h),
        ];
        part.add(pcb, &standing_board(&outline, &[], t));
        let gold_m = part.material(gold());
        let count = ((fl - 2.0 * MM) / MM) as u32;
        fingers(&mut part, gold_m, count, MM, 0.0, 0.6 * MM, 3.6 * MM, t, Some((key, 1.4 * MM)));

        let bracket_m = part.material(if self.bracket_black {
            finish::black_paint(rng)
        } else if rng.chance(0.6) {
            finish::zinc_plated(rng)
        } else {
            finish::nickel(rng)
        });
        let bt = 0.86 * MM;
        let slots = self.width_slots();
        let bw = self.bracket_width();
        let (z0, z1) = (-3.2 * MM, -3.2 * MM + bw);
        let top = self.tab_top();
        let bottom = top - self.bracket_height();
        let mut ports: Vec<(Vec2, Vec2)> = Vec::new();

        let chips = part.material(epoxy(rng));
        let sink = part.material(finish::anodized(rng, Some(Vec3::splat(0.025))));
        let fin_m = sink;
        let heatsink = |part: &mut Part, c: Vec2, size: Vec2, height: f32| {
            part.add(
                fin_m,
                &cuboid(
                    Vec3::new(c.x - 0.5 * size.x, c.y - 0.5 * size.y, 0.5 * t + 1.5 * MM),
                    Vec3::new(c.x + 0.5 * size.x, c.y + 0.5 * size.y, 0.5 * t + 3.5 * MM),
                ),
            );
            let n = (size.x / (2.2 * MM)) as u32;
            let mut fins = crate::mesh::Shape::new();
            for k in 0..n {
                let x = c.x - 0.5 * size.x + (k as f32 + 0.5) * size.x / n as f32;
                fins.append(&cuboid(
                    Vec3::new(x - 0.4 * MM, c.y - 0.5 * size.y, 0.5 * t + 3.4 * MM),
                    Vec3::new(x + 0.4 * MM, c.y + 0.5 * size.y, 0.5 * t + height),
                ));
            }
            part.add(fin_m, &fins);
        };
        match self.kind {
            CardKind::Nic { ports: n, rj45 } => {
                if rj45 {
                    let jack = Rj45Jack {
                        shielded: true,
                        tab_down: true,
                        leds: Some((Vec3::new(0.1, 0.9, 0.2), Vec3::new(1.0, 0.75, 0.1))),
                        magnetics: true,
                    };
                    let jp = jack.build(rng);
                    let js = jack.size();
                    for k in 0..n {
                        let y = h - 6.0 * MM - (k as f32 + 0.5) * (js.x + 0.6 * MM);
                        if y - 0.5 * js.x < 8.0 * MM {
                            break;
                        }
                        let at = Affine3A::from_cols(
                            Vec3::NEG_Y.into(),
                            Vec3::Z.into(),
                            Vec3::X.into(),
                            Vec3::new(xb + 0.0 * MM, y, 0.5 * t).into(),
                        );
                        part.append(&jp, at, 0);
                        ports.push((Vec2::new(y - 0.5 * js.x, 0.5 * t), Vec2::new(y + 0.5 * js.x, 0.5 * t + js.y)));
                    }
                } else {
                    let qsfp = self.qsfp();
                    let (cw, ch, cl) = if qsfp { (18.75 * MM, 8.6 * MM, 52.0 * MM) } else { (14.25 * MM, 9.8 * MM, 48.0 * MM) };
                    let cage = part.material(finish::nickel(rng));
                    let dark = part.material(Material::plastic(Vec3::splat(0.01), 0.7));
                    for k in 0..n {
                        let y = h - 5.0 * MM - (k as f32 + 0.5) * (cw + 1.2 * MM);
                        if y - 0.5 * cw < 8.0 * MM {
                            break;
                        }
                        let (lo, hi) = (Vec3::new(xb - 0.5 * MM, y - 0.5 * cw, 0.5 * t), Vec3::new(xb + cl, y + 0.5 * cw, 0.5 * t + ch));
                        part.add(cage, &cuboid(Vec3::new(lo.x + 1.0 * MM, lo.y, lo.z), Vec3::new(hi.x, hi.y, lo.z + 0.3 * MM)));
                        part.add(cage, &cuboid(Vec3::new(lo.x + 1.0 * MM, lo.y, hi.z - 0.3 * MM), Vec3::new(hi.x, hi.y, hi.z)));
                        part.add(cage, &cuboid(Vec3::new(lo.x + 1.0 * MM, lo.y, lo.z), Vec3::new(hi.x, lo.y + 0.3 * MM, hi.z)));
                        part.add(cage, &cuboid(Vec3::new(lo.x + 1.0 * MM, hi.y - 0.3 * MM, lo.z), Vec3::new(hi.x, hi.y, hi.z)));
                        part.add(cage, &cuboid(Vec3::new(hi.x - 0.3 * MM, lo.y, lo.z), Vec3::new(hi.x, hi.y, hi.z)));
                        part.add(
                            dark,
                            &cuboid(
                                Vec3::new(lo.x + 12.0 * MM, lo.y + 0.3 * MM, lo.z + 0.3 * MM),
                                Vec3::new(lo.x + 12.5 * MM, hi.y - 0.3 * MM, hi.z - 0.3 * MM),
                            ),
                        );
                        part.add(
                            cage,
                            &cuboid(
                                Vec3::new(lo.x, lo.y - 0.6 * MM, lo.z - 0.2 * MM),
                                Vec3::new(lo.x + 2.0 * MM, hi.y + 0.6 * MM, lo.z + 0.3 * MM),
                            ),
                        );
                        ports.push((Vec2::new(lo.y, lo.z), Vec2::new(hi.y, hi.z)));
                    }
                }
                let c = Vec2::new(xb + 0.62 * self.length, 0.5 * h + 4.0 * MM);
                part.add(
                    chips,
                    &cuboid(
                        Vec3::new(c.x - 11.0 * MM, c.y - 11.0 * MM, 0.5 * t),
                        Vec3::new(c.x + 11.0 * MM, c.y + 11.0 * MM, 0.5 * t + 1.5 * MM),
                    ),
                );
                heatsink(&mut part, c, Vec2::splat(28.0 * MM), 12.0 * MM);
            }
            CardKind::Hba { external } => {
                let sas = part.material(finish::nickel(rng));
                let n = 2;
                for k in 0..n {
                    if external {
                        let y = h - 8.0 * MM - k as f32 * 18.0 * MM;
                        let (lo, hi) =
                            (Vec3::new(xb - 0.5 * MM, y - 6.5 * MM, 0.5 * t), Vec3::new(xb + 22.0 * MM, y + 6.5 * MM, 0.5 * t + 10.5 * MM));
                        part.add(sas, &cuboid(lo, hi));
                        ports.push((Vec2::new(lo.y, lo.z), Vec2::new(hi.y, hi.z)));
                    } else {
                        let x = xb + 0.55 * self.length + k as f32 * 22.0 * MM;
                        let shell = part.material(black_plastic(rng));
                        part.add(
                            shell,
                            &cuboid(
                                Vec3::new(x - 9.5 * MM, h - 8.0 * MM, 0.5 * t),
                                Vec3::new(x + 9.5 * MM, h + 1.0 * MM, 0.5 * t + 11.0 * MM),
                            ),
                        );
                        part.add(
                            sas,
                            &cuboid(
                                Vec3::new(x - 8.0 * MM, h + 0.5 * MM, 0.5 * t + 1.5 * MM),
                                Vec3::new(x + 8.0 * MM, h + 1.1 * MM, 0.5 * t + 9.5 * MM),
                            ),
                        );
                    }
                }
                let c = Vec2::new(xb + 0.3 * self.length + 15.0 * MM, 0.45 * h);
                part.add(
                    chips,
                    &cuboid(
                        Vec3::new(c.x - 13.0 * MM, c.y - 13.0 * MM, 0.5 * t),
                        Vec3::new(c.x + 13.0 * MM, c.y + 13.0 * MM, 0.5 * t + 1.8 * MM),
                    ),
                );
                heatsink(&mut part, c, Vec2::splat(34.0 * MM), 14.0 * MM);
                for k in 0..4 {
                    let x = c.x + 22.0 * MM + k as f32 * 9.0 * MM;
                    if x + 4.0 * MM > x_end - 4.0 * MM {
                        break;
                    }
                    part.add(
                        chips,
                        &cuboid(
                            Vec3::new(x - 4.0 * MM, 0.25 * h - 6.0 * MM, 0.5 * t),
                            Vec3::new(x + 4.0 * MM, 0.25 * h + 6.0 * MM, 0.5 * t + 1.1 * MM),
                        ),
                    );
                }
            }
            CardKind::Gpu => {
                let shroud_t = if slots == 2 { 34.0 * MM } else { 14.0 * MM };
                let shroud = part.material(if rng.chance(0.6) {
                    finish::anodized(rng, Some(Vec3::splat(0.03)))
                } else {
                    finish::anodized(rng, None)
                });
                let (x0, x1) = (xb + 2.0 * MM, x_end);
                let (y0, y1) = (step + 0.5 * MM, h);
                let wall = 1.2 * MM;
                part.add(shroud, &cuboid(Vec3::new(x0, y0, 0.5 * t + shroud_t - wall), Vec3::new(x1, y1, 0.5 * t + shroud_t)));
                part.add(shroud, &cuboid(Vec3::new(x0, y1 - wall, 0.5 * t), Vec3::new(x1, y1, 0.5 * t + shroud_t)));
                part.add(shroud, &cuboid(Vec3::new(x0, y0, 0.5 * t), Vec3::new(x1, y0 + wall, 0.5 * t + shroud_t)));
                let fins = part.material(finish::aluminium(rng, Grain::None));
                let n = ((y1 - y0 - 2.0 * wall) / (1.8 * MM)) as u32;
                let mut fin_shape = crate::mesh::Shape::new();
                for k in 0..n {
                    let y = y0 + wall + (k as f32 + 0.5) * (y1 - y0 - 2.0 * wall) / n as f32;
                    fin_shape.append(&cuboid(
                        Vec3::new(x0 + 3.0 * MM, y - 0.15 * MM, 0.5 * t + 2.0 * MM),
                        Vec3::new(x1 - 2.0 * MM, y + 0.15 * MM, 0.5 * t + shroud_t - wall),
                    ));
                }
                part.add(fins, &fin_shape);
                let power = part.material(black_plastic(rng));
                part.add(
                    power,
                    &cuboid(
                        Vec3::new(x1 - 1.0 * MM, 0.6 * h, 0.5 * t + 2.0 * MM),
                        Vec3::new(x1 + 1.5 * MM, 0.6 * h + 20.0 * MM, 0.5 * t + 9.0 * MM),
                    ),
                );
                part.add(shroud, &cuboid(Vec3::new(x0, y0, -0.5 * t - 1.5 * MM), Vec3::new(x1 - 1.0 * MM, y1, -0.5 * t - 0.3 * MM)));
            }
        }
        let mut holes: Vec<Vec<Vec2>> = ports
            .iter()
            .map(|&(lo, hi)| {
                rect(
                    Vec2::new(lo.y.max(z0 + 1.0 * MM), lo.x) - Vec2::splat(0.4 * MM),
                    Vec2::new(hi.y.min(z1 - 1.0 * MM), hi.x) + Vec2::splat(0.4 * MM),
                )
            })
            .collect();
        if self.kind == CardKind::Gpu {
            let rows = ((top - bottom - 30.0 * MM) / (6.0 * MM)) as u32;
            for k in 0..rows {
                let y = bottom + 18.0 * MM + k as f32 * 6.0 * MM;
                holes.push(slot(Vec2::new(z0 + 3.0 * MM, y), Vec2::new(z1 - 3.0 * MM, y), 1.6 * MM, 4));
            }
        }
        let tongue = (z0 + 4.0 * MM, z0 + 14.0 * MM);
        let plate_outline = vec![
            Vec2::new(tongue.0, bottom),
            Vec2::new(tongue.1, bottom),
            Vec2::new(tongue.1 + 1.0 * MM, bottom + 8.0 * MM),
            Vec2::new(z1, bottom + 9.0 * MM),
            Vec2::new(z1, top - bt),
            Vec2::new(z0, top - bt),
            Vec2::new(z0, bottom + 9.0 * MM),
            Vec2::new(tongue.0 - 1.0 * MM, bottom + 8.0 * MM),
        ];
        let plate = extrude_x(&plate_outline, &holes, xb - bt, xb, 0.0);
        part.add(bracket_m, &plate);
        let mut sheet = Sheet::new(bt, bt);
        let tab_frame = Frame { origin: Vec3::new(xb - bt, top - bt, z0), u: Vec3::NEG_X, w: Vec3::Z, n: Vec3::Y };
        let notch = circle_at(Vec2::new(7.0 * MM, 0.5 * bw + 4.0 * MM), 2.0 * MM, 12);
        sheet.flange(&tab_frame, &rect(Vec2::new(0.0, 0.0), Vec2::new(11.43 * MM, bw)), &[notch]);
        part.add(bracket_m, &sheet.shape);
        part.hull(hull::cuboid(Vec3::new(xb - bt - 11.43 * MM, bottom, z0), Vec3::new(xb, top, z1)));
        let thick = match self.kind {
            CardKind::Gpu => 0.5 * t + if slots == 2 { 34.0 * MM } else { 14.0 * MM },
            CardKind::Nic { .. } => 0.5 * t + 15.0 * MM,
            CardKind::Hba { .. } => 0.5 * t + 15.5 * MM,
        };
        part.hull(hull::cuboid(Vec3::new(xb, 0.0, -0.5 * t - 1.5 * MM), Vec3::new(x_end + 1.5 * MM, h + 1.1 * MM, thick)));
        part
    }
}

pub fn pcie_card(rng: &mut Rng) -> Part {
    PcieCard::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct PcieRiser {
    pub slots: u32,
    pub full_height: bool,
    pub depth: f32,
    pub finish: SheetFinish,
    pub touch: Touch,
}

impl PcieRiser {
    pub fn sample(rng: &mut Rng) -> Self {
        let slots = 1 + rng.below(3) as u32;
        Self {
            slots,
            full_height: rng.chance(0.6),
            depth: rng.range(&(175.0..200.0)) * MM,
            finish: SheetFinish::sample(rng),
            touch: if rng.chance(0.7) { Touch::HotSwap } else { Touch::ColdSwap },
        }
    }

    pub fn pitch(&self) -> f32 {
        20.32 * MM
    }

    fn first(&self) -> f32 {
        16.0 * MM
    }

    fn card_height(&self) -> f32 {
        if self.full_height { 111.15 * MM } else { 68.9 * MM }
    }

    pub fn rear(&self) -> f32 {
        -0.5 * 82.0 * MM - 14.0 * MM - 2.0 * MM
    }

    pub fn slots(&self) -> Vec<Affine3A> {
        (0..self.slots)
            .map(|k| {
                let y = self.first() + k as f32 * self.pitch();
                let slot = PcieSlot { lanes: 16, latch: false, color: Vec3::ZERO };
                let x = self.rear() - (-0.5 * 82.0 * MM - 14.0 * MM);
                Affine3A::from_cols(
                    Vec3::X.into(),
                    Vec3::Z.into(),
                    Vec3::NEG_Y.into(),
                    Vec3::new(x, y, 0.8 * MM + slot.seat().translation.y).into(),
                )
            })
            .collect()
    }

    fn top_y(&self) -> f32 {
        self.first() + (self.slots - 1) as f32 * self.pitch() + 12.0 * MM
    }

    fn board_ends(&self) -> (f32, f32) {
        let x0 = self.rear() + 4.0 * MM;
        (x0, x0 + 110.0 * MM)
    }

    fn standoffs(&self) -> [Vec2; 4] {
        let ((x0, x1), top) = (self.board_ends(), self.top_y());
        [
            Vec2::new(x0 + 5.0 * MM, 14.0 * MM),
            Vec2::new(x1 - 5.0 * MM, 14.0 * MM),
            Vec2::new(x0 + 5.0 * MM, top - 5.0 * MM),
            Vec2::new(x1 - 5.0 * MM, top - 5.0 * MM),
        ]
    }

    pub fn board_screws(&self) -> Vec<Vec3> {
        let (_, x1) = self.board_ends();
        self.standoffs().iter().filter(|s| s.x > x1 - 6.0 * MM).map(|s| s.extend(0.5 * 1.57 * MM)).collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let t = 1.57 * MM;
        let mut part = Part::new(
            "pcie_riser",
            format!(
                "PCIe riser, {} x16 slot{}, {}, {}",
                self.slots,
                if self.slots > 1 { "s" } else { "" },
                if self.full_height { "full height" } else { "low profile" },
                self.finish.name()
            ),
        );
        let green = board_green(rng);
        let pcb = part.material(solder_mask(rng, green));
        let fl = 82.0 * MM;
        let top_y = self.top_y();
        let (x0, x1) = self.board_ends();
        let key = -0.5 * fl + 11.65 * MM;
        let outline = vec![
            Vec2::new(-0.5 * fl, 0.0),
            Vec2::new(key - 0.9 * MM, 0.0),
            Vec2::new(key - 0.9 * MM, 7.5 * MM),
            Vec2::new(key + 0.9 * MM, 7.5 * MM),
            Vec2::new(key + 0.9 * MM, 0.0),
            Vec2::new(0.5 * fl, 0.0),
            Vec2::new(0.5 * fl, 9.0 * MM),
            Vec2::new(x1, 9.0 * MM),
            Vec2::new(x1, top_y),
            Vec2::new(x0, top_y),
            Vec2::new(x0, 9.0 * MM),
            Vec2::new(-0.5 * fl, 9.0 * MM),
        ];
        part.add(pcb, &standing_board(&outline, &[], t));
        let gold_m = part.material(gold());
        fingers(&mut part, gold_m, 80, MM, 0.0, 0.6 * MM, 3.6 * MM, t, Some((key, 1.4 * MM)));
        let slot = PcieSlot::new(16, rng);
        let slot_part = PcieSlot { latch: false, ..slot }.build(rng);
        for at in self.slots() {
            let card_x = at.translation.x;
            let y = at.translation.y;
            let frame = Affine3A::from_cols(Vec3::X.into(), Vec3::Z.into(), Vec3::NEG_Y.into(), Vec3::new(card_x, y, 0.5 * t).into());
            part.append(&slot_part, frame, 0);
        }
        let sheet_m = part.material(self.finish.material(rng));
        let st = 1.0 * MM;
        let reach = self.card_height() + 12.0 * MM;
        let (cy0, cy1) = (10.0 * MM, top_y + 4.0 * MM);
        part.add(
            sheet_m,
            &cuboid(Vec3::new(self.rear(), cy0, -0.5 * t - 6.0 * MM - st), Vec3::new(self.rear() + self.depth, cy1, -0.5 * t - 6.0 * MM)),
        );
        let brass = part.material(finish::brass(rng, Grain::U));
        for p in self.standoffs() {
            part.add(
                brass,
                &cylinder(2.5 * MM, 0.0, 6.0 * MM, 0.2 * MM, 6).transformed(
                    Affine3A::from_translation(Vec3::new(p.x, p.y, -0.5 * t - 6.0 * MM))
                        * Affine3A::from_rotation_x(FRAC_PI_2)
                        * Affine3A::from_rotation_y(PI),
                ),
            );
        }
        let openings: Vec<Vec<Vec2>> = (0..self.slots)
            .map(|k| {
                let y = self.first() + k as f32 * self.pitch();
                rect(Vec2::new(12.0 * MM, y - 8.0 * MM), Vec2::new(reach - 6.0 * MM, y + 8.0 * MM))
            })
            .collect();
        let wall = rect(Vec2::new(-0.5 * t - 6.0 * MM - st, cy0), Vec2::new(reach, cy1));
        part.add(sheet_m, &extrude_x(&wall, &openings, self.rear(), self.rear() + st, 0.0));
        part.add(
            sheet_m,
            &cuboid(Vec3::new(self.rear(), cy1 - st, -0.5 * t - 6.0 * MM - st), Vec3::new(self.rear() + self.depth, cy1, reach)),
        );
        part.add(
            sheet_m,
            &cuboid(
                Vec3::new(self.rear() + self.depth - st, cy1 - 12.0 * MM, -0.5 * t - 6.0 * MM - st),
                Vec3::new(self.rear() + self.depth, cy1, reach),
            ),
        );
        let touch = part.material(self.touch.material(rng));
        part.add(
            touch,
            &rounded_box(
                Vec3::new(self.rear() + self.depth - 0.5 * MM, cy1 - 11.0 * MM, 10.0 * MM),
                Vec3::new(self.rear() + self.depth + 5.0 * MM, cy1 - 1.0 * MM, 40.0 * MM),
                1.5 * MM,
            ),
        );
        let (c, lit) = (status_color(rng), rng.chance(0.3));
        let led = part.material(light_pipe(rng, c, lit));
        part.add(
            led,
            &cuboid(Vec3::new(x1 - 8.0 * MM, top_y - 4.0 * MM, 0.5 * t), Vec3::new(x1 - 6.0 * MM, top_y - 2.5 * MM, 0.5 * t + 0.8 * MM)),
        );
        part.hull(hull::cuboid(Vec3::new(-0.5 * fl, 0.0, -0.5 * t), Vec3::new(x1, top_y, 0.5 * t + 12.0 * MM)));
        part.hull(hull::cuboid(
            Vec3::new(self.rear(), cy0, -0.5 * t - 6.0 * MM - st),
            Vec3::new(self.rear() + self.depth + 5.0 * MM, cy1, reach),
        ));
        part
    }
}

pub fn pcie_riser(rng: &mut Rng) -> Part {
    PcieRiser::sample(rng).build(rng)
}
