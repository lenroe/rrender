use std::f32::consts::{FRAC_PI_2, PI};

use glam::{Affine3A, Quat, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::{filament_bore, meshed, sample_filament, silicone, thread_shell, turned};
use crate::cabling::{Cable, CableExit, Outlet};
use crate::families::electrical::{CartridgeHeater, hex_ring};
use crate::families::fluid::{FittingStud, PIPES, PipeThread, PushInFitting, metric_stud, pipe_stud};
use crate::finish::{self, Grain};
use crate::mesh::{cylinder, tube};
use crate::metric::{self, MM};
use crate::sdf::Sdf;
use crate::{Part, hull};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HotendStyle {
    V6,
    Volcano,
    Mk8,
}

impl HotendStyle {
    pub fn name(self) -> &'static str {
        match self {
            HotendStyle::V6 => "groove-mount",
            HotendStyle::Volcano => "high-flow",
            HotendStyle::Mk8 => "bolt-on",
        }
    }

    fn sample(rng: &mut Rng) -> Self {
        *rng.choose(&[HotendStyle::V6, HotendStyle::V6, HotendStyle::Volcano, HotendStyle::Mk8, HotendStyle::Mk8])
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NozzleMaterial {
    Brass,
    HardenedSteel,
    PlatedCopper,
    Stainless,
}

impl NozzleMaterial {
    pub fn name(self) -> &'static str {
        match self {
            NozzleMaterial::Brass => "brass",
            NozzleMaterial::HardenedSteel => "hardened steel",
            NozzleMaterial::PlatedCopper => "plated copper",
            NozzleMaterial::Stainless => "stainless steel",
        }
    }

    pub fn sample(rng: &mut Rng) -> Self {
        match rng.below(10) {
            0..=5 => NozzleMaterial::Brass,
            6 | 7 => NozzleMaterial::HardenedSteel,
            8 => NozzleMaterial::PlatedCopper,
            _ => NozzleMaterial::Stainless,
        }
    }

    fn material(self, rng: &mut Rng) -> Material {
        match self {
            NozzleMaterial::Brass => finish::brass(rng, Grain::U),
            NozzleMaterial::HardenedSteel => {
                let shade = rng.range(&(0.08..0.2));
                finish::tool_marks(Material::metal(Vec3::splat(shade), rng.range(&(0.3..0.45))), Grain::U, 0.5, 0.0004, 0.02, 0.4)
            }
            NozzleMaterial::PlatedCopper => finish::nickel(rng),
            NozzleMaterial::Stainless => finish::stainless(rng, Grain::U),
        }
    }
}

const M6: (f32, f32) = (6.0 * MM, 1.0 * MM);
const M7: (f32, f32) = (7.0 * MM, 1.0 * MM);

#[derive(Clone, Copy, Debug)]
pub struct Nozzle {
    pub style: HotendStyle,
    pub material: NozzleMaterial,
    pub orifice: f32,
    pub filament: f32,
}

impl Nozzle {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::for_style(HotendStyle::sample(rng), rng)
    }

    pub fn for_style(style: HotendStyle, rng: &mut Rng) -> Self {
        let sizes: &[f32] = match style {
            HotendStyle::Volcano => &[0.4, 0.6, 0.6, 0.8, 0.8, 1.0, 1.2],
            _ => &[0.2, 0.25, 0.3, 0.4, 0.4, 0.4, 0.4, 0.5, 0.6, 0.8],
        };
        let orifice = *rng.choose(sizes) * MM;
        let filament = if style == HotendStyle::Mk8 { super::FILAMENTS[0] } else { sample_filament(rng) };
        Self { style, material: NozzleMaterial::sample(rng), orifice, filament }
    }

    fn dims(&self) -> (f32, f32, f32) {
        let (c, h, l) = match self.style {
            HotendStyle::V6 => (2.0, 5.0, 12.5),
            HotendStyle::Volcano => (2.5, 5.5, 21.0),
            HotendStyle::Mk8 => (2.5, 5.5, 13.0),
        };
        (c * MM, h * MM, l * MM)
    }

    pub fn across_flats(&self) -> f32 {
        7.0 * MM
    }

    pub fn hex_top(&self) -> f32 {
        self.dims().1
    }

    pub fn length(&self) -> f32 {
        self.dims().2
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (cone_h, hex_top, length) = self.dims();
        let mut part = Part::new(
            "nozzle",
            format!(
                "Nozzle M6 for {} hotends, {} mm, {} mm filament, {}",
                self.style.name(),
                metric::mm(self.orifice, 2),
                metric::mm(self.filament, 2),
                self.material.name()
            ),
        );
        let metal = part.material(self.material.material(rng));
        let af = self.across_flats();
        let r_orifice = 0.5 * self.orifice;
        let r_tip = r_orifice + if self.style == HotendStyle::Mk8 { 0.45 } else { 0.3 } * MM;
        let r_base = 0.5 * af * 0.9;
        let core = crate::metric::external_minor(M6.0, M6.1) - 0.05 * MM;
        let bore = 0.5 * filament_bore(self.filament);
        let section = [
            Vec2::new(r_orifice, 0.0),
            Vec2::new(r_tip, 0.0),
            Vec2::new(r_base, cone_h),
            Vec2::new(core, cone_h),
            Vec2::new(core, length),
            Vec2::new(bore + 0.35 * MM, length),
            Vec2::new(bore, length - 0.35 * MM),
            Vec2::new(bore, cone_h + 1.0 * MM),
            Vec2::new(r_orifice, 0.5 * MM),
        ];
        part.add(metal, &crate::mesh::revolve_closed(&section, 64));
        part.add(metal, &hex_ring(af, cone_h - 0.05 * MM, hex_top, core - 0.1 * MM, 0.0));
        part.add(metal, &thread_shell(M6.0, M6.1, hex_top - 0.3 * MM, length, core, [false, true]));
        let corner = af / 3f32.sqrt();
        part.hull(hull::frustum(r_tip, 0.0, r_base, cone_h));
        part.hull(hull::cylinder(corner, cone_h, hex_top));
        part.hull(hull::cylinder(0.5 * M6.0, hex_top, length));
        part.symmetry(Symmetry::cyclic(Vec3::Y, 6));
        part
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HeatBreakStyle {
    V6,
    Bimetal,
    Mk8Lined,
    Mk8AllMetal,
}

#[derive(Clone, Copy, Debug)]
pub struct HeatBreak {
    pub style: HeatBreakStyle,
    pub filament: f32,
    pub length: f32,
    pub titanium: bool,
}

impl HeatBreak {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::for_style(HotendStyle::sample(rng), rng.chance(0.4), rng)
    }

    pub fn for_style(style: HotendStyle, all_metal: bool, rng: &mut Rng) -> Self {
        let (style, length) = match style {
            HotendStyle::Mk8 if all_metal => (HeatBreakStyle::Mk8AllMetal, *rng.choose(&[22.0, 26.0, 26.0, 30.0])),
            HotendStyle::Mk8 => (HeatBreakStyle::Mk8Lined, *rng.choose(&[26.0, 26.0, 30.0, 35.0, 40.0])),
            _ if all_metal && rng.chance(0.5) => (HeatBreakStyle::Bimetal, 22.2),
            _ => (HeatBreakStyle::V6, 22.2),
        };
        let filament = if matches!(style, HeatBreakStyle::Mk8AllMetal | HeatBreakStyle::Mk8Lined) {
            super::FILAMENTS[0]
        } else {
            sample_filament(rng)
        };
        let titanium = match style {
            HeatBreakStyle::Bimetal => true,
            HeatBreakStyle::Mk8Lined => false,
            _ => rng.chance(0.4),
        };
        Self { style, filament, length: length * MM, titanium }
    }

    pub fn lower_thread(&self) -> f32 {
        match self.style {
            HeatBreakStyle::Mk8Lined => self.length,
            HeatBreakStyle::Mk8AllMetal => 7.0 * MM,
            _ => 6.0 * MM,
        }
    }

    pub fn heatsink_seat(&self) -> Option<f32> {
        matches!(self.style, HeatBreakStyle::V6 | HeatBreakStyle::Bimetal).then_some(8.6 * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let neck = if self.titanium { "titanium" } else { "stainless" };
        let what = match self.style {
            HeatBreakStyle::V6 => format!("Heat break M6/M7, thin {neck} neck"),
            HeatBreakStyle::Bimetal => "Bimetal heat break M6/M7, copper and titanium".to_string(),
            HeatBreakStyle::Mk8Lined => "Throat M6, PTFE-lined".to_string(),
            HeatBreakStyle::Mk8AllMetal => format!("All-metal throat M6, {neck} neck"),
        };
        let mut part = Part::new(
            "heat_break",
            format!("{what}, {}×{} mm, {} mm filament", 6, metric::mm(self.length, 2), metric::mm(self.filament, 2)),
        );
        let titanium = || Material::metal(finish::f0::TITANIUM * 0.95, 0.3);
        let neck_m = if self.titanium {
            part.material(finish::tool_marks(titanium(), Grain::U, 0.6, 0.0003, 0.02, 0.4))
        } else {
            part.material(finish::stainless(rng, Grain::U))
        };
        let bore = 0.5 * filament_bore(self.filament);
        let l = self.length;
        let m6_core = crate::metric::external_minor(M6.0, M6.1) - 0.05 * MM;
        let segments = 64;
        match self.style {
            HeatBreakStyle::V6 | HeatBreakStyle::Bimetal => {
                let m7_core = crate::metric::external_minor(M7.0, M7.1) - 0.05 * MM;
                let (t6, collar, neck, seat) = (6.0 * MM, 6.6 * MM, 2.0 * MM, 8.6 * MM);
                let lower = [
                    Vec2::new(m6_core, 0.0),
                    Vec2::new(m6_core, t6),
                    Vec2::new(2.8 * MM, t6),
                    Vec2::new(2.8 * MM, collar),
                    Vec2::new(neck, collar + 0.3 * MM),
                    Vec2::new(neck, seat - 0.3 * MM),
                    Vec2::new(m7_core, seat),
                ];
                if self.style == HeatBreakStyle::Bimetal {
                    let mut low = lower.to_vec();
                    low.push(Vec2::new(m7_core, seat + 1.0 * MM));
                    part.add(neck_m, &turned(&low, bore, segments));
                    let copper = part.material(finish::copper(rng));
                    part.add(copper, &turned(&[Vec2::new(m7_core, seat + 0.9 * MM), Vec2::new(m7_core, l)], bore, segments));
                    part.add(copper, &thread_shell(M7.0, M7.1, seat, l, m7_core, [true, true]));
                } else {
                    let mut all = lower.to_vec();
                    all.push(Vec2::new(m7_core, l));
                    part.add(neck_m, &turned(&all, bore, segments));
                    part.add(neck_m, &thread_shell(M7.0, M7.1, seat, l, m7_core, [true, true]));
                }
                part.add(neck_m, &thread_shell(M6.0, M6.1, 0.0, t6, m6_core, [true, true]));
            }
            HeatBreakStyle::Mk8Lined => {
                part.add(neck_m, &turned(&[Vec2::new(m6_core, 0.0), Vec2::new(m6_core, l)], 0.5 * 4.0 * MM, segments));
                part.add(neck_m, &thread_shell(M6.0, M6.1, 0.0, l, m6_core, [true, true]));
                let ptfe = part.material(Material::plastic(Vec3::new(0.86, 0.86, 0.84), 0.5));
                part.add(ptfe, &tube(bore, 2.0 * MM, -0.3 * MM, l + 0.4 * MM, 0.1 * MM, 32));
            }
            HeatBreakStyle::Mk8AllMetal => {
                let (t, neck) = (7.0 * MM, 1.9 * MM);
                let section = [
                    Vec2::new(m6_core, 0.0),
                    Vec2::new(m6_core, t),
                    Vec2::new(neck, t + 0.3 * MM),
                    Vec2::new(neck, 10.0 * MM - 0.3 * MM),
                    Vec2::new(m6_core, 10.0 * MM),
                    Vec2::new(m6_core, l),
                ];
                part.add(neck_m, &turned(&section, bore, segments));
                part.add(neck_m, &thread_shell(M6.0, M6.1, 0.0, t, m6_core, [true, true]));
                part.add(neck_m, &thread_shell(M6.0, M6.1, 10.0 * MM, l, m6_core, [true, true]));
            }
        }
        let top_r = if self.heatsink_seat().is_some() { 0.5 * M7.0 } else { 0.5 * M6.0 };
        part.hull(hull::cylinder(0.5 * M6.0, 0.0, 0.5 * l));
        part.hull(hull::cylinder(top_r, 0.5 * l, l));
        part.symmetry(Symmetry::revolution(Vec3::Y));
        part
    }
}

#[derive(Clone, Copy, Debug)]
pub struct HeatBlock {
    pub style: HotendStyle,
    pub plated_copper: bool,
    pub heater_d: f32,
    pub cartridge_thermistor: bool,
    pub mk8_height: f32,
}

impl HeatBlock {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::for_style(HotendStyle::sample(rng), rng)
    }

    pub fn for_style(style: HotendStyle, rng: &mut Rng) -> Self {
        Self {
            style,
            plated_copper: style != HotendStyle::Mk8 && rng.chance(0.2),
            heater_d: 6.0 * MM,
            cartridge_thermistor: rng.chance(if style == HotendStyle::Mk8 { 0.3 } else { 0.7 }),
            mk8_height: if rng.chance(0.6) { 10.0 * MM } else { 12.0 * MM },
        }
    }

    pub fn extent(&self) -> (Vec3, Vec3) {
        let (a, b) = match self.style {
            HotendStyle::V6 => (Vec3::new(-4.5, 0.0, -8.0), Vec3::new(15.5, 11.5, 8.0)),
            HotendStyle::Volcano => (Vec3::new(-4.5, 0.0, -5.75), Vec3::new(14.0, 20.0, 5.75)),
            HotendStyle::Mk8 => (Vec3::new(-4.5, 0.0, -10.0), Vec3::new(15.5, self.mk8_height / MM, 10.0)),
        };
        (a * MM, b * MM)
    }

    pub fn height(&self) -> f32 {
        self.extent().1.y
    }

    pub fn heater(&self) -> Vec3 {
        match self.style {
            HotendStyle::V6 => Vec3::new(10.5, 5.25, 0.0) * MM,
            HotendStyle::Volcano => Vec3::new(8.5, 10.0, 0.0) * MM,
            HotendStyle::Mk8 => Vec3::new(10.0 * MM, 0.5 * self.mk8_height, 0.0),
        }
    }

    pub fn thermistor_d(&self) -> f32 {
        if self.cartridge_thermistor { 3.0 * MM } else { 2.0 * MM }
    }

    pub fn thermistor(&self) -> Vec3 {
        match self.style {
            HotendStyle::V6 => Vec3::new(5.25, 4.0, 0.0) * MM,
            HotendStyle::Volcano => Vec3::new(8.5, 3.5, 0.0) * MM,
            HotendStyle::Mk8 => Vec3::new(4.8 * MM, 0.5 * self.mk8_height, 0.0),
        }
    }

    pub fn screws(&self) -> [(Vec3, Vec3, f32); 2] {
        let (lo, hi) = self.extent();
        let h = self.heater();
        let t = self.thermistor();
        match self.style {
            HotendStyle::V6 | HotendStyle::Volcano => [
                (Vec3::new(hi.x, h.y + 0.5 * self.heater_d + 1.6 * MM, 0.0), -Vec3::X, hi.x - h.x + 3.0 * MM),
                (Vec3::new(t.x, lo.y, 0.6 * hi.z), Vec3::Y, t.y),
            ],
            HotendStyle::Mk8 => {
                [(Vec3::new(h.x, hi.y, 0.5 * hi.z), -Vec3::Y, hi.y - h.y), (Vec3::new(t.x, hi.y, 0.6 * lo.z), -Vec3::Y, hi.y - t.y)]
            }
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (lo, hi) = self.extent();
        let what = if self.plated_copper { "nickel-plated copper" } else { "aluminium" };
        let sensor = if self.cartridge_thermistor { "cartridge thermistor" } else { "glass bead thermistor" };
        let mut part = Part::new(
            "heat_block",
            format!(
                "Heater block for {} hotends, {}×{}×{} mm, {what}, for {sensor}",
                self.style.name(),
                metric::mm(hi.x - lo.x, 2),
                metric::mm(hi.z - lo.z, 2),
                metric::mm(hi.y - lo.y, 2)
            ),
        );
        let metal = part.material(if self.plated_copper { finish::nickel(rng) } else { finish::blasted_aluminium(rng) });
        let mut cuts = vec![
            Sdf::cylinder(Vec3::new(0.0, lo.y - MM, 0.0), Vec3::new(0.0, hi.y + MM, 0.0), 0.5 * M6.0),
            Sdf::cylinder(self.heater().with_z(lo.z - MM), self.heater().with_z(hi.z + MM), 0.5 * self.heater_d + 0.05 * MM),
            Sdf::cylinder(self.thermistor().with_z(lo.z - MM), self.thermistor().with_z(hi.z + MM), 0.5 * self.thermistor_d() + 0.05 * MM),
        ];
        if self.style != HotendStyle::Mk8 {
            let h = self.heater();
            cuts.push(Sdf::cuboid(Vec3::new(h.x - 0.4 * MM, h.y, lo.z - MM), Vec3::new(h.x + 0.4 * MM, hi.y + MM, hi.z + MM)));
        }
        for (at, dir, depth) in self.screws() {
            cuts.push(Sdf::cylinder(at - dir * MM, at + dir * depth, 1.25 * MM));
        }
        let size = hi - lo;
        let block = Sdf::rounded_box(0.5 * (lo + hi), size, 0.4 * MM) - Sdf::union_all(cuts);
        part.add(metal, &meshed(&block, 0.3 * MM));
        part.hull(hull::cuboid(lo, hi));
        part
    }
}

#[derive(Clone, Copy, Debug)]
pub struct SiliconeSock {
    pub block: HeatBlock,
    pub color: Vec3,
    pub wall: f32,
}

impl SiliconeSock {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::for_block(&HeatBlock::sample(rng), rng)
    }

    pub fn for_block(block: &HeatBlock, rng: &mut Rng) -> Self {
        let color = *rng.choose(&[
            Vec3::new(0.02, 0.12, 0.5),
            Vec3::new(0.02, 0.12, 0.5),
            Vec3::new(0.55, 0.03, 0.02),
            Vec3::new(0.8, 0.25, 0.02),
            Vec3::new(0.82, 0.82, 0.8),
            Vec3::splat(0.03),
            Vec3::new(0.05, 0.3, 0.08),
        ]);
        Self { block: *block, color, wall: rng.range(&(1.2..2.0)) * MM }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (lo, hi) = self.block.extent();
        let mut part = Part::new("silicone_sock", format!("Silicone sock for the heater block of {} hotends", self.block.style.name()));
        let rubber = part.material(silicone(rng, self.color));
        let gap = Vec3::splat(0.05 * MM);
        let w = Vec3::splat(self.wall);
        let outer = Sdf::rounded_box(0.5 * (lo + hi), hi - lo + 2.0 * (w + gap), 0.9 * self.wall);
        let inner = Sdf::cuboid(lo - gap, hi + gap);
        let h = self.block.heater();
        let t = self.block.thermistor();
        let (z0, z1) = (lo.z - 2.0 * self.wall, hi.z + 2.0 * self.wall);
        let cuts = Sdf::union_all([
            Sdf::cylinder(Vec3::new(0.0, lo.y - 3.0 * self.wall, 0.0), Vec3::new(0.0, lo.y + MM, 0.0), 4.3 * MM),
            Sdf::cylinder(Vec3::new(0.0, hi.y - MM, 0.0), Vec3::new(0.0, hi.y + 3.0 * self.wall, 0.0), 3.8 * MM),
            Sdf::cylinder(h.with_z(z0), h.with_z(z1), 0.5 * self.block.heater_d + 0.5 * MM),
            Sdf::cylinder(t.with_z(z0), t.with_z(z1), 0.5 * self.block.thermistor_d() + 0.4 * MM),
        ]);
        let sock = outer - inner - cuts;
        part.add(rubber, &meshed(&sock, (0.4 * self.wall).clamp(0.25 * MM, 0.5 * MM)));
        part.hulls(sock.hulls(6));
        part
    }
}

#[derive(Clone, Copy, Debug)]
pub struct HotendHeatsink {
    pub style: HotendStyle,
    pub black: bool,
    pub clip: Vec3,
    pub fin_count: u32,
}

impl HotendHeatsink {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::for_style(HotendStyle::sample(rng), rng)
    }

    pub fn for_style(style: HotendStyle, rng: &mut Rng) -> Self {
        let style = if style == HotendStyle::Mk8 { style } else { HotendStyle::V6 };
        let clip = *rng.choose(&[Vec3::new(0.02, 0.12, 0.5), Vec3::splat(0.03), Vec3::new(0.55, 0.03, 0.02)]);
        let fin_count = if style == HotendStyle::Mk8 { rng.count(&(7..10)) } else { *rng.choose(&[10, 11, 11]) };
        Self { style, black: rng.chance(if style == HotendStyle::Mk8 { 0.2 } else { 0.25 }), clip, fin_count }
    }

    pub fn height(&self) -> f32 {
        if self.style == HotendStyle::Mk8 { 30.0 * MM } else { 42.7 * MM }
    }

    pub fn groove(&self) -> Option<(f32, f32, f32)> {
        (self.style != HotendStyle::Mk8).then_some((33.0 * MM, 39.0 * MM, 12.0 * MM))
    }

    pub fn fins(&self) -> (f32, f32, f32) {
        if self.style == HotendStyle::Mk8 { (0.0, 30.0 * MM, 26.0 * MM) } else { (0.0, 27.0 * MM, 22.3 * MM) }
    }

    pub fn block(&self) -> Vec2 {
        Vec2::new(13.0, 11.0) * MM
    }

    pub fn mount_holes(&self) -> Vec<(Vec3, Vec3)> {
        if self.style != HotendStyle::Mk8 {
            return Vec::new();
        }
        let z = -self.block().y;
        [-8.0, 8.0].iter().map(|&x| (Vec3::new(x * MM, 20.0 * MM, z), Vec3::Z)).collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let finish_name = if self.black { "black anodized" } else { "aluminium" };
        let metal_m = if self.black { finish::anodized(rng, Some(Vec3::splat(0.03))) } else { finish::aluminium(rng, Grain::U) };
        if self.style == HotendStyle::Mk8 {
            let mut part =
                Part::new("hotend_heatsink", format!("Bolt-on hotend heat sink 26×22×30 mm, {} fins, {finish_name}", self.fin_count));
            let metal = part.material(metal_m);
            let half = self.block();
            let h = self.height();
            let (pitch, fin) = ((self.height() - 5.0 * MM) / (self.fin_count as f32 + 0.4), 1.2 * MM);
            let core = Sdf::cuboid(Vec3::new(-5.5 * MM, 0.0, -half.y), Vec3::new(5.5 * MM, h, 5.5 * MM));
            let back = Sdf::cuboid(Vec3::new(-half.x, 0.0, -half.y), Vec3::new(half.x, h, -half.y + 4.0 * MM));
            let caps = Sdf::cuboid(Vec3::new(-half.x, 0.0, -half.y), Vec3::new(half.x, 2.0 * MM, half.y))
                | Sdf::cuboid(Vec3::new(-half.x, h - 3.0 * MM, -half.y), Vec3::new(half.x, h, half.y));
            let n = self.fin_count;
            let fins = Sdf::cuboid(Vec3::new(-half.x, 2.0 * MM + pitch - fin, -half.y), Vec3::new(half.x, 2.0 * MM + pitch, half.y))
                .repeat(Vec3::new(0.0, pitch, 0.0), n);
            let bore = Sdf::cylinder(Vec3::new(0.0, -MM, 0.0), Vec3::new(0.0, h + MM, 0.0), 0.5 * M6.0);
            let holes = Sdf::union_all(
                self.mount_holes().into_iter().map(|(at, dir)| Sdf::cylinder(at - dir * MM, at + dir * 8.0 * MM, 1.25 * MM)),
            );
            let body = Sdf::union_all([core, back, caps, fins]) - bore - holes;
            part.add(metal, &meshed(&body, 0.45 * MM));
            part.hull(hull::cuboid(Vec3::new(-half.x, 0.0, -half.y), Vec3::new(half.x, h, half.y)));
            return part;
        }
        let mut part = Part::new(
            "hotend_heatsink",
            format!("Hotend heat sink Ø22.3×42.7 mm, {} fins, groove mount, push-fit collet, {finish_name}", self.fin_count),
        );
        let metal = part.material(metal_m);
        let (r_fin, r_core, r_collar, r_groove) = (11.15 * MM, 4.6 * MM, 8.0 * MM, 6.0 * MM);
        let fins = self.fin_count;
        let (fin, pitch) = (1.0 * MM, (27.0 * MM - 1.0 * MM) / (fins - 1) as f32);
        let mut outside = Vec::new();
        for k in 0..fins {
            let y0 = k as f32 * pitch;
            outside.extend([Vec2::new(r_fin, y0), Vec2::new(r_fin, y0 + fin), Vec2::new(r_core, y0 + fin)]);
            if k + 1 < fins {
                outside.push(Vec2::new(r_core, y0 + pitch));
            }
        }
        let (g0, g1, _) = self.groove().expect("a groove mount");
        let h = self.height();
        outside.extend([
            Vec2::new(r_core, 30.0 * MM),
            Vec2::new(r_collar - 0.3 * MM, 30.0 * MM),
            Vec2::new(r_collar, 30.3 * MM),
            Vec2::new(r_collar, g0 - 0.3 * MM),
            Vec2::new(r_collar - 0.3 * MM, g0),
            Vec2::new(r_groove, g0),
            Vec2::new(r_groove, g1),
            Vec2::new(r_collar - 0.3 * MM, g1),
            Vec2::new(r_collar, g1 + 0.3 * MM),
            Vec2::new(r_collar, h - 0.5 * MM),
            Vec2::new(r_collar - 0.5 * MM, h),
            Vec2::new(4.0 * MM, h),
            Vec2::new(4.0 * MM, h - 3.0 * MM),
        ]);
        part.add(metal, &turned(&outside, 2.1 * MM, 96));
        let collet = part.material(Material::plastic(Vec3::splat(0.03), 0.4));
        part.add(collet, &tube(2.1 * MM, 3.9 * MM, h - 3.0 * MM, h + 0.4 * MM, 0.0, 48));
        part.add(collet, &tube(2.1 * MM, 4.4 * MM, h + 1.6 * MM, h + 2.8 * MM, 0.2 * MM, 48));
        let metal_ring = part.material(finish::stainless(rng, Grain::U));
        part.add(metal_ring, &tube(2.1 * MM, 3.0 * MM, h + 0.3 * MM, h + 1.7 * MM, 0.0, 32));
        let clip = part.material(finish::molded(rng, self.clip));
        let horseshoe = crate::mesh::plate_xz(
            &crate::mesh::rounded(
                &[
                    Vec2::new(-4.4, -3.2),
                    Vec2::new(4.4, -3.2),
                    Vec2::new(4.4, 4.6),
                    Vec2::new(2.9, 4.6),
                    Vec2::new(2.9, -1.4),
                    Vec2::new(-2.9, -1.4),
                    Vec2::new(-2.9, 4.6),
                    Vec2::new(-4.4, 4.6),
                ]
                .map(|p| p * MM),
                &[crate::mesh::Corner::Fillet(1.0 * MM); 8],
                true,
            ),
            &[],
            h + 0.4 * MM,
            h + 1.6 * MM,
            0.15 * MM,
        );
        part.add(clip, &horseshoe.transformed(Affine3A::from_translation(Vec3::new(0.0, 0.0, 1.2 * MM))));
        part.hull(hull::cylinder(r_fin, 0.0, 27.0 * MM));
        part.hull(hull::cylinder(r_collar, 27.0 * MM, h + 2.8 * MM));
        part
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Thermistor {
    pub cartridge: bool,
    pub length: f32,
}

impl Thermistor {
    pub fn sample(rng: &mut Rng) -> Self {
        let cartridge = rng.chance(0.6);
        let length = if cartridge { *rng.choose(&[10.0, 12.0, 15.0, 15.0]) } else { rng.range(&(4.0..20.0)) } * MM;
        Self { cartridge, length }
    }

    pub fn for_block(cartridge: bool) -> Self {
        Self { cartridge, length: if cartridge { 15.0 } else { 4.0 } * MM }
    }

    pub fn cable_exits(&self) -> Vec<CableExit> {
        let y = self.length();
        if self.cartridge {
            vec![CableExit::new(Vec3::Y * (y - 1.0 * MM), Vec3::Y, 2.0 * MM)]
        } else {
            [-1.0f32, 1.0].iter().map(|s| CableExit::new(Vec3::new(s * 0.55 * MM, y - 0.5 * MM, 0.0), Vec3::Y, 1.1 * MM)).collect()
        }
    }

    pub fn length(&self) -> f32 {
        self.length
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mut part = Part::new(
            "thermistor",
            if self.cartridge {
                format!("Thermistor cartridge Ø3×{} mm, 100k NTC", metric::mm(self.length, 1))
            } else {
                format!("Glass bead thermistor 100k NTC, PTFE sleeved, {} mm", metric::mm(self.length, 1))
            },
        );
        let sleeve = part.material(Material::plastic(Vec3::new(0.85, 0.85, 0.82), 0.45));
        let len = self.length();
        if self.cartridge {
            let sheath = part.material(finish::stainless(rng, Grain::U));
            part.add(
                sheath,
                &crate::mesh::revolve(
                    &crate::mesh::rounded(
                        &[Vec2::new(0.0, 0.0), Vec2::new(1.5 * MM, 0.0), Vec2::new(1.5 * MM, len), Vec2::new(0.0, len)],
                        &[crate::mesh::Corner::Sharp, crate::mesh::Corner::Fillet(0.5 * MM), crate::mesh::Corner::Chamfer(0.1 * MM)],
                        false,
                    ),
                    32,
                ),
            );
            part.hull(hull::cylinder(1.5 * MM, 0.0, len));
        } else {
            let glass = part.material(Material::plastic(Vec3::new(0.1, 0.06, 0.03), 0.15).clearcoat(1.0, 0.02));
            part.add(glass, &crate::mesh::sphere(0.9 * MM, 16).transformed(Affine3A::from_translation(Vec3::new(0.0, 0.9 * MM, 0.0))));
            part.add(sleeve, &cylinder(0.75 * MM, 1.6 * MM, len, 0.0, 16));
            part.hull(hull::cylinder(0.9 * MM, 0.0, len));
        }
        part
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum CouplerThread {
    M6,
    M10,
    R18,
}

impl CouplerThread {
    pub fn stud(self) -> FittingStud {
        match self {
            CouplerThread::M6 => metric_stud(6.0),
            CouplerThread::M10 => metric_stud(10.0),
            CouplerThread::R18 => pipe_stud(&PIPES[0], PipeThread::R),
        }
    }

    pub fn coupler(self, rng: &mut Rng) -> PushInFitting {
        PushInFitting::male(4.0, self.stud(), rng)
    }

    pub fn height(self) -> f32 {
        PushInFitting::male_height(4.0, Some(&self.stud()))
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Hotend {
    pub style: HotendStyle,
    pub nozzle: Nozzle,
    pub heat_break: HeatBreak,
    pub block: HeatBlock,
    pub heatsink: HotendHeatsink,
    pub sock: Option<SiliconeSock>,
    pub heater: CartridgeHeater,
    pub thermistor: Thermistor,
    pub leads_plus_z: bool,
    pub coupler: Option<CouplerThread>,
}

impl Hotend {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::new(HotendStyle::sample(rng), rng)
    }

    pub fn new(style: HotendStyle, rng: &mut Rng) -> Self {
        let all_metal = style != HotendStyle::Mk8 || rng.chance(0.3);
        let nozzle = Nozzle::for_style(style, rng);
        let mut heat_break = HeatBreak::for_style(style, all_metal, rng);
        heat_break.filament = nozzle.filament;
        let block = HeatBlock::for_style(style, rng);
        if style == HotendStyle::Mk8 && heat_break.length > block.height() + 22.0 * MM {
            heat_break.length = 26.0 * MM;
        }
        let heatsink = HotendHeatsink::for_style(style, rng);
        let sock = rng.chance(0.55).then(|| SiliconeSock::for_block(&block, rng));
        let mut heater = CartridgeHeater::sample(rng);
        heater.diameter = block.heater_d;
        heater.length = 20.0 * MM;
        heater.fitting = false;
        let thermistor = Thermistor::for_block(block.cartridge_thermistor);
        let coupler = (style == HotendStyle::Mk8).then_some(CouplerThread::M6);
        Self { style, nozzle, heat_break, block, heatsink, sock, heater, thermistor, leads_plus_z: rng.chance(0.5), coupler }
    }

    pub fn all_metal(&self) -> bool {
        self.heat_break.style != HeatBreakStyle::Mk8Lined
    }

    fn stack(&self) -> (f32, f32, f32) {
        let block = self.nozzle.hex_top() + 0.5 * MM;
        let heat_break = self.nozzle.length();
        let heatsink = match self.heat_break.heatsink_seat() {
            Some(seat) => heat_break + seat,
            None => block + self.block.height() + 4.0 * MM,
        };
        (block, heat_break, heatsink)
    }

    pub fn block_extent(&self) -> (Vec3, Vec3) {
        let (lo, hi) = self.block.extent();
        let y = self.stack().0;
        (lo + Vec3::Y * y, hi + Vec3::Y * y)
    }

    pub fn heatsink_extent(&self) -> (f32, f32) {
        let y = self.stack().2;
        (y, y + self.heatsink.height())
    }

    pub fn groove(&self) -> Option<(f32, f32, f32)> {
        let y = self.stack().2;
        self.heatsink.groove().map(|(a, b, d)| (a + y, b + y, d))
    }

    pub fn mount_holes(&self) -> Vec<(Vec3, Vec3)> {
        let y = self.stack().2;
        self.heatsink.mount_holes().into_iter().map(|(p, d)| (p + Vec3::Y * y, d)).collect()
    }

    pub fn height(&self) -> f32 {
        let top = self.heatsink_extent().1;
        match &self.coupler {
            Some(c) => top + c.height(),
            None => top + 2.8 * MM,
        }
    }

    fn sensor_frames(&self) -> (Affine3A, Affine3A) {
        let block_y = self.stack().0;
        let (lo, hi) = self.block.extent();
        let (turn, sign) =
            if self.leads_plus_z { (Quat::from_rotation_x(FRAC_PI_2), 1.0) } else { (Quat::from_rotation_x(-FRAC_PI_2), -1.0) };
        let face = if self.leads_plus_z { hi.z } else { lo.z };
        let heater_c = self.block.heater() + Vec3::Y * block_y;
        let heater_at = heater_c.with_z(-sign * 0.5 * self.heater.length);
        let t = self.block.thermistor() + Vec3::Y * block_y;
        let t_at = t.with_z(face + sign * 1.0 * MM - sign * self.thermistor.length());
        (Affine3A::from_rotation_translation(turn, heater_at), Affine3A::from_rotation_translation(turn, t_at))
    }

    pub fn lead_exits(&self) -> Vec<CableExit> {
        let (heater_at, t_at) = self.sensor_frames();
        let mut out: Vec<CableExit> = self.heater.cable_exits().iter().map(|e| e.placed(heater_at)).collect();
        out.extend(self.thermistor.cable_exits().into_iter().map(|e| e.placed(t_at)));
        out
    }

    pub fn members(&self, rng: &mut Rng) -> Vec<(Part, Affine3A)> {
        let (block_y, break_y, sink_y) = self.stack();
        let up = |y: f32| Affine3A::from_translation(Vec3::Y * y);
        let mut out = vec![
            (self.heatsink.build(rng), up(sink_y)),
            (self.heat_break.build(rng), up(break_y)),
            (self.block.build(rng), up(block_y)),
            (self.nozzle.build(rng), Affine3A::IDENTITY),
        ];
        let (heater_at, t_at) = self.sensor_frames();
        out.push((self.heater.build(rng), heater_at));
        out.push((self.thermistor.build(rng), t_at));
        if let Some(sock) = &self.sock {
            out.push((sock.build(rng), up(block_y)));
        }
        if let Some(c) = &self.coupler {
            out.push((c.coupler(rng).build(rng), up(sink_y + self.heatsink.height())));
        }
        out
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let name = format!(
            "Hotend, {}{}, {} mm filament, {} mm {} nozzle{}",
            self.style.name(),
            if self.all_metal() { " all-metal" } else { "" },
            metric::mm(self.nozzle.filament, 2),
            metric::mm(self.nozzle.orifice, 2),
            self.nozzle.material.name(),
            if self.sock.is_some() { ", silicone sock" } else { "" }
        );
        let (lo, hi) = self.block_extent();
        let (s0, s1) = self.heatsink_extent();
        let r = 0.5 * self.heatsink.fins().2;
        let mut hulls = vec![
            hull::cylinder(0.5 * self.nozzle.across_flats() / (PI / 6.0).cos(), 0.0, lo.y),
            hull::cuboid(lo - Vec3::splat(0.002), hi + Vec3::splat(0.002)),
            hull::cylinder(4.0 * MM, hi.y, s0),
        ];
        if self.style == HotendStyle::Mk8 {
            let b = self.heatsink.block();
            hulls.push(hull::cuboid(Vec3::new(-b.x, s0, -b.y), Vec3::new(b.x, s1, b.y)));
        } else {
            hulls.push(hull::cylinder(r, s0, s1));
        }
        hulls.push(hull::cylinder(4.5 * MM, s1, self.height()));
        let members = self.members(rng);
        for (p, at) in &members {
            if matches!(p.kind, "cartridge_heater" | "thermistor") {
                hulls.extend(p.hulls.iter().map(|h| hull::transformed(h, *at)));
            }
        }
        let mut part = Part::new("hotend", name);
        for (p, at) in &members {
            part.append(p, *at, 0);
        }
        part.hulls.clear();
        part.hull_links.clear();
        part.hulls(hulls);
        part
    }
}

pub fn hotend(rng: &mut Rng) -> Part {
    Hotend::sample(rng).build(rng)
}

pub fn nozzle(rng: &mut Rng) -> Part {
    Nozzle::sample(rng).build(rng)
}

pub fn heat_break(rng: &mut Rng) -> Part {
    HeatBreak::sample(rng).build(rng)
}

pub fn heat_block(rng: &mut Rng) -> Part {
    HeatBlock::sample(rng).build(rng)
}

pub fn silicone_sock(rng: &mut Rng) -> Part {
    SiliconeSock::sample(rng).build(rng)
}

pub fn hotend_heatsink(rng: &mut Rng) -> Part {
    HotendHeatsink::sample(rng).build(rng)
}

pub fn thermistor(rng: &mut Rng) -> Part {
    let s = Thermistor::sample(rng);
    let mut part = s.build(rng);
    let color = if s.cartridge { Vec3::splat(0.75) } else { Vec3::splat(0.85) };
    for exit in s.cable_exits() {
        part.outlet(Outlet::new(exit, Cable::lead(exit.diameter, color)).length(0.2..1.0).carried(0.9));
    }
    part
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hotend_pieces_stack_without_clashing() {
        for seed in 0..24 {
            let rng = &mut Rng::new(seed);
            let h = Hotend::sample(rng);
            let (block, brk, sink) = h.stack();
            assert!(brk > block && brk < block + h.block.height(), "seed {seed}");
            assert!(
                brk + h.heat_break.lower_thread() >= block + h.block.height() - 1e-4
                    || h.heat_break.lower_thread() >= h.heat_break.length - 1e-6,
                "seed {seed}"
            );
            assert!(sink > block + h.block.height() + 2.0 * MM, "seed {seed}: sink at {sink}");
            assert!(brk + h.heat_break.length <= sink + h.heatsink.height(), "seed {seed}");
            assert!(brk + h.heat_break.length > sink, "seed {seed}");
        }
    }
}
