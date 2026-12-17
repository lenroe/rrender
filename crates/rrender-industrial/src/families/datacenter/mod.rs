pub mod boards;
pub mod chassis;
pub mod cpu;
pub mod drives;
pub mod power;
pub mod rails;

pub use boards::{CardKind, Dimm, DimmGeneration, DimmSlot, PcieCard, PcieRiser, PcieSlot};
pub use chassis::{Bay, ChassisTub, EarStyle, FrontBezel, RackEar, RearCut, TopCover};
pub use cpu::{CoolerStyle, CpuCooler, CpuPackage, CpuSocket, SOCKETS, SocketRow};
pub use drives::{DiskDrive, DriveCarrier, DriveForm, E1sSsd, M2Ssd, Media};
pub use power::{FanModule, ServerPsu};
pub use rails::{RailMember, SlideRail};

use std::sync::Arc;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::color::linear_to_srgb8;

use crate::finish::solder_mask;
use crate::mesh::{Shape, prism, rect};
use crate::metric::MM;
use crate::text::Canvas;
use crate::{Kind, Part, finish};

pub const KINDS: &[Kind] = &[
    Kind {
        name: "disk_drive",
        description: "Hard disk drive, 3.5\" (SFF-8301) or 2.5\" (SFF-8201), or 2.5\" SATA/SAS SSD: cast base, lid, label, connector",
        generate: drives::disk_drive,
    },
    Kind {
        name: "u2_ssd",
        description: "U.2 NVMe SSD (SFF-8639), 2.5\" 7 or 15 mm: finned aluminium case, label, SFF-8639 plug",
        generate: drives::u2_ssd,
    },
    Kind {
        name: "e1s_ssd",
        description: "E1.S NVMe SSD (SFF-TA-1006), 5.9–25 mm: board in a heat spreader or finned case, latch, light pipe",
        generate: drives::e1s_ssd,
    },
    Kind {
        name: "m2_ssd",
        description: "M.2 NVMe SSD, 2242 to 22110: controller, NAND packages, M-key fingers, label or heat sink",
        generate: drives::m2_ssd,
    },
    Kind {
        name: "drive_carrier",
        description: "Hot-swap drive carrier, 2.5\" or 3.5\": tool-less frame, latch lever and release button, light pipes",
        generate: drives::drive_carrier,
    },
    Kind {
        name: "dimm",
        description: "DDR4 or DDR5 registered DIMM (JEDEC, 133.35 mm): DRAM packages, RCD, PMIC, gold fingers, optional heat spreader",
        generate: boards::dimm,
    },
    Kind {
        name: "dimm_slot",
        description: "288-pin DIMM socket for DDR4 or DDR5, one or two latches, keyed for its generation",
        generate: boards::dimm_slot,
    },
    Kind {
        name: "cpu_package",
        description: "Server processor in an LGA package: substrate, nickel-plated lid with marking, land side, capacitors",
        generate: cpu::cpu_package,
    },
    Kind {
        name: "cpu_socket",
        description: "LGA server socket on its back plate: contact field, bolster with studs, or hinged rail and force frames",
        generate: cpu::cpu_socket,
    },
    Kind {
        name: "cpu_cooler",
        description: "Server CPU cooler: 1U or 2U passive heat sink (fins, heat pipes, captive screws) or a liquid cold plate",
        generate: cpu::cpu_cooler,
    },
    Kind {
        name: "pcie_card",
        description: "PCIe add-in card (CEM): NIC, HBA or GPU, full-height or low-profile, with its bracket and edge fingers",
        generate: boards::pcie_card,
    },
    Kind {
        name: "pcie_slot",
        description: "PCI Express card slot (CEM connector), x4 to x16, with or without a retention latch",
        generate: boards::pcie_slot,
    },
    Kind {
        name: "pcie_riser",
        description: "PCIe riser: riser card with one to three slots in its sheet-metal cage, edge fingers for the board",
        generate: boards::pcie_riser,
    },
    Kind {
        name: "server_psu",
        description: "Hot-swap server power supply: CRPS (73.5 × 39 × 185 mm) or long 1U, fan, IEC inlet, handle and latch",
        generate: power::server_psu,
    },
    Kind {
        name: "fan_module",
        description: "Hot-swap fan module: 40, 60 or 80 mm fan (single or dual rotor) in a molded carrier with handle and connector",
        generate: power::fan_module,
    },
    Kind {
        name: "chassis_tub",
        description: "Rack server chassis tub (1U, 2U, 4U): sheet-steel base and walls, drive bays, I/O and PSU openings, rail studs",
        generate: chassis::chassis_tub,
    },
    Kind {
        name: "top_cover",
        description: "Rack server top cover: sheet steel with a release latch lever, service label, vents",
        generate: chassis::top_cover,
    },
    Kind {
        name: "front_bezel",
        description: "Rack server front bezel: black plastic with honeycomb vents, lock, status light bar",
        generate: chassis::front_bezel,
    },
    Kind {
        name: "rack_ear",
        description: "Rack server ear: EIA-310 mounting flange with captive thumbscrew, pull handle, control panel or folding handle",
        generate: chassis::rack_ear,
    },
    Kind {
        name: "slide_rail",
        description: "Ball-bearing slide rail for a rack server: outer, intermediate and inner members, tool-less brackets",
        generate: rails::slide_rail,
    },
];

pub const U: f32 = 44.45 * MM;
pub const PANEL_WIDTH: f32 = 482.6 * MM;
pub const HOLE_SPACING: f32 = 465.1 * MM;
pub const OPENING: f32 = 450.0 * MM;
pub const U_HOLES: [f32; 3] = [6.35 * MM, 22.225 * MM, 38.1 * MM];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Touch {
    HotSwap,
    ColdSwap,
    Release,
}

impl Touch {
    pub fn color(self) -> Vec3 {
        match self {
            Touch::HotSwap => Vec3::new(0.02, 0.16, 0.55),
            Touch::ColdSwap => Vec3::new(0.62, 0.17, 0.04),
            Touch::Release => Vec3::new(0.06, 0.38, 0.08),
        }
    }

    pub fn material(self, rng: &mut Rng) -> Material {
        finish::molded_batch(rng, self.color())
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SheetFinish {
    Zinc,
    Black,
    Silver,
}

impl SheetFinish {
    pub fn sample(rng: &mut Rng) -> Self {
        match rng.below(10) {
            0..=5 => SheetFinish::Zinc,
            6..=8 => SheetFinish::Black,
            _ => SheetFinish::Silver,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            SheetFinish::Zinc => "SECC zinc-coated steel",
            SheetFinish::Black => "black powder-coated steel",
            SheetFinish::Silver => "silver powder-coated steel",
        }
    }

    pub fn material(self, rng: &mut Rng) -> Material {
        match self {
            SheetFinish::Zinc => {
                let shade = rng.range(&(0.9..1.0));
                let m = Material::metal(Vec3::new(0.62, 0.65, 0.67) * shade, rng.range(&(0.3..0.42)));
                finish::grained(m, finish::Grain::U, 0.25).thin_film(rng.range(&(20.0..50.0)), 1.5)
            }
            SheetFinish::Black => {
                let shade = rng.range(&(0.012..0.025));
                finish::powder_coat(rng, Vec3::splat(shade))
            }
            SheetFinish::Silver => {
                let shade = rng.range(&(0.9..1.05));
                Material { metallic: 0.5, ..finish::powder_coat(rng, Vec3::new(0.5, 0.51, 0.52) * shade) }
            }
        }
    }
}

fn black_plastic(rng: &mut Rng) -> Material {
    let shade = rng.range(&(0.012..0.025));
    finish::molded_batch(rng, Vec3::splat(shade))
}

fn board_green(rng: &mut Rng) -> Vec3 {
    *rng.choose(&[Vec3::new(0.02, 0.2, 0.06), Vec3::new(0.03, 0.25, 0.08), Vec3::new(0.015, 0.14, 0.05)])
}

fn gold() -> Material {
    Material::metal(finish::f0::GOLD, 0.22)
}

fn epoxy(rng: &mut Rng) -> Material {
    Material::plastic(Vec3::splat(0.022), rng.range(&(0.35..0.55)))
}

fn light_pipe(rng: &mut Rng, color: Vec3, lit: bool) -> Material {
    if lit { Material::emissive(color, rng.range(&(2.0..6.0))) } else { Material::plastic(Vec3::splat(0.6), 0.15).clearcoat(1.0, 0.05) }
}

fn status_color(rng: &mut Rng) -> Vec3 {
    *rng.choose(&[Vec3::new(0.1, 0.9, 0.15), Vec3::new(0.1, 0.9, 0.15), Vec3::new(1.0, 0.55, 0.05), Vec3::new(0.15, 0.35, 1.0)])
}

fn label(part: &mut Part, canvas: &Canvas, size: Vec2, at: Affine3A, roughness: f32) {
    let (color, mr) = canvas.textures(roughness, roughness + 0.1, false);
    let color = part.texture(Arc::new(color));
    let mr = part.texture(Arc::new(mr));
    let mut m = Material::plastic(Vec3::ONE, 1.0).base_texture(color).uv_scale(Vec2::new(1.0 / size.x, 1.0 / size.y));
    m.metallic_roughness_texture = Some(mr);
    let slot = part.material(m);
    part.add(slot, &prism(&rect(Vec2::ZERO, size), &[], 0.0, 0.08 * MM, 0.0).transformed(at));
}

fn matrix_code(c: &mut Canvas, rng: &mut Rng, x: i32, y: i32, size: i32, ink: [u8; 3]) {
    let n = 21;
    let m = (size / n).max(1);
    let finder = |a: i32, b: i32| (a < 7 && b < 7) || (a >= n - 7 && b < 7) || (a < 7 && b >= n - 7);
    for i in 0..n {
        for j in 0..n {
            let on = if finder(i, j) {
                let (fi, fj) = (if i >= n - 7 { i - (n - 7) } else { i }, if j >= n - 7 { j - (n - 7) } else { j });
                fi.min(fj).min(6 - fi).min(6 - fj) != 1
            } else {
                rng.chance(0.5)
            };
            if on {
                c.rect(x + i * m, y + j * m, x + (i + 1) * m, y + (j + 1) * m, ink, true);
            }
        }
    }
}

fn barcode(c: &mut Canvas, rng: &mut Rng, x: i32, y: i32, w: i32, h: i32, ink: [u8; 3]) {
    let mut at = x;
    while at < x + w {
        let bar = 1 + rng.below(3) as i32;
        if rng.chance(0.55) {
            c.rect(at, y, (at + bar).min(x + w), y + h, ink, true);
        }
        at += bar;
    }
}

fn srgb(c: Vec3) -> [u8; 3] {
    linear_to_srgb8(c)
}

fn honeycomb(min: Vec2, max: Vec2, pitch: f32, web: f32, z0: f32, z1: f32) -> Shape {
    let a = 0.5 * pitch;
    let r = a / (std::f32::consts::PI / 6.0).cos();
    let ri = (a - 0.5 * web) / (std::f32::consts::PI / 6.0).cos();
    let corner = |k: u32, radius: f32| Vec2::from_angle(std::f32::consts::TAU * k as f32 / 6.0) * radius;
    let mut cell = Shape::new();
    for (z, up) in [(z1, true), (z0, false)] {
        let base = cell.positions.len() as u32;
        for k in 0..6 {
            let (o, i) = (corner(k, r), corner(k, ri));
            cell.vertex(o.extend(z), o);
            cell.vertex(i.extend(z), i);
        }
        for k in 0..6 {
            let (p, q) = (base + 2 * k, base + 2 * ((k + 1) % 6));
            if up { cell.quad(p, q, q + 1, p + 1) } else { cell.quad(p, p + 1, q + 1, q) }
        }
    }
    let wall: Vec<Vec2> = (0..6).rev().map(|k| corner(k, ri)).collect();
    cell.append(&crate::families::housings::build::loop_wall(&wall, z0, z1));
    let mut s = Shape::new();
    let (dx, dy) = (1.5 * r, pitch);
    let cols = ((max.x - min.x) / dx).ceil() as i32 + 1;
    let rows = ((max.y - min.y) / dy).ceil() as i32 + 1;
    for i in 0..=cols {
        for j in 0..=rows {
            let c = Vec2::new(min.x + i as f32 * dx, min.y + (j as f32 + if i % 2 == 1 { 0.5 } else { 0.0 }) * dy);
            if c.x - r < max.x && c.x + r > min.x && c.y - a < max.y && c.y + a > min.y {
                s.append_at(&cell, Affine3A::from_translation(c.extend(0.0)));
            }
        }
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn honeycombs_cover_their_rectangle() {
        let s = honeycomb(Vec2::ZERO, Vec2::new(0.03, 0.02), 0.005, 0.0008, 0.0, 0.002);
        let b = s.bounds();
        assert!(b.min.x <= 0.0 && b.min.y <= 0.0 && b.max.x >= 0.03 && b.max.y >= 0.02, "{b:?}");
        assert!(b.min.z == 0.0 && b.max.z == 0.002);
        assert_eq!(s.triangle_count() % 36, 0);
    }
}
