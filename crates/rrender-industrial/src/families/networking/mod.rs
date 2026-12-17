pub mod cabinet;
pub mod control;
pub mod copper;
pub mod optics;
pub mod power;
pub mod rack;
pub mod switch;

pub use cabinet::{CabinetDoor, CabinetFrame, CabinetKind, CabinetPanel, DoorStyle, PanelRole};
pub use control::ControlCabinet;
pub use copper::{Category, KeystoneJack, PatchPanel, PatchPanelStyle, Rj45Plug, cord_color};
pub use optics::{CableEnd, FiberConnector, FiberGrade, FiberStyle, FormFactor, Latch, Media, Transceiver, TransceiverCage};
pub use power::{Coupler, Exit, Pdu, PduMount, PowerCordEnd};
pub use rack::{
    BlankingPanel, BlankingStyle, CableManager, CableManagerStyle, RackRail, RackShelf, RackThread, RailHoles, RailProfile, ShelfStyle,
};
pub use switch::{NetworkSwitch, Uplinks};

use std::sync::{Arc, OnceLock};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::color::linear_to_srgb8;
use rrender_model::{AlphaMode, FinishLayer, Mask, Material, Texture};

use crate::mesh::{Shape, prism, rect, slot};
use crate::metric::MM;
use crate::{Kind, Part, finish};

pub const KINDS: &[Kind] = &[
    Kind {
        name: "rack_rail",
        description: "19-inch rack mounting rail (EIA-310-D): square 9.5 mm or tapped holes, U marks, angle, channel or cabinet profile",
        generate: rack::rack_rail,
    },
    Kind {
        name: "blanking_panel",
        description: "Blanking panel 1–4 U: folded steel with ear slots, vented steel, or tool-less snap-in plastic",
        generate: rack::blanking_panel,
    },
    Kind {
        name: "cable_manager",
        description: "Horizontal cable manager 1–2 U: steel D-rings, finger duct with cover, or brush strip",
        generate: rack::cable_manager,
    },
    Kind {
        name: "rack_shelf",
        description: "Rack shelf: fixed four-post, two-post cantilever (vented) or sliding on telescopic slides",
        generate: rack::rack_shelf,
    },
    Kind {
        name: "transceiver",
        description: "Pluggable transceiver: SFP, SFP+, SFP28 (SFF-8432), QSFP28 (SFF-8661), QSFP-DD, LC or MPO optics or RJ45",
        generate: optics::transceiver,
    },
    Kind {
        name: "transceiver_cage",
        description: "SFP or QSFP cage for a board: 1×1 to 1×6 ganged or 2×N stacked, EMI fingers, light pipes",
        generate: optics::transceiver_cage,
    },
    Kind {
        name: "dac_cable_end",
        description: "Direct-attach copper or active optical cable end: SFP+/SFP28/QSFP28 plug with pull tab and rigid cable stub",
        generate: optics::dac_cable_end,
    },
    Kind {
        name: "fiber_connector",
        description: "Fiber patch cord connector: LC (simplex, duplex with clip, uniboot), SC, MPO-12/24; UPC or APC",
        generate: optics::fiber_connector,
    },
    Kind {
        name: "rj45_plug",
        description: "RJ45 patch cord plug (TIA-568): clear 8P8C body, gold contacts, snagless boot, Cat5e to Cat6A shielded",
        generate: copper::rj45_plug,
    },
    Kind {
        name: "keystone_jack",
        description: "Keystone jack (TIA-568): Cat5e/6/6A, unshielded or shielded, IDC block, optional dust shutter",
        generate: copper::keystone_jack,
    },
    Kind {
        name: "patch_panel",
        description: "Patch panel 24 or 48 ports, 1–2 U: keystone openings or fixed jacks, port numbers, lacing bar",
        generate: copper::patch_panel,
    },
    Kind {
        name: "network_switch",
        description: "1U network switch: 8–48 RJ45 or SFP ports, SFP+/SFP28/QSFP28 uplinks, console, LEDs, fixed or modular PSUs",
        generate: switch::network_switch,
    },
    Kind {
        name: "rack_pdu",
        description: "Rack PDU: 1–2 U horizontal or 0U vertical, C13/C19 outlets, breakers, meter display, input cord",
        generate: power::rack_pdu,
    },
    Kind {
        name: "power_cord_end",
        description: "IEC 60320 power cord end: C13, C14, C19 or C20, straight or angled, locking, with a cord stub",
        generate: power::power_cord_end,
    },
    Kind {
        name: "cabinet_frame",
        description: "Rack cabinet frame: 22–48 U floor cabinet (600/800 wide, 600–1200 deep) or 6–15 U wall cabinet",
        generate: cabinet::cabinet_frame,
    },
    Kind {
        name: "cabinet_door",
        description: "Rack cabinet door: perforated steel, tempered glass in a steel frame or solid, hinged, swing handle with lock",
        generate: cabinet::cabinet_door,
    },
    Kind {
        name: "cabinet_panel",
        description: "Rack cabinet side panel or roof: folded steel, latches and grips, vented roof with cable entries",
        generate: cabinet::cabinet_panel,
    },
];

pub const U: f32 = 44.45 * MM;
pub const PANEL_WIDTH: f32 = 482.6 * MM;
pub const HOLE_SPACING: f32 = 465.1 * MM;
pub const OPENING: f32 = 450.0 * MM;
pub const HOLE_HEIGHTS: [f32; 3] = [6.35 * MM, 22.225 * MM, 38.1 * MM];
pub const PANEL_CLEARANCE: f32 = 0.79 * MM;

pub fn panel_height(units: u32) -> f32 {
    units as f32 * U - PANEL_CLEARANCE
}

pub fn unit_holes(units: u32) -> Vec<f32> {
    (0..units).flat_map(|u| HOLE_HEIGHTS.map(|h| u as f32 * U + h)).collect()
}

pub fn ear_holes(units: u32) -> Vec<Vec2> {
    let x = 0.5 * HOLE_SPACING;
    (0..units)
        .flat_map(|u| [HOLE_HEIGHTS[0], HOLE_HEIGHTS[2]].map(|h| u as f32 * U + h))
        .flat_map(|y| [Vec2::new(-x, y), Vec2::new(x, y)])
        .collect()
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PortKind {
    Rj45,
    Sfp,
    Qsfp,
    QsfpDd,
    UsbA,
    C13,
    C19,
    C14,
    C20,
    Keystone,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Port {
    pub kind: PortKind,
    pub at: Affine3A,
}

impl Port {
    pub fn facing_front(kind: PortKind, at: Vec3, latch_up: bool) -> Self {
        let turn = if latch_up { Affine3A::IDENTITY } else { Affine3A::from_rotation_z(std::f32::consts::PI) };
        Self { kind, at: Affine3A::from_translation(at) * turn }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum RackFinish {
    Black,
    Gray,
    Zinc,
}

impl RackFinish {
    pub fn sample(rng: &mut Rng) -> Self {
        rng.weighted(&[(RackFinish::Black, 6.0), (RackFinish::Zinc, 2.5), (RackFinish::Gray, 1.5)])
    }

    pub fn name(self) -> &'static str {
        match self {
            RackFinish::Black => "black",
            RackFinish::Gray => "light gray RAL 7035",
            RackFinish::Zinc => "zinc coated",
        }
    }

    pub fn material(self, rng: &mut Rng) -> Material {
        match self {
            RackFinish::Black => {
                let shade = rng.range(&(0.012..0.022));
                powder(rng, Vec3::splat(shade))
            }
            RackFinish::Gray => {
                let shade = rng.range(&(0.95..1.03));
                powder(rng, crate::families::electrical::ral::LIGHT_GRAY * shade)
            }
            RackFinish::Zinc => zinc_sheet(rng),
        }
    }
}

fn powder(rng: &mut Rng, color: Vec3) -> Material {
    let m = Material::plastic(color, rng.range(&(0.45..0.7)));
    if rng.chance(0.6) {
        let sand = FinishLayer { bump: rng.range(&(0.08..0.18)), ..FinishLayer::new(Mask::Noise, rng.log_range(&(0.0003..0.0008))) };
        m.with_finish(sand)
    } else {
        m.clearcoat(rng.range(&(0.1..0.3)), rng.range(&(0.15..0.3)))
            .with_finish(FinishLayer { bump: 0.01, ..FinishLayer::new(Mask::Noise, rng.log_range(&(0.001..0.003))) })
    }
}

pub fn zinc_sheet(rng: &mut Rng) -> Material {
    let base = Vec3::new(0.6, 0.63, 0.65) * rng.range(&(0.92..1.02));
    let m = Material::metal(base, rng.range(&(0.3..0.45))).anisotropic(rng.range(&(0.2..0.4)), 0.0);
    let blotches = FinishLayer {
        color: Some(base * 0.95),
        roughness: Some(0.45),
        threshold: 0.5,
        softness: 0.4,
        ..FinishLayer::new(Mask::Noise, rng.log_range(&(0.02..0.06))).strength(0.25)
    };
    m.with_finish(blotches)
}

fn black_plastic(rng: &mut Rng) -> Material {
    let shade = rng.range(&(0.015..0.03));
    finish::molded(rng, Vec3::splat(shade))
}

fn print_ink(color: Vec3) -> Material {
    Material::plastic(color, 0.6)
}

fn cavity() -> Material {
    Material::plastic(Vec3::splat(0.008), 0.9)
}

fn led(color: Vec3, lit: bool) -> Material {
    if lit {
        Material { emission: color, emission_strength: 2.5, ..Material::plastic(color.lerp(Vec3::ONE, 0.3), 0.3) }
    } else {
        Material::plastic(color * 0.25 + Vec3::splat(0.05), 0.25).clearcoat(0.6, 0.05)
    }
}

fn front_panel(units: u32, t: f32, cutouts: &[Vec<Vec2>], chamfer: f32) -> Shape {
    let y0 = 0.5 * PANEL_CLEARANCE;
    let outline = rect(Vec2::new(-0.5 * PANEL_WIDTH, y0), Vec2::new(0.5 * PANEL_WIDTH, y0 + panel_height(units)));
    let mut holes: Vec<Vec<Vec2>> =
        ear_holes(units).into_iter().map(|c| slot(c - Vec2::X * 1.8 * MM, c + Vec2::X * 1.8 * MM, 3.3 * MM, 4)).collect();
    holes.extend_from_slice(cutouts);
    prism(&outline, &holes, 0.0, t, chamfer)
}

pub fn perforated(part: &mut Part, base: Material, pitch: f32, open: f32) -> Material {
    static HOLES: OnceLock<Vec<(u32, Arc<Texture>)>> = OnceLock::new();
    let textures = HOLES.get_or_init(|| {
        [50u32, 60, 70, 80]
            .iter()
            .map(|&percent| {
                let n = 128u32;
                let r = 0.5 * percent as f32 / 100.0;
                let data = (0..n * n)
                    .flat_map(|i| {
                        let (x, y) = ((i % n) as f32 + 0.5, (i / n) as f32 + 0.5);
                        let (u, v) = (x / n as f32, y / n as f32 * 3f32.sqrt());
                        let near = |cu: f32, cv: f32| ((u - cu).powi(2) + (v - cv).powi(2)).sqrt();
                        let s3 = 3f32.sqrt();
                        let d = [(0.0, 0.0), (1.0, 0.0), (0.0, s3), (1.0, s3), (0.5, 0.5 * s3)]
                            .iter()
                            .map(|&(cu, cv)| near(cu, cv))
                            .fold(f32::MAX, f32::min);
                        let alpha = ((r - d) * n as f32 * 0.6 + 0.5).clamp(0.0, 1.0);
                        [255, 255, 255, (255.0 * (1.0 - alpha)) as u8]
                    })
                    .collect();
                (percent, Arc::new(Texture::from_rgba8(n, n, data).expect("perforation texture")))
            })
            .collect()
    });
    let percent = ((open * 10.0).round() as u32 * 10).clamp(50, 80);
    let texture = textures.iter().find(|(p, _)| *p == percent).map(|(_, t)| t.clone()).expect("a perforation texture");
    let id = part.texture(texture);
    Material { alpha_mode: AlphaMode::Mask(0.5), ..base.base_texture(id).uv_scale(Vec2::new(1.0 / pitch, 1.0 / (pitch * 3f32.sqrt()))) }
}

fn label_texture(lines: &[String], w: u32, h: u32, code: Option<u64>, ink: Vec3, ground: Vec3) -> Arc<Texture> {
    let mut c = crate::text::Canvas::new(w, h, linear_to_srgb8(ground));
    let ink8 = linear_to_srgb8(ink);
    let text_w = if code.is_some() { w as f32 - h as f32 - 4.0 } else { w as f32 - 4.0 };
    let line_h = h as f32 / lines.len().max(1) as f32;
    for (i, line) in lines.iter().enumerate() {
        let cy = h as f32 - (i as f32 + 0.5) * line_h;
        c.text(2.0 + 0.5 * text_w, cy, (0.6 * line_h).min(14.0), text_w, line, ink8);
    }
    if let Some(seed) = code {
        let (x0, size) = (w as i32 - h as i32 + 2, h as i32 - 4);
        let cells = 11;
        let s = (size / cells).max(1);
        let mut bits = seed;
        for cy in 0..cells {
            for cx in 0..cells {
                let finder = |a: i32, b: i32| (a < 3 && b < 3) || (a >= cells - 3 && b < 3) || (a < 3 && b >= cells - 3);
                bits = bits.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
                let on = if finder(cx, cy) { !(cx % (cells - 3) == 1 && cy % (cells - 3) == 1) } else { bits >> 62 & 1 == 1 };
                if on {
                    c.rect(x0 + cx * s, 2 + cy * s, x0 + (cx + 1) * s, 2 + (cy + 1) * s, ink8, true);
                }
            }
        }
    }
    c.texture()
}

fn label_face(min: Vec3, max: Vec3) -> Shape {
    crate::families::electrical::decal(min, max, Vec2::ZERO, Vec2::ONE)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rack_geometry_follows_eia_310() {
        assert!((U - 0.04445).abs() < 1e-7);
        let holes = unit_holes(2);
        assert_eq!(holes.len(), 6);
        let steps: Vec<f32> = holes.windows(2).map(|w| (w[1] - w[0]) / MM).collect();
        for (s, want) in steps.iter().zip([15.875, 15.875, 12.7, 15.875, 15.875]) {
            assert!((s - want).abs() < 1e-3, "{steps:?}");
        }
        assert!((panel_height(1) / MM - 43.66).abs() < 0.01);
        assert_eq!(ear_holes(2).len(), 8);
    }
}
