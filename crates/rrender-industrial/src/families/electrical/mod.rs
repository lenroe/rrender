pub mod cabinet;
pub mod connectors;
pub mod devices;
pub mod motors;
pub mod panel;
pub mod routing;
pub mod sensors;

pub use cabinet::{CircuitBreaker, Contactor, PlcModule, PowerSupply, Relay, TERMINAL_SIZES, TerminalBlock, TerminalFunction};
pub use connectors::{
    CableGland, CableLug, Circular, CircularConnector, CrimpTerminal, FERRULE_SIZES, FerruleSize, GLAND_SIZES, GlandSize, LUG_SIZES,
    Receptacle, Tongue, WIRE_RANGES, WireFerrule, WireRange,
};
pub use devices::{
    AxialFan, BUSBAR_SECTIONS, Board, Busbar, BusbarShape, CartridgeHeater, Component, EnclosureHeater, FAN_SIZES, Finishes,
    LEAD_ACID_SIZES, LeadAcid, LiIonPack, MASKS, PACKAGES, Package, PcbAssembly, TerminalBar,
};
pub use motors::{IEC_FRAMES, IecFrame, IecMotor, IecMounting, Inrunner, NEMA_FRAMES, NemaFrame, Outrunner, ServoMotor, Stepper};
pub use panel::{BezelStyle, ButtonStyle, EmergencyStop, PANEL_HOLE, PanelMount, Pushbutton, Release, SelectorSwitch, Signal};
pub use routing::{CARRIER_SIZES, CableCarrier, DinRail, DinRailFinish, PClip, TieMount};
pub use sensors::{
    Actuator, Barrel, EncoderFlange, LimitSwitch, PhotoelectricSensor, ProximitySensor, Rear, RotaryEncoder, SENSOR_THREADS, SensorThread,
};

use std::f32::consts::TAU;
use std::sync::{Arc, OnceLock};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::color::linear_to_srgb8;
use rrender_model::{AlphaMode, Material, Texture};

use crate::mesh::{Shape, arc, plate_xz, polygon_radius, radial, segments_for};
use crate::metric::MM;
use crate::text::Canvas;
use crate::{Kind, Part, finish};

pub const KINDS: &[Kind] = &[
    Kind {
        name: "iec_motor",
        description: "Three-phase induction motor, IEC 60034 frame 56–112 (B3 feet, B5 or B14 flange)",
        generate: motors::iec_motor,
    },
    Kind {
        name: "servo_motor",
        description: "AC servo motor with square flange, encoder housing and M23/M12 connectors",
        generate: motors::servo_motor,
    },
    Kind {
        name: "stepper_motor",
        description: "Hybrid stepper motor, NEMA 17/23/34 (laminated stack, end caps, shaft with flat)",
        generate: motors::stepper_motor,
    },
    Kind {
        name: "bldc_motor",
        description: "Brushless DC motor: outrunner with bell and cross mount, or flanged inrunner",
        generate: motors::bldc_motor,
    },
    Kind {
        name: "proximity_sensor",
        description: "Inductive proximity sensor, M8/M12/M18/M30 barrel with lock nuts, connector or cable",
        generate: sensors::proximity_sensor,
    },
    Kind {
        name: "photoelectric_sensor",
        description: "Rectangular photoelectric sensor (miniature to compact), lens, LEDs, connector",
        generate: sensors::photoelectric_sensor,
    },
    Kind {
        name: "limit_switch",
        description: "Position switch (EN 50047/50041) with roller lever, roller plunger or plunger",
        generate: sensors::limit_switch,
    },
    Kind {
        name: "rotary_encoder",
        description: "Rotary encoder, solid shaft (clamping or synchro flange) or hollow shaft",
        generate: sensors::rotary_encoder,
    },
    Kind {
        name: "circular_connector",
        description: "M8/M12 cordset (IEC 61076-2-104/-101), straight or angled, knurled coupling nut",
        generate: connectors::circular_connector,
    },
    Kind {
        name: "cable_gland",
        description: "Cable gland, metric thread (EN 62444), nylon or nickel brass, dome nut, lock nut",
        generate: connectors::cable_gland,
    },
    Kind {
        name: "wire_ferrule",
        description: "Wire end ferrule (DIN 46228-1/-4), insulated in DIN colors or plain, single or twin",
        generate: connectors::wire_ferrule,
    },
    Kind {
        name: "crimp_terminal",
        description: "Crimp terminal: ring, fork, blade, pin (insulated or tinned copper), tubular cable lug",
        generate: connectors::crimp_terminal,
    },
    Kind {
        name: "din_rail",
        description: "Top-hat rail 35 mm (EN 60715, 7.5 or 15 mm deep), cut length, slotted or plain",
        generate: routing::din_rail,
    },
    Kind {
        name: "cable_tie_mount",
        description: "Cable tie mount (adhesive or screw) or rubber-lined P-clip (DIN 3016)",
        generate: routing::cable_tie_mount,
    },
    Kind {
        name: "cable_carrier",
        description: "Cable carrier (drag chain) section of plastic links, straight or bent",
        generate: routing::cable_carrier,
    },
    Kind {
        name: "terminal_block",
        description: "DIN-rail terminal block (IEC 60947-7-1/-2), screw or push-in, gray, blue or PE",
        generate: cabinet::terminal_block,
    },
    Kind {
        name: "relay",
        description: "Plug-in relay on its DIN-rail socket: slim interface relay or industrial relay",
        generate: cabinet::relay,
    },
    Kind {
        name: "contactor",
        description: "Power contactor (IEC 60947-4-1), 3 poles, 45–55 mm wide, DIN rail, printed, optional front auxiliary block",
        generate: cabinet::contactor,
    },
    Kind {
        name: "circuit_breaker",
        description: "Miniature circuit breaker (IEC 60898-1), 1–4 poles, DIN-rail modules with toggles, printed, optional auxiliary contact",
        generate: cabinet::circuit_breaker,
    },
    Kind {
        name: "plc_module",
        description: "PLC CPU or I/O module for DIN rail, front flap, LEDs, plug-in terminal rows",
        generate: cabinet::plc_module,
    },
    Kind {
        name: "power_supply",
        description: "DIN-rail switched-mode power supply, metal or plastic housing, screw terminals",
        generate: cabinet::power_supply,
    },
    Kind {
        name: "pushbutton",
        description: "22 mm pushbutton or indicator lamp with holder and contact blocks",
        generate: panel::pushbutton,
    },
    Kind {
        name: "selector_switch",
        description: "22 mm selector switch (2 or 3 positions, short or long knob) with contact blocks",
        generate: panel::selector_switch,
    },
    Kind {
        name: "emergency_stop",
        description: "22 mm emergency stop (IEC 60947-5-5), red mushroom, yellow collar, contact blocks",
        generate: panel::emergency_stop,
    },
    Kind {
        name: "pcb_assembly",
        description: "Printed circuit board assembly: FR4 with ICs, passives, capacitors, headers, terminals",
        generate: devices::pcb_assembly,
    },
    Kind {
        name: "axial_fan",
        description: "Axial fan 40–120 mm: square frame, venturi, swept blades, struts, optional guard",
        generate: devices::axial_fan,
    },
    Kind {
        name: "enclosure_heater",
        description: "Enclosure heater (PTC) for DIN rail: finned aluminium body and plastic cover",
        generate: devices::enclosure_heater,
    },
    Kind {
        name: "cartridge_heater",
        description: "Cartridge heater: stainless sheath with insulated leads",
        generate: devices::cartridge_heater,
    },
    Kind {
        name: "battery_pack",
        description: "Battery: shrink-wrapped Li-ion cell pack or sealed lead-acid block",
        generate: devices::battery_pack,
    },
    Kind {
        name: "busbar",
        description: "Copper busbar (bare or tinned), cut with holes, flat or bent, or a PE/N terminal bar",
        generate: devices::busbar,
    },
];

pub mod ral {
    use glam::Vec3;
    pub const LIGHT_GRAY: Vec3 = Vec3::new(0.597, 0.63, 0.604);
    pub const GRAY: Vec3 = Vec3::new(0.266, 0.296, 0.266);
    pub const ANTHRACITE: Vec3 = Vec3::new(0.04, 0.048, 0.054);
    pub const BLACK: Vec3 = Vec3::new(0.016, 0.016, 0.018);
    pub const WHITE: Vec3 = Vec3::new(0.84, 0.84, 0.80);
    pub const BLUE: Vec3 = Vec3::new(0.016, 0.165, 0.451);
    pub const GREEN: Vec3 = Vec3::new(0.031, 0.212, 0.056);
    pub const YELLOW: Vec3 = Vec3::new(0.93, 0.462, 0.0);
    pub const ORANGE: Vec3 = Vec3::new(1.0, 0.178, 0.007);
    pub const RED: Vec3 = Vec3::new(0.604, 0.002, 0.002);
}

fn winding(rng: &mut Rng) -> Material {
    Material::metal(finish::f0::COPPER * Vec3::new(0.85, 0.7, 0.55) * rng.range(&(0.8..1.0)), rng.range(&(0.2..0.35)))
        .clearcoat(rng.range(&(0.6..1.0)), 0.05)
}

fn jacket(color: Vec3, rng: &mut Rng) -> Material {
    Material::plastic((color * rng.range(&(0.92..1.06))).min(Vec3::ONE), rng.range(&(0.4..0.7)))
}

fn cable_color(rng: &mut Rng) -> Vec3 {
    match rng.below(8) {
        0..=2 => Vec3::new(0.25, 0.26, 0.26),
        3..=4 => ral::BLACK,
        5 => ral::ORANGE * 0.8,
        6 => Vec3::new(0.18, 0.06, 0.3),
        _ => ral::YELLOW * 0.9,
    }
}

fn earth_stripes(rng: &mut Rng, part: &mut crate::Part) -> Material {
    static STRIPES: OnceLock<Arc<Texture>> = OnceLock::new();
    let texture = STRIPES.get_or_init(|| {
        let n = 64u32;
        let (green, yellow) = (linear_to_srgb8(ral::GREEN), linear_to_srgb8(ral::YELLOW));
        let data = (0..n * n)
            .flat_map(|i| {
                let (x, y) = (i % n, i / n);
                let c = if (x + y) % n < n / 2 { green } else { yellow };
                [c[0], c[1], c[2], 255]
            })
            .collect();
        Arc::new(Texture::from_rgba8(n, n, data).expect("stripe texture"))
    });
    let id = part.texture(texture.clone());
    let period = rng.range(&(0.005..0.008));
    Material::plastic(Vec3::ONE, rng.range(&(0.3..0.5))).base_texture(id).uv_scale(Vec2::splat(1.0 / period))
}

fn housing(rng: &mut Rng, color: Vec3) -> Material {
    let shade = rng.range(&(0.92..1.06));
    finish::textured(rng, (color * shade).min(Vec3::ONE))
}

pub const INK: Vec3 = Vec3::new(0.012, 0.012, 0.014);
pub const WHITE_INK: Vec3 = Vec3::new(0.82, 0.82, 0.8);

pub fn ink_on(color: Vec3) -> Vec3 {
    if color.dot(Vec3::new(0.2126, 0.7152, 0.0722)) < 0.12 { WHITE_INK } else { INK }
}

pub fn decal(min: Vec3, max: Vec3, uv0: Vec2, uv1: Vec2) -> Shape {
    let mut s = Shape::new();
    let c =
        |x: bool, y: bool, z: bool| Vec3::new(if x { max.x } else { min.x }, if y { max.y } else { min.y }, if z { max.z } else { min.z });
    let faces = [
        [c(false, false, true), c(true, false, true), c(true, true, true), c(false, true, true)],
        [c(false, false, false), c(false, true, false), c(true, true, false), c(true, false, false)],
        [c(true, false, false), c(true, true, false), c(true, true, true), c(true, false, true)],
        [c(false, false, false), c(false, false, true), c(false, true, true), c(false, true, false)],
        [c(false, true, false), c(false, true, true), c(true, true, true), c(true, true, false)],
        [c(false, false, false), c(true, false, false), c(true, false, true), c(false, false, true)],
    ];
    for (k, f) in faces.iter().enumerate() {
        let uvs = if k == 0 { [uv0, Vec2::new(uv1.x, uv0.y), uv1, Vec2::new(uv0.x, uv1.y)] } else { [uv0; 4] };
        let i: Vec<u32> = f.iter().zip(uvs).map(|(&p, uv)| s.vertex(p, uv)).collect();
        s.quad(i[0], i[1], i[2], i[3]);
    }
    s
}

pub struct Print {
    canvas: Canvas,
    size: Vec2,
}

impl Print {
    pub fn new(size: Vec2) -> Self {
        let scale = 12_000f32.min(1024.0 / size.max_element());
        let (w, h) = ((size.x * scale).ceil().max(4.0) as u32, (size.y * scale).ceil().max(4.0) as u32);
        Self { canvas: Canvas::new(w, h, [0; 3]), size }
    }

    fn scale(&self) -> f32 {
        self.canvas.w as f32 / self.size.x
    }

    fn texel(&self, p: Vec2) -> Vec2 {
        (p + 0.5 * self.size) * Vec2::new(self.canvas.w as f32 / self.size.x, self.canvas.h as f32 / self.size.y)
    }

    pub fn text(&mut self, at: Vec2, height: f32, max_width: f32, text: &str, ink: Vec3) {
        let (c, s) = (self.texel(at), self.scale());
        self.canvas.text(c.x, c.y, height * s, max_width * s, text, linear_to_srgb8(ink));
    }

    pub fn rect(&mut self, min: Vec2, max: Vec2, ink: Vec3) {
        let (a, b) = (self.texel(min), self.texel(max));
        self.canvas.fill(a.x, a.y, b.x, b.y, linear_to_srgb8(ink));
    }

    pub fn frame(&mut self, min: Vec2, max: Vec2, t: f32, ink: Vec3) {
        self.rect(min, Vec2::new(max.x, min.y + t), ink);
        self.rect(Vec2::new(min.x, max.y - t), max, ink);
        self.rect(min, Vec2::new(min.x + t, max.y), ink);
        self.rect(Vec2::new(max.x - t, min.y), max, ink);
    }

    pub fn line(&mut self, a: Vec2, b: Vec2, t: f32, ink: Vec3) {
        let (pa, pb, r) = (self.texel(a), self.texel(b), 0.5 * (t * self.scale()).max(1.0));
        let steps = ((pb - pa).length() * 2.0).ceil().max(1.0) as u32;
        let color = linear_to_srgb8(ink);
        for k in 0..=steps {
            let p = pa.lerp(pb, k as f32 / steps as f32);
            self.canvas.fill(p.x - r, p.y - r, p.x + r, p.y + r, color);
        }
    }

    pub fn ring(&mut self, center: Vec2, radius: f32, t: f32, ink: Vec3) {
        let n = 32;
        for k in 0..n {
            let (a0, a1) = (TAU * k as f32 / n as f32, TAU * (k + 1) as f32 / n as f32);
            self.line(center + radius * Vec2::from_angle(a0), center + radius * Vec2::from_angle(a1), t, ink);
        }
    }

    pub fn logo(&mut self, at: Vec2, height: f32, code: &str, color: Vec3, ground: Vec3, rng: &mut Rng) {
        let w = height * (0.6 * code.chars().count() as f32 + 0.6);
        if rng.chance(0.5) {
            self.rect(at - Vec2::new(0.5 * w, 0.5 * height), at + Vec2::new(0.5 * w, 0.5 * height), color);
            self.text(at, 0.62 * height, 0.85 * w, code, ground);
        } else {
            let r = 0.4 * height;
            self.ring(at - Vec2::new(0.5 * w, 0.0), r, 0.22 * height, color);
            self.text(at + Vec2::new(0.5 * r, 0.0), 0.8 * height, w, code, color);
        }
    }

    pub fn add(mut self, part: &mut Part, at: Affine3A, rng: &mut Rng) {
        let (w, h) = (self.canvas.w as i32, self.canvas.h as i32);
        for (x0, y0, x1, y1) in [(0, 0, w, 1), (0, h - 1, w, h), (0, 0, 1, h), (w - 1, 0, w, h)] {
            self.canvas.rect(x0, y0, x1, y1, [0; 3], false);
        }
        let texture = part.texture(self.canvas.ink_texture());
        let ink =
            Material { alpha_mode: AlphaMode::Mask(0.5), ..Material::plastic(Vec3::ONE, rng.range(&(0.35..0.6))).base_texture(texture) };
        let slot = part.material(ink);
        let half = 0.5 * self.size;
        let face = decal(half.extend(-0.04 * MM) * Vec3::new(-1.0, -1.0, 1.0), half.extend(0.015 * MM), Vec2::ZERO, Vec2::ONE);
        part.add(slot, &face.transformed(at));
    }
}

pub fn type_code(rng: &mut Rng, letters: usize, digits: usize) -> String {
    const LETTERS: &[u8] = b"ABCDEFGHKLMNPRSTVXZ";
    let mut s: String = (0..letters).map(|_| LETTERS[rng.below(LETTERS.len())] as char).collect();
    s.extend((0..digits).map(|_| char::from(b'0' + rng.below(10) as u8)));
    s
}

fn shifted(outline: &[Vec2], by: Vec2) -> Vec<Vec2> {
    outline.iter().map(|&p| p + by).collect()
}

pub fn hex_ring(across: f32, y0: f32, y1: f32, bore: f32, phase: f32) -> Shape {
    let corner = across / 3f32.sqrt();
    let face = 0.5 * across * 0.95;
    let low = ((corner - face) * 30f32.to_radians().tan()).min(0.3 * (y1 - y0));
    let profile = crate::mesh::densify(
        &[
            Vec2::new(bore, y0),
            Vec2::new(face, y0),
            Vec2::new(corner * 1.05, y0 + low),
            Vec2::new(corner * 1.05, y1 - low),
            Vec2::new(face, y1),
            Vec2::new(bore, y1),
        ],
        0.05 * across,
        false,
    );
    radial(profile.len(), 96, true, |theta, i| {
        let p = profile[i];
        let r = if i == 0 || i == profile.len() - 1 { p.x } else { p.x.min(polygon_radius(6, 0.5 * across, phase, theta)) };
        Vec2::new(r, p.y)
    })
}

fn hex_ring_hulls(across: f32, y0: f32, y1: f32, bore: f32, phase: f32) -> Vec<crate::hull::Hull> {
    let corner = across / 3f32.sqrt();
    (0..6)
        .map(|k| {
            let (a0, a1) = (phase + TAU * k as f32 / 6.0, phase + TAU * (k + 1) as f32 / 6.0);
            let at = |r: f32, a: f32, y: f32| Vec3::new(r * a.cos(), y, -r * a.sin());
            [y0, y1].into_iter().flat_map(|y| [at(corner, a0, y), at(corner, a1, y), at(bore, a0, y), at(bore, a1, y)]).collect()
        })
        .collect()
}

pub fn knurled_ring(inner: f32, r: f32, y0: f32, y1: f32, teeth: u32, chamfer: f32) -> Shape {
    let depth = (TAU * r / teeth as f32) * 0.35;
    let section = [
        Vec2::new(inner, y0),
        Vec2::new(r - chamfer, y0),
        Vec2::new(r, y0 + chamfer),
        Vec2::new(r, y1 - chamfer),
        Vec2::new(r - chamfer, y1),
        Vec2::new(inner, y1),
    ];
    radial(section.len(), teeth * 2, true, |theta, i| {
        let p = section[i];
        let valley = (theta * teeth as f32 / TAU).fract() * 2.0;
        let tooth = 1.0 - (valley - 1.0).abs();
        Vec2::new(if i == 2 || i == 3 { p.x - depth * tooth } else { p.x }, p.y)
    })
}

pub fn slotted_head(radius: f32, height: f32, combi: bool) -> Shape {
    let depth = 0.45 * height;
    let mut s = crate::mesh::cylinder(radius, 0.0, height - depth, 0.0, segments_for(radius).max(24));
    let hx = 0.16 * radius;
    let a1 = (hx / radius).acos();
    let edge = 0.08 * height;
    if combi {
        let hz = 0.11 * radius;
        let mut quarter = vec![Vec2::new(hx, hz)];
        quarter.extend(arc(Vec2::ZERO, radius, (hz / radius).asin(), a1, 8));
        let piece = plate_xz(&quarter, &[], height - depth, height, edge);
        for (sx, sz) in [(1.0, 1.0), (-1.0, 1.0), (1.0, -1.0), (-1.0, -1.0)] {
            s.append_at(&piece, Affine3A::from_scale(Vec3::new(sx, 1.0, sz)));
        }
    } else {
        let half = plate_xz(&arc(Vec2::ZERO, radius, -a1, a1, 16), &[], height - depth, height, edge);
        s.append(&half);
        s.append_at(&half, Affine3A::from_scale(Vec3::new(-1.0, 1.0, 1.0)));
    }
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn helpers_face_outward() {
        assert!(hex_ring(0.017, 0.0, 0.004, 0.005, 0.0).signed_volume() > 0.0);
        assert!(knurled_ring(0.005, 0.008, 0.0, 0.01, 40, 0.0005).signed_volume() > 0.0);
        assert!(slotted_head(0.003, 0.002, true).signed_volume() > 0.0);
        assert!(slotted_head(0.003, 0.002, false).signed_volume() > 0.0);
        let d = decal(Vec3::ZERO, Vec3::new(0.01, 0.005, 0.001), Vec2::ZERO, Vec2::ONE);
        assert!((d.signed_volume() - 0.01 * 0.005 * 0.001).abs() < 1e-12);
    }

    #[test]
    fn prints_add_one_masked_decal() {
        let mut rng = Rng::new(3);
        let mut part = Part::new("test", "print");
        let mut print = Print::new(Vec2::new(0.02, 0.01));
        print.text(Vec2::ZERO, 0.003, 0.018, "C16", INK);
        print.line(Vec2::new(-0.008, -0.004), Vec2::new(0.008, 0.004), 0.0003, INK);
        print.add(&mut part, Affine3A::IDENTITY, &mut rng);
        assert_eq!(part.textures.len(), 1);
        assert!(matches!(part.pieces[0].material.alpha_mode, AlphaMode::Mask(_)));
        assert_eq!(ink_on(ral::BLACK), WHITE_INK);
        assert_eq!(type_code(&mut rng, 2, 3).len(), 5);
    }
}
