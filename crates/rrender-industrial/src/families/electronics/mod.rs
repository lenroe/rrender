pub mod connectors;
pub mod devices;
pub mod packages;
pub mod passives;

pub use connectors::{
    DSUB_SIZES, DSub, DSubSize, DipSocket, HeaderStyle, PcbTerminal, PinHeader, Rj45Jack, TerminalStyle, UsbConnector, UsbStyle,
};
pub use devices::{
    BoardHeatsink, BoardHeatsinkStyle, Led, LedPackage, PcbRelay, RelayStyle, Transformer, TransformerStyle, Trimmer, TrimmerStyle,
};
pub use packages::{
    BGA, BgaIc, BgaRow, DIP, DipIc, DipRow, GULL_WING, GullWingRow, LEADLESS, LeadlessIc, LeadlessRow, PackageOutline, PowerPackage,
    PowerStyle, SmallDiscrete, SmallStyle, SmdIc,
};
pub use passives::{
    Axial, AxialStyle, CHIP_SIZES, ChipPassive, ChipRow, Crystal, CrystalStyle, Electrolytic, ElectrolyticMount, FilmCapacitor, FilmStyle,
    Inductor, InductorStyle, Tantalum, Vent,
};

use std::sync::Arc;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::color::linear_to_srgb8;

use crate::mesh::{Shape, prism};
use crate::metric::MM;
use crate::text::Canvas;
use crate::{Kind, Part, finish};

pub const KINDS: &[Kind] = &[
    Kind {
        name: "smd_ic",
        description: "Leaded SMD IC: SOIC, SSOP, TSSOP, MSOP, TSOP, LQFP/TQFP, PQFP (gull-wing), PLCC (J-lead), JEDEC outlines",
        generate: packages::smd_ic,
    },
    Kind {
        name: "qfn_ic",
        description: "Leadless IC package, QFN and DFN (JEDEC MO-220/229), sawn, wettable flanks, exposed pad",
        generate: packages::qfn_ic,
    },
    Kind {
        name: "bga_ic",
        description: "Ball grid array (JEDEC MO-216/275): molded cap or flip chip with lid on its substrate, solder balls",
        generate: packages::bga_ic,
    },
    Kind {
        name: "dip_ic", description: "Dual in-line package, 300 and 600 mil (JEDEC MS-001/011), 8–40 pins", generate: packages::dip_ic
    },
    Kind {
        name: "power_package",
        description: "Power semiconductor package: TO-220, TO-247 (through hole), TO-263 D²PAK, TO-252 DPAK",
        generate: packages::power_package,
    },
    Kind {
        name: "small_discrete",
        description: "Small discretes: SOT-23-3/5/6, SOT-89, SOT-223, SOD-123, SMA/SMB/SMC diodes, TO-92",
        generate: packages::small_discrete,
    },
    Kind {
        name: "chip_passive",
        description: "Chip resistor or multilayer ceramic capacitor, EIA 0402–2512, tinned terminations",
        generate: passives::chip_passive,
    },
    Kind {
        name: "tantalum_capacitor",
        description: "Molded tantalum or polymer chip capacitor, EIA 3216 to 7343 (case A–E), anode band",
        generate: passives::tantalum_capacitor,
    },
    Kind {
        name: "electrolytic_capacitor",
        description: "Aluminium electrolytic capacitor: radial, snap-in or SMD (V-chip), sleeve, vent, polarity stripe",
        generate: passives::electrolytic_capacitor,
    },
    Kind {
        name: "film_capacitor",
        description: "Leaded capacitor: box film capacitor (MKP/MKT, X2), 5–27.5 mm pitch, or ceramic disc (Y1/Y2)",
        generate: passives::film_capacitor,
    },
    Kind {
        name: "inductor",
        description: "Inductor: shielded or semi-shielded SMD power, molded power, radial drum, toroid and common-mode choke",
        generate: passives::inductor,
    },
    Kind {
        name: "crystal",
        description: "Quartz crystal or oscillator: HC-49/U, HC-49/S, HC-49 SMD, ceramic SMD, watch crystal, DIP oscillator",
        generate: passives::crystal,
    },
    Kind {
        name: "axial_component",
        description: "Axial leaded component: carbon or metal film resistor with color bands, DO-41/DO-201 diode, glass fuse",
        generate: passives::axial_component,
    },
    Kind {
        name: "pin_header",
        description: "Pin header (2.54, 2.0, 1.27 mm; straight or right angle), female socket strip, shrouded box header",
        generate: connectors::pin_header,
    },
    Kind {
        name: "usb_connector",
        description: "USB receptacle for PCBs: type A (single or stacked), type B, micro-B, type C",
        generate: connectors::usb_connector,
    },
    Kind {
        name: "rj45_jack",
        description: "RJ45 modular jack (8P8C), shielded or plastic, tab up or down, LEDs, with or without magnetics",
        generate: connectors::rj45_jack,
    },
    Kind {
        name: "pcb_terminal",
        description: "PCB terminal block: rising-clamp screw, push-in spring, pluggable header and plug, 3.5–5.08 mm",
        generate: connectors::pcb_terminal,
    },
    Kind {
        name: "dsub_connector",
        description: "D-sub connector (DE-9 to DC-37, HD-44): right-angle PCB receptacle or cable plug in its hood",
        generate: connectors::dsub_connector,
    },
    Kind {
        name: "dip_socket",
        description: "DIP IC socket, 300 and 600 mil: stamped dual-wipe or turned-pin contacts",
        generate: connectors::dip_socket,
    },
    Kind {
        name: "led",
        description: "LED: 3 and 5 mm through-hole (clear or diffused), chip LED, PLCC-2, PLCC-4/6 RGB, mid-power",
        generate: devices::led,
    },
    Kind {
        name: "trimmer",
        description: "Trimmer potentiometer (multi-turn, single-turn square, open carbon) or 9/16 mm board potentiometer",
        generate: devices::trimmer,
    },
    Kind {
        name: "pcb_relay",
        description: "PCB relay: sugar-cube, slim interface, signal (DIP) and power relays, printed type, ratings and contact diagram",
        generate: devices::pcb_relay,
    },
    Kind {
        name: "board_heatsink",
        description: "Board-level heat sink: stamped or extruded for TO-220, finned or pin-fin for chips, finned for a fan",
        generate: devices::board_heatsink,
    },
    Kind {
        name: "transformer",
        description: "PCB transformer: SMPS ferrite (EE/EF on a bobbin, taped), encapsulated mains with its printed label, open EI laminated",
        generate: devices::transformer,
    },
];

pub const LEAD_BELOW: f32 = 3.6 * MM;

pub trait OnBoard {
    fn extent(&self) -> (Vec2, Vec2);
    fn height(&self) -> f32;
    fn holes(&self) -> Vec<(Vec2, f32)> {
        Vec::new()
    }
    fn pads(&self) -> Vec<(Vec2, Vec2)> {
        Vec::new()
    }
}

fn epoxy(rng: &mut Rng) -> Material {
    Material::plastic(Vec3::splat(0.022), rng.range(&(0.55..0.72)))
}

fn print(part: &mut Part, ground: &Material, canvas: &Canvas, size: Vec2, at: Affine3A) {
    let (color, mr) = canvas.textures(ground.roughness, ground.roughness.max(0.5), false);
    let color = part.texture(Arc::new(color));
    let mut m = Material::plastic(Vec3::ONE, 1.0).base_texture(color);
    m.metallic_roughness_texture = Some(part.texture(Arc::new(mr)));
    let slot = part.material(m);
    part.add(slot, &print_film(size).transformed(at));
}

fn print_film(size: Vec2) -> Shape {
    let (h, t) = (0.5 * size, 0.01 * MM);
    let mut s = Shape::new();
    let corners = [Vec2::new(-h.x, -h.y), Vec2::new(h.x, -h.y), Vec2::new(h.x, h.y), Vec2::new(-h.x, h.y)];
    let top: Vec<u32> =
        corners.iter().map(|c| s.vertex(Vec3::new(c.x, t, c.y), Vec2::new(0.5 + 0.5 * c.x / h.x, 0.5 - 0.5 * c.y / h.y))).collect();
    let bottom: Vec<u32> = corners.iter().map(|c| s.vertex(Vec3::new(c.x, -t, c.y), Vec2::ZERO)).collect();
    s.quad(top[3], top[2], top[1], top[0]);
    s.quad(bottom[0], bottom[1], bottom[2], bottom[3]);
    for i in 0..4 {
        let (a, b) = (corners[i], corners[(i + 1) % 4]);
        let q = [Vec3::new(b.x, -t, b.y), Vec3::new(a.x, -t, a.y), Vec3::new(a.x, t, a.y), Vec3::new(b.x, t, b.y)]
            .map(|p| s.vertex(p, Vec2::ZERO));
        s.quad(q[0], q[1], q[2], q[3]);
    }
    s
}

fn print_canvas(size: Vec2, per_mm: f32, ground: Vec3) -> Canvas {
    let px = (size / MM * per_mm).round().max(Vec2::splat(4.0));
    Canvas::new(px.x as u32, px.y as u32, linear_to_srgb8(ground))
}

fn draw_line(canvas: &mut Canvas, a: Vec2, b: Vec2, w: f32, ink: [u8; 3]) {
    let n = (a.distance(b) / (0.5 * w).max(0.5)).ceil().max(1.0) as u32;
    for i in 0..=n {
        let p = a.lerp(b, i as f32 / n as f32);
        canvas.fill(p.x - 0.5 * w, p.y - 0.5 * w, p.x + 0.5 * w, p.y + 0.5 * w, ink);
    }
}

fn laser_mark() -> Material {
    Material::plastic(Vec3::splat(0.16), 0.8)
}

fn ink(color: Vec3) -> Material {
    Material::plastic(color, 0.55)
}

fn ferrite(rng: &mut Rng) -> Material {
    Material::plastic(Vec3::splat(0.045), rng.range(&(0.55..0.75)))
}

fn enamel(rng: &mut Rng) -> Material {
    let tint = if rng.chance(0.7) { Vec3::new(0.85, 0.7, 0.5) } else { Vec3::new(0.75, 0.42, 0.3) };
    Material::metal(finish::f0::COPPER * tint, rng.range(&(0.15..0.3))).clearcoat(0.8, 0.05)
}

fn section(size: Vec2, r: f32, k: u32) -> Vec<Vec2> {
    let h = 0.5 * size;
    let r = r.clamp(1e-6, 0.999 * h.min_element());
    let corners = [Vec2::new(h.x - r, -h.y + r), Vec2::new(h.x - r, h.y - r), Vec2::new(-h.x + r, h.y - r), Vec2::new(-h.x + r, -h.y + r)];
    let mut out = Vec::with_capacity(4 * k as usize);
    for (q, c) in corners.iter().enumerate() {
        let a0 = -std::f32::consts::FRAC_PI_2 + q as f32 * std::f32::consts::FRAC_PI_2;
        for i in 0..k {
            let a = a0 + std::f32::consts::FRAC_PI_2 * i as f32 / (k - 1).max(1) as f32;
            out.push(*c + r * Vec2::from_angle(a));
        }
    }
    out
}

fn molded_body(levels: &[(f32, Vec2, f32)]) -> Shape {
    let rows: Vec<Vec<Vec3>> =
        levels.iter().map(|&(y, size, r)| section(size, r, 3).into_iter().map(|p| Vec3::new(p.x, y, p.y)).collect()).collect();
    crate::mesh::loft(&rows)
}

fn package_body(size: Vec2, y0: f32, split: f32, y1: f32, draft: f32) -> Shape {
    let r = 0.06 * MM;
    let ch = (0.12 * MM).min(0.2 * (y1 - split));
    let below = (split - y0) / (y1 - y0).max(1e-6);
    molded_body(&[
        (y0, size - Vec2::splat(2.0 * draft * below), r),
        (split, size, r),
        (y1 - ch, size - Vec2::splat(2.0 * draft * (1.0 - below)), r),
        (y1, size - Vec2::splat(2.0 * (draft * (1.0 - below) + ch)), r),
    ])
}

fn wrapped(flat: Shape, radius: f32, y: f32, facing: f32) -> Shape {
    flat.deform(|p| {
        let a = facing + p.x / radius;
        let r = radius + p.y;
        Vec3::new(r * a.sin(), y - p.z, r * a.cos())
    })
}

fn type_marking(rng: &mut Rng, chars: usize) -> Vec<String> {
    const LETTERS: &[u8] = b"ABCDEFGHJKLMNPRSTUVWXYZ";
    let letter = |rng: &mut Rng| LETTERS[rng.below(LETTERS.len())] as char;
    let mut first = String::new();
    for _ in 0..rng.count(&(1..4)) {
        first.push(letter(rng));
    }
    while first.len() < chars.max(4) {
        first.push(char::from(b'0' + rng.below(10) as u8));
    }
    if rng.chance(0.5) && first.len() < chars + 2 {
        first.push(letter(rng));
    }
    let date = format!("{:02}{:02}", rng.count(&(18..27)), rng.count(&(1..53)));
    let lot: String = (0..3).map(|_| if rng.chance(0.5) { letter(rng) } else { char::from(b'0' + rng.below(10) as u8) }).collect();
    vec![first, format!("{date} {lot}")]
}

fn lead(path: &[Vec2], b: f32, c: f32, radius: f32) -> Shape {
    let mut pts = vec![path[0]];
    for w in path.windows(3) {
        let (a, p, n) = (w[0], w[1], w[2]);
        let (u, v) = ((a - p).normalize(), (n - p).normalize());
        let along = radius.min(0.45 * p.distance(a)).min(0.45 * p.distance(n));
        let (s, e) = (p + u * along, p + v * along);
        for t in [0.0, 0.33, 0.67, 1.0] {
            let q = s * (1.0 - t) * (1.0 - t) + p * 2.0 * t * (1.0 - t) + e * t * t;
            pts.push(q);
        }
    }
    pts.push(*path.last().unwrap());
    pts.dedup_by(|a, b| a.distance(*b) < 1e-7);
    let outline = crate::mesh::strip(&pts, c);
    let p = prism(&outline, &[], -0.5 * b, 0.5 * b, 0.0);
    p.transformed(Affine3A::from_cols(glam::Vec3A::Z, glam::Vec3A::Y, glam::Vec3A::X, glam::Vec3A::ZERO))
}

fn gull_wing(exit: f32, tip: f32, y: f32, foot: f32, b: f32, c: f32) -> Shape {
    let knee = tip - foot;
    let shoulder = exit + 0.35 * (knee - exit).max(0.0);
    lead(
        &[Vec2::new(exit - 0.25 * MM, y), Vec2::new(shoulder, y), Vec2::new(knee, 0.5 * c), Vec2::new(tip, 0.5 * c)],
        b,
        c,
        (1.2 * c).max(0.12 * MM),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn helpers_face_outward() {
        assert!(package_body(Vec2::new(0.005, 0.004), 0.0001, 0.0008, 0.0015, 0.0001).signed_volume() > 0.0);
        assert!(gull_wing(0.002, 0.003, 0.0008, 0.0006, 0.0004, 0.0002).signed_volume() > 0.0);
        assert!(crate::text::marking(&["AB12".into()], 0.001, Affine3A::IDENTITY).signed_volume() > 0.0);
        let volume = print_film(Vec2::new(0.004, 0.002)).signed_volume();
        assert!((volume - 0.004 * 0.002 * 0.02 * MM).abs() < 1e-12, "{volume}");
    }
}
