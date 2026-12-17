mod cylinders;
mod gauges;
mod hydraulics;
mod service;
mod terminals;
mod vacuum;

pub use cylinders::{CYLINDER_SIZES, CylinderMount, CylinderSize, MountForm, RodAttachment, RodClevis, SensorPlug, SlotForm, SlotSensor};
pub use gauges::{Connection, GaugeCase, GaugeRange, PressureGauge, RANGES};
pub use hydraulics::{CAVITIES, CartridgeFunction, CartridgeValve, Cavity, HydraulicManifold, SandwichFunction, SandwichValve};
pub use service::{FRL_SERIES, FrlSeries, LinkForm, ServiceFunction, ServiceLink, ServiceModule};
pub use terminals::{EndConnector, Side, TerminalEndPlate, TerminalValve, VALVE_SIZES, ValveFunction, ValveManifold, ValveSize};
pub use vacuum::{CupFitting, CupForm, CupMaterial, EjectorStyle, LevelCompensator, SuctionCup, VacuumEjector};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use crate::Kind;
use crate::families::fluid::PortThread;
use crate::families::fluid::block::BlockOpening;
use crate::families::fluid::block::Holes;
use crate::families::fluid::lathe::{Lathe, Thread, segments};
use crate::families::fluid::{PIPES, Pipe, PipeThread};
use crate::finish;
use crate::mesh::{Shape, segments_for, tube};
use crate::metric::MM;
use crate::{Part, hull};

pub const KINDS: &[Kind] = &[
    Kind {
        name: "suction_cup",
        description: "Vacuum suction cup: flat, 1.5–3.5 fold bellows, deep or oval, NBR, silicone, PU or FKM, threaded or push-in fitting",
        generate: vacuum::suction_cup,
    },
    Kind {
        name: "level_compensator",
        description: "Spring-loaded level compensator for suction cups: threaded sleeve with lock nuts, sliding plunger, cup and air ports",
        generate: vacuum::level_compensator,
    },
    Kind {
        name: "vacuum_ejector",
        description: "Venturi vacuum ejector: inline with push-in ends, aluminium block, compact with valves and vacuum switch",
        generate: vacuum::vacuum_ejector,
    },
    Kind {
        name: "pressure_gauge",
        description: "Bourdon tube pressure gauge (EN 837-1, NG 40–100): bottom or back connection, dry or liquid filled, bar scales",
        generate: gauges::pressure_gauge,
    },
    Kind {
        name: "valve_manifold",
        description: "Valve terminal manifold (10–26 mm pitch, 1–16 stations): extruded bar or modular sub-base with work ports",
        generate: terminals::valve_manifold,
    },
    Kind {
        name: "terminal_valve",
        description: "Valve terminal valve slice: 5/2 single or double solenoid, 5/3, 2×3/2, blanking plate; LEDs, manual overrides",
        generate: terminals::terminal_valve,
    },
    Kind {
        name: "terminal_end_plate",
        description: "Valve terminal end plate: supply and exhaust ports, Sub-D or M12 multipin connector, DIN-rail clip",
        generate: terminals::terminal_end_plate,
    },
    Kind {
        name: "service_module",
        description: "Modular air service unit module: filter, regulator, filter-regulator, lubricator, shut-off, soft-start, branch",
        generate: service::service_module,
    },
    Kind {
        name: "service_link",
        description: "Service unit connector jaws, wall bracket jaws, threaded port adapters and regulator panel brackets",
        generate: service::service_link,
    },
    Kind {
        name: "cylinder_mount",
        description: "ISO 15552 cylinder mounting: foot, flange, rear clevis or eye, clevis and eye brackets, trunnion support",
        generate: cylinders::cylinder_mount,
    },
    Kind {
        name: "rod_clevis",
        description: "Piston rod attachment: fork clevis (ISO 8140), rod eye (ISO 8139), self-aligning floating joint",
        generate: cylinders::rod_clevis,
    },
    Kind {
        name: "cylinder_sensor",
        description: "Magnetic cylinder position sensor for T-slots or C-slots: LED, fixing screw, strain relief the cable leaves",
        generate: cylinders::cylinder_sensor,
    },
    Kind {
        name: "sensor_plug",
        description: "M8 male plug on a sensor's pigtail: fluted molded grip and strain relief, knurled body, threaded nose with 3 or 4 pins",
        generate: cylinders::sensor_plug,
    },
    Kind {
        name: "hydraulic_manifold",
        description: "Hydraulic manifold block: ISO 4401 NG6/NG10 stations, cartridge cavities, BSPP ports with spot faces, plugs, subplates",
        generate: hydraulics::hydraulic_manifold,
    },
    Kind {
        name: "cartridge_valve",
        description: "Screw-in hydraulic cartridge valve (08–16 cavities): solenoid with coil, relief, reducing, check, needle",
        generate: hydraulics::cartridge_valve,
    },
    Kind {
        name: "sandwich_valve",
        description: "ISO 4401 sandwich (modular) valve plate NG6/NG10: throttle check, pilot check, pressure reducing, relief",
        generate: hydraulics::sandwich_valve,
    },
];

pub fn at(p: Vec3) -> Affine3A {
    Affine3A::from_translation(p)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PortKind {
    Thread(PortThread),
    Stud(PortThread),
    PushIn { tube: f32, depth: f32 },
}

#[derive(Clone, Debug)]
pub struct FramedPort {
    pub name: &'static str,
    pub at: Affine3A,
    pub kind: PortKind,
}

impl FramedPort {
    pub fn new(name: &'static str, at: Affine3A, kind: PortKind) -> Self {
        Self { name, at, kind }
    }

    pub fn point(&self) -> (Vec3, Vec3) {
        (self.at.translation.into(), self.at.transform_vector3(Vec3::Y).normalize())
    }

    pub fn thread(&self) -> Option<PortThread> {
        match self.kind {
            PortKind::Thread(t) | PortKind::Stud(t) => Some(t),
            PortKind::PushIn { .. } => None,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct PushIn {
    pub tube: f32,
    pub collet: f32,
    pub lip: f32,
    pub protrude: f32,
    pub depth: f32,
}

impl PushIn {
    pub fn new(tube: f32) -> Self {
        let r = 0.5 * tube;
        let collet = r + 0.9 * MM + 0.06 * tube;
        Self { tube, collet, lip: collet + 1.0 * MM + 0.06 * tube, protrude: 1.5 * MM + 0.1 * tube, depth: 1.1 * tube + 3.0 * MM }
    }

    pub fn mouth(&self) -> f32 {
        self.lip + 0.3 * MM
    }

    pub fn recess(&self, l: &mut Lathe, top: f32, bore: f32) {
        let r = 0.5 * self.tube;
        let seat = top - 2.5 * MM - 0.15 * self.tube;
        l.to(self.mouth(), top)
            .to(self.mouth(), top - 0.4 * MM)
            .to(self.collet + 0.15 * MM, top - 0.4 * MM)
            .to(self.collet + 0.15 * MM, seat)
            .to(r + 0.05 * MM, seat)
            .to(r + 0.05 * MM, top - self.depth)
            .to(0.65 * r, top - self.depth - 0.3 * r)
            .to(0.65 * r, top - bore.max(self.depth + 0.5 * MM))
            .to(0.0, top - bore.max(self.depth + 0.5 * MM) - 0.4 * r);
    }

    pub fn collet(&self) -> Lathe {
        let r = 0.5 * self.tube + 0.06 * MM;
        let top = self.protrude;
        let seat = -2.3 * MM - 0.15 * self.tube;
        let lip = (0.8 * MM + 0.04 * self.tube).min(0.6 * top);
        let mut c = Lathe::at(r, seat);
        c.to(self.collet, seat)
            .to(self.collet, top - lip)
            .round(self.lip, top - lip, 0.2 * MM)
            .round(self.lip, top, 0.3 * MM)
            .bevel(r, top, 0.25 * MM)
            .to(r, seat);
        c
    }

    #[allow(clippy::too_many_arguments)]
    pub fn add(&self, part: &mut Part, holes: &mut Holes, collet: usize, normal: Vec3, center: Vec3, room: f32, t: Affine3A) -> FramedPort {
        let fit = Self { depth: self.depth.min(room - 2.0 * MM), ..*self };
        let o = BlockOpening { normal, center, radius: self.mouth(), segments: segments(self.mouth()) };
        let mut lining = Lathe::at(self.mouth(), 0.0);
        fit.recess(&mut lining, 0.0, (fit.depth + 4.0 * MM).min(room - 1.0 * MM - 0.2 * self.tube));
        holes.push((o, lining.shape(o.segments).transformed(o.frame())));
        let f = t * o.frame();
        part.add(collet, &self.collet().shape(o.segments).transformed(f));
        let link = part.pieces[collet].link;
        part.hull_on(link, hull::transformed(&hull::cylinder(self.lip, -0.5 * MM, self.protrude), f));
        FramedPort::new("", f, PortKind::PushIn { tube: self.tube, depth: fit.depth })
    }

    pub fn stub(&self, part: &mut Part, slot: usize, length: f32, f: Affine3A) {
        let r = 0.5 * self.tube;
        let s = tube(0.62 * r, r, -self.depth + 0.3 * MM, self.protrude + length, 0.1 * MM, segments_for(r));
        part.add(slot, &s.transformed(f));
        let link = part.pieces[slot].link;
        part.hull_on(link, hull::transformed(&hull::cylinder(r, self.protrude, self.protrude + length), f));
    }
}

pub fn male_stud(t: &Thread, y0: f32, y1: f32, bore: f32) -> Shape {
    let mut l = Lathe::at(bore, y0);
    l.to(t.minor(y0) - 0.1 * t.pitch.abs(), y0).male(t, y0, y1).to(bore, y1).to(bore, y0);
    l.shape(segments(0.5 * t.d))
}

pub fn aluminium_body(rng: &mut Rng) -> (&'static str, Material) {
    match rng.below(10) {
        0..=5 => ("anodized aluminium", finish::anodized(rng, None)),
        6 => ("blue anodized aluminium", finish::anodized(rng, Some(Vec3::new(0.03, 0.12, 0.42)))),
        7 => ("black anodized aluminium", finish::anodized(rng, Some(Vec3::splat(0.03)))),
        _ => ("aluminium", finish::blasted_aluminium(rng)),
    }
}

pub fn housing_color(rng: &mut Rng) -> Vec3 {
    rng.weighted(&[
        (Vec3::splat(0.025), 4.0),
        (Vec3::new(0.62, 0.64, 0.62), 1.0),
        (Vec3::new(0.3, 0.32, 0.33), 1.0),
        (Vec3::new(0.03, 0.12, 0.42), 2.0),
        (Vec3::new(0.12, 0.13, 0.14), 1.0),
        (Vec3::new(0.05, 0.2, 0.45), 1.0),
    ])
}

pub fn lens(rng: &mut Rng, color: Vec3) -> Material {
    Material::plastic(color, rng.range(&(0.08..0.2))).clearcoat(1.0, 0.03)
}

pub fn quad(size: Vec2, y: f32) -> Shape {
    let mut s = Shape::new();
    let h = 0.5 * size;
    let a = s.vertex(Vec3::new(-h.x, y, h.y), Vec2::new(0.0, 1.0));
    let b = s.vertex(Vec3::new(h.x, y, h.y), Vec2::new(1.0, 1.0));
    let c = s.vertex(Vec3::new(h.x, y, -h.y), Vec2::new(1.0, 0.0));
    let d = s.vertex(Vec3::new(-h.x, y, -h.y), Vec2::new(0.0, 0.0));
    s.quad(a, b, c, d);
    s.quad(a, d, c, b);
    s
}
