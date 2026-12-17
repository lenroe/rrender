pub mod electrical;
pub mod housings;
pub mod mechanical;

pub use electrical::{FuseHolder, LampHolder, Plating, PlugHousing, RockerSwitch, TerminalCover};
pub use housings::{BatteryCover, Bezel, HousingHalf, InstallationBox, Lid, Opening, Parting, Snaps, VentGrille};
pub use mechanical::{
    CoilBobbin, ControlKnob, HingedBox, PartsBin, PcbSupport, PipeClip, Pointer, ScrewCap, SpokedWheel, Spokes, WheelRim, WiringDuct,
};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::{FinishLayer, Mask, Material};

use crate::mesh::{LAY_FLAT, Shape, along, cylinder, prism, tube};
use crate::metric::MM;
use crate::sdf::{Mesher, Sdf};
use crate::{Kind, Part};

pub const KINDS: &[Kind] = &[
    Kind {
        name: "plastic_housing",
        description: "Molded plastic housing: a drafted half with ribs, gusseted bosses, snap hooks or windows, lip or groove, openings, vents, ears; or both shells screwed together",
        generate: housings::plastic_housing,
    },
    Kind {
        name: "molded_lid",
        description: "Molded lid or cover: ribbed underside, locating skirt, screw holes or snap legs, grip recess",
        generate: housings::lid,
    },
    Kind {
        name: "battery_cover",
        description: "Battery compartment cover: thin plate with latch, slide rails, grip ridges, molded arrow",
        generate: housings::battery_cover,
    },
    Kind { name: "bezel", description: "Display or meter bezel: frame with chamfered window and snap legs", generate: housings::bezel },
    Kind {
        name: "vent_grille",
        description: "Vent or filter-fan grille: frame with louvers or slots, snap legs or screw holes",
        generate: housings::vent_grille,
    },
    Kind {
        name: "installation_box",
        description: "Flush-mounted installation box (DIN 49073): round or rectangular, knockouts, screw bosses",
        generate: housings::installation_box,
    },
    Kind {
        name: "plug_housing",
        description: "Connector housing: plug or socket body with contact cavities, latch, coding ribs",
        generate: electrical::plug_housing,
    },
    Kind {
        name: "rocker_switch",
        description: "Snap-in rocker switch: bezel, body with snap clips, rocker, blade terminals",
        generate: electrical::rocker_switch,
    },
    Kind {
        name: "terminal_cover",
        description: "Finger-safe terminal cover: ribbed hood with wire openings and snap feet",
        generate: electrical::terminal_cover,
    },
    Kind {
        name: "fuse_holder",
        description: "Panel-mount fuse holder for 5×20 or 6.3×32 fuses: threaded body, nut, cap, solder tags",
        generate: electrical::fuse_holder,
    },
    Kind {
        name: "lamp_holder",
        description: "Lamp holder E14 or E27 (IEC 60238): ribbed body, threaded outer shell ring, terminal block",
        generate: electrical::lamp_holder,
    },
    Kind {
        name: "pipe_clip",
        description: "Snap-in pipe or tube clip on a screw base, single or double, or a hinged cable clamp",
        generate: mechanical::pipe_clip,
    },
    Kind {
        name: "coil_bobbin",
        description: "Coil bobbin (coil former): round or rectangular core, flanges, pin rows, slots",
        generate: mechanical::coil_bobbin,
    },
    Kind {
        name: "control_knob",
        description: "Instrument control knob: skirt, pointer line, fluted grip, D-shaft or collet bore",
        generate: mechanical::control_knob,
    },
    Kind {
        name: "spoked_wheel",
        description: "Molded wheel or pulley: hub, straight or curved spokes or a ribbed web, rim or groove",
        generate: mechanical::spoked_wheel,
    },
    Kind {
        name: "parts_bin",
        description: "Small-parts bin or ribbed tray: drafted walls, grip front, label slot, stacking rim, dividers",
        generate: mechanical::parts_bin,
    },
    Kind {
        name: "hinged_box",
        description: "Hinged storage box, closed: compartments under a lid, integral hinge knuckles, latch",
        generate: mechanical::hinged_box,
    },
    Kind {
        name: "screw_cap",
        description: "Screw closure cap: knurled or fluted skirt, internal thread, tamper band or flip top",
        generate: mechanical::screw_cap,
    },
    Kind {
        name: "pcb_support",
        description: "PCB support: snap-in or locking spacer post with arrowhead legs and a latch",
        generate: mechanical::pcb_support,
    },
    Kind {
        name: "wiring_duct",
        description: "Slotted wiring duct (cable channel) with cover, cut to length",
        generate: mechanical::wiring_duct,
    },
];

#[derive(Clone, Copy, Debug)]
pub struct Color {
    pub name: &'static str,
    pub rgb: Vec3,
    pub translucent: bool,
}

impl Color {
    pub fn draw(rng: &mut Rng) -> Self {
        let (name, rgb, translucent) = match rng.below(20) {
            0..=6 => ("black", Vec3::splat(rng.range(&(0.015..0.035))), false),
            7..=9 => ("RAL 7035", Vec3::new(0.62, 0.64, 0.62), false),
            10 => ("RAL 7016", Vec3::new(0.11, 0.12, 0.13), false),
            11 | 12 => ("white", Vec3::new(0.8, 0.8, 0.77), false),
            13 => ("RAL 1001 beige", Vec3::new(0.66, 0.56, 0.42), false),
            14 => ("RAL 7032", Vec3::new(0.62, 0.6, 0.52), false),
            15 => ("RAL 3000 red", Vec3::new(0.45, 0.04, 0.03), false),
            16 => ("RAL 5015 blue", Vec3::new(0.03, 0.18, 0.45), false),
            17 => ("RAL 6018 green", Vec3::new(0.12, 0.4, 0.1), false),
            18 => ("RAL 2004 orange", Vec3::new(0.7, 0.25, 0.02), false),
            _ => ("translucent", Vec3::new(0.85, 0.85, 0.8), true),
        };
        let rgb = if name == "black" || translucent { rgb } else { (rgb * rng.range(&(0.92..1.06))).min(Vec3::ONE) };
        Self { name, rgb, translucent }
    }

    pub fn mostly(rng: &mut Rng, odds: f32, name: &'static str, rgb: Vec3) -> Self {
        if rng.chance(odds) { Self { name, rgb, translucent: false } } else { Self::draw(rng) }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Resin {
    pub name: &'static str,
    pub color: Color,
    pub filled: bool,
}

impl Resin {
    pub fn housing(rng: &mut Rng) -> Self {
        let color = Color::draw(rng);
        let names: &[&str] =
            if color.translucent { &["PC", "PP", "PA6"] } else { &["ABS", "ABS", "PC/ABS", "PC", "PP", "PA6 GF30", "PBT GF30"] };
        let name = *rng.choose(names);
        Self { name, color, filled: name.contains("GF") }
    }

    pub fn electrical(rng: &mut Rng) -> Self {
        let color = Color::draw(rng);
        let name = *rng.choose(if color.translucent { &["PC", "PA66"] } else { &["PA66", "PA66 V-0", "PBT GF30", "PC", "PA6 GF30"] });
        Self { name, color, filled: name.contains("GF") }
    }

    pub fn technical(rng: &mut Rng) -> Self {
        let color = Color::mostly(rng, 0.3, "natural", Vec3::new(0.83, 0.82, 0.77));
        let name = *rng.choose(&["POM", "PA6", "PA66 GF30", "PP", "PBT"]);
        Self { name, color, filled: name.contains("GF") }
    }

    pub fn designation(&self) -> String {
        format!("{}, {}", self.name, self.color.name)
    }

    pub fn textured(&self, rng: &mut Rng) -> Material {
        let grain = FinishLayer { bump: rng.range(&(0.05..0.14)), ..FinishLayer::new(Mask::Noise, rng.log_range(&(0.0001..0.0003))) };
        let roughness = rng.range(&(0.5..0.72));
        self.base(rng, roughness).with_finish(grain)
    }

    pub fn polished(&self, rng: &mut Rng) -> Material {
        let r = rng.range(&(0.2..0.4));
        let flow = FinishLayer {
            roughness: Some(r * 1.6),
            threshold: 0.45,
            softness: 0.3,
            ..FinishLayer::new(Mask::Noise, rng.log_range(&(0.004..0.02))).strength(0.5)
        };
        self.base(rng, r).with_finish(flow)
    }

    fn base(&self, rng: &mut Rng, roughness: f32) -> Material {
        let c = self.color.rgb;
        if self.color.translucent {
            let tint = c * rng.range(&(0.9..1.0));
            return Material::glass(1.55).absorption(tint, rng.range(&(0.005..0.03))).roughness(0.35 * roughness + 0.1);
        }
        let m = Material::plastic(c, roughness);
        if self.filled {
            m.roughness((roughness + 0.1).min(0.8)).with_finish(FinishLayer {
                roughness: Some(0.85),
                threshold: 0.35,
                softness: 0.3,
                ..FinishLayer::new(Mask::Noise, 0.0008)
            })
        } else {
            m
        }
    }
}

pub fn cell_for(size: f32, wall: f32) -> f32 {
    (wall / 2.3).min(size / 120.0).clamp(0.2 * MM, 1.0 * MM)
}

const TRIANGLE_BUDGET: usize = 160_000;
const TRIANGLE_LIMIT: usize = 280_000;

pub fn mesh(sdf: &Sdf, size: f32, wall: f32) -> Shape {
    let mut cell = cell_for(size, wall);
    let mut shape = Mesher { cell, tolerance: 0.15 }.mesh(sdf);
    if shape.triangle_count() > TRIANGLE_BUDGET && 1.33 * cell <= 0.5 * wall {
        cell *= 1.33;
        shape = Mesher { cell, tolerance: 0.15 }.mesh(sdf);
    }
    while shape.triangle_count() > TRIANGLE_LIMIT && cell < wall {
        cell *= 1.2;
        shape = Mesher { cell, tolerance: 0.15 }.mesh(sdf);
    }
    shape
}

pub fn split(shape: &Shape, inner: impl Fn(Vec3) -> bool) -> (Shape, Shape) {
    split_by(shape, |center, _| inner(center))
}

pub fn split_by(shape: &Shape, inner: impl Fn(Vec3, Vec3) -> bool) -> (Shape, Shape) {
    let mut out = [Shape::new(), Shape::new()];
    let mut index = vec![[u32::MAX; 2]; shape.positions.len()];
    for t in shape.indices.as_chunks::<3>().0 {
        let [a, b, c] = t.map(|i| shape.positions[i as usize]);
        let side = inner((a + b + c) / 3.0, (b - a).cross(c - a).normalize_or_zero()) as usize;
        let ids = t.map(|i| {
            let slot = &mut index[i as usize][side];
            if *slot == u32::MAX {
                *slot = out[side].vertex(shape.positions[i as usize], shape.uvs[i as usize]);
            }
            *slot
        });
        out[side].triangle(ids[0], ids[1], ids[2]);
    }
    let [a, b] = out;
    (a, b)
}

pub fn add_split(part: &mut Part, sdf: &Sdf, size: f32, wall: f32, outer: usize, inner: usize, core: impl Fn(Vec3) -> bool) {
    let (cavity_side, core_side) = split(&mesh(sdf, size, wall), core);
    part.add(outer, &cavity_side);
    part.add(inner, &core_side);
}

pub fn ejector_mark(at: Vec3, normal: Vec3, d: f32, depth: f32) -> Sdf {
    let n = normal.normalize();
    Sdf::cylinder(at - n * depth, at + n * (0.5 * d), 0.5 * d)
}

pub fn gate_vestige(at: Vec3, normal: Vec3, d: f32, proud: f32) -> Shape {
    let nub = cylinder(0.5 * d, -MM, proud, 0.0, 16).deform(|p| Vec3::new(p.x, p.y.min(proud - 0.3 * p.x.max(0.0)), p.z));
    nub.transformed(along(at, normal))
}

pub fn date_stamp(at: Vec3, normal: Vec3, d: f32, angle: f32, proud: f32) -> Shape {
    let r = 0.5 * d;
    let mut s = tube(0.8 * r, r, -0.5 * MM, proud, 0.0, 48);
    let w = 0.12 * r;
    let arrow = [
        Vec2::new(-w, -0.45 * r),
        Vec2::new(w, -0.45 * r),
        Vec2::new(w, 0.3 * r),
        Vec2::new(2.2 * w, 0.3 * r),
        Vec2::new(0.0, 0.62 * r),
        Vec2::new(-2.2 * w, 0.3 * r),
        Vec2::new(-w, 0.3 * r),
    ];
    let up = LAY_FLAT;
    s.append(&prism(&arrow, &[], -0.5 * MM, proud, 0.0).transformed(Affine3A::from_rotation_y(angle) * up));
    for k in 0..12 {
        let a = std::f32::consts::TAU * k as f32 / 12.0;
        s.append(&cylinder(0.05 * r, -0.5 * MM, proud, 0.0, 8).transformed(Affine3A::from_translation(Vec3::new(
            0.68 * r * a.cos(),
            0.0,
            0.68 * r * a.sin(),
        ))));
    }
    s.transformed(along(at, normal))
}
