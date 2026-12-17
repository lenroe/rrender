pub mod clamps;
pub mod drivers;
pub mod forging;
pub mod pliers;
pub mod wrenches;

pub use clamps::{BarClamp, BarForm, SpringClamp, SpringForm};
pub use drivers::{DriverHandle, Haft, Hammer, HammerForm, HandleShape, HeadFinish, HeadShape, KnifeForm, Screwdriver, Tip, UtilityKnife};
pub use pliers::{GripKind, Pliers, PliersForm, Scissors, ScissorsForm};
pub use wrenches::{AdjustableStyle, AdjustableWrench, CombinationWrench, SpannerStyle};

use glam::{Vec2, Vec3};
use rrender_model::{Material, Rng};

use crate::Kind;
use crate::families::handling::shapes::loft;
use crate::finish;
use crate::hull::Hull;
use crate::mesh::{self, Shape};

pub const KINDS: &[Kind] = &[
    Kind {
        name: "pliers",
        description: "Pliers after ISO 5746: combination, lineman's, needle-nose, diagonal cutter, slip-joint or groove-joint, forged lap joint with serrated jaws, dipped, two-component or bare handles; jaw on a pivot",
        generate: pliers::pliers,
    },
    Kind {
        name: "scissors",
        description: "Scissors 90–300 mm: kitchen, tailor's, office, safety or embroidery, ground stainless blades on a slotted pivot screw, molded, japanned or gold-plated loops",
        generate: pliers::scissors,
    },
    Kind {
        name: "adjustable_wrench",
        description: "Adjustable wrench 150–375 mm: forged head and recessed handle, jaw on a rack driven by a knurled worm; polished chrome, phosphate, wide-jaw, soft-grip or raw forged",
        generate: wrenches::adjustable_wrench,
    },
    Kind {
        name: "combination_wrench",
        description: "Combination wrench 6–24 mm after DIN 3113: drop-forged 15° open end and 12-point ring, recessed or raised shank panel, stamped size; polished, satin, black or stubby",
        generate: wrenches::combination_wrench,
    },
    Kind {
        name: "spring_clamp",
        description: "Spring clamp 95–235 mm: ribbed or windowed two-component nylon with soft inlays and swivel pads, or dip-coated steel strip; torsion spring on a riveted pivot, jaw on a joint",
        generate: clamps::spring_clamp,
    },
    Kind {
        name: "bar_clamp",
        description: "Bar clamp: F-clamp with serrated bar, screw spindle, swivel pad and wooden or plastic handle, one-handed quick-release clamp with trigger and soft pads, or black-pipe clamp with sliding jaw and T-bar",
        generate: clamps::bar_clamp,
    },
    Kind {
        name: "screwdriver",
        description: "Screwdriver: slotted, cross-recess type H or Z, hexalobular, hex, square or nut-driver tip; fluted acetate, two-component, wooden, stubby or insulated handle; forged bolster and black tips",
        generate: drivers::screwdriver,
    },
    Kind {
        name: "hammer",
        description: "Hammer: claw, framing, ball-peen, cross-peen, club, rubber mallet, dead-blow or soft-face; forged and painted heads; hickory with wedges, fiberglass, steel tube or one-piece with leather or rubber grip",
        generate: drivers::hammer,
    },
    Kind {
        name: "utility_knife",
        description: "Utility knife: snap-off cutter with scored blade, retractable or fixed trapezoid die-cast body, or pressed-steel box cutter; blade on a slider where it retracts",
        generate: drivers::utility_knife,
    },
];

pub fn grip_color(rng: &mut Rng) -> Vec3 {
    *rng.choose(&[
        Vec3::new(0.55, 0.03, 0.02),
        Vec3::new(0.02, 0.1, 0.45),
        Vec3::new(0.75, 0.55, 0.02),
        Vec3::new(0.75, 0.25, 0.02),
        Vec3::splat(0.02),
        Vec3::new(0.05, 0.3, 0.08),
    ])
}

pub fn grip_plastic(rng: &mut Rng, color: Vec3) -> Material {
    if rng.chance(0.5) { Material::plastic(color, rng.range(&(0.2..0.35))).clearcoat(0.4, 0.2) } else { finish::rubber(rng, color) }
}

pub fn flat_bar(path: &[Vec3], half: &[Vec2], power: f32, per: usize) -> (Shape, Vec<Hull>) {
    let shape = loft(path, half, power, Vec3::Y, 16);
    let hulls = (0..path.len() - 1)
        .step_by(per)
        .map(|i| {
            let j = (i + per).min(path.len() - 1);
            loft(&path[i..=j], &half[i..=j], power, Vec3::Y, 8).positions
        })
        .collect();
    (shape, hulls)
}

pub fn slab(outline: &[Vec2], holes: &[Vec<Vec2>], y0: f32, y1: f32, chamfer: f32) -> (Shape, Hull) {
    let shape = mesh::plate_xz(outline, holes, y0, y1, chamfer);
    let hull = outline.iter().flat_map(|p| [Vec3::new(p.x, y0, p.y), Vec3::new(p.x, y1, p.y)]).collect();
    (shape, hull)
}

pub fn mirrored(outline: &[Vec2]) -> Vec<Vec2> {
    outline.iter().rev().map(|p| Vec2::new(p.x, -p.y)).collect()
}
