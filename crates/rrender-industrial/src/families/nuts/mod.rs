mod hex;
mod insert;
mod shaped;

pub use super::screws::Coating;
pub use hex::{AllMetalLockNut, CapNut, CastleNut, ClampingNut, CouplingNut, FlangeNut, HexNut, JamNut, NylonLockNut, WeldNut};
pub use insert::{CageNut, ClinchNut, RivetNut, RivetNutBody, RivetNutHead};
pub use shaped::{EYE_NUT_SIZES, EyeNutSize, KnurledNut, LiftingEyeNut, SlottedRoundNut, SquareNut, TSlotNut, WingNut};

use std::f32::consts::TAU;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use crate::detail::Detail;
use crate::hull::{self, Hull};
use crate::mesh::{LAY_FLAT, Shape, area2, circle, grid, helical, offset, polygon_radius, radial, segments_for, triangulate};
use crate::{Kind, metric};

pub const KINDS: &[Kind] = &[
    Kind {
        name: "hex_nut",
        description: "Hex nut (ISO 4032 / 8673, DIN 934), chamfered both faces or with a washer face",
        generate: hex::hex_nut,
    },
    Kind { name: "jam_nut", description: "Thin hex nut, jam nut (ISO 4035 / 8675, DIN 439)", generate: hex::jam_nut },
    Kind {
        name: "nylon_lock_nut",
        description: "Nylon-insert lock nut (ISO 7040 / DIN 982, thin ISO 10511 / DIN 985): a nylon ring in a crimped collar",
        generate: hex::nylon_lock_nut,
    },
    Kind {
        name: "all_metal_lock_nut",
        description: "All-metal prevailing torque nut (ISO 7042 / DIN 980 V): a conical top pressed in at three places",
        generate: hex::all_metal_lock_nut,
    },
    Kind { name: "flange_nut", description: "Hex flange nut (ISO 4161, EN 1661 / DIN 6923), serrated or plain", generate: hex::flange_nut },
    Kind {
        name: "castle_nut",
        description: "Hex castle nut (DIN 935, thin DIN 979): six slots for a split pin",
        generate: hex::castle_nut,
    },
    Kind { name: "cap_nut", description: "Domed cap (acorn) nut (DIN 1587), blind tapped", generate: hex::cap_nut },
    Kind { name: "coupling_nut", description: "Hex coupling nut, three diameters long (DIN 6334)", generate: hex::coupling_nut },
    Kind {
        name: "weld_nut",
        description: "Weld nut: hex with a pilot and three projections (DIN 929) or square with four (DIN 928)",
        generate: hex::weld_nut,
    },
    Kind {
        name: "clamping_nut",
        description: "Clamping nut: hex nut 1.5 d with collar (DIN 6331) or without (DIN 6330)",
        generate: hex::clamping_nut,
    },
    Kind { name: "wing_nut", description: "Wing nut, rounded wings (DIN 315)", generate: shaped::wing_nut },
    Kind { name: "square_nut", description: "Square nut, chamfered (DIN 557) or thin (DIN 562)", generate: shaped::square_nut },
    Kind {
        name: "knurled_nut",
        description: "Knurled thumb nut with a collar, high (DIN 466) or flat (DIN 467)",
        generate: shaped::knurled_nut,
    },
    Kind { name: "t_slot_nut", description: "T-slot nut for machine tables (DIN 508)", generate: shaped::t_slot_nut },
    Kind { name: "lifting_eye_nut", description: "Lifting eye nut (DIN 582)", generate: shaped::lifting_eye_nut },
    Kind {
        name: "slotted_round_nut",
        description: "Slotted round nut, bearing lock nut (DIN 981, KM series), fine thread",
        generate: shaped::slotted_round_nut,
    },
    Kind {
        name: "rivet_nut",
        description: "Blind rivet nut: flat, countersunk or small head, round, knurled or hex body, open or closed end",
        generate: insert::rivet_nut,
    },
    Kind {
        name: "clinch_nut",
        description: "Self-clinching nut for sheet metal: serrated head, undercut shank",
        generate: insert::clinch_nut,
    },
    Kind {
        name: "cage_nut",
        description: "Cage nut for 9.5 mm square holes (19-inch racks): a square nut in a spring cage, M4–M6, 10-32, 12-24",
        generate: insert::cage_nut,
    },
];

pub const CHAMFER_CREASE: f32 = 25.0;

pub fn sectioned(segments: u32, closed: bool, section: impl Fn(f32) -> Vec<Vec2>) -> Shape {
    let table: Vec<Vec<Vec2>> = (0..segments).map(|j| section(TAU * j as f32 / segments as f32)).collect();
    let rings = table[0].len();
    debug_assert!(table.iter().all(|s| s.len() == rings), "sections differ in length");
    radial(rings, segments, closed, |theta, i| table[(theta / TAU * segments as f32).round() as usize % segments as usize][i])
}

pub fn tapped(detail: Detail, d: f32, pitch: f32, y0: f32, y1: f32, segments: u32, shape: impl Fn(f32, f32) -> f32) -> Shape {
    let major = 0.5 * d;
    let minor = major - metric::internal_depth(pitch.abs());
    let rows = if detail.coarse() { 3 } else { 10 };
    helical(pitch, y0, y1, rows, segments, true, |phase, y| shape(major + minor - metric::profile(phase, minor, major), y))
}

pub fn chord(radius: f32, segments: u32, theta: f32) -> f32 {
    polygon_radius(segments, radius * (std::f32::consts::PI / segments as f32).cos(), 0.0, theta)
}

pub fn bore_columns(body: u32, d: f32) -> u32 {
    let want = (segments_for(0.5 * d) * 2) as f32 * 0.75;
    let most = ((body as f32 / want).floor() as u32).max(1);
    (1..=most).rev().find(|&k| body.is_multiple_of(k)).map_or(body, |k| body / k)
}

pub fn countersink(r: f32, y: f32, (y0, r0): (f32, f32), (y1, r1): (f32, f32)) -> f32 {
    r.max(r0 - (y - y0)).max(r1 - (y1 - y))
}

pub fn block(outline: &[Vec2], bore: f32, segments: u32, y0: f32, y1: f32, chamfer: f32) -> Shape {
    let mut outer = outline.to_vec();
    if area2(&outer) < 0.0 {
        outer.reverse();
    }
    let c = chamfer.clamp(0.0, 0.45 * (y1 - y0));
    let face = if c > 0.0 { offset(&outer, -c) } else { outer.clone() };
    let rings = if c > 0.0 { vec![(&face, y0), (&outer, y0 + c), (&outer, y1 - c), (&face, y1)] } else { vec![(&outer, y0), (&outer, y1)] };
    let rows: Vec<Vec<Vec3>> = rings.iter().map(|(l, z)| l.iter().map(|p| p.extend(*z)).collect()).collect();
    let mut s = grid(&rows, true).flipped();
    let mut hole = circle(bore, segments);
    hole.reverse();
    let (points, tris) = triangulate(&face, &[hole]);
    for (z, up) in [(y1, true), (y0, false)] {
        s.face(points.iter().map(|p| (p.extend(z), *p)), &tris, up);
    }
    s.transformed(LAY_FLAT)
}

#[derive(Clone, Copy, Debug)]
pub enum Edge {
    Cone(f32, f32),
    Break(f32),
}

impl Edge {
    fn at(self, side: f32) -> (f32, f32) {
        match self {
            Edge::Cone(r, slope) => (r.min(side), (side - r).max(0.0) * slope),
            Edge::Break(e) => (side - e, e),
        }
    }
}

pub fn side(side: f32, y0: f32, y1: f32, bottom: Edge, top: Edge) -> [Vec2; 4] {
    let (r0, h0) = bottom.at(side);
    let (r1, h1) = top.at(side);
    let h0 = h0.min(0.49 * (y1 - y0));
    let h1 = h1.min(0.49 * (y1 - y0));
    [Vec2::new(r0, y0), Vec2::new(side, y0 + h0), Vec2::new(side, y1 - h1), Vec2::new(r1, y1)]
}

pub fn polygon_segments(n: u32, corner: f32) -> u32 {
    let step = 2 * n;
    (segments_for(corner) * 3 / 2).div_ceil(step).max(4) * step
}

pub fn polygon_ring(n: u32, corner: f32, phase: f32, bore: f32, y0: f32, y1: f32) -> Vec<Hull> {
    let inner = bore / (TAU / (2.0 * n as f32)).cos();
    (0..n)
        .map(|k| {
            let (a0, a1) = (phase + TAU * k as f32 / n as f32, phase + TAU * (k + 1) as f32 / n as f32);
            let at = |r: f32, a: f32, y: f32| Vec3::new(r * a.cos(), y, -r * a.sin());
            [y0, y1].into_iter().flat_map(|y| [at(corner, a0, y), at(corner, a1, y), at(inner, a0, y), at(inner, a1, y)]).collect()
        })
        .collect()
}

pub fn symmetric(n: u32, flip: bool, m: f32) -> Symmetry {
    let s = if flip { Symmetry::dihedral(Vec3::Y, n, Vec3::X) } else { Symmetry::cyclic(Vec3::Y, n) };
    s.transformed(Affine3A::from_translation(Vec3::new(0.0, 0.5 * m, 0.0)))
}

pub fn thread_name(size: &metric::Metric, pitch: f32) -> String {
    if pitch == size.pitch { size.name().to_string() } else { format!("{}×{pitch}", size.name()) }
}

fn by_d<T: Copy, const N: usize>(table: &[T; N], d: f32, first: impl Fn(&T) -> f32, standard: &str) -> T {
    *table.iter().find(|r| first(r) == d).unwrap_or_else(|| {
        let sizes: Vec<String> = table.iter().map(|r| format!("{}", first(r))).collect();
        panic!("{standard} has no size {d}; it has {}", sizes.join(", "))
    })
}

pub fn property_class(rng: &mut Rng, finish: &str, classes: &[&'static str]) -> &'static str {
    if finish.starts_with("stainless") { "A2-70" } else { rng.choose(classes) }
}

pub fn hex_radius(s: f32, theta: f32) -> f32 {
    polygon_radius(6, 0.5 * s, 0.0, theta)
}

pub fn frame(half: Vec2, bore: f32, y0: f32, y1: f32) -> [Hull; 4] {
    let b = bore.min(0.9 * half.min_element());
    [
        hull::cuboid(Vec3::new(-half.x, y0, -half.y), Vec3::new(-b, y1, half.y)),
        hull::cuboid(Vec3::new(b, y0, -half.y), Vec3::new(half.x, y1, half.y)),
        hull::cuboid(Vec3::new(-b, y0, b), Vec3::new(b, y1, half.y)),
        hull::cuboid(Vec3::new(-b, y0, -half.y), Vec3::new(b, y1, -b)),
    ]
}
