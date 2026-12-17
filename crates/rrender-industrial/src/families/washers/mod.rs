mod lock;

pub use super::screws::Coating;
use super::screws::pan_head;
pub use lock::{SpringWasher, Teeth, ToothLockWasher, WedgeLockWasher};

use std::f32::consts::TAU;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use crate::finish::{self, Grain};
use crate::hull::Hull;
use crate::mesh::{Corner, Shape, arc, plate, revolve_closed, rounded, segments_for, sweep};
use crate::metric::MM;
use crate::metric::{self, Metric};
use crate::{Kind, Part, hull};

pub const KINDS: &[Kind] = &[
    Kind { name: "plain_washer", description: "Plain washer, normal series (ISO 7089, or ISO 7090 chamfered)", generate: plain_washer },
    Kind { name: "small_washer", description: "Plain washer, small series for cap screws (ISO 7092 / DIN 433)", generate: small_washer },
    Kind { name: "large_washer", description: "Plain washer, large series (ISO 7093 / DIN 9021)", generate: large_washer },
    Kind {
        name: "spring_washer",
        description: "Spring lock washer, a split helical ring (DIN 127 A tanged, B flat ends)",
        generate: lock::spring_washer,
    },
    Kind {
        name: "tooth_lock_washer",
        description: "Toothed (DIN 6797) and serrated (DIN 6798) lock washers: external, internal, countersunk",
        generate: lock::tooth_lock_washer,
    },
    Kind {
        name: "wedge_lock_washer",
        description: "Wedge-locking washer pair: cams inside, radial serrations outside",
        generate: lock::wedge_lock_washer,
    },
    Kind {
        name: "tab_washer",
        description: "Bearing lock washer with an inner tang and outer tabs (DIN 5406, MB series)",
        generate: tab_washer,
    },
    Kind { name: "shim_ring", description: "Shim ring, precision-blanked (DIN 988)", generate: shim_ring },
    Kind {
        name: "cup_washer",
        description: "Nylon cup or flat rim washer under pan heads: M3–M8, rack threads M5, M6, 10-32, 12-24",
        generate: cup_washer,
    },
];

fn washer_coating(rng: &mut Rng) -> Coating {
    match rng.below(20) {
        0 | 1 => Coating::Polyamide,
        2 => Coating::Brass,
        3 => Coating::Aluminium,
        4 => Coating::Copper,
        _ => Coating::sample_fastener(rng),
    }
}

fn punched_ring(inner: f32, outer: f32, h: f32, chamfer: Option<f32>) -> Shape {
    let round = Corner::Fillet(0.18 * h);
    let burr = Corner::Chamfer(0.04 * h);
    let pts = match chamfer {
        Some(c) => {
            let run = c / 30f32.to_radians().tan();
            vec![
                (Vec2::new(inner, 0.0), burr),
                (Vec2::new(outer, 0.0), burr),
                (Vec2::new(outer, h - c), Corner::Fillet(0.1 * h)),
                (Vec2::new(outer - run, h), Corner::Fillet(0.1 * h)),
                (Vec2::new(inner, h), round),
            ]
        }
        None => {
            vec![(Vec2::new(inner, 0.0), burr), (Vec2::new(outer, 0.0), burr), (Vec2::new(outer, h), round), (Vec2::new(inner, h), round)]
        }
    };
    let (points, corners): (Vec<Vec2>, Vec<Corner>) = pts.into_iter().unzip();
    revolve_closed(&rounded(&points, &corners, true), segments_for(outer))
}

fn ring_symmetry(h: f32, flip: bool) -> Symmetry {
    if flip {
        Symmetry::revolution_flip(Vec3::Y, Vec3::X).transformed(Affine3A::from_translation(Vec3::new(0.0, 0.5 * h, 0.0)))
    } else {
        Symmetry::revolution(Vec3::Y)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Series {
    Normal,
    Small,
    Large,
}

const SMALL: [(f32, f32, f32, f32); 12] = [
    (3.0, 3.2, 6.0, 0.5),
    (4.0, 4.3, 8.0, 0.5),
    (5.0, 5.3, 9.0, 1.0),
    (6.0, 6.4, 11.0, 1.6),
    (8.0, 8.4, 15.0, 1.6),
    (10.0, 10.5, 18.0, 1.6),
    (12.0, 13.0, 20.0, 2.0),
    (14.0, 15.0, 24.0, 2.5),
    (16.0, 17.0, 28.0, 2.5),
    (20.0, 21.0, 34.0, 3.0),
    (24.0, 25.0, 39.0, 4.0),
    (30.0, 31.0, 50.0, 4.0),
];

const LARGE: [(f32, f32, f32, f32); 12] = [
    (3.0, 3.2, 9.0, 0.8),
    (4.0, 4.3, 12.0, 1.0),
    (5.0, 5.3, 15.0, 1.2),
    (6.0, 6.4, 18.0, 1.6),
    (8.0, 8.4, 24.0, 2.0),
    (10.0, 10.5, 30.0, 2.5),
    (12.0, 13.0, 37.0, 3.0),
    (14.0, 15.0, 44.0, 3.0),
    (16.0, 17.0, 50.0, 3.0),
    (20.0, 22.0, 60.0, 4.0),
    (24.0, 26.0, 72.0, 5.0),
    (30.0, 33.0, 92.0, 6.0),
];

fn by_d<const N: usize>(table: &[(f32, f32, f32, f32); N], d: f32, standard: &str) -> (f32, f32, f32) {
    let &(_, a, b, c) = table.iter().find(|r| r.0 == d).unwrap_or_else(|| panic!("{standard} has no size for M{d}"));
    (a, b, c)
}

impl Series {
    fn dims(self, size: &Metric) -> (f32, f32, f32) {
        match self {
            Series::Normal => (size.washer_inner, size.washer_outer, size.washer_thickness),
            Series::Small => by_d(&SMALL, size.d, "ISO 7092"),
            Series::Large => by_d(&LARGE, size.d, "ISO 7093"),
        }
    }
}

#[derive(Clone, Debug)]
pub struct PlainWasher {
    pub series: Series,
    pub size: &'static Metric,
    pub thickness: f32,
    pub chamfered: bool,
    pub coating: Coating,
}

impl PlainWasher {
    pub fn new(series: Series, size: &'static Metric, coating: Coating) -> Self {
        Self { series, size, thickness: series.dims(size).2, chamfered: false, coating }
    }

    pub fn sample(series: Series, rng: &mut Rng) -> Self {
        let size = metric::sample_size(rng, 3.0, 30.0);
        let chamfered = series == Series::Normal && size.d >= 5.0 && rng.chance(0.3);
        let thickness = series.dims(size).2 * rng.range(&(0.92..1.05));
        Self { series, size, thickness, chamfered, coating: washer_coating(rng) }
    }

    pub fn thickness(&self) -> f32 {
        self.thickness * MM
    }

    pub fn diameters(&self) -> (f32, f32) {
        let (d1, d2, _) = self.series.dims(self.size);
        (d1 * MM, d2 * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let &Self { series, size, chamfered, coating, .. } = self;
        let (kind, standard) = match series {
            Series::Normal if chamfered => ("plain_washer", "ISO 7090"),
            Series::Normal => ("plain_washer", *rng.choose(&["ISO 7089", "ISO 7089", "DIN 125-A"])),
            Series::Small => ("small_washer", *rng.choose(&["ISO 7092", "DIN 433"])),
            Series::Large => ("large_washer", *rng.choose(&["ISO 7093-1", "DIN 9021"])),
        };
        let finish = coating.name();
        let hardness = if coating.non_ferrous() { "" } else { " 200 HV" };
        let mut part = Part::new(kind, format!("{standard} {}{hardness}, {finish}", size.d));
        let slot = part.material(coating.material(rng, Grain::None));
        let (d1, d2, _) = series.dims(size);
        let inner = 0.5 * d1 * MM * rng.range(&(1.0..1.02));
        let outer = 0.5 * d2 * MM * rng.range(&(0.99..1.01));
        let h = self.thickness();
        let c = chamfered.then(|| rng.range(&(0.25..0.5)) * h);
        part.add(slot, &punched_ring(inner, outer, h, c));
        part.hulls(hull::ring(inner, outer, 0.0, h, 8));
        part.symmetry(ring_symmetry(h, c.is_none()));
        part
    }
}

fn plain_washer(rng: &mut Rng) -> Part {
    PlainWasher::sample(Series::Normal, rng).build(rng)
}

fn small_washer(rng: &mut Rng) -> Part {
    PlainWasher::sample(Series::Small, rng).build(rng)
}

fn large_washer(rng: &mut Rng) -> Part {
    PlainWasher::sample(Series::Large, rng).build(rng)
}

fn shim_ring(rng: &mut Rng) -> Part {
    ShimRing::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct ShimRing {
    pub bore: f32,
    pub outer: f32,
    pub thickness: f32,
    pub coating: Coating,
}

impl ShimRing {
    pub fn sample(rng: &mut Rng) -> Self {
        let (bore, outer) = SHIMS[rng.below(SHIMS.len())];
        let thickness = *rng.choose(&SHIM_THICKNESS);
        let coating = if rng.chance(0.7) { Coating::Ground } else { Coating::Stainless };
        Self { bore, outer, thickness, coating }
    }

    pub fn for_bore(bore: f32, thickness: f32, coating: Coating) -> Self {
        let &(bore, outer) = SHIMS.iter().find(|s| s.0 == bore).unwrap_or_else(|| panic!("DIN 988 has no ring for a {bore} mm shaft"));
        Self { bore, outer, thickness, coating }
    }

    pub fn thickness(&self) -> f32 {
        self.thickness * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let &Self { bore: d1, outer: d2, thickness: h_mm, coating } = self;
        let finish = if coating == Coating::Ground { "spring steel" } else { coating.name() };
        let mut part = Part::new("shim_ring", format!("DIN 988 {d1}×{d2}×{h_mm}, {finish}"));
        let slot = part.material(coating.material(rng, Grain::U));
        let (inner, outer, h) = (0.5 * d1 * MM, 0.5 * d2 * MM, h_mm * MM);
        let e = Corner::Chamfer((0.05 * h).min(0.05 * MM));
        let pts = [Vec2::new(inner, 0.0), Vec2::new(outer, 0.0), Vec2::new(outer, h), Vec2::new(inner, h)];
        part.add(slot, &revolve_closed(&rounded(&pts, &[e; 4], true), segments_for(outer)));
        part.hulls(hull::ring(inner, outer, 0.0, h, 8));
        part.symmetry(ring_symmetry(h, true));
        part
    }
}

const SHIM_THICKNESS: [f32; 13] = [0.1, 0.15, 0.2, 0.3, 0.5, 0.5, 1.0, 1.0, 1.1, 1.2, 1.5, 2.0, 2.0];

const SHIMS: [(f32, f32); 26] = [
    (4.0, 8.0),
    (5.0, 10.0),
    (6.0, 12.0),
    (8.0, 14.0),
    (10.0, 16.0),
    (12.0, 18.0),
    (13.0, 19.0),
    (14.0, 20.0),
    (15.0, 21.0),
    (16.0, 22.0),
    (17.0, 24.0),
    (18.0, 25.0),
    (20.0, 28.0),
    (22.0, 32.0),
    (25.0, 35.0),
    (28.0, 40.0),
    (30.0, 42.0),
    (32.0, 45.0),
    (35.0, 45.0),
    (40.0, 50.0),
    (45.0, 55.0),
    (50.0, 62.0),
    (55.0, 68.0),
    (60.0, 75.0),
    (63.0, 80.0),
    (70.0, 90.0),
];

#[derive(Clone, Debug)]
pub struct CupWasher {
    pub size: &'static Metric,
    pub cup: bool,
    pub color: Vec3,
}

impl CupWasher {
    pub fn sample(rng: &mut Rng) -> Self {
        let sizes = [3.0, 4.0, 5.0, 6.0, 6.0, 8.0].map(Metric::of);
        let size = if rng.chance(0.3) { Metric::unified(rng.choose(&["10-32", "10-32", "12-24", "6-32"])) } else { *rng.choose(&sizes) };
        Self::of(size, rng)
    }

    pub fn of(size: &'static Metric, rng: &mut Rng) -> Self {
        let color = *rng.choose(&[Vec3::splat(0.02), Vec3::splat(0.02), Vec3::new(0.85, 0.85, 0.82), Vec3::splat(0.3)]);
        Self { size, cup: rng.chance(0.6), color }
    }

    fn head(&self) -> (f32, f32) {
        let (dk, k, ..) = pan_head(self.size.d);
        (dk * MM, k * MM)
    }

    pub fn outside(&self) -> f32 {
        self.head().0 + 3.0 * MM
    }

    pub fn seat(&self) -> f32 {
        if self.cup { 0.8 * MM } else { 1.0 * MM }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mut part = Part::new(
            "cup_washer",
            format!("{} washer for {} pan heads, nylon", if self.cup { "Cup" } else { "Flat rim" }, self.size.name()),
        );
        let slot = part.material(finish::molded(rng, self.color));
        let (head_d, head_k) = self.head();
        let r_in = 0.5 * self.size.d * MM + 0.3 * MM;
        let r_out = 0.5 * self.outside();
        let seat = self.seat();
        let section = if self.cup {
            let r_cup = 0.5 * head_d + 0.3 * MM;
            let h = seat + 0.45 * head_k;
            rounded(
                &[
                    Vec2::new(r_in, 0.0),
                    Vec2::new(r_out, 0.0),
                    Vec2::new(r_out, 0.7 * h),
                    Vec2::new(r_cup + 0.4 * MM, h),
                    Vec2::new(r_cup, h),
                    Vec2::new(r_cup, seat),
                    Vec2::new(r_in, seat),
                ],
                &[
                    Corner::Sharp,
                    Corner::Fillet(0.3 * MM),
                    Corner::Fillet(0.5 * MM),
                    Corner::Fillet(0.2 * MM),
                    Corner::Sharp,
                    Corner::Fillet(0.2 * MM),
                ],
                true,
            )
        } else {
            let rim = r_out - 1.0 * MM;
            rounded(
                &[
                    Vec2::new(r_in, 0.0),
                    Vec2::new(r_out, 0.0),
                    Vec2::new(r_out, seat + 0.5 * MM),
                    Vec2::new(rim, seat + 0.5 * MM),
                    Vec2::new(rim - 0.4 * MM, seat),
                    Vec2::new(r_in, seat),
                ],
                &[Corner::Sharp, Corner::Fillet(0.3 * MM), Corner::Fillet(0.2 * MM), Corner::Sharp, Corner::Sharp, Corner::Sharp],
                true,
            )
        };
        let top = section.iter().map(|p| p.y).fold(0.0, f32::max);
        part.add(slot, &revolve_closed(&section, 32));
        part.hulls(hull::ring(r_in, r_out, 0.0, top, 6));
        part.symmetry(Symmetry::revolution(Vec3::Y));
        part
    }
}

fn cup_washer(rng: &mut Rng) -> Part {
    CupWasher::sample(rng).build(rng)
}

fn tab_washer(rng: &mut Rng) -> Part {
    TabWasher::sample(rng).build(rng)
}

type MbRow = (u32, f32, f32, f32, f32, f32, f32);
const MB: [MbRow; 11] = [
    (0, 10.0, 21.0, 8.5, 3.0, 1.0, 3.0),
    (1, 12.0, 25.0, 10.5, 3.0, 1.0, 3.0),
    (2, 15.0, 28.0, 13.5, 4.0, 1.0, 4.0),
    (3, 17.0, 32.0, 15.5, 4.0, 1.0, 4.0),
    (4, 20.0, 36.0, 18.5, 4.0, 1.0, 4.0),
    (5, 25.0, 42.0, 23.0, 5.0, 1.25, 5.0),
    (6, 30.0, 49.0, 27.5, 5.0, 1.25, 5.0),
    (7, 35.0, 57.0, 32.5, 6.0, 1.25, 5.0),
    (8, 40.0, 62.0, 37.5, 6.0, 1.25, 6.0),
    (9, 45.0, 69.0, 42.5, 6.0, 1.25, 6.0),
    (10, 50.0, 74.0, 47.5, 6.0, 1.25, 6.0),
];

#[derive(Clone, Debug)]
pub struct TabWasher {
    pub mb: u32,
    pub bent: bool,
    pub coating: Coating,
}

impl TabWasher {
    pub fn sample(rng: &mut Rng) -> Self {
        let mb = MB[rng.below(MB.len())].0;
        let bent = rng.chance(0.3);
        let coating = match rng.below(10) {
            0..=5 => Coating::Plain,
            6 | 7 => Coating::Zinc,
            _ => Coating::Stainless,
        };
        Self { mb, bent, coating }
    }

    pub fn for_bore(d: f32, coating: Coating) -> Self {
        let mb = MB.iter().find(|r| r.1 == d).unwrap_or_else(|| panic!("DIN 5406 has no washer for a {d} mm thread")).0;
        Self { mb, bent: false, coating }
    }

    fn dims(&self) -> MbRow {
        *MB.get(self.mb as usize).unwrap_or_else(|| panic!("DIN 5406 runs from MB0 to MB10, not MB{}", self.mb))
    }

    pub fn thickness(&self) -> f32 {
        self.dims().5 * MM
    }

    pub fn diameters(&self) -> (f32, f32) {
        let (_, d1, d2, ..) = self.dims();
        (d1 * MM, d2 * MM)
    }

    pub fn tang_width(&self) -> f32 {
        self.dims().4 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        tab(self, rng)
    }
}

fn tab(spec: &TabWasher, rng: &mut Rng) -> Part {
    let &TabWasher { bent, coating, .. } = spec;
    let (mb, d1, d2, across, tang_mm, s_mm, tab_mm) = spec.dims();
    let finish = coating.name();
    let mut part = Part::new("tab_washer", format!("DIN 5406 MB{mb}{}, {finish}", if bent { " (tab bent)" } else { "" }));
    let steel = part.material(coating.material(rng, Grain::None));

    let (r_in, r_out, s) = (0.5 * d1 * MM, 0.5 * d2 * MM * rng.range(&(0.99..1.0)), s_mm * MM);
    let tang_tip = (across - 0.5 * d1) * MM;
    let (tang, tab) = (tang_mm * MM, tab_mm * MM * rng.range(&(0.95..1.0)));
    let root = r_in + (r_out - r_in) * rng.range(&(0.48..0.55));
    let count = (TAU * r_out / (tab * rng.range(&(2.0..2.4)))).round() as u32;
    let centered = rng.chance(0.5);
    let at = |k: u32| TAU * (k as f32 + if centered { 0.0 } else { 0.5 }) / count as f32;
    let bent_tab = bent.then(|| rng.below(count as usize) as u32);
    let mut outline = Vec::new();
    let mut corners = Vec::new();
    let half = 0.5 * tab;
    for k in 0..count {
        let a = at(k);
        let (u, v) = (Vec2::from_angle(a), Vec2::from_angle(a + 0.5 * std::f32::consts::PI));
        let along = |r: f32| (r * r - half * half).sqrt();
        let gap = (half / root).asin();
        if bent_tab == Some(k) {
            outline.extend(arc(Vec2::ZERO, root, a - gap, a + gap, 4));
            corners.extend([Corner::Sharp; 5]);
        } else {
            outline.extend([
                u * along(root) - v * half,
                u * along(r_out) - v * half,
                u * along(r_out) + v * half,
                u * along(root) + v * half,
            ]);
            corners.extend([Corner::Fillet(0.15 * tab), Corner::Fillet(0.2 * tab), Corner::Fillet(0.2 * tab), Corner::Fillet(0.15 * tab)]);
        }
        let (from, to) = (a + gap, a + TAU / count as f32 - gap);
        let steps = (((to - from) / TAU * 96.0).ceil() as u32).max(2);
        let pts = arc(Vec2::ZERO, root, from, to, steps);
        let inner = &pts[1..pts.len() - 1];
        corners.extend(std::iter::repeat_n(Corner::Sharp, inner.len()));
        outline.extend_from_slice(inner);
    }
    let tang_half = 0.5 * tang;
    let edge = (tang_half / r_in).asin();
    let mut hole: Vec<Vec2> = arc(Vec2::ZERO, r_in, edge, TAU - edge, 64);
    let mut hole_corners = vec![Corner::Sharp; hole.len()];
    hole.extend([Vec2::new(tang_tip, -tang_half), Vec2::new(tang_tip, tang_half)]);
    hole_corners.extend([Corner::Fillet(0.2 * tang), Corner::Fillet(0.2 * tang)]);
    let hole = rounded(&hole, &hole_corners, true);
    let outline = rounded(&outline, &corners, true);
    let plate = plate(&outline, &[hole], 0.0, s, 0.1 * s);
    part.add(steel, &plate);
    part.hulls(sector_hulls(&plate.positions, 8));

    if let Some(k) = bent_tab {
        let a = at(k);
        let (radial, across) = (Vec3::new(a.cos(), 0.0, -a.sin()), Vec3::new(-a.sin(), 0.0, -a.cos()));
        let up = 0.35 * tab;
        let path: Vec<Vec3> = rounded(
            &[
                Vec2::new((root * root - half * half).sqrt(), 0.5 * s),
                Vec2::new(root + up, 0.5 * s),
                Vec2::new(root + up, 0.5 * s + (r_out - root)),
            ],
            &[Corner::Sharp, Corner::Fillet(1.2 * s)],
            false,
        )
        .into_iter()
        .map(|q| radial * q.x + Vec3::Y * q.y)
        .collect();
        let t = 0.49 * s;
        let section = [Vec2::new(-half, -t), Vec2::new(half, -t), Vec2::new(half, t), Vec2::new(-half, t)];
        let strip = sweep(&path, &section, false, true, across);
        part.hull(hull::of(&strip));
        part.add(steel, &strip);
    } else {
        part.symmetry(Symmetry::cyclic(Vec3::X, 2).transformed(Affine3A::from_translation(Vec3::new(0.0, 0.5 * s, 0.0))));
    }
    part
}

pub fn sector_hulls(points: &[Vec3], pieces: u32) -> Vec<Hull> {
    const BINS: usize = 6;
    let n = pieces as usize * BINS;
    let mut bins: Vec<Option<[Vec3; 4]>> = vec![None; n];
    for &p in points {
        let a = (-p.z).atan2(p.x).rem_euclid(TAU);
        let k = ((a / TAU * n as f32) as usize).min(n - 1);
        let r = |q: Vec3| q.x * q.x + q.z * q.z;
        bins[k] = Some(match bins[k] {
            None => [p; 4],
            Some([far, near, high, low]) => [
                if r(p) > r(far) { p } else { far },
                if r(p) < r(near) { p } else { near },
                if p.y > high.y { p } else { high },
                if p.y < low.y { p } else { low },
            ],
        });
    }
    (0..pieces as usize)
        .map(|s| (s * BINS..=(s + 1) * BINS).flat_map(|k| bins[k % n].map(|b| b.to_vec()).unwrap_or_default()).collect::<Hull>())
        .filter(|h| h.len() >= 4)
        .collect()
}
