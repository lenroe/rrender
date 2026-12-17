mod bolts;
mod drive;
pub mod head;
mod hex;
mod machine;
pub mod marking;
mod socket;
mod tapping;

use std::f32::consts::TAU;

use glam::{Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

pub use bolts::{CarriageBolt, EyeBolt, Stud, TSlotBolt, ThreadedRod, t_slot_profile};
pub use drive::{Cross, Drive, hexalobular_outline, star_radius};
pub use head::{Head, hex_head};
pub use hex::{HexBolt, HexFlangeBolt};
pub use machine::{MachineForm, MachineScrew, pan_head};
pub use socket::{ButtonHeadScrew, CapScrew, CountersunkSocketScrew, LowHeadCapScrew, SetPoint, SetScrew, ShoulderScrew};
pub use tapping::{PlasticFormingScrew, SelfTappingScrew, TappingHead, ThreadRollingScrew};

use crate::detail::Detail;
use crate::finish::{self, Grain};
use crate::mesh::{Shape, helical, revolve, segments_for};
use crate::metric::{self, MM, annulus};
use crate::{Kind, hull};

pub const KINDS: &[Kind] = &[
    Kind { name: "hex_bolt", description: "Hex head bolt or screw, partial (ISO 4014) or full thread (ISO 4017)", generate: hex::hex_bolt },
    Kind {
        name: "hex_flange_bolt",
        description: "Hex flange bolt, plain or serrated flange (EN 1665, ISO 4162)",
        generate: hex::hex_flange_bolt,
    },
    Kind {
        name: "socket_cap_screw",
        description: "Hex socket head cap screw (ISO 4762), knurled or plain head",
        generate: socket::socket_cap_screw,
    },
    Kind { name: "low_head_cap_screw", description: "Hex socket cap screw with low head (DIN 7984)", generate: socket::low_head_cap_screw },
    Kind {
        name: "button_head_screw",
        description: "Hex socket button head screw, plain or flanged (ISO 7380-1/-2)",
        generate: socket::button_head_screw,
    },
    Kind {
        name: "countersunk_socket_screw",
        description: "Hex socket countersunk head screw (ISO 10642)",
        generate: socket::countersunk_socket_screw,
    },
    Kind { name: "torx_cap_screw", description: "Hexalobular socket head cap screw (ISO 14579)", generate: socket::torx_cap_screw },
    Kind { name: "torx_pan_screw", description: "Hexalobular socket pan head screw (ISO 14583)", generate: machine::torx_pan_screw },
    Kind {
        name: "cross_pan_screw",
        description: "Cross-recessed pan head screw, type H or Z (ISO 7045)",
        generate: machine::cross_pan_screw,
    },
    Kind {
        name: "cross_countersunk_screw",
        description: "Cross-recessed countersunk screw, type H or Z (ISO 7046)",
        generate: machine::cross_countersunk_screw,
    },
    Kind { name: "slotted_cheese_screw", description: "Slotted cheese head screw (ISO 1207)", generate: machine::slotted_cheese_screw },
    Kind { name: "slotted_pan_screw", description: "Slotted pan head screw (ISO 1580)", generate: machine::slotted_pan_screw },
    Kind {
        name: "set_screw",
        description: "Hex socket set screw, flat, cone, dog or cup point (ISO 4026–4029)",
        generate: socket::set_screw,
    },
    Kind {
        name: "shoulder_screw",
        description: "Hex socket shoulder screw with ground shoulder (ISO 7379)",
        generate: socket::shoulder_screw,
    },
    Kind {
        name: "self_tapping_screw",
        description: "Self-tapping screw, cross pan or countersunk head, pointed or flat end (ISO 7049/7050)",
        generate: tapping::self_tapping_screw,
    },
    Kind {
        name: "thread_rolling_screw",
        description: "Trilobular thread-rolling screw (DIN 7500)",
        generate: tapping::thread_rolling_screw,
    },
    Kind {
        name: "plastic_forming_screw",
        description: "Thread-forming screw for plastics, 30° thread",
        generate: tapping::plastic_forming_screw,
    },
    Kind { name: "carriage_bolt", description: "Cup square neck carriage bolt (DIN 603)", generate: bolts::carriage_bolt },
    Kind { name: "stud", description: "Stud with metal end and nut end (DIN 938/939/835)", generate: bolts::stud },
    Kind { name: "threaded_rod", description: "Threaded rod, cut to length (DIN 976-1)", generate: bolts::threaded_rod },
    Kind { name: "eye_bolt", description: "Forged lifting eye bolt (DIN 580)", generate: bolts::eye_bolt },
    Kind { name: "t_slot_bolt", description: "T-slot bolt (DIN 787) with its square head for DIN 650 slots", generate: bolts::t_slot_bolt },
];

pub fn segments(radius: f32) -> u32 {
    segments_for(radius).div_ceil(12) * 12
}

pub fn angles(n: u32) -> Vec<f32> {
    (0..n).map(|j| TAU * j as f32 / n as f32).collect()
}

pub fn at(theta: f32, p: Vec2) -> Vec3 {
    Vec3::new(p.x * theta.cos(), p.y, -p.x * theta.sin())
}

pub fn skin(angles: &[f32], rings: &[Vec<Vec3>], keep: impl Fn(usize, usize) -> bool) -> Shape {
    let mut s = Shape::new();
    let n = angles.len();
    if rings.len() < 2 || n < 3 {
        return s;
    }
    let reach = rings.iter().flatten().map(|p| Vec2::new(p.x, p.z).length()).fold(0.0, f32::max);
    let mut v = 0.0;
    for (i, ring) in rings.iter().enumerate() {
        if i > 0 {
            v += ring[0].distance(rings[i - 1][0]);
        }
        for j in 0..=n {
            let theta = if j == n { angles[0] + TAU } else { angles[j] };
            s.vertex(ring[j % n], Vec2::new(theta * reach, v));
        }
    }
    let cols = n as u32 + 1;
    for i in 0..rings.len() - 1 {
        for j in 0..n {
            if keep(i, j) {
                let (a, b) = (i as u32 * cols + j as u32, i as u32 * cols + j as u32 + 1);
                s.quad(a, b, b + cols, a + cols);
            }
        }
    }
    s
}

pub fn under_head(r: f32, f: f32, beta: f32) -> Vec<Vec2> {
    let f = f.max(1e-5);
    let center = Vec2::new(r + f, f * (beta.cos() - 1.0) / beta.sin());
    let bottom = center.y - f;
    let mut profile = vec![Vec2::new(0.0, bottom), Vec2::new(0.97 * r, bottom)];
    profile.extend(crate::mesh::arc(center, f, std::f32::consts::PI, std::f32::consts::PI - beta, 4));
    profile
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Form {
    Metric,
    Spaced { minor: f32, angle: f32 },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Point {
    Chamfer,
    Cone { tip: f32, angle: f32 },
    Dog { radius: f32, length: f32 },
    Cup { radius: f32, depth: f32 },
    Sharp { length: f32 },
    Lead { length: f32 },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BodyEnd {
    Disc,
    Chamfer,
    Open,
}

#[derive(Clone, Copy, Debug)]
pub struct Body {
    pub d: f32,
    pub pitch: f32,
    pub form: Form,
    pub top: f32,
    pub thread_top: f32,
    pub tip: f32,
    pub point: Point,
    pub end: BodyEnd,
    pub segments: u32,
    pub detail: Detail,
}

impl Body {
    pub fn metric(d: f32, pitch: f32, length: f32, thread: f32) -> Self {
        Self {
            d,
            pitch,
            form: Form::Metric,
            top: 0.0,
            thread_top: (-length + thread).min(-0.5 * pitch.abs()).max(-length + 2.0 * pitch.abs()),
            tip: -length,
            point: Point::Chamfer,
            end: BodyEnd::Disc,
            segments: segments(0.5 * d),
            detail: Detail::Full,
        }
    }

    pub fn at(self, detail: Detail) -> Self {
        let full = segments(0.5 * self.d);
        Self { detail, segments: if detail.coarse() { (full / 2).max(12) / 12 * 12 } else { full }, ..self }
    }

    pub fn seated(self, top: f32) -> Self {
        Self { top, thread_top: self.thread_top.min(top), ..self }
    }

    fn minor(&self) -> f32 {
        match self.form {
            Form::Metric => metric::external_minor(self.d, self.pitch),
            Form::Spaced { minor, .. } => minor,
        }
    }

    fn rows_per_pitch(&self) -> u32 {
        let turns = (self.top - self.tip) / self.pitch.abs();
        if self.detail.coarse() {
            3
        } else if matches!(self.form, Form::Metric) && turns > 64.0 {
            10
        } else {
            16
        }
    }

    fn chamfer_radius(&self) -> f32 {
        self.minor() - 0.12 * self.pitch.abs()
    }

    pub fn top_radius(&self) -> f32 {
        self.chamfer_radius()
    }

    fn point_radius(&self, y: f32) -> f32 {
        let (major, minor, h) = (0.5 * self.d, self.minor(), y - self.tip);
        let point = match self.point {
            Point::Chamfer => self.chamfer_radius() + h,
            Point::Cone { tip, angle } => tip + h * angle.tan(),
            Point::Dog { radius, length } => radius + (h - length),
            Point::Cup { radius, .. } => radius + h,
            Point::Sharp { length } => major * h / length,
            Point::Lead { length } => (minor + (major - minor) * h / length).min(0.92 * minor + h),
        };
        match self.end {
            BodyEnd::Disc => point,
            BodyEnd::Chamfer | BodyEnd::Open => point.min(self.chamfer_radius() + (self.top - y)),
        }
    }

    fn profile(&self, phase: f32) -> f32 {
        let major = 0.5 * self.d;
        match self.form {
            Form::Metric => metric::profile(phase, self.minor(), major),
            Form::Spaced { minor, angle } => spaced_profile(phase, minor, major, self.pitch.abs(), angle),
        }
    }

    pub fn shape(&self) -> Shape {
        let (major, p, n) = (0.5 * self.d, self.pitch.abs(), self.segments);
        let start = match self.point {
            Point::Dog { length, .. } => self.tip + length,
            _ => self.tip,
        };
        let run_out = 2.0 * p;
        let (thread_top, fade_top) = match self.end {
            BodyEnd::Disc => (self.thread_top.min(self.top), self.thread_top),
            BodyEnd::Chamfer | BodyEnd::Open => (self.top, self.top + run_out),
        };
        let mut s = helical(self.pitch, start, thread_top, self.rows_per_pitch(), n, false, |phase, y| {
            let fade = ((fade_top - y) / run_out).clamp(0.0, 1.0);
            (major - (major - self.profile(phase)) * fade).min(self.point_radius(y))
        });
        if thread_top < self.top {
            s.append(&revolve(&[Vec2::new(major, thread_top), Vec2::new(major, self.top)], n));
        }
        match self.end {
            BodyEnd::Disc => s.append(&annulus(0.0, major, self.top, true, n)),
            BodyEnd::Chamfer => s.append(&annulus(0.0, self.point_radius(self.top), self.top, true, n)),
            BodyEnd::Open => {}
        }
        let tip = self.tip;
        match self.point {
            Point::Chamfer | Point::Cone { .. } | Point::Lead { .. } => s.append(&annulus(0.0, self.point_radius(tip), tip, false, n)),
            Point::Sharp { .. } => {}
            Point::Dog { radius, length } => {
                let c = 0.12 * radius;
                let pilot = [Vec2::new(0.0, tip), Vec2::new(radius - c, tip), Vec2::new(radius, tip + c), Vec2::new(radius, tip + length)];
                s.append(&revolve(&pilot, n));
            }
            Point::Cup { radius, depth } => {
                let cup = [Vec2::new(0.0, tip + depth), Vec2::new(0.93 * radius, tip), Vec2::new(radius, tip)];
                s.append(&revolve(&cup, n));
            }
        }
        s
    }

    pub fn hulls(&self) -> Vec<hull::Hull> {
        let major = 0.5 * self.d;
        match self.point {
            Point::Sharp { length } => {
                vec![hull::frustum(0.0, self.tip, major, self.tip + length), hull::cylinder(major, self.tip + length, self.top)]
            }
            Point::Cone { tip, angle } => {
                let h = (major - tip) / angle.tan();
                vec![hull::frustum(tip, self.tip, major, self.tip + h), hull::cylinder(major, self.tip + h, self.top)]
            }
            _ => vec![hull::cylinder(major, self.tip, self.top)],
        }
    }
}

pub fn spaced_profile(phase: f32, minor: f32, major: f32, pitch: f32, angle: f32) -> f32 {
    let c = phase.rem_euclid(1.0);
    let from_crest = c.min(1.0 - c);
    let crest = 0.04;
    let flank = (major - minor) * (0.5 * angle).to_radians().tan() / pitch;
    let t = ((from_crest - crest) / flank).clamp(0.0, 1.0);
    major - (major - minor) * t
}

pub fn revolved_hull(points: &[Vec2]) -> hull::Hull {
    points
        .iter()
        .flat_map(|p| {
            if p.x <= 0.0 {
                return vec![Vec3::new(0.0, p.y, 0.0)];
            }
            let r = p.x / (TAU / 32.0).cos();
            (0..16).map(|k| at(TAU * k as f32 / 16.0, Vec2::new(r, p.y))).collect()
        })
        .collect()
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Coating {
    Zinc,
    YellowZinc,
    BlackOxide,
    Stainless,
    AcidProof,
    Plain,
    Phosphated,
    Galvanized,
    ZincFlake,
    ZincNickel,
    BlackZincNickel,
    Ground,
    SpringSteel,
    Chrome,
    Nickel,
    Brass,
    Bronze,
    Copper,
    Aluminium,
    Polyamide,
}

impl Coating {
    pub fn sample_fastener(rng: &mut Rng) -> Coating {
        let u = rng.f32();
        if u < 0.36 {
            Coating::Zinc
        } else if u < 0.56 {
            Coating::BlackOxide
        } else if u < 0.76 {
            Coating::Stainless
        } else if u < 0.82 {
            Coating::Plain
        } else if u < 0.88 {
            Coating::YellowZinc
        } else if u < 0.92 {
            Coating::ZincFlake
        } else if u < 0.96 {
            if rng.chance(0.4) { Coating::BlackZincNickel } else { Coating::ZincNickel }
        } else {
            Coating::Galvanized
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Coating::Zinc => "zinc plated",
            Coating::YellowZinc => "yellow zinc",
            Coating::BlackOxide => "black oxide",
            Coating::Stainless => "stainless A2",
            Coating::AcidProof => "stainless A4",
            Coating::Plain => "plain",
            Coating::Phosphated => "phosphated",
            Coating::Galvanized => "hot-dip galvanized",
            Coating::ZincFlake => "zinc flake",
            Coating::ZincNickel => "zinc-nickel",
            Coating::BlackZincNickel => "zinc-nickel, black",
            Coating::Ground => "hardened steel",
            Coating::SpringSteel => "spring steel, oiled",
            Coating::Chrome => "chrome plated",
            Coating::Nickel => "nickel plated",
            Coating::Brass => "brass",
            Coating::Bronze => "phosphor bronze",
            Coating::Copper => "copper",
            Coating::Aluminium => "aluminium",
            Coating::Polyamide => "PA 6.6",
        }
    }

    pub fn stainless(self) -> bool {
        matches!(self, Coating::Stainless | Coating::AcidProof)
    }

    pub fn non_ferrous(self) -> bool {
        matches!(self, Coating::Brass | Coating::Bronze | Coating::Copper | Coating::Aluminium | Coating::Polyamide)
    }

    pub fn material(self, rng: &mut Rng, grain: Grain) -> Material {
        match self {
            Coating::Zinc => finish::zinc_plated(rng),
            Coating::YellowZinc => finish::yellow_zinc(rng),
            Coating::BlackOxide => finish::black_oxide(rng),
            Coating::Stainless | Coating::AcidProof => finish::stainless(rng, grain),
            Coating::Plain => finish::machined_steel(rng, grain),
            Coating::Phosphated => finish::phosphated(rng),
            Coating::Galvanized => finish::galvanized(rng),
            Coating::ZincFlake => finish::zinc_flake(rng),
            Coating::ZincNickel => finish::zinc_nickel(rng, false),
            Coating::BlackZincNickel => finish::zinc_nickel(rng, true),
            Coating::Ground => finish::ground_steel(rng, grain),
            Coating::SpringSteel => finish::spring_steel(rng, grain),
            Coating::Chrome => finish::chrome(rng),
            Coating::Nickel => finish::nickel(rng),
            Coating::Brass => finish::brass(rng, grain),
            Coating::Bronze => finish::bronze(rng, false),
            Coating::Copper => finish::copper(rng),
            Coating::Aluminium => finish::aluminium(rng, grain),
            Coating::Polyamide => {
                let color = if rng.chance(0.6) { Vec3::new(0.82, 0.8, 0.72) } else { Vec3::splat(0.025) };
                Material::plastic(color, rng.range(&(0.3..0.5)))
            }
        }
    }

    pub fn grade(self, rng: &mut Rng, steel: &[&'static str]) -> &'static str {
        match self {
            Coating::Stainless => "A2-70",
            Coating::AcidProof => rng.choose(&["A4-70", "A4-70", "A4-80"]),
            Coating::Brass => "CuZn",
            Coating::Bronze => "CuSn",
            Coating::Copper => "Cu",
            Coating::Aluminium => "AlMg",
            Coating::Polyamide => "PA",
            _ => rng.choose(steel),
        }
    }
}

pub fn length_through(size: &metric::Metric, grip: f32, nut: f32) -> f32 {
    preferred((grip + nut) / MM + 2.0 * size.pitch)
}

pub fn length_into(size: &metric::Metric, grip: f32, engagement: f32) -> f32 {
    preferred(grip / MM + engagement * size.d)
}

fn preferred(mm: f32) -> f32 {
    metric::lengths(mm - 1e-3, f32::MAX).first().copied().unwrap_or(mm.ceil())
}

pub fn pitch_suffix(size: &metric::Metric, pitch: f32) -> String {
    if pitch == size.pitch { String::new() } else { format!("×{pitch}") }
}

pub fn sample_length(rng: &mut Rng, min: f32, max: f32) -> f32 {
    pick_length(rng, &metric::lengths(min, max.max(min)), min)
}

pub fn sample_length_of(rng: &mut Rng, size: &metric::Metric, min: f32, max: f32) -> f32 {
    if size.unified_inch() { pick_length(rng, &metric::inch_lengths(min, max.max(min)), min) } else { sample_length(rng, min, max) }
}

fn pick_length(rng: &mut Rng, options: &[f32], min: f32) -> f32 {
    if options.is_empty() {
        return min;
    }
    let k = (rng.f32().powf(1.6) * options.len() as f32) as usize;
    options[k.min(options.len() - 1)]
}

pub type Row4 = (f32, f32, f32, f32);

pub fn row<T: Copy>(table: &[(f32, T)], d: f32) -> T {
    table.iter().find(|r| r.0 == d).map(|r| r.1).unwrap_or(table[0].1)
}

pub fn table_row<T: Copy>(table: &[(f32, T)], d: f32, standard: &str) -> T {
    table.iter().find(|r| r.0 == d).map(|r| r.1).unwrap_or_else(|| {
        let sizes: Vec<String> = table.iter().map(|r| metric::decimal(r.0, 2)).collect();
        panic!("{standard} has no size {}; it has {}", metric::decimal(d, 2), sizes.join(", "))
    })
}

pub fn sample_d<T>(rng: &mut Rng, table: &[(f32, T)]) -> f32 {
    let weights: Vec<f32> = table.iter().map(|r| if (5.0..=16.0).contains(&r.0) { 3.0 } else { 1.0 }).collect();
    table[rng.weighted_index(&weights)].0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn many_variants_build() {
        for kind in KINDS {
            for seed in 0..40 {
                let part = kind.generate(&mut Rng::new(seed * 104_729 + 7));
                let at = format!("{} seed {seed} ({})", kind.name, part.name);
                for p in &part.pieces {
                    let m = &p.mesh;
                    assert!(m.positions.iter().all(|p| p.is_finite()) && m.uvs.iter().all(|p| p.is_finite()), "{at}: not finite");
                }
                assert!(part.signed_volume() > 0.0, "{at}: inside out");
                assert!(part.triangle_count() < 200_000, "{at}: {} triangles", part.triangle_count());
            }
        }
    }
}
