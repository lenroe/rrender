use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::MM;
use super::involute::Involute;
use super::tools::{BandHole, HoleEnd, Polar, TurnSamples, din6885, keyed_bore, onto_cylinder, orient, pierced_band};
use super::wheel::{corners_to_profile_closed, dedup};
use crate::detail::Detail;
use crate::families::screws::{CapScrew, SetScrew};
use crate::finish::{self, Grain};
use crate::mesh::{Corner, Shape, circle_at, gcd, rounded, segments_for};
use crate::{Part, hull, metric};

#[derive(Clone, Copy, Debug)]
pub struct Keyway {
    pub radius: f32,
    pub y0: f32,
    pub y1: f32,
    pub width: f32,
    pub depth: f32,
}

impl Keyway {
    pub fn flat(radius: f32, y0: f32, y1: f32, depth: f32) -> Self {
        let width = 2.0 * (radius * radius - (radius - depth).powi(2)).max(0.0).sqrt();
        Self { radius, y0, y1, width, depth }
    }
}

pub fn keyed_shaft(profile: &[Vec2], closed: bool, keyways: &[Keyway]) -> Shape {
    let mut rings: Vec<(Vec2, f32, f32)> = profile.iter().map(|&p| (p, 0.0, p.x)).collect();
    for k in keyways {
        let on = |p: Vec2| (p.x - k.radius).abs() < 1e-6;
        let Some(i) = (0..rings.len() - 1).find(|&i| {
            let (a, b) = (rings[i].0, rings[i + 1].0);
            on(a) && on(b) && a.y <= k.y0 + 1e-6 && b.y >= k.y1 - 1e-6
        }) else {
            continue;
        };
        let (r, hw, floor) = (k.radius, 0.5 * k.width, k.radius - k.depth);
        let ends = 6;
        let mut add = vec![(Vec2::new(r, k.y0), 0.0, r), (Vec2::new(r, k.y0), 0.0, floor)];
        for e in 1..=ends {
            let t = FRAC_PI_2 * e as f32 / ends as f32;
            add.push((Vec2::new(r, k.y0 + hw * (1.0 - t.cos())), hw * t.sin(), floor));
        }
        for e in (0..ends).rev() {
            let t = FRAC_PI_2 * e as f32 / ends as f32;
            add.push((Vec2::new(r, k.y1 - hw * (1.0 - t.cos())), hw * t.sin(), floor));
        }
        add.push((Vec2::new(r, k.y1), 0.0, r));
        rings.splice(i + 1..i + 1, add);
    }
    let reach = |r: f32| keyways.iter().find(|k| (k.radius - r).abs() < 1e-6).map_or(0.3, |k| (0.5 * k.width / r).min(0.95).asin() + 0.03);
    let max_r = profile.iter().map(|p| p.x).fold(0.0, f32::max);
    let main = segments_for(max_r) as usize;
    let fill = 4;
    let mut s = Shape::new();
    let mut v = 0.0;
    let ring_count = if closed { rings.len() + 1 } else { rings.len() };
    let mut cols = 0;
    for i in 0..ring_count {
        let (p, w, floor) = rings[i % rings.len()];
        if i > 0 {
            v += p.distance(rings[i - 1].0);
        }
        let r = p.x;
        let phi_m = reach(r);
        let edge_x = (r * r - w * w).max(0.0).sqrt();
        let phi_e = (w / r.max(1e-9)).min(1.0).asin();
        let floor = floor.min(edge_x);
        let mut pts: Vec<Vec2> = Vec::new();
        for f in 0..fill {
            pts.push(Vec2::from_angle(-phi_m + (phi_m - phi_e) * f as f32 / fill as f32) * r);
        }
        pts.extend([
            Vec2::new(edge_x, -w),
            Vec2::new(floor, -w),
            Vec2::new(floor, -0.5 * w),
            Vec2::new(floor, 0.0),
            Vec2::new(floor, 0.5 * w),
            Vec2::new(floor, w),
            Vec2::new(edge_x, w),
        ]);
        for f in 1..=fill {
            pts.push(Vec2::from_angle(phi_e + (phi_m - phi_e) * f as f32 / fill as f32) * r);
        }
        for m in 0..main {
            pts.push(Vec2::from_angle(phi_m + (TAU - 2.0 * phi_m) * (m + 1) as f32 / (main + 1) as f32) * r);
        }
        pts.push(pts[0]);
        cols = pts.len() as u32;
        let mut angle = -phi_m;
        for (j, q) in pts.iter().enumerate() {
            if j > 0 && q.length() > 1e-9 {
                let a = q.to_angle();
                angle = if a < angle - PI { a + TAU } else { a };
            }
            s.vertex(Vec3::new(q.x, p.y, -q.y), Vec2::new(max_r * (angle + phi_m), v));
        }
    }
    for i in 0..ring_count as u32 - 1 {
        for j in 0..cols - 1 {
            let (a, b) = (i * cols + j, i * cols + j + 1);
            s.quad(a, b, b + cols, a + cols);
        }
    }
    s
}

pub fn circlip_groove(d: f32) -> (f32, f32) {
    let mm = d / MM;
    let width = if mm <= 17.0 {
        1.1
    } else if mm <= 25.0 {
        1.3
    } else if mm <= 35.0 {
        1.6
    } else if mm <= 45.0 {
        1.85
    } else {
        2.15
    };
    ((0.025 * mm + 0.05) * MM, width * MM)
}

pub fn centre_hole(r: f32, y: f32, inward: f32) -> Vec<Vec2> {
    let d = 2.0 * r / MM;
    let d1 = if d <= 10.0 {
        1.0
    } else if d <= 25.0 {
        2.0
    } else if d <= 40.0 {
        2.5
    } else if d <= 63.0 {
        3.15
    } else {
        4.0
    } * MM;
    let d2 = 2.12 * d1;
    let cone = 0.5 * (d2 - d1) / 30f32.to_radians().tan();
    let pilot = 0.9 * d1;
    vec![
        Vec2::new(0.5 * d2, y),
        Vec2::new(0.5 * d1, y - inward * cone),
        Vec2::new(0.5 * d1, y - inward * (cone + pilot)),
        Vec2::new(0.0, y - inward * (cone + pilot + 0.5 * d1 / 59f32.to_radians().tan())),
    ]
}

const DIAMETERS: [f32; 18] = [8.0, 10.0, 12.0, 14.0, 15.0, 16.0, 17.0, 20.0, 22.0, 25.0, 28.0, 30.0, 32.0, 35.0, 40.0, 45.0, 50.0, 60.0];

fn sample_diameter(rng: &mut Rng, min: f32, max: f32) -> f32 {
    let fits: Vec<f32> = DIAMETERS.iter().copied().filter(|&d| d >= min && d <= max).collect();
    let common: Vec<f32> = fits.iter().copied().filter(|&d| (12.0..=40.0).contains(&d)).collect();
    if !common.is_empty() && rng.chance(0.75) { *rng.choose(&common) } else { *rng.choose(&fits) }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ShaftSteel {
    C45,
    Ground,
    BlackOxide,
    Stainless,
    HardenedGround,
    HardChrome,
    Phosphated,
}

impl ShaftSteel {
    pub fn sample(rng: &mut Rng) -> Self {
        match rng.below(10) {
            0..=4 => Self::C45,
            5 | 6 => Self::Ground,
            7 => Self::BlackOxide,
            _ => Self::Stainless,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::C45 => "C45",
            Self::Ground => "42CrMo4, ground",
            Self::BlackOxide => "C45, black oxide",
            Self::Stainless => "1.4305 stainless",
            Self::HardenedGround => "Cf53, hardened and ground",
            Self::HardChrome => "Cf53, hard chrome",
            Self::Phosphated => "C45, phosphated",
        }
    }

    pub fn material(self, rng: &mut Rng) -> rrender_model::Material {
        match self {
            Self::C45 => finish::machined_steel(rng, Grain::U),
            Self::Ground | Self::HardenedGround => finish::ground_steel(rng, Grain::U),
            Self::BlackOxide => finish::black_oxide(rng),
            Self::Stainless => finish::stainless(rng, Grain::U),
            Self::HardChrome => finish::chrome(rng),
            Self::Phosphated => finish::phosphated(rng),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CirclipGroove {
    pub y: f32,
    pub radius: f32,
    pub depth: f32,
    pub width: f32,
}

#[derive(Clone, Debug)]
pub struct Shaft {
    pub steps: Vec<(f32, f32)>,
    pub bore: Option<f32>,
    pub keyways: Vec<(f32, f32)>,
    pub grooves: Vec<f32>,
    pub centre_holes: bool,
    pub chamfer: f32,
    pub fillet: f32,
    pub steel: ShaftSteel,
}

impl Shaft {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = rng.below(10);
        let (plain, hollow) = (style < 3, style >= 8);
        let d = sample_diameter(rng, 8.0, 50.0);
        let length = (d * rng.range(&(3.0..10.0))).clamp(30.0, 250.0);
        let mut segs: Vec<(f32, f32)> = Vec::new();
        if plain {
            segs.push((0.5 * d, length));
        } else {
            let steps = rng.count(&(2..5)) as usize;
            let mut radii = vec![0.5 * d];
            for _ in 0..steps {
                let last = radii[radii.len() - 1];
                radii.push(last + rng.range(&(1.0..4.0)) + 0.06 * last);
            }
            let down = rng.count(&(1..steps as u32 + 1)) as usize;
            let mut rs: Vec<f32> = radii.clone();
            rs.extend(radii[radii.len() - 1 - down..radii.len() - 1].iter().rev());
            let weights: Vec<f32> =
                rs.iter().enumerate().map(|(i, _)| if i == steps { rng.range(&(0.15..0.4)) } else { rng.range(&(0.5..1.5)) }).collect();
            let total: f32 = weights.iter().sum();
            segs.extend(rs.iter().zip(&weights).map(|(&r, &w)| (r, length * w / total)));
        }
        let bore = hollow.then(|| 2.0 * (0.5 * d * rng.range(&(0.35..0.6))).max(2.5));
        let chamfer = (0.06 * d).clamp(0.5, 2.0);
        let centre_holes = !hollow && rng.chance(0.5);
        let (mut grooves, mut keyways) = (Vec::new(), Vec::new());
        let mut y = 0.0;
        for (i, &(r, l)) in segs.iter().enumerate() {
            let (y0, y1) = (y, y + l);
            y = y1;
            if i != 0 && i != segs.len() - 1 {
                continue;
            }
            if l > 3.0 * r && rng.chance(0.3) {
                grooves.push(if i == 0 { y0 + rng.range(&(0.15..0.3)) * l } else { y1 - rng.range(&(0.15..0.3)) * l });
            } else if l > 2.0 * r && 2.0 * r > 7.0 && rng.chance(0.85) {
                let (b, _, _, _) = din6885(2.0 * r);
                let key_len = (l - 2.0 * chamfer - 2.0).min(l * rng.range(&(0.5..0.85)));
                let margin = if i == 0 { chamfer + rng.range(&(1.0..4.0)) } else { l - key_len - chamfer - rng.range(&(1.0..4.0)) };
                if key_len > b * 1.5 && margin > 0.0 {
                    keyways.push((y0 + margin, y0 + margin + key_len));
                }
            }
        }
        let steel = if plain && rng.chance(0.5) {
            if rng.chance(0.5) { ShaftSteel::HardenedGround } else { ShaftSteel::HardChrome }
        } else {
            ShaftSteel::sample(rng)
        };
        Self {
            steps: segs.iter().map(|&(r, l)| (2.0 * r, l)).collect(),
            bore,
            keyways,
            grooves,
            centre_holes,
            chamfer,
            fillet: (0.03 * d).clamp(0.3, 1.0),
            steel,
        }
    }

    pub fn stepped(steps: &[(f32, f32)], rng: &mut Rng) -> Self {
        let d = steps.first().map_or(10.0, |s| s.0);
        Self {
            steps: steps.to_vec(),
            bore: None,
            keyways: Vec::new(),
            grooves: Vec::new(),
            centre_holes: false,
            chamfer: (0.06 * d).clamp(0.5, 2.0),
            fillet: (0.03 * d).clamp(0.3, 1.0),
            steel: ShaftSteel::sample(rng),
        }
    }

    pub fn plain(d: f32, length: f32, rng: &mut Rng) -> Self {
        Self::stepped(&[(d, length)], rng)
    }

    pub fn step_start(&self, i: usize) -> f32 {
        self.steps.iter().take(i).map(|s| s.1).sum()
    }

    pub fn step_at(&self, y: f32) -> Option<usize> {
        let mut y0 = 0.0;
        self.steps.iter().position(|&(_, l)| {
            let inside = y >= y0 && y < y0 + l;
            y0 += l;
            inside
        })
    }

    pub fn keyway_on(mut self, step: usize, from: f32, length: f32) -> Self {
        let y0 = self.step_start(step) + from;
        self.keyways.push((y0, y0 + length));
        self
    }

    pub fn groove_on(mut self, step: usize, at: f32) -> Self {
        self.grooves.push(self.step_start(step) + at);
        self
    }

    pub fn length(&self) -> f32 {
        self.steps.iter().map(|s| s.1).sum::<f32>() * MM
    }

    pub fn sections(&self) -> Vec<(f32, f32, f32)> {
        let mut y = 0.0;
        self.steps
            .iter()
            .map(|&(d, l)| {
                y += l;
                ((y - l) * MM, y * MM, 0.5 * d * MM)
            })
            .collect()
    }

    pub fn keyway_seats(&self) -> Vec<Keyway> {
        self.keyways
            .iter()
            .filter_map(|&(y0, y1)| {
                let step = self.step_at(0.5 * (y0 + y1))?;
                let (s0, s1) = (self.step_start(step), self.step_start(step + 1));
                let d = self.steps[step].0;
                (y0 >= s0 + 0.5 * self.chamfer && y1 <= s1 - 0.5 * self.chamfer).then(|| {
                    let (b, _, t1, _) = din6885(d);
                    Keyway { radius: 0.5 * d * MM, y0: y0 * MM, y1: y1 * MM, width: b * MM, depth: t1 * MM }
                })
            })
            .collect()
    }

    pub fn circlip_grooves(&self) -> Vec<CirclipGroove> {
        let mut out: Vec<CirclipGroove> = self
            .grooves
            .iter()
            .filter_map(|&y| {
                let step = self.step_at(y)?;
                let d = self.steps[step].0 * MM;
                let (depth, width) = circlip_groove(d);
                let (s0, s1) = (self.step_start(step) * MM, self.step_start(step + 1) * MM);
                let y = y * MM;
                let margin = 0.5 * width + self.chamfer * MM;
                (y - margin >= s0 && y + margin <= s1).then_some(CirclipGroove { y, radius: 0.5 * d, depth, width })
            })
            .collect();
        out.sort_by(|a, b| a.y.total_cmp(&b.y));
        out
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let segs: Vec<(f32, f32)> = self.steps.iter().map(|&(d, l)| (0.5 * d * MM, l * MM)).collect();
        let length = self.length();
        let bore = self.bore.map(|b| 0.5 * b * MM);
        let hollow = bore.is_some();
        let centre = self.centre_holes && !hollow;
        let (chamfer, fillet) = (self.chamfer * MM, self.fillet * MM);
        let grooves = self.circlip_grooves();
        let keyways = self.keyway_seats();

        let mut pts: Vec<(Vec2, Corner)> = Vec::new();
        let mut y = 0.0;
        for (i, &(r, l)) in segs.iter().enumerate() {
            let (y0, y1) = (y, y + l);
            let prev = if i > 0 { segs[i - 1].0 } else { 0.0 };
            let next = segs.get(i + 1).map_or(0.0, |s| s.0);
            let corner_at = |other: f32| {
                if other > r { Corner::Fillet(fillet) } else { Corner::Chamfer(if other == 0.0 { chamfer } else { 0.5 * chamfer }) }
            };
            pts.push((Vec2::new(r, y0), corner_at(prev)));
            for g in grooves.iter().filter(|g| g.y > y0 && g.y < y1) {
                let (at, gd, gw) = (g.y, g.depth, g.width);
                pts.extend([
                    (Vec2::new(r, at - 0.5 * gw), Corner::Chamfer(0.1 * gw)),
                    (Vec2::new(r - gd, at - 0.5 * gw), Corner::Sharp),
                    (Vec2::new(r - gd, at + 0.5 * gw), Corner::Sharp),
                    (Vec2::new(r, at + 0.5 * gw), Corner::Chamfer(0.1 * gw)),
                ]);
            }
            pts.push((Vec2::new(r, y1), corner_at(next)));
            y = y1;
        }
        let mut profile = Vec::new();
        if let Some(b) = bore {
            profile.push((Vec2::new(b, 0.0), Corner::Chamfer(0.5 * chamfer)));
        } else if centre {
            let hole = centre_hole(segs[0].0, 0.0, -1.0);
            profile.extend(hole.iter().rev().map(|&p| (p, Corner::Sharp)));
        } else {
            profile.push((Vec2::new(0.0, 0.0), Corner::Sharp));
        }
        profile.extend(pts);
        if let Some(b) = bore {
            profile.push((Vec2::new(b, length), Corner::Chamfer(0.5 * chamfer)));
        } else if centre {
            let hole = centre_hole(segs[segs.len() - 1].0, length, 1.0);
            profile.extend(hole.iter().map(|&p| (p, Corner::Sharp)));
        } else {
            profile.push((Vec2::new(0.0, length), Corner::Sharp));
        }
        let (points, corners): (Vec<Vec2>, Vec<Corner>) = profile.into_iter().unzip();
        let outline = dedup(rounded(&points, &corners, hollow));
        let shape = keyed_shaft(&outline, hollow, &keyways);

        let plain = segs.len() == 1;
        let kind = if plain {
            "plain"
        } else if hollow {
            "hollow"
        } else {
            "stepped"
        };
        let d = self.steps[0].0;
        let mut part =
            Part::new("shaft", format!("Shaft Ø{d:.0}×{:.0} {kind}, {} keyway(s), {}", length / MM, keyways.len(), self.steel.name()));
        let slot = part.material(self.steel.material(rng));
        part.add(slot, &shape);
        let mut y = 0.0;
        for &(r, l) in &segs {
            match bore {
                Some(b) => part.hulls(hull::ring(b, r, y, y + l, 8)),
                None => part.hull(hull::cylinder(r, y, y + l)),
            }
            y += l;
        }
        let symmetric = keyways.is_empty() && grooves.is_empty() && plain;
        part.symmetry(if symmetric {
            Symmetry::revolution_flip(Vec3::Y, Vec3::X).transformed(Affine3A::from_translation(Vec3::new(0.0, 0.5 * length, 0.0)))
        } else if keyways.is_empty() {
            Symmetry::revolution(Vec3::Y)
        } else {
            Symmetry::none()
        });
        part
    }
}

pub fn shaft(rng: &mut Rng) -> Part {
    Shaft::sample(rng).build(rng)
}

const ISO14: [(u32, f32, f32, f32); 12] = [
    (6, 23.0, 26.0, 6.0),
    (6, 26.0, 30.0, 6.0),
    (6, 28.0, 32.0, 7.0),
    (8, 32.0, 36.0, 6.0),
    (8, 36.0, 40.0, 7.0),
    (8, 42.0, 46.0, 8.0),
    (6, 11.0, 14.0, 3.0),
    (6, 13.0, 16.0, 3.5),
    (6, 16.0, 20.0, 4.0),
    (6, 18.0, 22.0, 5.0),
    (6, 21.0, 25.0, 5.0),
    (10, 36.0, 45.0, 5.0),
];

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Spline {
    Iso14 { count: u32, minor: f32, major: f32, width: f32 },
    Din5480 { reference: f32, module: f32 },
}

impl Spline {
    pub fn sample(rng: &mut Rng) -> Self {
        if rng.chance(0.5) {
            let (count, minor, major, width) = *rng.choose(&ISO14);
            Self::Iso14 { count, minor, major, width }
        } else {
            let module = *rng.choose(&[0.8f32, 1.0, 1.25, 1.5, 2.0]);
            let reference = *rng.choose(&[15.0f32, 17.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0]);
            Self::Din5480 { reference, module }
        }
    }

    pub fn count(&self) -> u32 {
        match *self {
            Self::Iso14 { count, .. } => count,
            Self::Din5480 { reference, module } => ((reference / module).round() as u32 - 1).max(8),
        }
    }

    fn involute(&self, internal: bool) -> Option<Involute> {
        match *self {
            Self::Iso14 { .. } => None,
            Self::Din5480 { module, .. } => Some(Involute {
                pressure_angle: 30f32.to_radians(),
                addendum: 0.45,
                dedendum: 0.6,
                root_fillet: 0.16,
                tip_round: 0.05,
                backlash: 0.0,
                internal,
                ..Involute::spur(self.count(), module * MM)
            }),
        }
    }

    pub fn radii(&self) -> (f32, f32) {
        match *self {
            Self::Iso14 { minor, major, .. } => (0.5 * major * MM, 0.5 * minor * MM),
            Self::Din5480 { .. } => self.involute(false).map_or((0.0, 0.0), |t| (t.outer_radius(), t.inner_radius())),
        }
    }

    pub fn name(&self) -> String {
        match *self {
            Self::Iso14 { count, minor, major, .. } => format!("ISO 14 {count}×{minor:.0}×{major:.0}"),
            Self::Din5480 { reference, module } => format!("DIN 5480 W{reference:.0}×{module}×{}", self.count()),
        }
    }

    fn outline(&self, internal: bool) -> (Vec<Vec2>, f32, f32) {
        match *self {
            Self::Iso14 { count: n, minor: d, major: big, width: b } => {
                let (r, rb, hw) = (0.5 * d * MM, 0.5 * big * MM, 0.5 * b * MM);
                let pitch = TAU / n as f32;
                let mut pts = Vec::new();
                let mut corners = Vec::new();
                for k in 0..n {
                    let c = Vec2::from_angle(pitch * k as f32);
                    let side = c.perp();
                    let along = |x: f32, s: f32| c * x + side * s;
                    let root_x = (r * r - hw * hw).max(0.0).sqrt();
                    let top_x = (rb * rb - hw * hw).max(0.0).sqrt();
                    let start = -0.5 * pitch + 0.02;
                    let mid_root = Vec2::from_angle(pitch * k as f32 + start) * r;
                    pts.push(mid_root);
                    corners.push(Corner::Sharp);
                    let (edge_root, edge_top) = (along(root_x, -hw), along(top_x, -hw));
                    let (edge_top2, edge_root2) = (along(top_x, hw), along(root_x, hw));
                    for (p, corner) in [
                        (edge_root, Corner::Fillet(if internal { 0.3 * MM } else { 0.2 * MM })),
                        (edge_top, Corner::Chamfer(0.3 * MM)),
                        (c * rb, Corner::Sharp),
                        (edge_top2, Corner::Chamfer(0.3 * MM)),
                        (edge_root2, Corner::Fillet(if internal { 0.3 * MM } else { 0.2 * MM })),
                    ] {
                        pts.push(p);
                        corners.push(corner);
                    }
                }
                (rounded(&pts, &corners, true), rb, r)
            }
            Self::Din5480 { .. } => {
                let tooth = self.involute(internal).unwrap_or_else(|| Involute::spur(8, MM));
                (tooth.outline(5), tooth.outer_radius(), tooth.inner_radius())
            }
        }
    }
}

#[derive(Clone, Debug)]
pub struct SplinedShaft {
    pub spline: Spline,
    pub spline_length: f32,
    pub collar: (f32, f32),
    pub journal: (f32, f32),
    pub both: bool,
    pub steel: ShaftSteel,
}

impl SplinedShaft {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::with_spline(Spline::sample(rng), rng)
    }

    pub fn with_spline(spline: Spline, rng: &mut Rng) -> Self {
        let (major, minor) = spline.radii();
        let spline_length = (major * rng.range(&(1.5..4.0))).max(15.0 * MM) / MM;
        let journal_d = 2.0 * (major - rng.range(&(0.0..1.5)) * MM).max(minor + 0.5 * MM) / MM;
        let collar_d = 2.0 * (major + rng.range(&(2.0..6.0)) * MM) / MM;
        let journal_len = major * rng.range(&(1.5..4.0)) / MM;
        let collar_len = rng.range(&(5.0..15.0));
        let both = rng.chance(0.3);
        Self {
            spline,
            spline_length,
            collar: (collar_d, collar_len),
            journal: (journal_d, journal_len),
            both,
            steel: ShaftSteel::sample(rng),
        }
    }

    fn runout(&self) -> f32 {
        let (major, minor) = self.spline.radii();
        1.2 * (major - minor) + 0.15 * major
    }

    pub fn splines(&self) -> Vec<(f32, f32)> {
        let (l, top) = (self.spline_length * MM, self.length());
        if self.both { vec![(0.0, l), (top - l, top)] } else { vec![(0.0, l)] }
    }

    pub fn collar_at(&self) -> (f32, f32, f32) {
        let y0 = self.spline_length * MM + self.runout();
        (y0, y0 + self.collar.1 * MM, 0.5 * self.collar.0 * MM)
    }

    pub fn journal_at(&self) -> Option<(f32, f32, f32)> {
        let (_, y1, _) = self.collar_at();
        (!self.both).then_some((y1, y1 + self.journal.1 * MM, 0.5 * self.journal.0 * MM))
    }

    pub fn length(&self) -> f32 {
        let (_, y1, _) = self.collar_at();
        y1 + if self.both { self.runout() + self.spline_length * MM } else { self.journal.1 * MM }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (outline, major, minor) = self.spline.outline(false);
        let n = self.spline.count();
        let polar = Polar::from_outline(&outline);
        let spline_len = self.spline_length * MM;
        let (journal_r, journal_len) = (0.5 * self.journal.0 * MM, self.journal.1 * MM);
        let (collar_r, collar_len) = (0.5 * self.collar.0 * MM, self.collar.1 * MM);
        let both = self.both;
        let chamfer = 0.8 * MM;
        let runout = self.runout();
        let mut pts = vec![(Vec2::new(0.0, 0.0), Corner::Sharp), (Vec2::new(major, 0.0), Corner::Chamfer(chamfer))];
        let mut cut: Vec<(f32, f32, bool)> = vec![(0.0, spline_len, true)];
        let rings = 8;
        let mut y = spline_len;
        pts.extend((0..=rings).map(|k| (Vec2::new(major, y + runout * k as f32 / rings as f32), Corner::Sharp)));
        y += runout;
        pts.push((Vec2::new(collar_r, y), Corner::Chamfer(0.5 * chamfer)));
        y += collar_len;
        pts.push((Vec2::new(collar_r, y), Corner::Chamfer(0.5 * chamfer)));
        if both {
            pts.extend((0..=rings).map(|k| (Vec2::new(major, y + runout * k as f32 / rings as f32), Corner::Sharp)));
            y += runout;
            cut.push((y, y + spline_len, false));
            y += spline_len;
            pts.push((Vec2::new(major, y), Corner::Chamfer(chamfer)));
        } else {
            pts.push((Vec2::new(journal_r, y), Corner::Fillet(0.5 * MM)));
            y += journal_len;
            pts.push((Vec2::new(journal_r, y), Corner::Chamfer(chamfer)));
        }
        pts.push((Vec2::new(0.0, y), Corner::Sharp));
        let length = y;
        let (points, corners): (Vec<Vec2>, Vec<Corner>) = pts.into_iter().unzip();
        let profile = dedup(rounded(&points, &corners, false));
        let lift = |p: Vec2| -> f32 {
            let mut best = f32::MAX;
            for &(c0, c1, from_bottom) in &cut {
                let beyond = if from_bottom { p.y - c1 } else { c0 - p.y };
                let inside = p.y >= c0 - 1e-6 && p.y <= c1 + 1e-6;
                let l = if inside {
                    0.0
                } else if beyond > 0.0 && beyond < runout {
                    let t = beyond / runout;
                    (major - minor) * (1.0 - (1.0 - t * t).max(0.0).sqrt()) * 3.0
                } else {
                    f32::MAX
                };
                best = best.min(l);
            }
            if best == f32::MAX { 1.0 } else { best }
        };
        let samples = TurnSamples::new(None, Some(&polar), major);
        let shape = samples.turn_with(&profile, false, |i| (0.0, lift(profile[i])));

        let mut part =
            Part::new("splined_shaft", format!("Splined shaft {}, L={:.0}, {}", self.spline.name(), length / MM, self.steel.name()));
        let slot = part.material(self.steel.material(rng));
        part.add(slot, &shape);
        part.hull(hull::cylinder(major, 0.0, spline_len + runout));
        part.hull(hull::cylinder(collar_r, spline_len + runout, spline_len + runout + collar_len));
        part.hull(hull::cylinder(if both { major } else { journal_r }, spline_len + runout + collar_len, length));
        part.symmetry(Symmetry::cyclic(Vec3::Y, n));
        part
    }
}

pub fn splined_shaft(rng: &mut Rng) -> Part {
    SplinedShaft::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct SplineHub {
    pub spline: Spline,
    pub outer: f32,
    pub length: f32,
    pub flange: Option<(f32, f32, u32)>,
    pub steel: ShaftSteel,
}

impl SplineHub {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::with_spline(Spline::sample(rng), rng)
    }

    pub fn with_spline(spline: Spline, rng: &mut Rng) -> Self {
        let (_, major, _) = spline.outline(true);
        let outer = (major * rng.range(&(1.5..2.2))).max(major + 5.0 * MM);
        let length = major * rng.range(&(1.2..2.5));
        let flanged = rng.chance(0.5);
        let flange_r = outer + rng.range(&(0.4..0.8)) * outer;
        let flange_t = (0.2 * length).max(6.0 * MM);
        let flange = flanged.then(|| (2.0 * flange_r / MM, flange_t / MM, *rng.choose(&[4u32, 6, 6, 8])));
        let steel = if rng.chance(0.75) { ShaftSteel::sample(rng) } else { ShaftSteel::Phosphated };
        Self { spline, outer: 2.0 * outer / MM, length: length / MM, flange, steel }
    }

    pub fn bore_radii(&self) -> (f32, f32) {
        let (_, major, minor) = self.spline.outline(true);
        (major, minor)
    }

    pub fn bolt_holes(&self) -> Option<(f32, f32, Vec<Vec2>)> {
        let (fd, _, count) = self.flange?;
        let (outer, flange_r) = (0.5 * self.outer * MM, 0.5 * fd * MM);
        let at = 0.5 * (outer + flange_r);
        let hole_r = (0.3 * (flange_r - outer)).min(0.5 * TAU * at / count as f32 - 2.0 * MM).max(2.0 * MM);
        let centres = (0..count)
            .map(|k| {
                let p = Vec2::from_angle(TAU * (k as f32 + 0.5) / count as f32) * at;
                Vec2::new(p.x, -p.y)
            })
            .collect();
        Some((at, hole_r, centres))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (outline, major, minor) = self.spline.outline(true);
        let n = self.spline.count();
        let polar = Polar::from_outline(&outline);
        let (outer, length) = (0.5 * self.outer * MM, self.length * MM);
        let e = 0.6 * MM;
        let flange = self.flange.map(|(d, t, count)| (0.5 * d * MM, t * MM, count));
        let fillet = 1.0 * MM;
        let mut pts = vec![(Vec2::new(minor, 0.0), Corner::Chamfer(0.6 * (major - minor) + 0.3 * MM))];
        if let Some((_, flange_t, _)) = flange {
            pts.push((Vec2::new(outer + fillet, 0.0), Corner::Sharp));
            pts.push((Vec2::new(outer + fillet, flange_t), Corner::Sharp));
            pts.push((Vec2::new(outer, flange_t + fillet), Corner::Sharp));
        } else {
            pts.push((Vec2::new(outer, 0.0), Corner::Chamfer(e)));
        }
        pts.push((Vec2::new(outer, length), Corner::Chamfer(e)));
        pts.push((Vec2::new(minor, length), Corner::Chamfer(0.6 * (major - minor) + 0.3 * MM)));
        let mut profile = dedup(corners_to_profile_closed(&pts));
        if let Some((_, flange_t, _)) = flange {
            let at = profile.iter().position(|p| (p.y - flange_t).abs() < 1e-7 && (p.x - outer - fillet).abs() < 1e-7).unwrap_or(1);
            let arc = crate::mesh::arc(Vec2::new(outer + fillet, flange_t + fillet), fillet, PI, 1.5 * PI, 6);
            profile.splice(at + 1..at + 2, arc.into_iter().rev().skip(1));
        }
        let samples = TurnSamples::new(Some(&polar), None, outer + fillet);
        let mut shape = samples.turn(&profile, true, |_| 0.0);
        let mut part_holes = 0;
        if let (Some((flange_r, flange_t, count)), Some((_, hole_r, centres))) = (flange, self.bolt_holes()) {
            let n = segments_for(flange_r);
            let mut holes = vec![crate::mesh::circle(outer - 0.5 * MM, n)];
            for c in centres {
                holes.push(circle_at(Vec2::new(c.x, -c.y), hole_r, segments_for(hole_r).max(24)));
            }
            shape.append(&crate::mesh::plate(&crate::mesh::circle(flange_r, n), &holes, 0.02 * MM, flange_t, e));
            part_holes = count;
        }
        let flanged = if flange.is_some() { ", flanged" } else { "" };
        let mut part = Part::new("spline_hub", format!("Spline hub {}{flanged}, {}", self.spline.name(), self.steel.name()));
        let slot = part.material(self.steel.material(rng));
        part.add(slot, &shape);
        part.hulls(hull::ring(major, outer, 0.0, length, 8));
        if let Some((flange_r, flange_t, _)) = flange {
            part.hulls(hull::ring(outer, flange_r, 0.0, flange_t, 8));
        }
        part.symmetry(if part_holes > 0 {
            Symmetry::cyclic(Vec3::Y, gcd(n, part_holes))
        } else if flange.is_some() {
            Symmetry::cyclic(Vec3::Y, n)
        } else {
            Symmetry::dihedral(Vec3::Y, n, Vec3::X).transformed(Affine3A::from_translation(Vec3::new(0.0, 0.5 * length, 0.0)))
        });
        part
    }
}

pub fn spline_hub(rng: &mut Rng) -> Part {
    SplineHub::sample(rng).build(rng)
}

const DIN705: [(f32, f32, f32, f32); 18] = [
    (5.0, 10.0, 6.0, 3.0),
    (6.0, 12.0, 8.0, 4.0),
    (8.0, 16.0, 8.0, 4.0),
    (10.0, 20.0, 10.0, 5.0),
    (12.0, 22.0, 12.0, 6.0),
    (14.0, 25.0, 12.0, 6.0),
    (15.0, 25.0, 12.0, 6.0),
    (16.0, 28.0, 12.0, 6.0),
    (18.0, 32.0, 14.0, 6.0),
    (20.0, 32.0, 14.0, 6.0),
    (22.0, 36.0, 14.0, 6.0),
    (25.0, 40.0, 16.0, 8.0),
    (28.0, 45.0, 16.0, 8.0),
    (30.0, 45.0, 16.0, 8.0),
    (32.0, 50.0, 16.0, 8.0),
    (35.0, 56.0, 16.0, 8.0),
    (40.0, 63.0, 18.0, 10.0),
    (50.0, 80.0, 18.0, 10.0),
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CollarFinish {
    ZincPlated,
    BlackOxide,
    Aluminium,
    Stainless,
}

impl CollarFinish {
    pub fn sample(rng: &mut Rng) -> Self {
        match rng.below(10) {
            0..=3 => Self::ZincPlated,
            4..=6 => Self::BlackOxide,
            7 => Self::Aluminium,
            _ => Self::Stainless,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::ZincPlated => "zinc plated",
            Self::BlackOxide => "black oxide",
            Self::Aluminium => "aluminium",
            Self::Stainless => "stainless",
        }
    }

    pub fn material(self, rng: &mut Rng) -> rrender_model::Material {
        match self {
            Self::ZincPlated => finish::zinc_plated(rng),
            Self::BlackOxide => finish::black_oxide(rng),
            Self::Aluminium => finish::aluminium(rng, Grain::U),
            Self::Stainless => finish::stainless(rng, Grain::U),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CollarStyle {
    Set { screw: bool },
    Clamp { two_piece: bool },
}

#[derive(Clone, Copy, Debug)]
pub struct ShaftCollar {
    pub bore: f32,
    pub style: CollarStyle,
    pub finish: CollarFinish,
}

impl ShaftCollar {
    pub fn sample(rng: &mut Rng) -> Self {
        let (bore, ..) = *rng.choose(&DIN705);
        Self::sample_style(bore, rng)
    }

    pub fn with_bore(d: f32, rng: &mut Rng) -> Option<Self> {
        DIN705.iter().any(|r| r.0 == d).then(|| Self::sample_style(d, rng))
    }

    fn sample_style(bore: f32, rng: &mut Rng) -> Self {
        let style = match rng.below(10) {
            0..=3 => CollarStyle::Set { screw: rng.chance(0.5) },
            _ => CollarStyle::Clamp { two_piece: rng.chance(0.35) },
        };
        Self { bore, style, finish: CollarFinish::sample(rng) }
    }

    fn row(&self) -> (f32, f32, f32, f32) {
        DIN705.iter().copied().find(|r| r.0 == self.bore).unwrap_or((self.bore, 1.6 * self.bore + 2.0, 0.5 * self.bore + 4.0, 6.0))
    }

    fn clamp_size(&self) -> (f32, f32) {
        let r0 = 0.5 * self.bore * MM;
        let cb_r = 0.5 * clamp_screw(self.bore).socket_head * MM + 0.4 * MM;
        let r1 = (r0 * 1.75 + 3.0 * MM).max(r0 + 2.0 * cb_r + 2.5 * MM);
        (r1, (0.55 * r1).max(2.0 * cb_r + 2.8 * MM))
    }

    pub fn outer_diameter(&self) -> f32 {
        match self.style {
            CollarStyle::Set { .. } => self.row().1 * MM,
            CollarStyle::Clamp { .. } => 2.0 * self.clamp_size().0,
        }
    }

    pub fn width(&self) -> f32 {
        match self.style {
            CollarStyle::Set { .. } => self.row().2 * MM,
            CollarStyle::Clamp { .. } => self.clamp_size().1,
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        match self.style {
            CollarStyle::Set { screw } => self.set_collar(rng, screw),
            CollarStyle::Clamp { two_piece } => self.clamp_collar(rng, two_piece),
        }
    }

    fn set_collar(&self, rng: &mut Rng, with_screw: bool) -> Part {
        let (bore, outer, width, screw) = self.row();
        let (r0, r1, w) = (0.5 * bore * MM, 0.5 * outer * MM, width * MM);
        let size = metric::size(screw).unwrap_or(&metric::SIZES[5]);
        let (d, p) = (size.d * MM, size.pitch * MM);
        let e = (0.06 * w).max(0.4 * MM);
        let profile = dedup(corners_to_profile_closed(&[
            (Vec2::new(r0, 0.0), Corner::Chamfer(e)),
            (Vec2::new(r1, 0.0), Corner::Chamfer(e)),
            (Vec2::new(r1, w), Corner::Chamfer(e)),
            (Vec2::new(r0, w), Corner::Chamfer(e)),
        ]));
        let samples = TurnSamples::new(Some(&keyed_bore(r0, None)), None, r1);
        let start = profile.iter().position(|p| (p.x - r1).abs() < 1e-7 && p.y > 0.5 * w).unwrap_or(0);
        let open: Vec<Vec2> = (0..profile.len()).map(|k| profile[(start + k) % profile.len()]).collect();
        let mut part = Part::new("shaft_collar", format!("Set collar DIN 705 A {bore:.0}, {}", self.finish.name()));
        let slot = part.material(self.finish.material(rng));
        part.add(slot, &samples.turn(&open, false, |_| 0.0));
        let depth = r1 - r0 - 0.3 * d - 0.3 * MM;
        part.add(slot, &pierced_band(r1, e, w - e, &samples.angles(), &[BandHole::set_screw(0.0, 0.5 * w, d, p, depth)]));
        if with_screw && depth > 1.5 * d {
            let screw_slot = part.material(finish::black_oxide(rng));
            let sunk = rng.range(&(0.3..1.5)) * MM;
            let len = depth - sunk - 0.3 * MM;
            let set = SetScrew::cup(size, len / MM).shape(Detail::Full, rng);
            let frame = BandHole::set_screw(0.0, 0.5 * w, d, p, depth).frame(r1);
            let under = Affine3A::from_scale(Vec3::new(0.98, 1.0, 0.98));
            part.add(screw_slot, &set.transformed(frame * Affine3A::from_translation(Vec3::new(0.0, -sunk, 0.0)) * under));
        }
        part.hulls(hull::ring(r0, r1, 0.0, w, 8));
        part.symmetry(Symmetry::none());
        part
    }

    fn clamp_collar(&self, rng: &mut Rng, two_piece: bool) -> Part {
        let bore = self.bore;
        let r0 = 0.5 * bore * MM;
        let size = clamp_screw(bore);
        let (r1, w) = self.clamp_size();
        let slits: Vec<f32> = if two_piece { vec![0.0, PI] } else { vec![0.0] };
        let mut part = Part::new(
            "shaft_collar",
            format!("Clamp collar {}{bore:.0}, ISO 4762 M{:.0}, {}", if two_piece { "two-piece " } else { "" }, size.d, self.finish.name()),
        );
        let slot = part.material(self.finish.material(rng));
        let screw_slot = part.material(finish::black_oxide(rng));
        let ring = ClampRing { inner: r0, outer: r1, y0: 0.0, width: w, slits, screws: vec![0.5 * w], size };
        ring.add_to(&mut part, slot, screw_slot, rng);
        part.hulls(hull::ring(r0, r1, 0.0, w, 8));
        part.symmetry(if two_piece { Symmetry::cyclic(Vec3::Y, 2) } else { Symmetry::none() });
        part
    }
}

pub fn shaft_collar(rng: &mut Rng) -> Part {
    ShaftCollar::sample(rng).build(rng)
}

pub fn section_cap(section: &[Vec2], angle: f32, ahead: bool) -> Shape {
    let (points, tris) = crate::mesh::triangulate(section, &[]);
    let mut s = Shape::new();
    for p in &points {
        s.vertex(Vec3::new(p.x * angle.cos(), p.y, -p.x * angle.sin()), *p);
    }
    for t in tris {
        s.triangle(t[0], t[1], t[2]);
    }
    let tangent = Vec3::new(-angle.sin(), 0.0, -angle.cos());
    orient(s, |_, n| (n.dot(tangent) > 0.0) == ahead)
}

pub fn clamp_screw(d: f32) -> &'static metric::Metric {
    metric::size(if d <= 8.0 {
        3.0
    } else if d <= 16.0 {
        4.0
    } else if d <= 30.0 {
        5.0
    } else {
        6.0
    })
    .unwrap_or(&metric::SIZES[4])
}

pub fn clamp_screw_within(d: f32, wall: f32) -> &'static metric::Metric {
    let first = clamp_screw(d);
    metric::SIZES.iter().rev().filter(|s| s.d <= first.d).find(|s| (s.socket_head + 2.4) * MM <= wall).unwrap_or(&metric::SIZES[0])
}

pub struct ClampRing {
    pub inner: f32,
    pub outer: f32,
    pub y0: f32,
    pub width: f32,
    pub slits: Vec<f32>,
    pub screws: Vec<f32>,
    pub size: &'static metric::Metric,
}

impl ClampRing {
    pub fn add_to(&self, part: &mut Part, slot: usize, screw_slot: usize, rng: &mut Rng) {
        let (r0, r1, w, size) = (self.inner, self.outer, self.width, self.size);
        let (d, head_h) = (size.d * MM, size.socket_height * MM);
        let cb_r = 0.5 * size.socket_head * MM + 0.4 * MM;
        let slit = (0.06 * r1).clamp(0.6 * MM, 1.5 * MM);
        let e = (0.05 * w).clamp(0.3 * MM, 1.0 * MM);
        let screw_x = (0.5 * (r0 + r1)).min(r1 - cb_r - 0.6 * MM).max(r0 + 0.6 * cb_r);
        let section: Vec<Vec2> = dedup(corners_to_profile_closed(&[
            (Vec2::new(r0, 0.0), Corner::Chamfer(e)),
            (Vec2::new(r1, 0.0), Corner::Chamfer(e)),
            (Vec2::new(r1, w), Corner::Chamfer(e)),
            (Vec2::new(r0, w), Corner::Chamfer(e)),
        ]))
        .into_iter()
        .map(|p| p + Vec2::new(0.0, self.y0))
        .collect();
        let start = section.iter().position(|p| (p.x - r1).abs() < 1e-7 && p.y > self.y0 + 0.5 * w).unwrap_or(0);
        let open: Vec<Vec2> = (0..section.len()).map(|k| section[(start + k) % section.len()]).collect();
        let gap = 0.5 * slit / r1;
        for k in 0..self.slits.len() {
            let a0 = self.slits[k] + gap;
            let a1 = if k + 1 < self.slits.len() { self.slits[k + 1] } else { self.slits[0] + TAU } - gap;
            let steps = ((a1 - a0) / TAU * segments_for(r1) as f32).ceil() as u32;
            let samples = TurnSamples::arc(a0, a1, steps.max(8));
            part.add(slot, &samples.turn(&open, false, |_| 0.0));
            let turn = Affine3A::from_rotation_y(self.slits[k]);
            let side = turn.transform_vector3(Vec3::X);
            let mut holes = Vec::new();
            for &y in &self.screws {
                let mut h = BandHole {
                    at: turn.transform_point3(Vec3::new(screw_x, self.y0 + y, 0.0)),
                    axis: turn.transform_vector3(Vec3::NEG_Z),
                    radius: cb_r,
                    depth: 0.0,
                    end: HoleEnd::Flat,
                };
                let o = h.origin(r1);
                let lowest = (0..16)
                    .map(|j| {
                        let t = TAU * j as f32 / 16.0;
                        let p = h.at + (Vec3::Y * t.sin() + side * t.cos()) * cb_r;
                        (p + h.axis * onto_cylinder(p, h.axis, r1) - o).dot(h.axis)
                    })
                    .fold(0.0, f32::min);
                h.depth = -lowest + 0.3 * MM + head_h;
                let floor = o - h.axis * h.depth;
                let reach_far = (r1 * r1 - screw_x * screw_x).max(0.0).sqrt();
                let len = ((floor - h.at).dot(h.axis) + 0.75 * reach_far).max(2.0 * d);
                let x = Vec3::Y.cross(h.axis);
                let frame = Affine3A::from_mat3_translation(glam::Mat3::from_cols(x, h.axis, x.cross(h.axis)), floor);
                part.add(screw_slot, &CapScrew::black(size, len / MM).shape(Detail::Hidden, rng).transformed(frame));
                holes.push(h);
            }
            part.add(slot, &pierced_band(r1, self.y0 + e, self.y0 + w - e, &samples.angles(), &holes));
            part.add(slot, &section_cap(&section, a0, false));
            part.add(slot, &section_cap(&section, a1, true));
        }
    }
}
