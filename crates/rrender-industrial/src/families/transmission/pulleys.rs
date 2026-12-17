use std::f32::consts::{PI, TAU};

use glam::{Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::tools::Polar;
use super::wheel::{HubBore, SetScrewSeat, Wheel, sample_set_screws, set_screw_for, set_screw_seats};
use super::{MM, cast_body, gear_steel, hub_aluminium, sintered_steel};
use crate::finish::{self, Grain};
use crate::mesh::{Corner, arc, rounded, segments_for, tube};
use crate::{Part, hull};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Chain {
    pub name: &'static str,
    pub pitch: f32,
    pub roller: f32,
    pub inner_width: f32,
    pub transverse: f32,
}

const fn chain(name: &'static str, pitch: f32, roller: f32, inner_width: f32, transverse: f32) -> Chain {
    Chain { name, pitch, roller, inner_width, transverse }
}

pub const CHAINS: [Chain; 10] = [
    chain("05B", 8.0, 5.0, 3.0, 5.64),
    chain("06B", 9.525, 6.35, 5.72, 10.24),
    chain("08B", 12.7, 8.51, 7.75, 13.92),
    chain("10B", 15.875, 10.16, 9.65, 16.59),
    chain("12B", 19.05, 12.07, 11.68, 19.46),
    chain("16B", 25.4, 15.88, 17.02, 31.88),
    chain("08A", 12.7, 7.92, 7.85, 14.38),
    chain("10A", 15.875, 10.16, 9.4, 18.11),
    chain("12A", 19.05, 11.91, 12.57, 22.78),
    chain("16A", 25.4, 15.88, 15.75, 29.29),
];

impl Chain {
    pub fn named(name: &str) -> Option<&'static Chain> {
        CHAINS.iter().find(|c| c.name == name)
    }

    pub fn pitch_diameter(&self, teeth: u32) -> f32 {
        self.pitch * MM / (PI / teeth as f32).sin()
    }

    pub fn links(&self, z1: u32, z2: u32, center: f32) -> f32 {
        let p = self.pitch * MM;
        let k = (z2 as f32 - z1 as f32) / TAU;
        2.0 * center / p + 0.5 * (z1 + z2) as f32 + k * k * p / center
    }

    pub fn center_distance(&self, z1: u32, z2: u32, links: u32) -> f32 {
        let p = self.pitch * MM;
        let s = links as f32 - 0.5 * (z1 + z2) as f32;
        let k = (z2 as f32 - z1 as f32) / TAU;
        0.25 * p * (s + (s * s - 8.0 * k * k).max(0.0).sqrt())
    }
}

pub fn belt_length(d1: f32, d2: f32, center: f32) -> f32 {
    let (r1, r2) = (0.5 * d1, 0.5 * d2);
    let phi = ((r2 - r1) / center).clamp(-1.0, 1.0).asin();
    2.0 * center * phi.cos() + PI * (r1 + r2) + 2.0 * phi * (r2 - r1)
}

pub fn belt_center_distance(d1: f32, d2: f32, length: f32) -> f32 {
    let (mut lo, mut hi) = ((0.5 * (d2 - d1)).abs() + 1e-6, length.max(1e-6));
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        if belt_length(d1, d2, mid) < length { lo = mid } else { hi = mid }
    }
    0.5 * (lo + hi)
}

fn hub_takes_set_screws(length: f32, hub_r: f32, bore: HubBore) -> bool {
    let set_screw = set_screw_for(bore.radius);
    length > 1.8 * set_screw.0 && hub_r - bore.radius > set_screw.0
}

pub fn sprocket_outline(teeth: u32, p: f32, d1: f32, tip: f32) -> Vec<Vec2> {
    let z = teeth as f32;
    let half = PI / z;
    let d = p / half.sin();
    let d1_mm = d1 / MM;
    let ri = (0.505 * d1_mm + 0.069 * d1_mm.cbrt()) * MM;
    let re = 0.008 * d1_mm * (z * z + 180.0) * MM;
    let alpha = (140.0 - 90.0 / z).to_radians();
    let c = Vec2::new(0.5 * d, 0.0);
    let u = Vec2::from_angle(PI - 0.5 * alpha);
    let e = c + u * ri;
    let fc = e - u * re;
    let flank = |psi: f32| fc + Vec2::from_angle(u.to_angle() + psi) * re;
    let (mut lo, mut hi) = (-0.5 * PI, 0.0);
    for _ in 0..40 {
        let mid = 0.5 * (lo + hi);
        if flank(mid).length() > tip { lo = mid } else { hi = mid }
    }
    let mut end = 0.5 * (lo + hi);
    if flank(end).to_angle() > half * 0.92 {
        let (mut a, mut b) = (end, 0.0);
        for _ in 0..40 {
            let mid = 0.5 * (a + b);
            if flank(mid).to_angle() > half * 0.92 { a = mid } else { b = mid }
        }
        end = 0.5 * (a + b);
    }
    let seat = arc(c, ri, PI + 0.5 * alpha, PI - 0.5 * alpha, 6);
    let upper: Vec<Vec2> = (1..=4).map(|k| flank(end * k as f32 / 4.0)).collect();
    let mut gap: Vec<Vec2> = upper.iter().rev().map(|p| Vec2::new(p.x, -p.y)).collect();
    gap.extend_from_slice(&seat);
    gap.extend_from_slice(&upper);
    let tip_end = upper[upper.len() - 1];
    let mut out = Vec::new();
    for k in 0..teeth {
        let a = TAU * (k as f32 + 0.5) / z;
        out.extend(gap.iter().map(|p| Vec2::from_angle(a + p.to_angle()) * p.length()));
        let (from, to) = (a + tip_end.to_angle(), a + TAU / z - tip_end.to_angle());
        let r = tip_end.length();
        out.extend((1..3).map(|j| Vec2::from_angle(from + (to - from) * j as f32 / 3.0) * r));
    }
    out
}

#[derive(Clone, Debug)]
pub struct Sprocket {
    pub chain: &'static Chain,
    pub teeth: u32,
    pub duplex: bool,
    pub tip_diameter: f32,
    pub hub_diameter: f32,
    pub hub_length: f32,
    pub bore: HubBore,
    pub set_screws: Vec<f32>,
    pub finish: (&'static str, Material),
}

impl Sprocket {
    pub fn sample(rng: &mut Rng) -> Self {
        let chain = &CHAINS[if rng.chance(0.75) { rng.below(6) } else { 6 + rng.below(4) }];
        let p = chain.pitch * MM;
        let teeth = (rng.log_range(&(9.0..60.0)) as u32).clamp(9, 76);
        let teeth = teeth.min((PI / (p / (240.0 * MM)).asin()) as u32).max(9);
        Self::new(chain, teeth, rng)
    }

    pub fn new(chain: &'static Chain, teeth: u32, rng: &mut Rng) -> Self {
        let (p, d1) = (chain.pitch * MM, chain.roller * MM);
        let duplex = rng.chance(0.25);
        let z = teeth as f32;
        let d = p / (PI / z).sin();
        let tip = 0.5 * (d + p * (1.0 - 1.6 / z) - d1) + rng.range(&(0.2..0.5)) * 0.5 * (1.25 * p - p * (1.0 - 1.6 / z));
        let root = 0.5 * (d - d1);
        let hub_r = (0.5 * d - 0.68 * p).min(rng.range(&(0.28..0.4)) * d).max(0.6 * root.min(0.5 * d - 0.68 * p));
        let form_b = rng.chance(0.7);
        let hub_len = if form_b { (rng.range(&(0.18..0.32)) * d).clamp(10.0 * MM, 45.0 * MM) } else { 0.0 };
        let pilot = rng.chance(0.4);
        let bore = if pilot {
            HubBore { radius: (0.5 * rng.range(&(8.0..14.0)) * MM).min(0.4 * hub_r), key: None }
        } else {
            HubBore::sample(rng, hub_r, 0.85)
        };
        let set_screws = if form_b && !pilot && hub_takes_set_screws(hub_len, hub_r, bore) { sample_set_screws(rng) } else { Vec::new() };
        let finish = match rng.below(10) {
            0..=5 => gear_steel(rng),
            6 | 7 => ("C45, black", finish::black_oxide(rng)),
            8 => ("sintered steel", sintered_steel(rng)),
            _ => ("stainless", finish::stainless(rng, Grain::U)),
        };
        Self {
            chain,
            teeth,
            duplex,
            tip_diameter: 2.0 * tip / MM,
            hub_diameter: 2.0 * hub_r / MM,
            hub_length: hub_len / MM,
            bore,
            set_screws,
            finish,
        }
    }

    fn set_screws_fit(&self) -> bool {
        self.hub_length > 0.0 && hub_takes_set_screws(self.hub_length * MM, 0.5 * self.hub_diameter * MM, self.bore)
    }

    pub fn pitch_diameter(&self) -> f32 {
        self.chain.pitch_diameter(self.teeth)
    }

    pub fn width(&self) -> f32 {
        let b1 = self.chain.inner_width * MM;
        let bf = b1
            * if self.duplex {
                0.91
            } else if self.chain.pitch <= 12.7 {
                0.93
            } else {
                0.95
            };
        if self.duplex { self.chain.transverse * MM + bf } else { bf }
    }

    pub fn hub_span(&self) -> (f32, f32) {
        (0.0, self.width() + self.hub_length * MM)
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let chain = self.chain;
        let (p, d1, b1, pt) = (chain.pitch * MM, chain.roller * MM, chain.inner_width * MM, chain.transverse * MM);
        let (teeth, duplex) = (self.teeth, self.duplex);
        let z = teeth as f32;
        let d = p / (PI / z).sin();
        let tip = 0.5 * self.tip_diameter * MM;
        let root = 0.5 * (d - d1);
        let bf = b1
            * if duplex {
                0.91
            } else if p <= 12.7 * MM {
                0.93
            } else {
                0.95
            };
        let outline = sprocket_outline(teeth, p, d1, tip);

        let ba = (0.13 * p).min(0.3 * bf);
        let start = tip - 0.55 * (tip - root);
        let row = |y0: f32| -> Vec<Vec2> {
            let mut pts = Vec::new();
            for k in 0..=3 {
                let t = k as f32 / 3.0;
                pts.push(Vec2::new(start + (tip + 0.001 * MM - start) * (1.0 - (1.0 - t) * (1.0 - t)), y0 + ba * t));
            }
            for k in 0..=3 {
                let t = k as f32 / 3.0;
                pts.push(Vec2::new(start + (tip + 0.001 * MM - start) * (1.0 - t * t), y0 + bf - ba + ba * t));
            }
            pts
        };
        let mut rim = row(0.0);
        let width = if duplex {
            let between = 0.5 * d - 0.62 * p;
            rim.push(Vec2::new(between, bf));
            rim.push(Vec2::new(between, pt));
            rim.extend(row(pt));
            pt + bf
        } else {
            bf
        };
        let hub_r = 0.5 * self.hub_diameter * MM;
        let hub_len = self.hub_length * MM;
        let form_b = hub_len > 0.0;
        let bore = self.bore;
        let set_screw = set_screw_for(bore.radius);
        let wheel = Wheel {
            rim,
            teeth: Some(Polar::from_outline(&outline)),
            rim_inner: if form_b { hub_r } else { root - 0.3 * p },
            web: (0.0, width),
            hub: (if form_b { hub_r } else { root - 0.3 * p }, 0.0, width + hub_len),
            bore,
            holes: None,
            twist: None,
            throat: None,
            edge: (0.06 * bf).clamp(0.3 * MM, 1.0 * MM),
            fillet: 0.5 * MM,
            set_screws: if self.set_screws_fit() { self.set_screws.clone() } else { Vec::new() },
            set_screw: Some(set_screw),
        };
        let (material_name, finish) = self.finish.clone();
        let form = if form_b { "B" } else { "A" };
        let mut part = Part::new(
            "sprocket",
            format!("Sprocket {}-{} z{teeth} form {form}, {}, {material_name}", chain.name, if duplex { 2 } else { 1 }, bore.name()),
        );
        let slot = part.material(finish);
        wheel.add_to(&mut part, slot);
        part.symmetry(wheel.symmetry(teeth));
        part
    }
}

pub fn sprocket(rng: &mut Rng) -> Part {
    Sprocket::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VGroove {
    pub name: &'static str,
    pub datum_width: f32,
    pub c: f32,
    pub t: f32,
    pub e: f32,
    pub f: f32,
    pub small: f32,
    pub min: f32,
    pub max: f32,
}

pub const V_GROOVES: [VGroove; 4] = [
    VGroove { name: "SPZ", datum_width: 8.5, c: 2.0, t: 11.0, e: 12.0, f: 8.0, small: 80.0, min: 56.0, max: 250.0 },
    VGroove { name: "SPA", datum_width: 11.0, c: 2.75, t: 13.8, e: 15.0, f: 10.0, small: 118.0, min: 63.0, max: 280.0 },
    VGroove { name: "SPB", datum_width: 14.0, c: 3.5, t: 17.5, e: 19.0, f: 12.5, small: 190.0, min: 112.0, max: 315.0 },
    VGroove { name: "SPC", datum_width: 19.0, c: 4.8, t: 23.8, e: 25.5, f: 17.0, small: 315.0, min: 224.0, max: 400.0 },
];

#[allow(clippy::too_many_arguments)]
fn grooved_rim(
    outer: f32,
    grooves: u32,
    pitch: f32,
    edge: f32,
    top_half: f32,
    bottom_half: f32,
    depth: f32,
    fillet: f32,
    chamfer: f32,
) -> Vec<Vec2> {
    let width = 2.0 * edge + (grooves - 1) as f32 * pitch;
    let mut pts = vec![(Vec2::new(outer - chamfer, 0.0), Corner::Sharp), (Vec2::new(outer, chamfer), Corner::Sharp)];
    for g in 0..grooves {
        let c = edge + g as f32 * pitch;
        let lip = Corner::Chamfer(0.15 * (pitch - 2.0 * top_half).max(0.2 * MM));
        pts.push((Vec2::new(outer, c - top_half), lip));
        pts.push((Vec2::new(outer - depth, c - bottom_half), Corner::Fillet(fillet)));
        pts.push((Vec2::new(outer - depth, c + bottom_half), Corner::Fillet(fillet)));
        pts.push((Vec2::new(outer, c + top_half), lip));
    }
    pts.push((Vec2::new(outer, width - chamfer), Corner::Sharp));
    pts.push((Vec2::new(outer - chamfer, width), Corner::Sharp));
    let (p, c): (Vec<Vec2>, Vec<Corner>) = pts.into_iter().unzip();
    rounded(&p, &c, false)
}

#[derive(Clone, Debug)]
pub struct PulleyBody {
    pub solid: bool,
    pub hub_diameter: f32,
    pub hub_below: f32,
    pub hub_above: f32,
    pub web: (f32, f32),
    pub bore: HubBore,
    pub set_screws: Vec<f32>,
}

impl PulleyBody {
    fn sample(rng: &mut Rng, rim_inner: f32, outer: f32, width: f32) -> Self {
        let large = outer > 70.0 * MM;
        let hub_r = (outer * rng.range(&(0.32..0.45))).max(10.0 * MM).min(rim_inner - 3.0 * MM).max(0.3 * rim_inner);
        let web = if large {
            let t = (width * rng.range(&(0.25..0.45))).max(6.0 * MM).min(width);
            let off = if rng.chance(0.6) { 0.5 * (width - t) } else { 0.0 };
            (off, off + t)
        } else {
            (0.0, width)
        };
        let solid = !large && rng.chance(0.5);
        let (hub_lo, hub_hi) = if solid {
            (0.0, width)
        } else {
            let extra = if rng.chance(0.5) { rng.range(&(0.0..0.5)) * width } else { 0.0 };
            if rng.chance(0.75) { (0.0, width + extra) } else { (-0.5 * extra, width + 0.5 * extra) }
        };
        let bore = HubBore::sample(rng, if solid { 0.6 * rim_inner } else { hub_r }, 0.7);
        let mut body = Self {
            solid,
            hub_diameter: 2.0 * hub_r / MM,
            hub_below: -hub_lo / MM,
            hub_above: (hub_hi - width) / MM,
            web: (web.0 / MM, web.1 / MM),
            bore,
            set_screws: Vec::new(),
        };
        if body.set_screws_fit(width) {
            body.set_screws = sample_set_screws(rng);
        }
        body
    }

    fn set_screws_fit(&self, width: f32) -> bool {
        let set_screw = set_screw_for(self.bore.radius);
        let protrusion = width + self.hub_above * MM - self.web.1 * MM;
        !self.solid && protrusion > 1.8 * set_screw.0 && 0.5 * self.hub_diameter * MM - self.bore.radius > set_screw.0
    }

    fn hub_span(&self, width: f32) -> (f32, f32) {
        if self.solid { (0.0, width) } else { (-self.hub_below * MM, width + self.hub_above * MM) }
    }

    fn set_screw_seats(&self, width: f32) -> Vec<SetScrewSeat> {
        if !self.set_screws_fit(width) {
            return Vec::new();
        }
        let (_, top) = self.hub_span(width);
        set_screw_seats(&self.set_screws, 0.5 * self.hub_diameter * MM, self.bore.radius, 0.5 * (self.web.1 * MM + top))
    }

    fn wheel(&self, rng: &mut Rng, rim: Vec<Vec2>, rim_inner: f32, outer: f32, cast: bool) -> Wheel {
        let width = rim[rim.len() - 1].y;
        let large = outer > 70.0 * MM;
        let hub_r = 0.5 * self.hub_diameter * MM;
        let (hub_lo, hub_hi) = self.hub_span(width);
        let holes = (large && rng.chance(if cast { 0.6 } else { 0.4 })).then(|| {
            let span = rim_inner - hub_r;
            let count = rng.count(&(4..7));
            let at = hub_r + 0.5 * span;
            (count, (0.5 * span).min(0.75 * TAU * at / count as f32 - 4.0 * MM), at)
        });
        let set_screw = set_screw_for(self.bore.radius);
        Wheel {
            rim,
            teeth: None,
            rim_inner: if self.solid { hub_r } else { rim_inner },
            web: if large { (self.web.0 * MM, self.web.1 * MM) } else { (0.0, width) },
            hub: (hub_r, hub_lo, hub_hi),
            bore: self.bore,
            holes,
            twist: None,
            throat: None,
            edge: (0.04 * width).clamp(0.4 * MM, 1.2 * MM),
            fillet: if cast { rng.range(&(1.5..4.0)) * MM } else { 0.6 * MM },
            set_screws: if self.set_screws_fit(width) { self.set_screws.clone() } else { Vec::new() },
            set_screw: Some(set_screw),
        }
    }
}

fn pulley_finish(rng: &mut Rng, cast: bool) -> (&'static str, Material) {
    if cast {
        match rng.below(3) {
            0 => cast_body(rng),
            1 => {
                let black = Vec3::splat(rng.range(&(0.02..0.04)));
                ("EN-GJL-200, painted black", finish::paint(rng, black))
            }
            _ => ("EN-GJL-200, phosphated", finish::phosphated(rng)),
        }
    } else if rng.chance(0.5) {
        hub_aluminium(rng)
    } else {
        ("steel", finish::machined_steel(rng, Grain::U))
    }
}

#[derive(Clone, Debug)]
pub struct VBeltPulley {
    pub groove: &'static VGroove,
    pub datum: f32,
    pub grooves: u32,
    pub cast: bool,
    pub rim: f32,
    pub body: PulleyBody,
    pub finish: (&'static str, Material),
}

impl VBeltPulley {
    pub fn sample(rng: &mut Rng) -> Self {
        let groove = &V_GROOVES[match rng.below(10) {
            0..=3 => 0,
            4..=7 => 1,
            8 => 2,
            _ => 3,
        }];
        let datum = rng.log_range(&(groove.min..groove.max)).round();
        let grooves = (rng.below(4) as u32 + 1).min(if datum > 200.0 { 3 } else { 4 });
        Self::new(groove, datum, grooves, rng)
    }

    pub fn new(groove: &'static VGroove, datum: f32, grooves: u32, rng: &mut Rng) -> Self {
        let cast = rng.chance(0.75);
        let rim = rng.range(&(3.0..7.0));
        let outer = 0.5 * (datum + 2.0 * groove.c) * MM;
        let rim_inner = outer - groove.t * MM - rim * MM;
        let width = (2.0 * groove.f + (grooves.max(1) - 1) as f32 * groove.e) * MM;
        let body = PulleyBody::sample(rng, rim_inner, outer, width);
        let finish = pulley_finish(rng, cast);
        Self { groove, datum, grooves, cast, rim, body, finish }
    }

    pub fn datum_diameter(&self) -> f32 {
        self.datum * MM
    }

    pub fn outer_diameter(&self) -> f32 {
        (self.datum + 2.0 * self.groove.c) * MM
    }

    pub fn width(&self) -> f32 {
        (2.0 * self.groove.f + (self.grooves - 1) as f32 * self.groove.e) * MM
    }

    pub fn hub_span(&self) -> (f32, f32) {
        self.body.hub_span(self.width())
    }

    pub fn set_screw_seats(&self) -> Vec<SetScrewSeat> {
        self.body.set_screw_seats(self.width())
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let g = self.groove;
        let (datum, grooves) = (self.datum, self.grooves);
        let angle = if datum <= g.small { 34f32 } else { 38.0 }.to_radians();
        let outer = 0.5 * self.outer_diameter();
        let top_half = 0.5 * g.datum_width * MM + g.c * MM * (0.5 * angle).tan();
        let depth = g.t * MM;
        let bottom_half = (top_half - depth * (0.5 * angle).tan()).max(0.2 * top_half);
        let rim = grooved_rim(outer, grooves, g.e * MM, g.f * MM, top_half, bottom_half, depth, 0.8 * MM, 0.8 * MM);
        let rim_inner = outer - depth - self.rim * MM;
        let wheel = self.body.wheel(rng, rim, rim_inner, outer, self.cast);
        let (material, finish) = self.finish.clone();
        let mut part =
            Part::new("v_belt_pulley", format!("V-belt pulley {datum:.0}×{grooves} {}, {}, {material}", g.name, wheel.bore.name()));
        let slot = part.material(finish);
        wheel.add_to(&mut part, slot);
        part.symmetry(wheel.symmetry(0));
        part
    }
}

pub fn v_belt_pulley(rng: &mut Rng) -> Part {
    VBeltPulley::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PolyVSection {
    pub name: &'static str,
    pub pitch: f32,
    pub depth: f32,
    pub min: f32,
    pub max: f32,
}

pub const POLY_V: [PolyVSection; 4] = [
    PolyVSection { name: "PH", pitch: 1.6, depth: 1.6, min: 15.0, max: 60.0 },
    PolyVSection { name: "PJ", pitch: 2.34, depth: 2.4, min: 20.0, max: 120.0 },
    PolyVSection { name: "PK", pitch: 3.56, depth: 3.5, min: 45.0, max: 200.0 },
    PolyVSection { name: "PL", pitch: 4.7, depth: 4.9, min: 75.0, max: 250.0 },
];

#[derive(Clone, Debug)]
pub struct PolyVPulley {
    pub section: &'static PolyVSection,
    pub diameter: f32,
    pub ribs: u32,
    pub edge: f32,
    pub cast: bool,
    pub rim: f32,
    pub body: PulleyBody,
    pub finish: (&'static str, Material),
}

impl PolyVPulley {
    pub fn sample(rng: &mut Rng) -> Self {
        let section = &POLY_V[[0, 1, 1, 2, 3][rng.below(5)]];
        let outer = 0.5 * rng.log_range(&(section.min..section.max));
        let ribs = rng.count(&(3..17)).min((1.4 * outer / section.pitch) as u32).max(3);
        Self::new(section, 2.0 * outer, ribs, rng)
    }

    pub fn new(section: &'static PolyVSection, diameter: f32, ribs: u32, rng: &mut Rng) -> Self {
        let p = section.pitch * MM;
        let edge = (0.5 * p + rng.range(&(1.0..3.0)) * MM) / MM;
        let cast = rng.chance(0.3);
        let rim = rng.range(&(2.0..5.0));
        let outer = 0.5 * diameter * MM;
        let rim_inner = outer - section.depth * MM - rim * MM;
        let width = 2.0 * edge * MM + (ribs.max(1) - 1) as f32 * p;
        let body = PulleyBody::sample(rng, rim_inner, outer, width);
        let finish = pulley_finish(rng, cast);
        Self { section, diameter, ribs, edge, cast, rim, body, finish }
    }

    pub fn outer_diameter(&self) -> f32 {
        self.diameter * MM
    }

    pub fn width(&self) -> f32 {
        2.0 * self.edge * MM + (self.ribs - 1) as f32 * self.section.pitch * MM
    }

    pub fn hub_span(&self) -> (f32, f32) {
        self.body.hub_span(self.width())
    }

    pub fn set_screw_seats(&self) -> Vec<SetScrewSeat> {
        self.body.set_screw_seats(self.width())
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let section = self.section;
        let outer = 0.5 * self.outer_diameter();
        let ribs = self.ribs;
        let (p, h) = (section.pitch * MM, section.depth * MM);
        let top_half = 0.5 * p - 0.1 * p;
        let bottom_half = (top_half - h * 20f32.to_radians().tan()).max(0.06 * p);
        let rim = grooved_rim(outer, ribs, p, self.edge * MM, top_half, bottom_half, h, 0.15 * p, 0.5 * MM);
        let rim_inner = outer - h - self.rim * MM;
        let wheel = self.body.wheel(rng, rim, rim_inner, outer, self.cast);
        let (material, finish) = self.finish.clone();
        let d = 2.0 * outer / MM;
        let mut part =
            Part::new("poly_v_pulley", format!("V-ribbed pulley {} {ribs} ribs, Ø{d:.0}, {}, {material}", section.name, wheel.bore.name()));
        let slot = part.material(finish);
        wheel.add_to(&mut part, slot);
        part.symmetry(wheel.symmetry(0));
        part
    }
}

pub fn poly_v_pulley(rng: &mut Rng) -> Part {
    PolyVPulley::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TimingProfile {
    pub name: &'static str,
    pub pitch: f32,
    pub depth: f32,
    pub groove: f32,
    pub offset: f32,
    pub round: bool,
}

const fn profile(name: &'static str, pitch: f32, depth: f32, groove: f32, offset: f32, round: bool) -> TimingProfile {
    TimingProfile { name, pitch, depth, groove, offset, round }
}

pub const TIMING: [TimingProfile; 7] = [
    profile("3M", 3.0, 1.14, 1.9, 0.381, true),
    profile("5M", 5.0, 2.06, 3.05, 0.5715, true),
    profile("8M", 8.0, 3.36, 5.15, 0.686, true),
    profile("T5", 5.0, 1.25, 2.95, 0.3, false),
    profile("T10", 10.0, 2.6, 6.05, 0.6, false),
    profile("AT5", 5.0, 1.25, 3.3, 0.75, false),
    profile("AT10", 10.0, 2.6, 6.6, 1.25, false),
];

pub const GT2: TimingProfile = profile("2GT", 2.0, 0.75, 1.3, 0.254, true);

impl TimingProfile {
    pub fn named(name: &str) -> Option<&'static TimingProfile> {
        std::iter::once(&GT2).chain(TIMING.iter()).find(|p| p.name == name)
    }
}

pub fn timing_outline(teeth: u32, outer: f32, depth: f32, width: f32, round: bool) -> Vec<Vec2> {
    let z = teeth as f32;
    let pitch_angle = TAU / z;
    let half_w = 0.5 * width / outer;
    let bottom = outer - depth;
    let mut pts = Vec::new();
    let mut corners = Vec::new();
    for k in 0..teeth {
        let polar = |angle: f32, r: f32| Vec2::from_angle(angle) * r;
        let g = pitch_angle * (k as f32 + 0.5);
        let (land0, land1) = (g - pitch_angle + half_w, g - half_w);
        for j in 1..=3 {
            pts.push(polar(land0 + (land1 - land0) * j as f32 / 4.0, outer));
            corners.push(Corner::Sharp);
        }
        if round {
            pts.extend([
                polar(g - half_w, outer),
                polar(g - 0.7 * half_w, bottom),
                polar(g + 0.7 * half_w, bottom),
                polar(g + half_w, outer),
            ]);
            corners.extend([
                Corner::Fillet(0.25 * depth),
                Corner::Fillet(0.75 * depth),
                Corner::Fillet(0.75 * depth),
                Corner::Fillet(0.25 * depth),
            ]);
        } else {
            let bottom_half = half_w - depth * 25f32.to_radians().tan() / outer;
            pts.extend([
                polar(g - half_w, outer),
                polar(g - bottom_half, bottom),
                polar(g + bottom_half, bottom),
                polar(g + half_w, outer),
            ]);
            corners.extend([
                Corner::Fillet(0.3 * depth),
                Corner::Fillet(0.25 * depth),
                Corner::Fillet(0.25 * depth),
                Corner::Fillet(0.3 * depth),
            ]);
        }
    }
    rounded(&pts, &corners, true)
}

#[derive(Clone, Debug)]
pub struct TimingPulley {
    pub profile: &'static TimingProfile,
    pub teeth: u32,
    pub belt_width: f32,
    pub face: f32,
    pub flanges: u32,
    pub flange_thickness: f32,
    pub flange_diameter: f32,
    pub hub_diameter: f32,
    pub hub_length: f32,
    pub bore: HubBore,
    pub set_screws: Vec<f32>,
    pub finish: (&'static str, Material),
}

impl TimingPulley {
    pub fn sample(rng: &mut Rng) -> Self {
        let profile = rng.choose(&TIMING);
        let teeth = (rng.log_range(&(14.0..72.0)) as u32).max(if profile.pitch >= 8.0 { 22 } else { 14 });
        Self::new(profile, teeth, rng)
    }

    pub fn new(profile: &'static TimingProfile, teeth: u32, rng: &mut Rng) -> Self {
        let pitch = profile.pitch;
        let belt_width = *rng.choose(&if pitch <= 3.0 {
            [6.0, 9.0, 9.0, 15.0]
        } else if pitch <= 5.0 {
            [10.0, 15.0, 16.0, 25.0]
        } else {
            [20.0, 25.0, 30.0, 50.0]
        });
        let outer = 0.5 * teeth as f32 * pitch / PI - profile.offset;
        let flanges = match rng.below(10) {
            0..=4 => 2,
            5..=7 => 1,
            _ => 0,
        };
        let face = belt_width + rng.range(&(1.0..3.0));
        let flange_thickness = rng.range(&(1.0..1.6));
        let root = (outer - profile.depth) * MM;
        let hub_r = (root * rng.range(&(0.6..0.85))).max(root - 12.0 * MM).min(root - 1.5 * MM).max(5.0 * MM).min(root - 0.8 * MM);
        let hub_length = rng.range(&(6.0..16.0));
        let bore = HubBore::sample(rng, hub_r, 0.4);
        let set_screws = if hub_takes_set_screws(hub_length * MM, hub_r, bore) {
            if rng.chance(0.6) { vec![0.0, 0.5 * PI] } else { vec![0.0] }
        } else {
            Vec::new()
        };
        let finish = if rng.chance(0.7) { hub_aluminium(rng) } else { ("steel", finish::machined_steel(rng, Grain::U)) };
        Self {
            profile,
            teeth,
            belt_width,
            face,
            flanges,
            flange_thickness,
            flange_diameter: 2.0 * (outer + rng.range(&(1.5..3.5)) + 0.02 * outer),
            hub_diameter: 2.0 * hub_r / MM,
            hub_length,
            bore,
            set_screws,
            finish,
        }
    }

    pub fn gt2(teeth: u32, bore: f32, rng: &mut Rng) -> Self {
        let pd = teeth as f32 * GT2.pitch / PI;
        Self {
            profile: &GT2,
            teeth,
            belt_width: 6.0,
            face: 7.0,
            flanges: 2,
            flange_thickness: 1.0,
            flange_diameter: pd + 3.5,
            hub_diameter: (pd + 3.5).max(bore + 7.5),
            hub_length: 7.0,
            bore: HubBore::plain(bore),
            set_screws: vec![0.0, 0.5 * PI],
            finish: hub_aluminium(rng),
        }
    }

    fn root(&self) -> f32 {
        (0.5 * self.pitch_diameter() / MM - self.profile.offset - self.profile.depth) * MM
    }

    fn collar(&self) -> bool {
        0.5 * self.hub_diameter * MM > self.root() - 0.8 * MM + 1e-6
    }

    fn set_screws_fit(&self) -> bool {
        hub_takes_set_screws(self.hub_length * MM, 0.5 * self.hub_diameter * MM, self.bore)
    }

    pub fn pitch_diameter(&self) -> f32 {
        self.teeth as f32 * self.profile.pitch * MM / PI
    }

    pub fn outer_diameter(&self) -> f32 {
        self.pitch_diameter() - 2.0 * self.profile.offset * MM
    }

    pub fn face_span(&self) -> (f32, f32) {
        (0.0, self.face * MM)
    }

    pub fn hub_span(&self) -> (f32, f32) {
        let start = self.face * MM + if self.flanges == 2 && self.collar() { self.flange_thickness * MM } else { 0.0 };
        (start, start + self.hub_length * MM)
    }

    pub fn set_screw_seats(&self) -> Vec<SetScrewSeat> {
        if !self.set_screws_fit() {
            return Vec::new();
        }
        let (y0, y1) = self.hub_span();
        set_screw_seats(&self.set_screws, 0.5 * self.hub_diameter * MM, self.bore.radius, 0.5 * (y0 + y1))
    }

    pub fn belt_teeth(a: &TimingPulley, b: &TimingPulley, center: f32) -> f32 {
        belt_length(a.pitch_diameter(), b.pitch_diameter(), center) / (a.profile.pitch * MM)
    }

    pub fn center_distance(a: &TimingPulley, b: &TimingPulley, teeth: u32) -> f32 {
        belt_center_distance(a.pitch_diameter(), b.pitch_diameter(), teeth as f32 * a.profile.pitch * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let profile = self.profile;
        let (teeth, belt_width) = (self.teeth, self.belt_width);
        let outer = 0.5 * self.outer_diameter();
        let depth = profile.depth * MM;
        let outline = timing_outline(teeth, outer, depth, profile.groove * MM, profile.round);
        let flanges = self.flanges;
        let face = self.face * MM;
        let flange_t = self.flange_thickness * MM;
        let rim = vec![
            Vec2::new(outer - 0.3 * MM, 0.0),
            Vec2::new(outer + 0.001 * MM, 0.3 * MM),
            Vec2::new(outer + 0.001 * MM, face - 0.3 * MM),
            Vec2::new(outer - 0.3 * MM, face),
        ];
        let root = outer - depth;
        let collar = self.collar();
        let hub_r = 0.5 * self.hub_diameter * MM;
        let hub_len = self.hub_length * MM;
        let bore = self.bore;
        let set_screw = set_screw_for(bore.radius);
        let set_screws = if self.set_screws_fit() { self.set_screws.clone() } else { Vec::new() };
        let wheel = Wheel {
            rim,
            teeth: Some(Polar::from_outline(&outline)),
            rim_inner: root - 0.2 * MM,
            web: (0.0, face),
            hub: if collar { (root - 0.2 * MM, 0.0, face) } else { (hub_r, 0.0, face + hub_len) },
            bore,
            holes: None,
            twist: None,
            throat: None,
            edge: 0.4 * MM,
            fillet: 0.4 * MM,
            set_screws: if collar { Vec::new() } else { set_screws.clone() },
            set_screw: Some(set_screw),
        };
        let (material, finish) = self.finish.clone();
        let mut part = Part::new(
            "timing_pulley",
            format!(
                "Timing pulley {teeth}-{}-{belt_width:.0}{}, {}, {material}",
                profile.name,
                if flanges > 0 { " flanged" } else { "" },
                bore.name()
            ),
        );
        let slot = part.material(finish);
        let (shapes, mut hulls) = wheel.build();
        for s in &shapes {
            part.add(slot, s);
        }
        let mut symmetry = wheel.symmetry(teeth);
        if collar {
            let (y0, y1) = self.hub_span();
            let e = 0.4 * MM;
            let hub = Wheel {
                rim: vec![Vec2::new(hub_r - e, y0), Vec2::new(hub_r, y0 + e), Vec2::new(hub_r, y1 - e), Vec2::new(hub_r - e, y1)],
                teeth: None,
                rim_inner: hub_r,
                web: (y0, y1),
                hub: (hub_r, y0, y1),
                bore,
                holes: None,
                twist: None,
                throat: None,
                edge: e,
                fillet: 0.4 * MM,
                set_screws,
                set_screw: Some(set_screw),
            };
            let (shapes, more) = hub.build();
            for s in &shapes {
                part.add(slot, s);
            }
            hulls.extend(more);
            symmetry = if hub.set_screws.is_empty() && bore.key.is_none() { Symmetry::cyclic(Vec3::Y, teeth) } else { Symmetry::none() };
        }
        if flanges > 0 {
            let flange = part.material(if rng.chance(0.6) { finish::zinc_plated(rng) } else { finish::machined_steel(rng, Grain::U) });
            let r_out = 0.5 * self.flange_diameter * MM;
            let inner = if collar { (root - 0.8 * MM).max(bore.radius + 0.3 * MM) } else { hub_r };
            let segments = segments_for(r_out);
            let mut put = |y0: f32, y1: f32| {
                part.add(flange, &tube(inner, r_out, y0, y1, 0.3 * flange_t, segments));
                hulls.extend(hull::ring(inner, r_out, y0, y1, 8));
            };
            put(-flange_t, 0.0);
            if flanges == 2 {
                put(face, face + flange_t);
            }
        }
        part.hulls(hulls);
        part.symmetry(symmetry);
        part
    }
}

pub fn timing_pulley(rng: &mut Rng) -> Part {
    TimingPulley::sample(rng).build(rng)
}
