use std::f32::consts::{PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::{ral, shifted};
use crate::finish::{self, Grain};
use crate::hull::Hull;
use crate::mesh::{Shape, arc, bent, circle, densify, plate_xz, prism, rect, rounded_box, rounded_rect, strip, sweep};
use crate::metric::{self, MM};
use crate::{Joint, Part, hull};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DinRailFinish {
    ZincPlated,
    YellowZinc,
    Aluminium,
    Stainless,
}

#[derive(Clone, Copy, Debug)]
pub struct DinRail {
    pub deep: bool,
    pub length: f32,
    pub slots: Option<(f32, f32, f32)>,
    pub first_slot: Option<f32>,
    pub finish: DinRailFinish,
}

impl DinRail {
    pub fn sample(rng: &mut Rng) -> Self {
        let length = rng.range(&(50.0..300.0)).round() * MM;
        Self::new(length, rng)
    }

    pub fn new(length: f32, rng: &mut Rng) -> Self {
        let deep = rng.chance(0.2);
        let slots = match rng.below(5) {
            0 => None,
            1 | 2 => Some((25.0, 5.2, 36.0)),
            3 => Some((15.0, 5.2, 25.0)),
            _ => Some((18.0, 6.2, 25.0)),
        };
        let finish = match rng.below(10) {
            0..=5 => DinRailFinish::ZincPlated,
            6 | 7 => DinRailFinish::YellowZinc,
            8 => DinRailFinish::Aluminium,
            _ => DinRailFinish::Stainless,
        };
        let pitch = slots.map_or(25.0, |(_, _, p)| p) * MM;
        let first_slot = if rng.chance(0.5) { None } else { Some(rng.range(&(0.0..pitch))) };
        Self { deep, length, slots, first_slot, finish }
    }

    pub fn depth(&self) -> f32 {
        if self.deep { 15.0 * MM } else { 7.5 * MM }
    }

    pub fn slot_centers(&self) -> Vec<Vec3> {
        let Some((slot_l, _, pitch)) = self.slots else { return Vec::new() };
        let (slot_l, pitch) = (slot_l * MM, pitch * MM);
        let mut z = self.first_slot.unwrap_or((0.5 * self.length) % pitch);
        let mut centers = Vec::new();
        while z < self.length {
            if z - 0.5 * slot_l > 1.5 * MM && z + 0.5 * slot_l < self.length - 1.5 * MM {
                centers.push(Vec3::new(0.0, 0.0, z));
            }
            z += pitch;
        }
        centers
    }

    pub fn mount(&self, along: f32) -> Affine3A {
        Affine3A::from_cols(glam::Vec3A::Z, glam::Vec3A::X, glam::Vec3A::Y, glam::Vec3A::new(0.0, self.depth(), along))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        rail(self, rng)
    }

    pub fn shape(&self) -> (Shape, Vec<Hull>) {
        let (h, t, length) = (self.depth(), self.sheet(), self.length);
        let bend_r = 1.2 * t;
        let wall = 13.5 * MM - 0.5 * t;
        let side_from = wall - bend_r - 1.5 * MM;
        let centerline = bent(
            &[Vec2::new(side_from, 0.5 * t), Vec2::new(wall, 0.5 * t), Vec2::new(wall, h - 0.5 * t), Vec2::new(17.5 * MM, h - 0.5 * t)],
            bend_r,
        );
        let side = prism(&strip(&densify(&centerline, 1.0 * MM, false), t), &[], 0.0, length, 0.0);
        let mut shape = side.clone();
        shape.append_at(&side, Affine3A::from_scale(Vec3::new(-1.0, 1.0, 1.0)));
        let mut holes = Vec::new();
        if let Some((slot_l, slot_w, _)) = self.slots {
            let (slot_l, slot_w) = (slot_l * MM, slot_w * MM);
            for c in self.slot_centers() {
                holes.push(shifted(&rounded_rect(Vec2::new(slot_w, slot_l), 0.5 * slot_w - 0.01 * MM), Vec2::new(0.0, c.z)));
            }
        }
        let base = rect(Vec2::new(-side_from, 0.0), Vec2::new(side_from, length));
        shape.append(&plate_xz(&base, &holes, 0.0, t, 0.0));
        let mut hulls = vec![hull::cuboid(Vec3::new(-wall - 0.5 * t, 0.0, 0.0), Vec3::new(wall + 0.5 * t, t, length))];
        for s in [-1.0, 1.0] {
            let (a, b) = (s * (wall - 0.5 * t), s * (wall + 0.5 * t));
            hulls.push(hull::cuboid(Vec3::new(a.min(b), 0.0, 0.0), Vec3::new(a.max(b), h, length)));
            let (a, b) = (s * (wall - 0.5 * t), s * 17.5 * MM);
            hulls.push(hull::cuboid(Vec3::new(a.min(b), h - t, 0.0), Vec3::new(a.max(b), h, length)));
        }
        (shape, hulls)
    }

    pub fn sheet(&self) -> f32 {
        if self.deep { 1.5 * MM } else { 1.0 * MM }
    }
}

pub fn din_rail(rng: &mut Rng) -> Part {
    DinRail::sample(rng).build(rng)
}

fn rail(s: &DinRail, rng: &mut Rng) -> Part {
    let DinRail { deep, length, slots, .. } = *s;
    let (finish_name, material) = match s.finish {
        DinRailFinish::ZincPlated => ("zinc plated", finish::zinc_plated(rng)),
        DinRailFinish::YellowZinc => ("yellow zinc", finish::yellow_zinc(rng)),
        DinRailFinish::Aluminium => ("aluminium", finish::aluminium(rng, Grain::U)),
        DinRailFinish::Stainless => ("stainless", finish::stainless(rng, Grain::U)),
    };
    let mut part = Part::new(
        "din_rail",
        format!(
            "DIN rail TS35×{} EN 60715, {} mm, {}, {finish_name}",
            if deep { "15" } else { "7.5" },
            (length / MM).round(),
            match slots {
                Some((l, w, _)) => format!("slotted {l}×{w}"),
                None => "unperforated".into(),
            }
        ),
    );
    let steel = part.material(material);
    let (shape, hulls) = s.shape();
    part.add(steel, &shape);
    part.hulls(hulls);
    if s.first_slot.is_none() || slots.is_none() {
        part.symmetry(Symmetry::cyclic(Vec3::Y, 2).transformed(Affine3A::from_translation(Vec3::new(0.0, 0.0, 0.5 * length))));
    }
    part
}

fn tie_color(rng: &mut Rng) -> (&'static str, Vec3) {
    match rng.below(10) {
        0..=4 => ("natural", Vec3::new(0.78, 0.75, 0.62)),
        5..=8 => ("black", Vec3::splat(0.018)),
        _ => *rng.choose(&[("red", ral::RED), ("blue", ral::BLUE), ("yellow", ral::YELLOW), ("green", ral::GREEN)]),
    }
}

pub fn cable_tie_mount(rng: &mut Rng) -> Part {
    if rng.chance(0.45) {
        return PClip::sample(rng).build(rng);
    }
    TieMount::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug)]
pub struct TieMount {
    pub size: f32,
    pub color: (&'static str, Vec3),
    pub adhesive: bool,
}

impl TieMount {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = *rng.choose(&[19.0, 19.0, 25.0, 28.0]) * MM;
        Self { size, color: tie_color(rng), adhesive: rng.chance(0.7) }
    }

    pub fn hole_diameter(&self) -> f32 {
        if self.size < 25.0 * MM { 3.6 * MM } else { 4.6 * MM }
    }

    pub fn tie_width(&self) -> f32 {
        if self.size < 25.0 * MM { 5.2 * MM } else { 9.2 * MM }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        tie_mount(self, rng)
    }
}

fn tie_mount(spec: &TieMount, rng: &mut Rng) -> Part {
    let TieMount { color: (color_name, color), adhesive, .. } = *spec;
    let size = metric::mm(spec.size, 2);
    let s = spec.size;
    let mut part = Part::new(
        "cable_tie_mount",
        format!("Cable tie mount {size}×{size} mm, PA66 {color_name}{}", if adhesive { ", adhesive" } else { "" }),
    );
    let nylon = part.material(Material::plastic(color * rng.range(&(0.92..1.04)), rng.range(&(0.3..0.5))));
    let mm = MM;
    let base_t = rng.range(&(1.6..2.4)) * mm;
    let channel = spec.tie_width();
    let clear = rng.range(&(1.8..2.6)) * mm;
    let roof_t = rng.range(&(1.2..1.8)) * mm;
    let hole_r = 0.5 * spec.hole_diameter();
    let hole = |r: f32| circle(r, 24);
    let mut y = 0.0;
    if adhesive {
        let foam = part.material(Material::plastic(Vec3::new(0.85, 0.85, 0.82), 0.8));
        let pad = rounded_rect(Vec2::new(s - 0.4 * mm, s - 0.4 * mm), 1.0 * mm);
        part.add(foam, &plate_xz(&pad, &[], 0.0, 0.8 * mm, 0.0));
        y = 0.8 * mm;
    }
    part.add(nylon, &plate_xz(&rounded_rect(Vec2::splat(s), 1.5 * mm), &[hole(hole_r)], y, y + base_t, 0.5 * base_t));
    let post = 0.5 * (s - channel) - 1.0 * mm;
    let roof = s - 2.0 * mm;
    let y1 = y + base_t;
    for (sx, sz) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
        let c = Vec2::new(sx, sz) * (0.5 * channel + 0.5 * post);
        part.add(nylon, &plate_xz(&shifted(&rounded_rect(Vec2::splat(post), 0.6 * mm), c), &[], y1 - 0.1 * mm, y1 + clear + 0.1 * mm, 0.0));
    }
    let roof_outline = rounded_rect(Vec2::splat(roof), 2.0 * mm);
    part.add(nylon, &plate_xz(&roof_outline, &[hole(hole_r + 0.6 * mm)], y1 + clear, y1 + clear + roof_t, 0.45 * roof_t));
    part.hull(hull::cuboid(Vec3::new(-0.5 * s, 0.0, -0.5 * s), Vec3::new(0.5 * s, y1, 0.5 * s)));
    part.hull(hull::cuboid(Vec3::new(-0.5 * roof, y1, -0.5 * roof), Vec3::new(0.5 * roof, y1 + clear + roof_t, 0.5 * roof)));
    part.symmetry(Symmetry::cyclic(Vec3::Y, 4));
    part
}

#[derive(Clone, Copy, Debug)]
pub struct PClip {
    pub d: f32,
    pub band: f32,
    pub stainless: bool,
    pub lining: f32,
}

impl PClip {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::for_diameter(*rng.choose(&[6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 20.0, 25.0, 30.0, 40.0]) * MM, rng)
    }

    pub fn for_diameter(d: f32, rng: &mut Rng) -> Self {
        let band = if d <= 10.0 * MM { *rng.choose(&[9.0, 12.0]) } else { *rng.choose(&[12.0, 15.0, 20.0]) } * MM;
        Self { d, band, stainless: rng.chance(0.4), lining: rng.range(&(1.5..2.5)) * MM }
    }

    fn band_t(&self) -> f32 {
        if self.d < 20.0 * MM { 0.6 * MM } else { 0.8 * MM }
    }

    pub fn bore(&self) -> Vec3 {
        let t = self.band_t();
        Vec3::new(0.0, 0.5 * self.d + self.lining + t, 0.0)
    }

    pub fn screw_hole(&self) -> (Vec3, f32) {
        let tab = (6.0 * MM + 1.6 * self.band).max(12.0 * MM);
        let x = tab - 0.5 * self.band.max(8.0 * MM);
        (Vec3::new(x, -0.5 * self.band_t(), 0.0), if self.d < 16.0 * MM { 5.3 * MM } else { 6.4 * MM })
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        p_clip(self, rng)
    }
}

fn p_clip(s: &PClip, rng: &mut Rng) -> Part {
    let stainless = s.stainless;
    let mut part = Part::new(
        "cable_tie_mount",
        format!(
            "P-clip DIN 3016 Ø{}×{} mm, EPDM lined, {}",
            metric::mm(s.d, 2),
            metric::mm(s.band, 2),
            if stainless { "stainless W4" } else { "zinc plated W1" }
        ),
    );
    let (d, band_w) = (s.d / MM, s.band / MM);
    let steel = part.material(if stainless { finish::stainless(rng, Grain::U) } else { finish::zinc_plated(rng) });
    let rubber = part.material(finish::rubber(rng, Vec3::splat(0.025)));
    let mm = MM;
    let t = s.band_t();
    let rubber_t = s.lining;
    let w = band_w * mm;
    let r = 0.5 * d * mm + rubber_t + 0.5 * t;
    let tab = (6.0 * mm + 1.6 * band_w * mm).max(12.0 * mm);
    let center = Vec2::new(0.0, r + 0.5 * t);
    let steps = 72;
    let mut path: Vec<Vec3> = vec![Vec3::new(tab, 0.0, 0.0)];
    path.extend((0..=steps).map(|k| {
        let f = k as f32 / steps as f32;
        let a = -PI / 2.0 - f * TAU * 0.97;
        let rr = r + 0.5 * t - (t + 0.05 * mm) * f.powi(3);
        (center + Vec2::from_angle(a) * rr - Vec2::new(0.0, 0.5 * t)).extend(0.0)
    }));
    path.push(Vec3::new(tab, t + 0.05 * mm, 0.0));
    let section = rounded_rect(Vec2::new(w, t), 0.1 * mm);
    let band = sweep(&path, &section, false, true, Vec3::Z);
    part.add(steel, &band);
    let hole_m = part.material(Material::plastic(Vec3::splat(0.02), 0.8));
    let hole_x = tab - 0.5 * w.max(8.0 * mm);
    part.add(
        hole_m,
        &crate::mesh::cylinder(0.5 * (if d < 16.0 { 5.3 } else { 6.4 }) * mm, -0.55 * t, 1.6 * t + 0.05 * mm, 0.0, 24)
            .transformed(Affine3A::from_translation(Vec3::new(hole_x, 0.0, 0.0))),
    );
    let lining: Vec<Vec3> = (0..=steps)
        .map(|k| {
            (center + Vec2::from_angle(-PI / 2.0 + 0.25 - (TAU - 0.5) * k as f32 / steps as f32) * (r - 0.5 * t - 0.5 * rubber_t))
                .extend(0.0)
        })
        .collect();
    let lining_section = rounded_rect(Vec2::new(w + 1.0 * mm, rubber_t), 0.4 * rubber_t);
    part.add(rubber, &sweep(&lining, &lining_section, false, true, Vec3::Z));
    let ring = hull::ring(r - 0.5 * t - rubber_t, r + t, -0.5 * w - 0.5 * mm, 0.5 * w + 0.5 * mm, 12);
    part.hulls(
        ring.iter().map(|h| hull::transformed(h, Affine3A::from_translation(center.extend(0.0)) * Affine3A::from_rotation_x(PI / 2.0))),
    );
    part.hull(hull::cuboid(Vec3::new(0.0, -0.5 * t, -0.5 * w), Vec3::new(tab, 1.6 * t, 0.5 * w)));
    part
}

pub fn cable_carrier(rng: &mut Rng) -> Part {
    CableCarrier::sample(rng).build(rng)
}

pub const CARRIER_SIZES: [(f32, f32); 5] = [(10.0, 15.0), (15.0, 20.0), (17.0, 28.0), (25.0, 33.0), (32.0, 46.0)];

#[derive(Clone, Copy, Debug)]
pub struct CableCarrier {
    pub size: usize,
    pub inner_width: f32,
    pub in_u: u32,
    pub u_bend: bool,
    pub lead: usize,
    pub links: usize,
    pub color: Vec3,
}

impl CableCarrier {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = rng.below(CARRIER_SIZES.len());
        let inner_width = rng.range(&(1.0..3.5)) * CARRIER_SIZES[size].0 * MM;
        let in_u = rng.count(&(8..12));
        let u_bend = rng.chance(0.45);
        let (lead, links) = if u_bend {
            let lead = rng.count(&(1..4));
            (lead, lead + in_u + rng.count(&(0..3)))
        } else {
            (rng.count(&(4..13)), 0)
        };
        let color = *rng.choose(&[ral::BLACK, ral::BLACK, Vec3::splat(0.12), ral::ORANGE * 0.7, ral::GRAY]);
        Self { size, inner_width, in_u, u_bend, lead: lead as usize, links: links.max(lead) as usize, color }
    }

    pub fn pitch(&self) -> f32 {
        CARRIER_SIZES[self.size].1 * MM
    }

    pub fn inner_height(&self) -> f32 {
        CARRIER_SIZES[self.size].0 * MM
    }

    pub fn bend_radius(&self) -> f32 {
        0.5 * self.pitch() / (0.5 * PI / self.in_u as f32).sin()
    }

    fn plate_thickness(&self) -> f32 {
        (0.12 * self.inner_height()).clamp(1.8 * MM, 4.0 * MM)
    }

    pub fn width(&self) -> f32 {
        self.inner_width + 4.0 * self.plate_thickness()
    }

    pub fn pins(&self) -> Vec<Vec2> {
        let stop = PI / self.in_u as f32;
        let mut angle = 0.0f32;
        let mut out = vec![Vec2::ZERO];
        for k in 0..self.links {
            if self.u_bend && k >= self.lead && k < self.lead + self.in_u as usize {
                angle -= stop;
            }
            out.push(out[k] + Vec2::from_angle(angle) * self.pitch());
        }
        out
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        carrier(self, rng)
    }
}

fn carrier(s: &CableCarrier, rng: &mut Rng) -> Part {
    let (h, pitch) = CARRIER_SIZES[s.size];
    let CableCarrier { in_u, u_bend, lead, links, color, .. } = *s;
    let inner_w = s.inner_width / MM;
    let stop = PI / in_u as f32;
    let mm = MM;
    let (h, p, wi) = (h * mm, pitch * mm, inner_w * mm);
    let radius = 0.5 * p / (0.5 * stop).sin();
    let mut part = Part::new(
        "cable_carrier",
        format!(
            "Cable carrier {:.0}×{inner_w:.0} mm, pitch {pitch:.0}, {links} links{}",
            h / mm,
            if u_bend { format!(", U-bend R{:.0}", radius / mm) } else { String::new() }
        ),
    );
    let pa = finish::molded_batch(rng, color);
    let t = s.plate_thickness();
    let plate_h = h + 2.0 * t + rng.range(&(2.0..5.0)) * mm;
    let re = 0.5 * plate_h;
    let bar_t = (0.12 * h).clamp(2.0 * mm, 4.0 * mm);
    let pin_r = 0.33 * re;
    let ra = re / stop.cos() + 0.4 * mm;
    let xt = (ra * ra - re * re).sqrt();
    let alpha = re.atan2(xt);
    let mut front = arc(Vec2::new(p, 0.0), re, -0.5 * PI, 0.5 * PI, 16);
    front.extend(arc(Vec2::ZERO, ra, alpha, -alpha, 12));
    let rear: Vec<Vec2> = front.iter().rev().map(|q| Vec2::new(p - q.x, q.y)).collect();
    let zi = 0.5 * wi;
    let edge = 0.2 * t;
    let mut plate = Shape::new();
    let hole = circle(pin_r + 0.15 * mm, 24);
    for s in [-1.0f32, 1.0] {
        let z = |a: f32, b: f32| if s > 0.0 { (a, b) } else { (-b, -a) };
        let (z0, z1) = z(zi, zi + t);
        plate.append(&prism(&front, &[], z0, z1, edge));
        let (z0, z1) = z(zi + t, zi + 2.0 * t);
        plate.append(&prism(&rear, std::slice::from_ref(&hole), z0, z1, edge));
        let (b0, b1) = z(zi + 2.0 * t - 0.1 * mm, zi + 2.0 * t + 0.5 * mm);
        let boss = crate::mesh::tube(pin_r + 0.15 * mm, pin_r + 0.3 * re, b0, b1, 0.15 * mm, 24);
        plate.append_at(&boss, Affine3A::from_rotation_x(0.5 * PI));
        let rib: Vec<Vec2> = arc(Vec2::ZERO, 0.82 * re, 0.62 * PI, 1.38 * PI, 10);
        let rib = crate::mesh::strip(&rib, 0.12 * re);
        plate.append(&prism(&rib, &[], b0, b1, 0.1 * mm));
        let (z0, z1) = z(zi + t - 0.05 * mm, zi + 2.0 * t - 0.25 * mm);
        plate.append_at(
            &crate::mesh::cylinder(pin_r, z0, z1, 0.15 * pin_r, 24),
            Affine3A::from_translation(Vec3::new(p, 0.0, 0.0)) * Affine3A::from_rotation_x(0.5 * PI),
        );
    }
    let bar_y = re - 0.3 * mm;
    let x0 = (ra * ra - (bar_y - bar_t).powi(2)).sqrt() + 0.4 * mm;
    let x1 = (p - 0.6 * mm).max(x0 + 2.0 * mm);
    let half = zi + 0.5 * t;
    plate.append(&rounded_box(Vec3::new(x0, -bar_y, -half), Vec3::new(x1, -bar_y + bar_t, half), 0.3 * bar_t));
    plate.append(&rounded_box(Vec3::new(x0, bar_y - bar_t, -half), Vec3::new(x1, bar_y, half), 0.3 * bar_t));
    let rib = 0.5 * (x0 + x1);
    plate.append(&rounded_box(
        Vec3::new(rib - 0.8 * mm, bar_y - 0.5 * mm, -0.7 * zi),
        Vec3::new(rib + 0.8 * mm, bar_y + 0.6 * mm, 0.7 * zi),
        0.3 * mm,
    ));
    let zw = zi + 2.0 * t;
    let pins = s.pins();
    let mut link = 0;
    for k in 0..links {
        let bent = u_bend && k >= lead && k < lead + in_u as usize;
        let at = pins[k];
        if k > 0 {
            let limits = if bent { -stop..0.0 } else { 0.0..stop };
            let pin = Joint::revolute(format!("pin_{k}"), link, 0, Vec3::NEG_Z, at.extend(0.0), limits).spread(0.15);
            link = part.joint(format!("link_{k}"), pin);
        }
        let frame = Affine3A::from_translation(at.extend(0.0)) * Affine3A::from_rotation_z((pins[k + 1] - at).to_angle());
        let slot = part.material_on(link, pa.clone());
        part.add(slot, &plate.clone().transformed(frame));
        let from = if k == 0 { -re } else { 0.0 };
        let to = if k + 1 == links { p + re } else { p };
        part.hull_on(link, hull::transformed(&hull::cuboid(Vec3::new(from, -re, -zw), Vec3::new(to, re + 0.4 * mm, zw)), frame));
    }
    part
}
