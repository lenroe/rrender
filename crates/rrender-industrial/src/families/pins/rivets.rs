use glam::{Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;
use rrender_model::articulation::Joint;

use super::{Coating, MM};
use crate::finish::{self, Grain};
use crate::mesh::{Corner, revolve, revolve_closed, rounded, segments_for};
use crate::metric::{self, decimal};
use crate::{Part, hull};

fn dome(rim_r: f32, y0: f32, height: f32, to: f32, steps: u32) -> Vec<Vec2> {
    let radius = (rim_r * rim_r + height * height) / (2.0 * height);
    let center = y0 + height - radius;
    let (a0, a1) = ((rim_r / radius).asin(), (to / radius).asin());
    (0..=steps)
        .map(|k| {
            let a = a0 + (a1 - a0) * k as f32 / steps as f32;
            Vec2::new(radius * a.sin(), center + radius * a.cos())
        })
        .collect()
}

pub fn solid_rivet(rng: &mut Rng) -> Part {
    SolidRivet::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct SolidRivet {
    pub d: f32,
    pub length: f32,
    pub countersunk: bool,
    pub coating: Coating,
}

impl SolidRivet {
    pub fn sample(rng: &mut Rng) -> Self {
        let d: f32 = rng.weighted(&[(3.0, 1.0), (4.0, 3.0), (5.0, 3.0), (6.0, 3.0), (8.0, 2.0), (10.0, 1.0)]);
        let length = *rng.choose(&metric::lengths((2.0 * d).max(6.0), (8.0 * d).min(60.0)));
        let countersunk = rng.chance(0.3);
        let coating = match rng.below(20) {
            0..=4 => Coating::Plain,
            5..=7 => Coating::Zinc,
            8..=12 => Coating::Aluminium,
            13..=15 => Coating::Copper,
            16..=17 => Coating::Brass,
            _ => Coating::Stainless,
        };
        Self { d, length, countersunk, coating }
    }

    pub fn head(&self) -> (f32, f32) {
        let d = self.d * MM;
        if self.countersunk { (1.8 * d, 0.4 * d) } else { (1.76 * d, 0.6 * d) }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        solid(self, rng)
    }
}

fn solid(spec: &SolidRivet, rng: &mut Rng) -> Part {
    let &SolidRivet { d, length, countersunk, coating } = spec;
    let material_name = match coating {
        Coating::Plain => "steel",
        Coating::Zinc => "steel, zinc plated",
        other => other.name(),
    };
    let material = coating.material(rng, Grain::None);
    let standard = if countersunk { "DIN 661" } else { "DIN 660" };
    let mut part = Part::new("solid_rivet", format!("{standard} {}×{}, {material_name}", decimal(d, 2), decimal(length, 2)));
    let metal = part.material(material);

    let (r, l) = (0.5 * d * MM, length * MM);
    let edge = 0.06 * r;
    let mut profile =
        rounded(&[Vec2::new(0.0, -l), Vec2::new(r, -l), Vec2::new(r, 0.0)], &[Corner::Sharp, Corner::Chamfer(edge), Corner::Sharp], false);
    profile.pop();
    if countersunk {
        let head_r = r * rng.range(&(1.75..1.9));
        let k = head_r - r;
        let rim = 0.06 * k;
        profile.extend(rounded(
            &[Vec2::new(r, -0.3 * r), Vec2::new(r, 0.0), Vec2::new(head_r, k - rim), Vec2::new(head_r, k), Vec2::new(0.0, k)],
            &[Corner::Sharp, Corner::Fillet(0.15 * r), Corner::Sharp, Corner::Chamfer(0.3 * rim), Corner::Sharp],
            false,
        ));
        part.hull(hull::frustum(r, 0.0, head_r, k));
    } else {
        let head_r = r * rng.range(&(1.72..1.8));
        let k = d * MM * rng.range(&(0.58..0.62));
        let fillet = 0.1 * r;
        profile.extend(rounded(
            &[Vec2::new(r, -0.3 * r), Vec2::new(r, 0.0), Vec2::new(head_r, 0.0)],
            &[Corner::Sharp, Corner::Fillet(fillet), Corner::Sharp],
            false,
        ));
        profile.pop();
        let cap = dome(head_r, 0.0, k, 0.0, 20);
        let mut pts = vec![Vec2::new(head_r - 2.0 * fillet, 0.0)];
        pts.extend(cap);
        let mut corners = vec![Corner::Sharp; pts.len()];
        corners[1] = Corner::Fillet(0.04 * d * MM);
        profile.extend(&rounded(&pts, &corners, false)[1..]);
        part.hull(hull::cylinder(head_r, 0.0, 0.25 * k));
        part.hull(hull::frustum(head_r, 0.25 * k, 0.45 * head_r, k));
    }
    part.add(metal, &revolve(&profile, segments_for(1.8 * r)));
    part.hull(hull::cylinder(r, -l, 0.0));
    part.symmetry(Symmetry::revolution(Vec3::Y));
    part
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RivetFlange {
    Dome,
    Large,
    Countersunk,
}

#[derive(Clone, Debug)]
pub struct BlindRivet {
    pub d: f32,
    pub length: f32,
    pub closed: bool,
    pub flange: RivetFlange,
    pub body: Coating,
    pub mandrel: Coating,
    pub painted: bool,
}

impl BlindRivet {
    pub fn sample(rng: &mut Rng) -> Self {
        let d: f32 = rng.weighted(&[(3.0, 1.0), (3.2, 2.0), (4.0, 3.0), (4.8, 3.0), (5.0, 1.0), (6.0, 1.0), (6.4, 2.0)]);
        let length = *rng
            .choose(&[6.0f32, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0, 25.0].iter().copied().filter(|&l| l >= 1.5 * d).collect::<Vec<_>>());
        let closed = rng.chance(0.15);
        let flange = rng.weighted(&[
            (RivetFlange::Dome, 6.0),
            (RivetFlange::Countersunk, 2.0),
            (RivetFlange::Large, if closed { 0.0 } else { 1.5 }),
        ]);
        let body = rng.weighted(&[(Coating::Aluminium, 6.0), (Coating::Zinc, 2.0), (Coating::Stainless, 1.5), (Coating::Copper, 0.5)]);
        let mandrel = match body {
            Coating::Stainless => Coating::Stainless,
            Coating::Aluminium if !closed && rng.chance(0.15) => Coating::Aluminium,
            _ => Coating::Zinc,
        };
        let painted = body == Coating::Aluminium && rng.chance(0.25);
        Self { d, length, closed, flange, body, mandrel, painted }
    }

    pub fn flange_size(&self) -> (f32, f32) {
        let d = self.d * MM;
        match self.flange {
            RivetFlange::Dome => (2.0 * d, 0.385 * d),
            RivetFlange::Large => (3.0 * d, 0.33 * d),
            RivetFlange::Countersunk => (1.97 * d, 0.97 * d * 30f32.to_radians().tan()),
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        blind(self, rng)
    }
}

fn metal_code(coating: Coating) -> &'static str {
    match coating {
        Coating::Aluminium => "Al",
        Coating::Stainless | Coating::AcidProof => "A2",
        Coating::Copper => "Cu",
        _ => "St",
    }
}

pub fn blind_rivet(rng: &mut Rng) -> Part {
    BlindRivet::sample(rng).build(rng)
}

fn blind(spec: &BlindRivet, rng: &mut Rng) -> Part {
    let &BlindRivet { d, length, closed, flange, body, mandrel, painted } = spec;
    let (body_metal, mandrel_metal) = (metal_code(body), metal_code(mandrel));
    let standard = match (closed, flange, body_metal, mandrel_metal) {
        (_, RivetFlange::Large, _, _) => "",
        (true, RivetFlange::Countersunk, _, _) => "ISO 15974",
        (true, _, "St", _) => "ISO 15976",
        (true, _, _, _) => "ISO 15973",
        (false, RivetFlange::Countersunk, "Al", "Al") => "ISO 15982",
        (false, RivetFlange::Countersunk, "Al", _) => "ISO 15978",
        (false, RivetFlange::Countersunk, "St", _) => "ISO 15980",
        (false, RivetFlange::Countersunk, "A2", _) => "ISO 15984",
        (false, _, "Al", "Al") => "ISO 15981",
        (false, _, "Al", _) => "ISO 15977",
        (false, _, "St", _) => "ISO 15979",
        (false, _, "A2", _) => "ISO 15983",
        _ => "",
    };
    let painted = painted && body_metal == "Al";
    let body_material = if painted {
        let color = finish::machine_color(rng);
        finish::paint(rng, color)
    } else {
        body.material(rng, Grain::None)
    };
    let mandrel_material = mandrel.material(rng, Grain::U);
    let head = match flange {
        RivetFlange::Dome => "dome head",
        RivetFlange::Large => "large flange",
        RivetFlange::Countersunk => "countersunk",
    };
    let designation = if standard.is_empty() { "Blind rivet".to_string() } else { standard.to_string() };
    let paint = if painted { ", painted" } else { "" };
    let mut part = Part::new(
        "blind_rivet",
        format!("{designation} {}×{} {body_metal}/{mandrel_metal}, {head}{paint}", decimal(d, 2), decimal(length, 2)),
    );
    let body = part.material(body_material);

    let (r, l) = (0.5 * d * MM, length * MM);
    let mandrel_r = 0.5 * 0.6 * d * MM;
    let bore = mandrel_r + 0.05 * MM;
    let edge = 0.08 * r;
    let segments = segments_for(2.0 * r);
    let (rim, k) = match flange {
        RivetFlange::Dome => (r * rng.range(&(1.95..2.05)), d * MM * rng.range(&(0.35..0.42))),
        RivetFlange::Large => (r * rng.range(&(2.9..3.1)), d * MM * rng.range(&(0.3..0.36))),
        RivetFlange::Countersunk => {
            let rim = r * rng.range(&(1.9..2.05));
            (rim, (rim - r) * 30f32.to_radians().tan())
        }
    };
    let top: Vec<Vec2> = match flange {
        RivetFlange::Countersunk => rounded(
            &[Vec2::new(r, -0.3 * r), Vec2::new(r, 0.0), Vec2::new(rim, k - 0.06 * k), Vec2::new(rim, k), Vec2::new(bore, k)],
            &[Corner::Sharp, Corner::Fillet(0.15 * r), Corner::Sharp, Corner::Chamfer(0.03 * k), Corner::Chamfer(0.15 * (rim - bore))],
            false,
        ),
        _ => {
            let edge_h = 0.12 * k;
            let mut pts = vec![Vec2::new(r, -0.3 * r), Vec2::new(r, 0.0), Vec2::new(rim, 0.0)];
            pts.extend(dome(rim, edge_h, k - edge_h, bore, 16));
            let mut corners = vec![Corner::Sharp; pts.len()];
            corners[1] = Corner::Fillet(0.12 * r);
            corners[2] = Corner::Fillet(0.6 * edge_h);
            corners[3] = Corner::Fillet(0.4 * edge_h);
            rounded(&pts, &corners, false)
        }
    };
    let top_k = top.last().map_or(k, |p| p.y);
    if closed {
        let floor = -l + 0.25 * d * MM;
        let mut profile = rounded(
            &[Vec2::new(0.0, -l - 0.06 * r), Vec2::new(r, -l), Vec2::new(r, -0.3 * r)],
            &[Corner::Sharp, Corner::Fillet(0.35 * r), Corner::Sharp],
            false,
        );
        profile.pop();
        profile.extend(top);
        profile.extend([Vec2::new(bore, floor), Vec2::new(0.0, floor)]);
        part.add(body, &revolve(&profile, segments));
    } else {
        let mut section = rounded(
            &[Vec2::new(bore, -l), Vec2::new(r, -l), Vec2::new(r, -0.3 * r)],
            &[Corner::Sharp, Corner::Chamfer(edge), Corner::Sharp],
            false,
        );
        section.pop();
        section.extend(top);
        section.push(Vec2::new(bore, top_k - 0.05 * r));
        part.add(body, &revolve_closed(&section, segments));
    }
    let stem_top = top_k + rng.range(&(23.0..27.0)) * MM;
    let mandrel_link =
        if closed { 0 } else { part.joint("mandrel", Joint::prismatic("mandrel", 0, 0, Vec3::Y, -0.25 * l..0.0).spread(0.2).held()) };
    let mandrel = part.material_on(mandrel_link, mandrel_material);
    let head_r = if closed { 0.98 * bore } else { r * rng.range(&(0.82..0.9)) };
    let head_h = 0.5 * mandrel_r;
    let base = if closed { -l + 0.25 * d * MM } else { -l };
    let mandrel_profile = rounded(
        &[
            Vec2::new(0.0, base - head_h),
            Vec2::new(head_r, base - 0.3 * head_h),
            Vec2::new(head_r, base),
            Vec2::new(mandrel_r, base),
            Vec2::new(mandrel_r, stem_top),
            Vec2::new(0.0, stem_top),
        ],
        &[
            Corner::Sharp,
            Corner::Fillet(0.3 * head_h),
            Corner::Chamfer(0.1 * head_h),
            Corner::Fillet(0.1 * mandrel_r),
            Corner::Chamfer(0.3 * mandrel_r),
        ],
        false,
    );
    part.add(mandrel, &revolve(&mandrel_profile, segments_for(mandrel_r)));

    part.hull(hull::cylinder(r, -l, 0.0));
    part.hull(hull::cylinder(rim, 0.0, k));
    part.hull_on(mandrel_link, hull::cylinder(mandrel_r, top_k, stem_top));
    if !closed {
        part.hull_on(mandrel_link, hull::frustum(0.0, -l - head_h, head_r, -l));
    }
    part.symmetry(Symmetry::revolution(Vec3::Y));
    part
}
