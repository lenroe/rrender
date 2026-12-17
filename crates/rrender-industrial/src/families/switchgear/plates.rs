use std::f32::consts::FRAC_PI_2;

use glam::{Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use crate::families::housings::build::{Frame, Sheet, perforated};
use crate::finish::{self, Grain};
use crate::mesh::{circle_at, rect, slot};
use crate::metric::{self, MM, Metric};
use crate::{Part, hull};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CabinetPlateFinish {
    Galvanized,
    Orange,
    ZincPlated,
    Stainless,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CabinetPlateHole {
    pub at: Vec2,
    pub diameter: f32,
}

impl CabinetPlateHole {
    pub fn tapped(at: Vec2, d: f32) -> Self {
        Self { at, diameter: Metric::of(d).tap_drill() }
    }
}

#[derive(Clone, Debug)]
pub struct CabinetPlate {
    pub width: f32,
    pub height: f32,
    pub thickness: f32,
    pub flange: f32,
    pub finish: CabinetPlateFinish,
    pub fixing_inset: f32,
    pub holes: Vec<CabinetPlateHole>,
    pub perforation: Option<(f32, f32)>,
}

impl CabinetPlate {
    pub fn sample(rng: &mut Rng) -> Self {
        let width = (rng.range(&(150.0..600.0)) / 25.0).round() * 25.0 * MM;
        let height = (rng.range(&(150.0..600.0)) / 25.0).round() * 25.0 * MM;
        let mut plate = Self::new(width, height, rng);
        if rng.chance(0.35) {
            let pitch = *rng.choose(&[10.0, 12.5, 15.0]) * MM;
            plate.perforation = Some((pitch, 0.5 * rng.range(&(4.5..6.5)) * MM));
            return plate;
        }
        let margin = plate.fixing_inset + 15.0 * MM;
        let rails = (rng.below(3) + 1).min(((height - 2.0 * margin) / (90.0 * MM)).max(1.0) as usize);
        let pitch = (height - 2.0 * margin) / rails as f32;
        let (x0, x1) = (-0.5 * width + margin, 0.5 * width - margin);
        for k in 0..rails {
            let z = -0.5 * height + margin + (k as f32 + 0.5) * pitch;
            let n = ((x1 - x0) / (200.0 * MM)).ceil() as usize + 1;
            for i in 0..n {
                let x = x0 + 10.0 * MM + (x1 - x0 - 20.0 * MM) * i as f32 / (n - 1) as f32;
                plate.holes.push(CabinetPlateHole::tapped(Vec2::new(x, z), 5.0));
                if k + 1 < rails {
                    plate.holes.push(CabinetPlateHole::tapped(Vec2::new(x, z + 0.5 * pitch), 4.0));
                }
            }
        }
        plate
    }

    pub fn new(width: f32, height: f32, rng: &mut Rng) -> Self {
        let thickness = *rng.choose(&[2.0, 2.5, 2.5, 3.0]) * MM;
        let flange = if rng.chance(0.65) { rng.range(&(12.0..20.0)) * MM } else { 0.0 };
        let finish = match rng.below(10) {
            0..=5 => CabinetPlateFinish::Galvanized,
            6 | 7 => CabinetPlateFinish::Orange,
            8 => CabinetPlateFinish::ZincPlated,
            _ => CabinetPlateFinish::Stainless,
        };
        let fixing_inset = rng.range(&(10.0..16.0)) * MM;
        Self { width, height, thickness, flange, finish, fixing_inset, holes: Vec::new(), perforation: None }
    }

    pub fn fixings(&self) -> [Vec3; 4] {
        let (x, z) = (0.5 * self.width - self.fixing_inset, 0.5 * self.height - self.fixing_inset);
        [Vec3::new(-x, 0.0, -z), Vec3::new(x, 0.0, -z), Vec3::new(x, 0.0, z), Vec3::new(-x, 0.0, z)]
    }

    pub fn fixing_width(&self) -> f32 {
        6.5 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        cabinet_plate_part(self, rng)
    }
}

pub fn cabinet_plate(rng: &mut Rng) -> Part {
    CabinetPlate::sample(rng).build(rng)
}

fn cabinet_plate_part(s: &CabinetPlate, rng: &mut Rng) -> Part {
    let (finish_name, material) = match s.finish {
        CabinetPlateFinish::Galvanized => ("sendzimir galvanized", finish::galvanized(rng)),
        CabinetPlateFinish::Orange => {
            let m = Material::plastic(Vec3::new(0.7, 0.2, 0.015) * rng.range(&(0.9..1.05)), rng.range(&(0.3..0.55)));
            ("powder coated RAL 2000", m)
        }
        CabinetPlateFinish::ZincPlated => ("zinc plated", finish::zinc_plated(rng)),
        CabinetPlateFinish::Stainless => ("stainless 1.4301", finish::stainless(rng, Grain::U)),
    };
    let mut part = Part::new(
        "cabinet_plate",
        format!(
            "Mounting plate {}×{}×{} mm, {finish_name}{}{}",
            metric::mm(s.width, 0),
            metric::mm(s.height, 0),
            metric::mm(s.thickness, 1),
            if s.flange > 0.0 { ", folded edges" } else { "" },
            if s.perforation.is_some() { ", perforated" } else { "" }
        ),
    );
    let plate = part.material(material);
    let (w, h, t) = (0.5 * s.width, 0.5 * s.height, s.thickness);
    let mut sheet = Sheet::new(t, t);
    let base = Frame { origin: Vec3::ZERO, u: Vec3::X, w: Vec3::Z, n: Vec3::NEG_Y };
    let fw = s.fixing_width();
    let mut holes: Vec<Vec<Vec2>> =
        s.fixings().iter().map(|f| slot(Vec2::new(f.x, f.z - 2.0 * MM), Vec2::new(f.x, f.z + 2.0 * MM), 0.5 * fw, 8)).collect();
    holes.extend(s.holes.iter().map(|hole| circle_at(hole.at, 0.5 * hole.diameter, if hole.diameter < 6.0 * MM { 12 } else { 20 })));
    let corners = [Vec2::new(-w, -h), Vec2::new(w, -h), Vec2::new(w, h), Vec2::new(-w, h)];
    let outline = rect(corners[0], corners[2]);
    match s.perforation {
        Some((pitch, radius)) => {
            let cells = |side: f32| ((side - 46.0 * MM) / pitch).floor() as u32;
            let field = perforated(&outline, &holes, Vec2::ZERO, cells(s.width), cells(s.height), pitch, radius, 0.0, t);
            sheet.shape.append_at(&field, base.affine());
        }
        None => sheet.flange(&base, &outline, &holes),
    }
    if s.flange > 0.0 {
        let relief = sheet.radius + t + 0.5 * MM;
        for k in 0..4 {
            let (a, b) = (corners[k], corners[(k + 1) % 4]);
            let e = (b - a).normalize();
            let (a, b) = (a + e * relief, b - e * relief);
            let frame = sheet.bend(&base, a, b, FRAC_PI_2);
            let len = a.distance(b);
            let f = s.flange - sheet.radius - t;
            let c = f.min(0.45 * len);
            sheet.flange(&frame, &[Vec2::new(0.0, len), Vec2::new(0.0, 0.0), Vec2::new(f, c), Vec2::new(f, len - c)], &[]);
        }
    }
    part.add(plate, &sheet.shape);
    part.hull(hull::cuboid(Vec3::new(-w, -s.flange.max(t), -h), Vec3::new(w, 0.0, h)));
    part
}
