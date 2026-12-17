use std::f32::consts::TAU;

use glam::{Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::{Elastomer, MM, revolved_hulls, snap, thin_out};
use crate::finish::{self, Grain};
use crate::mesh::{Corner, Shape, circle, revolve_closed, rounded, segments_for, sweep};
use crate::metric::decimal;
use crate::{Part, hull};

const DIN3760: &[(f32, f32, f32)] = &[
    (10.0, 22.0, 7.0),
    (12.0, 22.0, 7.0),
    (12.0, 28.0, 7.0),
    (14.0, 24.0, 7.0),
    (15.0, 26.0, 7.0),
    (15.0, 30.0, 7.0),
    (16.0, 28.0, 7.0),
    (17.0, 28.0, 7.0),
    (17.0, 32.0, 7.0),
    (18.0, 30.0, 7.0),
    (20.0, 30.0, 7.0),
    (20.0, 35.0, 7.0),
    (20.0, 40.0, 7.0),
    (22.0, 35.0, 7.0),
    (22.0, 40.0, 7.0),
    (25.0, 35.0, 7.0),
    (25.0, 40.0, 7.0),
    (25.0, 47.0, 7.0),
    (28.0, 40.0, 7.0),
    (28.0, 47.0, 7.0),
    (30.0, 42.0, 7.0),
    (30.0, 47.0, 7.0),
    (30.0, 52.0, 7.0),
    (32.0, 47.0, 7.0),
    (35.0, 47.0, 7.0),
    (35.0, 52.0, 7.0),
    (35.0, 62.0, 7.0),
    (38.0, 52.0, 7.0),
    (40.0, 52.0, 7.0),
    (40.0, 55.0, 7.0),
    (40.0, 62.0, 7.0),
    (42.0, 62.0, 8.0),
    (45.0, 62.0, 8.0),
    (45.0, 65.0, 8.0),
    (50.0, 65.0, 8.0),
    (50.0, 72.0, 8.0),
    (55.0, 72.0, 8.0),
    (60.0, 75.0, 8.0),
    (60.0, 80.0, 8.0),
    (65.0, 85.0, 10.0),
    (70.0, 90.0, 10.0),
    (75.0, 95.0, 10.0),
    (80.0, 100.0, 10.0),
    (90.0, 110.0, 12.0),
    (100.0, 120.0, 12.0),
    (110.0, 130.0, 12.0),
    (120.0, 150.0, 12.0),
];

pub(super) fn radial_shaft_seal(rng: &mut Rng) -> Part {
    RadialShaftSeal::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct RadialShaftSeal {
    pub shaft: f32,
    pub bore: f32,
    pub width: f32,
    pub dust: bool,
    pub metal_case: bool,
    pub wavy: bool,
    pub elastomer: Elastomer,
}

impl RadialShaftSeal {
    pub fn sample(rng: &mut Rng) -> Self {
        let &row = rng.choose(DIN3760);
        Self::with(row, rng)
    }

    pub fn with_size(shaft: f32, bore: f32, rng: &mut Rng) -> Option<Self> {
        let &row = DIN3760.iter().find(|r| r.0 == shaft && r.1 == bore)?;
        Some(Self::with(row, rng))
    }

    pub fn for_shaft(shaft: f32, rng: &mut Rng) -> Option<Self> {
        let &row = DIN3760.iter().find(|r| r.0 == shaft)?;
        Some(Self::with(row, rng))
    }

    pub fn housing_bore(shaft: f32) -> Option<f32> {
        DIN3760.iter().find(|r| r.0 == shaft).map(|r| r.1 * MM)
    }

    fn with((shaft, bore, width): (f32, f32, f32), rng: &mut Rng) -> Self {
        let dust = rng.chance(0.45);
        let metal_case = rng.chance(0.3);
        let elastomer = Elastomer::sample(rng);
        let wavy = !metal_case && rng.chance(0.4);
        Self { shaft, bore, width, dust, metal_case, wavy, elastomer }
    }

    pub fn dimensions(&self) -> (f32, f32, f32) {
        (self.shaft * MM, self.bore * MM, self.width * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (d1, d2, b, dust, metal_case, wavy) = (self.shaft, self.bore, self.width, self.dust, self.metal_case, self.wavy);
        let kind = match (metal_case, dust) {
            (false, false) => "A",
            (false, true) => "AS",
            (true, false) => "B",
            (true, true) => "BS",
        };
        let (compound, material) = (self.elastomer.name(), self.elastomer.material(rng));
        let mut part =
            Part::new("radial_shaft_seal", format!("DIN 3760 {kind} {}×{}×{} {compound}", decimal(d1, 2), decimal(d2, 2), decimal(b, 2)));
        let rubber = part.material(material);

        let (r1, r2, b) = (0.5 * d1 * MM, 0.5 * d2 * MM, b * MM);
        let h = r2 - r1;
        let tc = (0.06 * h).clamp(0.5 * MM, 1.0 * MM);
        let lip = Lip {
            r1,
            r2,
            b,
            dust,
            case: metal_case.then_some(tc),
            wavy,
            interference: (0.025 * h).min(0.4 * MM),
            head: rng.range(&(0.78..0.86)) * b,
            spring: (0.085 * h).clamp(0.55 * MM, 1.5 * MM),
            heel: rng.range(&(0.2..0.27)) * b,
        };
        let section = thin_out(&lip.section(), 8f32.to_radians());
        let segments = segments_for(r2) + 16;
        part.add(rubber, &revolve_closed(&section, segments));
        if let Some(tc) = lip.case {
            let steel = if rng.chance(0.7) { finish::machined_steel(rng, Grain::U) } else { finish::zinc_plated(rng) };
            let case = part.material(steel);
            let e = 0.35 * tc;
            let rf = lip.flange();
            let pts = [
                Vec2::new(rf, 0.0),
                Vec2::new(r2, 0.0),
                Vec2::new(r2, b),
                Vec2::new(r2 - tc, b),
                Vec2::new(r2 - tc, tc),
                Vec2::new(rf, tc),
            ];
            let corners = [
                Corner::Fillet(0.3 * tc),
                Corner::Fillet(1.5 * e),
                Corner::Chamfer(e),
                Corner::Chamfer(0.3 * tc),
                Corner::Fillet(0.5 * tc),
            ];
            part.add(case, &revolve_closed(&rounded(&pts, &corners, true), segments));
        }
        let spring = if rng.chance(0.75) { finish::machined_steel(rng, Grain::U) } else { finish::stainless(rng, Grain::U) };
        let spring_slot = part.material(spring);
        part.add(spring_slot, &garter_spring(lip.spring_center(), lip.spring * 0.98, (0.22 * lip.spring).max(0.13 * MM)));

        part.hulls(revolved_hulls(&section, if r1 > 0.03 { 12 } else { 8 }));
        part.symmetry(Symmetry::revolution(Vec3::Y));
        part
    }
}

struct Lip {
    r1: f32,
    r2: f32,
    b: f32,
    dust: bool,
    case: Option<f32>,
    wavy: bool,
    interference: f32,
    head: f32,
    spring: f32,
    heel: f32,
}

impl Lip {
    fn h(&self) -> f32 {
        self.r2 - self.r1
    }

    fn bore(&self) -> f32 {
        self.r1 + 0.2 * self.h()
    }

    fn groove(&self) -> f32 {
        1.04 * self.spring
    }

    fn diaphragm(&self) -> f32 {
        (0.11 * self.h()).max(0.5 * MM)
    }

    fn flange(&self) -> f32 {
        self.bore() + self.diaphragm() + 0.25 * (self.r2 - self.bore())
    }

    fn spring_center(&self) -> Vec2 {
        Vec2::new(self.bore() + self.diaphragm() + 0.4 * self.spring, self.head - 0.94 * self.groove())
    }

    fn section(&self) -> Vec<Vec2> {
        let (r1, r2, b, h) = (self.r1, self.r2, self.b, self.h());
        let bore = self.bore();
        let wall = (0.15 * h).max(0.8 * MM);
        let floor = match self.case {
            Some(tc) => self.heel.max(tc + 0.6 * MM),
            None => self.heel,
        };
        let sc = self.spring_center();
        let groove = self.groove();
        let fillet = Corner::Fillet(0.25 * MM);
        let mut pts: Vec<(Vec2, Corner)> = Vec::new();
        if self.dust {
            pts.push((Vec2::new(bore + 0.12 * h, 0.0), Corner::Chamfer(0.15 * MM)));
        } else {
            pts.push((Vec2::new(bore, 0.0), Corner::Chamfer(0.2 * MM)));
        }
        let outer = match self.case {
            Some(tc) => {
                let rf = self.flange();
                pts.push((Vec2::new(rf, 0.0), Corner::Sharp));
                pts.push((Vec2::new(rf, 0.4 * tc), Corner::Sharp));
                pts.push((Vec2::new(r2 - 0.5 * tc, 0.4 * tc), Corner::Sharp));
                r2 - 0.5 * tc
            }
            None => {
                pts.push((Vec2::new(r2, 0.0), Corner::Chamfer(0.3 * MM)));
                r2
            }
        };
        let lead = 0.09 * b;
        if self.wavy {
            let ribs = 4;
            let (y0, y1) = (0.12 * b, b - lead - 0.05 * b);
            for k in 0..=2 * ribs {
                let y = y0 + (y1 - y0) * k as f32 / (2 * ribs) as f32;
                let r = if k % 2 == 0 { outer } else { outer - 0.15 * MM };
                pts.push((Vec2::new(r, y), Corner::Fillet(0.3 * (y1 - y0) / (2 * ribs) as f32)));
            }
        }
        let top = if self.case.is_some() { b - 0.25 * MM } else { b };
        if self.case.is_some() {
            pts.push((Vec2::new(outer, top), Corner::Sharp));
        } else {
            pts.push((Vec2::new(outer, top - lead), Corner::Sharp));
            pts.push((Vec2::new(outer - 0.6 * lead, top), Corner::Fillet(0.2 * MM)));
        }
        pts.push((Vec2::new(r2 - wall, top), Corner::Fillet(0.2 * MM)));
        pts.push((Vec2::new(r2 - wall, floor), Corner::Fillet(0.35 * h * 0.3)));
        let d_out = bore + self.diaphragm();
        pts.push((Vec2::new(d_out, floor), Corner::Fillet(0.6 * MM)));
        let below = sc.y - groove * 1.7;
        pts.push((Vec2::new(d_out, below.max(floor + 0.4 * MM)), fillet));
        let a0 = -55f32.to_radians();
        let lower_lip = sc + Vec2::from_angle(a0) * groove;
        pts.push((lower_lip, Corner::Sharp));
        let a1 = 70f32.to_radians() - TAU;
        for k in 1..=14 {
            let a = a0 + (a1 - a0) * k as f32 / 14.0;
            pts.push((sc + Vec2::from_angle(a) * groove, Corner::Sharp));
        }
        let front = Vec2::new(sc.x - 0.3 * groove, self.head);
        let x = r1 - self.interference;
        let edge = Vec2::new(x, (self.head - (front.x - x) * 1.0).max(0.38 * b));
        pts.push((front, Corner::Fillet(0.3 * MM)));
        pts.push((edge, Corner::Fillet(0.06 * MM)));
        let run = (bore - edge.x) / 25f32.to_radians().tan();
        let back = Vec2::new(bore, edge.y - run.min(0.55 * edge.y));
        pts.push((back, Corner::Fillet(0.3 * MM)));
        if self.dust {
            let root = (0.42 * b).min(back.y - 0.4 * MM);
            let tip = 0.05 * b;
            let notch = bore + 0.12 * h;
            pts.push((Vec2::new(bore, root), Corner::Fillet(0.3 * MM)));
            pts.push((Vec2::new(r1 + 0.02 * h, tip + 0.07 * b), Corner::Sharp));
            pts.push((Vec2::new(r1 - 0.4 * self.interference, tip + 0.02 * b), Corner::Fillet(0.08 * MM)));
            pts.push((Vec2::new(r1 + 0.08 * h, tip), Corner::Sharp));
            pts.push((Vec2::new(notch, (root - 0.18 * b).max(tip + 0.4 * MM)), Corner::Fillet(0.3 * MM)));
        }
        let points: Vec<Vec2> = pts.iter().map(|p| p.0).collect();
        let corners: Vec<Corner> = pts.iter().map(|p| p.1).collect();
        rounded(&points, &corners, true)
    }
}

fn garter_spring(center: Vec2, coil: f32, wire: f32) -> Shape {
    let coils = (TAU * center.x / (2.2 * wire)).round().max(12.0) as usize;
    let per_coil = 6;
    let n = coils * per_coil;
    let a = coil - wire;
    let path: Vec<Vec3> = (0..n)
        .map(|k| {
            let phi = TAU * k as f32 / n as f32;
            let psi = TAU * (k % per_coil) as f32 / per_coil as f32;
            let r = center.x + a * psi.cos();
            Vec3::new(r * phi.cos(), center.y + a * psi.sin(), -r * phi.sin())
        })
        .collect();
    sweep(&path, &circle(wire, 5), true, false, Vec3::Y)
}

pub(super) fn v_ring(rng: &mut Rng) -> Part {
    VRing::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct VRing {
    pub shaft: f32,
    pub vs: bool,
    pub section: f32,
    pub width: f32,
    pub elastomer: Elastomer,
}

impl VRing {
    pub fn sample(rng: &mut Rng) -> Self {
        let shaft = snap(rng.log_range(&(8.0..160.0)), 1.0);
        let vs = rng.chance(0.35);
        Self::for_shaft(shaft, vs, rng)
    }

    pub fn for_shaft(shaft: f32, vs: bool, rng: &mut Rng) -> Self {
        let elastomer = Elastomer::sample(rng);
        let section = (0.075 * shaft + 2.6).min(12.0) * rng.range(&(0.95..1.05));
        let width = section * if vs { rng.range(&(1.25..1.45)) } else { rng.range(&(0.95..1.1)) };
        Self { shaft, vs, section, width, elastomer }
    }

    pub fn free_width(&self) -> f32 {
        self.width * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (shaft, vs) = (self.shaft, self.vs);
        let (compound, material) = (self.elastomer.name(), self.elastomer.material(rng));
        let kind = if vs { "VS" } else { "VA" };
        let mut part = Part::new("v_ring", format!("V-ring {kind} {} for shaft {}, {compound}", shaft as u32, decimal(shaft, 2)));
        let rubber = part.material(material);

        let c = self.section * MM;
        let ri = 0.45 * shaft * MM;
        let width = self.width * MM;
        let heel = if vs { 0.55 } else { 0.48 };
        let body = 0.5 * c;
        let lip = 0.13 * c;
        let face = width * if vs { 0.62 } else { 0.55 };
        let fillet = |f: f32| Corner::Fillet(f * c);
        let pts = [
            (Vec2::new(ri, 0.0), fillet(0.06)),
            (Vec2::new(ri + body * if vs { 0.7 } else { 1.0 }, 0.0), fillet(0.08)),
            (Vec2::new(ri + body * 1.05, heel * width), fillet(0.12)),
            (Vec2::new(ri + c, width - 0.08 * c), fillet(0.05)),
            (Vec2::new(ri + c - 0.1 * c, width), fillet(0.04)),
            (Vec2::new(ri + body + lip * 0.4, face), fillet(0.08)),
            (Vec2::new(ri + 0.12 * c, face), fillet(0.08)),
            (Vec2::new(ri, face - 0.1 * c), Corner::Sharp),
        ];
        let points: Vec<Vec2> = pts.iter().map(|p| p.0).collect();
        let corners: Vec<Corner> = pts.iter().map(|p| p.1).collect();
        let section = rounded(&points, &corners, true);
        part.add(rubber, &revolve_closed(&section, segments_for(ri + c) + 32));
        part.hulls(revolved_hulls(&section, 8));
        part.symmetry(Symmetry::revolution(Vec3::Y));
        part
    }
}

pub(super) fn labyrinth_seal(rng: &mut Rng) -> Part {
    LabyrinthSeal::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LabyrinthMaterial {
    Aluminium,
    Steel,
    Bronze,
    Pom,
}

#[derive(Clone, Debug)]
pub struct LabyrinthSeal {
    pub bore: f32,
    pub height: f32,
    pub width: f32,
    pub axial: bool,
    pub fins: u32,
    pub o_ring: bool,
    pub spigot: bool,
    pub material: LabyrinthMaterial,
}

impl LabyrinthSeal {
    pub fn sample(rng: &mut Rng) -> Self {
        let bore = snap(rng.log_range(&(20.0..120.0)), 1.0);
        let height = (0.12 * bore + 4.0).min(16.0) * rng.range(&(0.85..1.2));
        let width = (0.12 * bore + 5.0).min(18.0) * rng.range(&(0.8..1.2));
        let axial = rng.chance(0.4);
        let material = match rng.below(10) {
            0..=3 => LabyrinthMaterial::Aluminium,
            4..=6 => LabyrinthMaterial::Steel,
            7 => LabyrinthMaterial::Bronze,
            _ => LabyrinthMaterial::Pom,
        };
        let fins = rng.count(&(3..6));
        let o_ring = rng.chance(0.5) && width > 7.0;
        Self { bore, height, width, axial, fins, o_ring, spigot: rng.chance(0.5), material }
    }

    pub fn diameters(&self) -> (f32, f32) {
        (self.bore * MM, (self.bore + 2.0 * self.height) * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (bore, height, width, axial) = (self.bore, self.height, self.width, self.axial);
        let (material_name, material) = match self.material {
            LabyrinthMaterial::Aluminium => ("aluminium", finish::aluminium(rng, Grain::U)),
            LabyrinthMaterial::Steel => ("steel", finish::machined_steel(rng, Grain::U)),
            LabyrinthMaterial::Bronze => ("bronze", finish::bronze(rng, false)),
            LabyrinthMaterial::Pom => ("POM", Material::plastic(*rng.choose(&[Vec3::splat(0.02), Vec3::new(0.82, 0.81, 0.77)]), 0.35)),
        };
        let style = if axial { "axial" } else { "radial" };
        let mut part = Part::new(
            "labyrinth_seal",
            format!(
                "Labyrinth seal ring {style} {}×{}×{}, {material_name}",
                decimal(bore, 2),
                decimal(bore + 2.0 * snap(height, 0.5), 2),
                decimal(snap(width, 0.5), 2)
            ),
        );
        let slot = part.material(material);

        let (ri, h, w) = (0.5 * bore * MM, height * MM, width * MM);
        let ro = ri + h;
        let e = Corner::Chamfer((0.04 * h).max(0.2 * MM));
        let sharp = Corner::Sharp;
        let mut pts: Vec<(Vec2, Corner)> = vec![(Vec2::new(ri, 0.0), e)];
        let (fins, o_ring) = (self.fins as usize, self.o_ring);
        if axial {
            let depth = (0.45 * w).min(0.6 * h);
            let span = 0.75 * h;
            let pitch = span / (fins as f32 + 0.5);
            let r0 = ri + 0.12 * h;
            pts.push((Vec2::new(r0, 0.0), sharp));
            for k in 0..fins {
                let x = r0 + pitch * (k as f32 + 0.5);
                pts.push((Vec2::new(x, 0.0), sharp));
                pts.push((Vec2::new(x, depth), Corner::Fillet(0.1 * pitch)));
                pts.push((Vec2::new(x + 0.5 * pitch, depth), Corner::Fillet(0.1 * pitch)));
                pts.push((Vec2::new(x + 0.5 * pitch, 0.0), sharp));
            }
            pts.push((Vec2::new(ro, 0.0), e));
        } else {
            pts.push((Vec2::new(ro, 0.0), e));
        }
        let spigot = self.spigot;
        if o_ring {
            let (g0, g1, gd) = (0.35 * w, 0.35 * w + (0.25 * w).min(3.0 * MM), (0.3 * h).min(2.5 * MM));
            pts.push((Vec2::new(ro, g0), Corner::Chamfer(0.15 * MM)));
            pts.push((Vec2::new(ro - gd, g0), Corner::Fillet(0.2 * MM)));
            pts.push((Vec2::new(ro - gd, g1), Corner::Fillet(0.2 * MM)));
            pts.push((Vec2::new(ro, g1), Corner::Chamfer(0.15 * MM)));
        }
        if spigot {
            let step = 0.25 * h;
            pts.push((Vec2::new(ro, 0.8 * w), sharp));
            pts.push((Vec2::new(ro - step, 0.8 * w), Corner::Fillet(0.2 * MM)));
            pts.push((Vec2::new(ro - step, w), e));
        } else {
            pts.push((Vec2::new(ro, w), e));
        }
        if axial {
            pts.push((Vec2::new(ri, w), e));
        } else {
            let pitch = w / (fins as f32 + 1.0);
            let depth = (0.35 * h).min(1.5 * pitch);
            pts.push((Vec2::new(ri, w), e));
            for k in (0..fins).rev() {
                let y = pitch * (k as f32 + 1.0);
                let half = 0.3 * pitch;
                pts.push((Vec2::new(ri, y + half), sharp));
                pts.push((Vec2::new(ri + depth, y + half), Corner::Fillet(0.08 * pitch)));
                pts.push((Vec2::new(ri + depth, y - half), Corner::Fillet(0.08 * pitch)));
                pts.push((Vec2::new(ri, y - half), sharp));
            }
        }
        let points: Vec<Vec2> = pts.iter().map(|p| p.0).collect();
        let corners: Vec<Corner> = pts.iter().map(|p| p.1).collect();
        let section = rounded(&points, &corners, true);
        part.add(slot, &revolve_closed(&section, segments_for(ro) + 32));
        part.hulls(hull::ring(ri, ro, 0.0, w, 8));
        part.symmetry(Symmetry::revolution(Vec3::Y));
        part
    }
}
