use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Affine3A, Mat3, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::CastValveBody;
use super::build::{extrude, revolve_runs, rounded_slab, strip_wall};
use super::clearance;
use super::spec::BoltHole;
use crate::families::fluid::Port;
use crate::finish::{self, Grain};
use crate::hole::{Bore, Step};
use crate::mesh::{
    Corner, LAY_FLAT, Shape, along, arc, cap, circle, circle_at, cylinder, densify, fillet_arc, grid, lathe, polygon_radius, prism, radial,
    rect, revolve, revolve_closed, rounded, rounded_rect, segments_for, slot, sphere, tube,
};
use crate::metric::{MM, Metric};
use crate::{Part, hull, metric};

#[derive(Clone, Debug)]
pub struct CastFinish {
    pub name: String,
    pub cast: Material,
    pub machined: Material,
}

impl CastFinish {
    pub fn sample(rng: &mut Rng, aluminium_odds: f32) -> Self {
        if rng.chance(aluminium_odds) { Self::aluminium(rng) } else { Self::iron(rng) }
    }

    pub fn aluminium(rng: &mut Rng) -> Self {
        let painted = rng.chance(0.4);
        let color = finish::machine_color(rng);
        let cast = if painted { finish::powder_coat(rng, color) } else { finish::cast_aluminium(rng) };
        let name = format!("EN AC-AlSi10Mg{}", if painted { ", painted" } else { "" });
        Self { name, cast, machined: finish::aluminium(rng, Grain::U) }
    }

    pub fn iron(rng: &mut Rng) -> Self {
        let painted = rng.chance(0.75);
        let color = finish::machine_color(rng);
        let cast = if painted { finish::paint(rng, color) } else { finish::cast_iron(rng) };
        let name = format!("EN-GJL-250{}", if painted { ", painted" } else { "" });
        Self { name, cast, machined: finish::machined_cast_iron(rng, Grain::U) }
    }

    pub fn valve(rng: &mut Rng, flanged: bool) -> Self {
        if !flanged {
            let m = finish::bronze(rng, false);
            return Self { name: "CC491K bronze".into(), cast: m, machined: finish::brass(rng, Grain::U) };
        }
        match rng.below(4) {
            0 => Self { name: "1.4408 stainless".into(), cast: finish::cast_stainless(rng), machined: finish::stainless(rng, Grain::U) },
            _ => {
                let color =
                    *rng.choose(&[Vec3::new(0.02, 0.1, 0.32), Vec3::new(0.45, 0.04, 0.03), Vec3::splat(0.03), Vec3::new(0.03, 0.18, 0.08)]);
                let shade = color * rng.range(&(0.9..1.1));
                Self {
                    name: "EN-GJS-400 epoxy coated".into(),
                    cast: finish::paint(rng, shade),
                    machined: finish::machined_cast_iron(rng, Grain::U),
                }
            }
        }
    }
}

fn flange_hole(place: Affine3A, p: Vec2, face: f32, d: f32, depth: f32) -> BoltHole {
    let at = (place * LAY_FLAT).transform_point3(Vec3::new(p.x, p.y, face));
    BoltHole { at, axis: place.transform_vector3(Vec3::NEG_Y).normalize(), d, depth, thread: None }
}

fn clear_depth(part: &Part, hole: &BoltHole) -> f32 {
    let r = 0.5 * hole.d - 0.05 * MM;
    part.pieces.iter().flat_map(|p| p.positions()).fold(hole.depth, |depth, v| {
        let along = (v - hole.at).dot(hole.axis);
        let off = (v - hole.at - hole.axis * along).length();
        if along > 0.1 * MM && along < depth && off < r { along - 0.1 * MM } else { depth }
    })
}

pub fn bearing_cap(rng: &mut Rng) -> Part {
    EndCap::sample(rng).build(rng)
}

pub const END_CAP_BEARINGS: [f32; 11] = [35.0, 40.0, 47.0, 52.0, 62.0, 72.0, 80.0, 90.0, 100.0, 110.0, 120.0];

#[derive(Clone, Debug)]
pub struct EndCap {
    pub bearing_od: f32,
    pub through: bool,
    pub shaft: f32,
    pub bolts: u32,
    pub bolt: f32,
    pub spigot_height: f32,
    pub dome: f32,
    pub finish: CastFinish,
    seal: f32,
}

impl EndCap {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::with_bearing(*rng.choose(&END_CAP_BEARINGS) * MM, rng)
    }

    pub fn with_bearing(od: f32, rng: &mut Rng) -> Self {
        let through = rng.chance(0.5);
        let finish = CastFinish::sample(rng, 0.3);
        let r_s = 0.5 * od;
        let bolt = if od < 50.0 * MM {
            6.0
        } else if od < 90.0 * MM {
            8.0
        } else {
            10.0
        };
        let spigot_height = rng.range(&(0.1..0.2)) * r_s + 2.0 * MM;
        let dome = rng.range(&(0.25..0.6)) * r_s;
        let bolts = if od > 80.0 * MM { 6 } else { *rng.choose(&[3u32, 4, 4, 6]) };
        let seal = rng.range(&(0.25..0.4));
        Self { bearing_od: od, through, shaft: metric::round_mm(0.55 * r_s), bolts, bolt, spigot_height, dome, finish, seal }
    }

    fn wall(&self) -> f32 {
        (0.04 * self.bearing_od).max(3.0 * MM)
    }

    fn hole_radius(&self) -> f32 {
        0.5 * clearance(self.bolt) * MM
    }

    fn bc(&self) -> f32 {
        0.5 * self.bearing_od + 1.6 * self.hole_radius() + 3.0 * MM
    }

    pub fn bolt_circle(&self) -> f32 {
        2.0 * self.bc()
    }

    pub fn flange_diameter(&self) -> f32 {
        2.0 * (self.bc() + 2.2 * self.hole_radius())
    }

    pub fn flange_thickness(&self) -> f32 {
        (0.06 * self.bearing_od).max(6.0 * MM)
    }

    pub fn spigot_bore(&self) -> f32 {
        self.bearing_od - 2.0 * self.wall()
    }

    pub fn top(&self) -> f32 {
        self.flange_thickness() + self.dome
    }

    pub fn holes(&self) -> Vec<BoltHole> {
        let (bc, t_f) = (self.bc(), self.flange_thickness());
        (0..self.bolts)
            .map(|k| {
                let p = Vec2::from_angle(TAU * k as f32 / self.bolts as f32) * bc;
                BoltHole { at: Vec3::new(p.x, t_f, -p.y), axis: Vec3::NEG_Y, d: 2.0 * self.hole_radius(), depth: t_f, thread: None }
            })
            .collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (bearing_od, through) = (self.bearing_od, self.through);
        let r_s = 0.5 * bearing_od;
        let wall = self.wall();
        let bolt = self.bolt;
        let hole = self.hole_radius();
        let bc = self.bc();
        let r_f = 0.5 * self.flange_diameter();
        let t_f = self.flange_thickness();
        let h_s = self.spigot_height;
        let r_c = r_s - wall;
        let r_b = bc - 1.6 * hole;
        let dome = self.dome;
        let top = t_f + dome;
        let count = self.bolts;
        let shaft = self.shaft;
        let mut part = Part::new(
            "bearing_cap",
            format!(
                "bearing end cap {} for {:.0} mm bearing, {count} × M{bolt}, {}",
                if through { "with shaft seal" } else { "closed" },
                bearing_od / MM,
                self.finish.name
            ),
        );
        let cast = part.material(self.finish.cast.clone());
        let machined = part.material(self.finish.machined.clone());
        let mut holes: Vec<Vec<Vec2>> =
            (0..count).map(|k| circle_at(Vec2::from_angle(TAU * k as f32 / count as f32) * bc, hole, 24)).collect();
        holes.push(circle(r_c + 0.3 * MM, 64));
        let (walls, caps) = extrude(&circle(r_f, segments_for(r_f).max(64)), &holes, 0.0, t_f);
        part.add(cast, &walls.transformed(LAY_FLAT));
        part.add(machined, &caps.transformed(LAY_FLAT));
        let f = 0.3 * dome.min(r_b - r_c);
        let c = 0.6 * MM;
        let ceiling = top - wall;
        let mut profile = Vec::new();
        let run_a;
        let run_b;
        if through {
            let seal = shaft + self.seal * (r_c - shaft);
            let seal_depth = 0.6 * (top - t_f).clamp(4.0 * MM, 10.0 * MM);
            profile.extend([Vec2::new(shaft, ceiling), Vec2::new(r_c - f, ceiling)]);
            profile.extend(
                fillet_arc(Vec2::new(r_c - f, ceiling), Vec2::new(r_c, ceiling - f), Vec2::new(r_c - f, ceiling - f), 4)
                    .into_iter()
                    .skip(1),
            );
            run_a = profile.len();
            profile.extend([
                Vec2::new(r_c, -h_s + c),
                Vec2::new(r_c + c, -h_s),
                Vec2::new(r_s - c, -h_s),
                Vec2::new(r_s, -h_s + c),
                Vec2::new(r_s, 0.0),
                Vec2::new(r_b + 1.0 * MM, t_f - 0.5 * MM),
            ]);
            run_b = profile.len();
            profile.extend(fillet_arc(Vec2::new(r_b + f, t_f), Vec2::new(r_b, t_f + f), Vec2::new(r_b + f, t_f + f), 4));
            profile.extend(fillet_arc(
                Vec2::new(r_b - 0.1 * dome, top - f),
                Vec2::new(r_b - 0.1 * dome - f, top),
                Vec2::new(r_b - 0.1 * dome - f, top - f),
                4,
            ));
            let run_c = profile.len();
            profile.extend([
                Vec2::new(seal + c, top),
                Vec2::new(seal, top - c),
                Vec2::new(seal, top - seal_depth),
                Vec2::new(shaft + c, top - seal_depth),
                Vec2::new(shaft, top - seal_depth - c),
                Vec2::new(shaft, ceiling),
            ]);
            let shapes = revolve_runs(&profile, &[(0, run_a), (run_a, run_b), (run_b, run_c), (run_c, profile.len() - 1)], 96);
            for (k, s) in shapes.iter().enumerate() {
                part.add(if k % 2 == 1 { machined } else { cast }, s);
            }
            let (_, rubber) = finish::elastomer(rng);
            let seal_m = part.material(rubber);
            let lip = [
                Vec2::new(shaft + 0.3 * MM, top - seal_depth + 0.2 * MM),
                Vec2::new(seal - 0.05 * MM, top - seal_depth + 0.2 * MM),
                Vec2::new(seal - 0.05 * MM, top - 0.8 * MM),
                Vec2::new(shaft + 1.5 * MM, top - 0.8 * MM),
                Vec2::new(shaft + 0.3 * MM, top - 0.4 * seal_depth),
            ];
            part.add(seal_m, &revolve_closed(&lip, 96));
            part.hulls(hull::ring(shaft, r_b, t_f, top, 8));
        } else {
            profile.extend([Vec2::new(0.0, ceiling), Vec2::new(r_c - f, ceiling)]);
            profile.extend(
                fillet_arc(Vec2::new(r_c - f, ceiling), Vec2::new(r_c, ceiling - f), Vec2::new(r_c - f, ceiling - f), 4)
                    .into_iter()
                    .skip(1),
            );
            run_a = profile.len();
            profile.extend([
                Vec2::new(r_c, -h_s + c),
                Vec2::new(r_c + c, -h_s),
                Vec2::new(r_s - c, -h_s),
                Vec2::new(r_s, -h_s + c),
                Vec2::new(r_s, 0.0),
                Vec2::new(r_b + 1.0 * MM, t_f - 0.5 * MM),
            ]);
            run_b = profile.len();
            profile.extend(fillet_arc(Vec2::new(r_b + f, t_f), Vec2::new(r_b, t_f + f), Vec2::new(r_b + f, t_f + f), 4));
            let crown = 0.15 * dome;
            profile.extend(rounded(
                &[Vec2::new(r_b - 0.1 * dome, top - 2.0 * f), Vec2::new(r_b - 0.1 * dome, top), Vec2::new(0.0, top + crown)],
                &[Corner::Sharp, Corner::Fillet(2.0 * f)],
                false,
            ));
            let shapes = revolve_runs(&profile, &[(0, run_a), (run_a, run_b), (run_b, profile.len() - 1)], 96);
            for (k, s) in shapes.iter().enumerate() {
                part.add(if k == 1 { machined } else { cast }, s);
            }
            part.hull(hull::cylinder(r_b, t_f, top + crown));
        }
        part.hull(hull::cylinder(r_f, 0.0, t_f));
        part.hulls(hull::ring(r_c, r_s, -h_s, 0.0, 8));
        part.symmetry(Symmetry::cyclic(Vec3::Y, count));
        part
    }
}

fn hex_bolt_head(size: &metric::Metric, at: Vec3) -> Shape {
    let s = 0.5 * size.hex * MM;
    let k = size.hex_head * MM;
    let wide = s / (PI / 6.0).cos() * 1.02;
    let top = 0.92 * s;
    let profile = densify(
        &[Vec2::new(0.0, 0.0), Vec2::new(wide, 0.0), Vec2::new(wide, k - 0.5 * (wide - top)), Vec2::new(top, k), Vec2::new(0.0, k)],
        0.15 * s,
        false,
    );
    radial(profile.len(), 48, false, |theta, i| Vec2::new(profile[i].x.min(polygon_radius(6, s, 0.0, theta)), profile[i].y))
        .transformed(Affine3A::from_translation(at))
}

pub fn motor_end_shield(rng: &mut Rng) -> Part {
    MotorEndShield::sample(rng).build(rng)
}

pub const END_SHIELD_SPIGOTS: [f32; 7] = [110.0, 120.0, 140.0, 160.0, 180.0, 200.0, 230.0];

pub const END_SHIELD_BEARINGS: [(u32, f32, f32); 6] =
    [(6201, 32.0, 12.0), (6202, 35.0, 15.0), (6204, 47.0, 20.0), (6205, 52.0, 25.0), (6206, 62.0, 30.0), (6208, 80.0, 40.0)];

#[derive(Clone, Debug)]
pub struct MotorEndShield {
    pub spigot: f32,
    pub bearing: (u32, f32, f32),
    pub spigot_height: f32,
    pub flange_overhang: f32,
    pub dish: f32,
    pub lugs: u32,
    pub ribs: u32,
    pub bolt: f32,
    pub finish: CastFinish,
    rib_height: f32,
}

impl MotorEndShield {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::with_spigot(*rng.choose(&END_SHIELD_SPIGOTS) * MM, rng)
    }

    pub fn with_spigot(spigot: f32, rng: &mut Rng) -> Self {
        let r_sp = 0.5 * spigot;
        let finish = CastFinish::sample(rng, 0.65);
        let fits: Vec<(u32, f32, f32)> = END_SHIELD_BEARINGS.iter().filter(|b| b.1 * MM < 0.66 * r_sp).copied().collect();
        let bearing = if fits.is_empty() { END_SHIELD_BEARINGS[0] } else { *rng.choose(&fits) };
        let spigot_height = rng.range(&(4.0..8.0)) * MM;
        let flange_overhang = rng.range(&(3.0..7.0)) * MM;
        let dish = rng.range(&(0.15..0.35)) * r_sp;
        let lugs = *rng.choose(&[4u32, 4, 6]);
        let ribs = lugs * *rng.choose(&[1u32, 2, 2]);
        let rib_height = rng.range(&(0.6..1.2));
        let bolt = if r_sp > 90.0 * MM { 10.0 } else { 8.0 };
        Self { spigot, bearing, spigot_height, flange_overhang, dish, lugs, ribs, bolt, finish, rib_height }
    }

    fn walls(&self) -> (f32, f32) {
        let t = (0.025 * self.spigot).max(4.0 * MM);
        (t, 1.5 * t)
    }

    pub fn flange_diameter(&self) -> f32 {
        self.spigot + 2.0 * self.flange_overhang
    }

    pub fn flange_thickness(&self) -> f32 {
        self.walls().1
    }

    fn hub(&self) -> (f32, f32) {
        let seat = 0.3 * self.bearing.1 * MM;
        let y_top = self.flange_thickness() + self.dish;
        (y_top, y_top - 0.25 * seat - 2.0 * MM)
    }

    pub fn bearing_seat(&self) -> (f32, f32, f32) {
        let seat = 0.3 * self.bearing.1 * MM;
        let floor = self.hub().1;
        (self.bearing.1 * MM, floor - seat, floor)
    }

    pub fn shaft_hole(&self) -> f32 {
        self.bearing.2 * MM + 4.0 * MM
    }

    pub fn top(&self) -> f32 {
        self.hub().0
    }

    fn lug(&self) -> (f32, f32, f32) {
        let hole = 0.5 * clearance(self.bolt) * MM;
        let lug_r = hole + 4.0 * MM;
        (hole, lug_r, 0.5 * self.flange_diameter() + 0.6 * lug_r)
    }

    pub fn holes(&self) -> Vec<BoltHole> {
        let (hole, _, at) = self.lug();
        let t_f = self.flange_thickness();
        (0..self.lugs)
            .map(|k| {
                let p = Vec2::from_angle(-TAU * k as f32 / self.lugs as f32) * at;
                BoltHole { at: Vec3::new(p.x, t_f, p.y), axis: Vec3::NEG_Y, d: 2.0 * hole, depth: t_f, thread: None }
            })
            .collect()
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let mut part = self.cataloged();
        part.transform(Affine3A::from_translation(Vec3::NEG_Y * self.spigot_height));
        part
    }

    fn cataloged(&self) -> Part {
        let r_sp = 0.5 * self.spigot;
        let (series, od, bore) = (self.bearing.0, self.bearing.1 * MM, self.bearing.2 * MM);
        let mut part = Part::new(
            "motor_end_shield",
            format!("motor end shield, spigot Ø{:.0}, bearing {series}, {}", 2.0 * r_sp / MM, self.finish.name),
        );
        let cast = part.material(self.finish.cast.clone());
        let machined = part.material(self.finish.machined.clone());
        let (t, t_f) = self.walls();
        let h_sp = self.spigot_height;
        let r_f = 0.5 * self.flange_diameter();
        let r_b = 0.5 * od;
        let r_h = r_b + 1.4 * t;
        let r_s = 0.5 * bore + 2.0 * MM;
        let seat = 0.3 * od;
        let dish = self.dish;
        let y_top = h_sp + t_f + dish;
        let y_floor = y_top - 0.25 * seat - 2.0 * MM;
        let c = 0.8 * MM;
        let inner_out = r_sp - t;
        let profile = vec![
            Vec2::new(inner_out, 0.0),
            Vec2::new(r_sp - c, 0.0),
            Vec2::new(r_sp, c),
            Vec2::new(r_sp, h_sp),
            Vec2::new(r_f, h_sp),
            Vec2::new(r_f, h_sp + t_f - c),
            Vec2::new(r_f - c, h_sp + t_f),
            Vec2::new(r_f - t_f, h_sp + t_f),
            Vec2::new(r_h + 0.5 * t, y_top - 1.5 * t),
            Vec2::new(r_h, y_top - c),
            Vec2::new(r_h - c, y_top),
            Vec2::new(r_s + c, y_top),
            Vec2::new(r_s, y_top - c),
            Vec2::new(r_s, y_floor),
            Vec2::new(r_b, y_floor),
            Vec2::new(r_b, y_floor - seat + c),
            Vec2::new(r_b + c, y_floor - seat),
            Vec2::new(r_h, y_floor - seat),
            Vec2::new(r_h + t, h_sp + t_f - t),
            Vec2::new(inner_out, h_sp),
        ];
        let mut closed = profile.clone();
        closed.push(profile[0]);
        let runs = [(0, 4), (4, 8), (8, 17), (17, 20)];
        let shapes = revolve_runs(&closed, &runs, 128);
        for (k, s) in shapes.iter().enumerate() {
            part.add(if k % 2 == 0 { machined } else { cast }, s);
        }
        let (lugs, ribs) = (self.lugs, self.ribs);
        let rib_t = 0.7 * t;
        let rib_h = self.rib_height * t;
        let (a, b) = (Vec2::new(r_f - t_f, h_sp + t_f), Vec2::new(r_h + 0.5 * t, y_top - 1.5 * t));
        let normal = (b - a).perp().normalize() * if (b - a).perp().y < 0.0 { -1.0 } else { 1.0 };
        let section =
            [a - normal * 2.0 * MM, b - normal * 2.0 * MM, b + normal * rib_h + Vec2::new(-0.3 * t, 0.0), a + normal * rib_h * 0.4];
        let rib = prism(&section, &[], -0.5 * rib_t, 0.5 * rib_t, 0.3 * rib_t);
        for k in 0..ribs {
            let angle = TAU * (k as f32 + 0.5) / ribs as f32;
            part.add(cast, &rib.clone().transformed(Affine3A::from_rotation_y(angle)));
        }
        let (hole, lug_r, at) = self.lug();
        let outline: Vec<Vec2> = slot(Vec2::new(r_f - 2.0 * lug_r, 0.0), Vec2::new(at, 0.0), lug_r, 12);
        let (walls, caps) = extrude(&outline, &[circle_at(Vec2::new(at, 0.0), hole, 24)], h_sp, h_sp + t_f);
        let ear = walls.transformed(LAY_FLAT);
        let ear_caps = caps.transformed(LAY_FLAT);
        for k in 0..lugs {
            let turn = Affine3A::from_rotation_y(TAU * k as f32 / lugs as f32);
            part.add(cast, &ear.clone().transformed(turn));
            part.add(machined, &ear_caps.clone().transformed(turn));
            part.hull(hull::transformed(
                &hull::cuboid(Vec3::new(r_f - lug_r, h_sp, -lug_r), Vec3::new(at + lug_r, h_sp + t_f, lug_r)),
                turn,
            ));
        }
        part.hull(hull::frustum(r_f, h_sp, r_h + t, y_top));
        part.hulls(hull::ring(inner_out, r_sp, 0.0, h_sp, 8));
        part.symmetry(Symmetry::cyclic(Vec3::Y, lugs));
        part
    }
}

pub fn gearbox_housing(rng: &mut Rng) -> Part {
    GearboxHousing::sample(rng).build(rng)
}

pub const GEARBOX_BEARINGS: [f32; 6] = [40.0, 47.0, 52.0, 62.0, 72.0, 80.0];

#[derive(Clone, Debug)]
pub struct GearboxHousing {
    pub bores: Vec<f32>,
    pub distances: Vec<f32>,
    pub wall: f32,
    pub depth: f32,
    pub height: f32,
    pub end_room: f32,
    pub corner: f32,
    pub foot_thickness: f32,
    pub foot: f32,
    pub boss_length: f32,
    pub flange_width: f32,
    pub flange_thickness: f32,
    pub flange_bolts: u32,
    pub flange_bolt: f32,
    pub drain_front: bool,
    pub finish: CastFinish,
}

impl GearboxHousing {
    pub fn sample(rng: &mut Rng) -> Self {
        let shafts = *rng.choose(&[2usize, 2, 3]);
        let finish = CastFinish::sample(rng, 0.3);
        let bores: Vec<f32> = (0..shafts).map(|k| GEARBOX_BEARINGS[(k + rng.below(3)).min(5)] * MM).collect();
        let wall = rng.range(&(6.0..10.0)) * MM;
        let gap = rng.range(&(15.0..30.0)) * MM;
        let mut g = Self {
            distances: Vec::new(),
            bores,
            wall,
            depth: 0.0,
            height: 0.0,
            end_room: gap.max(20.0 * MM),
            corner: 0.0,
            foot_thickness: 0.0,
            foot: 0.0,
            boss_length: 0.0,
            flange_width: 0.0,
            flange_thickness: 0.0,
            flange_bolts: 2,
            flange_bolt: 10.0,
            drain_front: true,
            finish,
        };
        g.distances = (1..shafts).map(|k| g.min_distance(k - 1) + gap).collect();
        g.depth = rng.range(&(0.5..0.9)) * g.width().min(260.0 * MM);
        g.foot_thickness = rng.range(&(10.0..16.0)) * MM;
        g.height = g.min_height().max(0.35 * g.depth) + rng.range(&(0.0..30.0)) * MM;
        g.corner = rng.range(&(12.0..25.0)) * MM;
        g.foot = (rng.range(&(15.0..25.0)) * MM).max((clearance(g.foot_bolt()) + 8.0) * MM);
        g.boss_length = rng.range(&(8.0..18.0)) * MM;
        g.flange_width = rng.range(&(14.0..22.0)) * MM;
        g.flange_thickness = rng.range(&(10.0..16.0)) * MM;
        g.flange_bolt = if g.flange_width > 18.0 * MM { 12.0 } else { 10.0 };
        g.flange_bolts = ((g.depth - 2.0 * g.corner) / (70.0 * MM)).ceil().max(2.0) as u32;
        g.drain_front = rng.chance(0.5);
        g
    }

    fn boss(r: f32) -> f32 {
        r + (0.25 * r).max(6.0 * MM)
    }

    pub fn min_distance(&self, k: usize) -> f32 {
        Self::boss(0.5 * self.bores[k]) + Self::boss(0.5 * self.bores[k + 1])
    }

    pub fn min_height(&self) -> f32 {
        0.5 * self.bores.iter().copied().fold(0.0, f32::max) + self.foot_thickness + self.wall + 15.0 * MM
    }

    fn xs(&self) -> Vec<f32> {
        let mut xs = vec![0.0];
        for k in 1..self.bores.len() {
            let d = self.distances.get(k - 1).copied().unwrap_or(0.0).max(self.min_distance(k - 1));
            xs.push(xs[k - 1] + d);
        }
        let shift = 0.5 * xs[xs.len() - 1];
        xs.iter().map(|x| x - shift).collect()
    }

    pub fn width(&self) -> f32 {
        let xs = self.xs();
        let n = self.bores.len();
        xs[n - 1] - xs[0] + Self::boss(0.5 * self.bores[0]) + Self::boss(0.5 * self.bores[n - 1]) + 2.0 * self.end_room
    }

    fn split(&self) -> f32 {
        self.height.max(self.min_height())
    }

    pub fn shafts(&self) -> Vec<Vec3> {
        let h = self.split();
        self.xs().into_iter().map(|x| Vec3::new(x, h, 0.0)).collect()
    }

    pub fn seat(&self) -> (f32, f32) {
        (0.5 * self.depth - 0.5 * self.wall, 0.5 * self.depth + self.boss_length)
    }

    fn foot_bolt(&self) -> f32 {
        if self.width() > 250.0 * MM { 12.0 } else { 10.0 }
    }

    pub fn foot_holes(&self) -> Vec<BoltHole> {
        let half = Vec2::new(0.5 * self.width(), 0.5 * self.depth);
        let hr = 0.5 * clearance(self.foot_bolt()) * MM;
        [Vec2::new(1.0, 1.0), Vec2::new(-1.0, 1.0), Vec2::new(-1.0, -1.0), Vec2::new(1.0, -1.0)]
            .iter()
            .map(|s| {
                let p = Vec2::new(half.x + 0.5 * self.foot, half.y - 2.0 * hr - 4.0 * MM) * *s;
                BoltHole {
                    at: Vec3::new(p.x, self.foot_thickness, -p.y),
                    axis: Vec3::NEG_Y,
                    d: 2.0 * hr,
                    depth: self.foot_thickness,
                    thread: None,
                }
            })
            .collect()
    }

    pub fn split_holes(&self) -> Vec<BoltHole> {
        let half = Vec2::new(0.5 * self.width(), 0.5 * self.depth);
        let z = half.y - self.corner;
        let bolt_r = 0.5 * clearance(self.flange_bolt) * MM;
        let count = self.flange_bolts;
        let mut holes = Vec::new();
        for side in [1.0f32, -1.0] {
            for k in 0..count {
                let p = Vec2::new(side * (half.x + 0.5 * self.flange_width), -z + 2.0 * z * (k as f32 + 0.5) / count as f32);
                holes.push(BoltHole {
                    at: Vec3::new(p.x, self.split(), -p.y),
                    axis: Vec3::NEG_Y,
                    d: 2.0 * bolt_r,
                    depth: self.flange_thickness,
                    thread: None,
                });
            }
        }
        holes
    }

    pub fn holes(&self) -> Vec<BoltHole> {
        let mut h = self.split_holes();
        h.extend(self.foot_holes());
        h
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let bores: Vec<f32> = self.bores.iter().map(|d| 0.5 * d).collect();
        let shafts = bores.len();
        let xs = self.xs();
        let t = self.wall;
        let boss = Self::boss;
        let w = self.width();
        let d = self.depth;
        let foot_t = self.foot_thickness;
        let h = self.split();
        let corner = self.corner;
        let mut part = Part::new(
            "gearbox_housing",
            format!("gearbox housing, lower half, {shafts} shafts, {:.0}×{:.0}×{:.0}, {}", w / MM, d / MM, h / MM, self.finish.name),
        );
        let cast = part.material(self.finish.cast.clone());
        let machined = part.material(self.finish.machined.clone());
        let half = Vec2::new(0.5 * w, 0.5 * d);
        let mut split: Vec<f32> = Vec::new();
        for (&xc, &r) in xs.iter().zip(&bores) {
            for k in 0..=24 {
                split.push(xc + r * (PI * k as f32 / 24.0).cos());
            }
            split.extend([xc - r - 2.0 * MM, xc + r + 2.0 * MM]);
        }
        split.retain(|x| x.abs() < half.x - corner - 1.0 * MM);
        split.sort_by(f32::total_cmp);
        let mut outline = Vec::new();
        let quarter = |c: Vec2, a0: f32| arc(c, corner, a0, a0 + FRAC_PI_2, 8);
        outline.extend(split.iter().map(|&x| Vec2::new(x, -half.y)));
        outline.extend(quarter(Vec2::new(half.x - corner, -half.y + corner), -FRAC_PI_2));
        outline.extend(quarter(Vec2::new(half.x - corner, half.y - corner), 0.0));
        outline.extend(split.iter().rev().map(|&x| Vec2::new(x, half.y)));
        outline.extend(quarter(Vec2::new(-half.x + corner, half.y - corner), FRAC_PI_2));
        outline.extend(quarter(Vec2::new(-half.x + corner, -half.y + corner), PI));
        let band = 2.0 * MM;
        let floor = t + foot_t;
        let fi = 0.8 * t;
        let outer = [Vec2::new(-MM, foot_t - 0.5 * MM), Vec2::new(0.0, foot_t + 1.0 * MM), Vec2::new(0.0, h - band)];
        let top = [Vec2::new(0.0, h - band), Vec2::new(0.0, h), Vec2::new(-t, h), Vec2::new(-t, h - band)];
        let mut inner = vec![Vec2::new(-t, h - band), Vec2::new(-t, floor + fi)];
        inner.extend(
            fillet_arc(Vec2::new(-t, floor + fi), Vec2::new(-t - fi, floor), Vec2::new(-t - fi, floor + fi), 4).into_iter().skip(1),
        );
        let dip = |p: Vec3| -> f32 {
            if p.z.abs() < half.y - t - 1.0 * MM {
                return 0.0;
            }
            xs.iter()
                .zip(&bores)
                .map(|(&xc, &r)| if (p.x - xc).abs() < r { (r * r - (p.x - xc).powi(2)).max(0.0).sqrt() } else { 0.0 })
                .fold(0.0, f32::max)
        };
        let cut = |s: Shape| s.deform(|p| Vec3::new(p.x, p.y.min(h - dip(p)), p.z));
        part.add(cast, &cut(lathe(&outline, &outer)));
        part.add(machined, &cut(lathe(&outline, &top)));
        part.add(cast, &cut(lathe(&outline, &inner)));
        part.add(cast, &cap(&outline, -t - fi, floor, true, &[]));
        let foot = self.foot;
        let base = rounded_rect(Vec2::new(w + 2.0 * foot, d), 6.0 * MM);
        let base_holes: Vec<Vec<Vec2>> = self.foot_holes().iter().map(|b| circle_at(Vec2::new(b.at.x, -b.at.z), 0.5 * b.d, 24)).collect();
        let (walls, caps) = extrude(&base, &base_holes, 0.0, foot_t);
        part.add(cast, &walls.transformed(LAY_FLAT));
        part.add(machined, &caps.transformed(LAY_FLAT));
        part.hull(hull::cuboid(Vec3::new(-half.x - foot, 0.0, -half.y), Vec3::new(half.x + foot, foot_t, half.y)));
        let length = self.boss_length;
        for side in [1.0f32, -1.0] {
            for (&xc, &r) in xs.iter().zip(&bores) {
                let ro = boss(r);
                let mut section = arc(Vec2::new(xc, h), ro, PI, TAU, 24);
                let bore = arc(Vec2::new(xc, h), r, TAU, PI, 24);
                section.extend(bore.iter().copied());
                let (z0, z1) = self.seat();
                let place = Affine3A::from_scale(Vec3::new(1.0, 1.0, side));
                part.add(cast, &strip_wall(&section[..25], z0, z1).transformed(place));
                part.add(machined, &strip_wall(&section[24..26], z0, z1).transformed(place));
                part.add(machined, &strip_wall(&section[25..], z0, z1).transformed(place));
                part.add(machined, &strip_wall(&[section[49], section[0]], z0, z1).transformed(place));
                let face = super::build::flat_face(&section, &[], z1, true);
                part.add(machined, &face.transformed(place));
                part.add(cast, &super::build::flat_face(&section, &[], z0, false).transformed(place));
                let rib_t = 0.8 * t;
                let zw = 0.5 * d - 1.0 * MM;
                let rib = [
                    Vec2::new(zw, foot_t),
                    Vec2::new(zw + 0.25 * length, foot_t),
                    Vec2::new(zw + 0.8 * length, h - ro + 2.0 * MM),
                    Vec2::new(zw, h - ro + 2.0 * MM),
                ];
                let across = Affine3A::from_mat3(Mat3::from_cols(Vec3::Z, Vec3::Y, Vec3::X));
                part.add(cast, &prism(&rib, &[], xc - 0.5 * rib_t, xc + 0.5 * rib_t, 0.25 * rib_t).transformed(place * across));
                part.hull(hull::transformed(&hull::cuboid(Vec3::new(xc - ro, h - ro, z0), Vec3::new(xc + ro, h, z1)), place));
            }
        }
        let flange_w = self.flange_width;
        let flange_t = self.flange_thickness;
        let split_holes = self.split_holes();
        for side in [1.0f32, -1.0] {
            let x0 = side * (half.x - 0.5 * t);
            let x1 = side * (half.x + flange_w);
            let z = half.y - corner;
            let outline = rounded(&rect(Vec2::new(x0.min(x1), -z), Vec2::new(x0.max(x1), z)), &[Corner::Fillet(3.0 * MM); 4], true);
            let holes: Vec<Vec<Vec2>> =
                split_holes.iter().filter(|b| b.at.x * side > 0.0).map(|b| circle_at(Vec2::new(b.at.x, -b.at.z), 0.5 * b.d, 20)).collect();
            let (walls, caps) = extrude(&outline, &holes, h - flange_t, h);
            part.add(cast, &walls.transformed(LAY_FLAT));
            part.add(machined, &caps.transformed(LAY_FLAT));
            part.hull(hull::cuboid(Vec3::new(x0.min(x1), h - flange_t, -z), Vec3::new(x0.max(x1), h, z)));
        }
        let plug_m = part.material(finish::zinc_plated(rng));
        let size = Metric::of(if h > 120.0 * MM { 20.0 } else { 16.0 });
        let at = Vec3::new(half.x, floor + 0.6 * size.d * MM, 0.25 * d * if self.drain_front { 1.0 } else { -1.0 });
        let to_x = along(at, Vec3::X);
        let pad = 0.9 * size.hex * MM;
        part.add(cast, &cylinder(pad, -2.0 * MM, 4.0 * MM, 1.0 * MM, 48).transformed(to_x));
        part.add(machined, &cylinder(pad - 1.0 * MM, 3.9 * MM, 4.0 * MM, 0.0, 48).transformed(to_x));
        part.add(plug_m, &hex_bolt_head(size, Vec3::Y * 4.0 * MM).transformed(to_x));
        let glass_at = Vec3::new(-half.x, 0.5 * (floor + h), 0.0);
        let to_nx = along(glass_at, Vec3::NEG_X);
        part.add(plug_m, &tube(9.0 * MM, 14.0 * MM, -MM, 4.0 * MM, 0.6 * MM, 48).transformed(to_nx));
        let glass =
            part.material(Material { clearcoat: 1.0, clearcoat_roughness: 0.02, ..Material::plastic(Vec3::new(0.05, 0.04, 0.02), 0.05) });
        part.add(glass, &cylinder(9.05 * MM, -MM, 2.5 * MM, 0.0, 48).transformed(to_nx));
        part.hull(hull::transformed(&hull::cylinder(pad, 0.0, 4.0 * MM + size.hex_head * MM), to_x));
        part.hull(hull::transformed(&hull::cylinder(14.0 * MM, 0.0, 4.0 * MM), to_nx));
        for (lo, hi) in [
            (Vec3::new(-half.x, foot_t, half.y - t), Vec3::new(half.x, h, half.y)),
            (Vec3::new(-half.x, foot_t, -half.y), Vec3::new(half.x, h, -half.y + t)),
            (Vec3::new(half.x - t, foot_t, -half.y), Vec3::new(half.x, h, half.y)),
            (Vec3::new(-half.x, foot_t, -half.y), Vec3::new(-half.x + t, h, half.y)),
        ] {
            part.hull(hull::cuboid(lo, hi));
        }
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn valve_body(rng: &mut Rng) -> Part {
    if rng.chance(0.6) { ValveBody::sample(rng).build(rng) } else { CastValveBody::sample(rng).build(rng) }
}

pub const VALVE_SIZES: [(f32, f32, f32, f32, f32); 6] = [
    (15.0, 95.0, 65.0, 14.0, 130.0),
    (20.0, 105.0, 75.0, 14.0, 150.0),
    (25.0, 115.0, 85.0, 14.0, 160.0),
    (32.0, 140.0, 100.0, 18.0, 180.0),
    (40.0, 150.0, 110.0, 18.0, 200.0),
    (50.0, 165.0, 125.0, 18.0, 230.0),
];

const VALVE_THREADS: [(f32, &str, f32, f32); 4] =
    [(15.0, "G1/2", 20.955, 1.814), (20.0, "G3/4", 26.441, 1.814), (25.0, "G1", 33.249, 2.309), (32.0, "G1-1/4", 41.910, 2.309)];

#[derive(Clone, Debug)]
pub struct ValveBody {
    pub dn: f32,
    pub flanged: bool,
    pub globe: bool,
    pub finish: CastFinish,
}

impl ValveBody {
    pub fn sample(rng: &mut Rng) -> Self {
        let flanged = rng.chance(0.6);
        let dn = rng.choose(&VALVE_SIZES).0;
        Self::new(if flanged { dn } else { dn.min(32.0) }, flanged, rng)
    }

    pub fn new(dn: f32, flanged: bool, rng: &mut Rng) -> Self {
        let finish = CastFinish::valve(rng, flanged);
        Self { dn, flanged, globe: rng.chance(0.5), finish }
    }

    fn size(&self) -> (f32, f32, f32, f32, f32) {
        *VALVE_SIZES.iter().find(|s| s.0 >= self.dn).unwrap_or(&VALVE_SIZES[5])
    }

    fn thread(&self) -> (f32, &'static str, f32, f32) {
        *VALVE_THREADS.iter().find(|g| g.0 >= self.dn).unwrap_or(&VALVE_THREADS[3])
    }

    pub fn face_to_face(&self) -> f32 {
        if self.flanged { self.size().4 * MM } else { (2.6 * self.dn + 40.0) * MM }
    }

    fn body(&self) -> (Vec3, f32) {
        let bore = 0.5 * self.dn * MM;
        let neck_r = bore + (0.25 * bore).max(4.0 * MM);
        let r = if self.globe { Vec3::new(1.9, 1.6, 1.6) * neck_r } else { Vec3::new(1.3, 2.0, 1.2) * neck_r };
        (r, neck_r)
    }

    fn bonnet(&self) -> (f32, f32, f32) {
        let (r, neck_r) = self.body();
        let flange_r = if !self.flanged {
            0.75 * r.y
        } else if self.globe {
            1.25 * r.y
        } else {
            (1.15 * r.x).max(0.5 * self.stem_bore() + 2.0 * self.studs(1.15 * r.x).1 + 7.0 * MM)
        };
        (flange_r, (0.18 * flange_r).max(8.0 * MM), r.y + 0.8 * neck_r)
    }

    pub fn bonnet_face(&self) -> f32 {
        self.bonnet().2
    }

    pub fn stem_bore(&self) -> f32 {
        2.0 * ((0.35 * self.body().1).max(5.0 * MM) + 0.3 * MM)
    }

    fn ends(&self) -> [(f32, Affine3A); 2] {
        let end = 0.5 * self.face_to_face();
        [1.0f32, -1.0].map(|dir| (dir, along(Vec3::X * end * dir, Vec3::X * dir)))
    }

    pub fn ports(&self) -> Vec<Port> {
        self.ends()
            .iter()
            .map(|&(dir, _)| {
                let at = Vec3::X * 0.5 * self.face_to_face() * dir;
                if self.flanged {
                    Port { at, dir: Vec3::X * dir, name: format!("DN {} PN 16", self.dn), d: self.dn * MM, male: false }
                } else {
                    let g = self.thread();
                    Port { at, dir: Vec3::X * dir, name: g.1.into(), d: g.2 * MM, male: false }
                }
            })
            .collect()
    }

    pub fn holes(&self) -> Vec<BoltHole> {
        let mut holes = Vec::new();
        if self.flanged {
            let (_, flange_od, bc, bolt_hole, _) = self.size();
            let t_f = (0.1 * flange_od + 6.0) * MM;
            for (_, place) in self.ends() {
                for k in 0..4 {
                    let p = Vec2::from_angle(FRAC_PI_2 * k as f32 + 0.25 * PI) * 0.5 * bc * MM;
                    holes.push(flange_hole(place, p, -2.0 * MM, bolt_hole * MM, t_f - 2.0 * MM));
                }
            }
            let (flange_r, t_b, top) = self.bonnet();
            let (studs, stud_r) = self.studs(flange_r);
            for k in 0..studs {
                let p = Vec2::from_angle(TAU * k as f32 / studs as f32) * (flange_r - stud_r - 4.0 * MM);
                holes.push(BoltHole { at: Vec3::new(p.x, top, -p.y), axis: Vec3::NEG_Y, d: 2.0 * stud_r, depth: t_b, thread: None });
            }
        }
        holes
    }

    fn studs(&self, flange_r: f32) -> (u32, f32) {
        if flange_r > 40.0 * MM { (6, 0.5 * clearance(12.0) * MM) } else { (4, 0.5 * clearance(10.0) * MM) }
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let flanged = self.flanged;
        let dn = self.dn;
        let (_, flange_od, bc, bolt_hole, _) = self.size();
        let globe = self.globe;
        let mut part = Part::new(
            "valve_body",
            format!(
                "{} valve body DN {dn}, {}, {}",
                if globe { "globe" } else { "gate" },
                if flanged { "flanged PN 16" } else { "threaded G" },
                self.finish.name
            ),
        );
        let cast = part.material(self.finish.cast.clone());
        let machined = part.material(self.finish.machined.clone());
        let bore = 0.5 * dn * MM;
        let len = self.face_to_face();
        let (Vec3 { x: rx, y: ry, z: rz }, neck_r) = self.body();
        part.add(cast, &sphere(1.0, 48).deform(|p| Vec3::new(p.x * rx, p.y * ry, p.z * rz)));
        let segs = segments_for(neck_r).max(48);
        let end = 0.5 * len;
        for (_, place) in self.ends() {
            if flanged {
                let t_f = (0.1 * flange_od + 6.0) * MM;
                let rf = 0.5 * flange_od * MM;
                let raised = 0.5 * (dn + 30.0 + 0.4 * dn) * MM;
                let holes: Vec<Vec<Vec2>> = (0..4)
                    .map(|k| circle_at(Vec2::from_angle(FRAC_PI_2 * k as f32 + 0.25 * PI) * 0.5 * bc * MM, 0.5 * bolt_hole * MM, 20))
                    .chain([circle(bore + 0.3 * MM, segs)])
                    .collect();
                let (walls, caps) = extrude(&circle(rf, 96), &holes, -t_f, -2.0 * MM);
                part.add(cast, &walls.transformed(place * LAY_FLAT));
                part.add(cast, &caps.transformed(place * LAY_FLAT));
                part.add(machined, &tube(bore, raised, -2.0 * MM, 0.0, 0.0, segs).transformed(place));
                let f = 0.3 * (rf - neck_r);
                let mut section = vec![Vec2::new(bore, -end + 0.5 * rx), Vec2::new(neck_r, -end + 0.5 * rx)];
                section.extend(fillet_arc(Vec2::new(neck_r, -t_f - f), Vec2::new(neck_r + f, -t_f), Vec2::new(neck_r + f, -t_f - f), 4));
                section.extend([Vec2::new(neck_r + f, -t_f + 1.0 * MM), Vec2::new(bore, -2.0 * MM)]);
                let neck = revolve_closed(&section, segs);
                part.add(cast, &neck.transformed(place));
                part.hull(hull::transformed(&hull::cylinder(rf, -t_f, 0.0), place));
            } else {
                let (_, _, dd, p) = self.thread();
                let (dd, p) = (dd * MM, p * MM);
                let s = 0.5 * (dd + 8.0 * MM);
                let hex_len = 0.9 * dd;
                let sink = 0.55 * dd;
                let corner = s / (PI / 6.0).cos() * 1.02;
                let profile = densify(
                    &[
                        Vec2::new(0.0, -end + 0.5 * rx),
                        Vec2::new(neck_r, -end + 0.5 * rx),
                        Vec2::new(neck_r, -hex_len - 3.0 * MM),
                        Vec2::new(corner, -hex_len),
                        Vec2::new(corner, -MM),
                        Vec2::new(0.95 * s, 0.0),
                        Vec2::new(sink, 0.0),
                    ],
                    0.1 * s,
                    false,
                );
                part.add(
                    cast,
                    &radial(profile.len(), 48, false, |theta, i| {
                        Vec2::new(profile[i].x.min(polygon_radius(6, s, 0.0, theta)), profile[i].y)
                    })
                    .transformed(place),
                );
                let thread = Bore::new(sink)
                    .then(Step::Thread { d: dd, pitch: p, depth: 0.7 * hex_len })
                    .then(Step::Bore { r: metric::internal_minor(dd, p), depth: end - 0.7 * hex_len - 0.6 * rx });
                part.add(machined, &thread.shape(48).transformed(place));
                part.hull(hull::transformed(&hull::cylinder(corner, -hex_len - 3.0 * MM, 0.0), place));
            }
        }
        let (flange_r, t_b, top) = self.bonnet();
        let stem = (0.35 * neck_r).max(5.0 * MM);
        let neck = rounded(
            &[
                Vec2::new(stem + 0.3 * MM, 0.0),
                Vec2::new(0.9 * rx.min(rz), 0.0),
                Vec2::new(0.75 * flange_r, top - t_b),
                Vec2::new(stem + 0.3 * MM, top - t_b),
            ],
            &[Corner::Sharp, Corner::Sharp, Corner::Fillet(0.3 * flange_r), Corner::Sharp],
            true,
        );
        part.add(cast, &revolve_closed(&neck, 64));
        if flanged {
            let (studs, stud_r) = self.studs(flange_r);
            let mut holes: Vec<Vec<Vec2>> = (0..studs)
                .map(|k| circle_at(Vec2::from_angle(TAU * k as f32 / studs as f32) * (flange_r - stud_r - 4.0 * MM), stud_r, 20))
                .collect();
            holes.push(circle(stem + 0.3 * MM, 48));
            let (walls, caps) = extrude(&circle(flange_r, 96), &holes, top - t_b, top);
            part.add(cast, &walls.transformed(LAY_FLAT));
            part.add(machined, &caps.transformed(LAY_FLAT));
            let stem_bore = Bore::new(stem + 0.3 * MM)
                .then(Step::Cone { r: stem, depth: 0.3 * MM })
                .then(Step::Bore { r: stem, depth: top - 0.3 * MM - ry - 1.0 * MM })
                .then(Step::Shoulder { r: 0.0 });
            part.add(machined, &stem_bore.shape(48).transformed(Affine3A::from_translation(Vec3::Y * top)));
        } else {
            let (dd, p) = ((2.0 * stem / MM + 10.0).round() * MM, 1.5 * MM);
            let s = 0.5 * dd + 4.0 * MM;
            let corner = s / (PI / 6.0).cos() * 1.02;
            let sink = 0.55 * dd;
            let profile = densify(
                &[
                    Vec2::new(stem + 0.3 * MM, top - t_b),
                    Vec2::new(corner, top - t_b),
                    Vec2::new(corner, top - 1.0 * MM),
                    Vec2::new(0.95 * s, top),
                    Vec2::new(sink, top),
                ],
                0.1 * s,
                false,
            );
            part.add(
                cast,
                &radial(profile.len(), 48, false, |theta, i| Vec2::new(profile[i].x.min(polygon_radius(6, s, 0.0, theta)), profile[i].y)),
            );
            let thread = Bore::new(sink)
                .then(Step::Thread { d: dd, pitch: p, depth: 0.8 * t_b })
                .then(Step::Bore { r: metric::internal_minor(dd, p), depth: top - 0.8 * t_b - ry - 1.0 * MM })
                .then(Step::Shoulder { r: 0.0 });
            part.add(machined, &thread.shape(48).transformed(Affine3A::from_translation(Vec3::Y * top)));
        }
        part.hull(hull::cylinder(flange_r, top - t_b, top));
        part.hull(sphere(1.0, 12).deform(|p| Vec3::new(p.x * rx, p.y * ry, p.z * rz)).positions);
        part.hull(hull::transformed(&hull::cylinder(neck_r, -0.5 * len, 0.5 * len), Affine3A::from_rotation_z(FRAC_PI_2)));
        part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
        part
    }
}

pub fn pump_housing(rng: &mut Rng) -> Part {
    PumpHousing::sample(rng).build(rng)
}

pub const PUMP_SIZES: [(f32, f32); 5] = [(32.0, 25.0), (40.0, 32.0), (50.0, 32.0), (50.0, 40.0), (65.0, 50.0)];

fn nozzle_flange(dn: f32) -> (f32, f32, f32) {
    match dn as u32 {
        25 => (115.0, 85.0, 14.0),
        32 => (140.0, 100.0, 18.0),
        40 => (150.0, 110.0, 18.0),
        50 => (165.0, 125.0, 18.0),
        _ => (185.0, 145.0, 18.0),
    }
}

#[derive(Clone, Debug)]
pub struct PumpHousing {
    pub suction_dn: f32,
    pub discharge_dn: f32,
    pub impeller: f32,
    pub suction_length: f32,
    pub finish: CastFinish,
}

impl PumpHousing {
    pub fn sample(rng: &mut Rng) -> Self {
        let (s, d) = *rng.choose(&PUMP_SIZES);
        Self::new(s, d, rng)
    }

    pub fn new(suction: f32, discharge: f32, rng: &mut Rng) -> Self {
        let impeller = 2.0 * rng.range(&(1.1..1.6)) * suction * MM;
        let finish = CastFinish::sample(rng, 0.0);
        let suction_length = 0.5 * Self::width_for(suction) + rng.range(&(30.0..60.0)) * MM;
        Self { suction_dn: suction, discharge_dn: discharge, impeller, suction_length, finish }
    }

    fn width_for(dn: f32) -> f32 {
        0.5 * dn * MM + 12.0 * MM
    }

    fn width(&self) -> f32 {
        Self::width_for(self.suction_dn)
    }

    fn r_end(&self) -> f32 {
        0.5 * self.discharge_dn * MM + 4.0 * MM
    }

    fn spiral(&self, t: f32) -> (Vec3, f32) {
        let r_imp = 0.5 * self.impeller;
        let r_end = self.r_end();
        let r_start = 0.3 * r_end;
        let a = PI + 1.85 * PI * (1.0 - t);
        let r = r_start + (r_end - r_start) * t;
        let reach = r_imp + 0.9 * r;
        (Vec3::new(reach * a.cos(), reach * a.sin(), 0.0), r)
    }

    fn nozzles(&self) -> [(f32, Affine3A); 2] {
        let s_at = along(Vec3::Z * self.suction_length, Vec3::Z);
        let (throat, _) = self.spiral(1.0);
        let top = 0.5 * self.impeller + 1.2 * self.r_end();
        let reach = (0.1 * self.discharge_dn + 16.0) * MM;
        let d_at = Affine3A::from_translation(Vec3::new(throat.x, top + reach, 0.0));
        [(self.suction_dn, s_at), (self.discharge_dn, d_at)]
    }

    pub fn ports(&self) -> Vec<Port> {
        self.nozzles()
            .iter()
            .zip(["suction", "discharge"])
            .map(|(&(dn, at), what)| Port {
                at: at.transform_point3(Vec3::ZERO),
                dir: at.transform_vector3(Vec3::Y),
                name: format!("DN {dn} PN 16 {what}"),
                d: dn * MM,
                male: false,
            })
            .collect()
    }

    pub fn rear(&self) -> (f32, f32, f32) {
        let r_rear = self.rear_radius();
        (2.0 * r_rear, 2.0 * (r_rear - 18.0 * MM), -(0.5 * self.width() + 4.0 * MM) - 15.0 * MM)
    }

    fn rear_radius(&self) -> f32 {
        0.5 * self.impeller + 0.6 * self.r_end() + 12.0 * MM
    }

    fn foot_y(&self) -> f32 {
        -(0.5 * self.impeller + 1.8 * self.r_end()) - 10.0 * MM
    }

    pub fn base(&self) -> f32 {
        self.foot_y()
    }

    pub fn holes(&self) -> Vec<BoltHole> {
        let mut holes = Vec::new();
        for (dn, at) in self.nozzles() {
            let (od, bc, hole) = nozzle_flange(dn);
            let t = (0.1 * od + 6.0) * MM;
            for k in 0..4 {
                let p = Vec2::from_angle(FRAC_PI_2 * k as f32 + 0.25 * PI) * 0.5 * bc * MM;
                holes.push(flange_hole(at, p, -2.0 * MM, hole * MM, t - 2.0 * MM));
            }
        }
        let back = self.back();
        for k in 0..8 {
            let p = Vec2::from_angle(TAU * k as f32 / 8.0) * (self.rear_radius() - 9.0 * MM);
            holes.push(flange_hole(back, p, 12.0 * MM, 14.0 * MM, 14.0 * MM));
        }
        let r_imp = 0.5 * self.impeller;
        for s in [-1.0f32, 1.0] {
            holes.push(BoltHole {
                at: Vec3::new(s * 0.85 * r_imp, self.foot_y() + 14.0 * MM, 0.0),
                axis: Vec3::NEG_Y,
                d: 14.0 * MM,
                depth: 14.0 * MM,
                thread: None,
            });
        }
        let casting = self.casting();
        for h in &mut holes {
            h.depth = clear_depth(&casting, h);
        }
        holes
    }

    fn back(&self) -> Affine3A {
        along(Vec3::NEG_Z * (0.5 * self.width() + 4.0 * MM), Vec3::NEG_Z)
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        self.casting()
    }

    fn casting(&self) -> Part {
        let (dn_s, dn_d) = (self.suction_dn, self.discharge_dn);
        let r_imp = 0.5 * self.impeller;
        let mut part =
            Part::new("pump_housing", format!("volute casing DN {dn_s}/{dn_d}, impeller Ø{:.0}, {}", 2.0 * r_imp / MM, self.finish.name));
        let cast = part.material(self.finish.cast.clone());
        let machined = part.material(self.finish.machined.clone());
        let width = self.width();
        let r_end = self.r_end();
        let steps = 64;
        let spiral = |t: f32| self.spiral(t);
        let mut rows = Vec::new();
        for k in 0..=steps {
            let t = k as f32 / steps as f32;
            let (c, r) = spiral(t);
            let (c2, _) = spiral((t + 1e-3).min(1.0));
            let (c1, _) = spiral((t - 1e-3).max(0.0));
            let tangent = (c2 - c1).normalize();
            let side = tangent.cross(Vec3::Z).normalize();
            rows.push(
                (0..24)
                    .map(|j| {
                        let a = TAU * j as f32 / 24.0;
                        c + (side * a.cos() + Vec3::Z * a.sin()) * r * Vec3::new(1.0, 1.0, (width / r).min(1.3))
                    })
                    .collect::<Vec<_>>(),
            );
        }
        let (throat, _) = spiral(1.0);
        let rise = r_imp + 1.2 * r_end - throat.y;
        for k in 1..=6 {
            let y = throat.y + rise * k as f32 / 6.0;
            let x = throat.x;
            rows.push(
                (0..24)
                    .map(|j| {
                        let a = TAU * j as f32 / 24.0;
                        Vec3::new(x, y, 0.0)
                            + (Vec3::X * a.cos() + Vec3::Z * a.sin()) * r_end * Vec3::new(1.0, 1.0, (width / r_end).min(1.3))
                    })
                    .collect(),
            );
        }
        let mut volute = grid(&rows, true);
        for (row, forward) in [(&rows[0], true), (&rows[rows.len() - 1], false)] {
            let center = row.iter().sum::<Vec3>() / row.len() as f32;
            let base = volute.positions.len() as u32;
            let c = volute.vertex(center, Vec2::ZERO);
            for p in row.iter() {
                volute.vertex(*p, Vec2::new(p.x, p.z));
            }
            let n = row.len() as u32;
            for k in 0..n {
                let (a, b) = (base + 1 + k, base + 1 + (k + 1) % n);
                if forward { volute.triangle(c, a, b) } else { volute.triangle(c, b, a) }
            }
        }
        if volute.signed_volume() < 0.0 {
            volute = volute.flipped();
        }
        part.add(cast, &volute);
        let chamber = rounded(
            &[
                Vec2::new(0.0, -0.5 * width - 4.0 * MM),
                Vec2::new(r_imp + 0.4 * r_end, -0.5 * width - 4.0 * MM),
                Vec2::new(r_imp + 0.4 * r_end, 0.5 * width + 4.0 * MM),
                Vec2::new(0.0, 0.5 * width + 4.0 * MM),
            ],
            &[Corner::Sharp, Corner::Fillet(6.0 * MM), Corner::Fillet(6.0 * MM)],
            false,
        );
        let to_z = Affine3A::from_rotation_x(FRAC_PI_2);
        part.add(cast, &revolve(&chamber, 96).transformed(to_z));
        let flange = |part: &mut Part, dn: f32, at: Affine3A, depth: f32| {
            let (od, bc, hole) = nozzle_flange(dn);
            let (rf, bore) = (0.5 * od * MM, 0.5 * dn * MM);
            let t = (0.1 * od + 6.0) * MM;
            let holes: Vec<Vec<Vec2>> = (0..4)
                .map(|k| circle_at(Vec2::from_angle(FRAC_PI_2 * k as f32 + 0.25 * PI) * 0.5 * bc * MM, 0.5 * hole * MM, 20))
                .chain([circle(bore + 0.3 * MM, 64)])
                .collect();
            let (walls, caps) = extrude(&circle(rf, 96), &holes, -t, -2.0 * MM);
            part.add(cast, &walls.transformed(at * LAY_FLAT));
            part.add(cast, &caps.transformed(at * LAY_FLAT));
            part.add(machined, &tube(bore, 0.5 * (dn + 40.0) * MM, -2.0 * MM, 0.0, 0.0, 64).transformed(at));
            let inside = Bore::new(bore).then(Step::Bore { r: bore, depth: depth - 2.0 * MM }).then(Step::Shoulder { r: 0.0 });
            part.add(cast, &inside.shape(64).transformed(at * Affine3A::from_translation(Vec3::NEG_Y * 2.0 * MM)));
            part.hull(hull::transformed(&hull::cylinder(rf, -t, 0.0), at));
            t
        };
        let [(_, s_at), (_, d_at)] = self.nozzles();
        let suction_len = self.suction_length;
        let t_s = flange(&mut part, dn_s, s_at, suction_len - 0.5 * width - 3.0 * MM);
        part.add(
            cast,
            &revolve_closed(
                &[
                    Vec2::new(0.5 * dn_s * MM + 0.3 * MM, -suction_len + 0.5 * width),
                    Vec2::new(0.5 * dn_s * MM + 7.0 * MM, -suction_len + 0.5 * width),
                    Vec2::new(0.5 * dn_s * MM + 7.0 * MM, -t_s + 0.5 * MM),
                    Vec2::new(0.5 * dn_s * MM + 0.3 * MM, -t_s + 0.5 * MM),
                ],
                64,
            )
            .transformed(s_at),
        );
        let reach = (0.1 * dn_d + 16.0) * MM;
        let t_d = flange(&mut part, dn_d, d_at, reach - 1.0 * MM);
        part.add(
            cast,
            &revolve_closed(
                &[
                    Vec2::new(0.5 * dn_d * MM + 0.3 * MM, -reach - 2.0 * MM),
                    Vec2::new(r_end, -reach - 2.0 * MM),
                    Vec2::new(r_end, -t_d + 0.5 * MM),
                    Vec2::new(0.5 * dn_d * MM + 0.3 * MM, -t_d + 0.5 * MM),
                ],
                64,
            )
            .transformed(d_at),
        );
        let r_rear = self.rear_radius();
        let rear_t = 12.0 * MM;
        let rear_holes: Vec<Vec<Vec2>> = (0..8)
            .map(|k| circle_at(Vec2::from_angle(TAU * k as f32 / 8.0) * (r_rear - 9.0 * MM), 0.5 * 14.0 * MM, 20))
            .chain([circle(0.6 * r_imp, 64)])
            .collect();
        let back = self.back();
        let (walls, caps) = extrude(&circle(r_rear, 128), &rear_holes, -2.0 * MM, rear_t);
        part.add(cast, &walls.transformed(back * LAY_FLAT));
        part.add(machined, &caps.transformed(back * LAY_FLAT));
        part.add(machined, &tube(0.6 * r_imp, r_rear - 18.0 * MM, rear_t - 0.1 * MM, rear_t + 3.0 * MM, 0.5 * MM, 128).transformed(back));
        part.hull(hull::transformed(&hull::cylinder(r_rear, -2.0 * MM, rear_t + 3.0 * MM), back));
        let foot_y = self.foot_y();
        let foot = rounded_rect(Vec2::new(2.2 * r_imp, width + 30.0 * MM), 5.0 * MM);
        let foot_holes: Vec<Vec<Vec2>> = [-1.0f32, 1.0].iter().map(|s| circle_at(Vec2::new(s * 0.85 * r_imp, 0.0), 7.0 * MM, 20)).collect();
        let (walls, caps) = extrude(&foot, &foot_holes, foot_y, foot_y + 14.0 * MM);
        part.add(cast, &walls.transformed(LAY_FLAT));
        part.add(machined, &caps.transformed(LAY_FLAT));
        part.add(
            cast,
            &rounded_slab(&rounded_rect(Vec2::new(0.8 * r_imp, width), 4.0 * MM), foot_y + 13.0 * MM, -r_imp + 2.0 * MM, 0.0, 0.0),
        );
        part.hull(hull::cuboid(
            Vec3::new(-1.1 * r_imp, foot_y, -0.5 * width - 15.0 * MM),
            Vec3::new(1.1 * r_imp, foot_y + 14.0 * MM, 0.5 * width + 15.0 * MM),
        ));
        part.hull(volute.positions.iter().step_by(7).copied().collect());
        part.hull(hull::transformed(&hull::cylinder(r_imp + 0.4 * r_end, -0.5 * width - 4.0 * MM, 0.5 * width + 4.0 * MM), to_z));
        part.hull(hull::transformed(&hull::cylinder(0.5 * dn_s * MM + 7.0 * MM, -suction_len, 0.0), s_at));
        part.symmetry(Symmetry::none());
        part
    }
}
