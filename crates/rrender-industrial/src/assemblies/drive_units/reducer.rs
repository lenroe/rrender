use std::f32::consts::PI;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;

use super::closures::Closures;
use super::{kit, place_keys};
use crate::assemblies::fasteners::Fasteners;
use crate::assembly::Assembly;
use crate::families::bearings::DeepGroove;
use crate::families::drives::{Breather, BreatherStyle, GearPort, SightGlass};
use crate::families::fluid::{DIN_908, PlugSeal, PlugStyle, ScrewPlug};
use crate::families::housings::CastFinish;
use crate::families::molded;
use crate::families::pins::{Circlip, Coating};
use crate::families::transmission::{Gear, GearMaterial, HubBore, Shaft};
use crate::finish;
use crate::mesh::{along, convex_hull};
use crate::metric::{Fit, MM, Metric, round_mm};
use crate::sdf::{Axis, Mesher, Sdf, Sdf2};
use crate::{Joint, Part, hull};

const SEATS: [(f32, &str, f32, f32); 7] = [
    (15.0, "6202", 35.0, 11.0),
    (17.0, "6203", 40.0, 12.0),
    (20.0, "6204", 47.0, 14.0),
    (25.0, "6205", 52.0, 15.0),
    (30.0, "6206", 62.0, 16.0),
    (35.0, "6207", 72.0, 17.0),
    (40.0, "6208", 80.0, 18.0),
];

fn gear_seat(bearing: f32) -> f32 {
    match bearing as u32 {
        15 => 18.0,
        17 => 20.0,
        20 => 24.0,
        25 => 30.0,
        30 => 35.0,
        35 => 40.0,
        _ => 45.0,
    }
}

fn extension(bearing: f32) -> f32 {
    match bearing as u32 {
        15 => 12.0,
        17 => 14.0,
        20 => 16.0,
        25 => 20.0,
        30 => 25.0,
        35 => 30.0,
        _ => 35.0,
    }
}

struct Stage {
    pinion: Gear,
    wheel: Gear,
    z: f32,
}

struct Line {
    x: f32,
    seat: usize,
    front: bool,
    back: bool,
}

impl Line {
    fn bearing(&self) -> (f32, &'static str, f32, f32) {
        let (d, name, od, w) = SEATS[self.seat];
        (d * MM, name, od * MM, w * MM)
    }
}

pub fn helical_gear_reducer(rng: &mut Rng) -> Assembly {
    design(rng, 3).assemble(rng)
}

pub(super) struct Input {
    pub end: Vec3,
    pub diameter: f32,
    pub feet: Vec<Vec3>,
    pub foot_thickness: f32,
    pub foot_bolt: &'static Metric,
    pub footprint: (f32, f32, f32, f32),
}

pub(super) fn reducer_with_input(rng: &mut Rng) -> (Assembly, Input) {
    reducer_within(rng, 2)
}

fn reducer_within(rng: &mut Rng, most: usize) -> (Assembly, Input) {
    let r = design(rng, most);
    let (x0, x1) = r.x_span();
    let foot = 3.5 * r.split_bolt.d * MM;
    let d_e = extension(r.lines[0].bearing().0 / MM) * MM;
    let input = Input {
        end: Vec3::new(r.lines[0].x, r.h, r.boss_face(0) + r.closures.thickness + r.extension_length(0)),
        diameter: d_e,
        feet: r.foot_holes(),
        foot_thickness: r.foot_thickness(),
        foot_bolt: Metric::of(12.0),
        footprint: (x0 - r.wall - foot, x1 + r.wall + foot, -0.5 * r.w_out(), 0.5 * r.w_out()),
    };
    let a = r.assemble(rng);
    let triangles: usize = a.members.iter().map(|m| a.parts[m.part].triangle_count()).sum();
    if triangles > 1_150_000 && most > 1 {
        return reducer_within(rng, most - 1);
    }
    (a, input)
}

fn design(rng: &mut Rng, most: usize) -> Reducer {
    let stages = rng.weighted(&[(1usize, 3.0), (2, 4.0), (3, 2.0)]).min(most);
    let helix = if rng.chance(0.7) { rng.range(&(10.0..20.0)).round() } else { 0.0 };
    let gap = 10.0 * MM;
    let mut seat = rng.below(2);
    let mut seats = vec![seat];
    for _ in 0..stages {
        seat = (seat + 1 + if stages < 3 { rng.below(2) } else { 0 }).min(SEATS.len() - 1);
        seats.push(seat);
    }
    let modules = [1.5f32, 2.0, 2.5, 3.0, 4.0];
    let mut module_index = rng.below(2);
    let mut gears: Vec<(Gear, Gear)> = Vec::new();
    for s in 0..stages {
        let m = modules[module_index.min(modules.len() - 1)];
        let dg = gear_seat(SEATS[seats[s]].0);
        let cos = helix.to_radians().cos();
        let min_teeth = ((1.75 * dg + 2.6 * m) * cos / m).ceil() as u32;
        let zp = min_teeth.max(14) + rng.below(3) as u32;
        let ratio = rng.range(
            &(match stages {
                1 => 2.5..6.0,
                2 => 2.2..4.5,
                _ => 2.0..3.5,
            }),
        );
        let zw = ((zp as f32 * ratio).round() as u32).max(zp + 5);
        let b = (m * rng.range(&(7.0..10.0))).round();
        let material = if m >= 2.5 && rng.chance(0.3) { GearMaterial::CastIron } else { GearMaterial::Steel };
        let mut pinion = Gear::new(GearMaterial::Steel, m, zp, helix, rng.chance(0.5), rng);
        let mut wheel = pinion.meshing(zw, rng);
        wheel.material = material;
        wheel.finish = material.sample_finish(rng);
        for (g, d) in [(&mut pinion, dg), (&mut wheel, gear_seat(SEATS[seats[s + 1]].0))] {
            fit_gear(g, b, d);
        }
        gears.push((pinion, wheel));
        module_index += rng.below(2);
    }
    for s in 0..stages.saturating_sub(1) {
        let need = 0.5 * gears[s].1.tip_diameter() + 0.5 * gear_seat(SEATS[seats[s + 2]].0) * MM + 4.0 * MM;
        while Gear::center_distance(&gears[s + 1].0, &gears[s + 1].1) < need {
            let (p, w) = &gears[s + 1];
            let (zp, zw) = (p.teeth + 1, w.teeth + 2);
            let (b, dp, dw) = (p.face_width, gear_seat(SEATS[seats[s + 1]].0), gear_seat(SEATS[seats[s + 2]].0));
            let mut pinion = Gear { teeth: zp, shift: 0.0, ..p.clone() };
            let mut wheel = Gear { teeth: zw, shift: 0.0, ..w.clone() };
            fit_gear(&mut pinion, b, dp);
            fit_gear(&mut wheel, b, dw);
            gears[s + 1] = (pinion, wheel);
        }
    }
    let mut lines = vec![Line { x: 0.0, seat: seats[0], front: true, back: false }];
    for (s, (p, w)) in gears.iter().enumerate() {
        let x = lines[s].x + Gear::center_distance(p, w);
        lines.push(Line { x, seat: seats[s + 1], front: false, back: false });
    }
    let length = lines[stages].x + 0.5 * gears[stages - 1].1.tip_diameter() + 0.5 * gears[0].0.tip_diameter();
    if length > 0.48 {
        return design(rng, most);
    }
    let output = stages;
    match rng.below(4) {
        0 => lines[output].front = true,
        1 => (lines[output].front, lines[output].back) = (true, true),
        _ => lines[output].back = true,
    }
    let widths: Vec<f32> = gears.iter().map(|g| g.0.width()).collect();
    let w_in = widths.iter().sum::<f32>() + (stages + 1) as f32 * gap;
    let mut z = 0.5 * w_in - gap;
    let mut built: Vec<Stage> = Vec::new();
    for ((pinion, wheel), b) in gears.into_iter().zip(&widths) {
        built.push(Stage { pinion, wheel, z: z - 0.5 * b });
        z -= b + gap;
    }
    Reducer::new(lines, built, w_in, rng)
}

fn fit_gear(g: &mut Gear, b: f32, d: f32) {
    g.face_width = b;
    g.hub_below = 0.0;
    g.hub_above = 0.0;
    g.web = (0.3 * b, 0.7 * b);
    g.bore = HubBore::keyed(d);
    g.set_screws.clear();
    let root = g.root_diameter() / MM;
    g.hub_diameter = (1.8 * d).min(root - 5.0 * g.module).max(1.3 * d);
}

struct Reducer {
    lines: Vec<Line>,
    stages: Vec<Stage>,
    w_in: f32,
    wall: f32,
    h: f32,
    cavity: Vec<Vec2>,
    closures: Closures,
    flange: f32,
    flange_t: f32,
    split_bolt: &'static Metric,
    turns: Vec<f32>,
    finish: CastFinish,
    fasteners: Fasteners,
}

impl Reducer {
    fn new(lines: Vec<Line>, stages: Vec<Stage>, w_in: f32, rng: &mut Rng) -> Self {
        let wall = rng.range(&(7.0..10.0)).round() * MM;
        let tip: Vec<f32> = (0..lines.len()).map(|k| shaft_tip(&stages, k) + 8.0 * MM).collect();
        let sump = rng.range(&(10.0..25.0)) * MM;
        let largest = tip.iter().copied().fold(0.0, f32::max);
        let floor = wall;
        let h = floor + sump + largest;
        let mut points = Vec::new();
        for (line, &r) in lines.iter().zip(&tip) {
            points.extend((0..=12).map(|k| Vec2::new(line.x, h) + Vec2::from_angle(PI * k as f32 / 12.0) * r));
        }
        let x0 = lines.iter().zip(&tip).map(|(l, r)| l.x - r).fold(f32::MAX, f32::min);
        let x1 = lines.iter().zip(&tip).map(|(l, r)| l.x + r).fold(f32::MIN, f32::max);
        points.extend([Vec2::new(x0, floor), Vec2::new(x1, floor), Vec2::new(x0, h), Vec2::new(x1, h)]);
        let cavity = convex_hull(&points);
        let size = largest;
        let cap_bolt = Metric::of(if size < 90.0 * MM { 6.0 } else { 8.0 });
        let split_bolt = Metric::of(if size < 90.0 * MM { 8.0 } else { 10.0 });
        let finish = CastFinish::sample(rng, 0.25);
        let closures = Closures::new(cap_bolt, finish.clone(), rng);
        let mut turns = vec![0.0];
        for (s, stage) in stages.iter().enumerate() {
            turns.push(stage.pinion.mesh_turn(&stage.wheel, 0.0, turns[s]));
        }
        Self {
            lines,
            stages,
            w_in,
            wall,
            h,
            cavity,
            closures,
            flange: (2.0 * split_bolt.d + 6.0) * MM,
            flange_t: (1.1 * split_bolt.d + 3.0).round() * MM,
            split_bolt,
            turns,
            finish,
            fasteners: kit(rng),
        }
    }

    fn w_out(&self) -> f32 {
        self.w_in + 2.0 * self.wall
    }

    fn boss_face(&self, k: usize) -> f32 {
        let (_, _, _, w) = self.lines[k].bearing();
        0.5 * self.w_in + w + self.closures.spigot
    }

    fn cap_radii(&self, k: usize) -> (f32, f32, f32) {
        self.closures.radii(self.lines[k].bearing().2)
    }

    fn cap_frame(&self, k: usize, s: f32) -> Affine3A {
        along(Vec3::new(self.lines[k].x, self.h, s * self.boss_face(k)), Vec3::Z * s)
    }

    fn split_bolts(&self) -> Vec<Vec2> {
        let z = 0.5 * self.w_out() + 0.5 * self.flange;
        let d = self.split_bolt.d * MM;
        let clear = |k: usize| self.cap_radii(k).2 + 1.2 * d + 3.0 * MM;
        let last = self.lines.len() - 1;
        let mut xs = vec![self.lines[0].x - clear(0), self.lines[last].x + clear(last)];
        for k in 0..last {
            let (a, b) = (self.lines[k].x + clear(k), self.lines[k + 1].x - clear(k + 1));
            if b >= a {
                xs.push(0.5 * (a + b));
            }
        }
        let (x0, x1) = self.x_span();
        let margin = self.wall + self.flange - 1.2 * d;
        xs.retain(|&x| x > x0 - margin && x < x1 + margin);
        xs.iter().flat_map(|&x| [Vec2::new(x, z), Vec2::new(x, -z)]).collect()
    }

    fn x_span(&self) -> (f32, f32) {
        self.cavity.iter().fold((f32::MAX, f32::MIN), |(a, b), p| (a.min(p.x), b.max(p.x)))
    }

    fn top(&self) -> f32 {
        self.cavity.iter().map(|p| p.y).fold(f32::MIN, f32::max)
    }

    fn fittings(&self, plug: &ScrewPlug, glass: &GearPort, breather: &GearPort) -> [(Affine3A, f32, f32); 3] {
        let (x0, x1) = self.x_span();
        let front = 0.5 * self.w_out() + 3.0 * MM;
        let r_plug = 0.5 * plug.size.d * MM;
        let spot_plug = 0.5 * plug.size.collar * MM + 2.0 * MM;
        let drain =
            Vec3::new(x1 - spot_plug - 4.0 * MM, (self.wall + r_plug + 1.0 * MM).max(self.foot_thickness() + spot_plug + 1.0 * MM), front);
        let mid = if self.lines.len() > 1 { 0.5 * (self.lines[0].x + self.lines[1].x) } else { 0.5 * (x0 + self.lines[0].x) };
        let level = Vec3::new(mid, self.wall + 0.45 * (self.h - self.wall), front);
        let big = (0..self.lines.len()).max_by(|&a, &b| shaft_tip(&self.stages, a).total_cmp(&shaft_tip(&self.stages, b))).unwrap_or(0);
        let top = Vec3::new(self.lines[big].x, self.h + shaft_tip(&self.stages, big) + 8.0 * MM + self.wall + 4.0 * MM, 0.0);
        [
            (along(drain, Vec3::Z), spot_plug, r_plug),
            (along(level, Vec3::Z), 0.5 * glass.spot_face() * MM, glass.major_radius()),
            (along(top, Vec3::Y), 0.5 * breather.spot_face() * MM, breather.major_radius()),
        ]
    }

    fn foot_thickness(&self) -> f32 {
        1.6 * self.wall
    }

    fn housing(&self, fittings: &[(Affine3A, f32, f32); 3]) -> (Part, Part) {
        let t = self.wall;
        let (w_in, w_out) = (self.w_in, self.w_out());
        let h = self.h;
        let edge = 3.0 * MM;
        let section = Sdf2::polygon(&self.cavity);
        let outer = Sdf::extrude(section.clone().offset(t - edge), Axis::Z, -0.5 * w_out + edge, 0.5 * w_out - edge).offset(edge);
        let cavity = Sdf::extrude(section, Axis::Z, -0.5 * w_in, 0.5 * w_in);
        let (x0, x1) = self.x_span();
        let (xo0, xo1) = (x0 - t, x1 + t);
        let fillet = 0.6 * t;
        let mut body = outer;
        let mut bores = Vec::new();
        for (k, line) in self.lines.iter().enumerate() {
            let (_, _, od, _) = line.bearing();
            let (_, _, boss) = self.cap_radii(k);
            let face = self.boss_face(k);
            let c = Vec3::new(line.x, h, 0.0);
            body = body.smooth_union(Sdf::cylinder(c + Vec3::Z * (0.5 * w_in), c + Vec3::Z * face, boss).mirror(Vec3::Z), fillet);
            let rib = Sdf::cuboid(
                Vec3::new(line.x - 0.5 * t, 0.0, 0.5 * w_out - MM),
                Vec3::new(line.x + 0.5 * t, h - 0.6 * boss, face - 2.0 * MM),
            );
            body = body.smooth_union(rib.mirror(Vec3::Z), fillet);
            bores.push(Sdf::cylinder(c - Vec3::Z * (face + MM), c + Vec3::Z * (face + MM), 0.5 * od));
        }
        let f = self.flange;
        let flange_outline = Sdf2::rect(Vec2::new(0.5 * (xo0 + xo1), 0.0), Vec2::new(xo1 - xo0 + 2.0 * f, w_out + 2.0 * f), f);
        let lower_flange = Sdf::extrude(flange_outline.clone(), Axis::Y, h - self.flange_t, h);
        let upper_flange = Sdf::extrude(flange_outline, Axis::Y, h, h + self.flange_t);
        let foot = 3.5 * self.split_bolt.d * MM;
        let base = Sdf::cuboid(Vec3::new(xo0 - foot, 0.0, -0.5 * w_out), Vec3::new(xo1 + foot, self.foot_thickness(), 0.5 * w_out));
        let mut lower = body.clone().smooth_union(lower_flange, fillet).smooth_union(base, fillet);
        let mut upper = body.smooth_union(upper_flange, fillet);
        for (k, &(frame, spot, _)) in fittings.iter().enumerate() {
            let at = frame.transform_point3(Vec3::ZERO);
            let axis = frame.transform_vector3(Vec3::Y);
            let boss = Sdf::cylinder(at - axis * (t + 6.0 * MM), at, spot + 2.0 * MM);
            if k < 2 {
                lower = lower.smooth_union(boss, fillet);
            } else {
                upper = upper.smooth_union(boss, fillet);
            }
        }
        let mut cut = cavity | Sdf::union_all(bores);
        for k in 0..self.lines.len() {
            for s in [-1.0f32, 1.0].into_iter().filter(|&s| self.bolted(k, s)) {
                for hole in self.closures.tapped(self.cap_frame(k, s), self.lines[k].bearing().2) {
                    cut = cut | hole;
                }
            }
        }
        let clear = 0.5 * self.split_bolt.clearance_hole(Fit::Medium);
        for p in self.split_bolts() {
            cut = cut | Sdf::cylinder(Vec3::new(p.x, h - self.flange_t - MM, p.y), Vec3::new(p.x, h + self.flange_t + MM, p.y), clear);
        }
        for &(frame, _, r) in fittings {
            let at = frame.transform_point3(Vec3::ZERO);
            let axis = frame.transform_vector3(Vec3::Y);
            cut = cut | Sdf::cylinder(at - axis * (t + 8.0 * MM), at + axis * MM, r);
        }
        for p in self.foot_holes() {
            cut = cut
                | Sdf::cylinder(
                    p - Vec3::Y * MM,
                    p + Vec3::Y * (self.foot_thickness() + MM),
                    0.5 * Metric::of(12.0).clearance_hole(Fit::Medium),
                );
        }
        let lower = (lower - cut.clone()) & Sdf::half_space(Vec3::Y, h);
        let upper = (upper - cut) & Sdf::half_space(Vec3::NEG_Y, -h);
        let size = (xo1 - xo0 + 2.0 * foot).max(self.top());
        let cell = (size / 130.0).clamp(1.5 * MM, 2.5 * MM);
        let name = |half: &str| format!("gear reducer housing, {half}, {}", self.finish.name);
        let mut parts = Vec::new();
        for (sdf, half, kind) in [(lower, "lower half", "gear_reducer_housing"), (upper, "upper half", "gear_reducer_cover")] {
            let mut shape = Mesher { cell, tolerance: 0.15 }.mesh(&sdf);
            for p in &mut shape.positions {
                if (p.y - h).abs() < 0.5 * cell {
                    p.y = h;
                }
                p.y = p.y.max(0.0);
            }
            let mut part = Part::new(kind, name(half));
            let cast = part.material(self.finish.cast.clone());
            let machined = part.material(self.finish.machined.clone());
            let (skin, faces) = molded::split(&shape, |c| self.machined(c, fittings));
            part.add(cast, &skin);
            part.add(machined, &faces);
            parts.push(part);
        }
        let mut upper = parts.pop().expect("two halves");
        let mut lower = parts.pop().expect("two halves");
        self.lower_hulls(&mut lower, foot);
        self.upper_hulls(&mut upper);
        (lower, upper)
    }

    fn machined(&self, c: Vec3, fittings: &[(Affine3A, f32, f32); 3]) -> bool {
        if (c.y - self.h).abs() < 0.4 * MM || c.y < 0.4 * MM {
            return true;
        }
        for (k, line) in self.lines.iter().enumerate() {
            let (_, _, od, _) = line.bearing();
            let (_, _, boss) = self.cap_radii(k);
            let r = Vec2::new(c.x - line.x, c.y - self.h).length();
            if r < 0.5 * od + 0.3 * MM || (r < boss + 0.3 * MM && c.z.abs() > self.boss_face(k) - 0.4 * MM) {
                return true;
            }
        }
        fittings.iter().any(|&(frame, spot, _)| {
            let local = frame.inverse().transform_point3(c);
            local.y.abs() < 0.4 * MM && Vec2::new(local.x, local.z).length() < spot + 0.3 * MM
        })
    }

    fn extension_length(&self, k: usize) -> f32 {
        let d_e = extension(self.lines[k].bearing().0 / MM) * MM;
        round_mm((2.2 * d_e).max(25.0 * MM))
    }

    fn foot_holes(&self) -> Vec<Vec3> {
        let (x0, x1) = self.x_span();
        let foot = 3.5 * self.split_bolt.d * MM;
        let z = 0.5 * self.w_out() - 2.0 * self.split_bolt.d * MM;
        [
            (x0 - self.wall - 0.5 * foot, z),
            (x0 - self.wall - 0.5 * foot, -z),
            (x1 + self.wall + 0.5 * foot, z),
            (x1 + self.wall + 0.5 * foot, -z),
        ]
        .map(|(x, z)| Vec3::new(x, 0.0, z))
        .to_vec()
    }

    fn lower_hulls(&self, part: &mut Part, foot: f32) {
        let (x0, x1) = self.x_span();
        let (t, h, wo, wi) = (self.wall, self.h, 0.5 * self.w_out(), 0.5 * self.w_in);
        part.hull(hull::cuboid(Vec3::new(x0 - t - foot, 0.0, -wo), Vec3::new(x1 + t + foot, self.foot_thickness(), wo)));
        part.hull(hull::cuboid(Vec3::new(x0 - t, 0.0, -wo), Vec3::new(x0, h, wo)));
        part.hull(hull::cuboid(Vec3::new(x1, 0.0, -wo), Vec3::new(x1 + t, h, wo)));
        for s in [-1.0f32, 1.0] {
            let (za, zb) = (s * wi, s * (wo + 0.5 * self.flange));
            part.hull(hull::cuboid(Vec3::new(x0 - t, 0.0, za.min(zb)), Vec3::new(x1 + t, h, za.max(zb))));
        }
    }

    fn upper_hulls(&self, part: &mut Part) {
        let (h, t, wo, wi) = (self.h, self.wall, 0.5 * self.w_out(), 0.5 * self.w_in);
        let outline: Vec<Vec2> = thin(&self.cavity.iter().copied().filter(|p| p.y >= h - 1e-5).collect::<Vec<_>>(), 9);
        for e in outline.windows(2) {
            let n = (e[1] - e[0]).perp().normalize_or_zero() * -1.0;
            let n = if n.y < 0.0 { -n } else { n };
            let pts = [e[0], e[1], e[0] + n * t, e[1] + n * t];
            part.hull(pts.iter().flat_map(|p| [p.extend(-wo), p.extend(wo)]).collect());
        }
        for s in [-1.0f32, 1.0] {
            let (za, zb) = (s * wi, s * wo);
            let pts: Vec<Vec3> = outline
                .iter()
                .flat_map(|p| [p.extend(za), p.extend(zb)])
                .chain([Vec3::new(outline[0].x, h, za), Vec3::new(outline[0].x, h, zb)])
                .collect();
            part.hull(pts);
        }
    }

    fn assemble(mut self, rng: &mut Rng) -> Assembly {
        let stages = self.stages.len();
        let ratio: f32 = self.stages.iter().map(|s| s.wheel.teeth as f32 / s.pinion.teeth as f32).product();
        let helical = self.stages[0].pinion.helix != 0.0;
        let mut a = Assembly::new(
            "helical_gear_reducer",
            format!(
                "{} gear reducer, {stages} stage{}, i = {ratio:.1}, split housing, {}",
                if helical { "Helical" } else { "Spur" },
                if stages > 1 { "s" } else { "" },
                self.finish.name
            ),
        );
        let plug_size = &DIN_908[*rng.choose(&[4usize, 6, 7])];
        let plug = ScrewPlug {
            style: if rng.chance(0.7) { PlugStyle::Din908 } else { PlugStyle::Din910 },
            size: plug_size,
            pipe: None,
            finish: ("zinc plated", finish::zinc_plated(rng)).into(),
            seal: PlugSeal::None,
            collar_scale: 1.0,
        };
        let glass_port = GearPort::sample(rng, 16.0, 28.0);
        let glass = SightGlass::screw_in(glass_port, rng);
        let breather_port = GearPort::sample(rng, 12.0, 23.0);
        let style = rng.weighted(&[(BreatherStyle::Vent, 3.0), (BreatherStyle::Filler, 3.0), (BreatherStyle::Mushroom, 1.0)]);
        let mut breather = Breather::new(style, breather_port, rng);
        breather.dipstick = 0.0;
        breather.seal = None;
        let fittings = self.fittings(&plug, glass_port, breather_port);
        let (lower, upper) = self.housing(&fittings);
        let lower = a.part(lower);
        let upper = a.part(upper);
        let base = a.place(lower, Affine3A::IDENTITY, &[]);

        let mut links = Vec::new();
        let mut multiplier = 1.0f32;
        for (k, line) in self.lines.iter().enumerate() {
            let origin = Vec3::new(line.x, self.h, 0.0);
            let joint = if k == 0 {
                Joint::revolute("input", 0, 0, Vec3::Z, origin, -PI..PI).held()
            } else {
                let s = &self.stages[k - 1];
                multiplier *= -(s.pinion.teeth as f32) / s.wheel.teeth as f32;
                let name = if k == stages { "output".to_string() } else { format!("shaft_{k}") };
                Joint::revolute(name, 0, 0, Vec3::Z, origin, -PI..PI).mimic(0, multiplier, 0.0).held()
            };
            links.push(a.joint(format!("shaft_{k}"), joint));
        }

        let mut shaft_done = Vec::new();
        let mut bearings_of = Vec::new();
        for (k, &link) in links.iter().enumerate() {
            let (members, bearings) = self.shaft_line(&mut a, rng, k, link, base);
            shaft_done.extend(members.clone());
            bearings_of.push((members[0], bearings));
        }
        let top = a.place(upper, Affine3A::IDENTITY, &shaft_done);
        self.split_bolting(&mut a, rng, top);
        for (k, &(shaft, bearings)) in bearings_of.iter().enumerate() {
            self.caps(&mut a, rng, k, top, bearings, shaft);
        }
        let plug_part = a.part(plug.build(rng));
        let m = a.place(plug_part, fittings[0].0, &[base]);
        a.uncollided(m);
        let glass_part = a.part(glass.build(rng));
        let m = a.place(glass_part, fittings[1].0, &[base]);
        a.uncollided(m);
        let breather_part = a.part(breather.build(rng));
        let m = a.place(breather_part, fittings[2].0, &[top]);
        a.uncollided(m);
        a
    }

    fn shaft_line(&mut self, a: &mut Assembly, rng: &mut Rng, k: usize, link: usize, base: usize) -> (Vec<usize>, (usize, usize)) {
        let line = &self.lines[k];
        let (d_b, designation, _, w_b) = line.bearing();
        let d_g = gear_seat(d_b / MM) * MM;
        let d_e = extension(d_b / MM) * MM;
        let x = line.x;
        let (wi, h) = (0.5 * self.w_in, self.h);
        let out_face = self.boss_face(k) + self.closures.thickness;
        let ext = self.extension_length(k);
        let back = if line.back { -(out_face + ext) } else { -(wi + w_b) };
        let mut steps: Vec<(f32, f32)> = Vec::new();
        let mut y = back;
        if line.back {
            steps.push((d_e, ext));
            y += ext;
        }
        steps.push((d_b, -wi - y));
        steps.push((d_g, 2.0 * wi));
        let front_end = if line.front { out_face + ext } else { wi + w_b };
        let seat_len = if line.front { out_face - wi } else { w_b };
        steps.push((d_b, seat_len));
        if line.front {
            steps.push((d_e, ext));
        }
        let steps_mm: Vec<(f32, f32)> = steps.iter().map(|&(d, l)| (d / MM, l / MM)).collect();
        let mut shaft = Shaft::stepped(&steps_mm, rng);
        shaft.centre_holes = rng.chance(0.6);
        let at_z = |z: f32| (z - back) / MM;
        let mut gears: Vec<(Gear, f32)> = Vec::new();
        if k > 0 {
            gears.push((self.stages[k - 1].wheel.clone(), self.stages[k - 1].z));
        }
        if k < self.stages.len() {
            gears.push((self.stages[k].pinion.clone(), self.stages[k].z));
        }
        let circlip =
            Circlip { d1: d_g / MM, external: true, coating: if rng.chance(0.5) { Coating::Phosphated } else { Coating::BlackOxide } };
        let ct = circlip.thickness();
        for (g, z) in &gears {
            let (z0, z1) = (z - 0.5 * g.width(), z + 0.5 * g.width());
            shaft.keyways.push((at_z(z0) + 2.0, at_z(z1) - 2.0));
            shaft.grooves.push(at_z(z0 - 0.5 * ct - 0.3 * MM));
            shaft.grooves.push(at_z(z1 + 0.5 * ct + 0.3 * MM));
        }
        let ext_key = |from: f32| (from + 3.0, from + 3.0 + 0.7 * ext / MM - 3.0);
        if line.back {
            let (k0, k1) = ext_key(0.0);
            shaft.keyways.push((k0, k1));
        }
        if line.front {
            let end = at_z(front_end);
            shaft.keyways.push((end - 0.7 * ext / MM, end - 3.0));
        }
        let turn = self.turns[k];
        let frame = Affine3A::from_translation(Vec3::new(x, h, back)) * along(Vec3::ZERO, Vec3::Z) * Affine3A::from_rotation_y(turn);
        let bearing = DeepGroove::designated(designation, rng).expect("a 62-series bearing");
        let bearing = a.part(bearing.build(rng));
        let mut placed = Vec::new();
        for s in [-1.0f32, 1.0] {
            let m = a.place(bearing, along(Vec3::new(x, h, s * (wi + 0.5 * w_b)), Vec3::Z), &[base]);
            a.uncollided(m);
            placed.push(m);
        }
        let seats = shaft.keyway_seats();
        let grooves = shaft.circlip_grooves();
        let shaft_part = a.part(shaft.build(rng));
        let shaft_m = a.place_on(link, shaft_part, frame, &placed);
        a.collide(shaft_m, vec![hull::transformed(&hull::cylinder(0.5 * d_b, 0.0, front_end - back), frame)]);
        let mut members = vec![shaft_m];
        let keys = place_keys(a, rng, link, (shaft_m, frame), &seats);
        members.extend(keys.iter().map(|k| k.0));
        let clip = a.part(circlip.build(rng));
        for (g, z) in gears {
            let z0 = z - 0.5 * g.width();
            let key =
                keys.iter().min_by(|p, q| (p.1 - (z - back)).abs().total_cmp(&(q.1 - (z - back)).abs())).map(|p| p.0).unwrap_or(shaft_m);
            let gear_frame = Affine3A::from_translation(Vec3::new(x, h, z0)) * along(Vec3::ZERO, Vec3::Z) * Affine3A::from_rotation_y(turn);
            let tip = 0.5 * g.tip_diameter();
            let part = a.part(g.build(rng));
            let gm = a.place_on(link, part, gear_frame, &[key]);
            a.collide(gm, vec![hull::transformed(&hull::cylinder(tip, 0.0, g.width()), gear_frame)]);
            members.push(gm);
            for groove in grooves.iter().filter(|c| (c.y - (z - back)).abs() < 0.5 * g.width() + 2.0 * MM) {
                let at = frame * Affine3A::from_translation(Vec3::Y * (groove.y - 0.5 * ct)) * Affine3A::from_rotation_y(PI);
                let m = a.place_on(link, clip, at, &[gm]);
                a.uncollided(m);
                members.push(m);
            }
        }
        (members, (placed[0], placed[1]))
    }

    fn split_bolting(&mut self, a: &mut Assembly, rng: &mut Rng, top: usize) {
        let stack = Fasteners { hex: true, ..self.fasteners }.through(a, rng, self.split_bolt, 2.0 * self.flange_t, true);
        for p in self.split_bolts() {
            stack.place(a, 0, Vec3::new(p.x, self.h + self.flange_t, p.y), Vec3::NEG_Y, &[top]);
        }
    }

    fn out(&self, k: usize, s: f32) -> bool {
        if s > 0.0 { self.lines[k].front } else { self.lines[k].back }
    }

    fn bolted(&self, k: usize, s: f32) -> bool {
        self.closures.bolted(self.out(k, s))
    }

    fn caps(&mut self, a: &mut Assembly, rng: &mut Rng, k: usize, top: usize, bearings: (usize, usize), shaft: usize) {
        let (d_b, _, od, _) = self.lines[k].bearing();
        for (s, bearing) in [(-1.0f32, bearings.0), (1.0, bearings.1)] {
            let out = self.out(k, s);
            let after = if out { vec![top, bearing, shaft] } else { vec![top, bearing] };
            let frame = self.cap_frame(k, s);
            self.closures.close(a, rng, &self.fasteners, frame, od, d_b, out, &after);
        }
    }
}

fn shaft_tip(stages: &[Stage], k: usize) -> f32 {
    let mut r: f32 = 0.0;
    if k > 0 {
        r = r.max(0.5 * stages[k - 1].wheel.tip_diameter());
    }
    if k < stages.len() {
        r = r.max(0.5 * stages[k].pinion.tip_diameter());
    }
    r
}

fn thin(points: &[Vec2], n: usize) -> Vec<Vec2> {
    let mut sorted = points.to_vec();
    sorted.sort_by(|a, b| a.x.total_cmp(&b.x));
    if sorted.len() <= n {
        return sorted;
    }
    (0..n).map(|i| sorted[i * (sorted.len() - 1) / (n - 1)]).collect()
}
