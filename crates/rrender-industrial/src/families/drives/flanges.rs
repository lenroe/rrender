use std::f32::consts::{FRAC_PI_4, PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::casting;
use crate::families::electrical::IecMotor;
use crate::families::housings::build::flat_face;
use crate::families::molded;
use crate::finish::{self, Grain};
use crate::hole::{Bore, bores, exits};
use crate::mesh::{LAY_FLAT, Shape, circle, circle_at, convex_hull, gcd, lathe, offset, revolve, rounded_rect, segments_for, xz};
use crate::metric::{self, Fit, MM, Metric};
use crate::sdf::{Axis, Sdf, Sdf2};
use crate::{Part, hull};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Flange {
    pub name: &'static str,
    pub outer: f32,
    pub pcd: f32,
    pub spigot: f32,
    pub spigot_height: f32,
    pub holes: u32,
    pub screw: f32,
    pub tapped: bool,
    pub angle: f32,
}

const fn ff(name: &'static str, outer: f32, pcd: f32, spigot: f32, screw: f32) -> Flange {
    Flange { name, outer, pcd, spigot, spigot_height: 3.5, holes: 4, screw, tapped: false, angle: FRAC_PI_4 }
}

const fn ft(name: &'static str, outer: f32, pcd: f32, spigot: f32, screw: f32) -> Flange {
    Flange { name, outer, pcd, spigot, spigot_height: 3.0, holes: 4, screw, tapped: true, angle: FRAC_PI_4 }
}

pub const FF_FLANGES: [Flange; 6] = [
    ff("FF100", 120.0, 100.0, 80.0, 6.0),
    ff("FF115", 140.0, 115.0, 95.0, 8.0),
    ff("FF130", 160.0, 130.0, 110.0, 8.0),
    ff("FF165", 200.0, 165.0, 130.0, 10.0),
    ff("FF215", 250.0, 215.0, 180.0, 12.0),
    ff("FF265", 300.0, 265.0, 230.0, 12.0),
];

pub const FT_FLANGES: [Flange; 6] = [
    ft("FT65", 80.0, 65.0, 50.0, 5.0),
    ft("FT75", 90.0, 75.0, 60.0, 5.0),
    ft("FT85", 105.0, 85.0, 70.0, 6.0),
    ft("FT100", 120.0, 100.0, 80.0, 6.0),
    ft("FT115", 140.0, 115.0, 95.0, 8.0),
    ft("FT130", 160.0, 130.0, 110.0, 8.0),
];

impl Flange {
    pub fn ff(name: &str) -> Option<Flange> {
        FF_FLANGES.iter().copied().find(|f| f.name == name)
    }

    pub fn ft(name: &str) -> Option<Flange> {
        FT_FLANGES.iter().copied().find(|f| f.name == name)
    }

    pub fn sae(size: char) -> Flange {
        let (name, pilot, spacing, screw) = match size {
            'A' => ("SAE A", 82.55, 106.4, 10.0),
            'B' => ("SAE B", 101.6, 146.0, 12.0),
            _ => ("SAE C", 127.0, 181.0, 16.0),
        };
        Flange {
            name,
            outer: spacing + 2.2 * screw + 8.0,
            pcd: spacing,
            spigot: pilot,
            spigot_height: 6.0,
            holes: 2,
            screw,
            tapped: false,
            angle: 0.0,
        }
    }

    pub fn of_motor(motor: &IecMotor) -> Option<Flange> {
        let (_, spigot, holes) = motor.flange()?;
        let b5 = motor.mounting.b5();
        let pcd = 2.0 * Vec2::new(holes[0].y, holes[0].z).length() / MM;
        let outer = if b5 { motor.frame.b5 } else { motor.frame.b14 };
        let table: &[Flange] = if b5 { &FF_FLANGES } else { &FT_FLANGES };
        let nearest = table.iter().min_by(|a, b| (a.outer - outer).abs().total_cmp(&(b.outer - outer).abs())).expect("a table");
        Some(Flange { outer, pcd, spigot: spigot / MM, spigot_height: 3.5, ..*nearest })
    }

    pub fn hole_positions(&self) -> Vec<Vec2> {
        (0..self.holes).map(|k| Vec2::from_angle(self.angle + TAU * k as f32 / self.holes as f32) * (0.5 * self.pcd * MM)).collect()
    }

    pub fn metric(&self) -> &'static Metric {
        Metric::of(self.screw)
    }
}

#[derive(Clone, Copy, Debug)]
pub enum HoleKind {
    Through { r: f32 },
    Tapped { size: &'static Metric, depth: Option<f32> },
    Counterbored { size: &'static Metric },
}

#[derive(Clone, Copy, Debug)]
pub struct PlateHole {
    pub at: Vec2,
    pub kind: HoleKind,
    pub from_top: bool,
}

#[derive(Clone, Debug)]
pub struct Plate {
    pub outline: Vec<Vec2>,
    pub thickness: f32,
    pub chamfer: f32,
    pub recess: Option<(f32, f32)>,
    pub spigot: Option<(f32, f32)>,
    pub bore: f32,
    pub holes: Vec<PlateHole>,
}

impl Plate {
    fn span(&self, at: Vec2, top_wide: f32, bottom_wide: f32) -> Option<(f32, f32)> {
        let r = at.length();
        let inside = |edge: Option<(f32, f32)>, wide: f32| match edge {
            None => Some(false),
            Some((e, _)) if r + wide <= e => Some(true),
            Some((e, _)) if r - wide >= e => Some(false),
            _ => None,
        };
        let top = if inside(self.recess, top_wide)? { self.thickness - self.recess.map_or(0.0, |r| r.1) } else { self.thickness };
        let bottom = if inside(self.spigot, bottom_wide)? { -self.spigot.map_or(0.0, |s| s.1) } else { 0.0 };
        Some((top, bottom))
    }

    fn rims(&self, hole: &PlateHole) -> (f32, f32) {
        match hole.kind {
            HoleKind::Through { r } => (r, r),
            HoleKind::Tapped { size, depth: None } => (0.55 * size.d * MM, metric::internal_minor(size.d * MM, size.pitch * MM)),
            HoleKind::Tapped { size, .. } => (0.55 * size.d * MM, 0.0),
            HoleKind::Counterbored { size } => {
                let b = Bore::counterbored(size, self.thickness);
                (b.mouth, b.exit())
            }
        }
    }

    pub fn fits(&self) -> bool {
        self.holes.iter().all(|h| self.hole_span(h).is_some())
    }

    fn hole_span(&self, hole: &PlateHole) -> Option<(f32, f32)> {
        let (near, far) = self.rims(hole);
        if hole.from_top { self.span(hole.at, near, far) } else { self.span(hole.at, far, near) }
    }

    fn bore_of(&self, hole: &PlateHole) -> (Bore, f32) {
        let (top, bottom) = self.hole_span(hole).unwrap_or_else(|| panic!("a hole at {} straddles a recess's or spigot's edge", hole.at));
        let t = top - bottom;
        let bore = match hole.kind {
            HoleKind::Through { r } => Bore::through(r, t, 0.0),
            HoleKind::Tapped { size, depth: None } => Bore::tapped_through(size.d * MM, size.pitch * MM, t),
            HoleKind::Tapped { size, depth: Some(depth) } => {
                let (d, p) = (size.d * MM, size.pitch * MM);
                let rest = 2.5 * p + 0.6 * metric::internal_minor(d, p) + 1.5 * MM;
                Bore::tapped(d, p, depth.min(t - rest).max(2.0 * p))
            }
            HoleKind::Counterbored { size } => Bore::counterbored(size, t),
        };
        (bore, if hole.from_top { top } else { bottom })
    }

    pub fn shape(&self, segments: u32) -> Shape {
        let mut s = Shape::new();
        let (t, c) = (self.thickness, self.chamfer);
        let ring = |r: f32| circle(r, segments);
        let mut rims: [Vec<Vec<Vec2>>; 4] = Default::default();
        let face_of = |y: f32| {
            if (y - t).abs() < 1e-6 {
                0
            } else if y > 0.0 {
                1
            } else if y.abs() < 1e-6 {
                2
            } else {
                3
            }
        };
        for hole in &self.holes {
            let (bore, y) = self.bore_of(hole);
            let segs = segments_for(bore.mouth).max(24);
            let one = [(hole.at, &bore)];
            let (mouth, surface) = bores(y, hole.from_top, &one, segs);
            s.append(&surface);
            rims[face_of(y)].extend(mouth);
            let far = if hole.from_top { y - bore.depth() } else { y + bore.depth() };
            rims[face_of(far)].extend(exits(&one, segs));
        }
        let inset = offset(&self.outline, -c);
        let face = |outline: &[Vec2], holes: &[Vec<Vec2>], y: f32, up: bool| flat_face(outline, holes, y, up).transformed(LAY_FLAT);
        s.append(&lathe(&self.outline, &[Vec2::new(-c, 0.0), Vec2::new(0.0, c), Vec2::new(0.0, t - c), Vec2::new(-c, t)]));
        let mut top_holes = rims[0].clone();
        let mut bottom_holes = rims[2].clone();
        let floor = self.recess.map_or(t, |(_, d)| t - d);
        match self.recess {
            Some((rr, _)) => {
                top_holes.push(ring(rr));
                s.append(&revolve(&[Vec2::new(rr, t), Vec2::new(rr, floor)], segments));
                let mut inner = rims[1].clone();
                if self.bore > 0.0 {
                    inner.push(ring(self.bore));
                }
                s.append(&face(&ring(rr), &inner, floor, true));
            }
            None if self.bore > 0.0 => top_holes.push(ring(self.bore)),
            None => {}
        }
        s.append(&face(&inset, &top_holes, t, true));
        let low = self.spigot.map_or(0.0, |(_, h)| -h);
        match self.spigot {
            Some((rs, h)) => {
                bottom_holes.push(ring(rs));
                s.append(&revolve(&[Vec2::new(rs, -h), Vec2::new(rs, 0.0)], segments));
                let mut inner = rims[3].clone();
                if self.bore > 0.0 {
                    inner.push(ring(self.bore));
                }
                s.append(&face(&ring(rs), &inner, -h, false));
            }
            None if self.bore > 0.0 => bottom_holes.push(ring(self.bore)),
            None => {}
        }
        s.append(&face(&inset, &bottom_holes, 0.0, false));
        if self.bore > 0.0 {
            s.append(&revolve(&[Vec2::new(self.bore, floor), Vec2::new(self.bore, low)], segments));
        }
        s
    }
}

fn machined_finish(rng: &mut Rng) -> (&'static str, Material) {
    match rng.below(10) {
        0..=3 => ("aluminium", finish::aluminium(rng, Grain::U)),
        4 => ("anodized aluminium", finish::anodized(rng, None)),
        5 | 6 => {
            let color = finish::machine_color(rng);
            ("steel, painted", finish::paint(rng, color))
        }
        7 => ("steel, black oxide", finish::black_oxide(rng)),
        8 => ("steel, zinc plated", finish::zinc_plated(rng)),
        _ => ("cast iron", finish::machined_cast_iron(rng, Grain::U)),
    }
}

#[derive(Clone, Debug)]
pub struct AdapterFlange {
    pub motor: Flange,
    pub machine: Flange,
    pub thickness: f32,
    pub square: bool,
    pub bore: f32,
    pub finish: (&'static str, Material),
}

impl AdapterFlange {
    pub fn sample(rng: &mut Rng) -> Self {
        let motor = if rng.chance(0.6) { *rng.choose(&FF_FLANGES[..5]) } else { *rng.choose(&FT_FLANGES) };
        let machine = loop {
            let m = if rng.chance(0.5) { *rng.choose(&FF_FLANGES) } else { *rng.choose(&FT_FLANGES) };
            if m.name != motor.name && (m.outer - motor.outer).abs() <= 110.0 && Self::fit(motor, m) {
                break m;
            }
        };
        Self::new(motor, machine, rng)
    }

    pub fn fit(motor: Flange, machine: Flange) -> bool {
        Self::plate_for(&motor, &Self::staggered(&motor, machine), Self::least_thickness(&motor, &machine), false, 0.0).fits()
    }

    fn least_thickness(motor: &Flange, machine: &Flange) -> f32 {
        (motor.spigot_height + 0.5 + 9.0).max(0.075 * motor.outer.max(machine.outer))
    }

    fn staggered(motor: &Flange, mut machine: Flange) -> Flange {
        if (machine.pcd - motor.pcd).abs() < 26.0 && machine.holes == motor.holes {
            machine.angle = motor.angle + PI / machine.holes as f32;
        }
        machine
    }

    pub fn new(motor: Flange, machine: Flange, rng: &mut Rng) -> Self {
        let thickness = (Self::least_thickness(&motor, &machine) + rng.range(&(0.0..6.0))).round();
        let square = rng.chance(0.3);
        let bore = (motor.spigot.min(machine.spigot) - rng.range(&(10.0..20.0))).round();
        Self { motor, machine: Self::staggered(&motor, machine), thickness, square, bore, finish: machined_finish(rng) }
    }

    pub fn for_motor(motor: &IecMotor, machine: Flange, rng: &mut Rng) -> Option<Self> {
        Some(Self::new(Flange::of_motor(motor)?, machine, rng))
    }

    pub fn motor_face(&self) -> f32 {
        self.thickness * MM
    }

    pub fn spigot_height(&self) -> f32 {
        (self.machine.spigot_height - 0.5) * MM
    }

    pub fn motor_holes(&self) -> Vec<Vec3> {
        self.motor.hole_positions().into_iter().map(|p| xz(p, self.motor_face())).collect()
    }

    pub fn machine_holes(&self) -> Vec<Vec3> {
        self.machine.hole_positions().into_iter().map(|p| xz(p, 0.0)).collect()
    }

    pub fn machine_screw_seat(&self) -> f32 {
        let plate = self.plate();
        let at = self.machine.hole_positions()[0];
        let hole = plate.holes.iter().rev().find(|h| h.at.distance(at) < 1e-6).expect("a machine hole");
        let (top, bottom) = plate.hole_span(hole).expect("an adapter that fits");
        match hole.kind {
            HoleKind::Counterbored { size } if hole.from_top => top - Bore::counterbore_depth(size, top - bottom),
            _ if hole.from_top => top,
            _ => 0.0,
        }
    }

    fn square_half(&self) -> f32 {
        Self::square_half_of(&self.motor, &self.machine)
    }

    fn square_half_of(motor: &Flange, machine: &Flange) -> f32 {
        let outer = 0.5 * motor.outer.max(machine.outer) * MM;
        [motor, machine]
            .iter()
            .flat_map(|f| {
                let wide = Bore::counterbore_mouth(f.metric()) + 3.0 * MM;
                f.hole_positions().into_iter().map(move |p| p.x.abs().max(p.y.abs()) + wide)
            })
            .fold(0.9 * outer, f32::max)
    }

    fn plate(&self) -> Plate {
        Self::plate_for(&self.motor, &self.machine, self.thickness, self.square, self.bore)
    }

    fn plate_for(motor: &Flange, machine: &Flange, thickness: f32, square: bool, bore: f32) -> Plate {
        let outer = 0.5 * motor.outer.max(machine.outer) * MM;
        let outline = if square {
            rounded_rect(Vec2::splat(2.0 * Self::square_half_of(motor, machine)), 0.22 * outer)
        } else {
            circle(outer, segments_for(outer).max(96))
        };
        let recess = (0.5 * (motor.spigot + 0.05) * MM, (motor.spigot_height + 0.5) * MM);
        let spigot = (0.5 * (machine.spigot - 0.03) * MM, (machine.spigot_height - 0.5) * MM);
        let mut holes = Vec::new();
        for at in motor.hole_positions() {
            let size = motor.metric();
            holes.push(if motor.tapped {
                PlateHole { at, kind: HoleKind::Counterbored { size }, from_top: false }
            } else {
                PlateHole { at, kind: HoleKind::Tapped { size, depth: Some(1.6 * size.d * MM) }, from_top: true }
            });
        }
        let motor_r = 0.5 * motor.outer * MM;
        for at in machine.hole_positions() {
            let size = machine.metric();
            let head = 0.5 * size.socket_head * MM;
            holes.push(if !machine.tapped {
                PlateHole { at, kind: HoleKind::Tapped { size, depth: None }, from_top: false }
            } else if at.length() - head > motor_r + 1.0 * MM {
                PlateHole { at, kind: HoleKind::Through { r: 0.5 * size.clearance_hole(Fit::Medium) }, from_top: true }
            } else {
                PlateHole { at, kind: HoleKind::Counterbored { size }, from_top: true }
            });
        }
        Plate {
            outline,
            thickness: thickness * MM,
            chamfer: 1.0 * MM,
            recess: Some(recess),
            spigot: Some(spigot),
            bore: 0.5 * bore * MM,
            holes,
        }
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let mut part = Part::new(
            "adapter_flange",
            format!(
                "motor adapter flange {} to {}, {}{:.0} mm, {}",
                self.motor.name,
                self.machine.name,
                if self.square { "square, " } else { "" },
                self.thickness,
                self.finish.0
            ),
        );
        let slot = part.material(self.finish.1.clone());
        let plate = self.plate();
        let outer = 0.5 * self.motor.outer.max(self.machine.outer) * MM;
        part.add(slot, &plate.shape(segments_for(outer).max(96)));
        let t = self.thickness * MM;
        let (rs, h) = plate.spigot.expect("a spigot");
        let r_in = plate.bore;
        part.hulls(
            hull::ring(r_in, if self.square { self.square_half() * 1.42 } else { outer }, 0.0, t, 8)
                .into_iter()
                .map(|h| clip_square(h, self.square, self.square_half())),
        );
        part.hulls(hull::ring(r_in, rs, -h, 0.0, 6));
        let n = gcd(self.motor.holes, self.machine.holes);
        let aligned = (0..n).all(|k| {
            let turn = TAU * k as f32 / n as f32;
            let maps = |f: &Flange| {
                let pts = f.hole_positions();
                pts.iter().all(|p| pts.iter().any(|q| q.distance(Vec2::from_angle(turn).rotate(*p)) < 1e-4))
            };
            maps(&self.motor) && maps(&self.machine)
        });
        let n = if aligned { n } else { 1 };
        let n = if self.square { gcd(n, 4) } else { n };
        part.symmetry(if n > 1 { Symmetry::cyclic(Vec3::Y, n) } else { Symmetry::none() });
        part
    }
}

fn clip_square(h: Vec<Vec3>, square: bool, half: f32) -> Vec<Vec3> {
    if !square {
        return h;
    }
    h.into_iter().map(|p| Vec3::new(p.x.clamp(-half, half), p.y, p.z.clamp(-half, half))).collect()
}

pub fn adapter_flange(rng: &mut Rng) -> Part {
    AdapterFlange::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct BellHousing {
    pub motor: Flange,
    pub pump: Flange,
    pub length: f32,
    pub wall: f32,
    pub ribs: u32,
    pub windows: bool,
    pub foot: Option<f32>,
    pub room: f32,
    pub finish: (&'static str, Material, Material),
}

impl BellHousing {
    pub fn sample(rng: &mut Rng) -> Self {
        let motor = *rng.choose(&FF_FLANGES[1..]);
        let pump = match rng.weighted(&[(0u32, 5.0), (1, 2.0)]) {
            0 => Flange::sae(if motor.outer < 170.0 {
                'A'
            } else if motor.outer < 260.0 {
                *rng.choose(&['A', 'B'])
            } else {
                *rng.choose(&['B', 'C'])
            }),
            _ => *rng.choose(&FT_FLANGES[..((motor.outer / 40.0) as usize).clamp(1, 6)]),
        };
        let length = (rng.range(&(0.55..0.85)) * motor.outer + 40.0).round();
        Self::new(motor, pump, length, rng)
    }

    pub fn new(motor: Flange, pump: Flange, length: f32, rng: &mut Rng) -> Self {
        let wall = (0.035 * motor.outer).clamp(5.0, 9.0).round();
        let ribs = *rng.choose(&[0u32, 0, 4, 6]);
        let foot = rng.chance(0.25).then(|| (0.5 * motor.outer + rng.range(&(5.0..25.0))).round());
        Self { motor, pump, length, wall, ribs, windows: rng.chance(0.85), foot, room: 0.0, finish: casting(rng, 0.7) }
    }

    pub fn motor_face(&self) -> f32 {
        self.length * MM
    }

    pub fn motor_holes(&self) -> Vec<Vec3> {
        self.motor.hole_positions().into_iter().map(|p| xz(p, self.motor_face())).collect()
    }

    pub fn pump_holes(&self) -> Vec<Vec3> {
        self.pump.hole_positions().into_iter().map(|p| xz(p, 0.0)).collect()
    }

    pub fn inner_radius(&self) -> f32 {
        (0.5 * self.pump.spigot.min(self.motor.spigot) * MM - 2.0 * MM).max(0.5 * self.room * MM + 2.0 * MM)
    }

    pub fn foot_holes(&self) -> Vec<Vec3> {
        let Some(h) = self.foot else { return Vec::new() };
        let (y0, y1) = self.foot_span();
        let w = 0.5 * self.motor.outer * MM * 0.8;
        [-1.0f32, 1.0].map(|s| Vec3::new(-h * MM, 0.5 * (y0 + y1), s * 0.75 * w)).to_vec()
    }

    pub fn foot_pad(&self) -> f32 {
        (0.9 * self.wall * MM).max(8.0 * MM)
    }

    pub fn foot_bolt(&self) -> f32 {
        if self.foot.unwrap_or(0.0) > 120.0 { 12.0 } else { 10.0 }
    }

    fn foot_span(&self) -> (f32, f32) {
        let l = self.length * MM;
        (0.3 * l, 0.75 * l)
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let mm = MM;
        let l = self.length * mm;
        let w = self.wall * mm;
        let tm = (0.065 * self.motor.outer).clamp(11.0, 18.0) * mm;
        let tp = (0.1 * self.pump.spigot).clamp(11.0, 16.0) * mm;
        let rm = 0.5 * self.motor.outer * mm;
        let rr = 0.5 * (self.motor.spigot + 0.05) * mm;
        let recess_m = (self.motor.spigot_height + 0.5) * mm;
        let rp_pilot = 0.5 * (self.pump.spigot + 0.05) * mm;
        let recess_p = (self.pump.spigot_height + 0.5) * mm;
        let inner_top = (rr - 0.5 * w).max(self.inner_radius());
        let inner_bottom = (rp_pilot - 2.0 * mm).max(self.inner_radius());
        let r_top = (rr + w).max(inner_top + w);
        let r_bottom = (rp_pilot + w).max(0.55 * r_top).max(inner_bottom + w);
        let fillet = (0.8 * w).max(3.0 * mm);
        let outer_body = Sdf::cone(Vec3::Y * (tp - fillet), Vec3::Y * (l - tm + fillet), r_bottom, r_top);
        let motor_flange = Sdf::cylinder(Vec3::Y * (l - tm), Vec3::Y * l, rm);
        let pump_outline = self.pump_outline(rp_pilot + 1.2 * w);
        let pump_flange = Sdf::extrude(Sdf2::polygon(&pump_outline), Axis::Y, 0.0, tp);
        let mut body = outer_body.smooth_union(motor_flange, fillet).smooth_union(pump_flange, fillet);
        if self.ribs > 0 {
            let rib_t = 0.9 * w;
            let rib = Sdf::cuboid(Vec3::new(0.0, tp, -0.5 * rib_t), Vec3::new(rm - 0.5 * mm, l - tm, 0.5 * rib_t));
            let rib = rib & Sdf::cone(Vec3::Y * tp, Vec3::Y * (l - tm), r_bottom + 0.35 * (rm - r_top).max(4.0 * mm), rm - 0.5 * mm);
            body = body.smooth_union(
                Sdf::union_all(self.rib_angles().into_iter().map(|a| rib.clone().rotate(glam::Quat::from_rotation_y(a)))),
                0.6 * fillet,
            );
        }
        if let Some(h) = self.foot {
            let h = h * mm;
            let (y0, y1) = self.foot_span();
            let half = rm * 0.8;
            let pad_t = self.foot_pad();
            let pad = Sdf::cuboid(Vec3::new(-h, y0, -half), Vec3::new(-h + pad_t, y1, half));
            let web = Sdf::cuboid(Vec3::new(-h, y0, -0.5 * w), Vec3::new(0.0, y1, 0.5 * w));
            body = body.smooth_union(pad | web, fillet);
        }
        let cavity = Sdf::cone(Vec3::Y * (tp - 1.0 * mm), Vec3::Y * (l - recess_m + 1.0 * mm), inner_bottom, inner_top);
        let recess_top = Sdf::cylinder(Vec3::Y * (l - recess_m), Vec3::Y * (l + mm), rr);
        let recess_bottom = Sdf::cylinder(Vec3::Y * -mm, Vec3::Y * recess_p, rp_pilot);
        let through = Sdf::cylinder(Vec3::Y * -mm, Vec3::Y * (tp + mm), inner_bottom.min(rp_pilot - 3.0 * mm));
        let mut cut = cavity | recess_top | recess_bottom | through;
        if self.windows {
            let (wy0, wy1) = (tp + 0.15 * (l - tp - tm), l - tm - 0.12 * (l - tp - tm));
            let half_w = 0.62 * r_top;
            let window = Sdf::extrude(
                Sdf2::rect(Vec2::new(0.0, 0.5 * (wy0 + wy1)), Vec2::new(2.0 * half_w, wy1 - wy0), 0.3 * half_w),
                Axis::Z,
                0.4 * inner_bottom,
                rm + mm,
            );
            cut = cut | window.mirror(Vec3::Z);
        }
        let mut sdf = body.smooth_subtract(cut, 0.25 * fillet);
        let tap = |f: &Flange, y_face: f32, down: bool| {
            let size = f.metric();
            let depth = if down { tm } else { tp } + mm;
            f.hole_positions()
                .into_iter()
                .map(move |p| {
                    let a = xz(p, y_face + if down { mm } else { -mm });
                    let b = xz(p, if down { y_face - depth } else { y_face + depth });
                    (Sdf::cylinder(a, b, 0.5 * size.d * mm), p, size, depth)
                })
                .collect::<Vec<_>>()
        };
        let motor_taps = tap(&self.motor, l, true);
        let pump_taps = tap(&self.pump, 0.0, false);
        for (hole, ..) in motor_taps.iter().chain(&pump_taps) {
            sdf = sdf - hole.clone();
        }
        if let Some(h) = self.foot {
            for p in self.foot_holes() {
                let r = 0.5 * metric::Metric::of(self.foot_bolt()).clearance_hole(Fit::Medium);
                sdf = sdf - Sdf::cylinder(Vec3::new(-h * mm - mm, p.y, p.z), Vec3::new(-h * mm + 20.0 * mm, p.y, p.z), r);
            }
        }
        sdf = sdf - Sdf::half_space(Vec3::Y, l).complement() - Sdf::half_space(Vec3::NEG_Y, 0.0).complement();
        let name = format!(
            "bell housing {} to {}, {:.0} mm{}{}, {}",
            self.motor.name,
            self.pump.name,
            self.length,
            if self.windows { ", windows" } else { "" },
            if self.foot.is_some() { ", with foot" } else { "" },
            self.finish.0
        );
        let mut part = Part::new("bell_housing", name);
        let cast = part.material(self.finish.1.clone());
        let machined = part.material(self.finish.2.clone());
        let cell = (2.0 * rm.max(0.5 * l) / 160.0).clamp(1.0 * mm, 2.0 * mm);
        let mut shape = crate::sdf::Mesher { cell, tolerance: 0.15 }.mesh(&sdf);
        for p in &mut shape.positions {
            p.y = p.y.clamp(0.0, l);
        }
        let (skin, faces) = molded::split(&shape, |c| {
            let r = Vec2::new(c.x, c.z).length();
            c.y > l - 0.35 * mm
                || c.y < 0.35 * mm
                || (c.y > l - recess_m - 0.3 * mm && r < rr + 0.3 * mm)
                || (c.y < recess_p + 0.3 * mm && r < rp_pilot + 0.3 * mm)
        });
        part.add(cast, &skin);
        part.add(machined, &faces);
        for (taps, down) in [(&motor_taps, true), (&pump_taps, false)] {
            for &(_, p, size, _) in taps.iter() {
                let (y0, y1) = if down { (l - tm + 0.6 * mm, l - 0.6 * mm) } else { (0.6 * mm, tp - 0.6 * mm) };
                let thread = metric::thread_insert(size.d * mm, size.pitch * mm, y0, y1, 0.3 * mm);
                part.add(machined, &thread.transformed(Affine3A::from_translation(xz(p, 0.0))));
            }
        }
        part.hulls(hull::ring(inner_top.min(inner_bottom), rm, l - tm, l, 8));
        part.hull(hull::prism(&pump_outline, 0.0, tp).iter().map(|p| Vec3::new(p.x, p.z, -p.y)).collect());
        part.hulls(hull::ring(inner_bottom, r_top, tp, l - tm, 6));
        if let Some(h) = self.foot {
            let (y0, y1) = self.foot_span();
            part.hull(hull::cuboid(Vec3::new(-h * mm, y0, -rm * 0.8), Vec3::new(-r_bottom, y1, rm * 0.8)));
        }
        let n = if self.windows || self.ribs > 0 { 2 } else { gcd(4, self.pump.holes) };
        part.symmetry(if self.foot.is_some() { Symmetry::none() } else { Symmetry::cyclic(Vec3::Y, n) });
        part
    }

    fn rib_angles(&self) -> Vec<f32> {
        match self.ribs {
            0 => Vec::new(),
            2 => vec![0.0, PI],
            _ => [PI / 6.0, 5.0 * PI / 6.0, 7.0 * PI / 6.0, 11.0 * PI / 6.0].to_vec(),
        }
    }

    fn pump_outline(&self, hub: f32) -> Vec<Vec2> {
        let mut points = circle(hub.max(if self.pump.holes == 2 { 0.0 } else { 0.5 * self.pump.outer * MM }), 64);
        if self.pump.holes == 2 {
            let lobe = 1.1 * self.pump.screw * MM + 3.0 * MM;
            for p in self.pump.hole_positions() {
                points.extend(circle_at(p, lobe, 32));
            }
        }
        convex_hull(&points)
    }
}

pub fn bell_housing(rng: &mut Rng) -> Part {
    BellHousing::sample(rng).build(rng)
}
