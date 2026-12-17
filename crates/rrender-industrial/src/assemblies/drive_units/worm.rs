use std::f32::consts::{PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;

use super::closures::Closures;
use super::{kit, place_keys};
use crate::assemblies::fasteners::Fasteners;
use crate::assembly::Assembly;
use crate::families::bearings::DeepGroove;
use crate::families::drives::{Breather, BreatherStyle, GearPort, HoleKind, Plate, PlateHole, SightGlass};
use crate::families::fluid::{DIN_908, PlugSeal, PlugStyle, ScrewPlug};
use crate::families::housings::CastFinish;
use crate::families::molded;
use crate::families::pins::{Circlip, Coating, ParallelKey};
use crate::families::screws::length_into;
use crate::families::seals::RadialShaftSeal;
use crate::families::transmission::{HubBore, Shaft, Worm, WormSet, WormWheel};
use crate::finish;
use crate::mesh::{along, circle, segments_for};
use crate::metric::{Fit, MM, Metric, round_mm};

use crate::sdf::{Mesher, Sdf};
use crate::{Joint, Part, hull};

const BEARINGS: [(f32, &str, f32, f32); 9] = [
    (10.0, "6200", 30.0, 9.0),
    (12.0, "6201", 32.0, 10.0),
    (15.0, "6202", 35.0, 11.0),
    (17.0, "6203", 40.0, 12.0),
    (20.0, "6204", 47.0, 14.0),
    (25.0, "6205", 52.0, 15.0),
    (30.0, "6206", 62.0, 16.0),
    (35.0, "6207", 72.0, 17.0),
    (40.0, "6208", 80.0, 18.0),
];

fn bearing_under(d: f32) -> (f32, &'static str, f32, f32) {
    let &(b, name, od, w) = BEARINGS.iter().rev().find(|b| b.0 * MM <= d + 1e-6).unwrap_or(&BEARINGS[0]);
    (b * MM, name, od * MM, w * MM)
}

pub fn worm_gear_reducer(rng: &mut Rng) -> Assembly {
    let module = *rng.choose(&[1.5f32, 2.0, 2.0, 2.5, 3.0]);
    let set = WormSet {
        module,
        starts: rng.weighted(&[(1u32, 4.0), (2, 3.0), (3, 1.0), (4, 1.0)]),
        q: *rng.choose(&[10.0f32, 10.0, 12.0]),
        left_hand: rng.chance(0.1),
    };
    let teeth = rng.count(&(25..52)).min((110.0 / module) as u32);
    let finish = CastFinish::sample(rng, 0.45);
    let fasteners = kit(rng);
    let bolt = Metric::of(if module < 2.5 { 6.0 } else { 8.0 });
    let closures = Closures::new(bolt, finish.clone(), rng);
    WormUnit::new(set, teeth, finish, closures, fasteners, rng).assemble(rng)
}

struct WormUnit {
    worm: Worm,
    wheel: WormWheel,
    worm_bearing: (f32, &'static str, f32, f32),
    out_bearing: (f32, &'static str, f32, f32),
    seat: f32,
    worm_y: f32,
    wheel_y: f32,
    wall: f32,
    clearance: f32,
    half_z: f32,
    half_x: f32,
    front: bool,
    back: bool,
    cover_t: f32,
    cover_bolt: &'static Metric,
    finish: CastFinish,
    closures: Closures,
    fasteners: Fasteners,
}

impl WormUnit {
    fn new(set: WormSet, teeth: u32, finish: CastFinish, closures: Closures, fasteners: Fasteners, rng: &mut Rng) -> Self {
        let mut worm = Worm::new(set, rng);
        let worm_bearing = bearing_under(worm.journal_diameter());
        let (_, _, _, wb) = worm_bearing;
        let wall = rng.range(&(7.0..10.0)).round() * MM;
        let gap = 3.0 * MM;
        worm.bottom_length = (wb + closures.spigot + gap) / MM;
        let stub = (2.2 * worm.journal_diameter()).max(25.0 * MM);
        worm.top_length = (wb + closures.spigot + closures.thickness + gap + stub) / MM;
        worm.key_length = 0.7 * stub / MM;
        worm.key_inset = 3.0;
        let mut wheel = WormWheel::new(set, teeth, rng);
        let out_d = (0.35 * wheel.pitch_diameter()).clamp(17.0 * MM, 40.0 * MM);
        let out_bearing = bearing_under(out_d);
        let seat = out_bearing.0 + 5.0 * MM;
        wheel.bore = HubBore::keyed(seat / MM);
        wheel.set_screws.clear();
        wheel.hub_length = 0.0;
        wheel.hub_both_sides = false;
        let clearance = 6.0 * MM;
        let half_x = 0.5 * worm.thread_length * MM + gap;
        let half_z = (0.5 * wheel.width() + 10.0 * MM).max(0.5 * worm.tip_diameter() + clearance + 2.0 * MM);
        let worm_y = 0.5 * worm.tip_diameter() + clearance + 1.6 * wall;
        let wheel_y = worm_y + wheel.center_distance();
        let cover_bolt = Metric::of(if wheel.outer_diameter() < 120.0 * MM { 6.0 } else { 8.0 });
        Self {
            worm,
            wheel,
            worm_bearing,
            out_bearing,
            seat,
            worm_y,
            wheel_y,
            wall,
            clearance,
            half_z,
            half_x,
            front: rng.chance(0.75),
            back: rng.chance(0.5),
            cover_t: round_mm(out_bearing.3 + 7.0 * MM),
            cover_bolt,
            finish,
            closures,
            fasteners,
        }
    }

    fn wheel_room(&self) -> f32 {
        0.5 * self.wheel.outer_diameter() + self.clearance
    }

    fn cover_radii(&self) -> (f32, f32, f32) {
        let open = 0.5 * self.wheel.outer_diameter() + 3.0 * MM;
        let d = self.cover_bolt.d * MM;
        let bc = open + 0.9 * d + 3.0 * MM;
        (open, bc, bc + 1.1 * d + 2.5 * MM)
    }

    fn front_face(&self) -> f32 {
        self.half_z + self.wall + 2.0 * MM
    }

    fn cover_holes(&self) -> Vec<Vec2> {
        let (_, bc, _) = self.cover_radii();
        let n = if bc > 70.0 * MM { 8 } else { 6 };
        (0..n).map(|k| Vec2::from_angle(TAU * (k as f32 + 0.5) / n as f32) * bc).collect()
    }

    fn worm_face(&self) -> f32 {
        self.half_x + self.worm_bearing.3 + self.closures.spigot
    }

    fn back_face(&self) -> f32 {
        self.half_z + self.out_bearing.3 + self.closures.spigot
    }

    fn closure_frames(&self) -> [Affine3A; 3] {
        let x = self.worm_face();
        [
            along(Vec3::new(-x, self.worm_y, 0.0), Vec3::NEG_X),
            along(Vec3::new(x, self.worm_y, 0.0), Vec3::X),
            along(Vec3::new(0.0, self.wheel_y, -self.back_face()), Vec3::NEG_Z),
        ]
    }

    fn fittings(&self, plug: &ScrewPlug, glass: &GearPort, breather: &GearPort) -> [(Affine3A, f32, f32); 3] {
        let back = -(self.half_z + self.wall + 2.0 * MM);
        let spot_plug = 0.5 * plug.size.collar * MM + 2.0 * MM;
        let floor = self.worm_y - 0.5 * self.worm.tip_diameter() - self.clearance;
        let drain = Vec3::new(self.half_x - spot_plug, floor + 0.5 * plug.size.d * MM + 1.0 * MM, back);
        let level = Vec3::new(-self.half_x + 0.5 * glass.spot_face() * MM + 2.0 * MM, self.worm_y, back);
        let top = Vec3::new(0.0, self.wheel_y + self.wheel_room() + self.wall + 4.0 * MM, 0.0);
        [
            (along(drain, Vec3::NEG_Z), spot_plug, 0.5 * plug.size.d * MM),
            (along(level, Vec3::NEG_Z), 0.5 * glass.spot_face() * MM, glass.major_radius()),
            (along(top, Vec3::Y), 0.5 * breather.spot_face() * MM, breather.major_radius()),
        ]
    }

    fn housing(&self, fittings: &[(Affine3A, f32, f32); 3], foot_holes: &[Vec3]) -> Part {
        let t = self.wall;
        let (hx, hz) = (self.half_x, self.half_z);
        let r_worm = 0.5 * self.worm.tip_diameter() + self.clearance;
        let room = self.wheel_room();
        let wheel_axis = Vec3::new(0.0, self.wheel_y, 0.0);
        let worm_box = Sdf::rounded_box(Vec3::new(0.0, self.worm_y, 0.0), Vec3::new(2.0 * hx, 2.0 * r_worm, 2.0 * hz), 0.6 * r_worm);
        let drum = Sdf::cylinder(wheel_axis - Vec3::Z * hz, wheel_axis + Vec3::Z * hz, room);
        let cavity = worm_box.smooth_union(drum, 0.4 * room);
        let mut body = cavity.clone().offset(t);
        let fillet = 0.6 * t;
        let (_, _, wod, _) = self.worm_bearing;
        let (_, _, ood, _) = self.out_bearing;
        let worm_boss = self.closures.radii(wod).2;
        let out_boss = self.closures.radii(ood).2;
        let wx = self.worm_face();
        let worm_axis = Vec3::new(0.0, self.worm_y, 0.0);
        body = body.smooth_union(Sdf::cylinder(worm_axis + Vec3::X * hx, worm_axis + Vec3::X * wx, worm_boss).mirror(Vec3::X), fillet);
        body = body.smooth_union(Sdf::cylinder(wheel_axis - Vec3::Z * hz, wheel_axis - Vec3::Z * self.back_face(), out_boss), fillet);
        let (open, _, r_cover) = self.cover_radii();
        let face = self.front_face();
        body = body.smooth_union(Sdf::cylinder(wheel_axis + Vec3::Z * (hz - t), wheel_axis + Vec3::Z * face, r_cover + 1.0 * MM), fillet);
        let foot_t = 1.6 * t;
        let foot_x = wx + 30.0 * MM;
        let base = Sdf::cuboid(Vec3::new(-foot_x, 0.0, -(hz + t)), Vec3::new(foot_x, foot_t, hz + t));
        body = body.smooth_union(base, fillet);
        let rib = Sdf::cuboid(Vec3::new(hx, 0.0, -0.5 * t), Vec3::new(wx - 2.0 * MM, self.worm_y - 0.6 * worm_boss, 0.5 * t));
        body = body.smooth_union(rib.mirror(Vec3::X), fillet);
        for &(frame, spot, _) in fittings {
            let at = frame.transform_point3(Vec3::ZERO);
            let axis = frame.transform_vector3(Vec3::Y);
            body = body.smooth_union(Sdf::cylinder(at - axis * (t + 6.0 * MM), at, spot + 2.0 * MM), fillet);
        }
        let mut cut = cavity | Sdf::cylinder(worm_axis - Vec3::X * (wx + MM), worm_axis + Vec3::X * (wx + MM), 0.5 * wod);
        cut = cut | Sdf::cylinder(wheel_axis - Vec3::Z * (self.back_face() + MM), wheel_axis, 0.5 * ood);
        cut = cut | Sdf::cylinder(wheel_axis, wheel_axis + Vec3::Z * (face + MM), open);
        let frames = self.closure_frames();
        for (frame, od) in [(frames[0], wod), (frames[1], wod), (frames[2], ood)] {
            for hole in self.closures.tapped(frame, od) {
                cut = cut | hole;
            }
        }
        let cover = along(Vec3::new(0.0, self.wheel_y, face), Vec3::Z);
        for p in self.cover_holes() {
            let at = cover.transform_point3(Vec3::new(p.x, 0.0, -p.y));
            cut = cut | Sdf::cylinder(at - Vec3::Z * 1.8 * self.cover_bolt.d * MM, at + Vec3::Z * MM, 0.5 * self.cover_bolt.tap_drill());
        }
        for &(frame, _, r) in fittings {
            let at = frame.transform_point3(Vec3::ZERO);
            let axis = frame.transform_vector3(Vec3::Y);
            cut = cut | Sdf::cylinder(at - axis * (t + 8.0 * MM), at + axis * MM, r);
        }
        for &p in foot_holes {
            cut = cut | Sdf::cylinder(p - Vec3::Y * MM, p + Vec3::Y * (foot_t + MM), 0.5 * Metric::of(10.0).clearance_hole(Fit::Medium));
        }
        let sdf = (body - cut) & Sdf::half_space(Vec3::NEG_Y, 0.0) & Sdf::half_space(Vec3::Z, face);
        let size = (2.0 * foot_x).max(self.wheel_y + room);
        let cell = (size / 140.0).clamp(1.2 * MM, 2.2 * MM);
        let mut shape = Mesher { cell, tolerance: 0.15 }.mesh(&sdf);
        for p in &mut shape.positions {
            p.y = p.y.max(0.0);
            p.z = p.z.min(face);
        }
        let mut part = Part::new("worm_gear_housing", format!("worm gear housing, {}", self.finish.name));
        let cast = part.material(self.finish.cast.clone());
        let machined = part.material(self.finish.machined.clone());
        let (skin, faces) = molded::split(&shape, |c| {
            let r_worm = Vec2::new(c.y - self.worm_y, c.z).length();
            let r_out = Vec2::new(c.x, c.y - self.wheel_y).length();
            c.y < 0.4 * MM
                || c.z > face - 0.4 * MM
                || (r_worm < 0.5 * wod + 0.3 * MM && c.x.abs() > hx)
                || (r_worm < worm_boss + 0.3 * MM && c.x.abs() > wx - 0.4 * MM)
                || (r_out < 0.5 * ood + 0.3 * MM && c.z < -hz)
                || (r_out < out_boss + 0.3 * MM && c.z < -self.back_face() + 0.4 * MM)
                || fittings.iter().any(|&(frame, spot, _)| {
                    let l = frame.inverse().transform_point3(c);
                    l.y.abs() < 0.4 * MM && Vec2::new(l.x, l.z).length() < spot + 0.3 * MM
                })
        });
        part.add(cast, &skin);
        part.add(machined, &faces);
        let (xo, zo) = (hx + t, hz + t);
        let top = self.wheel_y + room;
        part.hull(hull::cuboid(Vec3::new(-foot_x, 0.0, -zo), Vec3::new(foot_x, foot_t, zo)));
        for s in [-1.0f32, 1.0] {
            part.hull(hull::cuboid(
                Vec3::new(s * hx, 0.0, -zo).min(Vec3::new(s * xo, 0.0, -zo)),
                Vec3::new(s * hx, top, zo).max(Vec3::new(s * xo, top, zo)),
            ));
            part.hull(hull::cuboid(
                Vec3::new(-xo.max(room), 0.0, s * hz).min(Vec3::new(xo.max(room), top, s * zo)),
                Vec3::new(-xo.max(room), 0.0, s * hz).max(Vec3::new(xo.max(room), top, s * zo)),
            ));
        }
        part.hull(hull::cuboid(Vec3::new(-room, top, -zo), Vec3::new(room, top + t, zo)));
        part
    }

    fn assemble(mut self, rng: &mut Rng) -> Assembly {
        let ratio = self.wheel.teeth as f32 / self.worm.set.starts as f32;
        let mut a = Assembly::new(
            "worm_gear_reducer",
            format!(
                "Worm gear reducer, i = {ratio:.0}, a = {:.0} mm, m{} z1 = {} / z2 = {}, {}",
                self.wheel.center_distance() / MM,
                self.worm.set.module,
                self.worm.set.starts,
                self.wheel.teeth,
                self.finish.name
            ),
        );
        let plug = ScrewPlug {
            style: if rng.chance(0.6) { PlugStyle::Din908 } else { PlugStyle::Din910 },
            size: &DIN_908[*rng.choose(&[2usize, 4, 6])],
            pipe: None,
            finish: ("zinc plated", finish::zinc_plated(rng)).into(),
            seal: PlugSeal::None,
            collar_scale: 1.0,
        };
        let glass_port = GearPort::sample(rng, 12.0, 23.0);
        let glass = SightGlass::screw_in(glass_port, rng);
        let breather_port = GearPort::sample(rng, 10.0, 17.0);
        let style = rng.weighted(&[(BreatherStyle::Vent, 3.0), (BreatherStyle::Filler, 2.0)]);
        let mut breather = Breather::new(style, breather_port, rng);
        breather.dipstick = 0.0;
        breather.seal = None;
        let fittings = self.fittings(&plug, glass_port, breather_port);
        let foot_x = self.worm_face() + 15.0 * MM;
        let zf = self.half_z + self.wall - 9.0 * MM;
        let foot_holes: Vec<Vec3> =
            [(-foot_x, -zf), (-foot_x, zf), (foot_x, -zf), (foot_x, zf)].map(|(x, z)| Vec3::new(x, 0.0, z)).to_vec();
        let housing = self.housing(&fittings, &foot_holes);
        let housing = a.part(housing);
        let base = a.place(housing, Affine3A::IDENTITY, &[]);

        let worm_axis = Vec3::new(0.0, self.worm_y, 0.0);
        let input = a.joint("worm", Joint::revolute("input", 0, 0, Vec3::X, worm_axis, -PI..PI).held());
        let output_axis = Vec3::new(0.0, self.wheel_y, 0.0);
        let ratio = self.worm.set.starts as f32 / self.wheel.teeth as f32;
        let output = a.joint("output_shaft", Joint::revolute("output", 0, 0, Vec3::Z, output_axis, -PI..PI).mimic(0, ratio, 0.0).held());

        let (wd, wname, _, wb) = self.worm_bearing;
        let bearing = a.part(DeepGroove::designated(wname, rng).expect("a 62 bearing").build(rng));
        let (y0, y1) = self.worm.thread_span();
        let mid = 0.5 * (y0 + y1);
        let lead = self.worm.set.lead();
        let axial = PI * self.worm.set.module * MM;
        let shift = (mid - y0).rem_euclid(axial);
        let phase = if self.worm.set.left_hand { TAU * shift / lead } else { -TAU * shift / lead };
        let worm_frame = Affine3A::from_cols(Vec3::Y.into(), Vec3::X.into(), Vec3::NEG_Z.into(), (worm_axis - Vec3::X * mid).into())
            * Affine3A::from_rotation_y(phase);
        let mut worm_bearings = Vec::new();
        for y in [y0 - 3.0 * MM - 0.5 * wb, y1 + 3.0 * MM + 0.5 * wb] {
            let at = worm_frame.transform_point3(Vec3::Y * y);
            let m = a.place(bearing, along(at, Vec3::X), &[base]);
            a.uncollided(m);
            worm_bearings.push(m);
        }
        let worm_part = a.part(self.worm.build(rng));
        let worm_m = a.place_on(input, worm_part, worm_frame, &worm_bearings);
        let (k0, k1, _, depth) = self.worm.keyway();
        let jd = self.worm.journal_diameter();
        let key = ParallelKey::for_shaft(jd / MM, (k1 - k0) / MM);
        let kh = key.h * MM;
        let key_part = a.part(key.build(rng));
        let key_local = Affine3A::from_cols(
            Vec3::Y.into(),
            Vec3::X.into(),
            Vec3::NEG_Z.into(),
            Vec3::new(0.5 * jd - depth + 0.5 * kh, 0.5 * (k0 + k1), 0.0).into(),
        );
        let m = a.place_on(input, key_part, worm_frame * key_local, &[worm_m]);
        a.uncollided(m);

        let (od_b, oname, ood, ob) = self.out_bearing;
        let hz = self.half_z;
        let face = self.front_face();
        let out_face_back = self.back_face() + self.closures.thickness;
        let ext = round_mm((2.2 * od_b).max(30.0 * MM));
        let back_end = if self.back { -(out_face_back + ext) } else { -(hz + ob) };
        let front_end = if self.front { face + self.cover_t + ext } else { face + ob };
        let wb0 = -0.5 * self.wheel.width();
        let mut steps = Vec::new();
        let mut y = back_end;
        if self.back {
            steps.push((od_b - 5.0 * MM, ext));
            y += ext;
        }
        steps.push((od_b, -hz - y));
        steps.push((self.seat, face - (-hz)));
        steps.push((od_b, if self.front { self.cover_t } else { ob }));
        if self.front {
            steps.push((od_b - 5.0 * MM, ext));
        }
        let mm: Vec<(f32, f32)> = steps.iter().map(|&(d, l)| (d / MM, l / MM)).collect();
        let mut shaft = Shaft::stepped(&mm, rng);
        let at_z = |z: f32| (z - back_end) / MM;
        let b = self.wheel.width();
        shaft.keyways.push((at_z(wb0) + 2.0, at_z(wb0 + b) - 2.0));
        let circlip = Circlip {
            d1: self.seat / MM,
            external: true,
            coating: if rng.chance(0.5) { Coating::Phosphated } else { Coating::BlackOxide },
        };
        let ct = circlip.thickness();
        shaft.grooves.push(at_z(wb0 - 0.5 * ct - 0.3 * MM));
        shaft.grooves.push(at_z(wb0 + b + 0.5 * ct + 0.3 * MM));
        if self.back {
            shaft.keyways.push((3.0, 0.7 * ext / MM));
        }
        if self.front {
            let end = at_z(front_end);
            shaft.keyways.push((end - 0.7 * ext / MM, end - 3.0));
        }
        let teeth = self.wheel.teeth;
        let tooth_turn = if teeth.is_multiple_of(2) { 0.0 } else { PI / teeth as f32 };
        let shaft_frame = Affine3A::from_translation(Vec3::new(0.0, self.wheel_y, back_end))
            * along(Vec3::ZERO, Vec3::Z)
            * Affine3A::from_rotation_y(0.5 * PI + tooth_turn);
        let out_bearing = a.part(DeepGroove::designated(oname, rng).expect("a 62 bearing").build(rng));
        let back_bearing = a.place(out_bearing, along(Vec3::new(0.0, self.wheel_y, -hz - 0.5 * ob), Vec3::Z), &[base]);
        a.uncollided(back_bearing);
        let seats = shaft.keyway_seats();
        let grooves = shaft.circlip_grooves();
        let length = front_end - back_end;
        let shaft_part = a.part(shaft.build(rng));
        let shaft_m = a.place_on(output, shaft_part, shaft_frame, &[back_bearing]);
        a.collide(shaft_m, vec![hull::transformed(&hull::cylinder(0.5 * od_b, 0.0, length), shaft_frame)]);
        let keys = place_keys(&mut a, rng, output, (shaft_m, shaft_frame), &seats);
        let wheel_key = keys
            .iter()
            .min_by(|p, q| (p.1 - at_z(0.0) * MM).abs().total_cmp(&(q.1 - at_z(0.0) * MM).abs()))
            .map(|k| k.0)
            .unwrap_or(shaft_m);
        let wheel_frame = Affine3A::from_cols(Vec3::Y.into(), Vec3::Z.into(), Vec3::X.into(), Vec3::new(0.0, self.wheel_y, wb0).into())
            * Affine3A::from_rotation_y(tooth_turn);
        let r_wheel = 0.5 * self.wheel.outer_diameter();
        let wheel_part = a.part(self.wheel.build(rng));
        let wheel_m = a.place_on(output, wheel_part, wheel_frame, &[wheel_key]);
        a.collide(wheel_m, vec![hull::transformed(&hull::cylinder(r_wheel, 0.0, b), wheel_frame)]);
        let clip = a.part(circlip.build(rng));
        let mut clips = Vec::new();
        for groove in &grooves {
            let at = shaft_frame * Affine3A::from_translation(Vec3::Y * (groove.y - 0.5 * ct)) * Affine3A::from_rotation_y(PI);
            let m = a.place_on(output, clip, at, &[wheel_m]);
            a.uncollided(m);
            clips.push(m);
        }
        let front_bearing = a.place(out_bearing, along(Vec3::new(0.0, self.wheel_y, face + 0.5 * ob), Vec3::Z), &clips);
        a.uncollided(front_bearing);
        let cover = self.cover();
        let cover = a.part(cover);
        let cover_frame = along(Vec3::new(0.0, self.wheel_y, face + self.cover_t), Vec3::NEG_Z);
        let cover_m = a.place(cover, cover_frame, &[front_bearing]);
        let screw_len = length_into(self.cover_bolt, self.cover_t, 1.2);
        let screw = self.fasteners.screw(&mut a, rng, self.cover_bolt, screw_len);
        for p in self.cover_holes() {
            let at = cover_frame * Affine3A::from_translation(Vec3::new(p.x, 0.0, -p.y)) * Affine3A::from_rotation_x(PI);
            let m = a.place(screw, at, &[cover_m]);
            a.uncollided(m);
        }
        if self.front
            && let Some(seal) = RadialShaftSeal::for_shaft(od_b / MM, rng)
        {
            let seal = a.part(seal.build(rng));
            let m = a.place(seal, along(Vec3::new(0.0, self.wheel_y, face + self.cover_t), Vec3::NEG_Z), &[cover_m]);
            a.uncollided(m);
        }
        let frames = self.closure_frames();
        let (_, _, wod, _) = self.worm_bearing;
        self.closures.close(&mut a, rng, &self.fasteners, frames[0], wod, wd, false, &[worm_bearings[0], worm_m]);
        self.closures.close(&mut a, rng, &self.fasteners, frames[1], wod, wd, true, &[worm_bearings[1], worm_m]);
        self.closures.close(&mut a, rng, &self.fasteners, frames[2], ood, od_b, self.back, &[back_bearing, shaft_m]);
        for (k, part) in [plug.build(rng), glass.build(rng), breather.build(rng)].into_iter().enumerate() {
            let p = a.part(part);
            let m = a.place(p, fittings[k].0, &[base]);
            a.uncollided(m);
        }
        a
    }

    fn cover(&self) -> Part {
        let (od_b, _, ood, ob) = self.out_bearing;
        let (_, _, r) = self.cover_radii();
        let bore = if self.front { RadialShaftSeal::housing_bore(od_b / MM).map_or(0.5 * od_b + 0.5 * MM, |bore| 0.5 * bore) } else { 0.0 };
        let holes = self
            .cover_holes()
            .into_iter()
            .map(|at| PlateHole { at, kind: HoleKind::Through { r: 0.5 * self.cover_bolt.clearance_hole(Fit::Medium) }, from_top: false })
            .collect();
        let plate = Plate {
            outline: circle(r, segments_for(r).max(96)),
            thickness: self.cover_t,
            chamfer: 1.0 * MM,
            recess: Some((0.5 * ood + 0.02 * MM, ob)),
            spigot: None,
            bore,
            holes,
        };
        let mut part = Part::new("worm_gear_cover", format!("worm gear housing side cover Ø{:.0}, {}", 2.0 * r / MM, self.finish.name));
        let cast = part.material(self.finish.cast.clone());
        let machined = part.material(self.finish.machined.clone());
        let shape = plate.shape(segments_for(r).max(96));
        let t = self.cover_t;
        let (sides, faces) = molded::split(&shape, |c| c.y > t - 0.2 * MM || Vec2::new(c.x, c.z).length() < 0.5 * ood + 0.2 * MM);
        part.add(cast, &sides);
        part.add(machined, &faces);
        part.hull(hull::cylinder(r, 0.0, t));
        part
    }
}
