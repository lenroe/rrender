use std::f32::consts::PI;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use super::{casting, end_effector, fastener_kit, floor_cable, mid_name, place_split, robot_flange};
use crate::assemblies::fasteners::along;
use crate::assembly::Assembly;
use crate::cabling::{Cable, Lay};
use crate::families::robotics::{ActuatorFinish, ActuatorStyle, Iso9409, JointActuator};
use crate::hole::{Block, Bore, Feature};
use crate::mesh::{revolve, segments_for, tube};
use crate::metric::{MM, Metric};
use crate::sdf::Sdf;
use crate::{Joint, Part, finish, hull, metric};

struct Module {
    spec: JointActuator,
    part: Part,
    at: Affine3A,
}

impl Module {
    fn spec(diameter: f32, finish: ActuatorFinish, rng: &mut Rng) -> (JointActuator, Part) {
        let mut spec = JointActuator::of_diameter(diameter, rng);
        spec.style = ActuatorStyle::Inline;
        spec.length = diameter * rng.range(&(0.85..1.05));
        spec.led = None;
        spec.finish = finish;
        spec.output_holes = 8;
        let part = spec.build(rng);
        (spec, part)
    }

    fn r(&self) -> f32 {
        0.5 * self.spec.diameter
    }

    fn point(&self, y: f32) -> Vec3 {
        self.at.transform_point3(Vec3::new(0.0, y, 0.0))
    }

    fn output(&self) -> Vec3 {
        self.point(self.spec.length)
    }

    fn envelope(&self) -> Sdf {
        Sdf::cylinder(
            self.point(-self.spec.rear_extent() - 1.0 * MM),
            self.point(self.spec.length - self.spec.output_proud() + 0.5 * MM),
            self.r() + 0.4 * MM,
        )
    }

    fn socket(&self, wall: f32) -> Sdf {
        Sdf::cylinder(self.point(0.15 * self.spec.length), self.point(0.72 * self.spec.length), self.r() + wall)
    }
}

fn end_cap(m: &JointActuator, wall: f32, paint: Material, light: Option<(Vec3, bool)>) -> Part {
    let r = 0.5 * m.diameter;
    let outer = r + wall;
    let y0 = -m.rear_extent() - 4.0 * MM;
    let top = 0.15 * m.length - 0.3 * MM;
    let t = 2.5 * MM;
    let f = 0.25 * outer;
    let n = segments_for(outer).max(64);
    let mut part =
        Part::new("cobot_end_cap", format!("Cobot end cap Ø{:.0}{}", 2.0 * outer / MM, if light.is_some() { ", light ring" } else { "" }));
    let slot = part.material(paint);
    let profile = crate::mesh::rounded(
        &[
            Vec2::new(0.0, y0 - 0.06 * outer),
            Vec2::new(0.6 * outer, y0 - 0.04 * outer),
            Vec2::new(outer, y0 + 0.02 * outer),
            Vec2::new(outer, top),
            Vec2::new(r + 0.4 * MM, top),
            Vec2::new(r + 0.4 * MM, y0 + t),
            Vec2::new(0.0, y0 + t),
        ],
        &[
            crate::mesh::Corner::Sharp,
            crate::mesh::Corner::Sharp,
            crate::mesh::Corner::Fillet(f),
            crate::mesh::Corner::Chamfer(0.5 * MM),
            crate::mesh::Corner::Sharp,
            crate::mesh::Corner::Sharp,
            crate::mesh::Corner::Sharp,
        ],
        false,
    );
    part.add(slot, &revolve(&profile, n));
    if let Some((color, lit)) = light {
        let ring = if lit {
            Material { emission: color, emission_strength: 3.0, ..Material::plastic(Vec3::splat(0.85), 0.3) }
        } else {
            Material::plastic(Vec3::new(0.85, 0.86, 0.88), 0.25).clearcoat(0.6, 0.1)
        };
        let led = part.material(ring);
        let band = (0.1 * r).clamp(2.0 * MM, 5.0 * MM);
        part.add(led, &tube(outer - 1.0 * MM, outer + 0.3 * MM, top - band - 1.0 * MM, top - 1.0 * MM, 0.2 * MM, n));
    }
    part.hull(hull::cylinder(outer, y0 - 0.06 * outer, top));
    part
}

pub fn cobot(rng: &mut Rng) -> Assembly {
    let s = rng.range(&(0.55..0.88));
    let (link_name, link_color) = *rng.choose(&[
        ("white", Vec3::new(0.82, 0.82, 0.8)),
        ("white", Vec3::new(0.86, 0.85, 0.82)),
        ("light gray", Vec3::new(0.55, 0.57, 0.58)),
        ("dark gray", Vec3::new(0.12, 0.13, 0.14)),
        ("silver", Vec3::new(0.62, 0.63, 0.64)),
    ]);
    let link_paint = finish::paint(rng, link_color);
    let cap_color = *rng.choose(&[
        Vec3::new(0.05, 0.25, 0.55),
        Vec3::new(0.12, 0.35, 0.65),
        Vec3::new(0.03, 0.03, 0.03),
        Vec3::new(0.3, 0.32, 0.33),
        Vec3::new(0.75, 0.3, 0.05),
        link_color,
    ]);
    let cap_paint = finish::molded(rng, cap_color);
    let light = rng.chance(0.45).then(|| (*rng.choose(&[Vec3::new(0.2, 0.5, 1.0), Vec3::new(0.2, 1.0, 0.35), Vec3::ONE]), rng.chance(0.6)));
    let finish = rng.weighted(&[(ActuatorFinish::Natural, 1.0), (ActuatorFinish::Black, 1.0), (ActuatorFinish::Painted(link_color), 2.0)]);
    let d_big = (0.125 * s).max(0.072);
    let d_mid = (0.105 * s).max(0.064);
    let d_small = (0.082 * s).max(0.056);
    let diameters = [d_big, d_big, d_mid, d_small, d_small, d_small];
    let built: Vec<(JointActuator, Part)> = diameters.iter().map(|&d| Module::spec(d, finish, rng)).collect();
    let wall = |m: &JointActuator| (0.07 * m.diameter).max(3.5 * MM);
    let t_a = (0.06 * s).clamp(6.0 * MM, 12.0 * MM);
    let a2 = 0.4 * s;
    let a3 = 0.37 * s;
    let cell = (0.0035 * s).clamp(1.2 * MM, 2.2 * MM);
    let fillet = 0.012 * s;

    let plate_t = (0.025 * s).max(12.0 * MM);
    let (m1s, m1p) = built[0].clone();
    let rs1 = 0.5 * m1s.diameter + wall(&m1s);
    let rf = rs1 + 0.03 * s + 10.0 * MM;
    let tf = (0.02 * s).max(8.0 * MM);
    let y_a1 = plate_t + tf + m1s.rear_extent() + 5.0 * MM;
    let m1 = Module { spec: m1s, part: m1p, at: along(Vec3::new(0.0, y_a1, 0.0), Vec3::Y) };
    let anchor = if s > 0.7 { 8.0 } else { 6.0 };
    let anchors: Vec<Vec2> = (0..4).map(|k| Vec2::from_angle(PI / 4.0 + k as f32 * PI / 2.0) * (rf - 1.4 * anchor * MM)).collect();
    let mut base = Sdf::cylinder(Vec3::new(0.0, plate_t, 0.0), Vec3::new(0.0, plate_t + tf, 0.0), rf)
        .smooth_union(Sdf::cylinder(Vec3::new(0.0, plate_t, 0.0), m1.point(0.72 * m1.spec.length), rs1), 2.0 * fillet);
    let am = Metric::of(anchor);
    let (cb_d, cb_t) = am.counterbore();
    for p in &anchors {
        let c = Vec3::new(p.x, 0.0, -p.y);
        base = base
            - Sdf::cylinder(c + Vec3::Y * (plate_t - MM), c + Vec3::Y * (plate_t + tf + MM), 0.5 * am.clearance_hole(metric::Fit::Medium));
        base = base - Sdf::cylinder(c + Vec3::Y * (plate_t + tf - cb_t), c + Vec3::Y * (plate_t + tf + 3.0 * MM), 0.5 * cb_d + 0.5 * MM);
    }
    base = base - m1.envelope();
    let base = casting("cobot_base", format!("Cobot base, cast, {link_name}"), &base, cell, link_paint.clone(), 2);

    let (m2s, m2p) = built[1].clone();
    let rs2 = 0.5 * m2s.diameter + wall(&m2s);
    let y1o = m1.output().y;
    let h2 = y1o + t_a + 0.75 * rs2;
    let z2r = -0.435 * m2s.length;
    let m2 = Module { spec: m2s, part: m2p, at: along(Vec3::new(0.0, h2, z2r), Vec3::Z) };
    let ro = |m: &Module| 0.5 * m.spec.output_diameter() + 2.0 * MM;
    let shoulder = Sdf::cylinder(Vec3::new(0.0, y1o + 0.2 * MM, 0.0), Vec3::new(0.0, y1o + t_a, 0.0), ro(&m1))
        .smooth_union(Sdf::cylinder(Vec3::new(0.0, y1o + 0.5 * t_a, 0.0), Vec3::new(0.0, h2, 0.0), 0.8 * rs2), 2.0 * fillet)
        .smooth_union(m2.socket(wall(&m2.spec)), 2.0 * fillet)
        - m2.envelope();
    let shoulder = casting("cobot_shoulder", format!("Cobot shoulder, cast, {link_name}"), &shoulder, cell, link_paint.clone(), 2);

    let (m3s, m3p) = built[2].clone();
    let rs3 = 0.5 * m3s.diameter + wall(&m3s);
    let z2o = m2.output().z;
    let r_tube = (0.36 * m2.spec.diameter).max(0.025);
    let z_t = z2o + t_a + 0.6 * rs3.max(r_tube);
    let h3 = h2 + a2;
    let m3 = Module { spec: m3s, part: m3p, at: along(Vec3::new(0.0, h3, z_t + 0.435 * m3s.length), Vec3::NEG_Z) };
    let upper = Sdf::cylinder(Vec3::new(0.0, h2, z2o + 0.2 * MM), Vec3::new(0.0, h2, z_t + 0.6 * r_tube), ro(&m2).max(1.1 * r_tube))
        .smooth_union(Sdf::capsule(Vec3::new(0.0, h2, z_t), Vec3::new(0.0, h3, z_t), r_tube), 3.0 * fillet)
        .smooth_union(m3.socket(wall(&m3.spec)), 2.0 * fillet)
        - m3.envelope();
    let upper = casting("cobot_upper_arm", format!("Cobot upper arm, cast tube, {link_name}"), &upper, cell, link_paint.clone(), 3);

    let (m4s, m4p) = built[3].clone();
    let rs4 = 0.5 * m4s.diameter + wall(&m4s);
    let z3o = m3.output().z;
    let r_f = (0.36 * m3.spec.diameter).max(0.022);
    let z_f = z3o - t_a - 0.6 * rs4.max(r_f);
    let m4 = Module { spec: m4s, part: m4p, at: along(Vec3::new(a3, h3, z_f + 0.435 * m4s.length), Vec3::NEG_Z) };
    let fore = Sdf::cylinder(Vec3::new(0.0, h3, z3o - 0.2 * MM), Vec3::new(0.0, h3, z_f - 0.6 * r_f), ro(&m3).max(1.1 * r_f))
        .smooth_union(Sdf::capsule(Vec3::new(0.0, h3, z_f), Vec3::new(a3, h3, z_f), r_f), 3.0 * fillet)
        .smooth_union(m4.socket(wall(&m4.spec)), 2.0 * fillet)
        - m4.envelope();
    let fore = casting("cobot_forearm", format!("Cobot forearm, cast tube, {link_name}"), &fore, cell, link_paint.clone(), 3);

    let (m5s, m5p) = built[4].clone();
    let rs5 = 0.5 * m5s.diameter + wall(&m5s);
    let z4o = m4.output().z;
    let z5 = z4o - t_a - 0.75 * rs5;
    let m5 = Module { spec: m5s, part: m5p, at: along(Vec3::new(a3, h3 - 0.435 * m5s.length, z5), Vec3::Y) };
    let w1 = Sdf::cylinder(Vec3::new(a3, h3, z4o - 0.2 * MM), Vec3::new(a3, h3, z5), ro(&m4).max(0.8 * rs5))
        .smooth_union(m5.socket(wall(&m5.spec)), 2.0 * fillet)
        - m5.envelope();
    let w1 = casting("cobot_wrist_1", format!("Cobot wrist 1, cast, {link_name}"), &w1, cell, link_paint.clone(), 2);

    let (m6s, m6p) = built[5].clone();
    let rs6 = 0.5 * m6s.diameter + wall(&m6s);
    let y5o = m5.output().y;
    let y6 = y5o + t_a + 0.75 * rs6;
    let m6 = Module { spec: m6s, part: m6p, at: along(Vec3::new(a3 - 0.435 * m6s.length, y6, z5), Vec3::X) };
    let w2 = Sdf::cylinder(Vec3::new(a3, y5o + 0.2 * MM, z5), Vec3::new(a3, y6, z5), ro(&m5).max(0.8 * rs6))
        .smooth_union(m6.socket(wall(&m6.spec)), 2.0 * fillet)
        - m6.envelope();
    let w2 = casting("cobot_wrist_2", format!("Cobot wrist 2, cast, {link_name}"), &w2, cell, link_paint.clone(), 2);

    let iso = if s > 0.68 { Iso9409::of(50.0) } else { Iso9409::of(40.0) };
    let t_fl = (0.012 * s).max(6.0 * MM) + 4.0 * MM;
    let x6o = m6.output().x;
    let flange_at = along(Vec3::new(x6o + t_fl, y6, z5), Vec3::X);
    let flange = robot_flange(iso, 0.5 * m6.spec.output_diameter(), t_fl, finish::aluminium(rng, finish::Grain::U), "Cobot");

    let mut a = Assembly::new("cobot", format!("Collaborative robot, {:.0} mm reach, {link_name}", (a2 + a3 + 0.15 * s) / MM));
    let l1 = a.joint("shoulder", Joint::revolute("j1", 0, 0, Vec3::Y, Vec3::ZERO, -PI..PI).spread(0.6).held());
    let l2 = a.joint("upper_arm", Joint::revolute("j2", l1, 0, Vec3::Z, Vec3::new(0.0, h2, 0.0), -PI..PI).spread(0.3).held());
    let l3 = a.joint("forearm", Joint::revolute("j3", l2, 0, Vec3::Z, Vec3::new(0.0, h3, 0.0), -2.8..2.8).spread(0.35).held());
    let l4 = a.joint("wrist_1", Joint::revolute("j4", l3, 0, Vec3::Z, Vec3::new(a3, h3, 0.0), -PI..PI).spread(0.5).held());
    let l5 = a.joint("wrist_2", Joint::revolute("j5", l4, 0, Vec3::Y, Vec3::new(a3, h3, z5), -PI..PI).spread(0.6).held());
    let l6 = a.joint("wrist_3", Joint::revolute("j6", l5, 0, Vec3::X, Vec3::new(a3, y6, z5), -PI..PI).spread(1.0).held());
    let kit = fastener_kit(rng);

    let plate_half = rf + 0.02 * s + 15.0 * MM;
    let mut plate = Part::new(
        "robot_mounting_plate",
        format!("Robot mounting plate {:.0}×{:.0}×{:.0}, aluminium", 2.0 * plate_half / MM, 2.0 * plate_half / MM, plate_t / MM),
    );
    let alu = plate.material(finish::aluminium(rng, finish::Grain::V));
    let mut block = Block::new(Vec3::new(2.0 * plate_half, plate_t, 2.0 * plate_half), 1.0 * MM);
    let tap = Bore::tapped(anchor * MM, am.pitch * MM, 0.9 * plate_t);
    for p in &anchors {
        block.add(2, Feature::bore(&tap, Vec2::new(p.x, p.y), 24));
    }
    plate.add(alu, &block.shape().transformed(Affine3A::from_translation(Vec3::new(0.0, 0.5 * plate_t, 0.0))));
    plate.hull(hull::cuboid(Vec3::new(-plate_half, 0.0, -plate_half), Vec3::new(plate_half, plate_t, plate_half)));
    let plate_p = a.part(plate);
    let plate_m = a.place(plate_p, Affine3A::IDENTITY, &[]);
    let base_p = a.part(base);
    let base_m = a.place(base_p, Affine3A::IDENTITY, &[plate_m]);
    let seat = tf - cb_t;
    let seats: Vec<Vec3> = anchors.iter().map(|p| Vec3::new(p.x, plate_t + seat, -p.y)).collect();
    kit.tapped(&mut a, rng, am, seat, 0.9 * plate_t, false).place_all(&mut a, 0, &seats, Vec3::NEG_Y, &[base_m]);
    let d = 2.0 * (0.0045 * s / 0.7).clamp(3.5 * MM, 5.0 * MM);
    let cable = Cable { name: format!("Cobot base cable PUR, Ø{:.1} mm", d / MM), diameter: d, min_bend: 7.5 * d, ..Cable::servo(rng) };
    let cable = Cable { color: *rng.choose(&[Vec3::splat(0.03), Vec3::new(0.3, 0.31, 0.32), Vec3::new(0.06, 0.18, 0.32)]), ..cable };
    let gland_at = along(Vec3::new(-rs1 + 1.0 * MM, plate_t + 0.5 * tf + 0.3 * (y_a1 - plate_t), 0.0), Vec3::NEG_X);
    let lay = Lay::sample(Vec3::NEG_Y, rng);
    floor_cable(&mut a, gland_at, &cable, (plate_t, plate_half), &[base_m], &lay, rng);

    let modules = [&m1, &m2, &m3, &m4, &m5, &m6];
    let links = [0, l1, l2, l3, l4, l5, l6];
    let castings = [shoulder, upper, fore, w1, w2];
    let mut holder = base_m;
    let mut castings = castings.into_iter();
    for (k, m) in modules.iter().enumerate() {
        let (h, o) = place_split(&mut a, &m.part, m.at, links[k], links[k + 1], &[holder]);
        if k > 0 {
            let cap = a.part(end_cap(&m.spec, wall(&m.spec), cap_paint.clone(), light));
            a.place_on(links[k], cap, m.at, &[h]);
        }
        holder = match castings.next() {
            Some(c) => {
                let p = a.part(c);
                a.place_on(links[k + 1], p, Affine3A::IDENTITY, &[o])
            }
            None => {
                let fp = a.part(flange.clone());
                let f = a.place_on(links[k + 1], fp, flange_at, &[o]);
                a.collide_box(f);
                f
            }
        };
    }
    let tool = end_effector(rng, iso, true);
    a.name = format!("{}, {}", a.name, mid_name(&tool.name));
    a.insert(tool, flange_at, l6, &[holder]);
    a
}
