use std::f32::consts::FRAC_PI_2;

use glam::{Affine3A, Mat3, Vec3};
use rrender_model::Rng;

use super::tap_depth;
use crate::assemblies::fasteners::{self, Fasteners, length_in, screw_at};
use crate::assembly::Assembly;
use crate::cabling::{Cable, CableExit};
use crate::families::electrical::{CircularConnector, ProximitySensor};
use crate::families::housings::Machining;
use crate::families::motion::{CarriagePlate, Finish, FlagStyle, SensorBracket, SwitchFlag};
use crate::metric::{MM, Metric, half_mm};
use crate::{Part, hull};

pub(super) struct Switches {
    flag: SwitchFlag,
    flag_at: Affine3A,
    sensor: Part,
    spec: ProximitySensor,
    bracket: SensorBracket,
    at: [(Affine3A, Affine3A); 2],
    pub reach: f32,
}

impl Switches {
    pub(super) fn plan(rng: &mut Rng, plate: &mut CarriagePlate, plate_y: f32, base_t: f32, stroke: f32) -> Option<Self> {
        let d = *rng.choose(&[8.0f32, 12.0]);
        let mut bracket = SensorBracket::for_thread(d * MM, rng);
        bracket.clamp = false;
        bracket.sensor_slot = 0.0;
        bracket.thickness = bracket.thickness.max(2.0 * MM);
        let t_b = bracket.thickness;
        let (sensor, spec, gap) = (0..8).find_map(|_| {
            let spec = ProximitySensor::metric(d as u32, rng);
            let mut part = spec.build(rng);
            for j in &mut part.articulation.joints {
                j.limits = -1e-3..1e-3;
            }
            let extent = |link: usize| {
                part.pieces
                    .iter()
                    .filter(|p| p.link == link)
                    .flat_map(|p| p.mesh.positions.iter())
                    .fold((f32::MAX, f32::MIN), |(lo, hi), v| (lo.min(v.y), hi.max(v.y)))
            };
            let (front, rear) = (extent(1), extent(2));
            let gap = (rear.1, front.0);
            (gap.1 - gap.0 > t_b + 0.6 * MM).then_some((part, spec, gap))
        })?;
        let face = sensor.bounds().max.y;
        plate.flag_holes = true;
        plate.grid = None;
        let (carriage_screws, _) = plate.carriage_screws();
        let outmost = carriage_screws.iter().map(|p| p.x).fold(0.0, f32::max);
        plate.width = plate.width.max(2.0 * (outmost + 20.0 * MM));

        let (w, t, l) = (plate.width, plate.thickness, plate.length);
        let axis_h = (0.75 * d * MM + 4.0 * MM).max(0.45 * (plate_y - base_t));
        bracket.axis_height = half_mm(axis_h);
        let screw = Metric::of(4.0);
        let e = (0.6 * screw.d * MM + 2.5 * MM).min(0.5 * t - 0.3 * MM).max(2.8 * MM);
        let top = plate_y + 0.5 * t + e;
        let bottom = base_t + bracket.axis_height - 0.5 * d * MM - 3.0 * MM;
        let hang = half_mm(top - bottom);
        let t_f = *rng.choose(&[2.0, 3.0]) * MM;
        let flag = SwitchFlag {
            style: FlagStyle::Target,
            length: 0.5 * l + 3.2 * screw.d * MM,
            height: t_f,
            thickness: t_f,
            foot: hang,
            screw: screw.d * MM,
            slot: 0.0,
            hole_x: -0.5 * hang + e,
            finish: if rng.chance(0.6) { Finish::ZincPlated } else { Finish::Steel },
        };
        let x_edge = 0.5 * w;
        let flag_at = Affine3A::from_mat3_translation(
            Mat3::from_cols(Vec3::NEG_Y, Vec3::X, Vec3::Z),
            Vec3::new(x_edge, plate_y + 0.5 * t - flag.hole_x, 0.0),
        );
        let x_face = x_edge + t_f + 3.0 * MM;
        let x0 = x_face + face;
        let y = base_t + bracket.axis_height;
        let x_u = x0 - 0.5 * (gap.0 + gap.1) - 0.5 * t_b;
        let z = 0.5 * stroke + 0.5 * flag.length - 5.0 * MM;
        let at = [-z, z].map(|z| {
            (
                Affine3A::from_translation(Vec3::new(x0, y, z)) * Affine3A::from_rotation_z(FRAC_PI_2),
                Affine3A::from_translation(Vec3::new(x_u, base_t, z)),
            )
        });
        Some(Self { reach: x_u + bracket.foot, flag, flag_at, sensor, spec, bracket, at })
    }

    pub(super) fn base_holes(&self, base_t: f32, base_z: f32) -> Vec<Machining> {
        let (screws, size) = self.bracket.screws();
        self.at
            .iter()
            .flat_map(|(_, b)| screws.iter().map(move |p| b.transform_point3(*p)))
            .map(|p| Machining::Tapped { at: glam::Vec2::new(p.x, p.z - base_z), size, depth: tap_depth(size, base_t) })
            .collect()
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn place(
        self,
        a: &mut Assembly,
        rng: &mut Rng,
        f: &Fasteners,
        base: usize,
        base_t: f32,
        slide: usize,
        plate: usize,
        shift: f32,
    ) -> Vec<(CableExit, usize, Cable)> {
        let bracket_part = a.part(self.bracket.build(rng));
        let sensor_part = a.part(self.sensor);
        let (cordset, cable) = match (self.spec.cable_exit(), self.spec.receptacle()) {
            (Some(exit), _) => (None, Cable { diameter: exit.diameter, min_bend: 5.0 * exit.diameter, ..Cable::cordset(rng) }),
            (None, Some(r)) => {
                let spec = CircularConnector::mating(&r, rng);
                let cable = spec.cable(rng);
                (Some((spec, a.part(spec.build(rng)), r)), cable)
            }
            (None, None) => unreachable!("a sensor has a cable or a connector"),
        };
        let mut cables = Vec::new();
        let (screws, size) = self.bracket.screws();
        let t_b = self.bracket.thickness;
        let screw = f.cap_screw(a, rng, size, length_in(size, t_b, tap_depth(size, base_t)));
        for (sensor_at, bracket_at) in self.at {
            let b = a.place(bracket_part, bracket_at, &[base]);
            for p in &screws {
                let w = bracket_at.transform_point3(*p);
                fasteners::place(a, 0, screw, screw_at(Vec3::new(w.x, base_t + t_b, w.z), Vec3::NEG_Y), &[b]);
            }
            let m = a.place(sensor_part, sensor_at, &[b]);
            match &cordset {
                Some((spec, part, r)) => {
                    let toward = *rng.choose(&[Vec3::NEG_Y, Vec3::NEG_Y, Vec3::Z, Vec3::NEG_Z]);
                    let (c, exit) = crate::assemblies::screw_on(a, (spec, *part), &r.placed(sensor_at), toward, None, &[m], rng);
                    cables.push((exit, c, cable.clone()));
                }
                None => cables.push((self.spec.cable_exit().expect("a cable").placed(sensor_at), m, cable.clone())),
            }
        }
        let at = Affine3A::from_translation(Vec3::Z * shift) * self.flag_at;
        let fp = a.part(self.flag.build(rng));
        let fm = a.place_on(slide, fp, at, &[plate]);
        let (foot, length, t) = (self.flag.foot, self.flag.length, self.flag.thickness);
        a.collide(
            fm,
            vec![hull::transformed(&hull::cuboid(Vec3::new(-0.5 * foot, 0.0, -0.5 * length), Vec3::new(0.5 * foot, t, 0.5 * length)), at)],
        );
        let (holes, size) = self.flag.screws();
        let screw = f.cap_screw(a, rng, size, length_in(size, self.flag.thickness, 6.0 * MM));
        for h in holes {
            fasteners::place(
                a,
                slide,
                screw,
                screw_at(at.transform_point3(h + Vec3::Y * self.flag.thickness), at.transform_vector3(Vec3::NEG_Y)),
                &[fm],
            );
        }
        cables
    }
}
