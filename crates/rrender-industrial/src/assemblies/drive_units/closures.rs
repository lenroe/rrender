use std::collections::HashMap;
use std::f32::consts::{FRAC_PI_2, FRAC_PI_4, PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;

use crate::assemblies::fasteners::Fasteners;
use crate::assembly::Assembly;
use crate::families::drives::{CapStyle, HoleKind, Plate, PlateHole, ShaftEndCap};
use crate::families::housings::CastFinish;
use crate::families::molded;
use crate::families::seals::RadialShaftSeal;
use crate::mesh::{circle, segments_for};
use crate::metric::{Fit, MM, Metric};
use crate::{Part, hull};

pub(super) struct Closures {
    pub bolt: &'static Metric,
    pub thickness: f32,
    pub spigot: f32,
    pub press_in: bool,
    pub collar: bool,
    pub finish: CastFinish,
    seals: HashMap<u32, Option<(f32, usize)>>,
}

impl Closures {
    pub fn new(bolt: &'static Metric, finish: CastFinish, rng: &mut Rng) -> Self {
        Self {
            bolt,
            thickness: rng.range(&(9.0..13.0)).round() * MM,
            spigot: rng.range(&(3.0..6.0)).round() * MM,
            press_in: rng.chance(0.75),
            collar: rng.chance(0.4),
            finish,
            seals: HashMap::new(),
        }
    }

    pub fn radii(&self, od: f32) -> (f32, f32, f32) {
        let d = self.bolt.d * MM;
        let bc = 0.5 * od + 0.9 * d + 2.5 * MM;
        let r = bc + 1.1 * d + 2.0 * MM;
        (bc, r, r + 2.0 * MM)
    }

    pub fn holes(&self, od: f32) -> Vec<Vec2> {
        let (bc, _, _) = self.radii(od);
        if od < 75.0 * MM {
            (0..3).map(|i| Vec2::from_angle(FRAC_PI_2 + TAU / 3.0 * i as f32) * bc).collect()
        } else {
            (0..4).map(|i| Vec2::from_angle(FRAC_PI_4 + FRAC_PI_2 * i as f32) * bc).collect()
        }
    }

    pub fn bolted(&self, out: bool) -> bool {
        out || !self.press_in
    }

    fn tap_depth(&self) -> f32 {
        1.8 * self.bolt.d * MM
    }

    pub fn tapped(&self, frame: Affine3A, od: f32) -> Vec<crate::sdf::Sdf> {
        let depth = self.tap_depth();
        let axis = frame.transform_vector3(Vec3::Y);
        self.holes(od)
            .into_iter()
            .map(|p| {
                let at = frame.transform_point3(Vec3::new(p.x, 0.0, -p.y));
                crate::sdf::Sdf::cylinder(at - axis * depth, at + axis * MM, 0.5 * self.bolt.tap_drill())
            })
            .collect()
    }

    fn cap(&self, od: f32, bore: f32, name: &str) -> Part {
        let (_, r_cap, _) = self.radii(od);
        let t = self.thickness;
        let holes: Vec<PlateHole> = self
            .holes(od)
            .into_iter()
            .map(|at| PlateHole { at, kind: HoleKind::Through { r: 0.5 * self.bolt.clearance_hole(Fit::Medium) }, from_top: true })
            .collect();
        let plate = Plate {
            outline: circle(r_cap, segments_for(r_cap).max(64)),
            thickness: t,
            chamfer: 1.0 * MM,
            recess: None,
            spigot: Some((0.5 * od - 0.05 * MM, self.spigot)),
            bore,
            holes,
        };
        let mut part = Part::new("bearing_cover", format!("bearing cover {name} for {:.0} mm bearing, {}", od / MM, self.finish.name));
        let cast = part.material(self.finish.cast.clone());
        let machined = part.material(self.finish.machined.clone());
        let shape = plate.shape(segments_for(r_cap).max(64));
        let (sides, faces) = molded::split(&shape, |c| c.y < 0.2 * MM || Vec2::new(c.x, c.z).length() < 0.5 * od + 0.1 * MM);
        part.add(cast, &sides);
        part.add(machined, &faces);
        part.hull(hull::cylinder(r_cap, 0.0, t));
        part
    }

    #[allow(clippy::too_many_arguments)]
    pub fn close(
        &mut self,
        a: &mut Assembly,
        rng: &mut Rng,
        fasteners: &Fasteners,
        frame: Affine3A,
        od: f32,
        shaft: f32,
        out: bool,
        after: &[usize],
    ) -> usize {
        if !self.bolted(out) {
            let part = a.part_keyed(format!("cup {:.0}", od / MM), || {
                let mut spec = ShaftEndCap::new(CapStyle::PressIn { collar: self.collar }, od / MM, rng);
                spec.height = (self.spigot / MM - 0.8).max(2.0);
                spec.build(rng)
            });
            let m = a.place(part, frame, after);
            a.uncollided(m);
            return m;
        }
        let key = (shaft / MM).round() as u32;
        let seal = if out {
            *self
                .seals
                .entry(key)
                .or_insert_with(|| RadialShaftSeal::for_shaft(shaft / MM, rng).map(|s| (0.5 * s.dimensions().1, a.part(s.build(rng)))))
        } else {
            None
        };
        let bore = match (out, seal) {
            (true, Some((r, _))) => r,
            (true, None) => 0.5 * shaft + 0.5 * MM,
            _ => 0.0,
        };
        let seal = seal.map(|s| s.1);
        let name = if !out {
            "closed"
        } else if seal.is_some() {
            "with seal bore"
        } else {
            "with bore"
        };
        let cap = self.cap(od, bore, name);
        let cap = a.part(cap);
        let cap_m = a.place(cap, frame, after);
        let screws = fasteners.tapped(a, rng, self.bolt, self.thickness, self.tap_depth(), false);
        let into = -frame.transform_vector3(Vec3::Y);
        for p in self.holes(od) {
            screws.place(a, 0, frame.transform_point3(Vec3::new(p.x, self.thickness, -p.y)), into, &[cap_m]);
        }

        if let Some(seal) = seal {
            let m = a.place(seal, frame * Affine3A::from_translation(Vec3::Y * self.thickness) * Affine3A::from_rotation_x(PI), &[cap_m]);
            a.uncollided(m);
        }
        cap_m
    }
}
