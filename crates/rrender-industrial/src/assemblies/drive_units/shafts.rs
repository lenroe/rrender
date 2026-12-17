use std::f32::consts::PI;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;

use super::{Pad, base_plate, bolt_for, kit, place_keys, set_screws};
use crate::assemblies::fasteners::Fasteners;
use crate::assembly::{Assembly, Dressing};
use crate::cabling::Cable;
use crate::cabling::kinds::{V_BELTS, belt_loop};
use crate::families::bearings::{MountedHousing, MountedUnit};
use crate::families::drives::{ConveyorDrum, DrumAxle, HoleKind, Plate, PlateHole};
use crate::families::transmission::{
    CollarStyle, HubBore, LockingAssembly, POLY_V, PolyVPulley, SetScrewSeat, Shaft, ShaftCollar, V_GROOVES, VBeltPulley,
};
use crate::finish;
use crate::hull::Hull;
use crate::mesh::{along, rounded_rect};
use crate::metric::{MM, Metric, round_mm};
use crate::{Joint, Part, hull};

fn place_pillow_block(a: &mut Assembly, unit: &MountedUnit, part: usize, at: Vec3, after: &[usize]) -> usize {
    let (h1, len, width) = unit.pillow_base().expect("a pillow block");
    let (axis, top) = (unit.center().y, a.parts[part].bounds().max.y);
    let shaft = 0.5 * unit.shaft * MM;
    let m = a.place(part, Affine3A::from_translation(at), after);
    let hulls: Vec<Hull> = vec![
        hull::cuboid(at + Vec3::new(-0.5 * len, 0.0, -0.5 * width), at + Vec3::new(0.5 * len, h1, 0.5 * width)),
        hull::cuboid(at + Vec3::new(-0.2 * len, axis + shaft + 3.0 * MM, -0.4 * width), at + Vec3::new(0.2 * len, top, 0.4 * width)),
    ];
    a.collide(m, hulls);
    m
}

enum Pulleys {
    V(VBeltPulley, VBeltPulley),
    PolyV(PolyVPulley, PolyVPulley),
}

impl Pulleys {
    fn dims(&self, i: usize) -> (f32, (f32, f32), f32) {
        match self {
            Pulleys::V(a, b) => {
                let p = if i == 0 { a } else { b };
                (p.width(), p.hub_span(), 0.5 * p.outer_diameter())
            }
            Pulleys::PolyV(a, b) => {
                let p = if i == 0 { a } else { b };
                (p.width(), p.hub_span(), 0.5 * p.outer_diameter())
            }
        }
    }

    fn set_screw_seats(&self, i: usize) -> Vec<SetScrewSeat> {
        match self {
            Pulleys::V(a, b) => if i == 0 { a } else { b }.set_screw_seats(),
            Pulleys::PolyV(a, b) => if i == 0 { a } else { b }.set_screw_seats(),
        }
    }

    fn build(&self, i: usize, rng: &mut Rng) -> Part {
        match self {
            Pulleys::V(a, b) => if i == 0 { a } else { b }.build(rng),
            Pulleys::PolyV(a, b) => if i == 0 { a } else { b }.build(rng),
        }
    }
}

fn keyed(body: &mut crate::families::transmission::PulleyBody, d: f32) {
    body.bore = HubBore::keyed(d);
    body.hub_diameter = body.hub_diameter.max(1.8 * d);
    body.set_screws = vec![0.0];
}

pub fn belt_drive(rng: &mut Rng) -> Assembly {
    let shafts = [*rng.choose(&[20.0f32, 25.0, 25.0, 30.0]), 0.0];
    let d1 = shafts[0];
    let d2 = *rng.choose(&[d1, d1 + 5.0, d1 + 10.0]);
    let ratio = rng.range(&(1.4..2.8));
    let pulleys = if rng.chance(0.65) {
        let groove = &V_GROOVES[rng.weighted(&[(0usize, 3.0), (1, 3.0), (2, 1.0)])];
        let min = (2.0 * (0.9 * d1 + 8.0 + groove.t + 4.0 - groove.c)).max(groove.min);
        let datum = rng.range(&(min..(min + 40.0).min(groove.max))).round();
        let big = (datum * ratio).round().min(groove.max).max(datum + 10.0);
        let grooves = *rng.choose(&[1u32, 2, 2, 3]);
        let mut a = VBeltPulley::new(groove, datum, grooves, rng);
        let mut b = VBeltPulley::new(groove, big, grooves, rng);
        keyed(&mut a.body, d1);
        keyed(&mut b.body, d2);
        Pulleys::V(a, b)
    } else {
        let section = &POLY_V[*rng.choose(&[2usize, 2, 3])];
        let min = (2.0 * (0.9 * d1 + 8.0 + section.depth + 4.0)).max(section.min);
        let dia = rng.range(&(min..(min + 30.0).min(section.max))).round();
        let ribs = *rng.choose(&[6u32, 8, 10, 12]);
        let mut a = PolyVPulley::new(section, dia, ribs, rng);
        let mut b = PolyVPulley::new(section, (dia * ratio).round().min(section.max), ribs, rng);
        keyed(&mut a.body, d1);
        keyed(&mut b.body, d2);
        Pulleys::PolyV(a, b)
    };
    let units = [
        MountedUnit::with_bore(d1, MountedHousing::Pillow, rng).expect("a UC insert"),
        MountedUnit::with_bore(d2, MountedHousing::Pillow, rng).expect("a UC insert"),
    ];
    let (_, len0, _) = units[0].pillow_base().expect("a pillow block");
    let (_, len1, _) = units[1].pillow_base().expect("a pillow block");
    let (r0, r1) = (pulleys.dims(0).2, pulleys.dims(1).2);
    let center =
        round_mm((rng.range(&(1.0..1.8)) * (r0 + r1) * 2.0).max(0.5 * (len0 + len1) + 30.0 * MM).max(r0 + r1 + 25.0 * MM).min(0.5));
    BeltDrive { shafts: [d1 * MM, d2 * MM], pulleys, units, center, fasteners: kit(rng) }.assemble(rng)
}

struct BeltDrive {
    shafts: [f32; 2],
    pulleys: Pulleys,
    units: [MountedUnit; 2],
    center: f32,
    fasteners: Fasteners,
}

impl BeltDrive {
    fn assemble(&mut self, rng: &mut Rng) -> Assembly {
        let (kind_name, belt_name) = match &self.pulleys {
            Pulleys::V(a, b) => (format!("{}×{} {}", a.datum, a.grooves, a.groove.name), format!("{:.0}/{:.0}", a.datum, b.datum)),
            Pulleys::PolyV(a, b) => (format!("{} {}", a.ribs, a.section.name), format!("{:.0}/{:.0}", a.diameter, b.diameter)),
        };
        let mut a = Assembly::new(
            "belt_drive",
            format!(
                "Belt drive {kind_name}, pulleys {belt_name}, shafts Ø{:.0}/Ø{:.0} on UCP pillow blocks, {:.0} mm centers",
                self.shafts[0] / MM,
                self.shafts[1] / MM,
                self.center / MM
            ),
        );
        let heights = [self.units[0].center().y, self.units[1].center().y];
        let reach = self.pulleys.dims(0).2.max(self.pulleys.dims(1).2);
        let axis_y = heights[0].max(heights[1]).max(reach + 12.0 * MM);
        let spacing = (rng.range(&(1.2..2.2))
            * self.units[0].pillow_base().expect("pillow").2.max(self.units[1].pillow_base().expect("pillow").2))
        .max(80.0 * MM);
        let xs = [0.0, self.center];
        let widest = self.units[0].pillow_base().expect("pillow").2.max(self.units[1].pillow_base().expect("pillow").2);
        let half_z = 0.5 * spacing + 0.5 * widest + 15.0 * MM;
        let (x0, x1) = (
            -0.5 * self.units[0].pillow_base().expect("pillow").1 - 20.0 * MM,
            self.center + 0.5 * self.units[1].pillow_base().expect("pillow").1 + 20.0 * MM,
        );
        let (x0, x1) = (x0.min(-reach), x1.max(self.center + reach));
        let mut bolts = Vec::new();
        let mut pads = Vec::new();
        for k in 0..2 {
            let riser = axis_y - heights[k];
            let (_, len, width) = self.units[k].pillow_base().expect("pillow");
            let (slots, w) = self.units[k].bolt_holes();
            let size = bolt_for(w, &[16.0, 12.0, 10.0, 8.0]);
            for s in [-1.0f32, 1.0] {
                let z = s * 0.5 * spacing;
                let at: Vec<(Vec2, &'static Metric)> = slots.iter().map(|p| (Vec2::new(xs[k] + p.x, z + p.z), size)).collect();
                if riser > 0.5 * MM {
                    let half = Vec2::new(0.5 * len + 5.0 * MM, 0.5 * width + 5.0 * MM);
                    pads.push(Pad {
                        min: Vec2::new(xs[k], z) - half,
                        max: Vec2::new(xs[k], z) + half,
                        height: riser + 0.2 * MM,
                        bolts: at,
                    });
                } else {
                    bolts.extend(at);
                }
            }
        }
        let plate = base_plate(rng, Vec2::new(x0, -half_z), Vec2::new(x1, half_z), 12.0 * MM, &bolts, &pads);
        let plate_part = a.part(plate);
        let base = a.place(plate_part, Affine3A::IDENTITY, &[]);

        let ratio = self.pulleys.dims(0).2 / self.pulleys.dims(1).2;
        let input = a.joint("input_shaft", Joint::revolute("input", 0, 0, Vec3::Z, Vec3::new(0.0, axis_y, 0.0), -PI..PI).held());
        let output = a.joint(
            "output_shaft",
            Joint::revolute("output", 0, 0, Vec3::Z, Vec3::new(self.center, axis_y, 0.0), -PI..PI).mimic(0, ratio, 0.0).held(),
        );
        let links = [input, output];
        let z_rim = 0.5 * spacing + 0.5 * widest + 12.0 * MM;
        let mut pulley_members = Vec::new();
        for k in 0..2 {
            let riser = axis_y - heights[k];
            let unit = &self.units[k];
            let (h1, _, width) = unit.pillow_base().expect("pillow");
            let unit_part = a.part(unit.build(rng));
            let mut blocks = Vec::new();
            for s in [-1.0f32, 1.0] {
                let z = s * 0.5 * spacing;
                let block = place_pillow_block(&mut a, unit, unit_part, Vec3::new(xs[k], riser, z), &[base]);
                blocks.push(block);
                let (slots, w) = unit.bolt_holes();
                let size = bolt_for(w, &[16.0, 12.0, 10.0, 8.0]);
                let room = if riser > 0.5 * MM { 1.6 * size.d * MM } else { 12.0 * MM };
                let bolts = Fasteners { hex: true, ..self.fasteners }.tapped(&mut a, rng, size, h1, room, true);
                for p in &slots {
                    bolts.place(&mut a, 0, Vec3::new(xs[k] + p.x, riser + h1, z + p.z), Vec3::NEG_Y, &[block]);
                }
            }
            let d = self.shafts[k];
            let (_, hub, _) = self.pulleys.dims(k);
            let back = -0.5 * spacing - 0.5 * width - 25.0 * MM;
            let front = z_rim + hub.1 + 3.0 * MM;
            let length = round_mm(front - back);
            let key_from = (z_rim + hub.0 - back) / MM + 2.0;
            let key_len = (hub.1 - hub.0) / MM - 4.0;
            let shaft = Shaft::plain(d / MM, length / MM, rng).keyway_on(0, key_from, key_len);
            let frame = Affine3A::from_translation(Vec3::new(xs[k], axis_y, back)) * along(Vec3::ZERO, Vec3::Z);
            let seats = shaft.keyway_seats();
            let shaft_part = a.part(shaft.build(rng));
            let shaft_m = a.place_on(links[k], shaft_part, frame, &blocks);
            a.collide(shaft_m, vec![hull::transformed(&hull::cylinder(0.5 * d, 0.0, length), frame)]);
            let keys = place_keys(&mut a, rng, links[k], (shaft_m, frame), &seats);
            let key_m = keys.last().map_or(shaft_m, |k| k.0);
            let pulley = a.part(self.pulleys.build(k, rng));
            let (_, hub_span, r_out) = self.pulleys.dims(k);
            let pulley_frame = Affine3A::from_translation(Vec3::new(xs[k], axis_y, z_rim)) * along(Vec3::ZERO, Vec3::Z);
            let pm = a.place_on(links[k], pulley, pulley_frame, &[key_m]);
            a.collide(pm, vec![hull::transformed(&hull::cylinder(r_out, hub_span.0, hub_span.1), pulley_frame)]);
            pulley_members.push(pm);
            set_screws(&mut a, rng, &self.fasteners, links[k], pulley_frame, &self.pulleys.set_screw_seats(k), &[pm]);
            if let Some(mut collar) = ShaftCollar::with_bore(d / MM, rng) {
                if let CollarStyle::Set { screw } = &mut collar.style {
                    *screw = true;
                }
                let collar_part = a.part(collar.build(rng));
                let z = -0.5 * spacing + 0.5 * width + 1.0 * MM;
                let m = a.place_on(
                    links[k],
                    collar_part,
                    Affine3A::from_translation(Vec3::new(xs[k], axis_y, z)) * along(Vec3::ZERO, Vec3::Z),
                    &[shaft_m],
                );
                a.uncollided(m);
            }
        }
        let at = |z: f32| Affine3A::from_translation(Vec3::new(0.0, axis_y, z));
        let lay = |belt: &Cable, r0: f32, r1: f32, z: f32, rng: &mut Rng| {
            let inset = belt.belt_inset();
            let path = belt_loop(&[(Vec2::ZERO, r0 - inset), (Vec2::new(self.center, 0.0), r1 - inset)], at(z));
            belt.laid(&path, Vec3::Z, rng)
        };
        match &self.pulleys {
            Pulleys::V(p, q) => {
                let section = V_BELTS.iter().find(|s| s.name == p.groove.name).expect("a section for every groove");
                let belt = Cable::v_belt(section);
                for g in 0..p.grooves {
                    let z = z_rim + (p.groove.f + g as f32 * p.groove.e) * MM;
                    let part = lay(&belt, 0.5 * p.datum * MM, 0.5 * q.datum * MM, z, rng);
                    a.dress(Dressing::new(part, &pulley_members));
                }
            }
            Pulleys::PolyV(p, q) => {
                let belt = Cable::poly_v_belt(p.section.name, p.section.pitch * MM, p.section.depth * MM, p.ribs);
                let part = lay(&belt, 0.5 * p.diameter * MM, 0.5 * q.diameter * MM, z_rim + 0.5 * p.width(), rng);
                a.dress(Dressing::new(part, &pulley_members));
            }
        }
        a
    }
}

pub fn conveyor_drum_unit(rng: &mut Rng) -> Assembly {
    let diameter = *rng.choose(&[108.0f32, 133.0, 159.0, 193.7, 219.1]);
    let face = (rng.range(&(1.4..2.6)) * diameter).clamp(200.0, 500.0).round();
    let d = match diameter as u32 {
        0..=140 => 30.0,
        141..=170 => 35.0,
        _ => 40.0,
    };
    let lock = LockingAssembly::new(d, rng);
    let mut drum = ConveyorDrum::new(diameter, face, DrumAxle::Bare, rng);
    drum.hub_bore = lock.outer_diameter() / MM;
    drum.hub = (drum.hub_bore + 2.0 * (0.25 * drum.hub_bore).max(10.0)).round();
    drum.hub_length = (lock.length() / MM + 4.0).max(drum.hub_length);
    let unit = MountedUnit::with_bore(d, MountedHousing::Pillow, rng).expect("a UC insert");
    let fasteners = kit(rng);
    DrumUnit { drum, lock, unit, shaft: d * MM, fasteners }.assemble(rng)
}

struct DrumUnit {
    drum: ConveyorDrum,
    lock: LockingAssembly,
    unit: MountedUnit,
    shaft: f32,
    fasteners: Fasteners,
}

struct Pedestals {
    top: f32,
    tube: f32,
    plate_t: f32,
    rail: f32,
    len: f32,
    width: f32,
    z: f32,
}

impl DrumUnit {
    fn assemble(&mut self, rng: &mut Rng) -> Assembly {
        let mut a = Assembly::new(
            "conveyor_drum_unit",
            format!(
                "Conveyor drum unit Ø{:.0}×{:.0}, shaft Ø{:.0} on UCP pillow blocks, locking assemblies",
                self.drum.diameter,
                self.drum.face,
                self.shaft / MM
            ),
        );
        let (h1, len, width) = self.unit.pillow_base().expect("pillow");
        let center_h = self.unit.center().y;
        let axis_y = self.drum.outer_radius() + 40.0 * MM + 20.0 * MM;
        let top = axis_y - center_h;
        let z_block = self.drum.hub_span() + 15.0 * MM + 0.5 * width;
        let (slots, w) = self.unit.bolt_holes();
        let size = bolt_for(w, &[16.0, 12.0, 10.0, 8.0]);
        let pedestals =
            Pedestals { top, tube: (0.6 * len).clamp(60.0 * MM, 100.0 * MM), plate_t: 10.0 * MM, rail: 40.0 * MM, len, width, z: z_block };
        let frame = pedestal_frame(rng, &pedestals, &slots, size);
        let frame_part = a.part(frame);
        let base = a.place(frame_part, Affine3A::IDENTITY, &[]);
        let unit_part = a.part(self.unit.build(rng));
        let bolts = Fasteners { hex: true, ..self.fasteners }.tapped(&mut a, rng, size, h1, pedestals.plate_t, true);
        let mut blocks = Vec::new();
        for s in [-1.0f32, 1.0] {
            let z = s * z_block;
            let block = place_pillow_block(&mut a, &self.unit, unit_part, Vec3::new(0.0, top, z), &[base]);
            blocks.push(block);
            for p in &slots {
                bolts.place(&mut a, 0, Vec3::new(p.x, top + h1, z + p.z), Vec3::NEG_Y, &[block]);
            }
        }

        let link = a.joint("drum", Joint::revolute("drum", 0, 0, Vec3::Z, Vec3::new(0.0, axis_y, 0.0), -PI..PI).held());
        let d = self.shaft;
        let back = -z_block - 0.5 * width - 20.0 * MM;
        let ext = round_mm((2.2 * d).max(50.0 * MM));
        let front = z_block + 0.5 * width + 10.0 * MM + ext;
        let key_from = (front - back - ext) / MM + 4.0;
        let shaft = Shaft::plain(d / MM, (front - back) / MM, rng).keyway_on(0, key_from, 0.8 * ext / MM - 4.0);
        let shaft_frame = Affine3A::from_translation(Vec3::new(0.0, axis_y, back)) * along(Vec3::ZERO, Vec3::Z);
        let seats = shaft.keyway_seats();
        let shaft_part = a.part(shaft.build(rng));
        let shaft_m = a.place_on(link, shaft_part, shaft_frame, &blocks);
        a.collide(shaft_m, vec![hull::transformed(&hull::cylinder(0.5 * d, 0.0, front - back), shaft_frame)]);
        place_keys(&mut a, rng, link, (shaft_m, shaft_frame), &seats);
        let drum_part = a.part(self.drum.build(rng));
        let drum_m = a.place_on(link, drum_part, Affine3A::from_translation(Vec3::Y * axis_y), &[shaft_m]);
        let (r, half) = (self.drum.outer_radius(), self.drum.hub_span());
        a.collide(
            drum_m,
            vec![hull::transformed(
                &hull::cylinder(r, -half, half),
                Affine3A::from_translation(Vec3::Y * axis_y) * along(Vec3::ZERO, Vec3::Z),
            )],
        );
        let lock_part = a.part(self.lock.build(rng));
        for s in [-1.0f32, 1.0] {
            let at = along(Vec3::new(0.0, axis_y, s * (self.drum.hub_span() - self.lock.length())), Vec3::Z * s);
            let m = a.place_on(link, lock_part, at, &[drum_m]);
            a.uncollided(m);
        }
        a
    }
}

fn pedestal_frame(rng: &mut Rng, p: &Pedestals, slots: &[Vec3], size: &'static Metric) -> Part {
    let mut part = Part::new("pedestal_frame", format!("drum unit pedestal frame, pedestals {:.0} mm high, steel, painted", p.top / MM));
    let color = finish::machine_color(rng);
    let paint = part.material(finish::paint(rng, color));
    let wall = 4.0 * MM;
    let half_x = 0.5 * p.len + 10.0 * MM;
    let rail_x = half_x - 0.5 * p.rail;
    let z_end = p.z + 0.5 * p.width + 30.0 * MM;
    let up = |at: Vec3| Affine3A::from_translation(at) * Affine3A::from_rotation_x(-0.5 * PI);
    let tube = |side: f32, length: f32| {
        crate::mesh::prism(
            &rounded_rect(Vec2::splat(side), 2.0 * wall),
            &[rounded_rect(Vec2::splat(side - 2.0 * wall), wall)],
            0.0,
            length,
            0.0,
        )
    };
    for sx in [-1.0f32, 1.0] {
        let c = Vec3::new(sx * rail_x, 0.5 * p.rail, -z_end);
        part.add(paint, &tube(p.rail, 2.0 * z_end).transformed(Affine3A::from_translation(c)));
        part.hull(hull::cuboid(Vec3::new(sx * rail_x - 0.5 * p.rail, 0.0, -z_end), Vec3::new(sx * rail_x + 0.5 * p.rail, p.rail, z_end)));
    }
    for sz in [-1.0f32, 1.0] {
        let z = sz * p.z;
        let (y0, y1) = (p.rail + 8.0 * MM, p.top - p.plate_t);
        part.add(paint, &tube(p.tube, y1 - y0).transformed(up(Vec3::new(0.0, y0, z))));
        part.hull(hull::cuboid(Vec3::new(-0.5 * p.tube, y0, z - 0.5 * p.tube), Vec3::new(0.5 * p.tube, y1, z + 0.5 * p.tube)));
        let cross = crate::mesh::cuboid(
            Vec3::new(-half_x, p.rail - 0.1 * MM, z - 0.5 * p.tube - 10.0 * MM),
            Vec3::new(half_x, y0, z + 0.5 * p.tube + 10.0 * MM),
        );
        part.add(paint, &cross);
        let holes = slots
            .iter()
            .map(|s| PlateHole { at: Vec2::new(s.x, -s.z), kind: HoleKind::Tapped { size, depth: None }, from_top: true })
            .collect();
        let plate = Plate {
            outline: rounded_rect(Vec2::new(p.len + 10.0 * MM, p.width + 20.0 * MM), 4.0 * MM),
            thickness: p.plate_t,
            chamfer: 0.8 * MM,
            recess: None,
            spigot: None,
            bore: 0.0,
            holes,
        };
        part.add(paint, &plate.shape(32).transformed(Affine3A::from_translation(Vec3::new(0.0, y1, z))));
        part.hull(hull::cuboid(
            Vec3::new(-0.5 * p.len - 5.0 * MM, y1, z - 0.5 * p.width - 10.0 * MM),
            Vec3::new(0.5 * p.len + 5.0 * MM, p.top, z + 0.5 * p.width + 10.0 * MM),
        ));
    }
    part
}
