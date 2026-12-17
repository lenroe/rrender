mod axes;
mod cabinets;
mod devices;
mod drive_units;
pub mod fasteners;
mod fixtures;
mod pneumatic_units;
mod printers;
pub mod racks;
mod robots;
pub mod servers;
mod trays;

use crate::assembly::AssemblyKind;

pub const ASSEMBLIES: &[(&str, &[AssemblyKind])] = &[
    ("trays", trays::KINDS),
    ("printers", printers::KINDS),
    ("axes", axes::KINDS),
    ("drive_units", drive_units::KINDS),
    ("cabinets", cabinets::KINDS),
    ("devices", devices::KINDS),
    ("pneumatic_units", pneumatic_units::KINDS),
    ("fixtures", fixtures::KINDS),
    ("robots", robots::KINDS),
    ("servers", servers::KINDS),
    ("racks", racks::KINDS),
];

pub fn kinds() -> impl Iterator<Item = &'static AssemblyKind> {
    ASSEMBLIES.iter().flat_map(|(_, kinds)| kinds.iter())
}

pub fn find(name: &str) -> Option<&'static AssemblyKind> {
    kinds().find(|k| k.name == name)
}

pub fn family(name: &str) -> Option<&'static [AssemblyKind]> {
    ASSEMBLIES.iter().find(|(f, _)| *f == name).map(|(_, k)| *k)
}

fn lying(part: &crate::Part) -> (glam::Quat, glam::Vec3) {
    use glam::{Quat, Vec3};
    use std::f32::consts::FRAC_PI_2;
    let b = part.bounds();
    let s = b.max - b.min;
    let (q, s) = if s.y <= s.x && s.y <= s.z {
        (Quat::IDENTITY, s)
    } else if s.x <= s.z {
        (Quat::from_rotation_z(FRAC_PI_2), Vec3::new(s.y, s.x, s.z))
    } else {
        (Quat::from_rotation_x(FRAC_PI_2), Vec3::new(s.x, s.z, s.y))
    };
    if s.z > s.x { (Quat::from_rotation_y(FRAC_PI_2) * q, Vec3::new(s.z, s.y, s.x)) } else { (q, s) }
}

pub(crate) fn screw_on(
    a: &mut crate::assembly::Assembly,
    (spec, part): (&crate::families::electrical::CircularConnector, usize),
    receptacle: &crate::families::electrical::Receptacle,
    toward: glam::Vec3,
    on: Option<(usize, usize)>,
    after: &[usize],
    rng: &mut rrender_model::Rng,
) -> (usize, crate::cabling::CableExit) {
    let local = receptacle.plug.inverse().transform_vector3(toward);
    let roll = if local.x.hypot(local.z) > 1e-4 {
        (-local.z).atan2(local.x) + rng.normal() * 0.25
    } else {
        rng.range(&(0.0..std::f32::consts::TAU))
    };
    let at = receptacle.plug * glam::Affine3A::from_rotation_y(roll);
    let m = match on {
        Some((host, link)) => a.place_on_member(host, link, part, at, after),
        None => a.place(part, at, after),
    };
    (m, spec.cable_exit().placed(at))
}

pub(crate) fn servo_cordsets(
    a: &mut crate::assembly::Assembly,
    motor: &crate::families::electrical::ServoMotor,
    m: usize,
    at: glam::Affine3A,
    toward: glam::Vec3,
    rng: &mut rrender_model::Rng,
) -> Vec<(crate::cabling::CableExit, usize, crate::cabling::Cable)> {
    use crate::families::electrical::CircularConnector;
    let links = a.parts[a.members[m].part].articulation.links.clone();
    let mut out = Vec::new();
    for (k, r) in motor.receptacles().iter().enumerate() {
        let spec = CircularConnector::mating(r, rng);
        let part = a.part(spec.build(rng));
        let link = links.iter().position(|l| *l == format!("connector_{k}")).expect("a servo connector's link");
        a.joint_rest(m, &format!("swivel_{k}"), 1.0);
        let (c, exit) = screw_on(a, (&spec, part), &r.placed(at), toward, Some((m, link)), &[m], rng);
        out.push((exit, c, spec.cable(rng)));
    }
    out
}

pub fn sample(rng: &mut rrender_model::Rng) -> crate::assembly::Assembly {
    let all: Vec<&AssemblyKind> = kinds().collect();
    rng.choose(&all).generate(rng)
}
