mod arm;
mod cobot;
mod delta;
mod effectors;
mod scara;

pub use effectors::{end_effector, mid_name};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use crate::assemblies::fasteners::{self, Fasteners, screw_at};
use crate::assembly::{Assembly, AssemblyKind, Dressing};
use crate::cabling::{Cable, CableExit, End, Lay, layout};
use crate::detail::Detail;
use crate::families::electrical::{CableGland, ServoMotor};
use crate::families::robotics::{Iso9409, centering_recess};
use crate::families::screws::Coating;
use crate::families::screws::length_into;
use crate::hole::Bore;
use crate::mesh::{Shape, cap, circle, revolve, segments_for};
use crate::metric::{MM, Metric};
use crate::sdf::{Mesher, Sdf};
use crate::{Part, hull};

pub const KINDS: &[AssemblyKind] = &[
    AssemblyKind {
        name: "six_axis_robot",
        description: "Six-axis industrial arm: cast links, reducers and servo motors at the joints, dress pack, end effector",
        generate: arm::six_axis_robot,
    },
    AssemblyKind {
        name: "cobot",
        description: "Collaborative robot: six joint actuator modules in cast link sockets, end caps with light rings, tool",
        generate: cobot::cobot,
    },
    AssemblyKind {
        name: "scara_robot",
        description: "SCARA robot: base column, two arms, ball screw spline quill under the arm cover, tool",
        generate: scara::scara_robot,
    },
    AssemblyKind {
        name: "delta_robot",
        description: "Delta robot in its stand: three gearmotors, upper arms, parallel carbon rods, travelling plate, tool",
        generate: delta::delta_robot,
    },
    AssemblyKind {
        name: "gripper_effector",
        description: "Gripper end effector: ISO 9409 adapter plate, parallel gripper, fingers, their screws",
        generate: effectors::gripper_kind,
    },
    AssemblyKind {
        name: "vacuum_gripper",
        description: "Vacuum gripper: adapter, cup plate, level compensators with suction cups, ejector, tubes",
        generate: effectors::vacuum_kind,
    },
    AssemblyKind {
        name: "tool_changer_effector",
        description: "Tool changer master and tool plate coupled, with a gripper or vacuum tool on the tool side",
        generate: effectors::changer_kind,
    },
];

pub(crate) fn floor_cable(
    a: &mut Assembly,
    at: Affine3A,
    cable: &Cable,
    plate: (f32, f32),
    after: &[usize],
    lay: &Lay,
    rng: &mut Rng,
) -> usize {
    let (plate_t, plate_half) = plate;
    let d = cable.diameter;
    let gland = CableGland::for_cable(d, rng).expect("a gland for the cable");
    let gp = a.part(gland.build(rng));
    let gm = a.place(gp, at, after);
    a.collide_box(gm);
    let exit = gland.cable_exits(d)[0].placed(at);
    let out = Vec3::new(exit.dir().x, 0.0, exit.dir().z).normalize_or(Vec3::NEG_X);
    let along = Vec3::new(-out.z, 0.0, out.x);
    let edge_at = out * (plate_half + 0.5 * d) + along * rng.range(&(-0.6..0.6)) * plate_half + Vec3::Y * (plate_t + 0.5 * d);
    let edge = End::new(edge_at, -out);
    let line = layout::route(exit.end(2.0 * MM), &[], edge, cable, &lay.with_floor(plate_t), rng);
    a.dress(Dressing::new(cable.laid(&line, Vec3::Y, rng), &[gm]));
    let away = (out + along * rng.range(&(-0.8..0.8))).normalize();
    let from = End::new(edge.at, (away + Vec3::NEG_Y).normalize());
    let tail = layout::hang(from, rng.range(&(0.25..0.6)), cable, &lay.with_floor(0.0), rng);
    let onward = CableExit::new(from.at, out, d);
    a.dress(Dressing::new(cable.laid(&tail, Vec3::Y, rng), &[gm]).external(onward, cable.clone()));
    gm
}

pub(crate) fn fastener_kit(rng: &mut Rng) -> Fasteners {
    Fasteners::sample(rng, &[(Coating::BlackOxide, 6.0), (Coating::Zinc, 3.0), (Coating::Stainless, 1.0)], Detail::Hidden)
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn screws(
    a: &mut Assembly,
    rng: &mut Rng,
    kit: &Fasteners,
    link: usize,
    size: &'static Metric,
    length: f32,
    seats: &[Vec3],
    into: Vec3,
    after: &[usize],
) -> Vec<usize> {
    let screw = kit.cap_screw(a, rng, size, length);
    let frames: Vec<Affine3A> = seats.iter().map(|&s| screw_at(s, into)).collect();
    fasteners::place_all(a, link, screw, &frames, after)
}

pub(crate) fn motor_screws(
    a: &mut Assembly,
    rng: &mut Rng,
    kit: &Fasteners,
    link: usize,
    motor: &ServoMotor,
    at: Affine3A,
    after: usize,
) -> Vec<usize> {
    let f = motor.flange as f32 * MM;
    let screw = match (motor.hole_diameter() / MM - 1.0).round() {
        d if d >= 7.0 => 8.0,
        d if d >= 5.5 => 6.0,
        d if d >= 4.5 => 5.0,
        _ => 4.0,
    };
    let flange_t = (0.12 * f).clamp(6.0 * MM, 14.0 * MM);
    let seats: Vec<Vec3> = motor.holes().iter().map(|h| at.transform_point3(*h - Vec3::X * flange_t)).collect();
    let len = length_into(Metric::of(screw), flange_t, 1.5);
    screws(a, rng, kit, link, Metric::of(screw), len, &seats, at.transform_vector3(Vec3::X), &[after])
}

fn rigid_links(part: &Part) -> Vec<Part> {
    let a = &part.articulation;
    (0..a.links.len())
        .map(|l| {
            let name = if l == 0 { format!("{}, body", part.name) } else { format!("{}, {}", part.name, a.links[l].replace('_', " ")) };
            let mut p = Part::new(part.kind, name);
            p.textures = part.textures.clone();
            p.pieces = part.pieces.iter().filter(|q| q.link == l).map(|q| crate::Piece { link: 0, ..q.clone() }).collect();
            for (i, h) in part.hulls.iter().enumerate() {
                if part.hull_links.get(i).copied().unwrap_or(0) == l {
                    p.hull(h.clone());
                }
            }
            p
        })
        .collect()
}

pub(crate) fn place_split(a: &mut Assembly, part: &Part, at: Affine3A, parent: usize, child: usize, after: &[usize]) -> (usize, usize) {
    let links = rigid_links(part);
    let case = a.part(links[0].clone());
    let c = a.place_on(parent, case, at, after);
    a.uncollided(c);
    for extra in links.iter().skip(2) {
        let p = a.part(extra.clone());
        let m = a.place_on(parent, p, at, &[c]);
        a.uncollided(m);
    }
    let output = a.part(links[1].clone());
    let o = a.place_on(child, output, at, &[c]);
    a.collide_box(o);
    (c, o)
}

pub(crate) fn casting(kind: &'static str, name: String, sdf: &Sdf, cell: f32, paint: Material, pieces: usize) -> Part {
    let mut part = Part::new(kind, name);
    let slot = part.material(paint);
    part.add(slot, &Mesher { cell, tolerance: 0.12 }.mesh(sdf));
    part.hulls(sdf.hulls(pieces));
    part
}

pub(crate) fn robot_flange(iso: Iso9409, radius: f32, thickness: f32, material: Material, name: &str) -> Part {
    let mut part = Part::new("robot_flange", format!("{name} tool flange {}", iso.designation()));
    let slot = part.material(material);
    let n = segments_for(radius).max(64);
    let tap = iso.tapped_hole((1.5 * iso.screw * MM).min(0.8 * thickness));
    let pin = iso.pin_hole((0.6 * thickness).min(8.0 * MM));
    let mut holes: Vec<(Vec2, &Bore)> = iso.holes().into_iter().map(|p| (p, &tap)).collect();
    holes.push((iso.pin_at(), &pin));
    let (mut rims, surfaces) = crate::hole::bores(0.0, true, &holes, 20);
    let recess = iso.spigot_radius() + 0.01 * MM;
    let depth = (0.15 * thickness).clamp(1.5 * MM, 6.0 * MM);
    rims.push(circle(recess, segments_for(recess)));
    let c = 0.5 * MM;
    let shift = Affine3A::from_translation(Vec3::new(0.0, -thickness, 0.0));
    part.add(slot, &cap(&circle(radius - c, n), 0.0, thickness, true, &rims).transformed(shift));
    part.add(slot, &surfaces.transformed(shift));
    part.add(slot, &centering_recess(recess, 0.0, depth));
    let mut side = Shape::new();
    side.append(&revolve(
        &[
            Vec2::new(0.0, -thickness),
            Vec2::new(radius - c, -thickness),
            Vec2::new(radius, -thickness + c),
            Vec2::new(radius, -c),
            Vec2::new(radius - c, 0.0),
        ],
        n,
    ));
    part.add(slot, &side);
    part.hull(hull::cylinder(radius, -thickness, 0.0));
    part
}

#[cfg(test)]
mod tests {
    use glam::Vec3;
    use rrender_model::Material;
    use rrender_model::Rng;

    use super::{KINDS, MM, rigid_links};
    use crate::mesh::cuboid;
    use crate::{Joint, Part};

    #[test]
    fn rigid_links_keep_every_piece_once() {
        let mut part = Part::new("parallel_gripper", "test");
        let a = part.material(Material::plastic(Vec3::ONE, 0.5));
        part.add(a, &cuboid(Vec3::ZERO, Vec3::ONE));
        part.hull(crate::hull::cuboid(Vec3::ZERO, Vec3::ONE));
        let jaw = part.joint("jaw", Joint::prismatic("jaw", 0, 0, Vec3::X, 0.0..0.01));
        let b = part.material_on(jaw, Material::plastic(Vec3::ONE, 0.5));
        part.add(b, &cuboid(Vec3::Y, Vec3::splat(2.0)));
        part.hull_on(jaw, crate::hull::cuboid(Vec3::Y, Vec3::splat(2.0)));
        let links = rigid_links(&part);
        assert_eq!(links.len(), 2);
        assert_eq!(links.iter().map(|p| p.triangle_count()).sum::<usize>(), part.triangle_count());
        assert!(links.iter().all(|p| p.hulls.len() == 1 && p.articulation.is_rigid()));
        assert!(links[1].name.ends_with(", jaw"));
    }

    #[test]
    fn screws_end_in_what_they_hold() {
        for kind in KINDS {
            for seed in 0..3 {
                let a = kind.generate(&mut Rng::new(seed * 31 + 7));
                let boxes: Vec<(usize, rrender_model::Aabb)> = a
                    .members
                    .iter()
                    .enumerate()
                    .filter(|(_, m)| a.parts[m.part].kind != "socket_cap_screw")
                    .map(|(i, m)| {
                        let b = a.parts[m.part].bounds();
                        let corners: Vec<Vec3> = (0..8)
                            .map(|k| {
                                m.at.transform_point3(Vec3::new(
                                    if k & 1 == 0 { b.min.x } else { b.max.x },
                                    if k & 2 == 0 { b.min.y } else { b.max.y },
                                    if k & 4 == 0 { b.min.z } else { b.max.z },
                                ))
                            })
                            .collect();
                        (i, rrender_model::Aabb::from_points(&corners))
                    })
                    .collect();
                for m in a.members.iter().filter(|m| a.parts[m.part].kind == "socket_cap_screw") {
                    let b = a.parts[m.part].bounds();
                    let tip = m.at.transform_point3(Vec3::new(0.0, b.min.y + 0.2 * MM, 0.0));
                    let slack = Vec3::splat(0.5 * MM);
                    assert!(
                        boxes.iter().any(|(_, bb)| tip.cmpge(bb.min - slack).all() && tip.cmple(bb.max + slack).all()),
                        "{} seed {seed}: {} ends in the air at {tip}",
                        kind.name,
                        a.parts[m.part].name
                    );
                }
            }
        }
    }

    #[test]
    fn robots_fit_on_a_table() {
        for kind in KINDS {
            for seed in 0..4 {
                let a = kind.generate(&mut Rng::new(seed * 131 + 3));
                let built = a.build(&a.complete());
                let b = built
                    .part
                    .pieces
                    .iter()
                    .enumerate()
                    .filter(|(i, _)| !built.dressing.contains(i))
                    .fold(rrender_model::Aabb::EMPTY, |b, (_, p)| b.union(p.bounds()));
                let size = b.max - b.min;
                assert!(size.max_element() < 0.78, "{} seed {seed}: {size}", kind.name);
            }
        }
    }
}
