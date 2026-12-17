use std::f32::consts::FRAC_PI_2;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use crate::families::datacenter::{SheetFinish, Touch};
use crate::finish;
use crate::mesh::{Shape, circle_at, cuboid, cylinder, plate_xz, prism, rect, rounded_box};
use crate::metric::MM;
use crate::{Joint, Part, hull};

fn mask(rng: &mut Rng) -> Vec3 {
    *rng.choose(&[Vec3::new(0.02, 0.2, 0.06), Vec3::new(0.03, 0.25, 0.08), Vec3::new(0.015, 0.14, 0.05), Vec3::new(0.01, 0.05, 0.25)])
}

#[derive(Clone, Copy, Debug)]
pub struct Receptacle {
    pub at: Vec3,
    pub along: Vec3,
    pub up: Vec3,
}

pub fn backplane(min: Vec2, max: Vec2, z_back: f32, receptacles: &[Receptacle], rng: &mut Rng) -> Part {
    let mut part = Part::new("server_backplane", format!("Drive backplane, {} SAS/SATA receptacles", receptacles.len()));
    let color = mask(rng);
    let pcb = part.material(finish::solder_mask(rng, color));
    let t = 1.6 * MM;
    let mut slots = Vec::new();
    let n = ((max.x - min.x) / (40.0 * MM)) as u32;
    for k in 0..n {
        let x = min.x + (k as f32 + 0.5) * (max.x - min.x) / n as f32;
        let (y0, y1) = (min.y + 0.55 * (max.y - min.y), max.y - 3.0 * MM);
        if y1 - y0 > 6.0 * MM && receptacles.iter().all(|r| (r.at.x - x).abs() > 22.0 * MM || r.at.y + 6.0 * MM < y0) {
            slots.push(rect(Vec2::new(x - 9.0 * MM, y0), Vec2::new(x + 9.0 * MM, y1)));
        }
    }
    part.add(pcb, &prism(&rect(min, max), &slots, z_back, z_back + t, 0.0));
    let shroud = part.material(finish::molded_batch(rng, Vec3::splat(0.02)));
    let contacts = part.material(Material::metal(finish::f0::GOLD, 0.25));
    for r in receptacles {
        let f = Affine3A::from_cols(r.along.into(), r.up.into(), r.along.cross(r.up).into(), r.at.into());
        let reach = r.at.z - z_back - t;
        part.add(shroud, &cuboid(Vec3::new(-18.5 * MM, -3.4 * MM, -reach), Vec3::new(18.5 * MM, 3.4 * MM, 0.0)).transformed(f));
        part.add(
            contacts,
            &cuboid(Vec3::new(-16.0 * MM, -0.6 * MM, -reach + 1.0 * MM), Vec3::new(16.0 * MM, 0.6 * MM, 0.02 * MM)).transformed(f),
        );
    }
    part.hull(hull::cuboid(min.extend(z_back), max.extend(z_back + t)));
    part
}

pub fn backplane_screws(min: Vec2, max: Vec2, z_back: f32) -> Vec<Vec3> {
    let (lo, hi) = (min + Vec2::splat(5.0 * MM), max - Vec2::splat(5.0 * MM));
    let mid = 0.5 * (lo.x + hi.x);
    [lo.x, mid, hi.x].iter().flat_map(|&x| [Vec3::new(x, lo.y, z_back), Vec3::new(x, hi.y, z_back)]).collect()
}

pub fn fan_wall(half_width: f32, (base, top): (f32, f32), z: f32, fans: &[Vec2], r: f32, finish: SheetFinish, rng: &mut Rng) -> Part {
    let mut part = Part::new("fan_wall", format!("Fan wall, {} openings, {}", fans.len(), finish.name()));
    let m = part.material(finish.material(rng));
    let t = 1.0 * MM;
    let holes: Vec<Vec<Vec2>> = fans.iter().map(|c| circle_at(*c, r, 32)).collect();
    part.add(m, &prism(&rect(Vec2::new(-half_width, base), Vec2::new(half_width, top)), &holes, z - t, z, 0.0));
    part.add(m, &cuboid(Vec3::new(-half_width, base, z - 12.0 * MM), Vec3::new(half_width, base + t, z - t)));
    part.hull(hull::cuboid(Vec3::new(-half_width, base, z - 12.0 * MM), Vec3::new(half_width, top, z)));
    part
}

pub fn fan_wall_screws(half_width: f32, base: f32, z: f32) -> Vec<Vec3> {
    let span = 2.0 * (half_width - 15.0 * MM);
    let n = (span / (90.0 * MM)).ceil() as u32 + 1;
    (0..n).map(|k| Vec3::new(-0.5 * span + k as f32 * span / (n - 1) as f32, base + 1.0 * MM, z - 6.5 * MM)).collect()
}

pub fn main_board(outline: &[Vec2], holes: &[Vec2], top: f32, rng: &mut Rng) -> Part {
    let mut part = Part::new("server_board", format!("Server main board, {} mounting holes", holes.len()));
    let color = mask(rng);
    let pcb = part.material(finish::solder_mask(rng, color));
    let rims: Vec<Vec<Vec2>> = holes.iter().map(|h| circle_at(*h, 1.7 * MM, 16)).collect();
    part.add(pcb, &plate_xz(outline, &rims, top - 1.6 * MM, top, 0.1 * MM));
    let tin = part.material(finish::tin(rng));
    let mut pads = Shape::new();
    for h in holes {
        pads.append_at(
            &crate::mesh::tube(1.7 * MM, 3.4 * MM, top - 0.01 * MM, top + 0.03 * MM, 0.0, 20),
            Affine3A::from_translation(Vec3::new(h.x, 0.0, h.y)),
        );
    }
    part.add(tin, &pads);
    let (lo, hi) = outline.iter().fold((Vec2::MAX, Vec2::MIN), |(a, b), p| (a.min(*p), b.max(*p)));
    part.hull(hull::cuboid(Vec3::new(lo.x, top - 1.6 * MM, lo.y), Vec3::new(hi.x, top, hi.y)));
    part
}

pub fn power_board(min: Vec2, max: Vec2, z: f32, edges: &[Vec3], rng: &mut Rng) -> Part {
    let mut part = Part::new("power_distribution_board", format!("Power distribution board, {} supply connectors", edges.len()));
    let color = mask(rng);
    let pcb = part.material(finish::solder_mask(rng, color));
    let t = 1.6 * MM;
    part.add(pcb, &cuboid(min.extend(z), max.extend(z + t)));
    let shroud = part.material(finish::molded_batch(rng, Vec3::splat(0.02)));
    for e in edges {
        part.add(
            shroud,
            &cuboid(Vec3::new(e.x - 16.0 * MM, e.y - 4.0 * MM, e.z - 4.0 * MM), Vec3::new(e.x + 16.0 * MM, e.y + 4.0 * MM, z)),
        );
    }
    let can = part.material(finish::aluminium(rng, finish::Grain::None));
    for k in 0..3 {
        let c = Vec3::new(min.x + (k as f32 + 0.5) * (max.x - min.x) / 3.0, 0.5 * (min.y + max.y), z + t);
        part.add(
            can,
            &cylinder(4.0 * MM, 0.0, 12.0 * MM, 0.5 * MM, 24)
                .transformed(Affine3A::from_translation(c) * Affine3A::from_rotation_x(FRAC_PI_2)),
        );
    }
    part.hull(hull::cuboid(Vec3::new(min.x, min.y, z - 6.0 * MM), Vec3::new(max.x, max.y, z + t + 12.0 * MM)));
    part
}

pub fn power_board_screws(min: Vec2, max: Vec2, z: f32) -> Vec<Vec3> {
    let (lo, hi) = (min + Vec2::splat(4.0 * MM), max - Vec2::splat(4.0 * MM));
    [(lo.x, lo.y), (hi.x, lo.y), (lo.x, hi.y), (hi.x, hi.y)].map(|(x, y)| Vec3::new(x, y, z + 1.6 * MM)).to_vec()
}

pub const M2_HEIGHT: f32 = 2.5 * MM;

pub fn m2_socket(rng: &mut Rng) -> Part {
    let mut part = Part::new("m2_socket", "M.2 socket, key M");
    let body = part.material(finish::molded_batch(rng, Vec3::splat(0.02)));
    part.add(body, &rounded_box(Vec3::new(-3.5 * MM, 0.0, -11.0 * MM), Vec3::new(1.0 * MM, 4.2 * MM, 11.0 * MM), 0.3 * MM));
    let pins = part.material(finish::tin(rng));
    part.add(pins, &cuboid(Vec3::new(-4.2 * MM, 0.0, -10.0 * MM), Vec3::new(-3.5 * MM, 0.15 * MM, 10.0 * MM)));
    part.hull(hull::cuboid(Vec3::new(-4.2 * MM, 0.0, -11.0 * MM), Vec3::new(1.0 * MM, 4.2 * MM, 11.0 * MM)));
    part
}

pub fn io_module(size: Vec3, ports: u32, touch: Touch, rng: &mut Rng) -> Part {
    let (w, h, d) = (size.x, size.y, size.z);
    let mut part = Part::new("io_module", format!("Storage I/O module {:.0}×{:.0} mm, {ports} SAS ports", w / MM, h / MM));
    let sheet = part.material(SheetFinish::Zinc.material(rng));
    part.add(sheet, &cuboid(Vec3::new(-0.5 * w, 0.0, 6.0 * MM), Vec3::new(0.5 * w, h, d)));
    let face = part.material(finish::molded_batch(rng, Vec3::splat(0.02)));
    part.add(face, &rounded_box(Vec3::new(-0.5 * w, 0.0, 0.0), Vec3::new(0.5 * w, h, 6.0 * MM), 1.0 * MM));
    let port = part.material(finish::nickel(rng));
    let dark = part.material(Material::plastic(Vec3::splat(0.008), 0.7));
    let span = w - 60.0 * MM;
    for k in 0..ports {
        let x = -0.5 * span + (k as f32 + 0.5) * span / ports as f32;
        let y = 0.5 * h;
        part.add(port, &cuboid(Vec3::new(x - 9.0 * MM, y - 5.5 * MM, -0.5 * MM), Vec3::new(x + 9.0 * MM, y + 5.5 * MM, 6.0 * MM)));
        part.add(dark, &cuboid(Vec3::new(x - 7.5 * MM, y - 4.0 * MM, -0.55 * MM), Vec3::new(x + 7.5 * MM, y + 4.0 * MM, -0.5 * MM)));
    }
    let led_c = Vec3::new(0.1, 0.9, 0.15);
    let led = part.material(Material::emissive(led_c, rng.range(&(2.0..5.0))));
    for k in 0..3 {
        let x = 0.5 * span - 4.0 * MM - k as f32 * 4.0 * MM;
        part.add(led, &cuboid(Vec3::new(x - 0.8 * MM, h - 6.0 * MM, -0.3 * MM), Vec3::new(x + 0.8 * MM, h - 4.4 * MM, 0.0)));
    }
    let screw = part.material(finish::nickel(rng));
    for side in [1.0f32, -1.0] {
        let at = Affine3A::from_translation(Vec3::new(side * (0.5 * w - 33.0 * MM), 0.5 * h, 0.0)) * Affine3A::from_rotation_x(-FRAC_PI_2);
        part.add(
            screw,
            &crate::mesh::radial(4, 36, false, |a, i| {
                let r = 4.0 * MM + if (a * 18.0 / std::f32::consts::PI).round() as i32 % 2 == 0 { 0.25 * MM } else { 0.0 };
                [Vec2::new(0.0, 0.0), Vec2::new(r, 0.0), Vec2::new(r, 6.0 * MM), Vec2::new(0.0, 6.0 * MM)][i]
            })
            .transformed(at),
        );
        part.add(screw, &cylinder(2.0 * MM, -8.0 * MM, 0.0, 0.3 * MM, 16).transformed(at));
    }
    part.hull(hull::cuboid(Vec3::new(-0.5 * w, 0.0, -0.5 * MM), Vec3::new(0.5 * w, h, d)));
    for (side, name) in [(1.0f32, "lever"), (-1.0, "lever_left")] {
        let pivot = Vec3::new(side * (0.5 * w - 4.0 * MM), 0.5 * h, -2.0 * MM);
        let link = part.joint(name, Joint::revolute(name, 0, 0, Vec3::Y * side, pivot, 0.0..1.2).spread(0.4));
        let m = part.material_on(link, touch.material(rng));
        let (x0, x1) = (side * (0.5 * w - 26.0 * MM), side * (0.5 * w - 1.0 * MM));
        let lever = rounded_box(Vec3::new(x0.min(x1), 0.2 * h, -6.0 * MM), Vec3::new(x0.max(x1), 0.8 * h, -0.5 * MM), 1.5 * MM);
        part.add(m, &lever);
        part.hull_on(link, hull::cuboid(Vec3::new(x0.min(x1), 0.2 * h, -6.0 * MM), Vec3::new(x0.max(x1), 0.8 * h, -0.5 * MM)));
    }
    part
}
