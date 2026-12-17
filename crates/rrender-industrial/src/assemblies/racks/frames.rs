use std::f32::consts::PI;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use super::cabinets::{blanks, patch_field};
use super::fasteners::Fasteners;
use super::{Rack, mostly_closed, screw_holes};
use crate::assembly::Assembly;
use crate::detail::Detail;
use crate::families::networking::{
    HOLE_SPACING, Pdu, RackFinish, RackRail, RackShelf, RackThread, RailHoles, RailProfile, ShelfStyle, U, ear_holes,
};
use crate::families::screws::Coating;
use crate::mesh::{circle_at, cuboid, plate, rect, rounded_box};
use crate::metric::{MM, Metric};
use crate::{Part, hull};

#[allow(clippy::too_many_arguments)]
fn angle_shape(
    part: &mut Part,
    slot: usize,
    x: f32,
    sx: f32,
    (y0, y1): (f32, f32),
    y_leg: f32,
    leg: f32,
    t: f32,
    (z0, z1): (f32, f32),
    holes: &[Vec2],
) {
    let (a, b) = (x, x - sx * t);
    part.add(slot, &cuboid(Vec3::new(a.min(b), y0, z0), Vec3::new(a.max(b), y1, z1)));
    let (c, d) = (x, x - sx * leg);
    let outline = rect(Vec2::new(c.min(d), -z1), Vec2::new(c.max(d), -z0));
    let holes: Vec<Vec<Vec2>> = holes.iter().map(|h| circle_at(Vec2::new(h.x, -h.y), 6.5 * MM, 16)).collect();
    part.add(slot, &plate(&outline, &holes, y_leg, y_leg + t, 0.0));
}

fn post_foot(rail: &RackRail, length: f32, paint: &Material) -> Part {
    let mut part = Part::new("rack_foot", format!("Two-post rack foot, angle 75×75×6 mm, {:.0} mm", length / MM));
    let steel = part.material(paint.clone());
    let t = 6.0 * MM;
    let zc = -0.5 * rail.depth;
    let (z0, z1) = (zc - 0.5 * length, zc + 0.5 * length);
    let web = -rail.outer;
    let anchors = [Vec2::new(web - 45.0 * MM, z0 + 40.0 * MM), Vec2::new(web - 45.0 * MM, z1 - 40.0 * MM)];
    angle_shape(&mut part, steel, web, 1.0, (0.0, 80.0 * MM), -t, 75.0 * MM, t, (z0, z1), &anchors);
    part.add(steel, &cuboid(Vec3::new(web, -t, -rail.depth), Vec3::new(rail.inner(), 0.0, 0.0)));
    part.hull(hull::cuboid(Vec3::new(web - 75.0 * MM, -t, z0), Vec3::new(rail.inner(), 80.0 * MM, z1)));
    part.translate(Vec3::Y * t);
    part
}

fn top_bar(span: f32, depth: f32, paint: &Material) -> Part {
    let mut part = Part::new("rack_top_bar", format!("Two-post rack top bar, tube 80×40 mm, {:.0} mm", span / MM));
    let steel = part.material(paint.clone());
    let t = 5.0 * MM;
    let h = 40.0 * MM;
    part.add(steel, &rounded_box(Vec3::new(-0.5 * span - t, 0.0, -depth), Vec3::new(0.5 * span + t, h, 0.0), 1.5 * MM));
    for sx in [-1.0f32, 1.0] {
        let (a, b) = (sx * 0.5 * span, sx * (0.5 * span + t));
        part.add(steel, &cuboid(Vec3::new(a.min(b), -60.0 * MM, -depth), Vec3::new(a.max(b), 0.0, 0.0)));
    }
    part.hull(hull::cuboid(Vec3::new(-0.5 * span - t, 0.0, -depth), Vec3::new(0.5 * span + t, h, 0.0)));
    part.hull(hull::cuboid(Vec3::new(-0.5 * span - t, -60.0 * MM, -depth), Vec3::new(-0.5 * span, 0.0, 0.0)));
    part.hull(hull::cuboid(Vec3::new(0.5 * span, -60.0 * MM, -depth), Vec3::new(0.5 * span + t, 0.0, 0.0)));
    part
}

fn depth_angle(length: f32, right: bool, bottom: bool, paint: &Material) -> Part {
    let mut part = Part::new("rack_depth_angle", format!("Rack depth angle 40×40×3 mm, {:.0} mm", length / MM));
    let steel = part.material(paint.clone());
    let (t, leg) = (3.0 * MM, 40.0 * MM);
    let sx = if right { -1.0 } else { 1.0 };
    let (y_leg, high) = if bottom { (0.0, 70.0 * MM) } else { (leg - t, leg) };
    angle_shape(&mut part, steel, 0.0, sx, (0.0, high), y_leg, leg, t, (-length, 0.0), &[]);
    let x0 = if right { 0.0 } else { -leg };
    part.hull(hull::cuboid(Vec3::new(x0, 0.0, -length), Vec3::new(x0 + leg, high, 0.0)));
    part
}

pub(super) fn open_frame_rack(rng: &mut Rng) -> Assembly {
    let units = *rng.choose(&[12, 18, 24, 24, 32, 42, 45]);
    let two_post = rng.chance(0.55);
    let finish = if rng.chance(0.65) {
        RackFinish::Black
    } else if rng.chance(0.5) {
        RackFinish::Gray
    } else {
        RackFinish::Zinc
    };
    let paint = finish.material(rng);
    let mut a = Assembly::new("open_frame_rack", String::new());
    let kit = Fasteners { hex: true, ..Fasteners::new(if rng.chance(0.6) { Coating::Zinc } else { Coating::BlackOxide }, Detail::Hidden) };
    let x = 0.5 * HOLE_SPACING;
    let mut rail = RackRail::sample(rng);
    rail.units = units;
    rail.finish = finish;
    rail.marks = rng.chance(0.6);
    let (origin, rails, max_depth, mounting) = if two_post {
        rail.profile = RailProfile::Channel;
        rail.holes = RailHoles::Tapped(*rng.choose(&[RackThread::Unc12_24, RackThread::Unc12_24, RackThread::Unf10_32]));
        (rail.depth, rail.outer, rail.thickness) = (76.0 * MM, 14.0 * MM, 3.0 * MM);
        let foot_len = rng.range(&(300.0..450.0)) * MM;
        let foot_t = 6.0 * MM;
        let left = a.part(post_foot(&rail, foot_len, &paint));
        let right = a.part(mirrored(post_foot(&rail, foot_len, &paint)));
        let feet =
            [a.place(left, Affine3A::from_translation(Vec3::X * -x), &[]), a.place(right, Affine3A::from_translation(Vec3::X * x), &[])];
        let origin = Affine3A::from_translation(Vec3::Y * foot_t);
        let mut members = Vec::new();
        for (k, side) in [-1.0f32, 1.0].iter().enumerate() {
            rail.left = *side < 0.0;
            let part = a.part_keyed(format!("{rail:?}"), || rail.build(rng));
            let m = a.place(part, origin * Affine3A::from_translation(Vec3::X * side * x), &[feet[k]]);
            a.collide_box(m);
            let stack = kit.through(&mut a, rng, Metric::of(10.0), 6.0 * MM + rail.thickness, true);
            for dz in [-0.25, 0.25] {
                let seat = Vec3::new(side * (x + rail.outer + 6.0 * MM), foot_t + 45.0 * MM, -0.5 * rail.depth + dz * rail.depth);
                stack.place(&mut a, 0, seat, Vec3::X * -side, &[m]);
            }
            members.push(m);
        }
        let span = 2.0 * (x + rail.outer);
        let bar = a.part(top_bar(span, rail.depth, &paint));
        let top = foot_t + units as f32 * U;
        let b = a.place(bar, Affine3A::from_translation(Vec3::Y * top), &members);
        let stack = kit.through(&mut a, rng, Metric::of(10.0), 5.0 * MM + rail.thickness, true);
        for side in [-1.0f32, 1.0] {
            for dz in [-0.3, 0.3] {
                let seat = Vec3::new(side * (0.5 * span + 5.0 * MM), top - 30.0 * MM, (-0.5 + dz) * rail.depth);
                stack.place(&mut a, 0, seat, Vec3::X * -side, &[b]);
            }
        }
        rail.left = true;
        (origin, members, 0.45, 0.0)
    } else {
        rail.profile = RailProfile::Angle;
        rail.holes = RailHoles::Square;
        (rail.depth, rail.outer, rail.thickness) = (30.0 * MM, 12.0 * MM, 2.0 * MM);
        let mounting = *rng.choose(&[450.0, 600.0, 600.0, 750.0, 900.0]) * MM;
        let base = 45.0 * MM;
        let origin = Affine3A::from_translation(Vec3::Y * base);
        let web = x + rail.outer;
        let mut bottoms = Vec::new();
        let span = mounting;
        for right in [false, true] {
            let part = a.part(depth_angle(span, right, true, &paint));
            let sx = if right { 1.0 } else { -1.0 };
            let m = a.place(part, Affine3A::from_translation(Vec3::new(sx * web, 0.0, 0.0)), &[]);
            a.collide_box(m);
            bottoms.push(m);
        }
        let mut members = Vec::new();
        let mut rears = Vec::new();
        for (k, right) in [false, true].iter().enumerate() {
            let sx = if *right { 1.0 } else { -1.0 };
            rail.left = !right;
            let front = a.part_keyed(format!("{rail:?}"), || rail.build(rng));
            let m = a.place(front, origin * Affine3A::from_translation(Vec3::X * sx * x), &[bottoms[k]]);
            a.collide_box(m);
            members.push(m);
            rail.left = *right;
            let back = a.part_keyed(format!("{rail:?}"), || rail.build(rng));
            let r = a.place(
                back,
                origin * Affine3A::from_translation(Vec3::new(sx * x, 0.0, -mounting)) * Affine3A::from_rotation_y(PI),
                &[bottoms[k]],
            );
            a.collide_box(r);
            rears.push(r);
        }
        let top = base + units as f32 * U;
        let mut tops = Vec::new();
        for (k, right) in [false, true].iter().enumerate() {
            let sx = if *right { 1.0 } else { -1.0 };
            let part = a.part(depth_angle(span, *right, false, &paint));
            let m = a.place(part, Affine3A::from_translation(Vec3::new(sx * web, top - 40.0 * MM, 0.0)), &[members[k], rears[k]]);
            a.collide_box(m);
            tops.push(m);
        }
        let mut bar = Part::new("rack_cross_bar", format!("Rack cross bar, flat 40×4 mm, {:.0} mm", (2.0 * web + 80.0 * MM) / MM));
        let s = bar.material(paint.clone());
        bar.add(s, &cuboid(Vec3::new(-web - 40.0 * MM, 0.0, -40.0 * MM), Vec3::new(web + 40.0 * MM, 4.0 * MM, 0.0)));
        bar.hull(hull::cuboid(Vec3::new(-web - 40.0 * MM, 0.0, -40.0 * MM), Vec3::new(web + 40.0 * MM, 4.0 * MM, 0.0)));
        let bar = a.part(bar);
        for z in [0.0, -mounting + 40.0 * MM] {
            let m = a.place(bar, Affine3A::from_translation(Vec3::new(0.0, top, z)), &tops);
            a.collide_box(m);
        }
        let stack = kit.through(&mut a, rng, Metric::of(6.0), 3.0 * MM + rail.thickness, true);
        for (k, sx) in [-1.0f32, 1.0].iter().enumerate() {
            for (y, after) in [(base + 15.0 * MM, rails_after(&members, &rears, k)), (top - 20.0 * MM, vec![tops[k]])] {
                for z in [-15.0 * MM, -mounting + 15.0 * MM] {
                    stack.place(&mut a, 0, Vec3::new(sx * (web + 3.0 * MM), y, z), Vec3::X * -sx, &after);
                }
            }
        }
        rail.left = true;
        (origin, members, mounting + 0.05, mounting)
    };
    let mut rack = Rack::new(a, origin, units, &rail, rails, rng);
    let lay = crate::cabling::Lay::sample(Vec3::NEG_Y, rng).with_floor(0.0);
    let mut last = Vec::new();
    let mut top = units;
    let mut fields = 0;
    while let Some(field) = patch_field(&mut rack, top, max_depth, &last, &lay, rng) {
        fields += 1;
        last = vec![field.last];
        top = field.bottom - 1;
        if top < 8 || fields == 2 || !rng.chance(0.5) {
            break;
        }
    }
    if top >= 4 && rng.chance(0.6) {
        let mut shelf = RackShelf::sample(rng);
        shelf.style = if two_post { ShelfStyle::Cantilever } else { ShelfStyle::Fixed };
        shelf.units = if rng.chance(0.6) { 1 } else { 2 };
        shelf.depth = if two_post { shelf.depth.min(0.4) } else { mounting };
        let p = rack.a.part(shelf.build(rng));
        let unit = top - shelf.units;
        if rack.free(unit, shelf.units) {
            let m = rack.mount(p, unit, shelf.units, &screw_holes(&ear_holes(shelf.units), shelf.units, false), 1.5 * MM, &last);
            mostly_closed(&mut rack.a, m, 0.8);
            last = vec![m];
        }
    }
    if rack.free(1, 1) && rng.chance(0.6) {
        let pdu = Pdu::horizontal(1, rng);
        let p = rack.a.part(pdu.build(rng));
        let m = rack.mount(p, 1, 1, &screw_holes(&ear_holes(1), 1, false), 1.5 * MM, &last);
        let exit = pdu.cable_exit().placed(rack.unit(1));
        let p = exit.point();
        let down = Vec3::new(p.x + rng.range(&(-0.05..0.12)), 0.0, p.z - rng.range(&(0.03..0.1)));
        super::input_cord(&mut rack.a, m, exit, crate::cabling::End::new(down, Vec3::Y), &lay, rng);
        last = vec![m];
    }
    let free = rack.free_units();
    blanks(&mut rack, &free, false, 0.15, &last, rng);
    let mut a = rack.a;
    a.name = format!(
        "Open {} rack {units}U, {}, {fields} patch field{}",
        if two_post { "two-post" } else { "four-post" },
        finish.name(),
        if fields == 1 { "" } else { "s" }
    );
    a
}

fn rails_after(front: &[usize], rear: &[usize], k: usize) -> Vec<usize> {
    vec![front[k], rear[k]]
}

fn mirrored(mut part: Part) -> Part {
    part.transform(Affine3A::from_scale(Vec3::new(-1.0, 1.0, 1.0)));
    part
}
