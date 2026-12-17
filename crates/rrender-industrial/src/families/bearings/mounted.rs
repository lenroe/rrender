use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::rolling::{Ring, add_ring_at};
use super::toolkit::{grease_nipple, grease_nipple_height, polar_frame, revolve_arc, set_screw_end};
use super::{MM, ground, housing_paint, nipple_finish, seal_rubber, turned};
use crate::families::screws::hex_head;
use crate::finish::{self, Grain};
use crate::mesh::{
    Corner, LAY_FLAT, Shape, arc, circle, circle_at, convex_hull, plate_xz, prism, radial, revolve_closed, rounded, rounded_rect,
    segments_for, tube,
};
use crate::metric::Metric;
use crate::{Joint, Part, hull, metric};

const INSERTS: [(f32, f32, f32, f32, f32); 12] = [
    (12.0, 47.0, 31.0, 17.0, 5.0),
    (15.0, 47.0, 31.0, 17.0, 5.0),
    (17.0, 47.0, 31.0, 17.0, 5.0),
    (20.0, 47.0, 31.0, 17.0, 5.0),
    (25.0, 52.0, 34.1, 17.0, 6.0),
    (30.0, 62.0, 38.1, 19.0, 6.0),
    (35.0, 72.0, 42.9, 20.0, 8.0),
    (40.0, 80.0, 49.2, 21.0, 8.0),
    (45.0, 85.0, 49.2, 22.0, 8.0),
    (50.0, 90.0, 51.6, 22.0, 10.0),
    (55.0, 100.0, 55.6, 25.0, 10.0),
    (60.0, 110.0, 65.1, 27.0, 10.0),
];

fn insert_code(i: usize) -> usize {
    [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12][i]
}

fn insert_bearing(part: &mut Part, rng: &mut Rng, row: (f32, f32, f32, f32, f32), at: Affine3A) {
    let (d, outer, b, c, screw) = row;
    let rings = (part.material(ground(rng, false)), part.material(turned(rng, false)));
    let axis = at.transform_vector3(Vec3::Y);
    let inner_link = part.joint("inner_ring", Joint::revolute("turn", 0, 0, axis, at.transform_point3(Vec3::ZERO), -PI..PI));
    let inner_rings = (
        part.material_on(inner_link, part.pieces[rings.0].material.clone()),
        part.material_on(inner_link, part.pieces[rings.1].material.clone()),
    );
    let (ri, ro, hb, hc) = (0.5 * d * MM, 0.5 * outer * MM, 0.5 * b * MM, 0.5 * c * MM);
    let section = ro - ri;
    let land = ri + 0.62 * section;
    let r_ext = ri + 0.3 * section;
    let segments = segments_for(ro).max(64);
    let face = (ro * ro - hc * hc).sqrt();
    let a = (hc / ro).asin();
    let ch = 0.03 * section;
    let mut pts = vec![(Vec2::new(land, -hc), Corner::Chamfer(ch)), (Vec2::new(face, -hc), Corner::Chamfer(ch))];
    pts.extend(arc(Vec2::ZERO, ro, -a, a, 20).into_iter().skip(1).take(19).map(|p| (p, Corner::Sharp)));
    pts.extend([(Vec2::new(face, hc), Corner::Chamfer(ch)), (Vec2::new(land, hc), Corner::Chamfer(ch))]);
    let (points, corners): (Vec<Vec2>, Vec<Corner>) = pts.into_iter().unzip();
    let outer_ring = Ring { profile: rounded(&points, &corners, true), ground: Box::new(move |m: Vec2| m.x > land + 2.0 * ch) };
    add_ring_at(part, &outer_ring, rings, segments, at);
    let (y0, y1) = (-0.42 * 2.0 * hb, 0.58 * 2.0 * hb);
    let ci = 0.08 * (r_ext - ri);
    let inner = Ring {
        profile: rounded(
            &[Vec2::new(ri, y0), Vec2::new(r_ext, y0), Vec2::new(r_ext, y1), Vec2::new(ri, y1)],
            &[Corner::Chamfer(ci), Corner::Chamfer(ci), Corner::Chamfer(ci), Corner::Chamfer(ci)],
            true,
        ),
        ground: Box::new(move |m: Vec2| m.x < ri + 1e-7 || m.x > r_ext - 1e-7),
    };
    add_ring_at(part, &inner, inner_rings, segments, at);
    let flinger = part.material(if rng.chance(0.7) { finish::zinc_plated(rng) } else { finish::black_oxide(rng) });
    let rubber = part.material(seal_rubber(rng));
    let t = 0.04 * c * MM;
    let span = land - r_ext;
    for side in [1.0f32, -1.0] {
        let flip = Affine3A::from_scale(Vec3::new(1.0, side, 1.0));
        let y = hc - 0.6 * t - 0.03 * hc;
        let rib = 0.5 * (r_ext + land);
        let profile = [
            Vec2::new(r_ext + 0.12 * span, y - t),
            Vec2::new(land + 0.02 * span, y - t),
            Vec2::new(land + 0.02 * span, y),
            Vec2::new(rib + 0.08 * span, y),
            Vec2::new(rib, y + 0.6 * t),
            Vec2::new(rib - 0.08 * span, y),
            Vec2::new(r_ext + 0.12 * span, y),
        ];
        part.add(flinger, &revolve_closed(&profile, segments).transformed(at * flip));
        part.add(
            rubber,
            &tube(r_ext - 0.002 * span, r_ext + 0.14 * span, y - 3.0 * t, y - 0.3 * t, 0.2 * t, segments).transformed(at * flip),
        );
    }
    let screw_m = part.material_on(inner_link, finish::black_oxide(rng));
    let size = metric::size(screw).unwrap_or(&metric::SIZES[5]);
    let ys = screw_height(row);
    for theta in [FRAC_PI_2 - PI / 3.0, FRAC_PI_2 + PI / 3.0] {
        let place = at
            * polar_frame(theta)
            * Affine3A::from_translation(Vec3::new(0.0, ys, r_ext + 0.02 * MM))
            * Affine3A::from_rotation_x(FRAC_PI_2);
        part.add(screw_m, &set_screw_end(screw * MM, size.key * MM, 0.6 * (r_ext - ri)).transformed(place));
    }
    for h in hull::ring(r_ext, ro, -hc, hc, 8) {
        part.hull(hull::transformed(&h, at));
    }
    for h in hull::ring(ri, r_ext, y0, y1, 8) {
        part.hull_on(inner_link, hull::transformed(&h, at));
    }
}

fn screw_height(row: (f32, f32, f32, f32, f32)) -> f32 {
    let (b, c) = (row.2 * MM, row.3 * MM);
    let (hc, y1) = (0.5 * c, 0.58 * b);
    0.5 * (hc + y1) + 0.1 * (y1 - hc)
}

const PILLOW: [(f32, f32, f32, f32, f32, f32); 12] = [
    (30.2, 127.0, 95.0, 38.0, 14.0, 13.0),
    (30.2, 127.0, 95.0, 38.0, 14.0, 13.0),
    (30.2, 127.0, 95.0, 38.0, 14.0, 13.0),
    (33.3, 127.0, 95.0, 38.0, 14.0, 13.0),
    (36.5, 140.0, 105.0, 38.0, 15.0, 13.0),
    (42.9, 165.0, 121.0, 48.0, 17.0, 17.0),
    (47.6, 167.0, 127.0, 48.0, 18.0, 17.0),
    (49.2, 184.0, 137.0, 54.0, 18.0, 17.0),
    (54.0, 190.0, 146.0, 54.0, 20.0, 17.0),
    (57.2, 206.0, 159.0, 60.0, 21.0, 20.0),
    (63.5, 219.0, 171.0, 60.0, 23.0, 20.0),
    (69.8, 241.0, 184.0, 70.0, 25.0, 20.0),
];
const SQUARE: [(f32, f32, f32); 12] = [
    (86.0, 64.0, 12.0),
    (86.0, 64.0, 12.0),
    (86.0, 64.0, 12.0),
    (86.0, 64.0, 12.0),
    (95.0, 70.0, 12.0),
    (108.0, 83.0, 12.0),
    (117.0, 92.0, 14.0),
    (130.0, 102.0, 16.0),
    (137.0, 105.0, 16.0),
    (143.0, 111.0, 16.0),
    (162.0, 130.0, 19.0),
    (175.0, 143.0, 19.0),
];
const OVAL: [(f32, f32, f32); 12] = [
    (113.0, 90.0, 60.0),
    (113.0, 90.0, 60.0),
    (113.0, 90.0, 60.0),
    (113.0, 90.0, 60.0),
    (130.0, 99.0, 70.0),
    (148.0, 117.0, 83.0),
    (161.0, 130.0, 96.0),
    (175.0, 144.0, 105.0),
    (188.0, 148.0, 111.0),
    (197.0, 157.0, 116.0),
    (224.0, 184.0, 133.0),
    (250.0, 202.0, 142.0),
];

fn machined_sole(outline: &[Vec2], holes: &[Vec<Vec2>], t: f32) -> Shape {
    plate_xz(outline, holes, 0.0, t, 0.0)
}

fn slot(x: f32, z: f32, length: f32, width: f32) -> Vec<Vec2> {
    let half = 0.5 * (length - width).max(0.0);
    crate::mesh::slot(Vec2::new(x - half, z), Vec2::new(x + half, z), 0.5 * width, 16)
}

pub fn mounted_unit(rng: &mut Rng) -> Part {
    MountedUnit::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MountedHousing {
    Pillow,
    Square,
    Oval,
}

#[derive(Clone, Debug)]
pub struct MountedUnit {
    pub shaft: f32,
    pub housing: MountedHousing,
    pub ring: f32,
}

impl MountedUnit {
    pub fn sample(rng: &mut Rng) -> Self {
        let weights = [1.0, 1.0, 1.0, 3.0, 3.0, 3.0, 3.0, 3.0, 2.0, 2.0, 1.0, 1.0];
        let shaft = INSERTS[rng.weighted_index(&weights)].0;
        let housing = *rng.choose(&[
            MountedHousing::Pillow,
            MountedHousing::Pillow,
            MountedHousing::Pillow,
            MountedHousing::Square,
            MountedHousing::Oval,
        ]);
        Self { shaft, housing, ring: rng.range(&(1.18..1.32)) }
    }

    pub fn with_bore(d: f32, housing: MountedHousing, rng: &mut Rng) -> Option<Self> {
        INSERTS.iter().any(|r| r.0 == d).then(|| Self { shaft: d, housing, ring: rng.range(&(1.18..1.32)) })
    }

    fn row(&self) -> usize {
        INSERTS.iter().position(|r| r.0 == self.shaft).expect("a UC 2xx shaft size")
    }

    fn ring_width(&self) -> f32 {
        let insert = INSERTS[self.row()];
        let clear = screw_height(insert) - 0.5 * insert.4 * MM - 0.6 * MM;
        let width = (insert.3 * MM * self.ring).min(2.0 * clear);
        if self.housing == MountedHousing::Pillow { width } else { width.max(1.2 * (0.16 * insert.1 * MM + 6.0 * MM)) }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        build_mounted_unit(self, rng)
    }

    pub fn center(&self) -> Vec3 {
        match self.housing {
            MountedHousing::Pillow => Vec3::new(0.0, PILLOW[self.row()].0 * MM, 0.0),
            _ => Vec3::new(0.0, 0.5 * self.ring_width(), 0.0),
        }
    }

    pub fn axis(&self) -> Vec3 {
        if self.housing == MountedHousing::Pillow { Vec3::Z } else { Vec3::Y }
    }

    pub fn pillow_base(&self) -> Option<(f32, f32, f32)> {
        let (_, len, _, a, h1, _) = PILLOW[self.row()];
        (self.housing == MountedHousing::Pillow).then_some((h1 * MM, len * MM, a * MM))
    }

    pub fn bolt_holes(&self) -> (Vec<Vec3>, f32) {
        let i = self.row();
        match self.housing {
            MountedHousing::Pillow => {
                let (_, _, j, _, _, n) = PILLOW[i];
                (vec![Vec3::new(-0.5 * j * MM, 0.0, 0.0), Vec3::new(0.5 * j * MM, 0.0, 0.0)], n * MM)
            }
            MountedHousing::Square => {
                let (_, j, hole) = SQUARE[i];
                let s = 0.5 * j * MM;
                (vec![Vec3::new(s, 0.0, s), Vec3::new(-s, 0.0, s), Vec3::new(-s, 0.0, -s), Vec3::new(s, 0.0, -s)], hole * MM)
            }
            MountedHousing::Oval => {
                let (len, j, _) = OVAL[i];
                (vec![Vec3::new(-0.5 * j * MM, 0.0, 0.0), Vec3::new(0.5 * j * MM, 0.0, 0.0)], (0.12 * len * MM).clamp(12.0 * MM, 19.0 * MM))
            }
        }
    }
}

fn build_mounted_unit(spec: &MountedUnit, rng: &mut Rng) -> Part {
    let i = spec.row();
    let style = match spec.housing {
        MountedHousing::Pillow => "UCP",
        MountedHousing::Square => "UCF",
        MountedHousing::Oval => "UCFL",
    };
    let code = insert_code(i);
    let mut part = Part::new("mounted_bearing_unit", format!("{style}2{code:02}"));
    let paint = part.material(housing_paint(rng));
    let machined = part.material(finish::machined_cast_iron(rng, Grain::U));
    let insert = INSERTS[i];
    let ro = 0.5 * insert.1 * MM;
    let wall = 0.14 * insert.1 * MM + 3.0 * MM;
    let rb = ro + wall;
    let nipple_scale = if insert.0 >= 35.0 { 1.33 } else { 1.0 };
    let nipple_m = part.material(nipple_finish(rng));
    if style == "UCP" {
        let (h, len, j, a, h1, n) = PILLOW[i];
        let (h, len, j, a, h1, n) = (h * MM, len * MM, j * MM, a * MM, h1 * MM, n * MM);
        let rb = rb.min(h - 1.0 * MM);
        let ring_w = spec.ring_width();
        let base = rounded_rect(Vec2::new(len, a), 0.3 * a);
        let slots = vec![slot(-0.5 * j, 0.0, 1.45 * n, n), slot(0.5 * j, 0.0, 1.45 * n, n)];
        let sole = 0.4 * MM;
        part.add(machined, &machined_sole(&base, &slots, sole));
        part.add(paint, &plate_xz(&base, &slots, sole, h1, 0.12 * h1));
        let foot = 0.3 * len;
        let drop = 0.95 * 0.5 * (ro + rb);
        let top = 0.9 * (rb * rb - drop * drop).max(0.0).sqrt();
        let y_top = h - drop;
        let mut side = Vec::new();
        for k in 0..=10 {
            let t = k as f32 / 10.0;
            let y = (h1 - 0.5 * MM) + (y_top - (h1 - 0.5 * MM)) * t;
            let x = foot + (top - foot) * (1.0 - (1.0 - t).powi(2));
            side.push(Vec2::new(x, y));
        }
        let mut outline: Vec<Vec2> = side.iter().map(|p| Vec2::new(-p.x, p.y)).rev().collect();
        outline.extend(side.iter().copied());
        outline.reverse();
        let pedestal_w = 0.86 * ring_w;
        part.add(paint, &prism(&outline, &[], -0.5 * pedestal_w, 0.5 * pedestal_w, 0.08 * pedestal_w));
        let to_z = Affine3A::from_translation(Vec3::new(0.0, h, 0.0)) * Affine3A::from_rotation_x(FRAC_PI_2);
        let chamfer = 0.12 * wall;
        let ring = Ring {
            profile: rounded(
                &[Vec2::new(ro, -0.5 * ring_w), Vec2::new(rb, -0.5 * ring_w), Vec2::new(rb, 0.5 * ring_w), Vec2::new(ro, 0.5 * ring_w)],
                &[Corner::Chamfer(0.3 * chamfer), Corner::Fillet(chamfer), Corner::Fillet(chamfer), Corner::Chamfer(0.3 * chamfer)],
                true,
            ),
            ground: Box::new(move |m: Vec2| m.x < ro + 0.5 * chamfer),
        };
        add_ring_at(&mut part, &ring, (machined, paint), segments_for(rb).max(64), to_z);
        let boss_top = h + rb + 1.5 * MM;
        part.add(paint, &crate::mesh::cylinder(4.5 * MM * nipple_scale, h + rb - 3.0 * MM, boss_top, 0.6 * MM, 24));
        part.add(nipple_m, &grease_nipple(nipple_scale).transformed(Affine3A::from_translation(Vec3::new(0.0, boss_top, 0.0))));
        insert_bearing(&mut part, rng, insert, to_z);
        part.hull(hull::cuboid(Vec3::new(-0.5 * len, 0.0, -0.5 * a), Vec3::new(0.5 * len, h1, 0.5 * a)));
        part.hull(hull::prism(&outline, -0.5 * pedestal_w, 0.5 * pedestal_w));
        part.hulls(hull::ring(ro, rb, -0.5 * ring_w, 0.5 * ring_w, 8).into_iter().map(|p| hull::transformed(&p, to_z)));
        part.hull(hull::cylinder(4.0 * MM * nipple_scale, h + rb - 2.0 * MM, boss_top + grease_nipple_height(nipple_scale)));
        part.symmetry(Symmetry::none());
    } else {
        let square = style == "UCF";
        let (outline, holes_at, hole_d): (Vec<Vec2>, Vec<Vec2>, f32) = if square {
            let (side, j, hole) = SQUARE[i];
            let (side, j) = (side * MM, j * MM);
            let s = 0.5 * j;
            (
                rounded_rect(Vec2::splat(side), 0.2 * side),
                vec![Vec2::new(s, s), Vec2::new(-s, s), Vec2::new(-s, -s), Vec2::new(s, -s)],
                hole * MM,
            )
        } else {
            let (len, j, width) = OVAL[i];
            let (len, j, width) = (len * MM, j * MM, width * MM);
            let lobe = 0.5 * len - 0.5 * j;
            let mut pts = circle(0.5 * width, 64);
            for x in [-0.5 * j, 0.5 * j] {
                pts.extend(circle_at(Vec2::new(x, 0.0), lobe, 32));
            }
            (convex_hull(&pts), vec![Vec2::new(-0.5 * j, 0.0), Vec2::new(0.5 * j, 0.0)], (0.12 * len).clamp(12.0 * MM, 19.0 * MM))
        };
        let tf = 0.16 * insert.1 * MM + 6.0 * MM;
        let web = 0.6 * tf;
        let pad_r = 0.95 * hole_d;
        let holes: Vec<Vec<Vec2>> = holes_at.iter().map(|c| circle_at(*c, 0.5 * hole_d, 32)).collect();
        let sole = 0.4 * MM;
        part.add(machined, &machined_sole(&outline, &holes, sole));
        part.add(paint, &plate_xz(&outline, &holes, sole, web, 0.1 * web));
        for c in &holes_at {
            let pad = tube(0.5 * hole_d, pad_r, sole, tf, 0.08 * tf, 40);
            part.add(paint, &pad.transformed(Affine3A::from_translation(Vec3::new(c.x, 0.0, c.y))));
        }
        let height = spec.ring_width();
        let center = 0.5 * height;
        let at = Affine3A::from_translation(Vec3::new(0.0, center, 0.0));
        let chamfer = 0.15 * wall;
        let body = Ring {
            profile: rounded(
                &[Vec2::new(ro, -center), Vec2::new(rb, -center), Vec2::new(rb, center), Vec2::new(ro, center)],
                &[Corner::Chamfer(0.3 * chamfer), Corner::Sharp, Corner::Fillet(chamfer), Corner::Chamfer(0.3 * chamfer)],
                true,
            ),
            ground: Box::new(move |m: Vec2| m.x < ro + 0.5 * chamfer || m.y < -center + 1e-7),
        };
        add_ring_at(&mut part, &body, (machined, paint), segments_for(rb).max(64), at);
        let side_angle = if square { 0.0 } else { FRAC_PI_2 };
        let place = polar_frame(side_angle)
            * Affine3A::from_translation(Vec3::new(0.0, center + 0.15 * height, rb - 1.0 * MM))
            * Affine3A::from_rotation_x(FRAC_PI_2);
        part.add(paint, &crate::mesh::cylinder(4.5 * MM * nipple_scale, -1.5 * MM, 2.5 * MM, 0.6 * MM, 24).transformed(place));
        part.add(nipple_m, &grease_nipple(nipple_scale).transformed(place * Affine3A::from_translation(Vec3::new(0.0, 2.5 * MM, 0.0))));
        insert_bearing(&mut part, rng, insert, at);
        part.hull(hull::prism(&convex_hull(&outline), 0.0, web).into_iter().map(|p| Vec3::new(p.x, p.z, p.y)).collect());
        part.hulls(hull::ring(ro, rb, 0.0, height, 8));
        for c in &holes_at {
            part.hull(hull::transformed(&hull::cylinder(pad_r, 0.0, tf), Affine3A::from_translation(Vec3::new(c.x, 0.0, c.y))));
        }
        part.hull(hull::transformed(&hull::cylinder(4.0 * MM * nipple_scale, 0.0, 2.5 * MM + grease_nipple_height(nipple_scale)), place));
        part.symmetry(Symmetry::none());
    }
    part
}

pub fn plummer_block(rng: &mut Rng) -> Part {
    PlummerBlockHousing::sample(rng).build(rng)
}

type PlummerRow = (&'static str, f32, f32, f32, f32, f32, f32, f32);
const PLUMMER_SIZES: [PlummerRow; 9] = [
    ("SN 505", 52.0, 20.0, 40.0, 165.0, 130.0, 46.0, 10.0),
    ("SN 506", 62.0, 25.0, 50.0, 185.0, 150.0, 52.0, 12.0),
    ("SN 507", 72.0, 30.0, 50.0, 185.0, 150.0, 52.0, 12.0),
    ("SN 508", 80.0, 35.0, 60.0, 205.0, 170.0, 60.0, 12.0),
    ("SN 509", 85.0, 40.0, 60.0, 205.0, 170.0, 60.0, 12.0),
    ("SN 510", 90.0, 45.0, 60.0, 205.0, 170.0, 60.0, 12.0),
    ("SN 511", 100.0, 50.0, 70.0, 255.0, 210.0, 70.0, 16.0),
    ("SN 512", 110.0, 55.0, 70.0, 255.0, 210.0, 70.0, 16.0),
    ("SN 513", 120.0, 60.0, 80.0, 275.0, 230.0, 80.0, 16.0),
];

#[derive(Clone, Debug)]
pub struct PlummerBlockHousing {
    pub designation: &'static str,
    pub nipple: bool,
}

impl PlummerBlockHousing {
    pub fn sample(rng: &mut Rng) -> Self {
        let designation = rng.choose(&PLUMMER_SIZES).0;
        Self { designation, nipple: rng.chance(0.6) }
    }

    pub fn for_bearing(outer: f32, rng: &mut Rng) -> Option<Self> {
        let row = PLUMMER_SIZES.iter().find(|r| r.1 == outer)?;
        Some(Self { designation: row.0, nipple: rng.chance(0.6) })
    }

    pub fn for_shaft(d: f32, rng: &mut Rng) -> Option<Self> {
        let row = PLUMMER_SIZES.iter().find(|r| r.2 == d)?;
        Some(Self { designation: row.0, nipple: rng.chance(0.6) })
    }

    fn row(&self) -> PlummerRow {
        *PLUMMER_SIZES.iter().find(|r| r.0 == self.designation).expect("an SN designation")
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        build_plummer_block(self, rng)
    }

    pub fn center_height(&self) -> f32 {
        self.row().3 * MM
    }

    pub fn bearing_seat(&self) -> f32 {
        self.row().1 * MM
    }

    pub fn shaft(&self) -> f32 {
        self.row().2 * MM
    }

    pub fn bolt_holes(&self) -> [Vec3; 2] {
        let j = self.row().5 * MM;
        [Vec3::new(-0.5 * j, 0.0, 0.0), Vec3::new(0.5 * j, 0.0, 0.0)]
    }
}

fn build_plummer_block(spec: &PlummerBlockHousing, rng: &mut Rng) -> Part {
    let (designation, outer, shaft, h, len, j, a, bolt) = spec.row();
    let mut part = Part::new("plummer_block_housing", designation.to_string());
    let paint = part.material(housing_paint(rng));
    let machined = part.material(finish::machined_cast_iron(rng, Grain::U));
    let (ro, rs, h, len, j, a) = (0.5 * outer * MM, 0.5 * shaft * MM, h * MM, len * MM, j * MM, a * MM);
    let wall = 0.12 * outer * MM + 4.0 * MM;
    let rc = ro + wall;
    let h1 = 0.42 * h;
    let width = 0.92 * a;
    let base = rounded_rect(Vec2::new(len, a), 0.12 * a);
    let n = (0.22 * a).max(12.0 * MM);
    let slots = vec![slot(-0.5 * j, 0.0, 1.35 * n, n), slot(0.5 * j, 0.0, 1.35 * n, n)];
    let sole = 0.4 * MM;
    part.add(machined, &machined_sole(&base, &slots, sole));
    part.add(paint, &plate_xz(&base, &slots, sole, h1, 0.06 * h1));
    let to_z = Affine3A::from_rotation_x(FRAC_PI_2);
    let collar = rs + 0.45 * (ro - rs) + 3.0 * MM;
    let reach = 0.5 * width + 0.12 * a;
    let segments = segments_for(collar).max(48);
    let bore = rs + 0.32 * (collar - rs);
    let ear = rc + 1.6 * bolt * MM;
    let mut lower_pts = vec![
        (Vec2::new(-0.3 * len, h1 - 0.5 * MM), Corner::Sharp),
        (Vec2::new(0.3 * len, h1 - 0.5 * MM), Corner::Sharp),
        (Vec2::new(ear, h), Corner::Fillet(0.2 * bolt * MM)),
    ];
    lower_pts.extend(arc(Vec2::new(0.0, h), bore, 0.0, -PI, 24).into_iter().map(|p| (p, Corner::Sharp)));
    lower_pts.push((Vec2::new(-ear, h), Corner::Fillet(0.2 * bolt * MM)));
    let (points, corners): (Vec<Vec2>, Vec<Corner>) = lower_pts.into_iter().unzip();
    let lower = rounded(&points, &corners, true);
    part.add(paint, &prism(&lower, &[], -0.5 * width, 0.5 * width, 0.06 * width));
    let split = 0.25 * MM;
    let ear_h = 0.32 * rc;
    let cap_w = 0.8 * width;
    for sign in [1.0f32, -1.0] {
        let x0 = sign * 0.7 * rc;
        let x1 = sign * ear;
        let block = rounded(
            &[
                Vec2::new(x0.min(x1), h + split),
                Vec2::new(x0.max(x1), h + split),
                Vec2::new(x0.max(x1), h + split + ear_h),
                Vec2::new(x0.min(x1), h + split + ear_h),
            ],
            &[Corner::Sharp, Corner::Sharp, Corner::Fillet(0.3 * ear_h), Corner::Fillet(0.3 * ear_h)],
            true,
        );
        part.add(paint, &prism(&block, &[], -0.5 * cap_w, 0.5 * cap_w, 0.06 * cap_w));
    }
    let mut dome: Vec<Vec2> = arc(Vec2::new(0.0, h + split), rc, 0.0, PI, 40);
    dome.extend(arc(Vec2::new(0.0, h + split), bore, PI, 0.0, 20));
    part.add(paint, &prism(&dome, &[], -0.5 * width, 0.5 * width, 0.05 * width));
    for side in [1.0f32, -1.0] {
        let mirror = Affine3A::from_translation(Vec3::new(0.0, h, 0.0)) * Affine3A::from_scale(Vec3::new(1.0, 1.0, side)) * to_z;
        part.add(paint, &tube(rs + 0.3 * (collar - rs), collar, 0.4 * width, reach, 0.08 * (collar - rs), segments).transformed(mirror));
    }
    let seal = part.material(seal_rubber(rng));
    let seal_profile = [
        Vec2::new(rs, -reach + 1.5 * MM),
        Vec2::new(rs + 0.32 * (collar - rs), -reach + 1.5 * MM),
        Vec2::new(rs + 0.32 * (collar - rs), reach - 1.5 * MM),
        Vec2::new(rs, reach - 1.5 * MM),
    ];
    part.add(
        seal,
        &revolve_closed(&rounded(&seal_profile, &[Corner::Fillet(1.0 * MM); 4], true), segments)
            .transformed(Affine3A::from_translation(Vec3::new(0.0, h, 0.0)) * to_z),
    );
    let size = metric::size(bolt).unwrap_or(&metric::SIZES[8]);
    let bolt_m = part.material(finish::fastener(rng, Grain::None).1);
    let ear_top = h + split + ear_h;
    let head = hex_head(size, rng);
    let bolt_x = 0.5 * (rc + ear) + 0.1 * bolt * MM;
    for x in [-bolt_x, bolt_x] {
        part.add(bolt_m, &head.shape.clone().transformed(Affine3A::from_translation(Vec3::new(x, ear_top, 0.0))));
    }
    let top = h + split + rc;
    let boss = (5.0 * MM, 2.0 * MM);
    part.add(paint, &crate::mesh::cylinder(boss.0 * 1.4, top - 3.0 * MM, top + boss.1, 0.6 * MM, 32));
    let lube_top = top + boss.1;
    let fitting_m = part.material(nipple_finish(rng));
    let fitting_height = if spec.nipple {
        part.add(fitting_m, &grease_nipple(1.0).transformed(Affine3A::from_translation(Vec3::new(0.0, lube_top, 0.0))));
        grease_nipple_height(1.0)
    } else {
        let plug = Metric::of(10.0);
        part.add(fitting_m, &hex_head(plug, rng).shape.transformed(Affine3A::from_translation(Vec3::new(0.0, lube_top, 0.0))));
        plug.hex_head * MM
    };

    part.hull(hull::cuboid(Vec3::new(-0.5 * len, 0.0, -0.5 * a), Vec3::new(0.5 * len, h1, 0.5 * a)));
    for sign in [1.0f32, -1.0] {
        let half: Vec<Vec2> = [Vec2::new(0.3 * len, h1), Vec2::new(ear, h), Vec2::new(bore, h), Vec2::new(bore, h1)]
            .iter()
            .map(|p| Vec2::new(sign * p.x, p.y))
            .collect();
        part.hull(hull::prism(&half, -0.5 * width, 0.5 * width));
        let (x0, x1) = (sign * 0.7 * rc, sign * ear);
        part.hull(hull::cuboid(Vec3::new(x0.min(x1), h, -0.5 * cap_w), Vec3::new(x0.max(x1), ear_top + size.hex_head * MM, 0.5 * cap_w)));
    }
    let around = Affine3A::from_translation(Vec3::new(0.0, h, 0.0)) * to_z;
    part.hulls(hull::ring(bore, rc, -0.5 * width, 0.5 * width, 10).into_iter().map(|p| hull::transformed(&p, around)));
    for side in [1.0f32, -1.0] {
        let at = Affine3A::from_translation(Vec3::new(0.0, h, 0.0)) * Affine3A::from_scale(Vec3::new(1.0, 1.0, side)) * to_z;
        part.hulls(hull::ring(rs, collar, 0.4 * width, reach, 8).into_iter().map(|p| hull::transformed(&p, at)));
    }
    part.hull(hull::cylinder(boss.0 * 1.4, top - 3.0 * MM, lube_top + fitting_height));
    part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
    part
}

pub fn adapter_sleeve(rng: &mut Rng) -> Part {
    AdapterSleeve::sample(rng).build(rng)
}

type SleeveRow = (&'static str, f32, f32, f32, f32, f32, f32);
const SLEEVE_SIZES: [SleeveRow; 14] = [
    ("H 204", 20.0, 17.0, 24.0, 32.0, 6.0, 1.0),
    ("H 205", 25.0, 20.0, 26.0, 38.0, 7.0, 1.5),
    ("H 206", 30.0, 25.0, 27.0, 45.0, 7.0, 1.5),
    ("H 207", 35.0, 30.0, 29.0, 52.0, 8.0, 1.5),
    ("H 208", 40.0, 35.0, 31.0, 58.0, 9.0, 1.5),
    ("H 209", 45.0, 40.0, 33.0, 65.0, 10.0, 1.5),
    ("H 210", 50.0, 45.0, 35.0, 70.0, 11.0, 1.5),
    ("H 211", 55.0, 50.0, 37.0, 75.0, 11.0, 2.0),
    ("H 212", 60.0, 55.0, 38.0, 80.0, 11.0, 2.0),
    ("H 305", 25.0, 20.0, 35.0, 38.0, 7.0, 1.5),
    ("H 306", 30.0, 25.0, 37.0, 45.0, 7.0, 1.5),
    ("H 308", 40.0, 35.0, 46.0, 58.0, 9.0, 1.5),
    ("H 310", 50.0, 45.0, 50.0, 70.0, 11.0, 1.5),
    ("H 2308", 40.0, 35.0, 59.0, 58.0, 9.0, 1.5),
];

#[derive(Clone, Debug)]
pub struct AdapterSleeve {
    pub designation: &'static str,
    pub alone: bool,
}

impl AdapterSleeve {
    pub fn sample(rng: &mut Rng) -> Self {
        let designation = rng.choose(&SLEEVE_SIZES).0;
        Self { designation, alone: rng.chance(0.15) }
    }

    pub fn for_shaft(d: f32, rng: &mut Rng) -> Option<Self> {
        let rows: Vec<_> = SLEEVE_SIZES.iter().filter(|r| r.2 == d).collect();
        let row = if rows.len() > 1 && rng.chance(0.3) { rows[1] } else { *rows.first()? };
        Some(Self { designation: row.0, alone: false })
    }

    fn row(&self) -> SleeveRow {
        *SLEEVE_SIZES.iter().find(|r| r.0 == self.designation).expect("an H 2xx/3xx designation")
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        build_adapter_sleeve(self, rng)
    }

    pub fn shaft(&self) -> f32 {
        self.row().2 * MM
    }

    pub fn bearing_bore(&self) -> f32 {
        self.row().1 * MM
    }

    pub fn length(&self) -> f32 {
        self.row().3 * MM
    }
}

fn build_adapter_sleeve(spec: &AdapterSleeve, rng: &mut Rng) -> Part {
    let (designation, d, d1, b1, nut_d, nut_b, pitch) = spec.row();
    let alone = spec.alone;
    let nut_no = (d / 5.0) as u32;
    let name = if alone { format!("{designation} sleeve") } else { format!("{designation} (with KM {nut_no}, MB {nut_no})") };
    let mut part = Part::new("adapter_sleeve", name);
    let sleeve_m = part.material(if rng.chance(0.6) { finish::phosphated(rng) } else { finish::machined_steel(rng, Grain::U) });
    let (r_big, r_in, len) = (0.5 * d * MM, 0.5 * d1 * MM, b1 * MM);
    let (nut_r, nut_h) = (0.5 * nut_d * MM, nut_b * MM);
    let washer_t = (0.04 * d + 0.6).min(1.8) * MM;
    let thread_len = nut_h + washer_t + 1.5 * MM;
    let thread_r = r_big;
    let taper_top = len - thread_len;
    let r_top = r_big - taper_top / 24.0;
    let c = 0.12 * (r_big - r_in);
    let section = rounded(
        &[
            Vec2::new(r_in, 0.0),
            Vec2::new(r_big, 0.0),
            Vec2::new(r_top, taper_top),
            Vec2::new(thread_r - 0.2 * MM, taper_top + 0.6 * MM),
            Vec2::new(thread_r - 0.2 * MM, len),
            Vec2::new(r_in, len),
        ],
        &[Corner::Chamfer(0.5 * c), Corner::Chamfer(c), Corner::Sharp, Corner::Sharp, Corner::Chamfer(c), Corner::Chamfer(0.5 * c)],
        true,
    );
    let gap = (1.0 * MM + 0.02 * d * MM) / r_big;
    let segments = segments_for(nut_r).max(64);
    part.add(sleeve_m, &revolve_arc(&section, 0.5 * gap, TAU - 0.5 * gap, segments));
    part.hulls(hull::ring(r_in, r_big, 0.0, len, 8));
    if !alone {
        let back_off = Joint::screw("nut", 0, 0, Vec3::Y, Vec3::ZERO, pitch * MM, 0.0..TAU);
        let nut_link = part.joint("lock_nut", back_off);
        let nut_m =
            part.material_on(nut_link, if rng.chance(0.6) { finish::phosphated(rng) } else { finish::machined_steel(rng, Grain::U) });
        let y0 = len - nut_h + 0.3 * MM;
        let ch = 0.08 * nut_h;
        let profile = crate::mesh::densify(
            &[
                Vec2::new(thread_r, y0),
                Vec2::new(nut_r - ch, y0),
                Vec2::new(nut_r, y0 + ch),
                Vec2::new(nut_r, y0 + nut_h - 2.0 * ch),
                Vec2::new(nut_r - 2.0 * ch, y0 + nut_h),
                Vec2::new(thread_r, y0 + nut_h),
            ],
            0.5 * ch,
            false,
        );
        let slot_half = (0.1 * nut_d * MM).max(2.0 * MM) / nut_r * 0.5;
        let slot_depth = 0.07 * nut_d * MM + 0.8 * MM;
        let nut_segments = 192;
        let nut = radial(profile.len(), nut_segments, true, |theta, i| {
            let p = profile[i];
            let a = (theta / FRAC_PI_2 + 0.5).rem_euclid(1.0) - 0.5;
            let in_slot = (a * FRAC_PI_2).abs() < slot_half;
            if in_slot && p.x > thread_r + 1e-7 { Vec2::new(p.x.min(nut_r - slot_depth), p.y) } else { p }
        });
        part.add(nut_m, &nut);
        let washer_m = part.material(if rng.chance(0.5) { finish::zinc_plated(rng) } else { finish::machined_steel(rng, Grain::None) });
        let tabs = 13 + (d / 10.0) as u32;
        let outer_r = nut_r + 0.04 * nut_d * MM;
        let tab_root = nut_r - 0.08 * nut_d * MM;
        let mut outline = Vec::new();
        for k in 0..tabs {
            let a0 = TAU * k as f32 / tabs as f32;
            let w = TAU / tabs as f32;
            for (f, r) in [(0.0, tab_root), (0.12, tab_root), (0.22, outer_r), (0.78, outer_r), (0.88, tab_root)] {
                outline.push(Vec2::from_angle(a0 + w * f) * r);
            }
        }
        let tongue = 0.5 * gap * r_big * 0.8;
        let mut hole: Vec<Vec2> =
            (0..64).map(|k| Vec2::from_angle(0.12 + (TAU - 0.24) * k as f32 / 63.0) * (thread_r + 0.1 * MM)).collect();
        hole.extend([Vec2::new(thread_r - 0.8 * MM, -tongue), Vec2::new(thread_r - 0.8 * MM, tongue)]);
        let washer = prism(&outline, &[hole], 0.0, washer_t, 0.0);
        part.add(washer_m, &washer.transformed(Affine3A::from_translation(Vec3::new(0.0, y0 - washer_t - 0.05 * MM, 0.0)) * LAY_FLAT));
        for h in hull::ring(thread_r, nut_r, y0, y0 + nut_h, 8) {
            part.hull_on(nut_link, h);
        }
        part.hulls(hull::ring(thread_r, outer_r, y0 - washer_t, y0, 8));
    }
    part.symmetry(Symmetry::none());
    part
}
