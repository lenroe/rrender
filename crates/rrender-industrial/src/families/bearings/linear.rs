use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::rolling::{Ring, add_ring_at};
use super::toolkit::{BarHole, ball, bar, grease_nipple, grease_nipple_height, polar, set_screw_end};
use super::{MM, ground, nipple_finish, seal_rubber, turned};
use crate::finish::{self, Grain};
use crate::mesh::{
    Corner, LAY_FLAT, Shape, arc, circle, circle_at, cuboid, gcd, plate_xz, polygon_radius, radial, revolve, revolve_closed, rounded,
    rounded_rect, segments_for, tube,
};
use crate::{Joint, Part, hull, metric};

fn socket_end(r: f32, key: f32, depth: f32, top: f32, bottom: f32, chamfer: f32) -> Shape {
    let corner = key / 3f32.sqrt();
    let profile = [
        Vec2::new(0.0, bottom),
        Vec2::new(r, bottom),
        Vec2::new(r, top - chamfer),
        Vec2::new(r - chamfer, top),
        Vec2::new(corner * 1.08, top),
        Vec2::new(corner * 1.02, top - 0.06 * key),
        Vec2::new(corner * 1.02, top - depth),
        Vec2::new(0.0, top - depth - 0.3 * key),
    ];
    radial(profile.len(), 48, false, |theta, i| {
        let p = profile[i];
        if i >= 5 && p.x > 0.0 { Vec2::new(p.x.min(polygon_radius(6, 0.5 * key, 0.0, theta)), p.y) } else { p }
    })
}

fn roller_ring(r_in: f32, ro: f32, y0: f32, y1: f32, crown: f32) -> Ring {
    let c = 0.05 * (ro - r_in) + 0.2 * MM;
    let mid = 0.5 * (y0 + y1);
    let half = 0.5 * (y1 - y0);
    let mut pts = vec![(Vec2::new(r_in, y0), Corner::Chamfer(0.5 * c)), (Vec2::new(ro - crown, y0), Corner::Fillet(c))];
    for k in 1..12 {
        let t = -1.0 + 2.0 * k as f32 / 12.0;
        pts.push((Vec2::new(ro - crown * t * t, mid + half * t), Corner::Sharp));
    }
    pts.extend([(Vec2::new(ro - crown, y1), Corner::Fillet(c)), (Vec2::new(r_in, y1), Corner::Chamfer(0.5 * c))]);
    let (points, corners): (Vec<Vec2>, Vec<Corner>) = pts.into_iter().unzip();
    let ground = move |m: Vec2| m.x > ro - crown - 0.5 * c || (m.y - y0).abs() < 1e-7 || (m.y - y1).abs() < 1e-7;
    Ring { profile: rounded(&points, &corners, true), ground: Box::new(ground) }
}

pub fn cam_follower(rng: &mut Rng) -> Part {
    CamFollower::sample(rng).build(rng)
}

const STUDS: [(f32, f32, f32, f32, f32); 11] = [
    (16.0, 11.0, 6.0, 1.0, 28.0),
    (19.0, 11.0, 8.0, 1.25, 32.0),
    (22.0, 12.0, 10.0, 1.0, 36.0),
    (26.0, 12.0, 10.0, 1.0, 36.0),
    (30.0, 14.0, 12.0, 1.5, 40.0),
    (32.0, 14.0, 12.0, 1.5, 40.0),
    (35.0, 18.0, 16.0, 1.5, 52.0),
    (40.0, 20.0, 18.0, 1.5, 58.0),
    (47.0, 24.0, 20.0, 1.5, 66.0),
    (52.0, 24.0, 20.0, 1.5, 66.0),
    (62.0, 29.0, 24.0, 1.5, 80.0),
];
const YOKES: [(f32, f32, f32, f32); 8] = [
    (8.0, 24.0, 15.0, 14.0),
    (10.0, 30.0, 15.0, 14.0),
    (12.0, 32.0, 15.0, 14.0),
    (15.0, 35.0, 19.0, 18.0),
    (17.0, 40.0, 21.0, 20.0),
    (20.0, 47.0, 25.0, 24.0),
    (25.0, 52.0, 25.0, 24.0),
    (30.0, 62.0, 29.0, 28.0),
];

#[derive(Clone, Debug)]
pub struct CamFollower {
    pub stud: bool,
    pub outer: f32,
    pub sealed: bool,
    pub crowned: bool,
}

impl CamFollower {
    pub fn sample(rng: &mut Rng) -> Self {
        let stud = rng.chance(0.6);
        let sealed = rng.chance(0.7);
        let crowned = rng.chance(0.7);
        let outer = if stud { rng.choose(&STUDS).0 } else { rng.choose(&YOKES).1 };
        Self { stud, outer, sealed, crowned }
    }

    pub fn stud(outer: f32, rng: &mut Rng) -> Option<Self> {
        STUDS.iter().any(|s| s.0 == outer).then(|| Self { stud: true, outer, sealed: rng.chance(0.7), crowned: rng.chance(0.7) })
    }

    pub fn yoke(bore: f32, rng: &mut Rng) -> Option<Self> {
        let outer = YOKES.iter().find(|y| y.0 == bore)?.1;
        Some(Self { stud: false, outer, sealed: rng.chance(0.7), crowned: rng.chance(0.7) })
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        build_cam_follower(self, rng)
    }

    pub fn roller(&self) -> (f32, f32) {
        if self.stud {
            let s = STUDS.iter().find(|s| s.0 == self.outer).expect("a KR size");
            (s.0 * MM, s.1 * MM)
        } else {
            let y = YOKES.iter().find(|y| y.1 == self.outer).expect("an NATR size");
            (y.1 * MM, y.3 * MM)
        }
    }

    pub fn seat(&self) -> f32 {
        if self.stud {
            let width = STUDS.iter().find(|s| s.0 == self.outer).expect("a KR size").1 * MM;
            -(0.07 * width + 0.3 * MM)
        } else {
            -0.5 * YOKES.iter().find(|y| y.1 == self.outer).expect("an NATR size").2 * MM
        }
    }

    pub fn stud_thread(&self) -> Option<(f32, f32, f32)> {
        let &(_, width, thread, pitch, total) = STUDS.iter().find(|s| self.stud && s.0 == self.outer)?;
        let c = width * MM;
        Some((thread * MM, pitch * MM, total * MM - 1.14 * c + self.seat()))
    }

    pub fn bore(&self) -> Option<f32> {
        YOKES.iter().find(|y| !self.stud && y.1 == self.outer).map(|y| y.0 * MM)
    }
}

fn build_cam_follower(spec: &CamFollower, rng: &mut Rng) -> Part {
    let CamFollower { stud, sealed, crowned, .. } = *spec;
    let suffix = format!("{}{}", if sealed { " PP" } else { "" }, if crowned { "" } else { " X" });
    let segments = 96;
    if stud {
        let &(outer, width, thread, pitch, total) = STUDS.iter().find(|s| s.0 == spec.outer).expect("a KR size");
        let mut part = Part::new("cam_follower", format!("KR {}{suffix}", outer as u32));
        let rings = (part.material(ground(rng, false)), part.material(turned(rng, false)));
        let stud_m = part.material(if rng.chance(0.6) { finish::black_oxide(rng) } else { finish::machined_steel(rng, Grain::U) });
        let (ro, c, d, p) = (0.5 * outer * MM, width * MM, thread * MM, pitch * MM);
        let r_in = ro - 0.17 * outer * MM;
        let crown = if crowned { 0.006 * ro } else { 0.0 };
        add_ring_at(&mut part, &roller_ring(r_in, ro, 0.0, c, crown), rings, segments, Affine3A::IDENTITY);
        let gap = 0.15 * MM;
        let rh = r_in + 0.35 * (ro - r_in);
        let th = 0.14 * c;
        let size = metric::size(thread).or_else(|| metric::size((thread / 2.0).round() * 2.0)).unwrap_or(&metric::SIZES[6]);
        let key = size.key * MM * 0.8;
        part.add(stud_m, &socket_end(rh, key, 0.5 * th + 0.4 * key, c + gap + th, 0.3 * c, 0.15 * th));
        let plate_t = 0.07 * c + 0.3 * MM;
        let side = part.material(finish::machined_steel(rng, Grain::U));
        part.add(side, &tube(0.5 * d, 0.97 * rh, -plate_t, -gap, 0.2 * plate_t, segments));
        if sealed {
            let lip = part.material(seal_rubber(rng));
            for (y0, y1) in [(c - 0.3 * MM, c + gap + 0.2 * th), (-gap - 0.2 * plate_t, 0.3 * MM)] {
                part.add(lip, &tube(r_in - 0.05 * MM, rh + 0.1 * (ro - r_in), y0, y1, 0.0, segments));
            }
        }
        let stud_len = total * MM - c - th - plate_t;
        let (tip, thread_top) = (-plate_t - stud_len, -plate_t - 0.3 * stud_len);
        part.add(stud_m, &revolve(&[Vec2::new(0.5 * d, thread_top), Vec2::new(0.5 * d, 0.5 * c)], 48));
        let major = 0.5 * d;
        let tip_r = metric::external_minor(d, p) - 0.1 * p;
        let shaped = move |r: f32, y: f32| (major - (major - r) * ((thread_top - y) / (2.0 * p)).clamp(0.0, 1.0)).min(tip_r + (y - tip));
        part.add(stud_m, &metric::external_thread(d, p, tip, thread_top, shaped));
        let small_key = (0.5 * key).max(2.0 * MM).min(0.8 * tip_r);
        part.add(
            stud_m,
            &socket_end(tip_r, small_key, 0.8 * small_key + 1.0 * MM, 0.0, -0.01 * MM, 0.0)
                .transformed(Affine3A::from_translation(Vec3::new(0.0, tip, 0.0)) * Affine3A::from_scale(Vec3::new(1.0, -1.0, 1.0))),
        );
        part.hulls(hull::ring(r_in, ro, 0.0, c, 8));
        part.hull(hull::cylinder(rh, -plate_t, c + gap + th));
        part.hull(hull::cylinder(major, tip, 0.0));
        part.symmetry(Symmetry::cyclic(Vec3::Y, 6));
        part
    } else {
        let &(bore, outer, b, cw) = YOKES.iter().find(|y| y.1 == spec.outer).expect("an NATR size");
        let mut part = Part::new("cam_follower", format!("NATR {}{suffix}", bore as u32));
        let rings = (part.material(ground(rng, false)), part.material(turned(rng, false)));
        let (ri, ro, hb, hc) = (0.5 * bore * MM, 0.5 * outer * MM, 0.5 * b * MM, 0.5 * cw * MM);
        let r_in = ro - 0.2 * outer * MM;
        let r_inner_ring = ri + 0.45 * (r_in - ri);
        let crown = if crowned { 0.006 * ro } else { 0.0 };
        add_ring_at(&mut part, &roller_ring(r_in, ro, -hc, hc, crown), rings, segments, Affine3A::IDENTITY);
        let ci = 0.1 * (r_inner_ring - ri);
        let inner = Ring {
            profile: rounded(
                &[Vec2::new(ri, -hb), Vec2::new(r_inner_ring, -hb), Vec2::new(r_inner_ring, hb), Vec2::new(ri, hb)],
                &[Corner::Chamfer(ci); 4],
                true,
            ),
            ground: Box::new(move |m: Vec2| m.x < ri + 1e-7 || m.y.abs() > hb - 1e-7),
        };
        add_ring_at(&mut part, &inner, rings, segments, Affine3A::IDENTITY);
        let washer = part.material(finish::machined_steel(rng, Grain::U));
        let rw = r_in + 0.3 * (ro - r_in);
        let gap = 0.15 * MM;
        for s in [1.0f32, -1.0] {
            let flip = Affine3A::from_scale(Vec3::new(1.0, s, 1.0));
            part.add(washer, &tube(r_inner_ring - 0.02 * MM, rw, hc + gap, hb, 0.15 * (hb - hc), segments).transformed(flip));
            if sealed {
                let lip = part.material(seal_rubber(rng));
                part.add(
                    lip,
                    &tube(r_in - 0.05 * MM, rw + 0.08 * (ro - r_in), hc - 0.3 * MM, hc + gap + 0.1 * (hb - hc), 0.0, segments)
                        .transformed(flip),
                );
            }
        }
        part.hulls(hull::ring(ri, ro, -hb, hb, 8));
        part.symmetry(Symmetry::revolution_flip(Vec3::Y, Vec3::X));
        part
    }
}

fn rail_side(w: f32, h: f32, miniature: bool) -> Vec<Vec2> {
    let x = 0.5 * w;
    let mut pts = vec![Vec2::new(x - 0.03 * w, 0.0), Vec2::new(x, 0.03 * w)];
    if miniature {
        let r = 0.2 * w;
        let cy = 0.58 * h;
        let a = ((0.8 * r) / r).acos();
        pts.extend(arc(Vec2::new(x + 0.8 * r, cy), r, PI + a, PI - a, 10));
        pts.push(Vec2::new(x, h - 0.04 * w));
        pts.push(Vec2::new(x - 0.04 * w, h));
    } else {
        let g = 0.06 * w;
        pts.extend([Vec2::new(x, 0.36 * h), Vec2::new(x - g, 0.4 * h), Vec2::new(x - g, 0.48 * h), Vec2::new(x, 0.52 * h)]);
        let r = 0.11 * w;
        let cy = 0.66 * h;
        let a = ((0.6 * r) / r).acos();
        pts.extend(arc(Vec2::new(x + 0.6 * r, cy), r, PI + a, PI - a, 8));
        let rc = 0.13 * w;
        pts.extend(arc(Vec2::new(x, h), rc, -FRAC_PI_2, -PI, 8));
    }
    pts
}

fn rail_section(w: f32, h: f32, miniature: bool) -> Vec<Vec2> {
    let right = rail_side(w, h, miniature);
    let mut section = right.clone();
    section.extend(right.iter().rev().map(|p| Vec2::new(-p.x, p.y)));
    section
}

type RailRow = (u32, f32, f32, f32, f32, f32, f32, bool);
const RAILS: [RailRow; 8] = [
    (15, 15.0, 15.0, 60.0, 7.5, 5.3, 4.5, false),
    (20, 20.0, 17.5, 60.0, 9.5, 8.5, 6.0, false),
    (25, 23.0, 22.0, 60.0, 11.0, 9.0, 7.0, false),
    (30, 28.0, 26.0, 80.0, 14.0, 12.0, 9.0, false),
    (35, 34.0, 29.0, 80.0, 14.0, 12.0, 9.0, false),
    (9, 9.0, 6.5, 20.0, 6.0, 3.5, 3.5, true),
    (12, 12.0, 8.0, 25.0, 6.0, 4.5, 3.5, true),
    (15, 15.0, 10.0, 40.0, 6.0, 4.5, 3.5, true),
];

pub fn guide_rail(rng: &mut Rng) -> Part {
    GuideRail::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum GuideRailFinish {
    Ground,
    Black,
    Stainless,
}

#[derive(Clone, Debug)]
pub struct GuideRail {
    pub size: u32,
    pub miniature: bool,
    pub length: f32,
    pub finish: GuideRailFinish,
}

impl GuideRail {
    pub fn sample(rng: &mut Rng) -> Self {
        let &(size, _, _, pitch, _, _, _, miniature) = rng.choose(&RAILS);
        let most = ((400.0 / pitch) as usize).max(2);
        let choices = if rng.chance(0.15) { most + 3 } else { most - 1 };
        let holes = 2 + rng.below(choices);
        let end = pitch * rng.range(&(0.3..0.5));
        let length = ((holes - 1) as f32 * pitch + 2.0 * end).round();
        Self { size, miniature, length, finish: Self::sample_finish(rng) }
    }

    pub fn new(size: u32, miniature: bool, length: f32, rng: &mut Rng) -> Option<Self> {
        RAILS.iter().any(|r| r.0 == size && r.7 == miniature).then(|| Self { size, miniature, length, finish: Self::sample_finish(rng) })
    }

    fn sample_finish(rng: &mut Rng) -> GuideRailFinish {
        match rng.below(10) {
            0..=5 => GuideRailFinish::Ground,
            6 | 7 => GuideRailFinish::Black,
            _ => GuideRailFinish::Stainless,
        }
    }

    fn row(&self) -> RailRow {
        *RAILS.iter().find(|r| r.0 == self.size && r.7 == self.miniature).expect("a guide rail size")
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        build_guide_rail(self, rng)
    }

    pub fn section(&self) -> (f32, f32) {
        let r = self.row();
        (r.1 * MM, r.2 * MM)
    }

    pub fn holes(&self) -> (Vec<f32>, f32) {
        let (_, _, _, pitch, _, _, bolt, _) = self.row();
        let holes = (((self.length - 0.6 * pitch + 0.5) / pitch).floor() as i32 + 1).max(1) as usize;
        let offset = 0.5 * (self.length - (holes - 1) as f32 * pitch);
        ((0..holes).map(|k| (offset + k as f32 * pitch) * MM).collect(), bolt * MM)
    }

    pub fn counterbore(&self) -> (f32, f32) {
        let r = self.row();
        (r.4 * MM, r.5 * MM)
    }

    pub fn travel(&self, carriage: &GuideCarriage) -> (f32, f32) {
        let half = 0.5 * carriage.length();
        (half, self.length * MM - half)
    }
}

fn build_guide_rail(spec: &GuideRail, rng: &mut Rng) -> Part {
    let (size, w, h, _, cb, cb_h, _, miniature) = spec.row();
    let length = spec.length;
    let (finish_name, material) = match spec.finish {
        GuideRailFinish::Ground => ("", ground(rng, false)),
        GuideRailFinish::Black => (", black", finish::black_oxide(rng)),
        GuideRailFinish::Stainless => (", stainless", finish::stainless(rng, Grain::U)),
    };
    let kind = if miniature { "Miniature guide rail" } else { "Guide rail" };
    let mut part = Part::new("guide_rail", format!("{kind} {size}, L = {length}{finish_name}"));
    let steel = part.material(material);
    let (w, h, l) = (w * MM, h * MM, length * MM);
    let (holes, bolt) = spec.holes();
    let drilled: Vec<BarHole> =
        holes.iter().map(|&z| BarHole::counterbored(Vec2::new(0.0, z), h, 0.0, (0.5 * cb * MM, cb_h * MM), 0.5 * bolt, 0.3 * MM)).collect();
    part.add(steel, &bar(&rail_section(w, h, miniature), &[], 0.0, l, &drilled));
    part.hull(hull::cuboid(Vec3::new(-0.5 * w, 0.0, 0.0), Vec3::new(0.5 * w, h, l)));
    part.symmetry(Symmetry::cyclic(Vec3::Y, 2).transformed(Affine3A::from_translation(Vec3::new(0.0, 0.0, 0.5 * l))));
    part
}

pub fn guide_carriage(rng: &mut Rng) -> Part {
    GuideCarriage::sample(rng).build(rng)
}

type CarriageRow = (u32, f32, f32, f32, f32, f32, f32, (f32, f32, f32, f32), (f32, f32), (f32, f32));
const CARRIAGES: [CarriageRow; 7] = [
    (15, 28.0, 4.3, 34.0, 47.0, 61.4, 39.4, (26.0, 26.0, 38.0, 30.0), (4.0, 5.0), (15.0, 15.0)),
    (20, 30.0, 4.6, 44.0, 63.0, 77.5, 50.5, (32.0, 36.0, 53.0, 40.0), (5.0, 6.0), (20.0, 17.5)),
    (25, 40.0, 5.5, 48.0, 70.0, 84.0, 58.0, (35.0, 35.0, 57.0, 45.0), (6.0, 8.0), (23.0, 22.0)),
    (30, 45.0, 6.0, 60.0, 90.0, 97.4, 70.0, (40.0, 40.0, 72.0, 52.0), (8.0, 10.0), (28.0, 26.0)),
    (9, 10.0, 2.0, 20.0, 30.0, 39.9, 26.8, (15.0, 16.0, 21.0, 12.0), (3.0, 3.0), (9.0, 6.5)),
    (12, 13.0, 3.0, 27.0, 40.0, 45.4, 32.4, (20.0, 20.0, 28.0, 15.0), (3.0, 3.0), (12.0, 8.0)),
    (15, 16.0, 4.0, 32.0, 60.0, 58.8, 43.0, (25.0, 25.0, 45.0, 20.0), (3.0, 4.0), (15.0, 10.0)),
];

fn carriage_rows(miniature: bool) -> &'static [CarriageRow] {
    if miniature { &CARRIAGES[4..] } else { &CARRIAGES[..4] }
}

#[derive(Clone, Debug)]
pub struct GuideCarriage {
    pub size: u32,
    pub miniature: bool,
    pub flanged: bool,
    pub long: bool,
    pub finish: GuideRailFinish,
}

impl GuideCarriage {
    pub fn sample(rng: &mut Rng) -> Self {
        let i = rng.below(CARRIAGES.len());
        Self::sample_rest(CARRIAGES[i].0, i >= 4, rng)
    }

    pub fn for_rail(rail: &GuideRail, rng: &mut Rng) -> Option<Self> {
        carriage_rows(rail.miniature).iter().any(|r| r.0 == rail.size).then(|| Self::sample_rest(rail.size, rail.miniature, rng))
    }

    fn sample_rest(size: u32, miniature: bool, rng: &mut Rng) -> Self {
        let flanged = rng.chance(0.4);
        let long = !miniature && rng.chance(0.25);
        let finish = if rng.chance(0.15) {
            GuideRailFinish::Black
        } else if miniature && rng.chance(0.5) {
            GuideRailFinish::Stainless
        } else {
            GuideRailFinish::Ground
        };
        Self { size, miniature, flanged, long, finish }
    }

    fn row(&self) -> CarriageRow {
        *carriage_rows(self.miniature).iter().find(|r| r.0 == self.size).expect("a guide carriage size")
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        build_guide_carriage(self, rng)
    }

    pub fn height(&self) -> f32 {
        self.row().1 * MM
    }

    pub fn length(&self) -> f32 {
        let (_, _, _, _, _, l, l1, ..) = self.row();
        (if self.long { l + 0.3 * l1 } else { l }) * MM
    }

    pub fn width(&self) -> f32 {
        let r = self.row();
        (if self.flanged { r.4 } else { r.3 }) * MM
    }

    pub fn holes(&self) -> (Vec<Vec3>, f32) {
        let (_, h, _, _, _, _, _, holes, threads, _) = self.row();
        let (thread, b, c) = if self.flanged { (threads.1, holes.2, holes.3) } else { (threads.0, holes.0, holes.1) };
        let mut at = Vec::new();
        for x in [-0.5 * b * MM, 0.5 * b * MM] {
            for z in [-0.5 * c * MM, 0.5 * c * MM] {
                at.push(Vec3::new(x, h * MM, z));
            }
        }
        (at, thread * MM)
    }
}

fn build_guide_carriage(spec: &GuideCarriage, rng: &mut Rng) -> Part {
    let (size, h, h1, wb, wf, l, l1, holes, threads, (rw, rh)) = spec.row();
    let (miniature, flanged, long) = (spec.miniature, spec.flanged, spec.long);
    let (l, l1) = if long { (l + 0.3 * l1, 1.3 * l1) } else { (l, l1) };
    let name = format!(
        "{} {size}, {}{}",
        if miniature { "Miniature guide carriage" } else { "Guide carriage" },
        if flanged { "flanged" } else { "block" },
        if long { ", long" } else { "" }
    );
    let mut part = Part::new("guide_carriage", name);
    let body_m = part.material(match spec.finish {
        GuideRailFinish::Black => finish::black_oxide(rng),
        GuideRailFinish::Stainless => finish::stainless(rng, Grain::U),
        GuideRailFinish::Ground => ground(rng, false),
    });
    let (h, h1, wb, wf, l, l1, rw, rh) = (h * MM, h1 * MM, wb * MM, wf * MM, l * MM, l1 * MM, rw * MM, rh * MM);
    let wc = rw + 0.08 * rw + 0.4 * MM;
    let hc = rh + 0.3 * MM;
    let tf = 0.42 * (h - h1);
    let hf = h - tf;
    let wl = if flanged { wb.min(wf - 2.0 * (wf - 0.5 * holes.2 * MM * 2.0).max(0.0)).min(0.7 * wf) } else { wb };
    let ch = 0.6 * MM;
    let section = |inset: f32, top: f32, flange: bool| -> Vec<Vec2> {
        let (x_c, x_l, x_f) = (0.5 * wc, 0.5 * wl - inset, 0.5 * wf - inset);
        let pts: Vec<(Vec2, Corner)> = if flange {
            vec![
                (Vec2::new(-x_l, h1), Corner::Chamfer(ch)),
                (Vec2::new(-x_c, h1), Corner::Chamfer(0.3 * ch)),
                (Vec2::new(-x_c, hc), Corner::Sharp),
                (Vec2::new(x_c, hc), Corner::Sharp),
                (Vec2::new(x_c, h1), Corner::Chamfer(0.3 * ch)),
                (Vec2::new(x_l, h1), Corner::Chamfer(ch)),
                (Vec2::new(x_l, hf), Corner::Fillet(ch)),
                (Vec2::new(x_f, hf), Corner::Chamfer(ch)),
                (Vec2::new(x_f, top), Corner::Chamfer(ch)),
                (Vec2::new(-x_f, top), Corner::Chamfer(ch)),
                (Vec2::new(-x_f, hf), Corner::Chamfer(ch)),
                (Vec2::new(-x_l, hf), Corner::Fillet(ch)),
            ]
        } else {
            vec![
                (Vec2::new(-x_l, h1), Corner::Chamfer(ch)),
                (Vec2::new(-x_c, h1), Corner::Chamfer(0.3 * ch)),
                (Vec2::new(-x_c, hc), Corner::Sharp),
                (Vec2::new(x_c, hc), Corner::Sharp),
                (Vec2::new(x_c, h1), Corner::Chamfer(0.3 * ch)),
                (Vec2::new(x_l, h1), Corner::Chamfer(ch)),
                (Vec2::new(x_l, top), Corner::Chamfer(ch)),
                (Vec2::new(-x_l, top), Corner::Chamfer(ch)),
            ]
        };
        let (points, corners): (Vec<Vec2>, Vec<Corner>) = pts.into_iter().unzip();
        rounded(&points, &corners, true)
    };
    let (thread, b, c) = if flanged { (threads.1, holes.2, holes.3) } else { (threads.0, holes.0, holes.1) };
    let size_m = metric::size(thread).unwrap_or(&metric::SIZES[5]);
    let (major, minor) = (0.5 * thread * MM, metric::internal_minor(thread * MM, size_m.pitch * MM));
    let mut drilled = Vec::new();
    for x in [-0.5 * b * MM, 0.5 * b * MM] {
        for z in [-0.5 * c * MM, 0.5 * c * MM] {
            drilled.push(if flanged && x.abs() > 0.5 * wl + major {
                let sink = 1.1 * major - minor;
                BarHole { x, z, profile: vec![Vec2::new(1.1 * major, h), Vec2::new(minor, h - sink), Vec2::new(minor, hf)], segments: 24 }
            } else {
                BarHole::tapped(x, z, h, minor, major, (1.6 * thread * MM).min(h - hc - 1.0 * MM))
            });
        }
    }
    part.add(body_m, &bar(&section(0.0, h, flanged), &[], -0.5 * l1, 0.5 * l1, &drilled));
    let cap_color = match rng.below(6) {
        0..=2 => Vec3::splat(rng.range(&(0.02..0.04))),
        3 => Vec3::new(0.5, 0.04, 0.03),
        4 => Vec3::new(0.03, 0.12, 0.35),
        _ => Vec3::new(0.75, 0.75, 0.72),
    };
    let cap_m = part.material(finish::molded(rng, cap_color));
    let plate_m = part.material(finish::stainless(rng, Grain::None));
    let seal_m = part.material(finish::rubber(rng, Vec3::splat(0.025)));
    let ends = 0.5 * (l - l1);
    let (cap_len, plate_len) = (0.62 * ends, 0.08 * ends);
    let cap_section = section(0.3 * MM, h - 0.4 * MM, false);
    for s in [1.0f32, -1.0] {
        let z0 = 0.5 * l1;
        let at = Affine3A::from_scale(Vec3::new(1.0, 1.0, s));
        part.add(cap_m, &bar(&cap_section, &[], z0, z0 + cap_len, &[]).transformed(at));
        part.add(seal_m, &bar(&section(0.6 * MM, h - 1.2 * MM, false), &[], z0 + cap_len, 0.5 * l - plate_len, &[]).transformed(at));
        part.add(plate_m, &bar(&section(0.4 * MM, h - 0.8 * MM, false), &[], 0.5 * l - plate_len, 0.5 * l, &[]).transformed(at));
    }
    let strip = part.material(finish::molded(rng, Vec3::splat(0.03)));
    let sw = 0.12 * (0.5 * wl - 0.5 * wc).max(1.0 * MM) + 0.4 * MM;
    for s in [1.0f32, -1.0] {
        let x = s * (0.5 * wc - 0.5 * sw + 0.05 * MM);
        part.add(
            strip,
            &cuboid(
                Vec3::new(x - 0.5 * sw, h1 + 0.2 * MM, -0.5 * l1 + 0.1 * MM),
                Vec3::new(x + 0.5 * sw, h1 + 0.5 * (hc - h1), 0.5 * l1 - 0.1 * MM),
            ),
        );
    }
    let nipple_m = part.material(nipple_finish(rng));
    let scale = if miniature { 0.7 } else { 1.0 };
    let ny = 0.5 * (hc + h);
    let at = Affine3A::from_translation(Vec3::new(0.0, ny, 0.5 * l)) * Affine3A::from_rotation_x(FRAC_PI_2);
    part.add(nipple_m, &grease_nipple(scale).transformed(at));

    let wtop = if flanged { wl } else { wb };
    part.hull(hull::cuboid(Vec3::new(-0.5 * wtop, hc, -0.5 * l), Vec3::new(0.5 * wtop, if flanged { hf } else { h }, 0.5 * l)));
    if flanged {
        part.hull(hull::cuboid(Vec3::new(-0.5 * wf, hf, -0.5 * l1), Vec3::new(0.5 * wf, h, 0.5 * l1)));
        part.hull(hull::cuboid(Vec3::new(-0.5 * wl, hf, -0.5 * l), Vec3::new(0.5 * wl, h, 0.5 * l)));
    }
    for s in [1.0f32, -1.0] {
        let (x0, x1) = (s * 0.5 * wc, s * 0.5 * wl);
        part.hull(hull::cuboid(Vec3::new(x0.min(x1), h1, -0.5 * l), Vec3::new(x0.max(x1), hc, 0.5 * l)));
    }
    part.hull(hull::transformed(&hull::cylinder(3.5 * MM * scale, 0.0, grease_nipple_height(scale)), at));
    part.symmetry(Symmetry::none());
    part
}

pub fn linear_bushing(rng: &mut Rng) -> Part {
    LinearBushing::sample(rng).build(rng)
}

type LinearBushingRow = (f32, f32, f32, f32, f32, f32, (f32, f32, f32, f32));
const LINEAR_BUSHINGS: [LinearBushingRow; 10] = [
    (6.0, 12.0, 19.0, 13.5, 11.5, 1.1, (28.0, 5.0, 20.0, 3.5)),
    (8.0, 15.0, 24.0, 17.5, 14.3, 1.1, (32.0, 5.0, 24.0, 3.5)),
    (10.0, 19.0, 29.0, 22.0, 18.0, 1.3, (40.0, 6.0, 29.0, 4.5)),
    (12.0, 21.0, 30.0, 23.0, 20.0, 1.3, (42.0, 6.0, 32.0, 4.5)),
    (13.0, 23.0, 32.0, 23.0, 22.0, 1.3, (43.0, 6.0, 33.0, 4.5)),
    (16.0, 28.0, 37.0, 26.5, 27.0, 1.6, (48.0, 6.0, 38.0, 4.5)),
    (20.0, 32.0, 42.0, 30.5, 30.5, 1.6, (54.0, 8.0, 43.0, 5.5)),
    (25.0, 40.0, 59.0, 41.0, 38.0, 1.85, (62.0, 8.0, 51.0, 5.5)),
    (30.0, 45.0, 64.0, 44.5, 43.0, 1.85, (74.0, 10.0, 60.0, 6.6)),
    (35.0, 52.0, 70.0, 49.5, 49.0, 2.1, (82.0, 10.0, 67.0, 6.6)),
];

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LinearBushingStyle {
    Lm,
    Long,
    RoundFlange,
    SquareFlange,
}

#[derive(Clone, Debug)]
pub struct LinearBushing {
    pub shaft: f32,
    pub style: LinearBushingStyle,
    pub stainless: bool,
}

impl LinearBushing {
    pub fn sample(rng: &mut Rng) -> Self {
        let shaft = rng.choose(&LINEAR_BUSHINGS).0;
        let style = match rng.below(10) {
            0..=4 => LinearBushingStyle::Lm,
            5 | 6 => LinearBushingStyle::Long,
            7 | 8 => LinearBushingStyle::RoundFlange,
            _ => LinearBushingStyle::SquareFlange,
        };
        Self { shaft, style, stainless: rng.chance(0.1) }
    }

    pub fn for_shaft(d: f32, style: LinearBushingStyle, rng: &mut Rng) -> Option<Self> {
        LINEAR_BUSHINGS.iter().any(|r| r.0 == d).then(|| Self { shaft: d, style, stainless: rng.chance(0.1) })
    }

    fn row(&self) -> LinearBushingRow {
        *LINEAR_BUSHINGS.iter().find(|r| r.0 == self.shaft).expect("a linear bushing size")
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        build_linear_bushing(self, rng)
    }

    pub fn outside(&self) -> (f32, f32) {
        let r = self.row();
        (r.1 * MM, r.2 * MM * if self.style == LinearBushingStyle::Long { 1.95 } else { 1.0 })
    }

    pub fn flange_holes(&self) -> (Vec<Vec3>, f32) {
        let (_, _, length, _, _, _, (fd, _, pcd, fh)) = self.row();
        let (rf, rp, rh) = (0.5 * fd * MM, 0.5 * pcd * MM, 0.5 * fh * MM);
        let (a0, r) = match self.style {
            LinearBushingStyle::RoundFlange => (0.0, rp),
            LinearBushingStyle::SquareFlange => (0.25 * PI, rp.min(0.8 * rf * 2f32.sqrt() - 1.6 * rh)),
            _ => return (Vec::new(), 0.0),
        };
        let y = -0.5 * length * MM;
        let at = |k: u32| Vec2::from_angle(a0 + FRAC_PI_2 * k as f32) * r;
        ((0..4).map(|k| Vec3::new(at(k).x, y, at(k).y)).collect(), 2.0 * rh)
    }
}

fn build_linear_bushing(spec: &LinearBushing, rng: &mut Rng) -> Part {
    let (dr, outer, length, spacing, groove_d, groove_w, (fd, ft, pcd, fh)) = spec.row();
    let style = match spec.style {
        LinearBushingStyle::Lm => "LM",
        LinearBushingStyle::Long => "LML",
        LinearBushingStyle::RoundFlange => "LMF",
        LinearBushingStyle::SquareFlange => "LMK",
    };
    let long = style == "LML";
    let name = match style {
        "LML" => format!("LM{}LUU", dr as u32),
        s => format!("{s}{}UU", dr as u32),
    };
    let mut part = Part::new("linear_bushing", name);
    let stainless = spec.stainless;
    let rings = (part.material(ground(rng, stainless)), part.material(turned(rng, stainless)));
    let (ri, ro) = (0.5 * dr * MM, 0.5 * outer * MM);
    let hl = 0.5 * length * MM * if long { 1.95 } else { 1.0 };
    let radial = ro - ri;
    let ts = 0.28 * radial;
    let rs = ro - ts;
    let c = 0.2 * ts;
    let segments = segments_for(ro).max(64);
    let mut pts = vec![(Vec2::new(rs, -hl), Corner::Chamfer(0.5 * c)), (Vec2::new(ro, -hl), Corner::Chamfer(c))];
    if style == "LM" || long {
        let (gy, gw, gr) = (0.5 * spacing * MM * if long { 1.95 } else { 1.0 }, 0.5 * groove_w * MM, 0.5 * groove_d * MM);
        for y in [-gy, gy] {
            pts.extend([
                (Vec2::new(ro, y - gw), Corner::Sharp),
                (Vec2::new(gr, y - gw), Corner::Sharp),
                (Vec2::new(gr, y + gw), Corner::Sharp),
                (Vec2::new(ro, y + gw), Corner::Sharp),
            ]);
        }
    }
    pts.extend([(Vec2::new(ro, hl), Corner::Chamfer(c)), (Vec2::new(rs, hl), Corner::Chamfer(0.5 * c))]);
    let (points, corners): (Vec<Vec2>, Vec<Corner>) = pts.into_iter().unzip();
    let sleeve = Ring { profile: rounded(&points, &corners, true), ground: Box::new(move |m: Vec2| m.x > ro - 1e-7) };
    add_ring_at(&mut part, &sleeve, rings, segments, Affine3A::IDENTITY);
    let seal = part.material(finish::rubber(rng, Vec3::splat(0.022)));
    let ball_d = 0.45 * radial;
    let st = (0.07 * 2.0 * hl).clamp(1.2 * MM, 3.0 * MM);
    for s in [1.0f32, -1.0] {
        let profile = [
            Vec2::new(ri + 0.02 * MM, hl - 0.25 * MM - st),
            Vec2::new(rs + 0.01 * MM, hl - 0.25 * MM - st),
            Vec2::new(rs + 0.01 * MM, hl - 0.25 * MM),
            Vec2::new(ri + 0.25 * radial, hl - 0.25 * MM),
            Vec2::new(ri + 0.02 * MM, hl - 0.25 * MM - 0.4 * st),
        ];
        part.add(seal, &revolve_closed(&profile, segments).transformed(Affine3A::from_scale(Vec3::new(1.0, s, 1.0))));
    }
    let retainer = part.material(Material::plastic(if rng.chance(0.7) { Vec3::splat(0.03) } else { Vec3::new(0.8, 0.78, 0.72) }, 0.45));
    let r_ret = ri + 0.35 * ball_d;
    part.add(retainer, &tube(r_ret, rs + 0.01 * MM, -hl + 0.25 * MM + st, hl - 0.25 * MM - st, 0.0, segments));
    let rows = match dr {
        d if d < 12.0 => 4,
        d if d < 20.0 => 5,
        _ => 6,
    };
    let balls = part.material(super::polished(rng, false));
    let run = hl - st - 0.25 * MM - 0.6 * ball_d;
    let count = (2.0 * run / (1.02 * ball_d)) as u32;
    for row in 0..rows {
        let theta = TAU * row as f32 / rows as f32;
        for k in 0..=count {
            let y = -run + 2.0 * run * k as f32 / count.max(1) as f32;
            part.add(balls, &ball(0.5 * ball_d, polar(ri + 0.5 * ball_d, theta, y)));
        }
    }
    part.hulls(hull::ring(ri, ro, -hl, hl, 8));
    if style == "LMF" || style == "LMK" {
        let flange_m = part.material(ground(rng, stainless));
        let (rf, t, rp, rh) = (0.5 * fd * MM, ft * MM, 0.5 * pcd * MM, 0.5 * fh * MM);
        let outline = if style == "LMF" { circle(rf, 96) } else { rounded_rect(Vec2::splat(1.65 * rf), 0.15 * rf) };
        let a0 = if style == "LMF" { 0.0 } else { 0.25 * PI };
        let mut holes = vec![circle(ro - 0.02 * MM, segments)];
        let hole_r = if style == "LMF" { rp } else { rp.min(0.8 * rf * 2f32.sqrt() - 1.6 * rh) };
        holes.extend((0..4).map(|k| circle_at(Vec2::from_angle(a0 + FRAC_PI_2 * k as f32) * hole_r, rh, 24)));
        part.add(flange_m, &plate_xz(&outline, &holes, -hl, -hl + t, 0.12 * t));
        part.hull(if style == "LMF" {
            hull::cylinder(rf, -hl, -hl + t)
        } else {
            hull::cuboid(Vec3::new(-0.825 * rf, -hl, -0.825 * rf), Vec3::new(0.825 * rf, -hl + t, 0.825 * rf))
        });
        let n = gcd(rows, 4);
        part.symmetry(if n > 1 { Symmetry::cyclic(Vec3::Y, n) } else { Symmetry::none() });
    } else {
        part.symmetry(Symmetry::dihedral(Vec3::Y, rows, Vec3::X));
    }
    part
}

pub fn linear_shaft(rng: &mut Rng) -> Part {
    LinearShaft::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ShaftFinish {
    HardChrome,
    Ground,
    Stainless,
}

#[derive(Clone, Debug)]
pub struct LinearShaft {
    pub d: f32,
    pub length: f32,
    pub finish: ShaftFinish,
    pub journal: bool,
    pub tapped: bool,
    pub grooves: bool,
}

impl LinearShaft {
    pub fn sample(rng: &mut Rng) -> Self {
        let d = *rng.choose(&[6.0f32, 8.0, 8.0, 10.0, 12.0, 12.0, 16.0, 16.0, 20.0, 25.0, 30.0]);
        let lengths = [60.0f32, 80.0, 100.0, 120.0, 150.0, 200.0, 250.0, 300.0, 350.0, 400.0, 500.0];
        let fits: Vec<f32> = lengths.iter().copied().filter(|&l| l >= 6.0 * d && l <= 40.0 * d).collect();
        let length = *rng.choose(&fits);
        let finish = Self::sample_finish(rng);
        let journal = rng.chance(0.15);
        let tapped = !journal && rng.chance(0.3);
        let grooves = !tapped && rng.chance(0.2);
        Self { d, length, finish, journal, tapped, grooves }
    }

    pub fn new(d: f32, length: f32, rng: &mut Rng) -> Self {
        Self { d, length, finish: Self::sample_finish(rng), journal: false, tapped: false, grooves: false }
    }

    fn sample_finish(rng: &mut Rng) -> ShaftFinish {
        match rng.below(20) {
            0..=9 => ShaftFinish::HardChrome,
            10..=16 => ShaftFinish::Ground,
            _ => ShaftFinish::Stainless,
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        build_linear_shaft(self, rng)
    }

    pub fn journal(&self) -> Option<(f32, f32)> {
        self.journal.then(|| (0.6 * self.d * MM, (1.2 * self.d).max(8.0) * MM))
    }

    pub fn grooves(&self) -> Option<([f32; 2], f32)> {
        let (l, gw) = (self.length * MM, (0.05 * self.d).max(0.7) * MM);
        let gy = 0.04 * l + 2.0 * MM;
        self.grooves.then_some(([gy, l - gy - gw], gw))
    }

    pub fn tapped_thread(&self) -> Option<&'static metric::Metric> {
        (self.tapped && !self.journal).then(|| metric::SIZES.iter().rev().find(|m| m.d <= 0.55 * self.d)).flatten()
    }
}

fn build_linear_shaft(spec: &LinearShaft, rng: &mut Rng) -> Part {
    let LinearShaft { d, length, finish: surface, journal, tapped, grooves } = *spec;
    let tapped = tapped && !journal;
    let (finish_name, material) = match surface {
        ShaftFinish::HardChrome => ("hard chrome plated", finish::chrome(rng)),
        ShaftFinish::Ground => ("ground", finish::ground_steel(rng, Grain::U)),
        ShaftFinish::Stainless => ("stainless", finish::stainless(rng, Grain::U)),
    };
    let mut features = String::new();
    if tapped {
        features.push_str(", tapped ends");
    }
    if grooves {
        features.push_str(", ring grooves");
    }
    if journal {
        features.push_str(", journal");
    }
    let mut part = Part::new("linear_shaft", format!("Linear shaft ø{d} h6 × {length}, {finish_name}{features}"));
    let steel = part.material(material);
    let (r, l) = (0.5 * d * MM, length * MM);
    let c = (0.06 * d * MM).clamp(0.4 * MM, 1.5 * MM);
    let segments = segments_for(r).max(48);
    let hole = spec.tapped_thread().map(|m| {
        let minor = metric::internal_minor(m.d * MM, m.pitch * MM);
        (minor, 0.55 * m.d * MM, 2.0 * m.d * MM)
    });
    let mut pts: Vec<(Vec2, Corner)> = Vec::new();
    match hole {
        Some((minor, sink, depth)) => pts.extend([
            (Vec2::new(0.0, depth + 0.6 * minor), Corner::Sharp),
            (Vec2::new(minor, depth), Corner::Sharp),
            (Vec2::new(minor, sink - minor), Corner::Sharp),
            (Vec2::new(sink, 0.0), Corner::Sharp),
        ]),
        None => pts.push((Vec2::new(0.0, 0.0), Corner::Sharp)),
    }
    pts.push((Vec2::new(r, 0.0), Corner::Chamfer(c)));
    if grooves {
        let (gw, gd) = ((0.05 * d).max(0.7) * MM, (0.06 * d).max(0.4) * MM);
        let gy = 0.04 * l + 2.0 * MM;
        for y in [gy, l - gy - gw] {
            pts.extend([
                (Vec2::new(r, y), Corner::Sharp),
                (Vec2::new(r - gd, y), Corner::Sharp),
                (Vec2::new(r - gd, y + gw), Corner::Sharp),
                (Vec2::new(r, y + gw), Corner::Sharp),
            ]);
        }
    }
    if journal {
        let (jr, jl) = (0.6 * r, (1.2 * d).max(8.0) * MM);
        pts.extend([
            (Vec2::new(r, l - jl), Corner::Chamfer(0.5 * c)),
            (Vec2::new(jr, l - jl), Corner::Fillet(0.2 * c)),
            (Vec2::new(jr, l), Corner::Chamfer(0.6 * c)),
        ]);
    } else {
        pts.push((Vec2::new(r, l), Corner::Chamfer(c)));
    }
    match hole {
        Some((minor, sink, depth)) if !journal => pts.extend([
            (Vec2::new(sink, l), Corner::Sharp),
            (Vec2::new(minor, l - (sink - minor)), Corner::Sharp),
            (Vec2::new(minor, l - depth), Corner::Sharp),
            (Vec2::new(0.0, l - depth - 0.6 * minor), Corner::Sharp),
        ]),
        _ => pts.push((Vec2::new(0.0, l), Corner::Sharp)),
    }
    let (points, corners): (Vec<Vec2>, Vec<Corner>) = pts.into_iter().unzip();
    part.add(steel, &revolve(&rounded(&points, &corners, false), segments));
    part.hull(hull::cylinder(r, 0.0, l));
    part.symmetry(if journal {
        Symmetry::revolution(Vec3::Y)
    } else {
        Symmetry::revolution_flip(Vec3::Y, Vec3::X).transformed(Affine3A::from_translation(Vec3::new(0.0, 0.5 * l, 0.0)))
    });
    part
}

fn module_section(w: f32, h: f32) -> Vec<Vec2> {
    let c = 0.03 * w;
    let (so, sw, neck, depth) = (0.12 * w, 0.22 * w, 0.06 * h, 0.14 * h);
    let ys = 0.45 * h;
    let top = 0.18 * w;
    let channel = 0.07 * h;
    let mut pts = vec![(Vec2::new(-0.5 * w, 0.0), Corner::Chamfer(c))];
    for x in [-0.25 * w, 0.25 * w] {
        pts.extend([
            (Vec2::new(x - 0.5 * so, 0.0), Corner::Chamfer(0.15 * so)),
            (Vec2::new(x - 0.5 * so, neck), Corner::Sharp),
            (Vec2::new(x - 0.5 * sw, neck), Corner::Sharp),
            (Vec2::new(x - 0.25 * sw, neck + depth), Corner::Sharp),
            (Vec2::new(x + 0.25 * sw, neck + depth), Corner::Sharp),
            (Vec2::new(x + 0.5 * sw, neck), Corner::Sharp),
            (Vec2::new(x + 0.5 * so, neck), Corner::Sharp),
            (Vec2::new(x + 0.5 * so, 0.0), Corner::Chamfer(0.15 * so)),
        ]);
    }
    let side = |s: f32| -> Vec<(Vec2, Corner)> {
        let x = s * 0.5 * w;
        let i = -s;
        let mut v = vec![
            (Vec2::new(x, ys - 0.5 * so), Corner::Chamfer(0.15 * so)),
            (Vec2::new(x + i * neck, ys - 0.5 * so), Corner::Sharp),
            (Vec2::new(x + i * neck, ys - 0.5 * sw), Corner::Sharp),
            (Vec2::new(x + i * (neck + depth), ys - 0.25 * sw), Corner::Sharp),
            (Vec2::new(x + i * (neck + depth), ys + 0.25 * sw), Corner::Sharp),
            (Vec2::new(x + i * neck, ys + 0.5 * sw), Corner::Sharp),
            (Vec2::new(x + i * neck, ys + 0.5 * so), Corner::Sharp),
            (Vec2::new(x, ys + 0.5 * so), Corner::Chamfer(0.15 * so)),
        ];
        if s < 0.0 {
            v.reverse();
        }
        v
    };
    pts.push((Vec2::new(0.5 * w, 0.0), Corner::Chamfer(c)));
    pts.extend(side(1.0));
    pts.extend([
        (Vec2::new(0.5 * w, h), Corner::Chamfer(c)),
        (Vec2::new(top, h), Corner::Chamfer(0.2 * channel)),
        (Vec2::new(top, h - channel), Corner::Sharp),
        (Vec2::new(-top, h - channel), Corner::Sharp),
        (Vec2::new(-top, h), Corner::Chamfer(0.2 * channel)),
        (Vec2::new(-0.5 * w, h), Corner::Chamfer(c)),
    ]);
    pts.extend(side(-1.0));
    let (points, corners): (Vec<Vec2>, Vec<Corner>) = pts.into_iter().unzip();
    rounded(&points, &corners, true)
}

fn stepper_motor(part: &mut Part, rng: &mut Rng, side: f32, length: f32, center: Vec2, z0: f32) -> Vec<hull::Hull> {
    let caps = part.material(if rng.chance(0.7) { Material::plastic(Vec3::splat(0.03), 0.45) } else { finish::blasted_aluminium(rng) });
    let stack = part.material(if rng.chance(0.5) { finish::aluminium(rng, Grain::U) } else { Material::plastic(Vec3::splat(0.04), 0.35) });
    let square = |s: f32, chamfer: f32| -> Vec<Vec2> {
        let h = 0.5 * s;
        let pts = [Vec2::new(-h, -h), Vec2::new(h, -h), Vec2::new(h, h), Vec2::new(-h, h)].map(|p| p + center);
        rounded(&pts, &[Corner::Chamfer(chamfer); 4], true)
    };
    let front = 0.14 * length;
    let back = 0.18 * length;
    part.add(caps, &bar(&square(side, 0.16 * side), &[], z0, z0 + front, &[]));
    part.add(stack, &bar(&square(0.985 * side, 0.18 * side), &[], z0 + front, z0 + length - back, &[]));
    part.add(caps, &bar(&square(side, 0.16 * side), &[], z0 + length - back, z0 + length, &[]));
    let screws = part.material(finish::black_oxide(rng));
    let r = 0.06 * side;
    let spacing = 0.39 * side;
    for (sx, sy) in [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)] {
        let at = Affine3A::from_translation(Vec3::new(center.x + sx * spacing, center.y + sy * spacing, z0 + front))
            * Affine3A::from_rotation_x(FRAC_PI_2);
        part.add(screws, &crate::mesh::cylinder(r, 0.0, 0.6 * r, 0.15 * r, 20).transformed(at));
    }
    let plug = part.material(Material::plastic(Vec3::new(0.8, 0.78, 0.72), 0.4));
    let (pw, ph, pl) = (0.32 * side, 0.12 * side, 0.12 * side);
    let y = center.y - 0.5 * side + 0.08 * side;
    part.add(
        plug,
        &cuboid(Vec3::new(center.x - 0.5 * pw, y, z0 + length - 0.02 * length), Vec3::new(center.x + 0.5 * pw, y + ph, z0 + length + pl)),
    );
    let h = 0.5 * side;
    vec![hull::cuboid(Vec3::new(center.x - h, center.y - h, z0), Vec3::new(center.x + h, center.y + h, z0 + length + pl))]
}

pub fn linear_module(rng: &mut Rng) -> Part {
    LinearModule::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct LinearModule {
    pub width: f32,
    pub stroke: f32,
    pub lead: Option<u32>,
    pub motor: bool,
    pub height: f32,
    pub carriage_length: f32,
    pub carriage_width: f32,
}

impl LinearModule {
    pub fn sample(rng: &mut Rng) -> Self {
        let width = *rng.choose(&[40.0f32, 45.0, 50.0, 60.0, 60.0, 80.0, 100.0]);
        let stroke = *rng.choose(&[50.0f32, 75.0, 100.0, 100.0, 150.0, 150.0, 200.0, 300.0]);
        Self::new(width, stroke, rng)
    }

    pub fn new(width: f32, stroke: f32, rng: &mut Rng) -> Self {
        let screw = rng.chance(0.7);
        let motor = rng.chance(0.8);
        let lead = screw.then(|| *rng.choose(&[5, 10, 10, 20]));
        let height = width * rng.range(&(0.48..0.6));
        let carriage_length = width * rng.range(&(1.0..1.4));
        let carriage_width = width * rng.range(&(0.96..1.06));
        Self { width, stroke, lead, motor, height, carriage_length, carriage_width }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        build_linear_module(self, rng)
    }

    pub fn length(&self) -> f32 {
        (self.stroke + self.carriage_length + 0.2 * self.width) * MM
    }

    pub fn carriage_top(&self) -> Vec3 {
        let w = self.width * MM;
        Vec3::new(0.0, self.height * MM + 0.24 * w, 0.1 * w + 0.5 * (self.carriage_length + self.stroke) * MM)
    }

    pub fn carriage_holes(&self) -> (Vec<Vec3>, f32) {
        let top = self.carriage_top();
        let (wc, lc) = (self.carriage_width * MM, self.carriage_length * MM);
        let mut at = Vec::new();
        for sx in [-1.0f32, 1.0] {
            for sz in [-1.0f32, 1.0] {
                at.push(top + Vec3::new(sx * 0.36 * wc, 0.0, sz * 0.36 * lc));
            }
        }
        (at, self.thread() * MM)
    }

    fn thread(&self) -> f32 {
        match self.width {
            w if w < 50.0 => 4.0,
            w if w < 80.0 => 5.0,
            _ => 6.0,
        }
    }
}

fn build_linear_module(spec: &LinearModule, rng: &mut Rng) -> Part {
    let LinearModule { width, stroke, lead, motor, .. } = *spec;
    let name = format!(
        "Linear module {}, {}, stroke {stroke}{}",
        width as u32,
        match lead {
            Some(lead) => format!("ball screw lead {lead}"),
            None => "toothed belt".into(),
        },
        if motor { ", with stepper motor" } else { "" }
    );
    let mut part = Part::new("linear_module", name);
    let body_m = part.material(match rng.below(10) {
        0..=5 => finish::anodized(rng, None),
        6..=8 => finish::anodized(rng, Some(Vec3::splat(0.03))),
        _ => finish::aluminium(rng, Grain::U),
    });
    let (w, h) = (width * MM, spec.height * MM);
    let carriage_l = spec.carriage_length * MM;
    let length = stroke * MM + carriage_l + 0.2 * w;
    let section = module_section(w, h);
    part.add(body_m, &bar(&section, &[], 0.0, length, &[]));
    let strip = part.material(finish::stainless(rng, Grain::U));
    let channel = 0.07 * h;
    part.add(strip, &cuboid(Vec3::new(-0.17 * w, h - channel, 0.0), Vec3::new(0.17 * w, h - 0.75 * channel, length)));
    let half_stroke = 0.5 * stroke * MM;
    let carriage = part.joint("carriage", Joint::prismatic("slide", 0, 0, Vec3::Z, -half_stroke..half_stroke).held());
    let carriage_m = part.material_on(
        carriage,
        match rng.below(4) {
            0 | 1 => finish::anodized(rng, None),
            2 => finish::anodized(rng, Some(Vec3::splat(0.03))),
            _ => {
                let color = finish::anodize_color(rng);
                finish::anodized(rng, color)
            }
        },
    );
    let tc = 0.24 * w;
    let wc = spec.carriage_width * MM;
    let zc = 0.1 * w + 0.5 * carriage_l + half_stroke;
    let thread = spec.thread();
    let m = metric::size(thread).unwrap_or(&metric::SIZES[4]);
    let (major, minor) = (0.5 * thread * MM, metric::internal_minor(thread * MM, m.pitch * MM));
    let top = h + tc;
    let mut holes: Vec<BarHole> = Vec::new();
    for sx in [-1.0f32, 1.0] {
        for sz in [-1.0f32, 1.0] {
            holes.push(BarHole::tapped(sx * 0.36 * wc, zc + sz * 0.36 * carriage_l, top, minor, major, 0.5 * tc));
        }
        holes.push(BarHole {
            x: sx * 0.2 * wc,
            z: zc,
            profile: vec![
                Vec2::new(0.55 * thread * MM, top),
                Vec2::new(0.5 * thread * MM, top - 0.05 * MM),
                Vec2::new(0.5 * thread * MM, top - 0.3 * tc),
                Vec2::new(0.0, top - 0.3 * tc - 0.3 * thread * MM),
            ],
            segments: 24,
        });
    }
    let plate_section = rounded(
        &[Vec2::new(-0.5 * wc, h + 0.4 * MM), Vec2::new(0.5 * wc, h + 0.4 * MM), Vec2::new(0.5 * wc, top), Vec2::new(-0.5 * wc, top)],
        &[Corner::Chamfer(0.5 * MM), Corner::Chamfer(0.5 * MM), Corner::Chamfer(1.0 * MM), Corner::Chamfer(1.0 * MM)],
        true,
    );
    part.add(carriage_m, &bar(&plate_section, &[], zc - 0.5 * carriage_l, zc + 0.5 * carriage_l, &holes));
    let end_m = part.material(if rng.chance(0.6) { Material::plastic(Vec3::splat(0.03), 0.5) } else { finish::anodized(rng, None) });
    let end_l = 0.16 * w;
    let end_section = rounded_rect(Vec2::new(w + 1.0 * MM, h + 0.3 * tc), 0.06 * w)
        .into_iter()
        .map(|p| p + Vec2::new(0.0, 0.5 * (h + 0.3 * tc)))
        .collect::<Vec<_>>();
    part.add(end_m, &bar(&end_section, &[], -end_l, 0.0, &[]));
    part.add(end_m, &bar(&end_section, &[], length, length + end_l, &[]));
    part.hull(hull::cuboid(Vec3::new(-0.5 * w, 0.0, -end_l), Vec3::new(0.5 * w, h, length + end_l)));
    part.hull_on(carriage, hull::cuboid(Vec3::new(-0.5 * wc, h, zc - 0.5 * carriage_l), Vec3::new(0.5 * wc, top, zc + 0.5 * carriage_l)));
    part.hull(hull::cuboid(Vec3::new(-0.5 * w, 0.0, -end_l), Vec3::new(0.5 * w, h + 0.3 * tc, 0.0)));
    part.hull(hull::cuboid(Vec3::new(-0.5 * w, 0.0, length), Vec3::new(0.5 * w, h + 0.3 * tc, length + end_l)));
    if motor {
        let side = if w < 70.0 * MM { 42.3 * MM } else { 56.4 * MM };
        let center = Vec2::new(0.0, (0.5 * h).max(0.5 * side));
        let mount = part.material(finish::anodized(rng, None));
        let block = 0.3 * side;
        let block_section = rounded_rect(Vec2::splat(side), 0.08 * side).into_iter().map(|p| p + center).collect::<Vec<_>>();
        let z0 = length + end_l;
        part.add(mount, &bar(&block_section, &[], z0, z0 + block, &[]));
        part.hull(hull::cuboid(
            Vec3::new(center.x - 0.5 * side, center.y - 0.5 * side, z0),
            Vec3::new(center.x + 0.5 * side, center.y + 0.5 * side, z0 + block),
        ));
        let motor_len = side * rng.range(&(0.9..1.6));
        let hulls = stepper_motor(&mut part, rng, side, motor_len, center, z0 + block);
        part.hulls(hulls);
    }
    part.symmetry(Symmetry::none());
    part
}

pub fn ball_screw_support(rng: &mut Rng) -> Part {
    BallScrewSupport::sample(rng).build(rng)
}

type SupportRow = (f32, f32, f32, f32, f32, f32, f32, f32, f32, f32);
const SUPPORTS: [SupportRow; 6] = [
    (10.0, 25.0, 20.0, 60.0, 39.0, 22.0, 46.0, 11.0, 6.6, 26.0),
    (12.0, 25.0, 20.0, 60.0, 43.0, 25.0, 46.0, 11.0, 6.6, 28.0),
    (15.0, 27.0, 20.0, 70.0, 48.0, 28.0, 54.0, 11.0, 6.6, 32.0),
    (17.0, 35.0, 23.0, 86.0, 64.0, 39.0, 68.0, 14.0, 9.0, 35.0),
    (20.0, 35.0, 26.0, 88.0, 60.0, 34.0, 70.0, 14.0, 9.0, 42.0),
    (25.0, 42.0, 30.0, 106.0, 80.0, 48.0, 85.0, 17.5, 11.0, 47.0),
];

#[derive(Clone, Debug)]
pub struct BallScrewSupport {
    pub shaft: f32,
    pub fixed: bool,
}

impl BallScrewSupport {
    pub fn sample(rng: &mut Rng) -> Self {
        let shaft = rng.choose(&SUPPORTS).0;
        Self { shaft, fixed: rng.chance(0.55) }
    }

    pub fn for_shaft(d: f32, fixed: bool) -> Option<Self> {
        SUPPORTS.iter().any(|r| r.0 == d).then_some(Self { shaft: d, fixed })
    }

    fn row(&self) -> SupportRow {
        *SUPPORTS.iter().find(|r| r.0 == self.shaft).expect("a ball screw support size")
    }

    pub fn width(&self) -> f32 {
        self.row().3 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        build_ball_screw_support(self, rng)
    }

    pub fn center_height(&self) -> f32 {
        self.row().5 * MM
    }

    pub fn length(&self) -> f32 {
        let r = self.row();
        (if self.fixed { r.1 } else { r.2 }) * MM
    }

    pub fn bolt_holes(&self) -> ([Vec3; 2], f32) {
        let (_, _, _, _, h, _, b, _, bolt, _) = self.row();
        let (y, z) = (0.42 * h * MM, 0.5 * self.length());
        ([Vec3::new(-0.5 * b * MM, y, z), Vec3::new(0.5 * b * MM, y, z)], bolt * MM)
    }
}

fn build_ball_screw_support(spec: &BallScrewSupport, rng: &mut Rng) -> Part {
    let (d, l_fixed, l_float, w, h, hc, b, cb, bolt, outer) = spec.row();
    let fixed = spec.fixed;
    let mut part = Part::new("ball_screw_support", format!("{}{} ", if fixed { "BK" } else { "BF" }, d as u32).trim_end().to_string());
    let body_m = part.material(if rng.chance(0.75) { finish::black_oxide(rng) } else { finish::phosphated(rng) });
    let (d, l, w, h, hc, b, cb, bolt, outer) =
        (d * MM, if fixed { l_fixed } else { l_float } * MM, w * MM, h * MM, hc * MM, b * MM, cb * MM, bolt * MM, outer * MM);
    let shoulder = 0.42 * h;
    let wt = (0.62 * w).min(b - cb - 3.0 * MM);
    let c = 0.6 * MM;
    let section = rounded(
        &[
            Vec2::new(-0.5 * w, 0.0),
            Vec2::new(0.5 * w, 0.0),
            Vec2::new(0.5 * w, shoulder),
            Vec2::new(0.5 * wt, shoulder),
            Vec2::new(0.5 * wt, h),
            Vec2::new(-0.5 * wt, h),
            Vec2::new(-0.5 * wt, shoulder),
            Vec2::new(-0.5 * w, shoulder),
        ],
        &[
            Corner::Chamfer(c),
            Corner::Chamfer(c),
            Corner::Chamfer(c),
            Corner::Fillet(1.5 * c),
            Corner::Chamfer(2.0 * c),
            Corner::Chamfer(2.0 * c),
            Corner::Fillet(1.5 * c),
            Corner::Chamfer(c),
        ],
        true,
    );
    let ro = 0.5 * outer;
    let bore: Vec<Vec2> = circle_at(Vec2::new(0.0, hc), ro, 64);
    let holes: Vec<BarHole> = [-0.5 * b, 0.5 * b]
        .iter()
        .map(|&x| BarHole::counterbored(Vec2::new(x, 0.5 * l), shoulder, 0.0, (0.5 * cb, 0.55 * shoulder), 0.5 * bolt, 0.3 * MM))
        .collect();
    part.add(body_m, &bar(&section, &[bore], 0.0, l, &holes));
    let to_z = |z: f32| Affine3A::from_translation(Vec3::new(0.0, hc, z)) * Affine3A::from_rotation_x(FRAC_PI_2);
    let segments = segments_for(ro).max(64);
    let rings = (part.material(ground(rng, false)), part.material(turned(rng, false)));
    let ri = 0.5 * d;
    if fixed {
        let cover_m = part.material(finish::black_oxide(rng));
        let rc = ro + 0.18 * (0.5 * wt - ro).max(1.0 * MM) + 3.0 * MM;
        let tcov = 0.12 * l;
        part.add(
            cover_m,
            &tube(ri + 0.35 * (ro - ri), rc.min(0.5 * wt - 0.5 * MM).max(ro + 1.0 * MM), 0.0, tcov, 0.15 * tcov, segments)
                .transformed(to_z(l)),
        );
        let seal = part.material(seal_rubber(rng));
        part.add(seal, &tube(ri + 0.05 * MM, ri + 0.4 * (ro - ri), -0.3 * l, 0.6 * tcov, 0.1 * tcov, segments).transformed(to_z(l)));
        let screw_m = part.material(finish::black_oxide(rng));
        let screw = metric::SIZES.iter().rev().find(|m| m.d <= (0.18 * d / MM).max(3.0)).copied().unwrap_or(metric::SIZES[2]);
        let rp = 0.5 * (ro + rc.min(0.5 * wt - 0.5 * MM)) + 0.5 * MM;
        for k in 0..4 {
            let a = PI / 4.0 + FRAC_PI_2 * k as f32;
            let p = polar(rp, a, 0.0);
            let head_r = 0.5 * screw.socket_head * MM;
            let at = to_z(l + tcov) * Affine3A::from_translation(Vec3::new(p.x, 0.0, p.z));
            part.add(screw_m, &socket_head(head_r, screw.socket_height * MM * 0.6, screw.key * MM).transformed(at));
        }
        let nut_link = part.joint("lock_nut", Joint::revolute("turn", 0, 0, Vec3::Z, Vec3::new(0.0, hc, 0.0), -PI..PI));
        let nut_m = part.material_on(nut_link, finish::black_oxide(rng));
        let collar = 0.25 * l;
        let nut_r = (0.875 * d + 1.0 * MM).min(0.48 * h);
        let nut_l = (0.45 * d).max(6.0 * MM);
        let back = Affine3A::from_translation(Vec3::new(0.0, hc, 0.0)) * LAY_FLAT;
        part.add(nut_m, &tube(ri + 0.02 * MM, ri + 0.4 * (ro - ri), -0.2 * l, collar, 0.08 * collar, segments).transformed(back));
        part.add(nut_m, &tube(ri + 0.02 * MM, nut_r, collar, collar + nut_l, 0.08 * nut_l, segments).transformed(back));
        let set_m = part.material_on(nut_link, finish::black_oxide(rng));
        let sd = (0.25 * nut_l).clamp(3.0 * MM, 6.0 * MM);
        let at = back
            * Affine3A::from_translation(Vec3::new(0.0, collar + 0.5 * nut_l, 0.0))
            * super::toolkit::polar_frame(FRAC_PI_2)
            * Affine3A::from_translation(Vec3::new(0.0, 0.0, nut_r - 0.1 * MM))
            * Affine3A::from_rotation_x(FRAC_PI_2);
        part.add(set_m, &set_screw_end(sd, 0.5 * sd, 0.5 * (nut_r - ri)).transformed(at));
        part.hull_on(nut_link, hull::transformed(&hull::cylinder(nut_r, collar, collar + nut_l), back));
        part.hull_on(nut_link, hull::transformed(&hull::cylinder(ri + 0.4 * (ro - ri), 0.0, collar), back));
        let ring = Ring {
            profile: rounded(
                &[Vec2::new(ri, 0.0), Vec2::new(ro, 0.0), Vec2::new(ro, l), Vec2::new(ri, l)],
                &[Corner::Chamfer(0.3 * MM); 4],
                true,
            ),
            ground: Box::new(move |m: Vec2| m.x < ri + 1e-7),
        };
        add_ring_at(&mut part, &ring, rings, segments, to_z(0.0));
        part.hull(hull::transformed(&hull::cylinder(rc, 0.0, tcov + screw.socket_height * MM * 0.6), to_z(l)));
    } else {
        let land = ri + 0.3 * (ro - ri);
        let race = ro - 0.3 * (ro - ri);
        let depth = 0.12 * l;
        let mut add = |shape: Shape, slot: usize| part.add(slot, &shape.transformed(to_z(0.0)));
        add(tube(race, ro, depth, l - depth, 0.2 * MM, segments), rings.0);
        add(tube(ri, land, depth, l - depth, 0.2 * MM, segments), rings.0);
        let seal = part.material(seal_rubber(rng));
        part.add(
            seal,
            &tube(land - 0.01 * MM, race + 0.01 * MM, depth + 0.3 * MM, l - depth - 0.3 * MM, 0.0, segments).transformed(to_z(0.0)),
        );
        let clip = part.material(finish::black_oxide(rng));
        let t = 0.06 * l + 0.4 * MM;
        let lug = (0.5 * (ro - race)).max(1.0 * MM);
        let mut outline: Vec<Vec2> = (0..=48).map(|k| Vec2::from_angle(0.35 + (TAU - 0.7) * k as f32 / 48.0) * (ro + 0.4 * MM)).collect();
        outline.extend([
            Vec2::from_angle(-0.35) * (race - lug),
            Vec2::from_angle(-0.12) * (race - lug),
            Vec2::from_angle(-0.12) * (ro - 0.6 * (ro - race)),
        ]);
        outline.extend((0..=48).rev().map(|k| Vec2::from_angle(0.35 + (TAU - 0.7) * k as f32 / 48.0) * (ro - 0.6 * (ro - race))));
        outline.extend([
            Vec2::from_angle(0.12) * (ro - 0.6 * (ro - race)),
            Vec2::from_angle(0.12) * (race - lug),
            Vec2::from_angle(0.35) * (race - lug),
        ]);
        let ring = crate::mesh::prism(&outline, &[], 0.0, t, 0.0);
        for z in [depth - t - 0.1 * MM, l - depth + 0.1 * MM] {
            part.add(clip, &ring.clone().transformed(Affine3A::from_translation(Vec3::new(0.0, hc, z))));
        }
    }
    part.hull(hull::cuboid(Vec3::new(-0.5 * w, 0.0, 0.0), Vec3::new(0.5 * w, shoulder, l)));
    part.hull(hull::cuboid(Vec3::new(-0.5 * wt, shoulder, 0.0), Vec3::new(0.5 * wt, h, l)));
    part.symmetry(Symmetry::none());
    part
}

fn socket_head(r: f32, k: f32, key: f32) -> Shape {
    socket_end(r, key, 0.55 * k, k, 0.0, 0.12 * k)
}
