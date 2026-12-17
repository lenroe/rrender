use std::f32::consts::{PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::toolkit::{ball, polar, polar_frame, revolve_arc};
use super::{Cage, MM, ground, polished, seal_rubber, shield_steel, turned};
use crate::mesh::{Corner, Shape, arc, prism, radial, revolve, revolve_closed, rounded, segments_for};
use crate::{Part, hull};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Boundary {
    pub d: f32,
    pub outer: f32,
    pub width: f32,
    pub chamfer: f32,
}

impl Boundary {
    pub fn mm(d: f32, outer: f32, width: f32) -> Self {
        let h = 0.5 * (outer - d);
        let r = match h {
            h if h < 4.0 => 0.15,
            h if h < 9.0 => 0.3,
            h if h < 12.0 => 0.6,
            h if h < 17.0 => 1.0,
            h if h < 22.0 => 1.1,
            h if h < 27.0 => 1.5,
            _ => 2.0,
        };
        Self { d: d * MM, outer: outer * MM, width: width * MM, chamfer: r * MM }
    }
}

fn bore_of(code: usize) -> f32 {
    match code {
        0 => 10.0,
        1 => 12.0,
        2 => 15.0,
        3 => 17.0,
        c => 5.0 * c as f32,
    }
}

pub(super) fn code_of(d: f32) -> Option<usize> {
    match d {
        10.0 => Some(0),
        12.0 => Some(1),
        15.0 => Some(2),
        17.0 => Some(3),
        d if d >= 20.0 && d % 5.0 == 0.0 => Some((d / 5.0) as usize),
        _ => None,
    }
}

const SERIES_10: [(f32, f32); 17] = [
    (26.0, 8.0),
    (28.0, 8.0),
    (32.0, 9.0),
    (35.0, 10.0),
    (42.0, 12.0),
    (47.0, 12.0),
    (55.0, 13.0),
    (62.0, 14.0),
    (68.0, 15.0),
    (75.0, 16.0),
    (80.0, 16.0),
    (90.0, 18.0),
    (95.0, 18.0),
    (100.0, 18.0),
    (110.0, 20.0),
    (115.0, 20.0),
    (125.0, 22.0),
];
const SERIES_02: [(f32, f32); 17] = [
    (30.0, 9.0),
    (32.0, 10.0),
    (35.0, 11.0),
    (40.0, 12.0),
    (47.0, 14.0),
    (52.0, 15.0),
    (62.0, 16.0),
    (72.0, 17.0),
    (80.0, 18.0),
    (85.0, 19.0),
    (90.0, 20.0),
    (100.0, 21.0),
    (110.0, 22.0),
    (120.0, 23.0),
    (125.0, 24.0),
    (130.0, 25.0),
    (140.0, 26.0),
];
const SERIES_03: [(f32, f32); 17] = [
    (35.0, 11.0),
    (37.0, 12.0),
    (42.0, 13.0),
    (47.0, 14.0),
    (52.0, 15.0),
    (62.0, 17.0),
    (72.0, 19.0),
    (80.0, 21.0),
    (90.0, 23.0),
    (100.0, 25.0),
    (110.0, 27.0),
    (120.0, 29.0),
    (130.0, 31.0),
    (140.0, 33.0),
    (150.0, 35.0),
    (160.0, 37.0),
    (170.0, 39.0),
];
const SERIES_19: [(f32, f32); 11] = [
    (22.0, 6.0),
    (24.0, 6.0),
    (28.0, 7.0),
    (30.0, 7.0),
    (37.0, 9.0),
    (42.0, 9.0),
    (47.0, 9.0),
    (55.0, 10.0),
    (62.0, 12.0),
    (68.0, 12.0),
    (72.0, 12.0),
];
const MINIATURE: [(&str, f32, f32, f32); 8] = [
    ("623", 3.0, 10.0, 4.0),
    ("624", 4.0, 13.0, 5.0),
    ("625", 5.0, 16.0, 5.0),
    ("626", 6.0, 19.0, 6.0),
    ("627", 7.0, 22.0, 7.0),
    ("608", 8.0, 22.0, 7.0),
    ("609", 9.0, 24.0, 7.0),
    ("629", 9.0, 26.0, 8.0),
];

fn sample_code(rng: &mut Rng, max: usize) -> usize {
    let weights: Vec<f32> = (0..=max).map(|c| if c <= 10 { 3.0 } else { 1.0 }).collect();
    rng.weighted_index(&weights)
}

pub(super) fn sample_02_03(rng: &mut Rng, wide_03: f32) -> (&'static str, usize, Boundary) {
    let code = sample_code(rng, 16);
    let series = if rng.chance(wide_03) { "3" } else { "2" };
    (series, code, size_02_03(series, code))
}

pub(super) fn size_02_03(series: &str, code: usize) -> Boundary {
    let (outer, b) = if series == "3" { SERIES_03[code] } else { SERIES_02[code] };
    Boundary::mm(bore_of(code), outer, b)
}

pub(super) fn series_for_bore(rng: &mut Rng, d: f32, wide_03: f32) -> Option<(&'static str, usize)> {
    let code = code_of(d).filter(|&c| c <= 16)?;
    Some((if rng.chance(wide_03) { "3" } else { "2" }, code))
}

fn deep_groove_size(designation: &str) -> Option<Boundary> {
    if let Some(&(_, d, outer, b)) = MINIATURE.iter().find(|m| m.0 == designation) {
        return Some(Boundary::mm(d, outer, b));
    }
    let (series, code) = designation.split_at_checked(2)?;
    let code: usize = code.parse().ok().filter(|_| code.len() == 2)?;
    let table: &[(f32, f32)] = match series {
        "60" => &SERIES_10,
        "62" => &SERIES_02,
        "63" => &SERIES_03,
        "69" => &SERIES_19,
        _ => return None,
    };
    let &(outer, b) = table.get(code)?;
    Some(Boundary::mm(bore_of(code), outer, b))
}

fn sample_deep_groove(rng: &mut Rng) -> (String, Boundary) {
    let u = rng.f32();
    if u < 0.12 {
        let &(name, d, outer, b) = rng.choose(&MINIATURE);
        return (name.into(), Boundary::mm(d, outer, b));
    }
    let (series, table): (&str, &[(f32, f32)]) = if u < 0.5 {
        ("62", &SERIES_02)
    } else if u < 0.75 {
        ("60", &SERIES_10)
    } else if u < 0.9 {
        ("63", &SERIES_03)
    } else {
        ("69", &SERIES_19)
    };
    let code = sample_code(rng, table.len() - 1);
    let (outer, b) = table[code];
    (format!("{series}{code:02}"), Boundary::mm(bore_of(code), outer, b))
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Closure {
    Open,
    Shield,
    Seal,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct BallSection {
    pub(super) ri: f32,
    pub(super) ro: f32,
    pub(super) h: f32,
    pub(super) chamfer: f32,
    pub(super) rm: f32,
    pub(super) ball: f32,
    pub(super) land_i: f32,
    pub(super) land_o: f32,
    pub(super) recess_r: f32,
    pub(super) recess_depth: f32,
    pub(super) conform_i: f32,
    pub(super) conform_o: f32,
}

impl BallSection {
    pub(super) fn deep_groove(size: Boundary, rng: &mut Rng) -> Self {
        let (ri, ro, h) = (0.5 * size.d, 0.5 * size.outer, 0.5 * size.width);
        let section = ro - ri;
        let dw = section * rng.range(&(0.56..0.61));
        let rm = 0.5 * (ri + ro);
        let (depth_i, depth_o) = (dw * rng.range(&(0.19..0.23)), dw * rng.range(&(0.19..0.23)));
        let land_o = rm + 0.5 * dw - depth_o;
        Self {
            ri,
            ro,
            h,
            chamfer: (size.chamfer * rng.range(&(1.1..1.5))).min(0.25 * (ro - land_o)),
            rm,
            ball: 0.5 * dw,
            land_i: rm - 0.5 * dw + depth_i,
            land_o,
            recess_r: land_o + (ro - land_o) * rng.range(&(0.28..0.36)),
            recess_depth: size.width * rng.range(&(0.08..0.1)),
            conform_i: rng.range(&(0.515..0.525)),
            conform_o: rng.range(&(0.525..0.54)),
        }
    }
}

pub(super) struct Ring {
    pub(super) profile: Vec<Vec2>,
    pub(super) ground: Box<dyn Fn(Vec2) -> bool>,
}

pub(super) fn add_ring(part: &mut Part, ring: &Ring, slots: (usize, usize), segments: u32) {
    add_ring_at(part, ring, slots, segments, Affine3A::IDENTITY);
}

pub(super) fn add_ring_at(part: &mut Part, ring: &Ring, slots: (usize, usize), segments: u32, at: Affine3A) {
    let p = &ring.profile;
    let n = p.len();
    let is_ground: Vec<bool> = (0..n).map(|i| (ring.ground)(0.5 * (p[i] + p[(i + 1) % n]))).collect();
    let start = (0..n).find(|&i| is_ground[i] != is_ground[(i + n - 1) % n]).unwrap_or(0);
    let mut run = vec![p[start]];
    for k in 0..n {
        let i = (start + k) % n;
        run.push(p[(i + 1) % n]);
        let next = (i + 1) % n;
        if k == n - 1 || is_ground[next] != is_ground[i] {
            let slot = if is_ground[i] { slots.0 } else { slots.1 };
            part.add(slot, &revolve(&run, segments).transformed(at));
            run = vec![p[next]];
        }
    }
}

pub(super) fn ball_outer_ring(s: &BallSection, recess: bool, lands: (f32, f32)) -> Ring {
    let BallSection { ro, h, chamfer: c, rm, ball, .. } = *s;
    let rho = s.conform_o * 2.0 * ball;
    let cx = rm + ball - rho;
    let (rr, e) = if recess { (s.recess_r, s.recess_depth) } else { (lands.0.max(lands.1), 0.0) };
    let relief = (ro - rr) * 0.3;
    let drop = 0.004 * (ro - rr) + 0.01 * MM;
    let small = 0.25 * c;
    let mut pts = vec![
        (Vec2::new(rr + relief, -h), Corner::Sharp),
        (Vec2::new(rr + relief - 3.0 * drop, -h + drop), Corner::Sharp),
        (Vec2::new(rr, -h + drop), Corner::Chamfer(small)),
    ];
    if recess {
        pts.extend([(Vec2::new(rr, -h + e), Corner::Sharp), (Vec2::new(lands.1, -h + e), Corner::Chamfer(0.3 * small))]);
    } else {
        pts[2].0.x = lands.1;
    }
    let groove = |land: f32| (rho * rho - (land - cx).powi(2)).max(0.0).sqrt();
    let (a_lo, a_hi) = ((groove(lands.1)).atan2(lands.1 - cx), (groove(lands.0)).atan2(lands.0 - cx));
    for p in arc(Vec2::new(cx, 0.0), rho, -a_lo, a_hi, 16) {
        pts.push((p, Corner::Sharp));
    }
    if recess {
        pts.extend([(Vec2::new(lands.0, h - e), Corner::Chamfer(0.3 * small)), (Vec2::new(rr, h - e), Corner::Sharp)]);
    }
    pts.extend([
        (Vec2::new(if recess { rr } else { lands.0 }, h - drop), Corner::Chamfer(small)),
        (Vec2::new(rr + relief - 3.0 * drop, h - drop), Corner::Sharp),
        (Vec2::new(rr + relief, h), Corner::Sharp),
        (Vec2::new(ro, h), Corner::Fillet(c)),
        (Vec2::new(ro, -h), Corner::Fillet(c)),
    ]);
    pts.reverse();
    let (points, corners): (Vec<Vec2>, Vec<Corner>) = pts.into_iter().unzip();
    let profile = rounded(&points, &corners, true);
    let (top_land, low_land) = lands;
    let ground = move |m: Vec2| {
        let face = m.y.abs() > h - 1e-7 && m.x > rr + relief - 1e-7;
        let race = m.x > top_land.min(low_land) + 1e-7 && m.y.abs() < h - e - 1e-7 && m.x > cx;
        m.x > ro - 1e-7 || face || race
    };
    Ring { profile, ground: Box::new(ground) }
}

pub(super) fn ball_inner_ring(s: &BallSection, lands: (f32, f32), grooves: (bool, bool)) -> Ring {
    let BallSection { ri, h, chamfer: c, rm, ball, .. } = *s;
    let rho = s.conform_i * 2.0 * ball;
    let cx = rm - ball + rho;
    let face_w = lands.0.min(lands.1) - ri;
    let relief = face_w * 0.3;
    let drop = 0.004 * face_w + 0.01 * MM;
    let small = 0.25 * c;
    let (e, gd) = (s.recess_depth, 0.05 * ball);
    let mut pts = vec![(Vec2::new(ri, -h), Corner::Fillet(c)), (Vec2::new(lands.1 - relief, -h), Corner::Sharp)];
    pts.extend([
        (Vec2::new(lands.1 - relief + 3.0 * drop, -h + drop), Corner::Sharp),
        (Vec2::new(lands.1, -h + drop), Corner::Chamfer(small)),
    ]);
    if grooves.1 {
        pts.extend([
            (Vec2::new(lands.1, -h + 0.35 * e), Corner::Sharp),
            (Vec2::new(lands.1 - gd, -h + 0.75 * e), Corner::Sharp),
            (Vec2::new(lands.1, -h + 1.25 * e), Corner::Sharp),
        ]);
    }
    let groove = |land: f32| (rho * rho - (cx - land).powi(2)).max(0.0).sqrt();
    let (a_lo, a_hi) = (groove(lands.1).atan2(cx - lands.1), groove(lands.0).atan2(cx - lands.0));
    for p in arc(Vec2::new(cx, 0.0), rho, PI + a_lo, PI - a_hi, 16) {
        pts.push((p, Corner::Sharp));
    }
    if grooves.0 {
        pts.extend([
            (Vec2::new(lands.0, h - 1.25 * e), Corner::Sharp),
            (Vec2::new(lands.0 - gd, h - 0.75 * e), Corner::Sharp),
            (Vec2::new(lands.0, h - 0.35 * e), Corner::Sharp),
        ]);
    }
    pts.extend([
        (Vec2::new(lands.0, h - drop), Corner::Chamfer(small)),
        (Vec2::new(lands.0 - relief + 3.0 * drop, h - drop), Corner::Sharp),
        (Vec2::new(lands.0 - relief, h), Corner::Sharp),
        (Vec2::new(ri, h), Corner::Fillet(c)),
    ]);
    let (points, corners): (Vec<Vec2>, Vec<Corner>) = pts.into_iter().unzip();
    let profile = rounded(&points, &corners, true);
    let land = lands.0.max(lands.1);
    let ground = move |m: Vec2| {
        let face = m.y.abs() > h - 1e-7 && m.x < land - relief;
        let race = m.x < cx && m.x < land - 1e-7 && m.y.abs() < h - 1.3 * e && m.x > ri + 1e-7;
        m.x < ri + 1e-7 || face || race
    };
    Ring { profile, ground: Box::new(ground) }
}

fn ribbon_half(n: u32, rm: f32, ball: f32, w: f32, t: f32) -> Shape {
    let pocket = 1.04 * ball;
    let yb = 0.49 * t;
    let (nb, na) = (4u32, 18u32);
    let per = 2 * nb + na;
    let slices = 6;
    let pitch = TAU / n as f32;
    let mut rows: Vec<Vec<Vec3>> = Vec::with_capacity((n * per + 1) as usize);
    for k in 0..n * per {
        let (pocket_index, q) = (k / per, k % per);
        let theta_ball = pitch * pocket_index as f32;
        let at = |r: f32| -> (Vec2, Vec2) {
            let rho = (pocket * pocket - (r - rm).powi(2)).max(1e-12).sqrt();
            let phi_j = (yb / rho).clamp(-1.0, 1.0).asin();
            let half = 0.5 * pitch * r;
            let edge = rho * phi_j.cos();
            if q < nb {
                (Vec2::new(-half + (half - edge) * q as f32 / nb as f32, yb), Vec2::Y)
            } else if q < nb + na {
                let f = (q - nb) as f32 / (na - 1) as f32;
                let phi = (PI - phi_j) + (2.0 * phi_j - PI) * f;
                let normal = Vec2::from_angle(phi);
                (normal * rho, normal)
            } else {
                let j = q - nb - na;
                (Vec2::new(edge + (half - edge) * (j + 1) as f32 / (nb + 1) as f32, yb), Vec2::Y)
            }
        };
        let mut row = Vec::with_capacity(2 * slices + 2);
        for side in [1.0f32, -1.0] {
            for j in 0..=slices {
                let f = j as f32 / slices as f32;
                let r = if side > 0.0 { rm - w + 2.0 * w * f } else { rm + w - 2.0 * w * f };
                let (c, normal) = at(r);
                let p = c + normal * (0.5 * t * side);
                row.push(polar(r, theta_ball + p.x / r, p.y));
            }
        }
        rows.push(row);
    }
    rows.push(rows[0].clone());
    crate::mesh::grid(&rows, true).outward()
}

fn ribbon_rivets(n: u32, rm: f32, ball: f32, w: f32, t: f32) -> Shape {
    let pitch = TAU / n as f32;
    let bridge = 0.5 * pitch * rm - 1.04 * ball;
    let r = (0.35 * w).min(0.45 * bridge).max(0.2 * w);
    let top = 0.49 * t + 0.5 * t;
    let head = revolve(
        &[
            Vec2::new(0.0, top - 0.3 * t),
            Vec2::new(1.25 * r, top - 0.3 * t),
            Vec2::new(1.2 * r, top + 0.2 * r),
            Vec2::new(0.8 * r, top + 0.5 * r),
            Vec2::new(0.0, top + 0.6 * r),
        ],
        16,
    );
    let mut s = Shape::new();
    for k in 0..n {
        let theta = pitch * (k as f32 + 0.5);
        let at = Affine3A::from_translation(polar(rm, theta, 0.0));
        s.append_at(&head, at);
        s.append_at(&head, at * Affine3A::from_scale(Vec3::new(1.0, -1.0, 1.0)));
    }
    s
}

fn crown_cage(n: u32, rm: f32, ball: f32, w: f32, bottom: f32) -> Shape {
    let pocket = 1.03 * ball;
    let pitch = TAU / n as f32;
    let base_top = -0.45 * ball;
    let per = 24;
    let slices = 6;
    let mut section = Vec::new();
    section.push(Vec2::new(rm - w, bottom));
    section.push(Vec2::new(rm + w, bottom));
    for j in 0..=slices {
        section.push(Vec2::new(rm + w - 2.0 * w * j as f32 / slices as f32, base_top));
    }
    let ring = radial(section.len(), n * per, true, |theta, i| {
        let p = section[i];
        if i < 2 {
            return p;
        }
        let s = p.x * ((theta / pitch + 0.5).rem_euclid(1.0) - 0.5) * pitch;
        let d2 = s * s + (p.x - rm).powi(2);
        let seat = if d2 < pocket * pocket { -(pocket * pocket - d2).sqrt() } else { base_top };
        Vec2::new(p.x, seat.min(base_top).max(bottom + 0.2 * (base_top - bottom)))
    });
    let mut s = ring;
    let half = 0.5 * pitch * rm;
    let tip = 0.42 * ball;
    let y0 = base_top - 0.3 * (base_top - bottom);
    let side = |y: f32| half - (pocket * pocket - y * y).max(0.0).sqrt();
    let mut outline = Vec::new();
    let rows = 10;
    for k in 0..=rows {
        let y = y0 + (tip - y0) * k as f32 / rows as f32;
        outline.push(Vec2::new(side(y.min(pocket * 0.999)), y));
    }
    let width_tip = side(tip);
    outline.push(Vec2::new(0.5 * width_tip, tip + 0.3 * width_tip));
    outline.push(Vec2::new(-0.5 * width_tip, tip + 0.3 * width_tip));
    for k in (0..=rows).rev() {
        let y = y0 + (tip - y0) * k as f32 / rows as f32;
        outline.push(Vec2::new(-side(y.min(pocket * 0.999)), y));
    }
    let prong = prism(&outline, &[], rm - w, rm + w, 0.12 * w);
    for k in 0..n {
        s.append_at(&prong, polar_frame(pitch * (k as f32 + 0.5)));
    }
    s
}

fn shield_section(s: &BallSection) -> (Vec<Vec2>, f32, f32) {
    let e = s.recess_depth;
    let t = 0.28 * e;
    let top = s.h - 0.3 * e;
    let (r_out, r_in) = (s.recess_r - 0.01 * s.ball, s.land_i + 0.04 * s.ball);
    let step0 = r_out - 0.18 * (r_out - r_in);
    let step1 = r_out - 0.32 * (r_out - r_in);
    let dz = 0.3 * e;
    let pts = [
        Vec2::new(r_in, top - dz - t),
        Vec2::new(step1, top - dz - t),
        Vec2::new(step0, top - t),
        Vec2::new(r_out, top - t),
        Vec2::new(r_out, top),
        Vec2::new(step0, top),
        Vec2::new(step1, top - dz),
        Vec2::new(r_in, top - dz),
    ];
    let corners = [
        Corner::Chamfer(0.3 * t),
        Corner::Fillet(t),
        Corner::Fillet(t),
        Corner::Chamfer(0.2 * t),
        Corner::Chamfer(0.2 * t),
        Corner::Fillet(t),
        Corner::Fillet(t),
        Corner::Chamfer(0.3 * t),
    ];
    (rounded(&pts, &corners, true), top, r_out)
}

fn seal_section(s: &BallSection) -> Vec<Vec2> {
    let e = s.recess_depth;
    let top = s.h - 0.12 * e;
    let (r_out, land) = (s.recess_r, s.land_i);
    let bead = 0.18 * (r_out - land);
    let web = r_out - bead - 0.25 * (r_out - land);
    let lip = land + 0.18 * (r_out - land);
    let tw = 0.32 * e;
    let pts = [
        Vec2::new(r_out, s.h - 0.97 * e),
        Vec2::new(r_out, top),
        Vec2::new(r_out - bead, top),
        Vec2::new(web, top - 0.22 * e),
        Vec2::new(lip, top - 0.28 * e),
        Vec2::new(land - 0.03 * s.ball, s.h - 0.75 * e),
        Vec2::new(lip, s.h - 1.25 * e),
        Vec2::new(web, top - 0.22 * e - tw),
        Vec2::new(r_out - bead, s.h - 0.97 * e),
    ];
    let corners = [
        Corner::Chamfer(0.05 * e),
        Corner::Fillet(0.1 * e),
        Corner::Fillet(0.15 * e),
        Corner::Fillet(0.3 * e),
        Corner::Fillet(0.15 * e),
        Corner::Fillet(0.04 * e),
        Corner::Fillet(0.1 * e),
        Corner::Fillet(0.3 * e),
        Corner::Fillet(0.05 * e),
    ];
    rounded(&pts, &corners, true)
}

fn add_closure(part: &mut Part, s: &BallSection, closure: Closure, top: bool, slots: (usize, usize), snap_ring: bool, segments: u32) {
    let flip = if top { Affine3A::IDENTITY } else { Affine3A::from_scale(Vec3::new(1.0, -1.0, 1.0)) };
    match closure {
        Closure::Open => {}
        Closure::Shield => {
            let (section, face, r_out) = shield_section(s);
            part.add(slots.0, &revolve_closed(&section, segments).transformed(flip));
            if snap_ring {
                let wire = 0.11 * s.recess_depth;
                let circle = crate::mesh::circle_at(Vec2::new(r_out - 0.3 * wire, face + wire), wire, 10);
                part.add(slots.0, &revolve_arc(&circle, 0.06, TAU - 0.06, segments).transformed(flip));
            }
        }
        Closure::Seal => part.add(slots.1, &revolve_closed(&seal_section(s), segments).transformed(flip)),
    }
}

pub fn deep_groove(rng: &mut Rng) -> Part {
    DeepGroove::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct DeepGroove {
    pub designation: String,
    pub size: Boundary,
    pub stainless: bool,
    pub closures: (Closure, Closure),
    pub crown: bool,
    pub c3: bool,
}

impl DeepGroove {
    pub fn sample(rng: &mut Rng) -> Self {
        let (designation, size) = sample_deep_groove(rng);
        Self::sample_rest(designation, size, rng)
    }

    pub fn designated(designation: &str, rng: &mut Rng) -> Option<Self> {
        let size = deep_groove_size(designation)?;
        Some(Self::sample_rest(designation.to_string(), size, rng))
    }

    pub fn with_bore(d: f32, rng: &mut Rng) -> Option<Self> {
        let mut choices: Vec<(String, f32)> = MINIATURE.iter().filter(|m| m.1 == d).map(|m| (m.0.to_string(), 0.12)).collect();
        if let Some(code) = code_of(d) {
            for (series, weight) in [("62", 0.38), ("60", 0.25), ("63", 0.15), ("69", 0.1)] {
                let name = format!("{series}{code:02}");
                if deep_groove_size(&name).is_some() {
                    choices.push((name, weight));
                }
            }
        }
        if choices.is_empty() {
            return None;
        }
        let pick = rng.weighted_index(&choices.iter().map(|c| c.1).collect::<Vec<_>>());
        Self::designated(&choices[pick].0, rng)
    }

    fn sample_rest(designation: String, size: Boundary, rng: &mut Rng) -> Self {
        let stainless = rng.chance(0.08);
        let closures = match rng.below(100) {
            0..=29 => (Closure::Open, Closure::Open),
            30..=62 => (Closure::Shield, Closure::Shield),
            63..=92 => (Closure::Seal, Closure::Seal),
            93..=96 => (Closure::Shield, Closure::Open),
            _ => (Closure::Seal, Closure::Open),
        };
        let crown = closures == (Closure::Open, Closure::Open) && rng.chance(0.2);
        Self { designation, size, stainless, closures, crown, c3: rng.chance(0.25) }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        build_deep_groove(self, rng)
    }
}

fn build_deep_groove(spec: &DeepGroove, rng: &mut Rng) -> Part {
    let (designation, size, stainless) = (&spec.designation, spec.size, spec.stainless);
    let (top, bottom) = spec.closures;
    let suffix = match (top, bottom) {
        (Closure::Shield, Closure::Shield) => *rng.choose(&["-ZZ", "-2Z", "ZZ"]),
        (Closure::Seal, Closure::Seal) => *rng.choose(&["-2RS", "-2RS1", "-2RSH", "-DDU", "2RS"]),
        (Closure::Shield, _) | (_, Closure::Shield) => "-Z",
        (Closure::Seal, _) | (_, Closure::Seal) => "-RS",
        _ => "",
    };
    let crown = spec.crown && top == Closure::Open && bottom == Closure::Open;
    let clearance = if spec.c3 { " C3" } else { "" };
    let name = format!("{}{designation}{suffix}{}{clearance}", if stainless { "S" } else { "" }, if crown { "-TN9" } else { "" });
    let mut part = Part::new("deep_groove_ball_bearing", name);
    let rings = (part.material(ground(rng, stainless)), part.material(turned(rng, stainless)));
    let s = BallSection::deep_groove(size, rng);
    let segments = (segments_for(s.ro) * 5 / 4).min(192) / 4 * 4;
    let recess = top != Closure::Open || bottom != Closure::Open || rng.chance(0.7);
    add_ring(&mut part, &ball_outer_ring(&s, recess, (s.land_o, s.land_o)), rings, segments);
    let grooves = (top != Closure::Open, bottom != Closure::Open);
    add_ring(&mut part, &ball_inner_ring(&s, (s.land_i, s.land_i), grooves), rings, segments);

    let closures = (part.material(shield_steel(rng, stainless)), part.material(seal_rubber(rng)));
    let snap_ring = rng.chance(0.5);
    add_closure(&mut part, &s, top, true, closures, snap_ring, segments);
    add_closure(&mut part, &s, bottom, false, closures, snap_ring, segments);

    let n = ((TAU * s.rm / (2.0 * s.ball * rng.range(&(1.55..1.75)))) as u32).max(6);
    let visible = top == Closure::Open || bottom == Closure::Open;
    if visible {
        let balls = part.material(polished(rng, stainless));
        for k in 0..n {
            part.add(balls, &ball(s.ball, polar(s.rm, TAU * k as f32 / n as f32, 0.0)));
        }
        let w = s.ball * rng.range(&(0.5..0.6));
        if crown {
            let cage = part.material(Cage::Polyamide.material(rng));
            part.add(cage, &crown_cage(n, s.rm, s.ball, w, (-1.22 * s.ball).max(-s.h + 1.1 * s.recess_depth)));
        } else {
            let cage = part.material(Cage::Steel.material(rng));
            let t = (0.08 * s.ball).max(0.15 * MM);
            let half = ribbon_half(n, s.rm, s.ball, w, t);
            part.add(cage, &half);
            part.add(cage, &half.transformed(Affine3A::from_scale(Vec3::new(1.0, -1.0, 1.0))));
            part.add(cage, &ribbon_rivets(n, s.rm, s.ball, w, t));
        }
    }

    part.hulls(hull::ring(s.ri, s.ro, -s.h, s.h, 8));
    part.symmetry(match (top, bottom, crown) {
        (Closure::Open, Closure::Open, false) => Symmetry::dihedral(Vec3::Y, n, Vec3::X),
        _ if !visible => Symmetry::revolution_flip(Vec3::Y, Vec3::X),
        _ => Symmetry::cyclic(Vec3::Y, n),
    });
    part
}

pub(super) fn bars(bar: &Shape, n: u32, theta0: f32, frame: impl Fn(f32) -> Affine3A) -> Shape {
    let mut s = Shape::new();
    for k in 0..n {
        s.append_at(bar, frame(theta0 + TAU * k as f32 / n as f32));
    }
    s
}

pub(super) fn sphere_outer_ring(ro: f32, h: f32, chamfer: f32, sphere: f32, groove: Option<(f32, f32)>) -> Ring {
    let face = (sphere * sphere - h * h).sqrt();
    let a = (h / sphere).asin();
    let mut pts = vec![(Vec2::new(face, -h), Corner::Chamfer(0.3 * chamfer)), (Vec2::new(ro, -h), Corner::Fillet(chamfer))];
    if let Some((w, depth)) = groove {
        pts.extend([
            (Vec2::new(ro, -0.5 * w), Corner::Fillet(0.2 * w)),
            (Vec2::new(ro - depth, -0.3 * w), Corner::Fillet(0.3 * w)),
            (Vec2::new(ro - depth, 0.3 * w), Corner::Fillet(0.3 * w)),
            (Vec2::new(ro, 0.5 * w), Corner::Fillet(0.2 * w)),
        ]);
    }
    pts.extend([(Vec2::new(ro, h), Corner::Fillet(chamfer)), (Vec2::new(face, h), Corner::Chamfer(0.3 * chamfer))]);
    pts.extend(arc(Vec2::ZERO, sphere, a, -a, 24).into_iter().skip(1).take(23).map(|p| (p, Corner::Sharp)));
    let (points, corners): (Vec<Vec2>, Vec<Corner>) = pts.into_iter().unzip();
    let profile = rounded(&points, &corners, true);
    let ground = move |m: Vec2| m.x > ro - 1e-7 || (m.y.abs() > h - 1e-7 && m.x < ro - chamfer) || (m.x < face && m.y.abs() < h - 1e-7);
    Ring { profile, ground: Box::new(ground) }
}
