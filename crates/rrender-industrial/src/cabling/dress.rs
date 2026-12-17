use std::f32::consts::TAU;
use std::sync::{Arc, OnceLock};

use glam::{Affine3A, Mat3, Quat, Vec2, Vec3};
use rrender_model::{Material, Rng, Texture};

use super::Lay;
use super::bundle::TieAt;
use super::kinds::TIE_SIZES;
use super::layout::PathWalk;
use super::path::length;
use crate::Part;
use crate::mesh::{circle, convex_hull, cuboid, densify, grid, offset, path_frames, rounded_box, rounded_rect, sweep};
use crate::metric::MM;

fn tie_color(rng: &mut Rng) -> Vec3 {
    match rng.below(10) {
        0..=5 => Vec3::new(0.82, 0.8, 0.72),
        6..=8 => Vec3::splat(0.025),
        _ => *rng.choose(&[Vec3::new(0.6, 0.03, 0.02), Vec3::new(0.02, 0.12, 0.5), Vec3::new(0.75, 0.55, 0.02)]),
    }
}

pub fn tie(part: &mut Part, at: &TieAt, extra: &[Vec2], color: Option<Vec3>, lay: &Lay, rng: &mut Rng) {
    let mut points = at.section.clone();
    points.extend_from_slice(extra);
    let hull = convex_hull(&points);
    if hull.len() < 3 {
        return;
    }
    let perimeter: f32 = (0..hull.len()).map(|i| hull[i].distance(hull[(i + 1) % hull.len()])).sum();
    let size = TIE_SIZES.iter().position(|(_, _, l)| perimeter < 0.8 * l[l.len() - 1] * MM).unwrap_or(TIE_SIZES.len() - 1);
    let size = (size + usize::from(rng.chance(0.3))).min(TIE_SIZES.len() - 1);
    let (w, t) = (TIE_SIZES[size].0 * MM, TIE_SIZES[size].1 * MM);
    let color = color.unwrap_or_else(|| tie_color(rng));
    let nylon = part.material(Material::plastic(color * rng.range(&(0.92..1.04)), rng.range(&(0.3..0.45))));
    let tilt = (4.0 + 10.0 * (1.0 - lay.tidiness)).to_radians();
    let frame = at.frame * Affine3A::from_rotation_x(rng.normal() * tilt) * Affine3A::from_rotation_y(rng.normal() * 0.5 * tilt);
    let loop2: Vec<Vec2> = densify(&offset(&hull, 0.5 * t + 0.05 * MM), 1.5 * MM, true);
    let loop3: Vec<Vec3> = loop2.iter().map(|p| frame.transform_point3(p.extend(0.0))).collect();
    let axis = frame.transform_vector3(Vec3::Z).normalize();
    part.add(nylon, &sweep(&loop3, &rounded_rect(Vec2::new(w, t), 0.3 * t), true, false, axis));
    let roll = Vec2::from_angle(rng.range(&(0.0..TAU)));
    let center = loop2.iter().sum::<Vec2>() / loop2.len() as f32;
    let k = (0..loop2.len()).max_by(|&a, &b| (loop2[a] - center).dot(roll).total_cmp(&(loop2[b] - center).dot(roll))).unwrap_or(0);
    let (p, q) = (loop2[k], loop2[(k + 1) % loop2.len()]);
    let along = (q - p).normalize_or(Vec2::X);
    let out = -along.perp();
    let (head_l, head_w) = (w * 1.1 + 2.5 * MM, w + 2.4 * MM);
    let head_h = (2.2 * t + 2.0 * MM).max(0.9 * head_l).min(head_l);
    let head_frame = frame * Affine3A::from_mat3_translation(Mat3::from_cols(along.extend(0.0), out.extend(0.0), Vec3::Z), p.extend(0.0));
    part.add(
        nylon,
        &rounded_box(Vec3::new(-0.5 * head_l, -0.5 * t, -0.5 * head_w), Vec3::new(0.5 * head_l, head_h, 0.5 * head_w), 0.5 * MM)
            .transformed(head_frame),
    );
    let tail = match rng.below(20) {
        _ if rng.chance(0.55 + 0.35 * lay.tidiness) => rng.range(&(0.4..2.0)) * MM,
        0..=15 => rng.range(&(8.0..60.0)) * MM,
        _ => rng.range(&(3.0..12.0)) * MM,
    };
    let lean = rng.range(&(0.15..0.9));
    let dir = (along * lean.cos() + out * lean.sin()).extend(0.0);
    let start = Vec3::new(0.5 * head_l * along.x, 0.5 * head_l * along.y, 0.0) + out.extend(0.0) * (0.5 * head_h);
    let base = Affine3A::from_translation(p.extend(0.0));
    let tail_path =
        [frame.transform_point3(base.transform_point3(start)), frame.transform_point3(base.transform_point3(start + dir * tail))];
    part.add(nylon, &sweep(&tail_path, &rounded_rect(Vec2::new(w * 0.9, t), 0.3 * t), false, true, axis));
}

pub fn lacing(part: &mut Part, ties: &[TieAt], lay: &Lay, rng: &mut Rng) {
    let color = *rng.choose(&[Vec3::new(0.75, 0.7, 0.55), Vec3::new(0.85, 0.83, 0.78), Vec3::splat(0.03)]);
    let cord = part.material(Material::plastic(color, rng.range(&(0.5..0.7))));
    let r = rng.range(&(0.5..0.8)) * MM;
    let mut tops = Vec::new();
    for at in ties {
        let ring: Vec<Vec3> = offset(&at.section, r).iter().map(|p| at.frame.transform_point3(p.extend(0.0))).collect();
        let axis = at.frame.transform_vector3(Vec3::Z).normalize();
        part.add(cord, &sweep(&ring, &circle(r, 8), true, false, axis));
        let top = *ring.iter().max_by(|a, b| a.dot(-lay.down).total_cmp(&b.dot(-lay.down))).expect("a ring");
        part.add(cord, &crate::mesh::sphere(2.2 * r, 10).transformed(Affine3A::from_translation(top)));
        tops.push(top);
    }
    for w in tops.windows(2) {
        part.add(cord, &sweep(&[w[0], w[1]], &circle(r, 8), false, true, -lay.down));
    }
}

pub fn spiral_wrap(part: &mut Part, path: &[Vec3], radius: f32, pitch: f32, color: Vec3, rng: &mut Rng) {
    let slot = part.material(Material::plastic(color, rng.range(&(0.2..0.4))));
    let (width, thick) = (0.55 * pitch, 0.7 * MM);
    let frames = path_frames(path, false, Vec3::Y);
    let total = length(path);
    let steps = ((total / pitch) * 24.0).ceil() as usize;
    let phase = rng.range(&(0.0..TAU));
    let mut rows = Vec::with_capacity(steps + 1);
    let mut walk = PathWalk::new(path);
    for k in 0..=steps {
        let s = total * k as f32 / steps as f32;
        let (i, c) = walk.to(s);
        let (t, n) = frames[i];
        let b = t.cross(n);
        let a = phase + TAU * s / pitch;
        let radial = n * a.cos() + b * a.sin();
        let (lo, hi) = (radius + 0.5 * thick, radius + 1.5 * thick);
        rows.push(vec![
            c + radial * lo - t * 0.5 * width,
            c + radial * lo + t * 0.5 * width,
            c + radial * hi + t * 0.5 * width,
            c + radial * hi - t * 0.5 * width,
        ]);
    }
    part.add(slot, &grid(&rows, true));
}

pub fn braid(part: &mut Part, path: &[Vec3], radius: f32, color: Vec3, rng: &mut Rng) {
    let id = part.texture(braid_texture());
    let pitch = rng.range(&(3.0..5.0)) * MM;
    let m = Material::plastic(color, rng.range(&(0.35..0.55))).tint(color).base_texture(id).uv_scale(Vec2::splat(1.0 / pitch));
    let slot = part.material(m);
    part.add(slot, &sweep(path, &circle(radius * 1.08 + 0.4 * MM, 20), false, true, Vec3::Y));
}

pub(super) fn braid_texture() -> Arc<Texture> {
    static BRAID: OnceLock<Arc<Texture>> = OnceLock::new();
    BRAID
        .get_or_init(|| {
            let n = 32;
            let data = (0..n * n)
                .flat_map(|i| {
                    let (x, y) = ((i % n) as f32 / n as f32, (i / n) as f32 / n as f32);
                    let (u, v) = ((x + y).fract(), (x - y + 1.0).fract());
                    let over = ((x + y) * 2.0).floor() as i32 % 2 == 0;
                    let strand = if over { (u * 4.0).fract() } else { (v * 4.0).fract() };
                    let shade = (255.0 * (0.55 + 0.45 * (std::f32::consts::PI * strand).sin())) as u8;
                    [shade, shade, shade, 255]
                })
                .collect();
            Arc::new(Texture::from_rgba8(n as u32, n as u32, data).expect("braid texture"))
        })
        .clone()
}

#[allow(clippy::too_many_arguments)]
pub fn sleeve(part: &mut Part, path: &[Vec3], from: f32, long: f32, radius: f32, color: Vec3, loose: bool, rng: &mut Rng) {
    let total = length(path);
    let (a, b) = (from.clamp(0.0, total), (from + long).clamp(0.0, total));
    if b - a < 1e-4 {
        return;
    }
    let points = super::path::section(path, a, b);
    let slot = part.material(Material::plastic(color, if loose { rng.range(&(0.3..0.45)) } else { rng.range(&(0.6..0.8)) }));
    let grow = if loose { 0.35 * MM } else { 0.12 * MM };
    part.add(slot, &sweep(&points, &circle(radius + grow, 16), false, true, Vec3::Y));
}

pub fn coiled_end(part: &mut Part, end: super::End, radius: f32, turns: f32, cable: &super::Cable, lay: &Lay, rng: &mut Rng) -> Vec<Vec3> {
    let up = -lay.down;
    let x = (end.dir - up * end.dir.dot(up)).normalize_or(up.any_orthonormal_vector());
    let frame = Affine3A::from_mat3_translation(Mat3::from_cols(x, up.cross(x), up), end.at);
    let coil = super::layout::coil(frame, radius, turns, cable, rng);
    let steps = (coil.len() - 1).max(1) as f32;
    let to_frame = frame.inverse();
    let coil: Vec<Vec3> = coil
        .iter()
        .enumerate()
        .map(|(i, p)| {
            let q = to_frame.transform_point3(*p);
            let out = (q.truncate() - Vec2::new(0.0, radius)).normalize_or_zero();
            let grow = 1.1 * cable.diameter * turns * i as f32 / steps;
            frame.transform_point3((q.truncate() + out * grow).extend(0.3 * q.z))
        })
        .collect();
    let center = frame.transform_point3(Vec3::new(0.0, radius, 0.0));
    for k in 0..1 + usize::from(rng.chance(0.35)) {
        let angle = std::f32::consts::PI * (0.8 + 0.6 * k as f32) + rng.range(&(-0.3..0.3));
        let radial = frame.transform_vector3(Vec3::new(angle.sin(), -angle.cos(), 0.0));
        let along = up.cross(radial);
        let mut section = Vec::new();
        let mut mid = Vec3::ZERO;
        let mut count = 0.0;
        for w in coil.windows(2) {
            let (a, b) = ((w[0] - center).dot(along), (w[1] - center).dot(along));
            if a <= 0.0 && b > 0.0 && (w[0] - center).dot(radial) > 0.0 {
                let p = w[0].lerp(w[1], a / (a - b));
                mid += p;
                count += 1.0;
                section.push(p);
            }
        }
        if count < 1.0 {
            continue;
        }
        let mid = mid / count;
        let tie_frame = Affine3A::from_mat3_translation(Mat3::from_cols(up, radial, along), mid);
        let r = 0.5 * cable.diameter;
        let points: Vec<Vec2> = section
            .iter()
            .flat_map(|p| {
                let q = Vec2::new((*p - mid).dot(up), (*p - mid).dot(radial));
                (0..12).map(move |j| q + Vec2::from_angle(TAU * j as f32 / 12.0) * r)
            })
            .collect();
        tie(part, &TieAt { frame: tie_frame, section: convex_hull(&points) }, &[], None, lay, rng);
    }
    coil
}

pub fn loose_end(part: &mut Part, cable: &super::Cable, far: super::End, cores: &[super::Cable], lay: &Lay, rng: &mut Rng) -> Vec<Vec3> {
    let side = far.dir.cross(lay.down).normalize_or(far.dir.any_orthonormal_vector());
    match rng.below(10) {
        0..=3 => {
            let radius = cable.min_bend * rng.range(&(1.05..1.3)) + 0.01;
            coiled_end(part, far, radius, rng.count(&(2..5)) as f32, cable, lay, rng)
        }
        4..=7 if !cores.is_empty() => {
            stripped_end(part, cable, far, cores, lay, rng);
            Vec::new()
        }
        _ => {
            let away = side * rng.normal() * 0.4 - far.dir;
            let mut path = super::layout::hang(super::End::new(far.at, away), rng.range(&(0.1..0.25)), cable, lay, rng);
            path.reverse();
            path
        }
    }
}

pub fn stripped_end(part: &mut Part, cable: &super::Cable, far: super::End, cores: &[super::Cable], lay: &Lay, rng: &mut Rng) {
    let side = far.dir.cross(lay.down).normalize_or(far.dir.any_orthonormal_vector());
    let r = 0.5 * cable.diameter;
    for (k, core) in cores.iter().enumerate() {
        let rc = 0.5 * core.diameter;
        let offset = side * (k as f32 - 0.5 * (cores.len() - 1) as f32) * 0.7 * (r - rc).max(rc);
        let out = super::End::new(far.at + offset + far.dir * 3.0 * MM, side * rng.range(&(-0.6..0.6)) - far.dir);
        let path = super::layout::hang(out, rng.range(&(0.04..0.12)), core, lay, rng);
        core.add(part, &path, -lay.down, rng);
        let (tip, dir) = super::path::along(&path, length(&path));
        let bare = super::Cable {
            name: "Stripped conductor".into(),
            jacket: super::kinds::Jacket::Braid,
            color: Vec3::new(0.78, 0.42, 0.25),
            stripe: None,
            diameter: 0.55 * core.diameter,
            ..core.clone()
        };
        bare.add(part, &[tip - dir * 1.0 * MM, tip + dir * rng.range(&(6.0..11.0)) * MM], -lay.down, rng);
    }
}

pub fn flag(part: &mut Part, at: Vec3, dir: Vec3, radius: f32, rng: &mut Rng) {
    let slot = part.material(Material::plastic(Vec3::splat(0.85), rng.range(&(0.4..0.6))));
    let dir = dir.normalize_or(Vec3::Y);
    let side = Quat::from_axis_angle(dir, rng.range(&(0.0..TAU))) * dir.any_orthonormal_vector();
    let (len, wid) = (rng.range(&(18.0..30.0)) * MM, rng.range(&(8.0..14.0)) * MM);
    let frame = Affine3A::from_mat3_translation(Mat3::from_cols(side, dir, side.cross(dir)), at);
    part.add(slot, &cuboid(Vec3::new(radius, -0.5 * wid, -0.2 * MM), Vec3::new(radius + len, 0.5 * wid, 0.2 * MM)).transformed(frame));
    part.add(slot, &sweep(&[at - dir * 0.5 * wid, at + dir * 0.5 * wid], &circle(radius + 0.2 * MM, 12), false, true, side));
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cabling::bundle::{Strand, lay as lay_bundle};

    #[test]
    fn dressings_wrap_what_they_dress() {
        let mut rng = Rng::new(8);
        let spine = [Vec3::ZERO, Vec3::new(0.4, 0.0, 0.0)];
        let strands: Vec<Strand> =
            (0..6).map(|i| Strand { radius: 0.003, join: 0.0, leave: 0.4, enter: Vec2::from_angle(i as f32) * 0.004 }).collect();
        let lay = Lay::new(0.5, Vec3::NEG_Y);
        let bundle = lay_bundle(&spine, Vec3::Y, &strands, &[0.1, 0.25], &lay, &mut rng);
        let mut part = Part::new("dressing", "test");
        for at in &bundle.ties {
            tie(&mut part, at, &[Vec2::new(0.0, -0.02)], None, &lay, &mut rng);
        }
        let b = part.bounds();
        assert!(b.min.z < -0.02 && b.max.z < 0.03 && b.min.x > 0.0 && b.max.x < 0.4, "{b:?}");
        let before = part.pieces.len();
        lacing(&mut part, &bundle.ties, &lay, &mut rng);
        spiral_wrap(&mut part, &spine, 0.01, 0.015, Vec3::splat(0.02), &mut rng);
        braid(&mut part, &spine, 0.01, Vec3::splat(0.05), &mut rng);
        sleeve(&mut part, &spine, 0.05, 0.03, 0.01, Vec3::splat(0.02), false, &mut rng);
        flag(&mut part, Vec3::new(0.2, 0.0, 0.0), Vec3::X, 0.003, &mut rng);
        assert_eq!(part.pieces.len(), before + 5);
        assert!(part.pieces.iter().all(|p| !p.is_empty()));
        let cable = crate::cabling::Cable::multicore(4, 1.0, &mut rng);
        let floor = Lay::new(0.5, Vec3::NEG_Y).with_floor(0.0);
        let end = crate::cabling::End::new(Vec3::new(0.0, 0.5 * cable.diameter, 0.0), Vec3::X);
        let mut ties = Part::new("dressing", "ties");
        let coil = coiled_end(&mut ties, end, 0.08, 3.0, &cable, &floor, &mut rng);
        assert!(
            !ties.pieces.is_empty()
                && coil.iter().all(|p| p.distance(Vec3::new(0.0, p.y, -0.08)) < 0.13 && p.y > 0.0 && p.y < 2.0 * cable.diameter)
        );
        let last = coil[coil.len() - 1];
        assert!(last.x.abs() < 0.01 && last.z > 0.0 && last.z < 0.05, "outside its turns: {last}");
        let cores: Vec<_> = (0..4).map(|k| crate::cabling::Cable::wire(1.0, crate::cabling::kinds::WIRE_COLORS[k].1)).collect();
        for seed in 0..12 {
            let mut rng = Rng::new(seed);
            let mut part = Part::new("dressing", "end");
            let path = loose_end(&mut part, &cable, end, &cores, &floor, &mut rng);
            assert!(path.is_empty() || path[path.len() - 1].distance(end.at) < 0.06, "seed {seed}");
            assert!(path.iter().all(|p| p.y > 0.0), "seed {seed}: on the floor");
        }
        let spiral = part.pieces[before + 1].bounds();
        assert!(spiral.max.y < 0.014 && spiral.min.y > -0.014, "{spiral:?}");
    }
}
