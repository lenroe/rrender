use std::f32::consts::TAU;

use glam::{Affine3A, Mat3, Vec2, Vec3};
use rrender_model::Rng;

use super::Lay;
use super::layout::resample;
use super::path::bundle_radius;
use crate::mesh::path_frames;

#[derive(Clone, Copy, Debug)]
pub struct Strand {
    pub radius: f32,
    pub join: f32,
    pub leave: f32,
    pub enter: Vec2,
}

#[derive(Clone, Debug)]
pub struct TieAt {
    pub frame: Affine3A,
    pub section: Vec<Vec2>,
}

#[derive(Clone, Debug)]
pub struct Bundle {
    pub paths: Vec<Vec<Vec3>>,
    pub ties: Vec<TieAt>,
}

pub fn tie_stations(from: f32, to: f32, spacing: f32, lay: &Lay, rng: &mut Rng) -> Vec<f32> {
    let mut out = Vec::new();
    let jitter = 0.15 + 0.15 * (1.0 - lay.tidiness);
    let mut s = from + spacing * rng.range(&(0.3..0.8));
    while s < to {
        if !lay.outlier(0.15, rng) {
            out.push(s);
        }
        s += spacing * (1.0 + jitter * rng.range(&(-1.0..1.0)));
    }
    out
}

struct Drift {
    modes: [(f32, f32, f32); 4],
}

impl Drift {
    fn new(rng: &mut Rng) -> Self {
        Self { modes: std::array::from_fn(|_| (rng.range(&(0.5..1.0)), TAU / rng.range(&(0.08..0.35)), rng.range(&(0.0..TAU)))) }
    }

    fn at(&self, s: f32) -> Vec2 {
        let f = |m: &(f32, f32, f32)| m.0 * (m.1 * s + m.2).sin();
        Vec2::new(f(&self.modes[0]) + f(&self.modes[1]), f(&self.modes[2]) + f(&self.modes[3]))
    }
}

pub fn lay(spine: &[Vec3], up: Vec3, strands: &[Strand], ties: &[f32], lay: &Lay, rng: &mut Rng) -> Bundle {
    let mean_r = strands.iter().map(|s| s.radius).sum::<f32>() / strands.len().max(1) as f32;
    let step = (1.5 * mean_r).clamp(2.0e-3, 8.0e-3);
    let spine = resample(spine, step);
    let frames = path_frames(&spine, false, up);
    let mut along = vec![0.0f32];
    for w in spine.windows(2) {
        along.push(along[along.len() - 1] + w[0].distance(w[1]));
    }
    let untidy = 1.0 - lay.tidiness;
    let drifts: Vec<Drift> = strands.iter().map(|_| Drift::new(rng)).collect();
    let bulge = 0.08 + 0.35 * untidy;
    let mut offsets: Vec<Option<Vec2>> = vec![None; strands.len()];
    let mut paths: Vec<Vec<Vec3>> = vec![Vec::new(); strands.len()];
    let mut out_ties = Vec::new();
    let mut tie_k = 0;
    for (k, (&p, &s)) in spine.iter().zip(&along).enumerate() {
        let (t, n) = frames[k];
        let b = t.cross(n);
        let active: Vec<usize> = (0..strands.len()).filter(|&i| strands[i].join <= s + 1e-6 && s <= strands[i].leave + 1e-6).collect();
        let count = active.len();
        let pack = bundle_radius(count.max(1), mean_r);
        let prev_tie = ties.iter().rev().find(|&&x| x <= s).copied();
        let next_tie = ties.iter().find(|&&x| x > s).copied();
        let open = match (prev_tie, next_tie) {
            (Some(a), Some(c)) => (std::f32::consts::PI * (s - a) / (c - a)).sin(),
            (Some(a), None) => ((s - a) / 0.1).min(1.0),
            (None, Some(c)) => ((c - s) / 0.1).min(1.0),
            (None, None) => 1.0,
        };
        let at_tie = tie_k < ties.len() && s >= ties[tie_k];
        let room = pack * if at_tie { 1.0 } else { 1.0 + bulge * open };
        let sink = Vec2::new(lay.down.dot(n), lay.down.dot(b));
        let ds = if k > 0 { s - along[k - 1] } else { 0.0 };
        for &i in &active {
            let r = strands[i].radius;
            let o = match offsets[i] {
                None => strands[i].enter,
                Some(o) => {
                    let drift = (drifts[i].at(s) - drifts[i].at(s - ds)) * pack * (0.3 + 1.2 * untidy);
                    o + drift + sink * 0.15 * r * open
                }
            };
            offsets[i] = Some(if at_tie { o * 0.8 } else { o });
        }
        for _ in 0..16 {
            for x in 0..count {
                for y in x + 1..count {
                    let (i, j) = (active[x], active[y]);
                    let (oi, oj) = (offsets[i].unwrap(), offsets[j].unwrap());
                    let d = oj - oi;
                    let need = 1.02 * (strands[i].radius + strands[j].radius);
                    let dist = d.length();
                    if dist < need {
                        let push =
                            if dist > 1e-7 { d / dist } else { Vec2::from_angle(TAU * (i * 7 + j) as f32 / 13.0) } * 0.5 * (need - dist);
                        offsets[i] = Some(oi - push);
                        offsets[j] = Some(oj + push);
                    }
                }
            }
            for &i in &active {
                let o = offsets[i].unwrap();
                let most = (room - strands[i].radius).max(0.0);
                if o.length() > most {
                    offsets[i] = Some(o.normalize_or_zero() * most);
                }
            }
        }
        for &i in &active {
            let o = offsets[i].unwrap();
            paths[i].push(p + n * o.x + b * o.y);
        }
        if at_tie {
            tie_k += 1;
            let mut section = Vec::new();
            for &i in &active {
                let o = offsets[i].unwrap();
                section.extend((0..12).map(|a| o + Vec2::from_angle(TAU * a as f32 / 12.0) * strands[i].radius));
            }
            let section = crate::mesh::convex_hull(&section);
            if section.len() >= 3 {
                out_ties.push(TieAt { frame: Affine3A::from_mat3_translation(Mat3::from_cols(n, b, t), p), section });
            }
        }
    }
    Bundle { paths, ties: out_ties }
}

pub fn leads(exits: &[super::CableExit], spine: &[Vec3], up: Vec3, lay: &Lay, rng: &mut Rng) -> Vec<Vec<Vec3>> {
    let total = super::path::length(spine);
    let (t, n) = path_frames(spine, false, up)[0];
    let b = t.cross(n);
    let strands: Vec<Strand> = exits
        .iter()
        .map(|e| {
            let d = e.point() - spine[0];
            Strand { radius: 0.5 * e.diameter, join: 0.0, leave: total, enter: Vec2::new(d.dot(n), d.dot(b)) }
        })
        .collect();
    let bundle = self::lay(spine, up, &strands, &[], lay, rng);
    exits.iter().zip(bundle.paths).map(|(e, path)| std::iter::once(e.point()).chain(path.into_iter().skip(1)).collect()).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn strands_keep_apart_inside_a_lumpy_bundle_and_are_tied() {
        let mut rng = Rng::new(3);
        let spine = [Vec3::ZERO, Vec3::new(0.5, 0.0, 0.0)];
        let r = 0.003;
        let strands: Vec<Strand> =
            (0..12).map(|i| Strand { radius: r, join: 0.03 * i as f32, leave: 0.5, enter: Vec2::from_angle(i as f32) * 0.004 }).collect();
        let lay_ = Lay::new(0.2, Vec3::NEG_Y);
        let ties = tie_stations(0.05, 0.45, 0.1, &Lay::new(1.0, Vec3::NEG_Y), &mut rng);
        assert!(ties.len() >= 3 && ties.windows(2).all(|w| w[1] - w[0] > 0.06), "{ties:?}");
        let bundle = lay(&spine, Vec3::Y, &strands, &ties, &lay_, &mut rng);
        assert_eq!(bundle.ties.len(), ties.len());
        for (i, p) in bundle.paths.iter().enumerate() {
            assert!(!p.is_empty() && (p[0].x - strands[i].join).abs() < 0.01, "strand {i} joins where asked");
            assert!(p.iter().all(|q| q.y.abs() < 0.03 && q.z.abs() < 0.03), "within the bundle");
        }
        let n = bundle.paths[0].len();
        for k in 0..n {
            let pts: Vec<Vec3> = bundle.paths.iter().filter_map(|p| p.get(p.len() - n + k)).copied().collect();
            for i in 0..pts.len() {
                for j in i + 1..pts.len() {
                    assert!(pts[i].distance(pts[j]) > 1.8 * r, "station {k}: {i} and {j} overlap");
                }
            }
        }
        let moved = bundle.paths.iter().any(|p| (p[p.len() - 1] - p[p.len() / 2]).truncate().y.abs() > 0.002);
        assert!(moved);
    }
}
