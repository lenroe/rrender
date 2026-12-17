use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::MM;
use super::tools::{BandHole, Polar, TurnSamples, din6885, keyed_bore, pierced_band};
use crate::Part;
use crate::hull::{self, Hull};
use crate::mesh::{Corner, Shape, circle, circle_at, gcd, plate, rounded, segments_for};
use crate::metric;

pub struct Wheel {
    pub rim: Vec<Vec2>,
    pub teeth: Option<Polar>,
    pub rim_inner: f32,
    pub web: (f32, f32),
    pub hub: (f32, f32, f32),
    pub bore: HubBore,
    pub holes: Option<(u32, f32, f32)>,
    pub twist: Option<(f32, f32)>,
    pub throat: Option<(f32, f32)>,
    pub edge: f32,
    pub fillet: f32,
    pub set_screws: Vec<f32>,
    pub set_screw: Option<(f32, f32)>,
}

pub fn set_screw_for(bore: f32) -> (f32, f32) {
    let d = 2.0 * bore / MM;
    let m = if d <= 8.0 {
        3.0
    } else if d <= 12.0 {
        4.0
    } else if d <= 17.0 {
        5.0
    } else if d <= 26.0 {
        6.0
    } else if d <= 45.0 {
        8.0
    } else {
        10.0
    };
    let size = metric::size(m).unwrap_or(&metric::SIZES[5]);
    (size.d * MM, size.pitch * MM)
}

#[derive(Clone, Copy, Debug)]
pub struct SetScrewSeat {
    pub frame: Affine3A,
    pub size: &'static metric::Metric,
    pub depth: f32,
    pub reach: f32,
}

impl SetScrewSeat {
    pub fn screw(&self) -> (crate::families::screws::SetScrew, Affine3A) {
        let room = self.reach / MM - 0.2;
        let length = metric::lengths(0.0, room).last().copied().unwrap_or(room.floor().max(2.0));
        let sunk = (self.reach - length * MM).max(0.0);
        (crate::families::screws::SetScrew::cup(self.size, length), self.frame * Affine3A::from_translation(Vec3::NEG_Y * sunk))
    }
}

pub fn set_screw_seats(angles: &[f32], radius: f32, bore: f32, y: f32) -> Vec<SetScrewSeat> {
    let (d, pitch) = set_screw_for(bore);
    let depth = radius - bore - 0.3 * d - 0.4 * MM;
    if depth <= 0.5 * d {
        return Vec::new();
    }
    let size = metric::Metric::of(d / MM);
    let reach = radius - bore;
    angles.iter().map(|&a| SetScrewSeat { frame: BandHole::set_screw(a, y, d, pitch, depth).frame(radius), size, depth, reach }).collect()
}

pub fn sample_set_screws(rng: &mut Rng) -> Vec<f32> {
    match rng.below(10) {
        0 | 1 => Vec::new(),
        2..=7 => vec![0.0],
        _ => vec![0.0, std::f32::consts::FRAC_PI_2],
    }
}

#[derive(Clone, Copy, Debug)]
pub struct HubBore {
    pub radius: f32,
    pub key: Option<(f32, f32)>,
}

impl HubBore {
    pub fn sample(rng: &mut Rng, hub_r: f32, keyed: f32) -> Self {
        const BORES: [f32; 24] = [
            4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 14.0, 15.0, 16.0, 18.0, 19.0, 20.0, 22.0, 24.0, 25.0, 28.0, 30.0, 32.0, 35.0, 40.0, 45.0, 50.0,
            55.0, 60.0,
        ];
        let max = 2.0 * hub_r / MM * rng.range(&(0.42..0.62));
        let fits: Vec<f32> = BORES.iter().copied().filter(|&d| d <= max).collect();
        let d = fits.last().copied().unwrap_or((max * 0.8).max(2.0));
        let d = if fits.len() > 2 && rng.chance(0.4) { fits[fits.len() - 2] } else { d };
        if d >= 6.0 && rng.chance(keyed) { Self::keyed(d) } else { Self::plain(d) }
    }

    pub fn plain(d: f32) -> Self {
        Self { radius: 0.5 * d * MM, key: None }
    }

    pub fn keyed(d: f32) -> Self {
        let key = (d >= 6.0).then(|| {
            let (b, _, _, t2) = din6885(d);
            (b * MM, t2 * MM)
        });
        Self { radius: 0.5 * d * MM, key }
    }

    pub fn diameter(&self) -> f32 {
        2.0 * self.radius
    }

    pub fn polar(&self) -> Polar {
        keyed_bore(self.radius, self.key)
    }

    pub fn name(&self) -> String {
        let d = 2.0 * self.radius / MM;
        if self.key.is_some() { format!("bore Ø{d:.0}H7, keyway") } else { format!("bore Ø{d:.0}") }
    }
}

impl Wheel {
    fn bottom(&self) -> f32 {
        self.rim[0].y
    }

    fn top(&self) -> f32 {
        self.rim[self.rim.len() - 1].y
    }

    pub fn add_to(&self, part: &mut Part, slot: usize) {
        let (shapes, hulls) = self.build();
        for s in &shapes {
            part.add(slot, s);
        }
        part.hulls(hulls);
    }

    pub fn build(&self) -> (Vec<Shape>, Vec<Hull>) {
        let (y0, y1) = (self.bottom(), self.top());
        let (rh, h0, h1) = self.hub;
        let (w0, w1) = self.web;
        let bore = self.bore.polar();
        let r_out = self.rim.iter().map(|p| p.x).fold(0.0, f32::max);
        let rim_from = self.rim_inner.min(self.teeth.as_ref().map_or(f32::MAX, Polar::min_radius)) - 0.5 * self.fillet;
        let twist = |p: Vec2| {
            let turn = match self.twist {
                Some((rate, mid)) if p.x >= rim_from => rate * (p.y - mid),
                _ => 0.0,
            };
            let lift = match self.throat {
                Some((rt, mid)) => {
                    let dy = (p.y - mid).abs().min(rt);
                    rt - (rt * rt - dy * dy).sqrt()
                }
                None => 0.0,
            };
            (turn, lift)
        };
        let (e, f) = (self.edge, self.fillet);
        let teeth_corner = if self.teeth.is_some() { Corner::Chamfer(0.7 * f) } else { Corner::Fillet(f) };
        let mut shapes = Vec::new();
        let hub_step = rh < self.rim_inner - 1e-5;
        let mut rim_points = self.rim.clone();
        if let Some(teeth) = &self.teeth {
            let r = teeth.min_radius() - 0.3 * MM;
            if r > self.rim_inner + 0.2 * MM && r < rim_points[0].x - 0.1 * MM {
                rim_points.insert(0, Vec2::new(r, y0));
                rim_points.push(Vec2::new(r, y1));
            }
        }
        let rim = || rim_points.iter().map(|&p| (p, Corner::Sharp));
        if self.holes.is_none() {
            let mut pts = vec![(Vec2::new(self.bore.radius, h0), Corner::Chamfer(e))];
            if h0 < w0 - 1e-6 {
                pts.push((Vec2::new(rh, h0), Corner::Chamfer(e)));
                pts.push((Vec2::new(rh, w0), teeth_corner));
            }
            if hub_step && w0 > y0 + 1e-6 {
                pts.push((Vec2::new(self.rim_inner, w0), teeth_corner));
                pts.push((Vec2::new(self.rim_inner, y0), Corner::Chamfer(e)));
            }
            pts.extend(rim());
            if hub_step && w1 < y1 - 1e-6 {
                pts.push((Vec2::new(self.rim_inner, y1), Corner::Chamfer(e)));
                pts.push((Vec2::new(self.rim_inner, w1), teeth_corner));
            }
            if h1 > w1 + 1e-6 {
                pts.push((Vec2::new(rh, w1), teeth_corner));
                pts.push((Vec2::new(rh, h1), Corner::Chamfer(e)));
            }
            pts.push((Vec2::new(self.bore.radius, h1), Corner::Chamfer(e)));
            let profile = dedup(corners_to_profile_closed(&pts));
            shapes.extend(self.turn_with_set_screws(&profile, Some(&bore), self.teeth.as_ref(), &twist));
        } else {
            let stub = (2.0 * f).max(0.04 * (self.rim_inner - rh)).max(1.5 * MM);
            let mut pts = vec![(Vec2::new(self.rim_inner - stub, w0), Corner::Sharp)];
            if w0 > y0 + 1e-6 {
                pts.push((Vec2::new(self.rim_inner, w0), teeth_corner));
                pts.push((Vec2::new(self.rim_inner, y0), Corner::Chamfer(e)));
            }
            pts.extend(rim());
            if w1 < y1 - 1e-6 {
                pts.push((Vec2::new(self.rim_inner, y1), Corner::Chamfer(e)));
                pts.push((Vec2::new(self.rim_inner, w1), teeth_corner));
            }
            pts.push((Vec2::new(self.rim_inner - stub, w1), Corner::Sharp));
            let profile = dedup(corners_to_profile_closed(&pts));
            shapes.push(TurnSamples::new(None, self.teeth.as_ref(), r_out).turn_with(&profile, true, |i| twist(profile[i])));

            let mut pts = vec![(Vec2::new(self.bore.radius, h0), Corner::Chamfer(e))];
            if h0 < w0 - 1e-6 {
                pts.push((Vec2::new(rh, h0), Corner::Chamfer(e)));
                pts.push((Vec2::new(rh, w0), Corner::Fillet(f)));
            }
            pts.push((Vec2::new(rh + stub, w0), Corner::Sharp));
            pts.push((Vec2::new(rh + stub, w1), Corner::Sharp));
            if h1 > w1 + 1e-6 {
                pts.push((Vec2::new(rh, w1), Corner::Fillet(f)));
                pts.push((Vec2::new(rh, h1), Corner::Chamfer(e)));
            }
            pts.push((Vec2::new(self.bore.radius, h1), Corner::Chamfer(e)));
            let profile = dedup(corners_to_profile_closed(&pts));
            shapes.extend(self.turn_with_set_screws(&profile, Some(&bore), None, &|_| (0.0, 0.0)));

            let (count, d, at) = self.holes.unwrap_or((0, 0.0, 0.0));
            let overlap = 0.5 * stub;
            let n = segments_for(self.rim_inner);
            let mut holes = vec![circle(rh + stub - overlap, n)];
            for k in 0..count {
                let a = std::f32::consts::TAU * (k as f32 + 0.5) / count as f32;
                holes.push(circle_at(Vec2::from_angle(a) * at, 0.5 * d, segments_for(0.5 * d).max(32)));
            }
            let skin = 0.02 * MM;
            shapes.push(plate(&circle(self.rim_inner - stub + overlap, n), &holes, w0 + skin, w1 - skin, e.min(0.2 * (w1 - w0))));
        }

        let mut hulls = hull::ring(self.rim_inner.min(rh).max(self.bore.radius), r_out, y0, y1, 12);
        if hub_step || h0 < y0 || h1 > y1 {
            hulls.extend(hull::ring(self.bore.radius, rh, h0, h1, 8));
        }
        if hub_step {
            hulls.extend(hull::ring(rh, self.rim_inner, w0, w1, 8));
        }
        (shapes, hulls)
    }

    fn turn_with_set_screws(
        &self,
        profile: &[Vec2],
        inner: Option<&Polar>,
        outer: Option<&Polar>,
        twist: &dyn Fn(Vec2) -> (f32, f32),
    ) -> Vec<Shape> {
        let rh = self.hub.0;
        let max_r = profile.iter().map(|p| p.x).fold(0.0, f32::max);
        let samples = TurnSamples::new(inner, outer, max_r);
        let n = profile.len();
        let on_hub = |i: usize| (profile[i].x - rh).abs() < 1e-6 && (profile[(i + 1) % n].x - rh).abs() < 1e-6;
        let span = |i: usize| (profile[(i + 1) % n].y - profile[i].y).abs();
        let hub_side = (0..n)
            .filter(|&i| on_hub(i) && profile[(i + 1) % n].y > profile[i].y)
            .max_by(|&a, &b| (profile[a].y + 0.1 * span(a)).total_cmp(&(profile[b].y + 0.1 * span(b))));
        let Some((i, (d, pitch))) = hub_side.zip(self.set_screw).filter(|&(i, (d, _))| !self.set_screws.is_empty() && span(i) > 1.5 * d)
        else {
            return vec![samples.turn_with(profile, true, |i| twist(profile[i]))];
        };
        let (y0, y1) = (profile[i].y, profile[(i + 1) % n].y);
        let depth = rh - self.bore.radius - 0.3 * d - 0.4 * MM;
        let open: Vec<Vec2> = (0..n).map(|k| profile[(i + 1 + k) % n]).collect();
        let mut shapes = vec![samples.turn_with(&open, false, |k| twist(open[k]))];
        if depth > 0.5 * d {
            let holes: Vec<BandHole> = self.set_screws.iter().map(|&a| BandHole::set_screw(a, 0.5 * (y0 + y1), d, pitch, depth)).collect();
            shapes.push(pierced_band(rh, y0, y1, &samples.angles(), &holes));
        } else {
            shapes.push(pierced_band(rh, y0, y1, &samples.angles(), &[]));
        }
        shapes
    }

    pub fn flips(&self) -> bool {
        let mid = 0.5 * (self.bottom() + self.top());
        let same = |a: f32, b: f32| (a + b - 2.0 * mid).abs() < 1e-5;
        same(self.hub.1, self.hub.2) && same(self.web.0, self.web.1)
    }

    pub fn symmetry(&self, n: u32) -> Symmetry {
        let mid = 0.5 * (self.bottom() + self.top());
        let shift = Affine3A::from_translation(Vec3::new(0.0, mid, 0.0));
        let flip = self.flips();
        if !self.set_screws.is_empty() && self.set_screw.is_some() {
            return Symmetry::none();
        }
        let around = match (self.holes, n) {
            (None, n) => n,
            (Some((count, ..)), 0) => count,
            (Some((count, ..)), n) => gcd(n, count),
        };
        let s = match (self.bore.key.is_some(), flip, around) {
            (true, true, _) => Symmetry { continuous: Vec::new(), discrete: vec![Affine3A::from_rotation_x(std::f32::consts::PI)] },
            (true, false, _) => Symmetry::none(),
            (false, true, 0) => Symmetry::revolution_flip(Vec3::Y, Vec3::X),
            (false, false, 0) => Symmetry::revolution(Vec3::Y),
            (false, true, n) => Symmetry::dihedral(Vec3::Y, n, Vec3::X),
            (false, false, n) => Symmetry::cyclic(Vec3::Y, n),
        };
        s.transformed(shift)
    }
}

pub fn corners_to_profile_closed(pts: &[(Vec2, Corner)]) -> Vec<Vec2> {
    let (p, c): (Vec<Vec2>, Vec<Corner>) = pts.iter().copied().unzip();
    rounded(&p, &c, true)
}

pub fn dedup(mut profile: Vec<Vec2>) -> Vec<Vec2> {
    profile.dedup_by(|a, b| a.distance(*b) < 1e-7);
    while profile.len() > 2 && profile[0].distance(profile[profile.len() - 1]) < 1e-7 {
        profile.pop();
    }
    profile
}

pub fn line(a: Vec2, b: Vec2, n: u32) -> Vec<Vec2> {
    (0..=n).map(|k| a.lerp(b, k as f32 / n as f32)).collect()
}
