use std::f32::consts::{PI, TAU};

use glam::Vec2;

use super::tools::Polar;
use crate::mesh::{Corner, arc, rounded};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Involute {
    pub teeth: f32,
    pub module: f32,
    pub pressure_angle: f32,
    pub addendum: f32,
    pub dedendum: f32,
    pub root_fillet: f32,
    pub tip_round: f32,
    pub shift: f32,
    pub backlash: f32,
    pub internal: bool,
}

fn inv(a: f32) -> f32 {
    a.tan() - a
}

impl Involute {
    pub fn spur(teeth: u32, module: f32) -> Self {
        Self {
            teeth: teeth as f32,
            module,
            pressure_angle: 20f32.to_radians(),
            addendum: 1.0,
            dedendum: 1.25,
            root_fillet: 0.38,
            tip_round: 0.06,
            shift: 0.0,
            backlash: 0.03,
            internal: false,
        }
    }

    pub fn helical(teeth: u32, module: f32, helix: f32) -> Self {
        let normal = Self::spur(teeth, module);
        let cos = helix.cos();
        Self { module: module / cos, pressure_angle: (normal.pressure_angle.tan() / cos).atan(), ..normal }.with_rack_in_modules_of(module)
    }

    fn with_rack_in_modules_of(self, normal: f32) -> Self {
        let k = normal / self.module;
        Self {
            addendum: self.addendum * k,
            dedendum: self.dedendum * k,
            root_fillet: self.root_fillet * k,
            tip_round: self.tip_round * k,
            backlash: self.backlash * k,
            ..self
        }
    }

    pub fn pitch_radius(&self) -> f32 {
        0.5 * self.teeth * self.module
    }

    pub fn base_radius(&self) -> f32 {
        self.pitch_radius() * self.pressure_angle.cos()
    }

    pub fn outer_radius(&self) -> f32 {
        if self.internal { self.external().root_radius() } else { self.tip_radius() }
    }

    pub fn inner_radius(&self) -> f32 {
        if self.internal { self.external().tip_radius() } else { self.root_radius() }
    }

    fn tip_radius(&self) -> f32 {
        self.pitch_radius() + self.module * (self.addendum + self.shift)
    }

    fn root_radius(&self) -> f32 {
        self.pitch_radius() - self.module * (self.dedendum - self.shift)
    }

    pub fn half_angle(&self, r: f32) -> f32 {
        let a = self.pressure_angle;
        let psi = (0.5 * PI + 2.0 * self.shift * a.tan() - self.backlash) / self.teeth;
        let rb = self.base_radius();
        let ar = (rb / r.max(rb)).min(1.0).acos();
        psi + inv(a) - inv(ar)
    }

    fn external(&self) -> Self {
        if !self.internal {
            return *self;
        }
        Self {
            addendum: self.dedendum,
            dedendum: self.addendum,
            root_fillet: self.tip_round,
            tip_round: self.root_fillet,
            shift: -self.shift,
            backlash: -self.backlash,
            internal: false,
            ..*self
        }
    }

    pub fn tooth(&self, flank_points: usize) -> Vec<Vec2> {
        let half = self.external().upper_half(flank_points);
        let mut out: Vec<Vec2> = half.iter().rev().map(|p| Vec2::new(-p.x, p.y)).collect();
        out.extend_from_slice(&half[1..]);
        out
    }

    fn upper_half(&self, flank_points: usize) -> Vec<Vec2> {
        let m = self.module;
        let space_mid = PI / self.teeth;
        let rb = self.base_radius();
        let rf = self.root_radius();
        let mut ra = self.tip_radius();
        if 2.0 * ra * self.half_angle(ra) < 0.25 * m {
            let (mut lo, mut hi) = (self.pitch_radius().min(ra), ra);
            for _ in 0..30 {
                let mid = 0.5 * (lo + hi);
                if 2.0 * mid * self.half_angle(mid) < 0.25 * m { hi = mid } else { lo = mid }
            }
            ra = lo;
        }
        let flank = |r: f32| Vec2::from_angle(self.half_angle(r)) * r;
        let tangent = |r: f32| {
            let h = 1e-4 * m;
            if r <= rb + h { flank(r).normalize() } else { (flank(r + h) - flank(r - h)).normalize() }
        };

        let mut tip_r = self.tip_round * m;
        let (mut tip_point, mut tip_flank, mut tip_center) = (flank(ra), flank(ra), flank(ra));
        while tip_r > 1e-3 * m {
            let p = flank(ra);
            let d = tangent(ra);
            let q = p - d.perp() * tip_r;
            let big = ra - tip_r;
            let disc = d.dot(q).powi(2) - q.length_squared() + big * big;
            if disc >= 0.0 {
                let t = -d.dot(q) + disc.sqrt();
                let c = q + d * t;
                if t <= 0.0 && c.to_angle() > 0.0 {
                    (tip_center, tip_flank, tip_point) = (c, p + d * t, c.normalize() * ra);
                    break;
                }
            }
            tip_r *= 0.7;
        }

        let r0 = rb.max(rf);
        let mut root_r = self.root_fillet * m;
        let mut fillet = None;
        while root_r > 1e-3 * m {
            let p = flank(r0);
            let d = tangent(r0);
            let q = p + d.perp() * root_r;
            let big = rf + root_r;
            let disc = d.dot(q).powi(2) - q.length_squared() + big * big;
            if disc >= 0.0 {
                let t = -d.dot(q) + disc.sqrt();
                let c = q + d * t;
                if c.to_angle() < space_mid && (p + d * t).length() < tip_flank.length() {
                    fillet = Some((c, p + d * t, c.normalize() * rf, t));
                    break;
                }
            }
            root_r *= 0.7;
        }

        let polar = |p: Vec2| Vec2::new(p.to_angle(), p.length());
        let mut out = vec![Vec2::new(0.0, ra)];
        if tip_r > 1e-3 * m {
            out.extend(short_arc(tip_center, tip_point, tip_flank, 3).into_iter().map(polar));
        } else {
            out.push(polar(flank(ra)));
        }
        let low = match fillet {
            Some((_, t_point, _, t)) if t >= 0.0 => t_point.length(),
            _ => r0,
        };
        let high = tip_flank.length();
        for k in 1..=flank_points {
            let s = 1.0 - (1.0 - k as f32 / flank_points as f32).powf(1.6);
            out.push(polar(flank(high + (low - high) * s)));
        }
        match fillet {
            Some((c, t_point, root_point, t)) => {
                if t < 0.0 {
                    out.push(polar(t_point));
                }
                out.extend(short_arc(c, t_point, root_point, 3).into_iter().skip(1).map(polar));
            }
            None if r0 > rf + 1e-6 * m => out.push(Vec2::new(self.half_angle(r0), rf)),
            None => {}
        }
        let last = out.last().copied().unwrap_or(Vec2::new(0.0, rf));
        let steps = (((space_mid - last.x) * rf / (0.4 * m)).ceil() as usize).clamp(1, 3);
        for k in 1..=steps {
            out.push(Vec2::new(last.x + (space_mid - last.x) * k as f32 / steps as f32, rf));
        }
        out
    }

    pub fn outline(&self, flank_points: usize) -> Vec<Vec2> {
        let z = self.teeth.round() as u32;
        let tooth = self.tooth(flank_points);
        let phase = if self.internal { PI / z as f32 } else { 0.0 };
        let mut out = Vec::with_capacity(tooth.len() * z as usize);
        for k in 0..z {
            let base = TAU * k as f32 / z as f32 + phase;
            out.extend(tooth[..tooth.len() - 1].iter().map(|p| Vec2::from_angle(base + p.x) * p.y));
        }
        out
    }

    pub fn polar(&self, flank_points: usize) -> Polar {
        Polar::from_outline(&self.outline(flank_points))
    }
}

fn short_arc(center: Vec2, from: Vec2, to: Vec2, steps: u32) -> Vec<Vec2> {
    let (a0, a1) = ((from - center).to_angle(), (to - center).to_angle());
    let mut d = a1 - a0;
    while d > PI {
        d -= TAU;
    }
    while d < -PI {
        d += TAU;
    }
    arc(center, from.distance(center), a0, a0 + d, steps)
}

pub fn rack_outline(teeth: u32, module: f32, pressure_angle: f32, bottom: f32, margin: f32) -> Vec<Vec2> {
    let p = PI * module;
    let (ha, hf) = (module, 1.25 * module);
    let slope = pressure_angle.tan();
    let s = 0.5 * p - 0.03 * module;
    let length = teeth as f32 * p;
    let x0 = -0.5 * length;
    let mut points = vec![Vec2::new(x0 - margin, bottom), Vec2::new(x0 + length + margin, bottom)];
    let mut corners = vec![Corner::Chamfer(0.3 * module), Corner::Chamfer(0.3 * module)];
    points.push(Vec2::new(x0 + length + margin, -hf));
    corners.push(Corner::Chamfer(0.2 * module));
    for k in (0..teeth).rev() {
        let c = x0 + (k as f32 + 0.5) * p;
        for (x, y, corner) in [
            (c + 0.5 * s + hf * slope, -hf, Corner::Fillet(0.38 * module)),
            (c + 0.5 * s - ha * slope, ha, Corner::Fillet(0.08 * module)),
            (c - 0.5 * s + ha * slope, ha, Corner::Fillet(0.08 * module)),
            (c - 0.5 * s - hf * slope, -hf, Corner::Fillet(0.38 * module)),
        ] {
            points.push(Vec2::new(x, y));
            corners.push(corner);
        }
    }
    points.push(Vec2::new(x0 - margin, -hf));
    corners.push(Corner::Chamfer(0.2 * module));
    rounded(&points, &corners, true)
}
