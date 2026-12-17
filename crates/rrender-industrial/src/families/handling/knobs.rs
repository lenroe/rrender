use std::f32::consts::{PI, TAU};

use glam::{Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::shapes::{Finish, grip_plastic, insert_metal, sector_hull, stud, tapped_hole, threaded_insert};
use crate::finish::{self, Grain};
use crate::mesh::{Corner, densify, radial, revolve, rounded, segments_for};
use crate::metric::{self, MM, Metric};
use crate::{Part, hull};

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum KnobMount {
    Tapped,
    Insert,
    ThroughInsert,
    Stud(f32),
}

impl KnobMount {
    fn describe(self, size: &Metric) -> String {
        match self {
            KnobMount::Tapped => size.name().to_string(),
            KnobMount::Insert => format!("{} insert", size.name()),
            KnobMount::ThroughInsert => format!("{} through insert", size.name()),
            KnobMount::Stud(l) => format!("{}×{l:.0} stud", size.name()),
        }
    }
}

pub fn smooth_min(a: f32, b: f32, k: f32) -> f32 {
    let h = (k - (a - b).abs()).max(0.0) / k;
    a.min(b) - h * h * k * 0.25
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StarKnobSize {
    pub d1: f32,
    pub thread: f32,
    pub height: f32,
    pub hub_d: f32,
    pub hub_h: f32,
}

const fn star(d1: f32, thread: f32, height: f32, hub_d: f32, hub_h: f32) -> StarKnobSize {
    StarKnobSize { d1, thread, height, hub_d, hub_h }
}

pub const STAR_KNOB_SIZES: &[StarKnobSize] = &[
    star(25.0, 5.0, 17.0, 12.0, 5.0),
    star(32.0, 6.0, 21.0, 15.0, 6.0),
    star(40.0, 8.0, 26.0, 18.0, 8.0),
    star(50.0, 10.0, 32.0, 22.0, 10.0),
    star(63.0, 12.0, 38.0, 28.0, 12.0),
    star(80.0, 16.0, 46.0, 36.0, 14.0),
    star(100.0, 16.0, 52.0, 40.0, 16.0),
];

#[derive(Clone, Debug)]
pub struct StarKnob {
    pub size: &'static StarKnobSize,
    pub lobes: u32,
    pub mount: KnobMount,
    pub plastic: Finish,
    pub metal: Finish,
    scale: f32,
    hub_scale: f32,
    crown: f32,
}

impl StarKnob {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = &STAR_KNOB_SIZES[*rng.choose(&[0, 1, 1, 2, 2, 2, 3, 3, 3, 4, 4, 5, 6])];
        let lobes = *rng.choose(&[5, 5, 5, 5, 5, 5, 4, 3]);
        let mount = match rng.below(10) {
            0..=3 => KnobMount::Insert,
            4 => KnobMount::ThroughInsert,
            5 | 6 => KnobMount::Tapped,
            _ => KnobMount::Stud(*rng.choose(&metric::lengths(1.5 * size.thread, (5.0 * size.thread).min(60.0)))),
        };
        let plastic = grip_plastic(rng).into();
        let metal = if matches!(mount, KnobMount::Stud(_)) {
            Finish { name: "zinc plated steel", material: finish::zinc_plated(rng) }
        } else {
            insert_metal(rng).into()
        };
        Self {
            size,
            lobes,
            mount,
            plastic,
            metal,
            scale: rng.range(&(0.96..1.04)),
            hub_scale: rng.range(&(0.95..1.08)),
            crown: rng.range(&(0.05..0.18)),
        }
    }

    pub fn with_diameter(d1: f32, rng: &mut Rng) -> Option<Self> {
        let size = STAR_KNOB_SIZES.iter().find(|s| s.d1 == d1)?;
        Some(Self::sample(rng).resized(size))
    }

    pub fn with_thread(d: f32, rng: &mut Rng) -> Option<Self> {
        let size = STAR_KNOB_SIZES.iter().find(|s| s.thread == d)?;
        Some(Self::sample(rng).resized(size))
    }

    fn resized(mut self, size: &'static StarKnobSize) -> Self {
        self.size = size;
        if let KnobMount::Stud(l) = self.mount {
            self.mount = KnobMount::Stud(l.clamp(1.5 * size.thread, 5.0 * size.thread).round());
        }
        self
    }

    pub fn thread(&self) -> &'static Metric {
        Metric::of(self.size.thread)
    }

    pub fn hub_radius(&self) -> f32 {
        0.5 * self.size.hub_d * MM * self.hub_scale
    }

    pub fn height(&self) -> f32 {
        let h = self.size.height * MM * self.scale;
        let through = self.mount == KnobMount::ThroughInsert;
        if through { h } else { h + (h - self.size.hub_h * MM * self.scale) * self.crown }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let StarKnobSize { d1, height, hub_d, hub_h, .. } = *self.size;
        let size = self.thread();
        let pitch = size.pitch * MM;
        let (lobes, mount) = (self.lobes, self.mount);
        let standard = match lobes {
            5 => "DIN 6336 star knob",
            4 => "DIN 6335 cross knob",
            _ => "three-lobe knob",
        };
        let metal_name = if mount == KnobMount::Tapped { String::new() } else { format!(", {}", self.metal.name) };
        let mut part = Part::new("star_knob", format!("{standard} {d1:.0} {}, {}{metal_name}", mount.describe(size), self.plastic.name));
        let body = part.material(self.plastic.material.clone());

        let s = self.scale;
        let r = 0.5 * d1 * MM;
        let h = height * MM * s;
        let hub_r = 0.5 * hub_d * MM * self.hub_scale;
        let hub_h = hub_h * MM * s;
        let grip = h - hub_h;
        let (lobe_r, core_r) = match lobes {
            5 => (r * rng.range(&(0.29..0.35)), r * rng.range(&(0.6..0.68))),
            4 => (r * rng.range(&(0.24..0.29)), r * rng.range(&(0.48..0.56))),
            _ => (r * rng.range(&(0.36..0.42)), r * rng.range(&(0.58..0.64))),
        };
        let blend = r * rng.range(&(0.12..0.22));
        let field = move |p: Vec2| {
            (0..lobes).fold(p.length() - core_r, |d, k| {
                let center = Vec2::from_angle(TAU * k as f32 / lobes as f32) * (r - lobe_r);
                smooth_min(d, p.distance(center) - lobe_r, blend)
            })
        };
        let segments = lobes * 36;
        let radii: Vec<f32> = (0..segments)
            .map(|j| {
                let theta = TAU * j as f32 / segments as f32;
                let dir = Vec2::new(theta.cos(), -theta.sin());
                let (mut lo, mut hi) = (0.0, 1.2 * r);
                for _ in 0..24 {
                    let mid = 0.5 * (lo + hi);
                    if field(dir * mid) < 0.0 { lo = mid } else { hi = mid }
                }
                0.5 * (lo + hi)
            })
            .collect();
        let outline = |theta: f32| {
            let u = theta.rem_euclid(TAU) / TAU * segments as f32;
            let (j, f) = (u.floor() as usize, u.fract());
            radii[j % segments as usize] * (1.0 - f) + radii[(j + 1) % segments as usize] * f
        };

        let d = size.d * MM;
        let insert_r = (0.5 * d + rng.range(&(0.25..0.35)) * d).min(hub_r - 1.5 * MM);
        let mouth = match mount {
            KnobMount::Insert | KnobMount::ThroughInsert => insert_r,
            KnobMount::Tapped => 0.5 * d * 1.08,
            KnobMount::Stud(_) => 0.0,
        };
        let through = mount == KnobMount::ThroughInsert;
        let dome = if through { 0.0 } else { grip * self.crown };
        let lift = grip * rng.range(&(0.04..0.14));
        let mut pts = vec![Vec2::new(mouth, 0.0), Vec2::new(hub_r, 0.0), Vec2::new(hub_r, hub_h), Vec2::new(r, hub_h + lift)];
        let mut corners = vec![Corner::Sharp, Corner::Chamfer(0.06 * hub_r), Corner::Fillet(0.2 * hub_h), Corner::Fillet(0.18 * grip)];
        pts.push(Vec2::new(r * rng.range(&(0.94..0.99)), h));
        corners.push(Corner::Fillet(rng.range(&(0.3..0.42)) * grip));
        if through {
            pts.push(Vec2::new(insert_r + 0.8 * MM, h));
            pts.push(Vec2::new(insert_r, h - 0.8 * MM));
            corners.extend([Corner::Sharp, Corner::Sharp]);
        } else {
            pts.push(Vec2::new(0.45 * r, h + 0.75 * dome));
            pts.push(Vec2::new(0.0, h + dome));
            corners.extend([Corner::Fillet(0.5 * r), Corner::Sharp]);
        }
        let mut profile = densify(&rounded(&pts, &corners, false), r / 14.0, false);
        let blind_cavity = match mount {
            KnobMount::Insert => Some(hub_h + 0.45 * grip),
            _ => None,
        };
        if let Some(top) = blind_cavity {
            profile.splice(0..0, [Vec2::new(0.0, top), Vec2::new(insert_r, top)]);
        }
        let hub_limit = hub_r * 1.04;
        let map = |theta: f32, p: Vec2| -> Vec2 {
            if p.x <= hub_limit {
                p
            } else {
                Vec2::new(hub_limit + (p.x - hub_limit) * (outline(theta) - hub_limit) / (r - hub_limit), p.y)
            }
        };
        let rings = profile.len();
        part.add(body, &radial(rings, segments, through, |theta, i| map(theta, profile[i])));
        if mount == KnobMount::Tapped {
            let depth = (hub_h + 0.5 * grip).min(2.0 * d);
            part.add(body, &tapped_hole(d, pitch, depth, mouth));
        }

        let proud = if rng.chance(0.5) { rng.range(&(0.1..0.4)) * MM } else { 0.0 };
        let gap = 0.05 * MM;
        match mount {
            KnobMount::Insert => {
                let metal = part.material(self.metal.material.clone());
                part.add(metal, &threaded_insert(size.d * MM, pitch, insert_r - gap, proud, blind_cavity.unwrap_or(h) - gap, false));
            }
            KnobMount::ThroughInsert => {
                let metal = part.material(self.metal.material.clone());
                part.add(metal, &threaded_insert(size.d * MM, pitch, insert_r - gap, proud, h - 0.8 * MM, true));
            }
            KnobMount::Stud(length) => {
                let metal = part.material(self.metal.material.clone());
                part.add(metal, &stud(d, pitch, length * MM, hub_h + 0.4 * grip));
                part.hull(hull::cylinder(0.5 * d, -length * MM, 0.0));
            }
            KnobMount::Tapped => {}
        }

        let rings: Vec<usize> = (0..rings).filter(|&i| profile[i].x > hub_limit).step_by(3).collect();
        let sector = TAU / lobes as f32;
        for k in 0..lobes {
            let a = sector * k as f32;
            part.hull(sector_hull(|theta, i| map(theta, profile[i]), &rings, a - 0.3 * sector, a + 0.3 * sector, 6));
        }
        part.hull(hull::cylinder(core_r, hub_h, h));
        part.hull(hull::cylinder(hub_r, -proud, hub_h));
        part.symmetry(Symmetry::cyclic(Vec3::Y, lobes));
        part
    }
}

pub const BALL_KNOB_SIZES: &[(f32, f32)] = &[(16.0, 4.0), (20.0, 5.0), (25.0, 6.0), (32.0, 8.0), (40.0, 10.0), (50.0, 12.0), (63.0, 16.0)];

#[derive(Clone, Debug)]
pub struct BallKnob {
    pub size: (f32, f32),
    pub body: Finish,
    pub insert: Option<Finish>,
    scale: f32,
    flat: f32,
}

impl BallKnob {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = BALL_KNOB_SIZES[*rng.choose(&[0, 1, 1, 2, 2, 3, 3, 3, 4, 4, 5, 6])];
        let (body, plastic): (Finish, bool) = match rng.below(10) {
            0..=5 => (grip_plastic(rng).into(), true),
            6 => (("steel", finish::machined_steel(rng, Grain::U)).into(), false),
            7 => (("zinc plated steel", finish::zinc_plated(rng)).into(), false),
            8 => (("stainless steel", finish::stainless(rng, Grain::U)).into(), false),
            _ => (("aluminium", finish::aluminium(rng, Grain::U)).into(), false),
        };
        let insert = (plastic && rng.chance(0.7)).then(|| insert_metal(rng).into());
        Self { size, body, insert, scale: rng.range(&(0.99..1.01)), flat: rng.range(&(0.86..0.92)) }
    }

    pub fn with_thread(d: f32, rng: &mut Rng) -> Option<Self> {
        let size = *BALL_KNOB_SIZES.iter().find(|s| s.1 == d)?;
        Some(Self { size, ..Self::sample(rng) })
    }

    pub fn thread(&self) -> &'static Metric {
        Metric::of(self.size.1)
    }

    pub fn height(&self) -> f32 {
        self.size.0 * MM * self.scale * self.flat
    }

    pub fn thread_depth(&self) -> f32 {
        let d = self.size.1 * MM;
        if self.insert.is_some() {
            0.55 * self.height() - 0.6 * metric::internal_minor(d, self.thread().pitch * MM) - 0.85 * MM
        } else {
            (1.6 * d).min(0.55 * self.height())
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (d1, _) = self.size;
        let size = self.thread();
        let pitch = size.pitch * MM;
        let with_insert = self.insert.is_some();
        let form = if with_insert { "E" } else { "C" };
        let insert_name = self.insert.as_ref().map_or(String::new(), |m| format!(", {} insert", m.name));
        let mut part = Part::new("ball_knob", format!("DIN 319 {form} {d1:.0} {}, {}{insert_name}", size.name(), self.body.name));
        let body = part.material(self.body.material.clone());

        let r = 0.5 * d1 * MM * self.scale;
        let h = 2.0 * r * self.flat;
        let yc = h - r;
        let d = size.d * MM;
        let insert_r = 0.5 * d + rng.range(&(0.25..0.35)) * d;
        let mouth = if with_insert { insert_r } else { 0.5 * d * 1.08 };
        let neck = rng.chance(0.4).then(|| (r * rng.range(&(0.44..0.52)), 2.0 * r * rng.range(&(0.08..0.14))));
        let segments = segments_for(r).max(64);
        let mut profile = Vec::new();
        if with_insert {
            let top = 0.55 * h;
            profile.extend([Vec2::new(0.0, top), Vec2::new(insert_r, top)]);
        }
        let start = match neck {
            Some((rn, hn)) => {
                let c = 0.06 * rn;
                profile.extend([Vec2::new(mouth, 0.0), Vec2::new(rn - c, 0.0), Vec2::new(rn, c), Vec2::new(rn, hn)]);
                hn + 0.02 * r
            }
            None => {
                let rb = (r * r - yc * yc).sqrt();
                let c = 0.03 * rb;
                profile.extend([Vec2::new(mouth, 0.0), Vec2::new(rb - c, 0.0)]);
                c
            }
        };
        let a0 = ((start - yc) / r).clamp(-1.0, 1.0).asin();
        let steps = 32;
        for k in 0..=steps {
            let a = a0 + (0.5 * PI - a0) * k as f32 / steps as f32;
            let p = Vec2::new(r * a.cos(), yc + r * a.sin());
            if neck.is_some() && k == 0 {
                let prev = *profile.last().expect("neck");
                profile.push(Vec2::new(prev.x + 0.4 * (p.x - prev.x), prev.y + 0.75 * (p.y - prev.y)));
            }
            profile.push(p);
        }
        part.add(body, &revolve(&profile, segments));
        let depth = (1.6 * d).min(0.55 * h);
        if with_insert {
            let m = part.material(self.insert.as_ref().expect("insert").material.clone());
            let proud = if rng.chance(0.4) { 0.2 * MM } else { 0.0 };
            part.add(m, &threaded_insert(size.d * MM, pitch, insert_r - 0.05 * MM, proud, 0.55 * h - 0.05 * MM, false));
        } else {
            part.add(body, &tapped_hole(d, pitch, depth, mouth));
        }
        let base = neck.map_or((r * r - yc * yc).sqrt(), |(rn, _)| rn);
        part.hulls([hull::frustum(base, 0.0, r, yc), hull::frustum(r, yc, 0.4 * r, yc + 0.92 * r), hull::cylinder(0.4 * r, yc, h)]);
        part.symmetry(Symmetry::revolution(Vec3::Y));
        part
    }
}

pub fn star_knob(rng: &mut Rng) -> Part {
    StarKnob::sample(rng).build(rng)
}

pub fn ball_knob(rng: &mut Rng) -> Part {
    BallKnob::sample(rng).build(rng)
}
