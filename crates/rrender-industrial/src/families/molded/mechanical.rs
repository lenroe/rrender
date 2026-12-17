use std::f32::consts::{FRAC_PI_2, PI};

use glam::{Affine3A, Quat, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;
use rrender_model::articulation::Joint;

use super::housings::drafted_body;
use super::{Color, MM, Resin, add_split, ejector_mark, gate_vestige, mesh};
use crate::finish;
use crate::mesh::{cylinder, segments_for};
use crate::metric::thread_insert;
use crate::sdf::{Axis, Sdf, Sdf2};
use crate::{Part, hull};

#[derive(Clone, Copy, Debug)]
pub struct PipeClip {
    pub resin: Resin,
    pub pipe: f32,
    pub width: f32,
    pub double: bool,
    pub base_height: f32,
    pub opening: f32,
    pub peg: bool,
    pub screw_hole: f32,
}

impl PipeClip {
    pub fn sample(rng: &mut Rng) -> Self {
        let resin = Resin { color: Color::mostly(rng, 0.5, "RAL 7035", Vec3::new(0.62, 0.64, 0.62)), ..Resin::technical(rng) };
        let pipe = *rng.choose(&[6.0f32, 8.0, 10.0, 12.0, 15.0, 16.0, 18.0, 20.0, 22.0, 25.0, 28.0, 32.0]) * MM;
        Self::for_pipe(pipe, resin, rng)
    }

    pub fn for_pipe(pipe: f32, resin: Resin, rng: &mut Rng) -> Self {
        let width = (rng.range(&(0.4..0.8)) * pipe + 4.0 * MM).min(22.0 * MM);
        let double = rng.chance(0.25);
        let base_height = rng.range(&(2.5..4.5)) * MM;
        let opening = rng.range(&(70.0f32..100.0)).to_radians();
        let peg = rng.chance(0.3);
        let screw_hole = 2.0 * rng.range(&(2.0..2.6)) * MM;
        Self { resin, pipe, width, double, base_height, opening, peg, screw_hole }
    }

    pub fn wall(&self) -> f32 {
        (0.13 * self.pipe + 0.8 * MM).clamp(1.3 * MM, 3.5 * MM)
    }

    pub fn bores(&self) -> Vec<Vec3> {
        let r = 0.485 * self.pipe;
        let cy = self.base_height + r;
        let x = r + self.wall() + 0.6 * MM;
        if self.double { vec![Vec3::new(-x, cy, 0.0), Vec3::new(x, cy, 0.0)] } else { vec![Vec3::new(0.0, cy, 0.0)] }
    }

    pub fn screw_seat(&self) -> Vec3 {
        Vec3::Y * if self.double { self.base_height + 0.4 * 0.485 * self.pipe } else { self.base_height }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let PipeClip { resin, pipe, width, double, base_height: base_h, opening: open, peg, .. } = *self;
        let r = 0.485 * pipe;
        let t = self.wall();
        let centers: Vec<f32> = self.bores().iter().map(|c| c.x).collect();
        let cy = base_h + r;
        let mut ring = None::<Sdf2>;
        for &x in &centers {
            let c = Vec2::new(x, cy);
            let reach = 2.0 * (r + t);
            let (a0, a1) = (FRAC_PI_2 - 0.5 * open, FRAC_PI_2 + 0.5 * open);
            let wedge =
                Sdf2::polygon(&[c, c + Vec2::from_angle(a0) * reach, c + Vec2::new(0.0, reach * 1.2), c + Vec2::from_angle(a1) * reach]);
            let mut shape = Sdf2::circle(c, r + t).subtract(Sdf2::circle(c, r)).subtract(wedge);
            for a in [a0, a1] {
                let tip = c + Vec2::from_angle(a) * (r + 0.5 * t);
                let out = Vec2::from_angle(a + if a < FRAC_PI_2 { -0.6 } else { 0.6 });
                shape = shape.union(Sdf2::slot(tip, tip + Vec2::from_angle(a) * 1.2 * t + out * 0.8 * t, 0.42 * t));
            }
            ring = Some(match ring {
                Some(s) => s.union(shape),
                None => shape,
            });
        }
        let span = centers.last().copied().unwrap_or(0.0) - centers[0] + 2.0 * (r + t);
        let base2 = Sdf2::rect(
            Vec2::new(0.5 * (centers[0] + centers[centers.len() - 1]), 0.5 * (base_h + 0.4 * r)),
            Vec2::new(span.max(2.0 * r + 2.0 * t) + 2.0 * MM, base_h + 0.4 * r),
            0.8 * MM,
        );
        let base = Sdf::extrude(base2, Axis::Z, -0.5 * width, 0.5 * width);
        let mut sdf = base.smooth_union(Sdf::extrude(ring.expect("a ring"), Axis::Z, -0.5 * width, 0.5 * width), 0.8 * t);
        for &x in &centers {
            sdf = sdf - Sdf::cylinder(Vec3::new(x, cy, -width), Vec3::new(x, cy, width), r);
        }
        sdf = sdf - Sdf::half_space(Vec3::Y, 0.0) - Sdf::half_space(Vec3::Z, -0.5 * width) - Sdf::half_space(Vec3::NEG_Z, -0.5 * width);
        if peg {
            let len = rng.range(&(8.0..14.0)) * MM;
            let pr = rng.range(&(3.0..4.0)) * MM;
            let fins = (len / (2.0 * MM)) as u32;
            let fin = Sdf::cone(Vec3::new(0.0, -len + 0.5 * MM, 0.0), Vec3::new(0.0, -len + 2.2 * MM, 0.0), 0.55 * pr, pr);
            sdf = sdf
                | Sdf::cylinder(Vec3::new(0.0, -len, 0.0), Vec3::new(0.0, 0.5 * MM, 0.0), 0.45 * pr)
                | fin.repeat(Vec3::Y * 2.0 * MM, fins.max(2));
        } else {
            let hole = 0.5 * self.screw_hole;
            let top = self.screw_seat().y;
            sdf = sdf
                - Sdf::cylinder(Vec3::new(0.0, -MM, 0.0), Vec3::new(0.0, top + r, 0.0), hole)
                - Sdf::cone(Vec3::new(0.0, top - hole, 0.0), Vec3::new(0.0, top + 0.01 * MM, 0.0), hole, 2.0 * hole);
        }
        let mut part = Part::new(
            "pipe_clip",
            format!(
                "{} pipe clip Ø{:.0}{}, {}",
                if double { "double" } else { "snap-in" },
                pipe / MM,
                if peg { ", fir-tree peg" } else { "" },
                resin.designation()
            ),
        );
        let m = part.material(resin.polished(rng));
        let shape = mesh(&sdf, span, t);
        let top = shape.bounds().max.y;
        part.add(m, &shape);
        part.hulls((sdf - Sdf::half_space(Vec3::NEG_Y, -top)).hulls(10));
        part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
        part
    }
}

pub fn pipe_clip(rng: &mut Rng) -> Part {
    PipeClip::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug)]
pub struct CoilBobbin {
    pub resin: Resin,
    pub round: bool,
    pub wall: f32,
    pub length: f32,
    pub flange: f32,
    pub core: Vec2,
    pub rim: f32,
    pub corner: f32,
    pub pins: u32,
    pub slots: u32,
}

impl CoilBobbin {
    pub fn sample(rng: &mut Rng) -> Self {
        let resin = Resin { color: Color::mostly(rng, 0.5, "black", Vec3::splat(0.025)), ..Resin::electrical(rng) };
        let round = rng.chance(0.5);
        let wall = rng.range(&(0.8..1.5)) * MM;
        let length = rng.range(&(10.0..35.0)) * MM;
        let flange = rng.range(&(0.9..1.8)) * MM;
        let core = Vec2::new(rng.range(&(6.0..20.0)), rng.range(&(6.0..20.0))) * MM;
        let rim = rng.range(&(3.0..9.0)) * MM;
        let corner = rng.range(&(0.5..2.5)) * MM;
        let pins = if round { 0 } else { rng.count(&(2..7)) };
        let slots = rng.below(3) as u32;
        Self { resin, round, wall, length, flange, core, rim, corner, pins, slots }
    }

    pub fn bore(&self) -> Vec2 {
        self.core - Vec2::splat(2.0 * self.wall)
    }

    pub fn pins(&self) -> Vec<Vec3> {
        if self.pins == 0 {
            return Vec::new();
        }
        let pitch = ((self.core.x + 2.0 * self.rim - 3.0 * MM) / (self.pins - 1) as f32).min(5.08 * MM);
        let z = 0.5 * (self.core.y + 2.0 * self.rim) + 1.5 * MM;
        (0..self.pins).map(|k| Vec3::new((k as f32 - 0.5 * (self.pins - 1) as f32) * pitch, -6.0 * MM, z)).collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let CoilBobbin { resin, round, wall: t, length, flange: flange_t, core, rim, corner, pins, slots } = *self;
        let pins = if round { 0 } else { pins };
        let mut part = Part::new("coil_bobbin", String::new());
        let mut sdf = if round {
            let rc = 0.5 * core.x;
            let tube = Sdf::cylinder(Vec3::ZERO, Vec3::Y * length, rc);
            let flange = |y: f32| Sdf::revolve(Sdf2::rect(Vec2::new(0.0, y), Vec2::new(2.0 * (rc + rim), flange_t), 0.3 * flange_t));
            tube.smooth_union(flange(0.5 * flange_t) | flange(length - 0.5 * flange_t), 0.4 * t)
                - Sdf::cylinder(Vec3::NEG_Y, Vec3::Y * (length + MM), rc - t)
        } else {
            let ring = Sdf2::rect(Vec2::ZERO, core, corner).subtract(Sdf2::rect(
                Vec2::ZERO,
                core - Vec2::splat(2.0 * t),
                (corner - t).max(0.2 * MM),
            ));
            let tube = Sdf::extrude(ring, Axis::Y, 0.0, length);
            let outer = core + Vec2::splat(2.0 * rim);
            let flange = |y: f32| {
                Sdf::extrude(
                    Sdf2::rect(Vec2::ZERO, outer, corner + 0.5 * rim).subtract(Sdf2::rect(
                        Vec2::ZERO,
                        core - Vec2::splat(2.0 * t),
                        (corner - t).max(0.2 * MM),
                    )),
                    Axis::Y,
                    y,
                    y + flange_t,
                )
            };
            let body = tube.smooth_union(flange(0.0) | flange(length - flange_t), 0.4 * t);
            let ledge = Sdf::rounded_box(
                Vec3::new(0.0, 0.5 * (flange_t + 2.5 * MM) - 2.5 * MM + flange_t, 0.5 * outer.y + 1.5 * MM),
                Vec3::new(outer.x, flange_t + 2.5 * MM, 3.0 * MM + 2.0 * flange_t),
                0.4 * MM,
            );
            body.smooth_union(ledge, 0.5 * MM)
        };
        let edge = -0.5 * if round { core.x } else { core.y } - rim;
        for k in 0..slots {
            let x = (k as f32 - 0.5) * 0.4 * (0.5 * core.x + rim);
            sdf = sdf - Sdf::cuboid(Vec3::new(x - 0.5 * MM, -MM, edge - MM), Vec3::new(x + 0.5 * MM, flange_t + MM, edge + 0.6 * rim));
        }
        let body_m = part.material(resin.polished(rng));
        part.add(body_m, &mesh(&sdf, length.max(core.max_element() + 2.0 * rim), t));
        if pins > 0 {
            let pin_m = part.material(Material::metal(Vec3::new(0.72, 0.72, 0.7), rng.range(&(0.2..0.35))));
            let z = 0.5 * (core.y + 2.0 * rim) + 1.5 * MM;
            for tip in self.pins() {
                part.add(
                    pin_m,
                    &cylinder(0.35 * MM, -6.0 * MM, flange_t, 0.1 * MM, 12)
                        .transformed(Affine3A::from_translation(Vec3::new(tip.x, 0.0, tip.z))),
                );
            }
            part.hull(hull::cuboid(
                Vec3::new(-0.5 * (core.x + 2.0 * rim), -6.0 * MM, z - 0.5 * MM),
                Vec3::new(0.5 * (core.x + 2.0 * rim), 0.0, z + 0.5 * MM),
            ));
        }
        part.name = format!(
            "{} coil bobbin {:.0}×{:.0}, {} mm long{}, {}",
            if round { "round" } else { "rectangular" },
            core.x / MM,
            if round { core.x } else { core.y } / MM,
            (length / MM).round(),
            if pins > 0 { format!(", {pins} pins") } else { String::new() },
            resin.designation()
        );
        part.hulls(sdf.hulls(8));
        part.symmetry(if round && slots == 0 { Symmetry::revolution(Vec3::Y) } else { Symmetry::none() });
        part
    }
}

pub fn coil_bobbin(rng: &mut Rng) -> Part {
    CoilBobbin::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pointer {
    Line,
    SkirtMark,
    None,
}

#[derive(Clone, Copy, Debug)]
pub struct ControlKnob {
    pub resin: Resin,
    pub radius: f32,
    pub height: f32,
    pub taper: f32,
    pub skirt: bool,
    pub skirt_radius: f32,
    pub skirt_height: f32,
    pub fluted: bool,
    pub pointer: Pointer,
    pub shaft: f32,
    pub d_shaft: bool,
    pub cap: bool,
    pub set_screw: bool,
}

impl ControlKnob {
    pub fn sample(rng: &mut Rng) -> Self {
        let resin = Resin { color: Color::mostly(rng, 0.6, "black", Vec3::splat(0.02)), ..Resin::technical(rng) };
        let radius = rng.range(&(6.0..20.0)) * MM;
        let height = (radius * rng.range(&(1.0..1.6))).clamp(10.0 * MM, 28.0 * MM);
        let taper = rng.range(&(0.8..0.97));
        let skirt = rng.chance(0.5);
        let skirt_radius = radius + rng.range(&(2.0..5.0)) * MM;
        let skirt_height = rng.range(&(2.0..4.0)) * MM;
        let fluted = rng.chance(0.7);
        let pointer = [Pointer::Line, Pointer::SkirtMark, Pointer::None][rng.below(3)];
        let d_shaft = rng.chance(0.6);
        let shaft = *rng.choose(&[4.0f32, 6.0, 6.35]) * MM;
        let cap = rng.chance(0.35);
        let set_screw = !d_shaft && rng.chance(0.6);
        Self { resin, radius, height, taper, skirt, skirt_radius, skirt_height, fluted, pointer, shaft, d_shaft, cap, set_screw }
    }

    pub fn for_shaft(shaft: f32, d_shaft: bool, rng: &mut Rng) -> Self {
        let k = Self::sample(rng);
        let set_screw = !d_shaft && rng.chance(0.6);
        Self { shaft, d_shaft, set_screw, radius: k.radius.max(shaft + 3.0 * MM), ..k }
    }

    pub fn bore_depth(&self) -> f32 {
        0.75 * self.height
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let ControlKnob {
            resin,
            radius: r,
            height: h,
            taper,
            skirt,
            skirt_radius: skirt_r,
            skirt_height: skirt_h,
            fluted,
            pointer,
            shaft,
            d_shaft,
            cap,
            set_screw,
        } = *self;
        let edge = rng.range(&(0.1..0.25)) * r;
        let y0 = if skirt { skirt_h } else { 0.0 };
        let profile =
            Sdf2::polygon(&[Vec2::new(-r, y0 - 0.5 * MM), Vec2::new(r, y0 - 0.5 * MM), Vec2::new(r * taper, h), Vec2::new(-r * taper, h)])
                .offset(-edge)
                .offset(edge);
        let mut sdf = Sdf::revolve(profile);
        if skirt {
            sdf = sdf.smooth_union(
                Sdf::revolve(Sdf2::rect(Vec2::new(0.0, 0.5 * skirt_h), Vec2::new(2.0 * skirt_r, skirt_h), 0.6 * MM)),
                0.8 * MM,
            );
        }
        let flutes = rng.count(&(12..32));
        let flute_r = rng.range(&(0.04..0.08)) * r;
        let flute = Sdf::cone(
            Vec3::new(r + 0.35 * flute_r, y0 + 1.0 * MM, 0.0),
            Vec3::new(r * taper + 0.35 * flute_r, h - 1.5 * edge, 0.0),
            flute_r,
            flute_r,
        );
        if fluted {
            sdf = sdf - flute.polar(flutes);
        }
        match pointer {
            Pointer::Line => {
                let line = Sdf::capsule(Vec3::new(0.3 * r, h, 0.0), Vec3::new(r * taper + 0.3 * MM, h - 0.3 * h, 0.0), 0.5 * MM);
                sdf = sdf - line;
            }
            Pointer::SkirtMark if skirt => {
                let mark =
                    Sdf::cuboid(Vec3::new(r + 0.5 * MM, skirt_h - 0.4 * MM, -0.4 * MM), Vec3::new(skirt_r + MM, skirt_h + MM, 0.4 * MM));
                sdf = sdf - mark;
            }
            _ => {}
        }
        let core_r = r * taper - 1.6 * MM;
        let boss_r = rng.range(&(4.5..6.0)) * MM;
        if core_r > boss_r + 1.5 * MM {
            sdf = sdf
                - (Sdf::cylinder(Vec3::NEG_Y * MM, Vec3::Y * 0.6 * h, core_r) - Sdf::cylinder(Vec3::NEG_Y * 2.0 * MM, Vec3::Y * h, boss_r));
        }
        let bore = if d_shaft {
            Sdf2::circle(Vec2::ZERO, 0.5 * shaft).subtract(Sdf2::rect(
                Vec2::new(0.5 * shaft, 0.0),
                Vec2::new(0.6 * shaft, 2.0 * shaft),
                0.0,
            ))
        } else {
            Sdf2::circle(Vec2::ZERO, 0.5 * shaft)
        };
        sdf = sdf - Sdf::extrude(bore, Axis::Y, -MM, self.bore_depth());
        if cap {
            sdf = sdf - Sdf::cylinder(Vec3::Y * (h - 0.6 * MM), Vec3::Y * (h + MM), r * taper - 1.2 * MM);
        }
        if set_screw {
            sdf = sdf - Sdf::cylinder(Vec3::new(0.0, 0.35 * h, 0.0), Vec3::new(r + MM, 0.35 * h, 0.0), 1.25 * MM);
        }
        let mut part = Part::new(
            "control_knob",
            format!(
                "control knob Ø{:.0}×{:.0}, {} bore {:.2}{}{}, {}",
                2.0 * r / MM,
                h / MM,
                if d_shaft { "D-shaft" } else { "round" },
                shaft / MM,
                if set_screw { " with set screw" } else { "" },
                if cap { ", aluminium cap" } else { "" },
                resin.designation()
            ),
        );
        let body_m = part.material(resin.textured(rng));
        let core_m = part.material(resin.polished(rng));
        add_split(&mut part, &sdf, 2.0 * r, 1.6 * MM, body_m, core_m, |c| {
            c.y < 0.6 * h && Vec2::new(c.x, c.z).length() < core_r + 0.2 * MM
        });
        if cap {
            let cap_m = part.material(finish::anodized(rng, None));
            part.add(cap_m, &cylinder(r * taper - 1.3 * MM, h - 0.9 * MM, h + 0.05 * MM, 0.2 * MM, segments_for(r)));
        }
        if set_screw {
            let screw_m = part.material(finish::black_oxide(rng));
            part.add(
                screw_m,
                &cylinder(1.25 * MM, 0.0, r - 3.0 * MM, 0.2 * MM, 16)
                    .transformed(Affine3A::from_translation(Vec3::Y * 0.35 * h) * Affine3A::from_rotation_z(-FRAC_PI_2)),
            );
        }
        part.hull(hull::frustum(if skirt { skirt_r } else { r }, 0.0, r * taper, h));
        part.symmetry(match (pointer == Pointer::None && !set_screw && !d_shaft, fluted) {
            (true, true) => Symmetry::cyclic(Vec3::Y, flutes),
            (true, false) => Symmetry::revolution(Vec3::Y),
            (false, _) => Symmetry::none(),
        });
        part
    }
}

pub fn control_knob(rng: &mut Rng) -> Part {
    ControlKnob::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WheelRim {
    Flat,
    VGroove,
    RoundGroove,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Spokes {
    Straight,
    Curved,
    Web,
}

#[derive(Clone, Copy, Debug)]
pub struct SpokedWheel {
    pub resin: Resin,
    pub diameter: f32,
    pub width: f32,
    pub bore: f32,
    pub hub_radius: f32,
    pub hub_width: f32,
    pub tread: WheelRim,
    pub spokes: Spokes,
    pub count: u32,
    pub keyed: bool,
}

impl SpokedWheel {
    pub fn sample(rng: &mut Rng) -> Self {
        let resin = Resin::technical(rng);
        let diameter = rng.log_range(&(40.0..160.0)) * MM;
        let width = (rng.range(&(0.12..0.3)) * diameter).clamp(8.0 * MM, 30.0 * MM);
        let bore = (rng.range(&(0.06..0.15)) * diameter).clamp(4.0 * MM, 25.0 * MM);
        Self::with_bore(diameter, width, bore, resin, rng)
    }

    pub fn with_bore(diameter: f32, width: f32, bore: f32, resin: Resin, rng: &mut Rng) -> Self {
        let hub_radius = 0.5 * bore + rng.range(&(3.0..7.0)) * MM;
        let hub_width = width + rng.range(&(0.0..6.0)) * MM;
        let tread = [WheelRim::Flat, WheelRim::VGroove, WheelRim::RoundGroove][rng.below(3)];
        let spokes = [Spokes::Straight, Spokes::Curved, Spokes::Web][rng.below(3)];
        let count = *rng.choose(&[3u32, 4, 5, 6, 8]);
        let keyed = rng.chance(0.3) && bore >= 8.0 * MM;
        Self { resin, diameter, width, bore, hub_radius, hub_width, tread, spokes, count, keyed }
    }

    pub fn pitch_diameter(&self) -> f32 {
        if self.tread == WheelRim::VGroove { self.diameter - 0.25 * self.width } else { self.diameter }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let SpokedWheel { resin, diameter: d, width, bore, hub_radius: hub_r, hub_width: hub_w, tread, spokes, count: n, keyed } = *self;
        let ro = 0.5 * d;
        let tr = (0.03 * d).clamp(2.0 * MM, 4.5 * MM);
        let groove = tread as usize;
        let rim_in = ro - tr - if groove > 0 { 0.25 * width } else { 0.0 };
        let rim = Sdf::revolve(Sdf2::rect(Vec2::new(0.5 * (ro + rim_in), 0.0), Vec2::new(ro - rim_in, width), 0.8 * MM));
        let hub = Sdf::revolve(Sdf2::rect(Vec2::new(0.0, 0.0), Vec2::new(2.0 * hub_r, hub_w), 0.8 * MM));
        let style = spokes as usize;
        let span = (hub_r - MM, rim_in + MM);
        let web_t = (0.35 * width).max(2.0 * MM);
        let arms = match style {
            0 => {
                let s = (0.07 * d).clamp(3.0 * MM, 10.0 * MM);
                Sdf::rounded_box(Vec3::new(0.5 * (span.0 + span.1), 0.0, 0.0), Vec3::new(span.1 - span.0, 0.6 * width, s), 0.4 * s).polar(n)
            }
            1 => {
                let s = (0.05 * d).clamp(2.5 * MM, 8.0 * MM);
                let bend = rng.range(&(0.4..0.8));
                let point = |u: f32| {
                    let rr = span.0 + (span.1 - 0.5 * s - span.0) * u;
                    let a = -bend * u * u * PI / n as f32;
                    Vec3::new(rr * a.cos(), 0.0, -rr * a.sin())
                };
                let segs: Vec<Sdf> = (0..4).map(|k| Sdf::capsule(point(k as f32 / 4.0), point((k + 1) as f32 / 4.0), 0.5 * s)).collect();
                let flat = Sdf::cuboid(Vec3::new(-ro, -0.3 * width, -ro), Vec3::new(ro, 0.3 * width, ro));
                (Sdf::union_all(segs) & flat).polar(n)
            }
            _ => {
                let web = Sdf::cylinder(Vec3::Y * -0.5 * web_t, Vec3::Y * 0.5 * web_t, rim_in + MM);
                let rib = Sdf::rounded_box(
                    Vec3::new(0.5 * (span.0 + span.1), 0.0, 0.0),
                    Vec3::new(span.1 - span.0, 0.8 * width, 0.4 * web_t + MM),
                    0.5 * MM,
                );
                let holes = Sdf::cylinder(Vec3::NEG_Y * width, Vec3::Y * width, 0.3 * (span.1 - span.0))
                    .translate(Vec3::new(0.5 * (span.0 + span.1), 0.0, 0.0))
                    .rotate(Quat::from_rotation_y(PI / n as f32))
                    .polar(n);
                (web - holes) | rib.polar(n)
            }
        };
        let mut sdf = rim.smooth_union(hub, 1.0 * MM).smooth_union(arms, (0.02 * d).clamp(1.0 * MM, 3.0 * MM));
        match groove {
            1 => {
                let depth = 0.25 * width;
                sdf = sdf
                    - Sdf::revolve(Sdf2::polygon(&[
                        Vec2::new(ro - depth, 0.0),
                        Vec2::new(ro + MM, 0.5 * depth + MM),
                        Vec2::new(ro + MM, -0.5 * depth - MM),
                    ]));
            }
            2 => sdf = sdf - Sdf::torus(Vec3::ZERO, Vec3::Y, ro, 0.2 * width),
            _ => {}
        }
        let mut hole = Sdf2::circle(Vec2::ZERO, 0.5 * bore);
        if keyed {
            hole = hole.union(Sdf2::rect(Vec2::new(0.5 * bore, 0.0), Vec2::new(0.5 * bore, 0.25 * bore), 0.0));
        }
        sdf = sdf - Sdf::extrude(hole, Axis::Y, -hub_w, hub_w);
        let mut part = Part::new(
            "spoked_wheel",
            format!(
                "{} Ø{:.0}×{:.0}, {}, bore {:.0}{}, {}",
                ["wheel", "V-belt pulley", "round-belt pulley"][groove],
                d / MM,
                width / MM,
                ["straight spokes", "curved spokes", "ribbed web"][style],
                bore / MM,
                if keyed { " keyed" } else { "" },
                resin.designation()
            ),
        );
        let m = part.material(resin.polished(rng));
        part.add(m, &mesh(&sdf, d, web_t.min(tr)));
        part.add(m, &gate_vestige(Vec3::new(0.0, 0.5 * hub_w, hub_r - 1.5 * MM), Vec3::Y, 1.5 * MM, 0.3 * MM));
        part.hulls(crate::hull::ring(rim_in, ro, -0.5 * width, 0.5 * width, 8));
        part.hull(hull::cylinder(hub_r, -0.5 * hub_w, 0.5 * hub_w));
        part.hull(hull::cylinder(rim_in, -0.5 * web_t.min(0.3 * width), 0.5 * web_t.min(0.3 * width)));
        part.symmetry(if keyed { Symmetry::none() } else { Symmetry::cyclic(Vec3::Y, n) });
        part
    }
}

pub fn spoked_wheel(rng: &mut Rng) -> Part {
    SpokedWheel::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug)]
pub struct PartsBin {
    pub resin: Resin,
    pub tray: bool,
    pub width: f32,
    pub length: f32,
    pub height: f32,
    pub wall: f32,
    pub draft: f32,
    pub corner: f32,
    pub edge: f32,
    pub dividers: u32,
    pub lengthwise: bool,
    pub front: Option<f32>,
}

impl PartsBin {
    pub fn sample(rng: &mut Rng) -> Self {
        let color = *rng.choose(&[
            Color { name: "blue", rgb: Vec3::new(0.05, 0.18, 0.5), translucent: false },
            Color { name: "red", rgb: Vec3::new(0.55, 0.05, 0.04), translucent: false },
            Color { name: "yellow", rgb: Vec3::new(0.8, 0.6, 0.05), translucent: false },
            Color { name: "green", rgb: Vec3::new(0.08, 0.35, 0.12), translucent: false },
            Color { name: "gray", rgb: Vec3::new(0.35, 0.37, 0.38), translucent: false },
            Color { name: "black", rgb: Vec3::splat(0.025), translucent: false },
        ]);
        let resin = Resin { name: if rng.chance(0.8) { "PP" } else { "HDPE" }, color, filled: false };
        let tray = rng.chance(0.3);
        let width = rng.range(&(70.0..150.0)) * MM;
        let length = rng.range(&(90.0..230.0)) * MM;
        let height = if tray { rng.range(&(25.0..45.0)) * MM } else { (rng.range(&(0.35..0.6)) * length).clamp(45.0 * MM, 125.0 * MM) };
        let wall = rng.range(&(1.5..2.4)) * MM;
        let draft = rng.range(&(1.5f32..3.0)).to_radians();
        let corner = rng.range(&(3.0..8.0)) * MM;
        let edge = rng.range(&(2.0..4.0)) * MM;
        let dividers = if tray { rng.count(&(1..4)) } else { rng.below(2) as u32 };
        let lengthwise = tray && rng.chance(0.5);
        Self { resin, tray, width, length, height, wall, draft, corner, edge, dividers, lengthwise, front: None }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let PartsBin { resin, tray, width: w, length: l, height: h, wall: t, draft, corner, edge, dividers, lengthwise, front } = *self;
        let body = drafted_body(Vec2::new(w, l), corner, edge, h, 2.0 * edge, draft);
        let cavity = body.clone().offset(-t);
        let mut sdf = body.clone().shell(t) - Sdf::half_space(Vec3::NEG_Y, -h);
        let rim = (body.clone().offset(rng.range(&(1.5..3.0)) * MM) - body.clone().offset(-0.5 * t))
            & Sdf::cuboid(Vec3::new(-w, h - 2.0 * t, -l), Vec3::new(w, h, l));
        sdf = sdf.smooth_union(rim, 0.5 * t);
        let mut parts: Vec<Sdf> = Vec::new();
        if !tray {
            let run = front.unwrap_or_else(|| rng.range(&(0.2..0.35))) * l;
            let slope = 0.5 * h / run;
            let n = Vec3::new(0.0, 1.0, slope);
            let front = Sdf::half_space(n, (0.5 * h + slope * 0.5 * l) / n.length()).complement();
            sdf = sdf - front;
            let (lw, lh) = (0.6 * w, rng.range(&(14.0..22.0)) * MM);
            let y0 = 0.08 * h + edge;
            let lh = lh.min(0.42 * h - y0);
            let z = 0.5 * l - (h + edge - y0) * draft.tan();
            parts.push(Sdf::cuboid(Vec3::new(-0.5 * lw, y0, z - t), Vec3::new(0.5 * lw, y0 + 1.5 * MM, z + 2.0 * MM)));
            let rail = Sdf::cuboid(Vec3::new(0.5 * lw - 1.5 * MM, y0, z - t), Vec3::new(0.5 * lw, y0 + lh, z + 2.0 * MM));
            parts.push(rail.mirror(Vec3::X));
            let hook = Sdf::extrude(
                Sdf2::polygon(&[
                    Vec2::new(h - 6.0 * MM, -0.5 * l + 0.5 * t),
                    Vec2::new(h, -0.5 * l + 0.5 * t),
                    Vec2::new(h, -0.5 * l - 6.0 * MM),
                    Vec2::new(h - 10.0 * MM, -0.5 * l - 6.0 * MM),
                    Vec2::new(h - 10.0 * MM, -0.5 * l - 3.5 * MM),
                    Vec2::new(h - 2.5 * MM, -0.5 * l - 3.5 * MM),
                ]),
                Axis::X,
                -0.3 * w,
                0.3 * w,
            );
            parts.push(hook);
        }
        for k in 0..dividers {
            let z = (k as f32 + 1.0) / (dividers + 1) as f32 * l - 0.5 * l;
            parts.push(
                Sdf::cuboid(Vec3::new(-0.5 * w, 0.9 * t, z - 0.5 * t), Vec3::new(0.5 * w, 0.85 * h, z + 0.5 * t))
                    & body.clone().offset(-0.45 * t),
            );
        }
        if lengthwise {
            let x =
                Sdf::cuboid(Vec3::new(-0.5 * t, 0.9 * t, -0.5 * l), Vec3::new(0.5 * t, 0.85 * h, 0.5 * l)) & body.clone().offset(-0.45 * t);
            parts.push(x);
        }
        if !parts.is_empty() {
            sdf = sdf.smooth_union(Sdf::union_all(parts), 0.4 * t);
        }
        sdf = sdf - ejector_mark(Vec3::new(0.0, t, -0.25 * l), Vec3::Y, 6.0 * MM, 0.15 * MM).repeat(Vec3::Z * 0.5 * l, 2);
        let mut part = Part::new(
            "parts_bin",
            format!(
                "{} {:.0}×{:.0}×{:.0}, {}",
                if tray { "ribbed tray" } else { "small-parts bin" },
                w / MM,
                l / MM,
                h / MM,
                resin.designation()
            ),
        );
        let outer = part.material(resin.textured(rng));
        let inner = part.material(resin.polished(rng));
        add_split(&mut part, &sdf, l, t, outer, inner, |c| cavity.eval(c) < 0.1 * MM);
        part.add(outer, &gate_vestige(Vec3::ZERO, Vec3::NEG_Y, 2.5 * MM, 0.4 * MM));
        part.hulls(sdf.hulls(12));
        part.symmetry(if tray && dividers % 2 == 1 { Symmetry::cyclic(Vec3::Y, 2) } else { Symmetry::none() });
        part
    }
}

pub fn parts_bin(rng: &mut Rng) -> Part {
    PartsBin::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug)]
pub struct HingedBox {
    pub resin: Resin,
    pub clear: bool,
    pub width: f32,
    pub depth: f32,
    pub base_height: f32,
    pub lid_height: f32,
    pub wall: f32,
    pub corner: f32,
    pub edge: f32,
    pub draft: f32,
    pub compartments: (u32, u32),
    pub knuckles: u32,
    pub knuckle_radius: f32,
}

impl HingedBox {
    const GAP: f32 = 0.2 * MM;

    pub fn sample(rng: &mut Rng) -> Self {
        let resin = Resin { name: "PP", ..Resin::housing(rng) };
        let clear = rng.chance(0.4);
        let width = rng.log_range(&(80.0..220.0)) * MM;
        let depth = (width * rng.range(&(0.45..0.85))).max(50.0 * MM);
        let base_height = rng.range(&(15.0..45.0)) * MM;
        let lid_height = rng.range(&(6.0..15.0)) * MM;
        let wall = (width * rng.range(&(0.01..0.014))).clamp(1.4 * MM, 2.8 * MM);
        let corner = rng.range(&(3.0..10.0)) * MM;
        let edge = rng.range(&(1.5..3.0)) * MM;
        let draft = rng.range(&(0.5f32..1.5)).to_radians();
        let compartments = (rng.below(4) as u32 + 1, rng.below(3) as u32 + 1);
        let knuckle_radius = rng.range(&(2.5..4.0)) * MM;
        let knuckles = *rng.choose(&[3u32, 5]);
        Self { resin, clear, width, depth, base_height, lid_height, wall, corner, edge, draft, compartments, knuckles, knuckle_radius }
    }

    pub fn hinge(&self) -> Vec3 {
        Vec3::new(0.0, self.base_height + 0.5 * Self::GAP, -0.5 * self.depth - 0.6 * self.knuckle_radius)
    }

    pub fn height(&self) -> f32 {
        self.base_height + Self::GAP + self.lid_height
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let HingedBox {
            resin: base_resin,
            clear,
            width: w,
            depth: d,
            base_height: hb,
            lid_height: hl,
            wall: t,
            corner,
            edge,
            draft,
            knuckles,
            ..
        } = *self;
        let lid_resin = if clear {
            Resin { name: "PS", color: Color { name: "clear", rgb: Vec3::new(0.95, 0.95, 0.95), translucent: true }, filled: false }
        } else {
            base_resin
        };
        let size = Vec2::new(w, d);
        let base_body = drafted_body(size, corner, edge, hb, 2.0 * edge, draft);
        let cavity = base_body.clone().offset(-t);
        let mut base = base_body.clone().shell(t) - Sdf::half_space(Vec3::NEG_Y, -hb);
        let (nx, nz) = (self.compartments.0.max(1) - 1, self.compartments.1.max(1) - 1);
        let mut walls: Vec<Sdf> = Vec::new();
        for k in 0..nx {
            let x = (k as f32 + 1.0) / (nx + 1) as f32 * w - 0.5 * w;
            walls.push(Sdf::cuboid(Vec3::new(x - 0.5 * t, 0.9 * t, -0.5 * d), Vec3::new(x + 0.5 * t, hb - 0.5 * MM, 0.5 * d)));
        }
        for k in 0..nz {
            let z = (k as f32 + 1.0) / (nz + 1) as f32 * d - 0.5 * d;
            walls.push(Sdf::cuboid(Vec3::new(-0.5 * w, 0.9 * t, z - 0.5 * t), Vec3::new(0.5 * w, hb - 0.5 * MM, z + 0.5 * t)));
        }
        if !walls.is_empty() {
            base = base.smooth_union(Sdf::union_all(walls) & base_body.clone().offset(-0.45 * t), 0.4 * t);
        }
        let gap = Self::GAP;
        let flip = Affine3A::from_translation(Vec3::Y * (hb + hl + gap)) * Affine3A::from_rotation_x(PI);
        let lid_body = drafted_body(size, corner, edge, hl, 2.0 * edge, draft).transform(flip);
        let lid_cavity = lid_body.clone().offset(-t);
        let mut lid = lid_body.clone().shell(t) - Sdf::half_space(Vec3::Y, hb + gap);
        let kr = self.knuckle_radius;
        let hinge = self.hinge();
        let span = rng.range(&(0.5..0.8)) * w;
        let seg = span / knuckles as f32;
        for k in 0..knuckles {
            let x0 = -0.5 * span + k as f32 * seg + 0.2 * MM;
            let x1 = x0 + seg - 0.4 * MM;
            let barrel = Sdf::cylinder(Vec3::new(x0, hinge.y, hinge.z), Vec3::new(x1, hinge.y, hinge.z), kr);
            if k % 2 == 0 {
                let web = Sdf::cuboid(Vec3::new(x0, hinge.y - 2.5 * kr, hinge.z), Vec3::new(x1, hinge.y, -0.5 * d + t));
                base = base | barrel | web;
            } else {
                let web = Sdf::cuboid(Vec3::new(x0, hinge.y, hinge.z), Vec3::new(x1, hinge.y + 2.0 * kr, -0.5 * d + t));
                lid = lid | barrel | web;
            }
        }
        let lw = rng.range(&(15.0..30.0)) * MM;
        let tab =
            Sdf::rounded_box(
                Vec3::new(0.0, hb + 0.5 * hl - 3.0 * MM, 0.5 * d + 0.6 * MM),
                Vec3::new(lw, hl + 6.0 * MM, 1.4 * MM),
                0.5 * MM,
            ) - Sdf::rounded_box(Vec3::new(0.0, hb - 3.5 * MM, 0.5 * d + 0.6 * MM), Vec3::new(0.6 * lw, 2.5 * MM, 4.0 * MM), 0.3 * MM);
        lid = lid | tab;
        let nub = Sdf::extrude(
            Sdf2::polygon(&[
                Vec2::new(hb - 5.0 * MM, 0.5 * d - 0.5 * MM),
                Vec2::new(hb - 4.5 * MM, 0.5 * d + 0.8 * MM),
                Vec2::new(hb - 2.5 * MM, 0.5 * d + 0.8 * MM),
                Vec2::new(hb - 2.0 * MM, 0.5 * d - 0.5 * MM),
            ]),
            Axis::X,
            -0.25 * lw,
            0.25 * lw,
        );
        base = base | nub;
        let mut part = Part::new(
            "hinged_box",
            format!(
                "hinged box {:.0}×{:.0}×{:.0}, {} compartments, {}{}",
                w / MM,
                d / MM,
                (hb + hl) / MM,
                (nx + 1) * (nz + 1),
                base_resin.designation(),
                if clear { ", clear PS lid" } else { "" }
            ),
        );
        let base_out = part.material(base_resin.textured(rng));
        let base_in = part.material(base_resin.polished(rng));
        add_split(&mut part, &base, w, t, base_out, base_in, |c| cavity.eval(c) < 0.1 * MM);
        let hinge_joint = Joint::revolute("hinge", 0, 0, Vec3::NEG_X, hinge, 0.0..110f32.to_radians());
        let lid_link = part.joint("lid", hinge_joint);
        let lid_out = part.material_on(lid_link, lid_resin.textured(rng));
        let lid_in = part.material_on(lid_link, lid_resin.polished(rng));
        add_split(&mut part, &lid, w, t, lid_out, lid_in, |c| lid_cavity.eval(c) < 0.1 * MM);
        part.hulls(base.hulls(6));
        for h in lid.hulls(6) {
            part.hull_on(lid_link, h);
        }
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn hinged_box(rng: &mut Rng) -> Part {
    HingedBox::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug)]
pub struct ScrewCap {
    pub resin: Resin,
    pub radius: f32,
    pub height: f32,
    pub wall: f32,
    pub top: f32,
    pub ribs: u32,
    pub band: bool,
    pub flip: bool,
    pub pitch: f32,
}

impl ScrewCap {
    pub fn sample(rng: &mut Rng) -> Self {
        let resin = Resin { name: if rng.chance(0.7) { "PP" } else { "HDPE" }, color: Color::draw(rng), filled: false };
        let radius = rng.range(&(10.0..30.0)) * MM;
        let height = (rng.range(&(0.5..0.9)) * radius).clamp(9.0 * MM, 26.0 * MM);
        let wall = rng.range(&(1.2..2.0)) * MM;
        let top = rng.range(&(1.4..2.5)) * MM;
        let ribs = rng.count(&(24..72));
        let band = rng.chance(0.4);
        let flip = rng.chance(0.25);
        let pitch = rng.range(&(2.5..4.5)) * MM;
        Self { resin, radius, height, wall, top, ribs, band, flip, pitch }
    }

    pub fn for_neck(thread: f32, rng: &mut Rng) -> Self {
        let c = Self::sample(rng);
        let radius = 0.5 * thread + c.wall;
        Self { radius, height: (c.height / c.radius * radius).clamp(9.0 * MM, 26.0 * MM), ..c }
    }

    pub fn thread(&self) -> (f32, f32) {
        (2.0 * (self.radius - self.wall), self.pitch)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let ScrewCap { resin, radius: r, height: h, wall: t, top, ribs, band, flip, pitch } = *self;
        let edge = rng.range(&(0.8..2.0)) * MM;
        let body = Sdf::revolve(Sdf2::rect(Vec2::new(0.0, 0.5 * h + 1.0 * MM), Vec2::new(2.0 * r, h + 2.0 * MM), edge));
        let cavity = Sdf::cylinder(Vec3::NEG_Y * MM, Vec3::Y * (h + 2.0 * MM - top), r - t);
        let mut sdf = body - cavity.clone() - Sdf::half_space(Vec3::Y, 2.0 * MM);
        let knurl = Sdf::rounded_box(
            Vec3::new(r, 2.0 * MM + 0.5 * (h - edge), 0.0),
            Vec3::new(1.0 * MM, h - edge - 1.5 * MM, 0.8 * MM * (r / (20.0 * MM)).clamp(0.6, 1.2)),
            0.3 * MM,
        );
        sdf = sdf | knurl.polar(ribs);
        if band {
            let (bh, bg) = (rng.range(&(2.5..4.0)) * MM, 0.8 * MM);
            let ring = Sdf::revolve(Sdf2::rect(Vec2::new(r - 0.5 * t, 2.0 * MM - bg - 0.5 * bh), Vec2::new(t, bh), 0.3 * MM));
            let bridges = Sdf::cuboid(Vec3::new(r - t, 2.0 * MM - bg - 0.2 * MM, -0.4 * MM), Vec3::new(r, 2.0 * MM + 0.2 * MM, 0.4 * MM))
                .polar(*rng.choose(&[8u32, 12, 16]));
            sdf = sdf | ring | bridges;
        }
        if flip {
            let fr = 0.55 * r;
            let ytop = h + 2.0 * MM;
            sdf = sdf
                - (Sdf::torus(Vec3::new(0.15 * r, ytop, 0.0), Vec3::Y, fr, 0.35 * MM))
                - Sdf::sphere(Vec3::new(r + 0.25 * r, ytop + 0.1 * r, 0.0), 0.32 * r);
        }
        let mut part = Part::new(
            "screw_cap",
            format!(
                "screw cap Ø{:.0}×{:.0}{}{}, {}",
                2.0 * r / MM,
                h / MM,
                if band { ", tamper band" } else { "" },
                if flip { ", flip-top" } else { "" },
                resin.designation()
            ),
        );
        let out_m = part.material(resin.textured(rng));
        let in_m = part.material(resin.polished(rng));
        add_split(&mut part, &sdf, 2.0 * r, t, out_m, in_m, |c| cavity.eval(c) < 0.1 * MM);
        let (y0, y1) = (2.0 * MM + 1.5 * MM, h + 2.0 * MM - top - 1.0 * MM);
        let bore = r - t;
        let thread = thread_insert(2.0 * bore, pitch, y0, y1, 0.3 * MM);
        part.add(in_m, &thread);
        part.hull(hull::cylinder(r + 0.7 * MM, if band { -3.0 * MM } else { 2.0 * MM }, h + 2.0 * MM));
        part.symmetry(Symmetry::none());
        part.translate(Vec3::Y * -2.0 * MM);
        part
    }
}

pub fn screw_cap(rng: &mut Rng) -> Part {
    ScrewCap::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug)]
pub struct PcbSupport {
    pub resin: Resin,
    pub length: f32,
    pub board_hole: f32,
    pub chassis_hole: f32,
    pub board: f32,
    pub panel: f32,
    pub shoulder: f32,
    pub pad: bool,
    pub base_radius: f32,
}

impl PcbSupport {
    pub fn sample(rng: &mut Rng) -> Self {
        let resin = Resin { name: "PA66", color: Color::mostly(rng, 0.7, "natural", Vec3::new(0.86, 0.85, 0.8)), filled: false };
        let length = rng.range(&(4.0..25.0)) * MM;
        let board_hole = *rng.choose(&[3.0f32, 3.2, 4.0, 4.8]) * MM;
        let chassis_hole = *rng.choose(&[3.2f32, 4.0, 4.8, 6.4]) * MM;
        Self::for_holes(length, board_hole, chassis_hole, resin, rng)
    }

    pub fn for_holes(length: f32, board_hole: f32, chassis_hole: f32, resin: Resin, rng: &mut Rng) -> Self {
        let stem = 0.3 * board_hole.min(chassis_hole);
        let shoulder = rng.range(&(1.7..2.4)) * stem + 0.5 * board_hole;
        let pad = rng.chance(0.3);
        let base_radius = 0.5 * chassis_hole + rng.range(&(1.5..3.0)) * MM;
        Self { resin, length, board_hole, chassis_hole, board: 1.6 * MM, panel: 1.6 * MM, shoulder, pad, base_radius }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let PcbSupport { resin, length, board_hole: hole_top, chassis_hole: hole_bottom, board, panel, shoulder, pad, base_radius: base_r } =
            *self;
        let stem = 0.3 * hole_top.min(hole_bottom);
        let arrow = |y: f32, up: bool, hole: f32, board: f32| {
            let dir = if up { 1.0 } else { -1.0 };
            let len = 1.3 * hole + 1.0 * MM;
            let neck = Sdf::cylinder(Vec3::Y * y, Vec3::Y * (y + dir * (board + 0.2 * MM)), 0.42 * hole);
            let barb = Sdf::cone(Vec3::Y * (y + dir * (board + 0.2 * MM)), Vec3::Y * (y + dir * (board + len)), 0.58 * hole, 0.25 * hole);
            let (a, b) = (y + dir * 0.5 * board, y + dir * (board + 1.5 * len));
            let slit = Sdf::cuboid(Vec3::new(-hole, a.min(b), -0.25 * hole), Vec3::new(hole, a.max(b), 0.25 * hole));
            (neck | barb) - slit
        };
        let mut sdf = Sdf::cylinder(Vec3::ZERO, Vec3::Y * length, stem.max(1.2 * MM));
        sdf = sdf.smooth_union(Sdf::cylinder(Vec3::Y * (length - 1.0 * MM), Vec3::Y * length, shoulder), 0.4 * MM);
        sdf = sdf | arrow(length, true, hole_top, board);
        if pad {
            sdf =
                sdf.smooth_union(Sdf::revolve(Sdf2::rect(Vec2::new(0.0, 0.6 * MM), Vec2::new(2.4 * base_r, 1.2 * MM), 0.3 * MM)), 0.5 * MM);
        } else {
            sdf = sdf.smooth_union(Sdf::cylinder(Vec3::ZERO, Vec3::Y * 1.0 * MM, base_r), 0.4 * MM) | arrow(0.0, false, hole_bottom, panel);
        }
        let mut part = Part::new(
            "pcb_support",
            format!(
                "PCB support {:.1} mm, board hole Ø{:.1}, {}, {}",
                length / MM,
                hole_top / MM,
                if pad { "adhesive pad".to_string() } else { format!("snap-in Ø{:.1}", hole_bottom / MM) },
                resin.designation()
            ),
        );
        let m = part.material(resin.polished(rng));
        part.add(m, &mesh(&sdf, length + 2.0 * hole_top, 0.8 * MM));
        if pad {
            let foam = part.material(finish::rubber(rng, Vec3::splat(0.85)));
            part.add(foam, &cylinder(1.2 * base_r, -MM, 0.1 * MM, 0.2 * MM, 32));
        }
        let bottom = if pad { -MM } else { -panel - 1.3 * hole_bottom - 1.0 * MM };
        let top = length + board + 1.3 * hole_top + 1.0 * MM;
        part.hull(hull::cylinder(stem.max(1.2 * MM), bottom, top));
        part.hull(hull::cylinder(shoulder, length - MM, length));
        part.hull(hull::cylinder(if pad { 1.2 * base_r } else { base_r }, if pad { -MM } else { 0.0 }, MM));
        part.hull(hull::frustum(0.58 * hole_top, length + board + 0.2 * MM, 0.25 * hole_top, top - MM));
        part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
        part
    }
}

pub fn pcb_support(rng: &mut Rng) -> Part {
    PcbSupport::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug)]
pub struct WiringDuct {
    pub resin: Resin,
    pub width: f32,
    pub height: f32,
    pub wall: f32,
    pub slot: f32,
    pub pitch: f32,
    pub slots: u32,
    pub finger: f32,
    pub covered: bool,
}

impl WiringDuct {
    pub fn sample(rng: &mut Rng) -> Self {
        let resin = Resin { name: "PVC", color: Color::mostly(rng, 0.75, "RAL 7030", Vec3::new(0.5, 0.5, 0.47)), filled: false };
        let width = *rng.choose(&[25.0f32, 30.0, 40.0, 60.0, 80.0]) * MM;
        let height = *rng.choose(&[25.0f32, 40.0, 60.0, 80.0]) * MM;
        let wall = rng.range(&(1.6..2.4)) * MM;
        let slot = rng.range(&(4.0..7.0)) * MM;
        let pitch = slot + rng.range(&(5.0..8.0)) * MM;
        let slots = rng.count(&(5..14));
        let finger = rng.range(&(0.6..0.8)) * height;
        let covered = rng.chance(0.6);
        Self { resin, width, height, wall, slot, pitch, slots, finger, covered }
    }

    pub fn new(width: f32, height: f32, length: f32, rng: &mut Rng) -> Self {
        let d = Self::sample(rng);
        let finger = d.finger / d.height * height;
        Self { width, height, finger, slots: ((length / d.pitch).round() as u32).max(1), ..d }
    }

    pub fn length(&self) -> f32 {
        self.slots as f32 * self.pitch
    }

    pub fn mounting_slots(&self) -> Vec<Vec3> {
        let length = self.length();
        let holes = ((length / (40.0 * MM)) as u32).max(1);
        let spacing = length / holes as f32;
        (0..holes).map(|k| Vec3::new(0.0, 0.0, -0.5 * length + (k as f32 + 0.5) * spacing)).collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let WiringDuct { resin, width: w, height: h, wall: t, slot, pitch, slots: n, finger: depth, covered } = *self;
        let length = self.length();
        let section = Sdf2::rect(Vec2::new(0.0, 0.5 * h), Vec2::new(w, h), 0.5 * MM).subtract(Sdf2::rect(
            Vec2::new(0.0, 0.5 * h + t),
            Vec2::new(w - 2.0 * t, h),
            0.3 * MM,
        ));
        let mut sdf = Sdf::extrude(section, Axis::Z, -0.5 * length, 0.5 * length);
        let lip = Sdf::cuboid(
            Vec3::new(0.5 * w - t - 0.8 * MM, h - 1.2 * MM, -0.5 * length),
            Vec3::new(0.5 * w - t + 0.1 * MM, h - 0.4 * MM, 0.5 * length),
        );
        sdf = sdf | lip.mirror(Vec3::X);
        let z0 = -0.5 * length + 0.5 * pitch;
        let cut = Sdf::extrude(Sdf2::slot(Vec2::new(h - depth + 0.5 * slot, z0), Vec2::new(h + slot, z0), 0.5 * slot), Axis::X, -w, w);
        sdf = sdf - cut.repeat(Vec3::Z * pitch, n);
        let score = Sdf::cuboid(
            Vec3::new(0.5 * w - 0.3 * t, h - depth - 0.3 * MM, -0.5 * length - MM),
            Vec3::new(0.5 * w + MM, h - depth + 0.3 * MM, 0.5 * length + MM),
        );
        sdf = sdf - score.mirror(Vec3::X);
        let holes = ((length / (40.0 * MM)) as u32).max(1);
        let mount = Sdf::extrude(Sdf2::slot(Vec2::new(0.0, -3.0 * MM), Vec2::new(0.0, 3.0 * MM), 2.5 * MM), Axis::Y, -MM, t + MM);
        let spacing = length / holes as f32;
        sdf = sdf - mount.translate(Vec3::Z * (-0.5 * length + 0.5 * spacing)).repeat(Vec3::Z * spacing, holes);
        let mut part = Part::new(
            "wiring_duct",
            format!("slotted wiring duct {:.0}×{:.0}, {:.0} mm long, {}", w / MM, h / MM, length / MM, resin.designation()),
        );
        let m = part.material(resin.polished(rng).roughness(0.45));
        part.add(m, &mesh(&sdf, w.max(length), t));
        if covered {
            self.add_cover(&mut part, rng);
            part.name.push_str(", with cover");
        }
        part.hull(hull::cuboid(Vec3::new(-0.5 * w, 0.0, -0.5 * length), Vec3::new(0.5 * w, t, 0.5 * length)));
        for s in [-1.0f32, 1.0] {
            part.hull(hull::cuboid(
                Vec3::new(s * 0.5 * w - if s > 0.0 { t } else { 0.0 }, 0.0, -0.5 * length),
                Vec3::new(s * 0.5 * w + if s < 0.0 { t } else { 0.0 }, h, 0.5 * length),
            ));
        }
        part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
        part
    }
}

impl WiringDuct {
    pub fn build_light(&self, rng: &mut Rng) -> Part {
        let WiringDuct { resin, width: w, height: h, wall: t, slot, pitch, slots: n, finger: depth, .. } = *self;
        let length = self.length();
        let mut part = Part::new(
            "wiring_duct",
            format!("slotted wiring duct {:.0}×{:.0}, {:.0} mm long, {}", w / MM, h / MM, length / MM, resin.designation()),
        );
        let m = part.material(resin.polished(rng).roughness(0.45));
        let half = 0.5 * length;
        let mount: Vec<Vec<Vec2>> = self
            .mounting_slots()
            .iter()
            .map(|c| {
                let r = 2.5 * MM;
                let mut o: Vec<Vec2> =
                    (0..=6).map(|k| Vec2::new(c.x, c.z + 0.5 * MM) + Vec2::from_angle(PI * k as f32 / 6.0) * r).collect();
                o.extend((0..=6).map(|k| Vec2::new(c.x, c.z - 0.5 * MM) + Vec2::from_angle(PI + PI * k as f32 / 6.0) * r));
                o
            })
            .collect();
        let base = [Vec2::new(-0.5 * w, -half), Vec2::new(0.5 * w, -half), Vec2::new(0.5 * w, half), Vec2::new(-0.5 * w, half)];
        let flat = Affine3A::from_cols(glam::Vec3A::X, glam::Vec3A::Z, glam::Vec3A::Y, glam::Vec3A::ZERO);
        part.add(m, &crate::mesh::prism(&base, &mount, 0.0, t, 0.3 * MM).transformed(flat));
        let r = 0.5 * slot;
        let mut comb = vec![Vec2::new(-half, 0.0), Vec2::new(half, 0.0), Vec2::new(half, h)];
        for k in (0..n).rev() {
            let zc = -half + (k as f32 + 0.5) * pitch;
            let yc = h - depth + r;
            comb.push(Vec2::new(zc + r, h));
            comb.extend((0..=8).map(|i| Vec2::new(zc, yc) + Vec2::from_angle(-PI * i as f32 / 8.0) * r));
            comb.push(Vec2::new(zc - r, h));
        }
        comb.push(Vec2::new(-half, h));
        let across = Affine3A::from_cols(glam::Vec3A::Z, glam::Vec3A::Y, glam::Vec3A::X, glam::Vec3A::ZERO);
        for s in [-1.0f32, 1.0] {
            let (x0, x1) = if s > 0.0 { (0.5 * w - t, 0.5 * w) } else { (-0.5 * w, -0.5 * w + t) };
            part.add(m, &crate::mesh::prism(&comb, &[], x0, x1, 0.2 * MM).transformed(across));
            let lx = s * (0.5 * w - t);
            part.add(
                m,
                &crate::mesh::cuboid(
                    Vec3::new(lx.min(lx - s * 0.8 * MM), h - 1.2 * MM, -half),
                    Vec3::new(lx.max(lx - s * 0.8 * MM), h - 0.4 * MM, half),
                ),
            );
        }
        part.hull(hull::cuboid(Vec3::new(-0.5 * w, 0.0, -half), Vec3::new(0.5 * w, t, half)));
        for s in [-1.0f32, 1.0] {
            part.hull(hull::cuboid(
                Vec3::new(s * 0.5 * w - if s > 0.0 { t } else { 0.0 }, 0.0, -half),
                Vec3::new(s * 0.5 * w + if s < 0.0 { t } else { 0.0 }, h, half),
            ));
        }
        part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
        part
    }

    pub fn build_cover(&self, rng: &mut Rng) -> Part {
        let (w, h, t, length) = (self.width, self.height, self.wall, self.length());
        let mut part = Part::new(
            "wiring_duct",
            format!("wiring duct cover {:.0} mm, {:.0} mm long, {}", w / MM, length / MM, self.resin.designation()),
        );
        let m = part.material(self.resin.polished(rng).roughness(0.4));
        let top = crate::mesh::rounded_rect(Vec2::new(w + 1.0 * MM, 1.6 * MM), 0.6 * MM);
        let half = 0.5 * length;
        part.add(m, &crate::mesh::prism(&top, &[], -half, half, 0.0).transformed(Affine3A::from_translation(Vec3::Y * (h + 0.85 * MM))));
        for s in [-1.0f32, 1.0] {
            let (a, b) = (s * (0.5 * w - t - 2.2 * MM), s * (0.5 * w - t - 1.0 * MM));
            part.add(m, &crate::mesh::cuboid(Vec3::new(a.min(b), h - 2.0 * MM, -half), Vec3::new(a.max(b), h + 0.5 * MM, half)));
        }
        part.hull(hull::cuboid(Vec3::new(-0.5 * w - 0.5 * MM, h, -half), Vec3::new(0.5 * w + 0.5 * MM, h + 1.7 * MM, half)));
        part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
        part
    }

    fn add_cover(&self, part: &mut Part, rng: &mut Rng) {
        let (w, h, t, length) = (self.width, self.height, self.wall, self.length());
        let cover = super::housings::plate(Vec2::new(w + 1.0 * MM, length), 0.5 * MM, 0.5 * MM, 1.6 * MM)
            .translate(Vec3::Y * (h + 0.05 * MM))
            | Sdf::cuboid(
                Vec3::new(0.5 * w - t - 2.2 * MM, h - 2.0 * MM, -0.5 * length),
                Vec3::new(0.5 * w - t - 1.0 * MM, h + 0.5 * MM, 0.5 * length),
            )
            .mirror(Vec3::X);
        let cm = part.material(self.resin.polished(rng).roughness(0.4));
        part.add(cm, &mesh(&cover, w.max(length), 1.6 * MM));
        part.hull(hull::cuboid(
            Vec3::new(-0.5 * w - 0.5 * MM, h, -0.5 * length),
            Vec3::new(0.5 * w + 0.5 * MM, h + 1.7 * MM, 0.5 * length),
        ));
    }
}

pub fn wiring_duct(rng: &mut Rng) -> Part {
    WiringDuct::sample(rng).build(rng)
}
