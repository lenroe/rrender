use std::f32::consts::{FRAC_PI_2, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use crate::families::electrical::{hex_ring, ral};
use crate::finish::{self, Grain};
use crate::mesh::{Corner, Shape, circle_at, cylinder, radial, revolve, rounded, segments_for, tube};
use crate::metric::{self, MM};
use crate::{Part, hull};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TierColor {
    Red,
    Amber,
    Green,
    Blue,
    Clear,
}

impl TierColor {
    pub fn name(self) -> &'static str {
        match self {
            TierColor::Red => "red",
            TierColor::Amber => "amber",
            TierColor::Green => "green",
            TierColor::Blue => "blue",
            TierColor::Clear => "clear",
        }
    }

    pub fn tint(self) -> Vec3 {
        match self {
            TierColor::Red => Vec3::new(0.9, 0.06, 0.04),
            TierColor::Amber => Vec3::new(0.95, 0.45, 0.04),
            TierColor::Green => Vec3::new(0.08, 0.7, 0.18),
            TierColor::Blue => Vec3::new(0.08, 0.25, 0.9),
            TierColor::Clear => Vec3::splat(0.92),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum StackMount {
    Foot,
    Pole { length: f32, diameter: f32 },
}

#[derive(Clone, Debug)]
pub struct StackLight {
    pub diameter: f32,
    pub tiers: Vec<TierColor>,
    pub tier_height: f32,
    pub beacon: bool,
    pub buzzer: bool,
    pub mount: StackMount,
    pub body: Vec3,
}

impl StackLight {
    pub fn sample(rng: &mut Rng) -> Self {
        if rng.chance(0.2) { Self::beacon(rng) } else { Self::tower(1 + rng.below(5), rng) }
    }

    pub fn tower(tiers: usize, rng: &mut Rng) -> Self {
        let order = [TierColor::Red, TierColor::Amber, TierColor::Green, TierColor::Blue, TierColor::Clear];
        let n = tiers.clamp(1, 5);
        let mut colors: Vec<TierColor> = order[..n].to_vec();
        if n < 3 && rng.chance(0.4) {
            colors[n - 1] = *rng.choose(&order[n..]);
        }
        colors.reverse();
        let diameter = *rng.choose(&[40.0, 50.0, 60.0, 70.0, 70.0]) * MM;
        let mount = Self::draw_mount(diameter, rng);
        Self {
            diameter,
            tiers: colors,
            tier_height: diameter * rng.range(&(0.55..0.9)),
            beacon: false,
            buzzer: rng.chance(0.25),
            mount,
            body: Self::draw_body(rng),
        }
    }

    pub fn beacon(rng: &mut Rng) -> Self {
        let diameter = rng.range(&(90.0..130.0)).round() * MM;
        let color = *rng.choose(&[TierColor::Red, TierColor::Amber, TierColor::Amber, TierColor::Green, TierColor::Blue]);
        Self {
            diameter,
            tiers: vec![color],
            tier_height: diameter * rng.range(&(0.9..1.3)),
            beacon: true,
            buzzer: false,
            mount: if rng.chance(0.2) { Self::draw_mount(diameter, rng) } else { StackMount::Foot },
            body: Self::draw_body(rng),
        }
    }

    fn draw_mount(diameter: f32, rng: &mut Rng) -> StackMount {
        if rng.chance(0.5) {
            StackMount::Pole {
                length: rng.range(&(100.0..400.0)).round() * MM,
                diameter: if diameter > 50.0 * MM { 25.0 * MM } else { 21.7 * MM },
            }
        } else {
            StackMount::Foot
        }
    }

    fn draw_body(rng: &mut Rng) -> Vec3 {
        *rng.choose(&[ral::BLACK, ral::ANTHRACITE, ral::GRAY, ral::LIGHT_GRAY])
    }

    fn base_height(&self) -> f32 {
        if self.beacon { 0.35 * self.diameter } else { 0.55 * self.diameter }
    }

    fn pole_foot(&self) -> (f32, f32) {
        (0.5 * self.diameter.clamp(50.0 * MM, 80.0 * MM) + 5.0 * MM, 16.0 * MM)
    }

    fn base_y(&self) -> f32 {
        match self.mount {
            StackMount::Foot => 0.0,
            StackMount::Pole { length, .. } => length + self.pole_foot().1,
        }
    }

    pub fn height(&self) -> f32 {
        let lens = if self.beacon { self.tier_height } else { self.tier_height * self.tiers.len() as f32 + self.cap_height() };
        self.base_y() + self.base_height() + lens + if self.buzzer { self.buzzer_height() } else { 0.0 }
    }

    fn cap_height(&self) -> f32 {
        0.22 * self.diameter
    }

    fn buzzer_height(&self) -> f32 {
        0.45 * self.diameter
    }

    pub fn holes(&self) -> (Vec<Vec3>, f32) {
        let (r, d) = match self.mount {
            StackMount::Foot => (0.5 * self.diameter + 4.5 * MM, 4.5 * MM),
            StackMount::Pole { .. } => (self.pole_foot().0 - 6.0 * MM, 5.5 * MM),
        };
        let centers = (0..3).map(|k| {
            let a = FRAC_PI_2 + TAU * k as f32 / 3.0;
            Vec3::new(r * a.cos(), 0.0, -r * a.sin())
        });
        (centers.collect(), d)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        stack_light_part(self, rng)
    }
}

pub fn stack_light(rng: &mut Rng) -> Part {
    StackLight::sample(rng).build(rng)
}

fn fluted_lens(r: f32, wall: f32, y0: f32, y1: f32, flutes: u32, depth: f32) -> Shape {
    let section = [Vec2::new(r - wall, y0), Vec2::new(r, y0), Vec2::new(r, y1), Vec2::new(r - wall, y1)];
    radial(4, flutes * 6, true, |theta, i| {
        let p = section[i];
        if i == 0 || i == 3 { Vec2::new(p.x - depth * (0.5 - 0.5 * (theta * flutes as f32).cos()), p.y) } else { p }
    })
}

fn stack_light_part(s: &StackLight, rng: &mut Rng) -> Part {
    let d = s.diameter;
    let r = 0.5 * d;
    let colors: Vec<&str> = s.tiers.iter().map(|t| t.name()).collect();
    let name = if s.beacon {
        format!("Signal beacon Ø{} mm, {}", metric::mm(d, 1), colors[0])
    } else {
        format!(
            "Signal tower Ø{} mm, {} tier{} ({}){}",
            metric::mm(d, 1),
            s.tiers.len(),
            if s.tiers.len() == 1 { "" } else { "s" },
            colors.iter().rev().copied().collect::<Vec<_>>().join("/"),
            if s.buzzer { ", buzzer" } else { "" }
        )
    };
    let mount_name = match s.mount {
        StackMount::Foot => ", base mounting".to_string(),
        StackMount::Pole { length, .. } => format!(", on {} mm tube", metric::mm(length, 1)),
    };
    let mut part = Part::new("stack_light", name + &mount_name);
    let body = part.material(finish::molded_batch(rng, s.body));
    let segments = segments_for(r).max(64);
    let y_base = s.base_y();
    let base_h = s.base_height();

    match s.mount {
        StackMount::Foot => {
            let (holes, hole_d) = s.holes();
            let flange_r = 0.5 * d + 8.0 * MM;
            let outline = crate::mesh::circle(flange_r, segments);
            let cut: Vec<Vec<Vec2>> = holes.iter().map(|h| circle_at(Vec2::new(h.x, h.z), 0.5 * hole_d, 20)).collect();
            part.add(body, &crate::mesh::plate_xz(&outline, &cut, 0.0, 3.0 * MM, 0.6 * MM));
            part.hull(hull::cylinder(flange_r, 0.0, 3.0 * MM));
        }
        StackMount::Pole { length, diameter } => {
            let (foot_r, foot_h) = s.pole_foot();
            let (holes, hole_d) = s.holes();
            let foot_m = part.material(finish::molded_batch(rng, s.body));
            let profile = rounded(
                &[
                    Vec2::new(0.0, 0.0),
                    Vec2::new(foot_r, 0.0),
                    Vec2::new(foot_r, 4.0 * MM),
                    Vec2::new(0.5 * diameter + 6.0 * MM, foot_h - 2.0 * MM),
                    Vec2::new(0.5 * diameter + 6.0 * MM, foot_h),
                    Vec2::new(0.0, foot_h),
                ],
                &[Corner::Sharp, Corner::Chamfer(0.8 * MM), Corner::Fillet(3.0 * MM), Corner::Fillet(4.0 * MM), Corner::Chamfer(0.8 * MM)],
                false,
            );
            part.add(foot_m, &revolve(&profile, segments));
            let screw = part.material(finish::black_oxide(rng));
            for h in &holes {
                let head = cylinder(0.5 * hole_d + 1.8 * MM, 3.6 * MM, 5.6 * MM, 0.5 * MM, 24);
                part.add(screw, &head.transformed(Affine3A::from_translation(*h)));
            }
            let tube_m = part.material(if rng.chance(0.6) { finish::aluminium(rng, Grain::V) } else { finish::anodized(rng, None) });
            let rt = 0.5 * diameter;
            part.add(tube_m, &tube(rt - 1.5 * MM, rt, foot_h - 3.0 * MM, foot_h + length, 0.3 * MM, segments_for(rt).max(48)));
            let adapter = rounded(
                &[
                    Vec2::new(0.0, y_base - 12.0 * MM),
                    Vec2::new(rt + 2.0 * MM, y_base - 12.0 * MM),
                    Vec2::new(r - 1.0 * MM, y_base),
                    Vec2::new(0.0, y_base),
                ],
                &[Corner::Sharp, Corner::Fillet(4.0 * MM), Corner::Sharp],
                false,
            );
            part.add(body, &revolve(&adapter, segments));
            part.hull(hull::frustum(foot_r, 0.0, 0.5 * diameter + 6.0 * MM, foot_h));
            part.hull(hull::cylinder(rt, foot_h, y_base));
        }
    }

    let base_profile = rounded(
        &[
            Vec2::new(0.0, y_base),
            Vec2::new(r - 0.5 * MM, y_base),
            Vec2::new(r, y_base + 0.4 * base_h),
            Vec2::new(r, y_base + base_h),
            Vec2::new(0.0, y_base + base_h),
        ],
        &[Corner::Sharp, Corner::Fillet(2.0 * MM), Corner::Sharp, Corner::Chamfer(0.5 * MM)],
        false,
    );
    part.add(body, &revolve(&base_profile, segments));
    if s.mount == StackMount::Foot {
        let metal = part.material(finish::nickel(rng));
        let at = Affine3A::from_translation(Vec3::new(0.0, y_base + 0.4 * base_h, r - 1.0 * MM)) * Affine3A::from_rotation_x(FRAC_PI_2);
        part.add(body, &hex_ring(13.0 * MM, 0.0, 4.0 * MM, 0.0, 0.0).transformed(at));
        part.add(metal, &cylinder(6.0 * MM, 3.5 * MM, 13.0 * MM, 0.5 * MM, 32).transformed(at));
    }
    part.hull(hull::cylinder(r, y_base, y_base + base_h));

    let mut y = y_base + base_h;
    let ring_m = part.material(finish::molded_batch(rng, s.body));
    let core_m = part.material(if rng.chance(0.6) {
        Material::metal(Vec3::splat(0.85), rng.range(&(0.15..0.35)))
    } else {
        finish::molded_batch(rng, Vec3::splat(0.85))
    });
    let flutes = (d / (3.5 * MM)).round() as u32;
    if s.beacon {
        let h = s.tier_height;
        let wall = 2.5 * MM;
        let (top_r, crown) = (0.93 * (r - 1.0 * MM), 0.55 * r);
        let mut outer = vec![Vec2::new(r - 1.0 * MM, y)];
        outer.extend((0..=16).map(|k| {
            let t = 0.5 * std::f32::consts::PI * k as f32 / 16.0;
            Vec2::new(top_r * t.cos(), y + h - crown + crown * t.sin())
        }));
        let (kr, kh) = ((r - 1.0 * MM - wall) / (r - 1.0 * MM), (h - wall) / h);
        let mut section: Vec<Vec2> = outer.clone();
        section.extend(outer.iter().rev().map(|p| Vec2::new(p.x * kr, y + (p.y - y) * kh)));
        let glass = part.material(finish::clear_pc(rng, s.tiers[0].tint()));
        part.add(glass, &crate::mesh::revolve_closed(&section, segments));
        let col_r = 0.12 * d;
        part.add(core_m, &cylinder(col_r, y, y + 0.55 * h, 1.0 * MM, 32));
        let mirror = part.material(finish::chrome(rng));
        let plate = crate::mesh::cuboid(Vec3::new(-0.3 * d, -0.2 * h, -0.4 * MM), Vec3::new(0.3 * d, 0.2 * h, 0.4 * MM));
        let at = Affine3A::from_translation(Vec3::new(0.0, y + 0.55 * h, -0.12 * d)) * Affine3A::from_rotation_y(rng.range(&(0.0..TAU)));
        part.add(mirror, &plate.transformed(at * Affine3A::from_rotation_x(-0.35)));
        part.hull(hull::frustum(r, y, 0.6 * r, y + h));
    } else {
        let ring = 3.0 * MM;
        let core_r = 0.32 * d;
        for color in &s.tiers {
            let h = s.tier_height;
            part.add(ring_m, &tube(r - 2.5 * MM, r + 0.3 * MM, y, y + ring, 0.4 * MM, segments));
            let glass = part.material(finish::clear_pc(rng, color.tint()));
            part.add(glass, &fluted_lens(r, 1.8 * MM, y + ring, y + h, flutes, 0.8 * MM));
            part.add(core_m, &cylinder(core_r, y + ring, y + h, 0.0, 48));
            y += h;
        }
        if s.buzzer {
            let h = s.buzzer_height();
            part.add(ring_m, &tube(r - 2.5 * MM, r + 0.3 * MM, y, y + 3.0 * MM, 0.4 * MM, segments));
            let openings = 12;
            let grille = radial(4, openings * 8, true, |theta, i| {
                let p = [
                    Vec2::new(r - 3.0 * MM, y + 3.0 * MM),
                    Vec2::new(r, y + 3.0 * MM),
                    Vec2::new(r, y + h),
                    Vec2::new(r - 3.0 * MM, y + h),
                ][i];
                let slot = ((theta * openings as f32 / TAU).fract() - 0.5).abs() < 0.2;
                if (i == 1 || i == 2) && slot { Vec2::new(p.x - 1.2 * MM, p.y) } else { p }
            });
            part.add(body, &grille);
            part.add(body, &cylinder(r - 2.5 * MM, y, y + h, 0.0, 48));
            y += h;
        }
        let cap = s.cap_height();
        let cap_profile = rounded(
            &[Vec2::new(0.0, y), Vec2::new(r + 0.3 * MM, y), Vec2::new(r + 0.3 * MM, y + 0.45 * cap), Vec2::new(0.0, y + cap)],
            &[Corner::Sharp, Corner::Chamfer(0.5 * MM), Corner::Fillet(0.6 * r)],
            false,
        );
        part.add(body, &revolve(&cap_profile, segments));
        part.hull(hull::cylinder(r + 0.3 * MM, y_base + base_h, y + cap));
    }
    part
}
