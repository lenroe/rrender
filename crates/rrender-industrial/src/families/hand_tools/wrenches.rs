use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::{Joint, Material, Rng, Symmetry};

use super::forging::{both_faces, cut_through, meshed, pocket, prism_hull, split_by, tapered_panel};
use super::{flat_bar, forging, grip_color, grip_plastic};
use crate::finish;
use crate::mesh::{self, Corner, Shape, lerp, smoothstep};
use crate::metric::MM;
use crate::sdf::{Sdf, Sdf2};
use crate::{Part, hull, text};

fn chrome_worn(rng: &mut Rng) -> Material {
    let (scratches, smudges) = (rng.range(&(0.1..0.5)), rng.range(&(0.1..0.5)));
    finish::chrome(rng).worn(scratches, smudges, 0.0)
}

fn satin_chrome(rng: &mut Rng) -> Material {
    let (roughness, scratches, smudges) = (rng.range(&(0.2..0.34)), rng.range(&(0.1..0.5)), rng.range(&(0.1..0.4)));
    Material::metal(Vec3::new(0.58, 0.6, 0.62), roughness).worn(scratches, smudges, 0.0)
}

fn raw_forged(rng: &mut Rng) -> Material {
    let shade = rng.range(&(0.42..0.62));
    let (roughness, scratches, smudges, dust) =
        (rng.range(&(0.45..0.7)), rng.range(&(0.4..0.8)), rng.range(&(0.3..0.7)), rng.range(&(0.0..0.3)));
    Material::metal(finish::f0::IRON * shade, roughness).worn(scratches, smudges, dust)
}

fn stamp_ink(rng: &mut Rng) -> Material {
    Material::plastic(Vec3::splat(rng.range(&(0.02..0.06))), rng.range(&(0.5..0.8)))
}

const ADJUSTABLE_SIZES: [(f32, f32, f32); 5] =
    [(150.0, 19.0, 21.0), (200.0, 24.0, 27.0), (250.0, 29.0, 31.0), (300.0, 34.0, 38.0), (375.0, 43.0, 50.0)];

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum AdjustableStyle {
    PolishedChrome,
    BlackPhosphate,
    SoftGrip,
    WideJaw,
    RawForged,
}

#[derive(Clone, Debug)]
pub struct AdjustableWrench {
    pub style: AdjustableStyle,
    pub length: f32,
    pub capacity: f32,
    pub thick: f32,
    pub handle_thick: f32,
    pub handle_angle: f32,
    pub jaw_reach: f32,
    pub jaw_depth: f32,
    pub moving_depth: f32,
    pub slide_width: f32,
    pub worm_radius: f32,
    pub worm_length: f32,
    pub thread_pitch: f32,
    pub handle_root: f32,
    pub handle_end: f32,
    pub hang_hole: f32,
    pub hole_oblong: f32,
    pub recess_depth: f32,
    pub grip: Option<Vec3>,
}

impl AdjustableWrench {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = *rng.choose(&[
            AdjustableStyle::PolishedChrome,
            AdjustableStyle::PolishedChrome,
            AdjustableStyle::BlackPhosphate,
            AdjustableStyle::SoftGrip,
            AdjustableStyle::WideJaw,
            AdjustableStyle::RawForged,
        ]);
        let (nominal, low, high) = *rng.choose(&ADJUSTABLE_SIZES);
        let length = nominal * MM * rng.range(&(0.98..1.03));
        let wide = style == AdjustableStyle::WideJaw;
        let capacity = rng.range(&(low..high)) * MM * if wide { rng.range(&(1.25..1.5)) } else { 1.0 };
        let thick = length * if wide { rng.range(&(0.045..0.055)) } else { rng.range(&(0.054..0.068)) };
        let grip = (style == AdjustableStyle::SoftGrip).then(|| grip_color(rng));
        let recess = match style {
            AdjustableStyle::SoftGrip => 0.0,
            AdjustableStyle::RawForged => rng.range(&(0.08..0.16)),
            _ => rng.range(&(0.18..0.3)),
        };
        let handle_root = length * rng.range(&(0.036..0.047));
        let handle_thick = thick * rng.range(&(0.55..0.72));
        Self {
            style,
            length,
            capacity,
            thick,
            handle_thick,
            handle_angle: rng.range(&(15.0f32..23.0)).to_radians(),
            jaw_reach: capacity * rng.range(&(0.82..1.08)),
            jaw_depth: capacity * rng.range(&(0.62..0.85)),
            moving_depth: capacity * rng.range(&(0.55..0.75)),
            slide_width: capacity * rng.range(&(0.58..0.76)),
            worm_radius: thick * rng.range(&(0.4..0.48)),
            worm_length: capacity * rng.range(&(0.5..0.75)),
            thread_pitch: length * rng.range(&(0.01..0.015)),
            handle_root,
            handle_end: handle_root * rng.range(&(0.88..1.02)),
            hang_hole: handle_root * rng.range(&(0.44..0.62)),
            hole_oblong: if rng.chance(0.4) { handle_root * rng.range(&(0.4..1.0)) } else { 0.0 },
            recess_depth: recess * handle_thick,
            grip,
        }
    }

    pub fn pitch(&self) -> f32 {
        self.thread_pitch
    }

    fn slide_x(&self) -> (f32, f32) {
        let front = -0.06 * self.capacity;
        (front - self.slide_width, front)
    }

    fn window_top(&self) -> f32 {
        -0.18 * self.capacity
    }

    fn worm_center(&self) -> Vec2 {
        Vec2::new(self.slide_x().0 - 0.75 * self.worm_radius, self.window_top() - 0.5 * self.worm_length)
    }

    fn head_rear(&self) -> f32 {
        self.worm_center().x - self.worm_radius - 0.22 * self.capacity
    }

    fn head_bottom(&self) -> f32 {
        -self.capacity - 0.95 * self.moving_depth
    }

    fn handle_dir(&self) -> Vec2 {
        Vec2::new(-self.handle_angle.cos(), -self.handle_angle.sin())
    }

    fn handle_start(&self) -> Vec2 {
        self.worm_center()
    }

    fn neck_distance(&self) -> f32 {
        self.worm_radius + 0.55 * self.capacity
    }

    fn handle_reach(&self) -> f32 {
        let target_x = self.jaw_reach - self.length + 0.9 * self.handle_end;
        (target_x - self.handle_start().x) / self.handle_dir().x
    }

    fn handle_end_center(&self) -> Vec2 {
        self.handle_start() + self.handle_dir() * self.handle_reach()
    }

    fn head_outline(&self) -> Vec<Vec2> {
        let (jr, jd, hb, zb, c) = (self.jaw_reach, self.jaw_depth, self.head_rear(), self.head_bottom(), self.capacity);
        let (dir, across) = (self.handle_dir(), self.handle_dir().perp());
        let neck = self.handle_start() + dir * self.neck_distance();
        let root = 0.98 * self.handle_root;
        let beyond = dir * (0.7 * c);
        let upper = forging::spline(
            &[
                Vec2::new(jr, 0.02 * jd),
                Vec2::new(jr, 0.3 * jd),
                Vec2::new(0.5 * jr, 0.84 * jd),
                Vec2::new(0.1 * hb, 1.03 * jd),
                Vec2::new(0.6 * hb, 0.82 * jd),
                neck - across * root,
                neck - across * root + beyond,
            ],
            8,
        );
        let lower = forging::spline(
            &[
                neck + across * root + beyond,
                neck + across * root,
                Vec2::new(0.6 * hb, 0.85 * zb),
                Vec2::new(0.25 * hb, zb),
                Vec2::new(0.0, 0.94 * zb),
            ],
            8,
        );
        let mut outline = vec![Vec2::new(jr, 0.0)];
        outline.extend(upper);
        outline.extend(lower);
        outline.push(Vec2::new(0.0, 0.0));
        outline
    }

    fn handle_outline(&self) -> Vec<Vec2> {
        let (across, start, end) = (self.handle_dir().perp(), self.handle_start(), self.handle_end_center());
        let root = self.handle_root;
        let mut outline = vec![start + across * root, start - across * root];
        let base = across.to_angle() + PI;
        outline.extend((0..=16).map(|k| end + Vec2::from_angle(base + PI * k as f32 / 16.0) * self.handle_end));
        outline
    }

    fn handle_recess(&self) -> Vec<Vec2> {
        let (dir, across, start, reach) = (self.handle_dir(), self.handle_dir().perp(), self.handle_start(), self.handle_reach());
        let station = |f: f32, half: f32| (start + dir * (f * reach), half);
        let (a, ha) = station(0.3, 0.68 * self.handle_root);
        let (b, hb) = station(0.84, 0.64 * self.handle_end);
        let corners = [a + across * ha, b + across * hb, b - across * hb, a - across * ha];
        mesh::rounded(&corners, &[Corner::Fillet(0.5 * hb); 4], true)
    }

    fn hang_hole_center(&self) -> Vec2 {
        self.handle_end_center()
    }

    fn window_outline(&self) -> Sdf2 {
        let (slide_rear, _) = self.slide_x();
        let (wc, wr, wl) = (self.worm_center(), self.worm_radius, self.worm_length);
        let x0 = wc.x - wr - 0.7 * MM;
        let x1 = slide_rear + 0.42 * self.slide_width;
        Sdf2::rect(Vec2::new(0.5 * (x0 + x1), wc.y), Vec2::new(x1 - x0, wl + 1.4 * MM), 0.28 * wr)
    }

    fn body_solid(&self) -> Sdf {
        let (t, ht) = (self.thick, self.handle_thick);
        let head = forging::blank(Sdf2::polygon(&self.head_outline()), -0.5 * t, 0.5 * t, 0.14 * t);
        let handle = forging::blank(Sdf2::polygon(&self.handle_outline()), -0.5 * ht, 0.5 * ht, 0.26 * ht);
        let mut body = head.smooth_union(handle, 0.4 * t);
        if self.recess_depth > 0.0 {
            let upper = pocket(Sdf2::polygon(&self.handle_recess()), 0.5 * ht - self.recess_depth, ht, 0.5 * MM);
            body = body.smooth_subtract(both_faces(upper), 0.3 * MM);
        }
        let hole = self.hang_hole_center();
        let hole = Sdf2::slot(hole, hole - self.handle_dir() * self.hole_oblong, self.hang_hole);
        let chamfer = pocket(hole.clone(), 0.5 * ht - 0.4 * MM, ht, 0.5 * MM);
        body - cut_through(self.window_outline(), -t, t) - cut_through(hole, -t, t) - both_faces(chamfer)
    }

    fn moving_outline(&self) -> Vec<Vec2> {
        let (jr, md, (rear, _)) = (0.93 * self.jaw_reach, self.moving_depth, self.slide_x());
        let mut outline = vec![Vec2::new(jr, 0.0)];
        outline.extend(forging::spline(
            &[
                Vec2::new(jr, -0.02 * md),
                Vec2::new(0.92 * jr, -0.3 * md),
                Vec2::new(0.45 * jr, -0.85 * md),
                Vec2::new(0.0, -md),
                Vec2::new(rear, -md),
            ],
            8,
        ));
        outline.push(Vec2::new(rear, 0.0));
        outline
    }

    fn tongue_outline(&self) -> Vec<Vec2> {
        let (rear, front) = self.slide_x();
        let tail = self.window_top() - self.worm_length - 0.1 * self.capacity;
        let pitch = self.thread_pitch;
        let teeth = (-tail / pitch).floor().max(1.0) as usize;
        let mut outline = vec![Vec2::new(front, 0.0), Vec2::new(rear, 0.0)];
        for k in 0..teeth {
            let z = -(k as f32) * pitch;
            outline.push(Vec2::new(rear, z - 0.15 * pitch));
            outline.push(Vec2::new(rear - 0.55 * pitch, z - 0.42 * pitch));
            outline.push(Vec2::new(rear - 0.55 * pitch, z - 0.58 * pitch));
            outline.push(Vec2::new(rear, z - 0.85 * pitch));
        }
        outline.push(Vec2::new(rear, tail));
        outline.push(Vec2::new(front, tail));
        outline
    }

    fn moving_solid(&self) -> Sdf {
        let t = 0.86 * self.thick;
        let jaw = forging::blank(Sdf2::polygon(&self.moving_outline()), -0.5 * t, 0.5 * t, 0.12 * t);
        let tongue = forging::blank(Sdf2::polygon(&self.tongue_outline()), -0.3 * t, 0.3 * t, 0.2 * MM);
        jaw | tongue
    }

    fn worm(&self) -> Shape {
        let (wr, wl, p) = (self.worm_radius, self.worm_length, self.thread_pitch);
        let ribs = 16u32;
        let rings = (wl / (p / 8.0)).ceil() as usize;
        let chamfer = 0.8 * MM;
        let r0 = wr - 0.42 * p;
        let radius = move |theta: f32, y: f32| {
            let phase = (y / p - theta / TAU).rem_euclid(1.0);
            let crest = 1.0 - (2.0 * phase - 1.0).abs();
            let knurl = 0.5 + 0.5 * (ribs as f32 * theta).cos();
            let end = ((0.5 * wl - y.abs()) / chamfer).clamp(0.0, 1.0);
            (r0 + 0.42 * p * crest - 0.025 * wr * knurl) * (0.8 + 0.2 * end)
        };
        let mut shape = mesh::radial(rings + 1, ribs * 6, false, |theta, i| {
            let y = -0.5 * wl + wl * i as f32 / rings as f32;
            Vec2::new(radius(theta, y), y)
        });
        for (y, up) in [(-0.5 * wl, false), (0.5 * wl, true)] {
            let rim: Vec<Vec3> = (0..ribs * 6)
                .map(|k| TAU * k as f32 / (ribs * 6) as f32)
                .map(|a| Vec3::new(radius(a, y) * a.cos(), y, -radius(a, y) * a.sin()))
                .collect();
            shape.fan(&rim, up);
        }
        shape
    }

    fn surface(&self, rng: &mut Rng) -> (&'static str, Material) {
        match self.style {
            AdjustableStyle::PolishedChrome => ("polished chrome", chrome_worn(rng)),
            AdjustableStyle::BlackPhosphate => ("black phosphate", finish::phosphated(rng)),
            AdjustableStyle::SoftGrip => ("satin chrome", satin_chrome(rng)),
            AdjustableStyle::WideJaw => {
                if rng.chance(0.5) {
                    ("black oxide", finish::black_oxide(rng))
                } else {
                    ("satin chrome", satin_chrome(rng))
                }
            }
            AdjustableStyle::RawForged => ("raw drop-forged", raw_forged(rng)),
        }
    }

    fn stamps(&self) -> Shape {
        let (dir, across, start, reach) = (self.handle_dir(), self.handle_dir().perp(), self.handle_start(), self.handle_reach());
        let y = 0.5 * self.handle_thick - self.recess_depth + 0.012 * MM;
        let angle = (-dir).to_angle();
        let at = |f: f32, shift: f32| {
            let p = start + dir * (f * reach) + across * shift;
            Affine3A::from_translation(Vec3::new(p.x, y, p.y)) * Affine3A::from_rotation_y(-angle)
        };
        let h = (0.36 * self.handle_end).clamp(2.0 * MM, 5.0 * MM);
        let mut shape = text::marking(&[format!("{:.0} MM", self.length / MM)], h, at(0.45, 0.0));
        shape.append(&text::marking(&["CR-V".to_string()], 0.65 * h, at(0.25, 0.0)));
        shape.append(&text::marking(&["DROP FORGED".to_string()], 0.42 * h, at(0.62, 0.0)));
        let mark_at = self.head_rear() * 0.45;
        shape.append(&text::marking(
            &[format!("{:.0} MM", self.capacity / MM)],
            0.11 * self.capacity,
            Affine3A::from_translation(Vec3::new(mark_at, 0.5 * self.thick + 0.012 * MM, 0.55 * self.jaw_depth)),
        ));
        shape
    }

    fn add_grip(&self, part: &mut Part, rng: &mut Rng) {
        let Some(color) = self.grip else { return };
        let slot = part.material(grip_plastic(rng, color));
        let (dir, start, reach) = (self.handle_dir(), self.handle_start(), self.handle_reach());
        let stations = 40;
        let path: Vec<Vec3> = (0..=stations)
            .map(|k| start + dir * (reach * (0.32 + 0.66 * k as f32 / stations as f32)))
            .map(|p| Vec3::new(p.x, 0.0, p.y))
            .collect();
        let half: Vec<Vec2> = (0..=stations)
            .map(|k| {
                let f = k as f32 / stations as f32;
                let rib = 1.0 + 0.035 * (f * 70.0).sin().powi(2);
                let bulge = 1.0 + 0.1 * (f * PI).sin();
                let end = ((1.0 - f) / 0.06).clamp(0.0, 1.0).sqrt();
                let w = lerp(self.handle_root, self.handle_end, f);
                Vec2::new((0.5 * self.handle_thick + 1.4 * MM) * bulge, (w + 1.2 * MM) * bulge * rib) * (0.6 + 0.4 * end)
            })
            .collect();
        let (shape, hulls) = flat_bar(&path, &half, 3.0, 8);
        part.add(slot, &shape);
        part.hulls(hulls);
    }

    fn add_body_hulls(&self, part: &mut Part) {
        let t = self.thick;
        let head = self.head_outline();
        let jaw: Vec<Vec2> = head.iter().copied().filter(|p| p.y >= -1e-4).collect();
        part.hull(prism_hull(&jaw, -0.5 * t, 0.5 * t));
        let rear: Vec<Vec2> = head.iter().copied().filter(|p| p.y <= 1e-4 && p.x <= 1e-4).collect();
        part.hull(prism_hull(&rear, -0.5 * t, 0.5 * t));
        part.hull(prism_hull(&self.handle_outline(), -0.5 * self.handle_thick, 0.5 * self.handle_thick));
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (name, steel) = self.surface(rng);
        let grip = if self.grip.is_some() { ", soft grip" } else { "" };
        let mut part = Part::new(
            "adjustable_wrench",
            format!("Adjustable wrench {:.0} mm, {:.0} mm jaw, {name}{grip}", self.length / MM, self.capacity / MM),
        );
        let m = part.material(steel.clone());
        let cell = (self.length / 700.0).clamp(0.2 * MM, 0.42 * MM);
        part.add(m, &meshed(&self.body_solid(), cell));
        self.add_body_hulls(&mut part);
        let ink = part.material(stamp_ink(rng));
        part.add(ink, &self.stamps());
        self.add_grip(&mut part, rng);

        let jaw = part.joint("jaw", Joint::prismatic("jaw", 0, 0, Vec3::NEG_Z, 0.0..self.capacity).held());
        let jaw_m = part.material_on(jaw, steel.clone());
        part.add(jaw_m, &meshed(&self.moving_solid(), cell));
        let jaw_t = 0.86 * self.thick;
        part.hull_on(jaw, prism_hull(&self.moving_outline(), -0.5 * jaw_t, 0.5 * jaw_t));
        part.hull_on(jaw, prism_hull(&self.tongue_outline(), -0.3 * jaw_t, 0.3 * jaw_t));

        let turns = TAU / self.thread_pitch;
        let at = self.worm_center();
        let worm = part.joint(
            "worm",
            Joint::revolute("worm", 0, 0, Vec3::Z, Vec3::new(at.x, 0.0, at.y), 0.0..self.capacity * turns).mimic(0, turns, 0.0),
        );
        let worm_m = part.material_on(worm, steel);
        let to_worm = Affine3A::from_translation(Vec3::new(at.x, 0.0, at.y)) * Affine3A::from_rotation_x(FRAC_PI_2);
        part.add(worm_m, &self.worm().transformed(to_worm));
        part.hull_on(worm, hull::transformed(&hull::cylinder(self.worm_radius, -0.5 * self.worm_length, 0.5 * self.worm_length), to_worm));
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn adjustable_wrench(rng: &mut Rng) -> Part {
    AdjustableWrench::sample(rng).build(rng)
}

pub const WRENCH_SIZES: [(f32, f32); 15] = [
    (6.0, 105.0),
    (7.0, 110.0),
    (8.0, 120.0),
    (9.0, 130.0),
    (10.0, 140.0),
    (11.0, 150.0),
    (12.0, 160.0),
    (13.0, 170.0),
    (14.0, 180.0),
    (15.0, 190.0),
    (16.0, 200.0),
    (17.0, 215.0),
    (19.0, 240.0),
    (22.0, 260.0),
    (24.0, 285.0),
];

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SpannerStyle {
    PolishedForged,
    RaisedPanel,
    FlatIndustrial,
    Stubby,
}

#[derive(Clone, Debug)]
pub struct CombinationWrench {
    pub style: SpannerStyle,
    pub size: f32,
    pub length: f32,
    pub offset: f32,
    pub tilt: f32,
    pub open_angle: f32,
    pub open_width: f32,
    pub open_thickness: f32,
    pub ring_diameter: f32,
    pub ring_thickness: f32,
    pub shank_thickness: f32,
    pub shank_open_width: f32,
    pub shank_ring_width: f32,
    pub long_jaw: f32,
    pub short_jaw: f32,
    pub panel_depth: f32,
    pub panel_raise: f32,
    pub neck_blend: f32,
    pub material_mark: &'static str,
}

impl CombinationWrench {
    pub fn sample(rng: &mut Rng) -> Self {
        let (nominal_size, nominal_length) = *rng.choose(&WRENCH_SIZES);
        let style = *rng.choose(&[
            SpannerStyle::PolishedForged,
            SpannerStyle::PolishedForged,
            SpannerStyle::RaisedPanel,
            SpannerStyle::FlatIndustrial,
            SpannerStyle::Stubby,
        ]);
        let size = nominal_size * MM;
        let length = nominal_length * MM * if style == SpannerStyle::Stubby { rng.range(&(0.58..0.66)) } else { rng.range(&(0.97..1.04)) };
        let (offset, tilt) = match style {
            SpannerStyle::FlatIndustrial => (0.0, 0.0),
            SpannerStyle::Stubby => (rng.range(&(0.12..0.24)) * size, rng.range(&(0.05..0.1))),
            _ => (rng.range(&(0.2..0.42)) * size, rng.range(&(0.06..0.14))),
        };
        let shank_thickness = rng.range(&(0.27..0.33)) * size + rng.range(&(1.5..2.1)) * MM;
        let (panel_depth, panel_raise) = match style {
            SpannerStyle::PolishedForged | SpannerStyle::Stubby => (rng.range(&(0.16..0.28)) * shank_thickness, 0.0),
            SpannerStyle::RaisedPanel => (0.0, rng.range(&(0.07..0.12)) * shank_thickness + 0.1 * MM),
            SpannerStyle::FlatIndustrial => (0.0, 0.0),
        };
        Self {
            style,
            size,
            length,
            offset,
            tilt,
            open_angle: rng.range(&(13.0f32..16.0)).to_radians(),
            open_width: rng.range(&(2.1..2.45)) * size + rng.range(&(3.0..4.5)) * MM,
            open_thickness: rng.range(&(0.34..0.42)) * size + rng.range(&(1.0..1.6)) * MM,
            ring_diameter: rng.range(&(1.36..1.55)) * size + rng.range(&(3.8..5.2)) * MM,
            ring_thickness: rng.range(&(0.45..0.56)) * size + rng.range(&(2.1..3.0)) * MM,
            shank_thickness,
            shank_open_width: rng.range(&(0.72..0.92)) * size + rng.range(&(2.5..3.5)) * MM,
            shank_ring_width: rng.range(&(0.64..0.8)) * size + rng.range(&(2.3..3.3)) * MM,
            long_jaw: rng.range(&(0.9..0.98)),
            short_jaw: rng.range(&(0.72..0.86)),
            panel_depth,
            panel_raise,
            neck_blend: rng.range(&(0.26..0.4)),
            material_mark: *rng.choose(&["CR-V", "CRV", "CHROME VANADIUM", "CR-MO"]),
        }
    }

    pub fn open_radius(&self) -> f32 {
        0.5 * self.open_width
    }

    pub fn ring_radius(&self) -> f32 {
        0.5 * self.ring_diameter
    }

    fn ring_center(&self) -> Vec2 {
        Vec2::new(-0.5 * self.length + self.ring_radius(), 0.0)
    }

    fn open_center(&self) -> Vec2 {
        Vec2::new(0.5 * self.length - self.open_radius(), 0.0)
    }

    fn rise(&self, x: f32) -> f32 {
        let (x0, x1) = (self.ring_center().x + 2.2 * self.ring_radius(), self.ring_center().x + self.ring_radius());
        self.offset * smoothstep(0.0, 1.0, (x0 - x) / (x0 - x1)) + self.tilt.tan() * (x1 - x).max(0.0)
    }

    fn open_local(&self, p: Vec2) -> Vec2 {
        let u = Vec2::from_angle(self.open_angle);
        self.open_center() + u * p.x + u.perp() * p.y
    }

    fn open_solid(&self) -> Sdf {
        let (t, r, s) = (self.open_thickness, self.open_radius(), self.size);
        let local = |p: Vec2| self.open_local(p);
        let gap = 0.5 * (s + 0.1 * MM);
        let mouth: Vec<Vec2> = mesh::rounded(
            &[Vec2::new(-0.52 * s, -gap), Vec2::new(3.0 * r, -gap), Vec2::new(3.0 * r, gap), Vec2::new(-0.52 * s, gap)],
            &[Corner::Fillet(0.18 * s), Corner::Sharp, Corner::Sharp, Corner::Fillet(0.18 * s)],
            true,
        )
        .into_iter()
        .map(local)
        .collect();
        let trim = |from: f32, y0: f32, y1: f32| {
            Sdf2::polygon(&[
                local(Vec2::new(from, y0)),
                local(Vec2::new(2.0 * r, y0)),
                local(Vec2::new(2.0 * r, y1)),
                local(Vec2::new(from, y1)),
            ])
        };
        let outline = Sdf2::circle(self.open_center(), r)
            .subtract(Sdf2::polygon(&mouth))
            .subtract(trim(self.long_jaw * r, 0.2 * s, 2.0 * r))
            .subtract(trim(self.short_jaw * r, -2.0 * r, -0.2 * s));
        forging::blank(outline, -0.5 * t, 0.5 * t, 0.16 * t)
    }

    fn ring_solid(&self) -> Sdf {
        let (t, r, c) = (self.ring_thickness, self.ring_radius(), self.ring_center());
        forging::blank(Sdf2::circle(c, r), -0.5 * t, 0.5 * t, 0.2 * t)
    }

    fn ring_bore(&self) -> Sdf {
        let (t, c, s) = (self.ring_thickness, self.ring_center(), self.size);
        let teeth = cut_through(Sdf2::polygon(&forging::dodecagram(c, s + 0.1 * MM)), -t, t);
        let chamfer = pocket(Sdf2::circle(c, 0.5 * s), 0.5 * t - 0.06 * s, 0.5 * t + 0.1 * MM, 0.12 * s);
        teeth | both_faces(chamfer)
    }

    fn shank_span(&self) -> (f32, f32) {
        (self.open_center().x - 0.55 * self.open_radius(), self.ring_center().x + 0.55 * self.ring_radius())
    }

    fn shank_outline(&self) -> Vec<Vec2> {
        let (x0, x1) = self.shank_span();
        let (o, r) = (0.5 * self.shank_open_width, 0.5 * self.shank_ring_width);
        vec![Vec2::new(x0, o), Vec2::new(x1, r), Vec2::new(x1, -r), Vec2::new(x0, -o)]
    }

    fn panel(&self) -> Sdf2 {
        let (x0, x1) = self.shank_span();
        let span = x0 - x1;
        let inset = 0.2 * self.shank_ring_width;
        let (o, r) = (0.5 * self.shank_open_width - inset, 0.5 * self.shank_ring_width - inset);
        Sdf2::polygon(&tapered_panel(x0 - 0.16 * span, x1 + 0.16 * span, o, r, 0.4 * r))
    }

    fn shank_solid(&self) -> Sdf {
        let t = self.shank_thickness;
        let bar = forging::blank(Sdf2::polygon(&self.shank_outline()), -0.5 * t, 0.5 * t, 0.24 * t);
        if self.panel_depth > 0.0 {
            let upper = pocket(self.panel(), 0.5 * t - self.panel_depth, t, 0.5 * MM);
            bar.smooth_subtract(both_faces(upper), 0.25 * MM)
        } else if self.panel_raise > 0.0 {
            bar | forging::blank(
                self.panel().offset(0.3 * MM),
                -0.5 * t - self.panel_raise,
                0.5 * t + self.panel_raise,
                0.8 * self.panel_raise,
            )
        } else {
            bar
        }
    }

    fn body(&self) -> Sdf {
        let blend = self.neck_blend * self.open_thickness;
        self.open_solid().smooth_union(self.shank_solid(), blend).smooth_union(self.ring_solid(), blend) - self.ring_bore()
    }

    fn finish(&self, rng: &mut Rng) -> (&'static str, Material, Option<Material>) {
        match self.style {
            SpannerStyle::PolishedForged => ("mirror chrome", chrome_worn(rng), None),
            SpannerStyle::RaisedPanel => ("satin chrome with polished ends", satin_chrome(rng), Some(chrome_worn(rng))),
            SpannerStyle::FlatIndustrial if rng.chance(0.6) => ("black oxide", finish::black_oxide(rng), None),
            SpannerStyle::FlatIndustrial => ("phosphated", finish::phosphated(rng), None),
            SpannerStyle::Stubby => ("satin chrome", satin_chrome(rng), None),
        }
    }

    fn stamps(&self) -> Shape {
        let surface = 0.5 * self.shank_thickness + self.panel_raise - self.panel_depth + 0.012 * MM;
        let (x0, x1) = self.shank_span();
        let span = x0 - x1;
        let h = (0.54 * self.shank_ring_width * 0.5).clamp(1.5 * MM, 4.2 * MM);
        let fit = |h: f32, line: &str, width: f32| h.min(width / (line.chars().count() as f32 * 0.86));
        let label = |f: f32, line: String, h: f32, width: f32| {
            let height = fit(h, &line, width);
            text::marking(&[line], height, Affine3A::from_translation(Vec3::new(lerp(x0, x1, f), surface, 0.0)))
        };
        let mut marks = label(0.8, format!("{:.0}", self.size / MM), 1.25 * h, 0.16 * span);
        marks.append(&label(0.58, self.material_mark.to_string(), 0.62 * h, 0.3 * span));
        marks.append(&label(0.3, "DROP FORGED".to_string(), 0.42 * h, 0.36 * span));
        marks
    }

    fn add_hulls(&self, part: &mut Part, lift: impl Fn(Vec3) -> Vec3) {
        let (t, r, s) = (self.open_thickness, self.open_radius(), self.size);
        let local = |p: Vec2| self.open_local(p);
        let lifted = |outline: Vec<Vec2>, half: f32| -> Vec<Vec3> { prism_hull(&outline, -half, half).into_iter().map(&lift).collect() };
        let arc = |from: f32, to: f32, tip: Vec2| -> Vec<Vec2> {
            (0..=4).map(|k| local(Vec2::from_angle(lerp(from, to, k as f32 / 4.0)) * r)).chain([local(tip)]).collect()
        };
        part.hull(lifted(arc(0.5 * PI, 1.5 * PI, Vec2::new(-0.2 * s, 0.0)), 0.5 * t));
        part.hull(lifted(arc(0.0, 0.5 * PI, Vec2::new(0.0, 0.5 * s)), 0.5 * t));
        part.hull(lifted(arc(-0.5 * PI, 0.0, Vec2::new(0.0, -0.5 * s)), 0.5 * t));
        let outline = self.shank_outline();
        let along = |a: Vec2, b: Vec2, f: f32| a + (b - a) * f;
        for k in 0..4 {
            let (f0, f1) = (k as f32 / 4.0, (k + 1) as f32 / 4.0);
            let slice = vec![
                along(outline[0], outline[1], f0),
                along(outline[0], outline[1], f1),
                along(outline[3], outline[2], f1),
                along(outline[3], outline[2], f0),
            ];
            part.hull(lifted(slice, 0.5 * self.shank_thickness));
        }
        let c = self.ring_center();
        part.hulls(
            crate::vessel::ring_band(self.ring_radius(), self.ring_radius(), 0.6 * s, 0.0, self.ring_thickness, 8)
                .into_iter()
                .map(|h| h.into_iter().map(|p| lift(p + Vec3::new(c.x, -0.5 * self.ring_thickness, c.y))).collect()),
        );
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (surface, shank_material, head_material) = self.finish(rng);
        let mut part = Part::new("combination_wrench", format!("Combination wrench {:.0} mm, {surface}", self.size / MM));
        let lift = |p: Vec3| Vec3::new(p.x, p.y + self.rise(p.x), p.z);
        let cell = (self.size / 45.0).clamp(0.16 * MM, 0.36 * MM);
        let shape = meshed(&self.body(), cell).deform(lift);
        let body = part.material(shank_material);
        match head_material {
            Some(polish) => {
                let (ring_end, open_end) =
                    (self.ring_center().x + 1.2 * self.ring_radius(), self.open_center().x - 1.2 * self.open_radius());
                let (polished, satin) = split_by(&shape, |p| p.x < ring_end || p.x > open_end);
                let polish_slot = part.material(polish);
                part.add(polish_slot, &polished);
                part.add(body, &satin);
            }
            None => part.add(body, &shape),
        }
        let ink = part.material(stamp_ink(rng));
        part.add(ink, &self.stamps().deform(lift));
        self.add_hulls(&mut part, lift);
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn combination_wrench(rng: &mut Rng) -> Part {
    CombinationWrench::sample(rng).build(rng)
}
