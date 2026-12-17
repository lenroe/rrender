use std::f32::consts::{FRAC_PI_2, PI, TAU};
use std::sync::{Arc, OnceLock};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::{Material, Texture};

use super::connectors::{Circular, Receptacle, male_receptacle};
use super::{hex_ring, jacket, ral, shifted, slotted_head, winding};
use crate::cabling::path as route;
use crate::cabling::{CableExit, Outlet};
use crate::finish::{self, Grain};
use crate::mesh::{
    Corner, Shape, circle, circle_at, cylinder, densify, extrude_x, plate_xz, polygon_radius, radial, rect, revolve, rounded, rounded_box,
    rounded_rect, segments_for, tube,
};
use crate::metric::{self, MM};
use crate::{Joint, Part, hull};

const AXIAL: Affine3A = Affine3A::from_cols(glam::Vec3A::NEG_Y, glam::Vec3A::X, glam::Vec3A::Z, glam::Vec3A::ZERO);

fn axial(s: Shape) -> Shape {
    s.transformed(AXIAL)
}

fn axial_hull(h: hull::Hull) -> hull::Hull {
    hull::transformed(&h, AXIAL)
}

fn shaft(part: &mut Part, rng: &mut Rng, r: f32, a0: f32, a1: f32, key: bool, rotor: usize) -> usize {
    let len = a1 - a0;
    let flat = !key && rng.chance(0.5);
    let link = if rotor == 0 && (key || flat) {
        part.joint("rotor", Joint::revolute("shaft", 0, 0, Vec3::X, Vec3::ZERO, -PI..PI).held())
    } else {
        rotor
    };
    let steel = part.material_on(link, finish::ground_steel(rng, Grain::U));
    let profile = densify(
        &rounded(
            &[Vec2::new(0.0, a0), Vec2::new(r, a0), Vec2::new(r, a1), Vec2::new(0.0, a1)],
            &[Corner::Sharp, Corner::Sharp, Corner::Chamfer(0.1 * r)],
            false,
        ),
        0.25 * len,
        false,
    );
    let flat_from = a0 + 0.25 * len;
    let s = radial(profile.len(), segments_for(r).max(32), false, |theta, i| {
        let q = profile[i];
        let c = (theta - FRAC_PI_2).cos();
        let x = if flat && q.y > flat_from && c > 0.0 { q.x.min(0.82 * r / c) } else { q.x };
        Vec2::new(x, q.y)
    });
    part.add(steel, &axial(s));
    part.hull_on(link, axial_hull(hull::cylinder(r, a0, a1)));
    if key {
        let kw = (0.5 * r).max(2.0 * MM);
        let kh = 0.9 * kw;
        let kl = (0.75 * len).min(len - 3.0 * MM);
        let key_m = part.material_on(link, finish::machined_steel(rng, Grain::V));
        let c = a0 + 0.5 * len + 0.08 * len;
        part.add(
            key_m,
            &rounded_box(Vec3::new(c - 0.5 * kl, r - 0.6 * kh, -0.5 * kw), Vec3::new(c + 0.5 * kl, r + 0.4 * kh, 0.5 * kw), 0.45 * kw),
        );
    }
    link
}

fn rating_plate() -> Arc<Texture> {
    static PLATE: OnceLock<Arc<Texture>> = OnceLock::new();
    PLATE
        .get_or_init(|| {
            let (w, h) = (256u32, 128u32);
            let mut data = vec![0u8; (w * h * 4) as usize];
            let hash = |x: u32, y: u32| (x.wrapping_mul(0x9e37_79b9) ^ y.wrapping_mul(0x85eb_ca6b)).wrapping_mul(0xc2b2_ae35) >> 24;
            for y in 0..h {
                for x in 0..w {
                    let border = x < 4 || y < 4 || x >= w - 4 || y >= h - 4;
                    let logo = (10..70).contains(&x) && (10..34).contains(&y);
                    let row = (y as i32 - 42) / 11;
                    let in_line = y >= 42 && (y - 42) % 11 < 6 && row < 7;
                    let word = (x / 18, row as u32);
                    let ink_word = hash(word.0, word.1) > 70 && (x % 18) < 6 + hash(word.0 + 7, word.1) % 11;
                    let header = (80..240).contains(&x) && (14..28).contains(&y) && (x / 13) % 3 != 2;
                    let grid = (40..120).contains(&y) && (x == 128 || (y - 40) % 22 == 0) && x > 8 && x < 248;
                    let ink = border || logo || header || (in_line && ink_word && x > 8 && x < 248) || grid;
                    let c: [u8; 3] = if ink { [40, 42, 46] } else { [212, 214, 210] };
                    let i = ((y * w + x) * 4) as usize;
                    data[i..i + 4].copy_from_slice(&[c[0], c[1], c[2], 255]);
                }
            }
            Arc::new(Texture::from_rgba8(w, h, data).expect("rating plate"))
        })
        .clone()
}

fn plate(part: &mut Part, rng: &mut Rng, w: f32, h: f32, at: Affine3A) {
    let texture = rating_plate();
    let id = part.texture(texture);
    let m = Material { metallic: 0.6, ..Material::plastic(Vec3::splat(rng.range(&(0.85..1.0))), rng.range(&(0.3..0.45))) }
        .base_texture(id)
        .uv_scale(Vec2::new(1.0 / w, -1.0 / h));
    let slot = part.material(m);
    part.add(slot, &crate::mesh::prism(&rect(Vec2::ZERO, Vec2::new(w, h)), &[], 0.0, 0.4 * MM, 0.1 * MM).transformed(at));
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct IecFrame {
    pub size: u32,
    pub shaft_d: f32,
    pub shaft_e: f32,
    pub fins: f32,
    pub length: f32,
    pub a: f32,
    pub b: f32,
    pub b5: f32,
    pub b14: f32,
}

#[allow(clippy::too_many_arguments)]
const fn frame(size: u32, shaft_d: f32, shaft_e: f32, fins: f32, length: f32, a: f32, b: f32, b5: f32, b14: f32) -> IecFrame {
    IecFrame { size, shaft_d, shaft_e, fins, length, a, b, b5, b14 }
}

impl IecFrame {
    pub fn of(size: u32) -> &'static Self {
        IEC_FRAMES.iter().find(|f| f.size == size).unwrap_or_else(|| panic!("IEC frame {size}: 56 to 112"))
    }

    pub fn shaft_diameter(&self) -> f32 {
        self.shaft_d * MM
    }
}

pub const IEC_FRAMES: [IecFrame; 7] = [
    frame(56, 9.0, 20.0, 108.0, 120.0, 90.0, 71.0, 120.0, 80.0),
    frame(63, 11.0, 23.0, 122.0, 135.0, 100.0, 80.0, 140.0, 90.0),
    frame(71, 14.0, 30.0, 140.0, 155.0, 112.0, 90.0, 160.0, 105.0),
    frame(80, 19.0, 40.0, 158.0, 180.0, 125.0, 100.0, 200.0, 120.0),
    frame(90, 24.0, 50.0, 178.0, 210.0, 140.0, 125.0, 200.0, 140.0),
    frame(100, 28.0, 60.0, 198.0, 240.0, 160.0, 140.0, 250.0, 160.0),
    frame(112, 28.0, 60.0, 222.0, 250.0, 190.0, 140.0, 250.0, 160.0),
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IecMounting {
    B3,
    B5,
    B14,
    B35,
    B34,
}

impl IecMounting {
    pub fn name(self) -> &'static str {
        match self {
            IecMounting::B3 => "B3",
            IecMounting::B5 => "B5",
            IecMounting::B14 => "B14",
            IecMounting::B35 => "B35",
            IecMounting::B34 => "B34",
        }
    }

    pub fn feet(self) -> bool {
        matches!(self, IecMounting::B3 | IecMounting::B35 | IecMounting::B34)
    }

    pub fn b5(self) -> bool {
        matches!(self, IecMounting::B5 | IecMounting::B35)
    }

    pub fn flange(self) -> bool {
        self != IecMounting::B3
    }
}

#[derive(Clone, Copy, Debug)]
pub struct IecMotor {
    pub frame: &'static IecFrame,
    pub mounting: IecMounting,
    pub poles: u32,
    pub bare: bool,
    pub color: Vec3,
    pub scale: f32,
    pub length: f32,
    pub terminal_box: f32,
    pub box_size: Vec2,
}

impl IecMotor {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::with_frame(&IEC_FRAMES[[0, 0, 1, 1, 1, 2, 2, 2, 3, 3, 4, 5, 6][rng.below(13)]], rng)
    }

    pub fn frame(size: u32, rng: &mut Rng) -> Self {
        Self::with_frame(IecFrame::of(size), rng)
    }

    fn with_frame(frame: &'static IecFrame, rng: &mut Rng) -> Self {
        use IecMounting::*;
        let mounting = *rng.choose(&[B3, B3, B3, B5, B14, B35, B34]);
        let poles = *rng.choose(&[2, 4, 4, 6]);
        let bare = rng.chance(0.25);
        let color = finish::machine_color(rng);
        let scale = rng.range(&(0.97..1.03));
        let length = frame.length * MM * scale * rng.range(&(0.95..1.15));
        let terminal_box = rng.range(&(0.5..0.65));
        let box_size = Vec2::new(rng.range(&(0.85..1.0)), rng.range(&(0.85..1.0)));
        Self { frame, mounting, poles, bare, color, scale, length, terminal_box, box_size }
    }

    fn fin_radius(&self) -> f32 {
        (0.5 * self.frame.fins * MM * self.scale).min(self.shaft_height() - 3.0 * MM)
    }

    fn terminal_box(&self) -> (Vec3, Vec3) {
        let fin_r = self.fin_radius();
        let fin_h = (0.08 * fin_r * 2.0).clamp(7.0 * MM, 14.0 * MM);
        let (l, w, h) = (0.96 * fin_r * self.box_size.x, fin_r * self.box_size.y, (0.44 * fin_r).max(25.0 * MM));
        let x = self.length * self.terminal_box;
        (Vec3::new(x - 0.5 * l, fin_r - fin_h - 4.0 * MM, -0.5 * w), Vec3::new(x + 0.5 * l, fin_r + h - 3.0 * MM, 0.5 * w))
    }

    fn gland_frame(&self) -> Affine3A {
        let (lo, hi) = self.terminal_box();
        Affine3A::from_translation(Vec3::new(0.5 * (lo.x + hi.x), 0.5 * (self.fin_radius() + hi.y), hi.z - 0.5 * MM))
            * Affine3A::from_rotation_x(FRAC_PI_2)
    }

    pub fn cable_exit(&self, diameter: f32) -> CableExit {
        let at = Affine3A::from_translation(Vec3::new(-self.drive_end(), 0.0, 0.0)) * self.gland_frame();
        CableExit::new(at.transform_point3(Vec3::Y * GLAND_DOME), at.transform_vector3(Vec3::Y), diameter)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mut part = iec(self, rng);
        part.translate(Vec3::new(-self.drive_end(), 0.0, 0.0));
        part
    }

    fn drive_end(&self) -> f32 {
        self.length + 21.0 * MM
    }

    pub fn shaft_diameter(&self) -> f32 {
        self.frame.shaft_diameter()
    }

    pub fn shaft_length(&self) -> f32 {
        self.frame.shaft_e * MM
    }

    pub fn shaft_height(&self) -> f32 {
        self.frame.size as f32 * MM
    }

    pub fn foot_holes(&self) -> Vec<Vec3> {
        if !self.mounting.feet() {
            return Vec::new();
        }
        let mid = 0.54 * self.length - self.drive_end();
        let (a2, b2) = (0.5 * self.frame.a * MM, 0.5 * self.frame.b * MM);
        [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
            .map(|(sx, sz)| Vec3::new(mid + sx * b2, -self.shaft_height(), sz * a2))
            .to_vec()
    }

    fn flange_dims(&self) -> Option<(f32, f32, f32, f32, bool)> {
        if !self.mounting.flange() {
            return None;
        }
        let b5 = self.mounting.b5();
        let pr = 0.5 * if b5 { self.frame.b5 } else { self.frame.b14 } * MM;
        let t = if b5 { (0.06 * 2.0 * pr).clamp(8.0 * MM, 13.0 * MM) } else { 9.0 * MM };
        let (pcd, spigot) = if b5 { (0.82 * pr, 0.65 * pr) } else { (0.8 * pr, 0.7 * pr) };
        Some((pr, t, pcd, spigot, b5))
    }

    pub fn flange_thickness(&self) -> Option<f32> {
        self.flange_dims().map(|d| d.1)
    }

    pub fn foot_pads(&self) -> Option<(f32, f32)> {
        if !self.mounting.feet() {
            return None;
        }
        let h = self.shaft_height();
        let pad_w = (0.22 * self.frame.a * MM).max(16.0 * MM);
        Some(((0.12 * h).max(7.0 * MM), 0.32 * pad_w))
    }

    pub fn flange(&self) -> Option<(f32, f32, [Vec3; 4])> {
        let (_, t, pcd, spigot, _) = self.flange_dims()?;
        let x = self.length + 2.0 * MM + t - self.drive_end();
        let holes = [0, 1, 2, 3].map(|k| {
            let c = Vec2::from_angle(PI / 4.0 + k as f32 * FRAC_PI_2) * pcd;
            Vec3::new(x, -c.x, c.y)
        });
        Some((x, 2.0 * spigot, holes))
    }
}

const GLAND_DOME: f32 = 14.0 * MM;

pub fn iec_motor(rng: &mut Rng) -> Part {
    let s = IecMotor::sample(rng);
    let mut part = s.build(rng);
    let section = if s.frame.size >= 90 { 2.5 } else { 1.5 };
    let cable = crate::cabling::Cable::multicore(4, section, rng);
    let cores = crate::cabling::power_cores(4, section);
    part.outlet(Outlet::new(s.cable_exit(cable.diameter), cable).length(0.3..1.5).carried(0.3).cores(cores));
    part
}

fn iec(s: &IecMotor, rng: &mut Rng) -> Part {
    let IecFrame { size: frame, shaft_d: d, shaft_e: e, a: a_feet, b: b_feet, .. } = *s.frame;
    let (mounting, poles, bare, color) = (s.mounting.name(), s.poles, s.bare, s.color);
    let kw = match frame {
        56 => 0.09,
        63 => 0.18,
        71 => 0.37,
        80 => 0.75,
        90 => 1.5,
        100 => 2.2,
        _ => 4.0,
    } * if poles == 2 { 1.5 } else { 1.0 };
    let mut part = Part::new(
        "iec_motor",
        format!("Three-phase motor IEC {frame} {mounting}, {kw:.2} kW {poles}-pole{}", if bare { ", cast aluminium" } else { "" }),
    );
    let paint = |rng: &mut Rng| if bare { finish::cast_aluminium(rng) } else { finish::paint(rng, color) };
    let housing = part.material(paint(rng));
    let shields = part.material(paint(rng));
    let mm = MM;
    let (h, d, e, body_l) = (frame as f32 * mm, 0.5 * d * mm, e * mm, s.length);
    let fin_r = s.fin_radius();
    let fin_h = (0.08 * fin_r * 2.0).clamp(7.0 * mm, 14.0 * mm);
    let core = fin_r - fin_h;
    let fins = ((TAU * fin_r) / (rng.range(&(10.0..13.0)) * mm)).round() as u32;
    let fin_w = rng.range(&(0.25..0.35));
    let profile = densify(&[Vec2::new(core, 0.0), Vec2::new(core, body_l)], 0.05 * body_l, false);
    let runout = 0.06 * body_l;
    let housing_shape = radial(profile.len(), fins * 8, false, |theta, i| {
        let q = profile[i];
        let f = (theta * fins as f32 / TAU).fract();
        let fin = ((0.5 * fin_w - (f - 0.5).abs()) / 0.04).clamp(0.0, 1.0);
        let end = ((q.y.min(body_l - q.y)) / runout).clamp(0.0, 1.0);
        Vec2::new(q.x + fin_h * fin * (0.3 + 0.7 * end), q.y)
    });
    part.add(housing, &axial(housing_shape));
    part.hull(axial_hull(hull::cylinder(fin_r, 0.0, body_l)));
    let hub_r = (2.2 * d).max(0.32 * core);
    let shield = |a: f32, dir: f32| {
        let pts = [
            Vec2::new(0.0, a),
            Vec2::new(core + 0.3 * fin_h, a),
            Vec2::new(core + 0.3 * fin_h, a + dir * 6.0 * mm),
            Vec2::new(0.75 * core, a + dir * 12.0 * mm),
            Vec2::new(hub_r, a + dir * 15.0 * mm),
            Vec2::new(hub_r, a + dir * 22.0 * mm),
            Vec2::new(0.0, a + dir * 22.0 * mm),
        ];
        let pts: Vec<Vec2> = if dir > 0.0 { pts.to_vec() } else { pts.iter().rev().copied().collect() };
        let mut corners = vec![Corner::Fillet(2.0 * mm); pts.len()];
        corners[0] = Corner::Sharp;
        revolve(&rounded(&pts, &corners, false), segments_for(fin_r))
    };
    part.add(shields, &axial(shield(body_l - 1.0 * mm, 1.0)));
    let de = body_l + 21.0 * mm;
    part.hull(axial_hull(hull::cylinder(core + 0.3 * fin_h, body_l, body_l + 6.0 * mm)));
    part.hull(axial_hull(hull::frustum(0.75 * core, body_l + 6.0 * mm, hub_r, de)));
    let bolt_m = part.material(finish::zinc_plated(rng));
    for k in 0..4 {
        let a = PI / 4.0 + k as f32 * FRAC_PI_2;
        let at = Affine3A::from_translation(Vec3::new(0.82 * core * a.cos(), body_l + 6.5 * mm, -0.82 * core * a.sin()));
        part.add(bolt_m, &axial(hex_ring(if frame < 80 { 7.0 } else { 10.0 } * mm, 0.0, 3.5 * mm, 0.0, a).transformed(at)));
    }
    if let Some((pr, t, pcd, spigot, b5)) = s.flange_dims() {
        let a0 = body_l + 2.0 * mm;
        let holes: Vec<Vec<Vec2>> = if b5 {
            (0..4).map(|k| circle_at(Vec2::from_angle(PI / 4.0 + k as f32 * FRAC_PI_2) * pcd, 0.06 * pr, 16)).collect()
        } else {
            Vec::new()
        };
        let disc = plate_xz(&circle(pr, segments_for(pr)), &holes, a0, a0 + t, 1.0 * mm);
        part.add(shields, &axial(disc));
        part.add(shields, &axial(cylinder(spigot, a0 + t - 0.5 * mm, a0 + t + 3.5 * mm, 0.5 * mm, segments_for(spigot))));
        if !b5 {
            let hole_m = part.material(Material::plastic(Vec3::splat(0.02), 0.8));
            for k in 0..4 {
                let c = Vec2::from_angle(PI / 4.0 + k as f32 * FRAC_PI_2) * pcd;
                part.add(
                    hole_m,
                    &axial(cylinder(0.035 * pr, 0.0, 0.3 * mm, 0.0, 16).transformed(Affine3A::from_translation(Vec3::new(
                        c.x,
                        a0 + t - 0.25 * mm,
                        c.y,
                    )))),
                );
            }
        }
        part.hull(axial_hull(hull::cylinder(pr, a0, a0 + t)));
    }
    shaft(&mut part, rng, d, de - 2.0 * mm, de + e, true, 0);
    let cowl_l = rng.range(&(0.2..0.28)) * body_l + 10.0 * mm;
    let cowl_r = fin_r + 1.0 * mm;
    let cowl_m = part.material(paint(rng));
    let face = -cowl_l;
    part.add(cowl_m, &axial(tube(cowl_r - 1.2 * mm, cowl_r, face + 0.5 * mm, 12.0 * mm, 0.4 * mm, segments_for(cowl_r))));
    let rings = [(0.3, 10), (0.5, 16), (0.7, 22), (0.88, 28)];
    let mut slots = Vec::new();
    for (f, n) in rings {
        let rr = f * cowl_r;
        let len = 0.11 * cowl_r;
        for k in 0..n {
            let a = TAU * (k as f32 + 0.5 * f) / n as f32;
            let w = (0.55 * TAU * rr / n as f32).min(0.035 * cowl_r);
            let slot: Vec<Vec2> = rounded_rect(Vec2::new(len, w), 0.45 * w)
                .into_iter()
                .map(|q| Vec2::from_angle(a).rotate(q) + Vec2::from_angle(a) * rr)
                .collect();
            slots.push(slot);
        }
    }
    let grille = plate_xz(&circle(cowl_r, segments_for(cowl_r)), &slots, face, face + 1.2 * mm, 0.4 * mm);
    part.add(cowl_m, &axial(grille));
    let fan = part.material(finish::molded_batch(rng, Vec3::splat(0.04)));
    part.add(fan, &axial(cylinder(cowl_r - 2.0 * mm, face + 6.0 * mm, face + 8.0 * mm, 0.0, segments_for(cowl_r))));
    part.add(shields, &axial(shield(0.0, -1.0).transformed(Affine3A::from_translation(Vec3::new(0.0, 1.0 * mm, 0.0)))));
    part.hull(axial_hull(hull::cylinder(cowl_r, face, 0.0)));
    let (tb_min, tb_max) = s.terminal_box();
    let (tb_a, tb_l, tb_w) = (0.5 * (tb_min.x + tb_max.x), tb_max.x - tb_min.x, tb_max.z - tb_min.z);
    part.add(housing, &rounded_box(tb_min, tb_max, 3.0 * mm));
    let lid = rounded_box(
        Vec3::new(tb_min.x - 1.0 * mm, tb_max.y - 1.0 * mm, tb_min.z - 1.0 * mm),
        Vec3::new(tb_max.x + 1.0 * mm, tb_max.y + 3.0 * mm, tb_max.z + 1.0 * mm),
        3.0 * mm,
    );
    part.add(shields, &lid);
    for (sx, sz) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
        let at = Vec3::new(tb_a + sx * (0.5 * tb_l - 5.0 * mm), tb_max.y + 2.8 * mm, sz * (0.5 * tb_w - 5.0 * mm));
        part.add(bolt_m, &slotted_head(2.8 * mm, 1.6 * mm, true).transformed(Affine3A::from_translation(at)));
    }
    part.hull(hull::cuboid(
        Vec3::new(tb_min.x - 1.0 * mm, fin_r - 2.0 * mm, tb_min.z - 1.0 * mm),
        Vec3::new(tb_max.x + 1.0 * mm, tb_max.y + 3.0 * mm, tb_max.z + 1.0 * mm),
    ));
    let gland_color = if rng.chance(0.6) { ral::BLACK } else { ral::LIGHT_GRAY };
    let gland_m = part.material(finish::molded_batch(rng, gland_color));
    let gland_sw = if frame < 80 { 19.0 } else { 24.0 } * mm;
    let gland_at = s.gland_frame();
    part.add(gland_m, &hex_ring(gland_sw, 0.0, 4.0 * mm, 0.0, 0.0).transformed(gland_at));
    part.add(
        gland_m,
        &revolve(
            &rounded(
                &[
                    Vec2::new(0.0, 3.9 * mm),
                    Vec2::new(0.46 * gland_sw, 3.9 * mm),
                    Vec2::new(0.3 * gland_sw, GLAND_DOME),
                    Vec2::new(0.0, GLAND_DOME),
                ],
                &[Corner::Sharp, Corner::Fillet(3.0 * mm), Corner::Fillet(2.0 * mm)],
                false,
            ),
            40,
        )
        .transformed(gland_at),
    );
    part.hull(hull::transformed(&hull::cylinder(0.55 * gland_sw, 0.0, GLAND_DOME), gland_at));
    let (pw, ph) = (0.7 * tb_l, (0.55 * (tb_max.y - fin_r)).max(18.0 * mm));
    plate(
        &mut part,
        rng,
        pw,
        ph,
        Affine3A::from_translation(Vec3::new(tb_a + 0.5 * pw, fin_r + 2.0 * mm, tb_min.z + 0.1 * mm)) * Affine3A::from_rotation_y(PI),
    );
    if s.mounting.feet() {
        let (a2, b2) = (0.5 * a_feet * mm, 0.5 * b_feet * mm);
        let pad_w = (0.22 * a_feet * mm).max(16.0 * mm);
        let pad_t = (0.12 * h).max(7.0 * mm);
        let pad_l = 2.0 * b2 + 2.6 * pad_w;
        let mid = 0.54 * body_l;
        for side in [-1.0f32, 1.0] {
            let zc = side * (a2 + 0.15 * pad_w);
            let holes: Vec<Vec<Vec2>> = [-b2, b2]
                .iter()
                .map(|&a| shifted(&rounded_rect(Vec2::new(0.45 * pad_w, 0.32 * pad_w), 0.16 * pad_w), Vec2::new(mid + a, side * a2)))
                .collect();
            let pad = rounded_rect(Vec2::new(pad_l, pad_w), 3.0 * mm);
            part.add(housing, &plate_xz(&shifted(&pad, Vec2::new(mid, zc)), &holes, -h, -h + pad_t, 1.0 * mm));
            let z_web = side * (a2 - 0.3 * pad_w);
            let top = -(core * core - (a2 - 0.3 * pad_w).powi(2)).max(0.0).sqrt() + 4.0 * mm;
            let (z0, z1) = (z_web.min(z_web + side * 0.5 * pad_w), z_web.max(z_web + side * 0.5 * pad_w));
            part.add(
                housing,
                &rounded_box(Vec3::new(mid - 0.42 * pad_l, -h + pad_t - 1.0 * mm, z0), Vec3::new(mid + 0.42 * pad_l, top, z1), 2.0 * mm),
            );
            part.hull(hull::cuboid(
                Vec3::new(mid - 0.5 * pad_l, -h, zc - 0.5 * pad_w),
                Vec3::new(mid + 0.5 * pad_l, -h + pad_t, zc + 0.5 * pad_w),
            ));
            part.hull(hull::cuboid(Vec3::new(mid - 0.42 * pad_l, -h + pad_t, z0), Vec3::new(mid + 0.42 * pad_l, top, z1)));
        }
    }
    if frame >= 100 {
        let eye = crate::mesh::torus(10.0 * mm, 3.5 * mm, 32, 12).transformed(
            Affine3A::from_translation(Vec3::new(0.5 * body_l, fin_r + 14.0 * mm, 0.0)) * Affine3A::from_rotation_x(FRAC_PI_2),
        );
        let eye_m = part.material(finish::zinc_plated(rng));
        part.add(eye_m, &eye);
        part.add(
            eye_m,
            &cylinder(6.0 * mm, fin_r - 2.0 * mm, fin_r + 4.0 * mm, 1.0 * mm, 24).transformed(Affine3A::from_translation(Vec3::new(
                0.5 * body_l,
                0.0,
                0.0,
            ))),
        );
    }
    part
}

#[derive(Clone, Copy, Debug)]
pub struct ServoMotor {
    pub flange: u32,
    pub brake: bool,
    pub key: bool,
    pub round: bool,
    pub color: Vec3,
    pub length: f32,
    pub body: f32,
    pub encoder: f32,
    pub connectors: u32,
    pub sideways: bool,
}

impl ServoMotor {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::flange(*rng.choose(&[40, 60, 60, 80, 80, 100, 130]), rng)
    }

    pub fn flange(flange: u32, rng: &mut Rng) -> Self {
        assert!([40, 60, 80, 100, 130].contains(&flange), "servo flange {flange} mm: 40, 60, 80, 100 or 130");
        let brake = rng.chance(0.3);
        let key = rng.chance(0.5);
        let round = rng.chance(0.3);
        let color = *rng.choose(&[ral::BLACK, ral::BLACK, ral::ANTHRACITE, Vec3::new(0.02, 0.1, 0.32), ral::LIGHT_GRAY, ral::WHITE]);
        let f = flange as f32 * MM;
        let length = f * rng.range(&(1.2..2.2)) + if brake { 0.3 * f } else { 0.0 };
        let body = f * rng.range(&(0.86..0.95));
        let encoder = rng.range(&(0.25..0.4)) * f + 10.0 * MM;
        let connectors = if flange <= 40 { 1 } else { rng.count(&(1..3)) };
        Self { flange, brake, key, round, color, length, body, encoder, connectors, sideways: rng.chance(0.3) }
    }

    fn flange_t(&self) -> f32 {
        (0.12 * self.flange as f32 * MM).clamp(6.0 * MM, 14.0 * MM)
    }

    pub fn connector_size(&self) -> Circular {
        if self.flange <= 60 { Circular::M12 } else { Circular::M23 }
    }

    pub fn receptacles(&self) -> Vec<Receptacle> {
        let size = self.connector_size();
        let r = 0.5 * size.thread().0 + 3.0 * MM;
        let top = 0.5 * self.body;
        let back = Affine3A::from_translation(Vec3::new(-self.length - self.flange_t(), 0.0, 0.0));
        (0..self.connectors)
            .map(|k| {
                let x = self.encoder + 0.5 * r + 2.0 * MM + k as f32 * (2.0 * r + 4.0 * MM);
                let elbow = Affine3A::from_translation(Vec3::new(x, top + 1.6 * r, 0.0)) * self.facing(k);
                let foot = elbow * Affine3A::from_translation(Vec3::new(0.0, r + 2.0 * MM, 0.0));
                Receptacle { size, plug: back * foot * Affine3A::from_rotation_x(PI) }
            })
            .collect()
    }

    fn facing(&self, k: u32) -> Affine3A {
        if k == 1 {
            Affine3A::from_rotation_z(-FRAC_PI_2)
        } else if self.sideways {
            Affine3A::from_rotation_x(-FRAC_PI_2)
        } else {
            Affine3A::from_rotation_z(FRAC_PI_2)
        }
    }

    pub fn shaft_diameter(&self) -> f32 {
        MM * match self.flange {
            40 => 8.0,
            60 => 14.0,
            80 => 19.0,
            100 => 22.0,
            _ => 24.0,
        }
    }

    pub fn shaft_length(&self) -> f32 {
        3.0 * MM + (2.2 * self.shaft_diameter()).max(20.0 * MM)
    }

    pub fn pilot_diameter(&self) -> f32 {
        self.flange as f32 * MM * if self.flange < 70 { 0.5 } else { 0.7 }
    }

    pub fn holes(&self) -> [Vec3; 4] {
        let c = 0.41 * self.flange as f32 * MM;
        [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].map(|(y, z)| Vec3::new(0.0, y * c, z * c))
    }

    pub fn hole_diameter(&self) -> f32 {
        2.0 * (0.055 * self.flange as f32 * MM).max(2.25 * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mut part = servo(self, rng);
        part.translate(Vec3::new(-self.length - self.flange_t(), 0.0, 0.0));
        part
    }
}

pub fn servo_motor(rng: &mut Rng) -> Part {
    ServoMotor::sample(rng).build(rng)
}

fn servo(s: &ServoMotor, rng: &mut Rng) -> Part {
    let ServoMotor { brake, key, round, color, .. } = *s;
    let flange = s.flange as f32;
    let watts = match s.flange {
        40 => 100,
        60 => 400,
        80 => 750,
        100 => 1000,
        _ => 2000,
    };
    let mut part = Part::new(
        "servo_motor",
        format!(
            "AC servo motor {watts} W, flange {flange} mm, {} shaft{}",
            if key { "keyed" } else { "smooth" },
            if brake { ", holding brake" } else { "" }
        ),
    );
    let paint = part.material(finish::paint(rng, color));
    let cap_m = part.material(if rng.chance(0.5) { finish::paint(rng, color * 0.7) } else { finish::blasted_aluminium(rng) });
    let mm = MM;
    let f = flange * mm;
    let half = 0.5 * f;
    let body_s = s.body;
    let body_l = s.length;
    let flange_t = s.flange_t();
    let chamfer = 0.12 * f;
    let corners = [Vec2::new(-half, -half), Vec2::new(half, -half), Vec2::new(half, half), Vec2::new(-half, half)];
    let outline = rounded(&corners, &[Corner::Chamfer(chamfer); 4], true);
    let hole_r = 0.5 * s.hole_diameter();
    let holes: Vec<Vec<Vec2>> = s.holes().iter().map(|c| circle_at(Vec2::new(-c.y, c.z), hole_r, 20)).collect();
    let a0 = body_l;
    part.add(paint, &axial(plate_xz(&outline, &holes, a0, a0 + flange_t, 0.8 * mm)));
    part.hull(axial_hull(crate::hull::prism(&outline, a0, a0 + flange_t).iter().map(|p| Vec3::new(p.x, p.z, p.y)).collect()));
    let pilot = 0.5 * s.pilot_diameter();
    let shaft_r = 0.5 * s.shaft_diameter();
    part.add(cap_m, &axial(cylinder(pilot, a0 + flange_t - 0.5 * mm, a0 + flange_t + 3.0 * mm, 0.5 * mm, segments_for(pilot))));
    shaft(&mut part, rng, shaft_r, a0 + flange_t, a0 + flange_t + s.shaft_length(), key, 0);
    let r_edge = if round { 0.5 * body_s } else { rng.range(&(0.08..0.18)) * body_s };
    let section = rounded_rect(Vec2::splat(body_s), r_edge.min(0.499 * body_s));
    let enc_l = s.encoder;
    part.add(paint, &extrude_x(&section, &[], enc_l, a0 + 0.5 * mm, 1.5 * mm));
    let enc_s = body_s * rng.range(&(0.85..0.98));
    part.add(cap_m, &extrude_x(&rounded_rect(Vec2::splat(enc_s), (r_edge * 1.2).min(0.499 * enc_s)), &[], 0.0, enc_l + 0.5 * mm, 2.5 * mm));
    part.hull(hull::cuboid(Vec3::new(0.0, -0.5 * body_s, -0.5 * body_s), Vec3::new(a0, 0.5 * body_s, 0.5 * body_s)));
    let top = 0.5 * body_s;
    let n = s.connectors;
    let size = s.connector_size();
    let finishes = [
        finish::molded_batch(rng, Vec3::splat(0.04)),
        finish::nickel(rng),
        finish::molded_batch(rng, ral::BLACK),
        Material::metal(finish::f0::GOLD, 0.25),
    ];
    for k in 0..n {
        let (d, _) = size.thread();
        let r = 0.5 * d + 3.0 * mm;
        let x = enc_l + 0.5 * r + 2.0 * mm + k as f32 * (2.0 * r + 4.0 * mm);
        let stem_h = 0.6 * r;
        let swivel = Joint::revolute(format!("swivel_{k}"), 0, 0, Vec3::Y, Vec3::new(x, 0.0, 0.0), -FRAC_PI_2..FRAC_PI_2).held();
        let link = part.joint(format!("connector_{k}"), swivel);
        let [housing, sleeve_m, insert, gold] = finishes.clone().map(|m| part.material_on(link, m));
        part.add(
            housing,
            &cylinder(r, top - 1.0 * mm, top + stem_h, 1.0 * mm, 40).transformed(Affine3A::from_translation(Vec3::new(x, 0.0, 0.0))),
        );
        let elbow_y = top + stem_h + r;
        part.add(housing, &rounded_box(Vec3::new(x - r, top + stem_h - 0.5 * mm, -r), Vec3::new(x + r, elbow_y + r, r), 0.9 * r));
        let toward = s.facing(k);
        let at =
            Affine3A::from_translation(Vec3::new(x, elbow_y, 0.0)) * toward * Affine3A::from_translation(Vec3::new(0.0, r - 1.0 * mm, 0.0));
        let ([sleeve, carrier, pins], len) = male_receptacle(size, rng);
        part.add(housing, &cylinder(0.5 * d + 1.5 * mm, -0.5 * mm, 3.0 * mm, 0.5 * mm, 40).transformed(at));
        let at = at * Affine3A::from_translation(Vec3::new(0.0, 3.0 * mm, 0.0));
        part.add(sleeve_m, &sleeve.transformed(at));
        part.add(insert, &carrier.transformed(at));
        part.add(gold, &pins.transformed(at));
        part.hull_on(link, hull::cuboid(Vec3::new(x - r, top, -r), Vec3::new(x + r, elbow_y + r, r)));
        part.hull_on(link, hull::transformed(&hull::cylinder(0.5 * d + 1.5 * mm, -3.0 * mm, len + 3.0 * mm), at));
    }
    let pw = (0.6 * (a0 - enc_l)).min(70.0 * mm);
    plate(
        &mut part,
        rng,
        pw,
        0.4 * body_s,
        Affine3A::from_translation(Vec3::new(enc_l + 0.5 * (a0 - enc_l - pw), -0.3 * body_s, 0.5 * body_s - 0.1 * mm)),
    );
    part
}

fn chamfered_square(half: f32, diag: f32, theta: f32) -> f32 {
    polygon_radius(4, half, PI / 4.0, theta).min(polygon_radius(4, diag, 0.0, theta))
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NemaFrame {
    pub size: u32,
    pub width: f32,
    pub pilot: f32,
    pub spacing: f32,
    pub thread: f32,
    pub shaft_d: f32,
    pub shaft_l: f32,
    pub lengths: &'static [f32],
}

pub const NEMA_FRAMES: [NemaFrame; 5] = [
    NemaFrame {
        size: 17,
        width: 42.3,
        pilot: 22.0,
        spacing: 31.0,
        thread: 3.0,
        shaft_d: 5.0,
        shaft_l: 24.0,
        lengths: &[34.0, 40.0, 48.0, 60.0],
    },
    NemaFrame {
        size: 23,
        width: 56.4,
        pilot: 38.1,
        spacing: 47.1,
        thread: 5.0,
        shaft_d: 6.35,
        shaft_l: 21.0,
        lengths: &[41.0, 56.0, 76.0, 100.0],
    },
    NemaFrame {
        size: 34,
        width: 86.0,
        pilot: 73.0,
        spacing: 69.6,
        thread: 5.5,
        shaft_d: 14.0,
        shaft_l: 32.0,
        lengths: &[65.0, 80.0, 118.0],
    },
    NemaFrame { size: 11, width: 28.2, pilot: 22.0, spacing: 23.0, thread: 2.5, shaft_d: 5.0, shaft_l: 20.0, lengths: &[32.0, 45.0, 51.0] },
    NemaFrame {
        size: 14,
        width: 35.2,
        pilot: 22.0,
        spacing: 26.0,
        thread: 3.0,
        shaft_d: 5.0,
        shaft_l: 24.0,
        lengths: &[28.0, 34.0, 42.0, 52.0],
    },
];

#[derive(Clone, Copy, Debug)]
pub struct Stepper {
    pub frame: &'static NemaFrame,
    pub length: f32,
    pub shaft_d: f32,
    pub connector: bool,
    pub dual: bool,
    pub black: bool,
}

impl Stepper {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::nema([17, 17, 17, 17, 17, 23, 23, 23, 34, 34][rng.below(10)], rng)
    }

    pub fn nema(size: u32, rng: &mut Rng) -> Self {
        let frame = NEMA_FRAMES.iter().find(|f| f.size == size).unwrap_or_else(|| panic!("NEMA {size}: 11, 14, 17, 23 or 34"));
        let length = *rng.choose(frame.lengths) * MM;
        let shaft_d = if size == 23 && rng.chance(0.5) { 8.0 } else { frame.shaft_d } * MM;
        let connector = size == 17 && rng.chance(0.45);
        let dual = rng.chance(0.15);
        let black = rng.chance(0.4);
        Self { frame, length, shaft_d, connector, dual, black }
    }

    pub fn width(&self) -> f32 {
        self.frame.width * MM
    }

    pub fn pilot_diameter(&self) -> f32 {
        self.frame.pilot * MM
    }

    pub fn holes(&self) -> [Vec3; 4] {
        let c = 0.5 * self.frame.spacing * MM;
        [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].map(|(y, z)| Vec3::new(0.0, y * c, z * c))
    }

    pub fn thread(&self) -> f32 {
        self.frame.thread * MM
    }

    pub fn shaft_length(&self) -> f32 {
        self.frame.shaft_l * MM
    }

    fn cap_t(&self) -> f32 {
        (0.17 * self.length).clamp(6.0 * MM, 14.0 * MM)
    }

    pub fn lead_colors(&self) -> [Vec3; 4] {
        [ral::BLACK, ral::GREEN * 2.0, ral::RED, ral::BLUE]
    }

    pub fn cable_exits(&self) -> Vec<CableExit> {
        if self.connector {
            return Vec::new();
        }
        let x = 0.5 * self.cap_t() - self.length;
        let y = -0.5 * self.width() - GROMMET;
        (0..4).map(|k| CableExit::new(Vec3::new(x, y, (k as f32 - 1.5) * 1.3 * MM), Vec3::NEG_Y, 1.2 * MM)).collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mut part = stepper(self, rng);
        part.translate(Vec3::new(-self.length, 0.0, 0.0));
        part
    }
}

pub fn stepper_motor(rng: &mut Rng) -> Part {
    let s = Stepper::sample(rng);
    let mut part = s.build(rng);
    leads(&mut part, &s.cable_exits(), &s.lead_colors(), 0.15..0.6);
    part
}

pub(crate) fn leads(part: &mut Part, exits: &[CableExit], colors: &[Vec3], length: std::ops::Range<f32>) {
    for (exit, &color) in exits.iter().zip(colors) {
        part.outlet(Outlet::new(*exit, crate::cabling::Cable::lead(exit.diameter, color)).length(length.clone()).carried(0.85));
    }
}

const GROMMET: f32 = 4.0 * MM;

fn stepper(s: &Stepper, rng: &mut Rng) -> Part {
    let NemaFrame { size: nema, width, pilot: pilot_d, spacing, .. } = *s.frame;
    let Stepper { connector, dual, black, .. } = *s;
    let mut part = Part::new(
        "stepper_motor",
        format!(
            "Stepper motor NEMA {nema}, {} mm, shaft Ø{}{}, {}",
            metric::mm(s.length, 2),
            metric::mm(s.shaft_d, 2),
            if dual { " dual" } else { "" },
            if connector { "6-pin connector" } else { "leads" }
        ),
    );
    let caps = part.material(if black { finish::anodized(rng, Some(Vec3::splat(0.03))) } else { finish::aluminium(rng, Grain::None) });
    let stack_m =
        part.material(if rng.chance(0.6) { finish::paint(rng, Vec3::splat(0.03)) } else { finish::machined_steel(rng, Grain::U) });
    let mm = MM;
    let half = 0.5 * width * mm;
    let diag = half * 1.414 - (if nema == 34 { 9.0 } else { 5.0 }) * mm;
    let l = s.length;
    let cap_t = s.cap_t();
    let segs = 96;
    let stack_profile: Vec<Vec2> = {
        let (a0, a1) = (cap_t - 0.2 * mm, l - cap_t + 0.2 * mm);
        let pitch = 1.5 * mm;
        let n = ((a1 - a0) / pitch) as u32;
        let mut pts = vec![Vec2::new(0.0, a0)];
        for k in 0..n {
            let a = a0 + k as f32 * pitch;
            pts.push(Vec2::new(1.0, a));
            pts.push(Vec2::new(1.0, a + pitch - 0.25 * mm));
            pts.push(Vec2::new(0.994, a + pitch - 0.12 * mm));
        }
        pts.push(Vec2::new(1.0, a1));
        pts.push(Vec2::new(0.0, a1));
        pts
    };
    let stack_diag = diag - 1.5 * mm;
    let stack = radial(stack_profile.len(), segs, false, |theta, i| {
        let q = stack_profile[i];
        Vec2::new(q.x * chamfered_square(half - 0.2 * mm, stack_diag, theta), q.y)
    });
    part.add(stack_m, &axial(stack));
    let cap = |a0: f32, a1: f32| {
        let profile = [
            Vec2::new(0.0, a0),
            Vec2::new(0.985, a0),
            Vec2::new(1.0, a0 + 0.6 * mm),
            Vec2::new(1.0, a1 - 0.6 * mm),
            Vec2::new(0.985, a1),
            Vec2::new(0.0, a1),
        ];
        radial(profile.len(), segs, false, move |theta, i| {
            let q = profile[i];
            Vec2::new(q.x * chamfered_square(half, diag, theta), q.y)
        })
    };
    part.add(caps, &axial(cap(0.0, cap_t)));
    part.add(caps, &axial(cap(l - cap_t, l)));
    let pilot_r = 0.5 * pilot_d * mm;
    part.add(caps, &axial(cylinder(pilot_r, l - 0.2 * mm, l + 2.0 * mm, 0.3 * mm, segments_for(pilot_r))));
    let corner_hull: Vec<Vec3> = (0..8)
        .flat_map(|k| {
            let a = TAU * k as f32 / 8.0 + PI / 8.0;
            let r = chamfered_square(half, diag, a) / (PI / 8.0).cos();
            [Vec3::new(r * a.cos(), 0.0, -r * a.sin()), Vec3::new(r * a.cos(), l, -r * a.sin())]
        })
        .collect();
    part.hull(axial_hull(corner_hull));
    let hole_m = part.material(Material::plastic(Vec3::splat(0.02), 0.8));
    let screw_m = part.material(finish::black_oxide(rng));
    let thread_r = 0.5 * s.thread();
    for p in s.holes() {
        let c = Vec2::new(-p.y, p.z);
        part.add(
            hole_m,
            &axial(
                cylinder(thread_r, l - 0.3 * mm, l + 0.02 * mm, 0.0, 16).transformed(Affine3A::from_translation(Vec3::new(c.x, 0.0, c.y))),
            ),
        );
        let head = cylinder(1.6 * thread_r, -2.0 * thread_r, 0.2 * mm, 0.3 * mm, 20);
        part.add(screw_m, &axial(head.transformed(Affine3A::from_translation(Vec3::new(c.x, 0.0, c.y)))));
    }
    let heads = 0.5 * spacing * mm + 1.6 * thread_r;
    part.hull(axial_hull(hull::cuboid(Vec3::new(-heads, -2.0 * thread_r, -heads), Vec3::new(heads, 0.0, heads))));
    let shaft_r = 0.5 * s.shaft_d;
    let shaft_l = s.shaft_length();
    let key = nema == 34 && rng.chance(0.5);
    let rotor = shaft(&mut part, rng, shaft_r, l, l + shaft_l, key, 0);
    if dual {
        shaft(&mut part, rng, shaft_r, -0.6 * shaft_l, 0.5 * mm, false, rotor);
    }
    if connector {
        let header = part.material(finish::molded_batch(rng, Vec3::new(0.85, 0.83, 0.75)));
        let (min, max) = (Vec3::new(0.15 * cap_t, -half - 4.5 * mm, -8.0 * mm), Vec3::new(cap_t - 0.5 * mm, -half + 1.0 * mm, 8.0 * mm));
        part.add(header, &rounded_box(min, max, 0.6 * mm));
        part.add(
            hole_m,
            &crate::mesh::cuboid(
                Vec3::new(min.x + 1.0 * mm, min.y - 0.02 * mm, -6.5 * mm),
                Vec3::new(max.x - 1.0 * mm, min.y + 0.5 * mm, 6.5 * mm),
            ),
        );
        part.hull(hull::cuboid(min, max));
    } else {
        let grommet = part.material(finish::molded_batch(rng, Vec3::splat(0.03)));
        part.add(
            grommet,
            &crate::mesh::cylinder(3.0 * mm, -2.0 * mm, GROMMET, 0.8 * mm, 20)
                .transformed(Affine3A::from_translation(Vec3::new(0.5 * cap_t, -half, 0.0)) * Affine3A::from_rotation_x(PI)),
        );
        part.hull(hull::cuboid(
            Vec3::new(0.5 * cap_t - 3.0 * mm, -half - GROMMET, -3.0 * mm),
            Vec3::new(0.5 * cap_t + 3.0 * mm, -half, 3.0 * mm),
        ));
    }
    let pw = (0.7 * (l - 2.0 * cap_t)).min(1.6 * half);
    if pw > 12.0 * mm {
        plate(&mut part, rng, pw, 0.5 * half, Affine3A::from_translation(Vec3::new(0.5 * (l - pw), -0.25 * half, half - 0.5 * mm)));
    }
    part
}

pub fn bldc_motor(rng: &mut Rng) -> Part {
    if rng.chance(0.5) {
        let s = Outrunner::sample(rng);
        let mut part = s.build(rng);
        let black = [ral::BLACK; 3];
        leads(&mut part, &s.cable_exits(), &black, 0.06..0.3);
        return part;
    }
    let s = Inrunner::sample(rng);
    let mut part = s.build(rng);
    leads(&mut part, &s.cable_exits(), &s.lead_colors(), 0.15..0.6);
    part
}

#[derive(Clone, Copy, Debug)]
pub struct Inrunner {
    pub flange: u32,
    pub length: f32,
    pub shaft_length: f32,
}

impl Inrunner {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::flange(*rng.choose(&[42, 57, 57, 60]), rng)
    }

    pub fn flange(flange: u32, rng: &mut Rng) -> Self {
        assert!([42, 57, 60].contains(&flange), "BLDC flange {flange} mm: 42, 57 or 60");
        let length = rng.range(&(0.9..2.2)) * flange as f32 * MM;
        let shaft_length = rng.range(&(18.0..25.0)) * MM;
        Self { flange, length, shaft_length }
    }

    pub fn shaft_diameter(&self) -> f32 {
        if self.flange < 50 { 5.0 * MM } else { 8.0 * MM }
    }

    pub fn pilot_diameter(&self) -> f32 {
        if self.flange < 50 { 22.0 * MM } else { 38.1 * MM }
    }

    pub fn holes(&self) -> [Vec3; 4] {
        let c = 0.39 * self.flange as f32 * MM;
        [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].map(|(y, z)| Vec3::new(0.0, y * c, z * c))
    }

    pub fn lead_colors(&self) -> [Vec3; 5] {
        [ral::YELLOW, ral::GREEN * 2.0, ral::BLUE, ral::RED, ral::BLACK]
    }

    pub fn cable_exits(&self) -> Vec<CableExit> {
        let y = -0.4 * 0.5 * self.flange as f32 * MM;
        (0..5)
            .map(|k| {
                let d = if k < 3 { 1.8 } else { 1.2 } * MM;
                CableExit::new(Vec3::new(-self.length - 3.0 * MM, y, (k as f32 - 2.0) * 2.0 * MM), Vec3::NEG_X, d)
            })
            .collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mut part = inrunner(self, rng);
        part.translate(Vec3::new(-self.length, 0.0, 0.0));
        part
    }
}

fn inrunner(s: &Inrunner, rng: &mut Rng) -> Part {
    let flange = s.flange as f32;
    let mut part = Part::new("bldc_motor", format!("BLDC motor, flange {flange} mm, length {:.0} mm, 24 V", s.length / MM));
    let body_m =
        part.material(if rng.chance(0.6) { finish::anodized(rng, Some(Vec3::splat(0.03))) } else { finish::blasted_aluminium(rng) });
    let flange_m = part.material(finish::aluminium(rng, Grain::None));
    let mm = MM;
    let half = 0.5 * flange * mm;
    let l = s.length;
    let body_r = half;
    let flange_t = rng.range(&(6.0..10.0)) * mm;
    part.add(
        body_m,
        &axial(revolve(
            &rounded(
                &[
                    Vec2::new(0.0, 0.0),
                    Vec2::new(body_r, 0.0),
                    Vec2::new(body_r, l - flange_t + 0.5 * mm),
                    Vec2::new(0.0, l - flange_t + 0.5 * mm),
                ],
                &[Corner::Sharp, Corner::Fillet(3.0 * mm), Corner::Sharp],
                false,
            ),
            segments_for(body_r),
        )),
    );
    let corners = [Vec2::new(-half, -half), Vec2::new(half, -half), Vec2::new(half, half), Vec2::new(-half, half)];
    let outline = rounded(&corners, &[Corner::Fillet(0.12 * flange * mm); 4], true);
    let holes: Vec<Vec<Vec2>> = s.holes().iter().map(|c| circle_at(Vec2::new(-c.y, c.z), 2.2 * mm, 16)).collect();
    part.add(flange_m, &axial(plate_xz(&outline, &holes, l - flange_t, l, 0.6 * mm)));
    let pilot = 0.5 * s.pilot_diameter();
    part.add(flange_m, &axial(cylinder(pilot, l - 0.2 * mm, l + 2.0 * mm, 0.3 * mm, segments_for(pilot))));
    part.hull(axial_hull(hull::cylinder(body_r, 0.0, l)));
    part.hull(axial_hull(crate::hull::prism(&outline, l - flange_t, l).iter().map(|p| Vec3::new(p.x, p.z, p.y)).collect()));
    shaft(&mut part, rng, 0.5 * s.shaft_diameter(), l, l + s.shaft_length, false, 0);
    let grommet = part.material(finish::molded_batch(rng, ral::BLACK));
    part.add(
        grommet,
        &axial(cylinder(6.0 * mm, -3.0 * mm, 0.5 * mm, 0.5 * mm, 24).transformed(Affine3A::from_translation(Vec3::new(
            0.4 * body_r,
            0.0,
            0.0,
        )))),
    );
    part.hull(hull::cuboid(Vec3::new(-3.0 * mm, -0.4 * body_r - 6.0 * mm, -6.0 * mm), Vec3::new(0.0, -0.4 * body_r + 6.0 * mm, 6.0 * mm)));
    part
}

#[derive(Clone, Copy, Debug)]
pub struct Outrunner {
    pub diameter: f32,
    pub height: f32,
    pub kv: u32,
    pub base: f32,
    pub reach: f32,
    pub shaft_length: f32,
}

impl Outrunner {
    pub fn sample(rng: &mut Rng) -> Self {
        let d = *rng.choose(&[22.0, 28.0, 35.0, 42.0, 50.0]) * MM;
        Self::with_diameter(d, rng)
    }

    pub fn with_diameter(diameter: f32, rng: &mut Rng) -> Self {
        let height = diameter * rng.range(&(0.45..0.9));
        let kv = *rng.choose(&[380, 700, 920, 1400, 2300]);
        let base = rng.range(&(2.5..4.0)) * MM;
        let reach = 0.5 * diameter * rng.range(&(0.85..1.05));
        let shaft_length = rng.range(&(6.0..14.0)) * MM;
        Self { diameter, height, kv, base, reach, shaft_length }
    }

    pub fn shaft_diameter(&self) -> f32 {
        let d = self.diameter / MM;
        if d < 30.0 {
            3.0 * MM
        } else if d < 45.0 {
            4.0 * MM
        } else {
            6.0 * MM
        }
    }

    pub fn bell_top(&self) -> f32 {
        self.base + 1.0 * MM + self.height
    }

    pub fn cable_exits(&self) -> Vec<CableExit> {
        let x = 0.5 * self.diameter + 1.0 * MM;
        (0..3).map(|k| CableExit::new(Vec3::new(x, self.base + 0.7 * MM, (k as f32 - 1.0) * 1.6 * MM), Vec3::X, 1.4 * MM)).collect()
    }

    pub fn holes(&self) -> [Vec3; 4] {
        let c = (self.reach - 0.14 * self.diameter) / 2f32.sqrt();
        [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].map(|(x, z)| Vec3::new(x * c, 0.0, z * c))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        outrunner(self, rng)
    }
}

fn outrunner(s: &Outrunner, rng: &mut Rng) -> Part {
    let (d, h, kv) = (s.diameter / MM, s.height / MM, s.kv);
    let mut part = Part::new("bldc_motor", format!("Outrunner BLDC motor {d:.0}{:.0}, {kv} KV", h * 0.6));
    let bell_color = finish::anodize_color(rng);
    let bell = part.joint("bell", Joint::revolute("bell", 0, 0, Vec3::Y, Vec3::ZERO, -PI..PI).held());
    let bell_m = part.material_on(bell, finish::anodized(rng, bell_color));
    let base_color = if rng.chance(0.5) { Some(Vec3::splat(0.03)) } else { None };
    let base_m = part.material(finish::anodized(rng, base_color));
    let copper = part.material(winding(rng));
    let stator_m = part.material(finish::paint(rng, Vec3::splat(0.04)));
    let mm = MM;
    let r = 0.5 * s.diameter;
    let h = s.height;
    let base_t = s.base;
    let gap = 1.0 * mm;
    let arm_w = 0.28 * r * 2.0;
    let reach = s.reach;
    let mut cross = Shape::new();
    for k in 0..2 {
        let o = rounded_rect(Vec2::new(2.0 * reach, arm_w), 0.5 * arm_w - 0.1 * mm);
        let holes: Vec<Vec<Vec2>> =
            [-1.0, 1.0].iter().map(|&s| circle_at(Vec2::new(s * (reach - 0.5 * arm_w), 0.0), 1.6 * mm, 16)).collect();
        cross.append_at(&plate_xz(&o, &holes, 0.0, base_t, 0.4 * mm), Affine3A::from_rotation_y(PI / 4.0 + k as f32 * FRAC_PI_2));
    }
    part.add(base_m, &cross);
    part.add(base_m, &cylinder(0.45 * r, 0.0, base_t + gap + 1.0 * mm, 0.5 * mm, segments_for(r)));
    part.hull(hull::cylinder(reach, 0.0, base_t));
    let stator_r = 0.78 * r;
    let teeth = if d < 30.0 { 9 } else { 12 };
    let y0 = base_t + gap;
    let y1 = base_t + gap + h - 1.5 * mm;
    let wound = radial(4, teeth * 8, false, |theta, i| {
        let f = (theta * teeth as f32 / TAU).fract();
        let coil = (1.0 - ((f - 0.5).abs() * 2.0).powi(2)).max(0.0).sqrt();
        let rr = 0.45 * stator_r + 0.55 * stator_r * (0.6 + 0.4 * coil);
        [Vec2::new(0.0, y0), Vec2::new(rr, y0 + 0.5 * mm), Vec2::new(rr, y1 - 0.5 * mm), Vec2::new(0.0, y1)][i]
    });
    part.add(copper, &wound);
    part.add(stator_m, &cylinder(stator_r * 0.5, y0, y1 + 0.3 * mm, 0.2 * mm, 32));
    let wall = (0.06 * r).max(1.0 * mm);
    let bell_y0 = base_t + gap;
    let bell_y1 = bell_y0 + h;
    part.add(bell_m, &tube(r - wall, r, bell_y0, bell_y1 - 1.5 * mm, 0.4 * mm, segments_for(r)));
    let windows: Vec<Vec<Vec2>> = (0..6)
        .map(|k| {
            let a = TAU * k as f32 / 6.0;
            let w = rounded(
                &[
                    Vec2::new(0.42 * r, -0.12 * r),
                    Vec2::new(0.82 * r, -0.28 * r),
                    Vec2::new(0.82 * r, 0.28 * r),
                    Vec2::new(0.42 * r, 0.12 * r),
                ],
                &[Corner::Fillet(1.0 * mm); 4],
                true,
            );
            w.into_iter().map(|q| Vec2::from_angle(a).rotate(q)).collect()
        })
        .collect();
    part.add(bell_m, &plate_xz(&circle(r - 0.2 * mm, segments_for(r)), &windows, bell_y1 - 2.0 * mm, bell_y1, 0.5 * mm));
    let magnets = part.material_on(bell, finish::paint(rng, Vec3::splat(0.08)));
    part.add(magnets, &tube(stator_r + 0.4 * mm, r - wall + 0.05 * mm, bell_y0 + 0.5 * mm, bell_y1 - 2.0 * mm, 0.0, segments_for(r)));
    part.add(bell_m, &cylinder(0.25 * r, bell_y1 - 0.5 * mm, bell_y1 + 2.0 * mm, 0.5 * mm, 32));
    part.hull_on(bell, hull::cylinder(r, bell_y0, bell_y1));
    let shaft_r = 0.5 * s.shaft_diameter();
    let steel = part.material_on(bell, finish::ground_steel(rng, Grain::U));
    let shaft_top = bell_y1 + s.shaft_length;
    part.add(steel, &cylinder(shaft_r, bell_y1, shaft_top, 0.3 * mm, 24));
    part.hull_on(bell, hull::cylinder(shaft_r, bell_y1, shaft_top));
    let colors = if rng.chance(0.5) { [ral::BLACK; 3] } else { [ral::RED, ral::YELLOW, ral::BLUE] };
    for (&color, exit) in colors.iter().zip(s.cable_exits()) {
        let m = part.material(jacket(color, rng));
        let at = exit.point();
        part.add(m, &route::round(&[Vec3::new(0.3 * r, y0 + 0.5 * mm, at.z), at - Vec3::X * 2.0 * mm, at], 0.5 * exit.diameter));
    }
    part
}
