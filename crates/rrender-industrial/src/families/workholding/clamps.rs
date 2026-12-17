use std::f32::consts::FRAC_PI_2;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::{MM, on_plane};
use crate::families::handling::shapes::{hex_prism, stud, thread_travel};
use crate::families::molded::split_by;
use crate::finish::{self, Grain};
use crate::mesh::{Corner, convex_hull, prism, revolve, rounded, segments_for, sphere};
use crate::metric::{self, Metric, decimal};
use crate::sdf::{Axis, Mesher, Sdf, Sdf2};
use crate::{Joint, Part, hull};

fn sample_clamp_size(rng: &mut Rng) -> f32 {
    rng.weighted(&[(8.0, 1.0), (10.0, 2.0), (12.0, 3.0), (16.0, 3.0), (20.0, 1.0)])
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StrapForm {
    Flat,
    Forked,
    Gooseneck,
    Serrated,
}

#[derive(Clone, Copy, Debug)]
pub struct StrapClamp {
    pub form: StrapForm,
    pub bolt: f32,
    pub length: f32,
    pub width: f32,
    pub thickness: f32,
    pub heel_screw: bool,
}

impl StrapClamp {
    pub fn sample(rng: &mut Rng) -> Self {
        let form =
            rng.weighted(&[(StrapForm::Flat, 3.0), (StrapForm::Forked, 2.0), (StrapForm::Gooseneck, 1.5), (StrapForm::Serrated, 1.5)]);
        Self::new(form, sample_clamp_size(rng), rng)
    }

    pub fn new(form: StrapForm, bolt: f32, rng: &mut Rng) -> Self {
        let lengths: Vec<f32> =
            [80.0f32, 100.0, 125.0, 160.0, 200.0, 250.0].into_iter().filter(|&l| l >= 7.0 * bolt && l <= 16.0 * bolt).collect();
        let length = *rng.choose(&lengths);
        Self {
            form,
            bolt,
            length,
            width: (2.6 * bolt + 8.0).round(),
            thickness: (1.4 * bolt + 3.0).round(),
            heel_screw: form == StrapForm::Flat && rng.chance(0.4),
        }
    }

    fn slot_width(&self) -> f32 {
        (self.bolt + 2.0) * MM
    }

    pub fn slot(&self) -> (f32, f32) {
        let half = 0.5 * (0.42 * self.length * MM - self.slot_width());
        (-half, half)
    }

    pub fn ends(&self) -> (f32, f32) {
        let l = self.length * MM;
        (-0.45 * l, 0.55 * l)
    }

    pub fn nose(&self) -> Vec2 {
        let (_, x1) = self.ends();
        let y = if self.form == StrapForm::Gooseneck { -self.drop() } else { 0.0 };
        Vec2::new(x1 - 0.06 * self.length * MM, y)
    }

    pub fn drop(&self) -> f32 {
        if self.form == StrapForm::Gooseneck { 1.1 * self.thickness * MM } else { 0.0 }
    }

    pub fn heel(&self) -> Option<(f32, f32)> {
        self.heel_screw.then(|| (self.ends().0 + 0.08 * self.length * MM, Metric::of(self.bolt).d))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (x0, x1) = self.ends();
        let (t, w) = (self.thickness * MM, self.width * MM);
        let drop = self.drop();
        let mut pts = vec![];
        match self.form {
            StrapForm::Gooseneck => {
                let bend = 0.22 * self.length * MM;
                pts.extend([
                    Vec2::new(x0, 0.0),
                    Vec2::new(x1 - bend - 0.6 * t, 0.0),
                    Vec2::new(x1 - bend + 0.4 * t, -drop),
                    Vec2::new(x1 - 0.12 * t, -drop),
                    Vec2::new(x1, -drop + 0.25 * t),
                    Vec2::new(x1, -drop + t),
                    Vec2::new(x1 - bend + 0.8 * t, -drop + t),
                    Vec2::new(x1 - bend - 0.2 * t, t),
                    Vec2::new(x0, t),
                ]);
            }
            StrapForm::Serrated => {
                pts.push(Vec2::new(x0, 0.0));
                pts.push(Vec2::new(x1 - 0.2 * t, 0.0));
                pts.push(Vec2::new(x1, 0.3 * t));
                pts.push(Vec2::new(x1, t));
                pts.push(Vec2::new(x0, t));
                let pitch = (0.15 * t).clamp(2.0 * MM, 4.0 * MM);
                let (start, end) = (x0, self.slot().0 - 0.5 * self.slot_width() - 0.15 * t);
                let n = ((end - start) / pitch) as usize;
                let mut teeth = vec![];
                for k in 0..n {
                    let x = start + k as f32 * pitch;
                    teeth.push(Vec2::new(x + 0.85 * pitch, 0.5 * pitch));
                    teeth.push(Vec2::new(x + pitch, 0.0));
                }
                pts.splice(1..1, teeth);
            }
            _ => {
                pts.extend([
                    Vec2::new(x0, 0.0),
                    Vec2::new(x1 - 0.35 * t, 0.0),
                    Vec2::new(x1, 0.35 * t),
                    Vec2::new(x1, t),
                    Vec2::new(x0, t),
                ]);
            }
        }
        let edge = if self.form == StrapForm::Serrated { 0.3 * MM } else { 0.04 * t };
        let side = Sdf::extrude(Sdf2::polygon(&pts).offset(-edge), Axis::Z, -0.5 * w + edge, 0.5 * w - edge).offset(edge);
        let (s0, s1) = self.slot();
        let r = 0.5 * self.slot_width();
        let slot_end = if self.form == StrapForm::Forked { x0 - 2.0 * MM } else { s0 };
        let mut cuts =
            vec![Sdf::extrude(Sdf2::slot(Vec2::new(slot_end, 0.0), Vec2::new(s1, 0.0), r), Axis::Y, -drop - 1.0 * MM, t + 1.0 * MM)];
        let mut threads = vec![];
        if let Some((x, d)) = self.heel() {
            let m = Metric::of(d);
            cuts.push(Sdf::cylinder(Vec3::new(x, -MM, 0.0), Vec3::new(x, t + 1.0 * MM, 0.0), 0.5 * m.d * MM));
            threads.push(
                metric::thread_insert(m.d * MM, m.pitch * MM, 0.3 * MM, t - 0.3 * MM, 0.5 * MM)
                    .transformed(Affine3A::from_translation(Vec3::new(x, 0.0, 0.0))),
            );
        }
        let solid = side - Sdf::union_all(cuts);
        let shape = Mesher { cell: (t / 24.0).clamp(0.55 * MM, 0.9 * MM), tolerance: 0.12 }.mesh(&solid);
        let (finish_name, material) = match rng.below(4) {
            0 => ("C45, bright", finish::machined_steel(rng, Grain::U)),
            1 => ("C45, tempered blue", finish::spring_steel(rng, Grain::U)),
            _ => ("C45, black oxide", finish::black_oxide(rng)),
        };
        let form = match self.form {
            StrapForm::Flat => "DIN 6314 flat",
            StrapForm::Forked => "DIN 6315 forked",
            StrapForm::Gooseneck => "DIN 6316 gooseneck",
            StrapForm::Serrated => "serrated step",
        };
        let heel = if self.heel_screw { ", heel screw hole" } else { "" };
        let mut part = Part::new(
            "strap_clamp",
            format!("Clamping strap, {form}, M{} × {}{heel}, {finish_name}", decimal(self.bolt, 2), decimal(self.length, 2)),
        );
        let steel = part.material(material);
        part.add(steel, &shape);
        for s in &threads {
            part.add(steel, s);
        }
        let hw = 0.5 * w;
        match self.form {
            StrapForm::Gooseneck => {
                let bend = 0.22 * self.length * MM;
                part.hull(hull::cuboid(Vec3::new(x0, 0.0, -hw), Vec3::new(x1 - bend, t, hw)));
                part.hull(hull::cuboid(Vec3::new(x1 - bend - 0.6 * t, -drop, -hw), Vec3::new(x1, -drop + t, hw)));
            }
            StrapForm::Serrated => {
                part.hull(hull::cuboid(Vec3::new(x0, 0.0, -hw), Vec3::new(x1, t, hw)));
            }
            _ => part.hull(hull::cuboid(Vec3::new(x0, 0.0, -hw), Vec3::new(x1, t, hw))),
        }
        part
    }
}

#[derive(Clone, Copy, Debug)]
pub struct StepBlock {
    pub steps: u32,
    pub rise: f32,
    pub tread: f32,
    pub width: f32,
    pub base: f32,
}

impl StepBlock {
    pub fn sample(rng: &mut Rng) -> Self {
        let (rise, tread, width) = *rng.choose(&[(12.0f32, 16.0f32, 25.0f32), (12.0, 20.0, 30.0), (16.0, 25.0, 38.0), (20.0, 25.0, 45.0)]);
        Self { steps: rng.count(&(3..7)), rise, tread, width, base: rise * rng.range(&(1.0..2.5)).round() }
    }

    pub fn treads(&self) -> Vec<(f32, f32, f32)> {
        (0..self.steps)
            .map(|k| {
                let x = k as f32 * self.tread * MM;
                (x, x + self.tread * MM, (self.base + k as f32 * self.rise) * MM)
            })
            .collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let pitch = (0.15 * self.rise).clamp(2.0, 3.0) * MM;
        let treads = self.treads();
        let len = treads.last().expect("steps").1;
        let mut pts = vec![Vec2::new(len, 0.0)];
        for &(x0, x1, y) in treads.iter().rev() {
            pts.push(Vec2::new(x1, y));
            let n = ((x1 - x0) / pitch).floor() as usize;
            let start = x1 - n as f32 * pitch;
            for k in (0..n).rev() {
                let x = start + k as f32 * pitch;
                pts.push(Vec2::new(x + 0.5 * pitch, y - 0.45 * pitch));
                pts.push(Vec2::new(x, y));
            }
            if start > x0 + 1e-5 {
                pts.push(Vec2::new(x0, y));
            }
        }
        pts.push(Vec2::new(0.0, 0.0));
        pts.dedup_by(|a, b| a.distance(*b) < 1e-6);
        let w = self.width * MM;
        let block = prism(&pts, &[], -0.5 * w, 0.5 * w, 0.3 * MM);
        let (name, material) = if rng.chance(0.6) {
            ("black oxide", finish::black_oxide(rng))
        } else {
            ("hardened, bright", finish::ground_steel(rng, Grain::V))
        };
        let mut part = Part::new(
            "step_block",
            format!(
                "Step block, {} steps of {}×{}, {} wide, {name}",
                self.steps,
                decimal(self.rise, 2),
                decimal(self.tread, 2),
                decimal(self.width, 2)
            ),
        );
        let steel = part.material(material);
        part.add_creased(steel, &block, 20.0);
        for &(x0, x1, y) in &treads {
            part.hull(hull::cuboid(Vec3::new(x0, 0.0, -0.5 * w), Vec3::new(x1, y, 0.5 * w)));
        }
        part
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SwingBody {
    Flange,
    Block,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SwingArm {
    Single,
    Double,
}

#[derive(Clone, Copy, Debug)]
pub struct SwingClamp {
    pub body: SwingBody,
    pub arm: SwingArm,
    pub plunger: f32,
    pub arm_length: f32,
    pub stroke: f32,
    pub left: bool,
}

impl SwingClamp {
    pub fn sample(rng: &mut Rng) -> Self {
        let plunger = rng.weighted(&[(16.0f32, 2.0), (20.0, 2.0), (25.0, 2.0), (32.0, 1.0)]);
        Self {
            body: if rng.chance(0.55) { SwingBody::Flange } else { SwingBody::Block },
            arm: if rng.chance(0.8) { SwingArm::Single } else { SwingArm::Double },
            plunger,
            arm_length: (plunger * rng.range(&(2.2..3.5))).round(),
            stroke: (0.6 * plunger + 6.0).round(),
            left: rng.chance(0.5),
        }
    }

    pub fn body_size(&self) -> (f32, f32) {
        let d = self.plunger;
        ((2.6 * d + 14.0) * MM, (3.2 * d + 18.0) * MM)
    }

    pub fn body_top(&self) -> f32 {
        match self.body {
            SwingBody::Flange => (0.5 * self.plunger + 4.0) * MM,
            SwingBody::Block => self.body_size().1,
        }
    }

    pub fn mounting(&self) -> ([Vec2; 4], f32) {
        let (b, _) = self.body_size();
        let d = if self.plunger <= 20.0 { 6.0 } else { 8.0 };
        let o = 0.5 * b - 1.3 * d * MM;
        ([Vec2::new(-o, -o), Vec2::new(o, -o), Vec2::new(o, o), Vec2::new(-o, o)], d)
    }

    fn arm_bottom(&self) -> f32 {
        self.body_top() + (0.6 * self.plunger) * MM
    }

    fn arm_height(&self) -> f32 {
        (1.1 * self.plunger + 4.0) * MM
    }

    pub fn contact(&self) -> Vec2 {
        Vec2::new(self.arm_length * MM, self.arm_bottom() - 0.9 * self.plunger * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let d = self.plunger * MM;
        let (b, h) = self.body_size();
        let top = self.body_top();
        let (paint_name, body_material) = match rng.below(3) {
            0 => ("black oxide", finish::black_oxide(rng)),
            1 => ("nickel plated", finish::nickel(rng)),
            _ => {
                let color = if rng.chance(0.5) { Vec3::new(0.02, 0.08, 0.3) } else { finish::machine_color(rng) };
                ("painted", finish::paint(rng, color))
            }
        };
        let body_name = match self.body {
            SwingBody::Flange => "upper flange",
            SwingBody::Block => "block",
        };
        let arm_name = match self.arm {
            SwingArm::Single => "single arm",
            SwingArm::Double => "double arm",
        };
        let side = if self.left { "left" } else { "right" };
        let mut part = Part::new(
            "swing_clamp",
            format!(
                "Hydraulic swing clamp, {body_name}, plunger Ø{}, stroke {}, {arm_name} {}, swinging {side}, {paint_name}",
                decimal(self.plunger, 2),
                decimal(self.stroke, 2),
                decimal(self.arm_length, 2)
            ),
        );
        let body = part.material(body_material);
        let machined = part.material(finish::machined_steel(rng, Grain::U));
        let (holes, bolt) = self.mounting();
        let hole_r = 0.5 * Metric::of(bolt).clearance_hole(metric::Fit::Medium);
        let (cb_d, cb_h) = Metric::of(bolt).counterbore();
        match self.body {
            SwingBody::Flange => {
                let ft = top;
                let mut flange = Sdf::rounded_box(Vec3::new(0.0, 0.5 * ft, 0.0), Vec3::new(b, ft, b), 0.12 * b);
                for p in holes {
                    flange = flange
                        - Sdf::cylinder(Vec3::new(p.x, -MM, p.y), Vec3::new(p.x, ft + 1.0 * MM, p.y), hole_r)
                        - Sdf::cylinder(Vec3::new(p.x, ft - cb_h.min(0.6 * ft), p.y), Vec3::new(p.x, ft + 1.0 * MM, p.y), 0.5 * cb_d);
                }
                part.add(body, &Mesher { cell: 0.65 * MM, tolerance: 0.12 }.mesh(&flange));
                let rb = 0.5 * (1.5 * d + 12.0 * MM);
                let groove = (-0.25 * h, -0.25 * h + 3.0 * MM);
                let profile = rounded(
                    &[
                        Vec2::new(0.0, -h),
                        Vec2::new(rb - 2.0 * MM, -h),
                        Vec2::new(rb, -h + 2.0 * MM),
                        Vec2::new(rb, groove.0),
                        Vec2::new(rb - 2.0 * MM, groove.0),
                        Vec2::new(rb - 2.0 * MM, groove.1),
                        Vec2::new(rb, groove.1),
                        Vec2::new(rb, 0.5 * MM),
                        Vec2::new(0.0, 0.5 * MM),
                    ],
                    &[Corner::Sharp, Corner::Sharp, Corner::Sharp],
                    false,
                );
                part.add(machined, &revolve(&profile, segments_for(rb)));
                let oring = part.material(finish::rubber(rng, Vec3::splat(0.03)));
                part.add(
                    oring,
                    &crate::mesh::torus(rb - 0.9 * MM, 1.3 * MM, 64, 12).transformed(Affine3A::from_translation(Vec3::new(
                        0.0,
                        0.5 * (groove.0 + groove.1),
                        0.0,
                    ))),
                );
                part.hull(hull::cuboid(Vec3::new(-0.5 * b, 0.0, -0.5 * b), Vec3::new(0.5 * b, ft, 0.5 * b)));
                part.hull(hull::cylinder(rb, -h, 0.0));
            }
            SwingBody::Block => {
                let mut block = Sdf::rounded_box(Vec3::new(0.0, 0.5 * h, 0.0), Vec3::new(b, h, b), 1.5 * MM);
                for p in holes {
                    block = block
                        - Sdf::cylinder(Vec3::new(p.x, -MM, p.y), Vec3::new(p.x, h + 1.0 * MM, p.y), hole_r)
                        - Sdf::cylinder(Vec3::new(p.x, h - cb_h, p.y), Vec3::new(p.x, h + 1.0 * MM, p.y), 0.5 * cb_d);
                }
                for (k, y) in [0.3 * h, 0.7 * h].into_iter().enumerate() {
                    let at = Vec3::new(-0.5 * b, y, 0.0);
                    block = block - Sdf::cylinder(at - Vec3::X * 1.0 * MM, at + Vec3::X * 12.0 * MM, 6.6 * MM);
                    if k == 1 {
                        let plug = hex_prism(10.0 * MM, 5.0 * MM, 0.0, true, true);
                        part.add(
                            machined,
                            &plug.transformed(Affine3A::from_translation(at + Vec3::X * 3.0 * MM) * Affine3A::from_rotation_z(FRAC_PI_2)),
                        );
                    }
                }
                let shape = Mesher { cell: 0.65 * MM, tolerance: 0.12 }.mesh(&block);
                let faces = split_by(&shape, |c, n| on_plane(c, n, Vec3::Y, h) || on_plane(c, n, Vec3::NEG_Y, 0.0));
                part.add(body, &faces.0);
                part.add(machined, &faces.1);
                part.hull(hull::cuboid(Vec3::new(-0.5 * b, 0.0, -0.5 * b), Vec3::new(0.5 * b, h, 0.5 * b)));
            }
        }
        let wiper = part.material(finish::rubber(rng, Vec3::splat(0.03)));
        part.add(wiper, &crate::mesh::tube(0.5 * d + 0.05 * MM, 0.5 * d + 2.5 * MM, top - 0.5 * MM, top + 1.2 * MM, 0.4 * MM, 48));

        let stroke = self.stroke * MM;
        let plunger = part.joint("plunger", Joint::prismatic("plunger", 0, 0, Vec3::Y, 0.0..stroke).held());
        let rod = part.material_on(plunger, finish::chrome(rng));
        let ab = self.arm_bottom();
        let ah = self.arm_height();
        part.add(rod, &crate::mesh::cylinder(0.5 * d, top - 2.0 * MM, ab + 0.5 * MM, 0.4 * MM, segments_for(0.5 * d)));
        part.hull_on(plunger, hull::cylinder(0.5 * d, top, ab));

        let arm = part.joint(
            "arm",
            Joint::revolute("arm", 0, plunger, Vec3::Y, Vec3::ZERO, if self.left { 0.0..FRAC_PI_2 } else { -FRAC_PI_2..0.0 }).held(),
        );
        let arm_steel = part.material_on(arm, finish::black_oxide(rng));
        let arm_bright = part.material_on(arm, finish::machined_steel(rng, Grain::U));
        let la = self.arm_length * MM;
        let aw = d + 6.0 * MM;
        let hub_r = 0.5 * d + 6.0 * MM;
        let reach = if self.arm == SwingArm::Double { -la } else { -0.5 * hub_r };
        let outline = convex_hull(
            &[
                crate::mesh::circle(hub_r, 32).into_iter().collect::<Vec<_>>(),
                vec![Vec2::new(la, 0.5 * aw), Vec2::new(la, -0.5 * aw), Vec2::new(la + 0.5 * aw, 0.0)],
                vec![Vec2::new(reach, 0.5 * aw), Vec2::new(reach, -0.5 * aw)],
            ]
            .concat(),
        );
        let arm_solid = Sdf::extrude(Sdf2::polygon(&outline.iter().map(|p| Vec2::new(p.x, p.y)).collect::<Vec<_>>()), Axis::Y, ab, ab + ah);
        let bolt_d = if self.plunger <= 20.0 { 8.0 } else { 10.0 };
        let bm = Metric::of(bolt_d);
        let ends: Vec<f32> = if self.arm == SwingArm::Double { vec![la, -la] } else { vec![la] };
        let mut arm_cut = arm_solid;
        for &x in &ends {
            arm_cut = arm_cut - Sdf::cylinder(Vec3::new(x, ab - 1.0 * MM, 0.0), Vec3::new(x, ab + ah + 1.0 * MM, 0.0), 0.5 * bm.d * MM);
        }
        let arm_shape = Mesher { cell: 0.65 * MM, tolerance: 0.12 }.mesh(&arm_cut);
        let faces = split_by(&arm_shape, |c, n| on_plane(c, n, Vec3::Y, ab + ah) || on_plane(c, n, Vec3::NEG_Y, -ab));
        part.add(arm_steel, &faces.0);
        part.add(arm_bright, &faces.1);
        let rm = Metric::of(if self.plunger <= 20.0 { 10.0 } else { 12.0 });
        part.add(
            arm_steel,
            &hex_prism(rm.hex * MM, 0.8 * rm.nut * MM, 0.0, true, true).transformed(Affine3A::from_translation(Vec3::new(
                0.0,
                ab + ah - 0.2 * MM,
                0.0,
            ))),
        );
        let bolt_len = ab - self.contact().y + ah + 4.0 * MM;
        for &x in &ends {
            let at = Affine3A::from_translation(Vec3::new(x, ab + ah + 3.0 * MM, 0.0));
            part.add(arm_bright, &stud(bm.d * MM, bm.pitch * MM, bolt_len, 0.0).transformed(at));
            part.add(arm_bright, &hex_prism(bm.hex * MM, bm.hex_head * MM, 0.0, true, true).transformed(at));
            part.add(
                arm_steel,
                &hex_prism(bm.hex * MM, 0.8 * bm.nut * MM, 0.5 * bm.d * MM, true, true).transformed(Affine3A::from_translation(Vec3::new(
                    x,
                    ab + ah,
                    0.0,
                ))),
            );
            let tip = Vec3::new(x, self.contact().y + 0.4 * bm.d * MM, 0.0);
            part.add(arm_bright, &sphere(0.4 * bm.d * MM, 24).transformed(Affine3A::from_translation(tip)));
            part.hull_on(
                arm,
                hull::cylinder(0.5 * bm.d * MM, self.contact().y, ab + ah + 3.0 * MM + bm.hex_head * MM)
                    .into_iter()
                    .map(|p| p + Vec3::new(x, 0.0, 0.0))
                    .collect(),
            );
        }
        part.hull_on(arm, hull::prism(&outline, ab, ab + ah).into_iter().map(|p| Vec3::new(p.x, p.z, p.y)).collect());
        part
    }
}

#[derive(Clone, Copy, Debug)]
pub struct ScrewJack {
    pub d: f32,
    pub height: f32,
    pub body: f32,
    pub swivel: bool,
    pub travel: f32,
}

impl ScrewJack {
    pub fn sample(rng: &mut Rng) -> Self {
        let d = rng.weighted(&[(12.0f32, 2.0), (16.0, 3.0), (20.0, 2.0), (24.0, 1.0)]);
        Self {
            d,
            height: (d * rng.range(&(2.5..4.0))).round(),
            body: (2.4 * d + 6.0).round(),
            swivel: rng.chance(0.6),
            travel: (1.5 * d).round(),
        }
    }

    pub fn pad_top(&self) -> f32 {
        (self.height + 0.5 * self.d + 0.6 * self.d + 3.0) * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let m = Metric::of(self.d);
        let (dm, p) = (m.d * MM, m.pitch * MM);
        let (h, r) = (self.height * MM, 0.5 * self.body * MM);
        let (name, material) =
            if rng.chance(0.6) { ("black oxide", finish::black_oxide(rng)) } else { ("zinc plated", finish::zinc_plated(rng)) };
        let pad_name = if self.swivel { "swivel pad" } else { "flat pad" };
        let mut part = Part::new("screw_jack", format!("Screw jack {}, {} high, {pad_name}, {name}", m.name(), decimal(self.height, 2)));
        let steel = part.material(material.clone());
        let foot = 0.25 * h;
        let s = (1.7 * dm).max(r * 1.2);
        let profile = rounded(
            &[
                Vec2::new(0.5 * dm, 0.0),
                Vec2::new(r, 0.0),
                Vec2::new(r, foot),
                Vec2::new(0.5 * s, foot + 1.0 * MM),
                Vec2::new(0.5 * dm, foot + 1.0 * MM),
            ],
            &[Corner::Sharp, Corner::Chamfer(0.6 * MM), Corner::Chamfer(0.6 * MM)],
            false,
        );
        part.add(steel, &revolve(&profile, segments_for(r)));
        part.add(
            steel,
            &hex_prism(s, h - foot - 0.5 * MM, 0.5 * dm, true, true).transformed(Affine3A::from_translation(Vec3::new(
                0.0,
                foot + 0.5 * MM,
                0.0,
            ))),
        );
        part.hull(hull::cylinder(r, 0.0, foot));
        part.hull(hull::cylinder(s / 3f32.sqrt(), foot, h));
        let nut_h = 0.6 * dm;
        part.add(
            steel,
            &hex_prism(m.hex * MM, nut_h, 0.5 * dm, true, true)
                .transformed(Affine3A::from_translation(Vec3::new(0.0, h, 0.0)) * Affine3A::from_rotation_y(0.4)),
        );
        part.hull(hull::cylinder(m.hex * MM / 3f32.sqrt(), h, h + nut_h));
        let travel = self.travel * MM;
        let link = part.joint("spindle", thread_travel("spindle", 0, Vec3::Y, Vec3::ZERO, p, 0.0..travel));
        let spindle = part.material_on(link, material);
        let bright = part.material_on(link, finish::machined_steel(rng, Grain::U));
        let thread_top = h + nut_h + 0.5 * dm;
        let bottom = 0.3 * h;
        part.add(spindle, &stud(dm, p, thread_top - bottom, 0.0).transformed(Affine3A::from_translation(Vec3::new(0.0, thread_top, 0.0))));
        let pad_r = (0.85 * dm).max(8.0 * MM);
        let pad_h = 0.6 * dm;
        let pad_y = thread_top;
        if self.swivel {
            let ball_r = 0.42 * dm;
            part.add(bright, &sphere(ball_r, 32).transformed(Affine3A::from_translation(Vec3::new(0.0, pad_y + 0.2 * ball_r, 0.0))));
        }
        let pad = rounded(
            &[Vec2::new(0.0, pad_y), Vec2::new(pad_r, pad_y), Vec2::new(pad_r, pad_y + pad_h), Vec2::new(0.0, pad_y + pad_h)],
            &[Corner::Sharp, Corner::Chamfer(0.12 * pad_h), Corner::Chamfer(0.12 * pad_h)],
            false,
        );
        let pad_shape = revolve(&pad, segments_for(pad_r));
        part.add(bright, &pad_shape.transformed(Affine3A::from_translation(Vec3::new(0.0, if self.swivel { 0.4 * dm } else { 0.0 }, 0.0))));
        let pad_top = pad_y + pad_h + if self.swivel { 0.4 * dm } else { 0.0 };
        part.hull_on(link, hull::cylinder(0.5 * dm, h + nut_h, pad_y));
        part.hull_on(link, hull::cylinder(pad_r, pad_top - pad_h, pad_top));
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn strap_clamp(rng: &mut Rng) -> Part {
    StrapClamp::sample(rng).build(rng)
}

pub fn swing_clamp(rng: &mut Rng) -> Part {
    SwingClamp::sample(rng).build(rng)
}

pub fn step_block(rng: &mut Rng) -> Part {
    StepBlock::sample(rng).build(rng)
}

pub fn screw_jack(rng: &mut Rng) -> Part {
    ScrewJack::sample(rng).build(rng)
}
