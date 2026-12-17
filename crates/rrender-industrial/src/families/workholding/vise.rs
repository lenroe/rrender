use std::f32::consts::{PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::{MM, along_x, on_plane, trapezoid};
use crate::families::handling::shapes::{grip_plastic, loft};
use crate::families::molded::split_by;
use crate::finish::{self, Grain};
use crate::mesh::{Corner, Shape, cuboid, helical, polygon_radius, radial, revolve, rounded, segments_for, sphere};
use crate::metric::{self, Metric, decimal};
use crate::sdf::{Axis, Mesher, Sdf, Sdf2};
use crate::{Joint, Part, hull};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ViseStyle {
    Precision,
    Heavy,
}

#[derive(Clone, Copy, Debug)]
pub struct MachineVise {
    pub style: ViseStyle,
    pub jaw_width: f32,
    pub jaw_height: f32,
    pub opening: f32,
    pub bolted_jaw: bool,
    pub thread: (f32, f32),
    pub square: f32,
    pub plate_screw: f32,
    pub plate_thickness: f32,
    pub color: Vec3,
}

impl MachineVise {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = if rng.chance(0.6) { ViseStyle::Precision } else { ViseStyle::Heavy };
        let widths: &[f32] = match style {
            ViseStyle::Precision => &[100.0, 125.0, 150.0, 160.0],
            ViseStyle::Heavy => &[100.0, 125.0, 150.0, 200.0],
        };
        Self::new(style, *rng.choose(widths), rng)
    }

    pub fn new(style: ViseStyle, jaw_width: f32, rng: &mut Rng) -> Self {
        let w = jaw_width;
        let (jaw_height, opening) = match style {
            ViseStyle::Precision => (
                (0.3 * w + 2.0).round(),
                *rng.choose(&match w as u32 {
                    100 => [100.0f32, 125.0, 150.0],
                    125 => [160.0, 180.0, 200.0],
                    150 => [200.0, 220.0, 230.0],
                    _ => [220.0, 250.0, 250.0],
                }),
            ),
            ViseStyle::Heavy => ((0.3 * w).round(), (w * rng.range(&(0.9..1.15)) / 5.0).round() * 5.0),
        };
        let thread = match w as u32 {
            0..=100 => (20.0, 4.0),
            101..=125 => (24.0, 5.0),
            126..=160 => (28.0, 5.0),
            _ => (30.0, 6.0),
        };
        let square = match w as u32 {
            0..=100 => 17.0,
            101..=125 => 19.0,
            126..=160 => 22.0,
            _ => 24.0,
        };
        let (plate_screw, plate_thickness) = match w as u32 {
            0..=100 => (8.0, 12.0),
            101..=125 => (10.0, 14.0),
            126..=150 => (12.0, 16.0),
            151..=160 => (12.0, 18.0),
            _ => (12.0, 20.0),
        };
        let color = match style {
            ViseStyle::Precision => rng.weighted(&[
                (Vec3::new(0.02, 0.08, 0.3), 3.0),
                (Vec3::new(0.03, 0.17, 0.09), 2.0),
                (Vec3::new(0.6, 0.62, 0.6), 1.0),
                (Vec3::new(0.62, 0.22, 0.02), 1.0),
                (Vec3::splat(0.025), 1.5),
            ]),
            ViseStyle::Heavy => {
                if rng.chance(0.4) {
                    Vec3::new(0.2, 0.26, 0.24)
                } else {
                    finish::machine_color(rng)
                }
            }
        };
        let bolted_jaw = style == ViseStyle::Precision && rng.chance(0.4);
        Self { style, jaw_width: w, jaw_height, opening, bolted_jaw, thread, square, plate_screw, plate_thickness, color }
    }

    fn heavy(&self) -> bool {
        self.style == ViseStyle::Heavy
    }

    pub fn width(&self) -> f32 {
        self.jaw_width * MM
    }

    pub fn body_width(&self) -> f32 {
        if self.heavy() { 2.0 * self.rail_half() } else { self.width() }
    }

    fn column_half(&self) -> f32 {
        0.31 * self.width()
    }

    fn rail_half(&self) -> f32 {
        0.36 * self.width()
    }

    pub fn lip(&self) -> f32 {
        0.07 * self.width()
    }

    pub fn bed(&self) -> f32 {
        if self.heavy() { 0.45 * self.width() } else { 0.37 * self.width() }
    }

    pub fn plate_bottom(&self) -> f32 {
        self.bed() + if self.heavy() { 3.0 } else { 2.0 } * MM
    }

    pub fn top(&self) -> f32 {
        self.plate_bottom() + self.jaw_height * MM
    }

    pub fn plate_thickness_m(&self) -> f32 {
        self.plate_thickness * MM
    }

    pub fn fixed_length(&self) -> f32 {
        (if self.heavy() { 0.45 } else { 0.4 }) * self.width()
    }

    pub fn moving_length(&self) -> f32 {
        (if self.heavy() { 0.6 } else { 0.55 }) * self.width()
    }

    pub fn travel(&self) -> f32 {
        self.opening * MM
    }

    pub fn rear(&self) -> f32 {
        -self.plate_thickness_m() - self.fixed_length()
    }

    pub fn front_wall(&self) -> f32 {
        (if self.heavy() { 0.16 } else { 0.14 }) * self.width()
    }

    pub fn front(&self) -> f32 {
        self.travel() + self.plate_thickness_m() + self.moving_length() + 0.04 * self.width() + self.front_wall()
    }

    pub fn thread_radius(&self) -> f32 {
        0.5 * self.thread.0 * MM
    }

    pub fn spindle_height(&self) -> f32 {
        let (w, r) = (self.width(), self.thread_radius());
        if self.heavy() { self.bed() - r - 0.09 * w } else { self.channel_floor() + r + 0.035 * w }
    }

    pub fn channel_floor(&self) -> f32 {
        let (w, r) = (self.width(), self.thread_radius());
        if self.heavy() { self.spindle_height() - r - 0.04 * w } else { 0.08 * w }
    }

    pub fn channel_half(&self) -> f32 {
        self.thread_radius() + if self.heavy() { 0.06 } else { 0.05 } * self.width()
    }

    fn collar_radius(&self) -> f32 {
        self.thread_radius() + 0.025 * self.width()
    }

    fn journal_radius(&self) -> f32 {
        0.8 * self.thread_radius()
    }

    pub fn square_start(&self) -> f32 {
        self.front() + 0.08 * self.width() + 2.0 * MM
    }

    pub fn square_length(&self) -> f32 {
        1.4 * self.square * MM
    }

    pub fn plate_screw_spacing(&self) -> f32 {
        ((0.6 * self.jaw_width / 5.0).round() * 5.0) * MM
    }

    pub fn plate_screw_holes(&self) -> [Vec2; 2] {
        let y = self.plate_bottom() + 0.5 * self.jaw_height * MM;
        let s = 0.5 * self.plate_screw_spacing();
        [Vec2::new(y, -s), Vec2::new(y, s)]
    }

    pub fn fixed_plate_pose(&self) -> Affine3A {
        Affine3A::from_translation(Vec3::new(-self.plate_thickness_m(), self.plate_bottom(), 0.0))
    }

    pub fn moving_plate_pose(&self) -> Affine3A {
        Affine3A::from_translation(Vec3::new(self.plate_thickness_m(), self.plate_bottom(), 0.0)) * Affine3A::from_rotation_y(PI)
    }

    pub fn handle_pose(&self) -> Affine3A {
        Affine3A::from_translation(Vec3::new(self.square_start() + 0.5 * MM, self.spindle_height(), 0.0))
    }

    pub fn pivot(&self) -> (Vec3, f32, f32) {
        let x = 0.5 * (self.rear() + self.front());
        (Vec3::new(x, 0.0, 0.0), 0.06 * self.width(), 0.45 * self.channel_floor().min(0.06 * self.width()))
    }

    pub fn ledge_width(&self) -> f32 {
        (0.12 * self.width()).max(13.0 * MM)
    }

    pub fn hold_down_bolt(&self) -> f32 {
        match (self.style, self.jaw_width as u32) {
            (ViseStyle::Precision, 0..=125) => 10.0,
            (ViseStyle::Precision, _) | (ViseStyle::Heavy, 0..=125) => 12.0,
            _ => 16.0,
        }
    }

    pub fn hold_down_height(&self) -> f32 {
        if self.heavy() { 0.1 * self.width() } else { 0.12 * self.width() }
    }

    pub fn hold_down_slots(&self) -> [Vec2; 6] {
        let w = self.width();
        let r = 0.5 * Metric::of(self.hold_down_bolt()).clearance_hole(metric::Fit::Medium);
        let (x0, x1) = (self.rear() + 0.12 * w + r, self.front() - 0.12 * w - r);
        let xm = self.pivot().0.x;
        let z = if self.heavy() { 0.42 * w + 0.07 * w } else { 0.5 * w + r + 1.0 * MM };
        [Vec2::new(x0, -z), Vec2::new(xm, -z), Vec2::new(x1, -z), Vec2::new(x0, z), Vec2::new(xm, z), Vec2::new(x1, z)]
    }

    pub fn fixed_jaw_screws(&self) -> (f32, [Vec3; 2], f32) {
        let size = if self.jaw_width <= 125.0 { 10.0 } else { 12.0 };
        let x = 0.5 * (self.rear() - self.plate_thickness_m());
        let z = 0.5 * (self.channel_half() + 0.5 * self.width());
        let grip = 0.45 * (self.top() - self.bed());
        let seat = self.bed() + grip;
        (size, [Vec3::new(x, seat, -z), Vec3::new(x, seat, z)], grip)
    }

    pub fn gib_seats(&self) -> (f32, f32, f32) {
        (0.6 * self.moving_length(), self.rail_half() + 0.5 * MM, self.bed() - self.lip() - 0.3 * MM)
    }

    fn materials(&self, rng: &mut Rng) -> (Material, Material) {
        (finish::paint(rng, self.color), finish::machined_cast_iron(rng, Grain::U))
    }

    fn name(&self) -> String {
        let style = match self.style {
            ViseStyle::Precision => "precision",
            ViseStyle::Heavy => "heavy",
        };
        format!("{style} machine vise {}×{}", decimal(self.jaw_width, 2), decimal(self.opening, 2))
    }
}

fn cell(v: &MachineVise) -> f32 {
    (v.width() / 100.0).clamp(1.0 * MM, 1.7 * MM)
}

#[derive(Clone, Copy, Debug)]
pub struct ViseBody {
    pub vise: MachineVise,
}

impl ViseBody {
    pub fn sample(rng: &mut Rng) -> Self {
        Self { vise: MachineVise::sample(rng) }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let v = &self.vise;
        let (paint, ground) = v.materials(rng);
        let (sdf, threads, hulls) = if v.heavy() { heavy_body(v) } else { precision_body(v) };
        let shape = Mesher { cell: cell(v), tolerance: 0.1 }.mesh(&sdf);
        let machined = machined_faces(v);
        let faces = split_by(&shape, machined);
        let jaw = if v.heavy() || !v.bolted_jaw { "fixed jaw cast in" } else { "bolted fixed jaw" };
        let mut part = Part::new("vise_body", format!("Body of a {}, {jaw}, EN-GJS-600", v.name()));
        let painted = part.material(paint);
        let bright = part.material(ground);
        part.add(painted, &faces.0);
        part.add(bright, &faces.1);
        for t in &threads {
            part.add(bright, t);
        }
        part.hulls(hulls);
        part
    }
}

fn machined_faces(v: &MachineVise) -> impl Fn(Vec3, Vec3) -> bool + use<> {
    let v = *v;
    move |c: Vec3, n: Vec3| {
        let (bed, top, t) = (v.bed(), v.top(), v.plate_thickness_m());
        let b = 0.5 * v.body_width();
        on_plane(c, n, Vec3::NEG_Y, 0.0)
            || on_plane(c, n, Vec3::Y, bed) && c.z.abs() > v.channel_half() + 0.5 * MM
            || on_plane(c, n, Vec3::Y, v.hold_down_height()) && !v.heavy()
            || on_plane(c, n, Vec3::Y, top)
            || on_plane(c, n, Vec3::X, -t)
            || on_plane(c, n, Vec3::X, v.front())
            || v.heavy() && (on_plane(c, n, Vec3::Z, b) || on_plane(c, n, Vec3::NEG_Z, b)) && c.y > bed - v.lip()
    }
}

fn precision_body(v: &MachineVise) -> (Sdf, Vec<Shape>, Vec<hull::Hull>) {
    let w = v.width();
    let b = 0.5 * w;
    let (bed, top, t) = (v.bed(), v.top(), v.plate_thickness_m());
    let (xr, xf, fw) = (v.rear(), v.front(), v.front_wall());
    let (lw, lh) = (v.ledge_width(), v.hold_down_height());
    let (yf, cw, ys) = (v.channel_floor(), v.channel_half(), v.spindle_height());
    let edge = 1.2 * MM;
    let fillet = 0.035 * w;
    let mid = 0.5 * (xr + xf);
    let mut body = Sdf::rounded_box(Vec3::new(mid, 0.5 * bed, 0.0), Vec3::new(xf - xr, bed, w), edge);
    let ledges = Sdf::rounded_box(Vec3::new(mid, 0.5 * lh, 0.0), Vec3::new(xf - xr - 0.04 * w, lh, w + 2.0 * lw), 0.4 * lh);
    body = body.smooth_union(ledges, fillet);
    let mut threads = Vec::new();
    let mut cuts = Vec::new();
    let channel_start = if v.bolted_jaw { xr + 0.06 * w } else { -t - 0.02 * w };
    cuts.push(Sdf::cuboid(Vec3::new(channel_start, yf, -cw), Vec3::new(xf - fw, bed + 1.0 * MM, cw)));
    if v.bolted_jaw {
        let (size, seats, _) = v.fixed_jaw_screws();
        let kw = 0.12 * w;
        for shift in [0.0, 0.45 * v.travel()] {
            let x = seats[0].x + shift;
            cuts.push(Sdf::cuboid(
                Vec3::new(x - 0.5 * kw, bed - 0.03 * w - 0.3 * MM, -b - 1.0 * MM),
                Vec3::new(x + 0.5 * kw, bed + 1.0 * MM, b + 1.0 * MM),
            ));
            for s in seats {
                let (bore, thread) = metric::tapped_void(Vec3::new(x, bed - 0.03 * w, s.z), Vec3::NEG_Y, Metric::of(size), 2.0 * size * MM);
                cuts.push(bore);
                threads.push(thread);
            }
        }
    } else {
        let jaw = Sdf::rounded_box(Vec3::new(0.5 * (xr - t), 0.5 * top, 0.0), Vec3::new(-t - xr, top, w), edge);
        body = body | jaw;
        cuts.push(Sdf::cylinder(Vec3::new(-t, bed, -b - 1.0 * MM), Vec3::new(-t, bed, b + 1.0 * MM), 1.2 * MM));
        for h in v.plate_screw_holes() {
            let (bore, thread) =
                metric::tapped_void(Vec3::new(-t, h.x, h.y), Vec3::NEG_X, Metric::of(v.plate_screw), 1.8 * v.plate_screw * MM);
            cuts.push(bore);
            threads.push(thread);
        }
    }
    let slot_r = 0.5 * Metric::of(v.hold_down_bolt()).clearance_hole(metric::Fit::Medium);
    for s in v.hold_down_slots() {
        let out = s.y.signum() * (b + lw + 2.0 * MM);
        cuts.push(Sdf::extrude(Sdf2::slot(Vec2::new(s.x, s.y), Vec2::new(s.x, out), slot_r), Axis::Y, -MM, lh + 1.0 * MM));
    }
    cuts.push(Sdf::cylinder(Vec3::new(xf - fw - 1.0 * MM, ys, 0.0), Vec3::new(xf + 1.0 * MM, ys, 0.0), v.journal_radius() + 0.3 * MM));
    let kw = if v.jaw_width <= 125.0 { 14.0 } else { 18.0 } * MM;
    let kd = if v.jaw_width <= 125.0 { 4.0 } else { 5.0 } * MM;
    cuts.push(Sdf::cuboid(Vec3::new(xr - 1.0 * MM, -MM, -0.5 * kw), Vec3::new(xf + 1.0 * MM, kd, 0.5 * kw)));
    let (pivot, pr, pd) = v.pivot();
    cuts.push(Sdf::cylinder(pivot - Vec3::Y * 1.0 * MM, pivot + Vec3::Y * pd, pr));
    let solid = (body & Sdf::cuboid(Vec3::new(xr, 0.0, -w), Vec3::new(xf, 2.0 * top, w))) - Sdf::union_all(cuts);

    let fixed_x = if v.bolted_jaw { xr } else { -t };
    let mut hulls = vec![
        hull::cuboid(Vec3::new(xr, 0.0, -b - lw), Vec3::new(xf, lh, b + lw)),
        hull::cuboid(Vec3::new(fixed_x, 0.0, -b), Vec3::new(xf - fw, bed, -cw)),
        hull::cuboid(Vec3::new(fixed_x, 0.0, cw), Vec3::new(xf - fw, bed, b)),
        hull::cuboid(Vec3::new(xr, 0.0, -cw), Vec3::new(xf - fw, yf, cw)),
        hull::cuboid(Vec3::new(xf - fw, 0.0, -b), Vec3::new(xf, bed, b)),
    ];
    if !v.bolted_jaw {
        hulls.push(hull::cuboid(Vec3::new(xr, 0.0, -b), Vec3::new(-t, top, b)));
    } else {
        hulls.push(hull::cuboid(Vec3::new(xr, 0.0, -b), Vec3::new(xr + 0.06 * w, bed, b)));
    }
    (solid, threads, hulls)
}

fn heavy_body(v: &MachineVise) -> (Sdf, Vec<Shape>, Vec<hull::Hull>) {
    let w = v.width();
    let (bed, top, t) = (v.bed(), v.top(), v.plate_thickness_m());
    let (xr, xf, fw) = (v.rear(), v.front(), v.front_wall());
    let (yf, cw, ys) = (v.channel_floor(), v.channel_half(), v.spindle_height());
    let (cb, rh, lip) = (v.column_half(), v.rail_half(), v.lip());
    let foot_h = v.hold_down_height();
    let fh = 0.42 * w;
    let fillet = 0.04 * w;
    let edge = 1.5 * MM;
    let mid = 0.5 * (xr + xf);
    let foot = Sdf::rounded_box(Vec3::new(mid, 0.5 * foot_h, 0.0), Vec3::new(xf - xr, foot_h, 2.0 * fh), 0.3 * foot_h);
    let slot_r = 0.5 * Metric::of(v.hold_down_bolt()).clearance_hole(metric::Fit::Medium);
    let lug_len = 2.0 * slot_r + 0.1 * w;
    let lugs = Sdf::union_all(v.hold_down_slots().map(|s| {
        Sdf::rounded_box(
            Vec3::new(s.x, 0.5 * foot_h, 0.5 * s.y.signum() * (fh - 0.06 * w + s.y.abs() + slot_r + 0.05 * w)),
            Vec3::new(lug_len, foot_h, s.y.abs() + slot_r + 0.05 * w - fh + 0.06 * w),
            0.25 * foot_h,
        )
    }));
    let column = Sdf::rounded_box(Vec3::new(mid, 0.5 * (bed - lip), 0.0), Vec3::new(xf - xr, bed - lip, 2.0 * cb), edge);
    let rails = Sdf::rounded_box(Vec3::new(0.5 * (xr + xf), bed - 0.5 * lip, 0.0), Vec3::new(xf - xr, lip, 2.0 * rh), edge);
    let r = 0.02 * w;
    let outline = Sdf2::polygon(&[
        Vec2::new(xr, 0.0),
        Vec2::new(-t, 0.0),
        Vec2::new(-t, top),
        Vec2::new(-t - 0.45 * v.fixed_length(), top),
        Vec2::new(xr, bed + 0.1 * w),
    ])
    .offset(-r);
    let jaw = Sdf::extrude(outline, Axis::Z, -0.5 * w + r, 0.5 * w - r).offset(r);
    let boss_r = v.journal_radius() + 0.1 * w;
    let wall = Sdf::rounded_box(Vec3::new(xf - 0.5 * fw, 0.5 * (bed - lip), 0.0), Vec3::new(fw, bed - lip, 2.0 * cb), edge);
    let boss = Sdf::cylinder(Vec3::new(xf - fw, ys, 0.0), Vec3::new(xf, ys, 0.0), boss_r);
    let body = foot.smooth_union(lugs, fillet).smooth_union(column, fillet) | rails;
    let body = body.smooth_union(jaw, fillet).smooth_union(wall.smooth_union(boss, 0.5 * fillet), fillet);

    let mut threads = Vec::new();
    let mut cuts = vec![
        Sdf::cuboid(Vec3::new(-t - 0.01 * w, yf, -cw), Vec3::new(xf - fw, bed + 1.0 * MM, cw)),
        Sdf::cylinder(Vec3::new(-t, bed, -rh - 1.0 * MM), Vec3::new(-t, bed, rh + 1.0 * MM), 1.5 * MM),
        Sdf::cylinder(Vec3::new(xf - fw - 1.0 * MM, ys, 0.0), Vec3::new(xf + 1.0 * MM, ys, 0.0), v.journal_radius() + 0.3 * MM),
    ];
    for s in v.hold_down_slots() {
        let out = s.y.signum() * (s.y.abs() + slot_r + 0.2 * w);
        cuts.push(Sdf::extrude(Sdf2::slot(s, Vec2::new(s.x, out), slot_r), Axis::Y, -MM, foot_h + 1.0 * MM));
    }
    for h in v.plate_screw_holes() {
        let (bore, thread) = metric::tapped_void(Vec3::new(-t, h.x, h.y), Vec3::NEG_X, Metric::of(v.plate_screw), 1.8 * v.plate_screw * MM);
        cuts.push(bore);
        threads.push(thread);
    }
    let (pivot, pr, pd) = v.pivot();
    cuts.push(Sdf::cylinder(pivot - Vec3::Y * 1.0 * MM, pivot + Vec3::Y * pd, pr));
    let solid = (body & Sdf::cuboid(Vec3::new(xr, 0.0, -w), Vec3::new(xf, 2.0 * top, w))) - Sdf::union_all(cuts);

    let lug_hulls = v.hold_down_slots().map(|s| {
        let z = s.y.signum();
        let (z0, z1) = (z * fh, z * (s.y.abs() + slot_r + 0.05 * w));
        hull::cuboid(Vec3::new(s.x - 0.5 * lug_len, 0.0, z0.min(z1)), Vec3::new(s.x + 0.5 * lug_len, foot_h, z0.max(z1)))
    });
    let mut hulls = vec![
        hull::cuboid(Vec3::new(xr, 0.0, -fh), Vec3::new(xf, foot_h, fh)),
        hull::cuboid(Vec3::new(xr, 0.0, -cb), Vec3::new(xf, bed - lip, cb)),
        hull::cuboid(Vec3::new(-t, bed - lip, -rh), Vec3::new(xf - fw, bed, -cw)),
        hull::cuboid(Vec3::new(-t, bed - lip, cw), Vec3::new(xf - fw, bed, rh)),
        hull::cuboid(Vec3::new(xr, 0.0, -0.5 * w), Vec3::new(-t, bed + 0.1 * w, 0.5 * w)),
        hull::cuboid(Vec3::new(-t - 0.45 * v.fixed_length(), bed, -0.5 * w), Vec3::new(-t, top, 0.5 * w)),
        hull::transformed(&hull::cylinder(boss_r, 0.0, fw), Affine3A::from_translation(Vec3::new(xf - fw, ys, 0.0)) * along_x()),
    ];
    hulls.extend(lug_hulls);
    (solid, threads, hulls)
}

#[derive(Clone, Copy, Debug)]
pub struct ViseJaw {
    pub vise: MachineVise,
    pub fixed: bool,
}

impl ViseJaw {
    pub fn sample(rng: &mut Rng) -> Self {
        let vise = MachineVise::sample(rng);
        Self { fixed: vise.bolted_jaw && rng.chance(0.4), vise }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let v = &self.vise;
        let (paint, ground) = v.materials(rng);
        let (sdf, threads, hulls) = if self.fixed { fixed_jaw(v) } else { moving_jaw(v) };
        let shape = Mesher { cell: 0.8 * cell(v), tolerance: 0.12 }.mesh(&sdf);
        let (bed, top, t) = (v.bed(), v.top(), v.plate_thickness_m());
        let face = if self.fixed { -t } else { t };
        let faces = split_by(&shape, |c, n| {
            on_plane(c, n, Vec3::NEG_Y, bed)
                || on_plane(c, n, Vec3::Y, top)
                || on_plane(c, n, if self.fixed { Vec3::X } else { Vec3::NEG_X }, face * if self.fixed { 1.0 } else { -1.0 })
        });
        let what = if self.fixed { "Fixed jaw" } else { "Moving jaw" };
        let mut part = Part::new("vise_jaw", format!("{what} of a {}", v.name()));
        let painted = part.material(paint);
        let bright = part.material(ground);
        part.add(painted, &faces.0);
        part.add(bright, &faces.1);
        for s in &threads {
            part.add(bright, s);
        }
        part.hulls(hulls);
        part
    }
}

fn moving_jaw(v: &MachineVise) -> (Sdf, Vec<Shape>, Vec<hull::Hull>) {
    let w = v.width();
    let (bed, top, t) = (v.bed(), v.top(), v.plate_thickness_m());
    let lm = v.moving_length();
    let (x0, x1) = (t, t + lm);
    let half = if v.heavy() { 0.5 * w } else { 0.5 * v.body_width() };
    let (cw, ys, r) = (v.channel_half(), v.spindle_height(), v.thread_radius());
    let edge = 1.2 * MM;
    let slope = 0.35 * v.jaw_height * MM;
    let outline = Sdf2::polygon(&[
        Vec2::new(x0, bed),
        Vec2::new(x1, bed),
        Vec2::new(x1, top - slope),
        Vec2::new(x0 + 0.45 * lm, top),
        Vec2::new(x0, top),
    ])
    .offset(-edge);
    let mut jaw = Sdf::extrude(outline, Axis::Z, -half + edge, half - edge).offset(edge);
    let tongue_bottom = ys - r - 0.025 * w;
    let (t0, t1) = (x0 + 0.06 * lm, x1 - 0.06 * lm);
    let tongue = Sdf::rounded_box(
        Vec3::new(0.5 * (t0 + t1), 0.5 * (tongue_bottom + bed + 1.0 * MM), 0.0),
        Vec3::new(t1 - t0, bed + 1.0 * MM - tongue_bottom, 2.0 * (cw - 0.6 * MM)),
        2.0 * MM,
    );
    jaw = jaw.smooth_union(tongue, 0.01 * w);
    let mut hulls = vec![
        hull::cuboid(Vec3::new(x0, bed, -half), Vec3::new(x1, top - slope, half)),
        hull::cuboid(Vec3::new(x0, top - slope, -half), Vec3::new(x0 + 0.45 * lm, top, half)),
        hull::cuboid(Vec3::new(t0, tongue_bottom, -cw + 0.6 * MM), Vec3::new(t1, bed, cw - 0.6 * MM)),
    ];
    if v.heavy() {
        let (_, inner, bottom) = v.gib_seats();
        let skirt = 0.06 * w;
        for s in [-1.0f32, 1.0] {
            let z = s * (inner + 0.5 * skirt);
            jaw = jaw.smooth_union(
                Sdf::rounded_box(
                    Vec3::new(0.5 * (x0 + x1), 0.5 * (bottom + bed + 1.0 * MM), z),
                    Vec3::new(lm, bed + 1.0 * MM - bottom, skirt),
                    edge,
                ),
                0.01 * w,
            );
            let (za, zb) = (s * inner, s * (inner + skirt));
            hulls.push(hull::cuboid(Vec3::new(x0, bottom, za.min(zb)), Vec3::new(x1, bed, za.max(zb))));
        }
    }
    let clearance = 0.15 * MM;
    let mut cuts = vec![Sdf::cylinder(Vec3::new(t0 - 1.0 * MM, ys, 0.0), Vec3::new(t1 + 1.0 * MM, ys, 0.0), r + clearance + 0.2 * MM)];
    let mut threads = vec![nut_thread(v, t0, t1)];
    for h in v.plate_screw_holes() {
        let (bore, thread) = metric::tapped_void(Vec3::new(t, h.x, h.y), Vec3::X, Metric::of(v.plate_screw), 1.8 * v.plate_screw * MM);
        cuts.push(bore);
        threads.push(thread);
    }
    if v.heavy() {
        let (spacing, inner, bottom) = v.gib_seats();
        let size = gib_screw(v);
        for s in [-1.0f32, 1.0] {
            for dx in [-0.5, 0.5] {
                let at = Vec3::new(0.5 * (x0 + x1) + dx * spacing, bottom, s * (inner + 0.03 * w));
                let (bore, thread) = metric::tapped_void(at, Vec3::Y, Metric::of(size), 1.6 * size * MM);
                cuts.push(bore);
                threads.push(thread);
            }
        }
    }
    let jaw = jaw & Sdf::cuboid(Vec3::new(x0, 0.0, -w), Vec3::new(x1, 2.0 * top, w));
    (jaw - Sdf::union_all(cuts), threads, hulls)
}

pub fn gib_screw(v: &MachineVise) -> f32 {
    if v.jaw_width <= 125.0 { 6.0 } else { 8.0 }
}

fn nut_thread(v: &MachineVise, x0: f32, x1: f32) -> Shape {
    let (d, p) = v.thread;
    let (r, pitch) = (0.5 * d * MM, p * MM);
    let (lo, hi) = (r - 0.5 * pitch, r);
    let clearance = 0.15 * MM;
    let mut s = helical(pitch, 0.0, x1 - x0, 8, 48, true, |u, _| trapezoid(u, pitch, lo, hi, 0.08 * pitch) + clearance);
    let bore = r + clearance + 0.2 * MM;
    s.append(&metric::annulus(lo, bore, 0.0, false, 48));
    s.append(&metric::annulus(lo, bore, x1 - x0, true, 48));
    s.transformed(Affine3A::from_translation(Vec3::new(x0, v.spindle_height(), 0.0)) * along_x())
}

fn fixed_jaw(v: &MachineVise) -> (Sdf, Vec<Shape>, Vec<hull::Hull>) {
    let w = v.width();
    let half = 0.5 * v.body_width();
    let (bed, top, t) = (v.bed(), v.top(), v.plate_thickness_m());
    let (x0, x1) = (v.rear(), -t);
    let edge = 1.2 * MM;
    let back = 0.25 * v.jaw_height * MM;
    let outline =
        Sdf2::polygon(&[Vec2::new(x0, bed), Vec2::new(x1, bed), Vec2::new(x1, top), Vec2::new(x0 + back, top), Vec2::new(x0, top - back)])
            .offset(-edge);
    let block = Sdf::extrude(outline, Axis::Z, -half + edge, half - edge).offset(edge);
    let (size, seats, _) = v.fixed_jaw_screws();
    let kw = 0.12 * w;
    let key = Sdf::cuboid(
        Vec3::new(seats[0].x - 0.5 * kw + 0.05 * MM, bed - 0.03 * w, -half),
        Vec3::new(seats[0].x + 0.5 * kw - 0.05 * MM, bed + 1.0 * MM, half),
    );
    let m = Metric::of(size);
    let (cb_r, _) = m.counterbore();
    let mut cuts = vec![];
    for s in seats {
        cuts.push(Sdf::cylinder(
            s - Vec3::Y * (s.y - bed + 0.03 * w + 1.0 * MM),
            s + Vec3::Y * 1.0 * MM,
            0.5 * m.clearance_hole(metric::Fit::Medium),
        ));
        cuts.push(Sdf::cylinder(s, Vec3::new(s.x, top + 1.0 * MM, s.z), 0.5 * cb_r + 0.3 * MM));
    }
    let mut threads = Vec::new();
    for h in v.plate_screw_holes() {
        let (bore, thread) = metric::tapped_void(Vec3::new(-t, h.x, h.y), Vec3::NEG_X, Metric::of(v.plate_screw), 1.8 * v.plate_screw * MM);
        cuts.push(bore);
        threads.push(thread);
    }
    let hulls = vec![
        hull::cuboid(Vec3::new(x0, bed - 0.03 * w, -half), Vec3::new(x1, top - back, half)),
        hull::cuboid(Vec3::new(x0 + back, top - back, -half), Vec3::new(x1, top, half)),
    ];
    ((block | key) - Sdf::union_all(cuts), threads, hulls)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JawFace {
    Smooth,
    Serrated,
    Grooved,
    Stepped,
    Soft,
}

#[derive(Clone, Copy, Debug)]
pub struct ViseJawPlate {
    pub width: f32,
    pub height: f32,
    pub thickness: f32,
    pub screw: f32,
    pub spacing: f32,
    pub face: JawFace,
}

impl ViseJawPlate {
    pub fn sample(rng: &mut Rng) -> Self {
        let vise = MachineVise::sample(rng);
        let face = Self::sample_face(rng);
        Self::for_vise(&vise, face)
    }

    pub fn sample_face(rng: &mut Rng) -> JawFace {
        rng.weighted(&[
            (JawFace::Smooth, 4.0),
            (JawFace::Serrated, 2.0),
            (JawFace::Soft, 1.5),
            (JawFace::Grooved, 1.0),
            (JawFace::Stepped, 1.0),
        ])
    }

    pub fn for_vise(vise: &MachineVise, face: JawFace) -> Self {
        Self {
            width: vise.jaw_width,
            height: vise.jaw_height,
            thickness: vise.plate_thickness,
            screw: vise.plate_screw,
            spacing: vise.plate_screw_spacing() / MM,
            face,
        }
    }

    pub fn counterbore_depth(&self) -> f32 {
        low_head(self.screw) + 0.5 * MM
    }

    pub fn screw_seat(&self) -> f32 {
        self.face_x() - self.counterbore_depth()
    }

    fn face_x(&self) -> f32 {
        let t = self.thickness * MM;
        if self.face == JawFace::Serrated { t - 0.45 * SERRATION } else { t }
    }

    pub fn screw_holes(&self) -> [Vec2; 2] {
        let y = 0.5 * self.height * MM;
        let s = 0.5 * self.spacing * MM;
        [Vec2::new(y, -s), Vec2::new(y, s)]
    }

    pub fn step(&self) -> Option<(f32, f32)> {
        (self.face == JawFace::Stepped).then(|| ((0.25 * self.thickness).max(3.0) * MM, (0.18 * self.height).max(5.0) * MM))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (wd, h, t) = (self.width * MM, self.height * MM, self.thickness * MM);
        let m = Metric::of(self.screw);
        let (cb_d, _) = m.counterbore();
        let cbd = self.counterbore_depth();
        let hole_r = 0.5 * m.clearance_hole(metric::Fit::Medium);
        let serrated = self.face == JawFace::Serrated;
        let tooth = SERRATION;
        let flat_t = self.face_x();
        let edge = 0.5 * MM;
        let mut solid = Sdf::rounded_box(Vec3::new(0.5 * flat_t, 0.5 * h, 0.0), Vec3::new(flat_t, h, wd), edge);
        let mut cuts = Vec::new();
        for c in self.screw_holes() {
            cuts.push(Sdf::cylinder(Vec3::new(-MM, c.x, c.y), Vec3::new(t + 1.0 * MM, c.x, c.y), hole_r));
            cuts.push(Sdf::cylinder(Vec3::new(flat_t - cbd, c.x, c.y), Vec3::new(t + 1.0 * MM, c.x, c.y), 0.5 * cb_d + 0.3 * MM));
        }
        match self.face {
            JawFace::Grooved => {
                let depth = 0.35 * t;
                let y = 0.4 * h;
                let vee = Sdf::extrude(
                    Sdf2::polygon(&[
                        Vec2::new(t - depth, y),
                        Vec2::new(t + 1.0 * MM, y - depth - 1.0 * MM),
                        Vec2::new(t + 1.0 * MM, y + depth + 1.0 * MM),
                    ]),
                    Axis::Z,
                    -wd,
                    wd,
                );
                cuts.push(vee);
            }
            JawFace::Stepped => {
                let (depth, height) = self.step().expect("stepped");
                cuts.push(Sdf::cuboid(Vec3::new(t - depth, height, -wd), Vec3::new(t + 1.0 * MM, h + 1.0 * MM, wd)));
            }
            _ => {}
        }
        solid = solid - Sdf::union_all(cuts);
        let mut shape = Mesher { cell: (h / 70.0).clamp(0.45 * MM, 0.75 * MM), tolerance: 0.12 }.mesh(&solid);
        let (name, material) = match self.face {
            JawFace::Soft => ("soft, EN AW-6082", finish::aluminium(rng, Grain::U)),
            JawFace::Serrated => ("hardened, cross-serrated", finish::black_oxide(rng)),
            JawFace::Smooth if rng.chance(0.3) => ("hardened, ground, black oxide", finish::black_oxide(rng)),
            JawFace::Smooth => ("hardened, ground", finish::ground_steel(rng, Grain::U)),
            JawFace::Grooved => ("hardened, vee-grooved", finish::ground_steel(rng, Grain::U)),
            JawFace::Stepped => ("hardened, stepped", finish::ground_steel(rng, Grain::U)),
        };
        if serrated {
            shape.append(&serrations(wd, h, flat_t, tooth, &self.screw_holes(), 0.5 * cb_d + 1.2 * MM));
        }
        let mut part = Part::new(
            "vise_jaw_plate",
            format!(
                "Jaw plate {}×{}×{}, {name}, DIN 7984 {} screws",
                decimal(self.width, 2),
                decimal(self.height, 2),
                decimal(self.thickness, 2),
                m.name()
            ),
        );
        let slot = part.material(material);
        part.add(slot, &shape);
        part.hull(hull::cuboid(Vec3::new(0.0, 0.0, -0.5 * wd), Vec3::new(t, h, 0.5 * wd)));
        if matches!(self.face, JawFace::Smooth | JawFace::Serrated | JawFace::Soft) {
            part.symmetry(Symmetry::cyclic(Vec3::X, 2).transformed(Affine3A::from_translation(Vec3::new(0.0, 0.5 * h, 0.0))));
        }
        part
    }
}

const SERRATION: f32 = 1.6 * MM;

pub fn low_head(d: f32) -> f32 {
    (match d as u32 {
        0..=5 => 3.5,
        6 => 4.0,
        7..=8 => 5.0,
        9..=10 => 6.0,
        11..=12 => 7.0,
        _ => 9.0,
    }) * MM
}

fn serrations(width: f32, height: f32, face: f32, pitch: f32, holes: &[Vec2], clear: f32) -> Shape {
    let mut s = Shape::new();
    let rise = 0.45 * pitch;
    let (nz, ny) = ((width / pitch) as i32, (height / pitch) as i32);
    let (z0, y0) = (-0.5 * nz as f32 * pitch, 0.5 * (height - ny as f32 * pitch));
    for i in 0..nz {
        for j in 0..ny {
            let (z, y) = (z0 + i as f32 * pitch, y0 + j as f32 * pitch);
            let center = Vec2::new(y + 0.5 * pitch, z + 0.5 * pitch);
            if holes.iter().any(|h| h.distance(center) < clear + 0.7 * pitch) {
                continue;
            }
            let base = face - 0.05 * MM;
            let corners = [
                Vec3::new(base, y, z),
                Vec3::new(base, y + pitch, z),
                Vec3::new(base, y + pitch, z + pitch),
                Vec3::new(base, y, z + pitch),
            ];
            let apex = Vec3::new(face + rise, center.x, center.y);
            let a = s.vertex(apex, Vec2::new(center.y, center.x));
            let ids: Vec<u32> = corners.iter().map(|c| s.vertex(*c, Vec2::new(c.z, c.y))).collect();
            for k in 0..4 {
                s.triangle(a, ids[(k + 1) % 4], ids[k]);
            }
        }
    }
    s
}

#[derive(Clone, Copy, Debug)]
pub struct ViseSpindle {
    pub vise: MachineVise,
}

impl ViseSpindle {
    pub fn sample(rng: &mut Rng) -> Self {
        Self { vise: MachineVise::sample(rng) }
    }

    pub fn tip(&self) -> f32 {
        self.vise.plate_thickness_m() + 0.08 * self.vise.moving_length()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let v = &self.vise;
        let (d, p) = v.thread;
        let (r, pitch) = (0.5 * d * MM, p * MM);
        let w = v.width();
        let (rc, rj) = (v.collar_radius(), v.journal_radius());
        let x_tip = self.tip();
        let x_wall = v.front() - v.front_wall();
        let collar_w = 0.06 * w;
        let thread_end = x_wall - collar_w - 0.3 * MM;
        let x_out = v.front() + 0.3 * MM;
        let x_sq = v.square_start();
        let sq_len = v.square_length();
        let half_sq = 0.5 * v.square * MM;
        let (name, material) = match rng.below(3) {
            0 => ("C45, black oxide", finish::black_oxide(rng)),
            1 => ("C45, phosphated", finish::phosphated(rng)),
            _ => ("C45, bright", finish::machined_steel(rng, Grain::U)),
        };
        let mut part = Part::new(
            "vise_spindle",
            format!("Spindle Tr{}×{} of a {}, square {}, {name}", decimal(d, 2), decimal(p, 2), v.name(), decimal(v.square, 2)),
        );
        let steel = part.material(material);
        let lo = r - 0.5 * pitch;
        let len = thread_end - x_tip;
        let thread = helical(pitch, 0.0, len, 8, 48, false, |u, y| {
            trapezoid(u, pitch, lo, r, 0.08 * pitch).min(lo + 0.3 * pitch + y).min(lo + 0.3 * pitch + (len - y))
        });
        let frame = Affine3A::from_translation(Vec3::new(0.0, v.spindle_height(), 0.0)) * along_x();
        part.add(steel, &thread.transformed(frame * Affine3A::from_translation(Vec3::Y * x_tip)));
        let c = 0.6 * MM;
        let sq_r = half_sq * 1.25;
        let profile = rounded(
            &[
                Vec2::new(0.0, x_tip),
                Vec2::new(lo + 0.3 * pitch, x_tip),
                Vec2::new(lo + 0.3 * pitch, thread_end),
                Vec2::new(rc, thread_end),
                Vec2::new(rc, x_wall - 0.3 * MM),
                Vec2::new(rj, x_wall - 0.3 * MM),
                Vec2::new(rj, x_out),
                Vec2::new(rc, x_out),
                Vec2::new(rc, x_out + 0.08 * w - 1.0 * MM),
                Vec2::new(0.75 * sq_r.min(rj), x_out + 0.08 * w - 1.0 * MM),
                Vec2::new(0.75 * sq_r.min(rj), x_sq),
                Vec2::new(sq_r, x_sq),
                Vec2::new(sq_r, x_sq + sq_len),
                Vec2::new(0.0, x_sq + sq_len),
            ],
            &[
                Corner::Sharp,
                Corner::Sharp,
                Corner::Sharp,
                Corner::Chamfer(c),
                Corner::Chamfer(c),
                Corner::Sharp,
                Corner::Sharp,
                Corner::Chamfer(c),
                Corner::Chamfer(c),
                Corner::Fillet(0.5 * MM),
                Corner::Sharp,
                Corner::Chamfer(c),
                Corner::Chamfer(1.5 * c),
            ],
            false,
        );
        let first_square = profile.iter().position(|q| q.y >= x_sq - 1e-6 && q.x > 0.8 * sq_r).unwrap_or(profile.len());
        let body = radial(profile.len(), 64, false, |theta, i| {
            let q = profile[i];
            if i >= first_square && q.x > 0.0 { Vec2::new(q.x.min(polygon_radius(4, half_sq, PI / 4.0, theta)), q.y) } else { q }
        });
        part.add(steel, &body.transformed(frame));
        let pin_r = 0.12 * rc;
        let pin = revolve(
            &[
                Vec2::new(0.0, -rc + 0.1 * MM),
                Vec2::new(pin_r, -rc + 0.1 * MM),
                Vec2::new(pin_r, rc - 0.1 * MM),
                Vec2::new(0.0, rc - 0.1 * MM),
            ],
            16,
        );
        let pin_x = x_out + 0.04 * w - 0.5 * MM;
        part.add(steel, &pin.transformed(Affine3A::from_translation(Vec3::new(pin_x, v.spindle_height() + 0.02 * MM, 0.0))));
        part.hull(hull::transformed(&hull::cylinder(r, x_tip, thread_end), frame));
        part.hull(hull::transformed(&hull::cylinder(rc, thread_end, x_sq), frame));
        part.hull(hull::transformed(&hull::cylinder(half_sq * std::f32::consts::SQRT_2, x_sq, x_sq + sq_len), frame));
        part
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HandleStyle {
    Crank,
    Lever,
    TBar,
}

#[derive(Clone, Copy, Debug)]
pub struct ViseHandle {
    pub square: f32,
    pub style: HandleStyle,
    pub length: f32,
}

impl ViseHandle {
    pub fn sample(rng: &mut Rng) -> Self {
        let vise = MachineVise::sample(rng);
        Self::for_vise(&vise, rng)
    }

    pub fn for_vise(vise: &MachineVise, rng: &mut Rng) -> Self {
        let style = match vise.style {
            ViseStyle::Precision => rng.weighted(&[(HandleStyle::Crank, 2.0), (HandleStyle::Lever, 2.0), (HandleStyle::TBar, 0.5)]),
            ViseStyle::Heavy => rng.weighted(&[(HandleStyle::Crank, 1.0), (HandleStyle::Lever, 0.5), (HandleStyle::TBar, 2.0)]),
        };
        let length = match style {
            HandleStyle::TBar => vise.jaw_width * rng.range(&(1.9..2.5)),
            _ => vise.jaw_width * rng.range(&(1.3..1.7)),
        };
        Self { square: vise.square, style, length: length.min(380.0) }
    }

    pub fn socket_depth(&self) -> f32 {
        1.25 * self.square * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let sq = self.square * MM;
        let depth = self.socket_depth();
        let hub_r = 0.95 * sq;
        let hub_l = depth + 0.35 * sq;
        let reach = self.length * MM;
        let (finish_name, steel) = match (self.style, rng.below(3)) {
            (HandleStyle::TBar | HandleStyle::Lever, 0) => ("chrome plated", finish::chrome(rng)),
            (_, 1) => ("black", finish::black_paint(rng)),
            _ => ("black oxide", finish::black_oxide(rng)),
        };
        let what = match self.style {
            HandleStyle::Crank => "crank",
            HandleStyle::Lever => "lever",
            HandleStyle::TBar => "T-bar",
        };
        let mut part = Part::new(
            "vise_handle",
            format!("Vise handle, {what}, square {} socket, {} long, {finish_name}", decimal(self.square, 2), decimal(self.length, 2)),
        );
        let metal = part.material(steel.clone());
        let c = 0.06 * hub_r;
        let socket_r = 0.5 * sq + 0.15 * MM;
        let profile = [
            Vec2::new(socket_r * 1.1, 0.0),
            Vec2::new(hub_r - c, 0.0),
            Vec2::new(hub_r, c),
            Vec2::new(hub_r, hub_l - c),
            Vec2::new(hub_r - c, hub_l),
            Vec2::new(0.0, hub_l),
            Vec2::new(0.0, depth),
            Vec2::new(socket_r * 1.1, depth),
            Vec2::new(socket_r * 1.1, 0.0),
        ];
        let socket_rings = [6usize, 7, 8, 0];
        let hub = radial(profile.len(), 64, false, |theta, i| {
            let q = profile[i];
            if socket_rings.contains(&i) && q.x > 0.0 { Vec2::new(polygon_radius(4, socket_r, PI / 4.0, theta), q.y) } else { q }
        });
        part.add(metal, &hub.transformed(along_x()));
        part.hull(hull::transformed(&hull::cylinder(hub_r, 0.0, hub_l), along_x()));
        let arm_x = 0.55 * hub_l;
        match self.style {
            HandleStyle::Crank | HandleStyle::Lever => {
                let crank = self.style == HandleStyle::Crank;
                let (bar_t, bar_w) = (0.55 * hub_r, 0.85 * hub_r);
                let n = 10;
                let path: Vec<Vec3> = (0..=n)
                    .map(|k| {
                        let f = k as f32 / n as f32;
                        let out = if crank { 1.6 * hub_r * ((f - 0.7) / 0.3).clamp(0.0, 1.0).powi(2) } else { 0.0 };
                        Vec3::new(arm_x + out, 0.5 * hub_r + f * (reach - 0.5 * hub_r), 0.0)
                    })
                    .collect();
                let half: Vec<Vec2> = (0..=n).map(|k| Vec2::new(0.5 * bar_t, 0.5 * bar_w * (1.0 - 0.35 * k as f32 / n as f32))).collect();
                part.add(metal, &loft(&path, &half, 4.0, Vec3::X, 24));
                let end = *path.last().expect("arm");
                part.hull(vec![
                    Vec3::new(arm_x - 0.5 * bar_t, 0.0, -0.5 * bar_w),
                    Vec3::new(arm_x + 0.5 * bar_t, 0.0, 0.5 * bar_w),
                    Vec3::new(arm_x + 0.5 * bar_t, 0.0, -0.5 * bar_w),
                    Vec3::new(arm_x - 0.5 * bar_t, 0.0, 0.5 * bar_w),
                    end + Vec3::new(0.5 * bar_t, 0.0, 0.35 * bar_w),
                    end + Vec3::new(-0.5 * bar_t, 0.0, -0.35 * bar_w),
                    end + Vec3::new(-0.5 * bar_t, -0.1 * reach, 0.35 * bar_w),
                    end + Vec3::new(0.5 * bar_t, -0.1 * reach, -0.35 * bar_w),
                ]);
                if crank {
                    let grip_r = (0.9 * hub_r).clamp(11.0 * MM, 16.0 * MM);
                    let grip_l = (4.5 * grip_r).max(0.3 * reach).min(110.0 * MM);
                    let x0 = end.x + 0.5 * bar_t;
                    let pin = crate::mesh::cylinder(0.35 * grip_r, x0 - 1.0 * MM, x0 + grip_l + 3.0 * MM, 0.5 * MM, 24);
                    let at_end = Affine3A::from_translation(Vec3::new(0.0, end.y, 0.0)) * along_x();
                    part.add(metal, &pin.transformed(at_end));
                    let link = part.joint("grip", Joint::revolute("grip", 0, 0, Vec3::X, Vec3::new(0.0, end.y, 0.0), -PI..PI));
                    let (_, plastic) = grip_plastic(rng);
                    let grip = part.material_on(link, plastic);
                    let barrel: Vec<Vec2> = (0..=12)
                        .map(|k| {
                            let f = k as f32 / 12.0;
                            Vec2::new(grip_r * (0.86 + 0.14 * (PI * f).sin()), x0 + 0.5 * MM + f * grip_l)
                        })
                        .collect();
                    let mut profile = vec![Vec2::new(0.36 * grip_r, x0 + 0.5 * MM)];
                    profile.extend(barrel);
                    profile.push(Vec2::new(0.0, x0 + grip_l + 0.5 * MM));
                    let corners: Vec<Corner> = (0..profile.len())
                        .map(|i| if i == 1 || i == profile.len() - 2 { Corner::Fillet(0.3 * grip_r) } else { Corner::Sharp })
                        .collect();
                    part.add(grip, &revolve(&rounded(&profile, &corners, false), 40).transformed(at_end));
                    part.hull_on(link, hull::transformed(&hull::cylinder(grip_r, x0, x0 + grip_l + 0.5 * MM), at_end));
                } else {
                    let ball_r = (0.75 * hub_r).max(10.0 * MM);
                    part.add(metal, &sphere(ball_r, 40).transformed(Affine3A::from_translation(end + Vec3::Y * 0.6 * ball_r)));
                    part.hull(hull::transformed(
                        &hull::cylinder(ball_r, -ball_r, ball_r),
                        Affine3A::from_translation(end + Vec3::Y * 0.6 * ball_r),
                    ));
                }
            }
            HandleStyle::TBar => {
                let bar_r = (0.32 * sq).max(5.0 * MM);
                let boss_r = 2.0 * bar_r;
                let boss = crate::mesh::cylinder(boss_r, -boss_r, boss_r, 0.8 * MM, 40)
                    .transformed(Affine3A::from_translation(Vec3::new(hub_l + 0.6 * boss_r, 0.0, 0.0)) * super::along_z());
                part.add(metal, &boss);
                part.hull(hull::transformed(
                    &hull::cylinder(boss_r, -boss_r, boss_r),
                    Affine3A::from_translation(Vec3::new(hub_l + 0.6 * boss_r, 0.0, 0.0)) * super::along_z(),
                ));
                let ball_r = 1.7 * bar_r;
                let half = 0.5 * reach;
                let slide = half - boss_r - 2.0 * ball_r;
                let link = part.joint("bar", Joint::prismatic("bar", 0, 0, Vec3::Y, -slide..slide).held());
                let rod = part.material_on(link, steel);
                let bx = hub_l + 0.6 * boss_r;
                let bar = crate::mesh::cylinder(bar_r, -half + ball_r, half - ball_r, 0.3 * MM, segments_for(bar_r));
                part.add(rod, &bar.transformed(Affine3A::from_translation(Vec3::new(bx, 0.0, 0.0))));
                for s in [-1.0f32, 1.0] {
                    let at = Vec3::new(bx, s * (half - ball_r), 0.0);
                    part.add(rod, &sphere(ball_r, 40).transformed(Affine3A::from_translation(at)));
                    part.hull_on(link, hull::transformed(&hull::cylinder(ball_r, -ball_r, ball_r), Affine3A::from_translation(at)));
                }
                part.hull_on(
                    link,
                    hull::transformed(
                        &hull::cylinder(bar_r, -half + ball_r, half - ball_r),
                        Affine3A::from_translation(Vec3::new(bx, 0.0, 0.0)),
                    ),
                );
            }
        }
        part
    }
}

#[derive(Clone, Copy, Debug)]
pub struct ViseSwivelBase {
    pub vise: MachineVise,
}

impl ViseSwivelBase {
    pub fn sample(rng: &mut Rng) -> Self {
        Self { vise: MachineVise::sample(rng) }
    }

    pub fn radius(&self) -> f32 {
        let w = self.vise.width();
        if self.vise.heavy() { 0.62 * w } else { 0.5 * w + (0.12 * w).max(13.0 * MM) + 0.04 * w }
    }

    pub fn height(&self) -> f32 {
        let (_, _, c, h) = t_slot(self.vise.hold_down_bolt());
        (0.2 * self.vise.width()).max(c + h + 7.0 * MM)
    }

    pub fn slot_radius(&self) -> f32 {
        self.vise.hold_down_slots()[1].y.abs()
    }

    pub fn lug_slots(&self) -> [Vec2; 2] {
        let z = self.radius() + 0.12 * self.vise.width();
        [Vec2::new(0.0, -z), Vec2::new(0.0, z)]
    }

    pub fn lug_height(&self) -> f32 {
        0.45 * self.height()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let v = &self.vise;
        let (rb, hb) = (self.radius(), self.height());
        let (a, b, c, h) = t_slot(v.hold_down_bolt());
        let rt = self.slot_radius();
        let (_, pr, pd) = v.pivot();
        let e = 0.8 * MM;
        let neck_bottom = hb - (h - c);
        let head_bottom = neck_bottom - c;
        let profile = rounded(
            &[
                Vec2::new(0.0, 0.0),
                Vec2::new(rb, 0.0),
                Vec2::new(rb, hb),
                Vec2::new(rt + 0.5 * a, hb),
                Vec2::new(rt + 0.5 * a, neck_bottom),
                Vec2::new(rt + 0.5 * b, neck_bottom),
                Vec2::new(rt + 0.5 * b, head_bottom),
                Vec2::new(rt - 0.5 * b, head_bottom),
                Vec2::new(rt - 0.5 * b, neck_bottom),
                Vec2::new(rt - 0.5 * a, neck_bottom),
                Vec2::new(rt - 0.5 * a, hb),
                Vec2::new(pr - 0.15 * MM, hb),
                Vec2::new(pr - 0.15 * MM, hb + pd - 0.5 * MM),
                Vec2::new(0.0, hb + pd - 0.5 * MM),
            ],
            &[
                Corner::Sharp,
                Corner::Chamfer(e),
                Corner::Chamfer(e),
                Corner::Chamfer(0.5 * e),
                Corner::Sharp,
                Corner::Sharp,
                Corner::Fillet(0.5 * e),
                Corner::Fillet(0.5 * e),
                Corner::Sharp,
                Corner::Sharp,
                Corner::Chamfer(0.5 * e),
                Corner::Fillet(1.0 * MM),
                Corner::Chamfer(e),
            ],
            false,
        );
        let plate = revolve(&profile, segments_for(rb).max(128));
        let (paint, ground) = v.materials(rng);
        let mut part = Part::new("vise_swivel_base", format!("Swivel base Ø{} for a {}", decimal(2.0 * rb / MM, 2), v.name()));
        let painted = part.material(paint);
        let bright = part.material(ground);
        let faces = split_by(&plate, |c, n| on_plane(c, n, Vec3::Y, hb) || on_plane(c, n, Vec3::NEG_Y, 0.0));
        part.add(painted, &faces.0);
        part.add(bright, &faces.1);
        let lug_h = self.lug_height();
        let slot_r = 0.5 * Metric::of(v.hold_down_bolt()).clearance_hole(metric::Fit::Medium);
        let lug_w = 2.0 * slot_r + 0.12 * v.width();
        for s in self.lug_slots() {
            let z_out = s.y.abs() + slot_r + 0.06 * v.width();
            let solid =
                Sdf::rounded_box(
                    Vec3::new(0.0, 0.5 * lug_h, s.y.signum() * 0.5 * (0.8 * rb + z_out)),
                    Vec3::new(lug_w, lug_h, z_out - 0.8 * rb),
                    2.0 * MM,
                ) - Sdf::extrude(Sdf2::slot(s, Vec2::new(0.0, s.y.signum() * (z_out + 5.0 * MM)), slot_r), Axis::Y, -MM, lug_h + 1.0 * MM);
            let lug = Mesher { cell: 1.0 * MM, tolerance: 0.12 }.mesh(&solid);
            let faces = split_by(&lug, |c, n| on_plane(c, n, Vec3::NEG_Y, 0.0) || on_plane(c, n, Vec3::Y, lug_h));
            part.add(painted, &faces.0);
            part.add(bright, &faces.1);
            let (z0, z1) = (s.y.signum() * 0.8 * rb, s.y.signum() * z_out);
            part.hull(hull::cuboid(Vec3::new(-0.5 * lug_w, 0.0, z0.min(z1)), Vec3::new(0.5 * lug_w, lug_h, z0.max(z1))));
        }
        let ink = part.material(Material::plastic(Vec3::splat(0.02), 0.6));
        let mut ticks = Shape::new();
        let outer = rb - 1.5 * MM;
        let slot_a = a;
        for k in 0..72 {
            let a = TAU * k as f32 / 72.0;
            let long = if k % 9 == 0 {
                0.6
            } else if k % 3 == 0 {
                0.45
            } else {
                0.28
            };
            let len = long * (rb - rt - 0.5 * slot_a).max(3.0 * MM);
            let tick = cuboid(Vec3::new(outer - len, hb - 0.02 * MM, -0.3 * MM), Vec3::new(outer, hb + 0.04 * MM, 0.3 * MM));
            ticks.append_at(&tick, Affine3A::from_rotation_y(a));
        }
        part.add(ink, &ticks);
        part.hull(hull::cylinder(rb, 0.0, head_bottom));
        part.hulls(hull::ring(rt + 0.5 * b, rb, head_bottom, hb, 8));
        part.hull(hull::cylinder(rt - 0.5 * b, head_bottom, hb));
        part.hull(hull::cylinder(pr, hb, hb + pd - 0.5 * MM));
        part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
        part
    }
}

fn t_slot(d: f32) -> (f32, f32, f32, f32) {
    let (a, b, c, h) = crate::families::screws::t_slot_profile(d);
    (a * MM, b * MM, c * MM, h * MM)
}

pub fn vise_body(rng: &mut Rng) -> Part {
    ViseBody::sample(rng).build(rng)
}

pub fn vise_jaw(rng: &mut Rng) -> Part {
    ViseJaw::sample(rng).build(rng)
}

pub fn vise_jaw_plate(rng: &mut Rng) -> Part {
    ViseJawPlate::sample(rng).build(rng)
}

pub fn vise_spindle(rng: &mut Rng) -> Part {
    ViseSpindle::sample(rng).build(rng)
}

pub fn vise_handle(rng: &mut Rng) -> Part {
    ViseHandle::sample(rng).build(rng)
}

pub fn vise_swivel_base(rng: &mut Rng) -> Part {
    ViseSwivelBase::sample(rng).build(rng)
}
