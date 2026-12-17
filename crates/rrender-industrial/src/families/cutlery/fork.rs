use glam::{Affine3A, Quat, Vec3};
use rrender_model::{Material, Rng, Symmetry};

use super::Size;
use super::grip::{Grip, GripStock, Mount};
use super::handle::{Handle, Pattern, domes};
use super::metal::{self, Plating};
use super::shape::{
    Curve, Ease, Layout, SMOOTH_CREASE, Span, Surface, body_rows, clustered_columns, extend_span, hulls_of, ring, rounded_end, skin,
};
use crate::Part;
use crate::finish::Grain;
use crate::mesh::smoothstep;
use crate::metric::MM;
use crate::text;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ForkStyle {
    Flatware,
    Hafted,
    Riveted,
    Wood,
    Disposable,
}

#[derive(Clone, Debug)]
pub struct Fork {
    pub style: ForkStyle,
    pub size: Size,
    pub handle: Handle,
    pub length: f32,
    pub tines: u32,
    pub head: f32,
    pub tine_length: f32,
    pub tine_root: f32,
    pub tine_tip: f32,
    pub gap_radius: f32,
    pub thick_root: f32,
    pub thick_tip: f32,
    pub drop: f32,
    pub rake: f32,
    pub cup: f32,
    pub neck_length: f32,
    pub grip: Option<Grip>,
    pub plating: Plating,
}

fn fork_size(rng: &mut Rng, style: ForkStyle) -> Size {
    match style {
        ForkStyle::Disposable => Size::Table,
        ForkStyle::Wood => rng.weighted(&[(Size::Table, 2.0), (Size::Serving, 3.0), (Size::Small, 1.0)]),
        _ => rng.weighted(&[(Size::Table, 5.0), (Size::Small, 3.0), (Size::Serving, 1.0)]),
    }
}

impl Fork {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = rng.weighted(&[
            (ForkStyle::Flatware, 8.0),
            (ForkStyle::Hafted, 1.8),
            (ForkStyle::Riveted, 1.6),
            (ForkStyle::Wood, 1.0),
            (ForkStyle::Disposable, 0.7),
        ]);
        let size = fork_size(rng, style);
        let (lo, hi) = size.fork_length();
        let length = rng.range(&(lo..hi)) * MM;
        let k = length / (195.0 * MM);
        let pattern = match style {
            ForkStyle::Wood | ForkStyle::Disposable | ForkStyle::Hafted | ForkStyle::Riveted => Pattern::Modern,
            ForkStyle::Flatware => Pattern::sample(rng),
        };
        let tines = fork_tines(rng, style, size, pattern);
        let head = sample_head(rng, style, tines, k);
        let tine_length = rng.range(&(0.2..0.27)) * length.min(205.0 * MM);
        let neck_length = rng.range(&(0.09..0.14)) * length;
        let head_length = tine_length + rng.range(&(16.0..24.0)) * MM * k.sqrt() + neck_length;
        let handle_length = length - head_length;
        let mut handle = Handle::sample(rng, pattern, handle_length, k);
        let (grip, plating) = match style {
            ForkStyle::Hafted => {
                let stock = *rng.choose(&[GripStock::Bone, GripStock::Bone, GripStock::Horn, GripStock::Pearl, GripStock::Ebony]);
                let (width, thick) = (rng.range(&(15.0..20.0)) * MM, rng.range(&(8.0..12.0)) * MM);
                let g = Grip::sample(rng, stock, Mount::Collar, handle_length, width, thick);
                (Some(g), rng.weighted(&[(Plating::SilverPlate, 3.0), (Plating::AgedSilver, 3.0), (Plating::SatinStainless, 1.0)]))
            }
            ForkStyle::Riveted => {
                let stock = *rng.choose(&[GripStock::Pakka, GripStock::Ebony, GripStock::Wood, GripStock::Resin, GripStock::Horn]);
                let (width, thick) = (rng.range(&(17.0..23.0)) * MM, rng.range(&(10.0..14.0)) * MM);
                let mount = Mount::Rivets(*rng.choose(&[2, 3]));
                let g = Grip::sample(rng, stock, mount, handle_length, width, thick);
                (Some(g), Plating::SatinStainless)
            }
            _ => (None, sample_plating(rng, pattern, style)),
        };
        if style == ForkStyle::Wood {
            handle.thick_end = rng.range(&(3.5..6.0)) * MM;
            handle.thick_waist = rng.range(&(4.5..7.0)) * MM;
            handle.thick_neck = rng.range(&(4.5..7.0)) * MM;
            handle.edge = rng.range(&(1.8..3.0)) * MM;
            handle.crown = 0.35;
        } else if style == ForkStyle::Disposable {
            handle.thick_end = rng.range(&(1.2..2.2)) * MM;
            handle.thick_waist = rng.range(&(1.5..2.5)) * MM;
            handle.thick_neck = rng.range(&(1.8..3.0)) * MM;
            handle.edge = rng.range(&(0.4..0.7)) * MM;
        }
        let (thick_root, thick_tip) = sample_tine_thickness(rng, style);
        Self {
            style,
            size,
            handle,
            length,
            tines,
            head,
            tine_length,
            tine_root: head / (tines as f32 + (tines as f32 - 1.0) * rng.range(&(0.28..0.46))),
            tine_tip: rng.range(&(0.48..0.7)),
            gap_radius: rng.range(&(1.0..1.8)) * MM,
            thick_root,
            thick_tip,
            drop: rng.range(&(3.0..7.5)) * MM * k.sqrt(),
            rake: rng.range(&(4.0..9.0)) * MM,
            cup: rng.range(&(0.3..1.2)) * MM,
            neck_length,
            grip,
            plating,
        }
    }

    pub fn root_x(&self) -> f32 {
        self.length - self.tine_length
    }

    fn head_plan(&self) -> Curve {
        let h = self.handle.length;
        let root = self.root_x();
        let mut keys = self.handle.tail_keys();
        keys.extend([
            (h + 0.45 * (root - h), 0.46 * self.head),
            (root - 0.22 * (root - h), 0.86 * self.head),
            (root, self.head),
            (self.length, 0.9 * self.head),
        ]);
        Curve::new(&keys)
    }

    fn camber(&self) -> Curve {
        let h = self.handle.length;
        let root = self.root_x();
        Curve::new(&[
            (0.0, self.handle.lift),
            (0.32 * h, 0.15 * self.handle.lift),
            (0.92 * h, -0.2 * self.drop),
            (root - 0.5 * (root - h), -0.75 * self.drop),
            (root, -self.drop),
            (self.length - 0.45 * self.tine_length, -0.9 * self.drop + 0.4 * self.rake),
            (self.length, -self.drop + self.rake),
        ])
    }

    fn thickness(&self) -> Curve {
        let h = self.handle.length;
        Curve::new(&[
            (0.0, self.handle.thick_end),
            (0.55 * h, self.handle.thick_waist),
            (h, self.handle.thick_neck),
            (self.root_x(), self.thick_root),
            (self.length - 0.35 * self.tine_length, 0.75 * self.thick_root + 0.25 * self.thick_tip),
            (self.length, self.thick_tip),
        ])
    }

    fn surface(&self) -> ForkSurface<'_> {
        ForkSurface { fork: self, head_plan: self.head_plan(), camber: self.camber(), thickness: self.thickness() }
    }

    fn body_xs(&self) -> Vec<f32> {
        let h = self.handle.length;
        let root = self.root_x();
        let mut xs = Vec::new();
        let relief = self.handle.has_relief();
        extend_span(&mut xs, 0.0, 0.14 * h, if relief { 60 } else { 16 }, Ease::Start);
        extend_span(&mut xs, 0.14 * h, 0.82 * h, if relief { 170 } else { 42 }, Ease::Even);
        extend_span(&mut xs, 0.82 * h, h, if relief { 50 } else { 14 }, Ease::Even);
        extend_span(&mut xs, h, root, 34, Ease::Even);
        xs
    }

    pub fn tine_centers(&self) -> Vec<f32> {
        let n = self.tines as f32;
        let pitch = (self.head - self.tine_root) / (n - 1.0).max(1.0);
        (0..self.tines).map(|i| (i as f32 - 0.5 * (n - 1.0)) * pitch).collect()
    }

    fn layout(&self) -> (Layout, Vec<f32>) {
        let surface = self.surface();
        let root = self.root_x();
        let hw = surface.half_width(root);
        let edge = surface.edge(root);
        let inner = hw - edge;
        let centers = self.tine_centers();
        let pitch = if centers.len() > 1 { centers[1] - centers[0] } else { self.head };
        let per = clustered_columns(if self.handle.has_relief() { 11 } else { 7 }, 0.55);
        let mut columns: Vec<f32> = Vec::new();
        for (i, c) in centers.iter().enumerate() {
            let lo = if i == 0 { -inner } else { c - 0.5 * pitch };
            let hi = if i == centers.len() - 1 { inner } else { c + 0.5 * pitch };
            for (k, &p) in per.iter().enumerate() {
                if i > 0 && k == 0 {
                    continue;
                }
                columns.push((lo + (hi - lo) * 0.5 * (p + 1.0)) / inner);
            }
        }
        (Layout { columns, arc: 5 }, per)
    }

    fn gap(&self, x: f32) -> f32 {
        let root = self.root_x();
        let u = ((x - root) / self.tine_length).clamp(0.0, 1.0);
        let tine = self.tine_root * (1.0 - (1.0 - self.tine_tip) * u.powf(0.7));
        let n = self.tines as f32;
        let full = 0.5 * (self.head - self.tine_root) / (n - 1.0).max(1.0) + 0.5 * (self.tine_root - tine);
        let r = self.gap_radius;
        let t = ((x - root) / r).clamp(0.0, 1.0);
        full * (1.0 - (1.0 - t) * (1.0 - t)).max(0.0).sqrt().max(if x > root { 0.02 } else { 0.0 })
    }

    fn tine_rows(&self, surface: &ForkSurface, layout: &Layout, per: &[f32]) -> Vec<Vec<Vec<Vec3>>> {
        let root = self.root_x();
        let tip = self.length;
        let centers = self.tine_centers();
        let n = centers.len();
        let tine_layout = Layout { columns: per.to_vec(), arc: layout.arc };
        let mut xs = Vec::new();
        extend_span(&mut xs, root, root + self.gap_radius, 10, Ease::Start);
        extend_span(&mut xs, root + self.gap_radius, tip - 3.5 * MM, 40, Ease::Even);
        extend_span(&mut xs, tip - 3.5 * MM, tip, 14, Ease::End);
        let last = tip - 1e-5;
        centers
            .iter()
            .enumerate()
            .map(|(i, &c)| {
                xs.iter()
                    .map(|&x| {
                        let x = x.min(last);
                        let hw = surface.half_width(x);
                        let scale = surface.tine_spread(x);
                        let g = self.gap(x);
                        let cz = c * scale;
                        let ext = 0.5 * (self.head - self.tine_root) / (n as f32 - 1.0).max(1.0);
                        let z0 = if i == 0 { -hw } else { cz - ext * scale.max(0.2) + g };
                        let z1 = if i == n - 1 { hw } else { cz + ext * scale.max(0.2) - g };
                        let tip_u = rounded_end(tip - x, self.tine_tip_length(), 2.1).max(0.02);
                        let z0 = cz + (z0 - cz) * tip_u;
                        let z1 = cz + (z1 - cz) * tip_u;
                        let round = surface.tine_round(x);
                        let ramp = smoothstep(root, root + 2.0 * self.gap_radius, x);
                        let body_edge = surface.edge(x);
                        let r0 = if i == 0 { body_edge.min(0.48 * (z1 - z0)) } else { (ramp * round).min(0.48 * (z1 - z0)) };
                        let r1 = if i == n - 1 { body_edge.min(0.48 * (z1 - z0)) } else { (ramp * round).min(0.48 * (z1 - z0)) };
                        ring(surface, x, Span { z0, z1, r0, r1 }, &tine_layout)
                    })
                    .collect()
            })
            .collect()
    }

    fn tine_tip_length(&self) -> f32 {
        (3.0 * self.tine_root).min(0.35 * self.tine_length)
    }

    fn add_metal_body(&self, part: &mut Part, metal_slot: usize) {
        let surface = self.surface();
        let (layout, per) = self.layout();
        let first = if self.grip.is_some() { self.handle.length - 3.0 * MM } else { 0.0 };
        let mut xs = self.body_xs();
        if first > 0.0 {
            xs.retain(|&x| x >= first);
        }
        let rows = body_rows(&surface, &xs, &layout);
        let tines = self.tine_rows(&surface, &layout, &per);
        let mut shape = skin(&rows, true, false);
        for t in &tines {
            shape.append(&skin(t, false, true));
        }
        part.add_creased(metal_slot, &shape.outward(), SMOOTH_CREASE);
        part.hulls(hulls_of(&rows, 10));
        for t in &tines {
            part.hulls(hulls_of(t, 16));
        }
        if self.grip.is_none() {
            self.add_stamp(part, &surface);
        }
        if let super::handle::Border::Beads { radius, .. } = self.handle.border {
            part.add(metal_slot, &domes(&self.handle.bead_points(), &surface, radius, 0.7 * radius));
        }
    }

    fn add_stamp(&self, part: &mut Part, surface: &ForkSurface) {
        let x = 0.32 * self.handle.length;
        let y = surface.mid(x, 0.0) - 0.5 * surface.thick(x, 0.0) - 0.05 * MM;
        let at = Affine3A::from_translation(Vec3::new(x, y, 0.0)) * Affine3A::from_quat(Quat::from_rotation_x(std::f32::consts::PI));
        let ink = part.material(metal::stamp_ink());
        part.add(ink, &text::marking(&[self.plating.stamp().to_string()], 1.5 * MM, at));
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (body_mat, name) = fork_material(self, rng);
        let mut part = Part::new("fork", self.title(&name));
        let m = part.material(body_mat.clone());
        if let Some(grip) = &self.grip {
            let stock = grip.stock.material(rng);
            grip.build(&mut part, stock, m);
        }
        self.add_metal_body(&mut part, m);
        part.symmetry(Symmetry::none());
        part
    }

    fn title(&self, material: &str) -> String {
        let pattern = match self.style {
            ForkStyle::Flatware => self.handle.pattern.name().to_string(),
            ForkStyle::Hafted => format!("{}-handled", self.grip.as_ref().map_or("", |g| g.stock.name())),
            ForkStyle::Riveted => format!("riveted {}", self.grip.as_ref().map_or("", |g| g.stock.name())),
            ForkStyle::Wood => "carved".to_string(),
            ForkStyle::Disposable => "disposable".to_string(),
        };
        format!("{} {:.0} mm, {} tines, {pattern}, {material}", self.size.fork_name(), self.length / MM, self.tines)
    }
}

fn fork_tines(rng: &mut Rng, style: ForkStyle, size: Size, pattern: Pattern) -> u32 {
    match style {
        ForkStyle::Wood => *rng.choose(&[2, 3, 3, 4]),
        ForkStyle::Disposable => *rng.choose(&[3, 4, 4]),
        ForkStyle::Hafted => *rng.choose(&[2, 3, 3, 4]),
        _ if size == Size::Small => {
            if rng.chance(0.5) {
                3
            } else {
                4
            }
        }
        _ if size == Size::Serving => *rng.choose(&[2, 3, 4]),
        _ if pattern == Pattern::Modern => {
            if rng.chance(0.85) {
                4
            } else {
                3
            }
        }
        _ => {
            if rng.chance(0.8) {
                4
            } else {
                3
            }
        }
    }
}

fn sample_head(rng: &mut Rng, style: ForkStyle, tines: u32, k: f32) -> f32 {
    let base = match (style, tines) {
        (ForkStyle::Disposable, _) => rng.range(&(23.0..28.0)),
        (ForkStyle::Wood, 2) => rng.range(&(14.0..24.0)),
        (ForkStyle::Wood, _) => rng.range(&(25.0..36.0)),
        (_, 2) => rng.range(&(11.0..18.0)),
        (_, 3) => rng.range(&(18.0..25.0)),
        _ => rng.range(&(23.0..29.0)),
    };
    base * MM * k.sqrt()
}

fn sample_tine_thickness(rng: &mut Rng, style: ForkStyle) -> (f32, f32) {
    match style {
        ForkStyle::Wood => (rng.range(&(2.5..4.0)) * MM, rng.range(&(1.2..2.0)) * MM),
        ForkStyle::Disposable => (rng.range(&(1.2..2.0)) * MM, rng.range(&(0.8..1.2)) * MM),
        _ => (rng.range(&(1.7..2.7)) * MM, rng.range(&(0.7..1.15)) * MM),
    }
}

fn sample_plating(rng: &mut Rng, pattern: Pattern, style: ForkStyle) -> Plating {
    if style != ForkStyle::Flatware {
        return Plating::SatinStainless;
    }
    match pattern {
        Pattern::Modern => rng.weighted(&[
            (Plating::MirrorStainless, 5.0),
            (Plating::SatinStainless, 4.0),
            (Plating::GoldTone, 1.0),
            (Plating::BlackTone, 1.0),
            (Plating::CopperTone, 0.5),
        ]),
        Pattern::Bistro => rng.weighted(&[(Plating::MirrorStainless, 3.0), (Plating::SatinStainless, 4.0), (Plating::Pewter, 1.0)]),
        Pattern::Hammered => rng.weighted(&[
            (Plating::SatinStainless, 3.0),
            (Plating::MirrorStainless, 2.0),
            (Plating::GoldTone, 1.0),
            (Plating::Pewter, 1.0),
        ]),
        Pattern::Reed => rng.weighted(&[(Plating::MirrorStainless, 3.0), (Plating::SilverPlate, 3.0)]),
        _ => rng.weighted(&[
            (Plating::SilverPlate, 4.0),
            (Plating::AgedSilver, 3.0),
            (Plating::MirrorStainless, 2.0),
            (Plating::GoldTone, 0.5),
            (Plating::Pewter, 0.7),
        ]),
    }
}

fn fork_material(fork: &Fork, rng: &mut Rng) -> (Material, String) {
    match fork.style {
        ForkStyle::Wood => {
            let (name, m) = metal::pale_wood(rng, Grain::V);
            (m, name.to_string())
        }
        ForkStyle::Disposable => {
            let c = if rng.chance(0.7) { Vec3::splat(rng.range(&(0.8..0.92))) } else { Vec3::splat(rng.range(&(0.02..0.05))) };
            (Material::plastic(c, rng.range(&(0.2..0.5))), "plastic".to_string())
        }
        _ => {
            let mat = metal::plating(rng, fork.plating, Grain::V);
            (mat, fork.plating.name().to_string())
        }
    }
}

pub fn fork(rng: &mut Rng) -> Part {
    Fork::sample(rng).build(rng)
}

struct ForkSurface<'a> {
    fork: &'a Fork,
    head_plan: Curve,
    camber: Curve,
    thickness: Curve,
}

impl ForkSurface<'_> {
    fn tine_spread(&self, x: f32) -> f32 {
        let f = self.fork;
        let root = f.root_x();
        let u = ((x - root) / f.tine_length).clamp(0.0, 1.0);
        1.0 - 0.06 * u
    }

    fn tine_round(&self, x: f32) -> f32 {
        let f = self.fork;
        let u = ((x - f.root_x()) / f.tine_length).clamp(0.0, 1.0);
        (0.42 + 0.3 * u) * self.thickness.at(x)
    }
}

impl Surface for ForkSurface<'_> {
    fn half_width(&self, x: f32) -> f32 {
        let f = self.fork;
        if x < f.handle.length { f.handle.half_width(x) } else { 0.5 * self.head_plan.at(x) }
    }

    fn mid(&self, x: f32, z: f32) -> f32 {
        let f = self.fork;
        let cup = smoothstep(f.handle.length, f.root_x(), x) * f.cup;
        let s = z / (0.5 * f.head);
        self.camber.at(x) + cup * s * s
    }

    fn thick(&self, x: f32, z: f32) -> f32 {
        let f = self.fork;
        let base = self.thickness.at(x);
        if x >= f.root_x() {
            return base;
        }
        let half = self.half_width(x).max(1e-5);
        let s = z / half;
        let along = 1.0 - smoothstep(f.handle.length, f.root_x() - 2.0 * MM, x);
        base * (1.0 - f.handle.crown * along * s * s)
    }

    fn edge(&self, x: f32) -> f32 {
        let f = self.fork;
        let half = self.half_width(x);
        let t = self.thickness.at(x);
        let want = if x < f.handle.length { f.handle.edge } else { 0.55 * t };
        want.min(half).max(0.0)
    }

    fn relief(&self, x: f32, z: f32) -> f32 {
        if self.fork.grip.is_some() { 0.0 } else { self.fork.handle.relief(x, z) }
    }
}
