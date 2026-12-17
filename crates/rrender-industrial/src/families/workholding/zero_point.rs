use std::f32::consts::TAU;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::plates::{GridHole, grid_plate, grid_plate_size};
use super::{MM, on_plane};
use crate::families::molded::split_by;
use crate::finish::{self, Grain};
use crate::mesh::{Corner, cuboid, rounded, segments_for};
use crate::metric::{self, Metric, decimal};
use crate::sdf::{Axis, Mesher, Sdf, Sdf2};
use crate::{Part, hull};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ZeroPointSize {
    Mini,
    Standard,
    Large,
}

impl ZeroPointSize {
    pub fn sample(rng: &mut Rng) -> Self {
        rng.weighted(&[(Self::Mini, 2.0), (Self::Standard, 3.0), (Self::Large, 1.0)])
    }

    pub fn module(self) -> f32 {
        match self {
            Self::Mini => 90.0,
            Self::Standard => 138.0,
            Self::Large => 176.0,
        }
    }

    pub fn pin(self) -> f32 {
        match self {
            Self::Mini => 20.0,
            Self::Standard => 32.0,
            Self::Large => 40.0,
        }
    }

    pub fn pin_screw(self) -> f32 {
        match self {
            Self::Mini => 6.0,
            Self::Standard => 10.0,
            Self::Large => 12.0,
        }
    }

    pub fn mounting(self) -> (u32, f32, f32) {
        match self {
            Self::Mini => (4, 6.0, 70.0),
            Self::Standard => (6, 8.0, 114.0),
            Self::Large => (6, 10.0, 148.0),
        }
    }

    pub fn spacing(self) -> (f32, f32) {
        match self {
            Self::Mini => (100.0, 25.0),
            Self::Standard => (200.0, 50.0),
            Self::Large => (250.0, 50.0),
        }
    }

    pub fn bore_depth(self) -> f32 {
        (0.9 * self.pin() + 6.0) * MM
    }

    pub fn seat(self) -> (f32, f32) {
        (0.75 * self.pin(), (0.3 * self.pin()).round())
    }

    fn name(self) -> &'static str {
        match self {
            Self::Mini => "mini",
            Self::Standard => "standard",
            Self::Large => "large",
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct ZeroPointModule {
    pub size: ZeroPointSize,
    pub square: bool,
    pub built_in: bool,
}

impl ZeroPointModule {
    pub fn sample(rng: &mut Rng) -> Self {
        Self { size: ZeroPointSize::sample(rng), square: rng.chance(0.35), built_in: rng.chance(0.4) }
    }

    fn height(&self) -> f32 {
        let d = self.size.module();
        (if self.built_in { 0.2 * d + 8.0 } else { 0.25 * d + 12.0 }) * MM
    }

    pub fn top(&self) -> f32 {
        if self.built_in { self.flange() } else { self.height() }
    }

    fn flange(&self) -> f32 {
        0.3 * self.height()
    }

    pub fn pocket(&self) -> Option<(f32, f32)> {
        self.built_in.then(|| (0.42 * self.size.module() * MM, self.height() - self.flange()))
    }

    pub fn radius(&self) -> f32 {
        0.5 * self.size.module() * MM
    }

    pub fn screws(&self) -> (f32, Vec<Vec2>, f32) {
        let (n, d, bc) = self.size.mounting();
        let pts = if self.square {
            let o = 0.5 * self.size.module() * MM - 1.6 * d * MM;
            vec![Vec2::new(-o, -o), Vec2::new(o, -o), Vec2::new(o, o), Vec2::new(-o, o)]
        } else {
            (0..n).map(|k| Vec2::from_angle(TAU * (k as f32 + 0.5) / n as f32) * (0.5 * bc * MM)).collect()
        };
        let (_, cb_h) = Metric::of(d).counterbore();
        (d, pts, self.top() - cb_h)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (h, top, r) = (self.height(), self.top(), self.radius());
        let bottom = top - h;
        let pin_r = 0.5 * self.size.pin() * MM + 0.02 * MM;
        let depth = self.size.bore_depth();
        let outline = |grow: f32| {
            if self.square { Sdf2::rect(Vec2::ZERO, Vec2::splat(2.0 * (r + grow)), 0.12 * r) } else { Sdf2::circle(Vec2::ZERO, r + grow) }
        };
        let edge = 1.0 * MM;
        let mut body = match self.pocket() {
            Some((rb, _)) => {
                let flange = Sdf::extrude(outline(-edge), Axis::Y, edge, top - edge).offset(edge);
                let below =
                    if self.square { Sdf2::rect(Vec2::ZERO, Vec2::splat(2.0 * rb), 0.12 * rb) } else { Sdf2::circle(Vec2::ZERO, rb) };
                flange | Sdf::extrude(below.offset(-edge), Axis::Y, bottom + edge, 0.5 * MM).offset(edge)
            }
            None => Sdf::extrude(outline(-edge), Axis::Y, edge, top - edge).offset(edge),
        };
        let lead = 2.5 * MM;
        let mut cuts = vec![
            Sdf::cylinder(Vec3::new(0.0, top - depth, 0.0), Vec3::new(0.0, top + 1.0 * MM, 0.0), pin_r),
            Sdf::cone(Vec3::new(0.0, top - lead, 0.0), Vec3::new(0.0, top + 0.01 * MM, 0.0), pin_r, pin_r + lead),
            Sdf::cylinder(Vec3::new(0.0, top - 0.62 * depth, 0.0), Vec3::new(0.0, top - 0.45 * depth, 0.0), pin_r + 2.5 * MM),
        ];
        let (screw, at, seat) = self.screws();
        let m = Metric::of(screw);
        let (cb_d, _) = m.counterbore();
        for p in &at {
            cuts.push(Sdf::cylinder(
                Vec3::new(p.x, bottom - 1.0 * MM, p.y),
                Vec3::new(p.x, top + 1.0 * MM, p.y),
                0.5 * m.clearance_hole(metric::Fit::Medium),
            ));
            cuts.push(Sdf::cylinder(Vec3::new(p.x, seat, p.y), Vec3::new(p.x, top + 1.0 * MM, p.y), 0.5 * cb_d + 0.3 * MM));
        }
        for k in 0..3 {
            let p = Vec2::from_angle(TAU * k as f32 / 3.0 + 0.3) * (pin_r + 0.35 * (r - pin_r));
            cuts.push(Sdf::cylinder(Vec3::new(p.x, top - 6.0 * MM, p.y), Vec3::new(p.x, top + 1.0 * MM, p.y), 1.0 * MM));
        }
        if !self.built_in {
            let y = 0.4 * h;
            cuts.push(Sdf::cylinder(Vec3::new(r - 12.0 * MM, y, 0.0), Vec3::new(r + 1.0 * MM, y, 0.0), 4.4 * MM));
        }
        body = body - Sdf::union_all(cuts);
        let shape = Mesher { cell: (r / 110.0).clamp(0.4 * MM, 0.8 * MM), tolerance: 0.12 }.mesh(&body);
        let (body_name, body_material) = match rng.below(3) {
            0 => ("stainless, hardened", finish::stainless(rng, Grain::None)),
            1 => ("nickel plated", finish::nickel(rng)),
            _ => ("black oxide", finish::black_oxide(rng)),
        };
        let shape_name = if self.square { "square" } else { "round" };
        let mount = if self.built_in { "built-in" } else { "surface mounted" };
        let mut part = Part::new(
            "zero_point_module",
            format!(
                "Zero-point clamping module, {}, {shape_name} {}, {mount}, pin Ø{}, {body_name}",
                self.size.name(),
                decimal(self.size.module(), 2),
                decimal(self.size.pin(), 2)
            ),
        );
        let bright = part.material(finish::ground_steel(rng, Grain::U));
        let body_slot = part.material(body_material);
        let faces = split_by(&shape, |c, n| {
            let in_bore = c.x.hypot(c.z) < pin_r + lead + 0.3 * MM;
            in_bore || on_plane(c, n, Vec3::Y, top)
        });
        part.add(body_slot, &faces.0);
        part.add(bright, &faces.1);
        let slides = part.material(finish::black_oxide(rng));
        let y0 = top - 0.62 * depth + 0.3 * MM;
        let y1 = top - 0.45 * depth - 0.3 * MM;
        let slide_w = 0.6 * pin_r;
        for k in 0..3 {
            let jaw = cuboid(Vec3::new(pin_r + 0.4 * MM, y0, -0.5 * slide_w), Vec3::new(pin_r + 2.6 * MM, y1, 0.5 * slide_w));
            part.add(slides, &jaw.transformed(Affine3A::from_rotation_y(TAU * k as f32 / 3.0 + 0.15)));
        }
        match self.pocket() {
            Some((rb, d)) => {
                part.hull(if self.square {
                    hull::cuboid(Vec3::new(-r, 0.0, -r), Vec3::new(r, top, r))
                } else {
                    hull::cylinder(r, 0.0, top)
                });
                part.hull(if self.square {
                    hull::cuboid(Vec3::new(-rb, -d, -rb), Vec3::new(rb, 0.0, rb))
                } else {
                    hull::cylinder(rb, -d, 0.0)
                });
            }
            None => part.hull(if self.square {
                hull::cuboid(Vec3::new(-r, 0.0, -r), Vec3::new(r, top, r))
            } else {
                hull::cylinder(r, 0.0, top)
            }),
        }
        part
    }
}

#[derive(Clone, Copy, Debug)]
pub struct ClampingPin {
    pub size: ZeroPointSize,
    pub relieved: bool,
}

impl ClampingPin {
    pub fn sample(rng: &mut Rng) -> Self {
        Self { size: ZeroPointSize::sample(rng), relieved: rng.chance(0.3) }
    }

    pub fn length(&self) -> f32 {
        self.size.bore_depth() - 1.0 * MM
    }

    pub fn screw(&self) -> (f32, f32, f32) {
        let d = self.size.pin_screw();
        let (_, seat_depth) = self.size.seat();
        let seat = -self.length() + Metric::of(d).socket_height * MM + 1.0 * MM;
        (d, seat, seat_depth * MM + 2.0 * d * MM - 1.0 * MM - seat)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let d = self.size.pin() * MM;
        let r = 0.5 * d;
        let (seat_d, seat_depth) = self.size.seat();
        let spigot = 0.5 * seat_d * MM - 0.01 * MM;
        let l = self.length();
        let m = Metric::of(self.size.pin_screw());
        let (cb_d, _) = m.counterbore();
        let cb_r = 0.5 * cb_d + 0.2 * MM;
        let hole = 0.5 * m.clearance_hole(metric::Fit::Medium);
        let seat = -l + m.socket_height * MM + 1.0 * MM;
        let groove_top = -0.45 * l;
        let groove_bottom = -0.62 * l;
        let rg = r - 0.12 * d;
        let nose = -0.82 * l;
        let c = 0.04 * d;
        let profile = rounded(
            &[
                Vec2::new(hole, seat_depth * MM - 0.2 * MM),
                Vec2::new(spigot, seat_depth * MM - 0.2 * MM),
                Vec2::new(spigot, 0.0),
                Vec2::new(r, 0.0),
                Vec2::new(r, groove_top),
                Vec2::new(rg, groove_top - 0.08 * d),
                Vec2::new(rg, groove_bottom + 0.04 * d),
                Vec2::new(r - 0.04 * d, groove_bottom),
                Vec2::new(r - 0.04 * d, nose),
                Vec2::new(cb_r + 0.12 * d, -l),
                Vec2::new(cb_r, -l),
                Vec2::new(cb_r, seat),
                Vec2::new(hole, seat),
            ],
            &[
                Corner::Sharp,
                Corner::Chamfer(0.4 * MM),
                Corner::Fillet(0.3 * MM),
                Corner::Chamfer(c),
                Corner::Fillet(0.5 * c),
                Corner::Sharp,
                Corner::Sharp,
                Corner::Fillet(0.5 * c),
                Corner::Fillet(c),
                Corner::Fillet(0.5 * c),
                Corner::Chamfer(0.3 * MM),
                Corner::Sharp,
            ],
            false,
        );
        let mut closed = profile.clone();
        closed.reverse();
        let mut part = Part::new(
            "clamping_pin",
            format!(
                "Zero-point clamping pin Ø{}, {}, for {} screw, hardened",
                decimal(self.size.pin(), 2),
                if self.relieved { "relieved" } else { "locating" },
                m.name()
            ),
        );
        let steel = part.material(finish::ground_steel(rng, Grain::U));
        let body = crate::mesh::revolve_closed(&closed, segments_for(r));
        let body = if self.relieved { body.deform(|p| Vec3::new(p.x, p.y, p.z.clamp(-0.86 * r, 0.86 * r))) } else { body };
        part.add(steel, &body);
        part.hull(hull::cylinder(spigot, 0.0, seat_depth * MM - 0.2 * MM));
        part.hull(hull::cylinder(r, nose, 0.0));
        part.hull(hull::frustum(r, nose, cb_r + 0.12 * d, -l));
        part.symmetry(if self.relieved { Symmetry::cyclic(Vec3::Y, 2) } else { Symmetry::revolution(Vec3::Y) });
        part
    }
}

#[derive(Clone, Copy, Debug)]
pub struct ZeroPointPallet {
    pub size: ZeroPointSize,
    pub pins: (u32, u32),
    pub cells: (usize, usize),
    pub thickness: f32,
    pub thread: f32,
    pub aluminium: bool,
}

impl ZeroPointPallet {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = ZeroPointSize::sample(rng);
        let pins = *rng.choose(&[(1u32, 1u32), (2, 1), (2, 1), (2, 2)]);
        Self::new(size, pins, rng)
    }

    pub fn new(size: ZeroPointSize, pins: (u32, u32), rng: &mut Rng) -> Self {
        let (spacing, cell) = size.spacing();
        let per = (spacing / cell) as usize;
        let mut span = |n: u32| {
            let reach = if n > 1 { per * (n as usize - 1) } else { 0 };
            (reach + (size.module() / cell).ceil() as usize + 1 + 2 * rng.below(2)) | 1
        };
        let cells = (span(pins.0), span(pins.1));
        Self {
            size,
            pins,
            cells,
            thickness: (0.18 * size.module() + 5.0).round(),
            thread: if cell <= 25.0 { 6.0 } else { *rng.choose(&[8.0, 10.0]) },
            aluminium: rng.chance(0.5),
        }
    }

    fn cell(&self) -> f32 {
        self.size.spacing().1 * MM
    }

    pub fn outline(&self) -> Vec2 {
        grid_plate_size(self.cells.0, self.cells.1, self.cell())
    }

    pub fn top(&self) -> f32 {
        self.thickness * MM
    }

    fn pin_cells(&self) -> Vec<(usize, usize)> {
        let per = (self.size.spacing().0 / self.size.spacing().1) as usize;
        let along = |n: u32, cells: usize| -> Vec<usize> {
            let mid = cells / 2;
            if n == 1 { vec![mid] } else { vec![mid - per / 2, mid + per - per / 2] }
        };
        let xs = along(self.pins.0, self.cells.0);
        let zs = along(self.pins.1, self.cells.1);
        zs.iter().flat_map(|&j| xs.iter().map(move |&i| (i, j))).collect()
    }

    pub fn tapped_holes(&self) -> Vec<Vec2> {
        let (nx, nz) = self.cells;
        let c = self.cell();
        let pins = self.pin_cells();
        let mut out = Vec::new();
        for j in 1..nz - 1 {
            for i in 1..nx - 1 {
                if !pins.contains(&(i, j)) {
                    out.push(Vec2::new((i as f32 + 0.5 - 0.5 * nx as f32) * c, -(j as f32 + 0.5 - 0.5 * nz as f32) * c));
                }
            }
        }
        out
    }

    pub fn pin_positions(&self) -> Vec<Vec2> {
        let c = self.cell();
        let (nx, nz) = self.cells;
        self.pin_cells()
            .into_iter()
            .map(|(i, j)| Vec2::new((i as f32 + 0.5 - 0.5 * nx as f32) * c, -(j as f32 + 0.5 - 0.5 * nz as f32) * c))
            .collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (nx, nz) = self.cells;
        let t = self.top();
        let pins = self.pin_cells();
        let (seat_d, seat_depth) = self.size.seat();
        let screw = self.size.pin_screw();
        let mut holes = Vec::with_capacity(nx * nz);
        for j in 0..nz {
            for i in 0..nx {
                let border = i == 0 || j == 0 || i == nx - 1 || j == nz - 1;
                holes.push(if pins.contains(&(i, j)) {
                    Some(GridHole::Seat(seat_d, seat_depth, screw))
                } else if border {
                    None
                } else {
                    Some(GridHole::BlindTapped(self.thread, (0.45 * self.thickness).min(2.0 * self.thread)))
                });
            }
        }
        let (plate, _) = grid_plate(nx, nz, self.cell(), t, holes);
        let size = self.outline();
        let (name, material) = if self.aluminium {
            let color = finish::anodize_color(rng);
            ("EN AW-7075, anodized", finish::anodized(rng, color))
        } else {
            ("1.2312, black oxide", finish::black_oxide(rng))
        };
        let mut part = Part::new(
            "zero_point_pallet",
            format!(
                "Zero-point pallet {}×{}×{}, {} pins Ø{}, {} grid, {name}",
                decimal(size.x / MM, 2),
                decimal(size.y / MM, 2),
                decimal(self.thickness, 2),
                self.pins.0 * self.pins.1,
                decimal(self.size.pin(), 2),
                Metric::of(self.thread).name()
            ),
        );
        let slot = part.material(material);
        part.add(slot, &plate);
        part.hull(hull::cuboid(Vec3::new(-0.5 * size.x, 0.0, -0.5 * size.y), Vec3::new(0.5 * size.x, t, 0.5 * size.y)));
        if self.pins.0 == self.pins.1 {
            part.symmetry(Symmetry::cyclic(Vec3::Y, if self.cells.0 == self.cells.1 { 4 } else { 2 }));
        } else {
            part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
        }
        part
    }
}

pub fn zero_point_module(rng: &mut Rng) -> Part {
    ZeroPointModule::sample(rng).build(rng)
}

pub fn clamping_pin(rng: &mut Rng) -> Part {
    ClampingPin::sample(rng).build(rng)
}

pub fn zero_point_pallet(rng: &mut Rng) -> Part {
    ZeroPointPallet::sample(rng).build(rng)
}
