use std::f32::consts::{FRAC_PI_2, PI};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use super::{HOLE_SPACING, RackFinish, U, black_plastic, cavity, perforated};
use crate::mesh::{circle_at, cuboid, cylinder, plate, prism, rect, rounded_box, rounded_rect};
use crate::metric::MM;
use crate::{Joint, Part, finish, hull};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum CabinetKind {
    Floor,
    Wall,
}

#[derive(Clone, Debug)]
pub struct CabinetFrame {
    pub kind: CabinetKind,
    pub units: u32,
    pub width: f32,
    pub depth: f32,
    pub finish: RackFinish,
}

impl CabinetFrame {
    pub fn sample(rng: &mut Rng) -> Self {
        if rng.chance(0.55) {
            let units = *rng.choose(&[22, 27, 32, 37, 42, 42, 42]);
            Self::floor(units, rng)
        } else {
            Self::wall(*rng.choose(&[6, 9, 12, 15]), rng)
        }
    }

    pub fn floor(units: u32, rng: &mut Rng) -> Self {
        let width = if rng.chance(0.65) { 600.0 } else { 800.0 } * MM;
        let depth = *rng.choose(&[600.0, 800.0, 1000.0, 1000.0, 1200.0]) * MM;
        Self { kind: CabinetKind::Floor, units, width, depth, finish: if rng.chance(0.8) { RackFinish::Black } else { RackFinish::Gray } }
    }

    pub fn wall(units: u32, rng: &mut Rng) -> Self {
        let depth = *rng.choose(&[450.0, 500.0, 600.0]) * MM;
        Self {
            kind: CabinetKind::Wall,
            units,
            width: 600.0 * MM,
            depth,
            finish: if rng.chance(0.7) { RackFinish::Black } else { RackFinish::Gray },
        }
    }

    pub fn base(&self) -> f32 {
        match self.kind {
            CabinetKind::Floor => 55.0 * MM,
            CabinetKind::Wall => 35.0 * MM,
        }
    }

    pub fn height(&self) -> f32 {
        self.units as f32 * U + self.base() + if self.kind == CabinetKind::Floor { 45.0 * MM } else { 35.0 * MM }
    }

    pub fn setback(&self) -> f32 {
        match self.kind {
            CabinetKind::Floor => 100.0 * MM,
            CabinetKind::Wall => 60.0 * MM,
        }
    }

    pub fn mounting_depth(&self) -> f32 {
        match self.kind {
            CabinetKind::Floor => (self.depth - 250.0 * MM).min(900.0 * MM),
            CabinetKind::Wall if self.depth >= 499.0 * MM => self.depth - 150.0 * MM,
            CabinetKind::Wall => 0.0,
        }
    }

    pub fn rack_origin(&self) -> Affine3A {
        Affine3A::from_translation(Vec3::new(0.0, self.base(), -self.setback()))
    }

    pub fn rails(&self) -> Vec<(Affine3A, bool)> {
        let o = self.rack_origin();
        let x = 0.5 * HOLE_SPACING;
        let mut out = vec![
            (o * Affine3A::from_translation(Vec3::new(-x, 0.0, 0.0)), true),
            (o * Affine3A::from_translation(Vec3::new(x, 0.0, 0.0)), false),
        ];
        if self.mounting_depth() > 0.0 {
            let back = Affine3A::from_translation(Vec3::new(0.0, 0.0, -self.mounting_depth())) * Affine3A::from_rotation_y(PI);
            out.push((o * Affine3A::from_translation(Vec3::new(-x, 0.0, 0.0)) * back, false));
            out.push((o * Affine3A::from_translation(Vec3::new(x, 0.0, 0.0)) * back, true));
        }
        out
    }

    pub fn door_size(&self) -> Vec2 {
        Vec2::new(self.width - 4.0 * MM, self.height() - if self.kind == CabinetKind::Floor { 10.0 * MM } else { 6.0 * MM })
    }

    pub fn door_frame(&self) -> Affine3A {
        Affine3A::from_translation(Vec3::new(0.0, 0.5 * (self.height() - self.door_size().y), 0.0))
    }

    pub fn rear_door_frame(&self) -> Affine3A {
        Affine3A::from_translation(Vec3::new(0.0, 0.5 * (self.height() - self.door_size().y), -self.depth)) * Affine3A::from_rotation_y(PI)
    }

    pub fn side_size(&self) -> Vec2 {
        Vec2::new(self.depth - 4.0 * MM, self.height() - 4.0 * MM)
    }

    pub fn side_frames(&self) -> [Affine3A; 2] {
        let (y, z) = (2.0 * MM, -0.5 * self.depth);
        [
            Affine3A::from_translation(Vec3::new(-0.5 * self.width, y, z)) * Affine3A::from_rotation_y(-FRAC_PI_2),
            Affine3A::from_translation(Vec3::new(0.5 * self.width, y, z)) * Affine3A::from_rotation_y(FRAC_PI_2),
        ]
    }

    pub fn roof_size(&self) -> Vec2 {
        Vec2::new(self.width - 4.0 * MM, self.depth - 4.0 * MM)
    }

    pub fn roof_frame(&self) -> Affine3A {
        Affine3A::from_translation(Vec3::new(0.0, self.height(), -2.0 * MM)) * Affine3A::from_rotation_x(-FRAC_PI_2)
    }

    pub fn foot_holes(&self) -> Vec<Vec3> {
        let (x, z0, z1) = (0.5 * self.width - 40.0 * MM, -40.0 * MM, -self.depth + 40.0 * MM);
        vec![Vec3::new(-x, 0.0, z0), Vec3::new(x, 0.0, z0), Vec3::new(-x, 0.0, z1), Vec3::new(x, 0.0, z1)]
    }

    fn rail_brackets(&self) -> Vec<(f32, f32, f32, f32)> {
        let hw = 0.5 * self.width;
        let (y_lo, y_hi) = (self.base() - 6.0 * MM, self.base() + self.units as f32 * U + 6.0 * MM);
        let post_in = hw - if self.kind == CabinetKind::Floor { 40.0 * MM } else { 20.0 * MM };
        self.rails()
            .iter()
            .flat_map(|(frame, _)| {
                let at = frame.translation;
                let sx = at.x.signum();
                [y_lo, y_hi].map(|y| (at.x + sx * 14.0 * MM, sx * post_in, y, at.z - 22.0 * MM))
            })
            .collect()
    }

    pub fn rail_bolts(&self) -> Vec<Vec3> {
        self.rail_brackets()
            .into_iter()
            .flat_map(|(x0, x1, y, z)| {
                let d = (x1 - x0).signum() * 8.0 * MM;
                [Vec3::new(x0 + d, y, z), Vec3::new(x1 - d, y, z)]
            })
            .collect()
    }

    pub fn pdu_frames(&self) -> [Affine3A; 2] {
        let z = -self.depth + 97.0 * MM;
        let x = 0.5 * self.width - 45.0 * MM;
        let y = self.base() + 0.05;
        [
            Affine3A::from_translation(Vec3::new(-x, y, z)) * Affine3A::from_rotation_y(PI),
            Affine3A::from_translation(Vec3::new(x, y, z)) * Affine3A::from_rotation_y(PI),
        ]
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let kind = match self.kind {
            CabinetKind::Floor => "floor",
            CabinetKind::Wall => "wall",
        };
        let mut part = Part::new(
            "cabinet_frame",
            format!("{kind} cabinet frame {}U {:.0}×{:.0} mm, {}", self.units, self.width / MM, self.depth / MM, self.finish.name()),
        );
        let paint = self.finish.material(rng);
        let steel = part.material(paint);
        let dark = part.material(cavity());
        let (w, d, h) = (self.width, self.depth, self.height());
        let hw = 0.5 * w;
        let mut boxes: Vec<(Vec3, Vec3)> = Vec::new();
        match self.kind {
            CabinetKind::Floor => {
                let p = 40.0 * MM;
                for (sx, z0) in [(-1.0f32, -p), (1.0, -p), (-1.0, -d), (1.0, -d)] {
                    let (x_out, x_in) = (sx * hw, sx * (hw - p));
                    let (lo, hi) = (Vec3::new(x_out.min(x_in), 0.0, z0), Vec3::new(x_out.max(x_in), h, z0 + p));
                    let inset = 2.0 * MM;
                    let core_lo = if sx > 0.0 { lo + Vec3::X * inset } else { lo };
                    let core_hi = if sx > 0.0 { hi } else { hi - Vec3::X * inset };
                    part.add(steel, &cuboid(core_lo, core_hi));
                    let face_x = if sx > 0.0 { lo.x } else { hi.x - inset };
                    let mut holes = Vec::new();
                    let n = ((h - 120.0 * MM) / (25.0 * MM)).floor() as u32;
                    for k in 0..n {
                        let y = 60.0 * MM + k as f32 * 25.0 * MM;
                        holes
                            .push(rect(Vec2::new(z0 + 0.5 * p - 3.0 * MM, y - 6.0 * MM), Vec2::new(z0 + 0.5 * p + 3.0 * MM, y + 6.0 * MM)));
                    }
                    part.add(
                        steel,
                        &crate::mesh::extrude_x(&rect(Vec2::new(z0, 0.0), Vec2::new(z0 + p, h)), &holes, face_x, face_x + inset, 0.0),
                    );
                    let back_x = if sx > 0.0 { face_x + inset - 0.02 * MM } else { face_x + 0.01 * MM };
                    part.add(
                        dark,
                        &crate::mesh::extrude_x(
                            &rect(Vec2::new(z0 + 4.0 * MM, 50.0 * MM), Vec2::new(z0 + p - 4.0 * MM, h - 50.0 * MM)),
                            &[],
                            back_x,
                            back_x + 0.01 * MM,
                            0.0,
                        ),
                    );
                    boxes.push((lo, hi));
                }
                for (y0, y1) in [(h - p, h), (0.0, 50.0 * MM)] {
                    for (lo, hi) in [
                        (Vec3::new(-hw + p, y0, -p), Vec3::new(hw - p, y1, 0.0)),
                        (Vec3::new(-hw + p, y0, -d), Vec3::new(hw - p, y1, -d + p)),
                        (Vec3::new(-hw, y0, -d + p), Vec3::new(-hw + p, y1, -p)),
                        (Vec3::new(hw - p, y0, -d + p), Vec3::new(hw, y1, -p)),
                    ] {
                        part.add(steel, &cuboid(lo, hi));
                        boxes.push((lo, hi));
                    }
                }
                let boss = part.material(finish::zinc_plated(rng));
                for c in self.foot_holes() {
                    part.add(
                        boss,
                        &crate::mesh::tube(6.0 * MM, 14.0 * MM, -1.5 * MM, 0.0, 0.3 * MM, 24).transformed(Affine3A::from_translation(c)),
                    );
                }
            }
            CabinetKind::Wall => {
                let t = 1.5 * MM;
                let keyholes: Vec<Vec<Vec2>> = [(-1.0f32, 0.85f32), (1.0, 0.85), (-1.0, 0.15), (1.0, 0.15)]
                    .iter()
                    .map(|&(sx, fy)| {
                        let c = Vec2::new(sx * (hw - 60.0 * MM), fy * h);
                        crate::mesh::slot(c, c + Vec2::Y * 12.0 * MM, 4.0 * MM, 6)
                    })
                    .chain([rect(Vec2::new(-80.0 * MM, 40.0 * MM), Vec2::new(80.0 * MM, 80.0 * MM))])
                    .collect();
                part.add(steel, &prism(&rect(Vec2::new(-hw, 0.0), Vec2::new(hw, h)), &keyholes, -d, -d + t, 0.0));
                boxes.push((Vec3::new(-hw, 0.0, -d), Vec3::new(hw, h, -d + t)));
                let entry = rect(Vec2::new(-120.0 * MM, d - 90.0 * MM), Vec2::new(120.0 * MM, d - 50.0 * MM));
                for (y0, y1) in [(0.0, t), (h - t, h)] {
                    part.add(steel, &plate(&rect(Vec2::new(-hw, 0.0), Vec2::new(hw, d)), std::slice::from_ref(&entry), y0, y1, 0.0));
                    boxes.push((Vec3::new(-hw, y0, -d), Vec3::new(hw, y1, 0.0)));
                }
                let p = 25.0 * MM;
                for sx in [-1.0f32, 1.0] {
                    let (a, b) = (sx * hw, sx * (hw - p));
                    let (lo, hi) = (Vec3::new(a.min(b), 0.0, -p), Vec3::new(a.max(b), h, 0.0));
                    part.add(steel, &cuboid(lo, hi));
                    boxes.push((lo, hi));
                    let (lo, hi) = (Vec3::new(a.min(b), 0.0, -d), Vec3::new(a.max(b), h, -d + p));
                    part.add(steel, &cuboid(lo, hi));
                }
                for sx in [-1.0f32, 1.0] {
                    for (y0, y1) in [(t, t + 25.0 * MM), (h - t - 25.0 * MM, h - t)] {
                        let (a, b) = (sx * hw, sx * (hw - 20.0 * MM));
                        part.add(steel, &cuboid(Vec3::new(a.min(b), y0, -d + p), Vec3::new(a.max(b), y1, -p)));
                    }
                }
            }
        }
        let brackets = part.material(super::zinc_sheet(rng));
        for (x0, x1, y, z) in self.rail_brackets() {
            let (lo, hi) = (Vec3::new(x0.min(x1), y - 20.0 * MM, z - 3.0 * MM), Vec3::new(x0.max(x1), y + 20.0 * MM, z));
            part.add(brackets, &cuboid(lo, hi));
            part.add(brackets, &cuboid(Vec3::new(lo.x, lo.y, z - 38.0 * MM), Vec3::new(hi.x, lo.y + 2.0 * MM, z)));
        }
        for (lo, hi) in boxes {
            part.hull(hull::cuboid(lo, hi));
        }
        part
    }
}

pub fn cabinet_frame(rng: &mut Rng) -> Part {
    CabinetFrame::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum DoorStyle {
    Perforated,
    Glass,
    Solid,
}

#[derive(Clone, Debug)]
pub struct CabinetDoor {
    pub style: DoorStyle,
    pub size: Vec2,
    pub hinge_left: bool,
    pub finish: RackFinish,
    pub open: f32,
}

impl CabinetDoor {
    pub fn sample(rng: &mut Rng) -> Self {
        let frame = CabinetFrame::sample(rng);
        Self::for_frame(&frame, rng)
    }

    pub fn for_frame(frame: &CabinetFrame, rng: &mut Rng) -> Self {
        let style = match frame.kind {
            CabinetKind::Floor => rng.weighted(&[(DoorStyle::Perforated, 6.0), (DoorStyle::Glass, 2.5), (DoorStyle::Solid, 1.0)]),
            CabinetKind::Wall => rng.weighted(&[(DoorStyle::Glass, 6.0), (DoorStyle::Perforated, 2.0), (DoorStyle::Solid, 1.0)]),
        };
        Self { style, size: frame.door_size(), hinge_left: rng.chance(0.6), finish: frame.finish, open: rng.range(&(0.6..0.8)) }
    }

    pub fn thickness(&self) -> f32 {
        if self.size.y > 1.0 { 22.0 * MM } else { 18.0 * MM }
    }

    pub fn hinge(&self) -> (Vec3, Vec3) {
        let s = if self.hinge_left { -1.0 } else { 1.0 };
        (
            Vec3::new(s * (0.5 * self.size.x + 3.0 * MM), 0.0, self.thickness() - 2.0 * MM),
            if self.hinge_left { Vec3::NEG_Y } else { Vec3::Y },
        )
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let style = match self.style {
            DoorStyle::Perforated => "perforated",
            DoorStyle::Glass => "glass",
            DoorStyle::Solid => "solid",
        };
        let mut part = Part::new(
            "cabinet_door",
            format!(
                "Cabinet door {style} {:.0}×{:.0} mm, hinged {}, {}",
                self.size.x / MM,
                self.size.y / MM,
                if self.hinge_left { "left" } else { "right" },
                self.finish.name()
            ),
        );
        let (w, h) = (self.size.x, self.size.y);
        let d = self.thickness();
        let t = 1.2 * MM;
        let (axis_at, axis) = self.hinge();
        let s = if self.hinge_left { -1.0 } else { 1.0 };
        let paint = self.finish.material(rng);
        let base = part.material(paint.clone());
        let pins = part.material(finish::zinc_plated(rng));
        let knuckles: Vec<f32> = if h > 1.2 { vec![0.1 * h, 0.5 * h, 0.9 * h] } else { vec![0.15 * h, 0.85 * h] };
        for &y in &knuckles {
            let at = Vec3::new(axis_at.x, y, axis_at.z);
            part.add(base, &cylinder(5.0 * MM, -25.0 * MM, 0.0, 0.8 * MM, 20).transformed(Affine3A::from_translation(at)));
            part.add(
                base,
                &cuboid(
                    Vec3::new(at.x.min(at.x + s * 8.0 * MM), y - 25.0 * MM, -15.0 * MM),
                    Vec3::new(at.x.max(at.x + s * 8.0 * MM), y - 2.0 * MM, at.z - 3.0 * MM),
                ),
            );
            part.add(pins, &cylinder(2.5 * MM, 0.0, 26.0 * MM, 0.5 * MM, 16).transformed(Affine3A::from_translation(at)));
        }
        let lo = knuckles[0] - 25.0 * MM;
        part.hull(hull::cuboid(
            Vec3::new(axis_at.x - 8.0 * MM, lo, -15.0 * MM),
            Vec3::new(axis_at.x + 8.0 * MM, knuckles[knuckles.len() - 1] + 26.0 * MM, axis_at.z + 5.0 * MM),
        ));
        let link = part.joint("door", Joint::revolute("door", 0, 0, axis, axis_at, 0.0..2.0));
        let leaf = part.material_on(link, paint.clone());
        let border = match self.style {
            DoorStyle::Perforated => 45.0 * MM,
            DoorStyle::Glass => rng.range(&(35.0..60.0)) * MM,
            DoorStyle::Solid => 0.0,
        };
        let outer = rect(Vec2::new(-0.5 * w, 0.0), Vec2::new(0.5 * w, h));
        let field = rect(Vec2::new(-0.5 * w + border, border), Vec2::new(0.5 * w - border, h - border));
        let holes = if border > 0.0 { vec![field.clone()] } else { Vec::new() };
        part.add(leaf, &prism(&outer, &holes, d - t, d, 0.5 * MM));
        for (lo, hi) in [
            (Vec3::new(-0.5 * w, 0.0, 0.0), Vec3::new(-0.5 * w + t, h, d - t)),
            (Vec3::new(0.5 * w - t, 0.0, 0.0), Vec3::new(0.5 * w, h, d - t)),
            (Vec3::new(-0.5 * w, 0.0, 0.0), Vec3::new(0.5 * w, t, d - t)),
            (Vec3::new(-0.5 * w, h - t, 0.0), Vec3::new(0.5 * w, h, d - t)),
        ] {
            part.add(leaf, &cuboid(lo, hi));
        }
        match self.style {
            DoorStyle::Perforated => {
                let holes = perforated(&mut part, paint.clone(), rng.range(&(5.0..7.0)) * MM, self.open);
                let holes = part.material_on(link, holes);
                part.add(holes, &prism(&field, &[], d - t + 0.0005 * MM, d - 0.0005 * MM, 0.0));
                let x = -s * (0.5 * w - border - 40.0 * MM);
                part.add(leaf, &cuboid(Vec3::new(x - 15.0 * MM, border, 2.0 * MM), Vec3::new(x + 15.0 * MM, h - border, d - t)));
            }
            DoorStyle::Glass => {
                let glass = Material::glass(1.52)
                    .tint(*rng.choose(&[Vec3::new(0.9, 0.92, 0.92), Vec3::new(0.55, 0.57, 0.58), Vec3::new(0.7, 0.6, 0.5)]))
                    .roughness(0.0);
                let glass = part.material_on(link, glass);
                let pane = rect(
                    Vec2::new(-0.5 * w + border - 8.0 * MM, border - 8.0 * MM),
                    Vec2::new(0.5 * w - border + 8.0 * MM, h - border + 8.0 * MM),
                );
                part.add(glass, &prism(&pane, &[], d - t - 4.5 * MM, d - t - 0.5 * MM, 0.5 * MM));
                let gasket = part.material_on(link, finish::black_rubber(rng));
                part.add(gasket, &prism(&field, &[crate::mesh::offset(&field, -3.0 * MM)], d - t - 0.5 * MM, d - t, 0.0));
            }
            DoorStyle::Solid => {}
        }
        let hx = -s * (0.5 * w - if border > 0.0 { 0.5 * border } else { 35.0 * MM });
        let hy = (0.5 * h).min(1.05);
        let housing = part.material_on(link, black_plastic(rng));
        let (hw, hh) = (28.0 * MM, 140.0 * MM);
        part.add(
            housing,
            &rounded_box(
                Vec3::new(hx - 0.5 * hw, hy - 0.5 * hh, d - 1.0 * MM),
                Vec3::new(hx + 0.5 * hw, hy + 0.5 * hh, d + 7.0 * MM),
                3.0 * MM,
            ),
        );
        let chrome = part.material_on(link, finish::chrome(rng));
        part.add(
            chrome,
            &cylinder(7.0 * MM, 0.0, 2.0 * MM, 0.6 * MM, 24).transformed(
                Affine3A::from_translation(Vec3::new(hx, hy + 0.5 * hh - 14.0 * MM, d + 7.0 * MM)) * Affine3A::from_rotation_x(FRAC_PI_2),
            ),
        );
        let slot = part.material_on(link, cavity());
        part.add(
            slot,
            &cuboid(
                Vec3::new(hx - 0.6 * MM, hy + 0.5 * hh - 18.0 * MM, d + 9.0 * MM),
                Vec3::new(hx + 0.6 * MM, hy + 0.5 * hh - 10.0 * MM, d + 9.05 * MM),
            ),
        );
        part.hull_on(link, hull::cuboid(Vec3::new(-0.5 * w, 0.0, 0.0), Vec3::new(0.5 * w, h, d + 7.0 * MM)));
        let pivot = Vec3::new(hx, hy + 0.5 * hh - 28.0 * MM, d + 7.0 * MM);
        let handle = part.joint("handle", Joint::revolute("handle", link, 0, Vec3::X, pivot, 0.0..1.2));
        let lever = part.material_on(handle, finish::molded(rng, Vec3::splat(0.03)));
        part.add(
            lever,
            &rounded_box(
                Vec3::new(hx - 9.0 * MM, hy - 0.5 * hh + 8.0 * MM, d + 6.0 * MM),
                Vec3::new(hx + 9.0 * MM, pivot.y + 4.0 * MM, d + 12.0 * MM),
                3.0 * MM,
            ),
        );
        part.hull_on(
            handle,
            hull::cuboid(
                Vec3::new(hx - 9.0 * MM, hy - 0.5 * hh + 8.0 * MM, d + 6.0 * MM),
                Vec3::new(hx + 9.0 * MM, pivot.y + 4.0 * MM, d + 12.0 * MM),
            ),
        );
        part
    }
}

pub fn cabinet_door(rng: &mut Rng) -> Part {
    CabinetDoor::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PanelRole {
    Side,
    Roof,
}

#[derive(Clone, Debug)]
pub struct CabinetPanel {
    pub role: PanelRole,
    pub size: Vec2,
    pub finish: RackFinish,
    pub vented: bool,
    pub entries: u32,
    pub fans: u32,
}

impl CabinetPanel {
    pub fn sample(rng: &mut Rng) -> Self {
        let frame = CabinetFrame::sample(rng);
        let role = if frame.kind == CabinetKind::Floor && rng.chance(0.4) { PanelRole::Roof } else { PanelRole::Side };
        Self::for_frame(&frame, role, rng)
    }

    pub fn for_frame(frame: &CabinetFrame, role: PanelRole, rng: &mut Rng) -> Self {
        match role {
            PanelRole::Side => Self {
                role,
                size: frame.side_size(),
                finish: frame.finish,
                vented: frame.kind == CabinetKind::Wall && rng.chance(0.5),
                entries: 0,
                fans: 0,
            },
            PanelRole::Roof => Self {
                role,
                size: frame.roof_size(),
                finish: frame.finish,
                vented: false,
                entries: rng.count(&(1..3)),
                fans: *rng.choose(&[0, 0, 2, 4]),
            },
        }
    }

    pub fn entries(&self) -> Vec<[Vec2; 2]> {
        let (w, h) = (self.size.x, self.size.y);
        (0..self.entries)
            .map(|k| {
                let x = if self.entries == 1 { 0.0 } else { (k as f32 - 0.5) * 0.45 * w };
                [Vec2::new(x - 0.18 * w, h - 120.0 * MM), Vec2::new(x + 0.18 * w, h - 60.0 * MM)]
            })
            .collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let role = match self.role {
            PanelRole::Side => "side panel",
            PanelRole::Roof => "roof",
        };
        let mut part = Part::new(
            "cabinet_panel",
            format!(
                "Cabinet {role} {:.0}×{:.0} mm{}{}, {}",
                self.size.x / MM,
                self.size.y / MM,
                if self.vented { ", vented" } else { "" },
                if self.fans > 0 { format!(", {} fans", self.fans) } else { String::new() },
                self.finish.name()
            ),
        );
        let paint = self.finish.material(rng);
        let sheet = part.material(paint.clone());
        let (w, h) = (self.size.x, self.size.y);
        let t = 1.2 * MM;
        let flange = 20.0 * MM;
        let mut cutouts: Vec<Vec<Vec2>> = Vec::new();
        let field = (self.vented).then(|| rect(Vec2::new(-0.5 * w + 60.0 * MM, 0.55 * h), Vec2::new(0.5 * w - 60.0 * MM, h - 60.0 * MM)));
        if let Some(f) = &field {
            cutouts.push(f.clone());
        }
        let entries: Vec<Vec<Vec2>> = self.entries().iter().map(|[lo, hi]| rect(*lo, *hi)).collect();
        cutouts.extend(entries.iter().cloned());
        let fan_r = 60.0 * MM;
        let fans: Vec<Vec2> = (0..self.fans)
            .map(|k| {
                let cols = self.fans.min(2);
                let (c, r) = (k % cols, k / cols);
                Vec2::new((c as f32 - 0.5 * (cols - 1) as f32) * 180.0 * MM, 0.35 * h + r as f32 * 160.0 * MM)
            })
            .collect();
        cutouts.extend(fans.iter().map(|c| circle_at(*c, fan_r, 48)));
        part.add(sheet, &prism(&rect(Vec2::new(-0.5 * w, 0.0), Vec2::new(0.5 * w, h)), &cutouts, 0.0, t, 0.5 * MM));
        for (lo, hi) in [
            (Vec3::new(-0.5 * w, 0.0, -flange), Vec3::new(-0.5 * w + t, h, 0.0)),
            (Vec3::new(0.5 * w - t, 0.0, -flange), Vec3::new(0.5 * w, h, 0.0)),
            (Vec3::new(-0.5 * w, 0.0, -flange), Vec3::new(0.5 * w, t, 0.0)),
            (Vec3::new(-0.5 * w, h - t, -flange), Vec3::new(0.5 * w, h, 0.0)),
        ] {
            part.add(sheet, &cuboid(lo, hi));
        }
        if let Some(f) = &field {
            let holes = perforated(&mut part, paint.clone(), 5.0 * MM, 0.6);
            let holes = part.material(holes);
            part.add(holes, &prism(f, &[], 0.0005 * MM, t - 0.0005 * MM, 0.0));
        }
        let black = part.material(black_plastic(rng));
        match self.role {
            PanelRole::Side => {
                let chrome = part.material(finish::chrome(rng));
                for y in [0.12 * h, 0.88 * h] {
                    let c = Vec3::new(0.0, y, t);
                    part.add(
                        black,
                        &cylinder(12.0 * MM, 0.0, 2.5 * MM, 0.6 * MM, 32)
                            .transformed(Affine3A::from_translation(c) * Affine3A::from_rotation_x(FRAC_PI_2)),
                    );
                    part.add(
                        chrome,
                        &cylinder(6.0 * MM, 0.0, 3.5 * MM, 0.5 * MM, 24)
                            .transformed(Affine3A::from_translation(c) * Affine3A::from_rotation_x(FRAC_PI_2)),
                    );
                }
                for x in [-0.3 * w, 0.3 * w] {
                    let g = rect(Vec2::new(x - 50.0 * MM, 0.5 * h - 15.0 * MM), Vec2::new(x + 50.0 * MM, 0.5 * h + 15.0 * MM));
                    part.add(
                        black,
                        &prism(
                            &rounded_rect(Vec2::new(110.0 * MM, 40.0 * MM), 8.0 * MM)
                                .into_iter()
                                .map(|p| p + Vec2::new(x, 0.5 * h))
                                .collect::<Vec<_>>(),
                            std::slice::from_ref(&g),
                            t,
                            t + 3.0 * MM,
                            1.0 * MM,
                        ),
                    );
                    part.add(black, &prism(&g, &[], t - 0.2 * MM, t + 0.5 * MM, 0.0));
                }
            }
            PanelRole::Roof => {
                let bristles = Material::plastic(Vec3::splat(0.012), 0.55).anisotropic(0.8, 0.25).sheen(Vec3::splat(0.15), 0.4);
                let bristles = part.material(bristles);
                for e in &entries {
                    let (lo, hi) = (e[0], e[2]);
                    let mid = 0.5 * (lo.y + hi.y);
                    part.add(bristles, &cuboid(Vec3::new(lo.x, lo.y, 0.2 * t), Vec3::new(hi.x, mid - 0.4 * MM, 0.8 * t)));
                    part.add(bristles, &cuboid(Vec3::new(lo.x, mid + 0.4 * MM, 0.2 * t), Vec3::new(hi.x, hi.y, 0.8 * t)));
                }
                let grille = perforated(&mut part, Material::metal(Vec3::splat(0.6), 0.35), 3.5 * MM, 0.7);
                let grille = part.material(grille);
                for c in &fans {
                    part.add(grille, &prism(&circle_at(*c, fan_r + 4.0 * MM, 48), &[], t + 0.5 * MM, t + 1.0 * MM, 0.0));
                    let frame = rect(*c - Vec2::splat(fan_r + 2.0 * MM), *c + Vec2::splat(fan_r + 2.0 * MM));
                    part.add(black, &prism(&frame, &[circle_at(*c, fan_r - 1.0 * MM, 48)], -38.0 * MM, -0.5 * MM, 0.5 * MM));
                    part.add(
                        black,
                        &cylinder(20.0 * MM, -30.0 * MM, -8.0 * MM, 1.0 * MM, 32)
                            .transformed(Affine3A::from_translation(c.extend(0.0)) * Affine3A::from_rotation_x(FRAC_PI_2)),
                    );
                    for k in 0..7 {
                        let a = k as f32 * std::f32::consts::TAU / 7.0;
                        let blade = cuboid(Vec3::new(18.0 * MM, -10.0 * MM, -MM), Vec3::new(fan_r - 4.0 * MM, 10.0 * MM, 1.0 * MM));
                        part.add(
                            black,
                            &blade.transformed(
                                Affine3A::from_translation(c.extend(-16.0 * MM))
                                    * Affine3A::from_rotation_z(a)
                                    * Affine3A::from_rotation_x(0.45),
                            ),
                        );
                    }
                }
            }
        }
        part.hull(hull::cuboid(Vec3::new(-0.5 * w, 0.0, -flange), Vec3::new(0.5 * w, h, t + 3.5 * MM)));
        part
    }
}

pub fn cabinet_panel(rng: &mut Rng) -> Part {
    CabinetPanel::sample(rng).build(rng)
}
