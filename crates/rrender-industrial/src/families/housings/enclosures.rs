use std::f32::consts::{FRAC_PI_2, PI};

use glam::{Affine3A, Mat3, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;
use rrender_model::articulation::Joint;

use super::build::{extrude, loop_wall, rounded_slab};
use super::clearance;
use super::spec::{BoltHole, Cut, Finish, invariant, outlines};
use crate::finish;
use crate::hole::{Bore, Step};
use crate::mesh::area2;
use crate::mesh::{
    LAY_FLAT, Shape, along, arc, cap, circle_at, cylinder, fillet_arc, lathe, plate, prism, revolve, rounded_rect, segments_for, slot,
    tube, xz,
};
use crate::metric::{MM, Metric};
use crate::{Part, hull};

#[allow(clippy::too_many_arguments)]
pub fn cup(outline: &[Vec2], h: f32, t: f32, floor: f32, rb: f32, fi: f32, draft: f32, rim: &[Vec2], holes: &[Vec<Vec2>]) -> Shape {
    let d = |y: f32| -draft * (1.0 - y / h);
    let mut profile = fillet_arc(Vec2::new(d(0.0) - rb, 0.0), Vec2::new(d(rb), rb), Vec2::new(d(0.0) - rb, rb), 4);
    profile.extend_from_slice(rim);
    profile.push(Vec2::new(d(floor + fi) - t, floor + fi));
    profile.extend(
        fillet_arc(
            Vec2::new(d(floor + fi) - t, floor + fi),
            Vec2::new(d(floor) - t - fi, floor),
            Vec2::new(d(floor) - t - fi, floor + fi),
            4,
        )
        .into_iter()
        .skip(1),
    );
    let mut s = lathe(outline, &profile);
    s.append(&cap(outline, d(0.0) - rb, 0.0, false, holes));
    s.append(&cap(outline, d(floor) - t - fi, floor, true, holes));
    for hole in holes {
        let mut cw = hole.clone();
        if area2(&cw) > 0.0 {
            cw.reverse();
        }
        s.append(&loop_wall(&cw, 0.0, floor).transformed(LAY_FLAT));
    }
    s
}

fn slotted_head(d: f32, k: f32) -> Shape {
    let slot = 0.16 * d;
    let depth = 0.45 * k;
    let n = 24;
    let mut s = revolve(
        &[Vec2::new(0.0, 0.0), Vec2::new(0.5 * d, 0.0), Vec2::new(0.5 * d, k - depth + 0.05 * MM), Vec2::new(0.0, k - depth + 0.05 * MM)],
        2 * n,
    );
    for sign in [1.0f32, -1.0] {
        let half: Vec<Vec2> =
            arc(Vec2::ZERO, 0.5 * d, -FRAC_PI_2, FRAC_PI_2, n).into_iter().map(|p| Vec2::new(sign * p.x.max(0.5 * slot), p.y)).collect();
        let turned: Vec<Vec2> = half.iter().map(|p| Vec2::new(p.y, p.x)).collect();
        s.append(&plate(&turned, &[], k - depth, k, 0.15 * k));
    }
    s
}

fn knockout(at: Vec3, n: Vec3, r: f32, proud: f32, double: bool) -> Shape {
    let place = along(at, n);
    let w = 0.6 * MM;
    let mut s = tube(r - w, r, -MM, proud, 0.0, segments_for(r));
    if double {
        let r2 = 0.72 * r;
        s.append(&tube(r2 - w, r2, -MM, proud, 0.0, segments_for(r2)));
    }
    s.transformed(place)
}

pub fn enclosure(rng: &mut Rng) -> Part {
    match rng.below(10) {
        0..=3 => JunctionBox::polymer(rng).build(rng),
        4..=7 => JunctionBox::die_cast(rng).build(rng),
        _ => WallBox::sample(rng).build(rng),
    }
}

fn corners(w: f32, d: f32, e: f32) -> [Vec2; 4] {
    let h = Vec2::new(0.5 * w - e, 0.5 * d - e);
    [Vec2::new(h.x, h.y), Vec2::new(-h.x, h.y), Vec2::new(-h.x, -h.y), Vec2::new(h.x, -h.y)]
}

fn lid_with_screws(outline: &[Vec2], y0: f32, h: f32, top_fillet: f32, screws: &[Vec2], head: f32) -> (Shape, Shape) {
    let recess = 0.5 * head + 0.8 * MM;
    let depth = recess_depth(h, head);
    let holes: Vec<Vec<Vec2>> = screws.iter().map(|&c| circle_at(c, recess, 32)).collect();
    let mut profile = vec![Vec2::new(-0.6 * MM, y0), Vec2::new(0.0, y0 + 0.6 * MM)];
    profile.extend(fillet_arc(
        Vec2::new(0.0, y0 + h - top_fillet),
        Vec2::new(-top_fillet, y0 + h),
        Vec2::new(-top_fillet, y0 + h - top_fillet),
        5,
    ));
    let mut lid = lathe(outline, &profile);
    lid.append(&cap(outline, -0.6 * MM, y0, false, &[]));
    lid.append(&cap(outline, -top_fillet, y0 + h, true, &holes));
    let pocket = Bore::new(recess).then(Step::Bore { r: recess, depth }).then(Step::Shoulder { r: 0.0 });
    let mut heads = Shape::new();
    for &c in screws {
        lid.append_at(&pocket.shape(32), Affine3A::from_translation(xz(c, y0 + h)));
        heads.append_at(&slotted_head(head, 0.6 * head), Affine3A::from_translation(xz(c, y0 + h - depth)));
    }
    (lid, heads)
}

fn recess_depth(h: f32, head: f32) -> f32 {
    (0.5 * h).min(0.7 * head)
}

fn offset_outline(outline: &[Vec2], d: f32) -> Vec<Vec2> {
    crate::mesh::offset(outline, d)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BoxMaterial {
    Polymer,
    DieCast,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Wall {
    PosX,
    NegX,
    PosZ,
    NegZ,
}

impl Wall {
    pub const ALL: [Wall; 4] = [Wall::PosX, Wall::NegX, Wall::PosZ, Wall::NegZ];

    pub fn normal(self) -> Vec3 {
        match self {
            Wall::PosX => Vec3::X,
            Wall::NegX => Vec3::NEG_X,
            Wall::PosZ => Vec3::Z,
            Wall::NegZ => Vec3::NEG_Z,
        }
    }

    pub fn along(self) -> Vec3 {
        if self.normal().x != 0.0 { Vec3::Z } else { Vec3::X }
    }

    fn opposite(self) -> Wall {
        match self {
            Wall::PosX => Wall::NegX,
            Wall::NegX => Wall::PosX,
            Wall::PosZ => Wall::NegZ,
            Wall::NegZ => Wall::PosZ,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Entry {
    pub wall: Wall,
    pub along: f32,
    pub y: f32,
    pub d: f32,
    pub double: bool,
}

#[derive(Clone, Debug)]
pub struct JunctionBox {
    pub material: BoxMaterial,
    pub width: f32,
    pub depth: f32,
    pub height: f32,
    pub lid_height: f32,
    pub wall: f32,
    pub corner: f32,
    pub finish: Finish,
    pub screw_finish: Finish,
    pub screw: &'static Metric,
    pub head: f32,
    pub open: bool,
    pub gasket: Option<Finish>,
    pub entries: Vec<Entry>,
    pub floor_cuts: Vec<Cut>,
    pub lugs: bool,
    pub lid_ribs: u32,
}

const LUG: f32 = 4.0 * MM;

impl JunctionBox {
    pub fn sample(rng: &mut Rng) -> Self {
        if rng.chance(0.5) { Self::polymer(rng) } else { Self::die_cast(rng) }
    }

    pub fn polymer(rng: &mut Rng) -> Self {
        let w = rng.range(&(75.0..250.0)) * MM;
        let d = (w * rng.range(&(0.5..1.0))).max(65.0 * MM);
        let h = rng.range(&(0.35..0.7)) * d.min(140.0 * MM);
        let lid_h = rng.range(&(0.15..0.3)) * h;
        let corner = rng.range(&(4.0..12.0)) * MM;
        let (polymer, color) = match rng.below(5) {
            0..=2 => ("ABS RAL 7035", Vec3::new(0.62, 0.64, 0.62)),
            3 => ("PC RAL 7035", Vec3::new(0.6, 0.62, 0.6)),
            _ => ("PP gray", Vec3::new(0.42, 0.43, 0.43)),
        };
        let finish = Finish { name: polymer, material: finish::molded(rng, color) };
        let head = rng.range(&(7.0..9.0)) * MM;
        let walls = if rng.chance(0.5) { 2 } else { 4 };
        let r = 0.5 * *rng.choose(&[20.0, 25.0, 25.0, 32.0]) * MM;
        let body_h = h - lid_h;
        let mut entries = Vec::new();
        for (k, wall) in Wall::ALL.into_iter().enumerate() {
            if k >= walls || r > 0.4 * body_h {
                continue;
            }
            let span = if wall.normal().x != 0.0 { d } else { w };
            let count = ((span - 2.0 * corner) / (2.6 * r)).floor().clamp(1.0, 3.0) as i32;
            for i in 0..count {
                let along = (i as f32 - 0.5 * (count - 1) as f32) * 2.6 * r;
                entries.push(Entry { wall, along, y: 0.45 * body_h, d: 2.0 * r, double: true });
            }
        }
        let lugs = rng.chance(0.4);
        Self {
            material: BoxMaterial::Polymer,
            width: w,
            depth: d,
            height: h,
            lid_height: lid_h,
            wall: rng.range(&(2.5..3.5)) * MM,
            corner,
            finish,
            screw_finish: Finish { name: "plastic", material: Material::plastic(color * 0.95, 0.4) },
            screw: Metric::of(4.0),
            head,
            open: false,
            gasket: None,
            entries,
            floor_cuts: Vec::new(),
            lugs,
            lid_ribs: 0,
        }
    }

    pub fn die_cast(rng: &mut Rng) -> Self {
        let w = rng.range(&(60.0..260.0)) * MM;
        let d = (w * rng.range(&(0.45..1.0))).max(50.0 * MM);
        let h = rng.range(&(30.0..90.0)) * MM;
        let t = rng.range(&(3.0..5.0)) * MM;
        let corner = rng.range(&(t / MM + 5.0..t / MM + 12.0)) * MM;
        let painted = rng.chance(0.55);
        let color = finish::machine_color(rng);
        let open = rng.chance(0.35);
        let finish = if painted {
            Finish { name: "AlSi12, powder coated", material: finish::powder_coat(rng, color) }
        } else {
            Finish { name: "AlSi12", material: finish::cast_aluminium(rng) }
        };
        let lid_h = rng.range(&(0.15..0.3)) * h;
        let screw = Metric::of(if rng.chance(0.5) { 4.0 } else { 5.0 });
        let gasket = open.then(|| finish::elastomer(rng).into());
        let lid_ribs = if rng.chance(0.4) { rng.count(&(3..8)) } else { 0 };
        Self {
            material: BoxMaterial::DieCast,
            width: w,
            depth: d,
            height: if open { h + lid_h } else { h },
            lid_height: lid_h,
            wall: t,
            corner,
            finish,
            screw_finish: Finish { name: "stainless", material: finish::stainless(rng, finish::Grain::None) },
            screw,
            head: 1.7 * screw.d * MM,
            open,
            gasket,
            entries: Vec::new(),
            floor_cuts: Vec::new(),
            lugs: false,
            lid_ribs,
        }
    }

    pub fn body_height(&self) -> f32 {
        self.height - self.lid_height
    }

    pub fn lid_seat(&self) -> f32 {
        self.body_height() + if self.material == BoxMaterial::Polymer { 0.4 * MM } else { 0.3 * MM }
    }

    fn outline(&self) -> Vec<Vec2> {
        rounded_rect(Vec2::new(self.width, self.depth), self.corner)
    }

    fn draft(&self) -> f32 {
        self.body_height() * if self.material == BoxMaterial::Polymer { 0.01 } else { 0.012 }
    }

    fn boss_radius(&self) -> f32 {
        0.5 * self.screw.d * MM + 2.5 * MM
    }

    fn screw_spots(&self) -> [Vec2; 4] {
        let e = match self.material {
            BoxMaterial::Polymer => self.corner.max(0.5 * self.head + 2.0 * MM) + 1.0 * MM,
            BoxMaterial::DieCast => self.wall + self.boss_radius() - 0.5 * MM,
        };
        corners(self.width, self.depth, e)
    }

    pub fn lid_screws(&self) -> Vec<BoltHole> {
        let seat = self.lid_seat() + self.lid_height - recess_depth(self.lid_height, self.head);
        self.screw_spots()
            .iter()
            .map(|c| BoltHole {
                at: xz(*c, seat),
                axis: Vec3::NEG_Y,
                d: self.screw.d * MM,
                depth: seat - self.wall,
                thread: Some(self.screw),
            })
            .collect()
    }

    pub fn boss_tops(&self) -> Vec<Vec3> {
        self.screw_spots().iter().map(|c| xz(*c, self.body_height() - 1.7 * MM)).collect()
    }

    pub fn floor_top(&self) -> f32 {
        self.wall
    }

    pub fn inner_size(&self) -> Vec2 {
        let inset = 2.0 * (self.wall + self.draft() + 0.6 * self.wall);
        Vec2::new(self.width - inset, self.depth - inset)
    }

    pub fn entry_holes(&self) -> Vec<BoltHole> {
        self.entries
            .iter()
            .map(|e| BoltHole { at: self.entry_center(e), axis: -e.wall.normal(), d: e.d, depth: self.wall, thread: None })
            .collect()
    }

    fn entry_center(&self, e: &Entry) -> Vec3 {
        let n = e.wall.normal();
        let half = if n.x != 0.0 { 0.5 * self.width } else { 0.5 * self.depth };
        n * half + e.wall.along() * e.along + Vec3::Y * e.y
    }

    pub fn lug_holes(&self) -> Vec<BoltHole> {
        if !self.lugs {
            return Vec::new();
        }
        self.lug_centers()
            .iter()
            .map(|&at| BoltHole { at: xz(at, LUG), axis: Vec3::NEG_Y, d: clearance(5.0) * MM, depth: LUG, thread: None })
            .collect()
    }

    fn lug_centers(&self) -> Vec<Vec2> {
        corners(self.width, self.depth, self.corner).iter().map(|&c| c + c.normalize() * (self.corner + 4.0 * MM)).collect()
    }

    pub fn holes(&self) -> Vec<BoltHole> {
        let mut holes = self.lid_screws();
        holes.extend(self.lug_holes());
        holes
    }

    fn designation(&self, what: &str) -> String {
        let shown = if self.open { self.body_height() } else { self.height };
        let (kind, rating) = match self.material {
            BoxMaterial::Polymer => ("junction box", ", IP65"),
            BoxMaterial::DieCast => ("die-cast box", ""),
        };
        format!("{kind} {:.0}×{:.0}×{:.0}, {}{rating}{what}", self.width / MM, self.depth / MM, shown / MM, self.finish.name)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        if self.open {
            let mut part = self.build_body(rng);
            part.name = self.designation(", lid off");
            if let Some(g) = &self.gasket {
                part.name = format!("{}, {} gasket", part.name, g.name);
            }
            return part;
        }
        let mut part = Part::new("enclosure", self.designation(""));
        let body_m = part.material(self.finish.material.clone());
        let body_h = self.body_height();
        let r1 = if self.material == BoxMaterial::Polymer { 0.8 * MM } else { 0.5 * MM };
        part.add(body_m, &rounded_slab(&offset_outline(&self.outline(), -self.draft()), 0.0, body_h, 1.5 * MM, r1));
        self.add_outside(&mut part, body_m);
        let top = self.add_lid(&mut part, body_m, self.lid_seat());
        part.hull(hull::cuboid(Vec3::new(-0.5 * self.width, 0.0, -0.5 * self.depth), Vec3::new(0.5 * self.width, top, 0.5 * self.depth)));
        part.symmetry(self.symmetry());
        part
    }

    pub fn build_body(&self, _rng: &mut Rng) -> Part {
        let mut part = Part::new("enclosure", self.designation(", body"));
        let cast = part.material(self.finish.material.clone());
        let (w, d, t) = (self.width, self.depth, self.wall);
        let body_h = self.body_height();
        let outline = self.outline();
        let floor = t;
        let fi = 0.6 * t;
        let (g0, g1, gd) = (0.25 * t, 0.75 * t, 0.5 * t);
        let rim = [
            Vec2::new(0.0, body_h - 0.4 * MM),
            Vec2::new(-0.4 * MM, body_h),
            Vec2::new(-g0, body_h),
            Vec2::new(-g0, body_h - gd),
            Vec2::new(-g1, body_h - gd),
            Vec2::new(-g1, body_h),
            Vec2::new(-t, body_h),
        ];
        part.add(cast, &cup(&outline, body_h, t, floor, 1.5 * MM, fi, self.draft(), &rim, &outlines(&self.floor_cuts)));
        if let Some(g) = &self.gasket {
            let gasket = part.material(g.material.clone());
            let rc = 0.5 * (g1 - g0) * 0.95;
            let mut section: Vec<Vec2> = circle_at(Vec2::new(-0.5 * (g0 + g1), body_h - gd + rc), rc, 10);
            section.reverse();
            section.push(section[0]);
            part.add(gasket, &lathe(&outline, &section));
        }
        let boss_h = body_h - floor - 1.5 * MM;
        let minor = 0.42 * self.screw.d * MM;
        for c in self.screw_spots() {
            let mut boss = tube(minor, self.boss_radius(), 0.0, boss_h, 0.4 * MM, 32);
            boss.append(&cylinder(minor + 0.1 * MM, -0.1 * MM, 0.3 * MM, 0.0, 32));
            part.add(cast, &boss.transformed(Affine3A::from_translation(xz(c, floor - 0.2 * MM))));
        }
        self.add_outside(&mut part, cast);
        part.hull(hull::cuboid(Vec3::new(-0.5 * w, 0.0, -0.5 * d), Vec3::new(0.5 * w, floor, 0.5 * d)));
        for (lo, hi) in [
            (Vec2::new(-0.5 * w, -0.5 * d), Vec2::new(0.5 * w, -0.5 * d + t)),
            (Vec2::new(-0.5 * w, 0.5 * d - t), Vec2::new(0.5 * w, 0.5 * d)),
            (Vec2::new(-0.5 * w, -0.5 * d), Vec2::new(-0.5 * w + t, 0.5 * d)),
            (Vec2::new(0.5 * w - t, -0.5 * d), Vec2::new(0.5 * w, 0.5 * d)),
        ] {
            part.hull(hull::cuboid(Vec3::new(lo.x, 0.0, -hi.y), Vec3::new(hi.x, body_h, -lo.y)));
        }
        part.symmetry(self.symmetry());
        part
    }

    pub fn build_lid(&self, _rng: &mut Rng) -> Part {
        let mut part = Part::new("enclosure", self.designation(", lid"));
        let m = part.material(self.finish.material.clone());
        let top = self.add_lid(&mut part, m, 0.0);
        part.hull(hull::cuboid(Vec3::new(-0.5 * self.width, 0.0, -0.5 * self.depth), Vec3::new(0.5 * self.width, top, 0.5 * self.depth)));
        part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
        part
    }

    pub fn build_lid_bare(&self, rng: &mut Rng) -> Part {
        let mut part = self.build_lid(rng);
        part.name = self.designation(", lid without screws");
        part.pieces.remove(1);
        part
    }

    fn add_lid(&self, part: &mut Part, m: usize, y0: f32) -> f32 {
        let lid_h = self.lid_height;
        let fillet = if self.material == BoxMaterial::Polymer { 0.35 } else { 0.3 } * lid_h;
        let screws = self.screw_spots();
        let (lid, heads) = lid_with_screws(&self.outline(), y0, lid_h, fillet.min(self.corner - 0.5 * MM), &screws, self.head);
        part.add(m, &lid);
        let screw_m = part.material(self.screw_finish.material.clone());
        part.add(screw_m, &heads);
        let top = y0 + lid_h;
        if self.lid_ribs < 2 {
            return top;
        }
        let (w, d) = (self.width, self.depth);
        let e = 0.5 * w - screws[0].x;
        let boss_r = self.boss_radius();
        let span = d - 2.0 * e - 2.0 * boss_r;
        for k in 0..self.lid_ribs {
            let z = (k as f32 / (self.lid_ribs - 1) as f32 - 0.5) * span;
            let rib = rounded_rect(Vec2::new(w - 2.0 * e - 2.0 * boss_r - 4.0 * MM, 2.0 * MM), 0.9 * MM);
            let rib: Vec<Vec2> = rib.into_iter().map(|p| p + Vec2::new(0.0, z)).collect();
            part.add(m, &rounded_slab(&rib, top - 0.8 * MM, top + 1.7 * MM, 0.0, 0.8 * MM));
        }
        top + 2.2 * MM
    }

    fn add_outside(&self, part: &mut Part, m: usize) {
        for e in &self.entries {
            part.add(m, &knockout(self.entry_center(e), e.wall.normal(), 0.5 * e.d, 0.3 * MM, e.double));
        }
        if self.lugs {
            let hole = 0.5 * clearance(5.0) * MM;
            for at in self.lug_centers() {
                let ear: Vec<Vec2> = rounded_rect(Vec2::new(12.0, 12.0) * MM, 5.0 * MM).into_iter().map(|p| p + at).collect();
                part.add(m, &plate(&ear, &[circle_at(at, hole, 24)], 0.0, LUG, 0.4 * MM));
                part.hull(hull::transformed(&hull::prism(&ear, 0.0, LUG), LAY_FLAT));
            }
        }
    }

    fn symmetry(&self) -> Symmetry {
        let entries = self.entries.iter().all(|e| {
            self.entries.iter().any(|o| {
                o.wall == e.wall.opposite()
                    && (o.along + e.along).abs() < 1e-6
                    && (o.y - e.y).abs() < 1e-6
                    && (o.d - e.d).abs() < 1e-6
                    && o.double == e.double
            })
        });
        if entries && invariant(&self.floor_cuts, |p| -p) { Symmetry::cyclic(Vec3::Y, 2) } else { Symmetry::none() }
    }
}

#[derive(Clone, Debug)]
pub struct WallBox {
    pub width: f32,
    pub height: f32,
    pub depth: f32,
    pub door_depth: f32,
    pub flange: f32,
    pub sheet: f32,
    pub finish: Finish,
    pub plate_finish: Finish,
}

impl WallBox {
    pub fn sample(rng: &mut Rng) -> Self {
        let width = rng.range(&(150.0..400.0)) * MM;
        let height = (width * rng.range(&(0.6..1.3))).clamp(150.0 * MM, 400.0 * MM);
        let depth = rng.range(&(80.0..210.0)) * MM;
        let color = if rng.chance(0.7) { Vec3::new(0.62, 0.64, 0.62) } else { finish::machine_color(rng) };
        let finish = Finish { name: "powder coated", material: finish::powder_coat(rng, color) };
        let plate_finish = Finish { name: "galvanized", material: finish::galvanized(rng) };
        let door_depth = rng.range(&(18.0..25.0)) * MM;
        let flange = rng.range(&(12.0..18.0)) * MM;
        Self { width, height, depth, door_depth, flange, sheet: 1.5 * MM, finish, plate_finish }
    }

    pub fn body_depth(&self) -> f32 {
        self.depth - self.door_depth
    }

    pub fn hinge(&self) -> (Vec3, Vec3) {
        (Vec3::new(-0.5 * self.width - 0.5 * MM, self.body_depth() + 0.6 * MM, 0.0), Vec3::Z)
    }

    pub fn mounting_plate(&self) -> (Vec2, Vec3) {
        let t = self.sheet;
        (Vec2::new(self.width - 2.0 * (t + 8.0 * MM), self.height - 2.0 * (t + 8.0 * MM)), Vec3::new(0.0, t + 12.0 * MM, 0.0))
    }

    pub fn opening(&self) -> Vec2 {
        Vec2::new(self.width - 2.0 * self.flange, self.height - 2.0 * self.flange)
    }

    pub fn gland_plate(&self) -> (Vec3, Vec3, Vec2) {
        let d = self.body_depth();
        (Vec3::new(0.0, 0.5 * d, -0.5 * self.height - 2.0 * MM), Vec3::NEG_Z, Vec2::new(0.6 * self.width, 0.6 * d))
    }

    pub fn holes(&self) -> Vec<BoltHole> {
        self.bracket_tabs()
            .iter()
            .map(|&(_, hole)| BoltHole { at: xz(hole, 2.0 * MM), axis: Vec3::NEG_Y, d: 8.0 * MM, depth: 2.0 * MM, thread: None })
            .collect()
    }

    fn bracket_tabs(&self) -> Vec<(Vec2, Vec2)> {
        corners(self.width, self.height, 0.0)
            .iter()
            .map(|&c| {
                let dir = Vec2::new(c.x.signum(), 0.0);
                let at = c + dir * 12.0 * MM - Vec2::new(0.0, c.y.signum() * 15.0 * MM);
                (at, at + dir * 6.0 * MM)
            })
            .collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (w, hgt, depth) = (self.width, self.height, self.depth);
        let mut part = Part::new(
            "enclosure",
            format!("wall-mounting enclosure {:.0}×{:.0}×{:.0}, sheet steel, {}, IP66", w / MM, hgt / MM, depth / MM, self.finish.name),
        );
        let paint_m = self.finish.material.clone();
        let dark_m = Material::plastic(Vec3::splat(0.03), 0.45);
        let paint = part.material(paint_m.clone());
        let dark = part.material(dark_m.clone());
        let plate_m = part.material(self.plate_finish.material.clone());
        let t = self.sheet;
        let outline = rounded_rect(Vec2::new(w, hgt), 4.0 * MM);
        let body_d = self.body_depth();
        let rim = [Vec2::new(0.0, body_d - 0.5 * t), Vec2::new(-t, body_d - 0.5 * t)];
        part.add(paint, &cup(&outline, body_d - 0.5 * t, t, t, 1.5 * MM, 0.6 * MM, 0.0, &rim, &[]));
        let flange = self.flange;
        let opening = rounded_rect(self.opening(), 3.0 * MM);
        let (walls, faces) = extrude(&outline, std::slice::from_ref(&opening), body_d - t, body_d);
        part.add(paint, &walls.transformed(LAY_FLAT));
        part.add(paint, &faces.transformed(LAY_FLAT));
        let (plate, _) = self.mounting_plate();
        let (p0, p1) = (t + 10.0 * MM, t + 12.0 * MM);
        part.add(plate_m, &rounded_slab(&rounded_rect(plate, 3.0 * MM), p0, p1, 0.0, 0.4 * MM));
        for c in corners(plate.x, plate.y, 12.0 * MM) {
            part.add(
                plate_m,
                &cylinder(4.0 * MM, t - 0.2 * MM, p0 + 0.1 * MM, 0.0, 16).transformed(Affine3A::from_translation(xz(c, 0.0))),
            );
        }
        part.hull(hull::cuboid(Vec3::new(-0.5 * w, 0.0, -0.5 * hgt), Vec3::new(0.5 * w, t, 0.5 * hgt)));
        part.hull(hull::cuboid(Vec3::new(-0.5 * plate.x, t, -0.5 * plate.y), Vec3::new(0.5 * plate.x, p1, 0.5 * plate.y)));
        let (hw, hh) = (0.5 * w, 0.5 * hgt);
        for (wall, lip) in [
            ((Vec2::new(-hw, -hh), Vec2::new(hw, -hh + t)), (Vec2::new(-hw, -hh), Vec2::new(hw, -hh + flange))),
            ((Vec2::new(-hw, hh - t), Vec2::new(hw, hh)), (Vec2::new(-hw, hh - flange), Vec2::new(hw, hh))),
            ((Vec2::new(-hw, -hh), Vec2::new(-hw + t, hh)), (Vec2::new(-hw, -hh), Vec2::new(-hw + flange, hh))),
            ((Vec2::new(hw - t, -hh), Vec2::new(hw, hh)), (Vec2::new(hw - flange, -hh), Vec2::new(hw, hh))),
        ] {
            let mut h = hull::cuboid(Vec3::new(wall.0.x, 0.0, wall.0.y), Vec3::new(wall.1.x, body_d, wall.1.y));
            h.extend(hull::cuboid(Vec3::new(lip.0.x, body_d - t, lip.0.y), Vec3::new(lip.1.x, body_d, lip.1.y)));
            part.hull(h);
        }
        let hinge_r = 4.5 * MM;
        let (hinge, axis) = self.hinge();
        for z in [-0.35 * hgt, 0.35 * hgt] {
            let place = Affine3A::from_translation(hinge + Vec3::Z * z) * Affine3A::from_rotation_x(FRAC_PI_2);
            part.add(dark, &cylinder(hinge_r, -18.0 * MM, 18.0 * MM, 0.6 * MM, 24).transformed(place));
            part.hull(hull::transformed(&hull::cylinder(hinge_r, -18.0 * MM, 18.0 * MM), place));
        }
        for (at, hole_at) in self.bracket_tabs() {
            let tab: Vec<Vec2> = rounded_rect(Vec2::new(30.0, 20.0) * MM, 3.0 * MM).into_iter().map(|p| p + at).collect();
            let hole = circle_at(hole_at, 4.0 * MM, 20);
            let (walls, faces) = extrude(&tab, std::slice::from_ref(&hole), 0.0, 2.0 * MM);
            part.add(paint, &walls.transformed(LAY_FLAT));
            part.add(paint, &faces.transformed(LAY_FLAT));
            let mut pts = hull::prism(&tab, 0.0, 2.0 * MM);
            for p in &mut pts {
                *p = Vec3::new(p.x, p.z, -p.y);
            }
            part.hull(pts);
        }
        let gland = rounded_rect(Vec2::new(0.6 * w, 0.6 * body_d), 3.0 * MM);
        let up = Affine3A::from_translation(Vec3::new(0.0, 0.5 * body_d, -0.5 * hgt)) * LAY_FLAT;
        part.add(paint, &rounded_slab(&gland, -0.5 * MM, 2.0 * MM, 0.0, 0.6 * MM).transformed(up));
        part.hull(hull::cuboid(Vec3::new(-0.3 * w, 0.2 * body_d, -0.5 * hgt - 2.0 * MM), Vec3::new(0.3 * w, 0.8 * body_d, -0.5 * hgt)));

        let door = part.joint("door", Joint::revolute("hinge", 0, 0, axis, hinge, 0.0..PI));
        let door_paint = part.material_on(door, paint_m);
        let door_dark = part.material_on(door, dark_m.clone());
        let door_outline = offset_outline(&outline, -MM);
        let (y0, pan) = (body_d + 1.2 * MM, depth - body_d - 1.2 * MM);
        let pan_rim = [Vec2::new(0.0, pan), Vec2::new(-t, pan)];
        let turn = Affine3A::from_translation(Vec3::Y * depth) * Affine3A::from_rotation_x(PI);
        part.add(door_paint, &cup(&door_outline, pan, t, t, 1.0 * MM, 0.5 * t, 0.0, &pan_rim, &[]).transformed(turn));
        let (dw, dh) = (0.5 * w - MM, 0.5 * hgt - MM);
        part.hull_on(door, hull::cuboid(Vec3::new(-dw, depth - t, -dh), Vec3::new(dw, depth, dh)));
        for (lo, hi) in [
            (Vec3::new(-dw, y0, -dh), Vec3::new(dw, depth, -dh + t)),
            (Vec3::new(-dw, y0, dh - t), Vec3::new(dw, depth, dh)),
            (Vec3::new(-dw, y0, -dh), Vec3::new(-dw + t, depth, dh)),
            (Vec3::new(dw - t, y0, -dh), Vec3::new(dw, depth, dh)),
        ] {
            part.hull_on(door, hull::cuboid(lo, hi));
        }
        let lock_at = Vec3::new(0.5 * w - 25.0 * MM, depth, 0.0);
        let escutcheon = revolve(
            &crate::mesh::rounded(
                &[Vec2::new(0.0, -MM), Vec2::new(11.0 * MM, -MM), Vec2::new(11.0 * MM, 2.0 * MM), Vec2::new(0.0, 4.0 * MM)],
                &[crate::mesh::Corner::Sharp, crate::mesh::Corner::Sharp, crate::mesh::Corner::Fillet(2.0 * MM)],
                false,
            ),
            32,
        );
        part.add(door_dark, &escutcheon.transformed(Affine3A::from_translation(lock_at)));
        part.hull_on(door, hull::transformed(&hull::cylinder(11.0 * MM, 0.0, 4.0 * MM), Affine3A::from_translation(lock_at)));
        let lock = part.joint("lock", Joint::revolute("lock", door, 0, Vec3::Y, lock_at, 0.0..FRAC_PI_2));
        let wing = part.material_on(lock, dark_m);
        let cam_m = part.material_on(lock, finish::zinc_plated(rng));
        let (wing_lo, wing_hi) = (lock_at + Vec3::new(-2.5, 3.0, -7.0) * MM, lock_at + Vec3::new(2.5, 7.0, 7.0) * MM);
        part.add(wing, &crate::mesh::cuboid(wing_lo, wing_hi));
        part.hull_on(lock, hull::cuboid(wing_lo, wing_hi));
        let (c0, c1) = (depth - t - 7.0 * MM, depth - t - 5.0 * MM);
        let at = Affine3A::from_translation(Vec3::new(lock_at.x, 0.0, lock_at.z));
        part.add(cam_m, &cylinder(4.0 * MM, c0 + 0.5 * MM, depth - t + 0.2 * MM, 0.4 * MM, 20).transformed(at));
        let cam = slot(Vec2::ZERO, Vec2::new(16.0 * MM, 0.0), 5.0 * MM, 8);
        part.add(cam_m, &rounded_slab(&cam, c0, c1, 0.0, 0.3 * MM).transformed(at));
        part.hull_on(
            lock,
            hull::cuboid(lock_at + Vec3::new(-5.0 * MM, c0 - depth, -5.0 * MM), lock_at + Vec3::new(21.0 * MM, c1 - depth, 5.0 * MM)),
        );
        part.hull_on(
            lock,
            hull::cuboid(lock_at + Vec3::new(-4.0 * MM, c1 - depth, -4.0 * MM), lock_at + Vec3::new(4.0 * MM, -t, 4.0 * MM)),
        );
        part
    }
}

#[derive(Clone, Debug)]
pub struct PlasticHousing {
    pub width: f32,
    pub depth: f32,
    pub height: f32,
    pub wall: f32,
    pub corner: f32,
    pub assembled: bool,
    pub finish: Finish,
    pub screw_finish: Finish,
    pub cuts: Vec<Cut>,
    pub ribs: u32,
}

impl PlasticHousing {
    pub fn sample(rng: &mut Rng) -> Self {
        let w = rng.range(&(60.0..200.0)) * MM;
        let d = (w * rng.range(&(0.4..0.9))).max(40.0 * MM);
        let h = rng.range(&(0.12..0.3)) * w.min(120.0 * MM) + 8.0 * MM;
        let t = rng.range(&(1.8..3.0)) * MM;
        let corner = rng.range(&(0.08..0.25)) * d + t;
        let assembled = rng.chance(0.4);
        let (resin, color) = match rng.below(6) {
            0 | 1 => ("ABS", Vec3::splat(rng.range(&(0.02..0.05)))),
            2 => ("ABS", Vec3::new(0.75, 0.75, 0.72)),
            3 => ("PC/ABS", Vec3::new(0.3, 0.32, 0.34)),
            4 => ("PA6 GF", Vec3::splat(0.04)),
            _ => ("ABS", finish::machine_color(rng)),
        };
        let finish = Finish { name: resin, material: Material::plastic(color, rng.range(&(0.35..0.65))) };
        let mut cuts = Vec::new();
        if rng.chance(0.6) && w > 70.0 * MM {
            cuts.push(Cut::Rect { center: Vec2::new(-0.15 * w, 0.0), size: Vec2::new(0.45 * w, 0.4 * d), radius: 2.0 * MM });
            for k in 0..rng.count(&(1..4)) {
                cuts.push(Cut::hole(Vec2::new(0.25 * w, (k as f32 - 1.0) * 0.25 * d), 8.0 * MM));
            }
        }
        let screw_finish = Finish { name: "black oxide", material: finish::black_oxide(rng) };
        let ribs = rng.below(3) as u32;
        Self { width: w, depth: d, height: h, wall: t, corner, assembled, finish, screw_finish, cuts, ribs }
    }

    fn boss_spots(&self) -> Vec<Vec2> {
        corners(self.width, self.depth, self.corner.max(self.wall + 4.5 * MM)).to_vec()
    }

    pub fn shell_frames(&self) -> [Affine3A; 2] {
        [Affine3A::IDENTITY, Affine3A::from_translation(Vec3::Y * (2.0 * self.height + 0.2 * MM)) * Affine3A::from_rotation_x(PI)]
    }

    pub fn boss_tops(&self) -> Vec<Vec3> {
        self.boss_spots().iter().map(|&c| xz(c, self.height - 1.7 * MM)).collect()
    }

    pub fn screws(&self) -> Vec<BoltHole> {
        self.boss_spots()
            .iter()
            .map(|&c| BoltHole { at: xz(c, 0.0), axis: Vec3::Y, d: 2.5 * MM, depth: 2.0 * self.height, thread: None })
            .collect()
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let (w, d, h, t) = (self.width, self.depth, self.height, self.wall);
        let assembled = self.assembled;
        let corner = self.corner;
        let outline = rounded_rect(Vec2::new(w, d), corner);
        let mut part = Part::new(
            "plastic_housing",
            format!(
                "{} {:.0}×{:.0}×{:.0}, {}",
                if assembled { "molded housing" } else { "molded housing shell" },
                w / MM,
                d / MM,
                if assembled { 2.0 * h } else { h } / MM,
                self.finish.name
            ),
        );
        let shell_m = part.material(self.finish.material.clone());
        let rb = (0.35 * h).min(corner - t - 1.0 * MM).max(1.0 * MM);
        let draft = 0.015 * h;
        let fi = 0.5 * t;
        let lip = 1.5 * MM;
        let rim = [
            Vec2::new(0.0, h - 0.4 * MM),
            Vec2::new(-0.4 * MM, h),
            Vec2::new(-0.45 * t, h),
            Vec2::new(-0.45 * t, h + lip),
            Vec2::new(-t, h + lip),
        ];
        let holes = outlines(&self.cuts);
        let shell = cup(&outline, h, t, t, rb, fi, draft, &rim, &holes);
        let bosses = self.boss_spots();
        if assembled {
            let top_rim = [Vec2::new(0.0, h - 0.4 * MM), Vec2::new(-0.4 * MM, h), Vec2::new(-t, h)];
            let top = cup(&outline, h, t, t, rb, fi, draft, &top_rim, &[]);
            let flip = self.shell_frames()[1];
            part.add(shell_m, &shell.transformed(flip));
            part.add(shell_m, &top);
            let screw_m = part.material(self.screw_finish.material.clone());
            for &c in &bosses {
                let head = slotted_head(5.5 * MM, 2.2 * MM);
                part.add(screw_m, &head.transformed(Affine3A::from_translation(xz(c, -0.3 * MM)) * Affine3A::from_rotation_x(PI)));
            }
            if !self.cuts.is_empty() {
                let glass =
                    part.material(Material { clearcoat: 1.0, clearcoat_roughness: 0.02, ..Material::plastic(Vec3::splat(0.01), 0.05) });
                for (cut, hole) in self.cuts.iter().zip(&holes) {
                    match cut {
                        Cut::Hole { at, d } => {
                            let key = cylinder(0.5 * d - 0.4 * MM, -MM, t + 0.2 * MM, 0.5 * MM, 24);
                            part.add(glass, &key.transformed(flip * Affine3A::from_translation(xz(*at, 0.0))));
                        }
                        _ => {
                            let window = offset_outline(hole, -0.05 * MM);
                            part.add(glass, &rounded_slab(&window, 0.6 * MM, t + 0.2 * MM, 0.0, 0.0).transformed(flip));
                        }
                    }
                }
            }
            part.hull(hull::cuboid(Vec3::new(-0.5 * w, -2.5 * MM, -0.5 * d), Vec3::new(0.5 * w, 2.0 * h + 1.5 * MM, 0.5 * d)));
            part.symmetry(Symmetry::none());
            return part;
        }
        part.add(shell_m, &shell);
        let boss_r = 3.5 * MM;
        let boss_h = h - 1.5 * MM;
        for &c in &bosses {
            let mut boss = tube(1.25 * MM, boss_r, 0.0, boss_h - t, 0.3 * MM, 24);
            boss.append(&cylinder(1.4 * MM, -0.1 * MM, 0.5 * MM, 0.0, 24));
            part.add(shell_m, &boss.transformed(Affine3A::from_translation(xz(c, t - 0.2 * MM))));
            for dir in [Vec2::new(c.x.signum(), 0.0), Vec2::new(0.0, c.y.signum())] {
                let len = if dir.x != 0.0 { 0.5 * w } else { 0.5 * d } - c.dot(dir).abs() - t + 0.5 * MM;
                let foot = (rb + fi).min(0.5 * len);
                let section = [
                    Vec2::new(0.0, 0.0),
                    Vec2::new(len - foot, 0.0),
                    Vec2::new(len, foot),
                    Vec2::new(len, 0.7 * boss_h),
                    Vec2::new(0.0, boss_h - 2.0 * t),
                ];
                let place = Affine3A::from_mat3_translation(
                    Mat3::from_cols(Vec3::new(dir.x, 0.0, -dir.y), Vec3::Y, Vec3::new(-dir.y, 0.0, -dir.x)),
                    xz(c, t - 0.2 * MM),
                );
                part.add(shell_m, &prism(&section, &[], -0.4 * t, 0.4 * t, 0.0).transformed(place));
            }
        }
        let ribs = self.ribs;
        for k in 0..ribs {
            let x = (k as f32 + 1.0) / (ribs + 1) as f32 * w - 0.5 * w;
            if holes.iter().flatten().any(|p| (p.x - x).abs() < 3.0 * MM) {
                continue;
            }
            let (l, c, y0) = (0.5 * d - t + 0.3 * MM, rb + fi, t - 0.2 * MM);
            let section = [
                Vec2::new(-l, y0 + c),
                Vec2::new(-l + c, y0),
                Vec2::new(l - c, y0),
                Vec2::new(l, y0 + c),
                Vec2::new(l, 0.45 * h),
                Vec2::new(-l, 0.45 * h),
            ];
            let across = Affine3A::from_mat3_translation(Mat3::from_cols(Vec3::NEG_Z, Vec3::Y, Vec3::X), Vec3::X * x);
            part.add(shell_m, &prism(&section, &[], -0.4 * t, 0.4 * t, 0.0).transformed(across));
        }
        for sign in [1.0f32, -1.0] {
            let section = [
                Vec2::new(0.0, h - 3.0 * MM),
                Vec2::new(1.2 * MM, h - 3.0 * MM),
                Vec2::new(1.2 * MM, h + lip + 3.0 * MM),
                Vec2::new(-0.8 * MM, h + lip + 3.0 * MM),
                Vec2::new(0.0, h + lip + 1.5 * MM),
            ];
            let place = Affine3A::from_mat3_translation(
                Mat3::from_cols(Vec3::new(0.0, 0.0, -sign), Vec3::Y, Vec3::X),
                Vec3::new(0.0, 0.0, -sign * (0.5 * d - t - 1.2 * MM)),
            );
            part.add(shell_m, &prism(&section, &[], -3.0 * MM, 3.0 * MM, 0.2 * MM).transformed(place));
        }
        part.hull(hull::cuboid(Vec3::new(-0.5 * w, 0.0, -0.5 * d), Vec3::new(0.5 * w, t, 0.5 * d)));
        for (lo, hi) in [
            (Vec2::new(-0.5 * w, -0.5 * d), Vec2::new(0.5 * w, -0.5 * d + t)),
            (Vec2::new(-0.5 * w, 0.5 * d - t), Vec2::new(0.5 * w, 0.5 * d)),
            (Vec2::new(-0.5 * w, -0.5 * d), Vec2::new(-0.5 * w + t, 0.5 * d)),
            (Vec2::new(0.5 * w - t, -0.5 * d), Vec2::new(0.5 * w, 0.5 * d)),
        ] {
            part.hull(hull::cuboid(Vec3::new(lo.x, 0.0, -hi.y), Vec3::new(hi.x, h + lip + 3.0 * MM, -lo.y)));
        }
        part
    }
}
