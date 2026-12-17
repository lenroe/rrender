use std::f32::consts::FRAC_PI_2;

use glam::{Affine3A, Mat3, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::build::{extrude, filleted, flat_face, mitred, rounded_slab};
use super::spec::{BoltHole, Finish};
use super::{clearance, mill_scale};
use crate::families::molded::split;
use crate::finish::{self, Grain};
use crate::hole::{Block, Bore, Feature, Step};
use crate::mesh::{Corner, LAY_FLAT, Shape, along, arc, circle, circle_at, prism, rect, rounded, rounded_rect, sweep};
use crate::metric::{MM, Metric};
use crate::{Part, hull, metric};

#[derive(Clone, Copy, Debug)]
pub struct SlotSystem {
    pub size: f32,
    pub opening: f32,
    pub lip: f32,
    pub groove: f32,
    pub depth: f32,
    pub wall: f32,
    pub slot: u32,
    pub tap: f32,
}

pub const SYSTEMS: [SlotSystem; 4] = [
    SlotSystem { size: 20.0, opening: 6.2, lip: 1.8, groove: 11.0, depth: 6.1, wall: 1.5, slot: 6, tap: 5.0 },
    SlotSystem { size: 30.0, opening: 8.2, lip: 2.2, groove: 16.5, depth: 9.0, wall: 2.0, slot: 8, tap: 8.0 },
    SlotSystem { size: 40.0, opening: 8.2, lip: 4.3, groove: 20.0, depth: 12.2, wall: 2.2, slot: 8, tap: 8.0 },
    SlotSystem { size: 45.0, opening: 10.2, lip: 4.5, groove: 23.5, depth: 14.0, wall: 2.5, slot: 10, tap: 10.0 },
];

impl SlotSystem {
    pub fn series(size: f32) -> Option<SlotSystem> {
        SYSTEMS.iter().find(|s| s.size == size).copied()
    }

    pub fn sample(rng: &mut Rng) -> SlotSystem {
        SYSTEMS[*rng.choose(&[0, 0, 1, 1, 2, 2, 2, 3])]
    }

    pub fn core_thread(&self) -> &'static Metric {
        Metric::of(self.tap)
    }

    pub fn opening_m(&self) -> f32 {
        self.opening * MM
    }

    pub fn lip_m(&self) -> f32 {
        self.lip * MM
    }

    pub fn groove_m(&self) -> f32 {
        self.groove * MM
    }

    pub fn depth_m(&self) -> f32 {
        self.depth * MM
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Profile {
    pub system: SlotSystem,
    pub modules: u32,
}

impl Profile {
    pub fn new(system: SlotSystem, modules: u32) -> Self {
        assert!((1..=2).contains(&modules), "a profile has one or two modules, not {modules}");
        Self { system, modules }
    }

    pub fn named(name: &str) -> Option<Self> {
        let parts: Vec<f32> = if let Some((a, b)) = name.split_once(['x', 'X', '×']) {
            vec![a.trim().parse().ok()?, b.trim().parse().ok()?]
        } else if name.len() == 4 && name.chars().all(|c| c.is_ascii_digit()) {
            vec![name[..2].parse().ok()?, name[2..].parse().ok()?]
        } else {
            return None;
        };
        let system = SlotSystem::series(parts[0])?;
        let modules = if parts[1] == parts[0] {
            1
        } else if parts[1] == 2.0 * parts[0] {
            2
        } else {
            return None;
        };
        Some(Self::new(system, modules))
    }

    pub fn sample(rng: &mut Rng) -> Self {
        let system = SlotSystem::sample(rng);
        let modules = if system.size <= 40.0 && rng.chance(0.3) { 2 } else { 1 };
        Self { system, modules }
    }

    pub fn name(&self) -> String {
        format!("{}×{}", self.system.size, self.system.size * self.modules as f32)
    }

    pub fn size(&self) -> Vec2 {
        Vec2::new(1.0, self.modules as f32) * self.system.size * MM
    }

    pub fn section(&self) -> (Vec<Vec2>, Vec<Vec<Vec2>>, Vec<Vec2>) {
        slot_section(&self.system, self.modules)
    }

    pub fn slots(&self) -> Vec<(Vec2, Vec2)> {
        let s = self.system.size * MM;
        let half = 0.5 * self.size();
        let mut out = Vec::new();
        for k in 0..self.modules {
            let y = -half.y + s * (k as f32 + 0.5);
            out.extend([(Vec2::new(half.x, y), Vec2::X), (Vec2::new(-half.x, y), Vec2::NEG_X)]);
        }
        out.extend([(Vec2::new(0.0, half.y), Vec2::Y), (Vec2::new(0.0, -half.y), Vec2::NEG_Y)]);
        out
    }

    pub fn cores(&self) -> Vec<Vec2> {
        let s = self.system.size * MM;
        (0..self.modules).map(|k| Vec2::new(0.0, (k as f32 - 0.5 * (self.modules - 1) as f32) * s)).collect()
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SlotLine {
    pub at: Vec3,
    pub normal: Vec3,
}

pub fn slot_section(sys: &SlotSystem, modules: u32) -> (Vec<Vec2>, Vec<Vec<Vec2>>, Vec<Vec2>) {
    let s = sys.size * MM;
    let (o, lip, g, d, w) = (0.5 * sys.opening * MM, sys.lip * MM, 0.5 * sys.groove * MM, sys.depth * MM, sys.wall * MM);
    let half = Vec2::new(0.5 * s, 0.5 * s * modules as f32);
    let corners = [Vec2::new(-half.x, -half.y), Vec2::new(half.x, -half.y), half, Vec2::new(-half.x, half.y)];
    let notch = [(-o, 0.0), (-o, lip), (-g, lip), (-g, d - (g - o)), (-o, d), (o, d), (g, d - (g - o)), (g, lip), (o, lip), (o, 0.0)];
    let mut outline = Vec::new();
    let mut finish = Vec::new();
    for i in 0..4 {
        let (a, b) = (corners[i], corners[(i + 1) % 4]);
        let along = (b - a).normalize();
        let inward = along.perp();
        outline.push(a);
        finish.push(Corner::Fillet(0.06 * s));
        let slots = ((b - a).length() / s).round() as u32;
        for k in 0..slots {
            let c = a + along * s * (k as f32 + 0.5);
            for (j, &(x, y)) in notch.iter().enumerate() {
                outline.push(c + along * x + inward * y);
                finish.push(if j == 0 || j == 9 { Corner::Chamfer(0.3 * MM) } else { Corner::Fillet(0.3 * MM) });
            }
        }
    }
    let outline = rounded(&outline, &finish, true);
    let mut chambers = Vec::new();
    let cores = Profile::new(*sys, modules).cores();
    let (a, e) = (g + w, 0.5 * s - w);
    if e - a > 2.4 * MM {
        let k = 0.45 * (e - a);
        let quadrant = [Vec2::new(a, e), Vec2::new(a, a + k), Vec2::new(a + k, a), Vec2::new(e, a), Vec2::new(e, e)];
        let quadrant = filleted(&quadrant, 0.4 * MM);
        for (m, &c) in cores.iter().enumerate() {
            for sign in [Vec2::new(1.0, 1.0), Vec2::new(-1.0, 1.0), Vec2::new(-1.0, -1.0), Vec2::new(1.0, -1.0)] {
                let inner = (sign.y > 0.0 && m + 1 < cores.len()) || (sign.y < 0.0 && m > 0);
                if !inner {
                    chambers.push(quadrant.iter().map(|p| c + *p * sign).collect());
                }
            }
        }
    }
    for pair in cores.windows(2) {
        let mid = 0.5 * (pair[0] + pair[1]);
        let reach = (d.min(0.5 * s - g) - w).max(0.0);
        if reach > 1.0 * MM {
            chambers.push(rounded_rect(Vec2::new(s - 2.0 * w, 2.0 * reach), 1.0 * MM).into_iter().map(|p| p + mid).collect());
        }
    }
    (outline, chambers, cores)
}

fn anodized_profile(rng: &mut Rng) -> Finish {
    if rng.chance(0.75) {
        ("natural anodized", finish::anodized(rng, None)).into()
    } else {
        ("black anodized", finish::anodized(rng, Some(Vec3::splat(0.03)))).into()
    }
}

fn along_x(length: f32) -> Affine3A {
    Affine3A::from_mat3_translation(Mat3::from_cols(Vec3::NEG_Z, Vec3::Y, Vec3::X), Vec3::new(-0.5 * length, 0.0, 0.0))
}

#[derive(Clone, Debug)]
pub struct Extrusion {
    pub profile: Profile,
    pub length: f32,
    pub tapped: [bool; 2],
    pub finish: Finish,
}

impl Extrusion {
    pub fn new(profile: Profile, length: f32, rng: &mut Rng) -> Self {
        Self { profile, length, tapped: [true, true], finish: anodized_profile(rng) }
    }

    pub fn sample(rng: &mut Rng) -> Self {
        let profile = Profile::sample(rng);
        let length = (rng.log_range(&(40.0..400.0)) / 5.0).round() * 5.0 * MM;
        let finish = anodized_profile(rng);
        let tapped = match rng.below(5) {
            0 => [false, false],
            1 => [false, true],
            _ => [true, true],
        };
        Self { profile, length, tapped, finish }
    }

    pub fn core_thread(&self) -> &'static Metric {
        self.profile.system.core_thread()
    }

    pub fn thread_depth(&self) -> f32 {
        (2.0 * self.profile.system.tap * MM).min(0.4 * self.length)
    }

    pub fn size(&self) -> Vec2 {
        self.profile.size()
    }

    pub fn slots(&self) -> Vec<SlotLine> {
        self.profile
            .slots()
            .into_iter()
            .map(|(at, n)| SlotLine { at: LAY_FLAT.transform_point3(at.extend(0.0)), normal: LAY_FLAT.transform_vector3(n.extend(0.0)) })
            .collect()
    }

    pub fn cores(&self) -> Vec<Vec3> {
        self.profile.cores().into_iter().map(|c| LAY_FLAT.transform_point3(c.extend(0.0))).collect()
    }

    pub fn end_holes(&self) -> Vec<BoltHole> {
        let tap = self.core_thread();
        let mut out = Vec::new();
        for c in self.cores() {
            for (end, y, axis) in [(0, 0.0, Vec3::Y), (1, self.length, Vec3::NEG_Y)] {
                if self.tapped[end] {
                    out.push(BoltHole { at: c + Vec3::Y * y, axis, d: tap.d * MM, depth: self.thread_depth(), thread: Some(tap) });
                }
            }
        }
        out
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mut part = self.catalog(rng);
        part.transform(LAY_FLAT * along_x(self.length).inverse());
        part
    }

    fn catalog(&self, rng: &mut Rng) -> Part {
        let (sys, length, modules) = (self.profile.system, self.length, self.profile.modules);
        let tap = self.core_thread();
        let mut part = Part::new(
            "extrusion_profile",
            format!(
                "aluminium profile {} slot {}, L = {:.0}, {}{}",
                self.profile.name(),
                sys.slot,
                length / MM,
                self.finish.name,
                match self.tapped {
                    [true, true] => format!(", both ends tapped {}", tap.name()),
                    [false, false] => String::new(),
                    _ => format!(", one end tapped {}", tap.name()),
                }
            ),
        );
        let sides = part.material(self.finish.material.clone());
        let cut = part.material(finish::aluminium(rng, Grain::None));

        let (outline, chambers, cores) = slot_section(&sys, modules);
        let (d, p) = (tap.d * MM, tap.pitch * MM);
        let minor = metric::internal_minor(d, p);
        let thread = self.thread_depth();
        let segments = 32;
        let near_thread = if self.tapped[0] { thread } else { 0.0 };
        let far = if self.tapped[1] {
            Bore::new(0.55 * d)
                .then(Step::Thread { d, pitch: p, depth: thread })
                .then(Step::Bore { r: minor, depth: length - thread - near_thread })
        } else {
            Bore::new(minor).then(Step::Bore { r: minor, depth: length - near_thread })
        };
        let near = self.tapped[0].then(|| Bore::tapped_through(d, p, thread));
        let mut cap_holes = chambers.clone();
        let mut near_holes = chambers.clone();
        let mut bores = Shape::new();
        for &c in &cores {
            cap_holes.push(circle_at(c, far.mouth, segments));
            bores.append_at(&far.shape(segments), along(c.extend(length), Vec3::Z));
            match &near {
                Some(b) => {
                    near_holes.push(circle_at(c, b.mouth, segments));
                    bores.append_at(&b.shape(segments), along(c.extend(0.0), Vec3::NEG_Z));
                }
                None => near_holes.push(circle_at(c, minor, segments)),
            }
        }
        let (walls, _) = extrude(&outline, &chambers, 0.0, length);
        let mut caps = flat_face(&outline, &cap_holes, length, true);
        caps.append(&flat_face(&outline, &near_holes, 0.0, false));
        let place = along_x(length);
        part.add(sides, &walls.transformed(place));
        part.add(cut, &caps.transformed(place));
        part.add(cut, &bores.transformed(place));

        let s = sys.size * MM;
        let o = 0.5 * sys.opening * MM;
        for &c in &cores {
            for sign in [Vec2::new(1.0, 1.0), Vec2::new(-1.0, 1.0), Vec2::new(-1.0, -1.0), Vec2::new(1.0, -1.0)] {
                let (lo, hi) = (c + Vec2::splat(o) * sign, c + Vec2::splat(0.5 * s) * sign);
                part.hull(hull::transformed(&hull::cuboid(lo.min(hi).extend(0.0), lo.max(hi).extend(length)), place));
            }
            let core = 0.5 * s - sys.depth * MM;
            part.hull(hull::transformed(&hull::cuboid((c - Vec2::splat(core)).extend(0.0), (c + Vec2::splat(core)).extend(length)), place));
        }
        let flip = if self.tapped[0] == self.tapped[1] { 2 } else { 1 };
        part.symmetry(match (modules, flip) {
            (1, 2) => Symmetry::dihedral(Vec3::X, 4, Vec3::Y),
            (1, _) => Symmetry::cyclic(Vec3::X, 4),
            (_, 2) => Symmetry::dihedral(Vec3::X, 2, Vec3::Y),
            _ => Symmetry::cyclic(Vec3::X, 2),
        });
        part
    }
}

pub const V_HALF_OPENING: f32 = 4.5 * MM;
pub const MODULE: f32 = 20.0 * MM;

#[derive(Clone, Copy, Debug)]
pub struct VSlotProfile {
    pub modules: (u32, u32),
    pub length: f32,
    pub black: bool,
}

impl VSlotProfile {
    pub fn sample(rng: &mut Rng) -> Self {
        let modules = *rng.choose(&[(1, 1), (1, 1), (1, 1), (1, 2), (1, 2), (1, 3), (1, 4), (2, 2)]);
        let length = (rng.range(&(60.0..500.0)) / 10.0).round() * 10.0 * MM;
        Self::new(modules, length, rng)
    }

    pub fn new(modules: (u32, u32), length: f32, rng: &mut Rng) -> Self {
        Self { modules, length, black: rng.chance(0.35) }
    }

    pub fn size(&self) -> Vec2 {
        Vec2::new(self.modules.0 as f32, self.modules.1 as f32) * MODULE
    }

    pub fn slots(&self) -> Vec<(Vec2, Vec2)> {
        let h = 0.5 * self.size();
        let mut out = Vec::new();
        for i in 0..self.modules.0 {
            let x = -h.x + MODULE * (i as f32 + 0.5);
            out.push((Vec2::new(x, -h.y), -Vec2::Y));
            out.push((Vec2::new(x, h.y), Vec2::Y));
        }
        for j in 0..self.modules.1 {
            let y = -h.y + MODULE * (j as f32 + 0.5);
            out.push((Vec2::new(-h.x, y), -Vec2::X));
            out.push((Vec2::new(h.x, y), Vec2::X));
        }
        out
    }

    pub fn cores(&self) -> Vec<Vec2> {
        let h = 0.5 * self.size();
        (0..self.modules.0)
            .flat_map(|i| (0..self.modules.1).map(move |j| Vec2::new(-h.x + MODULE * (i as f32 + 0.5), -h.y + MODULE * (j as f32 + 0.5))))
            .collect()
    }

    fn section(&self) -> (Vec<Vec2>, Vec<Vec<Vec2>>) {
        let h = 0.5 * self.size();
        let corners = [Vec2::new(-h.x, -h.y), Vec2::new(h.x, -h.y), h, Vec2::new(-h.x, h.y)];
        let notch = [
            (-4.5, 0.0),
            (-3.1, 1.4),
            (-3.1, 1.8),
            (-5.6, 1.8),
            (-5.6, 3.2),
            (-2.9, 6.1),
            (2.9, 6.1),
            (5.6, 3.2),
            (5.6, 1.8),
            (3.1, 1.8),
            (3.1, 1.4),
            (4.5, 0.0),
        ];
        let mut outline = Vec::new();
        let mut finish = Vec::new();
        for i in 0..4 {
            let (a, b) = (corners[i], corners[(i + 1) % 4]);
            let along = (b - a).normalize();
            let inward = along.perp();
            outline.push(a);
            finish.push(Corner::Fillet(1.5 * MM));
            let slots = ((b - a).length() / MODULE).round() as u32;
            for k in 0..slots {
                let c = a + along * MODULE * (k as f32 + 0.5);
                for (j, &(x, y)) in notch.iter().enumerate() {
                    outline.push(c + along * x * MM + inward * y * MM);
                    finish.push(if j == 0 || j == notch.len() - 1 { Corner::Fillet(0.3 * MM) } else { Corner::Fillet(0.25 * MM) });
                }
            }
        }
        let outline = rounded(&outline, &finish, true);
        let mut holes: Vec<Vec<Vec2>> = self.cores().iter().map(|&c| circle_at(c, 2.1 * MM, 24)).collect();
        let cores = self.cores();
        for (i, &a) in cores.iter().enumerate() {
            for &b in &cores[i + 1..] {
                if (a.distance(b) - MODULE).abs() < 1e-6 {
                    let mid = 0.5 * (a + b);
                    let across = if (a.x - b.x).abs() > 1e-6 { Vec2::new(4.4, 7.0) } else { Vec2::new(7.0, 4.4) } * MM;
                    holes.push(rounded_rect(across, 1.0 * MM).into_iter().map(|p| p + mid).collect());
                }
            }
        }
        (outline, holes)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let s = self.size();
        let mut part = Part::new(
            "extrusion_profile",
            format!(
                "V-groove profile {}{}×{} mm, {} anodized",
                metric::mm(s.x, 0),
                metric::mm(s.y, 0),
                metric::mm(self.length, 2),
                if self.black { "black" } else { "clear" }
            ),
        );
        let skin = part.material(if self.black { finish::anodized(rng, Some(Vec3::splat(0.03))) } else { finish::anodized(rng, None) });
        let cut = part.material(finish::aluminium(rng, Grain::V));
        let (outline, holes) = self.section();
        let shape = prism(&outline, &holes, 0.0, self.length, 0.15 * MM);
        let l = self.length;
        let (walls, ends) = split(&shape, |c| c.z < 0.1 * MM || c.z > l - 0.1 * MM);
        part.add(skin, &walls);
        part.add(cut, &ends);
        part.hull(hull::cuboid((-0.5 * s).extend(0.0), (0.5 * s).extend(l)));
        part.symmetry(if self.modules.0 == self.modules.1 {
            Symmetry::dihedral(Vec3::Z, 4, Vec3::X).transformed(Affine3A::from_translation(Vec3::new(0.0, 0.0, 0.5 * l)))
        } else {
            Symmetry::dihedral(Vec3::Z, 2, Vec3::X).transformed(Affine3A::from_translation(Vec3::new(0.0, 0.0, 0.5 * l)))
        });
        part
    }
}

pub fn extrusion_profile(rng: &mut Rng) -> Part {
    if rng.chance(0.7) {
        Extrusion::sample(rng).catalog(rng)
    } else {
        let profile = VSlotProfile::sample(rng);
        let mut part = profile.build(rng);
        part.transform(along_x(profile.length));
        part
    }
}

#[derive(Clone, Debug)]
pub struct TNut {
    pub system: SlotSystem,
    pub size: &'static Metric,
    pub roll_in: bool,
    pub length: f32,
    pub finish: Finish,
}

impl TNut {
    fn threads(slot: u32) -> &'static [f32] {
        match slot {
            6 => &[3.0, 4.0, 4.0, 5.0],
            8 => &[4.0, 5.0, 6.0, 6.0],
            _ => &[5.0, 6.0, 8.0, 8.0],
        }
    }

    pub fn sample(rng: &mut Rng) -> Self {
        Self::sample_for(SlotSystem::sample(rng), rng)
    }

    fn sample_for(system: SlotSystem, rng: &mut Rng) -> Self {
        let size = Metric::of(*rng.choose(Self::threads(system.slot)));
        let roll_in = rng.chance(0.3);
        let finish: Finish = if rng.chance(0.8) {
            ("zinc plated", finish::zinc_plated(rng)).into()
        } else {
            ("stainless", finish::stainless(rng, Grain::None)).into()
        };
        let length = (system.opening * MM * rng.range(&(0.9..1.3))).max(size.d * MM * 2.0);
        Self { system, size, roll_in, length, finish }
    }

    pub fn for_thread(system: SlotSystem, d: f32, rng: &mut Rng) -> Option<Self> {
        if !Self::threads(system.slot).contains(&d) {
            return None;
        }
        let mut nut = Self::sample_for(system, rng);
        nut.size = metric::size(d)?;
        nut.length = nut.length.max(2.0 * d * MM);
        Some(nut)
    }

    pub fn height(&self) -> f32 {
        self.system.depth * MM - 0.4 * MM
    }

    pub fn thread(&self) -> BoltHole {
        BoltHole { at: Vec3::Y * self.top(), axis: Vec3::NEG_Y, d: self.size.d * MM, depth: self.height(), thread: Some(self.size) }
    }

    fn top(&self) -> f32 {
        self.height() - self.drop()
    }

    fn drop(&self) -> f32 {
        self.system.depth * MM - 0.2 * MM
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let sys = self.system;
        let size = self.size;
        let mut part = Part::new(
            "t_nut",
            format!(
                "{} slot {} {}, {}",
                if self.roll_in { "roll-in T-nut" } else { "T-slot nut" },
                sys.slot,
                size.name(),
                self.finish.name
            ),
        );
        let steel = part.material(self.finish.material.clone());
        let (o, lip, g, d) = (0.5 * sys.opening * MM, sys.lip * MM, 0.5 * sys.groove * MM, sys.depth * MM);
        let neck = o - 0.2 * MM;
        let height = self.height();
        let shoulder = d - lip - 0.2 * MM;
        let side = g - 0.3 * MM;
        let length = self.length;
        let mut block = Block::new(Vec3::new(length, height, 2.0 * neck), 0.3 * MM);
        let p = size.pitch * MM;
        block.add(2, Feature::bore(&Bore::tapped_through(size.d * MM, p, height), Vec2::ZERO, 32));
        let lift = Affine3A::from_translation(Vec3::new(0.0, 0.5 * height, 0.0));
        part.add(steel, &block.shape().transformed(lift));
        let bevel = g - o;
        for sign in [1.0f32, -1.0] {
            let outer: Vec<Vec2> = if self.roll_in {
                let r = (side - o + 0.2 * MM).min(shoulder);
                let mut pts = vec![Vec2::new(neck - 0.1 * MM, 0.0)];
                pts.extend(arc(Vec2::new(side - r, r), r, -FRAC_PI_2, 0.0, 10));
                if r < shoulder - 0.05 * MM {
                    pts.push(Vec2::new(side, shoulder));
                }
                pts.push(Vec2::new(neck - 0.1 * MM, shoulder));
                pts
            } else {
                vec![
                    Vec2::new(neck - 0.1 * MM, 0.0),
                    Vec2::new(o - 0.2 * MM, 0.0),
                    Vec2::new(side, bevel.min(0.8 * shoulder)),
                    Vec2::new(side, shoulder),
                    Vec2::new(neck - 0.1 * MM, shoulder),
                ]
            };
            let outline: Vec<Vec2> = outer.iter().map(|q| Vec2::new(q.x * sign, q.y)).collect();
            let shape = prism(&outline, &[], -0.5 * length, 0.5 * length, 0.25 * MM);
            let turn = Affine3A::from_mat3(Mat3::from_cols(Vec3::Z, Vec3::Y, Vec3::NEG_X));
            part.add(steel, &shape.transformed(turn));
            part.hull(hull::transformed(&hull::prism(&outline, -0.5 * length, 0.5 * length), turn));
        }
        part.hull(hull::cuboid(Vec3::new(-0.5 * length, 0.0, -neck), Vec3::new(0.5 * length, height, neck)));
        part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
        part.transform(Affine3A::from_translation(Vec3::NEG_Y * self.drop()));
        part
    }
}

pub fn t_nut(rng: &mut Rng) -> Part {
    TNut::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct CornerBracket {
    pub system: SlotSystem,
    pub double: bool,
    pub bolt: &'static Metric,
    pub finish: Finish,
}

impl CornerBracket {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::sample_for(SlotSystem::sample(rng), rng)
    }

    pub fn sample_for(system: SlotSystem, rng: &mut Rng) -> Self {
        let double = rng.chance(0.25);
        let finish: Finish = match rng.below(5) {
            0..=2 => ("die-cast aluminium", finish::cast_aluminium(rng)).into(),
            3 => ("die-cast zinc, black", finish::powder_coat(rng, Vec3::splat(0.025))).into(),
            _ => ("die-cast zinc", Material::metal(Vec3::new(0.62, 0.63, 0.64), rng.range(&(0.35..0.5)))).into(),
        };
        let bolt = Metric::of(if system.slot == 6 { 5.0 } else { 8.0 });
        Self { system, double, bolt, finish }
    }

    pub fn leg(&self) -> f32 {
        let modules = if self.double { 2.0 } else { 1.0 };
        modules * self.system.size * MM - 0.5 * MM
    }

    pub fn width(&self) -> f32 {
        self.system.size * MM - 2.0 * MM
    }

    pub fn thickness(&self) -> f32 {
        (0.1 * self.system.size * MM).max(2.5 * MM)
    }

    pub fn tongue(&self) -> (f32, f32) {
        (self.system.opening * MM - 0.3 * MM, 1.5 * MM)
    }

    fn hole_positions(&self) -> Vec<f32> {
        let leg = self.leg();
        if self.double { vec![0.3 * leg, 0.75 * leg] } else { vec![0.6 * leg] }
    }

    pub fn holes(&self) -> Vec<BoltHole> {
        let (t, d) = (self.thickness(), clearance(self.bolt.d) * MM);
        let hole = |at: Vec3, axis: Vec3| BoltHole { at, axis, d, depth: t, thread: None };
        let along = self.hole_positions();
        along
            .iter()
            .map(|&h| hole(Vec3::new(h, t, 0.0), Vec3::NEG_Y))
            .chain(along.iter().map(|&h| hole(Vec3::new(t, h, 0.0), Vec3::NEG_X)))
            .collect()
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let sys = self.system;
        let s = sys.size * MM;
        let leg = self.leg();
        let width = self.width();
        let t = self.thickness();
        let wall = (0.07 * s).max(2.0 * MM);
        let mut part = Part::new(
            "corner_bracket",
            format!("angle bracket {}{} slot {}, {}", sys.size, if self.double { "×2" } else { "" }, sys.slot, self.finish.name),
        );
        let m = part.material(self.finish.material.clone());
        let hole = 0.5 * clearance(self.bolt.d) * MM;
        let mut a = Block::new(Vec3::new(leg, t, width), 0.6 * MM);
        let mut b = Block::new(Vec3::new(t, leg, width), 0.6 * MM);
        for h in self.hole_positions() {
            a.add(2, Feature::bore(&Bore::through(hole, t, 0.0), Vec2::new(h - 0.5 * leg, 0.0), 24));
            b.add(0, Feature::bore(&Bore::through(hole, t, 0.0), Vec2::new(0.0, h - 0.5 * leg), 24));
        }
        part.add(m, &a.shape().transformed(Affine3A::from_translation(Vec3::new(0.5 * leg, 0.5 * t, 0.0))));
        part.add(m, &b.shape().transformed(Affine3A::from_translation(Vec3::new(0.5 * t, 0.5 * leg, 0.0))));
        let tip = leg - 0.15 * s;
        let side = rounded(
            &[Vec2::new(0.1 * MM, 0.1 * MM), Vec2::new(tip, 0.1 * MM), Vec2::new(0.1 * MM, tip)],
            &[Corner::Sharp, Corner::Chamfer(0.08 * s), Corner::Chamfer(0.08 * s)],
            true,
        );
        for z in [0.5 * width - wall, -0.5 * width] {
            part.add(m, &prism(&side, &[], z, z + wall, 0.5 * MM));
        }
        let f = 0.25 * s;
        let mut fillet = vec![Vec2::new(t - 0.2 * MM, t - 0.2 * MM), Vec2::new(t + f, t - 0.2 * MM)];
        fillet.extend(arc(Vec2::new(t + f, t + f), f, -FRAC_PI_2, -std::f32::consts::PI, 8));
        fillet.push(Vec2::new(t - 0.2 * MM, t + f));
        part.add(m, &prism(&fillet, &[], -0.5 * width + wall, 0.5 * width - wall, 0.0));
        let (tongue, key) = self.tongue();
        let tongue = 0.5 * tongue;
        part.add(
            m,
            &prism(&rounded_rect(Vec2::new(0.7 * leg, 2.0 * tongue), 0.5 * MM), &[], 0.0, key, 0.3 * MM).transformed(
                Affine3A::from_mat3_translation(Mat3::from_cols(Vec3::X, Vec3::Z, Vec3::NEG_Y), Vec3::new(0.55 * leg, 0.0, 0.0)),
            ),
        );
        part.add(
            m,
            &prism(&rounded_rect(Vec2::new(2.0 * tongue, 0.7 * leg), 0.5 * MM), &[], 0.0, key, 0.3 * MM).transformed(
                Affine3A::from_mat3_translation(Mat3::from_cols(Vec3::Z, Vec3::Y, Vec3::NEG_X), Vec3::new(0.0, 0.55 * leg, 0.0)),
            ),
        );
        part.hull(hull::cuboid(Vec3::new(0.0, -key, -0.5 * width), Vec3::new(leg, t, 0.5 * width)));
        part.hull(hull::cuboid(Vec3::new(-key, 0.0, -0.5 * width), Vec3::new(t, leg, 0.5 * width)));
        for z in [0.5 * width - wall, -0.5 * width] {
            part.hull(hull::prism(&side, z, z + wall));
        }
        part.symmetry(Symmetry::cyclic(Vec3::new(1.0, 1.0, 0.0).normalize(), 2));
        part
    }
}

pub fn corner_bracket(rng: &mut Rng) -> Part {
    CornerBracket::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct ProfileEndCap {
    pub profile: Profile,
    pub finish: Finish,
    pub thickness: f32,
}

impl ProfileEndCap {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::sample_for(Profile::sample(rng), rng)
    }

    pub fn sample_for(profile: Profile, rng: &mut Rng) -> Self {
        let (name, color) =
            if rng.chance(0.7) { ("black", Vec3::splat(rng.range(&(0.015..0.035)))) } else { ("gray", Vec3::new(0.32, 0.33, 0.33)) };
        let finish = (name, finish::molded(rng, color)).into();
        let thickness = rng.range(&(0.08..0.12)) * profile.system.size * MM;
        Self { profile, finish, thickness }
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let (sys, modules) = (self.profile.system, self.profile.modules);
        let mut part = Part::new(
            "profile_end_cap",
            format!("end cap {}×{} slot {}, PA6 {}", sys.size, sys.size * modules as f32, sys.slot, self.finish.name),
        );
        let m = part.material(self.finish.material.clone());
        let s = sys.size * MM;
        let size = self.profile.size();
        let thick = self.thickness;
        let corner = 0.08 * s;
        let outline = rounded_rect(size, corner);
        part.add(m, &rounded_slab(&outline, 0.0, thick, 0.2 * MM, (0.45 * thick).min(corner - 0.2 * MM)));
        let tap = sys.core_thread();
        let pin_r = metric::internal_minor(tap.d * MM, tap.pitch * MM) - 0.2 * MM;
        let pin = 1.6 * sys.depth * MM;
        let cores = self.profile.cores();
        let o = 0.5 * sys.opening * MM;
        let clip = 0.6 * sys.depth * MM;
        for &c in &cores {
            let gap = 0.25 * pin_r;
            for sign in [1.0f32, -1.0] {
                let half: Vec<Vec2> = crate::mesh::arc(Vec2::ZERO, pin_r, -FRAC_PI_2, FRAC_PI_2, 8)
                    .into_iter()
                    .map(|p| Vec2::new(p.x.max(0.0) + 0.5 * gap, p.y) * Vec2::new(sign, 1.0))
                    .collect();
                let prong = prism(&half, &[], -pin, 0.2 * MM, 0.3 * MM);
                part.add(
                    m,
                    &prong.transformed(Affine3A::from_mat3_translation(
                        Mat3::from_cols(Vec3::X, Vec3::NEG_Z, Vec3::Y),
                        Vec3::new(c.x, 0.0, -c.y),
                    )),
                );
            }
            part.hull(hull::cylinder(pin_r, -pin, 0.0).into_iter().map(|p| Vec3::new(p.x + c.x, p.y, p.z - c.y)).collect());
        }
        let half = 0.5 * size;
        for (at, out) in self.profile.slots() {
            let depth = 0.5 * sys.lip * MM + 1.0 * MM;
            let c = at - out * (depth + 0.3 * MM);
            let across = out.perp();
            let ext = (out * depth + across.abs() * (o - 0.3 * MM)).abs();
            let lo = (c - ext).extend(-clip);
            let hi = (c + ext).extend(0.2 * MM);
            let to = |p: Vec3| Vec3::new(p.x, p.z, -p.y);
            let (lo, hi) = (to(lo), to(hi));
            part.add(m, &crate::mesh::cuboid(lo.min(hi), lo.max(hi)));
        }
        part.hull(hull::cuboid(Vec3::new(-half.x, 0.0, -half.y), Vec3::new(half.x, thick, half.y)));
        part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
        part
    }
}

pub fn profile_end_cap(rng: &mut Rng) -> Part {
    ProfileEndCap::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Section {
    Angle { a: f32, b: f32, t: f32, r1: f32 },
    Channel { h: f32, b: f32, tw: f32, tf: f32, r1: f32 },
    Beam { h: f32, b: f32, tw: f32, tf: f32, r: f32 },
    Tube { b: f32, h: f32, t: f32 },
}

pub const ANGLES: [(f32, f32, f32, f32); 11] = [
    (20.0, 20.0, 3.0, 3.5),
    (25.0, 25.0, 3.0, 3.5),
    (30.0, 30.0, 3.0, 5.0),
    (40.0, 40.0, 4.0, 6.0),
    (50.0, 50.0, 5.0, 7.0),
    (60.0, 60.0, 6.0, 8.0),
    (70.0, 70.0, 7.0, 9.0),
    (80.0, 80.0, 8.0, 10.0),
    (40.0, 20.0, 4.0, 4.0),
    (60.0, 40.0, 5.0, 6.0),
    (80.0, 40.0, 6.0, 7.0),
];

pub const CHANNELS: [(f32, f32, f32, f32, f32); 5] = [
    (50.0, 38.0, 5.0, 7.0, 7.0),
    (65.0, 42.0, 5.5, 7.5, 7.5),
    (80.0, 45.0, 6.0, 8.0, 8.0),
    (100.0, 50.0, 6.0, 8.5, 8.5),
    (120.0, 55.0, 7.0, 9.0, 9.0),
];

pub const BEAMS: [(f32, f32, f32, f32, f32); 5] = [
    (80.0, 46.0, 3.8, 5.2, 5.0),
    (100.0, 55.0, 4.1, 5.7, 7.0),
    (120.0, 64.0, 4.4, 6.3, 7.0),
    (140.0, 73.0, 4.7, 6.9, 7.0),
    (160.0, 82.0, 5.0, 7.4, 9.0),
];

pub const TUBES: [(f32, f32, f32); 11] = [
    (20.0, 20.0, 2.0),
    (25.0, 25.0, 2.5),
    (30.0, 30.0, 3.0),
    (40.0, 40.0, 3.0),
    (40.0, 40.0, 4.0),
    (50.0, 50.0, 4.0),
    (60.0, 60.0, 4.0),
    (40.0, 20.0, 2.0),
    (50.0, 30.0, 3.0),
    (60.0, 40.0, 3.0),
    (80.0, 40.0, 4.0),
];

impl Section {
    pub fn sample(rng: &mut Rng) -> Self {
        match rng.below(8) {
            0..=2 => {
                let (a, b, t, r1) = *rng.choose(&ANGLES);
                Section::Angle { a, b, t, r1 }
            }
            3 | 4 => {
                let (h, b, tw, tf, r1) = *rng.choose(&CHANNELS);
                Section::Channel { h, b, tw, tf, r1 }
            }
            5 => {
                let (h, b, tw, tf, r) = *rng.choose(&BEAMS);
                Section::Beam { h, b, tw, tf, r }
            }
            _ => {
                let (b, h, t) = *rng.choose(&TUBES);
                Section::Tube { b, h, t }
            }
        }
    }

    pub fn all() -> impl Iterator<Item = Section> {
        let angles = ANGLES.into_iter().map(|(a, b, t, r1)| Section::Angle { a, b, t, r1 });
        let channels = CHANNELS.into_iter().map(|(h, b, tw, tf, r1)| Section::Channel { h, b, tw, tf, r1 });
        let beams = BEAMS.into_iter().map(|(h, b, tw, tf, r)| Section::Beam { h, b, tw, tf, r });
        let tubes = TUBES.into_iter().map(|(b, h, t)| Section::Tube { b, h, t });
        angles.chain(channels).chain(beams).chain(tubes)
    }

    pub fn named(name: &str) -> Option<Self> {
        let norm = |s: &str| s.to_lowercase().replace('×', "x").replace(' ', "");
        let want = norm(name);
        Section::all().find(|s| norm(&s.name()) == want)
    }

    pub fn name(&self) -> String {
        match *self {
            Section::Angle { a, b, t, .. } => format!("L {a}×{b}×{t}"),
            Section::Channel { h, .. } => format!("UPN {h}"),
            Section::Beam { h, .. } => format!("IPE {h}"),
            Section::Tube { b, h, t } => format!("{} {b}×{h}×{t}", if b == h { "SHS" } else { "RHS" }),
        }
    }

    pub fn outline(&self) -> (Vec<Vec2>, Vec<Vec<Vec2>>) {
        let v = |x: f32, y: f32| Vec2::new(x, y) * MM;
        match *self {
            Section::Angle { a, b, t, r1 } => {
                let r2 = 0.5 * r1;
                let pts = [v(0.0, 0.0), v(a, 0.0), v(a, t), v(t, t), v(t, b), v(0.0, b)];
                let c = |r: f32| Corner::Fillet(r * MM);
                (rounded(&pts, &[Corner::Sharp, Corner::Sharp, c(r2), c(r1), c(r2), Corner::Sharp], true), Vec::new())
            }
            Section::Channel { h, b, tw, tf, r1 } => {
                let slope = 0.08;
                let mid = tw + 0.5 * (b - tw);
                let at = |x: f32| tf + slope * (mid - x);
                let r2 = 0.5 * r1;
                let y0 = -0.5 * h;
                let pts = [
                    v(0.0, y0),
                    v(b, y0),
                    v(b, y0 + at(b)),
                    v(tw, y0 + at(tw)),
                    v(tw, -y0 - at(tw)),
                    v(b, -y0 - at(b)),
                    v(b, -y0),
                    v(0.0, -y0),
                ];
                let c = |r: f32| Corner::Fillet(r * MM);
                let corners = [Corner::Sharp, Corner::Sharp, c(r2), c(r1), c(r1), c(r2), Corner::Sharp, Corner::Sharp];
                (rounded(&pts, &corners, true), Vec::new())
            }
            Section::Beam { h, b, tw, tf, r } => {
                let (x, y) = (0.5 * b, 0.5 * h);
                let w = 0.5 * tw;
                let pts = [
                    v(-x, -y),
                    v(x, -y),
                    v(x, -y + tf),
                    v(w, -y + tf),
                    v(w, y - tf),
                    v(x, y - tf),
                    v(x, y),
                    v(-x, y),
                    v(-x, y - tf),
                    v(-w, y - tf),
                    v(-w, -y + tf),
                    v(-x, -y + tf),
                ];
                let c = Corner::Fillet(r * MM);
                let s = Corner::Sharp;
                (rounded(&pts, &[s, s, s, c, c, s, s, s, s, c, c, s], true), Vec::new())
            }
            Section::Tube { b, h, t } => {
                let outer = rounded_rect(v(b, h), 2.0 * t * MM);
                let inner = rounded_rect(v(b - 2.0 * t, h - 2.0 * t), t * MM);
                (outer, vec![inner])
            }
        }
    }

    fn punched_flat(&self) -> Option<(Vec2, Vec2, f32, f32)> {
        match *self {
            Section::Angle { a, t, r1, .. } => {
                let g = 0.55 * a * MM;
                let room = (g - (t + r1) * MM).min(a * MM - g) - 1.0 * MM;
                Some((Vec2::ZERO, Vec2::new(a * MM, t * MM), room, g))
            }
            Section::Channel { h, tw, .. } => Some((Vec2::new(0.0, -0.5 * h * MM), Vec2::new(tw * MM, 0.5 * h * MM), 0.3 * h * MM, 0.0)),
            _ => None,
        }
    }

    pub fn punch_diameter(&self) -> Option<f32> {
        let (_, _, room, _) = self.punched_flat()?;
        Some(2.0 * [6.6f32, 9.0, 11.0, 13.5, 17.5].iter().map(|d| 0.5 * d * MM).rfind(|&r| r < room).unwrap_or(0.4 * room))
    }

    pub fn takes_two_rows(&self) -> bool {
        matches!(*self, Section::Channel { h, .. } if h > 90.0)
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Punching {
    pub d: f32,
    pub at: Vec<f32>,
    pub double: bool,
}

impl Punching {
    pub fn even(length: f32, pitch: f32, d: f32, double: bool) -> Self {
        let count = ((length - 60.0 * MM) / pitch).floor().max(0.0) as u32 + 1;
        let at = (0..count).map(|k| 0.5 * length + (k as f32 - 0.5 * (count - 1) as f32) * pitch).collect();
        Self { d, at, double }
    }
}

#[derive(Clone, Debug)]
pub struct SteelProfile {
    pub section: Section,
    pub length: f32,
    pub finish: Finish,
    pub punching: Option<Punching>,
}

impl SteelProfile {
    pub fn new(section: Section, length: f32, rng: &mut Rng) -> Self {
        Self { section, length, finish: steel_finish(rng), punching: None }
    }

    pub fn sample(rng: &mut Rng) -> Self {
        let section = Section::sample(rng);
        let length = (rng.log_range(&(60.0..400.0)) / 10.0).round() * 10.0 * MM;
        let finish = steel_finish(rng);
        let punching = (section.punch_diameter().is_some() && rng.chance(0.5)).then(|| {
            let pitch = rng.range(&(50.0..100.0)) * MM;
            let double = section.takes_two_rows() && rng.chance(0.5);
            Punching::even(length, pitch, section.punch_diameter().expect("punched"), double)
        });
        Self { section, length, finish, punching }
    }

    pub fn holes(&self) -> Vec<BoltHole> {
        let (Some(p), Some((_, max, _, gauge))) = (&self.punching, self.section.punched_flat()) else { return Vec::new() };
        let mut out = Vec::new();
        for &z in &p.at {
            let spots: Vec<(Vec3, Vec3, f32)> = match self.section {
                Section::Angle { .. } => vec![(Vec3::new(gauge, max.y, z), Vec3::NEG_Y, max.y)],
                _ => {
                    let rows: &[f32] = if p.double { &[-0.25, 0.25] } else { &[0.0] };
                    rows.iter().map(|&f| (Vec3::new(max.x, f * 2.0 * max.y, z), Vec3::NEG_X, max.x)).collect()
                }
            };
            for (at, axis, depth) in spots {
                out.push(BoltHole {
                    at: LAY_FLAT.transform_point3(at),
                    axis: LAY_FLAT.transform_vector3(axis),
                    d: p.d,
                    depth,
                    thread: None,
                });
            }
        }
        out
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mut part = self.catalog(rng);
        part.transform(LAY_FLAT * along_x(self.length).inverse());
        part
    }

    fn catalog(&self, rng: &mut Rng) -> Part {
        let (section, length) = (self.section, self.length);
        let punching = self.punching.as_ref();
        assert!(punching.is_none() || section.punched_flat().is_some(), "{} sections are not punched", section.name());
        let mut part = Part::new(
            "steel_profile",
            format!(
                "{} S235JR, L = {:.0}, {}{}",
                section.name(),
                length / MM,
                self.finish.name,
                if punching.is_some() { ", punched" } else { "" }
            ),
        );
        let faces = part.material(self.finish.material.clone());
        let sawn = part.material(finish::machined_steel(rng, Grain::U));
        let place = along_x(length);
        let (outline, hollow) = section.outline();
        let mut sections: Vec<Vec<Vec2>> = Vec::new();
        if let Some(punching) = punching {
            let e = 0.2 * MM;
            let (plate_min, plate_max, _, gauge) = section.punched_flat().expect("punched");
            match section {
                Section::Angle { t, r1, b, .. } => {
                    let (t, r1) = (t * MM, r1 * MM);
                    let mut rest = vec![Vec2::new(0.0, t - e), Vec2::new(t + r1, t - e), Vec2::new(t + r1, t)];
                    rest.extend(arc(Vec2::new(t + r1, t + r1), r1, -FRAC_PI_2, -std::f32::consts::PI, 8).into_iter().skip(1));
                    let toe = 0.5 * r1;
                    rest.extend(arc(Vec2::new(t - toe, b * MM - toe), toe, 0.0, FRAC_PI_2, 4));
                    rest.push(Vec2::new(0.0, b * MM));
                    sections.push(rest);
                }
                Section::Channel { h, b, tw, tf, r1 } => {
                    let slope = 0.08;
                    let mid = tw + 0.5 * (b - tw);
                    let at = |x: f32| (tf + slope * (mid - x)) * MM;
                    let (h, b, tw, r1) = (h * MM, b * MM, tw * MM, r1 * MM);
                    for sign in [-1.0f32, 1.0] {
                        let pts = [
                            Vec2::new(tw - e, -0.5 * h),
                            Vec2::new(b, -0.5 * h),
                            Vec2::new(b, -0.5 * h + at(b / MM)),
                            Vec2::new(tw, -0.5 * h + at(tw / MM)),
                            Vec2::new(tw, -0.5 * h + at(tw / MM) + 2.0 * r1),
                            Vec2::new(tw - e, -0.5 * h + at(tw / MM) + 2.0 * r1),
                        ];
                        let c = [Corner::Sharp, Corner::Sharp, Corner::Fillet(0.5 * r1), Corner::Fillet(r1), Corner::Sharp, Corner::Sharp];
                        sections.push(rounded(&pts, &c, true).into_iter().map(|p| Vec2::new(p.x, p.y * -sign)).collect());
                    }
                }
                _ => unreachable!("only angles and channels are punched"),
            }
            let size = plate_max - plate_min;
            let center = 0.5 * (plate_min + plate_max);
            let mut plate = Block::new(size.extend(length), 0.0);
            let (face, across, thick) = if size.x > size.y { (2usize, size.x, size.y) } else { (0usize, size.y, size.x) };
            let hr = 0.5 * punching.d;
            for &at in &punching.at {
                let z = at - 0.5 * length;
                let ats: Vec<Vec2> = if face == 2 {
                    vec![Vec2::new(gauge - center.x, -z)]
                } else if punching.double {
                    vec![Vec2::new(-z, -0.25 * across), Vec2::new(-z, 0.25 * across)]
                } else {
                    vec![Vec2::new(-z, 0.0)]
                };
                for at in ats {
                    plate.add(face, Feature::bore(&Bore::through(hr, thick, 0.0), at, 24));
                }
            }
            part.add(faces, &plate.shape().transformed(place * Affine3A::from_translation(center.extend(0.5 * length))));
        } else {
            let (walls, caps) = extrude(&outline, &hollow, 0.0, length);
            part.add(faces, &walls.transformed(place));
            part.add(sawn, &caps.transformed(place));
        }
        for s in &sections {
            let (walls, caps) = extrude(s, &[], 0.0, length);
            part.add(faces, &walls.transformed(place));
            part.add(sawn, &caps.transformed(place));
        }
        let boxes: Vec<(Vec2, Vec2)> = match section {
            Section::Angle { a, b, t, .. } => vec![(Vec2::ZERO, Vec2::new(a, t)), (Vec2::ZERO, Vec2::new(t, b))],
            Section::Channel { h, b, tw, tf, .. } => {
                vec![
                    (Vec2::new(0.0, -0.5 * h), Vec2::new(tw, 0.5 * h)),
                    (Vec2::new(0.0, -0.5 * h), Vec2::new(b, -0.5 * h + tf)),
                    (Vec2::new(0.0, 0.5 * h - tf), Vec2::new(b, 0.5 * h)),
                ]
            }
            Section::Beam { h, b, tw, tf, .. } => vec![
                (Vec2::new(-0.5 * b, -0.5 * h), Vec2::new(0.5 * b, -0.5 * h + tf)),
                (Vec2::new(-0.5 * b, 0.5 * h - tf), Vec2::new(0.5 * b, 0.5 * h)),
                (Vec2::new(-0.5 * tw, -0.5 * h), Vec2::new(0.5 * tw, 0.5 * h)),
            ],
            Section::Tube { b, h, t } => vec![
                (Vec2::new(-0.5 * b, -0.5 * h), Vec2::new(0.5 * b, -0.5 * h + t)),
                (Vec2::new(-0.5 * b, 0.5 * h - t), Vec2::new(0.5 * b, 0.5 * h)),
                (Vec2::new(-0.5 * b, -0.5 * h), Vec2::new(-0.5 * b + t, 0.5 * h)),
                (Vec2::new(0.5 * b - t, -0.5 * h), Vec2::new(0.5 * b, 0.5 * h)),
            ],
        };
        for (lo, hi) in boxes {
            part.hull(hull::transformed(&hull::cuboid((lo * MM).extend(0.0), (hi * MM).extend(length)), place));
        }
        let holes_turn = punching.is_none_or(|p| p.at.iter().all(|a| p.at.iter().any(|b| (a + b - length).abs() < 1e-6)));
        part.symmetry(match section {
            Section::Angle { a, b, .. } if a == b && punching.is_none() => Symmetry::cyclic(Vec3::new(0.0, 1.0, -1.0).normalize(), 2),
            Section::Channel { .. } if holes_turn => Symmetry::cyclic(Vec3::Z, 2),
            Section::Beam { .. } => Symmetry::dihedral(Vec3::X, 2, Vec3::Z),
            Section::Tube { b, h, .. } => Symmetry::dihedral(Vec3::X, if b == h { 4 } else { 2 }, Vec3::Z),
            _ => Symmetry::none(),
        });
        part
    }
}

pub fn steel_profile(rng: &mut Rng) -> Part {
    SteelProfile::sample(rng).catalog(rng)
}

fn steel_finish(rng: &mut Rng) -> Finish {
    match rng.below(10) {
        0..=4 => ("black", mill_scale(rng)).into(),
        5 => ("primed", finish::powder_coat(rng, Vec3::new(0.25, 0.07, 0.04))).into(),
        6 | 7 => ("hot-dip galvanized", finish::galvanized(rng)).into(),
        _ => {
            let c = finish::machine_color(rng);
            ("painted", finish::paint(rng, c)).into()
        }
    }
}

fn weld(path: &[Vec3], r: f32) -> Shape {
    sweep(path, &circle(r, 8), true, false, Vec3::Y)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tabs {
    pub thickness: f32,
    pub bolt: f32,
}

#[derive(Clone, Debug)]
pub struct WeldedFrame {
    pub tube: f32,
    pub height: f32,
    pub wall: f32,
    pub w: f32,
    pub d: f32,
    pub cross: bool,
    pub tabs: Option<Tabs>,
    pub finish: Finish,
}

impl WeldedFrame {
    pub fn sample(rng: &mut Rng) -> Self {
        let (b, h, t) = *rng.choose(&[
            (20.0, 20.0, 2.0),
            (25.0, 25.0, 2.0),
            (30.0, 30.0, 2.0),
            (40.0, 40.0, 3.0),
            (40.0, 20.0, 2.0),
            (30.0, 20.0, 2.0),
        ]);
        let (tube, height, wall) = (b * MM, h * MM, t * MM);
        let w = rng.range(&(200.0..400.0)) * MM;
        let d = (w * rng.range(&(0.4..1.0))).max(150.0 * MM);
        let cross = rng.chance(0.5);
        let tabs = rng.chance(0.5);
        let finish = match rng.below(4) {
            0 => ("hot-dip galvanized", finish::galvanized(rng)).into(),
            1 => ("primed", finish::powder_coat(rng, Vec3::new(0.25, 0.07, 0.04))).into(),
            _ => {
                let c = finish::machine_color(rng);
                ("powder coated", finish::powder_coat(rng, c)).into()
            }
        };
        let mut frame = Self { tube, height, wall, w, d, cross, tabs: None, finish };
        if tabs {
            let thickness = *rng.choose(&[4.0, 5.0, 6.0]) * MM;
            frame.tabs = Some(Tabs { thickness, bolt: if frame.tab_size() > 50.0 * MM { 10.0 } else { 8.0 } });
        }
        frame
    }

    pub fn tab_size(&self) -> f32 {
        (self.tube + 20.0 * MM).max(45.0 * MM)
    }

    pub fn holes(&self) -> Vec<BoltHole> {
        let Some(tabs) = self.tabs else { return Vec::new() };
        self.tab_spots()
            .into_iter()
            .map(|(_, hole)| BoltHole {
                at: Vec3::new(hole.x, 0.0, -hole.y),
                axis: Vec3::NEG_Y,
                d: clearance(tabs.bolt) * MM,
                depth: tabs.thickness,
                thread: None,
            })
            .collect()
    }

    fn tab_spots(&self) -> Vec<(Vec2, Vec2)> {
        let size = self.tab_size();
        let mut out = Vec::new();
        for sx in [-1.0f32, 1.0] {
            for sz in [-1.0f32, 1.0] {
                let out_dir = Vec2::new(sx, -sz);
                let corner = Vec2::new(sx * 0.5 * self.w, -sz * 0.5 * self.d);
                out.push((corner + out_dir * (0.5 * size - self.tube), corner + out_dir * 0.5 * (size - self.tube)));
            }
        }
        out
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let (tube, height, wall, w, d) = (self.tube, self.height, self.wall, self.w, self.d);
        let mm = |v: f32| (v / MM * 10.0).round() / 10.0;
        let mut part = Part::new(
            "welded_frame",
            format!(
                "welded frame {:.0}×{:.0}, {} {}×{}×{}, {}{}",
                w / MM,
                d / MM,
                if tube == height { "SHS" } else { "RHS" },
                mm(tube),
                mm(height),
                mm(wall),
                self.finish.name,
                if self.cross { ", cross member" } else { "" }
            ),
        );
        let m = part.material(self.finish.material.clone());
        let bead = 0.6 * wall + 0.6 * MM;
        let outer = rounded_rect(Vec2::new(tube, height), 1.5 * wall);
        let inner = rounded_rect(Vec2::new(tube - 2.0 * wall, height - 2.0 * wall), 0.5 * wall);
        let shift = |s: &[Vec2]| s.iter().map(|p| *p - Vec2::new(0.5 * tube, 0.0)).collect::<Vec<_>>();
        let (section, bore) = (shift(&outer), shift(&inner));
        let y0 = 0.5 * height;
        for (out, along, reach, length) in [
            (Vec3::X, Vec3::Z, 0.5 * w, d),
            (Vec3::NEG_X, Vec3::NEG_Z, 0.5 * w, d),
            (Vec3::Z, Vec3::NEG_X, 0.5 * d, w),
            (Vec3::NEG_Z, Vec3::X, 0.5 * d, w),
        ] {
            let place = Affine3A::from_mat3_translation(Mat3::from_cols(out, Vec3::Y, along), out * reach + Vec3::Y * y0);
            part.add(m, &mitred(&section, std::slice::from_ref(&bore), length).transformed(place));
            let path: Vec<Vec3> = section.iter().map(|p| Vec3::new(p.x, p.y, 0.5 * length + p.x)).collect();
            part.add(m, &weld(&path, bead).transformed(place));
            part.hull(hull::transformed(
                &hull::cuboid(Vec3::new(-tube, -0.5 * height, -0.5 * length), Vec3::new(0.0, 0.5 * height, 0.5 * length)),
                place,
            ));
        }
        if self.cross {
            let (span, axis, across) = if w >= d { (d - 2.0 * tube, Vec3::Z, Vec3::X) } else { (w - 2.0 * tube, Vec3::X, Vec3::Z) };
            let centered: Vec<Vec2> = outer.clone();
            let (mut member, caps) = extrude(&centered, std::slice::from_ref(&inner), -0.5 * span - 0.3 * MM, 0.5 * span + 0.3 * MM);
            member.append(&caps);
            let place = Affine3A::from_mat3_translation(Mat3::from_cols(across, Vec3::Y, axis), Vec3::Y * y0);
            part.add(m, &member.transformed(place));
            for z in [-0.5 * span, 0.5 * span] {
                let path: Vec<Vec3> = outer.iter().map(|p| p.extend(z)).collect();
                part.add(m, &weld(&path, bead).transformed(place));
            }
            part.hull(hull::transformed(
                &hull::cuboid(Vec3::new(-0.5 * tube, -0.5 * height, -0.5 * span), Vec3::new(0.5 * tube, 0.5 * height, 0.5 * span)),
                place,
            ));
        }
        if let Some(tabs) = self.tabs {
            let size = self.tab_size();
            let thick = tabs.thickness;
            let hole = 0.5 * clearance(tabs.bolt) * MM;
            for (c, hole_at) in self.tab_spots() {
                let outline = crate::mesh::rounded(
                    &rect(c - Vec2::splat(0.5 * size), c + Vec2::splat(0.5 * size)),
                    &[Corner::Fillet(4.0 * MM); 4],
                    true,
                );
                let plate = prism(&outline, &[circle_at(hole_at, hole, 24)], -thick, 0.0, 0.3 * MM);
                part.add(m, &plate.transformed(LAY_FLAT));
                part.hull(hull::transformed(&hull::prism(&outline, -thick, 0.0), LAY_FLAT));
            }
        }
        part.symmetry(if self.tabs.is_none() {
            Symmetry::dihedral(Vec3::Y, 2, Vec3::X).transformed(Affine3A::from_translation(Vec3::Y * y0))
        } else {
            Symmetry::cyclic(Vec3::Y, 2)
        });
        part
    }
}

pub fn welded_frame(rng: &mut Rng) -> Part {
    WeldedFrame::sample(rng).build(rng)
}
