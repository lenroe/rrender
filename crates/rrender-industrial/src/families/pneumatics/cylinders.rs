use std::f32::consts::{FRAC_PI_2, PI};

use glam::{Affine3A, Mat3, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::{at, lens};
use crate::cabling::{Cable, CableExit, Outlet, sensor_cores};
use crate::families::electrical::{Circular, Receptacle};
use crate::families::fluid::block::rounded_block;
use crate::families::fluid::lathe::{Flats, Lathe, Ribs, Thread, bands, segments, up};
use crate::finish::{self, Grain};
use crate::mesh::{self, arc, circle, circle_at, prism, rounded_rect, segments_for, tube};
use crate::metric::{Fit, MM, Metric};
use crate::{Part, hull};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CylinderSize {
    pub bore: f32,
    pub e: f32,
    pub tg: f32,
    pub bg: f32,
    pub rod: f32,
    pub kk: (f32, f32),
    pub cd: f32,
    pub b: f32,
    pub ab: f32,
    pub ah: f32,
    pub tr: f32,
    pub au: f32,
    pub fb: f32,
    pub uf: f32,
    pub tf: f32,
    pub mf: f32,
    pub cb: f32,
}

#[allow(clippy::too_many_arguments)]
const fn size(
    bore: f32,
    e: f32,
    tg: f32,
    bg: f32,
    rod: f32,
    kk: (f32, f32),
    cd: f32,
    b: f32,
    ab: f32,
    ah: f32,
    tr: f32,
    au: f32,
    fb: f32,
    uf: f32,
    tf: f32,
    mf: f32,
    cb: f32,
) -> CylinderSize {
    CylinderSize { bore, e, tg, bg, rod, kk, cd, b, ab, ah, tr, au, fb, uf, tf, mf, cb }
}

pub const CYLINDER_SIZES: [CylinderSize; 7] = [
    size(32.0, 45.0, 32.5, 6.0, 12.0, (10.0, 1.25), 10.0, 30.0, 7.0, 32.0, 32.0, 24.0, 7.0, 80.0, 64.0, 10.0, 26.0),
    size(40.0, 52.0, 38.0, 6.0, 16.0, (12.0, 1.25), 12.0, 35.0, 10.0, 36.0, 36.0, 28.0, 9.0, 90.0, 72.0, 10.0, 28.0),
    size(50.0, 65.0, 46.5, 8.0, 20.0, (16.0, 1.5), 12.0, 40.0, 10.0, 45.0, 45.0, 32.0, 9.0, 110.0, 90.0, 12.0, 32.0),
    size(63.0, 75.0, 56.5, 8.0, 20.0, (16.0, 1.5), 16.0, 45.0, 10.0, 50.0, 50.0, 32.0, 9.0, 120.0, 100.0, 12.0, 40.0),
    size(80.0, 95.0, 72.0, 10.0, 25.0, (20.0, 1.5), 16.0, 45.0, 12.0, 63.0, 63.0, 41.0, 12.0, 150.0, 126.0, 16.0, 50.0),
    size(100.0, 115.0, 89.0, 10.0, 25.0, (20.0, 1.5), 20.0, 55.0, 14.5, 71.0, 75.0, 41.0, 14.0, 170.0, 150.0, 16.0, 60.0),
    size(125.0, 140.0, 110.0, 12.0, 32.0, (27.0, 2.0), 25.0, 60.0, 16.5, 90.0, 90.0, 45.0, 16.0, 205.0, 180.0, 20.0, 70.0),
];

impl CylinderSize {
    pub fn sample(rng: &mut Rng) -> &'static CylinderSize {
        &CYLINDER_SIZES[[0, 0, 1, 1, 2, 2, 3, 3, 4, 5, 6][rng.below(11)]]
    }

    pub fn of(bore: f32) -> &'static CylinderSize {
        CYLINDER_SIZES.iter().find(|s| s.bore == bore).unwrap_or_else(|| panic!("no ISO 15552 bore {bore}"))
    }

    pub fn bolt_square(&self) -> [Vec2; 4] {
        let h = 0.5 * self.tg * MM;
        [Vec2::new(-h, -h), Vec2::new(h, -h), Vec2::new(h, h), Vec2::new(-h, h)]
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MountForm {
    Foot,
    Flange,
    RearClevis,
    RearEye,
    ClevisBracket,
    EyeBracket,
}

#[derive(Clone, Copy, Debug)]
pub struct CylinderMount {
    pub size: &'static CylinderSize,
    pub form: MountForm,
    pub steel: bool,
}

impl CylinderMount {
    pub fn sample(rng: &mut Rng) -> Self {
        let form = *rng.choose(&[
            MountForm::Foot,
            MountForm::Foot,
            MountForm::Flange,
            MountForm::Flange,
            MountForm::RearClevis,
            MountForm::RearEye,
            MountForm::ClevisBracket,
            MountForm::EyeBracket,
        ]);
        Self::new(CylinderSize::sample(rng), form, rng)
    }

    pub fn new(size: &'static CylinderSize, form: MountForm, rng: &mut Rng) -> Self {
        Self { size, form, steel: form == MountForm::Foot && rng.chance(0.5) || rng.chance(0.2) }
    }

    pub fn thickness(&self) -> f32 {
        let s = self.size;
        match self.form {
            MountForm::Foot => (0.06 * s.e + 1.5) * MM,
            MountForm::Flange => s.mf * MM,
            MountForm::RearClevis | MountForm::RearEye => (0.16 * s.e + 2.0) * MM,
            MountForm::ClevisBracket | MountForm::EyeBracket => (0.12 * s.e + 3.0) * MM,
        }
    }

    pub fn cap_screws(&self) -> Vec<(Vec3, Vec3, f32, f32)> {
        let s = self.size;
        let t = self.thickness();
        let d = s.bg * MM;
        let seat = match self.form {
            MountForm::Foot | MountForm::Flange | MountForm::RearClevis | MountForm::RearEye => -t,
            _ => return vec![],
        };
        let holes = s.bolt_square();
        let pick: &[usize] = if self.form == MountForm::Foot { &[0, 1] } else { &[0, 1, 2, 3] };
        pick.iter().map(|&i| (Vec3::new(holes[i].x, seat, holes[i].y), Vec3::Y, d, -seat)).collect()
    }

    pub fn floor_holes(&self) -> Vec<(Vec3, Vec3, f32)> {
        let s = self.size;
        let t = self.thickness();
        match self.form {
            MountForm::Foot => {
                let y = -(s.au * MM);
                [-1.0, 1.0].iter().map(|&k| (Vec3::new(k * 0.5 * s.tr * MM, y, -s.ah * MM + t), Vec3::NEG_Z, s.ab * MM)).collect()
            }
            MountForm::Flange => [-1.0, 1.0].iter().map(|&k| (Vec3::new(k * 0.5 * s.tf * MM, -t, 0.0), Vec3::Y, s.fb * MM)).collect(),
            MountForm::ClevisBracket | MountForm::EyeBracket => {
                let (w, l) = self.bracket_base();
                [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
                    .iter()
                    .map(|&(a, b)| (Vec3::new(a * 0.36 * w, t, b * 0.34 * l), Vec3::NEG_Y, s.ab * MM))
                    .collect()
            }
            _ => vec![],
        }
    }

    fn bracket_base(&self) -> (f32, f32) {
        let s = self.size;
        ((s.cb + 2.0 * self.ear() / MM + 2.2 * s.ab + 8.0) * MM, (2.6 * s.cd + 2.0 * s.ab + 8.0) * MM)
    }

    fn ear(&self) -> f32 {
        (0.45 * self.size.cd + 2.0) * MM
    }

    fn pin_reach(&self) -> f32 {
        let s = self.size;
        match self.form {
            MountForm::RearClevis | MountForm::RearEye => self.thickness() + (s.cd + 0.15 * s.e) * MM,
            _ => self.thickness() + (1.6 * s.cd + 6.0) * MM,
        }
    }

    pub fn pin(&self) -> Option<(Vec3, Vec3, f32, f32)> {
        let s = self.size;
        let ear = self.ear();
        let width = match self.form {
            MountForm::RearClevis | MountForm::ClevisBracket => s.cb * MM + 2.0 * ear,
            MountForm::RearEye | MountForm::EyeBracket => s.cb * MM - 1.0 * MM,
            _ => return None,
        };
        let y = match self.form {
            MountForm::RearClevis | MountForm::RearEye => -self.pin_reach(),
            _ => self.pin_reach(),
        };
        Some((Vec3::new(0.0, y, 0.0), Vec3::X, s.cd * MM, width))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        mount(self, rng)
    }
}

fn lug(width: f32, b0: f32, b1: f32, r: f32) -> Vec<Vec2> {
    let mut o = vec![Vec2::new(-0.5 * width, b0), Vec2::new(0.5 * width, b0)];
    o.extend(arc(Vec2::new(0.0, b1), r, 0.0, PI, 24).into_iter().map(|p| Vec2::new(p.x.clamp(-0.5 * width, 0.5 * width), p.y)));
    o
}

fn mount(m: &CylinderMount, rng: &mut Rng) -> Part {
    let s = m.size;
    let form = match m.form {
        MountForm::Foot => "foot (MS1)",
        MountForm::Flange => "flange (MF1/MF2)",
        MountForm::RearClevis => "rear clevis (MP2)",
        MountForm::RearEye => "rear eye (MP4)",
        MountForm::ClevisBracket => "clevis bracket",
        MountForm::EyeBracket => "eye bracket",
    };
    let mut part = Part::new("cylinder_mount", format!("Cylinder {form} for ISO 15552 bore {}", s.bore));
    let mat = if m.steel {
        if rng.chance(0.5) { finish::galvanized(rng) } else { finish::zinc_plated(rng) }
    } else if rng.chance(0.6) {
        finish::cast_aluminium(rng)
    } else {
        finish::paint(rng, Vec3::new(0.62, 0.64, 0.62))
    };
    let body = part.material(mat);
    let t = m.thickness();
    let e = s.e * MM;
    let screw_r = 0.5 * Metric::of(s.bg).clearance_hole(Fit::Medium);
    let cap_holes = |pick: &[usize]| -> Vec<Vec<Vec2>> {
        pick.iter().map(|&i| circle_at(s.bolt_square()[i] * Vec2::new(1.0, -1.0), screw_r, 24)).collect()
    };
    let plate_frame = Affine3A::from_rotation_x(FRAC_PI_2);
    match m.form {
        MountForm::Foot => {
            let ah = s.ah * MM;
            let w = e;
            let top = 0.5 * s.tg * MM + 0.18 * e;
            let mut upright = rounded_rect(Vec2::new(w, ah + top), 3.0 * MM);
            for p in &mut upright {
                p.y += 0.5 * (top - ah);
            }
            let holes = cap_holes(&[0, 1]);
            let holes: Vec<Vec<Vec2>> = holes.into_iter().map(|h| h.into_iter().map(|p| Vec2::new(p.x, -p.y)).collect()).collect();
            part.add(
                body,
                &prism(&upright, &holes, -t, 0.0, 0.4 * MM).transformed(Affine3A::from_mat3(Mat3::from_cols(Vec3::X, Vec3::Z, Vec3::Y))),
            );
            part.hull(hull::cuboid(Vec3::new(-0.5 * w, -t, -ah), Vec3::new(0.5 * w, 0.0, top)));
            let reach = (s.au + 0.8 * s.ab) * MM;
            let base = rounded_rect(Vec2::new(w, reach), 2.0 * MM);
            let floor: Vec<Vec<Vec2>> =
                m.floor_holes().iter().map(|(c, _, d)| circle_at(Vec2::new(c.x, c.y + 0.5 * reach), 0.5 * d, 24)).collect();
            let bt = Affine3A::from_translation(Vec3::new(0.0, -0.5 * reach, -ah))
                * Affine3A::from_mat3(Mat3::from_cols(Vec3::X, Vec3::Y, Vec3::Z));
            part.add(body, &prism(&base, &floor, 0.0, t, 0.4 * MM).transformed(bt));
            part.hull(hull::cuboid(Vec3::new(-0.5 * w, -reach, -ah), Vec3::new(0.5 * w, 0.0, -ah + t)));
            let gusset = [Vec2::new(0.0, 0.0), Vec2::new(0.55 * reach, 0.0), Vec2::new(0.0, 0.55 * ah)];
            let g_at = Affine3A::from_translation(Vec3::new(0.0, -t, -ah + t))
                * Affine3A::from_mat3(Mat3::from_cols(Vec3::NEG_Y, Vec3::Z, Vec3::NEG_X));
            part.add(body, &prism(&gusset, &[], -0.5 * t, 0.5 * t, 0.3 * MM).transformed(g_at));
        }
        MountForm::Flange => {
            let outline = rounded_rect(Vec2::new(s.uf * MM, e), 0.12 * e);
            let mut holes = cap_holes(&[0, 1, 2, 3]);
            for k in [-1.0, 1.0] {
                holes.push(circle_at(Vec2::new(k * 0.5 * s.tf * MM, 0.0), 0.5 * s.fb * MM, 24));
            }
            holes.push(circle(0.5 * s.b * MM + 0.3 * MM, 64));
            part.add(body, &prism(&outline, &holes, 0.0, t, 0.6 * MM).transformed(plate_frame));
            part.hull(hull::cuboid(Vec3::new(-0.5 * s.uf * MM, -t, -0.5 * e), Vec3::new(0.5 * s.uf * MM, 0.0, 0.5 * e)));
            part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
        }
        MountForm::RearClevis | MountForm::RearEye => {
            let outline = rounded_rect(Vec2::splat(e), 0.1 * e);
            part.add(body, &prism(&outline, &cap_holes(&[0, 1, 2, 3]), 0.0, t, 0.6 * MM).transformed(plate_frame));
            part.hull(hull::cuboid(Vec3::new(-0.5 * e, -t, -0.5 * e), Vec3::new(0.5 * e, 0.0, 0.5 * e)));
            ears(&mut part, body, m, -t, -m.pin_reach(), rng);
            part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
        }
        MountForm::ClevisBracket | MountForm::EyeBracket => {
            let (w, l) = m.bracket_base();
            let outline = rounded_rect(Vec2::new(w, l), 3.0 * MM);
            let holes: Vec<Vec<Vec2>> = m.floor_holes().iter().map(|(c, _, d)| circle_at(Vec2::new(c.x, -c.z), 0.5 * d, 24)).collect();
            part.add(body, &mesh::plate(&outline, &holes, 0.0, t, 0.6 * MM));
            part.hull(hull::cuboid(Vec3::new(-0.5 * w, 0.0, -0.5 * l), Vec3::new(0.5 * w, t, 0.5 * l)));
            ears(&mut part, body, m, t, m.pin_reach(), rng);
            part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
        }
    }
    part
}

fn ears(part: &mut Part, slot: usize, m: &CylinderMount, y0: f32, y1: f32, rng: &mut Rng) {
    let s = m.size;
    let ear = m.ear();
    let r = (s.cd * MM).max(0.5 * s.cd * MM + 5.0 * MM);
    let hole = 0.5 * s.cd * MM + 0.1 * MM;
    let (b0, b1) = if y1 > y0 { (y0 - 0.5 * MM, y1) } else { (-y0 - 0.5 * MM, -y1) };
    let outline = lug(2.0 * r, b0, b1, r);
    let pin_hole = vec![circle_at(Vec2::new(0.0, b1), hole, 32)];
    let flip = if y1 > y0 { Affine3A::IDENTITY } else { Affine3A::from_rotation_z(PI) };
    let to_part = Affine3A::from_mat3(Mat3::from_cols(Vec3::Z, Vec3::Y, Vec3::X));
    let xs: Vec<f32> = match m.form {
        MountForm::RearClevis | MountForm::ClevisBracket => vec![-(0.5 * s.cb * MM + 0.5 * ear), 0.5 * s.cb * MM + 0.5 * ear],
        _ => vec![0.0],
    };
    let width = if xs.len() == 1 { s.cb * MM - 1.0 * MM } else { ear };
    let bush = part.material(finish::bronze(rng, false));
    for x in xs {
        let shape = prism(&outline, &pin_hole, x - 0.5 * width, x + 0.5 * width, 0.5 * MM);
        part.add(slot, &shape.transformed(flip * to_part));
        let lo = Vec3::new(x - 0.5 * width, b0, -r);
        let hi = Vec3::new(x + 0.5 * width, b1 + r, r);
        part.hull(hull::transformed(&hull::cuboid(lo, hi), flip));
        let bushing = tube(hole - 1.0 * MM, hole + 0.05 * MM, x - 0.5 * width + 0.3 * MM, x + 0.5 * width - 0.3 * MM, 0.2 * MM, 32);
        let along_x = Affine3A::from_rotation_z(-FRAC_PI_2);
        part.add(bush, &bushing.transformed(flip * at(Vec3::new(0.0, b1, 0.0)) * along_x));
    }
}

pub fn cylinder_mount(rng: &mut Rng) -> Part {
    CylinderMount::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RodAttachment {
    Fork,
    Eye,
    FloatingJoint,
}

#[derive(Clone, Copy, Debug)]
pub struct RodClevis {
    pub kk: (f32, f32),
    pub form: RodAttachment,
    pub stainless: bool,
}

const ROD_ENDS: [(f32, f32, f32, f32, f32); 5] = [
    (10.0, 10.0, 10.0, 40.0, 20.0),
    (12.0, 12.0, 12.0, 48.0, 24.0),
    (16.0, 16.0, 16.0, 64.0, 32.0),
    (20.0, 20.0, 20.0, 80.0, 40.0),
    (27.0, 30.0, 30.0, 110.0, 54.0),
];

impl RodClevis {
    pub fn sample(rng: &mut Rng) -> Self {
        let s = CylinderSize::sample(rng);
        let form = *rng.choose(&[RodAttachment::Fork, RodAttachment::Fork, RodAttachment::Eye, RodAttachment::FloatingJoint]);
        Self::for_size(s, form, rng)
    }

    pub fn for_size(size: &CylinderSize, form: RodAttachment, rng: &mut Rng) -> Self {
        Self { kk: size.kk, form, stainless: rng.chance(0.2) }
    }

    fn dims(&self) -> (f32, f32, f32, f32) {
        let r = ROD_ENDS.iter().find(|r| r.0 == self.kk.0).unwrap_or(&ROD_ENDS[0]);
        (r.1 * MM, r.2 * MM, r.3 * MM, r.4 * MM)
    }

    pub fn thread(&self) -> Thread {
        Thread::metric(self.kk.0, self.kk.1)
    }

    pub fn thread_depth(&self) -> f32 {
        self.dims().3
    }

    pub fn pin(&self) -> (Vec3, Vec3, f32, f32) {
        let (pin, gap, reach, _) = self.dims();
        match self.form {
            RodAttachment::Fork => (Vec3::new(0.0, reach, 0.0), Vec3::X, pin, gap + 2.0 * self.prong()),
            RodAttachment::Eye => (Vec3::new(0.0, reach, 0.0), Vec3::X, pin, gap - 1.0 * MM),
            RodAttachment::FloatingJoint => (Vec3::new(0.0, self.joint_length(), 0.0), Vec3::Y, self.kk.0 * MM, 1.5 * self.kk.0 * MM),
        }
    }

    fn prong(&self) -> f32 {
        0.5 * self.dims().1 + 1.0 * MM
    }

    fn joint_length(&self) -> f32 {
        3.5 * self.kk.0 * MM + 10.0 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        rod_clevis_part(self, rng)
    }
}

fn rod_clevis_part(c: &RodClevis, rng: &mut Rng) -> Part {
    let form = match c.form {
        RodAttachment::Fork => "fork clevis (ISO 8140)",
        RodAttachment::Eye => "rod eye (ISO 8139)",
        RodAttachment::FloatingJoint => "floating joint",
    };
    let mut part = Part::new("rod_clevis", format!("Rod {form} M{}×{}{}", c.kk.0, c.kk.1, if c.stainless { ", stainless" } else { "" }));
    let mat = if c.stainless { finish::stainless(rng, Grain::U) } else { finish::zinc_plated(rng) };
    let body = part.material(mat);
    let t = c.thread();
    let (pin, gap, reach, depth) = c.dims();
    let mouth = Lathe::mouth(&t, 0.0);
    let body_r = 0.5 * t.d + (0.25 * t.d).max(3.0 * MM);
    let bore = 0.15 * t.d;
    match c.form {
        RodAttachment::Fork | RodAttachment::Eye => {
            let hub = depth + 2.0 * MM;
            let mut l = Lathe::at(mouth, 0.0);
            l.bevel(body_r, 0.0, 0.8 * MM).to(body_r, hub).to(bore, hub).to(bore, depth + 0.5 * MM).female(&t, 0.0, depth, mouth);
            l.flats(Flats { sides: 2, apothem: 0.82 * body_r, y0: 0.35 * hub, y1: hub, phase: 0.0, reach: f32::INFINITY });
            let hub_shape = l.shape(segments(body_r));
            part.hulls(bands(&hub_shape, &[0.0, hub]));
            part.add(body, &hub_shape);
            let r = (pin + 4.0 * MM).max(0.5 * pin + 6.0 * MM).min(body_r * 1.15);
            let hole = 0.5 * pin + 0.1 * MM;
            if c.form == RodAttachment::Fork {
                let prong = c.prong();
                let outline = lug(2.0 * r, hub - 1.0 * MM, reach, r);
                let holes = vec![circle_at(Vec2::new(0.0, reach), hole, 32)];
                let to_part = Affine3A::from_mat3(Mat3::from_cols(Vec3::Z, Vec3::Y, Vec3::X));
                for x in [-(0.5 * gap + 0.5 * prong), 0.5 * gap + 0.5 * prong] {
                    part.add(body, &prism(&outline, &holes, x - 0.5 * prong, x + 0.5 * prong, 0.5 * MM).transformed(to_part));
                    part.hull(hull::cuboid(Vec3::new(x - 0.5 * prong, hub - 1.0 * MM, -r), Vec3::new(x + 0.5 * prong, reach + r, r)));
                }
                let web = Vec3::new(0.5 * gap + prong, 0.5 * (reach - r - hub) + 0.5 * MM, 0.95 * r);
                let web_at = up(hub + web.y - 1.0 * MM);
                part.add(body, &rounded_block(web, 1.0 * MM, 2, &[]).transformed(web_at));
                part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
            } else {
                let w = gap - 1.0 * MM;
                let outline = lug(2.0 * r, hub - 1.0 * MM, reach, r);
                let holes = vec![circle_at(Vec2::new(0.0, reach), 0.9 * r - 1.0 * MM, 48)];
                let to_part = Affine3A::from_mat3(Mat3::from_cols(Vec3::Z, Vec3::Y, Vec3::X));
                part.add(body, &prism(&outline, &holes, -0.5 * w, 0.5 * w, 0.5 * MM).transformed(to_part));
                part.hull(hull::cuboid(Vec3::new(-0.5 * w, hub - 1.0 * MM, -r), Vec3::new(0.5 * w, reach + r, r)));
                let ball = part.material(finish::ground_steel(rng, Grain::None));
                let br = 0.9 * r - 0.9 * MM;
                let bw = 0.5 * (w + 0.25 * w);
                let mut b = Lathe::at(hole, -bw);
                b.to((br * br - bw * bw).max(0.0).sqrt().max(hole + 0.5 * MM), -bw);
                for k in 1..8 {
                    let y = -bw + 2.0 * bw * k as f32 / 8.0;
                    b.to((br * br - y * y).max(0.0).sqrt(), y);
                }
                b.to((br * br - bw * bw).max(0.0).sqrt().max(hole + 0.5 * MM), bw).to(hole, bw).to(hole, -bw);
                let along_x = Affine3A::from_rotation_z(-FRAC_PI_2);
                part.add(ball, &b.shape(segments(br)).transformed(up(reach) * along_x));
                part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
            }
        }
        RodAttachment::FloatingJoint => {
            let len = c.joint_length();
            let hex = Metric::of(c.kk.0.round().clamp(10.0, 24.0)).hex * MM + 4.0 * MM;
            let housing = 0.55 * len;
            let mut l = Lathe::at(mouth, 0.0);
            l.polygon(6, hex, 0.0, 0.4 * housing, (true, false))
                .to(0.5 * hex, 0.4 * housing)
                .round(0.5 * hex, housing, 1.0 * MM)
                .to(0.3 * hex, housing)
                .to(bore, housing)
                .to(bore, depth.min(0.35 * len) + 0.5 * MM)
                .female(&t, 0.0, depth.min(0.35 * len), mouth);
            let shape = l.shape(segments(0.6 * hex));
            part.hulls(bands(&shape, &[0.0, housing]));
            part.add(body, &shape);
            let neck = 0.3 * len;
            let collar = part.material(finish::black_oxide(rng));
            let mut cn = Lathe::at(0.0, housing - 0.5 * MM);
            cn.to(0.45 * hex, housing - 0.5 * MM)
                .polygon(6, 0.85 * hex, housing, housing + 0.4 * neck, (true, true))
                .to(0.0, housing + 0.4 * neck);
            part.add(collar, &cn.shape(segments(0.5 * hex)));
            let mut st = Lathe::at(0.0, housing + 0.3 * neck);
            st.to(0.42 * t.d, housing + 0.3 * neck).to(0.42 * t.d, housing + neck - 1.0 * MM).to(t.minor(0.0) - 0.1 * MM, housing + neck);
            st.male(&t, housing + neck, len).to(0.0, len);
            part.add(body, &st.shape(segments(0.5 * t.d)));
            part.hull(hull::cylinder(0.5 * t.d, housing, len));
            part.symmetry(Symmetry::cyclic(Vec3::Y, 6));
        }
    }
    part
}

pub fn rod_clevis(rng: &mut Rng) -> Part {
    RodClevis::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SlotForm {
    T,
    C,
}

#[derive(Clone, Copy, Debug)]
pub struct SlotSensor {
    pub slot: SlotForm,
    pub length: f32,
}

const CROWN: f32 = 1.4 * MM;
const RELIEF: f32 = 2.5 * MM;

impl SlotSensor {
    pub fn sample(rng: &mut Rng) -> Self {
        let slot = if rng.chance(0.65) { SlotForm::T } else { SlotForm::C };
        Self { slot, length: rng.range(&(24.0..32.0)) * MM }
    }

    pub fn slot(&self) -> (f32, f32, f32) {
        match self.slot {
            SlotForm::T => (3.6 * MM, 5.4 * MM, 4.0 * MM),
            SlotForm::C => (3.4 * MM, 4.6 * MM, 4.6 * MM),
        }
    }

    fn cable_radius(&self) -> f32 {
        (0.5 * self.slot().0 - 0.4 * MM).min(1.5 * MM)
    }

    pub fn cable_exit(&self) -> CableExit {
        CableExit::new(Vec3::new(self.length + RELIEF, 0.2 * CROWN, 0.0), Vec3::X, 2.0 * self.cable_radius())
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        sensor(self, rng)
    }
}

fn sensor(s: &SlotSensor, rng: &mut Rng) -> Part {
    let mut part = Part::new(
        "cylinder_sensor",
        format!("Cylinder sensor, {}-slot, {:.0} mm", if s.slot == SlotForm::T { "T" } else { "C" }, s.length / MM),
    );
    let color = *rng.choose(&[Vec3::splat(0.03), Vec3::splat(0.03), Vec3::new(0.25, 0.27, 0.28), Vec3::new(0.03, 0.08, 0.2)]);
    let body = part.material(finish::molded(rng, color));
    let led_color = if rng.chance(0.7) { Vec3::new(0.95, 0.6, 0.02) } else { Vec3::new(0.85, 0.08, 0.04) };
    let led = part.material(lens(rng, led_color));
    let screw = part.material(finish::stainless(rng, Grain::None));
    let (open, inner, depth) = s.slot();
    let len = s.length;
    let crown = CROWN;
    let section: Vec<Vec2> = match s.slot {
        SlotForm::T => vec![
            Vec2::new(-0.5 * inner + 0.2 * MM, -depth),
            Vec2::new(0.5 * inner - 0.2 * MM, -depth),
            Vec2::new(0.5 * inner - 0.2 * MM, -depth + 1.6 * MM),
            Vec2::new(0.5 * open - 0.15 * MM, -depth + 1.8 * MM),
            Vec2::new(0.5 * open - 0.15 * MM, 0.0),
            Vec2::new(0.5 * open + 0.3 * MM, 0.4 * crown),
            Vec2::new(0.3 * open, crown),
            Vec2::new(-0.3 * open, crown),
            Vec2::new(-0.5 * open - 0.3 * MM, 0.4 * crown),
            Vec2::new(-0.5 * open + 0.15 * MM, 0.0),
            Vec2::new(-0.5 * open + 0.15 * MM, -depth + 1.8 * MM),
            Vec2::new(-0.5 * inner + 0.2 * MM, -depth + 1.6 * MM),
        ],
        SlotForm::C => {
            let r = 0.5 * inner - 0.15 * MM;
            let c = Vec2::new(0.0, -depth + r);
            let mut o: Vec<Vec2> = arc(c, r, -PI + 0.85, -0.85, 12);
            o.push(Vec2::new(0.5 * open - 0.15 * MM, 0.0));
            o.push(Vec2::new(0.3 * open, crown));
            o.push(Vec2::new(-0.3 * open, crown));
            o.push(Vec2::new(-0.5 * open + 0.15 * MM, 0.0));
            o
        }
    };
    let to_part = Affine3A::from_mat3(Mat3::from_cols(Vec3::Z, Vec3::Y, Vec3::X));
    part.add(body, &prism(&section, &[], 0.0, len, 0.3 * MM).transformed(to_part));
    part.hull(hull::cuboid(Vec3::new(0.0, -depth, -0.5 * inner), Vec3::new(len, crown, 0.5 * inner)));
    part.add(
        led,
        &rounded_block(Vec3::new(1.6 * MM, 0.35 * MM, 0.32 * open), 0.25 * MM, 2, &[]).transformed(at(Vec3::new(2.6 * MM, crown, 0.0))),
    );
    let mut sc = Lathe::at(0.0, crown - 1.0 * MM);
    sc.to(1.1 * MM, crown - 1.0 * MM).to(1.1 * MM, crown + 0.15 * MM).to(0.0, crown + 0.15 * MM);
    part.add(screw, &sc.shape(24).transformed(at(Vec3::new(len - 4.0 * MM, 0.0, 0.0))));
    let slot_cut = Vec3::new(0.25 * MM, 0.2 * MM, 1.0 * MM);
    part.add(body, &rounded_block(slot_cut, 0.05 * MM, 1, &[]).transformed(at(Vec3::new(len - 4.0 * MM, crown + 0.08 * MM, 0.0))));
    let exit = s.cable_exit();
    let cr = 0.5 * exit.diameter;
    let mut relief = Lathe::at(0.0, -0.5 * MM);
    relief.to(cr + 0.35 * MM, -0.5 * MM).round(cr + 0.1 * MM, RELIEF, 0.3 * MM).to(0.0, RELIEF);
    let along = Affine3A::from_translation(Vec3::new(len, exit.point().y, 0.0)) * Affine3A::from_rotation_z(-FRAC_PI_2);
    part.add(body, &relief.shape(segments_for(cr)).transformed(along));
    part.hull(hull::transformed(&hull::cylinder(cr + 0.35 * MM, 0.0, RELIEF), along));
    part
}

pub fn cylinder_sensor(rng: &mut Rng) -> Part {
    let s = SlotSensor::sample(rng);
    let mut part = s.build(rng);
    let exit = s.cable_exit();
    let cable = Cable { diameter: exit.diameter, min_bend: 5.0 * exit.diameter, ..Cable::cordset(rng) };
    part.outlet(Outlet::new(exit, cable).length(0.3..2.0).carried(0.85).mate("sensor_plug").cores(sensor_cores(3)));
    part
}

#[derive(Clone, Copy, Debug)]
pub struct SensorPlug {
    pub cable: f32,
    pub pins: u32,
    pub color: Vec3,
    pub grip: f32,
}

impl SensorPlug {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::new(rng.range(&(2.6..4.2)) * MM, rng)
    }

    pub fn new(diameter: f32, rng: &mut Rng) -> Self {
        let color = *rng.choose(&[Vec3::splat(0.03), Vec3::splat(0.03), Vec3::new(0.28, 0.29, 0.3), Vec3::new(0.75, 0.5, 0.02)]);
        Self { cable: diameter, pins: if rng.chance(0.7) { 3 } else { 4 }, color, grip: rng.range(&(11.0..16.0)) * MM }
    }

    pub fn length(&self) -> f32 {
        self.grip + 9.5 * MM
    }

    pub fn cable_exit(&self) -> CableExit {
        CableExit::new(Vec3::ZERO, Vec3::NEG_Y, self.cable)
    }

    pub fn receptacle(&self) -> Receptacle {
        Receptacle {
            size: Circular::M8,
            plug: Affine3A::from_translation(Vec3::Y * (self.grip + 4.5 * MM)) * Affine3A::from_rotation_x(PI),
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mut part = Part::new("sensor_plug", format!("M8 plug, {}-pin male, on Ø{:.1} mm cable", self.pins, self.cable / MM));
        let grip = part.material(finish::molded(rng, self.color));
        let nickel = part.material(finish::nickel(rng));
        let insert = part.material(finish::molded(rng, Vec3::splat(0.03)));
        let gold = part.material(Material::metal(finish::f0::GOLD * rng.range(&(0.85..1.0)), rng.range(&(0.15..0.3))));
        let cr = 0.5 * self.cable;
        let g = self.grip;
        let mut l = Lathe::at(0.0, 0.0);
        l.to(cr + 0.4 * MM, 0.0)
            .round(3.0 * MM, 0.4 * g, 1.5 * MM)
            .round(4.3 * MM, 0.55 * g, 1.0 * MM)
            .round(4.3 * MM, g, 0.6 * MM)
            .to(0.0, g)
            .ribs(Ribs { ridges: 8, depth: 0.3 * MM, y0: 0.6 * g, y1: g - 0.8 * MM, from: 4.0 * MM });
        let shape = l.shape(64);
        part.hulls(bands(&shape, &[0.0, 0.55 * g, g]));
        part.add(grip, &shape);
        let t = Thread::metric(8.0, 1.0);
        let (k0, k1, tip) = (g - 0.3 * MM, g + 4.5 * MM, g + 9.5 * MM);
        let mut n = Lathe::at(0.0, k0);
        n.to(4.7 * MM, k0)
            .to(4.7 * MM, k1)
            .to(t.minor(k1) - 0.2 * t.pitch, k1)
            .male(&t, k1 + 0.5 * MM, tip)
            .to(3.1 * MM, tip)
            .to(3.1 * MM, tip - 3.0 * MM)
            .to(0.0, tip - 3.0 * MM)
            .ribs(Ribs { ridges: 30, depth: 0.15 * MM, y0: k0, y1: k1, from: 4.5 * MM });
        let shape = n.shape(120);
        part.hulls(bands(&shape, &[k0, k1, tip]));
        part.add(nickel, &shape);
        part.add(insert, &mesh::cylinder(3.05 * MM, tip - 3.0 * MM, tip - 2.6 * MM, 0.0, 32));
        for k in 0..self.pins {
            let a = PI / 4.0 + if self.pins == 3 { [0.0, 1.0, 2.0][k as usize] * FRAC_PI_2 } else { k as f32 * FRAC_PI_2 };
            let c = Vec3::new(1.75 * MM * a.cos(), 0.0, 1.75 * MM * a.sin());
            part.add(gold, &mesh::cylinder(0.5 * MM, tip - 2.6 * MM, tip - 0.8 * MM, 0.1 * MM, 12).transformed(at(c)));
        }
        part
    }
}

pub fn sensor_plug(rng: &mut Rng) -> Part {
    let s = SensorPlug::sample(rng);
    let mut part = s.build(rng);
    let exit = s.cable_exit();
    let cable = Cable { diameter: exit.diameter, min_bend: 5.0 * exit.diameter, ..Cable::cordset(rng) };
    part.outlet(Outlet::new(exit, cable).length(0.2..1.0).carried(0.75).mate("cylinder_sensor").cores(sensor_cores(s.pins as usize)));
    part
}
