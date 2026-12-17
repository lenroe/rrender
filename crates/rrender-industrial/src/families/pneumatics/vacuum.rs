use std::f32::consts::{PI, TAU};
use std::sync::{Arc, OnceLock};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::Symmetry;
use rrender_model::{Material, Texture};

use super::{FramedPort, Holes, PortKind, PushIn, aluminium_body, at, housing_color, lens, male_stud, quad};
use crate::families::fluid::lathe::{Lathe, Thread, bands, bands_at, nut_lathe, segments, tangent_bands, up};
use crate::families::fluid::{PortThread, collet_color};
use crate::finish::{self, Grain};
use crate::mesh::{Corner, Shape, along, bezier, cylinder, gcd, segments_for};
use crate::metric::MM;
use crate::{Joint, Part, hull};

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CupForm {
    Flat,
    Bellows { folds: f32 },
    Deep,
    Oval { length: f32 },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CupMaterial {
    Nbr,
    Silicone,
    Pu,
    Fkm,
    Conductive,
}

impl CupMaterial {
    pub fn name(&self) -> &'static str {
        match self {
            Self::Nbr => "NBR",
            Self::Silicone => "silicone",
            Self::Pu => "PU",
            Self::Fkm => "FKM",
            Self::Conductive => "NBR-ESD",
        }
    }

    fn material(&self, rng: &mut Rng) -> Material {
        let color = match self {
            Self::Nbr | Self::Conductive => Vec3::splat(rng.range(&(0.015..0.03))),
            Self::Silicone => *rng.choose(&[Vec3::new(0.8, 0.78, 0.72), Vec3::new(0.7, 0.68, 0.6), Vec3::new(0.55, 0.08, 0.05)]),
            Self::Pu => *rng.choose(&[Vec3::new(0.05, 0.16, 0.45), Vec3::new(0.55, 0.36, 0.08), Vec3::new(0.25, 0.32, 0.38)]),
            Self::Fkm => *rng.choose(&[Vec3::new(0.03, 0.09, 0.04), Vec3::new(0.12, 0.05, 0.025)]),
        };
        let m = finish::rubber(rng, color);
        if *self == Self::Pu { m.roughness(rng.range(&(0.35..0.5))) } else { m }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CupFitting {
    None,
    Male(PortThread),
    Female(PortThread),
    PushIn(f32),
}

#[derive(Clone, Copy, Debug)]
pub struct SuctionCup {
    pub form: CupForm,
    pub diameter: f32,
    pub material: CupMaterial,
    pub fitting: CupFitting,
}

const CUP_DIAMETERS: [f32; 15] = [2.0, 4.0, 6.0, 8.0, 10.0, 15.0, 20.0, 25.0, 30.0, 40.0, 50.0, 60.0, 80.0, 100.0, 150.0];

impl SuctionCup {
    pub fn sample(rng: &mut Rng) -> Self {
        let form = match rng.below(10) {
            0..=3 => CupForm::Flat,
            4..=6 => CupForm::Bellows { folds: *rng.choose(&[1.5, 1.5, 2.5, 3.5]) },
            7 => CupForm::Deep,
            _ => CupForm::Flat,
        };
        let weights = [0.3, 0.6, 1.0, 1.0, 1.5, 1.5, 1.5, 1.2, 1.2, 1.2, 1.0, 0.8, 0.6, 0.4, 0.2];
        let mut d = CUP_DIAMETERS[rng.weighted_index(&weights)];
        if matches!(form, CupForm::Bellows { .. } | CupForm::Deep) {
            d = d.clamp(6.0, 100.0);
        }
        let mut cup = Self::new(form, d * MM, rng);
        if rng.chance(0.2) {
            let w = *rng.choose(&[4.0, 6.0, 8.0, 10.0, 15.0, 20.0, 25.0, 30.0]);
            let ratio = *rng.choose(&[2.5, 3.0, 3.0, 3.5, 5.0]);
            cup = Self::new(CupForm::Oval { length: w * ratio * MM }, w * MM, rng);
        }
        cup
    }

    pub fn new(form: CupForm, diameter: f32, rng: &mut Rng) -> Self {
        let material = rng.weighted(&[
            (CupMaterial::Nbr, 5.0),
            (CupMaterial::Silicone, 2.0),
            (CupMaterial::Pu, 1.0),
            (CupMaterial::Fkm, 1.0),
            (CupMaterial::Conductive, 1.0),
        ]);
        let size = match form {
            CupForm::Oval { length } => (diameter * length).sqrt(),
            _ => diameter,
        } / MM;
        let thread = match size {
            s if s <= 8.0 => PortThread::M5,
            s if s <= 16.0 => *rng.choose(&[PortThread::M5, PortThread::g("1/8")]),
            s if s <= 45.0 => PortThread::g("1/8"),
            s if s <= 85.0 => PortThread::g("1/4"),
            _ => *rng.choose(&[PortThread::g("1/4"), PortThread::g("3/8")]),
        };
        let fitting = match rng.below(10) {
            0..=4 => CupFitting::Male(thread),
            5 | 6 => CupFitting::Female(thread),
            7 if size <= 40.0 => CupFitting::PushIn(if size <= 12.0 { 4.0 } else { 6.0 } * MM),
            _ => CupFitting::None,
        };
        Self { form, diameter, material, fitting }
    }

    pub fn for_thread(form: CupForm, diameter: f32, thread: PortThread, rng: &mut Rng) -> Self {
        Self { fitting: CupFitting::Male(thread), ..Self::new(form, diameter, rng) }
    }

    fn dims(&self) -> CupDims {
        let d = self.diameter / MM;
        let r = 0.5 * d;
        let neck_r = (0.18 * d + 2.5).max(match self.fitting {
            CupFitting::None => 0.0,
            CupFitting::PushIn(t) => 0.5 * PushIn::new(t).mouth() / MM + 1.2,
            CupFitting::Male(t) | CupFitting::Female(t) => 0.36 * t.hex() / MM + 0.8,
        });
        let neck_h = 0.1 * d + 3.0;
        let (body, cavity) = match self.form {
            CupForm::Flat | CupForm::Oval { .. } => (0.22 * d + 2.0, 0.55 * (0.22 * d + 2.0)),
            CupForm::Deep => (0.75 * d + 2.0, 0.75 * d),
            CupForm::Bellows { folds } => {
                let lip = 0.12 * d + 1.0;
                let pitch = 0.3 * d + 1.0;
                let h = lip + (folds - 0.5) * pitch + 0.15 * pitch;
                (h, h - (0.05 * d + 0.7))
            }
        };
        CupDims { r: r * MM, neck_r: neck_r * MM, neck_h: neck_h * MM, body: body * MM, cavity: cavity * MM }
    }

    fn neck_top(&self) -> f32 {
        let d = self.dims();
        d.body + d.neck_h
    }

    fn fitting_dims(&self) -> (f32, f32, f32) {
        match self.fitting {
            CupFitting::None => (0.0, 0.0, 0.0),
            CupFitting::Male(t) => (t.hex(), 0.45 * t.hex() + 1.0 * MM, t.depth() + 0.5 * MM),
            CupFitting::Female(t) => (t.hex(), t.depth() + 2.5 * MM, 0.0),
            CupFitting::PushIn(tube) => {
                let p = PushIn::new(tube);
                let hex = (2.0 * p.mouth() + 3.0 * MM).max(8.0 * MM);
                (hex, 0.4 * hex, p.depth + 2.0 * MM - 0.4 * hex)
            }
        }
    }

    pub fn seat(&self) -> f32 {
        let (_, hex_h, above) = self.fitting_dims();
        match self.fitting {
            CupFitting::Male(_) => self.neck_top() + hex_h,
            _ => self.neck_top() + hex_h + above,
        }
    }

    pub fn height(&self) -> f32 {
        let (_, hex_h, above) = self.fitting_dims();
        self.neck_top() + hex_h + above
    }

    pub fn port(&self) -> FramedPort {
        let f = up(self.seat());
        match self.fitting {
            CupFitting::Male(t) => FramedPort::new("V", f, PortKind::Stud(t)),
            CupFitting::Female(t) => FramedPort::new("V", f, PortKind::Thread(t)),
            CupFitting::PushIn(tube) => FramedPort::new("V", f, PortKind::PushIn { tube, depth: PushIn::new(tube).depth }),
            CupFitting::None => {
                let d = self.dims();
                FramedPort::new("V", f, PortKind::PushIn { tube: 0.9 * d.neck_r, depth: 0.85 * d.neck_h })
            }
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        cup(self, rng)
    }
}

struct CupDims {
    r: f32,
    neck_r: f32,
    neck_h: f32,
    body: f32,
    cavity: f32,
}

fn bezier_from(a: Vec2, b: Vec2, c: Vec2, n: usize) -> impl Iterator<Item = Vec2> {
    bezier(a, b, c, n).into_iter().skip(1)
}

fn outside(s: &SuctionCup, d: &CupDims) -> Vec<Vec2> {
    let (r, rn, hb) = (d.r, d.neck_r, d.body);
    let lip = (0.025 * s.diameter + 0.3 * MM).min(0.3 * hb);
    let mut o = vec![Vec2::new(r, 0.0)];
    match s.form {
        CupForm::Flat | CupForm::Oval { .. } => {
            o.push(Vec2::new(r, lip));
            o.extend(bezier_from(Vec2::new(r, lip), Vec2::new(0.55 * r + 0.45 * rn, 0.8 * hb), Vec2::new(rn, hb), 10));
        }
        CupForm::Deep => {
            o.push(Vec2::new(r, lip));
            o.push(Vec2::new(0.9 * r, 0.4 * hb));
            o.extend(bezier_from(Vec2::new(0.9 * r, 0.4 * hb), Vec2::new(0.78 * r, 1.02 * hb), Vec2::new(rn, hb), 12));
        }
        CupForm::Bellows { folds } => {
            let dmm = s.diameter;
            let lip_h = 0.12 * dmm + 1.0 * MM;
            let pitch = 0.3 * dmm + 1.0 * MM;
            let (valley, peak) = ((0.6 * r).max(rn + 0.3 * MM), 0.93 * r);
            o.extend(bezier_from(Vec2::new(r, 0.0), Vec2::new(0.98 * r, 0.8 * lip_h), Vec2::new(valley, lip_h), 6));
            let k = folds - 0.5;
            let steps = (k * 16.0) as u32;
            for i in 1..=steps {
                let t = i as f32 / steps as f32;
                let y = lip_h + t * k * pitch;
                let rr = valley + (peak - valley) * 0.5 * (1.0 - (TAU * k * t).cos());
                o.push(Vec2::new(rr, y));
            }
            let top = lip_h + k * pitch;
            o.extend(bezier_from(Vec2::new(valley, top), Vec2::new(valley, hb), Vec2::new(rn, hb), 5));
        }
    }
    o
}

fn cup(s: &SuctionCup, rng: &mut Rng) -> Part {
    let d = s.dims();
    let (form_name, oval) = match s.form {
        CupForm::Flat => ("flat".to_string(), None),
        CupForm::Bellows { folds } => (format!("{folds}-fold bellows"), None),
        CupForm::Deep => ("deep".to_string(), None),
        CupForm::Oval { length } => (format!("oval {:.0}×{:.0}", s.diameter / MM, length / MM), Some(0.5 * (length - s.diameter))),
    };
    let fitting_name = match s.fitting {
        CupFitting::None => "no fitting".to_string(),
        CupFitting::Male(t) => format!("{} male", t.name()),
        CupFitting::Female(t) => format!("{} female", t.name()),
        CupFitting::PushIn(t) => format!("push-in {:.0} mm", t / MM),
    };
    let size = if oval.is_some() { String::new() } else { format!(" Ø{:.0}", s.diameter / MM) };
    let mut part = Part::new("suction_cup", format!("Suction cup {form_name}{size}, {}, {fitting_name}", s.material.name()));
    let rubber = part.material(s.material.material(rng));

    let o = outside(s, &d);
    let lip = (0.025 * s.diameter + 0.3 * MM).min(0.3 * d.body);
    let wall = 0.05 * s.diameter + 0.6 * MM;
    let total: f32 = o.windows(2).map(|w| w[0].distance(w[1])).sum();
    let mut along = 0.0;
    let mut inside = Vec::new();
    for i in 0..o.len() {
        if i > 0 {
            along += o[i].distance(o[i - 1]);
        }
        let t = (o[(i + 1).min(o.len() - 1)] - o[i.saturating_sub(1)]).normalize();
        let n = Vec2::new(t.y, -t.x);
        let s_ = (along / (0.25 * total)).min(1.0);
        let th = lip + (wall - lip) * s_ * s_ * (3.0 - 2.0 * s_);
        let p = o[i] - n * th;
        let p = Vec2::new(p.x, p.y.max(0.0));
        if p.y >= d.cavity {
            break;
        }
        if inside.last().is_none_or(|q: &Vec2| p.y > q.y) {
            inside.push(p);
        }
    }
    let ceiling_r = inside.last().map_or(0.5 * d.r, |p| p.x);
    let (hex, hex_h, above) = s.fitting_dims();
    let neck_top = d.body + d.neck_h;
    let insert_r = match s.fitting {
        CupFitting::None => 0.55 * d.neck_r,
        _ => (0.36 * hex).min(d.neck_r - 0.8 * MM),
    };
    let insert_bottom = neck_top - 0.8 * d.neck_h;
    let hole = (0.3 * insert_r).max(0.4 * MM);

    let mut l = Lathe::at(hole, d.cavity);
    l.to(ceiling_r, d.cavity);
    for p in inside.iter().rev() {
        l.to(p.x, p.y);
    }
    l.to(o[0].x, 0.0);
    for p in &o[1..] {
        l.to(p.x, p.y);
    }
    l.corner(d.neck_r, neck_top, Corner::Fillet(0.3 * d.neck_h)).to(insert_r, neck_top).to(insert_r, insert_bottom).to(hole, insert_bottom);
    l.to(hole, d.cavity);
    let segs = segments_for(d.r.max(d.neck_r)).max(32);
    let stretch = |shape: Shape| -> Shape {
        match oval {
            None => shape,
            Some(e) => shape.deform(|p| {
                let rr = Vec2::new(p.x, p.z).length();
                let k = ((rr - 1.1 * d.neck_r) / (0.8 * d.r - 1.1 * d.neck_r)).clamp(0.0, 1.0);
                let k = k * k * (3.0 - 2.0 * k);
                if p.x.abs() < 1e-6 { p } else { Vec3::new(p.x + p.x.signum() * e * k, p.y, p.z) }
            }),
        }
    };
    let body = stretch(l.shape(segs));
    let cuts = [0.0, 0.5 * d.body, neck_top];
    part.hulls(if oval.is_some() { tangent_bands(&body, &cuts) } else { bands(&body, &cuts) });
    part.add(rubber, &body);
    let studs = match s.form {
        CupForm::Flat | CupForm::Oval { .. } if s.diameter >= 19.0 * MM => Some(if s.diameter > 60.0 * MM { 12 } else { 8 }),
        _ => None,
    };
    if let Some(n) = studs {
        let ring = 0.5 * (ceiling_r + insert_r).max(hole + 2.0 * MM);
        let sr = (0.06 * d.r).clamp(0.8 * MM, 3.0 * MM);
        let h = 0.35 * d.cavity;
        for k in 0..n {
            let a = TAU * (k as f32 + 0.5) / n as f32;
            let stud = cylinder(sr, d.cavity - h, d.cavity + 0.2 * MM, 0.3 * sr, 16);
            part.add(rubber, &stretch(stud.transformed(at(Vec3::new(ring * a.cos(), 0.0, -ring * a.sin())))));
        }
    }

    let metal = match rng.below(10) {
        0..=5 => finish::nickel(rng),
        6..=8 => finish::anodized(rng, None),
        _ => finish::stainless(rng, Grain::U),
    };
    if s.fitting != CupFitting::None {
        let m = part.material(metal);
        let bore = (0.5 * hole).max(0.6 * MM).min(0.4 * insert_r);
        let hex_top = neck_top + hex_h;
        let mut f = Lathe::at(bore, insert_bottom + 0.2 * MM);
        f.to(insert_r - 0.1 * MM, insert_bottom + 0.2 * MM).to(insert_r - 0.1 * MM, neck_top).to(0.45 * hex, neck_top);
        match s.fitting {
            CupFitting::Male(t) => {
                f.hex(hex, neck_top, hex_top).to(bore, hex_top).to(bore, insert_bottom + 0.2 * MM);
                part.add(m, &f.shape(segments(0.6 * hex)));
                let thread = t.thread(true);
                let bore_t = (0.25 * thread.d).min(bore.max(0.5 * MM));
                part.add(m, &male_stud(&thread, hex_top - 0.1 * MM, hex_top + above, bore_t));
                part.hull(hull::cylinder(0.5 * thread.d, hex_top, hex_top + above));
                part.symmetry(sym(oval.is_some(), studs.map_or(6, |n| gcd(6, n))));
            }
            CupFitting::Female(t) => {
                let thread = t.thread(false);
                let top = hex_top;
                f.hex(hex, neck_top, top);
                f.female(&thread, top, top - t.depth(), Lathe::mouth(&thread, top));
                f.to(bore, top - t.depth()).to(bore, insert_bottom + 0.2 * MM);
                part.add(m, &f.shape(segments(0.6 * hex)));
                part.symmetry(sym(oval.is_some(), studs.map_or(6, |n| gcd(6, n))));
            }
            CupFitting::PushIn(tube) => {
                let p = PushIn::new(tube);
                let top = hex_top + above;
                f.hex(hex, neck_top, hex_top).round(p.mouth() + 1.0 * MM, hex_top + 0.3 * MM, 0.3 * MM).bevel(
                    p.mouth() + 1.0 * MM,
                    top,
                    0.4 * MM,
                );
                p.recess(&mut f, top, top - insert_bottom - 0.5 * MM);
                part.add(m, &f.shape(segments(0.6 * hex)));
                let collet_color = *rng.choose(&[Vec3::new(0.02, 0.12, 0.5), Vec3::splat(0.02), Vec3::new(0.75, 0.25, 0.01)]);
                let collet = part.material(finish::molded(rng, collet_color));
                part.add(collet, &p.collet().shape(segments(p.lip)).transformed(up(top)));
                part.hull(hull::cylinder(p.mouth() + 1.0 * MM, hex_top, top + p.protrude));
                part.symmetry(sym(oval.is_some(), studs.map_or(6, |n| gcd(6, n))));
            }
            CupFitting::None => {}
        }
        part.hull(hull::hex_prism(hex, neck_top, hex_top, 0.0));
    } else {
        part.symmetry(match (oval, studs) {
            (Some(_), _) => Symmetry::cyclic(Vec3::Y, 2),
            (None, Some(n)) => Symmetry::cyclic(Vec3::Y, n),
            (None, None) => Symmetry::revolution(Vec3::Y),
        });
    }
    part
}

fn sym(oval: bool, n: u32) -> Symmetry {
    Symmetry::cyclic(Vec3::Y, if oval { 2 } else { n })
}

pub fn suction_cup(rng: &mut Rng) -> Part {
    SuctionCup::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug)]
pub struct LevelCompensator {
    pub sleeve: (f32, f32),
    pub stroke: f32,
    pub cup: PortThread,
    pub supply: PortKind,
    pub anti_rotation: bool,
    pub clamp: Option<(f32, f32)>,
}

const COMPENSATORS: [(f32, f32, f32, &[f32]); 4] = [
    (10.0, 1.0, 5.0, &[10.0, 15.0, 25.0]),
    (12.0, 1.0, 6.0, &[15.0, 25.0, 30.0]),
    (16.0, 1.5, 8.0, &[25.0, 35.0, 50.0]),
    (20.0, 1.5, 10.0, &[50.0, 75.0]),
];

impl LevelCompensator {
    pub fn sample(rng: &mut Rng) -> Self {
        let i = rng.weighted_index(&[1.0, 1.5, 1.2, 0.6]);
        Self::sized(COMPENSATORS[i].0, rng)
    }

    pub fn sized(d: f32, rng: &mut Rng) -> Self {
        let row = COMPENSATORS.iter().find(|r| r.0 == d).unwrap_or_else(|| panic!("level compensator M{d}: M10, M12, M16 or M20"));
        let stroke = *rng.choose(row.3) * MM;
        let cup = match d as u32 {
            10 => PortThread::M5,
            12 => *rng.choose(&[PortThread::M5, PortThread::g("1/8")]),
            16 => PortThread::g("1/8"),
            _ => PortThread::g("1/4"),
        };
        let supply = if rng.chance(0.4) {
            let tube = if d <= 12.0 { 4.0 } else { 6.0 } * MM;
            PortKind::PushIn { tube, depth: PushIn::new(tube).depth }
        } else {
            PortKind::Thread(if d <= 12.0 { PortThread::M5 } else { PortThread::g("1/8") })
        };
        Self { sleeve: (row.0, row.1), stroke, cup, supply, anti_rotation: rng.chance(0.3), clamp: None }
    }

    fn rod_r(&self) -> f32 {
        COMPENSATORS.iter().find(|r| r.0 == self.sleeve.0).map_or(0.25 * self.sleeve.0, |r| 0.5 * r.2) * MM
    }

    fn foot(&self) -> (f32, f32) {
        let across = (self.cup.hex() + 3.0 * MM).max(2.0 * self.rod_r() + 4.0 * MM);
        (across, (self.cup.depth() + 2.5 * MM).max(0.5 * across))
    }

    pub fn sleeve(&self) -> (Thread, f32, f32) {
        let (_, foot_h) = self.foot();
        let y0 = foot_h + self.stroke + 2.5 * MM;
        let len = self.stroke + 18.0 * MM + 1.5 * self.sleeve.0 * MM;
        (Thread::metric(self.sleeve.0, self.sleeve.1), y0, y0 + len)
    }

    fn nut(&self) -> (f32, f32) {
        let m = crate::metric::Metric::of(self.sleeve.0);
        (m.hex * MM, m.thin_nut * MM)
    }

    pub fn cup_port(&self) -> FramedPort {
        FramedPort::new("V", along(Vec3::ZERO, Vec3::NEG_Y), PortKind::Thread(self.cup))
    }

    pub fn supply_port(&self) -> FramedPort {
        FramedPort::new("P", up(self.top()), self.supply)
    }

    pub fn top(&self) -> f32 {
        let (_, _, y1) = self.sleeve();
        let (_, nut_h) = self.nut();
        y1 + 0.5 * MM + nut_h + self.adapter().1
    }

    fn adapter(&self) -> (f32, f32) {
        match self.supply {
            PortKind::PushIn { tube, .. } => {
                let p = PushIn::new(tube);
                ((2.0 * p.mouth() + 3.0 * MM).max(2.0 * self.rod_r() + 4.0 * MM), p.depth + 3.0 * MM)
            }
            PortKind::Thread(t) | PortKind::Stud(t) => ((t.hex() + 2.0 * MM).max(2.0 * self.rod_r() + 4.0 * MM), t.depth() + 4.0 * MM),
        }
    }

    pub fn clamp(mut self, y: f32, thickness: f32) -> Self {
        self.clamp = Some((y, thickness));
        self
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        compensator(self, rng)
    }
}

fn compensator(c: &LevelCompensator, rng: &mut Rng) -> Part {
    let supply_name = match c.supply {
        PortKind::PushIn { tube, .. } => format!("push-in {:.0} mm", tube / MM),
        PortKind::Thread(t) | PortKind::Stud(t) => t.name(),
    };
    let mut part = Part::new(
        "level_compensator",
        format!(
            "Level compensator M{}×{}, stroke {:.0} mm, cup {}, supply {supply_name}{}",
            c.sleeve.0,
            c.sleeve.1,
            c.stroke / MM,
            c.cup.name(),
            if c.anti_rotation { ", anti-rotation" } else { "" }
        ),
    );
    let sleeve_m = if rng.chance(0.6) { finish::nickel(rng) } else { finish::anodized(rng, None) };
    let sleeve = part.material(sleeve_m);
    let nut_m = part.material(finish::zinc_plated(rng));
    let (t, y0, y1) = c.sleeve();
    let minor = t.minor(y0);
    let rod_r = c.rod_r();
    let collar = 3.0 * MM;
    let mut s = Lathe::at(rod_r + 0.3 * MM, y0);
    s.to(minor - 0.2 * MM, y0)
        .bevel(minor - 0.2 * MM, y0 + collar, 0.3 * MM)
        .male(&t, y0 + collar, y1)
        .to(rod_r + 0.3 * MM, y1)
        .to(rod_r + 0.3 * MM, y0);
    part.add(sleeve, &s.shape(segments(0.5 * t.d)));
    part.hull(hull::cylinder(0.5 * t.d, y0, y1));
    let (nut_af, nut_h) = c.nut();
    let (lower_top, upper_bottom) = match c.clamp {
        Some((y, th)) => (y, y + th),
        None => {
            let lo = rng.range(&((y0 + collar + nut_h)..(y0 + 0.6 * (y1 - y0)).max(y0 + collar + nut_h + 1.0 * MM)));
            (lo, lo + rng.range(&(3.0..12.0)) * MM)
        }
    };
    let upper_bottom = upper_bottom.min(y1 - nut_h);
    for (a, b) in [(lower_top - nut_h, lower_top), (upper_bottom, upper_bottom + nut_h)] {
        part.add(nut_m, &nut_lathe(6, nut_af, a, b, t.minor(a) - 0.1 * MM).shape(segments(0.6 * nut_af)));
        part.hull(hull::hex_prism(nut_af, a, b, 0.0));
    }

    let link = part.joint("plunger", Joint::prismatic("stroke", 0, 0, Vec3::Y, 0.0..c.stroke).spread(0.4).held());
    let steel = part.material_on(link, finish::zinc_plated(rng));
    let rod_m = part.material_on(link, finish::ground_steel(rng, Grain::U));
    let (foot_af, foot_h) = c.foot();
    let cup_t = c.cup.thread(false);
    part.add(steel, &foot_lathe(c, foot_af, foot_h, &cup_t).shape(segments(0.6 * foot_af)));
    part.hull_on(link, hull::hex_prism(foot_af, 0.0, foot_h, 0.0));
    let (_, _, sy1) = c.sleeve();
    let stop = sy1 + 0.5 * MM;
    let rod_top = stop + nut_h + 2.0 * MM;
    if c.anti_rotation {
        let mut r = Lathe::at(0.0, foot_h - 0.5 * MM);
        r.to(rod_r, foot_h - 0.5 * MM).polygon(6, 2.0 * rod_r * 0.92, foot_h - 0.5 * MM, rod_top, (false, false)).to(0.0, rod_top);
        part.add(rod_m, &r.shape(48));
    } else {
        part.add(rod_m, &cylinder(rod_r, foot_h - 0.5 * MM, rod_top, 0.0, segments(rod_r)));
    }
    part.hull_on(link, hull::cylinder(rod_r, foot_h, rod_top));
    let stop_af = crate::metric::Metric::of(((2.0 * rod_r / MM).round()).clamp(4.0, 12.0)).hex * MM;
    part.add(
        steel,
        &nut_lathe(6, stop_af.max(nut_af * 0.7), stop, stop + nut_h, rod_r - 0.2 * MM).shape(segments(0.6 * stop_af.max(nut_af * 0.7))),
    );
    part.hull_on(link, hull::hex_prism(stop_af.max(nut_af * 0.7), stop, stop + nut_h, 0.0));
    let (ad_af, ad_h) = c.adapter();
    let a0 = stop + nut_h;
    let a1 = a0 + ad_h;
    let mut a = Lathe::at(0.0, a0);
    a.to(0.45 * ad_af, a0).hex(ad_af, a0, a0 + 0.55 * ad_h).to(0.42 * ad_af, a0 + 0.55 * ad_h);
    match c.supply {
        PortKind::PushIn { tube, .. } => {
            let p = PushIn::new(tube);
            a.bevel(0.42 * ad_af, a1, 0.4 * MM);
            p.recess(&mut a, a1, ad_h - 1.0 * MM);
            part.add(steel, &a.shape(segments(0.6 * ad_af)));
            let color = collet_color(rng);
            let collet = part.material_on(link, finish::molded(rng, color));
            part.add(collet, &p.collet().shape(segments(p.lip)).transformed(up(a1)));
        }
        PortKind::Thread(t) | PortKind::Stud(t) => {
            let th = t.thread(false);
            a.bevel(0.42 * ad_af, a1, 0.4 * MM).female(&th, a1, a1 - t.depth(), Lathe::mouth(&th, a1));
            a.to(0.0, a1 - t.depth() - 1.0 * MM);
            part.add(steel, &a.shape(segments(0.6 * ad_af)));
        }
    }
    part.hull_on(link, hull::hex_prism(ad_af, a0, a1, 0.0));
    part.symmetry(Symmetry::cyclic(Vec3::Y, 6));
    part
}

fn foot_lathe(c: &LevelCompensator, across: f32, h: f32, t: &Thread) -> Lathe {
    let depth = c.cup.depth();
    let mouth = Lathe::mouth(t, 0.0);
    let bore = (0.35 * c.rod_r()).max(0.6 * MM);
    let mut l = Lathe::at(mouth, 0.0);
    l.polygon(6, across, 0.0, h, (true, true)).to(bore, h).to(bore, depth + 0.5 * MM).female(t, 0.0, depth, mouth);
    l
}

pub fn level_compensator(rng: &mut Rng) -> Part {
    LevelCompensator::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EjectorStyle {
    Inline,
    Block,
    Compact,
}

#[derive(Clone, Copy, Debug)]
pub struct VacuumEjector {
    pub style: EjectorStyle,
    pub nozzle: f32,
    pub valves: u32,
    pub color: Vec3,
}

impl VacuumEjector {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = rng.weighted(&[(EjectorStyle::Inline, 4.0), (EjectorStyle::Block, 3.0), (EjectorStyle::Compact, 3.0)]);
        Self::new(style, rng)
    }

    pub fn new(style: EjectorStyle, rng: &mut Rng) -> Self {
        let nozzle = match style {
            EjectorStyle::Inline => *rng.choose(&[0.5, 0.7, 0.95, 1.4]),
            EjectorStyle::Block => *rng.choose(&[0.7, 1.0, 1.5, 2.0, 3.0]),
            EjectorStyle::Compact => *rng.choose(&[0.7, 1.0, 1.4]),
        };
        Self { style, nozzle, valves: 1 + rng.below(2) as u32, color: housing_color(rng) }
    }

    pub fn body(&self) -> Vec3 {
        let k = self.nozzle;
        match self.style {
            EjectorStyle::Inline => {
                let s = (11.0 + 5.0 * k).round();
                Vec3::new(4.5 * s, s, s) * MM
            }
            EjectorStyle::Block => Vec3::new(36.0 + 14.0 * k, 16.0 + 5.0 * k, 14.0 + 4.0 * k).map(f32::round) * MM,
            EjectorStyle::Compact => Vec3::new(78.0 + 8.0 * k, 58.0 + 6.0 * k, if k < 1.0 { 15.0 } else { 20.0 }).map(f32::round) * MM,
        }
    }

    fn supply_kind(&self) -> PortKind {
        match self.style {
            EjectorStyle::Block => PortKind::Thread(if self.nozzle < 1.2 { PortThread::g("1/8") } else { PortThread::g("1/4") }),
            _ => {
                let tube = if self.nozzle < 0.8 {
                    4.0
                } else if self.nozzle < 1.2 {
                    6.0
                } else {
                    8.0
                } * MM;
                PortKind::PushIn { tube, depth: PushIn::new(tube).depth }
            }
        }
    }

    fn vacuum_kind(&self) -> PortKind {
        match self.style {
            EjectorStyle::Block => PortKind::Thread(if self.nozzle < 1.2 { PortThread::g("1/8") } else { PortThread::g("1/4") }),
            _ => {
                let tube = if self.nozzle < 0.8 {
                    6.0
                } else if self.nozzle < 1.2 {
                    8.0
                } else {
                    10.0
                } * MM;
                PortKind::PushIn { tube, depth: PushIn::new(tube).depth }
            }
        }
    }

    pub fn ports(&self) -> Vec<FramedPort> {
        let b = self.body();
        let mid = 0.5 * b.y;
        let mut ports = vec![FramedPort::new("P", along(Vec3::new(-0.5 * b.x, mid, 0.0), Vec3::NEG_X), self.supply_kind())];
        match self.style {
            EjectorStyle::Inline => ports.push(FramedPort::new("V", along(Vec3::new(0.12 * b.x, b.y, 0.0), Vec3::Y), self.vacuum_kind())),
            EjectorStyle::Block => {
                ports.push(FramedPort::new("V", along(Vec3::new(0.1 * b.x, mid, 0.5 * b.z), Vec3::Z), self.vacuum_kind()));
                let exhaust = if self.nozzle < 1.2 { PortThread::g("1/8") } else { PortThread::g("1/4") };
                ports.push(FramedPort::new("R", along(Vec3::new(0.5 * b.x, mid, 0.0), Vec3::X), PortKind::Thread(exhaust)));
                ports.push(FramedPort::new("G", along(Vec3::new(0.1 * b.x, b.y, 0.0), Vec3::Y), PortKind::Thread(PortThread::M5)));
            }
            EjectorStyle::Compact => {
                let h = self.compact_body();
                ports[0] = FramedPort::new("P", along(Vec3::new(-0.5 * b.x, 0.68 * h, 0.0), Vec3::NEG_X), self.supply_kind());
                ports.push(FramedPort::new("V", along(Vec3::new(-0.5 * b.x, 0.28 * h, 0.0), Vec3::NEG_X), self.vacuum_kind()));
            }
        }
        ports
    }

    pub fn mount_holes(&self) -> Vec<(Vec3, Vec3, f32)> {
        let b = self.body();
        match self.style {
            EjectorStyle::Inline => [-0.38, 0.38]
                .iter()
                .map(|&f| (Vec3::new(f * b.x, b.y, 0.0), Vec3::NEG_Y, if b.y < 0.014 { 3.4 } else { 4.5 } * MM))
                .collect(),
            EjectorStyle::Block => [-0.36, 0.36].iter().map(|&f| (Vec3::new(f * b.x, b.y, -0.15 * b.z), Vec3::NEG_Y, 4.5 * MM)).collect(),
            EjectorStyle::Compact => {
                let h = self.compact_body();
                [(0.3, 0.3), (-0.12, 0.72)].iter().map(|&(x, y)| (Vec3::new(x * b.x, y * h, 0.5 * b.z), Vec3::NEG_Z, 4.5 * MM)).collect()
            }
        }
    }

    fn compact_body(&self) -> f32 {
        0.62 * self.body().y
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        ejector(self, rng)
    }
}

fn display() -> Arc<Texture> {
    static DISPLAY: OnceLock<Arc<Texture>> = OnceLock::new();
    DISPLAY
        .get_or_init(|| {
            let (w, h) = (128usize, 64usize);
            let mut data = vec![0u8; w * h * 4];
            let segs: [(f32, f32, f32, f32); 7] = [
                (0.15, 0.0, 0.85, 0.0),
                (1.0, 0.1, 1.0, 0.9),
                (1.0, 1.1, 1.0, 1.9),
                (0.15, 2.0, 0.85, 2.0),
                (0.0, 1.1, 0.0, 1.9),
                (0.0, 0.1, 0.0, 0.9),
                (0.15, 1.0, 0.85, 1.0),
            ];
            let digits: [&[usize]; 3] = [&[6], &[0, 1, 2], &[0, 1, 6, 4, 3]];
            for y in 0..h {
                for x in 0..w {
                    let mut lit = false;
                    for (k, on) in digits.iter().enumerate() {
                        let ox = 18.0 + k as f32 * 32.0;
                        let (u, v) = ((x as f32 - ox) / 20.0, (y as f32 - 12.0) / 20.0);
                        for &s in *on {
                            let (x0, y0, x1, y1) = segs[s];
                            let (a, b) = (Vec2::new(x0, y0), Vec2::new(x1, y1));
                            let p = Vec2::new(u, v);
                            let t = ((p - a).dot(b - a) / (b - a).length_squared()).clamp(0.0, 1.0);
                            if p.distance(a + (b - a) * t) < 0.11 {
                                lit = true;
                            }
                        }
                    }
                    let i = (y * w + x) * 4;
                    let c = if lit { [230, 30, 20] } else { [12, 12, 14] };
                    data[i..i + 3].copy_from_slice(&c);
                    data[i + 3] = 255;
                }
            }
            Arc::new(Texture::from_rgba8(w as u32, h as u32, data).expect("display texture"))
        })
        .clone()
}

fn ejector(e: &VacuumEjector, rng: &mut Rng) -> Part {
    let b = e.body();
    let style = match e.style {
        EjectorStyle::Inline => "inline",
        EjectorStyle::Block => "block",
        EjectorStyle::Compact => "compact",
    };
    let mut part = Part::new("vacuum_ejector", format!("Vacuum ejector, {style}, nozzle {} mm", e.nozzle));
    let center = Affine3A::from_translation(Vec3::new(0.0, 0.5 * b.y, 0.0));
    let half = 0.5 * b;
    let ports = e.ports();
    let color = collet_color(rng);
    let collet_m = finish::molded(rng, color);
    match e.style {
        EjectorStyle::Inline | EjectorStyle::Block => {
            let (name, m) = aluminium_body(rng);
            part.name = format!("{}, {name}", part.name);
            let body = part.material(m);
            let collet = part.material(collet_m);
            let mut holes = Holes::default();
            for p in &ports {
                let (c, n) = p.point();
                let local = c - Vec3::new(0.0, 0.5 * b.y, 0.0);
                match p.kind {
                    PortKind::PushIn { tube, .. } => {
                        PushIn::new(tube).add(&mut part, &mut holes, collet, n, local, room(b, n), center);
                    }
                    PortKind::Thread(t) | PortKind::Stud(t) => {
                        holes.tapped(n, local, t);
                    }
                }
            }
            for (c, n, d) in e.mount_holes() {
                holes.through(-n, c - Vec3::new(0.0, 0.5 * b.y, 0.0), 0.5 * d, b.y);
            }
            holes.add_block(&mut part, body, half, (0.08 * b.y).max(0.5 * MM), center);
            if e.style == EjectorStyle::Inline {
                let sil = part.material(if rng.chance(0.5) {
                    finish::bronze(rng, true)
                } else {
                    Material::plastic(Vec3::new(0.85, 0.85, 0.82), 0.85)
                });
                let r = 0.42 * b.y;
                let len = 1.6 * b.y;
                let f = along(Vec3::new(half.x, 0.5 * b.y, 0.0), Vec3::X);
                let mut l = Lathe::at(0.0, -0.5 * MM);
                l.to(0.45 * b.y, -0.5 * MM).hex(0.82 * b.y, 0.0, 0.25 * b.y).to(r, 0.25 * b.y).round(r, len, 0.3 * r).to(0.0, len);
                part.add(sil, &l.shape(segments(r)).transformed(f));
                part.hulls(bands_at(&l.shape(32), &[0.0, len], f));
            } else {
                let label = part.material(Material::plastic(Vec3::new(0.75, 0.75, 0.72), 0.5));
                let at = Affine3A::from_translation(Vec3::new(-0.2 * b.x, 0.5 * b.y, half.z)) * Affine3A::from_rotation_x(0.5 * PI);
                part.add(label, &quad(Vec2::new(0.35 * b.x, 0.5 * b.y), 0.05 * MM).transformed(at));
            }
        }
        EjectorStyle::Compact => compact(&mut part, e, rng, collet_m),
    }
    part
}

fn compact(part: &mut Part, e: &VacuumEjector, rng: &mut Rng, collet_m: Material) {
    let b = e.body();
    let half = 0.5 * b;
    let body = part.material(finish::molded(rng, e.color));
    let dark = part.material(finish::molded(rng, Vec3::splat(0.03)));
    let collet = part.material(collet_m);
    let body_h = e.compact_body();
    let center = Vec3::new(0.0, 0.5 * body_h, 0.0);
    let mut holes = Holes::default();
    for p in e.ports() {
        let (c, n) = p.point();
        if let PortKind::PushIn { tube, .. } = p.kind {
            PushIn::new(tube).add(part, &mut holes, collet, n, c - center, room(b, n), at(center));
        }
    }
    for (c, n, d) in e.mount_holes() {
        holes.through(-n, c - center, 0.5 * d, b.z);
    }
    holes.add_block(part, body, Vec3::new(half.x, 0.5 * body_h, half.z), 1.5 * MM, at(center));
    let cap = Vec3::new(0.09 * b.x, 0.42 * body_h, 0.44 * b.z);
    let cap_at = Affine3A::from_translation(Vec3::new(half.x + cap.x - 0.5 * MM, 0.5 * body_h, 0.0));
    part.add(dark, &crate::families::fluid::block::rounded_block(cap, 1.0 * MM, 2, &[]).transformed(cap_at));
    part.hull(crate::families::fluid::block::block_hull(cap, 1.0 * MM, cap_at));
    let slots = 6;
    for k in 0..slots {
        let y = 0.5 * body_h + (k as f32 - 0.5 * (slots - 1) as f32) * 1.4 * cap.y / slots as f32 * 1.2;
        let fin = Vec3::new(0.6 * MM, 0.35 * cap.y / slots as f32 * 1.4, 0.95 * cap.z);
        part.add(
            body,
            &crate::families::fluid::block::rounded_block(fin, 0.2 * MM, 1, &[]).transformed(at(Vec3::new(half.x + 2.0 * cap.x, y, 0.0))),
        );
    }
    let pilot = Vec3::new(0.11 * b.x, 0.5 * (b.y - body_h), 0.47 * b.z);
    let led_m = part.material(lens(rng, Vec3::new(0.9, 0.6, 0.02)));
    let color = *rng.choose(&[Vec3::new(0.7, 0.55, 0.02), Vec3::new(0.02, 0.12, 0.45), Vec3::splat(0.6)]);
    let over_m = part.material(finish::molded(rng, color));
    for k in 0..e.valves {
        let x = -half.x + pilot.x + 1.0 * MM + k as f32 * (2.0 * pilot.x + 1.0 * MM);
        let p_at = at(Vec3::new(x, body_h + pilot.y - 0.5 * MM, 0.0));
        part.add(dark, &crate::families::fluid::block::rounded_block(pilot, 1.5 * MM, 2, &[]).transformed(p_at));
        part.hull(crate::families::fluid::block::block_hull(pilot, 1.5 * MM, p_at));
        let top = body_h + 2.0 * pilot.y - 0.5 * MM;
        let mut o = Lathe::at(0.0, top - 1.0 * MM);
        o.to(2.0 * MM, top - 1.0 * MM).bevel(2.0 * MM, top + 1.0 * MM, 0.4 * MM).to(0.0, top + 1.0 * MM);
        part.add(over_m, &o.shape(24).transformed(at(Vec3::new(x - 0.3 * pilot.x, 0.0, 0.0))));
        let led = crate::families::fluid::block::rounded_block(Vec3::new(1.2 * MM, 0.8 * MM, 1.2 * MM), 0.5 * MM, 2, &[]);
        part.add(led_m, &led.transformed(at(Vec3::new(x + 0.45 * pilot.x, top, 0.0))));
    }
    let sw = Vec3::new(0.25 * b.x, 0.5 * (b.y - body_h), 0.48 * b.z);
    let sw_at = at(Vec3::new(0.18 * b.x, body_h + sw.y - 0.5 * MM, 0.0));
    part.add(dark, &crate::families::fluid::block::rounded_block(sw, 2.0 * MM, 3, &[]).transformed(sw_at));
    part.hull(crate::families::fluid::block::block_hull(sw, 2.0 * MM, sw_at));
    let tex = part.texture(display());
    let screen = part.material(Material::plastic(Vec3::ONE, 0.08).base_texture(tex).clearcoat(1.0, 0.02));
    let top = body_h + 2.0 * sw.y - 0.5 * MM;
    let screen_size = Vec2::new(1.1 * sw.x, (0.55 * 1.1 * sw.x).min(1.7 * sw.z));
    part.add(screen, &quad(screen_size, 0.05 * MM).transformed(at(Vec3::new(0.18 * b.x - 0.25 * sw.x, top, 0.0))));
    let key_m = part.material(finish::molded(rng, Vec3::splat(0.35)));
    for k in 0..2 {
        let key = crate::families::fluid::block::rounded_block(Vec3::new(2.2 * MM, 0.6 * MM, 2.2 * MM), 0.6 * MM, 2, &[]);
        part.add(key_m, &key.transformed(at(Vec3::new(0.18 * b.x + 0.45 * sw.x, top, (k as f32 - 0.5) * 0.9 * sw.z))));
    }
    let conn = along(Vec3::new(0.18 * b.x + sw.x, body_h + 0.9 * sw.y, 0.0), Vec3::new(1.0, 0.3, 0.0));
    let nickel = part.material(finish::nickel(rng));
    let mut c = Lathe::at(0.0, -MM);
    c.to(6.0 * MM, -MM).to(6.0 * MM, 3.0 * MM).to(5.4 * MM, 3.0 * MM);
    c.male(&Thread::metric(12.0, 1.0), 3.0 * MM, 10.0 * MM).to(3.5 * MM, 10.0 * MM).to(3.5 * MM, 6.0 * MM).to(0.0, 6.0 * MM);
    part.add(nickel, &c.shape(48).transformed(conn));
    part.hull(hull::transformed(&hull::cylinder(6.0 * MM, 0.0, 10.0 * MM), conn));
}

fn room(b: Vec3, n: Vec3) -> f32 {
    (b * n).abs().max_element()
}

pub fn vacuum_ejector(rng: &mut Rng) -> Part {
    VacuumEjector::sample(rng).build(rng)
}
