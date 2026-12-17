use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::packages::face;
use super::{LEAD_BELOW, OnBoard, enamel, epoxy, ferrite, ink, lead, package_body, wrapped};
use crate::cabling::path as route;
use crate::finish::{self, Grain};
use crate::mesh::{Corner, Shape, circle, cuboid, cylinder, grid, helical, plate_xz, prism, revolve, rounded, rounded_box, sweep, tube};
use crate::metric::{self, MM};
use crate::text::marking;
use crate::{Part, hull};

fn pin(x: f32, z: f32, d: f32, top: f32) -> Shape {
    cylinder(0.5 * d, -LEAD_BELOW, top, 0.15 * d, 12).transformed(Affine3A::from_translation(Vec3::new(x, 0.0, z)))
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ChipRow {
    pub code: &'static str,
    pub length: f32,
    pub width: f32,
    pub resistor: f32,
    pub capacitor: f32,
    pub band: f32,
}

const fn chip(code: &'static str, length: f32, width: f32, resistor: f32, capacitor: f32, band: f32) -> ChipRow {
    ChipRow { code, length, width, resistor, capacitor, band }
}

pub const CHIP_SIZES: [ChipRow; 9] = [
    chip("0201", 0.6, 0.3, 0.23, 0.3, 0.15),
    chip("0402", 1.0, 0.5, 0.35, 0.5, 0.25),
    chip("0603", 1.6, 0.8, 0.45, 0.8, 0.3),
    chip("0805", 2.0, 1.25, 0.5, 0.85, 0.4),
    chip("1206", 3.2, 1.6, 0.55, 1.15, 0.5),
    chip("1210", 3.2, 2.5, 0.55, 1.6, 0.5),
    chip("1812", 4.5, 3.2, 0.6, 1.6, 0.5),
    chip("2010", 5.0, 2.5, 0.6, 1.25, 0.6),
    chip("2512", 6.35, 3.2, 0.6, 1.6, 0.6),
];

const CERAMICS: [Vec3; 4] =
    [Vec3::new(0.42, 0.3, 0.17), Vec3::new(0.2, 0.13, 0.07), Vec3::new(0.32, 0.31, 0.29), Vec3::new(0.05, 0.05, 0.05)];

#[derive(Clone, Debug)]
pub struct ChipPassive {
    pub size: ChipRow,
    pub resistor: bool,
    pub thickness: f32,
    pub ceramic: Vec3,
    pub code: Option<String>,
}

impl ChipPassive {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = CHIP_SIZES[4 + rng.below(5)];
        if rng.chance(0.5) { Self::resistor_of(size, rng) } else { Self::capacitor_of(size, rng) }
    }

    pub fn resistor(code: &str, rng: &mut Rng) -> Self {
        Self::resistor_of(Self::row(code), rng)
    }

    pub fn capacitor(code: &str, rng: &mut Rng) -> Self {
        Self::capacitor_of(Self::row(code), rng)
    }

    fn row(code: &str) -> ChipRow {
        *CHIP_SIZES.iter().find(|r| r.code == code).unwrap_or_else(|| panic!("no chip size {code}"))
    }

    fn resistor_of(size: ChipRow, rng: &mut Rng) -> Self {
        let code = (size.length >= 1.6).then(|| {
            let digits = if rng.chance(0.5) { 3 } else { 4 };
            let mut s: String =
                (0..digits - 1).map(|i| char::from(b'0' + if i == 0 { 1 + rng.below(9) } else { rng.below(10) } as u8)).collect();
            s.push(char::from(b'0' + rng.below(6) as u8));
            s
        });
        Self { size, resistor: true, thickness: size.resistor * MM, ceramic: CERAMICS[0], code }
    }

    fn capacitor_of(size: ChipRow, rng: &mut Rng) -> Self {
        let t = size.capacitor * rng.range(&(0.8..1.15)).min(size.width / size.capacitor);
        Self { size, resistor: false, thickness: t * MM, ceramic: CERAMICS[rng.below(4)], code: None }
    }

    pub fn outline(&self) -> super::PackageOutline {
        let body = Vec2::new(self.size.length, self.size.width) * MM;
        super::PackageOutline { body, span: body, height: self.thickness, standoff: 0.0 }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let s = self.size;
        let (l, w, t, band) = (s.length * MM, s.width * MM, self.thickness, s.band * MM);
        let what = if self.resistor {
            format!("Chip resistor {}{}", s.code, self.code.as_ref().map(|c| format!(", marked {c}")).unwrap_or_default())
        } else if self.ceramic == CERAMICS[3] {
            format!("Ferrite bead {}", s.code)
        } else {
            format!("Ceramic capacitor {}, {} mm thick", s.code, metric::mm(t, 2))
        };
        let mut part = Part::new("chip_passive", what);
        let tin_m = part.material(finish::tin(rng));
        let ends_at = |s: f32| Affine3A::from_translation(Vec3::X * s * (0.5 * l - 0.5 * band));
        if self.resistor {
            let alumina = part.material(Material::plastic(Vec3::new(0.78, 0.77, 0.72), 0.55));
            let glaze = part.material(Material::plastic(Vec3::splat(0.02), 0.35));
            part.add(
                alumina,
                &cuboid(Vec3::new(-0.5 * l + 0.02 * MM, 0.03 * MM, -0.5 * w), Vec3::new(0.5 * l - 0.02 * MM, t - 0.04 * MM, 0.5 * w)),
            );
            part.add(
                glaze,
                &rounded_box(
                    Vec3::new(-0.5 * l + 0.6 * band, t - 0.06 * MM, -0.45 * w),
                    Vec3::new(0.5 * l - 0.6 * band, t, 0.45 * w),
                    0.02 * MM,
                ),
            );
            for side in [-1.0, 1.0] {
                part.add(
                    tin_m,
                    &rounded_box(
                        Vec3::new(-0.5 * band, 0.0, -0.5 * w - 0.01 * MM),
                        Vec3::new(0.5 * band, t - 0.02 * MM, 0.5 * w + 0.01 * MM),
                        0.03 * MM,
                    )
                    .transformed(ends_at(side)),
                );
            }
            if let Some(code) = &self.code {
                let ink_m = part.material(ink(Vec3::splat(0.75)));
                let th = (0.6 * w).min((l - 2.4 * band) / (code.len() as f32 * 6.0 / 7.0));
                part.add(ink_m, &marking(std::slice::from_ref(code), th, Affine3A::from_translation(Vec3::Y * t)));
                part.symmetry(Symmetry::none());
            } else {
                part.symmetry(Symmetry::cyclic(Vec3::Y, 2));
            }
        } else {
            let body = part.material(Material::plastic(self.ceramic, 0.5));
            let r = (0.1 * t).min(0.08 * MM);
            part.add(
                body,
                &rounded_box(
                    Vec3::new(-0.5 * l + 0.02 * MM, 0.01 * MM, -0.5 * w + 0.005 * MM),
                    Vec3::new(0.5 * l - 0.02 * MM, t - 0.01 * MM, 0.5 * w - 0.005 * MM),
                    r,
                ),
            );
            for side in [-1.0, 1.0] {
                part.add(
                    tin_m,
                    &rounded_box(Vec3::new(-0.5 * band, 0.0, -0.5 * w), Vec3::new(0.5 * band, t, 0.5 * w), 1.5 * r)
                        .transformed(ends_at(side)),
                );
            }
            part.symmetry(Symmetry::dihedral(Vec3::Y, 2, Vec3::X).transformed(Affine3A::from_translation(Vec3::Y * 0.5 * t)));
        }
        part.hull(hull::cuboid(Vec3::new(-0.5 * l, 0.0, -0.5 * w), Vec3::new(0.5 * l, t, 0.5 * w)));
        part
    }
}

impl OnBoard for ChipPassive {
    fn extent(&self) -> (Vec2, Vec2) {
        let h = 0.5 * Vec2::new(self.size.length, self.size.width) * MM;
        (-h, h)
    }
    fn height(&self) -> f32 {
        self.thickness
    }
    fn pads(&self) -> Vec<(Vec2, Vec2)> {
        let s = self.size;
        let land = Vec2::new(s.band + 0.3 * s.width, s.width * 1.1) * MM;
        [-1.0, 1.0].iter().map(|&k| (Vec2::new(k * 0.5 * (s.length - s.band) * MM, 0.0), land)).collect()
    }
}

pub fn chip_passive(rng: &mut Rng) -> Part {
    ChipPassive::sample(rng).build(rng)
}

const TANTALUM_CASES: [(&str, &str, f32, f32, f32, f32); 7] = [
    ("A", "3216-18", 3.2, 1.6, 1.6, 1.2),
    ("B", "3528-21", 3.5, 2.8, 1.9, 2.2),
    ("T", "3528-12", 3.5, 2.8, 1.2, 2.2),
    ("C", "6032-28", 6.0, 3.2, 2.5, 2.2),
    ("D", "7343-31", 7.3, 4.3, 2.8, 2.4),
    ("V", "7343-20", 7.3, 4.3, 1.9, 2.4),
    ("E", "7343-43", 7.3, 4.3, 4.0, 2.4),
];

#[derive(Clone, Debug)]
pub struct Tantalum {
    pub case: &'static str,
    pub polymer: bool,
    pub marking: Vec<String>,
}

impl Tantalum {
    pub const CASES: [&'static str; 7] = ["A", "B", "T", "C", "D", "V", "E"];

    pub fn sample(rng: &mut Rng) -> Self {
        Self::case(Self::CASES[rng.below(7)], rng)
    }

    pub fn case(case: &'static str, rng: &mut Rng) -> Self {
        let code = format!("{}{}{}", 1 + rng.below(6) * 2, rng.below(8), 4 + rng.below(4));
        let volts = *rng.choose(&["6V", "10V", "16V", "25V", "35V"]);
        Self { case, polymer: rng.chance(0.35), marking: vec![code, volts.into()] }
    }

    fn dims(&self) -> (f32, f32, f32, f32) {
        let c = TANTALUM_CASES.iter().find(|c| c.0 == self.case).unwrap_or(&TANTALUM_CASES[0]);
        (c.2 * MM, c.3 * MM, c.4 * MM, c.5 * MM)
    }

    pub fn outline(&self) -> super::PackageOutline {
        let (l, w, h, _) = self.dims();
        super::PackageOutline { body: Vec2::new(l - 0.24 * MM, w), span: Vec2::new(l, w), height: h, standoff: 0.12 * MM }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let row = TANTALUM_CASES.iter().find(|c| c.0 == self.case).unwrap_or(&TANTALUM_CASES[0]);
        let (l, w, h, tw) = self.dims();
        let mut part = Part::new(
            "tantalum_capacitor",
            format!(
                "{} capacitor case {} ({}), {} {}",
                if self.polymer { "Polymer" } else { "Tantalum" },
                row.0,
                row.1,
                self.marking[0],
                self.marking[1]
            ),
        );
        let color = if self.polymer { Vec3::splat(0.025) } else { Vec3::new(0.75, 0.4, 0.03) };
        let body_m = part.material(Material::plastic(color, rng.range(&(0.5..0.66))));
        let tin_m = part.material(finish::tin(rng));
        let c = 0.12 * MM;
        part.add(body_m, &package_body(Vec2::new(l - 2.0 * c, w), c, c + 0.2 * h, h, 0.06 * MM));
        let j = lead(
            &[
                Vec2::new(0.5 * l - 0.6 * MM, 0.45 * h),
                Vec2::new(0.5 * l - 0.5 * c, 0.45 * h),
                Vec2::new(0.5 * l - 0.5 * c, 0.5 * c),
                Vec2::new(0.5 * l - 1.1 * MM, 0.5 * c),
            ],
            tw,
            c,
            0.15 * MM,
        );
        for s in [-1.0f32, 1.0] {
            part.add(tin_m, &j.clone().transformed(Affine3A::from_rotation_y(s * FRAC_PI_2)));
        }
        let (band_c, text_c) =
            if self.polymer { (Vec3::splat(0.6), Vec3::splat(0.7)) } else { (Vec3::new(0.25, 0.1, 0.02), Vec3::new(0.12, 0.05, 0.01)) };
        let band_m = part.material(ink(band_c));
        let text_m = part.material(ink(text_c));
        let bw = 0.12 * l;
        let x = -0.5 * l + c + 0.06 * MM + 0.7 * bw;
        part.add(band_m, &cuboid(Vec3::new(x - 0.5 * bw, h - 0.01 * MM, -0.42 * w), Vec3::new(x + 0.5 * bw, h + 0.008 * MM, 0.42 * w)));
        let lines: Vec<String> = if w > 2.0 * MM { self.marking.clone() } else { vec![self.marking[0].clone()] };
        let th = (0.6 * w / (lines.len() as f32 * 1.3)).min(0.55 * l / (4.0 * 6.0 / 7.0));
        part.add(text_m, &marking(&lines, th, Affine3A::from_translation(Vec3::new(0.12 * l, h, 0.0))));
        part.hull(hull::cuboid(Vec3::new(-0.5 * l, 0.0, -0.5 * w), Vec3::new(0.5 * l, h, 0.5 * w)));
        part
    }
}

impl OnBoard for Tantalum {
    fn extent(&self) -> (Vec2, Vec2) {
        let (l, w, _, _) = self.dims();
        (-0.5 * Vec2::new(l, w), 0.5 * Vec2::new(l, w))
    }
    fn height(&self) -> f32 {
        self.dims().2
    }
    fn pads(&self) -> Vec<(Vec2, Vec2)> {
        let (l, _, _, tw) = self.dims();
        [-1.0, 1.0].iter().map(|&k| (Vec2::new(k * (0.5 * l - 0.4 * MM), 0.0), Vec2::new(1.6 * MM, tw + 0.2 * MM))).collect()
    }
}

pub fn tantalum_capacitor(rng: &mut Rng) -> Part {
    Tantalum::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ElectrolyticMount {
    Radial,
    SnapIn,
    Smd,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Vent {
    None,
    Cross,
    K,
    Y,
}

const RADIAL_SIZES: [(f32, f32, f32); 12] = [
    (5.0, 11.0, 2.0),
    (6.3, 11.0, 2.5),
    (8.0, 11.5, 3.5),
    (8.0, 15.0, 3.5),
    (10.0, 12.5, 5.0),
    (10.0, 16.0, 5.0),
    (10.0, 20.0, 5.0),
    (12.5, 20.0, 5.0),
    (12.5, 25.0, 5.0),
    (16.0, 25.0, 7.5),
    (16.0, 31.5, 7.5),
    (18.0, 35.5, 7.5),
];

const SLEEVES: [(Vec3, Vec3); 7] = [
    (Vec3::new(0.012, 0.012, 0.014), Vec3::new(0.55, 0.42, 0.12)),
    (Vec3::new(0.012, 0.012, 0.014), Vec3::new(0.6, 0.6, 0.58)),
    (Vec3::new(0.01, 0.03, 0.2), Vec3::new(0.6, 0.62, 0.65)),
    (Vec3::new(0.12, 0.05, 0.02), Vec3::new(0.012, 0.012, 0.012)),
    (Vec3::new(0.02, 0.12, 0.05), Vec3::new(0.6, 0.62, 0.6)),
    (Vec3::new(0.1, 0.02, 0.15), Vec3::new(0.6, 0.6, 0.62)),
    (Vec3::new(0.2, 0.21, 0.22), Vec3::new(0.7, 0.7, 0.7)),
];

#[derive(Clone, Debug)]
pub struct Electrolytic {
    pub mount: ElectrolyticMount,
    pub diameter: f32,
    pub length: f32,
    pub pitch: f32,
    pub sleeve: Vec3,
    pub stripe: Vec3,
    pub vent: Vent,
    pub marking: Vec<String>,
}

impl Electrolytic {
    pub fn sample(rng: &mut Rng) -> Self {
        match rng.below(10) {
            0..=5 => {
                let (d, l, _) = *rng.choose(&RADIAL_SIZES);
                Self::radial(d, l, rng)
            }
            6..=7 => Self::smd(*rng.choose(&[4.0, 5.0, 6.3, 6.3, 8.0, 10.0]), rng),
            _ => Self::snap_in(*rng.choose(&[22.0, 25.0, 30.0, 35.0]), rng),
        }
    }

    fn values(d: f32, rng: &mut Rng) -> Vec<String> {
        let uf = [10, 22, 47, 100, 220, 330, 470, 1000, 2200, 4700][((d / 4.0) as usize + rng.below(4)).min(9)];
        let v = *rng.choose(&["6.3V", "10V", "16V", "25V", "35V", "50V"]);
        vec![format!("{uf}UF"), v.into(), "105C".into()]
    }

    pub fn radial(diameter: f32, length: f32, rng: &mut Rng) -> Self {
        let pitch = RADIAL_SIZES.iter().find(|s| (s.0 - diameter).abs() < 0.2).map_or(0.4 * diameter, |s| s.2);
        let (sleeve, stripe) = SLEEVES[rng.below(SLEEVES.len())];
        let vent = if diameter >= 6.3 { *rng.choose(&[Vent::Cross, Vent::Cross, Vent::K, Vent::Y]) } else { Vent::None };
        Self {
            mount: ElectrolyticMount::Radial,
            diameter: diameter * MM,
            length: length * MM,
            pitch: pitch * MM,
            sleeve,
            stripe,
            vent,
            marking: Self::values(diameter, rng),
        }
    }

    pub fn snap_in(diameter: f32, rng: &mut Rng) -> Self {
        let length = *rng.choose(&[25.0, 30.0, 35.0, 40.0, 45.0, 50.0]);
        let (sleeve, stripe) = SLEEVES[rng.below(SLEEVES.len())];
        let mut marking = Self::values(diameter, rng);
        marking[1] = (*rng.choose(&["200V", "250V", "400V", "450V"])).into();
        Self {
            mount: ElectrolyticMount::SnapIn,
            diameter: diameter * MM,
            length: length * MM,
            pitch: 10.0 * MM,
            sleeve,
            stripe,
            vent: Vent::None,
            marking,
        }
    }

    pub fn smd(diameter: f32, rng: &mut Rng) -> Self {
        let length = match diameter as u32 {
            4 => 5.4,
            5 => 5.4,
            6 => *rng.choose(&[5.4, 7.7]),
            8 => *rng.choose(&[6.2, 10.2]),
            _ => 10.2,
        };
        let vent = if diameter >= 6.3 { Vent::Cross } else { Vent::None };
        let mut marking = Self::values(diameter, rng);
        marking.truncate(2);
        Self {
            mount: ElectrolyticMount::Smd,
            diameter: diameter * MM,
            length: length * MM,
            pitch: 0.0,
            sleeve: Vec3::ZERO,
            stripe: Vec3::ZERO,
            vent,
            marking,
        }
    }

    fn base(&self) -> f32 {
        self.diameter + 0.3 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (d, l) = (self.diameter, self.length);
        let r = 0.5 * d;
        let mount = match self.mount {
            ElectrolyticMount::Radial => "radial",
            ElectrolyticMount::SnapIn => "snap-in",
            ElectrolyticMount::Smd => "SMD",
        };
        let mut part = Part::new(
            "electrolytic_capacitor",
            format!(
                "Electrolytic capacitor {} {}, Ø{}×{} mm, {mount}",
                self.marking[0],
                self.marking[1],
                metric::mm(d, 2),
                metric::mm(l, 2)
            ),
        );
        let can_m = part.material(finish::aluminium(rng, Grain::U));
        let seg = 48;
        let top = l;
        if self.mount == ElectrolyticMount::Smd {
            let base_m = part.material(Material::plastic(Vec3::splat(0.03), 0.5));
            let tin_m = part.material(finish::tin(rng));
            let ink_m = part.material(ink(Vec3::splat(0.02)));
            let s = self.base();
            let bh = if d < 6.0 * MM { 0.5 * MM } else { 1.0 * MM };
            let ch = 0.2 * s;
            let outline = [
                Vec2::new(-0.5 * s, -0.5 * s),
                Vec2::new(0.5 * s - ch, -0.5 * s),
                Vec2::new(0.5 * s, -0.5 * s + ch),
                Vec2::new(0.5 * s, 0.5 * s - ch),
                Vec2::new(0.5 * s - ch, 0.5 * s),
                Vec2::new(-0.5 * s, 0.5 * s),
            ];
            part.add(base_m, &plate_xz(&outline, &[], 0.05 * MM, bh, 0.1 * MM));
            let profile = rounded(
                &[
                    Vec2::new(0.0, bh - 0.2 * MM),
                    Vec2::new(r, bh - 0.2 * MM),
                    Vec2::new(r, bh + 0.3 * MM),
                    Vec2::new(r - 0.25 * MM, bh + 0.6 * MM),
                    Vec2::new(r, bh + 0.9 * MM),
                    Vec2::new(r, top - 0.3 * MM),
                    Vec2::new(r - 0.35 * MM, top),
                    Vec2::new(0.0, top),
                ],
                &[
                    Corner::Sharp,
                    Corner::Sharp,
                    Corner::Fillet(0.2 * MM),
                    Corner::Fillet(0.3 * MM),
                    Corner::Fillet(0.2 * MM),
                    Corner::Fillet(0.3 * MM),
                    Corner::Fillet(0.3 * MM),
                ],
                false,
            );
            part.add(can_m, &revolve(&profile, seg));
            let half: Vec<Vec2> = (0..=16)
                .map(|k| Vec2::from_angle(FRAC_PI_2 + PI * k as f32 / 16.0) * (r - 0.45 * MM))
                .map(|p| Vec2::new(p.x, -p.y))
                .collect();
            let half: Vec<Vec2> = half.into_iter().map(|p| Vec2::new(p.x.min(-0.3 * r), p.y)).collect();
            part.add(ink_m, &plate_xz(&half, &[], top - 0.01 * MM, top + 0.008 * MM, 0.0));
            let th = (0.32 * r).min(0.8 * MM);
            part.add(ink_m, &marking(&self.marking, th, Affine3A::from_translation(Vec3::new(0.35 * r, top, 0.0))));
            let tw = (0.18 * d).clamp(0.6 * MM, 1.1 * MM);
            for s_ in [-1.0f32, 1.0] {
                part.add(
                    tin_m,
                    &cuboid(Vec3::new(0.15 * s, 0.0, -0.5 * tw), Vec3::new(0.5 * s + 0.35 * MM, 0.1 * MM, 0.5 * tw))
                        .transformed(Affine3A::from_scale(Vec3::new(s_, 1.0, 1.0))),
                );
            }
            part.hull(hull::cuboid(Vec3::new(-0.5 * s - 0.35 * MM, 0.0, -0.5 * s), Vec3::new(0.5 * s + 0.35 * MM, bh, 0.5 * s)));
            part.hull(crate::hull::cylinder(r, bh, top));
        } else {
            let sleeve_m = part.material(Material::plastic(self.sleeve, 0.3).clearcoat(0.7, 0.08));
            let stripe_m = part.material(Material::plastic(self.stripe, 0.35).clearcoat(0.7, 0.08));
            let seal_m = part.material(crate::finish::rubber(rng, Vec3::splat(0.04)));
            let tin_m = part.material(finish::tin(rng));
            let snap = self.mount == ElectrolyticMount::SnapIn;
            let bead = if snap { 4.0 * MM } else { (0.15 * l).clamp(1.2 * MM, 2.5 * MM) };
            let lift = if snap { 1.5 * MM } else { 0.3 * MM };
            let groove = if snap { 0.6 * MM } else { 0.3 * MM };
            let profile = rounded(
                &[
                    Vec2::new(r - 0.8 * MM, lift),
                    Vec2::new(r, lift),
                    Vec2::new(r, bead - 0.5 * MM),
                    Vec2::new(r - groove, bead),
                    Vec2::new(r, bead + 0.5 * MM),
                    Vec2::new(r, top - 0.35 * MM),
                    Vec2::new(r - 0.4 * MM, top),
                    Vec2::new(r - 0.7 * MM, top),
                ],
                &[
                    Corner::Sharp,
                    Corner::Fillet(0.3 * MM),
                    Corner::Fillet(0.25 * MM),
                    Corner::Fillet(0.2 * MM),
                    Corner::Fillet(0.25 * MM),
                    Corner::Fillet(0.3 * MM),
                    Corner::Fillet(0.15 * MM),
                ],
                false,
            );
            let sleeve_shape = revolve(&profile, seg);
            part.add(sleeve_m, &sleeve_shape);
            part.add(can_m, &cylinder(r - 0.5 * MM, top - 0.4 * MM, top - 0.05 * MM, 0.0, seg));
            part.add(seal_m, &cylinder(r - 0.7 * MM, lift - 0.3 * MM, lift + 0.4 * MM, 0.1 * MM, seg));
            let half = (0.13 * TAU).min(2.5 * MM / r);
            let center = -FRAC_PI_2;
            let side: Vec<Vec2> = profile
                .iter()
                .copied()
                .filter(|p| p.x >= r - groove - 0.01 * MM && p.y > lift + 0.4 * MM && p.y < top - 0.3 * MM)
                .collect();
            let rows: Vec<Vec<Vec3>> = side
                .iter()
                .rev()
                .map(|p| {
                    (0..=12)
                        .map(|k| {
                            let a = center - half + 2.0 * half * k as f32 / 12.0;
                            let rr = p.x + 0.012 * MM;
                            Vec3::new(rr * a.sin(), p.y, rr * a.cos())
                        })
                        .collect()
                })
                .collect();
            part.add(stripe_m, &grid(&rows, false));
            let mut minus = Shape::new();
            let dash = cuboid(Vec3::new(-0.55 * half * r, 0.0, -0.25 * MM), Vec3::new(0.55 * half * r, 0.02 * MM, 0.25 * MM));
            let mut y = bead + 2.0 * MM;
            while y < top - 1.5 * MM {
                minus.append_at(&dash, Affine3A::from_translation(Vec3::Z * -y));
                y += 3.0 * MM;
            }
            part.add(sleeve_m, &wrapped(minus, r + 0.012 * MM, 0.0, center));
            let lines = &self.marking;
            let th = (0.12 * d).min((top - bead - 2.0 * MM) / (lines.len() as f32 * 1.3)).min(1.6 * MM);
            let ink_m = part.material(ink(self.stripe));
            part.add(ink_m, &wrapped(marking(lines, th, Affine3A::IDENTITY), r + 0.012 * MM, 0.5 * (bead + top), 0.0));
            let groove_m = part.material(Material::metal(finish::f0::ALUMINIUM * 0.4, 0.5));
            let arms: &[f32] = match self.vent {
                Vent::None => &[],
                Vent::Cross => &[0.0, FRAC_PI_2, PI, 1.5 * PI],
                Vent::K => &[FRAC_PI_2, 1.5 * PI, 0.3, -0.3],
                Vent::Y => &[FRAC_PI_2, FRAC_PI_2 + TAU / 3.0, FRAC_PI_2 + 2.0 * TAU / 3.0],
            };
            let arm_len = 0.65 * (r - 0.5 * MM);
            for &a in arms {
                let k = if self.vent == Vent::K && a.abs() < 1.0 { 0.75 } else { 1.0 };
                let (x0, x1) = if self.vent == Vent::K && a.abs() < 1.0 { (0.0, k * arm_len) } else { (0.0, arm_len) };
                part.add(
                    groove_m,
                    &cuboid(Vec3::new(x0, top - 0.06 * MM, -0.08 * MM), Vec3::new(x1, top - 0.045 * MM, 0.08 * MM))
                        .transformed(Affine3A::from_rotation_y(a)),
                );
            }
            if snap {
                let (tw, tt) = (2.0 * MM, 0.8 * MM);
                for s in [-1.0f32, 1.0] {
                    let x = s * 0.5 * self.pitch;
                    let blade = [
                        Vec2::new(-0.5 * tw, -2.5 * MM),
                        Vec2::new(-0.2 * tw, -LEAD_BELOW - 0.6 * MM),
                        Vec2::new(0.2 * tw, -LEAD_BELOW - 0.6 * MM),
                        Vec2::new(0.6 * tw, -2.4 * MM),
                        Vec2::new(0.4 * tw, -1.8 * MM),
                        Vec2::new(0.5 * tw, lift),
                        Vec2::new(-0.5 * tw, lift),
                    ];
                    part.add(tin_m, &prism(&blade, &[], -0.5 * tt, 0.5 * tt, 0.0).transformed(Affine3A::from_translation(Vec3::X * x)));
                }
                let base_m = part.material(Material::plastic(Vec3::splat(0.03), 0.6));
                part.add(base_m, &cylinder(r - 0.2 * MM, 0.0, lift, 0.2 * MM, seg));
            } else {
                let ld = if d <= 6.3 * MM {
                    0.5 * MM
                } else if d < 16.0 * MM {
                    0.6 * MM
                } else {
                    0.8 * MM
                };
                for s in [-1.0f32, 1.0] {
                    part.add(tin_m, &pin(s * 0.5 * self.pitch, 0.0, ld, lift));
                }
            }
            part.hull(crate::hull::cylinder(r, 0.0, top));
            part.hull(hull::cuboid(
                Vec3::new(-0.5 * self.pitch - 1.0 * MM, -LEAD_BELOW, -0.5 * MM),
                Vec3::new(0.5 * self.pitch + 1.0 * MM, 0.0, 0.5 * MM),
            ));
        }
        part
    }
}

impl OnBoard for Electrolytic {
    fn extent(&self) -> (Vec2, Vec2) {
        let h = if self.mount == ElectrolyticMount::Smd {
            Vec2::new(0.5 * self.base() + 0.35 * MM, 0.5 * self.base())
        } else {
            Vec2::splat(0.5 * self.diameter)
        };
        (-h, h)
    }
    fn height(&self) -> f32 {
        self.length
    }
    fn holes(&self) -> Vec<(Vec2, f32)> {
        let d = match self.mount {
            ElectrolyticMount::Smd => return Vec::new(),
            ElectrolyticMount::SnapIn => 2.8 * MM,
            ElectrolyticMount::Radial => 1.0 * MM,
        };
        [-1.0, 1.0].iter().map(|&s| (Vec2::new(s * 0.5 * self.pitch, 0.0), d)).collect()
    }
    fn pads(&self) -> Vec<(Vec2, Vec2)> {
        if self.mount != ElectrolyticMount::Smd {
            return Vec::new();
        }
        let s = self.base();
        [-1.0, 1.0].iter().map(|&k| (Vec2::new(k * 0.4 * s, 0.0), Vec2::new(0.35 * s, 0.25 * s))).collect()
    }
}

pub fn electrolytic_capacitor(rng: &mut Rng) -> Part {
    Electrolytic::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FilmStyle {
    Box { length: f32, thickness: f32, height: f32 },
    Disc { diameter: f32, thickness: f32, lift: f32 },
}

const BOX_SIZES: [(f32, f32, [f32; 3], [f32; 3]); 6] = [
    (5.0, 7.2, [2.5, 3.5, 4.5], [6.5, 8.0, 9.5]),
    (7.5, 10.3, [3.0, 4.0, 5.0], [8.0, 9.0, 10.0]),
    (10.0, 13.0, [4.0, 5.0, 6.0], [9.0, 11.0, 12.0]),
    (15.0, 18.0, [5.0, 6.0, 8.5], [11.0, 12.5, 14.5]),
    (22.5, 26.5, [6.0, 8.5, 10.5], [15.0, 16.5, 18.5]),
    (27.5, 31.5, [9.0, 11.0, 13.0], [17.0, 20.0, 22.0]),
];

#[derive(Clone, Debug)]
pub struct FilmCapacitor {
    pub style: FilmStyle,
    pub pitch: f32,
    pub color: Vec3,
    pub marking: Vec<String>,
}

impl FilmCapacitor {
    pub fn sample(rng: &mut Rng) -> Self {
        if rng.chance(0.7) { Self::boxed(BOX_SIZES[rng.below(6)].0, rng) } else { Self::disc(rng) }
    }

    pub fn boxed(pitch: f32, rng: &mut Rng) -> Self {
        let row = BOX_SIZES.iter().find(|b| (b.0 - pitch).abs() < 0.1).unwrap_or(&BOX_SIZES[2]);
        let k = rng.below(3);
        let color = *rng.choose(&[
            Vec3::new(0.5, 0.02, 0.02),
            Vec3::new(0.75, 0.55, 0.03),
            Vec3::new(0.3, 0.31, 0.32),
            Vec3::new(0.02, 0.1, 0.4),
            Vec3::splat(0.02),
        ]);
        let uf = *rng.choose(&["0.1UF", "0.22UF", "0.47UF", "1UF", "2.2UF", "10NF", "47NF"]);
        let marking = if rng.chance(0.5) {
            vec!["MKP X2".into(), uf.into(), "275VAC".into()]
        } else {
            vec!["MKT".into(), uf.into(), format!("{}V", rng.choose(&[63, 100, 250, 400]))]
        };
        Self {
            style: FilmStyle::Box { length: row.1 * MM, thickness: row.2[k] * MM, height: row.3[(k + rng.below(2)).min(2)] * MM },
            pitch: row.0 * MM,
            color,
            marking,
        }
    }

    pub fn disc(rng: &mut Rng) -> Self {
        let d = *rng.choose(&[6.0, 8.0, 10.0, 12.0]);
        let color = *rng.choose(&[Vec3::new(0.02, 0.08, 0.35), Vec3::new(0.05, 0.25, 0.5), Vec3::new(0.45, 0.2, 0.04)]);
        let code = format!("{}{}{}", 1 + rng.below(9), rng.below(10), 1 + rng.below(3));
        Self {
            style: FilmStyle::Disc { diameter: d * MM, thickness: rng.range(&(3.0..5.0)) * MM, lift: rng.range(&(2.0..4.0)) * MM },
            pitch: if d > 9.0 { 7.5 * MM } else { 5.0 * MM },
            color,
            marking: vec![format!("{code}M"), "Y2 300V".into()],
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        match self.style {
            FilmStyle::Box { length, thickness, height } => {
                let mut part = Part::new(
                    "film_capacitor",
                    format!(
                        "Film capacitor {} {}, {}×{}×{} mm, pitch {} mm",
                        self.marking[0],
                        self.marking[1],
                        metric::mm(length, 2),
                        metric::mm(thickness, 2),
                        metric::mm(height, 2),
                        metric::mm(self.pitch, 2)
                    ),
                );
                let case_m = part.material(finish::textured(rng, self.color));
                let fill_m = part.material(Material::plastic(self.color * 0.8, 0.4));
                let tin_m = part.material(finish::tin(rng));
                let ink_m = part.material(ink(if self.color.max_element() > 0.5 { Vec3::splat(0.02) } else { Vec3::splat(0.75) }));
                let (l, t, h) = (length, thickness, height);
                let wall = 0.45 * MM;
                part.add(case_m, &rounded_box(Vec3::new(-0.5 * l, 0.0, -0.5 * t), Vec3::new(0.5 * l, h - 0.4 * MM, 0.5 * t), 0.4 * MM));
                let outer = crate::mesh::rounded_rect(Vec2::new(l, t), 0.4 * MM);
                let inner = crate::mesh::rounded_rect(Vec2::new(l - 2.0 * wall, t - 2.0 * wall), 0.1 * MM);
                part.add(case_m, &plate_xz(&outer, std::slice::from_ref(&inner), h - 0.6 * MM, h, 0.12 * MM));
                part.add(fill_m, &plate_xz(&inner, &[], h - 0.7 * MM, h - 0.3 * MM, 0.0));
                let th = (0.13 * h).min(0.85 * l / (8.0 * 6.0 / 7.0)).min(1.4 * MM);
                part.add(ink_m, &marking(&self.marking, th, face(-Vec3::Z, Vec3::Y, Vec3::new(0.0, 0.55 * h, -0.5 * t))));
                let ld = if self.pitch > 12.0 * MM { 0.8 * MM } else { 0.6 * MM };
                for s in [-1.0f32, 1.0] {
                    part.add(tin_m, &pin(s * 0.5 * self.pitch, 0.0, ld, 0.5 * MM));
                }
                part.hull(hull::cuboid(Vec3::new(-0.5 * l, 0.0, -0.5 * t), Vec3::new(0.5 * l, h, 0.5 * t)));
                part.hull(hull::cuboid(Vec3::new(-0.5 * self.pitch - ld, -LEAD_BELOW, -ld), Vec3::new(0.5 * self.pitch + ld, 0.0, ld)));
                part
            }
            FilmStyle::Disc { diameter, thickness, lift } => {
                let mut part = Part::new(
                    "film_capacitor",
                    format!("Ceramic disc capacitor {} {}, Ø{} mm", self.marking[0], self.marking[1], metric::mm(diameter, 2)),
                );
                let body_m = part.material(Material::plastic(self.color, rng.range(&(0.25..0.45))));
                let tin_m = part.material(finish::tin(rng));
                let ink_m = part.material(ink(Vec3::splat(0.72)));
                let r = 0.5 * diameter;
                let center = Vec3::new(0.0, lift + r, 0.0);
                let ht = 0.5 * thickness;
                let profile = rounded(
                    &[
                        Vec2::new(0.0, -0.8 * ht),
                        Vec2::new(r - ht, -0.8 * ht),
                        Vec2::new(r, -0.3 * ht),
                        Vec2::new(r, 0.3 * ht),
                        Vec2::new(r - ht, 0.8 * ht),
                        Vec2::new(0.0, 0.8 * ht),
                    ],
                    &[Corner::Sharp, Corner::Fillet(ht), Corner::Fillet(0.5 * ht), Corner::Fillet(0.5 * ht), Corner::Fillet(ht)],
                    false,
                );
                let to_face = Affine3A::from_translation(center) * Affine3A::from_rotation_x(FRAC_PI_2);
                part.add(body_m, &revolve(&profile, 40).transformed(to_face));
                let a = 0.3 * r;
                let drip = crate::mesh::sphere(1.0, 16);
                part.add(
                    body_m,
                    &drip.transformed(
                        Affine3A::from_translation(Vec3::new(0.0, lift + 0.5 * ht, 0.0))
                            * Affine3A::from_scale(Vec3::new(a + 0.6 * ht, 0.9 * ht, 0.9 * ht)),
                    ),
                );
                let th = (0.2 * r).min(1.0 * MM);
                part.add(ink_m, &marking(&self.marking, th, face(-Vec3::Z, Vec3::Y, center - Vec3::Z * 0.8 * ht)));
                let ld = 0.6 * MM;
                for s in [-1.0f32, 1.0] {
                    let x1 = s * 0.5 * self.pitch;
                    let path = [
                        Vec3::new(s * a, center.y - 0.2 * r, 0.0),
                        Vec3::new(s * a, lift - 0.3 * MM, 0.0),
                        Vec3::new(x1, lift - 1.5 * MM, 0.0),
                        Vec3::new(x1, -LEAD_BELOW, 0.0),
                    ];
                    part.add(tin_m, &route::round(&path, 0.5 * ld));
                }
                part.hull(crate::hull::cylinder(r, -0.8 * ht, 0.8 * ht).iter().map(|&p| to_face.transform_point3(p)).collect());
                part.hull(hull::cuboid(Vec3::new(-0.5 * self.pitch - ld, -LEAD_BELOW, -ld), Vec3::new(0.5 * self.pitch + ld, lift, ld)));
                part
            }
        }
    }
}

impl OnBoard for FilmCapacitor {
    fn extent(&self) -> (Vec2, Vec2) {
        let h = match self.style {
            FilmStyle::Box { length, thickness, .. } => Vec2::new(length, thickness),
            FilmStyle::Disc { diameter, thickness, .. } => Vec2::new(diameter.max(self.pitch + 1.0 * MM), thickness),
        } * 0.5;
        (-h, h)
    }
    fn height(&self) -> f32 {
        match self.style {
            FilmStyle::Box { height, .. } => height,
            FilmStyle::Disc { diameter, lift, .. } => lift + diameter,
        }
    }
    fn holes(&self) -> Vec<(Vec2, f32)> {
        [-1.0, 1.0].iter().map(|&s| (Vec2::new(s * 0.5 * self.pitch, 0.0), 1.0 * MM)).collect()
    }
}

pub fn film_capacitor(rng: &mut Rng) -> Part {
    FilmCapacitor::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum InductorStyle {
    Shielded,
    SemiShielded,
    Molded,
    Drum,
    Toroid,
    CommonMode,
}

#[derive(Clone, Debug)]
pub struct Inductor {
    pub style: InductorStyle,
    pub size: Vec3,
    pub turns: u32,
    pub coating: Vec3,
    pub code: String,
}

impl Inductor {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = *rng.choose(&[
            InductorStyle::Shielded,
            InductorStyle::Shielded,
            InductorStyle::SemiShielded,
            InductorStyle::Molded,
            InductorStyle::Drum,
            InductorStyle::Toroid,
            InductorStyle::CommonMode,
        ]);
        Self::new(style, rng)
    }

    pub fn new(style: InductorStyle, rng: &mut Rng) -> Self {
        let size = match style {
            InductorStyle::Shielded => *rng.choose(&[
                Vec3::new(4.0, 1.8, 4.0),
                Vec3::new(6.0, 3.0, 6.0),
                Vec3::new(7.3, 4.5, 7.3),
                Vec3::new(10.0, 4.5, 10.0),
                Vec3::new(12.0, 6.0, 12.0),
                Vec3::new(12.0, 8.0, 12.0),
            ]),
            InductorStyle::SemiShielded => *rng.choose(&[Vec3::new(4.5, 3.2, 4.0), Vec3::new(5.8, 4.5, 5.2), Vec3::new(7.8, 5.0, 7.0)]),
            InductorStyle::Molded => *rng.choose(&[
                Vec3::new(4.3, 2.1, 4.3),
                Vec3::new(5.5, 3.0, 5.3),
                Vec3::new(7.0, 3.0, 6.6),
                Vec3::new(11.5, 4.0, 10.0),
                Vec3::new(13.5, 6.2, 12.6),
            ]),
            InductorStyle::Drum => {
                let d = *rng.choose(&[6.0, 8.0, 10.0, 12.0, 16.0]);
                Vec3::new(d, d * rng.range(&(0.8..1.4)), d)
            }
            InductorStyle::Toroid => {
                let d = *rng.choose(&[12.7, 17.5, 23.0, 27.0, 33.0]);
                Vec3::new(d, 0.4 * d, d)
            }
            InductorStyle::CommonMode => {
                let d = *rng.choose(&[10.0, 14.0, 18.0, 22.0]);
                Vec3::new(d + 2.0, d + 3.0, 0.5 * d + 2.0)
            }
        } * MM;
        let coating = *rng.choose(&[
            Vec3::new(0.75, 0.6, 0.05),
            Vec3::new(0.03, 0.18, 0.06),
            Vec3::new(0.25, 0.26, 0.28),
            Vec3::new(0.02, 0.06, 0.3),
        ]);
        let code =
            format!("{}{}{}", 1 + rng.below(9), if rng.chance(0.3) { 'R' } else { char::from(b'0' + rng.below(10) as u8) }, rng.below(4));
        Self { style, size, turns: rng.count(&(12..36)), coating, code }
    }

    fn ring(&self) -> (f32, f32, f32) {
        match self.style {
            InductorStyle::CommonMode => {
                let d = self.size.x - 2.0 * MM;
                (0.3 * d, 0.5 * d, 0.5 * (self.size.z - 2.0 * MM))
            }
            _ => (0.28 * self.size.x, 0.5 * self.size.x - 1.0 * MM, self.size.y - 1.8 * MM),
        }
    }

    fn wire(&self) -> f32 {
        ((self.ring().0 * TAU / self.turns as f32) * 0.8).clamp(0.3 * MM, 1.2 * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let s = self.size;
        let what = match self.style {
            InductorStyle::Shielded => "Shielded power inductor",
            InductorStyle::SemiShielded => "Semi-shielded power inductor",
            InductorStyle::Molded => "Molded power inductor",
            InductorStyle::Drum => "Radial drum core inductor",
            InductorStyle::Toroid => "Toroidal inductor",
            InductorStyle::CommonMode => "Common-mode choke",
        };
        let mut part = Part::new(
            "inductor",
            format!("{what} {}×{}×{} mm, code {}", metric::mm(s.x, 2), metric::mm(s.z, 2), metric::mm(s.y, 2), self.code),
        );
        let tin_m = part.material(finish::tin(rng));
        let ink_m = part.material(ink(Vec3::splat(0.72)));
        let wire_m = part.material(enamel(rng));
        let code = std::slice::from_ref(&self.code);
        match self.style {
            InductorStyle::Shielded | InductorStyle::Molded => {
                let molded_style = self.style == InductorStyle::Molded;
                let core_m = part.material(if molded_style { Material::plastic(Vec3::splat(0.07), 0.7) } else { ferrite(rng) });
                let r = if molded_style { 0.2 * MM } else { 0.12 * s.x };
                let lift = 0.1 * MM;
                if molded_style {
                    part.add(core_m, &rounded_box(Vec3::new(-0.5 * s.x, lift, -0.5 * s.z), Vec3::new(0.5 * s.x, s.y, 0.5 * s.z), r));
                } else {
                    let c = 0.18 * s.x;
                    let h = 0.5 * Vec2::new(s.x, s.z);
                    let outline = [
                        Vec2::new(-h.x + c, -h.y),
                        Vec2::new(h.x - c, -h.y),
                        Vec2::new(h.x, -h.y + c),
                        Vec2::new(h.x, h.y - c),
                        Vec2::new(h.x - c, h.y),
                        Vec2::new(-h.x + c, h.y),
                        Vec2::new(-h.x, h.y - c),
                        Vec2::new(-h.x, -h.y + c),
                    ];
                    let rr = 0.38 * s.x;
                    part.add(core_m, &plate_xz(&outline, &[circle(rr + 0.3 * MM, 40)], lift, s.y, 0.12 * MM));
                    part.add(core_m, &cylinder(rr, lift, s.y, 0.1 * MM, 40));
                    let gap_m = part.material(Material::plastic(Vec3::splat(0.015), 0.35));
                    part.add(gap_m, &tube(rr - 0.05 * MM, rr + 0.35 * MM, s.y - 0.3 * MM, s.y - 0.08 * MM, 0.0, 40));
                }
                let th = (0.3 * s.x).min(1.4 * MM);
                part.add(ink_m, &marking(code, th, Affine3A::from_translation(Vec3::Y * s.y)));
                for k in [-1.0f32, 1.0] {
                    let tw = 0.4 * s.z;
                    part.add(
                        tin_m,
                        &cuboid(Vec3::new(0.5 * s.x - 0.9 * MM, 0.0, -0.5 * tw), Vec3::new(0.5 * s.x + 0.06 * MM, 0.12 * MM, 0.5 * tw))
                            .transformed(Affine3A::from_scale(Vec3::new(k, 1.0, 1.0))),
                    );
                    part.add(
                        tin_m,
                        &cuboid(
                            Vec3::new(0.5 * s.x - 0.01 * MM, 0.0, -0.5 * tw),
                            Vec3::new(0.5 * s.x + 0.06 * MM, (0.3 * s.y).min(1.2 * MM), 0.5 * tw),
                        )
                        .transformed(Affine3A::from_scale(Vec3::new(k, 1.0, 1.0))),
                    );
                }
                part.hull(hull::cuboid(
                    Vec3::new(-0.5 * s.x - 0.06 * MM, 0.0, -0.5 * s.z),
                    Vec3::new(0.5 * s.x + 0.06 * MM, s.y, 0.5 * s.z),
                ));
            }
            InductorStyle::SemiShielded | InductorStyle::Drum => {
                let core_m = part.material(ferrite(rng));
                let drum = self.style == InductorStyle::Drum;
                let (flange, lift) = if drum { (0.12 * s.y, 0.3 * MM) } else { (0.18 * s.y, 0.0) };
                let r_core = 0.22 * s.x;
                let r_wind = 0.45 * s.x.min(s.z) - 0.1 * MM;
                if drum {
                    part.add(core_m, &cylinder(0.5 * s.x, lift, lift + flange, 0.2 * MM, 48));
                    part.add(core_m, &cylinder(0.5 * s.x, s.y - flange, s.y, 0.3 * MM, 48));
                } else {
                    part.add(
                        core_m,
                        &rounded_box(Vec3::new(-0.5 * s.x, 0.05 * MM, -0.5 * s.z), Vec3::new(0.5 * s.x, flange, 0.5 * s.z), 0.15 * MM),
                    );
                    let top = crate::mesh::rounded_rect(Vec2::new(s.x, s.z) - Vec2::splat(0.1 * MM), 0.3 * s.z);
                    part.add(core_m, &plate_xz(&top, &[], s.y - flange, s.y, 0.12 * MM));
                }
                part.add(core_m, &cylinder(r_core, lift + flange - 0.1 * MM, s.y - flange + 0.1 * MM, 0.0, 32));
                let wd = (0.08 * s.x).clamp(0.25 * MM, 0.9 * MM);
                let (y0, y1) = (lift + flange + 0.02 * MM, s.y - flange - 0.02 * MM);
                let wr = r_wind - 0.5 * wd;
                let windings =
                    helical(wd, y0, y1, 6, 48, false, |phase, _| wr + 0.5 * wd * (1.0 - (2.0 * phase - 1.0).powi(2)).max(0.0).sqrt());
                part.add(wire_m, &windings);
                part.add(wire_m, &revolve(&[Vec2::new(0.0, y0), Vec2::new(wr, y0)], 48).flipped());
                part.add(wire_m, &revolve(&[Vec2::new(wr, y1), Vec2::new(0.0, y1)], 48).flipped());
                if drum {
                    let pitch = (0.5 * s.x).clamp(2.5 * MM, 7.5 * MM);
                    for k in [-1.0f32, 1.0] {
                        part.add(tin_m, &pin(k * 0.5 * pitch, 0.0, 0.6 * MM, lift + 0.2 * MM));
                    }
                    part.hull(crate::hull::cylinder(0.5 * s.x, 0.0, s.y));
                    part.hull(hull::cuboid(
                        Vec3::new(-0.5 * pitch - 0.5 * MM, -LEAD_BELOW, -0.5 * MM),
                        Vec3::new(0.5 * pitch + 0.5 * MM, 0.0, 0.5 * MM),
                    ));
                } else {
                    for k in [-1.0f32, 1.0] {
                        part.add(
                            tin_m,
                            &cuboid(
                                Vec3::new(0.5 * s.x - 1.0 * MM, 0.0, -0.3 * s.z),
                                Vec3::new(0.5 * s.x + 0.05 * MM, 0.1 * MM, 0.3 * s.z),
                            )
                            .transformed(Affine3A::from_scale(Vec3::new(k, 1.0, 1.0))),
                        );
                    }
                    let th = (0.25 * s.x).min(1.0 * MM);
                    part.add(ink_m, &marking(code, th, Affine3A::from_translation(Vec3::Y * s.y)));
                    part.hull(hull::cuboid(
                        Vec3::new(-0.5 * s.x - 0.05 * MM, 0.0, -0.5 * s.z),
                        Vec3::new(0.5 * s.x + 0.05 * MM, s.y, 0.5 * s.z),
                    ));
                }
            }
            InductorStyle::Toroid | InductorStyle::CommonMode => {
                let core_m = part.material(Material::plastic(self.coating, rng.range(&(0.35..0.6))));
                let base_m = part.material(Material::plastic(Vec3::splat(0.03), 0.5));
                let (ri, ro, h) = self.ring();
                let wd = self.wire();
                let cm = self.style == InductorStyle::CommonMode;
                let section = rounded(
                    &[Vec2::new(ri, -0.5 * h), Vec2::new(ro, -0.5 * h), Vec2::new(ro, 0.5 * h), Vec2::new(ri, 0.5 * h)],
                    &[Corner::Fillet(0.15 * h); 4],
                    true,
                );
                let core = crate::mesh::revolve_closed(&section, 64);
                let mut wind = Shape::new();
                let arcs: Vec<(f32, f32)> =
                    if cm { vec![(0.12 * PI, 0.88 * PI), (1.12 * PI, 1.88 * PI)] } else { vec![(0.15 * PI, 1.85 * PI)] };
                let (a, b) = (0.5 * (ro - ri) + 0.5 * wd, 0.5 * h + 0.5 * wd);
                let mid = 0.5 * (ro + ri);
                let mut ends = Vec::new();
                for &(t0, t1) in &arcs {
                    let n = if cm { self.turns / 2 + 4 } else { self.turns };
                    let steps = n * 20;
                    let path: Vec<Vec3> = (0..=steps)
                        .map(|k| {
                            let t = k as f32 / steps as f32;
                            let theta = t0 + (t1 - t0) * t;
                            let phi = TAU * n as f32 * t;
                            let (c, sn) = (phi.cos(), phi.sin());
                            let p = Vec2::new(a * c.signum() * c.abs().powf(0.5), b * sn.signum() * sn.abs().powf(0.5));
                            let rr = mid + p.x;
                            Vec3::new(rr * theta.cos(), p.y, -rr * theta.sin())
                        })
                        .collect();
                    ends.push((path[0], path[path.len() - 1]));
                    wind.append(&sweep(&path, &circle(0.5 * wd, 6), false, true, Vec3::Z));
                }
                let (place, lift) = if cm {
                    (Affine3A::from_translation(Vec3::new(0.0, 2.0 * MM + ro, 0.0)) * Affine3A::from_rotation_x(FRAC_PI_2), 2.0 * MM)
                } else {
                    (Affine3A::from_translation(Vec3::Y * (1.0 * MM + 0.5 * h + wd)), 1.0 * MM)
                };
                part.add(core_m, &core.transformed(place));
                part.add(wire_m, &wind.transformed(place));
                let pins: Vec<Vec2> = if cm {
                    let (px, pz) = (0.5 * s.x - 1.5 * MM, 0.5 * s.z - 1.2 * MM);
                    vec![Vec2::new(-px, -pz), Vec2::new(px, -pz), Vec2::new(-px, pz), Vec2::new(px, pz)]
                } else {
                    vec![Vec2::new(-0.35 * s.x, 0.0), Vec2::new(0.35 * s.x, 0.0)]
                };
                if cm {
                    part.add(
                        base_m,
                        &rounded_box(Vec3::new(-0.5 * s.x, 0.0, -0.5 * s.z), Vec3::new(0.5 * s.x, lift + 0.5 * MM, 0.5 * s.z), 0.4 * MM),
                    );
                } else {
                    part.add(base_m, &cylinder(0.5 * s.x, 0.0, lift, 0.2 * MM, 48));
                }
                let mut i = 0;
                for (e0, e1) in &ends {
                    for e in [e0, e1] {
                        let p = place.transform_point3(*e);
                        let target = pins[i % pins.len()];
                        let path = [
                            p,
                            Vec3::new(target.x, (lift + 0.6 * MM).max(p.y - 1.0 * MM).min(p.y), target.y),
                            Vec3::new(target.x, -LEAD_BELOW, target.y),
                        ];
                        part.add(tin_m, &route::round(&path, 0.5 * wd.min(0.8 * MM)));
                        i += 1;
                    }
                }
                let top = if cm { lift + 2.0 * ro } else { lift + h + 2.0 * wd };
                part.hull(hull::cuboid(Vec3::new(-0.5 * s.x, 0.0, -0.5 * s.z), Vec3::new(0.5 * s.x, top, 0.5 * s.z)));
                part.hull(hull::cuboid(Vec3::new(-0.5 * s.x, -LEAD_BELOW, -0.5 * s.z), Vec3::new(0.5 * s.x, 0.0, 0.5 * s.z)));
            }
        }
        part
    }
}

impl OnBoard for Inductor {
    fn extent(&self) -> (Vec2, Vec2) {
        let h = 0.5 * Vec2::new(self.size.x, self.size.z) + Vec2::new(0.06 * MM, 0.0);
        (-h, h)
    }
    fn height(&self) -> f32 {
        match self.style {
            InductorStyle::Toroid => 1.0 * MM + self.ring().2 + 2.0 * self.wire(),
            InductorStyle::CommonMode => 2.0 * MM + 2.0 * self.ring().1 + self.wire(),
            _ => self.size.y,
        }
    }
    fn holes(&self) -> Vec<(Vec2, f32)> {
        let s = self.size;
        match self.style {
            InductorStyle::Drum => {
                let pitch = (0.5 * s.x).clamp(2.5 * MM, 7.5 * MM);
                [-1.0, 1.0].iter().map(|&k| (Vec2::new(k * 0.5 * pitch, 0.0), 1.0 * MM)).collect()
            }
            InductorStyle::Toroid => [-1.0, 1.0].iter().map(|&k| (Vec2::new(k * 0.35 * s.x, 0.0), 1.3 * MM)).collect(),
            InductorStyle::CommonMode => {
                let (px, pz) = (0.5 * s.x - 1.5 * MM, 0.5 * s.z - 1.2 * MM);
                [(-px, -pz), (px, -pz), (-px, pz), (px, pz)].iter().map(|&(x, z)| (Vec2::new(x, z), 1.3 * MM)).collect()
            }
            _ => Vec::new(),
        }
    }
    fn pads(&self) -> Vec<(Vec2, Vec2)> {
        if !self.holes().is_empty() {
            return Vec::new();
        }
        let s = self.size;
        [-1.0, 1.0].iter().map(|&k| (Vec2::new(k * (0.5 * s.x - 0.4 * MM), 0.0), Vec2::new(1.6 * MM, 0.5 * s.z))).collect()
    }
}

pub fn inductor(rng: &mut Rng) -> Part {
    Inductor::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CrystalStyle {
    Hc49U,
    Hc49S,
    Hc49Smd,
    Ceramic(f32, f32),
    Watch(f32, f32),
    Oscillator { full: bool },
}

#[derive(Clone, Debug)]
pub struct Crystal {
    pub style: CrystalStyle,
    pub frequency: String,
}

impl Crystal {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = *rng.choose(&[
            CrystalStyle::Hc49U,
            CrystalStyle::Hc49S,
            CrystalStyle::Hc49S,
            CrystalStyle::Hc49Smd,
            CrystalStyle::Ceramic(3.2, 2.5),
            CrystalStyle::Ceramic(5.0, 3.2),
            CrystalStyle::Ceramic(7.0, 5.0),
            CrystalStyle::Watch(3.0, 8.0),
            CrystalStyle::Oscillator { full: true },
            CrystalStyle::Oscillator { full: false },
        ]);
        Self::new(style, rng)
    }

    pub fn new(style: CrystalStyle, rng: &mut Rng) -> Self {
        let frequency = match style {
            CrystalStyle::Watch(..) => "32.768K".to_string(),
            _ => (*rng.choose(&["8.000", "12.000", "16.000", "20.000", "25.000", "4.9152", "11.0592", "14.7456", "24.000"])).to_string(),
        };
        Self { style, frequency }
    }

    fn dims(&self) -> Vec3 {
        (match self.style {
            CrystalStyle::Hc49U => Vec3::new(11.05, 13.46, 4.65),
            CrystalStyle::Hc49S => Vec3::new(11.05, 3.5, 4.65),
            CrystalStyle::Hc49Smd => Vec3::new(12.7, 4.3, 4.8),
            CrystalStyle::Ceramic(l, w) => Vec3::new(
                l,
                if l > 6.0 {
                    1.3
                } else if l > 4.0 {
                    1.1
                } else {
                    0.8
                },
                w,
            ),
            CrystalStyle::Watch(d, l) => Vec3::new(l + 2.0, d, d),
            CrystalStyle::Oscillator { full } => Vec3::new(if full { 20.2 } else { 13.2 }, 5.6, 12.8),
        }) * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let name = match self.style {
            CrystalStyle::Hc49U => "Crystal HC-49/U".to_string(),
            CrystalStyle::Hc49S => "Crystal HC-49/S".to_string(),
            CrystalStyle::Hc49Smd => "Crystal HC-49 SMD".to_string(),
            CrystalStyle::Ceramic(l, w) => format!("Crystal SMD {l}×{w} mm"),
            CrystalStyle::Watch(d, l) => format!("Watch crystal Ø{d}×{l} mm"),
            CrystalStyle::Oscillator { full } => format!("Clock oscillator, {} DIP can", if full { "full-size" } else { "half-size" }),
        };
        let mut part = Part::new("crystal", format!("{name}, {} MHz", self.frequency));
        let can_m = part.material(finish::nickel(rng));
        let tin_m = part.material(finish::tin(rng));
        let mark_m = part.material(Material::metal(finish::f0::NICKEL * 0.35, 0.6));
        let d = self.dims();
        let lines = vec![self.frequency.clone()];
        match self.style {
            CrystalStyle::Hc49U | CrystalStyle::Hc49S | CrystalStyle::Hc49Smd => {
                let smd = self.style == CrystalStyle::Hc49Smd;
                let (l, w) = (11.05 * MM, 4.65 * MM);
                let can_h = if self.style == CrystalStyle::Hc49U { 13.46 * MM } else { 3.5 * MM };
                let racetrack = crate::mesh::rounded_rect(Vec2::new(l, w), 0.499 * w);
                let lift = if smd { 0.8 * MM } else { 0.0 };
                if smd {
                    let base_m = part.material(Material::plastic(Vec3::splat(0.025), 0.5));
                    part.add(
                        base_m,
                        &rounded_box(
                            Vec3::new(-0.5 * d.x, 0.1 * MM, -0.5 * d.z),
                            Vec3::new(0.5 * d.x, lift + 0.05 * MM, 0.5 * d.z),
                            0.2 * MM,
                        ),
                    );
                    for k in [-1.0f32, 1.0] {
                        part.add(
                            tin_m,
                            &cuboid(Vec3::new(0.5 * d.x - 2.2 * MM, 0.0, -0.6 * MM), Vec3::new(0.5 * d.x + 0.2 * MM, 0.12 * MM, 0.6 * MM))
                                .transformed(Affine3A::from_scale(Vec3::new(k, 1.0, 1.0))),
                        );
                        part.add(
                            tin_m,
                            &cuboid(Vec3::new(0.5 * d.x + 0.05 * MM, 0.0, -0.6 * MM), Vec3::new(0.5 * d.x + 0.2 * MM, lift, 0.6 * MM))
                                .transformed(Affine3A::from_scale(Vec3::new(k, 1.0, 1.0))),
                        );
                    }
                    part.hull(hull::cuboid(
                        Vec3::new(-0.5 * d.x - 0.2 * MM, 0.0, -0.5 * d.z),
                        Vec3::new(0.5 * d.x + 0.2 * MM, lift, 0.5 * d.z),
                    ));
                }
                let flange = crate::mesh::rounded_rect(Vec2::new(l + 0.5 * MM, w + 0.4 * MM), 0.499 * (w + 0.4 * MM));
                part.add(can_m, &plate_xz(&flange, &[], lift + 0.15 * MM, lift + 0.6 * MM, 0.1 * MM));
                part.add(can_m, &plate_xz(&racetrack, &[], lift + 0.6 * MM, lift + can_h, 0.4 * MM));
                let th = (0.2 * can_h).clamp(0.6 * MM, 1.6 * MM);
                part.add(mark_m, &marking(&lines, th, face(-Vec3::Z, Vec3::Y, Vec3::new(0.0, lift + 0.55 * can_h + 0.3 * MM, -0.5 * w))));
                part.hull(hull::cuboid(
                    Vec3::new(-0.5 * l - 0.25 * MM, lift + 0.15 * MM, -0.5 * w - 0.2 * MM),
                    Vec3::new(0.5 * l + 0.25 * MM, lift + can_h, 0.5 * w + 0.2 * MM),
                ));
                if !smd {
                    for k in [-1.0f32, 1.0] {
                        part.add(tin_m, &pin(k * 2.44 * MM, 0.0, 0.43 * MM, 0.3 * MM));
                    }
                    part.hull(hull::cuboid(Vec3::new(-2.8 * MM, -LEAD_BELOW, -0.3 * MM), Vec3::new(2.8 * MM, 0.15 * MM, 0.3 * MM)));
                }
            }
            CrystalStyle::Ceramic(..) => {
                let ceramic_m = part.material(Material::plastic(Vec3::new(0.62, 0.57, 0.48), 0.6));
                let (l, h, w) = (d.x, d.y, d.z);
                part.add(ceramic_m, &cuboid(Vec3::new(-0.5 * l, 0.03 * MM, -0.5 * w), Vec3::new(0.5 * l, h - 0.12 * MM, 0.5 * w)));
                part.add(
                    can_m,
                    &rounded_box(
                        Vec3::new(-0.5 * l + 0.15 * MM, h - 0.14 * MM, -0.5 * w + 0.15 * MM),
                        Vec3::new(0.5 * l - 0.15 * MM, h, 0.5 * w - 0.15 * MM),
                        0.05 * MM,
                    ),
                );
                let gold_m = part.material(crate::finish::gold());
                for (sx, sz) in [(1.0f32, 1.0f32), (-1.0, 1.0), (1.0, -1.0), (-1.0, -1.0)] {
                    let pad = Vec2::new(0.3 * l, 0.35 * w);
                    let c = Vec3::new(sx * (0.5 * l - 0.5 * pad.x), 0.0, sz * (0.5 * w - 0.5 * pad.y));
                    part.add(
                        gold_m,
                        &cuboid(c - Vec3::new(0.5 * pad.x, 0.0, 0.5 * pad.y), c + Vec3::new(0.5 * pad.x, 0.04 * MM, 0.5 * pad.y)),
                    );
                }
                let chars = lines[0].chars().count().max(1) as f32;
                let th = (0.25 * w).min(0.7 * MM).min(0.8 * (l - 0.5 * MM) / (chars * 6.0 / 7.0));
                part.add(mark_m, &marking(&lines, th, Affine3A::from_translation(Vec3::Y * h)));
                part.hull(hull::cuboid(Vec3::new(-0.5 * l, 0.0, -0.5 * w), Vec3::new(0.5 * l, h, 0.5 * w)));
            }
            CrystalStyle::Watch(dia, len) => {
                let (r, l) = (0.5 * dia * MM, len * MM);
                let x0 = -0.5 * d.x;
                let can = cylinder(r, 0.0, l, 0.3 * r, 32);
                let along = Affine3A::from_translation(Vec3::new(x0, r, 0.0)) * Affine3A::from_rotation_z(-FRAC_PI_2);
                part.add(can_m, &can.transformed(along));
                let seal_m = part.material(Material::plastic(Vec3::splat(0.03), 0.5));
                part.add(seal_m, &cylinder(0.85 * r, -0.5 * MM, 0.0, 0.0, 24).transformed(along * Affine3A::from_translation(Vec3::Y * l)));
                for k in [-1.0f32, 1.0] {
                    let start = Vec3::new(x0 + l, r, k * 0.35 * r);
                    let path = route::rounded(
                        &[
                            start,
                            Vec3::new(0.5 * d.x - 0.3 * MM, r, k * 0.35 * r),
                            Vec3::new(0.5 * d.x - 0.3 * MM, -LEAD_BELOW, k * 0.35 * r),
                        ],
                        0.5 * MM,
                    );
                    part.add(tin_m, &route::round(&path, 0.15 * MM));
                }
                part.hull(hull::cuboid(Vec3::new(x0, 0.0, -r), Vec3::new(0.5 * d.x, 2.0 * r, r)));
                part.hull(hull::cuboid(Vec3::new(0.5 * d.x - 0.6 * MM, -LEAD_BELOW, -0.5 * r), Vec3::new(0.5 * d.x, 0.0, 0.5 * r)));
            }
            CrystalStyle::Oscillator { full } => {
                let (l, h, w) = (d.x, d.y, d.z);
                let lift = 0.5 * MM;
                let r = 1.5 * MM;
                let hx = 0.5 * l;
                let hz = 0.5 * w;
                let mut outline = vec![Vec2::new(-hx, hz)];
                outline.extend(crate::mesh::arc(Vec2::new(-hx + r, -hz + r), r, PI, 1.5 * PI, 6));
                outline.extend(crate::mesh::arc(Vec2::new(hx - r, -hz + r), r, 1.5 * PI, TAU, 6));
                outline.extend(crate::mesh::arc(Vec2::new(hx - r, hz - r), r, 0.0, FRAC_PI_2, 6));
                part.add(can_m, &plate_xz(&outline, &[], lift, h, 0.3 * MM));
                let glass_m = part.material(Material::glass(1.5).tint(Vec3::new(0.6, 0.8, 0.7)).roughness(0.3));
                let pins: Vec<Vec2> = if full {
                    [(-7.62, 3.81), (7.62, 3.81), (7.62, -3.81), (-7.62, -3.81)].iter().map(|&(x, z)| Vec2::new(x, z) * MM).collect()
                } else {
                    [(-3.81, 3.81), (3.81, 3.81), (3.81, -3.81), (-3.81, -3.81)].iter().map(|&(x, z)| Vec2::new(x, z) * MM).collect()
                };
                for p in &pins {
                    part.add(tin_m, &pin(p.x, p.y, 0.46 * MM, lift + 0.1 * MM));
                    part.add(
                        glass_m,
                        &cylinder(0.6 * MM, 0.0, lift + 0.05 * MM, 0.1 * MM, 16)
                            .transformed(Affine3A::from_translation(Vec3::new(p.x, 0.0, p.y))),
                    );
                }
                part.add(mark_m, &marking(&[self.frequency.clone(), "MHZ".into()], 1.2 * MM, Affine3A::from_translation(Vec3::Y * h)));
                part.hull(hull::cuboid(Vec3::new(-hx, 0.0, -hz), Vec3::new(hx, h, hz)));
                let pin_box = pins.iter().fold((Vec2::splat(f32::MAX), Vec2::splat(f32::MIN)), |(a, b), p| (a.min(*p), b.max(*p)));
                part.hull(hull::cuboid(
                    Vec3::new(pin_box.0.x - 0.3 * MM, -LEAD_BELOW, pin_box.0.y - 0.3 * MM),
                    Vec3::new(pin_box.1.x + 0.3 * MM, 0.0, pin_box.1.y + 0.3 * MM),
                ));
            }
        }
        part
    }
}

impl OnBoard for Crystal {
    fn extent(&self) -> (Vec2, Vec2) {
        let d = self.dims();
        let h = 0.5 * Vec2::new(d.x + 0.5 * MM, d.z + 0.4 * MM);
        (-h, h)
    }
    fn height(&self) -> f32 {
        self.dims().y
    }
    fn holes(&self) -> Vec<(Vec2, f32)> {
        match self.style {
            CrystalStyle::Hc49U | CrystalStyle::Hc49S => {
                vec![(Vec2::new(-2.44 * MM, 0.0), 0.8 * MM), (Vec2::new(2.44 * MM, 0.0), 0.8 * MM)]
            }
            CrystalStyle::Watch(d, _) => {
                let x = 0.5 * self.dims().x - 0.3 * MM;
                vec![(Vec2::new(x, -0.175 * d * MM), 0.6 * MM), (Vec2::new(x, 0.175 * d * MM), 0.6 * MM)]
            }
            CrystalStyle::Oscillator { full } => {
                let x = if full { 7.62 } else { 3.81 } * MM;
                [(-x, 3.81 * MM), (x, 3.81 * MM), (x, -3.81 * MM), (-x, -3.81 * MM)]
                    .iter()
                    .map(|&(x, z)| (Vec2::new(x, z), 0.8 * MM))
                    .collect()
            }
            _ => Vec::new(),
        }
    }
}

pub fn crystal(rng: &mut Rng) -> Part {
    Crystal::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum AxialStyle {
    Resistor { watts: f32, metal_film: bool },
    Diode { large: bool },
    GlassDiode,
    Fuse,
}

const BANDS: [Vec3; 10] = [
    Vec3::new(0.01, 0.01, 0.01),
    Vec3::new(0.18, 0.06, 0.02),
    Vec3::new(0.6, 0.02, 0.02),
    Vec3::new(0.8, 0.25, 0.02),
    Vec3::new(0.85, 0.7, 0.02),
    Vec3::new(0.03, 0.35, 0.06),
    Vec3::new(0.02, 0.08, 0.5),
    Vec3::new(0.25, 0.04, 0.4),
    Vec3::new(0.3, 0.3, 0.3),
    Vec3::new(0.85, 0.85, 0.85),
];

#[derive(Clone, Debug)]
pub struct Axial {
    pub style: AxialStyle,
    pub pitch: f32,
    pub bands: Vec<u32>,
    pub gold_tolerance: bool,
    pub lift: f32,
}

impl Axial {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = match rng.below(10) {
            0..=4 => AxialStyle::Resistor { watts: *rng.choose(&[0.25, 0.25, 0.5, 1.0, 2.0]), metal_film: rng.chance(0.5) },
            5 | 6 => AxialStyle::Diode { large: rng.chance(0.3) },
            7 | 8 => AxialStyle::GlassDiode,
            _ => AxialStyle::Fuse,
        };
        Self::new(style, rng)
    }

    pub fn new(style: AxialStyle, rng: &mut Rng) -> Self {
        let (_, length) = Self::body_of(style);
        let pitch =
            [7.62, 10.16, 12.7, 15.24, 20.32, 25.4, 30.48].iter().map(|p| p * MM).find(|&p| p >= length + 2.5 * MM).unwrap_or(30.48 * MM);
        let metal = matches!(style, AxialStyle::Resistor { metal_film: true, .. });
        let digits = if metal { 3 } else { 2 };
        let mut bands: Vec<u32> = (0..digits).map(|i| if i == 0 { 1 + rng.below(9) as u32 } else { rng.below(10) as u32 }).collect();
        bands.push(rng.below(6) as u32);
        Self { style, pitch, bands, gold_tolerance: !metal, lift: if rng.chance(0.7) { 0.0 } else { rng.range(&(0.5..3.0)) * MM } }
    }

    fn body_of(style: AxialStyle) -> (f32, f32) {
        let (d, l) = match style {
            AxialStyle::Resistor { watts, .. } if watts <= 0.25 => (2.4, 6.3),
            AxialStyle::Resistor { watts, .. } if watts <= 0.5 => (3.2, 9.0),
            AxialStyle::Resistor { watts, .. } if watts <= 1.0 => (4.5, 11.0),
            AxialStyle::Resistor { .. } => (5.0, 15.0),
            AxialStyle::Diode { large: false } => (2.7, 5.2),
            AxialStyle::Diode { large: true } => (5.3, 9.5),
            AxialStyle::GlassDiode => (1.9, 4.0),
            AxialStyle::Fuse => (5.2, 20.0),
        };
        (d * MM, l * MM)
    }

    fn lead_d(&self) -> f32 {
        match self.style {
            AxialStyle::Resistor { watts, .. } if watts <= 0.5 => 0.6 * MM,
            AxialStyle::Diode { large: true } => 1.2 * MM,
            AxialStyle::GlassDiode => 0.5 * MM,
            _ => 0.8 * MM,
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (d, l) = Self::body_of(self.style);
        let r = 0.5 * d;
        let y = self.lift + r;
        let name = match self.style {
            AxialStyle::Resistor { watts, metal_film } => {
                let digits = &self.bands[..self.bands.len() - 1];
                let mut value: u64 = digits.iter().fold(0, |v, &k| v * 10 + k as u64);
                value *= 10u64.pow(self.bands[self.bands.len() - 1]);
                format!(
                    "{} resistor {} W, {} Ω {}",
                    if metal_film { "Metal film" } else { "Carbon film" },
                    watts,
                    value,
                    if self.gold_tolerance { "5 %" } else { "1 %" }
                )
            }
            AxialStyle::Diode { large } => {
                if large {
                    "Rectifier diode DO-201AD".into()
                } else {
                    "Rectifier diode DO-41".into()
                }
            }
            AxialStyle::GlassDiode => "Signal diode DO-35".into(),
            AxialStyle::Fuse => "Glass fuse 5×20 mm, pigtail leads".into(),
        };
        let mut part = Part::new("axial_component", format!("{name}, pitch {} mm", metric::mm(self.pitch, 2)));
        let tin_m = part.material(finish::tin(rng));
        let along = Affine3A::from_translation(Vec3::new(0.0, y, 0.0))
            * Affine3A::from_rotation_z(-FRAC_PI_2)
            * Affine3A::from_translation(Vec3::Y * -0.5 * l);
        let ld = self.lead_d();
        match self.style {
            AxialStyle::Resistor { metal_film, .. } => {
                let color = if metal_film { Vec3::new(0.08, 0.25, 0.55) } else { Vec3::new(0.62, 0.48, 0.3) };
                let body_m = part.material(Material::plastic(color, 0.35).clearcoat(0.5, 0.15));
                let cap = 0.22 * l;
                let profile = rounded(
                    &[
                        Vec2::new(0.0, 0.0),
                        Vec2::new(0.8 * r, 0.0),
                        Vec2::new(r, 0.4 * cap),
                        Vec2::new(r, cap),
                        Vec2::new(0.86 * r, 1.3 * cap),
                        Vec2::new(0.86 * r, l - 1.3 * cap),
                        Vec2::new(r, l - cap),
                        Vec2::new(r, l - 0.4 * cap),
                        Vec2::new(0.8 * r, l),
                        Vec2::new(0.0, l),
                    ],
                    &[
                        Corner::Sharp,
                        Corner::Fillet(0.3 * r),
                        Corner::Fillet(0.3 * r),
                        Corner::Fillet(0.3 * r),
                        Corner::Fillet(0.5 * r),
                        Corner::Fillet(0.5 * r),
                        Corner::Fillet(0.3 * r),
                        Corner::Fillet(0.3 * r),
                        Corner::Fillet(0.3 * r),
                    ],
                    false,
                );
                part.add(body_m, &revolve(&profile, 32).transformed(along));
                let band_at = |t: f32| -> f32 {
                    let p = profile
                        .iter()
                        .fold((f32::MAX, 0.0), |(best, rr), q| if (q.y - t).abs() < best { ((q.y - t).abs(), q.x) } else { (best, rr) });
                    p.1
                };
                let width = 0.08 * l;
                let mut positions: Vec<(f32, Vec3, bool)> =
                    self.bands.iter().enumerate().map(|(i, &k)| (0.2 * l + i as f32 * 0.13 * l, BANDS[k as usize], false)).collect();
                positions.push((0.8 * l, if self.gold_tolerance { Vec3::new(0.8, 0.6, 0.25) } else { BANDS[1] }, self.gold_tolerance));
                for (t, color, metal) in positions {
                    let m = part.material(if metal {
                        Material::metal(color, 0.35)
                    } else {
                        Material::plastic(color, 0.35).clearcoat(0.5, 0.15)
                    });
                    let rr = band_at(t).max(band_at(t - 0.5 * width)).max(band_at(t + 0.5 * width)) + 0.02 * MM;
                    part.add(m, &tube(0.7 * r, rr, t - 0.5 * width, t + 0.5 * width, 0.0, 32).transformed(along));
                }
            }
            AxialStyle::Diode { .. } => {
                let body_m = part.material(epoxy(rng));
                let band_m = part.material(ink(Vec3::splat(0.55)));
                part.add(body_m, &cylinder(r, 0.0, l, 0.25 * r, 32).transformed(along));
                part.add(band_m, &tube(0.8 * r, r + 0.01 * MM, 0.1 * l, 0.28 * l, 0.0, 32).transformed(along));
                let code = if r > 2.0 * MM { "1N5408" } else { "1N4007" };
                let th = (0.55 * r).min(1.2 * MM);
                let text = marking(&[code.into()], th, Affine3A::from_translation(Vec3::X * 0.12 * l));
                part.add(
                    band_m,
                    &text.deform(|p| {
                        let (a, rr) = (p.z / r, r + 0.008 * MM + p.y);
                        Vec3::new(p.x, y + rr * a.cos(), rr * a.sin())
                    }),
                );
            }
            AxialStyle::GlassDiode => {
                let glass_m = part.material(Material::glass(1.5).tint(Vec3::new(1.0, 0.55, 0.25)).roughness(0.05));
                let band_m = part.material(ink(Vec3::splat(0.02)));
                let slug_m = part.material(crate::finish::nickel(rng));
                part.add(glass_m, &cylinder(r, 0.0, l, 0.35 * r, 32).transformed(along));
                part.add(band_m, &tube(0.9 * r, r + 0.01 * MM, 0.08 * l, 0.25 * l, 0.0, 32).transformed(along));
                part.add(slug_m, &cylinder(0.45 * r, 0.05 * l, 0.47 * l, 0.1 * r, 16).transformed(along));
                part.add(slug_m, &cylinder(0.45 * r, 0.53 * l, 0.95 * l, 0.1 * r, 16).transformed(along));
            }
            AxialStyle::Fuse => {
                let glass_m = part.material(Material::thin_glass(Vec3::splat(0.92)));
                let cap_m = part.material(crate::finish::nickel(rng));
                let cap = 5.5 * MM;
                part.add(glass_m, &tube(r - 0.6 * MM, r - 0.1 * MM, cap - 0.3 * MM, l - cap + 0.3 * MM, 0.0, 32).transformed(along));
                for (y0, y1) in [(0.0, cap), (l - cap, l)] {
                    part.add(cap_m, &cylinder(r, y0, y1, 0.2 * MM, 32).transformed(along));
                }
                part.add(tin_m, &cylinder(0.08 * MM, cap - 0.2 * MM, l - cap + 0.2 * MM, 0.0, 8).transformed(along));
            }
        }
        for s in [-1.0f32, 1.0] {
            let x = s * 0.5 * self.pitch;
            let path = route::rounded(
                &[Vec3::new(s * (0.5 * l - 0.3 * MM), y, 0.0), Vec3::new(x, y, 0.0), Vec3::new(x, -LEAD_BELOW, 0.0)],
                (1.2 * ld).max(0.6 * MM).min(0.5 * y.max(0.6 * MM)),
            );
            part.add(tin_m, &route::round(&path, 0.5 * ld));
        }
        part.hull(hull::cuboid(Vec3::new(-0.5 * l, self.lift, -r), Vec3::new(0.5 * l, self.lift + d, r)));
        part.hull(hull::cuboid(
            Vec3::new(-0.5 * self.pitch - 0.5 * ld, -LEAD_BELOW, -0.5 * ld),
            Vec3::new(-0.5 * self.pitch + 0.5 * ld, y, 0.5 * ld),
        ));
        part.hull(hull::cuboid(
            Vec3::new(0.5 * self.pitch - 0.5 * ld, -LEAD_BELOW, -0.5 * ld),
            Vec3::new(0.5 * self.pitch + 0.5 * ld, y, 0.5 * ld),
        ));
        part
    }
}

impl OnBoard for Axial {
    fn extent(&self) -> (Vec2, Vec2) {
        let (d, l) = Self::body_of(self.style);
        let h = 0.5 * Vec2::new((self.pitch + self.lead_d()).max(l), d);
        (-h, h)
    }
    fn height(&self) -> f32 {
        self.lift + Self::body_of(self.style).0
    }
    fn holes(&self) -> Vec<(Vec2, f32)> {
        let drill = self.lead_d() + 0.3 * MM;
        [-1.0, 1.0].iter().map(|&s| (Vec2::new(s * 0.5 * self.pitch, 0.0), drill)).collect()
    }
}

pub fn axial_component(rng: &mut Rng) -> Part {
    Axial::sample(rng).build(rng)
}
