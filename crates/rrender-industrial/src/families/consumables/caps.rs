use glam::{Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::Finish;
use crate::families::handling::shapes::{ChamferedHole, plate};
use crate::mesh::{Corner, LAY_FLAT, circle, densify, radial, rounded, rounded_rect, segments_for};
use crate::metric::MM;
use crate::{Part, hull};

fn ldpe(rng: &mut Rng) -> Finish {
    let (name, color) = match rng.below(12) {
        0..=3 => ("red", Vec3::new(0.6, 0.03, 0.02)),
        4..=5 => ("yellow", Vec3::new(0.85, 0.6, 0.02)),
        6..=7 => ("black", Vec3::splat(0.02)),
        8..=9 => ("blue", Vec3::new(0.02, 0.1, 0.45)),
        10 => ("natural", Vec3::new(0.75, 0.74, 0.7)),
        _ => *rng.choose(&[("green", Vec3::new(0.03, 0.3, 0.06)), ("orange", Vec3::new(0.8, 0.25, 0.02))]),
    };
    Finish { name, material: Material::plastic(color, rng.range(&(0.4..0.6))).sheen(Vec3::splat(0.05), 0.5) }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CapForm {
    Cap,
    TaperedPlug,
    FlangedPlug,
}

impl CapForm {
    fn name(self) -> &'static str {
        match self {
            CapForm::Cap => "cap",
            CapForm::TaperedPlug => "tapered plug",
            CapForm::FlangedPlug => "flanged plug",
        }
    }
}

#[derive(Clone, Debug)]
pub struct ProtectiveCap {
    pub form: CapForm,
    pub d: f32,
    pub height: f32,
    pub ribs: bool,
    pub tab: bool,
    pub dome: bool,
    pub taper: f32,
    pub finish: Finish,
}

impl ProtectiveCap {
    pub fn sample(rng: &mut Rng) -> Self {
        let form = *rng.choose(&[CapForm::Cap, CapForm::Cap, CapForm::Cap, CapForm::TaperedPlug, CapForm::FlangedPlug]);
        let d = *rng.choose(&[6.0f32, 8.0, 10.0, 12.0, 16.0, 20.0, 24.0, 30.0, 38.0, 48.0, 60.0]);
        Self::new(form, d, rng)
    }

    pub fn new(form: CapForm, d: f32, rng: &mut Rng) -> Self {
        let finish = ldpe(rng);
        let ribs = form == CapForm::Cap && rng.chance(0.4);
        let tab = form == CapForm::Cap && !ribs && rng.chance(0.3);
        let height = match form {
            CapForm::Cap => (d * rng.range(&(0.6..1.3))).max(8.0),
            CapForm::TaperedPlug => (d * rng.range(&(0.8..1.2))).max(10.0),
            CapForm::FlangedPlug => (d * rng.range(&(0.6..1.0))).max(8.0),
        };
        let dome = form == CapForm::Cap && rng.chance(0.3);
        let taper = if form == CapForm::TaperedPlug { rng.range(&(0.65..0.8)) } else { 0.75 };
        Self { form, d, height, ribs, tab, dome, taper, finish }
    }

    pub fn wall(&self) -> f32 {
        (0.03 * self.d + 0.6).clamp(0.8, 2.2) * MM
    }

    pub fn fit_diameter(&self) -> f32 {
        self.d * MM
    }

    pub fn seat(&self) -> f32 {
        match self.form {
            CapForm::Cap => self.height * MM - self.wall(),
            CapForm::TaperedPlug => 1.2 * self.wall(),
            CapForm::FlangedPlug => 1.3 * self.wall(),
        }
    }

    pub fn flange_radius(&self) -> f32 {
        let r = 0.5 * self.d * MM;
        match self.form {
            CapForm::Cap => r + self.wall(),
            CapForm::TaperedPlug => r + (0.12 * self.d + 1.5) * MM,
            CapForm::FlangedPlug => r + (0.1 * self.d + 1.5) * MM,
        }
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let Self { form, d, ribs, tab, .. } = *self;
        let extra = if ribs {
            ", ribbed"
        } else if tab {
            ", pull tab"
        } else {
            ""
        };
        let mut part = Part::new("protective_cap", format!("Protective {} {d:.0} mm, LDPE {}{extra}", form.name(), self.finish.name));
        let body = part.material(self.finish.material.clone());

        let r = 0.5 * d * MM;
        let t = self.wall();
        let h = self.height * MM;
        let (profile, top, outer, hulls) = match form {
            CapForm::Cap => {
                let dome = if self.dome { 0.15 * r } else { 0.0 };
                let ro = r + t;
                let pts = vec![
                    Vec2::new(0.0, h - t),
                    Vec2::new(r, h - t),
                    Vec2::new(r, 0.0),
                    Vec2::new(ro, 0.0),
                    Vec2::new(ro, h),
                    Vec2::new(0.5 * ro, h + 0.7 * dome),
                    Vec2::new(0.0, h + dome),
                ];
                let corners = [
                    Corner::Sharp,
                    Corner::Fillet(0.5 * t),
                    Corner::Fillet(0.3 * t),
                    Corner::Fillet(0.3 * t),
                    Corner::Fillet(1.5 * t + dome),
                    Corner::Fillet(r),
                    Corner::Sharp,
                ];
                (
                    rounded(&pts, &corners, false),
                    h + dome,
                    ro,
                    [hull::ring(r, ro, 0.0, h, 6), vec![hull::cylinder(ro, h - t, h + dome)]].concat(),
                )
            }
            CapForm::TaperedPlug => {
                let small = r * self.taper;
                let flange = self.flange_radius();
                let ft = t * 1.2;
                let pts = vec![
                    Vec2::new(0.0, h - t),
                    Vec2::new(small - t, h - t),
                    Vec2::new(r - t, ft),
                    Vec2::new(r - t, 0.0),
                    Vec2::new(flange, 0.0),
                    Vec2::new(flange, ft),
                    Vec2::new(r, ft),
                    Vec2::new(small, h),
                    Vec2::new(0.0, h),
                ];
                let corners = [
                    Corner::Sharp,
                    Corner::Fillet(0.5 * t),
                    Corner::Sharp,
                    Corner::Sharp,
                    Corner::Fillet(0.3 * ft),
                    Corner::Fillet(0.4 * ft),
                    Corner::Fillet(0.3 * ft),
                    Corner::Fillet(t),
                    Corner::Sharp,
                ];
                (rounded(&pts, &corners, false), h, flange, vec![hull::cylinder(flange, 0.0, ft), hull::frustum(r, ft, small, h)])
            }
            CapForm::FlangedPlug => {
                let flange = self.flange_radius();
                let ft = 1.3 * t;
                let ring = 0.06 * r + 0.2 * MM;
                let mut pts = vec![
                    Vec2::new(0.0, h - t),
                    Vec2::new(r - t - ring, h - t),
                    Vec2::new(r - t - ring, 0.0),
                    Vec2::new(flange, 0.0),
                    Vec2::new(flange, ft),
                    Vec2::new(r - ring, ft),
                ];
                let mut corners = vec![
                    Corner::Sharp,
                    Corner::Fillet(0.5 * t),
                    Corner::Sharp,
                    Corner::Fillet(0.3 * ft),
                    Corner::Fillet(0.4 * ft),
                    Corner::Fillet(0.2 * ft),
                ];
                let pitch = (h - ft) / 3.5;
                for k in 0..3 {
                    let y = ft + pitch * (k as f32 + 0.5);
                    pts.extend([Vec2::new(r - ring, y), Vec2::new(r + ring, y + 0.3 * pitch), Vec2::new(r - ring, y + 0.6 * pitch)]);
                    corners.extend([Corner::Sharp, Corner::Fillet(0.3 * ring), Corner::Sharp]);
                }
                pts.extend([Vec2::new(r - ring, h), Vec2::new(0.0, h)]);
                corners.extend([Corner::Fillet(t), Corner::Sharp]);
                (rounded(&pts, &corners, false), h, flange, vec![hull::cylinder(flange, 0.0, ft), hull::cylinder(r + ring, ft, h)])
            }
        };
        let profile = densify(&profile, 0.12 * r, false);
        let rib_n = if ribs { (8.0 + d / 3.0).round() as u32 / 2 * 2 } else { 0 };
        let rib_h = 0.5 * t;
        let segments = if ribs { rib_n * 8 } else { segments_for(outer).max(48) };
        let outer_wall = outer;
        part.add(
            body,
            &radial(profile.len(), segments, false, |theta, i| {
                let p = profile[i];
                if ribs && (p.x - outer_wall).abs() < 1e-6 && p.y > 0.12 * top && p.y < 0.88 * top {
                    let bump = (0.5 + 0.5 * (rib_n as f32 * theta).cos()).powf(4.0);
                    Vec2::new(p.x + rib_h * bump, p.y)
                } else {
                    p
                }
            }),
        );
        if tab {
            let length = (0.5 * d).clamp(6.0, 18.0) * MM;
            let width = (0.4 * d).clamp(5.0, 14.0) * MM;
            let outline = rounded(
                &[
                    Vec2::new(outer - 1.0 * MM, -0.5 * width),
                    Vec2::new(outer + length, -0.5 * width),
                    Vec2::new(outer + length, 0.5 * width),
                    Vec2::new(outer - 1.0 * MM, 0.5 * width),
                ],
                &[Corner::Sharp, Corner::Fillet(0.45 * width), Corner::Fillet(0.45 * width), Corner::Sharp],
                true,
            );
            let hole = ChamferedHole::round(Vec2::new(outer + length - 0.45 * width, 0.0), 0.2 * width, 0.0);
            part.add(body, &plate(&outline, &[hole], 0.0, t, 0.2 * t, 0.2 * t).transformed(LAY_FLAT));
            part.hull(hull::cuboid(Vec3::new(outer - 1.0 * MM, 0.0, -0.5 * width), Vec3::new(outer + length, t, 0.5 * width)));
        }
        part.hulls(hulls);
        part.symmetry(if tab {
            Symmetry::none()
        } else if ribs {
            Symmetry::cyclic(Vec3::Y, rib_n)
        } else {
            Symmetry::revolution(Vec3::Y)
        });
        part
    }
}

pub fn protective_cap(rng: &mut Rng) -> Part {
    ProtectiveCap::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum TubeSection {
    Square(f32),
    Rectangular(f32, f32),
    Round(f32),
}

impl TubeSection {
    pub fn size(self) -> (f32, f32) {
        match self {
            TubeSection::Square(s) => (s, s),
            TubeSection::Rectangular(w, h) => (w, h),
            TubeSection::Round(d) => (d, d),
        }
    }

    fn name(self) -> &'static str {
        match self {
            TubeSection::Square(_) => "square",
            TubeSection::Rectangular(..) => "rectangular",
            TubeSection::Round(_) => "round",
        }
    }
}

#[derive(Clone, Debug)]
pub struct TubeEndCap {
    pub section: TubeSection,
    pub wall: f32,
    pub finish: Finish,
}

impl TubeEndCap {
    pub fn sample(rng: &mut Rng) -> Self {
        let section = match rng.below(4) {
            0 | 1 => TubeSection::Square(*rng.choose(&[15.0f32, 20.0, 25.0, 30.0, 35.0, 40.0, 50.0, 60.0, 80.0])),
            2 => {
                let (w, h) = *rng.choose(&[
                    (20.0f32, 10.0f32),
                    (30.0, 15.0),
                    (30.0, 20.0),
                    (40.0, 20.0),
                    (50.0, 25.0),
                    (50.0, 30.0),
                    (60.0, 30.0),
                    (60.0, 40.0),
                    (80.0, 40.0),
                ]);
                TubeSection::Rectangular(w, h)
            }
            _ => TubeSection::Round(*rng.choose(&[16.0f32, 20.0, 22.0, 25.0, 30.0, 32.0, 35.0, 40.0, 50.0, 60.0])),
        };
        Self::for_tube(section, rng)
    }

    pub fn for_tube(section: TubeSection, rng: &mut Rng) -> Self {
        let (w, h) = section.size();
        let wall = (0.05 * w.min(h) + 0.5).clamp(1.0, 3.0).round();
        let (name, base) = match rng.below(10) {
            0..=7 => ("black", Vec3::splat(rng.range(&(0.015..0.03)))),
            8 => ("gray", Vec3::new(0.25, 0.26, 0.27)),
            _ => ("white", Vec3::new(0.8, 0.8, 0.77)),
        };
        Self { section, wall, finish: Finish::new(name, Material::plastic(base, rng.range(&(0.35..0.6)))) }
    }

    pub fn head_thickness(&self) -> f32 {
        let (w, h) = self.section.size();
        (0.08 * w.min(h) + 1.5).clamp(2.0, 5.0) * MM
    }

    pub fn insert_depth(&self) -> f32 {
        let (w, h) = self.section.size();
        (0.6 * w.min(h)).clamp(10.0, 30.0) * MM
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let shape = self.section.name();
        let (w, h) = self.section.size();
        let size = if shape == "round" { format!("Ø{w:.0}") } else { format!("{w:.0}×{h:.0}") };
        let mut part = Part::new("tube_end_cap", format!("Tube end cap {shape} {size}×{:.0}, PE {}", self.wall, self.finish.name));
        let body = part.material(self.finish.material.clone());
        let mut cap = crate::mesh::Shape::new();

        let (hw, hh) = (0.5 * w * MM, 0.5 * h * MM);
        let wall = self.wall * MM;
        let outline = |grow: f32| -> Vec<glam::Vec2> {
            if shape == "round" {
                circle(hw + grow, segments_for(hw).max(48))
            } else {
                rounded_rect(Vec2::new(2.0 * (hw + grow), 2.0 * (hh + grow)), (0.12 * hw.min(hh) + grow).max(0.5 * MM))
            }
        };
        let head_t = self.head_thickness();
        let crown = 0.4 * head_t;
        cap.append(&plate(&outline(0.0), &[], 0.0, head_t, 0.15 * head_t, crown));
        let bore = |shrink: f32| outline(-wall - shrink);
        let depth = self.insert_depth();
        let lamellae = ((depth / (3.0 * MM)).floor() as u32).clamp(3, 6);
        let pitch = depth / lamellae as f32;
        let core = bore(0.18 * wall + 0.6 * MM);
        let hollow = ChamferedHole { outline: bore(0.18 * wall + 0.6 * MM + 1.0 * MM), bottom: 0.0, top: 0.0 };
        cap.append(&plate(&core, std::slice::from_ref(&hollow), -depth, 0.1 * MM, 0.2 * MM, 0.0));
        for k in 0..lamellae {
            let z0 = -(k as f32 + 1.0) * pitch + 0.2 * pitch;
            let lamella = bore(-0.35 * MM);
            cap.append(&plate(&lamella, std::slice::from_ref(&hollow), z0, z0 + 0.35 * pitch, 0.25 * pitch, 0.05 * pitch));
        }
        part.add(body, &cap.transformed(LAY_FLAT));
        let half = Vec3::new(hw, 0.0, hh);
        part.hull(hull::cuboid(Vec3::new(-hw, 0.0, -hh), Vec3::new(hw, head_t, hh)));
        part.hull(hull::cuboid(-half + Vec3::new(wall, -depth, wall), half - Vec3::new(wall, 0.0, wall)));
        part.symmetry(match shape {
            "square" => Symmetry::cyclic(Vec3::Y, 4),
            "rectangular" => Symmetry::cyclic(Vec3::Y, 2),
            _ => Symmetry::revolution(Vec3::Y),
        });
        part
    }
}

pub fn tube_end_cap(rng: &mut Rng) -> Part {
    TubeEndCap::sample(rng).build(rng)
}
