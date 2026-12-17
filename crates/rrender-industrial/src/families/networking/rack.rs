use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::{
    HOLE_HEIGHTS, HOLE_SPACING, OPENING, PANEL_CLEARANCE, PANEL_WIDTH, RackFinish, U, black_plastic, ear_holes, front_panel, panel_height,
    perforated,
};
use crate::families::screws::{Coating, Cross, MachineForm, MachineScrew};
use crate::finish;
use crate::mesh::{Corner, Shape, circle_at, cuboid, extrude_x, plate, prism, rect, rounded, rounded_box, rounded_rect, slot, sweep};
use crate::metric::{MM, Metric};
use crate::{Joint, Part, hull, text};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum RackThread {
    M6,
    M5,
    Unf10_32,
    Unc12_24,
}

impl RackThread {
    pub fn sample(rng: &mut Rng) -> Self {
        rng.weighted(&[(RackThread::M6, 6.0), (RackThread::Unf10_32, 2.0), (RackThread::Unc12_24, 1.0), (RackThread::M5, 1.0)])
    }

    pub fn size(self) -> &'static Metric {
        match self {
            RackThread::M6 => Metric::of(6.0),
            RackThread::M5 => Metric::of(5.0),
            RackThread::Unf10_32 => Metric::unified("10-32"),
            RackThread::Unc12_24 => Metric::unified("12-24"),
        }
    }

    pub fn screw(self, cage_nut: bool, rng: &mut Rng) -> MachineScrew {
        let size = self.size();
        let length = match (cage_nut, size.unified_inch()) {
            (true, false) => 16.0,
            (false, false) => 12.0,
            (true, true) => 15.875,
            (false, true) => 12.7,
        };
        MachineScrew {
            form: if rng.chance(0.2) { MachineForm::TorxPan } else { MachineForm::CrossPan },
            size,
            length,
            cross: if rng.chance(0.85) { Cross::Phillips } else { Cross::Pozidriv },
            coating: if rng.chance(0.6) { Coating::BlackZincNickel } else { Coating::Zinc },
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RailHoles {
    Square,
    Tapped(RackThread),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RailProfile {
    Angle,
    Channel,
    Lipped,
}

#[derive(Clone, Debug)]
pub struct RackRail {
    pub units: u32,
    pub holes: RailHoles,
    pub profile: RailProfile,
    pub outer: f32,
    pub depth: f32,
    pub thickness: f32,
    pub finish: RackFinish,
    pub marks: bool,
    pub left: bool,
}

impl RackRail {
    pub fn sample(rng: &mut Rng) -> Self {
        let units = *rng.choose(&[6, 9, 12, 15, 18, 22, 24, 27, 32, 36, 42, 42, 44]);
        let holes = if rng.chance(0.7) { RailHoles::Square } else { RailHoles::Tapped(RackThread::sample(rng)) };
        let profile = rng.weighted(&[(RailProfile::Angle, 3.0), (RailProfile::Lipped, 3.0), (RailProfile::Channel, 1.5)]);
        let depth = match profile {
            RailProfile::Angle => rng.range(&(15.0..40.0)),
            RailProfile::Lipped => rng.range(&(25.0..50.0)),
            RailProfile::Channel => rng.range(&(40.0..80.0)),
        } * MM;
        Self {
            units,
            holes,
            profile,
            outer: rng.range(&(9.0..16.0)) * MM,
            depth,
            thickness: *rng.choose(&[1.5, 2.0, 2.0, 2.5]) * MM,
            finish: RackFinish::sample(rng),
            marks: rng.chance(0.7),
            left: rng.chance(0.5),
        }
    }

    pub fn height(&self) -> f32 {
        self.units as f32 * U
    }

    pub fn holes(&self) -> Vec<Vec3> {
        super::unit_holes(self.units).into_iter().map(|y| Vec3::new(0.0, y, 0.0)).collect()
    }

    pub fn inner(&self) -> f32 {
        0.5 * (HOLE_SPACING - OPENING)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (t, h) = (self.thickness, self.height());
        let holes = match self.holes {
            RailHoles::Square => "9.5 mm square holes".to_string(),
            RailHoles::Tapped(thread) => format!("tapped {}", thread.size().name()),
        };
        let profile = match self.profile {
            RailProfile::Angle => "angle",
            RailProfile::Channel => "channel",
            RailProfile::Lipped => "cabinet",
        };
        let mut part = Part::new(
            "rack_rail",
            format!(
                "19-inch {profile} rail {}U, {holes}, {}, {}",
                self.units,
                self.finish.name(),
                if self.left { "left" } else { "right" }
            ),
        );
        let sheet = part.material(self.finish.material(rng));
        let (inner, outer) = (self.inner(), self.outer);
        let hole = |c: Vec2| -> Vec<Vec2> {
            match self.holes {
                RailHoles::Square => rounded_rect(Vec2::splat(9.5 * MM), 0.5 * MM).into_iter().map(|p| p + c).collect(),
                RailHoles::Tapped(thread) => circle_at(c, 0.5 * thread.size().tap_drill(), 16),
            }
        };
        let column = |x0: f32, x1: f32, z0: f32, z1: f32, at: f32| -> Shape {
            let mut s = Shape::new();
            for u in 0..self.units {
                let y = u as f32 * U;
                let holes: Vec<Vec<Vec2>> = HOLE_HEIGHTS.iter().map(|&hy| hole(Vec2::new(at, y + hy))).collect();
                s.append(&prism(&rect(Vec2::new(x0, y), Vec2::new(x1, y + U)), &holes, z0, z1, 0.0));
            }
            s
        };
        let lip = self.profile == RailProfile::Lipped;
        let x_in = if lip { inner - t } else { inner };
        part.add(sheet, &column(-outer, x_in, -t, 0.0, 0.0));
        let mut boxes = vec![(Vec3::new(-outer, 0.0, -t), Vec3::new(inner, h, 0.0))];
        if lip {
            let lip_depth = rng.range(&(6.0..10.0)) * MM;
            let (lo, hi) = (Vec3::new(inner - t, 0.0, -lip_depth), Vec3::new(inner, h, 0.0));
            part.add(sheet, &cuboid(lo, hi));
            boxes.push((lo, hi));
        }
        let (web_x0, web_x1) = (-outer, -outer + t);
        let web_z0 = -self.depth;
        if self.depth > 25.0 * MM {
            let zc = 0.5 * (web_z0 - t);
            let mut s = Shape::new();
            for u in 0..self.units {
                let y = u as f32 * U;
                let hole = circle_at(Vec2::new(zc, y + HOLE_HEIGHTS[1]), 3.5 * MM, 16);
                s.append(&extrude_x(&rect(Vec2::new(web_z0, y), Vec2::new(-t, y + U)), &[hole], web_x0, web_x1, 0.0));
            }
            part.add(sheet, &s);
        } else {
            part.add(sheet, &cuboid(Vec3::new(web_x0, 0.0, web_z0), Vec3::new(web_x1, h, -t)));
        }
        boxes.push((Vec3::new(web_x0, 0.0, web_z0), Vec3::new(web_x1, h, -t)));
        match self.profile {
            RailProfile::Channel => {
                part.add(sheet, &column(-outer + t, inner, web_z0, web_z0 + t, 0.0));
                boxes.push((Vec3::new(-outer, 0.0, web_z0), Vec3::new(inner, h, web_z0 + t)));
            }
            RailProfile::Lipped => {
                let width = rng.range(&(12.0..20.0)) * MM;
                let (x0, x1) = (-outer - width, -outer);
                let mut s = Shape::new();
                for u in 0..self.units {
                    let y = u as f32 * U;
                    let c = Vec2::new(0.5 * (x0 + x1), y + 0.5 * U);
                    let holes = if u % 3 == 1 { vec![slot(c - Vec2::Y * 3.0 * MM, c + Vec2::Y * 3.0 * MM, 3.2 * MM, 4)] } else { vec![] };
                    s.append(&prism(&rect(Vec2::new(x0, y), Vec2::new(x1, y + U)), &holes, web_z0, web_z0 + t, 0.0));
                }
                part.add(sheet, &s);
                boxes.push((Vec3::new(x0, 0.0, web_z0), Vec3::new(x1, h, web_z0 + t)));
            }
            RailProfile::Angle => {}
        }
        if self.marks {
            let ink = if self.finish == RackFinish::Black { Vec3::splat(0.8) } else { Vec3::splat(0.03) };
            let ink = part.material(super::print_ink(ink));
            let face = |at: Vec3| Affine3A::from_cols(Vec3::X.into(), Vec3::Z.into(), Vec3::NEG_Y.into(), at.into());
            let strip = (-outer + 0.8 * MM, -4.75 * MM - 0.6 * MM);
            let x_mid = 0.5 * (strip.0 + strip.1);
            let digit = (0.4 * (strip.1 - strip.0)).clamp(1.6 * MM, 2.6 * MM);
            let mut s = Shape::new();
            for u in 0..=self.units {
                let y = u as f32 * U;
                s.append(&cuboid(
                    Vec3::new(strip.0, (y - 0.15 * MM).max(0.0), 0.0),
                    Vec3::new(strip.1, (y + 0.15 * MM).min(h), 0.012 * MM),
                ));
                if u < self.units {
                    s.append(&text::marking(&[format!("{}", u + 1)], digit, face(Vec3::new(x_mid, y + HOLE_HEIGHTS[1], 0.0))));
                }
            }
            part.add(ink, &s);
        }
        for (lo, hi) in boxes {
            part.hull(hull::cuboid(lo, hi));
        }
        if !self.left {
            part.transform(Affine3A::from_scale(Vec3::new(-1.0, 1.0, 1.0)));
        }
        part
    }
}

pub fn rack_rail(rng: &mut Rng) -> Part {
    RackRail::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BlankingStyle {
    Steel,
    Vented,
    SnapIn,
}

#[derive(Clone, Debug)]
pub struct BlankingPanel {
    pub units: u32,
    pub style: BlankingStyle,
    pub finish: RackFinish,
    pub thickness: f32,
}

impl BlankingPanel {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = rng.weighted(&[(BlankingStyle::Steel, 4.0), (BlankingStyle::SnapIn, 3.0), (BlankingStyle::Vented, 1.5)]);
        let units = if style == BlankingStyle::SnapIn { *rng.choose(&[1, 1, 2]) } else { *rng.choose(&[1, 1, 1, 2, 2, 3, 4]) };
        Self::of(units, style, rng)
    }

    pub fn of(units: u32, style: BlankingStyle, rng: &mut Rng) -> Self {
        let finish = if rng.chance(0.85) { RackFinish::Black } else { RackFinish::sample(rng) };
        let thickness = if style == BlankingStyle::SnapIn { 2.5 * MM } else { rng.range(&(1.0..1.5)) * MM };
        Self { units, style, finish, thickness }
    }

    pub fn ear(&self) -> f32 {
        self.thickness
    }

    pub fn holes(&self) -> Vec<Vec2> {
        ear_holes(self.units)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let style = match self.style {
            BlankingStyle::Steel => "steel",
            BlankingStyle::Vented => "vented steel",
            BlankingStyle::SnapIn => "tool-less snap-in",
        };
        let color = if self.style == BlankingStyle::SnapIn { "black ABS" } else { self.finish.name() };
        let mut part = Part::new("blanking_panel", format!("Blanking panel {}U, {style}, {color}", self.units));
        let (y0, h) = (0.5 * PANEL_CLEARANCE, panel_height(self.units));
        let y1 = y0 + h;
        let reach = 0.5 * OPENING - 2.0 * MM;
        match self.style {
            BlankingStyle::Steel | BlankingStyle::Vented => {
                let t = self.thickness;
                let paint = self.finish.material(rng);
                let sheet = part.material(paint.clone());
                let field = (self.style == BlankingStyle::Vented).then(|| {
                    let margin = 6.0 * MM;
                    rect(Vec2::new(-reach + 10.0 * MM, y0 + margin), Vec2::new(reach - 10.0 * MM, y1 - margin))
                });
                part.add(sheet, &super::front_panel(self.units, t, field.as_slice(), 0.0));
                if let Some(field) = &field {
                    let holes = perforated(&mut part, paint, rng.range(&(4.0..6.0)) * MM, rng.range(&(0.55..0.75)));
                    let holes = part.material(holes);
                    part.add(holes, &prism(field, &[], 0.0005 * MM, t - 0.0005 * MM, 0.0));
                }
                let fold = rng.range(&(8.0..15.0)) * MM;
                for (lo, hi) in [(y0, y0 + t), (y1 - t, y1)] {
                    part.add(sheet, &cuboid(Vec3::new(-reach, lo, -fold), Vec3::new(reach, hi, 0.0)));
                }
                part.hull(hull::cuboid(Vec3::new(-0.5 * PANEL_WIDTH, y0, 0.0), Vec3::new(0.5 * PANEL_WIDTH, y1, t)));
                part.hull(hull::cuboid(Vec3::new(-reach, y0, -fold), Vec3::new(reach, y1, 0.0)));
            }
            BlankingStyle::SnapIn => {
                let plastic = part.material(black_plastic(rng));
                let t = self.thickness;
                part.add(plastic, &rounded_box(Vec3::new(-0.5 * PANEL_WIDTH, y0, 0.0), Vec3::new(0.5 * PANEL_WIDTH, y1, t), 0.8 * MM));
                let ribs = (h / (6.0 * MM)).floor() as u32;
                for i in 1..ribs {
                    let y = y0 + h * i as f32 / ribs as f32;
                    part.add(
                        plastic,
                        &rounded_box(Vec3::new(-reach, y - 0.6 * MM, t - 0.2 * MM), Vec3::new(reach, y + 0.6 * MM, t + 0.6 * MM), 0.3 * MM),
                    );
                }
                let depth = 6.0 * MM;
                for (lo, hi) in [(y0, y0 + 1.6 * MM), (y1 - 1.6 * MM, y1)] {
                    part.add(plastic, &cuboid(Vec3::new(-reach, lo, -depth), Vec3::new(reach, hi, 0.0)));
                }
                for x in [-reach, reach - 1.6 * MM, -0.5 * 1.6 * MM] {
                    part.add(plastic, &cuboid(Vec3::new(x, y0, -depth), Vec3::new(x + 1.6 * MM, y1, 0.0)));
                }
                for u in 0..self.units {
                    let y = u as f32 * U + HOLE_HEIGHTS[1];
                    for side in [-1.0f32, 1.0] {
                        let x = side * 0.5 * HOLE_SPACING;
                        part.add(
                            plastic,
                            &cuboid(Vec3::new(x - 3.5 * MM, y - 3.2 * MM, -5.0 * MM), Vec3::new(x + 3.5 * MM, y + 3.2 * MM, 0.0)),
                        );
                        part.add(
                            plastic,
                            &cuboid(Vec3::new(x - 3.5 * MM, y + 3.2 * MM, -5.0 * MM), Vec3::new(x + 3.5 * MM, y + 4.4 * MM, -3.0 * MM)),
                        );
                    }
                }
                part.hull(hull::cuboid(Vec3::new(-0.5 * PANEL_WIDTH, y0, 0.0), Vec3::new(0.5 * PANEL_WIDTH, y1, t + 0.6 * MM)));
                part.hull(hull::cuboid(
                    Vec3::new(-0.5 * HOLE_SPACING - 3.5 * MM, y0, -depth),
                    Vec3::new(0.5 * HOLE_SPACING + 3.5 * MM, y1, 0.0),
                ));
            }
        }
        part.symmetry(Symmetry::cyclic(Vec3::Z, 2).transformed(Affine3A::from_translation(Vec3::Y * (y0 + 0.5 * h))));
        if self.style == BlankingStyle::SnapIn {
            part.symmetry(Symmetry::none());
        }
        part
    }
}

pub fn blanking_panel(rng: &mut Rng) -> Part {
    BlankingPanel::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CableManagerStyle {
    DRings { count: u32 },
    FingerDuct { cover: bool },
    Brush,
}

#[derive(Clone, Debug)]
pub struct CableManager {
    pub units: u32,
    pub style: CableManagerStyle,
    pub depth: f32,
    pub finish: RackFinish,
}

impl CableManager {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = match rng.below(5) {
            0 | 1 => CableManagerStyle::DRings { count: rng.count(&(3..7)) },
            2 | 3 => CableManagerStyle::FingerDuct { cover: rng.chance(0.6) },
            _ => CableManagerStyle::Brush,
        };
        let units = if matches!(style, CableManagerStyle::Brush) { 1 } else { *rng.choose(&[1, 1, 2]) };
        Self {
            units,
            style,
            depth: rng.range(&(55.0..95.0)) * MM,
            finish: if rng.chance(0.85) { RackFinish::Black } else { RackFinish::sample(rng) },
        }
    }

    pub fn d_rings(units: u32, rng: &mut Rng) -> Self {
        let mut m = Self::sample(rng);
        (m.units, m.style) = (units, CableManagerStyle::DRings { count: rng.count(&(4..7)) });
        m
    }

    pub fn rings(&self) -> Vec<f32> {
        let reach = 0.5 * OPENING - 5.0 * MM;
        match self.style {
            CableManagerStyle::DRings { count } => {
                (0..count).map(|i| -reach + 20.0 * MM + (2.0 * reach - 40.0 * MM) * i as f32 / (count - 1).max(1) as f32).collect()
            }
            _ => Vec::new(),
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let style = match self.style {
            CableManagerStyle::DRings { count } => format!("{count} D-rings"),
            CableManagerStyle::FingerDuct { cover } => format!("finger duct{}", if cover { " with hinged cover" } else { "" }),
            CableManagerStyle::Brush => "brush strip".into(),
        };
        let mut part = Part::new("cable_manager", format!("Horizontal cable manager {}U, {style}, {}", self.units, self.finish.name()));
        let paint = self.finish.material(rng);
        let sheet = part.material(paint);
        let t = 1.5 * MM;
        let (y0, h) = (0.5 * PANEL_CLEARANCE, panel_height(self.units));
        let y1 = y0 + h;
        let reach = 0.5 * OPENING - 5.0 * MM;
        let d = self.depth;
        match self.style {
            CableManagerStyle::DRings { .. } => {
                part.add(sheet, &front_panel(self.units, t, &[], 0.0));
                let ring_m = part.material(self.finish.material(rng));
                let (w, s) = (rng.range(&(10.0..16.0)) * MM, rng.range(&(2.0..3.0)) * MM);
                let open = rng.chance(0.5);
                let (lo, hi) = (y0 + 4.0 * MM, y1 - 4.0 * MM);
                let section = rect(Vec2::new(-0.5 * s, -0.5 * w), Vec2::new(0.5 * s, 0.5 * w));
                for x in self.rings() {
                    let mut corners = vec![Vec2::new(t, lo + 8.0 * MM), Vec2::new(t + 0.5 * s, lo), Vec2::new(d, lo), Vec2::new(d, hi)];
                    if open {
                        corners.push(Vec2::new(0.55 * d, hi));
                        corners.push(Vec2::new(0.45 * d, hi - 6.0 * MM));
                    } else {
                        corners.push(Vec2::new(t + 0.5 * s, hi));
                        corners.push(Vec2::new(t, hi - 8.0 * MM));
                    }
                    let pts = rounded(
                        &corners,
                        &[
                            Corner::Sharp,
                            Corner::Fillet(3.0 * MM),
                            Corner::Fillet(10.0 * MM),
                            Corner::Fillet(10.0 * MM),
                            Corner::Fillet(3.0 * MM),
                        ],
                        false,
                    );
                    let path: Vec<Vec3> = pts.iter().map(|p| Vec3::new(x, p.y, p.x)).collect();
                    part.add(ring_m, &sweep(&path, &section, false, true, Vec3::X));
                    part.hull(hull::cuboid(Vec3::new(x - 0.5 * w, lo - 0.5 * s, t), Vec3::new(x + 0.5 * w, hi + 0.5 * s, d + 0.5 * s)));
                }
                part.hull(hull::cuboid(Vec3::new(-0.5 * PANEL_WIDTH, y0, 0.0), Vec3::new(0.5 * PANEL_WIDTH, y1, t)));
            }
            CableManagerStyle::FingerDuct { cover } => {
                part.add(sheet, &front_panel(self.units, t, &[], 0.0));
                let duct_color = if rng.chance(0.7) { Vec3::splat(0.02) } else { Vec3::splat(0.35) };
                let duct = part.material(finish::molded(rng, duct_color));
                let wall = 2.0 * MM;
                part.add(duct, &cuboid(Vec3::new(-reach, y0 + 2.0 * MM, t), Vec3::new(reach, y1 - 2.0 * MM, t + wall)));
                let pitch = rng.range(&(22.0..30.0)) * MM;
                let n = ((2.0 * reach) / pitch).floor() as u32;
                let gap = rng.range(&(5.0..8.0)) * MM;
                let finger_h = (0.22 * h).min(12.0 * MM);
                for (fy0, fy1) in [(y0 + 2.0 * MM, y0 + 2.0 * MM + finger_h), (y1 - 2.0 * MM - finger_h, y1 - 2.0 * MM)] {
                    part.add(duct, &cuboid(Vec3::new(-reach, fy0, t + wall), Vec3::new(reach, fy1, t + wall + 8.0 * MM)));
                    for i in 0..n {
                        let x0 = -reach + i as f32 * pitch + 0.5 * gap;
                        let x1 = (x0 + pitch - gap).min(reach);
                        part.add(duct, &rounded_box(Vec3::new(x0, fy0, t + wall + 7.0 * MM), Vec3::new(x1, fy1, d), 1.0 * MM));
                    }
                }
                part.hull(hull::cuboid(Vec3::new(-0.5 * PANEL_WIDTH, y0, 0.0), Vec3::new(0.5 * PANEL_WIDTH, y1, t + wall)));
                part.hull(hull::cuboid(Vec3::new(-reach, y0 + 2.0 * MM, t + wall), Vec3::new(reach, y0 + 2.0 * MM + finger_h, d)));
                part.hull(hull::cuboid(Vec3::new(-reach, y1 - 2.0 * MM - finger_h, t + wall), Vec3::new(reach, y1 - 2.0 * MM, d)));
                if cover {
                    let axis = Vec3::new(0.0, y0 + 2.0 * MM, d + 1.0 * MM);
                    let link = part.joint("cover", Joint::revolute("cover", 0, 0, Vec3::X, axis, 0.0..1.75));
                    let cover_m = part.material_on(link, finish::molded(rng, duct_color));
                    let ct = 2.0 * MM;
                    part.add(cover_m, &cuboid(Vec3::new(-reach, y0 + 2.0 * MM, d), Vec3::new(reach, y1 - 2.0 * MM, d + ct)));
                    for (ly0, ly1) in [(y0 + 2.0 * MM, y0 + 5.0 * MM), (y1 - 5.0 * MM, y1 - 2.0 * MM)] {
                        part.add(cover_m, &cuboid(Vec3::new(-reach, ly0, d - 3.0 * MM), Vec3::new(reach, ly1, d)));
                    }
                    part.hull_on(
                        link,
                        hull::cuboid(Vec3::new(-reach, y0 + 2.0 * MM, d - 3.0 * MM), Vec3::new(reach, y1 - 2.0 * MM, d + ct)),
                    );
                }
            }
            CableManagerStyle::Brush => {
                let gap = 0.6 * h;
                let opening = rect(Vec2::new(-reach + 10.0 * MM, y0 + 0.5 * (h - gap)), Vec2::new(reach - 10.0 * MM, y0 + 0.5 * (h + gap)));
                part.add(sheet, &front_panel(self.units, t, &[opening], 0.0));
                let bristles = Material::plastic(Vec3::splat(0.012), 0.55).anisotropic(0.8, 0.25).sheen(Vec3::splat(0.15), 0.4);
                let bristles = part.material(bristles);
                let edging = part.material(finish::black_rubber(rng));
                let (bx0, bx1) = (-reach + 10.0 * MM, reach - 10.0 * MM);
                let (gy0, gy1) = (y0 + 0.5 * (h - gap), y0 + 0.5 * (h + gap));
                let mid = 0.5 * (gy0 + gy1);
                part.add(bristles, &cuboid(Vec3::new(bx0, gy0, 0.2 * t), Vec3::new(bx1, mid - 0.3 * MM, 0.8 * t)));
                part.add(bristles, &cuboid(Vec3::new(bx0, mid + 0.3 * MM, 0.2 * t), Vec3::new(bx1, gy1, 0.8 * t)));
                for (ey0, ey1) in [(gy0 - 1.5 * MM, gy0 + 1.0 * MM), (gy1 - 1.0 * MM, gy1 + 1.5 * MM)] {
                    part.add(edging, &rounded_box(Vec3::new(bx0, ey0, -MM), Vec3::new(bx1, ey1, t + 1.0 * MM), 0.8 * MM));
                }
                part.hull(hull::cuboid(Vec3::new(-0.5 * PANEL_WIDTH, y0, -MM), Vec3::new(0.5 * PANEL_WIDTH, y1, t + 1.0 * MM)));
            }
        }
        part
    }
}

pub fn cable_manager(rng: &mut Rng) -> Part {
    CableManager::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ShelfStyle {
    Fixed,
    Cantilever,
    Sliding,
}

#[derive(Clone, Debug)]
pub struct RackShelf {
    pub style: ShelfStyle,
    pub units: u32,
    pub depth: f32,
    pub vented: bool,
    pub finish: RackFinish,
}

impl RackShelf {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = rng.weighted(&[(ShelfStyle::Fixed, 3.0), (ShelfStyle::Cantilever, 3.0), (ShelfStyle::Sliding, 2.0)]);
        let depth = match style {
            ShelfStyle::Cantilever => rng.range(&(250.0..450.0)),
            _ => rng.range(&(350.0..750.0)),
        } * MM;
        Self {
            style,
            units: *rng.choose(&[1, 1, 2]),
            depth: (depth / (10.0 * MM)).round() * 10.0 * MM,
            vented: rng.chance(0.6),
            finish: RackFinish::sample(rng),
        }
    }

    pub fn travel(&self) -> f32 {
        0.75 * self.depth
    }

    pub fn floor(&self) -> f32 {
        0.5 * PANEL_CLEARANCE + 1.5 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let style = match self.style {
            ShelfStyle::Fixed => "fixed four-post",
            ShelfStyle::Cantilever => "cantilever",
            ShelfStyle::Sliding => "sliding",
        };
        let mut part = Part::new(
            "rack_shelf",
            format!(
                "Rack shelf {}U, {style}, {:.0} mm deep{}, {}",
                self.units,
                self.depth / MM,
                if self.vented { ", vented" } else { "" },
                self.finish.name()
            ),
        );
        let paint = self.finish.material(rng);
        let sheet = part.material(paint.clone());
        let t = rng.range(&(1.2..2.0)) * MM;
        let y0 = 0.5 * PANEL_CLEARANCE;
        let h = panel_height(self.units);
        let width = OPENING - 6.0 * MM;
        let wall = (0.5 * h).clamp(20.0 * MM, 40.0 * MM);
        let depth = self.depth;
        let ear = |part: &mut Part, m: usize, z: f32, back: bool| {
            for side in [-1.0f32, 1.0] {
                let x0 = side * 0.5 * width;
                let x1 = side * 0.5 * PANEL_WIDTH;
                let (lo, hi) = (x0.min(x1), x0.max(x1));
                let holes: Vec<Vec<Vec2>> = ear_holes(self.units)
                    .into_iter()
                    .filter(|p| p.x * side > 0.0)
                    .map(|c| slot(c - Vec2::X * 1.8 * MM, c + Vec2::X * 1.8 * MM, 3.3 * MM, 4))
                    .collect();
                let (z0, z1) = if back { (z - t, z) } else { (z, z + t) };
                part.add(m, &prism(&rect(Vec2::new(lo, y0), Vec2::new(hi, y0 + h)), &holes, z0, z1, 0.0));
            }
        };
        let tray = |part: &mut Part, m: usize, z_front: f32, z_back: f32, vent: Option<usize>| {
            let (x0, x1) = (-0.5 * width, 0.5 * width);
            if let Some(vent) = vent {
                let margin = 25.0 * MM;
                let field = rect(Vec2::new(x0 + margin, -z_front + margin), Vec2::new(x1 - margin, -z_back - margin));
                part.add(m, &plate(&rect(Vec2::new(x0, -z_front), Vec2::new(x1, -z_back)), std::slice::from_ref(&field), y0, y0 + t, 0.0));
                part.add(vent, &plate(&field, &[], y0 + 0.0005 * MM, y0 + t - 0.0005 * MM, 0.0));
            } else {
                part.add(m, &cuboid(Vec3::new(x0, y0, z_back), Vec3::new(x1, y0 + t, z_front)));
            }
            for x in [x0, x1 - t] {
                part.add(m, &cuboid(Vec3::new(x, y0, z_back), Vec3::new(x + t, y0 + wall, z_front)));
            }
            for (za, zb) in [(z_front - t, z_front), (z_back, z_back + t)] {
                part.add(m, &cuboid(Vec3::new(x0, y0, za), Vec3::new(x1, y0 + 0.5 * wall, zb)));
            }
        };
        let vent = self.vented.then(|| {
            let m = perforated(&mut part, paint.clone(), rng.range(&(5.0..8.0)) * MM, rng.range(&(0.5..0.7)));
            part.material(m)
        });
        match self.style {
            ShelfStyle::Fixed => {
                ear(&mut part, sheet, 0.0, false);
                ear(&mut part, sheet, -depth, true);
                part.add(sheet, &cuboid(Vec3::new(-0.5 * width, y0, -t), Vec3::new(0.5 * width, y0 + h.min(wall), 0.0)));
                tray(&mut part, sheet, -t, -depth + t, vent);
                part.hull(hull::cuboid(Vec3::new(-0.5 * PANEL_WIDTH, y0, -depth - t), Vec3::new(0.5 * PANEL_WIDTH, y0 + t, t)));
                part.hull(hull::cuboid(Vec3::new(-0.5 * width, y0, -depth), Vec3::new(0.5 * width, y0 + wall, 0.0)));
                part.hull(hull::cuboid(Vec3::new(-0.5 * PANEL_WIDTH, y0, -depth - t), Vec3::new(0.5 * PANEL_WIDTH, y0 + h, -depth)));
                part.hull(hull::cuboid(Vec3::new(-0.5 * PANEL_WIDTH, y0, 0.0), Vec3::new(0.5 * PANEL_WIDTH, y0 + h, t)));
            }
            ShelfStyle::Cantilever => {
                ear(&mut part, sheet, 0.0, false);
                part.add(sheet, &cuboid(Vec3::new(-0.5 * width, y0, -t), Vec3::new(0.5 * width, y0 + h, 0.0)));
                tray(&mut part, sheet, -t, -depth, vent);
                for x in [-0.5 * width + t, 0.5 * width - 2.0 * t] {
                    let gusset = [Vec2::new(t, y0 + wall), Vec2::new(t, y0 + h), Vec2::new(0.45 * depth, y0 + wall)];
                    part.add(sheet, &extrude_x(&gusset.map(|p| Vec2::new(-p.x, p.y)), &[], x, x + t, 0.0));
                }
                part.hull(hull::cuboid(Vec3::new(-0.5 * PANEL_WIDTH, y0, 0.0), Vec3::new(0.5 * PANEL_WIDTH, y0 + h, t)));
                part.hull(hull::cuboid(Vec3::new(-0.5 * width, y0, -depth), Vec3::new(0.5 * width, y0 + wall, 0.0)));
                part.hull(hull::cuboid(Vec3::new(-0.5 * width, y0, -0.45 * depth), Vec3::new(0.5 * width, y0 + h, 0.0)));
            }
            ShelfStyle::Sliding => {
                ear(&mut part, sheet, 0.0, false);
                ear(&mut part, sheet, -depth - 20.0 * MM, true);
                let rail_h = (0.6 * h).min(28.0 * MM);
                let rail_m = part.material(super::zinc_sheet(rng));
                for side in [-1.0f32, 1.0] {
                    let x_out = side * 0.5 * width;
                    let x_in = x_out - side * 12.0 * MM;
                    let (lo, hi) = (x_in.min(x_out), x_in.max(x_out));
                    part.add(rail_m, &cuboid(Vec3::new(lo, y0 + 2.0 * MM, -depth - 20.0 * MM), Vec3::new(hi, y0 + 2.0 * MM + rail_h, 0.0)));
                }
                part.hull(hull::cuboid(Vec3::new(-0.5 * PANEL_WIDTH, y0, 0.0), Vec3::new(0.5 * PANEL_WIDTH, y0 + h, t)));
                part.hull(hull::cuboid(
                    Vec3::new(-0.5 * PANEL_WIDTH, y0, -depth - 20.0 * MM - t),
                    Vec3::new(0.5 * PANEL_WIDTH, y0 + h, -depth - 20.0 * MM),
                ));
                part.hull(hull::cuboid(
                    Vec3::new(-0.5 * width, y0 + 2.0 * MM, -depth - 20.0 * MM),
                    Vec3::new(-0.5 * width + 12.0 * MM, y0 + 2.0 * MM + rail_h, 0.0),
                ));
                part.hull(hull::cuboid(
                    Vec3::new(0.5 * width - 12.0 * MM, y0 + 2.0 * MM, -depth - 20.0 * MM),
                    Vec3::new(0.5 * width, y0 + 2.0 * MM + rail_h, 0.0),
                ));
                let link = part.joint("slide", Joint::prismatic("slide", 0, 0, Vec3::Z, 0.0..self.travel()).held());
                let tray_m = part.material_on(link, paint);
                let inner = width - 26.0 * MM;
                let (x0, x1) = (-0.5 * inner, 0.5 * inner);
                let from = part.pieces.len();
                let tray_y0 = y0 + 2.0 * MM;
                part.add(tray_m, &cuboid(Vec3::new(x0, tray_y0, -depth), Vec3::new(x1, tray_y0 + t, -2.0 * MM)));
                for x in [x0, x1 - t] {
                    part.add(tray_m, &cuboid(Vec3::new(x, tray_y0, -depth), Vec3::new(x + t, tray_y0 + rail_h, -2.0 * MM)));
                }
                part.add(tray_m, &cuboid(Vec3::new(x0, tray_y0, -depth), Vec3::new(x1, tray_y0 + 0.5 * rail_h, -depth + t)));
                let front_h = rail_h + 6.0 * MM;
                part.add(tray_m, &cuboid(Vec3::new(x0, tray_y0, -2.0 * MM), Vec3::new(x1, tray_y0 + front_h, -2.0 * MM + t)));
                let handle = part.material_on(link, finish::black_paint(rng));
                let grip = [
                    Vec3::new(-60.0 * MM, tray_y0 + 0.5 * front_h, -2.0 * MM),
                    Vec3::new(-55.0 * MM, tray_y0 + 0.5 * front_h, 18.0 * MM),
                    Vec3::new(55.0 * MM, tray_y0 + 0.5 * front_h, 18.0 * MM),
                    Vec3::new(60.0 * MM, tray_y0 + 0.5 * front_h, -2.0 * MM),
                ];
                let path = crate::cabling::path::rounded(&grip, 6.0 * MM);
                part.add(handle, &crate::cabling::path::round(&path, 4.0 * MM));
                part.relink(from, link);
                part.hull_on(link, hull::cuboid(Vec3::new(x0, tray_y0, -depth), Vec3::new(x1, tray_y0 + rail_h, t)));
                part.hull_on(
                    link,
                    hull::cuboid(
                        Vec3::new(-64.0 * MM, tray_y0 + 0.5 * front_h - 4.0 * MM, t),
                        Vec3::new(64.0 * MM, tray_y0 + 0.5 * front_h + 4.0 * MM, 22.0 * MM),
                    ),
                );
            }
        }
        part
    }
}

pub fn rack_shelf(rng: &mut Rng) -> Part {
    RackShelf::sample(rng).build(rng)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rails_and_screws_fit_together() {
        let mut rng = Rng::new(3);
        let mut rail = RackRail::sample(&mut rng);
        (rail.units, rail.left) = (12, true);
        let part = rail.build(&mut rng);
        let b = part.bounds();
        assert!((b.max.y - 12.0 * U).abs() < 1e-4 && b.min.y.abs() < 1e-4);
        assert!((b.max.x - rail.inner()).abs() < 1e-4 && b.max.z.abs() < 2e-4);
        let screw = RackThread::Unf10_32.screw(true, &mut rng);
        let s = screw.build(&mut rng);
        assert!((s.bounds().min.y + screw.length * MM).abs() < 2e-4);
        assert!(s.name.contains("10-32 UNF×5/8\""), "{}", s.name);
        let nut = crate::families::nuts::CageNut { size: RackThread::Unc12_24.size(), rail: 2.0, coating: Coating::Zinc };
        assert!(nut.build(&mut rng).name.contains("Cage nut 12-24 UNC"));
        let w = crate::families::washers::CupWasher::of(RackThread::M6.size(), &mut rng);
        assert!(w.build(&mut rng).bounds().max.x * 2.0 <= w.outside() * 1.01);
    }
}
