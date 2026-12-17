use std::f32::consts::PI;

use crate::stage::{Fit, FitKind};
use glam::{Quat, Vec2, Vec3};
use rrender_industrial::Part;
use rrender_industrial::families::handling::{Castor, CastorMount, LevellingFoot, LocatingPin};
use rrender_industrial::families::housings::{CornerBracket, Extrusion, Profile, SlotSystem};
use rrender_industrial::families::molded::PartsBin;
use rrender_industrial::families::networking::ControlCabinet;
use rrender_industrial::families::packaging::loft::RoundRect;
use rrender_industrial::families::packaging::{BlisterCavity, BlisterSheet, BlisterTray, Cutout, FoamInsert, Outline};
use rrender_industrial::families::workholding::{FixturePlate, PlatePattern, RestButton, TSlotTable, ZeroPointPallet, ZeroPointSize};
use rrender_model::Rng;

pub fn mm(v: u16) -> f32 {
    f32::from(v) * 0.001
}

fn to_mm(v: f32) -> u16 {
    (v * 1000.0).round() as u16
}

pub fn plate_holes(pitch: u16) -> (f32, f32) {
    match pitch {
        0..=25 => (8.0, 8.0),
        26..=40 => (10.0, 10.0),
        _ => (12.0, 12.0),
    }
}

pub fn fixture_plate(spec: [u16; 4], rng: &mut Rng) -> FixturePlate {
    let pitch = f32::from(spec[0]);
    let (thread, dowel) = plate_holes(spec[0]);
    let mut plate = FixturePlate::modular(pitch, thread, dowel, 0.0, 0.0, rng);
    (plate.cells_x, plate.cells_z, plate.mounting) = (spec[1] as usize, spec[2] as usize, false);
    plate
}

pub fn plate_within(pitch: u16, size: Vec2) -> [u16; 4] {
    let cell = 0.0005 * f32::from(pitch);
    let cells = |l: f32| {
        let n = ((l - 0.004) / cell) as u16;
        (if n.is_multiple_of(2) { n.saturating_sub(1) } else { n }).max(5)
    };
    [pitch, cells(size.x), cells(size.y), 0]
}

pub fn locating_pin(spec: [u16; 4], rng: &mut Rng) -> LocatingPin {
    LocatingPin::with_lengths(f32::from(spec[0]), 1.0, 1.3, rng)
}

pub fn rest_button(spec: [u16; 4], rng: &mut Rng) -> RestButton {
    RestButton { diameter: f32::from(spec[0]), height: f32::from(spec[1]), thread: None, ..RestButton::sample(rng) }
}

pub fn t_slot_pallet(spec: [u16; 4]) -> TSlotTable {
    let (bolt, pitch, slots) = (f32::from(spec[0]), f32::from(spec[1]), u32::from(spec[2]));
    TSlotTable { bolt, slots, pitch, length: slots as f32 * pitch }
}

pub fn zero_point_pallet(spec: [u16; 4], rng: &mut Rng) -> ZeroPointPallet {
    let size = [ZeroPointSize::Mini, ZeroPointSize::Standard, ZeroPointSize::Large][usize::from(spec[0]).min(2)];
    let cells = usize::from(spec[3]);
    ZeroPointPallet { cells: (cells, cells), ..ZeroPointPallet::new(size, (u32::from(spec[1]), u32::from(spec[2])), rng) }
}

const BLISTER_SHEET: f32 = 0.0008;
const BLISTER_SKIRT: f32 = 0.006;
const BLISTER_DRAFT: f32 = 0.09;
pub const BLISTER_LAND: f32 = 0.008;
pub const BLISTER_MARGIN: f32 = 0.014;

pub fn blister_grid(spec: [u16; 4]) -> (u32, u32, Vec2) {
    let (size, pitch) = (Vec2::new(mm(spec[0]), mm(spec[1])), mm(spec[2]));
    let n = ((size - Vec2::splat(2.0 * BLISTER_MARGIN - BLISTER_LAND)) / pitch).floor().max(Vec2::ONE);
    let mouth = (size - Vec2::splat(2.0 * BLISTER_MARGIN) + Vec2::splat(BLISTER_LAND)) / n - Vec2::splat(BLISTER_LAND);
    (n.x as u32, n.y as u32, mouth)
}

pub fn blister_tray(spec: [u16; 4], rng: &mut Rng) -> BlisterTray {
    let (cols, rows, mouth) = blister_grid(spec);
    let pitch = mouth + Vec2::splat(BLISTER_LAND);
    let first = -0.5 * pitch * Vec2::new(cols as f32 - 1.0, rows as f32 - 1.0);
    let radius = (0.2 * mouth.min_element()).clamp(0.002, 0.008);
    let cavities = (0..cols)
        .flat_map(|c| (0..rows).map(move |r| (c, r)))
        .map(|(c, r)| BlisterCavity {
            mouth: RoundRect::new(first + pitch * Vec2::new(c as f32, r as f32), mouth, radius),
            depth: mm(spec[3]),
        })
        .collect();
    BlisterTray {
        size: Vec2::new(mm(spec[0]), mm(spec[1])),
        corner: 0.012,
        thickness: BLISTER_SHEET,
        skirt: BLISTER_SKIRT,
        draft: BLISTER_DRAFT,
        stacking: false,
        cavities,
        sheet: BlisterSheet::draw(rng),
    }
}

pub const FOAM_BORDER: f32 = 0.012;
pub const FOAM_WEB: f32 = 0.012;
pub const FOAM_FLOOR: f32 = 0.008;

pub fn foam_grid(spec: [u16; 4]) -> (u32, u32, Vec2) {
    let (cols, rows) = (u32::from(spec[3] / 16).max(1), u32::from(spec[3] % 16).max(1));
    let size = Vec2::new(mm(spec[0]), mm(spec[1]));
    let n = Vec2::new(cols as f32, rows as f32);
    let pocket = (size - Vec2::splat(2.0 * FOAM_BORDER) + Vec2::splat(FOAM_WEB)) / n - Vec2::splat(FOAM_WEB);
    (cols, rows, pocket)
}

pub fn foam_insert(spec: [u16; 4], rng: &mut Rng) -> FoamInsert {
    let (cols, rows, pocket) = foam_grid(spec);
    let height = mm(spec[2]);
    let pitch = pocket + Vec2::splat(FOAM_WEB);
    let first = -0.5 * pitch * Vec2::new(cols as f32 - 1.0, rows as f32 - 1.0);
    let cutouts = (0..cols)
        .flat_map(|c| (0..rows).map(move |r| (c, r)))
        .map(|(c, r)| Cutout {
            outline: Outline::Rect { size: pocket, radius: 0.004 },
            center: first + pitch * Vec2::new(c as f32, r as f32),
            depth: height - FOAM_FLOOR,
            notches: Vec::new(),
            notch_radius: 0.0,
        })
        .collect();
    FoamInsert { size: Vec2::new(mm(spec[0]), mm(spec[1])), height, cutouts, ..FoamInsert::sample(rng) }
}

pub const BIN_WALL: f32 = 0.002;
pub const BIN_DRAFT: f32 = 0.035;
pub const BIN_FRONT: f32 = 0.28;

pub fn parts_bin(spec: [u16; 4], rng: &mut Rng) -> PartsBin {
    let tray = spec[3] >= 256;
    let code = spec[3].saturating_sub(256);
    let flare = 2.0 * mm(spec[1]) * BIN_DRAFT.tan();
    PartsBin {
        tray,
        width: mm(spec[0]) - flare,
        height: mm(spec[1]),
        length: mm(spec[2]) - flare,
        wall: BIN_WALL,
        draft: BIN_DRAFT,
        corner: 0.005,
        edge: 0.003,
        dividers: if tray { u32::from(code / 16) } else { 0 },
        lengthwise: tray && code % 2 == 1,
        front: Some(BIN_FRONT),
        ..PartsBin::sample(rng)
    }
}

pub fn levelling_foot(spec: [u16; 4], rng: &mut Rng) -> LevellingFoot {
    LevellingFoot::with_size(f32::from(spec[0]), f32::from(spec[1]), f32::from(spec[2]), spec[3] == 1, rng)
        .expect("a metric spindle of 8 to 24 mm")
}

pub fn castor(spec: [u16; 4], rng: &mut Rng) -> Castor {
    let swivel = spec[1] == 1;
    let mut c = Castor::with_diameter(f32::from(spec[0]), rng);
    (c.swivel, c.brake, c.mount) = (swivel, swivel && c.brake, CastorMount::Plate { slots: false });
    c
}

pub fn castor_height(spec: [u16; 4]) -> f32 {
    let c = castor(spec, &mut Rng::new(0));
    let rivet = if c.swivel { 0.4 * (0.05 * f32::from(spec[0]) + 4.0) * 0.001 + 0.0001 } else { 0.0 };
    c.mount_height() + rivet
}

pub fn profile(spec: [u16; 4], rng: &mut Rng) -> Extrusion {
    let system = SlotSystem::series(f32::from(spec[0])).expect("a slot system");
    Extrusion::new(Profile::new(system, u32::from(spec[1]).clamp(1, 2)), mm(spec[2]), rng)
}

pub fn corner_bracket(spec: [u16; 4], rng: &mut Rng) -> CornerBracket {
    let system = SlotSystem::series(f32::from(spec[0])).expect("a slot system");
    CornerBracket { double: spec[1] == 1, ..CornerBracket::sample_for(system, rng) }
}

pub fn control_cabinet(spec: [u16; 4]) -> ControlCabinet {
    ControlCabinet::new(mm(spec[0]), mm(spec[1]), mm(spec[2]), spec[3] == 1)
}

pub const CABINET_DOORS: f32 = 0.036;
pub const CABINET_SIDES: f32 = 0.009;

pub fn cabinet_size(spec: [u16; 4]) -> Vec3 {
    let c = control_cabinet(spec);
    Vec3::new(c.frame.width + 2.0 * CABINET_SIDES, c.height(), c.frame.depth + CABINET_DOORS)
}

pub fn build(fit: Fit, rng: &mut Rng) -> (Part, Quat) {
    let spec = fit.spec;
    let hanging = Quat::from_rotation_x(PI);
    match fit.kind {
        FitKind::FixturePlate => (fixture_plate(spec, rng).build(rng), Quat::IDENTITY),
        FitKind::LocatingPin => (locating_pin(spec, rng).build(rng), Quat::IDENTITY),
        FitKind::RestButton => (rest_button(spec, rng).build(rng), Quat::IDENTITY),
        FitKind::TSlotPallet => (t_slot_pallet(spec).build(rng), Quat::IDENTITY),
        FitKind::ZeroPointPallet => (zero_point_pallet(spec, rng).build(rng), Quat::IDENTITY),
        FitKind::BlisterTray => (blister_tray(spec, rng).build(rng), Quat::IDENTITY),
        FitKind::FoamInsert => (foam_insert(spec, rng).build(rng), Quat::IDENTITY),
        FitKind::PartsBin => (parts_bin(spec, rng).build(rng), Quat::IDENTITY),
        FitKind::LevellingFoot => (levelling_foot(spec, rng).build(rng), hanging),
        FitKind::Castor => (castor(spec, rng).build(rng), hanging),
        FitKind::Profile => (profile(spec, rng).build(rng), Quat::IDENTITY),
        FitKind::CornerBracket => (corner_bracket(spec, rng).build(rng), Quat::IDENTITY),
        FitKind::ControlCabinet => (control_cabinet(spec).build(rng), Quat::IDENTITY),
    }
}

pub const BINS: &[[u16; 3]] = &[[103, 75, 165], [150, 125, 235], [150, 130, 300], [210, 200, 350], [210, 200, 500], [300, 200, 500]];

const DIVIDED: &[[u16; 3]] = &[[300, 50, 200], [400, 75, 300], [300, 75, 200]];

pub fn stock(rng: &mut Rng) -> Vec<Fit> {
    let fit = |kind: FitKind, spec: [u16; 4]| Fit { kind, spec };
    let mut fits = Vec::new();
    let plates: [(&[u16], [f32; 4]); 3] =
        [(&[25, 40, 50], [0.24, 0.29, 0.18, 0.24]), (&[40, 50], [0.38, 0.46, 0.28, 0.34]), (&[50], [0.52, 0.6, 0.36, 0.44])];
    let mut dowels = Vec::new();
    for (pitches, [x0, x1, z0, z1]) in plates {
        let pitch = *rng.choose(pitches);
        let size = Vec2::new(rng.range(&(x0..x1)), rng.range(&(z0..z1)));
        fits.push(fit(FitKind::FixturePlate, plate_within(pitch, size)));
        let d = plate_holes(pitch).1 as u16;
        if !dowels.contains(&d) {
            dowels.push(d);
            fits.push(fit(FitKind::LocatingPin, [d, 0, 0, 0]));
        }
    }
    let button = *rng.choose(&[12u16, 16, 20]);
    fits.push(fit(FitKind::RestButton, [button, button / 2, 0, 0]));
    let &(bolt, pitch, slots) = rng.choose(&[(12u16, 80u16, 6u16), (16, 100, 5), (12, 63, 7), (20, 125, 4), (16, 80, 6)]);
    fits.push(fit(FitKind::TSlotPallet, [bolt, pitch, slots, 0]));
    let (size, cells) = *rng.choose(&[(1u16, 9u16), (1, 9), (2, 11)]);
    fits.push(fit(FitKind::ZeroPointPallet, [size, 2, 2, cells]));
    for (l, w) in [(596u16, 396u16), (396, 296), (297, 197)] {
        let pitch = to_mm(rng.range(&(0.045..0.09)));
        let depth = to_mm(rng.range(&(0.01..0.025)).min(0.4 * mm(pitch)));
        fits.push(fit(FitKind::BlisterTray, [l, w, pitch, depth]));
    }
    for (l, w) in [(396u16, 296u16), (560, 380)] {
        let pitch = rng.range(&(0.06..0.11));
        let cells = |s: u16| ((mm(s) / pitch) as u16).clamp(2, 9);
        fits.push(fit(FitKind::FoamInsert, [l, w, to_mm(rng.range(&(0.025..0.04))), cells(l) * 16 + cells(w)]));
    }
    let mut trays: Vec<[u16; 3]> = super::industrial::TRAYS.to_vec();
    rng.shuffle(&mut trays);
    for &tray in &trays[..2] {
        let (size, height) = foam_for_tray(tray);
        fits.push(fit(FitKind::FoamInsert, [size[0], size[1], height, (2 + rng.below(3) as u16) * 16 + 1 + rng.below(3) as u16]));
    }
    for b in BINS {
        fits.push(fit(FitKind::PartsBin, [b[0], b[1], b[2], 0]));
    }
    let mut divided = DIVIDED.to_vec();
    rng.shuffle(&mut divided);
    for t in &divided[..2] {
        fits.push(fit(FitKind::PartsBin, [t[0], t[1], t[2], 256 + (1 + rng.below(3) as u16) * 16 + u16::from(rng.chance(0.5))]));
    }
    for d in [10u16, 12] {
        let bases = LevellingFoot::bases(f32::from(d));
        let base = bases[rng.below(2)] as u16;
        fits.push(fit(FitKind::LevellingFoot, [d, base, *rng.choose(&[4 * d, 5 * d]), u16::from(rng.chance(0.6))]));
    }
    let mut wheels = vec![75u16, 80, 100, 125];
    rng.shuffle(&mut wheels);
    for &wheel in &wheels[..2] {
        fits.push(fit(FitKind::Castor, [wheel, 1, 0, 0]));
    }
    let mut lengths = vec![(rng.range(&(0.2..0.32)) * 100.0).round() as u16 * 10];
    lengths.extend((0..2).map(|_| (rng.range(&(0.6..0.9)) * 100.0).round() as u16 * 10));
    for l in lengths {
        fits.push(fit(FitKind::Profile, [40, 1, l, 0]));
    }
    fits.push(fit(FitKind::CornerBracket, [40, u16::from(rng.chance(0.3)), 0, 0]));
    fits.push(fit(FitKind::ControlCabinet, [800, *rng.choose(&[1100, 1250, 1400]), 600, 0]));
    for width in [600, 800, 1200] {
        let (height, depth) = (*rng.choose(&[1900u16, 2000, 2100]), *rng.choose(&[400u16, 500, 600]));
        fits.push(fit(FitKind::ControlCabinet, [width, height, depth, u16::from(rng.chance(0.25))]));
    }
    fits
}

pub fn foam_for_tray(size: [u16; 3]) -> ([u16; 2], u16) {
    let tray = super::industrial::kitting_tray(size, &mut Rng::new(0));
    let inner = tray.inner() - Vec2::splat(0.002);
    ([to_mm(inner.x), to_mm(inner.y)], to_mm(tray.height - tray.floor() - 0.008))
}

#[allow(clippy::too_many_arguments)]
pub fn pocket_walls(inner: Vec2, cols: u32, rows: u32, pocket: Vec2, web: f32, thick: f32, y0: f32, y1: f32) -> Vec<(Vec3, Vec3)> {
    let (h, t) = (inner * 0.5, thick * 0.5);
    let mut out = Vec::new();
    for i in 0..=cols {
        let x = (-h.x + i as f32 * (pocket.x + web) - 0.5 * web).clamp(-h.x - t, h.x + t);
        out.push((Vec3::new(x - t, y0, -h.y - t), Vec3::new(x + t, y1, h.y + t)));
    }
    for k in 0..=rows {
        let z = (-h.y + k as f32 * (pocket.y + web) - 0.5 * web).clamp(-h.y - t, h.y + t);
        out.push((Vec3::new(-h.x - t, y0, z - t), Vec3::new(h.x + t, y1, z + t)));
    }
    out
}

pub fn foam_walls(spec: [u16; 4]) -> Vec<(Vec3, Vec3)> {
    let (cols, rows, pocket) = foam_grid(spec);
    let inner = Vec2::new(mm(spec[0]), mm(spec[1])) - Vec2::splat(2.0 * FOAM_BORDER);
    pocket_walls(inner, cols, rows, pocket, FOAM_WEB, FOAM_WEB, FOAM_FLOOR, mm(spec[2]))
}

pub fn is_tray(spec: [u16; 4]) -> bool {
    spec[3] >= 256
}

pub fn bin_like(bins: &[[u16; 4]], size: Vec3) -> Option<[u16; 4]> {
    let mine = |b: &&[u16; 4]| {
        !is_tray(**b) && (mm(b[0]) - size.x).abs() < 0.008 && (mm(b[1]) - size.y).abs() < 0.008 && (mm(b[2]) - size.z).abs() < 0.008
    };
    bins.iter().find(mine).copied()
}

pub fn profile_within(profiles: &[[u16; 4]], lengths: std::ops::Range<f32>) -> Option<([u16; 4], f32)> {
    profiles.iter().filter(|p| p[0] == 40 && p[1] == 1 && lengths.contains(&mm(p[2]))).map(|&p| (p, mm(p[2]))).next()
}

pub fn bracket_mount(spec: [u16; 4], corner: glam::Affine3A) -> (glam::Affine3A, Vec2, f32) {
    let b = corner_bracket(spec, &mut Rng::new(0));
    let (leg, (_, key), width) = (b.leg(), b.tongue(), b.width());
    let pose = corner * glam::Affine3A::from_translation(Vec3::new(0.5 * (leg - key), -key, 0.0));
    (pose, Vec2::new(0.5 * (leg + key), 0.5 * width) + Vec2::splat(0.002), leg + key + 0.002)
}

pub fn plate_pitch(plate: &FixturePlate) -> f32 {
    match plate.pattern {
        PlatePattern::Modular { pitch, .. } | PlatePattern::Welding { pitch, .. } => pitch * 0.001,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn models_have_the_shape_stages_assume() {
        let mut rng = Rng::new(5);
        let close = |a: f32, b: f32, what: &str, fit: &Fit| assert!((a - b).abs() < 0.0015, "{fit:?}: {what} {a} vs {b}");
        for fit in stock(&mut rng) {
            let (part, _) = build(fit, &mut rng);
            let b = part.bounds();
            let (size, any) = (b.max - b.min, &mut Rng::new(0));
            match fit.kind {
                FitKind::FixturePlate => {
                    let p = fixture_plate(fit.spec, any);
                    close(size.x, p.size().x, "length", &fit);
                    close(size.z, p.size().y, "width", &fit);
                    close(b.max.y, p.top(), "top", &fit);
                }
                FitKind::LocatingPin => {
                    let p = locating_pin(fit.spec, any);
                    close(b.min.y, -p.shank_length(), "shank", &fit);
                    close(b.max.y, p.tip(), "tip", &fit);
                }
                FitKind::RestButton => {
                    let p = rest_button(fit.spec, any);
                    close(b.min.y, -p.shank().1 * 0.001, "shank", &fit);
                    close(b.max.y, p.top(), "top", &fit);
                }
                FitKind::TSlotPallet => close(size.x, t_slot_pallet(fit.spec).width(), "side", &fit),
                FitKind::ZeroPointPallet => close(size.x, zero_point_pallet(fit.spec, any).outline().x, "side", &fit),
                FitKind::BlisterTray => {
                    let t = blister_tray(fit.spec, any);
                    assert!(size.x >= t.size.x && size.x < t.size.x + 0.0105, "{fit:?}: length {} vs {}", size.x, t.size.x);
                    close(b.max.y, t.top(), "top", &fit);
                }
                FitKind::FoamInsert => {
                    close(size.x, mm(fit.spec[0]), "length", &fit);
                    close(size.y, mm(fit.spec[2]), "height", &fit);
                }
                FitKind::PartsBin => {
                    close(b.min.y, 0.0, "floor", &fit);
                    close(b.max.y, mm(fit.spec[1]), "rim", &fit);
                    assert!(size.x < mm(fit.spec[0]) + 0.007 && size.z < mm(fit.spec[2]) + 0.013, "{fit:?}: footprint {size}");
                }
                FitKind::LevellingFoot => close(b.max.y, levelling_foot(fit.spec, any).top(), "spindle's end", &fit),
                FitKind::Castor => close(b.max.y, castor_height(fit.spec), "head", &fit),
                FitKind::Profile => close(size.y, mm(fit.spec[2]), "length", &fit),
                FitKind::CornerBracket => close(b.max.y, corner_bracket(fit.spec, any).leg(), "leg", &fit),
                FitKind::ControlCabinet => {
                    let s = cabinet_size(fit.spec);
                    assert!((size.x - s.x).abs() < 0.005, "{fit:?}: width {} vs {}", size.x, s.x);
                    close(size.y, s.y, "height", &fit);
                    assert!((size.z - s.z).abs() < 0.006, "{fit:?}: depth {} vs {}", size.z, s.z);
                }
            }
        }
    }

    #[test]
    fn plates_fit_within_the_size_asked() {
        for pitch in [25, 40, 50] {
            for size in [Vec2::new(0.24, 0.18), Vec2::new(0.45, 0.33), Vec2::new(0.6, 0.44)] {
                let p = fixture_plate(plate_within(pitch, size), &mut Rng::new(0)).size();
                assert!(p.x <= size.x + 1e-4 && p.y <= size.y + 1e-4, "{pitch} in {size}: {p}");
            }
        }
    }
}
