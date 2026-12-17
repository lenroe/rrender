use std::f32::consts::FRAC_PI_2;

use glam::{Affine3A, Quat, Vec2, Vec3};
use rrender_model::Rng;

use super::BUDGET;
use crate::assembly::{Assembly, Dressing};
use crate::cabling::Cable;
use crate::families::electronics::{
    BGA, BgaIc, CHIP_SIZES, ChipPassive, GULL_WING, LEADLESS, LeadlessIc, PackageOutline, SmallDiscrete, SmallStyle, SmdIc, Tantalum,
};
use crate::families::packaging::{CarrierTape, JedecTray, Seat, TapeReel, TrayPackage, Winding};
use crate::metric::MM;
use crate::{Part, mesh};

fn tray_ic(rng: &mut Rng) -> (Part, TrayPackage) {
    let (part, name, o, seat): (Part, &'static str, PackageOutline, Seat) = match rng.below(10) {
        0..=4 => {
            let rows: Vec<_> = GULL_WING
                .iter()
                .filter(|r| ["LQFP", "TQFP", "PQFP", "TSOP", "PLCC"].iter().any(|p| r.name.starts_with(p)))
                .copied()
                .collect();
            let ic = SmdIc::with(*rng.choose(&rows), rng);
            let seat = if ic.package.name.starts_with("PLCC") { Seat::Flat } else { Seat::Pedestal };
            (ic.build(rng), ic.package.name, ic.outline(), seat)
        }
        5..=7 => {
            let ic = LeadlessIc::with(*rng.choose(&LEADLESS[3..]), rng);
            (ic.build(rng), ic.package.name, ic.outline(), Seat::Flat)
        }
        _ => {
            let ic = BgaIc::with(*rng.choose(&BGA), rng);
            (ic.build(rng), ic.package.name, ic.outline(), Seat::Ledge)
        }
    };
    let standoff = if seat == Seat::Flat { 0.0 } else { o.standoff };
    (part, TrayPackage { name, body: o.body, span: o.span, height: o.height, standoff, seat })
}

fn filled_tray(ic: &TrayPackage, limit: usize, rng: &mut Rng) -> (JedecTray, Vec<Affine3A>) {
    let tray = JedecTray::for_package(*ic, rng);
    let turn = if tray.package.span != ic.span { Quat::from_rotation_y(-FRAC_PI_2) } else { Quat::IDENTITY };
    let frames = tray.pockets().into_iter().take(limit).map(|p| Affine3A::from_rotation_translation(turn, p)).collect();
    (tray, frames)
}

pub fn chip_tray(rng: &mut Rng) -> Assembly {
    let (ic, package) = tray_ic(rng);
    let limit = BUDGET / ic.triangle_count().max(1);
    let (tray, frames) = filled_tray(&package, limit, rng);
    let mut a =
        Assembly::new("chip_tray", format!("JEDEC tray of {} × {} ({}×{} pockets)", frames.len(), ic.name, tray.matrix.0, tray.matrix.1));
    let t = a.part(tray.build(rng));
    let base = a.place(t, Affine3A::IDENTITY, &[]);
    let chip = a.part(ic);
    for m in a.place_all(chip, &frames, &[base]) {
        a.uncollided(m);
    }
    a
}

fn strap_path(size: Vec2, t: f32, x: f32, rng: &mut Rng) -> Vec<Vec3> {
    let loop2 = mesh::densify(&mesh::rounded_rect(size + Vec2::splat(t + 0.2 * MM), 1.5 * MM + 0.5 * t), 4.0 * MM, true);
    let skew = rng.range(&(-0.04..0.04));
    let slack = rng.range(&(0.0..1.5)) * MM;
    let mut path: Vec<Vec3> = loop2
        .iter()
        .map(|p| {
            let bow = if p.x > 0.0 { slack * (1.0 - (2.0 * p.y / size.y).powi(2)).max(0.0) } else { 0.0 };
            Vec3::new(x + skew * p.y, 0.5 * size.x + p.x + bow, p.y)
        })
        .collect();
    path.push(path[0]);
    path
}

pub fn tray_stack(rng: &mut Rng) -> Assembly {
    let (ic, package) = tray_ic(rng);
    let filled = rng.count(&(2..6)) as usize;
    let cover = rng.chance(0.75);
    let tris = ic.triangle_count().max(1);
    let (tray, frames) = filled_tray(&package, usize::MAX, rng);
    let pitch = tray.stack_pitch();
    let trays = filled + cover as usize;
    let tray_part = tray.build(rng);
    let budget = BUDGET.saturating_sub(trays * tray_part.triangle_count());
    let on_top = frames.len().min(budget / 2 / tris);
    let under = frames.len().min((budget - on_top * tris) / (filled - 1) / tris);
    let mut a = Assembly::new(
        "tray_stack",
        format!("Stack of {trays} JEDEC trays of {}, {} pockets each{}", ic.name, frames.len(), if cover { ", covered" } else { "" }),
    );
    let t = a.part(tray_part);
    let chip = a.part(ic);
    let mut below: Vec<usize> = Vec::new();
    let mut stack = Vec::new();
    for k in 0..trays {
        let lift = Affine3A::from_translation(Vec3::Y * (k as f32 * pitch));
        let top = a.place(t, lift, &below);
        stack.push(top);
        below = vec![top];
        let count = if k + 1 == filled {
            on_top
        } else if k < filled {
            under
        } else {
            0
        };
        let held: Vec<Affine3A> = frames[..count].iter().map(|&at| lift * at).collect();
        for m in a.place_all(chip, &held, &[top]) {
            a.uncollided(m);
            below.push(m);
        }
    }
    if rng.chance(0.6) {
        let height = (trays - 1) as f32 * pitch + tray.height;
        let band = rng.range(&(9.0..16.0)) * MM;
        let t = rng.range(&(0.5..0.8)) * MM;
        let color = *rng.choose(&[Vec3::new(0.8, 0.8, 0.78), Vec3::splat(0.03), Vec3::new(0.8, 0.6, 0.05), Vec3::new(0.05, 0.2, 0.55)]);
        let strap = Cable::strap(band, t, color);
        let mut part = Part::new("dressing", format!("PP strapping band {:.0}×{:.1} mm", band / MM, t / MM));
        let x = rng.range(&(0.22..0.34)) * JedecTray::LENGTH;
        for side in [-1.0f32, 1.0] {
            let at = side * x + rng.range(&(-6.0..6.0)) * MM;
            strap.add(&mut part, &strap_path(Vec2::new(height, JedecTray::WIDTH), t, at, rng), Vec3::X, rng);
        }
        a.dress(Dressing::new(part, &stack));
    }
    a
}

fn tape_part(rng: &mut Rng) -> (Part, PackageOutline, bool) {
    match rng.below(6) {
        0 => {
            let rows: Vec<_> = GULL_WING.iter().filter(|r| r.span_x < 16.0).copied().collect();
            let ic = SmdIc::with(*rng.choose(&rows), rng);
            (ic.build(rng), ic.outline(), false)
        }
        1 => {
            let ic = LeadlessIc::with(*rng.choose(&LEADLESS), rng);
            (ic.build(rng), ic.outline(), false)
        }
        2 | 3 => {
            let style = *rng.choose(&[
                SmallStyle::Sot23(3),
                SmallStyle::Sot23(5),
                SmallStyle::Sot23(6),
                SmallStyle::Sot89,
                SmallStyle::Sod123,
                SmallStyle::Sma(1),
            ]);
            let d = SmallDiscrete::new(style, rng);
            (d.build(rng), d.outline(), false)
        }
        4 => {
            let size = rng.choose(&CHIP_SIZES[..CHIP_SIZES.len().min(5)]).code;
            let c = if rng.chance(0.5) { ChipPassive::resistor(size, rng) } else { ChipPassive::capacitor(size, rng) };
            (c.build(rng), c.outline(), true)
        }
        _ => {
            let c = Tantalum::sample(rng);
            (c.build(rng), c.outline(), false)
        }
    }
}

pub fn tape_and_reel(rng: &mut Rng) -> Assembly {
    let (component, outline, paper) = tape_part(rng);
    let size = Vec3::new(outline.span.x, outline.height, outline.span.y);
    let mut tape = CarrierTape::for_part(size, paper && rng.chance(0.7), rng);
    let reel = TapeReel::for_tape(tape.width, rng);
    let r = 0.5 * reel.diameter;
    let core = reel.core();
    let outer = core + rng.range(&(0.15..0.9)) * (r - 6.0 * MM - core);
    tape.wound = Some(Winding { core, outer });
    let rim = (r * r - outer * outer).sqrt();
    tape.pockets = (((rim + rng.range(&(15.0..70.0)) * MM) / tape.pitch).ceil() as u32).max(3);
    let loaded =
        (((rim * rng.range(&(0.5..1.05))) / tape.pitch) as u32).min(tape.pockets).min((BUDGET / component.triangle_count().max(1)) as u32);
    let mut a = Assembly::new(
        "tape_and_reel",
        format!("Reel {:.0} mm of {:.0} mm tape with {}", reel.diameter / MM, tape.width / MM, component.name),
    );
    let reel_part = a.part(reel.build(rng));
    let base = a.place(reel_part, Affine3A::IDENTITY, &[]);
    let roll_at = Affine3A::from_translation(Vec3::Y * (reel.floor() + 0.5 * (reel.inside - tape.width)));
    for _ in 0..8 {
        tape.curl = [rng.range(&(-0.5..0.9)), rng.range(&(-0.8..1.2))].map(|k| k / outer);
        let tip = tape.pocket(tape.pockets - 1).translation;
        if Vec2::new(tip.x, tip.z).length() > r + 10.0 * MM {
            break;
        }
        tape.curl = [0.0; 2];
    }
    let mut roll = tape.build(rng);
    roll.transform(roll_at);
    a.dress(Dressing::new(roll, &[base]));
    let c = a.part(component);
    let pockets: Vec<Affine3A> = (0..loaded).map(|i| roll_at * tape.pocket(i)).collect();
    for m in a.place_all(c, &pockets, &[base]) {
        a.uncollided(m);
    }
    a
}
