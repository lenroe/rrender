use std::f32::consts::PI;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use super::{Print, ink_on, ral, slotted_head};
use crate::mesh::{Corner, cylinder, densify, plate_xz, radial, revolve, rounded, rounded_box, segments_for};
use crate::metric::MM;
use crate::{Joint, Part, finish, hull};

pub const PANEL_HOLE: f32 = 22.3 * MM;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Signal {
    Green,
    Red,
    Black,
    White,
    Yellow,
    Blue,
}

impl Signal {
    pub fn sample(rng: &mut Rng) -> Self {
        use Signal::*;
        *rng.choose(&[Green, Red, Black, White, Yellow, Blue])
    }

    pub fn name(self) -> &'static str {
        match self {
            Signal::Green => "green",
            Signal::Red => "red",
            Signal::Black => "black",
            Signal::White => "white",
            Signal::Yellow => "yellow",
            Signal::Blue => "blue",
        }
    }

    pub fn rgb(self) -> Vec3 {
        match self {
            Signal::Green => Vec3::new(0.02, 0.35, 0.06),
            Signal::Red => ral::RED,
            Signal::Black => ral::BLACK,
            Signal::White => ral::WHITE,
            Signal::Yellow => ral::YELLOW,
            Signal::Blue => ral::BLUE,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BezelStyle {
    Chrome,
    Black,
    Square,
}

#[derive(Clone, Copy, Debug)]
pub struct PanelMount {
    pub bezel: BezelStyle,
    pub bezel_height: f32,
    pub panel: f32,
}

impl PanelMount {
    pub fn sample(rng: &mut Rng) -> Self {
        let bezel = if rng.chance(0.4) {
            BezelStyle::Chrome
        } else if rng.chance(0.25) {
            BezelStyle::Square
        } else {
            BezelStyle::Black
        };
        Self { bezel, bezel_height: rng.range(&(5.0..9.0)) * MM, panel: rng.range(&(2.0..6.0)) * MM }
    }
}

fn body(part: &mut Part, rng: &mut Rng, mount: &PanelMount, blocks: u32, lamp: bool, base: f32) -> (f32, f32) {
    let mm = MM;
    let metal = mount.bezel == BezelStyle::Chrome;
    let square = mount.bezel == BezelStyle::Square;
    let bezel_m = part.material(if metal { finish::chrome(rng) } else { finish::molded_batch(rng, ral::BLACK) });
    let bezel_h = mount.bezel_height;
    let r = rng.range(&(14.5..15.2)) * mm;
    let inner = 12.0 * mm;
    if square {
        let half = r;
        let ring = plate_xz(
            &crate::mesh::rounded_rect(Vec2::splat(2.0 * half), 2.0 * mm),
            &[crate::mesh::circle(inner, 64)],
            base,
            base + bezel_h,
            0.8 * mm,
        );
        part.add(bezel_m, &ring);
        part.hull(hull::cuboid(Vec3::new(-half, base, -half), Vec3::new(half, base + bezel_h, half)));
    } else {
        let profile = rounded(
            &[
                Vec2::new(inner, base),
                Vec2::new(r, base),
                Vec2::new(r, base + 0.4 * bezel_h),
                Vec2::new(inner + 1.0 * mm, base + bezel_h),
                Vec2::new(inner, base + bezel_h),
            ],
            &[Corner::Sharp, Corner::Sharp, Corner::Fillet(0.5 * bezel_h), Corner::Fillet(0.6 * mm), Corner::Sharp],
            true,
        );
        part.add(bezel_m, &crate::mesh::revolve_closed(&profile, segments_for(r)));
        part.hulls(hull::ring(inner, r, base, base + bezel_h, 4));
    }
    let dark = part.material(finish::molded_batch(rng, Vec3::splat(0.05)));
    let gap = mount.panel;
    part.add(dark, &cylinder(11.0 * mm, -gap - 1.0 * mm, 0.2 * mm, 0.3 * mm, 48));
    part.hull(hull::cylinder(11.0 * mm, -gap, 0.0));
    let holder_color = if rng.chance(0.6) { ral::BLACK } else { Vec3::splat(0.25) };
    let holder_m = part.material(finish::molded_batch(rng, holder_color));
    let (hw, hd, hh) = (rng.range(&(38.0..44.0)) * mm, rng.range(&(28.0..32.0)) * mm, rng.range(&(8.0..12.0)) * mm);
    let top = -gap;
    let (min, max) = (Vec3::new(-0.5 * hw, top - hh, -0.5 * hd), Vec3::new(0.5 * hw, top, 0.5 * hd));
    part.add(holder_m, &rounded_box(min, max, 1.5 * mm));
    part.hull(hull::cuboid(min, max));
    let screw_m = part.material(finish::zinc_plated(rng));
    part.add(
        screw_m,
        &slotted_head(2.5 * mm, 1.5 * mm, true).transformed(
            Affine3A::from_translation(Vec3::new(0.0, top - 0.5 * hh, 0.5 * hd - 0.3 * mm)) * Affine3A::from_rotation_x(PI / 2.0),
        ),
    );
    let block_color = *rng.choose(&[ral::BLACK, ral::LIGHT_GRAY, ral::WHITE, ral::GRAY]);
    let block_m = part.material(finish::molded_batch(rng, block_color));
    let hole_m = part.material(Material::plastic(Vec3::splat(0.015), 0.8));
    let bw = hw / 3.0 - 0.6 * mm;
    let bh = rng.range(&(28.0..38.0)) * mm;
    let y0 = top - hh;
    let slots: Vec<usize> = match blocks + lamp as u32 {
        1 => vec![1],
        2 => vec![0, 2],
        _ => vec![0, 1, 2],
    };
    for (k, &slot) in slots.iter().enumerate() {
        let x = -0.5 * hw + (slot as f32 + 0.5) * hw / 3.0;
        let (min, max) =
            (Vec3::new(x - 0.5 * bw, y0 - bh, -0.5 * hd + 1.0 * mm), Vec3::new(x + 0.5 * bw, y0 + 0.5 * mm, 0.5 * hd - 1.0 * mm));
        let is_lamp = lamp && k == slots.len() / 2;
        let m = if is_lamp { holder_m } else { block_m };
        part.add(m, &rounded_box(min, max, 1.0 * mm));
        part.hull(hull::cuboid(min, max));
        if is_lamp {
            continue;
        }
        let make = rng.chance(0.6);
        let (first, mark) = if make { (format!("{}3", k + 1), ral::GREEN * 1.5) } else { (format!("{}1", k + 1), ral::RED) };
        let second = format!("{}{}", k + 1, if make { 4 } else { 2 });
        let ink = ink_on(block_color);
        for s in [-1.0f32, 1.0] {
            let face = Vec2::new(bw - 1.0 * mm, bh - 1.0 * mm);
            let mut print = Print::new(face);
            let yc = y0 - 0.5 * bh + 0.25 * mm;
            for (y, label) in [(y0 - 0.3 * bh, &first), (y0 - 0.75 * bh, &second)] {
                print.text(Vec2::new(0.0, y - yc + 4.4 * mm), 1.4 * mm, 0.8 * bw, label, ink);
            }
            print.text(Vec2::new(0.0, y0 - 0.52 * bh - yc), 1.3 * mm, 0.8 * bw, if make { "NO" } else { "NC" }, ink);
            print.rect(Vec2::new(-0.3 * bw, 0.5 * face.y - 1.8 * mm), Vec2::new(0.3 * bw, 0.5 * face.y - 0.6 * mm), mark);
            let at = Affine3A::from_translation(Vec3::new(x, yc, s * max.z)) * Affine3A::from_rotation_y(if s > 0.0 { 0.0 } else { PI });
            print.add(part, at, rng);
        }
        for s in [-1.0f32, 1.0] {
            for y in [y0 - 0.3 * bh, y0 - 0.75 * bh] {
                let z = s * max.z;
                let (za, zb) = ((z - s * 0.4 * mm).min(z + s * 0.02 * mm), (z - s * 0.4 * mm).max(z + s * 0.02 * mm));
                part.add(
                    hole_m,
                    &crate::mesh::cuboid(Vec3::new(x - 0.35 * bw, y - 3.0 * mm, za), Vec3::new(x + 0.35 * bw, y + 3.0 * mm, zb)),
                );
                let head = slotted_head(0.3 * bw, 1.2 * mm, true);
                part.add(
                    screw_m,
                    &head.transformed(
                        Affine3A::from_translation(Vec3::new(x, y, z - s * 1.1 * mm)) * Affine3A::from_rotation_x(s * PI / 2.0),
                    ),
                );
            }
        }
    }
    (base + bezel_h, inner)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ButtonStyle {
    Flush,
    Extended,
    Mushroom,
    Illuminated,
    IndicatorLamp,
}

impl ButtonStyle {
    pub fn name(self) -> &'static str {
        match self {
            ButtonStyle::Flush => "flush",
            ButtonStyle::Extended => "extended",
            ButtonStyle::Mushroom => "mushroom",
            ButtonStyle::Illuminated => "illuminated",
            ButtonStyle::IndicatorLamp => "indicator lamp",
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Pushbutton {
    pub style: ButtonStyle,
    pub color: Signal,
    pub blocks: u32,
    pub mount: PanelMount,
}

impl Pushbutton {
    pub fn sample(rng: &mut Rng) -> Self {
        use ButtonStyle::*;
        let style = *rng.choose(&[Flush, Flush, Extended, Mushroom, Illuminated, IndicatorLamp]);
        let color = Signal::sample(rng);
        let blocks = if style == IndicatorLamp { 0 } else { rng.count(&(1..3)) };
        Self { style, color, blocks, mount: PanelMount::sample(rng) }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        button(self, rng)
    }
}

pub fn pushbutton(rng: &mut Rng) -> Part {
    Pushbutton::sample(rng).build(rng)
}

fn button(s: &Pushbutton, rng: &mut Rng) -> Part {
    let style = s.style.name();
    let (color_name, color) = (s.color.name(), s.color.rgb());
    let lit = style == "illuminated" || style == "indicator lamp";
    let blocks = s.blocks;
    let mut part = Part::new(
        "pushbutton",
        format!(
            "22 mm {} {color_name}{}",
            if style == "indicator lamp" { "indicator lamp".to_string() } else { format!("pushbutton, {style}") },
            if blocks > 0 { format!(", {blocks} contact block{}", if blocks > 1 { "s" } else { "" }) } else { String::new() }
        ),
    );
    let (bezel_h, inner) = body(&mut part, rng, &s.mount, blocks, lit, 0.0);
    let mm = MM;
    let r = inner - 0.4 * mm;
    let mut travel = (bezel_h - 2.8 * mm).min(4.0 * mm);
    let (profile, top) = match style {
        "mushroom" => {
            let mr = rng.range(&(19.0..21.0)) * mm;
            let stem = bezel_h + rng.range(&(3.0..6.0)) * mm;
            let h = rng.range(&(7.0..10.0)) * mm;
            travel = (bezel_h - 2.3 * mm).min(stem - bezel_h - 0.3 * mm).min(4.0 * mm);
            let pts = vec![
                Vec2::new(0.0, bezel_h - 2.0 * mm),
                Vec2::new(0.7 * r, bezel_h - 2.0 * mm),
                Vec2::new(0.7 * r, stem),
                Vec2::new(mr, stem),
                Vec2::new(mr, stem + 0.35 * h),
                Vec2::new(0.3 * mr, stem + h),
                Vec2::new(0.0, stem + h),
            ];
            let corners = [
                Corner::Sharp,
                Corner::Sharp,
                Corner::Fillet(1.0 * mm),
                Corner::Fillet(1.5 * mm),
                Corner::Fillet(0.4 * h),
                Corner::Fillet(2.0 * mr),
                Corner::Sharp,
            ];
            (rounded(&pts, &corners, false), stem + h)
        }
        "indicator lamp" => {
            let dome = rng.chance(0.5);
            let h = bezel_h + if dome { rng.range(&(4.0..7.0)) } else { rng.range(&(0.5..2.0)) } * mm;
            let pts = vec![Vec2::new(0.0, bezel_h - 3.0 * mm), Vec2::new(r, bezel_h - 3.0 * mm), Vec2::new(r, bezel_h), Vec2::new(0.0, h)];
            let corners = [Corner::Sharp, Corner::Sharp, Corner::Fillet(if dome { 6.0 } else { 1.0 } * mm), Corner::Sharp];
            (rounded(&pts, &corners, false), h)
        }
        _ => {
            let raise = if style == "extended" { rng.range(&(4.0..8.0)) } else { rng.range(&(-0.8..0.5)) } * mm;
            let h = bezel_h + raise;
            let pts = vec![Vec2::new(0.0, bezel_h - 2.5 * mm), Vec2::new(r, bezel_h - 2.5 * mm), Vec2::new(r, h), Vec2::new(0.0, h)];
            let corners = [Corner::Sharp, Corner::Sharp, Corner::Fillet(1.2 * mm), Corner::Sharp];
            (rounded(&pts, &corners, false), h)
        }
    };
    let link = if style == "indicator lamp" {
        0
    } else {
        part.joint("button", Joint::prismatic("push", 0, 0, Vec3::Y, -travel..0.0).spread(0.3).held())
    };
    let cap_m = if lit {
        part.material_on(link, Material { roughness: rng.range(&(0.3..0.5)), ..finish::clear_pc(rng, color.max(Vec3::splat(0.08)) * 1.4) })
    } else {
        part.material_on(link, finish::molded_batch(rng, color))
    };
    let rmax = profile.iter().map(|q| q.x).fold(0.0, f32::max);
    part.add(cap_m, &revolve(&profile, segments_for(rmax)));
    part.hull_on(link, hull::cylinder(rmax, bezel_h - 1.0 * mm, top));
    part
}

#[derive(Clone, Copy, Debug)]
pub struct SelectorSwitch {
    pub positions: u32,
    pub long: bool,
    pub color: Signal,
    pub blocks: u32,
    pub mount: PanelMount,
}

impl SelectorSwitch {
    pub fn sample(rng: &mut Rng) -> Self {
        let positions = *rng.choose(&[2, 3]);
        let long = rng.chance(0.3);
        let color = if rng.chance(0.7) { Signal::Black } else { Signal::sample(rng) };
        let blocks = rng.count(&(1..4));
        Self { positions, long, color, blocks, mount: PanelMount::sample(rng) }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        selector(self, rng)
    }
}

pub fn selector_switch(rng: &mut Rng) -> Part {
    SelectorSwitch::sample(rng).build(rng)
}

fn selector(s: &SelectorSwitch, rng: &mut Rng) -> Part {
    let SelectorSwitch { positions, long, blocks, .. } = *s;
    let (color_name, color) = (s.color.name(), s.color.rgb());
    let mut part = Part::new(
        "selector_switch",
        format!(
            "22 mm selector switch, {positions} positions, {} lever {color_name}, {blocks} contact block{}",
            if long { "long" } else { "short" },
            if blocks > 1 { "s" } else { "" }
        ),
    );
    let (bezel_h, inner) = body(&mut part, rng, &s.mount, blocks, false, 0.0);
    let mm = MM;
    let limits = if positions == 3 { -PI / 4.0..PI / 4.0 } else { -PI / 4.0..0.0 };
    let knob = part.joint("knob", Joint::revolute("turn", 0, 0, Vec3::Y, Vec3::ZERO, limits).held());
    let knob_m = part.material_on(knob, finish::molded_batch(rng, color));
    let base_r = inner - 0.4 * mm;
    let base_top = bezel_h + rng.range(&(1.0..3.0)) * mm;
    part.add(knob_m, &cylinder(base_r, bezel_h - 3.0 * mm, base_top, 1.0 * mm, segments_for(base_r)));
    let len = if long { rng.range(&(34.0..40.0)) * mm } else { 2.0 * base_r - 1.0 * mm };
    let (w, h) = (rng.range(&(6.0..8.0)) * mm, rng.range(&(9.0..13.0)) * mm);
    let outline = rounded(
        &[
            Vec2::new(-0.5 * len, base_top - 0.5 * mm),
            Vec2::new(0.5 * len, base_top - 0.5 * mm),
            Vec2::new(0.5 * len, base_top + 0.6 * h),
            Vec2::new(0.4 * len, base_top + h),
            Vec2::new(-0.4 * len, base_top + h),
            Vec2::new(-0.5 * len, base_top + 0.6 * h),
        ],
        &[
            Corner::Sharp,
            Corner::Sharp,
            Corner::Fillet(2.0 * mm),
            Corner::Fillet(3.0 * mm),
            Corner::Fillet(3.0 * mm),
            Corner::Fillet(2.0 * mm),
        ],
        true,
    );
    part.add(knob_m, &crate::mesh::prism(&outline, &[], -0.5 * w, 0.5 * w, 0.8 * mm));
    let mark = part.material_on(knob, finish::molded_batch(rng, ral::WHITE));
    part.add(
        mark,
        &rounded_box(
            Vec3::new(0.5 * len - 6.0 * mm, base_top + h - 0.6 * mm, -0.6 * mm),
            Vec3::new(0.5 * len - 2.0 * mm, base_top + h + 0.1 * mm, 0.6 * mm),
            0.3 * mm,
        ),
    );
    part.hull_on(knob, hull::cylinder(base_r, bezel_h, base_top));
    part.hull_on(knob, hull::cuboid(Vec3::new(-0.5 * len, base_top, -0.5 * w), Vec3::new(0.5 * len, base_top + h, 0.5 * w)));
    part
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Release {
    Turn,
    Pull,
    Key,
}

impl Release {
    pub fn name(self) -> &'static str {
        match self {
            Release::Turn => "turn to release",
            Release::Pull => "pull to release",
            Release::Key => "key release",
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct EmergencyStop {
    pub blocks: u32,
    pub release: Release,
    pub plate: f32,
    pub mount: PanelMount,
}

impl EmergencyStop {
    pub fn sample(rng: &mut Rng) -> Self {
        let blocks = rng.count(&(1..4));
        let release = *rng.choose(&[Release::Turn, Release::Turn, Release::Pull, Release::Key]);
        let plate = *rng.choose(&[60.0, 60.0, 80.0]) * MM;
        Self { blocks, release, plate, mount: PanelMount::sample(rng) }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        estop(self, rng)
    }
}

pub fn emergency_stop(rng: &mut Rng) -> Part {
    EmergencyStop::sample(rng).build(rng)
}

fn estop(s: &EmergencyStop, rng: &mut Rng) -> Part {
    let blocks = s.blocks;
    let release = s.release.name();
    let mut part = Part::new(
        "emergency_stop",
        format!("22 mm emergency stop Ø40, {release}, {blocks} NC contact block{}", if blocks > 1 { "s" } else { "" }),
    );
    let mm = MM;
    let plate_m = part.material(finish::molded_batch(rng, ral::YELLOW));
    let plate_r = 0.5 * s.plate;
    let plate = crate::mesh::tube(11.2 * mm, plate_r, 0.0, 1.0 * mm, 0.3 * mm, segments_for(plate_r));
    part.add(plate_m, &plate);
    part.hulls(hull::ring(11.2 * mm, plate_r, 0.0, 1.0 * mm, 4));
    let (bezel_h, inner) = body(&mut part, rng, &s.mount, blocks, false, 1.0 * mm);
    let mr = rng.range(&(19.0..21.0)) * mm;
    let stem = bezel_h + rng.range(&(4.0..8.0)) * mm;
    let h = rng.range(&(10.0..14.0)) * mm;
    let travel = (bezel_h - 2.5 * mm).min(stem - bezel_h - 0.3 * mm).min(4.5 * mm);
    let push = Joint::prismatic("push", 0, 0, Vec3::Y, -travel..0.0).held();
    let turn = release == "turn to release";
    let head = if turn {
        let plunger = part.joint("plunger", push);
        let m = part.material_on(plunger, finish::molded_batch(rng, Vec3::splat(0.05)));
        part.add(m, &cylinder(5.0 * mm, 0.4 * mm + travel, bezel_h + 1.0 * mm, 0.3 * mm, 32));
        part.hull_on(plunger, hull::cylinder(5.0 * mm, 0.4 * mm + travel, bezel_h + 1.0 * mm));
        part.joint("mushroom", Joint::revolute("twist", plunger, 0, Vec3::NEG_Y, Vec3::ZERO, 0.0..PI / 4.0).spread(0.3).held())
    } else {
        part.joint("mushroom", push)
    };
    let red_color = ral::RED * rng.range(&(0.9..1.1));
    let red = part.material_on(head, finish::molded_batch(rng, red_color));
    let pts = vec![
        Vec2::new(0.0, bezel_h - 2.0 * mm),
        Vec2::new(inner - 1.0 * mm, bezel_h - 2.0 * mm),
        Vec2::new(inner - 1.0 * mm, stem),
        Vec2::new(mr, stem + 0.2 * h),
        Vec2::new(mr, stem + 0.55 * h),
        Vec2::new(0.4 * mr, stem + h),
        Vec2::new(0.0, stem + h),
    ];
    let corners = [
        Corner::Sharp,
        Corner::Sharp,
        Corner::Fillet(2.0 * mm),
        Corner::Fillet(2.0 * mm),
        Corner::Fillet(0.35 * h),
        Corner::Fillet(2.0 * mr),
        Corner::Sharp,
    ];
    let profile = densify(&rounded(&pts, &corners, false), 1.0 * mm, false);
    let flutes = 24;
    part.add(
        red,
        &radial(profile.len(), flutes * 6, false, |theta, i| {
            let q = profile[i];
            let rim = (q.y > stem + 0.1 * h && q.y < stem + 0.6 * h) as u32 as f32;
            let groove = if turn { rim * 0.8 * mm * (0.5 + 0.5 * (theta * flutes as f32).cos()).powi(6) } else { 0.0 };
            Vec2::new(q.x - groove, q.y)
        }),
    );
    if turn {
        let top_at = |rr: f32| {
            profile
                .windows(2)
                .rev()
                .find(|w| (w[0].x - rr) * (w[1].x - rr) <= 0.0 && w[0].x != w[1].x)
                .map_or(stem + h, |w| w[0].y + (w[1].y - w[0].y) * (rr - w[0].x) / (w[1].x - w[0].x))
        };
        let (rr, w) = (0.3 * mr, 0.6 * mm);
        let mark = part.material_on(head, finish::molded_batch(rng, ral::WHITE));
        for a0 in [0.3, 0.3 + PI] {
            let a1 = a0 + 1.0;
            let mut outline = crate::mesh::arc(Vec2::ZERO, rr + w, a0, a1, 10);
            outline.extend([Vec2::from_angle(a1) * (rr + 2.0 * w), Vec2::from_angle(a1 + 0.3) * rr, Vec2::from_angle(a1) * (rr - 2.0 * w)]);
            outline.extend(crate::mesh::arc(Vec2::ZERO, rr - w, a1, a0, 10));
            let (y0, y1) = (top_at(rr + 2.0 * w) - 0.4 * mm, top_at(rr - 2.0 * w) + 0.1 * mm);
            part.add(mark, &plate_xz(&outline, &[], y0, y1, 0.0));
        }
    }
    if release == "key release" {
        let key = part.joint("lock", Joint::revolute("key", head, 0, Vec3::NEG_Y, Vec3::ZERO, 0.0..PI / 3.0).spread(0.3).held());
        let lock = part.material_on(key, finish::nickel(rng));
        part.add(lock, &cylinder(4.0 * mm, stem + h - 1.0 * mm, stem + h + 0.6 * mm, 0.3 * mm, 32));
        let slot = part.material_on(key, Material::plastic(Vec3::splat(0.02), 0.7));
        part.add(
            slot,
            &crate::mesh::cuboid(
                Vec3::new(-2.5 * mm, stem + h + 0.55 * mm, -0.4 * mm),
                Vec3::new(2.5 * mm, stem + h + 0.65 * mm, 0.4 * mm),
            ),
        );
        part.hull_on(key, hull::cylinder(4.0 * mm, stem + h - 1.0 * mm, stem + h + 0.6 * mm));
    }
    part.hull_on(head, hull::cylinder(mr, stem, stem + h));
    part.hull_on(head, hull::cylinder(inner, bezel_h, stem));
    part
}
