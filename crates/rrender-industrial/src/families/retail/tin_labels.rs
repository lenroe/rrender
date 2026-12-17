use glam::{Vec2, Vec3};
use rrender_model::Rng;

use super::art::{Align, Art, Ink, Panel, Type, hsv};
use super::graphics::{self, Palette, matte};
use super::tins::{Tin, TinStyle};
use crate::metric::MM;

const FOODS: &[(&str, &str, [f32; 3])] = &[
    ("Sweet Corn", "whole kernel", [0.14, 0.82, 0.92]),
    ("Chopped Tomatoes", "in tomato juice", [0.01, 0.9, 0.82]),
    ("Baked Beans", "in rich sauce", [0.06, 0.78, 0.68]),
    ("Peach Halves", "in light syrup", [0.08, 0.68, 0.96]),
    ("Chickpeas", "in water", [0.11, 0.42, 0.82]),
    ("Coconut Milk", "full fat", [0.1, 0.06, 0.96]),
    ("Tuna Chunks", "in sunflower oil", [0.03, 0.42, 0.78]),
];
const FISH: &[&str] = &["Sardines", "Anchovies", "Mackerel Fillets", "Smoked Sprats", "Kipper Fillets"];
const SAUCES: &[&str] = &["in olive oil", "in tomato sauce", "in spring water", "with lemon", "in brine"];
const SWEETS: &[&str] = &["Peppermint", "Spearmint", "Lemon Drops", "Liquorice", "Ginger Mints"];
const BISCUITS: &[&str] = &["Butter Cookies", "Shortbread", "Almond Biscuits", "Assorted Wafers"];
const LEAVES: &[&str] = &["Darjeeling", "Assam Leaf", "Jasmine Green", "Lapsang Blend", "Ceylon Orange Pekoe"];
const POLISHES: &[&str] = &["Boot Polish", "Beeswax Balm", "Hand Salve", "Lip Balm", "Saddle Wax"];

#[derive(Clone, Copy, Debug)]
pub struct Layout {
    pub side: Panel,
    pub top: Panel,
    pub size: Vec2,
}

impl Layout {
    pub fn new(perimeter: f32, height: f32, top: Vec2) -> Self {
        let size = Vec2::new(perimeter.max(top.x), height + top.y);
        Self { side: Panel::new(Vec2::ZERO, Vec2::new(perimeter, height)), top: Panel::new(Vec2::new(0.0, height), top), size }
    }
}

pub fn ground_ink(tin: &Tin) -> Ink {
    if tin.style.is_printed_metal() { Ink::foil(Vec3::new(0.78, 0.74, 0.66), 0.3) } else { Ink::new(Vec3::splat(0.92), 0.5) }
}

pub fn paint(tin: &Tin, layout: &Layout, rng: &mut Rng) -> Art {
    let mut art = Art::new(layout.size, tin.label_px(), ground_ink(tin));
    match tin.style {
        TinStyle::FoodCan | TinStyle::RingPullCan => food(&mut art, layout, rng),
        TinStyle::Sardine => sardine(&mut art, layout, rng),
        TinStyle::MintHinged => mint(&mut art, layout, rng),
        TinStyle::CookieRound => cookie(&mut art, layout, rng),
        TinStyle::TeaCaddy => caddy(&mut art, layout, rng),
        TinStyle::Polish => polish(&mut art, layout, rng),
    }
    art.gloss(tin.roughness);
    art
}

fn wrap_panels(art: &mut Art, layout: &Layout, count: usize, ground: Ink) -> Vec<Panel> {
    let w = layout.side.size.x / count as f32;
    let panels: Vec<Panel> =
        (0..count).map(|k| Panel::new(layout.side.min + Vec2::new(k as f32 * w, 0.0), Vec2::new(w, layout.side.size.y))).collect();
    art.on(layout.side);
    art.rect(Vec2::ZERO, layout.side.size, ground);
    panels
}

fn back_info(art: &mut Art, panel: Panel, pal: &Palette, rng: &mut Rng) {
    art.on(panel);
    let (w, h) = (panel.width(), panel.height());
    let ink = matte(pal.ink);
    graphics::nutrition_table(art, Vec2::new(0.12 * w, 0.12 * h), Vec2::new(0.88 * w, 0.55 * h), ink, rng);
    let code = Vec2::new((0.55 * w).min(30.0 * MM), (0.32 * w).min(18.0 * MM).min(0.25 * h));
    graphics::ean13(art, Vec2::new(0.5 * (w - code.x), h - code.y - 0.06 * h), code, rng, pal.paper, Vec3::splat(0.02));
    graphics::recycle(art, Vec2::new(0.16 * w, h - 0.12 * h), (0.12 * w).min(6.0 * MM), ink);
}

fn food(art: &mut Art, layout: &Layout, rng: &mut Rng) {
    let (product, sub, tone) = *rng.choose(FOODS);
    let vivid = rng.chance(0.6);
    let pal = if vivid { Palette::vivid(rng) } else { Palette::earthy(rng) };
    let name = graphics::brand(rng);
    let panels = wrap_panels(art, layout, 3, matte(pal.ground));
    let on_ground = matte(graphics::readable(pal.ground));
    let on_band = matte(graphics::readable(pal.band));
    let tone = hsv(tone[0], tone[1], tone[2]);
    let f = panels[1];
    art.on(f);
    let (w, h) = (f.width(), f.height());
    if rng.chance(0.4) {
        art.ellipse(Vec2::new(0.5 * w, 0.44 * h), Vec2::new(0.47 * w, 0.4 * h), matte(pal.paper));
        art.ring(Vec2::new(0.5 * w, 0.44 * h), 0.4 * h, 0.5 * MM, matte(pal.band));
    }
    art.rect(Vec2::new(0.0, 0.62 * h), Vec2::new(w, h), matte(pal.band));
    let style = Type::sample_display(rng);
    art.fit_text(Vec2::new(0.5 * w, 0.2 * h), 0.14 * h, 0.8 * w, style, Align::Center, &name, on_ground);
    art.fit_text(Vec2::new(0.5 * w, 0.82 * h), 0.09 * h, 0.82 * w, Type::BOLD, Align::Center, product, on_band);
    art.fit_text(Vec2::new(0.5 * w, 0.92 * h), 0.05 * h, 0.8 * w, Type::SANS, Align::Center, sub, on_band);
    let center = Vec2::new(0.5 * w, 0.42 * h);
    let radius = 0.2 * h.min(w);
    for k in 0..rng.count(&(5..14)) {
        let at = center + Vec2::from_angle(k as f32 * 2.4) * rng.range(&(0.0..1.2)) * radius;
        let r = radius * rng.range(&(0.2..0.5));
        art.shaded_ellipse(at, Vec2::splat(r), |q| {
            let t = ((q - at).dot(Vec2::new(-0.5, -0.7)) / r + 1.0) * 0.5;
            Ink::new((tone * (0.5 + 0.7 * t)).min(Vec3::ONE), 0.42)
        });
    }
    let weight = format!("{} g", 40 * rng.count(&(2..11)));
    art.fit_text(Vec2::new(0.9 * w, 0.97 * h), 0.04 * h, 0.5 * w, Type::BOLD, Align::Right, &weight, on_band);
    back_info(art, panels[0], &pal, rng);
    art.on(panels[2]);
    let (sw, sh) = (panels[2].width(), panels[2].height());
    graphics::text_block(art, Vec2::new(0.1 * sw, 0.15 * sh), Vec2::new(0.9 * sw, 0.7 * sh), 2.0 * MM, on_ground, rng);
    art.on(layout.top);
}

fn sardine(art: &mut Art, layout: &Layout, rng: &mut Rng) {
    let pal = if rng.chance(0.6) { Palette::vivid(rng) } else { Palette::earthy(rng) };
    let name = graphics::brand(rng);
    let product = *rng.choose(FISH);
    let sauce = *rng.choose(SAUCES);
    art.on(layout.side);
    art.rect(Vec2::ZERO, layout.side.size, matte(pal.band));
    let top = layout.top;
    art.on(top);
    let (w, h) = (top.width(), top.height());
    art.rect(Vec2::ZERO, Vec2::new(w, h), matte(pal.ground));
    art.frame_rect(Vec2::splat(0.04 * h), Vec2::new(w, h) - Vec2::splat(0.04 * h), 0.5 * MM, matte(pal.paper));
    let style = if rng.chance(0.5) { Type::SERIF } else { Type::BOLD };
    art.fit_text(Vec2::new(0.5 * w, 0.26 * h), 0.2 * h, 0.8 * w, style, Align::Center, &name, matte(pal.paper));
    let length = (0.34 * w).min(1.0 * h);
    fish(art, Vec2::new(0.36 * w, 0.46 * h), length, matte(pal.paper));
    fish(art, Vec2::new(0.62 * w, 0.58 * h), length, matte(pal.paper));
    art.fit_text(Vec2::new(0.5 * w, 0.84 * h), 0.13 * h, 0.8 * w, Type::BOLD, Align::Center, product, matte(pal.paper));
    art.fit_text(Vec2::new(0.5 * w, 0.94 * h), 0.07 * h, 0.7 * w, Type::SANS, Align::Center, sauce, matte(pal.paper));
}

fn fish(art: &mut Art, center: Vec2, length: f32, ink: Ink) {
    art.ellipse(center, Vec2::new(0.5, 0.11) * length, ink);
    art.polygon(
        &[center + Vec2::new(0.45, 0.0) * length, center + Vec2::new(0.62, -0.1) * length, center + Vec2::new(0.62, 0.1) * length],
        ink,
    );
}

fn mint(art: &mut Art, layout: &Layout, rng: &mut Rng) {
    let pal = if rng.chance(0.5) { Palette::clean(rng) } else { Palette::vivid(rng) };
    let name = graphics::brand(rng);
    let flavour = *rng.choose(SWEETS);
    art.on(layout.side);
    art.rect(Vec2::ZERO, layout.side.size, matte(pal.ground));
    let (sw, sh) = (layout.side.size.x, layout.side.size.y);
    art.fit_text(Vec2::new(0.75 * sw, 0.72 * sh), 0.5 * sh, 0.18 * sw, Type::BOLD, Align::Center, &name, matte(pal.band));
    let top = layout.top;
    art.on(top);
    let (w, h) = (top.width(), top.height());
    art.rect(Vec2::ZERO, Vec2::new(w, h), matte(pal.ground));
    art.rect(Vec2::new(0.0, 0.0), Vec2::new(w, 0.22 * h), matte(pal.band));
    let style = Type::sample_display(rng);
    art.fit_text(Vec2::new(0.5 * w, 0.55 * h), 0.3 * h, 0.82 * w, style, Align::Center, &name, matte(pal.ink));
    art.fit_text(Vec2::new(0.5 * w, 0.76 * h), 0.13 * h, 0.72 * w, Type::SANS, Align::Center, flavour, matte(pal.band));
    art.fit_text(Vec2::new(0.5 * w, 0.92 * h), 0.08 * h, 0.72 * w, Type::LIGHT, Align::Center, "cool and fresh", matte(pal.ink));
}

fn cookie(art: &mut Art, layout: &Layout, rng: &mut Rng) {
    let pal = if rng.chance(0.5) { Palette::dark(rng) } else { Palette::vivid(rng) };
    let name = graphics::brand(rng);
    let product = *rng.choose(BISCUITS);
    art.on(layout.side);
    art.rect(Vec2::ZERO, layout.side.size, matte(pal.ground));
    let (sw, sh) = (layout.side.size.x, layout.side.size.y);
    let pitch = 0.5 * sh;
    let petal = Ink::new(pal.accent, 0.5);
    let core = Ink::new(pal.paper, 0.5);
    let phase = rng.f32();
    graphics::pattern_field(art, layout.side, pitch, |a, at, k| {
        if k % 3 != 1 {
            graphics::flower_tile(a, at + Vec2::new(0.3, 0.3) * pitch, 0.3 * pitch, 6, petal, core, phase);
        }
    });
    art.rect(Vec2::new(0.0, 0.0), Vec2::new(sw, 0.1 * sh), matte(pal.band));
    art.rect(Vec2::new(0.0, 0.9 * sh), Vec2::new(sw, sh), matte(pal.band));
    let top = layout.top;
    art.on(top);
    let (w, h) = (top.width(), top.height());
    art.rect(Vec2::ZERO, Vec2::new(w, h), matte(pal.band));
    let c = Vec2::new(0.5 * w, 0.5 * h);
    art.ellipse(c, Vec2::splat(0.46 * w), matte(pal.ground));
    art.ring(c, 0.43 * w, 0.8 * MM, matte(pal.accent));
    let n = rng.count(&(12..24));
    for k in 0..n {
        let at = c + Vec2::from_angle(std::f32::consts::TAU * k as f32 / n as f32) * 0.38 * w;
        graphics::flower_tile(art, at, 0.05 * w, 6, petal, core, phase);
    }
    let style = Type::sample_display(rng);
    art.fit_text(c + Vec2::new(0.0, -0.05 * h), 0.13 * h, 0.55 * w, style, Align::Center, &name, matte(pal.paper));
    art.fit_text(c + Vec2::new(0.0, 0.08 * h), 0.06 * h, 0.5 * w, Type::SERIF, Align::Center, product, matte(pal.accent));
    let weight = format!("{} g", 25 * rng.count(&(6..25)));
    art.fit_text(c + Vec2::new(0.0, 0.17 * h), 0.04 * h, 0.4 * w, Type::SANS, Align::Center, &weight, matte(pal.paper));
}

fn caddy(art: &mut Art, layout: &Layout, rng: &mut Rng) {
    let pal = if rng.chance(0.6) { Palette::dark(rng) } else { Palette::earthy(rng) };
    let name = graphics::brand(rng);
    let leaf = *rng.choose(LEAVES);
    let foil = Ink::foil(hsv(0.11, 0.45, 0.95), 0.25);
    let panels = wrap_panels(art, layout, 3, matte(pal.ground));
    for (k, f) in panels.iter().enumerate() {
        art.on(*f);
        let (w, h) = (f.width(), f.height());
        art.frame_rect(Vec2::new(0.08 * w, 0.06 * h), Vec2::new(0.92 * w, 0.94 * h), 0.4 * MM, foil);
        art.fit_text(Vec2::new(0.5 * w, 0.2 * h), 0.09 * h, 0.72 * w, Type::SERIF, Align::Center, &name, foil);
        graphics::leaf_spray(art, Vec2::new(0.5 * w, 0.5 * h), 0.32 * h.min(w), pal.ground, rng);
        if k == 1 {
            art.fit_text(Vec2::new(0.5 * w, 0.82 * h), 0.07 * h, 0.76 * w, Type::SERIF, Align::Center, leaf, matte(pal.ink));
            let weight = format!("net {} g", 25 * rng.count(&(2..9)));
            art.fit_text(Vec2::new(0.5 * w, 0.9 * h), 0.03 * h, 0.5 * w, Type::SANS, Align::Center, &weight, matte(pal.ink));
        } else {
            graphics::text_block(art, Vec2::new(0.18 * w, 0.74 * h), Vec2::new(0.82 * w, 0.9 * h), 1.3 * MM, matte(pal.ink), rng);
        }
    }
    let top = layout.top;
    art.on(top);
    let (w, h) = (top.width(), top.height());
    art.rect(Vec2::ZERO, Vec2::new(w, h), matte(pal.band));
    art.ring(Vec2::new(0.5 * w, 0.5 * h), 0.4 * w, 0.4 * MM, foil);
    art.fit_text(Vec2::new(0.5 * w, 0.55 * h), 0.14 * h, 0.6 * w, Type::SERIF, Align::Center, &name, foil);
}

fn polish(art: &mut Art, layout: &Layout, rng: &mut Rng) {
    let pal = if rng.chance(0.5) { Palette::dark(rng) } else { Palette::vivid(rng) };
    let name = graphics::brand(rng);
    let product = *rng.choose(POLISHES);
    art.on(layout.side);
    art.rect(Vec2::ZERO, layout.side.size, matte(pal.band));
    let (sw, sh) = (layout.side.size.x, layout.side.size.y);
    art.fit_text(Vec2::new(0.25 * sw, 0.72 * sh), 0.5 * sh, 0.3 * sw, Type::BOLD, Align::Center, &name, matte(pal.paper));
    art.fit_text(Vec2::new(0.75 * sw, 0.72 * sh), 0.45 * sh, 0.3 * sw, Type::SANS, Align::Center, product, matte(pal.paper));
    let top = layout.top;
    art.on(top);
    let (w, h) = (top.width(), top.height());
    let c = Vec2::new(0.5 * w, 0.5 * h);
    art.rect(Vec2::ZERO, Vec2::new(w, h), matte(pal.ground));
    art.ring(c, 0.44 * w, 0.8 * MM, matte(pal.accent));
    graphics::sunburst(art, c, 0.4 * w, 18, Ink::new(pal.band, 0.5), rng.f32());
    art.ellipse(c, Vec2::splat(0.27 * w), matte(pal.paper));
    let on_paper = matte(graphics::readable(pal.paper));
    art.fit_text(c + Vec2::new(0.0, 0.02 * h), 0.09 * h, 0.46 * w, Type::BOLD, Align::Center, &name, on_paper);
    art.fit_text(c + Vec2::new(0.0, 0.1 * h), 0.04 * h, 0.42 * w, Type::SERIF, Align::Center, product, on_paper);
}
