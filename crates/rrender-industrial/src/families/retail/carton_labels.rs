use glam::{Vec2, Vec3};
use rrender_model::Rng;

use super::art::{Align, Art, Ink, Panel, Type, hsv, mm};
use super::cartons::{CartonStyle, FoldingCarton, Net};
use super::graphics::{self, Palette, matte};
use crate::metric::MM;

const CEREALS: &[&str] =
    &["Oat Flakes", "Honey Crunch", "Corn Puffs", "Wheat Squares", "Berry Clusters", "Multigrain Hoops", "Bran Flakes"];
const TEAS: &[(&str, &str)] = &[
    ("Green Tea", "Sencha"),
    ("Black Tea", "Breakfast Blend"),
    ("Earl Grey", "Bergamot"),
    ("Chamomile", "Herbal Infusion"),
    ("Peppermint", "Herbal Infusion"),
    ("Rooibos", "Vanilla"),
];
const DRUGS: &[(&str, &str)] = &[
    ("Paracetamol", "500 mg"),
    ("Ibuprofen", "200 mg"),
    ("Loratadine", "10 mg"),
    ("Cetirizine", "10 mg"),
    ("Naproxen", "250 mg"),
    ("Omeprazole", "20 mg"),
    ("Vitamin D3", "1000 IU"),
];
const COSMETICS: &[(&str, &str)] = &[
    ("Hydrating Serum", "30 ml"),
    ("Night Cream", "50 ml"),
    ("Eau de Parfum", "50 ml"),
    ("Eye Contour Gel", "15 ml"),
    ("Facial Oil", "30 ml"),
    ("Body Lotion", "100 ml"),
];
const DRINKS: &[(&str, &str)] = &[
    ("Orange Juice", "100% juice"),
    ("Whole Milk", "3.5% fat"),
    ("Apple Juice", "not from concentrate"),
    ("Oat Drink", "unsweetened"),
    ("Tomato Juice", "no added salt"),
    ("Soy Drink", "calcium added"),
];
const SOAPS: &[&str] = &["Lavender Soap", "Cedar & Sage", "Safety Matches", "Shaving Bar", "Olive Soap", "Tea Candles"];

pub fn uses_foil(style: CartonStyle) -> bool {
    matches!(style, CartonStyle::Cosmetic | CartonStyle::Tea)
}

pub fn paint(spec: &FoldingCarton, net: &Net, rng: &mut Rng) -> Art {
    let longest = match spec.style {
        CartonStyle::Cereal | CartonStyle::TissueFlat => 2048,
        _ => 1536,
    };
    let ground = if spec.kraft { Ink::new(Vec3::new(0.46, 0.33, 0.2), 0.8) } else { Ink::new(Vec3::splat(0.92), 0.62) };
    let mut art = Art::new(net.size(), longest, ground);
    match spec.style {
        CartonStyle::Cereal => cereal(&mut art, net, rng),
        CartonStyle::Tea => tea(&mut art, spec, net, rng),
        CartonStyle::Medicine => medicine(&mut art, net, rng),
        CartonStyle::Cosmetic => cosmetic(&mut art, net, rng),
        CartonStyle::TissueFlat | CartonStyle::TissueCube => tissue(&mut art, spec, net, rng),
        CartonStyle::GableTop => drink(&mut art, spec, net, rng, true),
        CartonStyle::AsepticBrick => drink(&mut art, spec, net, rng, false),
        CartonStyle::SleeveTray => sleeve(&mut art, spec, net, rng),
    }
    folds(&mut art, net, rng);
    art.gloss(spec.roughness);
    art
}

fn folds(art: &mut Art, net: &Net, rng: &mut Rng) {
    let seed = rng.next_u64() as u32;
    art.whole();
    let width = 0.5 * MM;
    let (top, bottom) = (net.top, net.top + net.body);
    let mut x = 0.0;
    for (k, c) in net.columns.iter().enumerate() {
        art.crease(Vec2::new(x, top), Vec2::new(x, bottom), width, seed + k as u32);
        x += c;
    }
    art.crease(Vec2::new(x, top), Vec2::new(x, bottom), width, seed + 9);
    art.crease(Vec2::new(0.0, top), Vec2::new(x, top), width, seed + 10);
    art.crease(Vec2::new(0.0, bottom), Vec2::new(x, bottom), width, seed + 11);
}

fn fill(art: &mut Art, panel: Panel, ink: Ink) {
    art.on(panel);
    art.rect(Vec2::ZERO, Vec2::new(panel.width(), panel.height()), ink);
}

fn side_info(art: &mut Art, panel: Panel, pal: &Palette, rng: &mut Rng) {
    art.on(panel);
    let (w, h) = (panel.width(), panel.height());
    let margin = (0.08 * w).clamp(1.5 * MM, 6.0 * MM);
    let ink = matte(pal.ink);
    let table_h = (0.34 * h).min(0.95 * w);
    let top = (0.06 * h).min(12.0 * MM);
    art.rect(Vec2::new(margin, top), Vec2::new(w - margin, top + table_h), matte(pal.paper));
    let table_ink = matte(graphics::readable(pal.paper));
    graphics::nutrition_table(art, Vec2::new(margin, top), Vec2::new(w - margin, top + table_h), table_ink, rng);
    let y = top + table_h + 3.0 * MM;
    let size = (0.03 * w).clamp(0.9 * MM, 1.8 * MM);
    art.fit_text(Vec2::new(margin, y + size), 1.4 * size, w - 2.0 * margin, Type::BOLD, Align::Left, "Ingredients", ink);
    graphics::text_block(art, Vec2::new(margin, y + 2.0 * size), Vec2::new(w - margin, (y + 0.3 * h).min(h - 34.0 * MM)), size, ink, rng);
}

fn barcode_corner(art: &mut Art, panel: Panel, pal: &Palette, rng: &mut Rng) {
    art.on(panel);
    let (w, h) = (panel.width(), panel.height());
    let code = Vec2::new((0.72 * w).min(34.0 * MM), (0.42 * w).min(21.0 * MM));
    let at = Vec2::new(w - code.x - 2.0 * MM, h - code.y - 2.0 * MM);
    graphics::ean13(art, at, code, rng, pal.paper, Vec3::splat(0.02));
    let mark = (0.12 * w).clamp(2.2 * MM, 5.0 * MM);
    graphics::recycle(art, Vec2::new(3.0 * MM + mark, h - 3.0 * MM - mark), 2.0 * mark, matte(pal.ink));
}

fn batch_code(art: &mut Art, panel: Panel, at: Vec2, rng: &mut Rng) {
    art.on(panel);
    let line = format!("BB {:02}/{} {}", rng.count(&(1..13)), rng.count(&(26..31)), crate::text::code(rng, 1, 5));
    graphics::inkjet_code(art, at, 2.6 * MM, &line, matte(Vec3::splat(0.03)), rng);
}

fn top_brand(art: &mut Art, panel: Panel, name: &str, style: Type, ink: Ink, ground: Ink) {
    fill(art, panel, ground);
    let (w, h) = (panel.width(), panel.height());
    art.fit_text(Vec2::new(0.5 * w, 0.62 * h), (0.34 * h).min(16.0 * MM), 0.85 * w, style, Align::Center, name, ink);
}

fn cereal(art: &mut Art, net: &Net, rng: &mut Rng) {
    let pal = if rng.chance(0.65) { Palette::vivid(rng) } else { Palette::earthy(rng) };
    let name = graphics::brand(rng);
    let product = *rng.choose(CEREALS);
    let style = Type::sample_display(rng);
    let flake = hsv(rng.range(&(0.06..0.14)), rng.range(&(0.45..0.8)), rng.range(&(0.65..0.9)));
    for p in [net.left(), net.right(), net.back(), net.front()] {
        fill(art, p, matte(pal.ground));
    }
    let f = net.front();
    art.on(f);
    let (w, h) = (f.width(), f.height());
    match rng.below(3) {
        0 => {
            graphics::sunburst(
                art,
                Vec2::new(0.5 * w, 0.62 * h),
                0.55 * h,
                22,
                Ink::new((pal.ground * 1.12).min(Vec3::ONE), 0.62),
                rng.f32(),
            );
            art.rect(Vec2::ZERO, Vec2::new(w, 0.3 * h), matte(pal.band));
            art.fit_text(Vec2::new(0.5 * w, 0.2 * h), 0.13 * h, 0.9 * w, style, Align::Center, &name, matte(pal.paper));
            art.fit_text(Vec2::new(0.5 * w, 0.27 * h), 0.04 * h, 0.8 * w, Type::SANS, Align::Center, "breakfast cereal", matte(pal.accent));
        }
        1 => {
            art.polygon(&[Vec2::ZERO, Vec2::new(w, 0.0), Vec2::new(w, 0.2 * h), Vec2::new(0.0, 0.42 * h)], matte(pal.band));
            art.fit_text(Vec2::new(0.08 * w, 0.17 * h), 0.12 * h, 0.8 * w, style, Align::Left, &name, matte(pal.paper));
        }
        _ => {
            art.rect(Vec2::ZERO, Vec2::new(w, h), matte(pal.paper));
            art.rect(Vec2::new(0.0, 0.0), Vec2::new(w, 0.06 * h), matte(pal.ground));
            art.fit_text(Vec2::new(0.5 * w, 0.2 * h), 0.11 * h, 0.82 * w, style, Align::Center, &name, matte(pal.ink));
        }
    }
    graphics::ribbon(
        art,
        Vec2::new(0.5 * w, 0.4 * h),
        0.74 * w,
        0.075 * h,
        matte(pal.accent),
        product,
        matte(graphics::readable(pal.accent)),
        Type::BOLD,
    );
    graphics::bowl_hero(art, Vec2::new(0.5 * w, 0.72 * h), 0.44 * w.min(0.62 * h), flake, rng);
    let weight = format!("{} g", rng.count(&(25..76)) * 10);
    art.fit_text(Vec2::new(0.06 * w, 0.965 * h), 0.03 * h, 0.4 * w, Type::BOLD, Align::Left, &weight, matte(pal.paper));
    let tag = matte(pal.band);
    graphics::roundel(art, Vec2::new(0.16 * w, 0.52 * h), 0.12 * w, tag, matte(graphics::readable(pal.band)), &["HIGH", "in fibre"]);
    side_info(art, net.left(), &pal, rng);
    side_info(art, net.right(), &pal, rng);
    let b = net.back();
    art.on(b);
    let (bw, bh) = (b.width(), b.height());
    art.rect(mm(0.0, 0.0), Vec2::new(bw, 0.2 * bh), matte(pal.band));
    art.fit_text(Vec2::new(0.5 * bw, 0.13 * bh), 0.07 * bh, 0.85 * bw, style, Align::Center, "Start your day", matte(pal.paper));
    graphics::text_block(art, Vec2::new(0.1 * bw, 0.27 * bh), Vec2::new(0.9 * bw, 0.62 * bh), 3.0 * MM, matte(pal.ink), rng);
    barcode_corner(art, b, &pal, rng);
    top_brand(art, net.top_panel(net.columns[0]), &name, style, matte(pal.paper), matte(pal.band));
    fill(art, net.bottom_panel(net.columns[0]), matte(pal.paper));
    batch_code(art, net.bottom_panel(net.columns[0]), mm(6.0, 6.0), rng);
}

fn tea(art: &mut Art, spec: &FoldingCarton, net: &Net, rng: &mut Rng) {
    let pal = if spec.kraft {
        Palette::earthy(rng)
    } else if rng.chance(0.5) {
        Palette::dark(rng)
    } else {
        Palette::clean(rng)
    };
    let (kind, sub) = *rng.choose(TEAS);
    let name = graphics::brand(rng);
    let style = if rng.chance(0.6) { Type::SERIF } else { Type::LIGHT };
    let foil = Ink::foil(hsv(rng.range(&(0.09..0.13)), rng.range(&(0.25..0.5)), 0.95), rng.range(&(0.2..0.35)));
    let accent = if rng.chance(0.5) { foil } else { matte(pal.accent) };
    let ground = if spec.kraft { Ink::new(Vec3::new(0.46, 0.33, 0.2), 0.8) } else { matte(pal.ground) };
    for p in [net.left(), net.right(), net.back(), net.front()] {
        fill(art, p, ground);
    }
    let f = net.front();
    art.on(f);
    let (w, h) = (f.width(), f.height());
    let frame = (0.05 * w).clamp(2.0 * MM, 6.0 * MM);
    art.frame_rect(Vec2::splat(frame), Vec2::new(w, h) - Vec2::splat(frame), 0.35 * MM, accent);
    art.fit_text(Vec2::new(0.5 * w, 0.16 * h), 0.09 * h, 0.8 * w, style, Align::Center, &name, accent);
    let hero = Vec2::new(0.5 * w, 0.46 * h);
    if rng.chance(0.5) {
        graphics::cup(art, hero, (0.5 * w).min(0.42 * h), hsv(rng.range(&(0.05..0.12)), 0.7, 0.45));
    }
    graphics::leaf_spray(art, hero + Vec2::new(0.0, 0.02 * h), 0.45 * w.min(h), pal.ground, rng);
    art.fit_text(Vec2::new(0.5 * w, 0.76 * h), 0.08 * h, 0.82 * w, style, Align::Center, kind, matte(pal.ink));
    art.fit_text(Vec2::new(0.5 * w, 0.83 * h), 0.038 * h, 0.75 * w, Type::LIGHT, Align::Center, sub, matte(pal.ink));
    let bags = format!("{} tea bags   {} g", rng.count(&(2..5)) * 10, rng.count(&(2..7)) * 25);
    art.fit_text(Vec2::new(0.5 * w, 0.92 * h), 0.03 * h, 0.8 * w, Type::SANS, Align::Center, &bags, matte(pal.ink));
    for side in [net.left(), net.right()] {
        art.on(side);
        let (sw, sh) = (side.width(), side.height());
        art.fit_text(Vec2::new(0.5 * sw, 0.12 * sh), 0.05 * sh, 0.8 * sw, style, Align::Center, &name, accent);
        graphics::text_block(art, Vec2::new(0.12 * sw, 0.2 * sh), Vec2::new(0.88 * sw, 0.72 * sh), 1.5 * MM, matte(pal.ink), rng);
    }
    let b = net.back();
    art.on(b);
    let (bw, bh) = (b.width(), b.height());
    art.fit_text(Vec2::new(0.5 * bw, 0.14 * bh), 0.05 * bh, 0.8 * bw, style, Align::Center, "How to brew", matte(pal.ink));
    graphics::text_block(art, Vec2::new(0.1 * bw, 0.2 * bh), Vec2::new(0.9 * bw, 0.58 * bh), 1.7 * MM, matte(pal.ink), rng);
    barcode_corner(art, b, &pal, rng);
    top_brand(art, net.top_panel(net.columns[0]), &name, style, accent, ground);
    fill(art, net.bottom_panel(net.columns[0]), ground);
    batch_code(art, net.bottom_panel(net.columns[0]), mm(4.0, 4.0), rng);
}

fn medicine(art: &mut Art, net: &Net, rng: &mut Rng) {
    let pal = Palette::clean(rng);
    let (drug, strength) = *rng.choose(DRUGS);
    let name = graphics::brand(rng);
    let ground = matte(hsv(0.0, 0.0, 0.97));
    for p in [net.left(), net.right(), net.back(), net.front()] {
        fill(art, p, ground);
    }
    let f = net.front();
    art.on(f);
    let (w, h) = (f.width(), f.height());
    let stripe = rng.range(&(0.1..0.22)) * h;
    match rng.below(3) {
        0 => art.rect(Vec2::new(0.0, h - stripe), Vec2::new(w, h), matte(pal.band)),
        1 => art.gradient(Vec2::new(0.0, 0.62 * h), Vec2::new(w, h), matte(pal.band), matte(pal.accent), Vec2::new(0.4, 1.0)),
        _ => {
            art.polygon(&[Vec2::new(0.0, 0.72 * h), Vec2::new(w, 0.55 * h), Vec2::new(w, h), Vec2::new(0.0, h)], matte(pal.band));
        }
    }
    art.fit_text(Vec2::new(0.08 * w, 0.16 * h), 0.075 * h, 0.8 * w, Type::BOLD, Align::Left, drug, matte(pal.ink));
    art.fit_text(Vec2::new(0.08 * w, 0.27 * h), 0.09 * h, 0.8 * w, Type::BOLD, Align::Left, strength, matte(pal.band));
    let count = rng.count(&(1..5)) * 10;
    art.fit_text(
        Vec2::new(0.08 * w, 0.37 * h),
        0.04 * h,
        0.8 * w,
        Type::SANS,
        Align::Left,
        &format!("{count} film-coated tablets"),
        matte(pal.ink),
    );
    art.fit_text(Vec2::new(0.08 * w, 0.44 * h), 0.03 * h, 0.8 * w, Type::SANS, Align::Left, "For oral use", matte(pal.ink));
    graphics::pill_row(art, Vec2::new(0.5 * w, 0.55 * h), 5, 0.1 * w, matte(pal.accent));
    art.fit_text(Vec2::new(0.92 * w, 0.95 * h), 0.05 * h, 0.5 * w, Type::BOLD, Align::Right, &name, matte(pal.paper));
    for side in [net.left(), net.right()] {
        art.on(side);
        let (sw, sh) = (side.width(), side.height());
        art.fit_text(Vec2::new(0.5 * sw, 0.09 * sh), 0.05 * sh, 0.86 * sw, Type::BOLD, Align::Center, drug, matte(pal.band));
        graphics::text_block(art, Vec2::new(0.1 * sw, 0.13 * sh), Vec2::new(0.9 * sw, 0.7 * sh), 1.0 * MM, matte(pal.ink), rng);
    }
    let b = net.back();
    art.on(b);
    let (bw, bh) = (b.width(), b.height());
    art.fit_text(Vec2::new(0.08 * bw, 0.1 * bh), 0.04 * bh, 0.8 * bw, Type::BOLD, Align::Left, "Dosage", matte(pal.band));
    graphics::text_block(art, Vec2::new(0.08 * bw, 0.13 * bh), Vec2::new(0.92 * bw, 0.5 * bh), 1.2 * MM, matte(pal.ink), rng);
    art.frame_rect(Vec2::new(0.08 * bw, 0.55 * bh), Vec2::new(0.92 * bw, 0.72 * bh), 0.2 * MM, matte(pal.ink));
    art.fit_text(
        Vec2::new(0.5 * bw, 0.65 * bh),
        0.04 * bh,
        0.8 * bw,
        Type::BOLD,
        Align::Center,
        "Keep out of reach of children",
        matte(pal.ink),
    );
    barcode_corner(art, b, &pal, rng);
    top_brand(art, net.top_panel(net.columns[0]), drug, Type::BOLD, matte(pal.band), ground);
    fill(art, net.bottom_panel(net.columns[0]), ground);
    batch_code(art, net.bottom_panel(net.columns[0]), mm(3.0, 3.0), rng);
}

fn cosmetic_ground(art: &mut Art, p: Panel, layout: usize, pal: &Palette, pitch: f32) {
    art.on(p);
    let (w, h) = (p.width(), p.height());
    match layout {
        0 => art.gradient(Vec2::ZERO, Vec2::new(w, h), matte(pal.ground), matte(pal.band), Vec2::new(0.2, 1.0)),
        1 => {
            art.rect(Vec2::ZERO, Vec2::new(w, h), matte(pal.ground));
            let tone = matte(pal.ground.lerp(pal.band, 0.55));
            graphics::pattern_field(art, p, pitch, |a, at, _| {
                let r = 0.46 * pitch;
                a.polygon(&[at + Vec2::new(0.0, -r), at + Vec2::new(r, 0.0), at + Vec2::new(0.0, r), at + Vec2::new(-r, 0.0)], tone);
            });
        }
        2 => {
            art.rect(Vec2::ZERO, Vec2::new(w, h), matte(pal.paper));
            let mut x = 0.0;
            while x < w {
                art.rect(Vec2::new(x, 0.0), Vec2::new(x + 0.5 * pitch, h), matte(pal.band));
                x += pitch;
            }
        }
        _ => {
            art.rect(Vec2::ZERO, Vec2::new(w, 0.62 * h), matte(pal.band));
            art.rect(Vec2::new(0.0, 0.62 * h), Vec2::new(w, h), matte(pal.paper));
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn cosmetic_front(art: &mut Art, f: Panel, layout: usize, pal: &Palette, style: Type, foil: Ink, text: [&str; 3], rng: &mut Rng) {
    let [name, product, volume] = text;
    art.on(f);
    let (w, h) = (f.width(), f.height());
    let on_paper = matte(graphics::readable(pal.paper));
    match layout {
        0 => {
            art.frame_rect(Vec2::splat(0.06 * w), Vec2::new(w, h) - Vec2::splat(0.06 * w), 0.25 * MM, foil);
            art.fit_text(Vec2::new(0.5 * w, 0.24 * h), 0.08 * h, 0.76 * w, style, Align::Center, name, foil);
            art.rect(Vec2::new(0.4 * w, 0.28 * h), Vec2::new(0.6 * w, 0.283 * h), foil);
            if rng.chance(0.5) {
                graphics::waves(art, Vec2::new(0.1 * w, 0.36 * h), Vec2::new(0.9 * w, 0.58 * h), 6, Ink::new(pal.accent, 0.45), rng);
            } else {
                art.ring(Vec2::new(0.5 * w, 0.47 * h), 0.22 * w, 0.3 * MM, foil);
            }
            art.fit_text(Vec2::new(0.5 * w, 0.68 * h), 0.05 * h, 0.8 * w, Type::LIGHT, Align::Center, product, matte(pal.ink));
            art.fit_text(Vec2::new(0.5 * w, 0.88 * h), 0.03 * h, 0.5 * w, Type::SANS, Align::Center, volume, matte(pal.ink));
        }
        1 => {
            let center = Vec2::new(0.5 * w, 0.38 * h);
            let radius = (0.3 * w).min(0.2 * h);
            art.ellipse(center, Vec2::splat(radius), matte(pal.band));
            art.ring(center, 0.9 * radius, 0.35 * MM, foil);
            graphics::star_badge(art, center, 0.55 * radius, 8, foil);
            art.rect(Vec2::new(0.0, 0.64 * h), Vec2::new(w, 0.95 * h), matte(pal.ground));
            art.fit_text(Vec2::new(0.5 * w, 0.73 * h), 0.07 * h, 0.8 * w, style, Align::Center, name, foil);
            art.fit_text(Vec2::new(0.5 * w, 0.82 * h), 0.04 * h, 0.8 * w, Type::LIGHT, Align::Center, product, matte(pal.ink));
            art.fit_text(Vec2::new(0.5 * w, 0.91 * h), 0.03 * h, 0.5 * w, Type::SANS, Align::Center, volume, matte(pal.ink));
        }
        2 => {
            let (lo, hi) = (Vec2::new(0.14 * w, 0.22 * h), Vec2::new(0.86 * w, 0.72 * h));
            art.rect(lo, hi, matte(pal.paper));
            art.frame_rect(lo + Vec2::splat(0.03 * w), hi - Vec2::splat(0.03 * w), 0.3 * MM, foil);
            art.fit_text(Vec2::new(0.5 * w, 0.42 * h), 0.08 * h, 0.62 * w, style, Align::Center, name, on_paper);
            art.fit_text(Vec2::new(0.5 * w, 0.54 * h), 0.04 * h, 0.62 * w, Type::LIGHT, Align::Center, product, on_paper);
            art.fit_text(Vec2::new(0.5 * w, 0.65 * h), 0.03 * h, 0.5 * w, Type::SANS, Align::Center, volume, on_paper);
        }
        _ => {
            art.fit_text(Vec2::new(0.5 * w, 0.32 * h), 0.09 * h, 0.8 * w, style, Align::Center, name, foil);
            art.rect(Vec2::new(0.3 * w, 0.38 * h), Vec2::new(0.7 * w, 0.384 * h), foil);
            art.fit_text(Vec2::new(0.5 * w, 0.76 * h), 0.05 * h, 0.8 * w, Type::LIGHT, Align::Center, product, on_paper);
            art.fit_text(Vec2::new(0.5 * w, 0.88 * h), 0.03 * h, 0.5 * w, Type::SANS, Align::Center, volume, on_paper);
        }
    }
}

fn cosmetic(art: &mut Art, net: &Net, rng: &mut Rng) {
    let pal = match rng.below(3) {
        0 => Palette::dark(rng),
        1 => Palette::clean(rng),
        _ => Palette::vivid(rng),
    };
    let (product, volume) = *rng.choose(COSMETICS);
    let name = graphics::brand(rng).to_uppercase();
    let foil = Ink::foil(if rng.chance(0.5) { hsv(0.12, 0.4, 0.95) } else { Vec3::splat(0.85) }, rng.range(&(0.18..0.3)));
    let layout = rng.below(4);
    let pitch = rng.range(&(7.0..16.0)) * MM;
    let style = if rng.chance(0.5) { Type::LIGHT } else { Type::SERIF };
    for p in [net.left(), net.right(), net.back(), net.front()] {
        cosmetic_ground(art, p, layout, &pal, pitch);
    }
    cosmetic_front(art, net.front(), layout, &pal, style, foil, [&name, product, volume], rng);
    let on_paper = matte(graphics::readable(pal.paper));
    let plate = layout == 1 || layout == 2;
    for side in [net.left(), net.right()] {
        art.on(side);
        let (sw, sh) = (side.width(), side.height());
        if plate {
            art.rect(Vec2::new(0.08 * sw, 0.06 * sh), Vec2::new(0.92 * sw, 0.76 * sh), matte(pal.paper));
        }
        let ink = if plate || layout == 3 { on_paper } else { matte(pal.ink) };
        art.fit_text(
            Vec2::new(0.5 * sw, 0.14 * sh),
            0.05 * sh,
            0.76 * sw,
            style,
            Align::Center,
            &name,
            if plate { on_paper } else { foil },
        );
        graphics::text_block(art, Vec2::new(0.14 * sw, 0.2 * sh), Vec2::new(0.86 * sw, 0.72 * sh), 1.0 * MM, ink, rng);
    }
    let b = net.back();
    art.on(b);
    let (bw, bh) = (b.width(), b.height());
    if plate {
        art.rect(Vec2::new(0.08 * bw, 0.06 * bh), Vec2::new(0.92 * bw, 0.6 * bh), matte(pal.paper));
    }
    let ink = if plate { on_paper } else { matte(pal.ink) };
    graphics::text_block(art, Vec2::new(0.12 * bw, 0.1 * bh), Vec2::new(0.88 * bw, 0.55 * bh), 1.1 * MM, ink, rng);
    barcode_corner(art, b, &pal, rng);
    top_brand(art, net.top_panel(net.columns[0]), &name, style, foil, matte(pal.ground));
    fill(art, net.bottom_panel(net.columns[0]), matte(pal.ground));
    batch_code(art, net.bottom_panel(net.columns[0]), mm(4.0, 4.0), rng);
}

fn tissue(art: &mut Art, spec: &FoldingCarton, net: &Net, rng: &mut Rng) {
    let pal = if rng.chance(0.5) { Palette::clean(rng) } else { Palette::vivid(rng) };
    let name = graphics::brand(rng);
    let top = net.top_panel(spec.size.z);
    let panels = [net.left(), net.front(), net.right(), net.back(), top];
    let petal = Ink::new(pal.accent, 0.55);
    let core = Ink::new(pal.band, 0.55);
    let phase = rng.f32();
    let pattern = rng.below(4);
    let pitch = rng.range(&(16.0..36.0)) * MM;
    for p in panels {
        fill(art, p, matte(pal.ground));
        art.on(p);
        match pattern {
            0 => graphics::pattern_field(art, p, pitch, |a, at, k| {
                graphics::flower_tile(a, at, 0.32 * pitch, 5 + (k as u32 % 2), petal, core, phase);
            }),
            1 => graphics::pattern_field(art, p, pitch, |a, at, k| {
                graphics::leaf(a, at, 0.75 * pitch, phase * std::f32::consts::TAU + k as f32 * 1.7, petal, core);
            }),
            2 => {
                let (w, h) = (p.width(), p.height());
                graphics::waves(art, Vec2::ZERO, Vec2::new(w, h), 9, Ink::new(pal.band, 0.55), rng);
            }
            _ => {
                art.gradient(
                    Vec2::new(0.0, 0.0),
                    Vec2::new(p.width(), p.height()),
                    matte(pal.ground),
                    matte(pal.band),
                    Vec2::new(0.3, 1.0),
                );
            }
        }
    }
    let f = net.front();
    art.on(f);
    let (w, h) = (f.width(), f.height());
    let plate = Vec2::new(0.62 * w, 0.42 * h);
    let at = Vec2::new(0.5 * (w - plate.x), 0.5 * (h - plate.y));
    art.rounded(at, at + plate, 1.5 * MM, matte(pal.paper));
    let style = Type::sample_display(rng);
    let on_plate = matte(graphics::readable(pal.paper));
    art.fit_text(Vec2::new(0.5 * w, at.y + 0.52 * plate.y), 0.32 * plate.y, 0.9 * plate.x, style, Align::Center, &name, on_plate);
    let sheets = format!("{} tissues   {}-ply", rng.count(&(6..21)) * 10, rng.count(&(2..4)));
    art.fit_text(Vec2::new(0.5 * w, at.y + 0.84 * plate.y), 0.14 * plate.y, 0.85 * plate.x, Type::SANS, Align::Center, &sheets, on_plate);
    art.on(top);
    if !spec.torn {
        let (tw, th) = (top.width(), top.height());
        let center = Vec2::new(0.5 * tw, 0.5 * th);
        for k in 0..64 {
            if k % 2 == 0 {
                let a0 = k as f32 / 64.0 * std::f32::consts::TAU;
                let a1 = (k + 1) as f32 / 64.0 * std::f32::consts::TAU;
                let r = 0.5 * spec.opening;
                art.line(center + Vec2::from_angle(a0) * r, center + Vec2::from_angle(a1) * r, 0.3 * MM, matte(pal.ink * 0.6));
            }
        }
    }
    barcode_corner(art, net.back(), &pal, rng);
    fill(art, net.bottom_panel(net.columns[0]), matte(pal.paper));
    batch_code(art, net.bottom_panel(net.columns[0]), mm(5.0, 5.0), rng);
}

fn drink(art: &mut Art, spec: &FoldingCarton, net: &Net, rng: &mut Rng, gable: bool) {
    let (product, sub) = *rng.choose(DRINKS);
    let milk = product.contains("Milk") || product.contains("Oat") || product.contains("Soy");
    let pal = if milk { Palette::clean(rng) } else { Palette::vivid(rng) };
    let name = graphics::brand(rng);
    let style = Type::sample_display(rng);
    let ground = matte(pal.ground);
    let panels = [net.left(), net.front(), net.right(), net.back()];
    for p in panels {
        fill(art, p, ground);
    }
    art.whole();
    art.rect(Vec2::ZERO, Vec2::new(net.perimeter() + net.glue, net.top), ground);
    let fruit = hsv(rng.range(&(0.0..0.18)), rng.range(&(0.7..0.95)), rng.range(&(0.75..0.95)));
    for &(p, front) in &[(net.front(), true), (net.back(), false)] {
        art.on(p);
        let (w, h) = (p.width(), p.height());
        art.gradient(Vec2::new(0.0, 0.55 * h), Vec2::new(w, h), Ink::new(pal.band, 0.45), Ink::new(pal.band * 0.7, 0.45), Vec2::Y);
        if front {
            art.fit_text(Vec2::new(0.5 * w, 0.2 * h), 0.13 * h.min(1.3 * w), 0.86 * w, style, Align::Center, &name, matte(pal.ink));
            art.fit_text(Vec2::new(0.5 * w, 0.32 * h), 0.08 * h.min(1.3 * w), 0.88 * w, Type::BOLD, Align::Center, product, matte(pal.ink));
            drink_hero(art, product, Vec2::new(0.5 * w, 0.62 * h), 0.3 * w, fruit, 0.55 * pal.band, rng);
            art.fit_text(Vec2::new(0.5 * w, 0.91 * h), 0.04 * h, 0.8 * w, Type::SANS, Align::Center, sub, matte(pal.paper));
            let volume = format!("{} ml", 250 * rng.count(&(1..5)));
            art.fit_text(Vec2::new(0.92 * w, 0.97 * h), 0.032 * h, 0.5 * w, Type::BOLD, Align::Right, &volume, matte(pal.paper));
        } else {
            graphics::nutrition_table(art, Vec2::new(0.12 * w, 0.1 * h), Vec2::new(0.88 * w, 0.42 * h), matte(pal.ink), rng);
            graphics::text_block(art, Vec2::new(0.12 * w, 0.46 * h), Vec2::new(0.88 * w, 0.62 * h), 1.2 * MM, matte(pal.ink), rng);
            barcode_corner(art, p, &pal, rng);
        }
    }
    for side in [net.left(), net.right()] {
        art.on(side);
        let (sw, sh) = (side.width(), side.height());
        art.fit_text(Vec2::new(0.5 * sw, 0.5 * sh), 0.15 * sw, 0.9 * sw, style, Align::Center, &name, matte(pal.ink));
    }
    if gable {
        batch_code(art, net.top_panel(spec.size.z), mm(4.0, 2.0), rng);
    } else {
        let top = net.top_panel(spec.size.z);
        art.on(top);
        art.ring(Vec2::new(0.78 * top.width(), 0.4 * top.height()), 3.0 * MM, 0.3 * MM, matte(pal.ink));
        art.ellipse(Vec2::new(0.78 * top.width(), 0.4 * top.height()), Vec2::splat(2.8 * MM), Ink::foil(Vec3::splat(0.75), 0.35));
    }
    fill(art, net.bottom_panel(net.columns[0]), ground);
}

fn drink_hero(art: &mut Art, product: &str, center: Vec2, radius: f32, fruit: Vec3, shelf: Vec3, rng: &mut Rng) {
    art.soft_ellipse(center + Vec2::new(0.0, 0.92) * radius, Vec2::new(1.05, 0.14) * radius, 0.1 * radius, Ink::new(shelf, 0.6));
    if product.contains("Orange") {
        let peel = hsv(0.08, 0.9, 0.95);
        graphics::citrus(art, center + Vec2::new(-0.35, 0.05) * radius, 0.75 * radius, peel, hsv(0.09, 0.85, 0.98), rng);
        art.ellipse(center + Vec2::new(0.55, 0.0) * radius, Vec2::splat(0.62 * radius), Ink::new(peel, 0.35));
    } else if product.contains("Apple") {
        graphics::apple(art, center + Vec2::new(-0.3, 0.05) * radius, 0.75 * radius, hsv(0.0, 0.85, 0.82), hsv(0.3, 0.7, 0.4));
        graphics::apple(art, center + Vec2::new(0.55, 0.15) * radius, 0.55 * radius, hsv(0.22, 0.7, 0.8), hsv(0.3, 0.7, 0.4));
    } else if product.contains("Tomato") {
        graphics::tomato(art, center + Vec2::new(-0.3, 0.05) * radius, 0.75 * radius, hsv(0.01, 0.9, 0.85));
        graphics::tomato(art, center + Vec2::new(0.6, 0.12) * radius, 0.5 * radius, hsv(0.015, 0.85, 0.8));
    } else if product.contains("Milk") {
        graphics::milk_glass(art, center, radius);
    } else {
        for k in 0..rng.count(&(5..11)) {
            let at = center + Vec2::from_angle(k as f32 * 2.4) * rng.range(&(0.1..0.85)) * radius;
            let r = radius * rng.range(&(0.2..0.34));
            let tone = (fruit * 0.6 + Vec3::splat(0.25)).min(Vec3::ONE);
            art.shaded_ellipse(at, Vec2::new(1.25 * r, r), |q| {
                let t = ((q - at).dot(Vec2::new(-0.5, -0.7)) / r + 1.0) * 0.5;
                Ink::new((tone * (0.55 + 0.7 * t)).min(Vec3::ONE), 0.4)
            });
        }
    }
}

fn sleeve(art: &mut Art, spec: &FoldingCarton, net: &Net, rng: &mut Rng) {
    let pal = if spec.kraft { Palette::earthy(rng) } else { Palette::vivid(rng) };
    let name = graphics::brand(rng);
    let product = *rng.choose(SOAPS);
    let style = Type::sample_display(rng);
    let ground = if spec.kraft { Ink::new(Vec3::new(0.46, 0.33, 0.2), 0.8) } else { matte(pal.ground) };
    let ink = matte(graphics::readable(ground.color));
    let (l, h, d) = (net.columns[0], spec.size.y, spec.size.z);
    let perimeter = net.body;
    art.whole();
    art.rect(Vec2::ZERO, Vec2::new(l, perimeter), ground);
    let top = Panel::new(Vec2::new(0.0, d + h), Vec2::new(l, d)).turned(2);
    art.on(top);
    art.frame_rect(mm(3.0, 3.0), Vec2::new(l, d) - mm(3.0, 3.0), 0.45 * MM, ink);
    art.frame_rect(mm(4.5, 4.5), Vec2::new(l, d) - mm(4.5, 4.5), 0.2 * MM, ink);
    art.fit_text(Vec2::new(0.5 * l, 0.45 * d), 0.24 * d, 0.8 * l, style, Align::Center, &name, ink);
    art.fit_text(Vec2::new(0.5 * l, 0.68 * d), 0.1 * d, 0.76 * l, Type::SERIF, Align::Center, product, ink);
    art.fit_text(
        Vec2::new(0.5 * l, 0.85 * d),
        0.055 * d,
        0.6 * l,
        Type::LIGHT,
        Align::Center,
        &format!("net {} g", rng.count(&(4..21)) * 10),
        ink,
    );
    if rng.chance(0.5) {
        graphics::star_badge(art, Vec2::new(0.87 * l, 0.22 * d), 0.13 * d, 12, matte(pal.accent));
    }
    let front = Panel::new(Vec2::new(0.0, d), Vec2::new(l, h)).turned(2);
    art.on(front);
    art.fit_text(Vec2::new(0.5 * l, 0.68 * h), 0.42 * h, 0.8 * l, Type::SERIF, Align::Center, product, ink);
    let back = Panel::new(Vec2::new(0.0, 2.0 * d + h), Vec2::new(l, h));
    art.on(back);
    art.fit_text(Vec2::new(0.5 * l, 0.66 * h), 0.3 * h, 0.8 * l, style, Align::Center, &name, ink);
    let bottom = Panel::new(Vec2::ZERO, Vec2::new(l, d));
    art.on(bottom);
    graphics::text_block(art, mm(4.0, 4.0), Vec2::new(0.6 * l, d - 3.0 * MM), 1.2 * MM, ink, rng);
    let code = Vec2::new((0.32 * l).min(30.0 * MM), (0.4 * d).min(18.0 * MM));
    graphics::ean13(art, Vec2::new(l - code.x - 3.0 * MM, d - code.y - 3.0 * MM), code, rng, pal.paper, Vec3::splat(0.02));
    art.whole();
    for y in [d, d + h, 2.0 * d + h] {
        art.crease(Vec2::new(0.0, y), Vec2::new(l, y), 0.5 * MM, rng.next_u64() as u32);
    }
}
