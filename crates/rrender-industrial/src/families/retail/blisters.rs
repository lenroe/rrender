use std::f32::consts::{FRAC_PI_2, TAU};

use glam::{Affine3A, Mat3, Quat, Vec2, Vec3};
use rrender_model::{Material, Rng, Symmetry};

use super::art::{Align, Art, Ink, Type, hsv};
use super::board::{self, Frame, Layer};
use super::graphics::{self, Palette, matte, readable};
use crate::mesh::{self, Shape};
use crate::metric::MM;
use crate::{Part, hull};

const HARDWARE: &[&str] = &["hex_nut", "jam_nut", "plain_washer", "large_washer", "spring_washer", "dowel_pin", "split_pin", "e_clip"];
const DRUGS: &[(&str, &str)] = &[
    ("Ibuprofen", "200 mg"),
    ("Paracetamol", "500 mg"),
    ("Naproxen", "250 mg"),
    ("Cetirizine", "10 mg"),
    ("Antacid", "680 mg"),
    ("Melatonin", "2 mg"),
];
const CELL_TITLES: &[&str] = &["AA Alkaline", "AAA Alkaline", "Power Cells", "Rechargeable"];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BlisterStyle {
    PharmaCard,
    RetailCard,
    Clamshell,
    HangTab,
}

impl BlisterStyle {
    pub const ALL: [BlisterStyle; 4] = [BlisterStyle::PharmaCard, BlisterStyle::RetailCard, BlisterStyle::Clamshell, BlisterStyle::HangTab];

    pub fn name(self) -> &'static str {
        match self {
            BlisterStyle::PharmaCard => "pharmaceutical blister",
            BlisterStyle::RetailCard => "retail card blister",
            BlisterStyle::Clamshell => "PET clamshell",
            BlisterStyle::HangTab => "hanging-tab blister",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Cavity {
    Round { diameter: f32 },
    Oval { width: f32, length: f32 },
    Capsule { width: f32, length: f32 },
}

impl Cavity {
    fn half(self) -> Vec2 {
        match self {
            Cavity::Round { diameter } => Vec2::splat(0.5 * diameter),
            Cavity::Oval { width, length } | Cavity::Capsule { width, length } => Vec2::new(0.5 * length, 0.5 * width),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pills {
    pub cols: u32,
    pub rows: u32,
    pub pitch: Vec2,
    pub cavity: Cavity,
    pub dome: f32,
    pub tablet: Vec3,
    pub second: Vec3,
    pub days: bool,
    pub cold_form: bool,
    pub used: u32,
    pub score: bool,
}

#[derive(Clone, Debug)]
pub struct BlisterPack {
    pub style: BlisterStyle,
    pub card: Vec2,
    pub bubble: Vec3,
    pub corner: f32,
    pub shoulder: f32,
    pub thickness: f32,
    pub hanger: bool,
    pub euro_slot: bool,
    pub contents: &'static str,
    pub count: u32,
    pub pills: Option<Pills>,
    pub roughness: f32,
    pub clearcoat: f32,
    pub label_seed: u64,
}

impl BlisterPack {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = *rng.choose(&BlisterStyle::ALL);
        Self::of_style(style, rng)
    }

    pub fn of_style(style: BlisterStyle, rng: &mut Rng) -> Self {
        let mm = |rng: &mut Rng, a: f32, b: f32| rng.range(&(a..b)) * MM;
        let (card, bubble, pills) = match style {
            BlisterStyle::PharmaCard => {
                let (cols, rows) = *rng.choose(&[(5u32, 2u32), (7, 2), (4, 3), (10, 1), (6, 2), (5, 3), (3, 2)]);
                let round = rng.chance(0.45);
                let width = mm(rng, 6.5, 11.0);
                let cavity = if round {
                    Cavity::Round { diameter: mm(rng, 6.5, 14.0) }
                } else if rng.chance(0.5) {
                    Cavity::Oval { width, length: width * rng.range(&(1.3..2.1)) }
                } else {
                    Cavity::Capsule { width, length: width * rng.range(&(1.9..2.5)) }
                };
                let half = cavity.half();
                let gap = rng.range(&(3.5..6.5)) * MM;
                let pitch = Vec2::new(2.0 * half.x + gap, 2.0 * half.y + gap);
                let margin = Vec2::new(rng.range(&(3.0..7.0)), rng.range(&(3.0..7.0))) * MM;
                let cols = cols.min(((130.0 * MM - 2.0 * margin.x) / pitch.x).floor().max(1.0) as u32);
                let card = Vec2::new(cols as f32 * pitch.x, rows as f32 * pitch.y) + 2.0 * margin;
                let dome = match cavity {
                    Cavity::Capsule { width, .. } => 0.88 * width + rng.range(&(0.5..1.2)) * MM,
                    _ => rng.range(&(2.2..4.6)) * MM,
                };
                let tablet = if rng.chance(0.55) {
                    Vec3::splat(rng.range(&(0.82..0.97)))
                } else {
                    hsv(rng.f32(), rng.range(&(0.25..0.75)), rng.range(&(0.5..0.92)))
                };
                let second = hsv(rng.f32(), rng.range(&(0.4..0.85)), rng.range(&(0.5..0.9)));
                let cells = cols * rows;
                let used = if rng.chance(0.35) { rng.count(&(1..cells.div_ceil(2) + 1)).min(cells - 1) } else { 0 };
                let days = rows == 2 && cols == 7 && rng.chance(0.6);
                let cold_form = rng.chance(0.25);
                let score = matches!(cavity, Cavity::Round { .. }) && rng.chance(0.5);
                let pills = Pills { cols, rows, pitch, cavity, dome, tablet, second, days, cold_form, used, score };
                (card, Vec3::new(card.x, dome, card.y), Some(pills))
            }
            BlisterStyle::RetailCard => {
                let card = Vec2::new(mm(rng, 70.0, 125.0), mm(rng, 105.0, 190.0));
                (card, Vec3::new(card.x * rng.range(&(0.6..0.8)), mm(rng, 10.0, 22.0), card.y * rng.range(&(0.42..0.58))), None)
            }
            BlisterStyle::Clamshell => {
                let card = Vec2::new(mm(rng, 80.0, 150.0), mm(rng, 120.0, 210.0));
                (card, Vec3::new(card.x * rng.range(&(0.72..0.86)), mm(rng, 16.0, 30.0), card.y * rng.range(&(0.55..0.72))), None)
            }
            BlisterStyle::HangTab => {
                let card = Vec2::new(mm(rng, 50.0, 85.0), mm(rng, 90.0, 150.0));
                (card, Vec3::new(card.x * rng.range(&(0.55..0.74)), mm(rng, 8.0, 16.0), card.y * rng.range(&(0.3..0.45))), None)
            }
        };
        Self {
            style,
            card,
            bubble,
            corner: rng.range(&(2.0..6.0)) * MM,
            shoulder: if matches!(style, BlisterStyle::RetailCard | BlisterStyle::HangTab) && rng.chance(0.55) {
                rng.range(&(8.0..22.0)) * MM
            } else {
                0.0
            },
            thickness: match style {
                BlisterStyle::PharmaCard => mm(rng, 0.25, 0.4),
                _ => mm(rng, 0.45, 0.65),
            },
            hanger: style != BlisterStyle::PharmaCard,
            euro_slot: rng.chance(0.55),
            contents: rng.choose(HARDWARE),
            count: match style {
                BlisterStyle::PharmaCard => pills.map_or(1, |p| p.cols * p.rows),
                BlisterStyle::Clamshell => rng.count(&(2..7)),
                BlisterStyle::RetailCard => rng.count(&(2..9)),
                BlisterStyle::HangTab => rng.count(&(1..5)),
            },
            pills,
            roughness: rng.range(&(0.3..0.6)),
            clearcoat: rng.range(&(0.1..0.7)),
            label_seed: rng.next_u64(),
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let mut part = Part::new("blister_pack", String::new());
        match self.style {
            BlisterStyle::PharmaCard => self.pharma(&mut part, rng),
            _ => self.retail(&mut part, rng),
        }
        part.symmetry(Symmetry::none());
        part
    }

    fn outline(&self) -> Vec<Vec2> {
        let (x, y, s) = (0.5 * self.card.x, 0.5 * self.card.y, self.shoulder);
        if s <= 0.0 {
            return mesh::densify(&mesh::rounded_rect(self.card, self.corner), 2.0 * MM, true);
        }
        let inset = 0.7 * s;
        let points = [
            Vec2::new(-x, -y),
            Vec2::new(x, -y),
            Vec2::new(x, y - s),
            Vec2::new(x - inset, y),
            Vec2::new(-x + inset, y),
            Vec2::new(-x, y - s),
        ];
        let corners: Vec<mesh::Corner> = (0..6).map(|_| mesh::Corner::Fillet(self.corner)).collect();
        mesh::densify(&mesh::rounded(&points, &corners, true), 2.0 * MM, true)
    }

    fn pharma(&self, part: &mut Part, rng: &mut Rng) {
        let p = self.pills.expect("pills");
        let (w, h, t) = (self.card.x, self.card.y, self.thickness);
        let mut label_rng = Rng::new(self.label_seed);
        let (drug, strength) = *label_rng.choose(DRUGS);
        let foil_tone = hsv(0.0, 0.0, label_rng.range(&(0.72..0.86)));
        let foil_ink = Ink::foil(foil_tone, label_rng.range(&(0.18..0.34)));
        let print_ink = matte(hsv(label_rng.f32(), label_rng.range(&(0.5..0.95)), label_rng.range(&(0.2..0.55))));
        let mut art = Art::new(self.card, 1024, foil_ink);
        paint_pharma_back(&mut art, self, &p, drug, strength, print_ink, &mut label_rng);
        let foil = art.material(part, Material::metal(Vec3::ONE, 1.0), true);
        let foil_slot = part.material(foil);
        let mut lattice = Art::new(self.card, 768, Ink::foil(foil_tone, rng.range(&(0.24..0.34))));
        heat_seal(&mut lattice, self.card);
        tear_lines(&mut lattice, self.card, &p);
        let lattice_foil = lattice.material(part, Material::metal(Vec3::ONE, 1.0), true);
        let plain_foil = part.material(lattice_foil);
        let local: Vec<Vec2> = self.outline().iter().map(|q| *q + 0.5 * self.card).collect();
        let mut back = Layer::new();
        let back_frame = Frame::new(Vec3::new(-0.5 * w, 0.0, -0.5 * h), Vec3::X, Vec3::Z);
        board::plate(&mut back, &back_frame, &local, &[], 0.5 * t, |q| q / self.card);
        part.add(foil_slot, &back.printed);
        part.add(plain_foil, &back.raw);
        let mut front = Layer::new();
        let front_frame = Frame::new(Vec3::new(-0.5 * w, t, 0.5 * h), Vec3::X, Vec3::NEG_Z);
        board::plate(&mut front, &front_frame, &local, &[], 0.5 * t, |q| Vec2::new(q.x / w, 1.0 - q.y / h));
        part.add(plain_foil, &front.printed);
        part.add(plain_foil, &front.raw);
        part.hull(hull::cuboid(Vec3::new(-0.5 * w, 0.0, -0.5 * h), Vec3::new(0.5 * w, t, 0.5 * h)));
        let shell = if p.cold_form {
            Material::metal(foil_tone, rng.range(&(0.32..0.46)))
        } else {
            Material::thin_glass(Vec3::splat(0.985)).roughness(rng.range(&(0.02..0.08)))
        };
        let shell_slot = part.material(shell);
        let torn_slot = part.material(Material::plastic(Vec3::splat(0.05), 0.7));
        let score_slot = part.material(Material::plastic(p.tablet * 0.6, 0.6));
        let mut which = Rng::new(self.label_seed ^ 0x5EED);
        let mut order: Vec<u32> = (0..p.cols * p.rows).collect();
        which.shuffle(&mut order);
        let emptied = &order[..p.used as usize];
        let tablet_slot = part.material(Material::plastic(p.tablet, rng.range(&(0.35..0.6))));
        let second_slot = part.material(Material::plastic(p.second, rng.range(&(0.25..0.5))));
        for row in 0..p.rows {
            for col in 0..p.cols {
                let cx = (col as f32 - 0.5 * (p.cols - 1) as f32) * p.pitch.x;
                let cz = (row as f32 - 0.5 * (p.rows - 1) as f32) * p.pitch.y;
                let at = Vec3::new(cx, t, cz);
                if emptied.contains(&(row * p.cols + col)) {
                    part.add(shell_slot, &crushed_dome(p.cavity, p.dome, at, row * p.cols + col));
                    part.add(torn_slot, &torn_foil(p.cavity, at));
                    part.hull(dome_hull(p.cavity, 0.45 * p.dome, at));
                    continue;
                }
                part.add(shell_slot, &dome(p.cavity, p.dome, at));
                if !p.cold_form {
                    self.place_tablet(part, tablet_slot, second_slot, score_slot, &p, at);
                }
                part.hull(dome_hull(p.cavity, p.dome, at));
            }
        }
        part.name = format!("{} {:.0} × {:.0} mm, {} × {}, {} {}", self.style.name(), w / MM, h / MM, p.cols, p.rows, drug, strength);
    }

    fn place_tablet(&self, part: &mut Part, slot: usize, second: usize, score: usize, p: &Pills, at: Vec3) {
        match p.cavity {
            Cavity::Round { diameter } => {
                let r = 0.46 * diameter;
                let thick = (0.6 * p.dome).min(0.7 * r).max(1.4 * MM);
                part.add(slot, &tablet_disc(r, thick).transformed(Affine3A::from_translation(at + Vec3::Y * 0.1 * MM)));
                if p.score {
                    let top = at.y + 0.1 * MM + 0.97 * thick;
                    let (reach, half_width) = (0.58 * r, 0.05 * r);
                    let line = mesh::cuboid(
                        Vec3::new(at.x - reach, top, at.z - half_width),
                        Vec3::new(at.x + reach, top + 0.05 * MM, at.z + half_width),
                    );
                    part.add(score, &line);
                }
            }
            Cavity::Oval { width, length } => {
                let tablet = tablet_disc(0.46 * width, (0.6 * p.dome).max(1.4 * MM));
                let scaled = tablet
                    .deform(|q| Vec3::new(q.x * length / width, q.y, q.z))
                    .transformed(Affine3A::from_translation(at + Vec3::Y * 0.1 * MM));
                part.add(slot, &scaled);
            }
            Cavity::Capsule { width, length } => {
                let r = 0.44 * width;
                let body = 0.5 * length - r;
                let lift = Vec3::Y * (r + 0.1 * MM);
                let half = |sign: f32| {
                    let cap = capsule_half(r, body, sign);
                    cap.transformed(Affine3A::from_translation(at + lift) * Affine3A::from_rotation_z(-FRAC_PI_2))
                };
                part.add(slot, &half(1.0));
                part.add(second, &half(-1.0));
            }
        }
    }

    fn retail(&self, part: &mut Part, rng: &mut Rng) {
        let (w, h, t) = (self.card.x, self.card.y, self.thickness);
        let mut label_rng = Rng::new(self.label_seed);
        let cells = rng.chance(0.3);
        let bubble_center = self.bubble_center();
        let n = if cells { self.place_cells(part, rng, bubble_center) } else { self.place_hardware(part, rng, bubble_center) };
        let title = if cells { *label_rng.choose(CELL_TITLES) } else { self.hardware_title() };
        let pal = if label_rng.chance(0.55) { Palette::vivid(&mut label_rng) } else { Palette::clean(&mut label_rng) };
        let mut art = Art::new(self.card, 1536, matte(pal.ground));
        paint_retail(&mut art, self, title, n, &pal, bubble_center, &mut label_rng);
        art.gloss(self.roughness);
        let finish = Material::plastic(Vec3::ONE, self.roughness).clearcoat(self.clearcoat, 0.1);
        let card_material = art.material(part, finish, false);
        let c = part.material(card_material);
        let raw = part.material(Material::plastic(Vec3::new(0.82, 0.8, 0.74), 0.8));
        let local: Vec<Vec2> = self.outline().iter().map(|q| *q + 0.5 * self.card).collect();
        let holes: Vec<Vec<Vec2>> = if self.style == BlisterStyle::Clamshell {
            Vec::new()
        } else if self.euro_slot {
            vec![euro_slot(Vec2::new(0.5 * w, h - 9.0 * MM))]
        } else {
            vec![mesh::circle_at(Vec2::new(0.5 * w, h - 9.0 * MM), 3.2 * MM, 20)]
        };
        let frame = Frame::new(Vec3::new(-0.5 * w, t, 0.5 * h), Vec3::X, Vec3::NEG_Z);
        let mut layer = Layer::new();
        board::plate(&mut layer, &frame, &local, &holes, t, |q| Vec2::new(q.x / w, 1.0 - q.y / h));
        part.add(c, &layer.printed);
        part.add(raw, &layer.raw);
        part.hull(hull::cuboid(Vec3::new(-0.5 * w, 0.0, -0.5 * h), Vec3::new(0.5 * w, t, 0.5 * h)));
        let pet = part.material(Material::thin_glass(Vec3::splat(0.97)).roughness(rng.range(&(0.0..0.03))));
        let b = self.bubble;
        let foot = stadium_or_rounded(
            Vec2::new(b.x, b.z),
            bubble_center,
            self.style == BlisterStyle::Clamshell,
            self.style != BlisterStyle::Clamshell && rng.chance(0.5),
        );
        let mut shell = bubble_shell(&foot, t, b.y);
        if self.style == BlisterStyle::Clamshell {
            shell.append(&clamshell_flange(self.card, self.corner, t + 0.1 * MM, 16.0 * MM));
            part.hull(hull::cuboid(
                Vec3::new(-0.5 * w - 1.0 * MM, -0.4 * MM, -0.5 * h - 1.0 * MM),
                Vec3::new(0.5 * w + 1.0 * MM, t + 0.5 * MM, 0.5 * h + 17.0 * MM),
            ));
        }
        part.add(pet, &shell);
        part.hull(hull::cuboid(
            Vec3::new(bubble_center.x - 0.5 * b.x, t, bubble_center.y - 0.5 * b.z),
            Vec3::new(bubble_center.x + 0.5 * b.x, t + b.y, bubble_center.y + 0.5 * b.z),
        ));
        part.name =
            format!("{} {:.0} × {:.0} mm, {n} × {}", self.style.name(), w / MM, h / MM, if cells { "AA cells" } else { self.contents });
    }

    fn hardware_title(&self) -> &'static str {
        match self.contents {
            "hex_nut" | "jam_nut" => "Hex Nuts",
            "plain_washer" | "large_washer" => "Flat Washers",
            "spring_washer" => "Spring Washers",
            "dowel_pin" => "Dowel Pins",
            "split_pin" => "Split Pins",
            _ => "Retaining Clips",
        }
    }

    fn bubble_center(&self) -> Vec2 {
        let h = self.card.y;
        Vec2::new(0.0, 0.5 * h - 0.5 * self.bubble.z - 0.1 * h)
    }

    fn place_cells(&self, part: &mut Part, rng: &mut Rng, center: Vec2) -> u32 {
        let t = self.thickness;
        let b = self.bubble;
        let r = (0.5 * b.y - 1.5 * MM).clamp(3.0 * MM, 7.2 * MM);
        let length = (5.5 * r).min(b.z - 4.0 * MM);
        let n = (self.count.min(((b.x - 4.0 * MM) / (2.0 * r + 1.5 * MM)).floor().max(1.0) as u32)).max(1);
        let hue = rng.f32();
        let jacket = part.material(Material::plastic(hsv(hue, 0.85, 0.75), 0.35).clearcoat(0.5, 0.1));
        let tip = part.material(Material::metal(Vec3::splat(0.82), 0.25));
        for k in 0..n {
            let x = (k as f32 - 0.5 * (n - 1) as f32) * (2.0 * r + 1.5 * MM);
            let body = mesh::cylinder(r, 0.0, length - 1.2 * MM, 0.5 * MM, 32);
            let nipple = mesh::cylinder(0.32 * r, length - 1.2 * MM, length, 0.2 * MM, 16);
            let at = Affine3A::from_translation(Vec3::new(center.x + x, t + r + 0.1 * MM, center.y + 0.5 * length))
                * Affine3A::from_rotation_x(-FRAC_PI_2);
            part.add(jacket, &body.transformed(at));
            part.add(tip, &nipple.transformed(at));
        }
        n
    }

    fn place_hardware(&self, part: &mut Part, rng: &mut Rng, center: Vec2) -> u32 {
        let (t, b) = (self.thickness, self.bubble);
        let kind = crate::find(self.contents).expect("a catalog kind");
        let mut item = kind.generate(rng);
        for _ in 0..12 {
            let e = item.bounds().max - item.bounds().min;
            let mut sorted = [e.x, e.y, e.z];
            sorted.sort_by(f32::total_cmp);
            if sorted[0] < b.y - 2.0 * MM && sorted[2] < 0.45 * b.x.min(b.z) {
                break;
            }
            item = kind.generate(rng);
        }
        let e = item.bounds().max - item.bounds().min;
        let lay = if e.y <= e.x && e.y <= e.z {
            Quat::IDENTITY
        } else if e.x <= e.z {
            Quat::from_rotation_z(FRAC_PI_2)
        } else {
            Quat::from_rotation_x(FRAC_PI_2)
        };
        let size = (Mat3::from_quat(lay) * e).abs();
        let per_row = ((b.x - 4.0 * MM) / (size.x + 3.0 * MM)).floor().max(1.0) as u32;
        let rows = self.count.div_ceil(per_row).min(((b.z - 4.0 * MM) / (size.z + 3.0 * MM)).floor().max(1.0) as u32);
        let n = self.count.min(per_row * rows);
        for k in 0..n {
            let (i, j) = (k % per_row, k / per_row);
            let in_row = (n - j * per_row).min(per_row);
            let px = (i as f32 - 0.5 * (in_row - 1) as f32) * (size.x + 3.0 * MM);
            let pz = (j as f32 - 0.5 * (rows - 1) as f32) * (size.z + 3.0 * MM);
            let at = Affine3A::from_rotation_translation(lay, Vec3::new(center.x + px, t + 0.5 * size.y + 0.05 * MM, center.y + pz));
            part.append(&item, at, 0);
        }
        n
    }
}

fn heat_seal(art: &mut Art, card: Vec2) {
    let pitch = 1.5 * MM;
    let ink = Ink::foil(Vec3::splat(0.62), 0.5);
    let reach = card.x + card.y;
    let mut s = -reach;
    while s < reach {
        art.line(Vec2::new(s, 0.0), Vec2::new(s + card.y, card.y), 0.28 * MM, ink);
        art.line(Vec2::new(s + card.y, 0.0), Vec2::new(s, card.y), 0.28 * MM, ink);
        s += pitch;
    }
}

fn tablet_disc(r: f32, thick: f32) -> Shape {
    let edge = 0.3 * thick;
    let rows = [
        (Vec2::new(0.0, 0.0), 1),
        (Vec2::new(0.55 * r, 0.03 * thick), 1),
        (Vec2::new(0.9 * r, 0.18 * thick), 1),
        (Vec2::new(r, edge), 1),
        (Vec2::new(r, thick - edge), 1),
        (Vec2::new(0.9 * r, 0.82 * thick), 1),
        (Vec2::new(0.55 * r, 0.97 * thick), 1),
        (Vec2::new(0.0, thick), 1),
    ];
    let points: Vec<Vec2> = rows.iter().map(|&(p, _)| p).collect();
    mesh::revolve(&points, 32)
}

fn capsule_half(r: f32, body: f32, sign: f32) -> Shape {
    let mut points = Vec::with_capacity(12);
    for k in 0..=6 {
        let a = FRAC_PI_2 * k as f32 / 6.0;
        points.push(Vec2::new(r * a.sin(), sign * (body + r * a.cos())));
    }
    points.push(Vec2::new(r, 0.0));
    points.reverse();
    let mut shape = mesh::revolve(&points, 24);
    if sign < 0.0 {
        shape = shape.flipped();
    }
    shape
}

fn dome(cavity: Cavity, height: f32, at: Vec3) -> Shape {
    let half = cavity.half();
    let (foot, shrink) = (cavity_outline(cavity, 2.0 * half.x.max(half.y)), 0.28f32);
    let rows = [(1.08, 0.0), (1.0, 0.04), (0.97, 0.45), (0.86, 0.8), (0.6, 0.97), (shrink, 1.0)];
    let ring = |scale: f32| foot.iter().map(|p| Vec2::new(p.x * scale, p.y * scale)).collect::<Vec<_>>();
    let grid_rows: Vec<Vec<Vec3>> =
        rows.iter().map(|&(scale, y)| ring(scale).iter().map(|p| at + Vec3::new(p.x, height * y, p.y)).collect()).collect();
    let mut shell = mesh::grid(&grid_rows, true);
    let top: Vec<Vec3> = ring(shrink).iter().map(|p| at + Vec3::new(p.x, height, p.y)).collect();
    shell.fan(&top, true);
    shell
}

fn crushed_dome(cavity: Cavity, height: f32, at: Vec3, seed: u32) -> Shape {
    let phase = seed as f32 * 1.7;
    dome(cavity, height, at).deform(move |p| {
        let q = p - at;
        let ripple = 1.0 + 0.45 * ((q.x * 900.0 + phase).sin() * (q.z * 1300.0).cos());
        Vec3::new(p.x, at.y + q.y * 0.35 * ripple, p.z)
    })
}

fn torn_foil(cavity: Cavity, at: Vec3) -> Shape {
    let half = cavity.half();
    let rim: Vec<Vec3> =
        cavity_outline(cavity, 2.0 * half.x.max(half.y)).iter().map(|p| at + Vec3::new(0.7 * p.x, 0.02 * MM, 0.7 * p.y)).collect();
    let mut s = Shape::new();
    s.fan(&rim, true);
    s
}

fn dome_hull(cavity: Cavity, height: f32, at: Vec3) -> Vec<Vec3> {
    let half = cavity.half();
    let e = Vec3::new(half.x, 0.0, half.y);
    hull::cuboid(at - e, at + e + Vec3::Y * height)
}

fn cavity_outline(cavity: Cavity, _size: f32) -> Vec<Vec2> {
    match cavity {
        Cavity::Round { diameter } => mesh::circle(0.5 * diameter, 36),
        Cavity::Oval { width, length } => (0..40)
            .map(|k| {
                let a = TAU * k as f32 / 40.0;
                Vec2::new(0.5 * length * a.cos(), 0.5 * width * a.sin())
            })
            .collect(),
        Cavity::Capsule { width, length } => {
            mesh::slot(Vec2::new(-(0.5 * length - 0.5 * width), 0.0), Vec2::new(0.5 * length - 0.5 * width, 0.0), 0.5 * width, 12)
        }
    }
}

fn stadium_or_rounded(size: Vec2, center: Vec2, clamshell: bool, stadium: bool) -> Vec<Vec2> {
    let radius = if stadium {
        0.48 * size.min_element()
    } else if clamshell {
        7.0 * MM
    } else {
        5.0 * MM
    };
    let mut foot: Vec<Vec2> = mesh::rounded_rect(size, radius).into_iter().map(|p| Vec2::new(p.x + center.x, -(p.y + center.y))).collect();
    foot.reverse();
    foot
}

fn bubble_shell(foot: &[Vec2], t: f32, height: f32) -> Shape {
    let draft = -0.08 * height;
    let profile = [
        Vec2::new(4.5 * MM, t),
        Vec2::new(4.5 * MM, t + 0.3 * MM),
        Vec2::new(0.3 * MM, t + 0.3 * MM),
        Vec2::new(0.0, t + 0.9 * MM),
        Vec2::new(draft, t + height - 2.8 * MM),
        Vec2::new(draft - 1.0 * MM, t + height - 0.7 * MM),
        Vec2::new(draft - 2.6 * MM, t + height),
    ];
    let mut shell = mesh::lathe(foot, &profile);
    shell.append(&mesh::cap(foot, draft - 2.6 * MM, t + height, true, &[]));
    shell.append(&mesh::cap(foot, 4.5 * MM, t, false, &[]));
    shell
}

fn clamshell_flange(card: Vec2, corner: f32, y: f32, tab: f32) -> Shape {
    let size = Vec2::new(card.x + 2.0 * MM, card.y + tab + 2.0 * MM);
    let offset = Vec2::new(0.0, -0.5 * tab);
    let outer: Vec<Vec2> =
        mesh::rounded_rect(size, corner + 1.0 * MM).into_iter().map(|p| Vec2::new(p.x + offset.x, -(p.y + offset.y))).collect();
    let window: Vec<Vec2> = mesh::rounded_rect(card - Vec2::splat(5.0 * MM), (corner - 2.0 * MM).max(1.0 * MM))
        .into_iter()
        .map(|p| Vec2::new(p.x, -p.y))
        .collect();
    let slot = euro_slot(Vec2::new(0.0, 0.5 * card.y + 0.45 * tab));
    let mut shape = mesh::plate_xz(&outer, &[window, slot.clone()], y, y + 0.35 * MM, 0.08 * MM);
    shape.append(&mesh::plate_xz(&outer, &[slot], -0.4 * MM, -0.05 * MM, 0.08 * MM));
    let hinge = mesh::cylinder(0.9 * MM, -0.5 * size.y, 0.5 * size.y, 0.2 * MM, 12)
        .transformed(Affine3A::from_translation(Vec3::new(-0.5 * size.x, y, -offset.y)) * Affine3A::from_rotation_x(FRAC_PI_2));
    shape.append(&hinge);
    shape
}

fn euro_slot(center: Vec2) -> Vec<Vec2> {
    let hole = [
        Vec2::new(-11.0, -2.0),
        Vec2::new(-11.0, 2.0),
        Vec2::new(-3.2, 2.0),
        Vec2::new(-2.2, 3.6),
        Vec2::new(0.0, 4.6),
        Vec2::new(2.2, 3.6),
        Vec2::new(3.2, 2.0),
        Vec2::new(11.0, 2.0),
        Vec2::new(11.0, -2.0),
    ];
    hole.iter().map(|p| center + *p * MM).collect()
}

fn paint_pharma_back(art: &mut Art, spec: &BlisterPack, p: &Pills, drug: &str, strength: &str, ink: Ink, rng: &mut Rng) {
    let (w, h) = (spec.card.x, spec.card.y);
    let size = (0.07 * h).clamp(1.5 * MM, 3.2 * MM);
    let mut y = 1.4 * size;
    let mut row = 0;
    let line = format!("{drug} {strength}   {}", graphics::brand(rng));
    while y < h {
        let step = line.chars().count() as f32 * size * 0.62;
        let mut x = if row % 2 == 0 { 2.0 * MM } else { 2.0 * MM - 0.4 * step };
        while x < w {
            art.text(Vec2::new(x, y), size, Type::SANS, Align::Left, &line, ink);
            x += step + 3.0 * MM;
        }
        y += 2.4 * size;
        row += 1;
    }
    tear_lines(art, spec.card, p);
    if p.days {
        const DAYS: [&str; 7] = ["MON", "TUE", "WED", "THU", "FRI", "SAT", "SUN"];
        for (k, day) in DAYS.iter().enumerate() {
            let x = 0.5 * w + (k as f32 - 3.0) * p.pitch.x;
            for row_z in [0.5 * h - 0.5 * p.pitch.y, 0.5 * h + 0.5 * p.pitch.y] {
                art.text(Vec2::new(x, row_z + 0.9 * MM), 1.6 * MM, Type::BOLD, Align::Center, day, ink);
            }
        }
    }
    let batch = format!("LOT {}  EXP {:02}/{}", crate::text::code(rng, 2, 4), rng.count(&(1..13)), rng.count(&(26..31)));
    art.text(Vec2::new(0.5 * w, h - 1.2 * MM), 1.7 * MM, Type::BOLD, Align::Center, &batch, ink);
}

fn tear_lines(art: &mut Art, card: Vec2, p: &Pills) {
    let (w, h) = (card.x, card.y);
    let dash = 0.35 * MM;
    for k in 1..p.rows {
        let z = 0.5 * h + (k as f32 - 0.5 * p.rows as f32) * p.pitch.y;
        tear_line(art, Vec2::new(0.0, z), Vec2::new(w, z), dash);
    }
    for k in 1..p.cols {
        let x = 0.5 * w + (k as f32 - 0.5 * p.cols as f32) * p.pitch.x;
        tear_line(art, Vec2::new(x, 0.0), Vec2::new(x, h), dash);
    }
}

fn tear_line(art: &mut Art, a: Vec2, b: Vec2, width: f32) {
    let ink = Ink::new(Vec3::splat(0.2), 0.6);
    let total = a.distance(b);
    let dir = (b - a).normalize();
    let (dash, gap) = (1.3 * MM, 0.9 * MM);
    let mut s = 0.0;
    while s < total {
        art.line(a + dir * s, a + dir * (s + dash).min(total), width, ink);
        s += dash + gap;
    }
}

fn paint_retail(art: &mut Art, spec: &BlisterPack, title: &str, count: u32, pal: &Palette, bubble: Vec2, rng: &mut Rng) {
    let (w, h) = (spec.card.x, spec.card.y);
    let name = graphics::brand(rng);
    let style = Type::sample_display(rng);
    let at = |p: Vec2| p + 0.5 * spec.card;
    art.whole();
    let header = 0.17 * h;
    art.rect(Vec2::ZERO, Vec2::new(w, header), matte(pal.band));
    let on_ground = matte(readable(pal.ground));
    let on_band = matte(readable(pal.band));
    let bubble_top = at(bubble).y - 0.5 * spec.bubble.z;
    let bubble_bottom = at(bubble).y + 0.5 * spec.bubble.z;
    let brand_size = (0.09 * h).min(0.32 * (bubble_top - header));
    let brand_y = header + 1.15 * brand_size;
    art.fit_text(Vec2::new(0.5 * w, brand_y), brand_size, 0.84 * w, style, Align::Center, &name, on_ground);
    let title_size = (0.05 * h).min(0.3 * (bubble_top - brand_y - 2.0 * MM));
    if title_size > 2.4 * MM {
        art.fit_text(Vec2::new(0.5 * w, bubble_top - 4.5 * MM), title_size, 0.84 * w, Type::BOLD, Align::Center, title, on_ground);
    }
    let bubble_card = Vec2::new(spec.bubble.x, spec.bubble.z);
    art.rounded(at(bubble) - 0.5 * bubble_card, at(bubble) + 0.5 * bubble_card, 3.0 * MM, matte(pal.paper));
    let lower = bubble_bottom + 5.0 * MM;
    if lower + 9.5 * MM < h {
        art.rect(Vec2::new(0.0, lower), Vec2::new(w, h), matte(pal.band));
        let qty = format!("{title}  -  {count} pcs");
        art.fit_text(Vec2::new(0.06 * w, lower + 7.0 * MM), 3.2 * MM, 0.56 * w, Type::BOLD, Align::Left, &qty, on_band);
        graphics::text_block(art, Vec2::new(0.06 * w, lower + 10.0 * MM), Vec2::new(0.56 * w, h - 2.0 * MM), 1.2 * MM, on_band, rng);
    }
    let code = Vec2::new((0.38 * w).min(30.0 * MM), (0.1 * h).min(18.0 * MM));
    graphics::ean13(art, Vec2::new(w - code.x - 3.0 * MM, h - code.y - 3.0 * MM), code, rng, pal.paper, Vec3::splat(0.02));
    graphics::recycle(art, Vec2::new(0.12 * w, 0.5 * header), 5.0 * MM, on_band);
}

pub fn blister_pack(rng: &mut Rng) -> Part {
    BlisterPack::sample(rng).build(rng)
}
