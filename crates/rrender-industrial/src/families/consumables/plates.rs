use std::sync::Arc;

use glam::{Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;
use rrender_model::color::srgb8_to_linear;

use crate::families::handling::shapes::{ChamferedHole, plate};
use crate::mesh::{Corner, rounded};
use crate::metric::MM;
use crate::text::Canvas;
use crate::{Part, hull};

fn code(rng: &mut Rng, letters: usize, digits: usize) -> String {
    let mut s: String = (0..letters).map(|_| (b'A' + rng.below(26) as u8) as char).collect();
    if letters > 0 && digits > 0 {
        s.push('-');
    }
    s.extend((0..digits).map(|_| (b'0' + rng.below(10) as u8) as char));
    s
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum NameplateMaterial {
    Aluminium,
    Stainless,
    Plastic([u8; 3]),
}

impl NameplateMaterial {
    fn name(self) -> &'static str {
        match self {
            NameplateMaterial::Aluminium => "anodized aluminium",
            NameplateMaterial::Stainless => "stainless steel",
            NameplateMaterial::Plastic(_) => "laminated plastic",
        }
    }

    fn background(self) -> [u8; 3] {
        match self {
            NameplateMaterial::Aluminium => [232, 233, 235],
            NameplateMaterial::Stainless => [200, 198, 192],
            NameplateMaterial::Plastic(c) => c,
        }
    }
}

#[derive(Clone, Debug)]
pub struct Nameplate {
    pub w: f32,
    pub h: f32,
    pub thickness: f32,
    pub material: NameplateMaterial,
    pub holes: Vec<Vec2>,
}

impl Nameplate {
    pub fn sample(rng: &mut Rng) -> Self {
        let (w, h) = *rng.choose(&[
            (40.0f32, 20.0f32),
            (50.0, 25.0),
            (60.0, 30.0),
            (70.0, 40.0),
            (80.0, 50.0),
            (90.0, 55.0),
            (100.0, 60.0),
            (120.0, 80.0),
            (150.0, 100.0),
        ]);
        let (material, thickness) = match rng.below(10) {
            0..=4 => (NameplateMaterial::Aluminium, *rng.choose(&[0.5f32, 0.8, 1.0])),
            5..=6 => (NameplateMaterial::Stainless, *rng.choose(&[0.5f32, 0.6, 0.8])),
            _ => (
                NameplateMaterial::Plastic(*rng.choose(&[[235u8, 235, 230], [210, 210, 212], [230, 200, 40]])),
                *rng.choose(&[1.0f32, 1.6]),
            ),
        };
        let count = if rng.chance(0.75) { 4 } else { 2 };
        Self { w, h, thickness, material, holes: Self::standard_holes(w, h, count) }
    }

    pub fn standard_holes(w: f32, h: f32, count: u32) -> Vec<Vec2> {
        let (wm, hm) = (w * MM, h * MM);
        let px_per_mm = (640.0 / w).clamp(4.0, 12.0);
        let margin = (3.5 * px_per_mm) as i32;
        let inset = margin as f32 / px_per_mm * MM * 0.5 + Self::hole_radius_for(w);
        if count == 4 {
            vec![Vec2::new(inset, inset), Vec2::new(wm - inset, inset), Vec2::new(wm - inset, hm - inset), Vec2::new(inset, hm - inset)]
        } else {
            vec![Vec2::new(inset, 0.5 * hm), Vec2::new(wm - inset, 0.5 * hm)]
        }
    }

    fn hole_radius_for(w: f32) -> f32 {
        (if w >= 80.0 { 2.2 } else { 1.7 }) * MM
    }

    pub fn hole_diameter(&self) -> f32 {
        2.0 * Self::hole_radius_for(self.w)
    }

    pub fn hole_centers(&self) -> Vec<Vec3> {
        self.holes.iter().map(|p| p.extend(0.0)).collect()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (w, h, t) = (self.w, self.h, self.thickness);
        let material_name = self.material.name();
        let metal = !matches!(self.material, NameplateMaterial::Plastic(_));
        let background = self.material.background();
        let mut part = Part::new("nameplate", format!("Rating plate {w:.0}×{h:.0}×{t}, {material_name}, {} holes", self.holes.len()));

        let px_per_mm = (640.0 / w).clamp(4.0, 12.0);
        let (tw, th) = ((w * px_per_mm) as i32, (h * px_per_mm) as i32);
        let mut c = Canvas::new(tw as u32, th as u32, background);
        let ink = [18u8, 18, 20];
        let brand = *rng.choose(&[[20u8, 60, 150], [180, 25, 25], [20, 20, 22], [0, 110, 70], [230, 120, 0]]);
        let margin = (3.5 * px_per_mm) as i32;
        let hole_r = Self::hole_radius_for(w);
        c.frame(margin / 2, margin / 2, tw - margin / 2, th - margin / 2, (0.25 * px_per_mm).max(1.0) as i32, ink);
        let band = (th as f32 * rng.range(&(0.16..0.24))) as i32;
        let left = margin + (2.0 * hole_r / MM * px_per_mm) as i32;
        let right = tw - left;
        c.rect(left, th - margin - band, right, th - margin, brand, true);
        let s_head = ((band as f32 * 0.6) / 5.0).max(1.0) as i32;
        let letters = 3 + rng.below(4);
        let maker = code(rng, letters, 0);
        c.small_text(left + s_head * 2, th - margin - band + (band - 5 * s_head) / 2, s_head, &maker, [250, 250, 250]);
        let fields = [
            ("TYPE", code(rng, 2, 3)),
            ("S/N", code(rng, 0, 7)),
            ("U", format!("{}V", rng.choose(&["24", "230", "400", "690"]))),
            ("F", format!("{}HZ", rng.choose(&["50", "60"]))),
            ("P", format!("{}.{}KW", rng.below(30), rng.below(10))),
            ("I", format!("{}.{}A", 1 + rng.below(40), rng.below(10))),
            ("IP", rng.choose(&["54", "55", "65", "67"]).to_string()),
            ("YEAR", format!("{}", 2015 + rng.below(12))),
        ];
        let body_top = th - margin - band - margin / 2;
        let rows = (fields.len() / 2) as i32;
        let s = ((body_top - 2 * margin) / (8 * rows + 12)).max(1);
        let rows = rows.min(((body_top - 2 * margin - 12 * s) / (8 * s)).max(1));
        let row_h = 8 * s;
        let code_size = (row_h * 2).min(tw / 5);
        for (k, (label, value)) in fields.iter().enumerate().take(2 * rows as usize) {
            let col = (k % 2) as i32;
            let row = (k / 2) as i32;
            let x = left + col * (right - left - code_size) / 2;
            let y = body_top - (row + 1) * row_h;
            let end = c.small_text(x, y, s, label, ink);
            c.small_text(end.max(x + 5 * 4 * s), y, s, value, ink);
            c.rect(x, y - s, x + (right - left - code_size) / 2 - 3 * s, y - s + (s / 2).max(1), [150, 150, 150], true);
        }
        let (cx, cy) = (right - code_size, margin + s);
        if rng.chance(0.5) {
            let mut x = cx;
            while x < right {
                let bar = 1 + rng.below(3) as i32;
                if rng.chance(0.55) {
                    c.rect(x, cy, x + bar, cy + code_size, ink, true);
                }
                x += bar;
            }
        } else {
            let n = 21;
            let m = (code_size / n).max(1);
            for i in 0..n {
                for j in 0..n {
                    let finder = |a: i32, b: i32| (a < 7 && b < 7) || (a >= n - 7 && b < 7) || (a < 7 && b >= n - 7);
                    let on = if finder(i, j) {
                        let (fi, fj) = (if i >= n - 7 { i - (n - 7) } else { i }, if j >= n - 7 { j - (n - 7) } else { j });
                        let ring = fi.min(fj).min(6 - fi).min(6 - fj);
                        ring != 1
                    } else {
                        rng.chance(0.5)
                    };
                    if on {
                        c.rect(cx + i * m, cy + j * m, cx + (i + 1) * m, cy + (j + 1) * m, ink, true);
                    }
                }
            }
        }
        c.small_text(left, margin + s, 2 * s, "CE", ink);
        let (color, mr) = c.textures(if metal { 0.35 } else { 0.4 }, 0.55, metal);
        let color = part.texture(Arc::new(color));
        let mr = part.texture(Arc::new(mr));
        let mut print = Material::metal(Vec3::ONE, 1.0).base_texture(color).uv_scale(Vec2::new(1.0 / (w * MM), 1.0 / (h * MM)));
        print.metallic_roughness_texture = Some(mr);
        let print = part.material(print);
        let back = Vec3::from_array(background.map(srgb8_to_linear));
        let plain = if metal { Material::metal(back, 0.35) } else { Material::plastic(back, 0.4) };
        let body = part.material(plain);

        let (wm, hm, tm) = (w * MM, h * MM, t * MM);
        let corner = (0.06 * h).clamp(1.5, 5.0) * MM;
        let outline = rounded(&[Vec2::ZERO, Vec2::new(wm, 0.0), Vec2::new(wm, hm), Vec2::new(0.0, hm)], &[Corner::Fillet(corner); 4], true);
        let holes: Vec<ChamferedHole> = self.holes.iter().map(|&p| ChamferedHole::round(p, hole_r, 0.0)).collect();
        let film = 0.02 * MM;
        part.add(body, &plate(&outline, &holes, 0.0, tm - film, 0.15 * tm, 0.0));
        part.add(print, &plate(&outline, &holes, tm - film, tm, 0.0, 0.0));
        part.hull(hull::cuboid(Vec3::ZERO, Vec3::new(wm, hm, tm)));
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn nameplate(rng: &mut Rng) -> Part {
    Nameplate::sample(rng).build(rng)
}
