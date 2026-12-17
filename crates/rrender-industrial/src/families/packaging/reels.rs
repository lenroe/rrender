use std::f32::consts::{PI, TAU};

use glam::{Affine3A, Vec2, Vec3, Vec3A};
use rrender_model::Rng;
use rrender_model::Symmetry;
use rrender_model::{FinishLayer, Mask, Material};

use super::loft::{RoundRect, block, fillets_closed, loft};
use crate::mesh::{Shape, circle, circle_at, plate_xz, revolve_closed, tube};
use crate::metric::MM;
use crate::{Part, hull};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ReelColor {
    pub name: &'static str,
    pub rgb: Vec3,
}

#[derive(Clone, Copy, Debug)]
pub struct TapeReel {
    pub diameter: f32,
    pub hub: f32,
    pub inside: f32,
    pub flange: f32,
    pub windows: u32,
    pub ribs: bool,
    pub color: ReelColor,
}

pub const TAPE_WIDTHS: &[(f32, f32)] = &[(8.0, 3.5), (12.0, 5.5), (16.0, 7.5), (24.0, 11.5), (32.0, 14.2), (44.0, 20.2)];

const SPROCKET: (f32, f32, f32) = (1.5 * MM, 4.0 * MM, 1.75 * MM);

impl TapeReel {
    pub const ARBOR: f32 = 13.0 * MM;

    pub fn sample(rng: &mut Rng) -> Self {
        let (width, _) = *rng.choose(&TAPE_WIDTHS[..5]);
        Self::for_tape(width * MM, rng)
    }

    pub fn for_tape(width: f32, rng: &mut Rng) -> Self {
        let small = width <= 16.0 * MM && rng.chance(0.65);
        let (diameter, hub) = if small {
            (178.0 * MM, *rng.choose(&[50.0, 55.0, 60.0]) * MM)
        } else {
            (*rng.choose(&[330.0, 330.0, 380.0]) * MM, *rng.choose(&[80.0, 100.0, 100.0]) * MM)
        };
        let color = match rng.below(10) {
            0..=4 => ReelColor { name: "blue", rgb: Vec3::new(0.08, 0.28, 0.62) },
            5..=7 => ReelColor { name: "black", rgb: Vec3::splat(0.03) },
            _ => ReelColor { name: "white", rgb: Vec3::new(0.82, 0.83, 0.82) },
        };
        Self {
            diameter,
            hub,
            inside: width + rng.range(&(0.4..1.6)) * MM,
            flange: rng.range(&(1.3..2.2)) * MM * if small { 1.0 } else { 1.2 },
            windows: if small || rng.chance(0.5) { 3 } else { 6 },
            ribs: !small || rng.chance(0.3),
            color,
        }
    }

    pub fn floor(&self) -> f32 {
        self.flange
    }

    pub fn width(&self) -> f32 {
        self.inside + 2.0 * self.flange
    }

    pub fn core(&self) -> f32 {
        0.5 * self.hub
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let r = 0.5 * self.diameter;
        let rh = self.core();
        let f = self.flange;
        let h = self.width();
        let ring = 0.5 * Self::ARBOR + rng.range(&(3.0..5.0)) * MM;
        let segments = 128;
        let mut s = Shape::new();
        let (w0, w1) = (rh + rng.range(&(6.0..12.0)) * MM, r - rng.range(&(0.06..0.12)) * r);
        let n = self.windows;
        let spoke = TAU * w1 / n as f32 * rng.range(&(0.32..0.5));
        let window = |k: u32| -> Vec<Vec2> {
            let center = TAU * (k as f32 + 0.5) / n as f32;
            let open = |radius: f32| (PI / n as f32 - 0.5 * spoke / radius).max(0.15);
            let (a0, a1) = (center - open(w1), center + open(w1));
            let (b0, b1) = (center - open(w0), center + open(w0));
            let mut p: Vec<Vec2> = (0..=24).map(|i| Vec2::from_angle(a0 + (a1 - a0) * i as f32 / 24.0) * w1).collect();
            p.extend((0..=12).map(|i| Vec2::from_angle(b1 + (b0 - b1) * i as f32 / 12.0) * w0));
            let mut radii = vec![0.0; p.len()];
            for i in [0, 24, 25, p.len() - 1] {
                radii[i] = 3.0 * MM;
            }
            fillets_closed(&p, &radii, 3)
        };
        let drive = rng.range(&(3.5..6.0)) * MM;
        let drive_at = 0.5 * (ring + rh);
        let mut holes: Vec<Vec<Vec2>> = (0..n).map(window).collect();
        if drive_at - drive > ring + 1.0 * MM && drive_at + drive < rh - 1.5 * MM {
            for k in 0..3 {
                let c = Vec2::from_angle(TAU * (k as f32 + 0.5) / 3.0) * drive_at;
                holes.push(circle_at(c, drive, 24));
            }
        }
        let rim = circle(r, segments);
        let arbor = circle(ring - 0.3 * MM, 48);
        let mut flange_holes = holes.clone();
        flange_holes.push(arbor);
        for (y0, y1) in [(0.0, f), (h - f, h)] {
            s.append(&plate_xz(&rim, &flange_holes, y0, y1, 0.0));
        }
        let barrel = rng.range(&(1.5..2.5)) * MM;
        s.append(&tube(rh - barrel, rh, f - 0.3 * MM, h - f + 0.3 * MM, 0.0, 96));
        let mut bore = Vec::new();
        for k in 0..3 {
            let a = TAU * k as f32 / 3.0;
            let slot = 1.0 * MM / (0.5 * Self::ARBOR);
            bore.extend((0..=10).map(|i| Vec2::from_angle(a + slot + (TAU / 3.0 - 2.0 * slot) * i as f32 / 10.0) * 0.5 * Self::ARBOR));
            let deep = 0.5 * Self::ARBOR + 1.5 * MM;
            bore.extend([Vec2::from_angle(a + TAU / 3.0 - slot) * deep, Vec2::from_angle(a + TAU / 3.0 + slot) * deep]);
        }
        s.append(&plate_xz(&circle(ring, 48), &[bore], 0.0, h, 0.0));
        for k in 0..3 {
            let a = TAU * k as f32 / 3.0;
            let web =
                block(Vec2::new(ring - 0.5 * MM, -0.75 * MM), Vec2::new(rh - 0.5 * barrel, 0.75 * MM), f - 0.2 * MM, h - f + 0.2 * MM);
            s.append(&web.transformed(Affine3A::from_rotation_y(-a)));
        }
        if self.ribs {
            for k in 0..n {
                let a = TAU * k as f32 / n as f32;
                for (y0, y1) in [(-0.6 * MM, 0.2 * MM), (h - 0.2 * MM, h + 0.6 * MM)] {
                    let rib = block(Vec2::new(rh, -0.8 * MM), Vec2::new(r - 3.0 * MM, 0.8 * MM), y0, y1);
                    s.append(&rib.transformed(Affine3A::from_rotation_y(-a)));
                }
            }
        }
        let mut part = Part::new(
            "tape_reel",
            format!(
                "Tape reel {:.0} mm ({} in) for {:.0} mm tape, hub {:.0}, PS {}",
                self.diameter / MM,
                (self.diameter / (25.4 * MM)).round(),
                (self.inside / MM).floor(),
                self.hub / MM,
                self.color.name
            ),
        );
        let m = part.material(Material::plastic(self.color.rgb, rng.range(&(0.25..0.45))).clearcoat(0.15, 0.2));
        part.add(m, &s);
        let lift = if self.ribs { 0.6 * MM } else { 0.0 };
        part.hulls([hull::cylinder(r, -lift, f), hull::cylinder(r, h - f, h + lift), hull::cylinder(rh, f, h - f)]);
        part.symmetry(Symmetry::dihedral(Vec3::Y, 3, Vec3::X).transformed(Affine3A::from_translation(Vec3::Y * 0.5 * h)));
        part
    }
}

pub fn tape_reel(rng: &mut Rng) -> Part {
    TapeReel::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TapeKind {
    Embossed,
    Paper,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Winding {
    pub core: f32,
    pub outer: f32,
}

#[derive(Clone, Copy, Debug)]
pub struct CarrierTape {
    pub kind: TapeKind,
    pub width: f32,
    pub pocket_line: f32,
    pub pitch: f32,
    pub pocket: Vec3,
    pub thickness: f32,
    pub pockets: u32,
    pub cover: bool,
    pub vent: bool,
    pub wound: Option<Winding>,
    pub curl: [f32; 2],
    pub color: (&'static str, Vec3),
}

impl CarrierTape {
    pub fn for_part(size: Vec3, paper: bool, rng: &mut Rng) -> Self {
        let paper = paper && size.y < 1.1 * MM && size.z < 2.0 * MM;
        let clearance = rng.range(&(0.05..0.2)) * MM;
        let a0 = size.x + 2.0 * clearance;
        let b0 = size.z + 2.0 * clearance;
        let (width, line) = TAPE_WIDTHS
            .iter()
            .map(|&(w, f)| (w * MM, f * MM))
            .find(|&(w, f)| {
                let (_, _, e1) = SPROCKET;
                f - 0.5 * b0 > 1.0 * MM && e1 + f + 0.5 * b0 < w - 0.6 * MM
            })
            .unwrap_or((44.0 * MM, 20.2 * MM));
        let pitch = [2.0, 4.0, 8.0, 12.0, 16.0, 20.0, 24.0, 32.0, 40.0]
            .iter()
            .map(|p| p * MM)
            .find(|&p| p >= a0 + if paper { 0.5 * MM } else { 1.6 * MM } && (p >= 4.0 * MM || paper))
            .unwrap_or(a0 + 4.0 * MM);
        let (thickness, k0, color) = if paper {
            let t = (size.y + rng.range(&(0.05..0.25)) * MM).max(0.6 * MM);
            let color =
                if rng.chance(0.7) { ("white paper", Vec3::new(0.82, 0.81, 0.77)) } else { ("brown paper", Vec3::new(0.55, 0.42, 0.28)) };
            (t, t, color)
        } else {
            let color = match rng.below(6) {
                0..=3 => ("black PS", Vec3::splat(0.025)),
                4 => ("black PC", Vec3::splat(0.02)),
                _ => ("clear PS", Vec3::new(0.85, 0.9, 0.95)),
            };
            (rng.range(&(0.2..0.4)) * MM, size.y + rng.range(&(0.1..0.3)) * MM, color)
        };
        Self {
            kind: if paper { TapeKind::Paper } else { TapeKind::Embossed },
            width,
            pocket_line: line,
            pitch,
            pocket: Vec3::new(a0, k0, b0),
            thickness,
            pockets: 10,
            cover: !paper || rng.chance(0.9),
            vent: !paper && a0 > 3.0 * MM && rng.chance(0.6),
            wound: None,
            curl: [0.0; 2],
            color,
        }
    }

    fn strip_frame(&self) -> Affine3A {
        match self.wound {
            None => Affine3A::IDENTITY,
            Some(w) => {
                let lift = self.pocket.y + self.thickness;
                Affine3A::from_cols(Vec3A::Z, Vec3A::X, Vec3A::Y, Vec3A::new(w.outer + lift, 0.5 * self.width, 0.0))
            }
        }
    }

    fn segment(&self) -> f32 {
        let p0 = SPROCKET.1;
        let whole = |a: f32, b: f32| ((a / b).round() * b - a).abs() < 1e-6;
        if whole(self.pitch, p0) || !whole(p0, self.pitch) { self.pitch } else { p0 }
    }

    fn segment_frames(&self) -> Vec<Affine3A> {
        let seg = self.segment();
        let n = ((self.pockets as f32 * self.pitch / seg - 1e-4).ceil() as usize).max(1);
        let (mut at, mut heading) = (Vec3::ZERO, 0.0f32);
        (0..n)
            .map(|k| {
                let frame = Affine3A::from_translation(at) * Affine3A::from_rotation_z(heading);
                let curl = self.curl[0] + (self.curl[1] - self.curl[0]) * (k as f32 + 0.5) / n as f32;
                at += Vec3::new(heading.cos(), heading.sin(), 0.0) * seg;
                heading -= curl * seg;
                frame
            })
            .collect()
    }

    pub fn pocket(&self, i: u32) -> Affine3A {
        let floor = match self.kind {
            TapeKind::Embossed => -self.pocket.y,
            TapeKind::Paper => -self.thickness - 0.02 * MM,
        };
        let frames = self.segment_frames();
        let x = (i as f32 + 0.5) * self.pitch;
        let k = ((x / self.segment()) as usize).min(frames.len() - 1);
        let center = Vec3::new(x - k as f32 * self.segment(), floor, -0.5 * self.width + SPROCKET.2 + self.pocket_line);
        self.strip_frame() * frames[k] * Affine3A::from_translation(center)
    }

    fn strip(&self, rng: &mut Rng) -> (Shape, Shape) {
        let t = self.thickness;
        let length = self.pockets as f32 * self.pitch;
        let half = 0.5 * self.width;
        let (d0, p0, e1) = SPROCKET;
        let offset = (rng.range(&(0.0..1.0)) * p0).min(p0 - d0 - 0.3 * MM).max(0.5 * d0 + 0.2 * MM);
        let z = -half + e1 + self.pocket_line;
        let a = Vec2::new(self.pocket.x, self.pocket.z);
        let seg = self.segment();
        let arc = 2;
        let (mut sheet, mut cover) = (Shape::new(), Shape::new());
        for (k, frame) in self.segment_frames().into_iter().enumerate() {
            let x0 = k as f32 * seg;
            let l = (x0 + seg).min(length) - x0;
            let outline = [Vec2::new(0.0, -half), Vec2::new(l, -half), Vec2::new(l, half), Vec2::new(0.0, half)];
            let mut holes: Vec<Vec<Vec2>> = Vec::new();
            let mut x = offset + ((x0 - offset) / p0).ceil().max(0.0) * p0 - x0;
            while x + 0.5 * d0 + 0.2 * MM < l {
                if x - 0.5 * d0 > 0.1 * MM {
                    holes.push(circle_at(Vec2::new(x, -half + e1), 0.5 * d0, 16));
                }
                x += p0;
            }
            let mut s = Shape::new();
            for i in 0..self.pockets {
                let cx = (i as f32 + 0.5) * self.pitch - x0;
                if !(0.0..l).contains(&cx) {
                    continue;
                }
                let c = Vec2::new(cx, z);
                match self.kind {
                    TapeKind::Paper => holes.push(RoundRect::new(c, a, 0.1 * MM).points(1)),
                    TapeKind::Embossed => {
                        let k0 = self.pocket.y;
                        let draft = 0.08 * k0;
                        let mouth = RoundRect::new(c, a + Vec2::splat(2.0 * draft), (0.3 * MM).min(0.2 * a.min_element()));
                        holes.push(mouth.points(arc));
                        let floor = mouth.inset(draft);
                        let under = mouth.inset(-t);
                        let underside = [(floor.inset(-t), -k0 - t), (under, -t), (mouth, 0.0)];
                        if self.vent {
                            let v = RoundRect::new(c, Vec2::splat(1.0 * MM), 0.5 * MM);
                            let mut cup = vec![(mouth, 0.0), (floor, -k0), (v, -k0), (v, -k0 - t)];
                            cup.extend(underside);
                            s.append(&loft(&cup, arc));
                        } else {
                            s.append(&loft(&[(mouth, 0.0), (floor, -k0), (RoundRect::point(c), -k0)], arc));
                            let mut cup = vec![(RoundRect::point(c), -k0 - t)];
                            cup.extend(underside);
                            s.append(&loft(&cup, arc));
                        }
                    }
                }
            }
            s.append(&plate_xz(&outline, &holes, -t, 0.0, 0.0));
            sheet.append_at(&s, frame);
            if self.cover {
                let (z0, z1) = (-half + e1 + 0.5 * d0 + 0.6 * MM, half - 0.25 * MM);
                cover.append_at(&block(Vec2::new(0.0, z0), Vec2::new(l, z1), 0.02 * MM, 0.07 * MM), frame);
                if self.kind == TapeKind::Paper {
                    let (lo, hi) = (z - 0.5 * a.y - 0.5 * MM, z + 0.5 * a.y + 0.5 * MM);
                    cover.append_at(&block(Vec2::new(0.0, lo), Vec2::new(l, hi), -t - 0.07 * MM, -t - 0.02 * MM), frame);
                }
            }
        }
        (sheet, cover)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (sheet, cover) = self.strip(rng);
        let frame = self.strip_frame();
        let mut part = Part::new(
            "dressing",
            format!(
                "{} carrier tape {:.0} mm, pitch {:.0} mm, pockets {:.1}×{:.1}×{:.1}, {}{}",
                match self.kind {
                    TapeKind::Embossed => "Embossed",
                    TapeKind::Paper => "Punched paper",
                },
                self.width / MM,
                self.pitch / MM,
                self.pocket.x / MM,
                self.pocket.z / MM,
                self.pocket.y / MM,
                self.color.0,
                match self.wound {
                    Some(w) => format!(", roll Ø{:.0} mm", 2.0 * w.outer / MM),
                    None => format!(", {} pockets", self.pockets),
                }
            ),
        );
        let clear = self.color.0.starts_with("clear");
        let base = if clear {
            Material::glass(1.59).absorption(self.color.1, 0.004).roughness(0.05)
        } else if self.kind == TapeKind::Paper {
            Material::plastic(self.color.1, 0.85)
        } else {
            Material::plastic(self.color.1, rng.range(&(0.3..0.45)))
        };
        let m = part.material(base.clone());
        part.add(m, &sheet.transformed(frame));
        if self.cover {
            let c = part.material(Material::glass(1.57).roughness(rng.range(&(0.05..0.15))));
            part.add(c, &cover.transformed(frame));
        }
        if let Some(w) = self.wound {
            let layer = match self.kind {
                TapeKind::Embossed => self.pocket.y + self.thickness,
                TapeKind::Paper => self.thickness,
            };
            let section = fillets_closed(
                &[Vec2::new(w.outer, 0.0), Vec2::new(w.outer, self.width), Vec2::new(w.core, self.width), Vec2::new(w.core, 0.0)],
                &[0.3 * MM; 4],
                2,
            );
            let roll = revolve_closed(&section, 160);
            let rings = FinishLayer {
                color: Some(self.color.1 * 0.4),
                threshold: 0.55,
                softness: 0.2,
                bump: 0.3,
                ..FinishLayer::new(Mask::Grooves, layer)
            };
            let wm = part.material(base.with_finish(rings));
            part.add(wm, &roll);
        }
        part
    }
}
