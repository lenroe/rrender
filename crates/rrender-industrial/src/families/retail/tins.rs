use std::f32::consts::TAU;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::{Joint, Material, Rng, Symmetry};

use super::art::{Art, Panel};
use super::tin_labels::{self, Layout};
use crate::mesh::{self, Shape, area2, triangulate};
use crate::metric::MM;
use crate::{Part, finish, hull};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TinStyle {
    FoodCan,
    RingPullCan,
    Sardine,
    MintHinged,
    CookieRound,
    TeaCaddy,
    Polish,
}

impl TinStyle {
    pub const ALL: [TinStyle; 7] = [
        TinStyle::FoodCan,
        TinStyle::RingPullCan,
        TinStyle::Sardine,
        TinStyle::MintHinged,
        TinStyle::CookieRound,
        TinStyle::TeaCaddy,
        TinStyle::Polish,
    ];

    pub fn name(self) -> &'static str {
        match self {
            TinStyle::FoodCan => "food can",
            TinStyle::RingPullCan => "ring-pull can",
            TinStyle::Sardine => "sardine tin",
            TinStyle::MintHinged => "hinged mint tin",
            TinStyle::CookieRound => "round cookie tin",
            TinStyle::TeaCaddy => "tea caddy",
            TinStyle::Polish => "polish tin",
        }
    }

    pub fn is_printed_metal(self) -> bool {
        !matches!(self, TinStyle::FoodCan)
    }
}

#[derive(Clone, Debug)]
pub struct Tin {
    pub style: TinStyle,
    pub round: bool,
    pub size: Vec3,
    pub wall: f32,
    pub corner: f32,
    pub lid: f32,
    pub seam: Vec2,
    pub beads: u32,
    pub bead_depth: f32,
    pub ring_pull: bool,
    pub label_top: f32,
    pub roughness: f32,
    pub gold_ends: bool,
    pub label_seed: u64,
}

impl Tin {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = *rng.choose(&TinStyle::ALL);
        Self::of_style(style, rng)
    }

    pub fn of_style(style: TinStyle, rng: &mut Rng) -> Self {
        let mm = |rng: &mut Rng, a: f32, b: f32| rng.range(&(a..b)) * MM;
        let round_size = |d: f32, h: f32| Vec3::new(d, h, d);
        let (size, round) = match style {
            TinStyle::FoodCan | TinStyle::RingPullCan => {
                let d = mm(rng, 54.0, 105.0);
                (round_size(d, d * rng.range(&(1.05..1.75))), true)
            }
            TinStyle::Sardine => (Vec3::new(mm(rng, 95.0, 135.0), mm(rng, 20.0, 38.0), mm(rng, 55.0, 78.0)), false),
            TinStyle::MintHinged => (Vec3::new(mm(rng, 55.0, 105.0), mm(rng, 14.0, 28.0), mm(rng, 30.0, 68.0)), false),
            TinStyle::CookieRound => {
                let d = mm(rng, 140.0, 240.0);
                (round_size(d, d * rng.range(&(0.32..0.65))), true)
            }
            TinStyle::TeaCaddy => {
                let d = mm(rng, 60.0, 105.0);
                let height = d * rng.range(&(1.2..2.2));
                if rng.chance(0.55) { (round_size(d, height), true) } else { (Vec3::new(d, height, d * rng.range(&(0.75..1.0))), false) }
            }
            TinStyle::Polish => {
                let d = mm(rng, 45.0, 92.0);
                (round_size(d, mm(rng, 14.0, 32.0)), true)
            }
        };
        let printed = style.is_printed_metal();
        let lid = match style {
            TinStyle::MintHinged => 0.42 * size.y,
            TinStyle::CookieRound => size.y * rng.range(&(0.22..0.42)),
            TinStyle::TeaCaddy => (size.y * rng.range(&(0.14..0.26))).max(14.0 * MM),
            TinStyle::Polish => 0.5 * size.y,
            _ => 0.0,
        };
        Self {
            style,
            round,
            size,
            wall: mm(rng, 0.16, 0.28),
            corner: if round { 0.0 } else { (0.5 * size.z * rng.range(&(0.28..0.62))).clamp(5.0 * MM, 22.0 * MM) },
            lid,
            seam: Vec2::new(mm(rng, 2.8, 3.5), mm(rng, 1.1, 1.8)),
            beads: match style {
                TinStyle::FoodCan => rng.count(&(5..16)),
                TinStyle::RingPullCan if rng.chance(0.5) => rng.count(&(3..9)),
                _ => 0,
            },
            bead_depth: mm(rng, 0.45, 1.05),
            ring_pull: match style {
                TinStyle::RingPullCan | TinStyle::Sardine => true,
                TinStyle::FoodCan => rng.chance(0.25),
                _ => false,
            },
            label_top: rng.range(&(0.82..0.94)),
            roughness: if printed { rng.range(&(0.15..0.34)) } else { rng.range(&(0.35..0.6)) },
            gold_ends: rng.chance(0.35),
            label_seed: rng.next_u64(),
        }
    }

    pub fn label_px(&self) -> u32 {
        match self.style {
            TinStyle::CookieRound => 2048,
            _ => 1536,
        }
    }

    pub fn perimeter(&self) -> f32 {
        Plan::new(self).perimeter
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let name = format!(
            "{} {:.0} × {:.0} × {:.0} mm, {:.2} mm plate",
            self.style.name(),
            self.size.x / MM,
            self.size.z / MM,
            self.size.y / MM,
            self.wall / MM
        );
        let mut part = Part::new("tin", name);
        let plan = Plan::new(self);
        let layout = Layout::new(plan.perimeter, self.side_height(), self.top_size());
        let mut label_rng = Rng::new(self.label_seed);
        let art = tin_labels::paint(self, &layout, &mut label_rng);
        let lacquer = Material::plastic(Vec3::ONE, self.roughness).clearcoat(if self.style.is_printed_metal() { 0.85 } else { 0.25 }, 0.05);
        let printed = art.material(&mut part, lacquer.worn(0.04, 0.03, 0.0), self.style.is_printed_metal());
        let bare_color = if self.gold_ends { Some(Vec3::new(0.82, 0.66, 0.34)) } else { None };
        let bare = bare_metal(rng, bare_color);
        let builder = Builder { tin: self, plan: &plan, art: &art, layout: &layout, printed, bare };
        match self.style {
            TinStyle::FoodCan | TinStyle::RingPullCan => builder.can(&mut part),
            TinStyle::Sardine => builder.sardine(&mut part),
            TinStyle::MintHinged => builder.mint(&mut part),
            TinStyle::CookieRound | TinStyle::TeaCaddy | TinStyle::Polish => builder.slip(&mut part),
        }
        part.symmetry(Symmetry::none());
        part
    }

    pub fn side_height(&self) -> f32 {
        match self.style {
            TinStyle::FoodCan => self.size.y * self.label_top,
            _ => self.size.y,
        }
    }

    fn top_size(&self) -> Vec2 {
        Vec2::new(self.size.x, self.size.z)
    }
}

fn bare_metal(rng: &mut Rng, color: Option<Vec3>) -> Material {
    match color {
        Some(c) => Material::metal(c, rng.range(&(0.14..0.28))),
        None => finish::tinplate(rng, None),
    }
}

pub struct Plan {
    outline: Vec<Vec2>,
    round: bool,
    pub perimeter: f32,
    radius: f32,
}

impl Plan {
    fn new(tin: &Tin) -> Self {
        let (outline, round, radius) = if tin.round {
            let r = 0.5 * tin.size.x;
            let n = mesh::segments_for(r).max(128) as usize;
            ((0..n).map(|k| Vec2::from_angle(0.25 * TAU + TAU * k as f32 / n as f32) * r).collect::<Vec<_>>(), true, r)
        } else {
            let mut o = mesh::rounded_rect(Vec2::new(tin.size.x, tin.size.z), tin.corner);
            o = mesh::densify(&o, 3.0 * MM, true);
            if area2(&o) < 0.0 {
                o.reverse();
            }
            let back = (0..o.len()).max_by(|&a, &b| (o[a].y - o[a].x.abs()).total_cmp(&(o[b].y - o[b].x.abs()))).unwrap_or(0);
            o.rotate_left(back);
            (o, false, tin.corner)
        };
        let n = outline.len();
        let perimeter = (0..n).map(|i| outline[i].distance(outline[(i + 1) % n])).sum();
        Self { outline, round, perimeter, radius }
    }

    fn ring(&self, offset: f32) -> Vec<Vec2> {
        if self.round {
            let scale = ((self.radius + offset) / self.radius).max(0.0);
            self.outline.iter().map(|p| *p * scale).collect()
        } else {
            mesh::offset(&self.outline, offset.max(-self.radius * 0.96))
        }
    }

    fn arc(&self) -> Vec<f32> {
        let n = self.outline.len();
        let mut s = vec![0.0f32; n + 1];
        for i in 1..=n {
            s[i] = s[i - 1] + self.outline[i - 1].distance(self.outline[i % n]);
        }
        s
    }
}

enum Paint {
    Wrap { y0: f32, y1: f32 },
    Top,
    Blank,
}

struct Builder<'a> {
    tin: &'a Tin,
    plan: &'a Plan,
    art: &'a Art,
    layout: &'a Layout,
    printed: Material,
    bare: Material,
}

impl Builder<'_> {
    fn uv(&self, paint: &Paint, s: f32, point: Vec3) -> Vec2 {
        match paint {
            Paint::Wrap { y0, y1 } => {
                let side: Panel = self.layout.side;
                let height_frac = ((point.y - y0) / (y1 - y0)).clamp(0.0, 1.0);
                self.art.uv(side.min + Vec2::new(side.size.x * s / self.plan.perimeter, side.size.y * (1.0 - height_frac)))
            }
            Paint::Top => {
                let t = self.layout.top;
                let (w, d) = (self.tin.size.x, self.tin.size.z);
                self.art.uv(t.min + Vec2::new(t.size.x * (point.x / w + 0.5), t.size.y * (point.z / d + 0.5)))
            }
            Paint::Blank => Vec2::ZERO,
        }
    }

    fn shell(&self, rows: &[(f32, f32)], paint: Paint) -> Shape {
        let arc = self.plan.arc();
        let mut s = Shape::new();
        let columns = arc.len() as u32;
        for &(offset, y) in rows {
            let ring = self.plan.ring(offset);
            for (j, &sv) in arc.iter().enumerate() {
                let p = ring[j % ring.len()];
                let point = Vec3::new(p.x, y, -p.y);
                s.vertex(point, self.uv(&paint, sv, point));
            }
        }
        for i in 0..rows.len() as u32 - 1 {
            for j in 0..columns - 1 {
                let (a, b) = (i * columns + j, i * columns + j + 1);
                s.quad(a, b, b + columns, a + columns);
            }
        }
        s
    }

    fn cap(&self, offset: f32, y: f32, up: bool, paint: Paint) -> Shape {
        let ring = self.plan.ring(offset);
        let (points, tris) = triangulate(&ring, &[]);
        let mut s = Shape::new();
        let vertices: Vec<(Vec3, Vec2)> = points
            .iter()
            .map(|p| {
                let point = Vec3::new(p.x, y, -p.y);
                (point, self.uv(&paint, 0.0, point))
            })
            .collect();
        s.face(vertices, &tris, up);
        s
    }

    fn add(&self, part: &mut Part, link: usize, material: &Material, shape: &Shape) {
        let slot = part.material_on(link, material.clone());
        part.add(slot, shape);
    }

    fn hull_footprint(&self, y0: f32, y1: f32) -> Vec<Vec3> {
        if self.tin.round {
            hull::cylinder(0.5 * self.tin.size.x, y0, y1)
        } else {
            let (x, z) = (0.5 * self.tin.size.x, 0.5 * self.tin.size.z);
            hull::cuboid(Vec3::new(-x, y0, -z), Vec3::new(x, y1, z))
        }
    }

    fn can(&self, part: &mut Part) {
        let t = self.tin;
        let h = t.size.y;
        let (seam_h, seam_over) = (t.seam.x, t.seam.y);
        let r = 0.5 * t.size.x;
        let body = -seam_over;
        let wall_top = h - seam_h;
        let mut wall: Vec<(f32, f32)> = vec![(body, seam_h)];
        let (bead_low, bead_high) = (seam_h + 8.0 * MM, wall_top - 8.0 * MM);
        if t.beads > 0 && bead_high > bead_low {
            let pitch = (bead_high - bead_low) / t.beads as f32;
            wall.push((body, bead_low));
            for b in 0..t.beads {
                for k in 1..=8 {
                    let phase = k as f32 / 8.0;
                    let y = bead_low + pitch * (b as f32 + phase);
                    wall.push((body - t.bead_depth * 0.5 * (1.0 - (phase * TAU).cos()), y));
                }
            }
        }
        wall.push((body, wall_top));
        if matches!(t.style, TinStyle::RingPullCan) {
            let shell = self.shell(&wall, Paint::Wrap { y0: seam_h, y1: wall_top });
            self.add(part, 0, &self.printed, &shell);
        } else {
            let shell = self.shell(&wall, Paint::Blank);
            self.add(part, 0, &self.bare, &shell);
            self.label(part, &wall);
        }
        let bottom = seam_rows(seam_h, seam_over, 0.0, -r, false, t.bead_depth);
        self.add(part, 0, &self.bare, &self.shell(&bottom, Paint::Blank));
        self.add(part, 0, &self.bare, &self.shell(&top_rows(h, seam_h, seam_over, -r, t.bead_depth), Paint::Blank));
        if t.ring_pull {
            let rivet = Vec3::new(0.0, h - 3.8 * MM + 0.05 * MM, 0.0);
            ring_pull(part, &self.bare, rivet, 0.74 * r, 0.0, Some(0.86 * r));
        }
        part.hull(self.hull_footprint(0.0, h));
    }

    fn label(&self, part: &mut Part, wall: &[(f32, f32)]) {
        let t = self.tin;
        let h = t.size.y;
        let band = (1.0 - t.label_top) * 0.5 * h;
        let (y0, y1) = (band.max(t.seam.x + 0.3 * MM), h - band.max(t.seam.x + 0.3 * MM));
        let proud = 0.14 * MM;
        let rows: Vec<(f32, f32)> =
            wall.iter().filter(|r| r.1 > y0 && r.1 < y1).map(|&(o, y)| (o + proud - 0.65 * (o + t.seam.y), y)).collect();
        let body = -t.seam.y;
        let mut full = vec![(body + proud, y0)];
        full.extend(rows);
        full.push((body + proud, y1));
        let shell = self.shell(&full, Paint::Wrap { y0, y1 });
        let printed = self.printed.clone();
        self.add(part, 0, &printed, &shell);
        let mut end = Shape::new();
        for (y, sign) in [(y0, -1.0f32), (y1, 1.0)] {
            let ring0 = self.plan.ring(body);
            let ring1 = self.plan.ring(body + proud);
            let rim: Vec<Vec<Vec3>> = [&ring0, &ring1].iter().map(|r| r.iter().map(|p| Vec3::new(p.x, y, -p.y)).collect()).collect();
            let mut g = mesh::grid(&rim, true);
            if sign > 0.0 {
                g = g.flipped();
            }
            end.append(&g);
        }
        let edge = part.material(Material::plastic(Vec3::splat(0.9), 0.6));
        part.add(edge, &end);
        let seam_w = 1.2 * MM;
        let back = body + 0.5 * t.size.x + proud;
        let seam = mesh::cuboid(Vec3::new(-seam_w * 0.5, y0, -back - 0.12 * MM), Vec3::new(seam_w * 0.5, y1, -back + 0.05 * MM));
        let mark = part.material(Material::plastic(Vec3::splat(0.72), 0.55));
        part.add(mark, &seam);
    }

    fn sardine(&self, part: &mut Part) {
        let t = self.tin;
        let h = t.size.y;
        let flange = t.seam.y;
        let body = -flange;
        let top = h - 1.2 * MM;
        let body_rows = [(body, 1.8 * MM), (body, top - 1.0 * MM)];
        self.add(part, 0, &self.printed, &self.shell(&body_rows, Paint::Wrap { y0: 0.0, y1: top }));
        let rim_inner = -(t.corner * 0.7).min(2.8 * MM);
        let lower = [(-t.corner * 0.9, 0.0), (body - 1.0 * MM, 0.0), (body, 0.8 * MM), (body, 1.8 * MM)];
        self.add(part, 0, &self.bare, &self.shell(&lower, Paint::Blank));
        self.add(part, 0, &self.bare, &self.cap(-t.corner * 0.9, 0.0, false, Paint::Blank));
        let upper = [
            (body, top - 1.0 * MM),
            (0.0, top - 0.3 * MM),
            (0.0, h),
            (rim_inner * 0.6, h),
            (rim_inner, h - 2.0 * MM),
            (rim_inner * 1.2, h - 2.2 * MM),
        ];
        self.add(part, 0, &self.bare, &self.shell(&upper, Paint::Blank));
        self.add(part, 0, &self.printed, &self.cap(rim_inner * 1.2, h - 2.2 * MM, true, Paint::Top));
        let x = 0.5 * t.size.x;
        let rivet = Vec3::new(x - 12.0 * MM - 0.25 * t.corner, h - 2.0 * MM, 0.0);
        ring_pull(part, &self.bare, rivet, (0.48 * t.size.z).min(30.0 * MM), std::f32::consts::PI, None);
        part.hull(self.hull_footprint(0.0, h));
    }

    fn mint(&self, part: &mut Part) {
        let t = self.tin;
        let h = t.size.y;
        let lid_h = t.lid;
        let join = h - lid_h;
        let inside = -t.wall;
        let body_top = join + 2.0 * MM;
        let body_rows = [(0.0, 1.0 * MM), (0.0, join)];
        self.add(part, 0, &self.printed, &self.shell(&body_rows, Paint::Wrap { y0: 0.0, y1: h }));
        let underside = [(-1.5 * MM, 0.0), (-0.3 * MM, 0.0), (0.0, 0.8 * MM), (0.0, 1.0 * MM)];
        self.add(part, 0, &self.bare, &self.shell(&underside, Paint::Blank));
        self.add(part, 0, &self.bare, &self.cap(-1.5 * MM, 0.0, false, Paint::Blank));
        let collar = [
            (0.0, join),
            (-0.5 * MM, join),
            (-0.5 * MM, body_top - 0.4 * MM),
            (inside - 0.5 * MM, body_top),
            (inside - 0.5 * MM, 1.0 * MM),
        ];
        self.add(part, 0, &self.bare, &self.shell(&collar, Paint::Blank));
        self.add(part, 0, &self.bare, &self.cap(inside - 0.5 * MM, 1.0 * MM, true, Paint::Blank));
        part.hull(self.hull_footprint(0.0, join));
        let hinge_at = Vec3::new(0.0, join, 0.5 * t.size.z + 0.2 * MM);
        let lid = part.joint("lid", Joint::revolute("lid", 0, 0, Vec3::X, hinge_at, 0.0..1.9).at_rest(0.0));
        let skirt = [(0.0, join), (0.0, h - 1.5 * MM), (-1.5 * MM, h)];
        self.add(part, lid, &self.printed, &self.shell(&skirt, Paint::Wrap { y0: 0.0, y1: h }));
        self.add(part, lid, &self.printed, &self.cap(-1.5 * MM, h, true, Paint::Top));
        let lining = [(-1.5 * MM - t.wall, h - t.wall), (-t.wall, h - 1.5 * MM - t.wall), (-t.wall, join), (0.0, join)];
        self.add(part, lid, &self.bare, &self.shell(&lining, Paint::Blank));
        self.add(part, lid, &self.bare, &self.cap(-1.5 * MM - t.wall, h - t.wall, false, Paint::Blank));
        let (x, z) = (0.5 * t.size.x, 0.5 * t.size.z);
        part.hull_on(lid, hull::cuboid(Vec3::new(-x, join, -z), Vec3::new(x, h, z)));
        for sign in [-1.0f32, 1.0] {
            let at = Vec3::new(sign * 0.6 * x, join, 0.5 * t.size.z + 0.15 * MM);
            let knuckle = mesh::cylinder(0.9 * MM, -1.8 * MM, 1.8 * MM, 0.15 * MM, 12)
                .transformed(Affine3A::from_translation(at) * Affine3A::from_rotation_z(std::f32::consts::FRAC_PI_2));
            self.add(part, 0, &self.bare, &knuckle);
        }
    }

    fn slip(&self, part: &mut Part) {
        let t = self.tin;
        let h = t.size.y;
        let lid_h = t.lid;
        let body_top = h - 0.55 * lid_h;
        let lid_bottom = h - lid_h;
        let foot = 1.2 * MM;
        let printed_wall = [(0.0, foot), (0.0, lid_bottom)];
        self.add(part, 0, &self.printed, &self.shell(&printed_wall, Paint::Wrap { y0: 0.0, y1: h }));
        let base = [(-2.0 * MM, 0.0), (-0.4 * MM, 0.0), (0.0, foot - 0.2 * MM), (0.0, foot)];
        self.add(part, 0, &self.bare, &self.shell(&base, Paint::Blank));
        self.add(part, 0, &self.bare, &self.cap(-2.0 * MM, 0.0, false, Paint::Blank));
        let neck = [
            (0.0, lid_bottom),
            (-t.wall - 0.5 * MM, lid_bottom + 0.3 * MM),
            (-t.wall - 0.5 * MM, body_top),
            (-2.0 * t.wall - 0.5 * MM, body_top),
            (-2.0 * t.wall - 0.5 * MM, foot + t.wall),
        ];
        self.add(part, 0, &self.bare, &self.shell(&neck, Paint::Blank));
        self.add(part, 0, &self.bare, &self.cap(-2.0 * t.wall - 0.5 * MM, foot + t.wall, true, Paint::Blank));
        let bulge = 0.6 * MM;
        let top_rows = [
            (0.0, lid_bottom),
            (bulge, lid_bottom + 0.4 * MM),
            (bulge, lid_bottom + 1.2 * MM),
            (0.0, lid_bottom + 2.0 * MM),
            (0.0, h - 1.8 * MM),
            (-MM, h - 0.3 * MM),
            (-2.2 * MM, h),
        ];
        self.add(part, 0, &self.printed, &self.shell(&top_rows, Paint::Wrap { y0: 0.0, y1: h }));
        self.add(part, 0, &self.printed, &self.cap(-2.2 * MM, h, true, Paint::Top));
        part.hull(self.hull_footprint(0.0, h));
        if t.style == TinStyle::Polish {
            self.polish_key(part, h);
        }
    }

    fn polish_key(&self, part: &mut Part, h: f32) {
        let r = 0.5 * self.tin.size.x;
        let y = 0.48 * h;
        let shaft = mesh::cylinder(1.4 * MM, 0.0, 4.0 * MM, 0.2 * MM, 12);
        let at = Affine3A::from_translation(Vec3::new(r - 0.3 * MM, y, 0.0)) * Affine3A::from_rotation_z(-std::f32::consts::FRAC_PI_2);
        let wing = mesh::plate(&mesh::rounded_rect(Vec2::new(11.0 * MM, 6.0 * MM), 1.5 * MM), &[], 3.5 * MM, 4.4 * MM, 0.15 * MM);
        let mut key = shaft;
        key.append(&wing);
        self.add(part, 0, &self.bare, &key.transformed(at));
        part.hull(hull::cuboid(Vec3::new(r - 0.3 * MM, y - 5.5 * MM, -3.0 * MM), Vec3::new(r + 4.2 * MM, y + 5.5 * MM, 3.0 * MM)));
    }
}

fn seam_rows(seam_h: f32, seam_over: f32, y: f32, center: f32, _up: bool, bead: f32) -> Vec<(f32, f32)> {
    let countersink = 3.8 * MM;
    let rim = 0.0;
    let wall = -seam_over;
    let panel = -seam_over - 2.0 * MM;
    let mut rows = vec![(center, y + 0.6 * MM)];
    let rings = [(0.7, 0.0f32), (0.55, 0.5), (0.4, 0.0)];
    for (frac, up) in rings {
        rows.push((center * frac, y + 0.6 * MM + up * bead));
    }
    rows.extend([
        (panel, y + 0.6 * MM),
        (panel + 0.3 * MM, y + countersink - 0.5 * MM),
        (rim - 0.9 * MM, y),
        (rim - 0.2 * MM, y),
        (rim, y + 0.6 * MM),
        (rim, y + seam_h - 0.5 * MM),
        (wall + 0.2 * MM, y + seam_h),
        (wall, y + seam_h),
    ]);
    rows
}

fn top_rows(h: f32, seam_h: f32, seam_over: f32, center: f32, bead: f32) -> Vec<(f32, f32)> {
    let countersink = 3.8 * MM;
    let wall = -seam_over;
    let panel = -seam_over - 2.0 * MM;
    let floor = h - countersink;
    let mut rows = vec![
        (wall, h - seam_h),
        (wall + 0.2 * MM, h - seam_h),
        (0.0, h - seam_h + 0.5 * MM),
        (0.0, h - 0.6 * MM),
        (-0.2 * MM, h),
        (-MM, h),
        (panel + 0.3 * MM, h - 0.5 * MM),
        (panel, floor),
    ];
    for (frac, up) in [(0.26, 0.0f32), (0.36, 0.7), (0.46, 0.0), (0.6, 1.0), (0.72, 0.0)] {
        rows.push((center * frac, floor + up * bead));
    }
    rows.push((center * 0.999, floor));
    rows
}

fn ring_pull(part: &mut Part, metal: &Material, rivet: Vec3, reach: f32, angle: f32, score: Option<f32>) {
    let width = (0.46 * reach).clamp(10.0 * MM, 20.0 * MM);
    let length = reach.max(16.0 * MM);
    let hole = mesh::rounded_rect(Vec2::new(0.56 * width, 0.42 * length), 0.25 * width);
    let hole: Vec<Vec2> = hole.iter().map(|p| *p + Vec2::new(0.0, 0.2 * length)).collect();
    let outline = mesh::rounded_rect(Vec2::new(width, length), 0.42 * width);
    let tab = mesh::plate(&outline, &[hole], 0.0, 0.9 * MM, 0.25 * MM);
    let dome = mesh::revolve(
        &[Vec2::new(0.0, 1.5 * MM), Vec2::new(1.6 * MM, 1.5 * MM), Vec2::new(2.6 * MM, 0.9 * MM), Vec2::new(2.8 * MM, 0.0)],
        20,
    )
    .transformed(Affine3A::from_translation(Vec3::new(0.0, 0.4 * MM, -0.25 * length)));
    let at = Affine3A::from_translation(rivet + Vec3::Y * 0.5 * MM)
        * Affine3A::from_rotation_y(angle)
        * Affine3A::from_translation(Vec3::new(0.0, 0.0, 0.25 * length));
    let mut s = tab;
    s.append(&dome);
    let slot = part.material(metal.clone());
    part.add(slot, &s.transformed(at));
    if let Some(score) = score {
        let groove = mesh::torus(score, 0.22 * MM, 96, 8).transformed(Affine3A::from_translation(Vec3::new(0.0, rivet.y + 0.1 * MM, 0.0)));
        part.add(slot, &groove);
    }
    let extent = 0.5 * width.max(length) + 1.0 * MM;
    part.hull(hull::cuboid(rivet - Vec3::new(extent, 0.1 * MM, extent), rivet + Vec3::new(extent, 1.8 * MM, extent)));
}

pub fn tin(rng: &mut Rng) -> Part {
    Tin::sample(rng).build(rng)
}
