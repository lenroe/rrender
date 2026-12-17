use std::cell::RefCell;
use std::f32::consts::{FRAC_PI_2, PI, TAU};

use crate::stage::{Household, Mount, Role, StageAssets};
use glam::{Affine3A, Mat3, Vec2, Vec3};
use rrender::scene::MaterialId;
use rrender_model::{Mesh, Rng};

use super::materials::Palette;
use super::mesh::{extrude, lathe, rounded_box};
use super::noise::smooth;
use super::place::{Boxes, at, standing, turned};
use super::print::{self, LABEL, PAPER, Print, atlas_box, label_band};
use super::shapes::{At, Kit, shell};

pub const YCB_CANS: [u32; 4] = [1, 4, 6, 9];
pub const YCB_BOWL: u32 = 13;
pub const YCB_MUG: u32 = 14;
pub const YCB_DRILL: u32 = 15;

#[derive(Debug, Default)]
pub struct Scans {
    cans: Vec<(u32, Vec3)>,
    bowl: Option<Vec3>,
    mug: Option<Vec3>,
    drill: Option<Vec3>,
    household: Vec<Household>,
    placed: RefCell<Vec<Mount>>,
}

impl Scans {
    pub fn new(assets: &StageAssets) -> Self {
        Self {
            cans: YCB_CANS.iter().filter_map(|&id| assets.scanned(id).map(|s| (id, s))).collect(),
            bowl: assets.scanned(YCB_BOWL),
            mug: assets.scanned(YCB_MUG),
            drill: assets.scanned(YCB_DRILL),
            household: assets
                .mounts
                .iter()
                .filter_map(|r| match *r {
                    Role::Household(h) => Some(h),
                    _ => None,
                })
                .collect(),
            placed: RefCell::new(Vec::new()),
        }
    }

    pub fn has(&self, kind: Household) -> bool {
        self.household.contains(&kind)
    }

    pub fn put_household(&self, kind: Household, pose: Affine3A, half: Vec2, height: f32) {
        self.placed.borrow_mut().push(Mount::new(pose, Role::Household(kind), half, height, None));
    }

    fn household_row(&self, a: &At, kind: Household, envelope: Vec2, most: u32, fit: Vec3, rng: &mut Rng) -> Option<Vec3> {
        let (reach, height) = (envelope.x, envelope.y);
        let h = height.min(fit.y - 0.005);
        if h < 0.6 * height || fit.z < 2.0 * reach || fit.x < 2.0 * reach {
            return None;
        }
        let wobble = wobble_in(fit, 2.0 * reach);
        let (spots, width) = hand_row(rng.count(&(1..most + 1)) as usize, reach, 0.005..0.03, fit.x, wobble, rng);
        for c in spots {
            self.put_household(kind, a.pose * at(Vec3::new(c.x, 0.0, c.y)), Vec2::splat(reach), h);
        }
        Some(Vec3::new(width, h, 2.0 * reach + wobble))
    }

    pub fn take(&self) -> Vec<Mount> {
        std::mem::take(&mut *self.placed.borrow_mut())
    }

    pub fn mug(&self) -> Option<Vec3> {
        self.mug
    }

    pub fn bowl(&self) -> Option<Vec3> {
        self.bowl
    }

    pub fn drill(&self) -> Option<Vec3> {
        self.drill
    }

    pub fn can(&self, rng: &mut Rng) -> Option<(u32, Vec3)> {
        (!self.cans.is_empty()).then(|| *rng.choose(&self.cans))
    }

    pub fn put(&self, obj_id: u32, size: Vec3, pose: Affine3A, yaw: f32) {
        let mm = (size * 1000.0).round();
        let role = Role::Scanned { obj_id, size: [mm.x as u16, mm.y as u16, mm.z as u16] };
        let half = turned(Vec2::new(size.x, size.z) * 0.5, yaw) + Vec2::splat(0.003);
        self.placed.borrow_mut().push(Mount::new(pose, role, half, size.y + 0.003, Some(yaw)));
    }
}

fn centered(a: &mut At, kit: Kit, size: Vec3) -> Vec3 {
    a.kit.absorb_at(kit, a.pose * at(Vec3::new(-size.x * 0.5, 0.0, -size.z * 0.5)));
    size
}

fn corner(x: f32, y: f32, z: f32) -> Affine3A {
    at(Vec3::new(x, y, z))
}

const WOBBLE: f32 = 0.012;

fn hand_row(n: usize, r: f32, gap: std::ops::Range<f32>, length: f32, wobble: f32, rng: &mut Rng) -> (Vec<Vec2>, f32) {
    let mut xs = vec![r];
    let mut x = 2.0 * r;
    while xs.len() < n {
        let g = rng.range(&gap);
        if x + g + 2.0 * r > length {
            break;
        }
        xs.push(x + g + r);
        x += g + 2.0 * r;
    }
    let spots = xs.iter().map(|&c| Vec2::new(c - x * 0.5, rng.range(&(-0.5..0.5)) * wobble)).collect();
    (spots, x)
}

fn wobble_in(fit: Vec3, d: f32) -> f32 {
    (fit.z - d).clamp(0.0, WOBBLE)
}

pub fn book(kit: &mut Kit, pal: &Palette, print: Print, size: Vec3, pose: Affine3A, gloss: bool) {
    let paper = PAPER.rect(Vec2::ZERO, Vec2::ONE);
    let faces = [print.plain(), print.plain(), paper, paper, print.face(), paper];
    kit.add(if gloss { pal.gloss } else { pal.print }, &atlas_box(size, faces), pose);
}

pub fn carton(a: &mut At, pal: &Palette, rng: &mut Rng, size: Vec3) {
    let k = rng.below(print::PRINTED_CELLS);
    let shift = Vec2::new(rng.range(&(0.0..0.02)), rng.range(&(0.0..0.02)));
    let rect = |cell: usize, w: f32, h: f32| {
        let o = print::board_cell(cell) + shift;
        [o, o + Vec2::new(w, h)]
    };
    let plain = |w: f32, d: f32| {
        let o = print::board_cell(print::PRINTED_CELLS) + Vec2::new(0.1, 0.05) + shift;
        [o, o + Vec2::new(w, d)]
    };
    let faces = [
        rect((k + 1) % 8, size.z, size.y),
        rect((k + 3) % 8, size.z, size.y),
        plain(size.x, size.z),
        plain(size.x, size.z),
        rect(k, size.x, size.y),
        rect((k + 2) % 8, size.x, size.y),
    ];
    a.mesh(pal.board, &atlas_box(size, faces), at(Vec3::Y * size.y * 0.5));
    let h = size * 0.5;
    a.mesh(pal.tape, &Mesh::cuboid(Vec3::new(size.x + 0.0008, 0.0004, 0.048)), at(Vec3::new(0.0, size.y + 0.0002, 0.0)));
    for s in [1.0f32, -1.0] {
        let tab = 0.06f32.min(size.y * 0.5);
        a.mesh(pal.tape, &Mesh::cuboid(Vec3::new(0.0004, tab, 0.048)), at(Vec3::new(s * (h.x + 0.0002), size.y - tab * 0.5, 0.0)));
    }
}

#[allow(clippy::too_many_arguments)]
pub fn bottle(
    a: &mut At,
    body: MaterialId,
    cap: MaterialId,
    label: Option<(MaterialId, [Vec2; 2])>,
    r: f32,
    h: f32,
    neck: f32,
    shoulder: f32,
) {
    let mut profile = vec![Vec2::new(0.0, 0.0), Vec2::new(r * 0.95, 0.0), Vec2::new(r, 0.006), Vec2::new(r, h * shoulder)];
    for k in 1..=5 {
        let t = k as f32 / 5.0 * FRAC_PI_2;
        profile.push(Vec2::new(neck + (r - neck) * t.cos(), h * shoulder + (h * 0.82 - h * shoulder) * t.sin()));
    }
    profile.extend([Vec2::new(neck, h - 0.002), Vec2::new(0.0, h)]);
    a.mesh(body, &lathe(&profile, 20), Affine3A::IDENTITY);
    a.mesh(cap, &Mesh::cylinder(neck * 1.08, 0.035f32.min(h * 0.15), 16), at(Vec3::Y * (h - 0.0175f32.min(h * 0.075))));
    if let Some((m, rect)) = label {
        a.mesh(m, &label_band(r + 0.0004, h * 0.18, h * shoulder * 0.85, rect, 20), Affine3A::IDENTITY);
    }
}

pub fn jar(a: &mut At, contents: MaterialId, lid: MaterialId, label: Option<(MaterialId, [Vec2; 2])>, r: f32, h: f32) {
    let body = [
        Vec2::new(0.0, 0.0),
        Vec2::new(r * 0.95, 0.0),
        Vec2::new(r, 0.006),
        Vec2::new(r, h * 0.78),
        Vec2::new(r * 0.86, h * 0.86),
        Vec2::new(r * 0.82, h * 0.88),
        Vec2::new(r * 0.82, h - 0.016),
        Vec2::new(0.0, h - 0.016),
    ];
    a.mesh(contents, &lathe(&body, 24), Affine3A::IDENTITY);
    a.mesh(lid, &Mesh::cylinder(r * 0.86, 0.016, 24), at(Vec3::Y * (h - 0.008)));
    if let Some((m, rect)) = label {
        a.mesh(m, &label_band(r + 0.0004, h * 0.25, h * 0.6, rect, 24), Affine3A::IDENTITY);
    }
}

pub fn canister(a: &mut At, body: MaterialId, lid: MaterialId, r: f32, h: f32) {
    let profile = [
        Vec2::new(0.0, 0.0),
        Vec2::new(r * 0.95, 0.0),
        Vec2::new(r, 0.01),
        Vec2::new(r, h * 0.88),
        Vec2::new(r * 0.9, h * 0.9),
        Vec2::new(0.0, h * 0.9),
    ];
    a.lathe(body, &profile, 24, Vec3::ZERO);
    let top =
        [Vec2::new(0.0, h * 0.89), Vec2::new(r * 0.97, h * 0.89), Vec2::new(r * 0.97, h * 0.98), Vec2::new(r * 0.9, h), Vec2::new(0.0, h)];
    a.lathe(lid, &top, 24, Vec3::ZERO);
}

pub fn cup(a: &mut At, glaze: MaterialId, coffee: Option<MaterialId>, r: f32, h: f32, upside: bool) {
    let flip = if upside { at(Vec3::Y * h) * Affine3A::from_rotation_x(PI) } else { Affine3A::IDENTITY };
    let mut b = a.then(flip);
    let foot = r * 0.78;
    b.lathe(
        glaze,
        &shell(&[Vec2::new(0.0, 0.0), Vec2::new(foot, 0.0), Vec2::new(foot + 0.003, 0.006), Vec2::new(r, h)], 0.004),
        28,
        Vec3::ZERO,
    );
    if let Some(m) = coffee.filter(|_| !upside) {
        b.lathe(m, &[Vec2::new(0.0, h * 0.7), Vec2::new(foot + (r - foot) * 0.7 - 0.004, h * 0.7)], 20, Vec3::ZERO);
    }
}

pub fn plate_profile(r: f32) -> Vec<Vec2> {
    vec![
        Vec2::new(0.0, 0.0),
        Vec2::new(r * 0.6, 0.0),
        Vec2::new(r * 0.62, 0.004),
        Vec2::new(r, 0.018),
        Vec2::new(r * 0.99, 0.021),
        Vec2::new(r * 0.6, 0.009),
        Vec2::new(0.0, 0.009),
    ]
}

pub fn bowl_profile(r: f32) -> Vec<Vec2> {
    vec![
        Vec2::new(0.0, 0.0),
        Vec2::new(r * 0.45, 0.0),
        Vec2::new(r * 0.5, 0.006),
        Vec2::new(r * 0.85, r * 0.45),
        Vec2::new(r, r * 0.7),
        Vec2::new(r * 0.96, r * 0.71),
        Vec2::new(r * 0.8, r * 0.48),
        Vec2::new(r * 0.42, r * 0.1),
        Vec2::new(0.0, r * 0.1),
    ]
}

pub fn vase(a: &mut At, m: MaterialId, rng: &mut Rng, r: f32, h: f32) {
    let (bulge, neck, phase) = (rng.range(&(0.0..0.45)), rng.range(&(0.45..0.9)), rng.range(&(0.3..0.7)));
    let mut profile = vec![Vec2::new(0.0, 0.0)];
    for k in 0..=10 {
        let t = k as f32 / 10.0;
        let swell = 1.0 + bulge * (PI * (t / phase).min(1.0)).sin() - (1.0 - neck) * smooth(phase, 1.0, t);
        profile.push(Vec2::new(r * swell.max(0.25) / (1.0 + bulge), h * t));
    }
    let top = profile[profile.len() - 1].x;
    profile.extend([Vec2::new(top - 0.004, h), Vec2::new(top - 0.004, h - 0.04), Vec2::new(0.0, h - 0.04)]);
    a.lathe(m, &profile, 28, Vec3::ZERO);
}

pub fn toolbox(a: &mut At, m: MaterialId, dark: MaterialId, size: Vec3) {
    let (w, h, d) = (size.x, size.y, size.z);
    a.mesh(m, &rounded_box(Vec3::new(w - 0.004, h * 0.72, d - 0.004), 0.01, 2), at(Vec3::Y * h * 0.36));
    a.mesh(m, &rounded_box(Vec3::new(w, h * 0.28, d), 0.012, 2), at(Vec3::Y * h * 0.86));
    let grip = [
        Vec3::new(-w * 0.3, h - 0.004, 0.0),
        Vec3::new(-w * 0.25, h + 0.028, 0.0),
        Vec3::new(w * 0.25, h + 0.028, 0.0),
        Vec3::new(w * 0.3, h - 0.004, 0.0),
    ];
    a.tube(dark, &grip, 0.009, 10);
    for x in [-0.3, 0.3] {
        a.block(dark, Vec3::new(w * x - 0.015, h * 0.62, d * 0.5 - 0.001), Vec3::new(w * x + 0.015, h * 0.8, d * 0.5 + 0.005));
    }
}

pub fn candles(a: &mut At, wax: MaterialId, wick: MaterialId, holder: MaterialId, rng: &mut Rng) -> Boxes {
    if rng.chance(0.3) {
        let (r, h, base) = (rng.range(&(0.009..0.012)), rng.range(&(0.17..0.25)), rng.range(&(0.035..0.05)));
        let stand = [
            Vec2::new(0.0, 0.0),
            Vec2::new(base, 0.0),
            Vec2::new(base, 0.008),
            Vec2::new(0.012, 0.02),
            Vec2::new(0.01, 0.07),
            Vec2::new(0.02, 0.08),
            Vec2::new(0.02, 0.09),
            Vec2::new(0.0, 0.09),
        ];
        a.lathe(holder, &stand, 28, Vec3::ZERO);
        let top = 0.085 + h;
        let taper = [Vec2::new(0.0, 0.085), Vec2::new(r, 0.085), Vec2::new(r, top - 0.006), Vec2::new(r * 0.4, top), Vec2::new(0.0, top)];
        a.lathe(wax, &taper, 16, Vec3::ZERO);
        a.tube(wick, &[Vec3::Y * (top - 0.002), Vec3::new(0.001, top + 0.01, 0.0)], 0.0008, 4);
        return vec![(Vec3::new(-base, 0.0, -base), Vec3::new(base, top + 0.012, base))];
    }
    let mut kit = Kit::new();
    let (mut x, mut top, mut depth) = (0.0f32, 0.0f32, 0.0f32);
    for _ in 0..1 + rng.below(3) {
        let (r, h) = (rng.range(&(0.03..0.045)), rng.range(&(0.06..0.16)));
        let c = Vec3::new(x + r, 0.0, r + 0.02 + rng.range(&(-0.02..0.02)));
        let dip = rng.range(&(0.002..0.01));
        let profile = [
            Vec2::new(0.0, 0.0),
            Vec2::new(r, 0.0),
            Vec2::new(r, h),
            Vec2::new(r * 0.88, h - dip * 0.6),
            Vec2::new(r * 0.4, h - dip),
            Vec2::new(0.0, h - dip),
        ];
        kit.add(wax, &lathe(&profile, 28), at(c));
        kit.of(wick).tube(&[c + Vec3::Y * (h - dip), c + Vec3::new(0.0015, h - dip + 0.012, 0.0)], 0.0009, 4, false);
        (x, top, depth) = (c.x + r + 0.01, top.max(h + 0.004), depth.max(c.z + r));
    }
    let size = centered(a, kit, Vec3::new(x - 0.01, top, depth + 0.02));
    vec![standing(size)]
}

pub fn fruit_bowl(a: &mut At, bowl: MaterialId, fruit: &[(MaterialId, bool)], stem: MaterialId, flat: bool, rng: &mut Rng) -> Boxes {
    let r = rng.range(&(0.11..0.15));
    a.lathe(bowl, &if flat { plate_profile(r) } else { bowl_profile(r) }, 40, Vec3::ZERO);
    let floor = if flat { 0.012 } else { r * 0.1 };
    let mut top = if flat { 0.021 } else { r * 0.71 };
    let n = 3 + rng.below(4);
    for k in 0..n {
        let (m, lemon) = fruit[rng.below(fruit.len())];
        let s = rng.range(&(0.032..0.042));
        let (p, lift) = if k + 1 == n && n > 3 {
            (Vec2::ZERO, s * 1.4)
        } else {
            (Vec2::from_angle(TAU * k as f32 / (n - 1).max(1) as f32 + rng.range(&(-0.2..0.2))) * (r * 0.55 - s * 0.4), 0.0)
        };
        let scale = if lemon { Vec3::new(0.85, 0.85, 1.25) } else { Vec3::new(1.0, 0.92, 1.0) };
        let rise = if flat { 0.0 } else { p.length() * 0.35 };
        let c = Vec3::new(p.x, floor + s * scale.y + lift + rise, p.y);
        let pose = at(c) * Affine3A::from_rotation_y(rng.range(&(0.0..TAU))) * Affine3A::from_scale(scale);
        a.mesh(m, &Mesh::uv_sphere(s, 24, 12), pose);
        if !lemon && rng.chance(0.6) {
            a.tube(stem, &[c + Vec3::Y * s * 0.8, c + Vec3::new(0.003, s * scale.y + 0.012, 0.0)], 0.0015, 4);
        }
        top = top.max(c.y + s + 0.012);
    }
    vec![(Vec3::new(-r, 0.0, -r), Vec3::new(r, top, r))]
}

pub fn books(a: &mut At, pal: &Palette, rng: &mut Rng, fit: Vec3) -> Option<Vec3> {
    if fit.y < 0.15 || fit.z < 0.12 || fit.x < 0.05 {
        return None;
    }
    let base_h = rng.range(&(0.15..fit.y.min(0.31)));
    let base_d = rng.range(&(0.11..fit.z.min(0.25)));
    let depth = (base_d * 1.1).min(fit.z);
    let target = rng.range(&(0.12..fit.x.min(0.7)));
    let front = rng.chance(0.35);
    let gloss = rng.chance(0.4);
    let mut kit = Kit::new();
    let (mut x, mut top) = (0.0f32, 0.0f32);
    let mut series: Option<(Print, Vec3, u32)> = None;
    let mut last = (0.0f32, 0.0f32, 0.0f32);
    loop {
        let (print, size) = match series {
            Some((p, s, n)) if n > 0 => {
                series = Some((p, s, n - 1));
                (p, s)
            }
            _ => {
                let s = Vec3::new(
                    rng.log_range(&(0.012..0.06)),
                    (base_h * rng.range(&(0.82..1.12))).min(fit.y),
                    (base_d * rng.range(&(0.85..1.1))).min(depth),
                );
                let p = Print::spine(rng);
                if rng.chance(0.15) {
                    series = Some((p, s, rng.count(&(1..5))));
                }
                (p, s)
            }
        };
        if x + size.x > target {
            break;
        }
        let jitter = rng.range(&(0.0..0.012));
        let z = if front { depth - size.z * 0.5 - jitter } else { size.z * 0.5 + jitter }.clamp(size.z * 0.5, depth - size.z * 0.5);
        book(&mut kit, pal, print, size, corner(x + size.x * 0.5, size.y * 0.5, z), gloss != rng.chance(0.2));
        last = (size.y, size.z, z);
        top = top.max(size.y);
        x += size.x + if rng.chance(0.3) { rng.range(&(0.0..0.004)) } else { 0.0 };
    }
    if x <= 0.0 {
        return None;
    }
    let mut width = x;
    if rng.chance(0.35) {
        let (tilt, t) = (rng.range(&(0.12..0.5)), rng.log_range(&(0.015..0.045)));
        let h = last.0 * rng.range(&(0.85..1.0));
        let w = h * tilt.sin() + t * tilt.cos();
        if x + w <= fit.x && h * tilt.cos() + t * tilt.sin() <= fit.y {
            let pose = corner(x + h * tilt.sin(), 0.0, last.2) * Affine3A::from_rotation_z(tilt) * corner(t * 0.5, h * 0.5, 0.0);
            book(&mut kit, pal, Print::spine(rng), Vec3::new(t, h, last.1), pose, gloss);
            width = x + w;
        }
    } else if rng.chance(0.3) && x + 0.004 <= fit.x {
        let (h, half) = (top.min(0.14) * 0.9, (depth * 0.4).min(0.06));
        kit.of(pal.steel).cuboid(Vec3::new(x + 0.001, 0.0, depth * 0.5 - half), Vec3::new(x + 0.003, h, depth * 0.5 + half));
        width = x + 0.004;
    }
    let size = Vec3::new(width, top.max(last.0), depth);
    let kit = if rng.chance(0.5) {
        let mut flipped = Kit::new();
        flipped.absorb_at(kit, corner(size.x, 0.0, 0.0) * Affine3A::from_scale(Vec3::new(-1.0, 1.0, 1.0)));
        flipped
    } else {
        kit
    };
    Some(centered(a, kit, size))
}

pub fn book_stack(a: &mut At, pal: &Palette, rng: &mut Rng, fit: Vec3) -> Option<Vec3> {
    if fit.y < 0.03 || fit.x < 0.17 || fit.z < 0.12 {
        return None;
    }
    let base_l = rng.range(&(0.15..fit.x.min(0.3)));
    let base_d = rng.range(&(0.11..fit.z.min(0.24)));
    let size = Vec3::new((base_l * 1.12 + 0.02).min(fit.x), 0.0, (base_d * 1.12 + 0.02).min(fit.z));
    let mut kit = Kit::new();
    let mut y = 0.0;
    for _ in 0..rng.count(&(2..6)) {
        let t = rng.log_range(&(0.012..0.05));
        if y + t > fit.y {
            break;
        }
        let l = base_l * rng.range(&(0.85..1.1));
        let d = base_d * rng.range(&(0.85..1.1));
        let yaw = rng.range(&(-0.06..0.06));
        let pose = corner(size.x * 0.5, y + t * 0.5, size.z * 0.5) * Affine3A::from_rotation_y(yaw) * Affine3A::from_rotation_z(-FRAC_PI_2);
        book(&mut kit, pal, Print::spine(rng), Vec3::new(t, l, d), pose, rng.chance(0.4));
        y += t;
    }
    (y > 0.0).then(|| centered(a, kit, Vec3::new(size.x, y, size.z)))
}

#[allow(clippy::too_many_arguments)]
pub fn book_row(a: &mut At, pal: &Palette, rng: &mut Rng, x0: f32, x1: f32, back: f32, depth: f32, clear: f32) {
    let mut x = x0 + rng.range(&(0.0..0.05));
    while x < x1 - 0.06 {
        if rng.chance(0.1) {
            x += rng.range(&(0.05..0.2));
            continue;
        }
        let fit = Vec3::new((x1 - x).min(rng.range(&(0.2..0.9))), clear - 0.01, depth);
        let pile = rng.chance(0.12);
        let mut kit = Kit::new();
        let mut b = kit.at(Affine3A::IDENTITY);
        let size = if pile { book_stack(&mut b, pal, rng, fit) } else { books(&mut b, pal, rng, fit) };
        let Some(size) = size else { break };
        a.kit.absorb_at(kit, a.pose * at(Vec3::new(x + size.x * 0.5, 0.0, back + size.z * 0.5)));
        x += size.x + rng.range(&(0.0..0.03));
    }
}

pub fn binders(a: &mut At, pal: &Palette, rng: &mut Rng, fit: Vec3) -> Option<Vec3> {
    if fit.y < 0.325 || fit.z < 0.27 || fit.x < 0.05 {
        return None;
    }
    let d = 0.285f32.min(fit.z);
    let mut kit = Kit::new();
    let mut x = 0.0;
    for _ in 0..rng.count(&(2..9)) {
        let w = *rng.choose(&[0.05, 0.08, 0.08, 0.075]);
        if x + w > fit.x {
            break;
        }
        let jitter = rng.range(&(0.0..(fit.z - d).min(0.01)));
        kit.add(pal.gloss, &atlas_box(Vec3::new(w, 0.315, d), Print::binder(rng).front()), corner(x + w * 0.5, 0.1575, d * 0.5 + jitter));
        x += w + 0.001;
    }
    (x > 0.0).then(|| centered(a, kit, Vec3::new(x, 0.315, fit.z.min(d + 0.01))))
}

pub fn cartons(a: &mut At, pal: &Palette, rng: &mut Rng, fit: Vec3) -> Option<Vec3> {
    if fit.y < 0.1 || fit.z < 0.15 || fit.x < 0.15 {
        return None;
    }
    let size = Vec3::new(rng.range(&(0.15..fit.x.min(0.5))), rng.range(&(0.1..fit.y.min(0.42))), rng.range(&(0.15..fit.z.min(0.5))));
    carton(a, pal, rng, size);
    let mut top = size.y;
    if rng.chance(0.35) && fit.y - size.y > 0.08 {
        let s = Vec3::new(
            size.x * rng.range(&(0.5..0.9)),
            rng.range(&(0.06..0.25)).min(fit.y - size.y - 0.001),
            size.z * rng.range(&(0.6..0.95)),
        );
        let free = (size - s) * 0.5;
        let c = Vec3::new(rng.range(&(-free.x..free.x + 1e-4)), size.y, rng.range(&(-free.z..free.z + 1e-4)));
        carton(&mut a.then(at(c) * Affine3A::from_rotation_y(rng.range(&(-0.08..0.08)))), pal, rng, s);
        top += s.y;
    }
    Some(Vec3::new(size.x, top, size.z))
}

pub fn tub(a: &mut At, pal: &Palette, rng: &mut Rng, fit: Vec3) -> Option<Vec3> {
    if fit.y < 0.1 || fit.z < 0.18 || fit.x < 0.2 {
        return None;
    }
    let w = rng.range(&(0.2..fit.x.min(0.5)));
    let d = rng.range(&(0.18..fit.z.min(0.45)));
    let h = rng.range(&(0.1..fit.y.min(0.32)));
    let stack = if fit.y > 2.0 * h + 0.01 && rng.chance(0.3) { 2 } else { 1 };
    let body = *rng.choose(&pal.plastics);
    let lid = if rng.chance(0.5) { body } else { *rng.choose(&pal.plastics) };
    for k in 0..stack {
        let y = k as f32 * h;
        a.mesh(body, &rounded_box(Vec3::new(w - 0.012, h - 0.02, d - 0.012), 0.012, 2), at(Vec3::Y * (y + (h - 0.02) * 0.5)));
        a.mesh(lid, &rounded_box(Vec3::new(w, 0.022, d), 0.006, 1), at(Vec3::Y * (y + h - 0.011)));
        if rng.chance(0.5) {
            let size = Vec3::new((w * 0.4).min(0.1), 0.045f32.min(h * 0.4), 0.0008);
            a.mesh(pal.print, &atlas_box(size, LABEL.front()), at(Vec3::new(0.0, y + h * 0.5, d * 0.5 - 0.006 + 0.0005)));
        }
    }
    Some(Vec3::new(w, h * stack as f32, d))
}

pub fn open_bin(a: &mut At, pal: &Palette, rng: &mut Rng, fit: Vec3) -> Option<Vec3> {
    if fit.y < 0.1 || fit.z < 0.15 || fit.x < 0.12 {
        return None;
    }
    let w = rng.range(&(0.12..fit.x.min(0.4)));
    let h = rng.range(&(0.1..fit.y.min(0.25)));
    let d = rng.range(&(0.15..fit.z.min(0.45)));
    let (wall, front) = (0.003, if rng.chance(0.6) { h * rng.range(&(0.45..0.65)) } else { h });
    let m = *rng.choose(&pal.plastics);
    let mut kit = Kit::new();
    let b = kit.of(m);
    b.cuboid(Vec3::ZERO, Vec3::new(w, 0.004, d));
    b.cuboid(Vec3::ZERO, Vec3::new(w, h, wall));
    b.cuboid(Vec3::new(0.0, 0.0, d - wall), Vec3::new(w, front, d));
    let side = extrude(&[Vec2::new(0.0, 0.0), Vec2::new(d, 0.0), Vec2::new(d, front), Vec2::new(0.0, h)], wall);
    let turn = Affine3A::from_mat3(Mat3::from_cols(Vec3::Z, Vec3::X, Vec3::Y));
    b.add(&side, turn);
    b.add(&side, corner(w - wall, 0.0, 0.0) * turn);
    b.cuboid(Vec3::new(0.0, h - 0.006, 0.0), Vec3::new(w, h, 0.012));
    let label = Vec3::new((w * 0.5).min(0.07), (front * 0.3).min(0.03), 0.0008);
    kit.add(pal.print, &atlas_box(label, LABEL.front()), corner(w * 0.5, front * 0.6, d + 0.0004));
    if rng.chance(0.5) {
        let mut x = wall + 0.003;
        while x < w - 0.05 {
            let s = Vec3::new(
                rng.range(&(0.03..0.08)).min(w - wall - 0.003 - x),
                rng.range(&(0.03..0.85 * h)),
                rng.range(&(0.04..(d - 0.02).min(0.12))),
            );
            kit.add(
                pal.gloss,
                &atlas_box(s, Print::package(rng).front()),
                corner(x + s.x * 0.5, 0.004 + s.y * 0.5, wall + 0.003 + s.z * 0.5),
            );
            x += s.x + 0.004;
        }
    }
    Some(centered(a, kit, Vec3::new(w, h, d + 0.001)))
}

pub fn cans(a: &mut At, pal: &Palette, scans: &Scans, rng: &mut Rng, fit: Vec3) -> Option<Vec3> {
    let Some((id, s)) = scans.can(rng) else { return jars(a, pal, scans, rng, fit) };
    let r = 0.5 * s.x.hypot(s.z) + 0.003;
    if fit.y < s.y + 0.005 || fit.z < 2.0 * r || fit.x < 2.0 * r {
        return None;
    }
    let wobble = wobble_in(fit, 2.0 * r);
    let (spots, width) = hand_row(rng.count(&(1..6)) as usize, r, 0.002..0.012, fit.x, wobble, rng);
    for c in spots {
        scans.put(id, s, a.pose * at(Vec3::new(c.x, 0.0, c.y)), rng.range(&(0.0..TAU)));
    }
    Some(Vec3::new(width, s.y, 2.0 * r + wobble))
}

pub fn jars(a: &mut At, pal: &Palette, scans: &Scans, rng: &mut Rng, fit: Vec3) -> Option<Vec3> {
    if scans.has(Household::Jar) {
        return scans.household_row(a, Household::Jar, Vec2::new(0.05, 0.17), 5, fit, rng);
    }
    let r = rng.range(&(0.025..0.05));
    if fit.y < 0.08 || fit.z < 2.0 * r + 0.004 || fit.x < 2.0 * r + 0.004 {
        return None;
    }
    let h = rng.range(&(0.07..fit.y.min(0.17)));
    let wobble = wobble_in(fit, 2.0 * r + 0.004);
    let (spots, width) = hand_row(rng.count(&(1..6)) as usize, r, 0.002..0.025, fit.x, wobble, rng);
    let lid = *rng.choose(&pal.lids);
    for s in spots {
        let (r, h) = (r * rng.range(&(0.95..1.0)), h * rng.range(&(0.95..1.0)));
        let pose = at(Vec3::new(s.x, 0.0, s.y)) * Affine3A::from_rotation_y(rng.range(&(0.0..TAU)));
        let label = rng.chance(0.7).then(|| (pal.print, if rng.chance(0.5) { LABEL } else { Print::can(rng) }.face()));
        jar(&mut a.then(pose), *rng.choose(&pal.contents), lid, label, r, h);
    }
    Some(Vec3::new(width, h, 2.0 * r + 0.004 + wobble))
}

pub fn bottles(a: &mut At, pal: &Palette, scans: &Scans, rng: &mut Rng, fit: Vec3) -> Option<Vec3> {
    if scans.has(Household::Bottle) {
        return scans.household_row(a, Household::Bottle, Vec2::new(0.048, 0.34), 4, fit, rng);
    }
    let tall = fit.y > 0.32 && rng.chance(0.5);
    let (r, h) = if tall { (0.037, rng.range(&(0.28..0.31))) } else { (rng.range(&(0.025..0.035)), rng.range(&(0.16..0.24))) };
    if fit.y < h + 0.005 || fit.z < 2.0 * r + 0.004 || fit.x < 2.0 * r + 0.004 {
        return None;
    }
    let wobble = wobble_in(fit, 2.0 * r + 0.004);
    let (spots, width) = hand_row(rng.count(&(1..5)) as usize, r, 0.003..0.025, fit.x, wobble, rng);
    let neck = r * rng.range(&(0.3..0.4));
    let shoulder = rng.range(&(0.55..0.7));
    let glass = *rng.choose(&pal.glass);
    let cap = *rng.choose(&pal.lids);
    for s in spots {
        let pose = at(Vec3::new(s.x, 0.0, s.y)) * Affine3A::from_rotation_y(rng.range(&(0.0..TAU)));
        let print = if rng.chance(0.5) { LABEL } else { Print::can(rng) };
        bottle(&mut a.then(pose), glass, cap, Some((pal.gloss, print.face())), r, h, neck, shoulder);
    }
    Some(Vec3::new(width, h, 2.0 * r + 0.004 + wobble))
}

pub fn jugs(a: &mut At, pal: &Palette, rng: &mut Rng, fit: Vec3) -> Option<Vec3> {
    let (w, h, d) = (rng.range(&(0.1..0.17)), rng.range(&(0.18..0.3)), rng.range(&(0.07..0.12)));
    if fit.y < h + 0.04 || fit.z < d + 0.004 || fit.x < w {
        return None;
    }
    let wobble = wobble_in(fit, d + 0.004);
    let (spots, length) = hand_row(rng.count(&(1..4)) as usize, w * 0.5, 0.004..0.03, fit.x, wobble, rng);
    let body = *rng.choose(&pal.plastics);
    let cap = *rng.choose(&pal.plastics);
    let mut kit = Kit::new();
    for s in &spots {
        let c = Vec3::new(length * 0.5 + s.x, 0.0, (d + wobble) * 0.5 + 0.002 + s.y);
        kit.add(body, &rounded_box(Vec3::new(w, h, d), 0.02, 2), at(c + Vec3::Y * h * 0.5));
        let neck = c + Vec3::new(w * 0.25, h, 0.0);
        kit.add(body, &Mesh::cylinder(0.017, 0.02, 16), at(neck + Vec3::Y * 0.008));
        kit.add(cap, &Mesh::cylinder(0.02, 0.022, 16), at(neck + Vec3::Y * 0.027));
        let grip = [
            c + Vec3::new(-w * 0.38, h - 0.01, 0.0),
            c + Vec3::new(-w * 0.35, h + 0.022, 0.0),
            c + Vec3::new(-w * 0.05, h + 0.022, 0.0),
            c + Vec3::new(0.0, h - 0.01, 0.0),
        ];
        kit.of(body).tube(&grip, 0.008, 10, false);
        kit.add(
            pal.gloss,
            &atlas_box(Vec3::new(w * 0.75, h * 0.55, 0.0008), Print::package(rng).front()),
            at(c + Vec3::new(0.0, h * 0.45, d * 0.5)),
        );
    }
    Some(centered(a, kit, Vec3::new(length, h + 0.04, d + 0.004 + wobble)))
}

pub fn packages(a: &mut At, pal: &Palette, rng: &mut Rng, fit: Vec3) -> Option<Vec3> {
    let &(w, h, d) =
        rng.choose(&[(0.19, 0.28, 0.07), (0.25, 0.32, 0.08), (0.15, 0.07, 0.07), (0.2, 0.25, 0.05), (0.12, 0.2, 0.06), (0.16, 0.22, 0.09)]);
    let s = rng.range(&(0.85..1.1));
    let (w, h, d) = (w * s, (h * s).min(fit.y), d * s);
    if h < 0.06 || fit.x < d + 0.01 || fit.z < d + 0.01 {
        return None;
    }
    let mut kit = Kit::new();
    let mut x = 0.0;
    let mut depth = 0.0f32;
    for _ in 0..rng.count(&(1..5)) {
        let turned = rng.chance(0.3) || w > fit.z;
        let (fx, fz) = if turned { (d, w) } else { (w, d) };
        if x + fx > fit.x || fz > fit.z {
            break;
        }
        let yaw = if turned { FRAC_PI_2 } else { 0.0 } + rng.range(&(-0.03..0.03));
        let pose = corner(x + fx * 0.5, h * 0.5, fz * 0.5 + 0.004) * Affine3A::from_rotation_y(yaw);
        kit.add(pal.gloss, &atlas_box(Vec3::new(w, h, d), Print::package(rng).front()), pose);
        x += fx + rng.range(&(0.003..0.02));
        depth = depth.max(fz + 0.008);
    }
    (x > 0.0).then(|| centered(a, kit, Vec3::new(x, h, depth.min(fit.z))))
}

pub fn paint_cans(a: &mut At, pal: &Palette, rng: &mut Rng, fit: Vec3) -> Option<Vec3> {
    let (r, h) = if rng.chance(0.6) { (0.084, 0.19) } else { (0.055, 0.12) };
    if fit.y < h + 0.01 || fit.z < 2.0 * r + 0.006 || fit.x < 2.0 * r + 0.006 {
        return None;
    }
    let wobble = wobble_in(fit, 2.0 * r + 0.006);
    let (spots, length) = hand_row(rng.count(&(1..4)) as usize, r, 0.004..0.025, fit.x, wobble, rng);
    let layers = if fit.y > 2.0 * h + 0.02 && rng.chance(0.35) { 2 } else { 1 };
    let body = [
        Vec2::new(0.0, 0.002),
        Vec2::new(r * 0.97, 0.0),
        Vec2::new(r, 0.006),
        Vec2::new(r, h - 0.01),
        Vec2::new(r + 0.002, h - 0.008),
        Vec2::new(r + 0.002, h - 0.002),
        Vec2::new(r * 0.95, h),
        Vec2::new(0.0, h),
    ];
    let body = lathe(&body, 28);
    let mut kit = Kit::new();
    for s in &spots {
        let stack = if rng.chance(0.8) { layers } else { 1 };
        for l in 0..stack {
            let off = if l == 0 { 0.0 } else { rng.range(&(-0.004..0.004)) };
            let (x, z) = (length * 0.5 + s.x + off, r + 0.003 + (wobble * 0.5 + s.y));
            let pose = corner(x, l as f32 * h, z) * Affine3A::from_rotation_y(rng.range(&(0.0..TAU)));
            kit.add(pal.tin, &body, pose);
            let p = if rng.chance(0.6) { Print::can(rng) } else { Print::package(rng) };
            kit.add(pal.print, &label_band(r + 0.0005, 0.015, h - 0.02, p.face(), 28), pose);
            let bail: Vec<Vec3> = (0..=12)
                .map(|k| {
                    let t = PI * k as f32 / 12.0;
                    pose.transform_point3(Vec3::new(r * 1.02 * t.cos(), h + 0.002, r * 0.9 * t.sin()))
                })
                .collect();
            kit.of(pal.steel).tube(&bail, 0.0016, 6, false);
            for s in [-1.0, 1.0] {
                kit.add(pal.tin, &Mesh::cuboid(Vec3::new(0.004, 0.02, 0.016)), pose * corner(s * (r + 0.002), h - 0.02, 0.0));
            }
        }
    }
    Some(centered(a, kit, Vec3::new(length, layers as f32 * h + 0.004, 2.0 * r + 0.006 + wobble)))
}

pub fn spray_cans(a: &mut At, pal: &Palette, rng: &mut Rng, fit: Vec3) -> Option<Vec3> {
    let (r, h) = (rng.range(&(0.026..0.034)), rng.range(&(0.15..0.2)));
    if fit.y < h + 0.05 || fit.z < 2.0 * r + 0.004 || fit.x < 2.0 * r + 0.004 {
        return None;
    }
    let wobble = wobble_in(fit, 2.0 * r + 0.004);
    let (spots, width) = hand_row(rng.count(&(1..7)) as usize, r, 0.002..0.02, fit.x, wobble, rng);
    for s in spots {
        let pose = at(Vec3::new(s.x, 0.0, s.y)) * Affine3A::from_rotation_y(rng.range(&(0.0..TAU)));
        let body = [
            Vec2::new(0.0, 0.0),
            Vec2::new(r, 0.003),
            Vec2::new(r, h),
            Vec2::new(r * 0.75, h + 0.012),
            Vec2::new(r * 0.3, h + 0.016),
            Vec2::new(0.0, h + 0.016),
        ];
        a.mesh(*rng.choose(&pal.plastics), &lathe(&body, 20), pose);
        a.mesh(*rng.choose(&pal.plastics), &Mesh::cylinder(r * 0.95, 0.035, 20), pose * at(Vec3::Y * (h + 0.0175)));
        a.mesh(pal.gloss, &label_band(r + 0.0004, h * 0.15, h * 0.85, Print::can(rng).face(), 20), pose);
    }
    Some(Vec3::new(width, h + 0.036, 2.0 * r + 0.004 + wobble))
}

pub fn paper_pile(a: &mut At, pal: &Palette, rng: &mut Rng, fit: Vec3) -> Option<Vec3> {
    let (l, d): (f32, f32) = if fit.z > 0.225 { (0.3, 0.215) } else { (0.215, 0.3) };
    if fit.x < l + 0.02 || fit.z < d + 0.01 || fit.y < 0.02 {
        return None;
    }
    let mut y = 0.0;
    let paper = PAPER.rect(Vec2::ZERO, Vec2::ONE);
    for _ in 0..rng.count(&(1..5)) {
        let t = rng.range(&(0.004..0.025));
        if y + t > fit.y {
            break;
        }
        let top = Print::page(rng).face();
        let faces = [paper, paper, top, paper, paper, paper];
        let pose = at(Vec3::Y * (y + t * 0.5)) * Affine3A::from_rotation_y(rng.range(&(-0.04..0.04)));
        a.mesh(pal.print, &atlas_box(Vec3::new(l, t, d), faces), pose);
        y += t;
    }
    (y > 0.0).then_some(Vec3::new(l + 0.02, y, d + 0.01))
}

pub fn plates(a: &mut At, pal: &Palette, scans: &Scans, rng: &mut Rng, fit: Vec3) -> Option<Vec3> {
    if let Some(s) = scans.bowl().filter(|s| rng.chance(0.35) && fit.x > s.x + 0.01 && fit.z > s.z + 0.01 && fit.y > s.y) {
        scans.put(YCB_BOWL, s, a.pose, rng.range(&(0.0..TAU)));
        let d = s.x.hypot(s.z);
        return Some(Vec3::new(d, s.y, d));
    }
    let plate = scans.has(Household::Plate);
    if plate || scans.has(Household::Bowl) {
        let bowl = !plate || (scans.has(Household::Bowl) && rng.chance(0.4));
        return if bowl {
            scans.household_row(a, Household::Bowl, Vec2::new(0.13, 0.115), 2, fit, rng)
        } else {
            scans.household_row(a, Household::Plate, Vec2::new(0.145, 0.05), 1, fit, rng)
        };
    }
    let r = rng.range(&(0.09..0.135));
    if fit.x < 2.0 * r + 0.01 || fit.z < 2.0 * r + 0.01 || fit.y < 0.05 {
        return None;
    }
    let (pitch, own) = (0.012, 0.021);
    let n = (rng.count(&(2..11)) as usize).min(((fit.y - own) / pitch).floor().max(0.0) as usize + 1);
    let m = *rng.choose(&pal.ceramics);
    let plate = lathe(&plate_profile(r), 32);
    for k in 0..n {
        a.mesh(m, &plate, at(Vec3::Y * (k as f32 * pitch)));
    }
    Some(Vec3::new(2.0 * r + 0.01, (n - 1) as f32 * pitch + own, 2.0 * r + 0.01))
}

pub fn mugs(a: &mut At, pal: &Palette, scans: &Scans, rng: &mut Rng, fit: Vec3) -> Option<Vec3> {
    if scans.mug().is_none() && scans.has(Household::Mug) {
        return scans.household_row(a, Household::Mug, Vec2::new(0.085, 0.115), 4, fit, rng);
    }
    let (r, h, scan) = match scans.mug() {
        Some(s) => (0.5 * s.x.hypot(s.z), s.y, Some(s)),
        None => (rng.range(&(0.036..0.045)), rng.range(&(0.08..0.105)), None),
    };
    let reach = if scan.is_some() { r + 0.003 } else { r + 0.006 };
    if fit.y < h + 0.005 || fit.z < 2.0 * reach || fit.x < 2.0 * reach {
        return None;
    }
    let wobble = wobble_in(fit, 2.0 * reach);
    let (spots, width) = hand_row(rng.count(&(1..5)) as usize, reach, 0.003..0.02, fit.x, wobble, rng);
    let upside = rng.chance(0.3);
    for c in spots {
        let (p, turn) = (Vec3::new(c.x, 0.0, c.y), rng.range(&(0.0..TAU)));
        match scan {
            Some(s) => scans.put(YCB_MUG, s, a.pose * at(p), turn),
            None => cup(&mut a.then(at(p)), *rng.choose(&pal.ceramics), None, r, h, upside),
        }
    }
    Some(Vec3::new(width, h, 2.0 * reach + wobble))
}

pub fn toolbox_in(a: &mut At, pal: &Palette, rng: &mut Rng, fit: Vec3) -> Option<Vec3> {
    if fit.x < 0.3 || fit.z < 0.16 || fit.y < 0.19 {
        return None;
    }
    let size =
        Vec3::new(rng.range(&(0.3..fit.x.min(0.5))), rng.range(&(0.15..(fit.y - 0.04).min(0.24))), rng.range(&(0.16..fit.z.min(0.26))));
    toolbox(a, *rng.choose(&pal.plastics), pal.black_plastic, size);
    Some(size + Vec3::new(0.0, 0.038, 0.005))
}

pub fn vase_in(a: &mut At, pal: &Palette, scans: &Scans, rng: &mut Rng, fit: Vec3) -> Option<Vec3> {
    if scans.has(Household::Vase) {
        return scans.household_row(a, Household::Vase, Vec2::new((0.5 * fit.x.min(fit.z)).min(0.1), 0.35), 1, fit, rng);
    }
    let h = rng.range(&(0.12..fit.y.clamp(0.121, 0.35)));
    let r = (h * rng.range(&(0.2..0.4))).min(fit.x * 0.5 - 0.005).min(fit.z * 0.5 - 0.005);
    if fit.y < 0.12 || r < 0.03 {
        return None;
    }
    vase(a, *rng.choose(&pal.ceramics), rng, r, h);
    Some(Vec3::new(2.0 * r + 0.006, h, 2.0 * r + 0.006))
}

pub fn plant_in(a: &mut At, pal: &Palette, rng: &mut Rng, fit: Vec3) -> Option<Vec3> {
    if fit.y < 0.12 || fit.x.min(fit.z) < 0.1 {
        return None;
    }
    let height = rng.range(&(0.12..fit.y.min(0.4)));
    let mut kit = Kit::new();
    let boxes = super::furniture::plant(&mut kit.at(Affine3A::IDENTITY), pal, rng, height);
    let (lo, hi) = boxes.iter().fold((Vec3::MAX, Vec3::MIN), |(lo, hi), b| (lo.min(b.0), hi.max(b.1)));
    let size = hi - lo;
    (size.x <= fit.x && size.y <= fit.y && size.z <= fit.z).then(|| {
        a.kit.absorb_at(kit, a.pose);
        size
    })
}
