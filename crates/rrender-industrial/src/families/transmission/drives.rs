use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::pulleys::{CHAINS, Chain, sprocket_outline};
use super::shafts::section_cap;
use super::tools::{Polar, TurnSamples, din6885, keyed_bore, plate_hulls};
use super::wheel::{HubBore, corners_to_profile_closed, dedup};
use super::{MM, hub_aluminium};
use crate::detail::Detail;
use crate::families::screws::{CapScrew, SetScrew};
use crate::finish::{self, Grain};
use crate::mesh::{Corner, Shape, circle, circle_at, plate, prism, revolve, revolve_closed, rounded, segments_for, tube};
use crate::metric::Metric;
use crate::{Joint, Part, hull, metric};

fn slit_ring(section: &[Vec2], samples: &TurnSamples) -> Shape {
    let angles = samples.angles();
    let mut s = samples.turn(section, true, |_| 0.0);
    s.append(&section_cap(section, angles[0], false));
    s.append(&section_cap(section, angles[angles.len() - 1], true));
    s
}

#[derive(Clone, Debug)]
pub struct LockingAssembly {
    pub shaft: f32,
    pub finish: (&'static str, Material),
}

impl LockingAssembly {
    pub fn sample(rng: &mut Rng) -> Self {
        let shaft = *rng.choose(&[20.0f32, 25.0, 30.0, 35.0, 40.0, 45.0, 50.0, 60.0, 70.0, 80.0]);
        Self::new(shaft, rng)
    }

    pub fn new(shaft: f32, rng: &mut Rng) -> Self {
        let finish = if rng.chance(0.7) {
            ("C45, phosphated", finish::phosphated(rng))
        } else {
            ("1.4057 stainless", finish::stainless(rng, Grain::U))
        };
        Self { shaft, finish }
    }

    pub fn bore(&self) -> f32 {
        self.shaft * MM
    }

    pub fn outer_diameter(&self) -> f32 {
        (self.shaft * 1.45 + 14.0) * MM
    }

    pub fn length(&self) -> f32 {
        (0.42 * self.shaft + 12.0) * MM
    }

    pub fn screws(&self) -> (&'static metric::Metric, u32) {
        let d = self.shaft;
        let screw = metric::size(if d <= 30.0 {
            5.0
        } else if d <= 50.0 {
            6.0
        } else {
            8.0
        })
        .unwrap_or(&metric::SIZES[5]);
        (screw, ((d / 5.0).round() as u32).clamp(6, 16))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let d = self.shaft;
        let (rs, big) = (0.5 * self.bore(), 0.5 * self.outer_diameter());
        let length = self.length();
        let (screw, count) = self.screws();
        let mid = 0.5 * (rs + big);
        let thrust = (0.2 * length).max(4.0 * MM);
        let e = 0.5 * MM;
        let (material, finish) = self.finish.clone();
        let mut part = Part::new(
            "locking_assembly",
            format!("Keyless locking assembly d={d:.0} D={:.0}, {count}×M{:.0}, {material}", 2.0 * big / MM, screw.d),
        );
        let slot = part.material(finish);
        let screw_slot = part.material(finish::black_oxide(rng));
        let ring = |r0: f32, r1: f32, y0: f32, y1: f32| {
            dedup(corners_to_profile_closed(&[
                (Vec2::new(r0, y0), Corner::Chamfer(e)),
                (Vec2::new(r1, y0), Corner::Chamfer(e)),
                (Vec2::new(r1, y1), Corner::Chamfer(e)),
                (Vec2::new(r0, y1), Corner::Chamfer(e)),
            ]))
        };
        for (r0, r1, y0, y1) in [(mid - 0.5 * MM, big - 1.0 * MM, 0.0, thrust), (mid - 0.5 * MM, big - 1.0 * MM, length - thrust, length)] {
            part.add(slot, &revolve_closed(&ring(r0, r1, y0, y1), segments_for(big)));
        }
        let gap = 0.8 * MM;
        for (r0, r1, a) in [(rs, mid + 0.5 * MM, PI + 0.3), (mid - 0.5 * MM, big, PI - 0.3)] {
            let samples = TurnSamples::arc(a + gap / r1, a + TAU - gap / r1, segments_for(r1));
            part.add(slot, &slit_ring(&ring(r0, r1, thrust - 0.01 * MM, length - thrust + 0.01 * MM), &samples));
        }
        let head_slot = screw_slot;
        for k in 0..count {
            let a = TAU * (k as f32 + 0.5) / count as f32;
            let at = Vec3::new(mid * a.cos(), length, -mid * a.sin());
            part.add(
                head_slot,
                &CapScrew::black(screw, 0.3 * length / MM).shape(Detail::Hidden, rng).transformed(Affine3A::from_translation(at)),
            );
        }
        part.hulls(hull::ring(rs, big, 0.0, length, 12));
        let head = 0.5 * screw.socket_head * MM;
        part.hulls(hull::ring(mid - head, mid + head, length, length + screw.socket_height * MM, 12));
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn locking_assembly(rng: &mut Rng) -> Part {
    LockingAssembly::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TaperBushSize {
    pub name: &'static str,
    pub diameter: f32,
    pub length: f32,
    pub max_bore: f32,
    pub hole: f32,
    pub holes: u32,
}

const fn bush(name: &'static str, diameter: f32, length: f32, max_bore: f32, hole: f32, holes: u32) -> TaperBushSize {
    TaperBushSize { name, diameter, length, max_bore, hole, holes }
}

pub const TAPER_BUSHES: [TaperBushSize; 6] = [
    bush("1008", 35.0, 22.3, 25.0, 3.2, 2),
    bush("1108", 38.0, 22.3, 28.0, 3.2, 2),
    bush("1210", 47.5, 25.4, 32.0, 4.8, 2),
    bush("1610", 57.0, 25.4, 42.0, 4.8, 2),
    bush("2012", 70.0, 31.8, 50.0, 5.6, 2),
    bush("2517", 85.5, 44.5, 65.0, 6.4, 3),
];

const TAPER_BORES: [f32; 22] =
    [10.0, 12.0, 14.0, 16.0, 19.0, 20.0, 22.0, 24.0, 25.0, 28.0, 30.0, 32.0, 35.0, 38.0, 40.0, 42.0, 45.0, 48.0, 50.0, 55.0, 60.0, 65.0];

#[derive(Clone, Debug)]
pub struct TaperBush {
    pub size: &'static TaperBushSize,
    pub bore: f32,
    pub grub_screws: bool,
    pub finish: (&'static str, Material),
}

impl TaperBush {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = &TAPER_BUSHES[rng.below(TAPER_BUSHES.len())];
        let bores: Vec<f32> = TAPER_BORES.into_iter().filter(|&b| b <= size.max_bore).collect();
        let bore = *rng.choose(&bores);
        let mut bush = Self::new(size, bore, rng);
        bush.grub_screws = rng.chance(0.5);
        bush
    }

    pub fn for_bore(bore: f32, rng: &mut Rng) -> Option<Self> {
        let size = TAPER_BUSHES.iter().find(|s| s.max_bore >= bore)?;
        Some(Self::new(size, bore, rng))
    }

    fn new(size: &'static TaperBushSize, bore: f32, rng: &mut Rng) -> Self {
        let finish = if rng.chance(0.75) {
            ("EN-GJL-200, phosphated", finish::phosphated(rng))
        } else {
            ("steel, black oxide", finish::black_oxide(rng))
        };
        Self { size, bore, grub_screws: false, finish }
    }

    pub fn outer_diameters(&self) -> (f32, f32) {
        let r_big = 0.5 * self.size.diameter * MM;
        (2.0 * r_big, 2.0 * (r_big - self.size.length * MM * 4f32.to_radians().tan()))
    }

    pub fn length(&self) -> f32 {
        self.size.length * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let TaperBushSize { name, diameter: dia, length: len, hole, holes, .. } = *self.size;
        let (r_big, length, rho) = (0.5 * dia * MM, len * MM, hole * MM);
        let r_small = r_big - length * 4f32.to_radians().tan();
        let bore_d = self.bore;
        let (b, _, _, t2) = din6885(bore_d);
        let bore = HubBore { radius: 0.5 * bore_d * MM, key: Some((b * MM, t2 * MM)) };
        let c = 0.5 * (r_big + r_small) + 0.2 * rho;
        let hole_angles: Vec<f32> = if holes == 2 { vec![1.45 * PI, 2.55 * PI] } else { vec![1.35 * PI, TAU, 2.65 * PI] };
        let mut outline = Vec::new();
        let n = segments_for(r_big) * 2;
        for k in 0..n {
            let theta = TAU * k as f32 / n as f32;
            let mut r = r_big + 1.0 * MM;
            for &h in &hole_angles {
                let delta = (theta - h + PI).rem_euclid(TAU) - PI;
                let side = c * delta.sin();
                if side.abs() < rho && delta.abs() < FRAC_PI_2 {
                    r = r.min(c * delta.cos() - (rho * rho - side * side).sqrt());
                }
            }
            outline.push(Vec2::from_angle(theta) * r);
        }
        let notched = Polar::from_outline(&outline);
        let e = 0.6 * MM;
        let section = dedup(corners_to_profile_closed(&[
            (Vec2::new(bore.radius, 0.0), Corner::Chamfer(e)),
            (Vec2::new(r_big, 0.0), Corner::Chamfer(e)),
            (Vec2::new(r_small, length), Corner::Chamfer(e)),
            (Vec2::new(bore.radius, length), Corner::Chamfer(e)),
        ]));
        let section = crate::mesh::densify(&section, 0.15 * length, true);
        let all = TurnSamples::new(Some(&bore.polar()), Some(&notched), r_big);
        let gap = 0.6 * MM / r_big;
        let (a0, a1) = (PI + gap, 3.0 * PI - gap);
        let mut kept: Vec<(f32, f32, f32)> = all.0.iter().copied().filter(|s| s.0 > a0 && s.0 < a1).collect();
        kept.insert(0, (a0, bore.radius, r_big + 1.0 * MM));
        kept.push((a1, bore.radius, r_big + 1.0 * MM));
        let samples = TurnSamples(kept);
        let mut shape = samples.turn(&section, true, |_| 0.0);
        shape.append(&section_cap(&section, a0, false));
        shape.append(&section_cap(&section, a1, true));
        let (material, finish) = self.finish.clone();
        let screws = self.grub_screws;
        let mut part = Part::new(
            "taper_bushing",
            format!("Taper bush {name}, bore Ø{bore_d:.0} keyway{}, {material}", if screws { ", with grub screws" } else { "" }),
        );
        let slot = part.material(finish);
        part.add(slot, &shape);
        if screws {
            let grub = part.material(finish::black_oxide(rng));
            let d = if rho < 4.0 * MM {
                6.0
            } else if rho < 5.2 * MM {
                10.0
            } else {
                12.0
            };
            let size = metric::Metric::of(d);
            for &h in hole_angles.iter().step_by(2) {
                let at = Vec3::new(c * h.cos(), 0.0, -c * h.sin());
                let l = 0.6 * length;
                let s = SetScrew::cup(size, l / MM).shape(Detail::Hidden, rng);
                part.add(grub, &s.transformed(Affine3A::from_translation(at + Vec3::Y * 0.5 * MM) * Affine3A::from_rotation_x(PI)));
                part.hull(hull::transformed(&hull::cylinder(0.5 * d * MM, 0.5 * MM, 0.5 * MM + l), Affine3A::from_translation(at)));
            }
        }
        part.hulls(hull::ring(bore.radius, r_big, 0.0, length, 10));
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn taper_bushing(rng: &mut Rng) -> Part {
    TaperBush::sample(rng).build(rng)
}

fn link_plate(pitch: f32, r: f32, waist: f32) -> Vec<Vec2> {
    let n = 28;
    let k = 0.25 * r;
    let top = |x: f32| {
        let a = (r * r - x * x).max(0.0).sqrt();
        let b = (r * r - (x - pitch).powi(2)).max(0.0).sqrt();
        let m = |p: f32, q: f32| {
            let h = (0.5 + 0.5 * (p - q) / k).clamp(0.0, 1.0);
            q + (p - q) * h + k * h * (1.0 - h)
        };
        m(m(a, b), waist).min(r)
    };
    let mut pts = Vec::new();
    for i in 0..=n {
        let x = 0.5 * pitch - (0.5 * pitch + r) * (PI * i as f32 / n as f32).cos();
        pts.push(Vec2::new(x, top(x)));
    }
    for i in (1..n).rev() {
        let x = 0.5 * pitch - (0.5 * pitch + r) * (PI * i as f32 / n as f32).cos();
        pts.push(Vec2::new(x, -top(x)));
    }
    dedup(pts)
}

#[derive(Clone, Debug)]
pub struct RollerChain {
    pub chain: &'static Chain,
    pub strands: u32,
    pub pitches: u32,
    pub plates: (&'static str, Material),
}

impl RollerChain {
    pub fn sample(rng: &mut Rng) -> Self {
        let chain = &CHAINS[rng.below(CHAINS.len())];
        let p = chain.pitch * MM;
        let strands = if rng.chance(0.25) { 2 } else { 1 };
        let pitches = (2 * ((rng.range(&(4.0..16.0)) * 12.7 * MM / p) as u32) + 1).clamp(3, ((250.0 * MM / p) as u32) | 1);
        let plates = if rng.chance(0.5) { ("black", finish::black_oxide(rng)) } else { ("bright", finish::machined_steel(rng, Grain::U)) };
        Self { chain, strands, pitches, plates }
    }

    pub fn pin_x(&self, k: u32) -> f32 {
        k as f32 * self.chain.pitch * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let Chain { name, pitch: p, roller: d1, inner_width: b1, transverse: pt } = *self.chain;
        let (p, d1, b1, pt) = (p * MM, d1 * MM, b1 * MM, pt * MM);
        let (strands, pitches) = (self.strands, self.pitches);
        let t = 0.125 * p;
        let (pin_r, bush_r) = (0.175 * p, 0.23 * p);
        let (inner_h, outer_h) = (0.46 * p, 0.43 * p);
        let (plates_name, plates_material) = self.plates.clone();
        let mut part = Part::new("roller_chain", format!("Roller chain ISO 606 {name}-{strands}, {pitches} pitches, {plates_name}"));
        let pin_material = finish::ground_steel(rng, Grain::V);
        let inner_plate = link_plate(p, inner_h, 0.78 * inner_h);
        let outer_plate = link_plate(p, outer_h, 0.75 * outer_h);
        let hole = |r: f32| -> Vec<Vec<Vec2>> { vec![circle(r, 24), circle_at(Vec2::new(p, 0.0), r, 24)] };
        let strand_z = |s: u32| s as f32 * pt;
        let z_out = 0.5 * b1 + t;
        let along_z = |z: f32| Affine3A::from_translation(Vec3::new(0.0, 0.0, z));
        let mut link = 0;
        for i in 0..pitches {
            let x = i as f32 * p;
            if i > 0 {
                let pin = Joint::revolute(format!("pin_{i}"), link, 0, Vec3::Z, Vec3::new(x, 0.0, 0.0), -1.4..1.4).spread(0.15);
                link = part.joint(format!("pitch_{i}"), pin);
            }
            let plate_slot = part.material_on(link, plates_material.clone());
            let pin_slot = part.material_on(link, pin_material.clone());
            let shift = Affine3A::from_translation(Vec3::new(x, 0.0, 0.0));
            for s in 0..strands {
                let zc = strand_z(s);
                if i % 2 == 0 {
                    for (z0, z1) in [(zc - 0.5 * b1 - t, zc - 0.5 * b1), (zc + 0.5 * b1, zc + 0.5 * b1 + t)] {
                        part.add(plate_slot, &prism(&inner_plate, &hole(bush_r), z0, z1, 0.15 * t).transformed(shift));
                    }
                    for end in [0.0, p] {
                        let at =
                            Affine3A::from_translation(Vec3::new(x + end, 0.0, zc - 0.5 * b1 - t)) * Affine3A::from_rotation_x(FRAC_PI_2);
                        part.add(pin_slot, &tube(pin_r + 0.05 * MM, bush_r, 0.0, b1 + 2.0 * t, 0.1 * t, 24).transformed(at));
                        let roller = Affine3A::from_translation(Vec3::new(x + end, 0.0, zc - 0.5 * b1 + 0.1 * MM))
                            * Affine3A::from_rotation_x(FRAC_PI_2);
                        part.add(
                            pin_slot,
                            &tube(bush_r + 0.05 * MM, 0.5 * d1, 0.0, b1 - 0.2 * MM, 0.12 * t, segments_for(0.5 * d1)).transformed(roller),
                        );
                    }
                } else {
                    for (z0, z1) in [(zc - z_out - t, zc - z_out), (zc + z_out, zc + z_out + t)] {
                        part.add(plate_slot, &prism(&outer_plate, &hole(pin_r), z0, z1, 0.15 * t).transformed(shift));
                    }
                }
            }
            if i % 2 == 1 {
                let (z0, z1) = (-z_out - t - 0.35 * pin_r, strand_z(strands - 1) + z_out + t + 0.35 * pin_r);
                let pin = revolve(
                    &rounded(
                        &[Vec2::new(0.0, z0), Vec2::new(pin_r * 0.95, z0), Vec2::new(pin_r * 0.95, z1), Vec2::new(0.0, z1)],
                        &[Corner::Sharp, Corner::Fillet(0.4 * pin_r), Corner::Fillet(0.4 * pin_r), Corner::Sharp],
                        false,
                    ),
                    20,
                );
                for end in [0.0, p] {
                    part.add(
                        pin_slot,
                        &pin.clone().transformed(
                            Affine3A::from_translation(Vec3::new(x + end, 0.0, 0.0)) * Affine3A::from_rotation_x(FRAC_PI_2) * along_z(0.0),
                        ),
                    );
                }
            }
        }
        let length = pitches as f32 * p;
        let z_max = strand_z(strands - 1) + z_out + t + 0.35 * pin_r;
        let z_min = -z_out - t - 0.35 * pin_r;
        for i in 0..pitches {
            let x = i as f32 * p;
            part.hull_on(i as usize, hull::cuboid(Vec3::new(x - inner_h, -inner_h, z_min), Vec3::new(x + p + inner_h, inner_h, z_max)));
        }
        let centre = Affine3A::from_translation(Vec3::new(0.5 * length, 0.0, 0.5 * (z_min + z_max)));
        part.symmetry(Symmetry::dihedral(Vec3::Z, 2, Vec3::X).transformed(centre));
        part
    }
}

pub fn roller_chain(rng: &mut Rng) -> Part {
    RollerChain::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct IdlerPulley {
    pub diameter: f32,
    pub width: f32,
    pub bore: f32,
    pub style: IdlerStyle,
    pub finish: (&'static str, Material),
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum IdlerStyle {
    Flat,
    Flanged,
    V,
}

impl IdlerPulley {
    pub fn sample(rng: &mut Rng) -> Self {
        let diameter = rng.log_range(&(28.0..110.0));
        let outer = 0.5 * diameter * MM;
        let width = (outer * rng.range(&(0.45..0.8))).clamp(10.0 * MM, 40.0 * MM) / MM;
        let bore = 2.0 * (0.5 * (outer * 0.45 / MM).round().clamp(8.0, 30.0) * MM).min(0.4 * outer) / MM;
        let v = rng.chance(0.3);
        let flanged = !v && rng.chance(0.5);
        let style = if v {
            IdlerStyle::V
        } else if flanged {
            IdlerStyle::Flanged
        } else {
            IdlerStyle::Flat
        };
        let finish = match rng.below(4) {
            0 => ("PA6", finish::molded(rng, Vec3::new(0.78, 0.74, 0.62))),
            1 => hub_aluminium(rng),
            _ => ("steel, zinc plated", finish::zinc_plated(rng)),
        };
        Self { diameter, width, bore, style, finish }
    }

    pub fn bore_diameter(&self) -> f32 {
        self.bore * MM
    }

    pub fn running_diameter(&self) -> f32 {
        self.diameter * MM
    }

    pub fn inner_ring_span(&self) -> (f32, f32) {
        (-0.8 * MM, (self.width + 0.8) * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let outer = 0.5 * self.diameter * MM;
        let width = self.width * MM;
        let bearing_bore = 0.5 * self.bore * MM;
        let bearing_r = bearing_bore * 1.75 + 2.0 * MM;
        let v = self.style == IdlerStyle::V;
        let flanged = self.style == IdlerStyle::Flanged;
        let e = 0.6 * MM;
        let mut pts = vec![(Vec2::new(bearing_r, 0.0), Corner::Chamfer(0.3 * MM))];
        if v {
            let depth = 0.25 * width;
            pts.extend([
                (Vec2::new(outer, 0.0), Corner::Chamfer(e)),
                (Vec2::new(outer, 0.2 * width), Corner::Fillet(0.5 * MM)),
                (Vec2::new(outer - depth, 0.45 * width), Corner::Fillet(0.8 * MM)),
                (Vec2::new(outer - depth, 0.55 * width), Corner::Fillet(0.8 * MM)),
                (Vec2::new(outer, 0.8 * width), Corner::Fillet(0.5 * MM)),
                (Vec2::new(outer, width), Corner::Chamfer(e)),
            ]);
        } else if flanged {
            let f = (0.08 * outer).max(2.0 * MM);
            pts.extend([
                (Vec2::new(outer + f, 0.0), Corner::Chamfer(e)),
                (Vec2::new(outer + f, 0.1 * width), Corner::Chamfer(0.3 * f)),
                (Vec2::new(outer, 0.1 * width + 0.5 * f), Corner::Fillet(0.5 * MM)),
                (Vec2::new(outer, 0.9 * width - 0.5 * f), Corner::Fillet(0.5 * MM)),
                (Vec2::new(outer + f, 0.9 * width), Corner::Chamfer(0.3 * f)),
                (Vec2::new(outer + f, width), Corner::Chamfer(e)),
            ]);
        } else {
            pts.push((Vec2::new(outer - 0.4 * MM, 0.0), Corner::Chamfer(e)));
            for k in 1..8 {
                let t = k as f32 / 8.0;
                pts.push((Vec2::new(outer - 0.4 * MM * (2.0 * t - 1.0).powi(2), width * t), Corner::Sharp));
            }
            pts.push((Vec2::new(outer - 0.4 * MM, width), Corner::Chamfer(e)));
        }
        pts.push((Vec2::new(bearing_r, width), Corner::Chamfer(0.3 * MM)));
        let profile = dedup(corners_to_profile_closed(&pts));
        let (material, finish) = self.finish.clone();
        let mut part = Part::new(
            "idler_pulley",
            format!(
                "Idler pulley Ø{:.0}×{:.0} {}, bearing bore Ø{:.0}, {material}",
                2.0 * outer / MM,
                width / MM,
                if v {
                    "V"
                } else if flanged {
                    "flanged"
                } else {
                    "flat"
                },
                2.0 * bearing_bore / MM
            ),
        );
        let slot = part.material(finish);
        part.add(slot, &revolve_closed(&profile, segments_for(outer + 4.0 * MM)));
        let ring = part.material(finish::ground_steel(rng, Grain::U));
        let seal = part.material(finish::rubber(rng, Vec3::splat(0.03)));
        let inner_out = bearing_bore + 0.45 * (bearing_r - bearing_bore);
        let stand = 0.8 * MM;
        part.add(
            ring,
            &tube(inner_out + 0.2 * (bearing_r - inner_out), bearing_r + 0.01 * MM, 0.0, width, 0.2 * MM, segments_for(bearing_r)),
        );
        part.add(
            seal,
            &tube(
                inner_out - 0.01 * MM,
                inner_out + 0.25 * (bearing_r - inner_out),
                0.4 * MM,
                width - 0.4 * MM,
                0.2 * MM,
                segments_for(bearing_r),
            ),
        );
        part.add(ring, &tube(bearing_bore, inner_out, -stand, width + stand, 0.3 * MM, segments_for(inner_out)));
        part.hulls(hull::ring(bearing_bore, outer + if flanged { (0.08 * outer).max(2.0 * MM) } else { 0.0 }, -stand, width + stand, 10));
        part.symmetry(Symmetry::revolution_flip(Vec3::Y, Vec3::X).transformed(Affine3A::from_translation(Vec3::new(
            0.0,
            0.5 * width,
            0.0,
        ))));
        part
    }
}

pub fn idler_pulley(rng: &mut Rng) -> Part {
    IdlerPulley::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct ChainTensioner {
    pub chain: &'static Chain,
    pub teeth: u32,
    pub arm_length: f32,
    pub housing: (&'static str, Material),
}

impl ChainTensioner {
    pub fn sample(rng: &mut Rng) -> Self {
        let chain = &CHAINS[rng.below(6)];
        let teeth = rng.count(&(13..19));
        let block = Self::block_of(chain, teeth);
        let arm_length = (block * rng.range(&(1.4..2.2))).max(Self::tip_of(chain, teeth) + 0.6 * block) / MM;
        let housing = if rng.chance(0.5) { ("aluminium", finish::blasted_aluminium(rng)) } else { ("painted", finish::machine_paint(rng)) };
        Self { chain, teeth, arm_length, housing }
    }

    fn tip_of(chain: &Chain, teeth: u32) -> f32 {
        let (p, d1) = (chain.pitch * MM, chain.roller * MM);
        0.5 * (chain.pitch_diameter(teeth) + 0.9 * p - d1)
    }

    fn block_of(chain: &Chain, teeth: u32) -> f32 {
        (0.55 * chain.pitch_diameter(teeth)).clamp(30.0 * MM, 70.0 * MM)
    }

    fn tip(&self) -> f32 {
        Self::tip_of(self.chain, self.teeth)
    }

    pub fn block(&self) -> f32 {
        Self::block_of(self.chain, self.teeth)
    }

    pub fn sprocket_span(&self) -> (f32, f32) {
        let block = self.block();
        let y0 = 0.8 * block + (0.08 * block).clamp(4.0 * MM, 8.0 * MM) + 2.0 * MM;
        (y0, y0 + 0.9 * self.chain.inner_width * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let chain = self.chain;
        let (p, d1) = (chain.pitch * MM, chain.roller * MM);
        let teeth = self.teeth;
        let z = teeth as f32;
        let d = p / (PI / z).sin();
        let tip = self.tip();
        let block = self.block();
        let arm_len = self.arm_length * MM;
        let arm_t = (0.08 * block).clamp(4.0 * MM, 8.0 * MM);
        let arm_w = 0.45 * block;
        let (housing_name, housing) = self.housing.clone();
        let mut part = Part::new("chain_tensioner", format!("Chain tensioner {} with idler sprocket z{teeth}, {housing_name}", chain.name));
        let body = part.material(housing);
        let arm_finish = finish::zinc_plated(rng);
        let steel_finish = finish::black_oxide(rng);
        let steel = part.material(steel_finish.clone());
        let half = 0.5 * block;
        let square = crate::mesh::rounded_rect(Vec2::splat(block), 0.18 * block);
        let depth = 0.8 * block;
        part.add(body, &plate(&square, &[circle(0.18 * block, 32)], 0.0, depth, 1.0 * MM));
        part.hull(hull::cuboid(Vec3::new(-half, 0.0, -half), Vec3::new(half, depth, half)));
        let arm = rounded(
            &[
                Vec2::new(-0.3 * arm_w, -0.5 * arm_w),
                Vec2::new(arm_len, -0.5 * arm_w),
                Vec2::new(arm_len, 0.5 * arm_w),
                Vec2::new(-0.3 * arm_w, 0.5 * arm_w),
            ],
            &[Corner::Fillet(0.45 * arm_w); 4],
            true,
        );
        let holes = vec![circle(0.12 * block, 24), circle_at(Vec2::new(arm_len, 0.0), 0.12 * block.min(d), 24)];
        let swing = Joint::revolute("swing", 0, 0, Vec3::Y, Vec3::ZERO, -0.7..0.7).held();
        let arm_link = part.joint("arm", swing);
        let arm_slot = part.material_on(arm_link, arm_finish);
        let arm_steel = part.material_on(arm_link, steel_finish.clone());
        part.add(arm_slot, &plate(&arm, &holes, depth, depth + arm_t, 0.6 * MM));
        for h in plate_hulls(&arm, depth, depth + arm_t) {
            part.hull_on(arm_link, h);
        }
        let end = Vec3::new(arm_len, 0.0, 0.0);
        let turn = Joint::revolute("sprocket", arm_link, 0, Vec3::Y, end, -PI..PI);
        let sprocket_link = part.joint("sprocket", turn);
        let sprocket_slot = part.material_on(sprocket_link, steel_finish);
        let sprocket_t = 0.9 * chain.inner_width * MM;
        let y0 = depth + arm_t + 2.0 * MM;
        let outline = sprocket_outline(teeth, p, d1, tip);
        let hub_hole = circle(0.12 * block.min(d) + 0.5 * MM, 24);
        part.add(
            sprocket_slot,
            &plate(&outline, std::slice::from_ref(&hub_hole), y0, y0 + sprocket_t, 0.12 * sprocket_t)
                .transformed(Affine3A::from_translation(Vec3::new(arm_len, 0.0, 0.0))),
        );
        part.add(
            arm_steel,
            &tube(0.12 * block.min(d), 0.2 * block.min(d), depth + arm_t, y0, 0.2 * MM, 24)
                .transformed(Affine3A::from_translation(Vec3::new(arm_len, 0.0, 0.0))),
        );
        let bolt = Metric::of(if block > 50.0 * MM { 10.0 } else { 8.0 });
        for (x, top, len, link, slot) in [
            (0.0, depth + arm_t, depth + arm_t + 10.0 * MM, 0, steel),
            (arm_len, y0 + sprocket_t, sprocket_t + 2.0 * MM + arm_t + 4.0 * MM, arm_link, arm_steel),
        ] {
            part.add(
                slot,
                &CapScrew::black(bolt, len / MM).shape(Detail::Hidden, rng).transformed(Affine3A::from_translation(Vec3::new(x, top, 0.0))),
            );
            part.hull_on(
                link,
                hull::transformed(
                    &hull::cylinder(0.5 * bolt.socket_head * MM, top, top + bolt.socket_height * MM),
                    Affine3A::from_translation(Vec3::new(x, 0.0, 0.0)),
                ),
            );
        }
        part.hull_on(sprocket_link, hull::transformed(&hull::cylinder(tip, y0, y0 + sprocket_t), Affine3A::from_translation(end)));
        part.hull(hull::cylinder(0.12 * block, -10.0 * MM, 0.0));
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn chain_tensioner(rng: &mut Rng) -> Part {
    ChainTensioner::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct Cam {
    pub base: f32,
    pub lift: f32,
    pub eccentric: bool,
    pub rise: f32,
    pub dwell: f32,
    pub hub_length: f32,
    pub bore: HubBore,
    pub finish: (&'static str, Material),
}

impl Cam {
    pub fn sample(rng: &mut Rng) -> Self {
        let base = rng.range(&(15.0..50.0));
        let lift = base * rng.range(&(0.15..0.6));
        let eccentric = rng.chance(0.25);
        let (rise, dwell) = (rng.range(&(0.25..0.4)), rng.range(&(0.05..0.2)));
        let hub_r = Self::hub_radius_of(base);
        let hub_length = rng.range(&(0.4..1.0)) * hub_r / MM;
        let bore = HubBore::sample(rng, hub_r, 0.85);
        let finish = match rng.below(3) {
            0 => ("16MnCr5, case hardened and ground", finish::ground_steel(rng, Grain::U)),
            1 => ("C45, black oxide", finish::black_oxide(rng)),
            _ => ("C45", finish::machined_steel(rng, Grain::U)),
        };
        Self { base, lift, eccentric, rise, dwell, hub_length, bore, finish }
    }

    fn hub_radius_of(base: f32) -> f32 {
        (0.55 * base * MM).max(10.0 * MM)
    }

    pub fn width(&self) -> f32 {
        (0.35 * self.base * MM).max(8.0 * MM)
    }

    pub fn hub(&self) -> (f32, f32, f32) {
        (2.0 * Self::hub_radius_of(self.base), self.width(), self.width() + self.hub_length * MM)
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let base = self.base * MM;
        let lift = self.lift * MM;
        let eccentric = self.eccentric;
        let (rise, dwell) = (self.rise * TAU, self.dwell * TAU);
        let cycloid = |t: f32| t - (TAU * t).sin() / TAU;
        let radius = |theta: f32| {
            if eccentric {
                let off = 0.5 * lift;
                let rr = base + off;
                off * theta.cos() + (rr * rr - (off * theta.sin()).powi(2)).sqrt()
            } else if theta < rise {
                base + lift * cycloid(theta / rise)
            } else if theta < rise + dwell {
                base + lift
            } else if theta < 2.0 * rise + dwell {
                base + lift * (1.0 - cycloid((theta - rise - dwell) / rise))
            } else {
                base
            }
        };
        let n = 180;
        let outline: Vec<Vec2> = (0..n).map(|k| TAU * k as f32 / n as f32).map(|t| Vec2::from_angle(t) * radius(t)).collect();
        let width = self.width();
        let hub_r = Self::hub_radius_of(self.base);
        let hub_len = self.hub_length * MM;
        let bore = self.bore;
        let mut holes = vec![keyed_bore(bore.radius, bore.key).outline()];
        holes[0].reverse();
        let (material, finish) = self.finish.clone();
        let mut part = Part::new(
            "cam",
            format!(
                "{} Ø{:.0}, lift {:.0}, {}, {material}",
                if eccentric { "Eccentric" } else { "Disc cam" },
                2.0 * (base + lift) / MM,
                lift / MM,
                bore.name()
            ),
        );
        let slot = part.material(finish);
        part.add(slot, &plate(&outline, &holes, 0.0, width, 0.6 * MM));
        let e = 0.6 * MM;
        let profile = dedup(corners_to_profile_closed(&[
            (Vec2::new(bore.radius, width - 0.02 * MM), Corner::Sharp),
            (Vec2::new(hub_r + 1.0 * MM, width - 0.02 * MM), Corner::Sharp),
            (Vec2::new(hub_r, width + 1.0 * MM), Corner::Sharp),
            (Vec2::new(hub_r, width + hub_len), Corner::Chamfer(e)),
            (Vec2::new(bore.radius, width + hub_len), Corner::Chamfer(e)),
        ]));
        part.add(slot, &TurnSamples::new(Some(&bore.polar()), None, hub_r).turn(&profile, true, |_| 0.0));
        part.hulls(plate_hulls(&outline, 0.0, width));
        part.hulls(hull::ring(bore.radius, hub_r, width, width + hub_len, 8));
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn cam(rng: &mut Rng) -> Part {
    Cam::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct Lever {
    pub hub_diameter: f32,
    pub eye_diameter: f32,
    pub length: f32,
    pub thickness: f32,
    pub boss: f32,
    pub bore: HubBore,
    pub pin_diameter: f32,
    pub finish: (&'static str, Material),
}

impl Lever {
    pub fn sample(rng: &mut Rng) -> Self {
        let hub_r = rng.range(&(12.0..30.0)) * MM;
        let eye_r = hub_r * rng.range(&(0.5..0.8));
        let length = hub_r * rng.range(&(3.0..7.0));
        let t = (hub_r * rng.range(&(0.35..0.6))).max(6.0 * MM);
        let boss = t * rng.range(&(1.4..2.2));
        let bore = HubBore::sample(rng, hub_r, 0.8);
        let pin_r = eye_r * rng.range(&(0.35..0.55));
        let finish = match rng.below(4) {
            0 => ("EN-GJS-400, painted", finish::machine_paint(rng)),
            1 => hub_aluminium(rng),
            2 => ("C45, black oxide", finish::black_oxide(rng)),
            _ => ("C45", finish::machined_steel(rng, Grain::U)),
        };
        Self {
            hub_diameter: 2.0 * hub_r / MM,
            eye_diameter: 2.0 * eye_r / MM,
            length: length / MM,
            thickness: t / MM,
            boss: boss / MM,
            bore,
            pin_diameter: 2.0 * pin_r / MM,
            finish,
        }
    }

    pub fn pin_center(&self) -> Vec3 {
        Vec3::new(self.length * MM, 0.0, 0.0)
    }

    pub fn build(&self, _rng: &mut Rng) -> Part {
        let hub_r = 0.5 * self.hub_diameter * MM;
        let eye_r = 0.5 * self.eye_diameter * MM;
        let length = self.length * MM;
        let t = self.thickness * MM;
        let boss = self.boss * MM;
        let n = segments_for(hub_r);
        let hub_pts = (0..=n / 2).map(|k| Vec2::from_angle(FRAC_PI_2 + PI * k as f32 / (n / 2) as f32) * hub_r);
        let eye_pts = (0..=n / 2).map(|k| Vec2::new(length, 0.0) + Vec2::from_angle(-FRAC_PI_2 + PI * k as f32 / (n / 2) as f32) * eye_r);
        let mut outline: Vec<Vec2> = hub_pts.collect();
        let side = 8;
        for k in 1..side {
            let u = k as f32 / side as f32;
            let y = -(hub_r + (eye_r - hub_r) * u) + 0.08 * hub_r * (PI * u).sin();
            outline.push(Vec2::new(length * u, y));
        }
        outline.extend(eye_pts);
        for k in (1..side).rev() {
            let u = k as f32 / side as f32;
            let y = hub_r + (eye_r - hub_r) * u - 0.08 * hub_r * (PI * u).sin();
            outline.push(Vec2::new(length * u, y));
        }
        let bore = self.bore;
        let pin_r = 0.5 * self.pin_diameter * MM;
        let mut hub_hole = keyed_bore(bore.radius, bore.key).outline();
        hub_hole.reverse();
        let holes = vec![hub_hole.clone(), circle_at(Vec2::new(length, 0.0), pin_r, 32)];
        let (material, finish) = self.finish.clone();
        let mut part = Part::new("lever", format!("Lever L={:.0}, {}, pin Ø{:.0}, {material}", length / MM, bore.name(), 2.0 * pin_r / MM));
        let slot = part.material(finish);
        part.add(slot, &plate(&outline, &holes, 0.0, t, 0.6 * MM));
        let profile = dedup(corners_to_profile_closed(&[
            (Vec2::new(bore.radius, t - 0.02 * MM), Corner::Sharp),
            (Vec2::new(hub_r - 0.02 * MM, t - 0.02 * MM), Corner::Sharp),
            (Vec2::new(hub_r - 0.02 * MM, boss), Corner::Chamfer(0.8 * MM)),
            (Vec2::new(bore.radius, boss), Corner::Chamfer(0.6 * MM)),
        ]));
        part.add(slot, &TurnSamples::new(Some(&bore.polar()), None, hub_r).turn(&profile, true, |_| 0.0));
        part.hulls(plate_hulls(&outline, 0.0, t));
        part.hulls(hull::ring(bore.radius, hub_r, 0.0, boss, 8));
        part.symmetry(Symmetry::none());
        part
    }
}

pub fn lever(rng: &mut Rng) -> Part {
    Lever::sample(rng).build(rng)
}
