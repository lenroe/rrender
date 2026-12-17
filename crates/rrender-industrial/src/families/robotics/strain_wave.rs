use std::f32::consts::{PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::{bolt_circle, hardened, tapped};
use crate::detail::Detail;
use crate::families::screws::CapScrew;
use crate::families::transmission::involute::Involute;
use crate::families::transmission::tools::{Polar, clamped_turn, din6885, keyed_bore};
use crate::finish::{self, Grain};
use crate::hole::{Bore, bores, exits};
use crate::mesh::{
    Corner, Shape, cap, circle, circle_at, cuboid, cylinder, gcd, plate, radial, revolve, revolve_closed, rounded, segments_for, sphere,
    tube,
};
use crate::metric::MM;
use crate::{Joint, Part, hull, metric};

pub const STRAIN_WAVE_SIZES: [u32; 8] = [14, 17, 20, 25, 32, 40, 45, 50];
const CS_OD: [f32; 8] = [50.0, 60.0, 70.0, 85.0, 110.0, 135.0, 155.0, 170.0];
const CS_SCREWS: [(u32, f32); 8] = [(6, 3.0), (12, 3.0), (12, 3.0), (12, 4.0), (12, 5.0), (12, 6.0), (12, 8.0), (12, 8.0)];
const FS_SCREWS: [f32; 8] = [3.0, 3.0, 4.0, 4.0, 5.0, 6.0, 8.0, 8.0];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FlexKind {
    Cup { short: bool },
    Hat,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StrainWave {
    pub size: u32,
    pub ratio: u32,
    pub flex: FlexKind,
}

impl StrainWave {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = *rng.choose(&STRAIN_WAVE_SIZES);
        let ratio = *rng.choose(Self::ratios(size));
        let flex = match rng.below(5) {
            0 => FlexKind::Cup { short: true },
            1 | 2 => FlexKind::Hat,
            _ => FlexKind::Cup { short: false },
        };
        Self { size, ratio, flex }
    }

    pub fn new(size: u32, ratio: u32, flex: FlexKind) -> Self {
        assert!(STRAIN_WAVE_SIZES.contains(&size), "strain wave gear size {size}");
        assert!(Self::ratios(size).contains(&ratio), "ratio {ratio} for size {size}");
        Self { size, ratio, flex }
    }

    pub fn ratios(size: u32) -> &'static [u32] {
        match size {
            14 => &[30, 50, 80, 100],
            17 => &[30, 50, 80, 100, 120],
            _ => &[30, 50, 80, 100, 120, 160],
        }
    }

    fn index(&self) -> usize {
        STRAIN_WAVE_SIZES.iter().position(|&s| s == self.size).unwrap_or(2)
    }

    pub fn form(&self) -> &'static str {
        match self.flex {
            FlexKind::Cup { short: false } => "cup",
            FlexKind::Cup { short: true } => "short cup",
            FlexKind::Hat => "silk hat",
        }
    }

    pub fn designation(&self) -> String {
        format!("{}-{} {}", self.size, self.ratio, self.form())
    }

    pub fn pitch_diameter(&self) -> f32 {
        self.size as f32 * 2.54 * MM
    }

    pub fn flexspline_teeth(&self) -> u32 {
        2 * self.ratio
    }

    pub fn circular_spline_teeth(&self) -> u32 {
        2 * self.ratio + 2
    }

    pub fn module(&self) -> f32 {
        self.pitch_diameter() / self.flexspline_teeth() as f32
    }

    pub fn deflection(&self) -> f32 {
        self.module()
    }

    fn tooth(&self, teeth: u32, internal: bool) -> Involute {
        Involute {
            pressure_angle: 30f32.to_radians(),
            addendum: 0.7,
            dedendum: 0.9,
            root_fillet: 0.25,
            tip_round: 0.1,
            backlash: 0.06,
            internal,
            ..Involute::spur(teeth, self.module())
        }
    }

    pub fn outer_diameter(&self) -> f32 {
        CS_OD[self.index()] * MM
    }

    pub fn face_width(&self) -> f32 {
        (0.17 * self.pitch_diameter()).max(5.0 * MM)
    }

    pub fn spline_width(&self) -> f32 {
        self.face_width() + (0.1 * self.pitch_diameter()).max(3.0 * MM)
    }

    pub fn flexspline_length(&self) -> f32 {
        self.pitch_diameter()
            * match self.flex {
                FlexKind::Cup { short: false } => 0.78,
                FlexKind::Cup { short: true } => 0.5,
                FlexKind::Hat => 0.55,
            }
    }

    pub fn flexspline_bore(&self) -> f32 {
        let root = self.tooth(self.flexspline_teeth(), false).inner_radius();
        2.0 * (root - (0.016 * self.pitch_diameter()).max(0.6 * MM))
    }

    pub fn bearing_width(&self) -> f32 {
        0.9 * self.face_width()
    }

    pub fn circular_spline_at(&self) -> Affine3A {
        let y = self.flexspline_length() - 0.5 * self.face_width() - 0.5 * self.spline_width();
        Affine3A::from_translation(Vec3::new(0.0, y, 0.0)) * Affine3A::from_rotation_y(PI / self.circular_spline_teeth() as f32)
    }

    pub fn wave_generator_at(&self) -> Affine3A {
        Affine3A::from_translation(Vec3::new(0.0, self.flexspline_length() - 0.5 * self.face_width() - 0.5 * self.bearing_width(), 0.0))
    }
}

fn spline_steel(rng: &mut Rng) -> (&'static str, Material) {
    if rng.chance(0.6) {
        ("SCM440, ground", finish::machined_steel(rng, Grain::U))
    } else {
        ("SCM440, black oxide", finish::black_oxide(rng))
    }
}

#[derive(Clone, Copy, Debug)]
pub struct CircularSpline {
    pub gear: StrainWave,
    pub alternate: bool,
}

impl CircularSpline {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::of(StrainWave::sample(rng), rng)
    }

    pub fn of(gear: StrainWave, rng: &mut Rng) -> Self {
        Self { gear, alternate: rng.chance(0.4) }
    }

    pub fn width(&self) -> f32 {
        self.gear.spline_width()
    }

    pub fn holes(&self) -> (f32, u32, f32) {
        let (n, d) = CS_SCREWS[self.gear.index()];
        let root = self.gear.tooth(self.gear.circular_spline_teeth(), true).outer_radius();
        (0.5 * (root + 0.5 * self.gear.outer_diameter()) + 0.3 * d * MM, n, d)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let g = self.gear;
        let tooth = g.tooth(g.circular_spline_teeth(), true);
        let ro = 0.5 * g.outer_diameter();
        let b = self.width();
        let (pcd, count, d) = self.holes();
        let m = metric::Metric::of(d);
        let (material, steel) = spline_steel(rng);
        let mut part =
            Part::new("circular_spline", format!("Circular spline {}, z{}, {material}", g.designation(), g.circular_spline_teeth()));
        let slot = part.material(steel);
        let root = tooth.outer_radius();
        let r_mid = root + 0.35 * (pcd - root - 0.5 * m.clearance_hole(metric::Fit::Medium));
        let section = [
            Vec2::new(r_mid, b),
            Vec2::new(tooth.inner_radius() - 0.5 * g.module(), b),
            Vec2::new(tooth.inner_radius() - 0.5 * g.module(), 0.0),
            Vec2::new(r_mid, 0.0),
        ];
        part.add(slot, &clamped_turn(&section, false, Some(&tooth.polar(3)), None, |_| 0.0));
        let n = segments_for(ro);
        let mut holes: Vec<(Vec2, &Bore)> = Vec::new();
        let tap = Bore::drilled(0.5 * m.tap_drill(), b);
        let clear = Bore::drilled(0.5 * m.clearance_hole(metric::Fit::Medium), b);
        for (k, p) in bolt_circle(count, pcd, PI / count as f32).into_iter().enumerate() {
            holes.push((p, if self.alternate && k % 2 == 1 { &clear } else { &tap }));
        }
        let e = 0.4 * MM;
        let (mut rims, surfaces) = bores(b, true, &holes, 20);
        rims.push(circle(r_mid - 0.2 * MM, n));
        part.add(slot, &cap(&circle(ro - e, n), 0.0, b, true, &rims));
        let mut below = exits(&holes, 20);
        below.push(circle(r_mid - 0.2 * MM, n));
        part.add(slot, &cap(&circle(ro - e, n), 0.0, 0.0, false, &below));
        part.add(slot, &surfaces);
        part.add(slot, &revolve(&[Vec2::new(ro - e, 0.0), Vec2::new(ro, e), Vec2::new(ro, b - e), Vec2::new(ro - e, b)], n));
        part.hulls(hull::ring(tooth.outer_radius(), ro, 0.0, b, 12));
        let pattern = if self.alternate { count / 2 } else { count };
        part.symmetry(Symmetry::cyclic(Vec3::Y, gcd(g.circular_spline_teeth(), pattern)));
        part
    }
}

pub fn circular_spline(rng: &mut Rng) -> Part {
    CircularSpline::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug)]
pub struct Flexspline {
    pub gear: StrainWave,
    pub holes: u32,
    pub deflected: bool,
}

impl Flexspline {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::of(StrainWave::sample(rng), false, rng)
    }

    pub fn of(gear: StrainWave, deflected: bool, rng: &mut Rng) -> Self {
        let holes = match gear.flex {
            FlexKind::Hat => *rng.choose(&[12u32, 16, 16, 24]),
            FlexKind::Cup { .. } => *rng.choose(&[6u32, 8, 8, 12]),
        };
        Self { gear, holes, deflected }
    }

    pub fn length(&self) -> f32 {
        self.gear.flexspline_length()
    }

    pub fn bolt_holes(&self) -> (f32, u32, f32) {
        let g = self.gear;
        let d = FS_SCREWS[g.index()];
        match g.flex {
            FlexKind::Hat => {
                let (inner, outer) = self.brim();
                (0.5 * (inner + outer), self.holes, d)
            }
            FlexKind::Cup { .. } => (0.15 * g.pitch_diameter() + 0.6 * d * MM, self.holes, d),
        }
    }

    fn wall(&self) -> f32 {
        (0.009 * self.gear.pitch_diameter()).max(0.35 * MM)
    }

    fn fillet(&self) -> f32 {
        (0.06 * self.gear.pitch_diameter()).max(1.5 * MM)
    }

    pub fn brim(&self) -> (f32, f32) {
        let g = self.gear;
        (0.5 * g.flexspline_bore() + self.wall() + self.fillet() + 1.0 * MM, 0.5 * g.outer_diameter())
    }

    pub fn bore(&self) -> f32 {
        match self.gear.flex {
            FlexKind::Hat => self.gear.flexspline_bore(),
            FlexKind::Cup { .. } => 0.18 * self.gear.pitch_diameter(),
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let g = self.gear;
        let tooth = g.tooth(g.flexspline_teeth(), false);
        let (d, l, f) = (g.pitch_diameter(), self.length(), g.face_width());
        let ri = 0.5 * g.flexspline_bore();
        let root = tooth.inner_radius();
        let wall = self.wall();
        let ro = ri + wall;
        let teeth_from = l - f;
        let (bc, count, screw) = self.bolt_holes();
        let clearance = 0.5 * metric::Metric::of(screw).clearance_hole(metric::Fit::Medium);
        let mut part = Part::new(
            "flexspline",
            format!(
                "Flexspline {}, z{}, SNCM439{}",
                g.designation(),
                g.flexspline_teeth(),
                if self.deflected { ", on wave generator" } else { "" }
            ),
        );
        let slot = part.material(finish::machined_steel(rng, Grain::U));
        let n = segments_for(root).max(96);
        let mut body = Shape::new();
        let polar = tooth.polar(3);
        let c = 0.25 * g.module();
        let band = [
            Vec2::new(ri + 0.5 * wall, teeth_from),
            Vec2::new(root + 2.0 * g.module(), teeth_from),
            Vec2::new(root + 2.0 * g.module(), l - c),
            Vec2::new(root + 2.0 * g.module() - c, l),
            Vec2::new(ri + 0.5 * wall, l),
        ];
        let teeth = clamped_turn(&band, true, None, Some(&polar), |_| 0.0);
        let run = (0.04 * d).max(1.5 * MM);
        let fillet = self.fillet();
        match g.flex {
            FlexKind::Cup { .. } => {
                let (r_boss, t_boss) = (bc + 1.6 * clearance + 0.02 * d, (0.07 * d).max(2.5 * MM));
                let t_d = (0.018 * d).max(0.6 * MM);
                let section = rounded(
                    &[
                        Vec2::new(r_boss - 0.5 * MM, 0.0),
                        Vec2::new(ro, 0.0),
                        Vec2::new(ro, teeth_from - run),
                        Vec2::new(root - 0.05 * MM, teeth_from),
                        Vec2::new(root - 0.05 * MM, l - 0.05 * MM),
                        Vec2::new(ri, l - 0.05 * MM),
                        Vec2::new(ri, t_d),
                        Vec2::new(r_boss + 0.3 * fillet, 0.6 * t_boss),
                        Vec2::new(r_boss - 0.5 * MM, 0.6 * t_boss),
                    ],
                    &[
                        Corner::Sharp,
                        Corner::Fillet(fillet + wall),
                        Corner::Fillet(run),
                        Corner::Fillet(run),
                        Corner::Sharp,
                        Corner::Sharp,
                        Corner::Fillet(fillet),
                        Corner::Fillet(0.5 * fillet),
                        Corner::Sharp,
                    ],
                    true,
                );
                body.append(&revolve_closed(&section, n));
                let mut holes = vec![circle(self.bore() * 0.5, 48)];
                holes.extend(bolt_circle(count, bc, PI / count as f32).into_iter().map(|p| circle_at(p, clearance, 20)));
                part.add(slot, &plate(&circle(r_boss, segments_for(r_boss)), &holes, 0.0, t_boss, 0.3 * MM));
                part.hulls([hull::cylinder(ro, 0.0, t_d), hull::cylinder(r_boss, 0.0, t_boss)]);
                part.hulls(hull::ring(ri, tooth.outer_radius(), t_d, l, 10));
            }
            FlexKind::Hat => {
                let (brim, rf) = self.brim();
                let t_b = (0.06 * d).max(2.0 * MM);
                let section = rounded(
                    &[
                        Vec2::new(ri, 0.0),
                        Vec2::new(brim, 0.0),
                        Vec2::new(brim, t_b),
                        Vec2::new(ro, t_b),
                        Vec2::new(ro, teeth_from - run),
                        Vec2::new(root - 0.05 * MM, teeth_from),
                        Vec2::new(root - 0.05 * MM, l - 0.05 * MM),
                        Vec2::new(ri, l - 0.05 * MM),
                    ],
                    &[
                        Corner::Fillet(0.5 * fillet),
                        Corner::Sharp,
                        Corner::Sharp,
                        Corner::Fillet(fillet),
                        Corner::Fillet(run),
                        Corner::Fillet(run),
                        Corner::Sharp,
                        Corner::Sharp,
                    ],
                    true,
                );
                body.append(&revolve_closed(&section, n));
                let mut holes = vec![circle(ro + 0.8 * fillet, n)];
                holes.extend(bolt_circle(count, bc, PI / count as f32).into_iter().map(|p| circle_at(p, clearance, 20)));
                let edge = (0.3 * MM).min(0.35 * (rf - bc - clearance));
                part.add(slot, &plate(&circle(rf, segments_for(rf)), &holes, 0.0, t_b, edge));
                part.hulls(hull::ring(ri, rf, 0.0, t_b, 12));
                part.hulls(hull::ring(ri, tooth.outer_radius(), t_b, l, 10));
            }
        }
        body.append(&teeth);
        if self.deflected {
            let w = g.deflection();
            let base = match g.flex {
                FlexKind::Hat => 0.06 * d,
                FlexKind::Cup { .. } => 0.02 * d,
            };
            body = body.deform(|p| {
                let r = (p.x * p.x + p.z * p.z).sqrt();
                if r < 1e-6 {
                    return p;
                }
                let s = ((p.y - base) / (l - base)).clamp(0.0, 1.0);
                let theta = (-p.z).atan2(p.x);
                let k = (r + w * s * (2.0 * theta).cos()) / r;
                Vec3::new(p.x * k, p.y, p.z * k)
            });
        }
        part.add(slot, &body);
        let around = gcd(g.flexspline_teeth(), count);
        part.symmetry(Symmetry::cyclic(Vec3::Y, if self.deflected { gcd(around, 2) } else { around }));
        part
    }
}

pub fn flexspline(rng: &mut Rng) -> Part {
    Flexspline::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum WaveHub {
    Oldham { bore: f32 },
    Keyed { bore: f32 },
    Hollow { bore: f32 },
}

#[derive(Clone, Copy, Debug)]
pub struct WaveGenerator {
    pub gear: StrainWave,
    pub hub: WaveHub,
}

impl WaveGenerator {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::of(StrainWave::sample(rng), rng)
    }

    pub fn of(gear: StrainWave, rng: &mut Rng) -> Self {
        let d = gear.pitch_diameter() / MM;
        let shaft = (d * rng.range(&(0.14..0.2))).round().max(5.0);
        let hub = match gear.flex {
            FlexKind::Hat if rng.chance(0.7) => WaveHub::Hollow { bore: (d * 0.42).round() },
            _ if rng.chance(0.65) => WaveHub::Oldham { bore: shaft },
            _ => WaveHub::Keyed { bore: shaft },
        };
        Self { gear, hub }
    }

    pub fn width(&self) -> f32 {
        self.gear.bearing_width()
    }

    pub fn bore(&self) -> f32 {
        match self.hub {
            WaveHub::Oldham { bore } | WaveHub::Keyed { bore } | WaveHub::Hollow { bore } => bore * MM,
        }
    }

    pub fn hub_top(&self) -> f32 {
        let b = self.width();
        match self.hub {
            WaveHub::Oldham { .. } => b + 0.12 * self.gear.pitch_diameter() + 0.3 * self.bore(),
            WaveHub::Keyed { .. } => b + 0.08 * self.gear.pitch_diameter(),
            WaveHub::Hollow { .. } => b + 0.03 * self.gear.pitch_diameter(),
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let g = self.gear;
        let (b, d) = (self.width(), g.pitch_diameter());
        let w = g.deflection();
        let r_out = 0.5 * g.flexspline_bore();
        let section = (0.055 * d).max(2.2 * MM);
        let r_in = r_out - section;
        let race = 0.3 * section;
        let c = 0.12 * race;
        let n = segments_for(r_out).max(96);
        let ellipse = move |sec: &[Vec2]| {
            let sec = sec.to_vec();
            radial(sec.len(), n, true, move |theta, i| Vec2::new(sec[i].x + w * (2.0 * theta).cos(), sec[i].y))
        };
        let rect = |r0: f32, r1: f32, y0: f32, y1: f32, c: f32| {
            rounded(&[Vec2::new(r0, y0), Vec2::new(r1, y0), Vec2::new(r1, y1), Vec2::new(r0, y1)], &[Corner::Chamfer(c); 4], true)
        };
        let name = match self.hub {
            WaveHub::Oldham { bore } => format!("Wave generator {}, Oldham hub Ø{bore:.0}", g.designation()),
            WaveHub::Keyed { bore } => format!("Wave generator {}, keyed Ø{bore:.0}", g.designation()),
            WaveHub::Hollow { bore } => format!("Wave generator {}, hollow Ø{bore:.0}", g.designation()),
        };
        let mut part = Part::new("wave_generator", name);
        let races = part.material(hardened(rng));
        let cage = part.material(if rng.chance(0.5) { finish::brass(rng, Grain::U) } else { Material::plastic(Vec3::splat(0.03), 0.4) });
        let plug_m = part.material(if rng.chance(0.5) { finish::machined_steel(rng, Grain::U) } else { finish::black_oxide(rng) });
        part.add(races, &ellipse(&rect(r_out - race, r_out, 0.0, b, c)));
        part.add(races, &ellipse(&rect(r_in, r_in + race, 0.0, b, c)));
        let r_mid = 0.5 * (r_in + r_out);
        let ball = 0.5 * (section - 2.0 * race) + 0.2 * race;
        let balls = ((TAU * r_mid) / (2.6 * ball)).floor() as u32;
        let ball_shape = sphere(ball, 12);
        for k in 0..balls {
            let a = TAU * (k as f32 + 0.5) / balls as f32;
            let r = r_mid + w * (2.0 * a).cos();
            part.add(races, &ball_shape.clone().transformed(Affine3A::from_translation(Vec3::new(r * a.cos(), 0.5 * b, -r * a.sin()))));
        }
        part.add(cage, &ellipse(&rect(r_mid - 0.6 * ball, r_mid + 0.6 * ball, 0.62 * b, 0.86 * b, 0.1 * ball)));
        let bore = 0.5 * self.bore();
        let hub_r = match self.hub {
            WaveHub::Hollow { .. } => bore,
            _ => (bore + 0.06 * d).min(r_in - 0.08 * d),
        };
        let lip = (0.03 * d).max(1.0 * MM);
        let plug = rounded(
            &[
                Vec2::new(hub_r - 0.2 * MM, -lip),
                Vec2::new(r_in + 0.5 * race, -lip),
                Vec2::new(r_in + 0.5 * race, 0.0),
                Vec2::new(r_in + 0.1 * MM, 0.0),
                Vec2::new(r_in + 0.1 * MM, b),
                Vec2::new(hub_r - 0.2 * MM, b),
            ],
            &[
                Corner::Chamfer(0.3 * lip),
                Corner::Chamfer(0.3 * lip),
                Corner::Sharp,
                Corner::Sharp,
                Corner::Chamfer(0.3 * MM),
                Corner::Sharp,
            ],
            true,
        );
        part.add(plug_m, &ellipse(&plug));
        let key = |bore_mm: f32| {
            let (kw, _, _, t2) = din6885(bore_mm);
            Some((kw * MM, t2 * MM))
        };
        let top = self.hub_top();
        match self.hub {
            WaveHub::Oldham { bore: bd } => {
                let boss_top = b + 0.03 * d;
                let disc = (0.025 * d).max(1.5 * MM);
                part.add(plug_m, &tube(bore + 0.4 * MM, hub_r + 0.04 * d, b - 0.1 * MM, boss_top, 0.3 * MM, segments_for(hub_r)));
                let insert =
                    part.material(if rng.chance(0.5) { Material::plastic(Vec3::splat(0.03), 0.45) } else { finish::bronze(rng, false) });
                let ro = hub_r + 0.03 * d;
                part.add(insert, &tube(bore + 0.4 * MM, ro, boss_top, boss_top + disc, 0.25 * MM, segments_for(ro)));
                let tongue = 0.35 * hub_r;
                part.add(
                    insert,
                    &cuboid(Vec3::new(-0.5 * tongue, boss_top - 0.4 * disc, -ro), Vec3::new(0.5 * tongue, boss_top + 0.2 * disc, ro)),
                );
                part.add(
                    insert,
                    &cuboid(Vec3::new(-ro, boss_top + 0.8 * disc, -0.5 * tongue), Vec3::new(ro, boss_top + 1.5 * disc, 0.5 * tongue)),
                );
                let hub = rounded(
                    &[
                        Vec2::new(bore - 0.2 * MM, boss_top + disc + 0.2 * MM),
                        Vec2::new(hub_r, boss_top + disc + 0.2 * MM),
                        Vec2::new(hub_r, top),
                        Vec2::new(bore - 0.2 * MM, top),
                    ],
                    &[Corner::Sharp, Corner::Chamfer(0.4 * MM), Corner::Chamfer(0.5 * MM), Corner::Sharp],
                    true,
                );
                part.add(plug_m, &clamped_turn(&hub, true, Some(&keyed_bore(bore, key(bd))), None, |_| 0.0));
            }
            WaveHub::Keyed { bore: bd } => {
                let hub = rounded(
                    &[
                        Vec2::new(bore - 0.2 * MM, b - 0.1 * MM),
                        Vec2::new(hub_r, b - 0.1 * MM),
                        Vec2::new(hub_r, top),
                        Vec2::new(bore - 0.2 * MM, top),
                    ],
                    &[Corner::Sharp, Corner::Sharp, Corner::Chamfer(0.5 * MM), Corner::Sharp],
                    true,
                );
                part.add(plug_m, &clamped_turn(&hub, true, Some(&keyed_bore(bore, key(bd))), None, |_| 0.0));
                let inner = [
                    Vec2::new(bore - 0.2 * MM, -lip),
                    Vec2::new(hub_r - 0.1 * MM, -lip),
                    Vec2::new(hub_r - 0.1 * MM, b),
                    Vec2::new(bore - 0.2 * MM, b),
                ];
                part.add(plug_m, &clamped_turn(&inner, true, Some(&keyed_bore(bore, key(bd))), None, |_| 0.0));
            }
            WaveHub::Hollow { .. } => {
                part.add(plug_m, &tube(bore, hub_r + 0.02 * d, -lip, top, 0.3 * MM, segments_for(bore)));
            }
        }
        part.hulls(hull::ring(
            match self.hub {
                WaveHub::Hollow { .. } => bore,
                _ => 0.0,
            }
            .max(0.3 * r_in),
            r_out + w,
            -lip,
            b,
            10,
        ));
        if top > b {
            part.hull(hull::cylinder(hub_r + 0.03 * d, b, top));
        }
        part.symmetry(match self.hub {
            WaveHub::Hollow { .. } => Symmetry::cyclic(Vec3::Y, 2),
            _ => Symmetry::none(),
        });
        part
    }
}

pub fn wave_generator(rng: &mut Rng) -> Part {
    WaveGenerator::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum UnitInput {
    Shaft { diameter: f32 },
    Hollow { bore: f32 },
}

#[derive(Clone, Copy, Debug)]
pub struct StrainWaveUnit {
    pub gear: StrainWave,
    pub input: UnitInput,
    pub height: f32,
    pub black: bool,
    pub output_holes: u32,
}

impl StrainWaveUnit {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::of(StrainWave::sample(rng), rng)
    }

    pub fn of(gear: StrainWave, rng: &mut Rng) -> Self {
        let d = gear.pitch_diameter() / MM;
        let input = match gear.flex {
            FlexKind::Hat => UnitInput::Hollow { bore: (0.4 * d).round() },
            FlexKind::Cup { .. } => UnitInput::Shaft { diameter: (d * rng.range(&(0.16..0.22))).round().max(6.0) },
        };
        let height = gear.pitch_diameter()
            * match gear.flex {
                FlexKind::Cup { short: true } => rng.range(&(0.6..0.72)),
                _ => rng.range(&(0.8..1.0)),
            };
        Self { gear, input, height, black: rng.chance(0.65), output_holes: *rng.choose(&[8u32, 12, 16]) }
    }

    pub fn outer_diameter(&self) -> f32 {
        1.36 * self.gear.outer_diameter()
    }

    pub fn output_diameter(&self) -> f32 {
        0.62 * self.outer_diameter()
    }

    pub fn output_proud(&self) -> f32 {
        (0.06 * self.gear.pitch_diameter()).max(2.0 * MM)
    }

    pub fn mounting_holes(&self) -> (f32, u32, f32) {
        let d = self.screw();
        (0.5 * self.outer_diameter() - 1.2 * d * MM - 1.5 * MM, if self.gear.size >= 32 { 16 } else { 12 }, d)
    }

    pub fn output_pattern(&self) -> (f32, u32, f32) {
        let d = (self.screw() - 1.0).clamp(3.0, 8.0);
        let d = if d >= 7.0 {
            8.0
        } else if d >= 5.5 {
            6.0
        } else if d >= 4.5 {
            5.0
        } else if d >= 3.5 {
            4.0
        } else {
            3.0
        };
        (0.5 * self.output_diameter() - 1.0 * d * MM - 1.5 * MM, self.output_holes, d)
    }

    fn screw(&self) -> f32 {
        match self.gear.size {
            14 | 17 => 3.0,
            20 => 4.0,
            25 => 5.0,
            32 => 6.0,
            40 | 45 => 8.0,
            _ => 10.0,
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let g = self.gear;
        let (r, h, pd) = (0.5 * self.outer_diameter(), self.height, g.pitch_diameter());
        let ro = 0.5 * self.output_diameter();
        let proud = self.output_proud();
        let front = h - proud;
        let gap = (0.012 * pd).max(0.6 * MM);
        let n = segments_for(r);
        let c = 0.6 * MM;
        let name = match self.input {
            UnitInput::Shaft { diameter } => {
                format!("Strain wave gear unit {}-{}, input shaft Ø{diameter:.0}", g.size, g.ratio)
            }
            UnitInput::Hollow { bore } => {
                format!("Strain wave gear unit {}-{}, hollow shaft Ø{bore:.0}", g.size, g.ratio)
            }
        };
        let mut part = Part::new("strain_wave_gear", name);
        let housing_m = if self.black {
            if rng.chance(0.5) { finish::black_oxide(rng) } else { finish::anodized(rng, Some(Vec3::splat(0.03))) }
        } else {
            finish::machined_steel(rng, Grain::U)
        };
        let housing = part.material(housing_m);
        let seal = part.material(finish::black_rubber(rng));
        let (pcd, count, screw) = self.mounting_holes();
        let m = metric::Metric::of(screw);
        let hole = Bore::drilled(0.5 * m.clearance_hole(metric::Fit::Medium), front);
        let holes: Vec<(Vec2, &Bore)> = bolt_circle(count, pcd, PI / count as f32).into_iter().map(|p| (p, &hole)).collect();
        part.add(housing, &revolve(&[Vec2::new(r - c, 0.0), Vec2::new(r, c), Vec2::new(r, front - c), Vec2::new(r - c, front)], n));
        let (rims, surfaces) = bores(front, true, &holes, 20);
        let mut front_holes = rims;
        front_holes.push(circle(ro + gap, n));
        part.add(housing, &cap(&circle(r - c, n), 0.0, front, true, &front_holes));
        part.add(housing, &surfaces);
        let r_cover = (0.5 * g.outer_diameter() - 1.0 * MM).min(pcd - 0.5 * m.clearance_hole(metric::Fit::Medium) - 2.0 * MM);
        let mut rear_holes = exits(&holes, 20);
        rear_holes.push(circle(r_cover, n));
        part.add(housing, &cap(&circle(r - c, n), 0.0, 0.0, false, &rear_holes));
        part.add(
            housing,
            &revolve(&[Vec2::new(ro + gap, front), Vec2::new(ro + gap, front - 2.0 * gap), Vec2::new(ro - 0.5 * MM, front - 2.0 * gap)], n),
        );
        part.add(seal, &tube(ro - 0.3 * MM, ro + gap + 0.05 * MM, front - 2.0 * gap - 0.4 * MM, front - 1.3 * gap, 0.15 * MM, n));
        let cover_t = (0.06 * pd).max(2.5 * MM);
        let (cover_in, input_r) = match self.input {
            UnitInput::Shaft { diameter } => (0.5 * diameter * MM + (0.04 * pd).max(2.0 * MM), 0.5 * diameter * MM),
            UnitInput::Hollow { bore } => (0.5 * bore * MM + (0.02 * pd).max(1.5 * MM), 0.5 * bore * MM),
        };
        let cover_screw = metric::Metric::of(if g.size >= 32 { 4.0 } else { 3.0 });
        let cover_bc = 0.5 * (r_cover + cover_in) + 0.15 * (r_cover - cover_in);
        let cover = rounded(
            &[
                Vec2::new(cover_in, -cover_t),
                Vec2::new(r_cover - 0.5 * MM, -cover_t),
                Vec2::new(r_cover - 0.5 * MM, 0.2 * MM),
                Vec2::new(cover_in, 0.2 * MM),
            ],
            &[Corner::Chamfer(0.4 * MM), Corner::Chamfer(0.6 * MM), Corner::Sharp, Corner::Sharp],
            true,
        );
        part.add(housing, &revolve_closed(&cover, segments_for(r_cover)));
        let head = CapScrew::black(cover_screw, 1.5).shape(Detail::Plain, rng).transformed(Affine3A::from_rotation_x(PI));
        let screws = part.material(finish::black_oxide(rng));
        for p in bolt_circle(6, cover_bc, 0.0) {
            part.add(screws, &head.clone().transformed(Affine3A::from_translation(Vec3::new(p.x, -cover_t + 0.05 * MM, -p.y))));
        }
        part.add(
            seal,
            &tube(input_r + 0.05 * MM, cover_in + 0.1 * MM, -cover_t - 0.3 * MM, -0.4 * cover_t, 0.2 * MM, segments_for(cover_in)),
        );
        part.hulls(hull::ring(cover_in, r, 0.0, front, 12));
        part.hull(hull::cylinder(r_cover, -cover_t, 0.0));
        let out = part.joint("output", Joint::revolute("output", 0, 0, Vec3::Y, Vec3::ZERO, -PI..PI));
        let out_m = part.material_on(out, if rng.chance(0.6) { finish::machined_steel(rng, Grain::U) } else { finish::black_oxide(rng) });
        let (opcd, ocount, od) = self.output_pattern();
        let thread_depth = (1.5 * od * MM).min(0.6 * h);
        let tap = tapped(od, thread_depth);
        let pin = Bore::blind(0.5 * od.clamp(3.0, 6.0) * MM, 1.2 * od * MM, 0.2 * MM);
        let mut out_holes: Vec<(Vec2, &Bore)> = bolt_circle(ocount, opcd, PI / ocount as f32).into_iter().map(|p| (p, &tap)).collect();
        out_holes.push((Vec2::from_angle(0.0) * opcd, &pin));
        let (orims, osurf) = bores(h, true, &out_holes, 16);
        let mut ofaces = orims;
        let center = match self.input {
            UnitInput::Hollow { .. } => input_r + (0.015 * pd).max(1.0 * MM),
            UnitInput::Shaft { .. } => 0.45 * (opcd - 0.5 * od * MM),
        };
        ofaces.push(circle(center, segments_for(center)));
        let oc = 0.4 * MM;
        part.add(out_m, &cap(&circle(ro - oc, n), 0.0, h, true, &ofaces));
        part.add(out_m, &osurf);
        part.add(
            out_m,
            &revolve(
                &[
                    Vec2::new(ro - 0.5 * MM, front - 2.0 * gap),
                    Vec2::new(ro, front - 2.0 * gap + 0.5 * MM),
                    Vec2::new(ro, h - oc),
                    Vec2::new(ro - oc, h),
                ],
                n,
            ),
        );
        let recess = match self.input {
            UnitInput::Hollow { .. } => -h - cover_t - 0.6 * MM,
            UnitInput::Shaft { .. } => -(0.05 * pd).max(2.0 * MM),
        };
        if recess > -h {
            part.add(
                out_m,
                &revolve(&[Vec2::new(center, h), Vec2::new(center, h + recess), Vec2::new(0.0, h + recess)], segments_for(center)),
            );
        }
        part.hull_on(out, hull::cylinder(ro, front, h));
        match self.input {
            UnitInput::Hollow { .. } => {
                part.add(housing, &tube(input_r, center, -cover_t - 0.2 * MM, h - 0.2 * MM, 0.3 * MM, segments_for(center)));
            }
            UnitInput::Shaft { diameter } => {
                let shaft_len = (diameter * MM * rng.range(&(1.6..2.4))).max(8.0 * MM);
                let input = part.joint("input", Joint::revolute("input", 0, 0, Vec3::Y, Vec3::ZERO, -PI..PI));
                let steel = part.material_on(input, finish::ground_steel(rng, Grain::U));
                let (kw, _, t1, _) = din6885(diameter);
                let y0 = -cover_t - shaft_len;
                let profile = rounded(
                    &[Vec2::new(0.0, y0), Vec2::new(input_r, y0), Vec2::new(input_r, -0.5 * cover_t), Vec2::new(0.0, -0.5 * cover_t)],
                    &[Corner::Sharp, Corner::Chamfer(0.06 * input_r + 0.2 * MM), Corner::Sharp, Corner::Sharp],
                    false,
                );
                let keyed = keyed_shaft(input_r, kw * MM, t1 * MM);
                part.add(steel, &clamped_turn(&profile, false, None, Some(&keyed), |_| 0.0));
                part.hull_on(input, hull::cylinder(input_r, y0, -0.5 * cover_t));
                part.add(housing, &cylinder(cover_in - 0.1 * MM, -0.4 * cover_t, 0.0, 0.0, segments_for(cover_in)));
            }
        }
        part
    }
}

pub(crate) fn keyed_shaft(radius: f32, width: f32, depth: f32) -> Polar {
    let n = segments_for(radius).max(48);
    let w = 0.5 * width;
    let edge = (w / radius).asin();
    let floor = radius - depth;
    let mut outline = vec![Vec2::new(floor, 0.0), Vec2::new(floor, w)];
    outline.push(Vec2::new((radius * radius - w * w).sqrt(), w));
    let arc = ((TAU - 2.0 * edge) / TAU * n as f32).ceil() as u32;
    for k in 1..arc {
        outline.push(Vec2::from_angle(edge + (TAU - 2.0 * edge) * k as f32 / arc as f32) * radius);
    }
    outline.extend([Vec2::new((radius * radius - w * w).sqrt(), -w), Vec2::new(floor, -w)]);
    Polar::from_outline(&outline)
}

pub fn strain_wave_gear(rng: &mut Rng) -> Part {
    StrainWaveUnit::sample(rng).build(rng)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_teeth_differ_by_two_and_mesh_at_the_major_axis() {
        let mut rng = Rng::new(3);
        for _ in 0..20 {
            let g = StrainWave::sample(&mut rng);
            assert_eq!(g.circular_spline_teeth() - g.flexspline_teeth(), 2);
            assert_eq!(g.ratio, g.flexspline_teeth() / 2);
            let cs = g.tooth(g.circular_spline_teeth(), true).pitch_radius();
            let fs = g.tooth(g.flexspline_teeth(), false).pitch_radius();
            assert!((fs + g.deflection() - cs).abs() < 1e-6, "{}", g.designation());
            let fs_tip = g.tooth(g.flexspline_teeth(), false).outer_radius();
            let cs_tip = g.tooth(g.circular_spline_teeth(), true).inner_radius();
            assert!(fs_tip - g.deflection() < cs_tip, "{}", g.designation());
            assert!(g.flexspline_bore() < 2.0 * fs_tip);
        }
    }

    #[test]
    fn the_parts_of_a_set_stack_in_the_flexsplines_frame() {
        let mut rng = Rng::new(9);
        for _ in 0..10 {
            let g = StrainWave::sample(&mut rng);
            let fs = Flexspline::of(g, true, &mut rng);
            let cs = CircularSpline::of(g, &mut rng);
            let cs_at = g.circular_spline_at().translation.y;
            assert!(cs_at < fs.length() - g.face_width() && cs_at + cs.width() > fs.length(), "{}", g.designation());
            let wg = g.wave_generator_at().translation.y;
            assert!(wg >= fs.length() - g.face_width() && wg + g.bearing_width() <= fs.length(), "{}", g.designation());
        }
    }
}
