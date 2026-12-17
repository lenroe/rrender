use glam::{Affine3A, Mat3, Vec2, Vec3};
use rrender_model::Rng;

use super::{plate_counterbore, tap_depth};
use crate::Part;
use crate::assemblies::fasteners::{self, Fasteners, length_in, screw_at};
use crate::assembly::{Assembly, Dressing};
use crate::cabling::kinds::WIRE_COLORS;
use crate::cabling::path::rounded;
use crate::cabling::{Cable, End, Lay, Via, dress, layout};
use crate::families::electrical::CableCarrier;
use crate::families::housings::{BasePlate, Machining};
use crate::families::motion::{CableChainBracket, CarriagePlate};
use crate::metric::{MM, Metric};

pub(super) struct Carrier {
    spec: CableCarrier,
    bracket: CableChainBracket,
    frame: Affine3A,
    arm: BasePlate,
    arm_at: Affine3A,
    arm_screws: (Vec<Vec3>, &'static Metric, f32),
    top: f32,
    over: Vec3,
    onto: Vec3,
}

impl Carrier {
    pub(super) fn plan(
        rng: &mut Rng,
        plate: &mut CarriagePlate,
        (top, z_plate): (f32, f32),
        side: f32,
        (z_fixed, stroke): (f32, f32),
    ) -> Option<Self> {
        let mut spec = CableCarrier::sample(rng);
        spec.u_bend = true;
        let apart = |spec: &CableCarrier| {
            let probe = CableCarrier { lead: 1, links: spec.in_u as usize + 2, ..*spec };
            -probe.pins()[1 + spec.in_u as usize].y
        };
        let fits: Vec<(usize, u32)> = (0..3)
            .flat_map(|size| (8..=11u32).map(move |in_u| (size, in_u)))
            .filter(|&(size, in_u)| (6.0 * MM..35.0 * MM).contains(&(apart(&CableCarrier { size, in_u, ..spec }) - top)))
            .collect();
        if fits.is_empty() {
            return None;
        }
        (spec.size, spec.in_u) = *rng.choose(&fits);
        spec.inner_width = spec.inner_height() * rng.range(&(1.6..3.0));
        let sep = apart(&spec);
        let mut bracket = CableChainBracket::for_carrier(&spec, rng);
        bracket.under = true;
        let (fmin, fmax, drop, _) = bracket.footprint();
        let p = spec.pitch();
        let sign = side.signum();
        let x_c = side + sign * (35.0 * MM + 0.5 * spec.width());
        let z_arm = z_plate + rng.range(&(-0.15..0.15)) * plate.length;
        let z_m = z_arm - 0.5 * (fmin.x + fmax.x);
        let dz = z_fixed - z_m;
        let mut lead = (((0.5 * stroke * rng.range(&(0.5..0.9)) + dz.max(0.0)) / p).ceil() as i32 + 2).max(2);
        let mut back = lead - (dz / p).round() as i32;
        if back < 2 {
            lead += 2 - back;
            back = 2;
        }
        spec.lead = lead as usize;
        spec.links = (lead + back) as usize + spec.in_u as usize;
        let frame = Affine3A::from_mat3_translation(Mat3::from_cols(Vec3::Z, Vec3::Y, Vec3::NEG_X), Vec3::new(x_c, drop + sep, z_m));
        let (x_in, x_out) = (sign * (0.5 * plate.width - 25.0 * MM), x_c + sign * (fmax.y + 6.0 * MM));
        let (width, depth, t) = ((x_out - x_in).abs(), fmax.x - fmin.x + 10.0 * MM, sep - top);
        let cx = 0.5 * (x_in + x_out);
        let x_screw = x_in + sign * 12.0 * MM;
        let size = Metric::of(if !plate.tapped.is_empty() {
            plate.tapped_screw / MM
        } else if t < 9.0 * MM {
            4.0
        } else {
            5.0
        });
        let mut arm = BasePlate::new(width, depth, t, size, rng);
        arm.top.clear();
        let ct = plate_counterbore(size, t);
        let mut seats = Vec::new();
        for off in [-0.25 * depth, 0.25 * depth] {
            arm.top.push(Machining::Counterbored { at: Vec2::new(x_screw - cx, off), size });
            plate.tapped.push(Vec2::new(x_screw, z_arm + off - z_plate));
            seats.push(Vec3::new(x_screw, top + t - ct, z_arm + off));
        }
        plate.tapped_screw = size.d * MM;
        plate.grid = None;
        let (holes, bracket_screw) = bracket.screws();
        for h in holes {
            let w = frame.transform_point3(h);
            let depth = (0.8 * t).min(2.0 * bracket_screw.d * MM);
            arm.top.push(Machining::Tapped { at: Vec2::new(w.x - cx, w.z - z_arm), size: bracket_screw, depth });
        }
        let length = length_in(size, t - ct, tap_depth(size, plate.thickness));
        let over = Vec3::new(x_in + sign * 6.0 * MM, sep + 3.0 * MM, z_m + fmin.x);
        let onto = Vec3::new(
            sign * (0.5 * plate.width - rng.range(&(30.0..60.0)) * MM),
            top,
            (z_m + fmin.x - rng.range(&(15.0..45.0)) * MM).clamp(z_plate - 0.4 * plate.length, z_plate + 0.4 * plate.length),
        );
        Some(Self {
            spec,
            bracket,
            frame,
            arm,
            arm_at: Affine3A::from_translation(Vec3::new(cx, top, z_arm)),
            arm_screws: (seats, size, length),
            top,
            over,
            onto,
        })
    }

    pub(super) fn place(self, a: &mut Assembly, rng: &mut Rng, f: &Fasteners, base: usize, slide: usize, plate: usize) {
        let arm_k = a.part(self.arm.build(rng));
        let arm = a.place_on(slide, arm_k, self.arm_at, &[plate]);
        let (seats, size, length) = &self.arm_screws;
        let screw = f.cap_screw(a, rng, size, *length);
        for s in seats {
            fasteners::place(a, slide, screw, screw_at(*s, Vec3::NEG_Y), &[arm]);
        }
        let bracket_k = a.part(self.bracket.build(rng));
        let moving = a.place_on(slide, bracket_k, self.frame, &[arm]);
        let (holes, bracket_screw) = self.bracket.screws();
        let (_, _, _, ft) = self.bracket.footprint();
        let screw = f.cap_screw(
            a,
            rng,
            bracket_screw,
            length_in(bracket_screw, ft, (2.0 * bracket_screw.d * MM).min(self.arm.thickness - 1.0 * MM)),
        );
        for h in holes {
            fasteners::place(a, slide, screw, screw_at(self.frame.transform_point3(h + Vec3::Y * ft), Vec3::NEG_Y), &[moving]);
        }
        let pins = self.spec.pins();
        let last = pins[pins.len() - 1];
        let fixed = a.place(bracket_k, self.frame * Affine3A::from_translation(last.extend(0.0)), &[base]);
        let mut chain = self.spec.build(rng);
        chain.make_rigid();
        let chain_k = a.part(chain);
        let chain = a.place(chain_k, self.frame, &[moving, fixed]);
        self.cables(a, chain, &pins, rng);
    }

    fn cables(&self, a: &mut Assembly, chain: usize, pins: &[Vec2], rng: &mut Rng) {
        let s = &self.spec;
        let h = s.inner_height();
        let table = Lay::sample(Vec3::NEG_Y, rng).with_floor(0.0);
        let on_plate = Lay { floor: Some(self.top), ..table };
        let mut cables = Vec::new();
        let mut width = 0.0;
        for _ in 0..rng.count(&(2..5)) {
            let c = Cable::drag_chain(rng);
            let d = c.diameter.min(h - 1.5 * MM).max(3.5 * MM);
            if width + d + 0.5 * MM > s.inner_width - 1.0 * MM {
                break;
            }
            width += d + 0.5 * MM;
            cables.push(Cable { diameter: d, min_bend: (7.5 * d).min(0.6 * s.bend_radius()), ..c });
        }
        let (_, fmax, _, _) = self.bracket.footprint();
        let past = fmax.x - 10.0 * MM;
        let line = rounded(&pins.iter().map(|q| q.extend(0.0)).collect::<Vec<_>>(), 0.5 * s.pitch());
        let last = pins[pins.len() - 1];
        let mut z = -0.5 * width;
        for (k, cable) in cables.iter().enumerate() {
            let r = 0.5 * cable.diameter;
            let (low, across) = (-(0.5 * h - r - 0.2 * MM), z + r);
            z += cable.diameter + 0.5 * MM;
            let mut inside = vec![Vec3::new(past, low, across)];
            inside.extend(line.iter().map(|q| *q + Vec3::new(0.0, low, across)));
            inside.push(Vec3::new(last.x + past, last.y + low, across));
            let inside: Vec<Vec3> = inside.iter().map(|q| self.frame.transform_point3(*q)).collect();
            let n = inside.len();
            let tail = layout::hang(End::new(inside[n - 1], inside[n - 1] - inside[n - 2]), rng.range(&(0.12..0.3)), cable, &table, rng);
            let onto = self.onto + Vec3::new(rng.range(&(-6.0..6.0)) * MM, r, k as f32 * 1.4 * cable.diameter);
            let toward = (inside[0] - onto).with_y(0.0).normalize_or(Vec3::Z);
            let over = Via::at(self.over + Vec3::new(0.0, r, k as f32 * 1.4 * cable.diameter)).room(Vec3::new(4.0, 2.0, 8.0) * MM);
            let mut path =
                layout::route(End::new(inside[0], inside[0] - inside[1]), &[over], End::new(onto, toward), cable, &on_plate, rng);
            path.reverse();
            path.pop();
            path.extend_from_slice(&inside);
            path.extend_from_slice(&tail[1..]);
            let mut part = Part::new("dressing", cable.name.clone());
            cable.add(&mut part, &path, Vec3::Y, rng);
            let cores: Vec<Cable> =
                (0..rng.count(&(3..6)) as usize).map(|c| Cable::wire(0.5, WIRE_COLORS[(c + k) % WIRE_COLORS.len()].1)).collect();
            dress::stripped_end(&mut part, cable, End::new(onto, toward), &cores, &on_plate, rng);
            a.dress(Dressing::new(part, &[chain]));
        }
    }
}
