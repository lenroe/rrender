use std::f32::consts::{FRAC_PI_2, PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;

use crate::assemblies::fasteners::{self, Fasteners, length_in, screw_at};
use crate::assembly::{Assembly, AssemblyKind, Dressing};
use crate::cabling::{Cable, CableExit, End, Lay, Via, layout};
use crate::detail::Detail;
use crate::families::bearings::{BallScrewSupport, DeepGroove, GuideCarriage, GuideRail};
use crate::families::electrical::{ServoMotor, Stepper};
use crate::families::housings::{BasePlate, Machining};
use crate::families::motion::{AxisEndPlate, CarriagePlate, Finish, MotorBracket, MotorFlange, NutHousing};
use crate::families::screws::Coating;
use crate::families::transmission::{BallNut, BallScrew, BellowsCoupling, Journal, LeadScrew, LeadScrewNut, NutStyle};
use crate::hull;
use crate::mesh::LAY_FLAT;
use crate::metric::{MM, Metric, at_most, half_mm};

use crate::{Joint, Part};

mod belt;
mod carrier;
mod rotary;
mod stacked;
mod switches;

use belt::belt_axis;
use carrier::Carrier;
use rotary::rotary_indexing_table;
use stacked::{lifting_unit, xy_table};
use switches::Switches;

pub const KINDS: &[AssemblyKind] = &[
    AssemblyKind {
        name: "ball_screw_axis",
        description: "Ball screw linear axis: machined base, profile rails and carriages, ball screw in fixed and floating supports, motor on a bracket with a bellows coupling",
        generate: ball_screw_axis,
    },
    AssemblyKind {
        name: "lead_screw_stage",
        description: "Compact lead screw stage: base plate, miniature rails, end plates with the motor (NEMA 11–23) and the screw's bearing, flanged nut",
        generate: lead_screw_stage,
    },
    AssemblyKind {
        name: "belt_axis",
        description: "Belt-driven linear axis: aluminium profile, rail on T-nuts, timing belt over pulleys in machined end blocks, planetary gearbox and servo, belt clamps under the carriage plate",
        generate: belt_axis,
    },
    AssemblyKind {
        name: "xy_table",

        description: "XY cross table: a ball or lead screw stage across another's carriage plate, both slides on held joints",
        generate: xy_table,
    },
    AssemblyKind {
        name: "lifting_unit",
        description: "Lifting (Z) unit: a screw stage standing upright on a gusseted angle plate, the motor on top, the slide held",
        generate: lifting_unit,
    },
    AssemblyKind {
        name: "rotary_indexing_table",
        description: "Rotary indexing table: housing with a worm and servo, crossed roller bearing, worm wheel and turntable on the turning ring",
        generate: rotary_indexing_table,
    },
];

fn x_to_z() -> Affine3A {
    Affine3A::from_rotation_y(-FRAC_PI_2)
}

fn fastener_kit(rng: &mut Rng) -> Fasteners {
    let kit = Fasteners::sample(rng, &[(Coating::BlackOxide, 3.0), (Coating::Zinc, 1.0), (Coating::Stainless, 1.0)], Detail::Plain);
    let torx = rng.chance(0.15);
    Fasteners { torx, knurled: rng.chance(if torx { 0.3 } else { 0.65 }), ..kit }
}

fn tap_depth(size: &Metric, thickness: f32) -> f32 {
    (1.6 * size.d * MM).min(thickness - 4.0 * MM)
}

enum Motor {
    Stepper(Stepper),
    Servo(ServoMotor),
}

impl Motor {
    fn flange(&self) -> MotorFlange {
        match self {
            Motor::Stepper(s) => MotorFlange { tapped: true, ..MotorFlange::of_stepper(s) },
            Motor::Servo(s) => MotorFlange::of_servo(s),
        }
    }

    fn build(&self, rng: &mut Rng) -> Part {
        match self {
            Motor::Stepper(s) => s.build(rng),
            Motor::Servo(s) => s.build(rng),
        }
    }

    fn name(&self) -> String {
        match self {
            Motor::Stepper(s) => format!("NEMA {}", s.frame.size),
            Motor::Servo(s) => format!("servo {}", s.flange),
        }
    }

    fn build_length(&self) -> f32 {
        match self {
            Motor::Stepper(s) => s.length,
            Motor::Servo(s) => s.length,
        }
    }

    fn flange_back(&self) -> f32 {
        match self {
            Motor::Stepper(_) => 0.0,
            Motor::Servo(s) => (0.12 * s.flange as f32 * MM).clamp(6.0 * MM, 14.0 * MM),
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn motor_screws(
    a: &mut Assembly,
    rng: &mut Rng,
    f: &Fasteners,
    motor: &Motor,
    flange: &MotorFlange,
    far: f32,
    depth: f32,
    to_world: Affine3A,
    after: &[usize],
) {
    let size = flange.metric();
    for h in flange.holes {
        let (seat, dir, length) = if flange.tapped {
            (h + Vec3::X * far, Vec3::NEG_X, length_in(size, far, (1.5 * size.d * MM).max(4.0 * MM)))
        } else {
            let back = motor.flange_back();
            (h - Vec3::X * back, Vec3::X, length_in(size, back, depth))
        };
        let screw = f.cap_screw(a, rng, size, length);
        fasteners::place(a, 0, screw, screw_at(to_world.transform_point3(seat), to_world.transform_vector3(dir)), after);
    }
}

#[derive(Clone, Debug, Default)]
struct StageOptions {
    plate_min: Vec2,
    plate_holes: Vec<Vec2>,
    plate_screw: f32,
    mount_top: bool,
    mount_below: bool,
    max_stroke: f32,
    compact: bool,
    upright: bool,
}

struct Stage {
    a: Assembly,
    slide: usize,
    plate: usize,
    top: Vec3,
    base: Vec2,
    base_z: f32,
    mount: Vec<Vec3>,
    mount_screw: &'static Metric,
    base_t: f32,
    plate_t: f32,
}

fn ball_screw_axis(rng: &mut Rng) -> Assembly {
    screw_stage(rng, false, &StageOptions::default()).a
}

fn lead_screw_stage(rng: &mut Rng) -> Assembly {
    screw_stage(rng, true, &StageOptions::default()).a
}

enum Drive {
    Ball(BallScrew, BallNut),
    Lead(LeadScrew, LeadScrewNut),
}

impl Drive {
    fn lead(&self) -> f32 {
        match self {
            Drive::Ball(s, _) => s.lead * MM,
            Drive::Lead(s, _) => s.lead().abs(),
        }
    }

    fn nut(&self) -> (f32, f32, f32, f32) {
        match self {
            Drive::Ball(_, n) => {
                let (r, t) = n.flange();
                let body = n.body_radius();
                let below = if n.flats > 0 { body + 0.55 * (r - body) } else { r };
                (r, t, n.length * MM, below)
            }
            Drive::Lead(_, n) => {
                let (r, t) = n.flange().unwrap_or((0.5 * n.body * MM, 0.0));
                (r, t, n.length * MM, r)
            }
        }
    }

    fn nut_pose(&self, at: f32) -> Affine3A {
        match self {
            Drive::Ball(s, n) => s.nut_pose(n, at),
            Drive::Lead(s, _) => s.nut_pose(at),
        }
    }

    fn set_length(&mut self, length: f32, ends: (Journal, Journal)) {
        match self {
            Drive::Ball(s, _) => {
                s.length = length / MM;
                s.ends = ends;
            }
            Drive::Lead(s, _) => {
                s.length = length / MM;
                s.ends = Some(ends);
            }
        }
    }

    fn build_screw(&self, rng: &mut Rng) -> Part {
        match self {
            Drive::Ball(s, _) => s.build(rng),
            Drive::Lead(s, _) => s.build(rng),
        }
    }

    fn build_nut(&self, rng: &mut Rng) -> Part {
        match self {
            Drive::Ball(_, n) => n.build(rng),
            Drive::Lead(_, n) => n.build(rng),
        }
    }

    fn name(&self) -> String {
        match self {
            Drive::Ball(s, _) => format!("ball screw {}×{}", s.diameter, s.lead),
            Drive::Lead(s, _) => {
                if s.starts > 1 {
                    format!("Tr{}×{}(P{})", s.diameter, s.pitch * s.starts as f32, s.pitch)
                } else {
                    format!("Tr{}×{}", s.diameter, s.pitch)
                }
            }
        }
    }
}

enum Ends {
    Blocks { fixed: BallScrewSupport, floating: BallScrewSupport, bracket: MotorBracket },
    Plates { motor: Box<AxisEndPlate>, far: Box<AxisEndPlate>, bearing: DeepGroove },
}

fn sample_drive(lead: bool, options: &StageOptions, rng: &mut Rng) -> (Drive, f32, u32, bool, Motor) {
    if lead {
        let (d, p, starts) = *rng.choose(&[(8.0, 2.0, 4), (8.0, 2.0, 1), (10.0, 2.0, 1), (12.0, 3.0, 1), (14.0, 4.0, 1), (16.0, 4.0, 1)]);
        let mut screw = LeadScrew::new(d, p, starts, 100.0, rng);
        screw.left = false;
        let mut nut = LeadScrewNut::for_screw(&screw, rng);
        nut.style = NutStyle::Flanged;
        let journal = match d as u32 {
            8 => 5.0,
            10 => 6.0,
            12 => 8.0,
            _ => 10.0,
        };
        let (rail, mini) =
            if d < 12.0 { (*rng.choose(&[9, 12, 12, 15]), true) } else { *rng.choose(&[(12, true), (15, true), (15, false)]) };
        let nema = *rng.choose(match d as u32 {
            8 => &[11, 14, 17][..],
            10 | 12 => &[14, 17, 17][..],
            _ => &[17, 23][..],
        });
        (Drive::Lead(screw, nut), journal, rail, mini, Motor::Stepper(Stepper::nema(nema, rng)))
    } else {
        let sizes: &[(f32, f32)] = if options.compact {
            &[(16.0, 5.0), (16.0, 10.0)]
        } else {
            &[(16.0, 5.0), (16.0, 10.0), (20.0, 5.0), (20.0, 20.0), (25.0, 5.0), (25.0, 10.0), (32.0, 5.0), (32.0, 10.0)]
        };
        let (d, l) = *rng.choose(sizes);
        let screw = BallScrew::sized(d, l, 100.0, rng).expect("an ISO 3408 size");
        let mut nut = BallNut::for_screw(&screw, rng);
        nut.flats = nut.flats.max(1);
        let journal = match d as u32 {
            16 => 10.0,
            20 => *rng.choose(&[12.0, 15.0]),
            25 => 15.0,
            _ => 20.0,
        };
        let rail = *rng.choose(match d as u32 {
            16 => &[15, 20][..],
            20 => &[20, 25][..],
            25 => &[25, 30][..],
            _ => &[30][..],
        });
        let motor = if rng.chance(0.3) {
            Motor::Servo(ServoMotor::flange(
                *rng.choose(if d < 20.0 {
                    &[40][..]
                } else if d < 30.0 {
                    &[40, 60][..]
                } else {
                    &[60, 80][..]
                }),
                rng,
            ))
        } else {
            Motor::Stepper(Stepper::nema(
                *rng.choose(if d < 20.0 {
                    &[17][..]
                } else if d < 30.0 {
                    &[17, 23][..]
                } else {
                    &[23, 34][..]
                }),
                rng,
            ))
        };
        (Drive::Ball(screw, nut), journal, rail, false, motor)
    }
}

fn sample_ends(lead: bool, journal: f32, flange: &MotorFlange, motor: &Motor, coupling: &BellowsCoupling, rng: &mut Rng) -> Ends {
    if lead {
        let bearing = DeepGroove::with_bore(journal, rng).expect("a bearing for the journal");
        let plate = |rng: &mut Rng| AxisEndPlate {
            width: 0.0,
            height: 0.0,
            thickness: half_mm(rng.range(&(8.0..14.0)) * MM),
            axis_height: 0.0,
            bore: 0.0,
            seat: None,
            motor: None,
            mount: Vec::new(),
            mount_screw: 4.0 * MM,
            cover_holes: false,
            bottom: Vec::new(),
            bottom_screw: if flange.square > 40.0 * MM { 5.0 } else { 4.0 } * MM,
            finish: Finish::aluminium(rng),
        };
        let (mut motor_plate, mut far) = (plate(rng), plate(rng));
        far.finish = motor_plate.finish;
        far.thickness = half_mm((bearing.size.width * MM + 4.0 * MM).max(far.thickness));
        motor_plate.motor = Some(flange.clone());
        motor_plate.bore = half_mm((coupling.outer_diameter() + 3.0 * MM).max(flange.pilot + 0.1 * MM));
        far.seat = Some((bearing.size.outer * MM, bearing.size.width * MM));
        far.bore = half_mm(0.6 * bearing.size.outer * MM);
        Ends::Plates { motor: Box::new(motor_plate), far: Box::new(far), bearing }
    } else {
        let fixed = BallScrewSupport::for_shaft(journal, true).expect("a BK size");
        let floating = BallScrewSupport::for_shaft(journal, false).expect("a BF size");
        let mut bracket = MotorBracket::for_flange(flange.clone(), rng);
        for _ in 0..12 {
            if !(matches!(motor, Motor::Servo(_)) && bracket.sheet) && !(bracket.sheet && flange.square > 60.0 * MM) {
                break;
            }
            bracket = MotorBracket::for_flange(flange.clone(), rng);
        }
        bracket.sheet = bracket.sheet && matches!(motor, Motor::Stepper(_));
        Ends::Blocks { fixed, floating, bracket }
    }
}

fn screw_stage(rng: &mut Rng, lead: bool, options: &StageOptions) -> Stage {
    let f = fastener_kit(rng);
    let (mut drive, journal, rail_size, miniature, motor) = sample_drive(lead, options, rng);
    let flange = motor.flange();
    let stroke = (rng.range(&(if lead { 40.0..200.0 } else { 100.0..450.0 })) / 10.0).round() * 10.0 * MM;
    let stroke = if options.max_stroke > 0.0 { stroke.min(options.max_stroke) } else { stroke };

    let mut rail = GuideRail::new(rail_size, miniature, 400.0, rng).expect("a rail size");
    let mut carriage = GuideCarriage::for_rail(&rail, rng).expect("a carriage for the rail");
    carriage.flanged = false;
    if lead {
        carriage.long = false;
    }
    let (rail_w, rail_h) = rail.section();
    let (nut_r, nut_t, nut_l, nut_below) = drive.nut();
    let mut housing = match &drive {
        Drive::Ball(_, n) => NutHousing::for_ball_nut(n, 0.0, rng),
        Drive::Lead(_, n) => NutHousing::for_lead_nut(n, 0.0, rng),
    };
    let coupling = BellowsCoupling::with_bores(flange.shaft / MM, journal, rng).expect("a bellows coupling for the shafts");
    let base_t = half_mm(rng.range(&(if lead { 10.0..16.0 } else { 15.0..25.0 })) * MM);

    let clear = (housing.bottom.max(nut_below) + 3.0 * MM).max(0.5 * coupling.outer_diameter() + 2.0 * MM);
    let mut ends = sample_ends(lead, journal, &flange, &motor, &coupling, rng);
    let axis_height = match &mut ends {
        Ends::Blocks { fixed, bracket, .. } => {
            let foot = if bracket.foot > 0.0 { bracket.foot_thickness } else { 0.0 };
            let axis = fixed.center_height().max(bracket.min_axis_height()).max(clear + foot);
            let axis = if axis - fixed.center_height() < 4.0 * MM && axis > fixed.center_height() {
                fixed.center_height() + 4.0 * MM
            } else {
                axis
            };
            bracket.set_axis_height(axis);
            bracket.axis_height()
        }
        Ends::Plates { .. } => half_mm(clear.max(0.5 * flange.square + 2.0 * MM) + rng.range(&(0.0..4.0)) * MM),
    };
    let support_riser = match &ends {
        Ends::Blocks { fixed, .. } => axis_height - fixed.center_height(),
        Ends::Plates { .. } => 0.0,
    };
    let screw_y = base_t + axis_height;
    let min_top = housing.top();
    let riser = {
        let r = screw_y + min_top - base_t - carriage.height();
        if r <= 0.0 { 0.0 } else { half_mm(r.max(5.0 * MM)) }
    };
    let plate_y = base_t + riser + carriage.height();
    housing.top = plate_y - screw_y;

    let x_rail = half_mm(
        (0.5 * housing.width + 0.5 * carriage.width() + 3.0 * MM).max(nut_r + 0.5 * carriage.width() + 2.0 * MM)
            + rng.range(&(0.0..25.0)) * MM,
    );
    let rails_x = [-x_rail, x_rail];
    let zs: Vec<f32> = if !lead && !options.compact && rng.chance(0.6) {
        let s = half_mm(carriage.length() * rng.range(&(1.1..1.6)));
        vec![-0.5 * s, 0.5 * s]
    } else {
        vec![0.0]
    };
    let mut plate = CarriagePlate::for_carriages(&carriage, &rails_x, &zs, rng);
    plate.width = plate.width.max(options.plate_min.x);
    plate.length = plate.length.max(options.plate_min.y).max(housing.length + 6.0 * MM);
    plate.dowels &= options.plate_holes.is_empty();
    plate.tapped = options.plate_holes.clone();
    plate.tapped_screw = options.plate_screw;
    if !options.plate_holes.is_empty() {
        plate.grid = None;
    }
    let z_front = 0.5 * housing.length;
    let (tops, _) = housing.top_screws();
    plate.nut = tops.iter().map(|p| Vec2::new(p.x, p.z + z_front)).collect();
    plate.nut_screw = housing.top_screw;
    let switches =
        if !lead && !options.compact && rng.chance(0.65) { Switches::plan(rng, &mut plate, plate_y, base_t, stroke) } else { None };

    let cl = 0.5 * carriage.length();
    let lo = [-0.5 * plate.length, z_front - housing.length, z_front + nut_t - nut_l, zs[0] - cl].into_iter().fold(f32::MAX, f32::min);
    let hi = [0.5 * plate.length, z_front + nut_t, zs[zs.len() - 1] + cl].into_iter().fold(f32::MIN, f32::max);
    let gap = 4.0 * MM;
    let (ins, lc) = (coupling.insertion(), coupling.length());
    let z_far_face = 0.5 * stroke + hi + gap;
    let (z_near_face, near_len, far_len, thread_end, z_thread_start, z_coupling, z_motor) = match &ends {
        Ends::Blocks { fixed, floating, bracket } => {
            let cover = 0.12 * fixed.length();
            let near_face = -0.5 * stroke + lo - gap;
            let lock = 0.25 * fixed.length() + (0.45 * fixed.shaft * MM).max(6.0 * MM);
            let zc = near_face - fixed.length() - cover - lock - 2.0 * MM - lc;
            let zm = (zc + ins - flange.shaft_length).min(zc - bracket.thickness - 1.0 * MM);
            (near_face, fixed.length() + cover, floating.length(), near_face + 1.0 * MM, z_far_face - 1.0 * MM, zc, zm)
        }
        Ends::Plates { motor: mp, far, .. } => {
            let thread_end = -0.5 * stroke + lo - gap;
            let zc = thread_end - 2.0 * MM - lc;
            let zm = (zc + ins - flange.shaft_length).min(zc - 1.0 * MM - mp.thickness);
            (zm + mp.thickness, 0.0, far.thickness, thread_end, z_far_face - 2.0 * MM, zc, zm)
        }
    };
    let thread = z_thread_start - thread_end;

    let drive_journal = Journal { diameter: journal, length: (thread_end - (z_coupling + lc - ins + 1.0 * MM)) / MM, keyed: false };
    let far_journal = match &ends {
        Ends::Blocks { .. } => Journal { diameter: journal, length: (z_far_face + far_len + 2.0 * MM - z_thread_start) / MM, keyed: false },
        Ends::Plates { bearing, .. } => {
            Journal { diameter: journal, length: (z_far_face + bearing.size.width * MM + 1.0 * MM - z_thread_start) / MM, keyed: false }
        }
    };
    drive.set_length(thread, (far_journal, drive_journal));
    let drive_at = Affine3A::from_translation(Vec3::new(0.0, screw_y, z_thread_start)) * LAY_FLAT;

    let along = |z: f32| z_thread_start - z;
    let flange_face = z_front + nut_t;
    let turn = |shift: f32| {
        let p = drive.nut_pose(along(flange_face + shift));
        let x = p.matrix3.x_axis;
        (-x.z).atan2(x.x)
    };
    let lead_m = drive.lead();
    let t0 = turn(0.0).rem_euclid(TAU);
    let shift = [t0 / TAU * lead_m, (1.0 - t0 / TAU) * lead_m, -t0 / TAU * lead_m]
        .into_iter()
        .min_by(|a, b| turn(*a).sin().abs().total_cmp(&turn(*b).sin().abs()).then((turn(*b).cos()).total_cmp(&turn(*a).cos())))
        .unwrap_or(0.0)
        .clamp(-0.4 * stroke, 0.4 * stroke);
    let carried = !lead && !options.compact && stroke >= 0.25 && rng.chance(0.6);
    let shift = if carried { shift + lead_m * (rng.range(&(-0.35..0.35)) * stroke / lead_m).round() } else { shift };
    let nut_at = drive_at * drive.nut_pose(along(flange_face + shift));

    let rail_z0 = -0.5 * stroke + zs[0] - cl - rng.range(&(3.0..15.0)) * MM;
    let rail_z1 = 0.5 * stroke + zs[zs.len() - 1] + cl + rng.range(&(3.0..15.0)) * MM;
    let (rail_z0, rail_z1) = (rail_z0.max(z_near_face + 1.0 * MM), rail_z1.min(z_far_face - 1.0 * MM));
    rail.length = ((rail_z1 - rail_z0) / MM).round();
    let rail_screw = at_most(rail.holes().1 / MM - 0.4);
    let (_, rail_cb) = rail.counterbore();

    let corner_screw = at_most((base_t / MM * 0.45).clamp(5.0, 10.0));
    let corner = corner_screw.counterbore().0 + 6.0 * MM;
    let near_start = match &ends {
        Ends::Blocks { bracket, .. } => z_motor + bracket.foot.min(0.0) - corner,
        Ends::Plates { motor: mp, .. } => z_near_face - mp.thickness - corner,
    };
    let far_end = z_far_face + far_len + corner + rng.range(&(0.0..12.0)) * MM;
    let bottom_screw = Metric::of(if flange.square > 40.0 * MM { 5.0 } else { 4.0 });
    let x_bottom = half_mm(0.5 * flange.square + bottom_screw.d * MM + 3.0 * MM);
    let riser_screw = at_most(rail_screw.d.max(4.0));
    let riser_w = if riser > 0.0 { half_mm(rail_w + 2.0 * (riser_screw.counterbore().0 + 5.0 * MM)) } else { rail_w };
    let half_w = match &ends {
        Ends::Blocks { fixed, bracket, .. } => (x_rail + 0.5 * riser_w).max(0.5 * fixed.width() + 14.0 * MM).max(0.5 * bracket.width),
        Ends::Plates { .. } => (x_rail + 0.5 * riser_w).max(x_bottom + 0.6 * bottom_screw.d * MM + 6.0 * MM),
    }
    .max(switches.as_ref().map_or(0.0, |s| s.reach + 6.0 * MM - corner))
        + corner
        + rng.range(&(0.0..12.0)) * MM;
    let base_w = half_mm(2.0 * half_w);
    let carrier = if carried {
        let z_fixed = rng.range(&(-0.1..0.1)) * stroke;
        let top = plate_y + plate.thickness;
        Carrier::plan(rng, &mut plate, (top, shift), 0.5 * base_w, (z_fixed, stroke))
    } else {
        None
    };
    let base_l = half_mm(far_end - near_start);
    let base_z = 0.5 * (near_start + far_end);
    let mut base = BasePlate::new(base_w, base_l, base_t, corner_screw, rng);
    base.chamfer = rng.range(&(0.5..1.2)) * MM;
    if rng.chance(0.4) {
        base.finish = crate::families::housings::Finish {
            name: "EN AW-6082, black anodized",
            material: Finish::BLACK.material(rng, crate::finish::Grain::V),
        };
    }
    let on_base = |p: Vec3| Vec2::new(p.x, p.z - base_z);

    let mut a = Assembly::new(
        if lead { "lead_screw_stage" } else { "ball_screw_axis" },
        format!(
            "{} {}, stroke {:.0}, rails {}{}, {}",
            if lead { "Lead screw stage" } else { "Ball screw axis" },
            drive.name(),
            stroke / MM,
            if miniature { "miniature " } else { "" },
            rail_size,
            motor.name()
        ),
    );
    let mut base_holes: Vec<Machining> = Vec::new();

    let tap = |size: &'static Metric| Machining::Tapped { at: Vec2::ZERO, size, depth: tap_depth(size, base_t) };
    let at = |m: Machining, p: Vec2| match m {
        Machining::Tapped { size, depth, .. } => Machining::Tapped { at: p, size, depth },
        other => other,
    };
    let rail_holes: Vec<f32> = rail.holes().0.iter().map(|z| rail_z0 + z).collect();
    let riser_holes: Vec<Vec2> = if riser > 0.0 {
        let e = 0.5 * riser_w - 0.5 * riser_screw.counterbore().0 - 2.5 * MM;
        let n = ((rail.length * MM / 0.2).ceil() as usize).max(1) + 1;

        let span = rail.length * MM - 2.0 * riser_screw.counterbore().0;
        (0..n)
            .flat_map(|k| {
                let z = rail_z0 + riser_screw.counterbore().0 + span * k as f32 / (n - 1) as f32;
                [Vec2::new(-e, z), Vec2::new(e, z)]
            })
            .collect()
    } else {
        Vec::new()
    };
    for &x in &rails_x {
        if riser > 0.0 {
            for p in &riser_holes {
                base_holes.push(at(tap(riser_screw), on_base(Vec3::new(x + p.x, 0.0, p.y))));
            }
        } else {
            for &z in &rail_holes {
                base_holes.push(at(tap(rail_screw), on_base(Vec3::new(x, 0.0, z))));
            }
        }
    }
    let (support_at, support_riser_spec) = match &ends {
        Ends::Blocks { fixed, floating, .. } => {
            let z_bk = z_near_face - near_len;
            let z_bf = z_far_face;
            let riser_spec = (support_riser > 0.5 * MM).then(|| {
                let s = at_most(6.0);
                let w = half_mm(fixed.width() + 2.0 * (2.0 * plate_corner(s, support_riser) + 2.0 * MM));
                (s, w)
            });
            for (sup, z) in [(fixed, z_bk), (floating, z_bf)] {
                if let Some((s, w)) = riser_spec {
                    let len = sup.length() + 2.0 * MM;
                    let e = Vec2::new(0.5 * w, 0.5 * len) - Vec2::splat(plate_corner(s, support_riser));
                    for c in [Vec2::new(e.x, e.y), Vec2::new(-e.x, e.y), Vec2::new(-e.x, -e.y), Vec2::new(e.x, -e.y)] {
                        base_holes.push(at(tap(s), on_base(Vec3::new(c.x, 0.0, z + 0.5 * sup.length() + c.y))));
                    }
                } else {
                    let (holes, clearance) = sup.bolt_holes();
                    let size = at_most(clearance / MM - 0.5);
                    for h in holes {
                        base_holes.push(at(tap(size), on_base(Vec3::new(h.x, 0.0, z + h.z))));
                    }
                }
            }
            ([z_bk, z_bf], riser_spec)
        }
        Ends::Plates { motor: mp, far, .. } => {
            for z_mid in [z_near_face - 0.5 * mp.thickness, z_far_face + 0.5 * far.thickness] {
                for x in [-x_bottom, x_bottom] {
                    base_holes.push(Machining::Counterbored { at: on_base(Vec3::new(x, 0.0, z_mid)), size: bottom_screw });
                }
            }
            ([z_near_face, z_far_face], None)
        }
    };
    let bracket_at = Affine3A::from_translation(Vec3::new(0.0, base_t, z_motor)) * x_to_z();
    if let Ends::Blocks { bracket, .. } = &ends {
        let (feet, size, _) = bracket.foot_holes();
        for p in feet {
            base_holes.push(at(tap(size), on_base(bracket_at.transform_point3(p))));
        }
    }
    let mut bottom_holes = Vec::new();
    if let Ends::Plates { .. } = &ends {
        bottom_holes = base_holes.iter().filter(|m| matches!(m, Machining::Counterbored { .. })).cloned().collect();
        base_holes.retain(|m| !matches!(m, Machining::Counterbored { .. }));
    }
    base.top.extend(base_holes);
    if let Some(s) = &switches {
        base.top.extend(s.base_holes(base_t, base_z));
    }
    let mount_screw = at_most((base_t / MM * 0.3).clamp(5.0, 8.0));
    let mut mount = Vec::new();
    if options.mount_top {
        let (cd, _) = mount_screw.counterbore();
        let inner = x_rail - 0.5 * riser_w - 0.5 * cd - 3.0 * MM;
        let b = (0.12 * base_l).clamp(30.0 * MM, 60.0 * MM);
        let xs: Vec<f32> = if inner > 0.5 * cd + 2.0 * MM { vec![-inner, inner] } else { vec![0.0] };
        let ct = plate_counterbore(mount_screw, base_t);
        for &x in &xs {
            for z in [-b, b] {
                base.top.push(Machining::Counterbored { at: Vec2::new(x, z), size: mount_screw });
                mount.push(Vec3::new(x, base_t - ct, base_z + z));
            }
        }
    }
    if options.mount_below {
        let e = plate_corner(corner_screw, base_t);
        let x = 0.5 * base_w - e;
        let step = mount_screw.counterbore().0 + 6.0 * MM;
        let first = (0.2 * base_l).max(90.0 * MM);
        for z in [0.5 * base_l - first, 0.5 * base_l - first - (0.25 * base_l).max(3.0 * step)] {
            for xx in [-x, x] {
                base.bottom.push(Machining::Tapped {
                    at: Vec2::new(xx, z),
                    size: mount_screw,
                    depth: (1.5 * mount_screw.d * MM).min(0.5 * base_t),
                });
                mount.push(Vec3::new(xx, 0.0, base_z + z));
            }
        }
    }
    base.bottom.extend(bottom_holes);
    let base_m = {
        let p = a.part(base.build(rng));
        a.place(p, Affine3A::from_translation(Vec3::new(0.0, 0.0, base_z)), &[])
    };

    let rail_part = a.part(rail.build(rng));
    let riser_part = (riser > 0.0).then(|| {
        let mut r = BasePlate::new(riser_w, rail.length * MM, riser, riser_screw, rng);
        r.top.clear();
        r.finish = base.finish.clone();
        for p in &riser_holes {
            r.top.push(Machining::Counterbored { at: Vec2::new(p.x, p.y - (rail_z0 + 0.5 * rail.length * MM)), size: riser_screw });
        }
        for &z in &rail_holes {
            r.top.push(Machining::Tapped {
                at: Vec2::new(0.0, z - (rail_z0 + 0.5 * rail.length * MM)),
                size: rail_screw,
                depth: tap_depth(rail_screw, riser + 2.0 * MM),
            });
        }
        a.part(r.build(rng))
    });
    let mut rail_members = Vec::new();
    for &x in &rails_x {
        let (on, y) = match riser_part {
            Some(rp) => {
                let m = a.place(rp, Affine3A::from_translation(Vec3::new(x, base_t, rail_z0 + 0.5 * rail.length * MM)), &[base_m]);
                let ct = plate_counterbore(riser_screw, riser);
                let screw = f.cap_screw(&mut a, rng, riser_screw, length_in(riser_screw, riser - ct, tap_depth(riser_screw, base_t)));
                for p in &riser_holes {
                    fasteners::place(&mut a, 0, screw, screw_at(Vec3::new(x + p.x, base_t + riser - ct, p.y), Vec3::NEG_Y), &[m]);
                }
                (m, base_t + riser)
            }
            None => (base_m, base_t),
        };
        let r = a.place(rail_part, Affine3A::from_translation(Vec3::new(x, y, rail_z0)), &[on]);
        let grip = rail_h - rail_cb;
        let depth = if riser > 0.0 { tap_depth(rail_screw, riser + 2.0 * MM) } else { tap_depth(rail_screw, base_t) };
        let screw = f.cap_screw(&mut a, rng, rail_screw, length_in(rail_screw, grip, depth));
        for &z in &rail_holes {
            fasteners::place(&mut a, 0, screw, screw_at(Vec3::new(x, y + grip, z), Vec3::NEG_Y), &[r]);
        }
        rail_members.push((r, y));
    }

    let mut holders = Vec::new();
    match &ends {
        Ends::Blocks { fixed, floating, .. } => {
            for (sup, z) in [(fixed, support_at[0]), (floating, support_at[1])] {
                let (on, y) = match support_riser_spec {
                    Some((s, w)) => {
                        let len_r = sup.length() + 2.0 * MM;
                        let mut r = BasePlate::new(w, len_r, support_riser, s, rng);
                        r.finish = base.finish.clone();
                        r.top = r
                            .corners(plate_corner(s, support_riser))
                            .into_iter()
                            .map(|at| Machining::Counterbored { at, size: s })
                            .collect();
                        let (holes, clearance) = sup.bolt_holes();
                        let size = at_most(clearance / MM - 0.5);
                        for h in holes {
                            r.top.push(Machining::Tapped {
                                at: Vec2::new(h.x, h.z - 0.5 * sup.length()),
                                size,
                                depth: tap_depth(size, support_riser + 2.0 * MM),
                            });
                        }
                        let corners = r.corners(plate_corner(s, support_riser));
                        let rp = a.part(r.build(rng));
                        let m = a.place(rp, Affine3A::from_translation(Vec3::new(0.0, base_t, z + 0.5 * sup.length())), &[base_m]);
                        let ct = plate_counterbore(s, support_riser);
                        let screw = f.cap_screw(&mut a, rng, s, length_in(s, support_riser - ct, tap_depth(s, base_t)));
                        for c in corners {
                            fasteners::place(
                                &mut a,
                                0,
                                screw,
                                screw_at(Vec3::new(c.x, base_t + support_riser - ct, z + 0.5 * sup.length() + c.y), Vec3::NEG_Y),
                                &[m],
                            );
                        }
                        (m, base_t + support_riser)
                    }
                    None => (base_m, base_t),
                };
                let sp = a.part(sup.build(rng));
                let m = a.place(sp, Affine3A::from_translation(Vec3::new(0.0, y, z)), &[on]);
                if !sup.fixed {
                    let (w, h) = (sup.width(), sup.center_height() + 0.5 * journal * MM + 4.0 * MM);
                    a.collide(m, vec![hull::cuboid(Vec3::new(-0.5 * w, y, z), Vec3::new(0.5 * w, y + h, z + sup.length()))]);
                }
                let (holes, clearance) = sup.bolt_holes();
                let size = at_most(clearance / MM - 0.5);
                let seat = 0.45 * holes[0].y;
                let depth = if support_riser > 0.5 * MM { tap_depth(size, support_riser + 2.0 * MM) } else { tap_depth(size, base_t) };
                let screw = f.cap_screw(&mut a, rng, size, length_in(size, seat, depth));
                for h in holes {
                    fasteners::place(&mut a, 0, screw, screw_at(Vec3::new(h.x, y + seat, z + h.z), Vec3::NEG_Y), &[m]);
                }
                holders.push(m);
            }
        }
        Ends::Plates { motor: mp, far, bearing } => {
            let (s, x) = (bottom_screw, x_bottom);
            let plate_w = half_mm((2.0 * x + 2.0 * (0.6 * s.d * MM + 4.0 * MM)).max(flange.square + 6.0 * MM));
            let plate_h = half_mm(axis_height + (0.5 * flange.square + 3.0 * MM).max(0.5 * far.seat.map_or(0.0, |s| s.0) + 6.0 * MM));
            for (spec, z, flip) in [(mp, z_near_face, false), (far, z_far_face, true)] {
                let mut p = spec.clone();
                p.bottom_screw = s.d * MM;
                p.width = plate_w;
                p.height = plate_h;
                p.axis_height = axis_height;
                p.bottom = vec![Vec2::new(-x, -0.5 * p.thickness), Vec2::new(x, -0.5 * p.thickness)];
                let pp = a.part(p.build(rng));
                let place = if flip {
                    Affine3A::from_translation(Vec3::new(0.0, base_t, z)) * Affine3A::from_rotation_y(PI)
                } else {
                    Affine3A::from_translation(Vec3::new(0.0, base_t, z))
                };
                let m = a.place(pp, place, &[base_m]);
                let ct = plate_counterbore(s, base_t);
                let screw = f.cap_screw(&mut a, rng, s, length_in(s, base_t - ct, (1.8 * s.d * MM).max(3.0 * MM)));
                for xx in [-x, x] {
                    let z_mid = if flip { z + 0.5 * p.thickness } else { z - 0.5 * p.thickness };
                    fasteners::place(&mut a, 0, screw, screw_at(Vec3::new(xx, ct, z_mid), Vec3::Y), &[m]);
                }
                holders.push(m);
                if flip {
                    let bp = a.part(bearing.build(rng));
                    let w = bearing.size.width * MM;
                    let bm = a.place(
                        bp,
                        Affine3A::from_translation(Vec3::new(0.0, screw_y, z + 0.5 * w + 0.1 * MM)) * Affine3A::from_rotation_x(FRAC_PI_2),
                        &[m],
                    );
                    a.uncollided(bm);
                    holders.push(bm);
                }
            }
        }
    }
    let screw_part = a.part(drive.build_screw(rng));
    let screw_m = a.place(screw_part, drive_at, &holders);
    let coupling_part = a.part(coupling.build(rng));
    let coupling_at = Affine3A::from_translation(Vec3::new(0.0, screw_y, z_coupling)) * Affine3A::from_rotation_x(FRAC_PI_2);
    let coupling_m = a.place(coupling_part, coupling_at, &[screw_m]);
    a.collide(coupling_m, vec![hull::transformed(&hull::cylinder(0.5 * coupling.outer_diameter(), 0.0, lc), coupling_at)]);

    let turn = if matches!(motor, Motor::Stepper(_)) { Affine3A::from_rotation_x(FRAC_PI_2) } else { Affine3A::IDENTITY };
    let motor_at = Affine3A::from_translation(Vec3::new(0.0, screw_y, z_motor)) * x_to_z() * turn;
    let motor_part = a.part(motor.build(rng));
    let motor_m = match &ends {
        Ends::Blocks { bracket, .. } => {
            let bp = a.part(bracket.build(rng));
            let bm = a.place(bp, bracket_at, &[base_m]);
            let (feet, size, seat) = bracket.foot_holes();
            let screw = f.cap_screw(&mut a, rng, size, length_in(size, seat, tap_depth(size, base_t)));
            for p in feet {
                let w = bracket_at.transform_point3(p);
                fasteners::place(&mut a, 0, screw, screw_at(Vec3::new(w.x, base_t + seat, w.z), Vec3::NEG_Y), &[bm]);
            }
            let mm = a.place(motor_part, motor_at, &[bm, coupling_m]);
            let screw = flange.metric();
            let far = if !bracket.sheet && bracket.thickness >= screw.counterbore().1 + 2.5 * MM {
                bracket.thickness - screw.counterbore().1
            } else {
                bracket.thickness
            };
            motor_screws(&mut a, rng, &f, &motor, &flange, far, (2.0 * screw.d * MM).min(bracket.thickness), motor_at, &[mm]);
            mm
        }
        Ends::Plates { motor: mp, .. } => {
            let mm = a.place(motor_part, motor_at, &[holders[0], coupling_m]);
            let screw = flange.metric();
            let ct = screw.counterbore().1.min(mp.thickness - 1.0 * MM);
            let far = mp.thickness - ct;
            motor_screws(&mut a, rng, &f, &motor, &flange, far, (2.0 * screw.d * MM).min(mp.thickness - 4.0 * MM), motor_at, &[mm]);
            mm
        }
    };

    let lo_q = -0.5 * stroke - shift;
    let hi_q = 0.5 * stroke - shift;
    let rest = if carrier.is_some() { 1.0 } else { 0.0 };
    let slide = a.joint("carriage", Joint::prismatic("carriage", 0, 0, Vec3::Z, lo_q..hi_q).held().at_rest(rest));
    let shifted = |t: Affine3A| Affine3A::from_translation(Vec3::Z * shift) * t;
    let carriage_part = a.part(carriage.build(rng));
    let mut carriages = Vec::new();
    for (k, &x) in rails_x.iter().enumerate() {
        let (r, y) = rail_members[k];
        for &z in &zs {
            let m = a.place_on(slide, carriage_part, shifted(Affine3A::from_translation(Vec3::new(x, y, z))), &[r]);
            let (w, h, l) = (carriage.width(), carriage.height(), carriage.length());
            a.collide(
                m,
                vec![hull::cuboid(
                    Vec3::new(x - 0.5 * w, y + 0.6 * rail_h, z + shift - 0.5 * l),
                    Vec3::new(x + 0.5 * w, y + h, z + shift + 0.5 * l),
                )],
            );
            carriages.push(m);
        }
    }
    let nut_part = a.part(drive.build_nut(rng));
    let nut_m = a.place_on(slide, nut_part, nut_at, &[screw_m]);
    a.collide(nut_m, vec![hull::transformed(&hull::cylinder(nut_r, 0.0, nut_l), nut_at)]);
    let housing_at = Affine3A::from_translation(Vec3::new(0.0, screw_y, z_front + shift));
    let housing_part = a.part(housing.build(rng));
    let housing_m = a.place_on(slide, housing_part, housing_at, &[nut_m]);
    a.collide(
        housing_m,
        vec![hull::cuboid(
            housing_at.transform_point3(Vec3::new(-0.5 * housing.width, -housing.bottom, -housing.length)),
            housing_at.transform_point3(Vec3::new(0.5 * housing.width, housing.top, 0.0)),
        )],
    );
    {
        let (holes, size) = housing.flange_screws();
        let screw = f.cap_screw(&mut a, rng, size, length_in(size, nut_t, (1.5 * size.d * MM).min(0.8 * housing.length)));
        for h in holes {
            let seat = housing_at.transform_point3(h + Vec3::Z * nut_t);
            fasteners::place(&mut a, slide, screw, screw_at(seat, Vec3::NEG_Z), &[housing_m]);
        }
    }
    let plate_part = a.part(plate.build(rng));
    let mut plate_after = carriages.clone();
    plate_after.push(housing_m);
    let plate_at = shifted(Affine3A::from_translation(Vec3::new(0.0, plate_y, 0.0)));
    let plate_m = a.place_on(slide, plate_part, plate_at, &plate_after);
    let on_plate = (slide, plate_m, plate_at);
    screw_plate_down(&mut a, rng, &f, on_plate, plate.carriage_screws(), |size| (1.5 * size.d * MM).min(carriage.height() - rail_h));
    screw_plate_down(&mut a, rng, &f, on_plate, plate.nut_screws(), |size| 1.5 * size.d * MM);
    if let Some(c) = carrier {
        c.place(&mut a, rng, &f, base_m, slide, plate_m);
    }
    let mut cables = Vec::new();
    if let Some(s) = switches {
        cables = s.place(&mut a, rng, &f, base_m, base_t, slide, plate_m, shift);
    }
    match &motor {
        Motor::Stepper(s) => {
            let cable = Cable { name: "Stepper motor cable PUR 4 × 0.5 mm²".into(), ..Cable::drag_chain(rng) };
            let cable = Cable { diameter: cable.diameter.min(7.0 * MM), ..cable };
            let exit = crate::assemblies::printers::stepper_exit(s);
            cables.push((CableExit { diameter: cable.diameter, ..exit }.placed(motor_at), motor_m, cable));
        }
        Motor::Servo(s) => {
            let toward = if rng.chance(0.6) { Vec3::X } else { Vec3::NEG_Z };
            cables.extend(crate::assemblies::servo_cordsets(&mut a, s, motor_m, motor_at, toward, rng));
        }
    }
    let behind = z_motor - motor.build_length() - 30.0 * MM;
    lay_cables(&mut a, &cables, (0.5 * base_w, behind), options.upright, rng);
    let top = Vec3::new(0.0, plate_y + plate.thickness, shift);
    Stage { a, slide, plate: plate_m, top, base: Vec2::new(base_w, base_l), base_z, mount, mount_screw, base_t, plate_t: plate.thickness }
}

fn lay_cables(a: &mut Assembly, cables: &[(CableExit, usize, Cable)], (side, behind): (f32, f32), upright: bool, rng: &mut Rng) {
    let lay = if upright { Lay::sample(Vec3::Z, rng) } else { Lay::sample(Vec3::NEG_Y, rng).with_floor(0.0) };
    let x = side + rng.range(&(10.0..25.0)) * MM;
    let height = if upright { 0.5 * side } else { 0.0 };
    let away = Vec3::new(rng.range(&(0.0..0.6)), 0.0, -1.0).normalize();
    for (k, (exit, member, cable)) in cables.iter().enumerate() {
        let r = 0.5 * cable.diameter;
        let out = exit.end(1.0 * MM);
        let jitter = Vec3::new(rng.range(&(-1.0..1.0)), 0.0, rng.range(&(-1.0..1.0))) * 6.0 * MM;
        let beside = Vec3::new(x, height + r, out.at.z) + jitter;
        let end = Vec3::new(x + k as f32 * 1.5 * cable.diameter, height + r, behind) + jitter;
        let via = [Via::at(beside).room(Vec3::splat(4.0 * MM))];
        let mut path = layout::route(out, &via, End::new(end, -away), cable, &lay, rng);
        let tail = layout::hang(End::new(end, away), rng.range(&(0.2..0.5)), cable, &lay, rng);
        path.extend_from_slice(&tail[1..]);
        a.dress(Dressing::new(cable.laid(&path, Vec3::Y, rng), &[*member]));
    }
}

fn screw_plate_down(
    a: &mut Assembly,
    rng: &mut Rng,
    f: &Fasteners,
    (link, plate, at): (usize, usize, Affine3A),
    (seats, size): (Vec<Vec3>, &'static Metric),
    depth: impl Fn(&Metric) -> f32,
) {
    let grip = seats.first().map_or(0.0, |s| s.y);
    let screw = f.cap_screw(a, rng, size, length_in(size, grip, depth(size)));
    for s in seats {
        fasteners::place(a, link, screw, screw_at(at.transform_point3(s), Vec3::NEG_Y), &[plate]);
    }
}

fn plate_counterbore(size: &Metric, t: f32) -> f32 {
    ((size.socket_height + 0.5) * MM).min(0.6 * t)
}

fn plate_corner(size: &'static Metric, t: f32) -> f32 {
    crate::hole::Bore::counterbored(size, t).mouth + 4.0 * MM
}
