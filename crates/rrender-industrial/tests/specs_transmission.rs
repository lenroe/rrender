use std::f32::consts::PI;

use glam::Vec3;
use rrender_industrial::Part;
use rrender_industrial::cabling::Cable;
use rrender_industrial::cabling::kinds::belt_loop;
use rrender_industrial::families::transmission::tools::{BandHole, HoleEnd, TurnSamples, pierced_band};
use rrender_industrial::families::transmission::{
    BallNut, BallScrew, BevelGear, CHAINS, Chain, ChainTensioner, Freewheel, Gear, GearMaterial, HubBore, IdlerPulley, IdlerStyle,
    JawCoupling, JawSpider, LeadScrew, LeadScrewNut, Lever, PlanetCarrier, PlanetaryGearbox, Rack, RigidCoupling, Shaft, ShaftCollar,
    SplineHub, SplinedShaft, Sprocket, Stage, SunGear, TaperBush, TimingProfile, TimingPulley, WormGearbox, WormSet, WormWheel,
    belt_center_distance, belt_length,
};
use rrender_model::Rng;

mod common;

use common::{assert_checked, assert_deterministic, assert_near, assert_symmetry_holds, near, same, vertices};

const MM: f32 = 0.001;

fn radius(part: &Part) -> f32 {
    part.pieces.iter().flat_map(|p| p.mesh.positions.iter()).map(|v| v.x.hypot(v.z)).fold(0.0, f32::max)
}

#[test]
fn a_gear_follows_its_module_teeth_and_bore() {
    let rng = &mut Rng::new(3);
    let mut g = Gear::new(GearMaterial::Steel, 2.0, 30, 0.0, true, rng);
    g.bore = HubBore::keyed(20.0);
    g.hub_below = 0.0;
    g.hub_above = 10.0;
    g.hub_diameter = 36.0;
    let part = g.build(&mut Rng::new(1));
    assert!(near(g.pitch_diameter(), 60.0 * MM, 1e-5));
    assert!(near(g.tip_diameter(), 64.0 * MM, 1e-5));
    assert!(near(2.0 * radius(&part), g.tip_diameter(), 0.05 * MM), "tip {} vs {}", 2.0 * radius(&part), g.tip_diameter());
    let b = part.bounds();
    let (h0, h1) = g.hub_span();
    assert!(near(b.min.y, h0, 1e-5) && near(b.max.y, h1, 1e-5), "{:?} vs {h0}..{h1}", (b.min.y, b.max.y));
    assert!(near(h1, g.width() + 10.0 * MM, 1e-6));
    let inner = part.pieces.iter().flat_map(|p| p.mesh.positions.iter()).map(|v| v.x.hypot(v.z)).fold(f32::MAX, f32::min);
    assert!(near(inner, 10.0 * MM, 0.01 * MM), "bore radius {inner}");
    assert!(same(&part, &g.build(&mut Rng::new(1))));
}

#[test]
fn meshing_gears_share_module_and_helix_and_sit_at_the_center_distance() {
    let rng = &mut Rng::new(8);
    for _ in 0..20 {
        let a = Gear::sample_helical(rng);
        let b = a.meshing(a.teeth + 7, rng);
        assert_eq!((a.module, a.helix), (b.module, b.helix));
        assert_ne!(a.right_hand, b.right_hand);
        let expected = 0.5 * (a.teeth + b.teeth) as f32 * a.module * MM / a.helix.to_radians().cos() + (a.shift + b.shift) * a.module * MM;
        assert!(near(Gear::center_distance(&a, &b), expected, 1e-6));
    }
    let a = Gear::new(GearMaterial::Steel, 1.5, 20, 0.0, true, rng);
    let b = a.meshing(31, rng);
    assert!(near(Gear::center_distance(&a, &b), 0.5 * 51.0 * 1.5 * MM, 1e-6));
    assert!(near(a.mesh_turn(&b, 0.0, 0.0), PI - PI / 31.0, 1e-6));
    let one = a.mesh_turn(&b, 0.0, 2.0 * PI / 20.0) - a.mesh_turn(&b, 0.0, 0.0);
    assert!(near(one, -2.0 * PI / 31.0, 1e-5));
}

#[test]
fn a_rack_is_as_long_as_its_teeth_and_stands_on_its_bottom() {
    let rng = &mut Rng::new(4);
    let mut r = Rack::new(2.0, 300.0, rng);
    r.counterbored = false;
    let part = r.build(rng);
    let b = part.bounds();
    assert!(r.length() >= 300.0 * MM && r.length() < 310.0 * MM, "{}", r.length());
    assert!(near(b.max.x - b.min.x, r.length(), 0.01 * MM));
    assert!(near(b.min.y, r.bottom(), 1e-5) && near(b.max.y, 2.0 * MM, 0.01 * MM));
    assert!(near(b.max.z, r.width * MM, 1e-5));
    let g = Gear::new(GearMaterial::Steel, 2.0, 25, 0.0, true, rng);
    assert!(near(r.center_distance(&g), 25.0 * MM, 1e-6));
    let tips: Vec<f32> = vertices(&part).filter(|v| near(v.y, b.max.y, 1e-5)).map(|v| v.x).collect();
    for k in [0, 1, r.teeth / 2, r.teeth - 1] {
        let x = r.tooth_x(k);
        assert!(tips.iter().any(|&t| (t - x).abs() < 0.3 * r.pitch()), "tooth {k} at {x}");
    }
}

#[test]
fn bevel_mates_have_complementary_pitch_angles() {
    let rng = &mut Rng::new(5);
    let a = BevelGear::new(2.0, 20, 40, rng);
    let b = a.mate(rng);
    assert_eq!((b.teeth, b.mate_teeth), (40, 20));
    assert!(near(a.pitch_angle() + b.pitch_angle(), 0.5 * PI, 1e-6));
    let part = a.build(rng);
    let bounds = part.bounds();
    assert!(near(bounds.min.y, -a.hub_length * MM, 1e-5));
    assert!(bounds.max.y < a.apex());
    assert!(near(2.0 * radius(&part), a.pitch_diameter() + 2.0 * 2.0 * MM * a.pitch_angle().cos(), 0.1 * MM));
}

#[test]
fn a_worm_wheel_sits_at_its_set_center_distance() {
    let rng = &mut Rng::new(6);
    let set = WormSet { module: 2.0, starts: 1, q: 10.0, left_hand: false };
    let w = WormWheel::new(set, 40, rng);
    assert!(near(set.worm_pitch_diameter(), 20.0 * MM, 1e-6));
    assert!(near(w.center_distance(), 0.5 * (set.worm_pitch_diameter() + w.pitch_diameter()), 1e-6));
    assert!(near(w.center_distance(), 50.0 * MM, 1e-6));
    let part = w.build(rng);
    assert!(near(2.0 * radius(&part), w.outer_diameter(), 0.05 * MM));
    assert!(w.outer_diameter() > w.pitch_diameter() + 2.0 * 2.0 * MM);
}

fn tooth_offset(turn: f32, line: f32, teeth: u32) -> f32 {
    ((turn - line) * teeth as f32 / (2.0 * PI)).rem_euclid(1.0)
}

#[test]
fn planets_and_ring_turn_into_mesh() {
    for (sun, planet, planets) in [(21, 15, 3), (20, 16, 4), (17, 13, 3), (24, 12, 4)] {
        let stage = Stage::new(1.0, sun, planet, planets).expect("a stage");
        for k in 0..planets {
            let a = stage.planet_angle(k);
            let turn = stage.planet_turn(k);
            let (s, p) = (tooth_offset(0.0, a, sun), tooth_offset(turn, a + PI, planet));
            let d = (s + p - 0.5).rem_euclid(1.0);
            assert!(d < 1e-3 || d > 1.0 - 1e-3, "{sun}/{planet}/{planets} planet {k}: sun {s} planet {p}");
            let (r, q) = (tooth_offset(stage.ring_turn(), a, stage.ring()), tooth_offset(turn, a, planet));
            let d = (q - r - 0.5).rem_euclid(1.0);
            assert!(d < 1e-3 || d > 1.0 - 1e-3, "{sun}/{planet}/{planets} planet {k}: ring {r} planet {q}");
        }
    }
}

#[test]
fn a_planetary_stage_fits_together() {
    assert!(Stage::new(1.0, 20, 15, 3).is_none());
    let stage = Stage::new(1.0, 21, 15, 3).unwrap();
    assert_eq!(stage.ring(), 51);
    assert!(near(stage.carrier_radius(), 18.0 * MM, 1e-6));
    let rng = &mut Rng::new(7);
    let carrier = PlanetCarrier::new(stage, rng);
    let pin = carrier.pin_center(1);
    assert!(near(pin.length(), stage.carrier_radius(), 1e-6));
    let part = carrier.build(rng);
    assert!(part.bounds().max.y >= carrier.plate_thickness() - 1e-6);
    let mut double = carrier.clone();
    double.double = true;
    let (y0, y1) = double.planet_span();
    assert!(near(y0, double.plate_thickness(), 1e-7));
    let part = double.build(rng);
    assert!(vertices(&part).any(|v| near(v.y, y1, 1e-6)), "the input plate's underside at {y1}");
    assert!(part.bounds().max.y >= y1 + double.plate_thickness() - 1e-6);
    let sun = SunGear::new(stage, rng);
    let b = sun.build(rng).bounds();
    assert!(near(b.min.y, 0.0, 1e-6) && near(b.max.y, sun.shaft_span().1, 1e-5));
}

#[test]
fn a_gt2_pulley_has_its_standard_sizes() {
    let rng = &mut Rng::new(9);
    let gt2 = TimingProfile::named("2GT").unwrap();
    let p = TimingPulley::gt2(20, 5.0, rng);
    assert_eq!(p.profile, gt2);
    assert!(near(p.pitch_diameter(), 40.0 / PI * MM, 1e-6));
    assert!(near(p.outer_diameter(), 12.224 * MM, 0.01 * MM));
    let part = p.build(rng);
    let b = part.bounds();
    assert!(near(2.0 * radius(&part), p.hub_diameter.max(p.flange_diameter) * MM, 0.05 * MM));
    assert!(near(b.max.y, p.hub_span().1, 1e-5));
    assert!(near(b.min.y, -p.flange_thickness * MM, 1e-5));
    assert!(same(&part, &p.build(&mut Rng::new(9))));
    let p = TimingPulley::sample(rng);
    let part = p.build(rng);
    assert!(near(part.bounds().max.y, p.hub_span().1, 1e-5));
}

#[test]
fn a_belt_closes_around_two_pulleys() {
    let rng = &mut Rng::new(10);
    let (a, b) = (TimingPulley::gt2(20, 5.0, rng), TimingPulley::gt2(36, 8.0, rng));
    let teeth = TimingPulley::belt_teeth(&a, &b, 0.2).ceil() as u32;
    let c = TimingPulley::center_distance(&a, &b, teeth);
    assert!((0.2..0.2 + 2.0 * MM).contains(&c), "{c}");
    let length = belt_length(a.pitch_diameter(), b.pitch_diameter(), c);
    assert!(near(length, teeth as f32 * 2.0 * MM, 1e-5));
    assert!(near(belt_center_distance(a.pitch_diameter(), b.pitch_diameter(), length), c, 1e-5));
    let belt = Cable::timing_belt("2GT", 2.0 * MM, 0.75 * MM, 6.0 * MM);
    let land = |p: &TimingPulley| 0.5 * p.pitch_diameter() - p.profile.offset * MM - belt.belt_inset();
    let path = belt_loop(&[(glam::Vec2::ZERO, land(&a)), (glam::Vec2::new(c, 0.0), land(&b))], glam::Affine3A::IDENTITY);
    let part = belt.laid(&path, glam::Vec3::Z, rng);
    let bounds = part.bounds();
    let span = bounds.max.x - bounds.min.x;
    let reach = c + 0.5 * (a.pitch_diameter() + b.pitch_diameter());
    assert!(span > reach && span < reach + 2.0 * MM, "{span} vs {reach}");
    assert!(near(bounds.max.z - bounds.min.z, 6.0 * MM, 1e-5));
    assert!(a.build(rng).signed_volume() > 0.0);
}

#[test]
fn chains_and_sprockets_agree() {
    let chain = Chain::named("08B").unwrap();
    assert_eq!(chain, &CHAINS[2]);
    let links = chain.links(17, 34, 0.4).ceil() as u32;
    let links = links + links % 2;
    let c = chain.center_distance(17, 34, links);
    assert!(c >= 0.4 && c < 0.4 + chain.pitch * MM, "{c}");
    assert!(near(chain.links(17, 34, c), links as f32, 1e-3));
    let rng = &mut Rng::new(11);
    let s = Sprocket::new(chain, 17, rng);
    let part = s.build(rng);
    assert!(near(2.0 * radius(&part), s.tip_diameter * MM, 0.05 * MM));
    assert!(near(part.bounds().max.y, s.hub_span().1, 1e-5));
    assert!(near(s.pitch_diameter(), 12.7 * MM / (PI / 17.0).sin(), 1e-6));
}

#[test]
fn drive_parts_show_their_interfaces() {
    let rng = &mut Rng::new(12);
    let mut idler = IdlerPulley::sample(rng);
    idler.bore = 8.0;
    let part = idler.build(rng);
    let inner = part.pieces.iter().flat_map(|p| p.mesh.positions.iter()).map(|v| v.x.hypot(v.z)).fold(f32::MAX, f32::min);
    assert!(near(inner, idler.bore_diameter() * 0.5, 0.01 * MM));
    let (y0, y1) = idler.inner_ring_span();
    assert!(near(part.bounds().min.y, y0, 1e-5) && near(part.bounds().max.y, y1, 1e-5));
    idler.style = IdlerStyle::Flat;
    let running = 2.0 * radius(&idler.build(rng));
    assert!(near(running, idler.running_diameter(), 0.01 * idler.running_diameter()), "{running} vs {}", idler.running_diameter());

    let bush = TaperBush::sample(rng);
    let (big, small) = bush.outer_diameters();
    let part = bush.build(rng);
    let at = |y: f32| 2.0 * vertices(&part).filter(|v| near(v.y, y, 1e-5)).map(|v| v.x.hypot(v.z)).fold(0.0, f32::max);
    assert!(near(at(0.0), big - 1.2 * MM, 0.05 * MM), "large end {} vs {big}", at(0.0));
    assert!(near(at(bush.length()), small - 1.2 * MM, 0.05 * MM), "small end {} vs {small}", at(bush.length()));
    assert!(big > small);

    let tensioner = ChainTensioner::sample(rng);
    let (s0, s1) = tensioner.sprocket_span();
    let part = tensioner.build(rng);
    let axis = tensioner.arm_length * MM;
    let tip = part.bounds().max.x - axis;
    assert!(tip > 0.0, "the sprocket stands out beyond the arm's end");
    for v in vertices(&part).filter(|v| v.x > axis + 0.9 * tip) {
        assert!(v.y > s0 - 0.01 * MM && v.y < s1 + 0.01 * MM, "tooth at y {} outside {s0}..{s1}", v.y);
    }
    let mut lever = Lever::sample(rng);
    lever.length = 120.0;
    let b = lever.build(rng).bounds();
    assert!(near(b.max.x, lever.pin_center().x + 0.5 * lever.eye_diameter * MM, 0.05 * MM));
}

#[test]
fn a_brakes_cable_leaves_its_boss() {
    for seed in 0..8 {
        let rng = &mut Rng::new(seed);
        let brake = rrender_industrial::families::transmission::Brake::sample(rng);
        let part = brake.build(rng);
        let exit = brake.cable_exit();
        let b = part.bounds();
        assert!(exit.dir().abs_diff_eq(glam::Vec3::X, 1e-6), "seed {seed}");
        assert!((exit.point().x - b.max.x).abs() < 1.5 * MM, "seed {seed}: {} vs {}", exit.point().x, b.max.x);
        assert!(exit.point().y > 0.0 && exit.point().y < b.max.y, "seed {seed}");
    }
}

#[test]
fn a_servo_gearmotors_cables_leave_their_plugs() {
    for seed in 0..8 {
        let rng = &mut Rng::new(seed);
        let gm = rrender_industrial::families::transmission::ServoGearmotor::sample(rng);
        let part = gm.build(rng);
        let b = part.bounds();
        for exit in gm.cable_exits() {
            let p = exit.point();
            let tip = part
                .pieces
                .iter()
                .flat_map(|piece| piece.mesh.positions.iter())
                .filter(|v| (v.y - p.y).abs() < 0.5 * exit.diameter && v.z.abs() < 0.5 * exit.diameter)
                .map(|v| v.x)
                .fold(f32::MIN, f32::max);
            assert!(exit.dir().abs_diff_eq(glam::Vec3::X, 1e-6), "seed {seed}");
            assert!((p.x - tip).abs() < 0.2 * MM, "seed {seed}: {} vs {tip}", p.x);
            assert!(p.y > gm.gearbox.input_face().0 && p.y < b.max.y, "seed {seed}");
        }
    }
}

fn bore_at(part: &Part, y0: f32, y1: f32) -> f32 {
    part.pieces[0]
        .mesh
        .positions
        .iter()
        .filter(|v| v.y > y0 && v.y < y1)
        .map(|v| Vec3::new(v.x, 0.0, v.z).length())
        .fold(f32::MAX, f32::min)
}

#[test]
fn a_lead_screw_is_as_long_as_asked() {
    let mut rng = Rng::new(1);
    let mut screw = LeadScrew::tr(12.0, 3.0, 340.0, &mut rng).expect("Tr12×3 is in DIN 103");
    screw.ends = None;
    let b = screw.build(&mut rng).bounds();
    assert_near(b.min.y, 0.0, 1e-5, "bottom");
    assert_near(b.max.y, 0.340, 1e-5, "top");
    assert_near(b.max.x, screw.major_radius(), 0.1 * MM, "outside");
    screw.ends = Some(screw.sample_ends(&mut rng));
    let b = screw.build(&mut rng).bounds();
    let (lo, hi) = screw.bounds();
    assert_near(b.min.y, lo, 1e-5, "bottom journal");
    assert_near(b.max.y, hi, 1e-5, "top journal");
    assert!(LeadScrew::tr(13.0, 3.0, 100.0, &mut rng).is_none());
}

#[test]
fn a_nut_runs_on_its_screw() {
    let mut rng = Rng::new(2);
    let screw = LeadScrew::new(8.0, 2.0, 4, 300.0, &mut rng);
    let nut = LeadScrewNut::for_screw(&screw, &mut rng);
    assert_eq!((nut.diameter, nut.pitch, nut.starts, nut.left), (8.0, 2.0, 4, false));
    let part = screw.build_with_nut(&nut, 0.1, &mut rng);
    assert_eq!(part.articulation.joints.len(), 1);
    let on_nut: Vec<Vec3> = part.pieces.iter().filter(|p| p.link == 1).flat_map(|p| p.mesh.positions.iter().copied()).collect();
    let (lo, hi) = on_nut.iter().fold((f32::MAX, f32::MIN), |(lo, hi), v| (lo.min(v.y), hi.max(v.y)));
    assert_near(lo, 0.1, 0.05 * MM, "nut's face");
    assert_near(hi, 0.1 + nut.length * MM, 0.05 * MM, "nut's top");
    if let Some((at, hole_r, centres)) = nut.bolt_holes() {
        assert_eq!(centres.len() as u32, nut.holes);
        assert!(centres.iter().all(|c| (c.length() - at).abs() < 1e-6) && hole_r > 0.0);
    }
}

#[test]
fn ball_nuts_fit_their_screws() {
    let mut rng = Rng::new(3);
    let screw = BallScrew::sized(16.0, 5.0, 400.0, &mut rng).expect("16×5 is a size");
    let mut nut = BallNut::for_screw(&screw, &mut rng);
    nut.flats = 0;
    let (_, _, holes) = nut.bolt_holes();
    assert_eq!(holes.len(), 6);
    let b = nut.build(&mut rng).bounds();
    let (flange_r, _) = nut.flange();
    assert_near(b.max.x, flange_r, 0.1 * MM, "flange");
    assert_near(b.min.y, 0.0, 0.2 * MM, "flange face");
    let [bottom, top] = screw.journals();
    let b = screw.build(&mut rng).bounds();
    assert_near(b.min.y, bottom.0, 1e-5, "floating end");
    assert_near(b.max.y, top.1, 1e-5, "drive end");
    assert_near(top.0, 0.4, 1e-5, "thread length");
    let thread = screw.build(&mut rng);
    let lands = vertices(&thread).filter(|v| v.y > 0.1 && v.y < 0.3).map(|v| v.x.hypot(v.z)).fold(0.0, f32::max);
    assert!(lands <= screw.ball_radius() && lands > screw.ball_radius() - 0.5 * screw.ball * MM, "lands {lands}");
    assert_near(screw.ball_radius(), 8.0 * MM, 1e-7, "ball circle");
}

#[test]
fn shafts_follow_their_steps_keyways_and_grooves() {
    let mut rng = Rng::new(4);
    let shaft = Shaft::stepped(&[(20.0, 40.0), (25.0, 60.0), (20.0, 30.0)], &mut rng).keyway_on(0, 6.0, 25.0).groove_on(2, 20.0);
    let part = shaft.build(&mut rng);
    let b = part.bounds();
    assert_near(b.min.y, 0.0, 1e-6, "bottom");
    assert_near(b.max.y, 0.130, 1e-5, "length");
    assert_near(shaft.length(), 0.130, 1e-6, "length()");
    assert_near(b.max.x, 0.0125, 0.02 * MM, "collar");
    let sections = shaft.sections();
    assert_near(sections[1].0, 0.040, 1e-6, "second step");
    let keys = shaft.keyway_seats();
    assert_eq!(keys.len(), 1);
    let k = keys[0];
    assert_near(k.width, 6.0 * MM, 1e-6, "key width");
    let floor = vertices(&part).filter(|v| v.y >= k.y0 && v.y <= k.y1 && v.z.abs() < 0.4 * k.width && v.x > 0.0).map(|v| v.x);
    assert_near(floor.fold(f32::MAX, f32::min), k.radius - k.depth, 0.02 * MM, "keyway floor");
    let grooves = shaft.circlip_grooves();
    assert_eq!(grooves.len(), 1);
    let g = grooves[0];
    assert_near(g.y, 0.120, 1e-6, "groove centre");
    assert_near(bore_at(&part, g.y - 0.6 * g.width, g.y + 0.6 * g.width), g.radius - g.depth, 0.02 * MM, "groove root");
}

#[test]
fn splined_shafts_and_hubs_match_their_splines() {
    for seed in 0..4 {
        let mut rng = Rng::new(seed);
        let shaft = SplinedShaft::sample(&mut rng);
        let part = shaft.build(&mut rng);
        assert_near(part.bounds().max.y, shaft.length(), 1e-5, "shaft length");
        let (major, _) = shaft.spline.radii();
        let widest = |y0: f32, y1: f32| vertices(&part).filter(|v| v.y >= y0 && v.y <= y1).map(|v| v.x.hypot(v.z)).fold(0.0, f32::max);
        for (y0, y1) in shaft.splines() {
            assert_near(widest(y0 - 1e-6, y1 + 1e-6), major, 0.02 * major, "over the spline");
        }
        if let Some((y0, y1, r)) = shaft.journal_at() {
            assert_near(widest(y0 + 0.6 * MM, y1 + 1e-6), r, 0.02 * MM, "journal");
            assert_near(y1, shaft.length(), 1e-5, "journal at the top");
        } else {
            assert_eq!(shaft.splines().len(), 2, "splined at both ends");
        }

        let hub = SplineHub::sample(&mut rng);
        let part = hub.build(&mut rng);
        let (outer, inner) = hub.bore_radii();
        let radii: Vec<f32> = vertices(&part).map(|v| v.x.hypot(v.z)).collect();
        assert_near(radii.iter().copied().fold(f32::MAX, f32::min), inner, 0.02 * MM, "the spline's tips");
        assert!(radii.iter().any(|&r| (r - outer).abs() < 0.02 * MM), "the spline's roots at {outer}");
    }
}

#[test]
fn couplings_take_two_bores() {
    let mut rng = Rng::new(5);
    let c = JawCoupling::with_bores(8.0, 14.0, &mut rng).expect("fits a jaw coupling");
    let b = c.build(&mut rng).bounds();
    assert_near(b.max.y - b.min.y, c.length(), 0.1 * MM, "jaw coupling length");
    assert_near(b.max.x - b.min.x, c.outer_diameter(), 0.5 * MM, "jaw coupling diameter");
    assert_near(c.bores[0].radius, 4.0 * MM, 1e-6, "bottom bore");
    assert!(JawCoupling::with_bores(60.0, 8.0, &mut rng).is_none());

    let r = RigidCoupling::with_bores(5.0, 8.0, &mut rng).expect("a 5–8 coupling");
    let part = r.build(&mut rng);
    let b = part.bounds();
    assert_near(b.max.y, r.length * MM, 1e-5, "rigid coupling length");
    assert_near(b.max.x, 0.5 * r.outer_diameter(), 0.3 * MM, "rigid coupling outside");
    let l = r.length * MM;
    assert_near(bore_at(&part, 0.01 * l, 0.49 * l), 2.5 * MM, 0.05 * MM, "the 5 mm half");
    assert_near(bore_at(&part, 0.51 * l, 0.99 * l), 4.0 * MM, 0.05 * MM, "the 8 mm half");
}

#[test]
fn collars_freewheels_and_gearboxes_match_their_dimensions() {
    let mut rng = Rng::new(6);
    let collar = ShaftCollar::with_bore(12.0, &mut rng).expect("DIN 705 has 12");
    let b = collar.build(&mut rng).bounds();
    assert_near(b.max.y - b.min.y, collar.width(), 0.05 * MM, "collar width");
    assert_near(bore_at(&collar.build(&mut rng), 0.01 * collar.width(), 0.99 * collar.width()), 6.0 * MM, 0.05 * MM, "collar bore");
    assert!(ShaftCollar::with_bore(13.0, &mut rng).is_none());

    let fw = Freewheel::with_bore(20.0, 2).expect("CSK20");
    let (d, big, w) = fw.dimensions();
    let part = fw.build(&mut rng);
    let b = part.bounds();
    let outside = vertices(&part).map(|v| Vec3::new(v.x, 0.0, v.z).length()).fold(0.0, f32::max);
    assert_near(outside, 0.5 * big, 0.05 * MM, "freewheel outside");
    assert_near(b.max.y, w, 1e-6, "freewheel width");
    assert_near(d, 0.020, 1e-6, "freewheel bore");

    let g = PlanetaryGearbox::sample(&mut rng);
    let b = g.build(&mut rng).bounds();
    let (_, (end, _)) = g.output_shaft();
    assert_near(b.min.y, end, 1e-5, "output shaft's end");
    let (top, _) = g.input_face();
    assert_near(b.max.y, top, 1e-5, "input face");

    let w = WormGearbox::sample(&mut rng);
    let part = w.build(&mut rng);
    let b = part.bounds();
    let (bore, (_, t2)) = w.output_bore();
    let from_axis: Vec<f32> = vertices(&part).map(|v| v.x.hypot(v.y)).collect();
    assert_near(from_axis.iter().copied().fold(f32::MAX, f32::min), bore, 0.02 * MM, "output bore");
    assert!(from_axis.iter().any(|&r| r > bore + 0.5 * t2 && r < bore + 1.2 * t2), "the keyway");
    let (flange, r, _) = w.input_flange();
    assert_near(b.max.x, flange.x, 1e-5, "motor flange face");
    assert!(b.max.y >= flange.y + r - 1e-5);
}

#[test]
fn builds_are_deterministic() {
    let mut rng = Rng::new(7);
    let shaft = Shaft::sample(&mut rng);
    assert_deterministic(|r| shaft.build(r));
    let coupling = JawCoupling::sample(&mut rng);
    assert_deterministic(|r| coupling.build(r));
    let screw = LeadScrew::sample(&mut rng);
    assert_deterministic(|r| screw.build(r));
}

#[test]
fn the_smallest_jaw_spider_keeps_a_face_between_its_bore_and_its_legs() {
    for seed in 0..4 {
        let rng = &mut Rng::new(seed);
        let spider = JawSpider { size: 30.0, ..JawSpider::sample(rng) };
        assert_checked("jaw_coupling_spider", &spider.build(rng));
    }
}

#[test]
fn gears_with_web_holes_repeat_only_as_often_as_their_holes_allow() {
    assert_symmetry_holds("spur_gear", 0..24);
    assert_symmetry_holds("helical_gear", 0..24);
}

#[test]
fn a_band_is_open_at_a_hole_anywhere_around_it() {
    let (r, hole, height) = (20.0 * MM, 4.0 * MM, 24.0 * MM);
    let angles = TurnSamples::new(None, None, r).angles();
    for angle in [0.0, 0.5 * PI, 2.0, -2.0, -0.5 * PI] {
        let drilled = BandHole::radial(angle, 0.5 * height, hole, 6.0 * MM, HoleEnd::Drilled);
        let band = pierced_band(r, 0.0, height, &angles, &[drilled]);
        let mouth = Vec3::new(r * angle.cos(), 0.5 * height, -r * angle.sin());
        let covered = band.indices.chunks(3).any(|t| {
            let center = t.iter().map(|&i| band.positions[i as usize]).sum::<Vec3>() / 3.0;
            center.distance(mouth) < 0.7 * hole
        });
        assert!(!covered, "the band is closed over its hole at {angle} rad");
    }
}
