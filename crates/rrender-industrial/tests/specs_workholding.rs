use glam::{Vec2, Vec3};
use rrender_industrial::families::screws::{TSlotBolt, t_slot_profile};
use rrender_industrial::families::workholding::{
    ClampingPin, FixturePlate, JawFace, MachineVise, RestButton, StepBlock, StrapClamp, StrapForm, TSlotTable, VBlock, ViseBody,
    ViseHandle, ViseJaw, ViseJawPlate, ViseSpindle, ViseStyle, ViseSwivelBase, ZeroPointModule, ZeroPointPallet, ZeroPointSize,
};
use rrender_model::Rng;

const MM: f32 = 0.001;

fn vises(rng: &mut Rng) -> Vec<MachineVise> {
    let mut out = Vec::new();
    for (style, widths) in [(ViseStyle::Precision, [100.0, 125.0, 150.0, 160.0]), (ViseStyle::Heavy, [100.0, 125.0, 150.0, 200.0])] {
        for w in widths {
            out.push(MachineVise::new(style, w, rng));
        }
    }
    out
}

#[test]
fn vise_parts_meet_in_the_vise_frame() {
    let mut rng = Rng::new(3);
    for v in vises(&mut rng) {
        let at = format!("{v:?}");
        let t = v.plate_thickness_m();
        let fixed = v.fixed_plate_pose().transform_point3(Vec3::new(t, 0.0, 0.0));
        let moving = v.moving_plate_pose().transform_point3(Vec3::new(t, 0.0, 0.0));
        assert!(fixed.x.abs() < 1e-6 && moving.x.abs() < 1e-6, "{at}");
        let body = ViseBody { vise: v }.build(&mut rng).bounds();
        assert!(body.min.y.abs() < 0.4 * MM, "{at}: body bottom {}", body.min.y);
        assert!((body.max.x - v.front()).abs() < 0.6 * MM, "{at}: front {} vs {}", body.max.x, v.front());
        let jaw = ViseJaw { vise: v, fixed: false }.build(&mut rng).bounds();
        assert!((jaw.min.x - t).abs() < 0.6 * MM, "{at}: jaw face {}", jaw.min.x);
        assert!((jaw.max.y - v.top()).abs() < 0.6 * MM, "{at}: jaw top {}", jaw.max.y);
        if v.bolted_jaw {
            let fixed = ViseJaw { vise: v, fixed: true }.build(&mut rng).bounds();
            assert!((fixed.max.x + t).abs() < 0.6 * MM, "{at}: fixed jaw face {}", fixed.max.x);
        }
        let spindle = ViseSpindle { vise: v };
        let s = spindle.build(&mut rng).bounds();
        let nut_end = t + 0.94 * v.moving_length() + v.travel();
        assert!(s.min.x <= t + 0.1 * v.moving_length() && s.max.x > nut_end, "{at}: spindle {s:?}");
        assert!((s.max.x - (v.square_start() + v.square_length())).abs() < 0.5 * MM, "{at}");
        assert!(s.max.y < v.bed() && s.min.y > v.channel_floor(), "{at}: spindle in the channel");
        let base = ViseSwivelBase { vise: v };
        let (a, ..) = t_slot_profile(v.hold_down_bolt());
        assert!(base.slot_radius() + 0.5 * a * MM + 3.0 * MM < base.radius(), "{at}");
        let slots = v.hold_down_slots();
        assert!((slots[1].x - v.pivot().0.x).abs() < 1e-6 && (slots[1].y.abs() - base.slot_radius()).abs() < 1e-6, "{at}");
    }
}

#[test]
fn jaw_plates_and_handles_fit() {
    let mut rng = Rng::new(5);
    for v in vises(&mut rng) {
        for face in [JawFace::Smooth, JawFace::Serrated, JawFace::Grooved, JawFace::Stepped, JawFace::Soft] {
            let plate = ViseJawPlate::for_vise(&v, face);
            let b = plate.build(&mut rng).bounds();
            assert!(b.min.x.abs() < 0.3 * MM && (b.max.x - v.plate_thickness_m()).abs() < 0.3 * MM, "{face:?}: {b:?}");
            assert!((b.max.z - 0.5 * v.width()).abs() < 0.3 * MM && (b.max.y - v.jaw_height * MM).abs() < 0.3 * MM, "{face:?}: {b:?}");
            let holes = plate.screw_holes();
            let on_jaw = v.plate_screw_holes();
            for (p, q) in holes.iter().zip(on_jaw) {
                assert!((p.x + v.plate_bottom() - q.x).abs() < 1e-6 && (p.y.abs() - q.y.abs()).abs() < 1e-6, "{face:?}");
            }
            assert!(plate.counterbore_depth() < 0.7 * v.plate_thickness_m(), "{face:?}");
        }
        let handle = ViseHandle::for_vise(&v, &mut rng);
        assert!(handle.socket_depth() < v.square_length(), "{handle:?}");
        let b = handle.build(&mut rng).bounds();
        assert!(b.min.x.abs() < 0.5 * MM, "socket mouth {b:?}");
    }
}

#[test]
fn clamping_parts_fit_their_slots() {
    let mut rng = Rng::new(7);
    for d in [8.0f32, 10.0, 12.0, 16.0, 20.0] {
        let (a, b, c, h) = t_slot_profile(d);
        let bolt = TSlotBolt::new(d, 60.0);
        let (long, wide, k) = bolt.head();
        assert!(long < b * MM && wide < b * MM && wide > a * MM && k < c * MM, "M{d}: head in the slot");
        assert!(bolt.neck() < (h - c) * MM, "M{d}: neck");
        let part = bolt.build(&mut rng);
        let bb = part.bounds();
        assert!((bb.min.y + k).abs() < 0.2 * MM && (bb.max.y - 60.0 * MM).abs() < 0.5 * MM, "M{d}: {bb:?}");
        for form in [StrapForm::Flat, StrapForm::Forked, StrapForm::Gooseneck, StrapForm::Serrated] {
            let strap = StrapClamp::new(form, d, &mut rng);
            let (s0, s1) = strap.slot();
            assert!(s0 < 0.0 && s1 > 0.0, "{form:?}");
            let bb = strap.build(&mut rng).bounds();
            assert!(strap.nose().x < bb.max.x && (bb.min.y - strap.nose().y).abs() < 2.5 * MM, "{form:?}: {bb:?} nose {}", strap.nose());
        }
    }
    let table = TSlotTable { bolt: 16.0, slots: 4, pitch: 100.0, length: 400.0 };
    let bb = table.build(&mut rng).bounds();
    assert!((bb.max.y - table.top()).abs() < 1e-4 && (bb.max.x - 0.5 * table.width()).abs() < 1e-4, "{bb:?}");
    let block = StepBlock { steps: 4, rise: 12.0, tread: 20.0, width: 30.0, base: 24.0 };
    let treads = block.treads();
    let bb = block.build(&mut rng).bounds();
    assert!((bb.max.y - treads[3].2).abs() < 1e-4 && (bb.max.x - treads[3].1).abs() < 1e-4, "{bb:?}");
}

#[test]
fn zero_point_pins_reach_into_their_modules() {
    let mut rng = Rng::new(9);
    for size in [ZeroPointSize::Mini, ZeroPointSize::Standard, ZeroPointSize::Large] {
        let pin = ClampingPin { size, relieved: false };
        assert!(pin.length() < size.bore_depth(), "{size:?}");
        let bb = pin.build(&mut rng).bounds();
        assert!((bb.min.y + pin.length()).abs() < 0.2 * MM && (bb.max.x - 0.5 * size.pin() * MM).abs() < 0.1 * MM, "{size:?}: {bb:?}");
        let (screw, seat, longest) = pin.screw();
        assert!(seat < 0.0 && longest > 2.0 * screw * MM, "{size:?}");
        for (square, built_in) in [(false, false), (true, true)] {
            let module = ZeroPointModule { size, square, built_in };
            let bb = module.build(&mut rng).bounds();
            assert!((bb.max.y - module.top()).abs() < 0.3 * MM, "{size:?}: top {bb:?}");
        }
        for pins in [(1, 1), (2, 1), (2, 2)] {
            let pallet = ZeroPointPallet::new(size, pins, &mut rng);
            let outline = pallet.outline();
            let positions = pallet.pin_positions();
            assert_eq!(positions.len() as u32, pins.0 * pins.1);
            let (spacing, _) = size.spacing();
            if pins.0 == 2 {
                assert!((positions[1].x - positions[0].x - spacing * MM).abs() < 1e-5, "{positions:?}");
            }
            for p in &positions {
                assert!(p.x.abs() + 0.5 * size.module() * MM <= 0.5 * outline.x + 1e-4, "{size:?} {pins:?}: module over the edge");
            }
        }
    }
}

#[test]
fn plates_and_locators_match_their_interfaces() {
    let mut rng = Rng::new(11);
    for _ in 0..6 {
        let plate = FixturePlate::sample(&mut rng);
        let bb = plate.build(&mut rng).bounds();
        let size = plate.size();
        assert!(
            (bb.max.x - 0.5 * size.x).abs() < 1e-4 && (bb.max.z - 0.5 * size.y).abs() < 1e-4 && (bb.max.y - plate.top()).abs() < 1e-4,
            "{bb:?}"
        );
        for (c, _) in plate.holes() {
            assert!(c.x.abs() < 0.5 * size.x && c.y.abs() < 0.5 * size.y);
        }
        let button = RestButton::sample(&mut rng);
        let bb = button.build(&mut rng).bounds();
        assert!((bb.max.y - button.top()).abs() < 0.2 * MM, "{button:?}: {bb:?}");
        let vee = VBlock::sample(&mut rng);
        let d = 0.5 * vee.vee * MM;
        let axis = vee.axis_height(d);
        assert!(axis > vee.apex() && axis < vee.height * MM + 0.5 * d, "{vee:?}");
        if vee.locator {
            let (_, screws, _, _, _) = vee.fastening();
            for s in screws {
                assert!(s.x.abs() > 0.5 * vee.vee * MM, "{vee:?}: screw through the vee");
            }
        }
    }
    let _ = Vec2::ZERO;
}
