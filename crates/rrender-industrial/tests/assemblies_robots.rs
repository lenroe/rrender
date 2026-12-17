use glam::Vec3;
use rrender_industrial::assemblies;
use rrender_industrial::assembly::Assembly;
use rrender_model::{JointKind, Rng};

mod common;

use common::member_bounds;

const MM: f32 = 0.001;

fn members_of<'a>(a: &'a Assembly, kind: &'a str) -> impl Iterator<Item = usize> + 'a {
    (0..a.members.len()).filter(move |&m| a.parts[a.members[m].part].kind == kind)
}

fn axes(a: &Assembly) -> String {
    a.articulation
        .joints
        .iter()
        .map(|j| match j.kind {
            JointKind::Revolute => 'R',
            JointKind::Prismatic => 'P',
            JointKind::Screw { .. } => 'S',
        })
        .collect()
}

#[test]
fn arms_are_serial_chains_that_end_at_the_tool_flange() {
    for (name, chain) in [("six_axis_robot", "RRRRRR"), ("cobot", "RRRRRR"), ("scara_robot", "RRPR")] {
        for seed in 0..3u64 {
            let a = assemblies::find(name).unwrap().generate(&mut Rng::new(seed));
            let at = format!("{name} seed {seed}");
            assert_eq!(axes(&a), chain, "{at}");
            let joints = &a.articulation.joints;
            assert_eq!(joints[0].parent, 0, "{at}: the first axis turns on the base");
            for pair in joints.windows(2) {
                assert_eq!(pair[1].parent, pair[0].child, "{at}: {} does not ride on {}", pair[1].name, pair[0].name);
            }
            let last = joints.last().unwrap().child;
            for kind in ["robot_flange", "tool_flange"] {
                let flange = members_of(&a, kind).next().unwrap_or_else(|| panic!("{at}: no {kind}"));
                assert_eq!(a.members[flange].link, last, "{at}: the {kind} is not on the last axis");
            }
        }
    }
}

#[test]
fn names_keep_the_case_of_the_tool_they_carry() {
    for name in ["six_axis_robot", "cobot", "scara_robot", "delta_robot", "tool_changer_effector"] {
        for seed in 0..3u64 {
            let a = assemblies::find(name).unwrap().generate(&mut Rng::new(seed));
            let thread = a.name.rsplit('-').next().unwrap();
            assert!(
                a.name.contains(" on ISO 9409-1-") && thread.starts_with('M') && !a.name.contains('ø'),
                "{name} seed {seed}: {}",
                a.name
            );
        }
    }
}

#[test]
fn delta_robots_carry_three_drives_a_third_of_a_turn_apart() {
    for seed in 0..4u64 {
        let a = assemblies::find("delta_robot").unwrap().generate(&mut Rng::new(seed));
        let motors: Vec<Vec3> = members_of(&a, "gearmotor").map(|m| a.members[m].at.translation.into()).collect();
        assert_eq!(motors.len(), 3, "{}", a.name);
        assert_eq!(members_of(&a, "delta_upper_arm").count(), 3, "{}", a.name);
        assert_eq!(members_of(&a, "delta_rod").count(), 6, "{}", a.name);
        let sides = [motors[0].distance(motors[1]), motors[1].distance(motors[2]), motors[2].distance(motors[0])];
        assert!(sides.iter().all(|s| (s - sides[0]).abs() < 0.05 * MM), "{}: drives {sides:?} apart", a.name);
        assert!(motors.iter().all(|p| (p.y - motors[0].y).abs() < 0.05 * MM), "{}: drives at different heights", a.name);
        let plate = member_bounds(&a, members_of(&a, "delta_plate").next().unwrap());
        assert!(plate.max.y < motors[0].y, "{}: the travelling plate is not under the drives", a.name);
    }
}

#[test]
fn gripper_fingers_stand_on_the_gripper_as_a_matched_pair() {
    for seed in 0..6u64 {
        let a = assemblies::find("gripper_effector").unwrap().generate(&mut Rng::new(seed));
        let gripper = member_bounds(&a, members_of(&a, "parallel_gripper").next().unwrap());
        let fingers: Vec<_> = members_of(&a, "gripper_finger").map(|m| member_bounds(&a, m)).collect();
        assert_eq!(fingers.len(), 2, "{}", a.name);
        let sizes = [fingers[0].max - fingers[0].min, fingers[1].max - fingers[1].min];
        assert!(sizes[0].distance(sizes[1]) < 0.05 * MM, "{}: fingers of {} and {}", a.name, sizes[0], sizes[1]);
        for f in &fingers {
            assert!((f.min.y - gripper.max.y).abs() < 0.05 * MM, "{}: a finger {} mm off the jaws", a.name, (f.min.y - gripper.max.y) / MM);
        }
        assert!(fingers[0].center().distance(fingers[1].center()) > 1.0 * MM, "{}: the fingers coincide", a.name);
        let off = (0.5 * (fingers[0].center() + fingers[1].center()) - gripper.center()).with_y(0.0);
        assert!(off.length() < 0.05 * (gripper.max - gripper.min).length(), "{}: the fingers are off centre by {off}", a.name);
    }
}

#[test]
fn suction_cups_sit_on_compensators_or_in_the_middle_of_the_plate() {
    for seed in 0..8u64 {
        let a = assemblies::find("vacuum_gripper").unwrap().generate(&mut Rng::new(seed));
        let plate = member_bounds(&a, members_of(&a, "cup_plate").next().unwrap());
        let cups: Vec<_> = members_of(&a, "suction_cup").map(|m| member_bounds(&a, m)).collect();
        let stems: Vec<_> = members_of(&a, "level_compensator").map(|m| member_bounds(&a, m)).collect();
        assert!(cups.len() == 2 || cups.len() == 3, "{}: {} cups", a.name, cups.len());
        assert_eq!(stems.len(), 2, "{}", a.name);
        assert!(cups.iter().all(|c| c.center().y > plate.max.y), "{}: a cup that is not beyond the plate", a.name);
        let coaxial = |c: &rrender_model::Aabb, s: &rrender_model::Aabb| (s.center() - c.center()).with_y(0.0).length() < 0.05 * MM;
        let sprung: Vec<_> = cups.iter().filter(|c| stems.iter().any(|s| coaxial(c, s) && s.max.y > c.min.y)).collect();
        assert_eq!(sprung.len(), 2, "{}: cups on compensators", a.name);
        assert!((sprung[0].max.y - sprung[1].max.y).abs() < 0.05 * MM, "{}: sprung lips in different planes", a.name);
        for c in cups.iter().filter(|c| !stems.iter().any(|s| coaxial(c, s))) {
            assert!(coaxial(c, &plate), "{}: a cup without a compensator away from the plate's middle", a.name);
        }
    }
}
