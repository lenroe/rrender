use rrender_industrial::assemblies;
use rrender_industrial::assembly::Assembly;
use rrender_model::Rng;

mod common;

use common::{assert_near, member_bounds};

const MM: f32 = 0.001;
const COMPONENTS: [&str; 17] = [
    "chip_passive",
    "small_discrete",
    "smd_ic",
    "bga_ic",
    "qfn_ic",
    "dip_ic",
    "axial_component",
    "electrolytic_capacitor",
    "film_capacitor",
    "tantalum_capacitor",
    "crystal",
    "inductor",
    "led",
    "trimmer",
    "pcb_relay",
    "transformer",
    "power_package",
];

fn members_of<'a>(a: &'a Assembly, kind: &'a str) -> impl Iterator<Item = usize> + 'a {
    (0..a.members.len()).filter(move |&m| a.parts[a.members[m].part].kind == kind)
}

#[test]
fn components_stand_on_their_boards() {
    for kind in assemblies::family("devices").unwrap() {
        for seed in 0..4u64 {
            let a = kind.generate(&mut Rng::new(seed));
            let Some(board) = members_of(&a, "circuit_board").next() else { continue };
            let b = member_bounds(&a, board);
            let mut seen = 0;
            for m in 0..a.members.len() {
                let part = &a.parts[a.members[m].part];
                if !COMPONENTS.contains(&part.kind) {
                    continue;
                }
                seen += 1;
                let c = member_bounds(&a, m);
                let at = format!("{} seed {seed}: {} ({})", kind.name, part.kind, part.name);
                let centre = c.center();
                assert!(centre.x > b.min.x && centre.x < b.max.x && centre.z > b.min.z && centre.z < b.max.z, "{at} beside the board");
                assert!(c.max.y > b.max.y, "{at} does not rise above the board");
                assert!(c.min.y > b.min.y - 4.0 * MM, "{at} hangs {} mm under the board", (b.min.y - c.min.y) / MM);
            }
            assert!(seen > 0, "{} seed {seed}: a board without components", kind.name);
        }
    }
}

#[test]
fn a_stepper_driver_module_has_its_standard_outline_and_rows() {
    for seed in 0..6u64 {
        let a = assemblies::find("stepstick_module").unwrap().generate(&mut Rng::new(seed));
        let board = members_of(&a, "circuit_board").next().unwrap();
        let b = member_bounds(&a, board);
        assert_near(b.max.x - b.min.x, 20.32 * MM, 1e-5, "0.8 in long");
        assert_near(b.max.z - b.min.z, 15.24 * MM, 1e-5, "0.6 in wide");
        let rows: Vec<f32> = members_of(&a, "pin_header").map(|m| member_bounds(&a, m).center().z).collect();
        let (lo, hi) = rows.iter().fold((f32::MAX, f32::MIN), |(l, h), &z| (l.min(z), h.max(z)));
        assert!(rows.len() == 2 || rows.len() == 4, "{}: {} headers", a.name, rows.len());
        assert_near(hi - lo, 12.7 * MM, 0.05 * MM, "rows 0.5 in apart");
        assert!(rows.iter().all(|&z| (z - lo).abs() < 0.05 * MM || (z - hi).abs() < 0.05 * MM), "{}: a header off its row", a.name);
        for m in members_of(&a, "pin_header") {
            assert!(member_bounds(&a, m).min.y < b.min.y, "{}: a header that does not reach under the board", a.name);
        }
    }
}

#[test]
fn power_supply_boards_rest_on_four_standoffs() {
    for name in ["open_frame_power_supply", "enclosed_power_supply"] {
        for seed in 0..6u64 {
            let a = assemblies::find(name).unwrap().generate(&mut Rng::new(seed));
            let at = format!("{name} seed {seed}");
            let board = member_bounds(&a, members_of(&a, "circuit_board").next().unwrap());
            if let Some(chassis) = members_of(&a, "chassis").next().map(|m| member_bounds(&a, m)) {
                assert!(board.min.x > chassis.min.x && board.max.x < chassis.max.x, "{at}: the board overhangs its chassis");
                assert!(board.min.z > chassis.min.z && board.max.z < chassis.max.z, "{at}: the board overhangs its chassis");
                assert!(board.min.y > chassis.min.y, "{at}: the board is under its chassis");
            } else {
                assert_eq!(name, "open_frame_power_supply", "{at}: no chassis");
            }
            let standoffs: Vec<_> = members_of(&a, "standoff").map(|m| member_bounds(&a, m)).collect();
            assert_eq!(standoffs.len(), 4, "{at}");
            for s in &standoffs {
                assert!(s.min.y < board.min.y && s.max.y > board.min.y - 0.05 * MM, "{at}: a standoff that does not reach the board");
                let c = s.center();
                assert!(
                    c.x > board.min.x && c.x < board.max.x && c.z > board.min.z && c.z < board.max.z,
                    "{at}: a standoff beside the board"
                );
            }
        }
    }
}

#[test]
fn a_fan_covers_its_heat_sink() {
    for seed in 0..6u64 {
        let a = assemblies::find("fan_heatsink").unwrap().generate(&mut Rng::new(seed));
        let fan = member_bounds(&a, members_of(&a, "axial_fan").next().unwrap());
        let sink = member_bounds(&a, members_of(&a, "board_heatsink").next().unwrap());
        assert!(fan.min.y >= sink.max.y - 0.05 * MM, "{}: the fan sinks {} mm into the fins", a.name, (sink.max.y - fan.min.y) / MM);
        assert!(fan.min.y <= sink.max.y + 1.0 * MM, "{}: the fan floats over the fins", a.name);
        let offset = fan.center() - sink.center();
        assert!(offset.x.abs() < 1.0 * MM && offset.z.abs() < 1.0 * MM, "{}: the fan is off centre by {offset}", a.name);
        assert_eq!(members_of(&a, "cross_pan_screw").count(), 4, "{}", a.name);
    }
}
