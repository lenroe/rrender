pub mod board;
mod cooling;
mod enclosure;
mod psu;
pub mod stepstick;

use rrender_model::Rng;

use crate::assembly::{Assembly, AssemblyKind};

pub const KINDS: &[AssemblyKind] = &[
    board::KIND,
    enclosure::KIND,
    psu::OPEN,
    psu::ENCLOSED,
    cooling::KIND,
    AssemblyKind {
        name: "stepstick_module",
        description: "Plug-in stepper driver module: board, pin headers, driver IC with heat sink, passives, trimmer",
        generate: stepstick_module,
    },
];

fn stepstick_module(rng: &mut Rng) -> Assembly {
    use crate::families::electronics::OnBoard;
    use glam::{Affine3A, Vec3};
    let driver =
        *rng.choose(&[stepstick::StepStickDriver::A4988, stepstick::StepStickDriver::Drv8825, stepstick::StepStickDriver::Tmc2209]);
    let mut module = stepstick::stepstick(driver, rng);
    if rng.chance(0.5) {
        module.kind = "stepstick_module";
        return module;
    }
    let socket = stepstick::stepstick_socket(rng);
    let seat = socket.height();
    let mut a = Assembly::new("stepstick_module", format!("{}, in its sockets", module.name));
    let sp = a.part(socket.build(rng));
    let rows: Vec<usize> =
        [-0.5, 0.5].iter().map(|&k| a.place(sp, Affine3A::from_translation(Vec3::Z * k * stepstick::ROWS), &[])).collect();
    a.insert(module, Affine3A::from_translation(Vec3::Y * seat), 0, &rows);
    a
}
