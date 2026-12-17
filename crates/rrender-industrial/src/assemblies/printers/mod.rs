pub mod corexy;
pub mod head;
mod parts;
pub(crate) use parts::stepper_exit;
pub mod slinger;
mod wiring;

use glam::{Affine3A, Vec3};
use rrender_model::Rng;

use crate::Part;
use crate::assemblies::fasteners::{self, Fasteners, along, screw_at};
use crate::assembly::{Assembly, AssemblyKind, Dressing};
use crate::cabling::{Cable, Lay};
use crate::detail::{self, Detail};
use crate::families::housings::VSlotProfile;
use crate::families::housings::{SlotSystem, TNut};
use crate::families::nuts::NylonLockNut;
use crate::families::screws::{Coating, length_through};
use crate::families::transmission::SetScrewSeat;
use crate::mesh::basis;
use crate::metric::Metric;

pub const KINDS: &[AssemblyKind] = &[
    AssemblyKind {
        name: "bed_slinger_printer",
        description: "i3-style 3D printer: bed moving on Y, gantry on Z lead screws; V-groove profile or smooth-rod frame",
        generate: slinger::bed_slinger,
    },
    AssemblyKind {
        name: "corexy_printer",
        description: "CoreXY box 3D printer: crossed belts, head on rail or rods, bed on Z screws; open or enclosed",
        generate: corexy::corexy,
    },
    AssemblyKind {
        name: "print_head",
        description: "3D printer print head: carriage (wheels, bushings or rail block), hotend, fans, duct, extruder",
        generate: head::print_head,
    },
];

pub(crate) struct Kit<'r> {
    pub a: Assembly,
    pub rng: &'r mut Rng,
    pub fasteners: Fasteners,
    pub lay: Lay,
    pub cables: wiring::Cables,
    pub wires: Vec<wiring::Wire>,
}

impl<'r> Kit<'r> {
    pub fn new(kind: &'static str, name: impl Into<String>, rng: &'r mut Rng) -> Self {
        let fasteners =
            Fasteners::sample(rng, &[(Coating::BlackOxide, 6.0), (Coating::Stainless, 2.0), (Coating::Zinc, 2.0)], Detail::Hidden);
        let lay = Lay::sample(Vec3::NEG_Y, rng);
        let lay = Lay::new(0.8 * lay.tidiness, Vec3::NEG_Y).with_floor(0.0);
        let cables = wiring::Cables::sample(rng);
        Self { a: Assembly::new(kind, name), rng, fasteners, lay, cables, wires: Vec::new() }
    }

    pub fn part(&mut self, key: impl Into<String>, build: impl FnOnce(&mut Rng) -> Part) -> usize {
        let rng = &mut *self.rng;
        self.a.part_keyed(key, || detail::scoped(Detail::Hidden, || build(rng)))
    }

    pub fn put(
        &mut self,
        link: usize,
        key: impl Into<String>,
        build: impl FnOnce(&mut Rng) -> Part,
        at: Affine3A,
        after: &[usize],
    ) -> usize {
        let p = self.part(key, build);
        self.a.place_on(link, p, at, after)
    }

    pub fn small(
        &mut self,
        link: usize,
        key: impl Into<String>,
        build: impl FnOnce(&mut Rng) -> Part,
        at: Affine3A,
        after: &[usize],
    ) -> usize {
        let m = self.put(link, key, build, at, after);
        self.a.uncollided(m);
        m
    }

    pub fn boxed(
        &mut self,
        link: usize,
        key: impl Into<String>,
        build: impl FnOnce(&mut Rng) -> Part,
        at: Affine3A,
        after: &[usize],
    ) -> usize {
        let m = self.put(link, key, build, at, after);
        self.a.collide_box(m);
        m
    }

    pub fn cap_screw(&mut self, link: usize, d: f32, length: f32, head: Vec3, dir: Vec3, after: &[usize]) -> usize {
        let p = self.fasteners.cap_screw(&mut self.a, self.rng, Metric::of(d), length);
        fasteners::place(&mut self.a, link, p, screw_at(head, dir), after)
    }

    pub fn button_screw(&mut self, link: usize, d: f32, length: f32, head: Vec3, dir: Vec3, after: &[usize]) -> usize {
        let p = self.fasteners.button_screw(&mut self.a, self.rng, Metric::of(d), length);
        fasteners::place(&mut self.a, link, p, screw_at(head, dir), after)
    }

    pub fn countersunk_screw(&mut self, link: usize, d: f32, length: f32, head: Vec3, dir: Vec3, after: &[usize]) -> usize {
        let p = self.fasteners.countersunk_screw(&mut self.a, self.rng, Metric::of(d), length);
        fasteners::place(&mut self.a, link, p, screw_at(head, dir), after)
    }

    pub fn set_screw(&mut self, seat: &SetScrewSeat) -> (usize, Affine3A) {
        let (spec, at) = seat.screw();
        (self.part(format!("{spec:?}"), |rng| spec.build(rng)), at)
    }

    pub fn lock_nut(&mut self, link: usize, d: f32, face: Vec3, dir: Vec3, after: &[usize]) -> usize {
        let coating = if self.fasteners.coating == Coating::Stainless { Coating::Stainless } else { Coating::Zinc };
        let p = self.fasteners.with_coating(coating).lock_nut(&mut self.a, self.rng, Metric::of(d));
        fasteners::place(&mut self.a, link, p, along(face, dir), after)
    }

    pub fn t_nut(&mut self, link: usize, d: f32, at: Vec3, out: Vec3, slot: Vec3, after: &[usize]) -> usize {
        let p = self.fasteners.part(&mut self.a, self.rng, format!("tnut M{d}"), |rng| {
            let mut nut = TNut::for_thread(SlotSystem::series(20.0).expect("20 mm slot system"), d, rng).expect("slot 6 takes M3–M5");
            nut.roll_in = false;
            nut.build(rng)
        });
        fasteners::place(&mut self.a, link, p, basis(slot, out, at), after)
    }

    pub fn profile(&mut self, link: usize, spec: &VSlotProfile, from: Vec3, dir: Vec3, up: Vec3, after: &[usize]) -> usize {
        let key = format!("vslot {:?} {:.5} {}", spec.modules, spec.length, spec.black);
        let s = *spec;
        let x = up.cross(dir);
        self.put(link, key, |rng| s.build(rng), basis(x, up, from), after)
    }

    pub fn dress(&mut self, link: usize, cable: &Cable, path: &[Vec3], needs: &[usize], unless: &[usize]) -> usize {
        let part = cable.laid(path, Vec3::Y, self.rng);
        self.a.dress(Dressing::new(part, needs).unless(unless).on_link(link))
    }

    pub fn finish(self) -> Assembly {
        self.a
    }
}

pub(crate) fn bolt_length(d: f32, grip: f32) -> f32 {
    let size = Metric::of(d);
    let nut = NylonLockNut { size, pitch: size.pitch, thin: false, coating: Coating::Zinc };
    length_through(size, grip, nut.height())
}
