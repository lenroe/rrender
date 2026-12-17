use glam::{Affine3A, Vec3};
use rrender_model::Rng;

use crate::Part;
use crate::assembly::Assembly;
use crate::detail::{self, Detail};
use crate::families::nuts::{HexNut, NylonLockNut};
use crate::families::screws::{
    ButtonHeadScrew, CapScrew, Coating, CountersunkSocketScrew, HexBolt, MachineForm, MachineScrew, length_into, length_through,
};
use crate::families::washers::{PlainWasher, Series};
pub use crate::mesh::{along, screw_at};
use crate::metric::{self, MM, Metric};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Fasteners {
    pub coating: Coating,
    pub detail: Detail,
    pub torx: bool,
    pub knurled: bool,
    pub hex: bool,
}

#[derive(Clone, Copy, Debug)]
pub struct Stack {
    pub size: &'static Metric,
    pub grip: f32,
    pub length: f32,
    pub screw: usize,
    pub washer: Option<usize>,
    pub nut_washer: Option<usize>,
    pub nut: Option<usize>,
    washer_t: f32,
}

impl Fasteners {
    pub fn new(coating: Coating, detail: Detail) -> Self {
        Self { coating, detail, torx: false, knurled: false, hex: false }
    }

    pub fn sample(rng: &mut Rng, coatings: &[(Coating, f32)], detail: Detail) -> Self {
        Self::new(rng.weighted(coatings), detail)
    }

    #[must_use]
    pub fn with_coating(self, coating: Coating) -> Self {
        Self { coating, ..self }
    }

    pub fn part(&self, a: &mut Assembly, rng: &mut Rng, key: impl std::fmt::Display, build: impl FnOnce(&mut Rng) -> Part) -> usize {
        let detail = self.detail;
        a.part_keyed(format!("{key} {detail:?}"), || detail::scoped(detail, || build(rng)))
    }

    pub fn cap_screw(&self, a: &mut Assembly, rng: &mut Rng, size: &'static Metric, length: f32) -> usize {
        let spec = CapScrew { size, pitch: size.pitch, length, coating: self.coating, torx: self.torx, knurled: self.knurled };
        self.spec(a, rng, &spec, |s, d, rng| s.build_with(d, rng))
    }

    pub fn hex_bolt(&self, a: &mut Assembly, rng: &mut Rng, size: &'static Metric, length: f32, full_thread: bool) -> usize {
        let spec = HexBolt { size, pitch: size.pitch, length, full_thread, coating: self.coating };
        self.spec(a, rng, &spec, |s, d, rng| s.build_with(d, rng))
    }

    pub fn button_screw(&self, a: &mut Assembly, rng: &mut Rng, size: &'static Metric, length: f32) -> usize {
        let spec = ButtonHeadScrew { size, length, coating: self.coating, flanged: false };
        self.spec(a, rng, &spec, |s, d, rng| s.build_with(d, rng))
    }

    pub fn countersunk_screw(&self, a: &mut Assembly, rng: &mut Rng, size: &'static Metric, length: f32) -> usize {
        let spec = CountersunkSocketScrew { size, length, coating: self.coating };
        self.spec(a, rng, &spec, |s, d, rng| s.build_with(d, rng))
    }

    pub fn machine_screw(&self, a: &mut Assembly, rng: &mut Rng, form: MachineForm, size: &'static Metric, length: f32) -> usize {
        let (coating, detail) = (self.coating, self.detail);
        a.part_keyed(format!("machine screw {form:?} {} {length} {coating:?} {detail:?}", size.name()), || {
            let mut s = MachineScrew::sample(form, rng);
            (s.size, s.length, s.coating) = (size, length, coating);
            s.build_with(detail, rng)
        })
    }

    pub fn nut(&self, a: &mut Assembly, rng: &mut Rng, size: &'static Metric) -> usize {
        let spec = HexNut { size, pitch: size.pitch, din: false, washer_face: false, coating: self.coating };
        self.spec(a, rng, &spec, |s, d, rng| s.build_with(d, rng))
    }

    pub fn lock_nut(&self, a: &mut Assembly, rng: &mut Rng, size: &'static Metric) -> usize {
        let spec = NylonLockNut { size, pitch: size.pitch, thin: false, coating: self.coating };
        self.spec(a, rng, &spec, |s, d, rng| s.build_with(d, rng))
    }

    pub fn washer(&self, a: &mut Assembly, rng: &mut Rng, size: &'static Metric) -> usize {
        let spec = PlainWasher::new(Series::Normal, size, self.coating);
        a.part_keyed(format!("{spec:?}"), || spec.build(rng))
    }

    pub fn washer_thickness(size: &'static Metric) -> f32 {
        PlainWasher::new(Series::Normal, size, Coating::Zinc).thickness()
    }

    fn spec<S: std::fmt::Debug>(
        &self,
        a: &mut Assembly,
        rng: &mut Rng,
        spec: &S,
        build: impl FnOnce(&S, Detail, &mut Rng) -> Part,
    ) -> usize {
        let detail = self.detail;
        a.part_keyed(format!("{spec:?} {detail:?}"), || build(spec, detail, rng))
    }

    pub fn tapped(&self, a: &mut Assembly, rng: &mut Rng, size: &'static Metric, grip: f32, depth: f32, washer: bool) -> Stack {
        let washer_t = Self::washer_thickness(size);
        let length = length_in(size, grip + if washer { washer_t } else { 0.0 }, depth);
        let screw = self.screw(a, rng, size, length);
        let washer = washer.then(|| self.washer(a, rng, size));
        Stack { size, grip, length, screw, washer, nut_washer: None, nut: None, washer_t }
    }

    pub fn screw(&self, a: &mut Assembly, rng: &mut Rng, size: &'static Metric, length: f32) -> usize {
        if self.hex { self.hex_bolt(a, rng, size, length, true) } else { self.cap_screw(a, rng, size, length) }
    }

    pub fn through(&self, a: &mut Assembly, rng: &mut Rng, size: &'static Metric, grip: f32, washers: bool) -> Stack {
        let washer_t = Self::washer_thickness(size);
        let length = length_through(size, grip + if washers { 2.0 * washer_t } else { 0.0 }, size.nut_height());
        let screw = if self.hex { self.hex_bolt(a, rng, size, length, false) } else { self.cap_screw(a, rng, size, length) };
        let washer = washers.then(|| self.washer(a, rng, size));
        let nut = self.nut(a, rng, size);
        Stack { size, grip, length, screw, washer, nut_washer: washer, nut: Some(nut), washer_t }
    }
}

impl Stack {
    pub fn place(&self, a: &mut Assembly, link: usize, seat: Vec3, into: Vec3, after: &[usize]) -> Vec<usize> {
        let into = into.normalize();
        let mut members = Vec::with_capacity(4);
        let mut deps = after.to_vec();
        let mut put = |a: &mut Assembly, part: usize, at: Affine3A, deps: &mut Vec<usize>| {
            let m = place(a, link, part, at, deps);
            *deps = vec![m];
            members.push(m);
        };
        let mut head = seat;
        if let Some(w) = self.washer {
            put(a, w, along(seat, -into), &mut deps);
            head -= into * self.washer_t;
        }
        put(a, self.screw, screw_at(head, into), &mut deps);
        let mut face = seat + into * self.grip;
        if let Some(w) = self.nut_washer {
            put(a, w, along(face, into), &mut deps);
            face += into * self.washer_t;
        }
        if let Some(n) = self.nut {
            put(a, n, along(face, into), &mut deps);
        }
        members
    }

    pub fn place_all(&self, a: &mut Assembly, link: usize, seats: &[Vec3], into: Vec3, after: &[usize]) -> Vec<Vec<usize>> {
        seats.iter().map(|&s| self.place(a, link, s, into, after)).collect()
    }
}

pub fn place(a: &mut Assembly, link: usize, part: usize, at: Affine3A, after: &[usize]) -> usize {
    let m = a.place_on(link, part, at, after);
    a.uncollided(m);
    m
}

pub fn place_on_member(a: &mut Assembly, (host, link): (usize, usize), part: usize, at: Affine3A, after: &[usize]) -> usize {
    let m = a.place_on_member(host, link, part, at, after);
    a.uncollided(m);
    m
}

pub fn place_all(a: &mut Assembly, link: usize, part: usize, frames: &[Affine3A], after: &[usize]) -> Vec<usize> {
    frames.iter().map(|&at| place(a, link, part, at, after)).collect()
}

pub fn length_in(size: &Metric, grip: f32, depth: f32) -> f32 {
    let want = length_into(size, grip, 1.5);
    let room = (grip + depth) / MM + 1e-3;
    if want <= room {
        return want;
    }
    metric::lengths(grip / MM + 0.8 * size.d, room).last().copied().unwrap_or(room.floor())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn kits_build_each_spec_once() {
        let mut a = Assembly::new("test", "kit");
        let mut rng = Rng::new(3);
        let kit = Fasteners::sample(&mut rng, &[(Coating::BlackOxide, 3.0), (Coating::Zinc, 1.0)], Detail::Hidden);
        let m5 = Metric::of(5.0);
        let (s1, s2) = (kit.cap_screw(&mut a, &mut rng, m5, 16.0), kit.cap_screw(&mut a, &mut rng, m5, 16.0));
        assert_eq!(s1, s2);
        let full = Fasteners { detail: Detail::Full, ..kit };
        let s3 = full.cap_screw(&mut a, &mut rng, m5, 16.0);
        assert_ne!(s1, s3, "levels of detail are separate parts");
        assert!(a.parts[s1].triangle_count() < a.parts[s3].triangle_count());
        let plain = Fasteners { detail: Detail::Plain, ..kit };
        let s4 = plain.cap_screw(&mut a, &mut rng, m5, 16.0);
        assert!(a.parts[s4].triangle_count() < a.parts[s3].triangle_count());
        let zinc = kit.with_coating(Coating::Zinc);
        assert_ne!(zinc.nut(&mut a, &mut rng, m5), kit.with_coating(Coating::Stainless).nut(&mut a, &mut rng, m5));
        let t = kit.part(&mut a, &mut rng, "tee", |_| Part::new("t", "t"));
        assert_eq!(kit.part(&mut a, &mut rng, "tee", |_| unreachable!()), t);
        for p in [
            kit.hex_bolt(&mut a, &mut rng, m5, 20.0, true),
            kit.button_screw(&mut a, &mut rng, m5, 10.0),
            kit.countersunk_screw(&mut a, &mut rng, m5, 12.0),
            kit.machine_screw(&mut a, &mut rng, MachineForm::CrossPan, Metric::of(4.0), 10.0),
            kit.lock_nut(&mut a, &mut rng, m5),
            kit.washer(&mut a, &mut rng, m5),
        ] {
            assert!(a.parts[p].triangle_count() > 0);
        }
    }

    #[test]
    fn stacks_clamp_their_grip() {
        let mut a = Assembly::new("test", "stack");
        let mut rng = Rng::new(1);
        let base = a.part(Part::new("plate", "plate"));
        let plate = a.place(base, Affine3A::IDENTITY, &[]);
        let kit = Fasteners { hex: true, ..Fasteners::new(Coating::Zinc, Detail::Full) };
        let m8 = Metric::of(8.0);
        let stack = kit.through(&mut a, &mut rng, m8, 0.02, true);
        let wt = Fasteners::washer_thickness(m8);
        assert!(stack.length * MM >= 0.02 + 2.0 * wt + m8.nut_height() + 2.0 * m8.pitch * MM);
        let members = stack.place(&mut a, 0, Vec3::new(0.0, 0.02, 0.0), Vec3::NEG_Y, &[plate]);
        assert_eq!(members.len(), 4);
        assert_eq!(a.members[members[1]].after, vec![members[0]]);
        let screw = a.members[members[1]].at;
        assert!((screw.translation.y - (0.02 + wt)).abs() < 1e-6);
        let nut = a.members[members[3]].at;
        assert!((nut.translation.y + wt).abs() < 1e-6 && nut.transform_vector3(Vec3::Y).abs_diff_eq(Vec3::NEG_Y, 1e-6));
        assert!(members.iter().all(|&m| a.members[m].hulls.as_ref().is_some_and(Vec::is_empty)));
        a.validate().unwrap();

        let tapped = kit.tapped(&mut a, &mut rng, m8, 0.01, 0.016, false);
        assert!(tapped.nut.is_none() && tapped.washer.is_none());
        assert!(tapped.length * MM <= 0.01 + 0.016 && tapped.length * MM >= 0.01 + 0.8 * 0.008);
    }

    #[test]
    fn lengths_in_tapped_holes_engage_without_bottoming_out() {
        let m6 = Metric::of(6.0);
        assert_eq!(length_in(m6, 0.01, 0.02), 20.0);
        assert_eq!(length_in(m6, 0.01, 0.006), 16.0);
        assert_eq!(length_in(m6, 0.0, 0.001), 1.0);
    }
}
