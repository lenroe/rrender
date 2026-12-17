use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;

use super::board::{self, BoardDesign, BoardEdge, Comp};
use crate::assemblies::fasteners::{self, Fasteners};
use crate::assembly::{Assembly, AssemblyKind, Dressing};
use crate::cabling::{Cable, CableExit, End, Lay, Via, bundle, layout};
use crate::detail::Detail;
use crate::families::electrical::AxialFan;
use crate::families::electronics::{BgaIc, BoardHeatsink, HeaderStyle, OnBoard, PinHeader, SmdIc};
use crate::families::screws::{Coating, MachineForm};
use crate::metric::{self, MM, Metric};

pub const KIND: AssemblyKind = AssemblyKind {
    name: "fan_heatsink",
    description: "Fan and heat sink unit: finned heat sink, axial fan on top and its screws, alone or on a board's processor",
    generate: fan_heatsink,
};

fn unit(a: &mut Assembly, at: Affine3A, after: &[usize], side: u32, rng: &mut Rng) -> (Vec<usize>, AxialFan, Affine3A) {
    let fan = AxialFan::side(side, rng);
    let sink = BoardHeatsink::for_fan(side as f32, rng);
    let (_, depth) = fan.frame();
    let sink_part = a.part(sink.build(rng));
    let s = a.place(sink_part, at, after);
    let fan_part = a.part(fan.build(rng));
    let top = sink.size.y;
    let fan_at = at * Affine3A::from_translation(Vec3::Y * top);
    let f = a.place(fan_part, fan_at, &[s]);
    let size = Metric::of(if fan.hole_diameter() < 4.0 * MM { 3.0 } else { 4.0 });
    let kit = Fasteners::new(*rng.choose(&[Coating::Zinc, Coating::BlackOxide, Coating::Stainless]), Detail::Full);
    let length = metric::lengths(depth / MM + 2.0, depth / MM + 6.0).first().copied().unwrap_or(depth / MM + 4.0);
    let screw_part = kit.machine_screw(a, rng, MachineForm::CrossPan, size, length);
    let mut members = vec![s, f];
    for h in sink.fan_holes() {
        members.push(fasteners::place(a, 0, screw_part, at * Affine3A::from_translation(h + Vec3::Y * depth), &[f]));
    }
    (members, fan, fan_at)
}

fn housing(fan: &AxialFan) -> PinHeader {
    PinHeader {
        style: HeaderStyle::Female,
        pitch: 2.54 * MM,
        rows: 1,
        pins: fan.lead_colors().len() as u32,
        angled: false,
        color: Vec3::splat(0.85),
    }
}

fn leads(a: &mut Assembly, fan: &AxialFan, fan_at: Affine3A, spine: &[Vec3], needs: &[usize], lay: &Lay, rng: &mut Rng) {
    let exits: Vec<_> = fan.cable_exits().into_iter().map(|e| e.placed(fan_at)).collect();
    let up = fan_at.transform_vector3(Vec3::Y);
    let mut part = crate::Part::new("dressing", format!("Fan leads, {}", exits.len()));
    for ((path, exit), color) in bundle::leads(&exits, spine, up, lay, rng).iter().zip(&exits).zip(fan.lead_colors()) {
        Cable::lead(exit.diameter, color).add(&mut part, path, up, rng);
    }
    a.dress(Dressing::new(part, needs));
}

fn lead_start(fan: &AxialFan, fan_at: Affine3A) -> End {
    let exits = fan.cable_exits();
    let mid = exits.iter().map(|e| e.point()).sum::<Vec3>() / exits.len() as f32;
    End::new(fan_at.transform_point3(mid), fan_at.transform_vector3(Vec3::X))
}

pub fn fan_heatsink(rng: &mut Rng) -> Assembly {
    let side = *rng.choose(&[40, 40, 60, 80]);
    let lay = Lay::sample(Vec3::NEG_Y, rng).with_floor(0.0);
    if rng.chance(0.55) {
        let mut a = Assembly::new("fan_heatsink", format!("Fan heat sink {side} mm"));
        let (members, fan, fan_at) = unit(&mut a, Affine3A::IDENTITY, &[], side, rng);
        let bunch = Cable::lead(3.0 * MM, Vec3::ZERO);
        let rest = lay.with_floor(1.2 * MM);
        let spine = layout::hang(lead_start(&fan, fan_at), rng.range(&(0.12..0.3)), &bunch, &rest, rng);
        leads(&mut a, &fan, fan_at, &spine, &[members[1]], &lay, rng);
        let tip = CableExit::at_end(&spine, fan_at.transform_vector3(Vec3::Y), 1.3 * MM);
        let own = CableExit::framed(Vec3::ZERO, Vec3::NEG_Y, Vec3::X, 1.3 * MM);
        let h = a.part(housing(&fan).build(rng));
        fasteners::place(&mut a, 0, h, tip.mate(&own, 0.0), &[members[1]]);
        return a;
    }
    let s = side as f32 * MM;
    let size = Vec2::new((s + rng.range(&(30.0..70.0)) * MM).max(70.0 * MM), (s + rng.range(&(20.0..50.0)) * MM).max(55.0 * MM));
    let mut d = BoardDesign::new(size, 4.0 * MM, rng);
    let ic = if rng.chance(0.6) {
        Comp::Bga(BgaIc::of(rng.choose(&["BGA-256 17×17", "BGA-324 19×19", "BGA-484 23×23", "BGA-676 27×27"]), rng))
    } else {
        Comp::Smd(SmdIc::of(rng.choose(&["LQFP-144", "LQFP-176", "PQFP-80"]), rng))
    };
    let ic_height = ic.on().height();
    let ic = d.line(ic);
    let center = Vec2::new(rng.range(&(-0.1..0.1)) * size.x, 0.0);
    let Some(cpu) = d.put(ic, center, 0, 1.0 * MM) else { unreachable!("an empty board takes its processor") };
    let cap = d.line(Comp::Chip(crate::families::electronics::ChipPassive::capacitor("0402", rng)));
    d.hug(cpu, cap, 8);
    d.keep_out(center - Vec2::splat(0.5 * s + 0.5 * MM), center + Vec2::splat(0.5 * s + 0.5 * MM));
    let mut header = PinHeader::male(1, 3, rng);
    header.color = Vec3::splat(0.75);
    let fan_header = d.line(Comp::Header(header));
    d.put_edge(fan_header, BoardEdge::Back, 0.35, -2.0 * MM, 0.5 * MM);
    board::fill_passives(&mut d, rng.count(&(10..30)), rng);
    board::indicators(&mut d, BoardEdge::Front, rng);
    d.what = "processor".into();
    d.label();
    let mut a = Assembly::new("fan_heatsink", format!("Fan heat sink {side} mm on a {:.0}×{:.0} mm board", size.x / MM, size.y / MM));
    let (_, members) = d.add_to(&mut a, Affine3A::IDENTITY, 0, &[], rng);
    let on_chip = d.placed[cpu].at * Affine3A::from_translation(Vec3::Y * ic_height);
    let (unit_members, fan, fan_at) = unit(&mut a, on_chip, &[members[cpu]], side, rng);
    let Some(header) = d.placed.iter().position(|p| p.item == fan_header) else { return a };
    let h = housing(&fan);
    let seat = d.placed[header].at
        * Affine3A::from_translation(Vec3::new(0.0, 2.5 * MM + h.height(), 0.0))
        * Affine3A::from_rotation_z(std::f32::consts::PI);
    let hp = a.part(h.build(rng));
    let hm = fasteners::place(&mut a, 0, hp, seat, &[members[header], unit_members[1]]);
    let back = seat.transform_point3(Vec3::ZERO);
    let start = lead_start(&fan, fan_at);
    let out = start.at + start.dir * rng.range(&(8.0..14.0)) * MM;
    let via = [
        Via::at(out - Vec3::Y * 0.3 * (start.at.y - back.y)).room(Vec3::splat(1.5 * MM)),
        Via::at(Vec3::new(out.x, back.y + 4.0 * MM, back.z)).room(Vec3::new(2.0, 1.0, 1.5) * MM),
    ];
    let spine = layout::route(start, &via, End::new(back, Vec3::Y), &Cable::lead(3.0 * MM, Vec3::ZERO), &lay, rng);
    leads(&mut a, &fan, fan_at, &spine, &[unit_members[1], hm], &lay, rng);
    a
}
