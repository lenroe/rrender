use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use super::board::{BoardDesign, BoardEdge, Comp, add_sink};
use crate::assemblies::fasteners::{self, Fasteners, screw_at};
use crate::assembly::{Assembly, AssemblyKind, Dressing};
use crate::cabling::kinds::WIRE_COLORS;
use crate::cabling::{Cable, End, Lay, layout};
use crate::detail::Detail;
use crate::families::electronics::{
    Axial, AxialStyle, BoardHeatsink, DipIc, Electrolytic, FilmCapacitor, Inductor, InductorStyle, Led, LedPackage, PcbTerminal,
    PowerPackage, PowerStyle, SmallDiscrete, SmallStyle, SmdIc, TerminalStyle, Transformer, TransformerStyle, Trimmer, TrimmerStyle,
};
use crate::families::pins::Standoff;
use crate::families::screws::{Coating, MachineForm, MachineScrew};
use crate::mesh::{circle_at, cuboid, plate_xz, rounded_rect};
use crate::metric::{MM, Metric};
use crate::{Part, finish, hull};

pub const OPEN: AssemblyKind = AssemblyKind {
    name: "open_frame_power_supply",
    description: "Open-frame switched-mode power supply: the populated board on standoffs, bare or on a sheet-metal chassis",
    generate: open_frame_psu,
};

pub const ENCLOSED: AssemblyKind = AssemblyKind {
    name: "enclosed_power_supply",
    description: "Enclosed power supply: aluminium base, insulating sheet, board, perforated steel cover, barrier terminal strip",
    generate: enclosed_psu,
};

fn psu_board(size: Vec2, strip: bool, rng: &mut Rng) -> BoardDesign {
    let mut d = BoardDesign::new(size, 4.0 * MM, rng);
    let x = |f: f32| f * size.x;
    let (zone_in, zone_pri, zone_tr, zone_sec) =
        (Vec2::new(x(-0.36), 0.0), Vec2::new(x(-0.14), 0.0), Vec2::new(x(0.06), 0.0), Vec2::new(x(0.3), 0.0));
    let r = 0.3 * size.y;
    if strip {
        let t = d.line(Comp::Terminal(PcbTerminal::barrier(((size.y - 8.0 * MM) / (9.5 * MM)).floor().clamp(5.0, 9.0) as u32, rng)));
        d.put_edge(t, BoardEdge::Left, 0.0, 1.0 * MM, 0.5 * MM);
    } else {
        let mut input = PcbTerminal::new(TerminalStyle::Screw, rng);
        input.poles = 3;
        input.pitch = 5.08 * MM;
        let input = d.line(Comp::Terminal(input));
        d.put_edge(input, BoardEdge::Left, rng.range(&(-0.3..0.3)), 0.0, 0.8 * MM);
        let mut output = PcbTerminal::new(TerminalStyle::Screw, rng);
        output.poles = *rng.choose(&[2, 2, 4]);
        output.pitch = 5.08 * MM;
        let output = d.line(Comp::Terminal(output));
        d.put_edge(output, BoardEdge::Right, rng.range(&(-0.3..0.3)), 0.0, 0.8 * MM);
    }
    let ferrite = d.line(Comp::Transformer(Transformer::new(TransformerStyle::Ferrite, rng)));
    d.put_near(rng, ferrite, zone_tr, 0.4 * r, 2.0 * MM, None);
    let bulk = if size.y > 70.0 * MM && rng.chance(0.6) {
        Electrolytic::snap_in(*rng.choose(&[22.0, 25.0]), rng)
    } else {
        Electrolytic::radial(*rng.choose(&[12.5, 16.0, 18.0]), *rng.choose(&[20.0, 25.0, 31.5]), rng)
    };
    let bulk = d.line(Comp::Electrolytic(bulk));
    d.put_near(rng, bulk, zone_pri, r, 1.5 * MM, None);
    let sink_style = rng.chance(0.5);
    for (zone, style) in [
        (zone_pri, *rng.choose(&[PowerStyle::To220, PowerStyle::To220Full, PowerStyle::To247])),
        (zone_sec, *rng.choose(&[PowerStyle::To220, PowerStyle::To220Full])),
    ] {
        let mut p = PowerPackage::new(style, rng);
        p.standoff = rng.range(&(2.0..4.0)) * MM;
        let sink = if sink_style { BoardHeatsink::extruded(rng) } else { BoardHeatsink::stamped(rng) };
        let item = d.line(Comp::Power(p.clone()));
        if let Some(pp) = d.put_near(rng, item, zone + Vec2::Y * 0.3 * size.y, r, 1.0 * MM + sink.size.z, None) {
            add_sink(&mut d, pp, &p, sink, rng);
        }
    }
    let fuse = d.line(Comp::Axial(Axial::new(AxialStyle::Fuse, rng)));
    d.put_near(rng, fuse, zone_in, r, 1.0 * MM, None);
    let x2 = d.line(Comp::Film(FilmCapacitor::boxed(*rng.choose(&[15.0, 22.5]), rng)));
    d.put_near(rng, x2, zone_in, r, 1.0 * MM, None);
    let choke = d.line(Comp::Inductor(Inductor::new(InductorStyle::CommonMode, rng)));
    d.put_near(rng, choke, zone_in, r, 1.0 * MM, None);
    let diode = d.line(Comp::Axial(Axial::new(AxialStyle::Diode { large: rng.chance(0.4) }, rng)));
    for _ in 0..4 {
        d.put_near(rng, diode, (zone_in + zone_pri) * 0.5, r, 0.8 * MM, None);
    }
    let controller = d.line(if rng.chance(0.5) { Comp::Dip(DipIc::pins(8, 7.62 * MM, rng)) } else { Comp::Smd(SmdIc::of("SOIC-8", rng)) });
    d.put_near(rng, controller, zone_pri - Vec2::Y * 0.25 * size.y, r, 1.0 * MM, None);
    let opto = d.line(Comp::Dip(DipIc::pins(8, 7.62 * MM, rng)));
    d.put_near(rng, opto, (zone_pri + zone_tr) * 0.5 - Vec2::Y * 0.3 * size.y, r, 1.0 * MM, None);
    let y_cap = d.line(Comp::Film(FilmCapacitor::disc(rng)));
    for _ in 0..rng.count(&(1..3)) {
        d.put_near(rng, y_cap, zone_tr + Vec2::Y * 0.35 * size.y, r, 1.0 * MM, None);
    }
    let out_cap = d.line(Comp::Electrolytic(Electrolytic::radial(*rng.choose(&[8.0, 10.0, 12.5]), *rng.choose(&[16.0, 20.0, 25.0]), rng)));
    for _ in 0..rng.count(&(2..5)) {
        d.put_near(rng, out_cap, zone_sec, r, 0.8 * MM, None);
    }
    let out_l = d.line(Comp::Inductor(Inductor::new(InductorStyle::Drum, rng)));
    d.put_near(rng, out_l, zone_sec, r, 0.8 * MM, None);
    let shunt = d.line(Comp::Small(SmallDiscrete::new(SmallStyle::To92 { spread: false }, rng)));
    d.put_near(rng, shunt, zone_sec - Vec2::Y * 0.3 * size.y, r, 0.8 * MM, None);
    let user = if strip { Vec2::new(x(-0.38), 0.0) } else { Vec2::new(x(0.4), 0.0) };
    let trim = d.line(Comp::Trimmer(Trimmer::new(*rng.choose(&[TrimmerStyle::Square, TrimmerStyle::MultiTurn]), rng)));
    d.put_near(rng, trim, user, r, 0.8 * MM, None);
    let led = d.line(Comp::Led(Led::new(LedPackage::Round(*rng.choose(&[3.0, 5.0]) * MM), rng)));
    d.put_near(rng, led, user, r, 0.8 * MM, None);
    let res = [
        d.line(Comp::Axial(Axial::new(AxialStyle::Resistor { watts: 0.25, metal_film: rng.chance(0.5) }, rng))),
        d.line(Comp::Axial(Axial::new(AxialStyle::Resistor { watts: *rng.choose(&[1.0, 2.0]), metal_film: false }, rng))),
    ];
    for k in 0..rng.count(&(6..14)) {
        d.put_any(rng, res[(k % 3 == 0) as usize], 0.6 * MM);
    }
    let small = d.line(Comp::Film(FilmCapacitor::boxed(5.0, rng)));
    for _ in 0..rng.count(&(1..4)) {
        d.put_any(rng, small, 0.6 * MM);
    }
    d.what = "power supply".into();
    d.label();
    d
}

fn chassis(size: Vec2, t: f32, wall: f32, holes: &[Vec2], hole_d: f32, material: Material, what: String) -> Part {
    let mut part = Part::new("chassis", what);
    let m = part.material(material);
    let outline = rounded_rect(size, 1.0 * MM);
    let cuts: Vec<Vec<Vec2>> = holes.iter().map(|c| circle_at(*c, 0.5 * hole_d, 20)).collect();
    part.add(m, &plate_xz(&outline, &cuts, 0.0, t, 0.0));
    let h = 0.5 * size;
    for s in [-1.0f32, 1.0] {
        let (z0, z1) = if s < 0.0 { (-h.y, -h.y + t) } else { (h.y - t, h.y) };
        part.add(m, &cuboid(Vec3::new(-h.x, t - 0.01 * MM, z0), Vec3::new(h.x, wall, z1)));
        part.hull(hull::cuboid(Vec3::new(-h.x, 0.0, z0), Vec3::new(h.x, wall, z1)));
    }
    part.hull(hull::cuboid(Vec3::new(-h.x, 0.0, -h.y), Vec3::new(h.x, t, h.y)));
    part
}

fn standoffs(
    a: &mut Assembly,
    d: &BoardDesign,
    floor_top: f32,
    floor_t: f32,
    length: f32,
    after: &[usize],
    rng: &mut Rng,
) -> (Vec<usize>, f32) {
    let s = Standoff::hex(Metric::of(3.0), length / MM, false, rng);
    let sp = a.part(s.build(rng));
    let kit = Fasteners::new(if rng.chance(0.6) { Coating::Zinc } else { Coating::Stainless }, Detail::Full);
    let screw_len = [5.0f32, 6.0, 8.0].into_iter().find(|&l| l * MM >= floor_t + 3.0 * MM).unwrap_or(8.0);
    let below = kit.machine_screw(a, rng, MachineForm::CrossPan, Metric::of(3.0), screw_len);
    let mut members = Vec::new();
    for m in &d.mounts {
        let st = a.place(sp, Affine3A::from_translation(Vec3::new(m.x, floor_top, m.y)), after);
        a.collide(
            st,
            vec![hull::cuboid(
                Vec3::new(m.x - 2.8 * MM, floor_top, m.y - 2.8 * MM),
                Vec3::new(m.x + 2.8 * MM, floor_top + length, m.y + 2.8 * MM),
            )],
        );
        fasteners::place(a, 0, below, screw_at(Vec3::new(m.x, floor_top - floor_t, m.y), Vec3::Y), &[st]);
        members.push(st);
    }
    (members, floor_top + length)
}

fn wires(a: &mut Assembly, d: &BoardDesign, placed: &[usize], board_at: Affine3A, lay: &Lay, rng: &mut Rng) {
    let terminals: Vec<usize> = (0..d.placed.len()).filter(|&p| matches!(d.items[d.placed[p].item], Comp::Terminal(_))).collect();
    for (i, &p) in terminals.iter().enumerate() {
        let entries = super::enclosure::terminal_entries(d, p);
        let mains = if i == 0 { 3 } else { 0 };
        let outputs = entries.len().saturating_sub(mains);
        for (k, (at, out)) in entries.into_iter().enumerate() {
            if !rng.chance(0.75) {
                continue;
            }
            let cable = match k {
                0 if mains > 0 => Cable::wire(1.0, WIRE_COLORS[6].1),
                1 if mains > 0 => Cable::wire(1.0, WIRE_COLORS[3].1),
                2 if mains > 0 => Cable::earth(1.0),
                _ if k - mains < outputs / 2 => Cable::wire(1.5, WIRE_COLORS[0].1),
                _ => Cable::wire(1.5, WIRE_COLORS[2].1),
            };
            let start = End::new(board_at.transform_point3(at), board_at.transform_vector3(out));
            let path = layout::hang(start, rng.range(&(0.12..0.4)), &cable, lay, rng);
            a.dress(Dressing::new(cable.laid(&path, Vec3::Y, rng), &[placed[p]]));
        }
    }
}

fn board_screws(a: &mut Assembly, d: &BoardDesign, y: f32, board: usize, rng: &mut Rng) {
    let mut screw = MachineScrew::sample(MachineForm::CrossPan, rng);
    (screw.size, screw.length) = (Metric::of(3.0), 6.0);
    let sp = a.part(screw.build(rng));
    for m in &d.mounts {
        fasteners::place(a, 0, sp, Affine3A::from_translation(Vec3::new(m.x, y + d.thickness, m.y)), &[board]);
    }
}

pub fn open_frame_psu(rng: &mut Rng) -> Assembly {
    let size = Vec2::new(rng.range(&(100.0..170.0)), rng.range(&(55.0..95.0))) * MM;
    let d = psu_board(size, false, rng);
    let mut a = Assembly::new("open_frame_power_supply", format!("Open-frame power supply {:.0}×{:.0} mm", size.x / MM, size.y / MM));
    let length = rng.range(&(6.0..12.0)) * MM;
    let (supports, board_y) = if rng.chance(0.6) {
        let t = if rng.chance(0.5) { 1.0 * MM } else { 1.5 * MM };
        let (name, material) =
            if rng.chance(0.5) { ("galvanized steel", finish::galvanized(rng)) } else { ("aluminium", finish::blasted_aluminium(rng)) };
        let plate = chassis(
            size + Vec2::new(10.0, 12.0) * MM,
            t,
            rng.range(&(8.0..20.0)) * MM,
            &d.mounts,
            3.4 * MM,
            material,
            format!("PSU chassis {:.0}×{:.0} mm, {name}", size.x / MM + 10.0, size.y / MM + 12.0),
        );
        let pp = a.part(plate);
        let base = a.place(pp, Affine3A::IDENTITY, &[]);
        standoffs(&mut a, &d, t, t, length, &[base], rng)
    } else {
        let mut members = Vec::new();
        let s = Standoff::hex(Metric::of(3.0), length / MM, rng.chance(0.5), rng);
        let sp = a.part(s.build(rng));
        let lift = s.stud_length().unwrap_or(0.0);
        let feet = s.stud_length().is_none().then(|| {
            let kit = Fasteners::new(if rng.chance(0.6) { Coating::Zinc } else { Coating::Stainless }, Detail::Full);
            kit.machine_screw(&mut a, rng, MachineForm::CrossPan, Metric::of(3.0), 5.0)
        });
        for m in &d.mounts {
            let st = a.place(sp, Affine3A::from_translation(Vec3::new(m.x, lift, m.y)), &[]);
            a.collide(
                st,
                vec![hull::cuboid(
                    Vec3::new(m.x - 2.8 * MM, 0.0, m.y - 2.8 * MM),
                    Vec3::new(m.x + 2.8 * MM, lift + length, m.y + 2.8 * MM),
                )],
            );
            if let Some(screw) = feet {
                fasteners::place(&mut a, 0, screw, screw_at(Vec3::new(m.x, 0.0, m.y), Vec3::Y), &[st]);
            }
            members.push(st);
        }
        (members, lift + length)
    };
    let board_at = Affine3A::from_translation(Vec3::Y * board_y);
    let (board_m, placed) = d.add_to(&mut a, board_at, 0, &supports, rng);
    board_screws(&mut a, &d, board_y, board_m, rng);
    wires(&mut a, &d, &placed, board_at, &Lay::sample(Vec3::NEG_Y, rng).with_floor(0.0), rng);
    a
}

pub fn enclosed_psu(rng: &mut Rng) -> Assembly {
    let length = rng.range(&(110.0..215.0)) * MM;
    let width = rng.range(&(78.0..115.0)) * MM;
    let tb = 1.5 * MM;
    let tc = 0.8 * MM;
    let board_size = Vec2::new(length - 8.0 * MM, width - 2.0 * tb - 5.0 * MM);
    let d = psu_board(board_size, true, rng);
    let lift = rng.range(&(4.0..6.0)) * MM;
    let sheet_t = 0.4 * MM;
    let board_y = tb + sheet_t + lift;
    let height = (board_y + d.thickness + d.max_height() + 3.0 * MM).max(30.0 * MM);
    let mut a =
        Assembly::new("enclosed_power_supply", format!("Enclosed power supply {:.0}×{:.0}×{:.0} mm", length / MM, width / MM, height / MM));
    let base = chassis(
        Vec2::new(length, width),
        tb,
        height - tc,
        &d.mounts,
        3.4 * MM,
        finish::blasted_aluminium(rng),
        format!("PSU base {:.0}×{:.0} mm, aluminium", length / MM, width / MM),
    );
    let bp = a.part(base);
    let base_m = a.place(bp, Affine3A::IDENTITY, &[]);
    let mut sheet = Part::new("insulator", format!("Insulating sheet {:.0}×{:.0} mm, PC 0.4 mm", board_size.x / MM, board_size.y / MM));
    let sm = sheet.material(Material::plastic(Vec3::splat(rng.range(&(0.02..0.06))), 0.4));
    let holes: Vec<Vec<Vec2>> = d.mounts.iter().map(|c| circle_at(*c, 3.0 * MM, 20)).collect();
    sheet.add(sm, &plate_xz(&rounded_rect(board_size + Vec2::splat(2.0 * MM), 1.0 * MM), &holes, tb, tb + sheet_t, 0.0));
    let h = 0.5 * (board_size + Vec2::splat(2.0 * MM));
    sheet.hull(hull::cuboid(Vec3::new(-h.x, tb, -h.y), Vec3::new(h.x, tb + sheet_t, h.y)));
    let shp = a.part(sheet);
    let sheet_m = a.place(shp, Affine3A::IDENTITY, &[base_m]);
    a.uncollided(sheet_m);
    let (supports, _) = standoffs(&mut a, &d, tb + sheet_t, tb + sheet_t, lift, &[sheet_m], rng);
    let board_at = Affine3A::from_translation(Vec3::Y * board_y);
    let (board_m, placed) = d.add_to(&mut a, board_at, 0, &supports, rng);
    board_screws(&mut a, &d, board_y, board_m, rng);
    wires(&mut a, &d, &placed, board_at, &Lay::sample(Vec3::NEG_Y, rng).with_floor(0.0), rng);
    let painted = rng.chance(0.4);
    let cover_material = if painted { finish::paint(rng, Vec3::splat(0.03)) } else { finish::galvanized(rng) };
    let cover = cover_part(length, width, height, tc, tb, cover_material, painted);
    let cp = a.part(cover);
    let mut deps = vec![board_m];
    deps.extend(&placed);
    let cover_m = a.place(cp, Affine3A::IDENTITY, &deps);
    let sp = Fasteners::new(Coating::Zinc, Detail::Full).machine_screw(&mut a, rng, MachineForm::CrossPan, Metric::of(3.0), 4.0);
    for x in [-0.3 * length, 0.3 * length] {
        for s in [-1.0f32, 1.0] {
            let seat = Vec3::new(x, height - 5.0 * MM, s * (0.5 * width + tc));
            fasteners::place(&mut a, 0, sp, screw_at(seat, Vec3::Z * -s), &[cover_m]);
        }
    }

    a
}

fn cover_part(length: f32, width: f32, height: f32, t: f32, tb: f32, material: Material, painted: bool) -> Part {
    let mut part = Part::new(
        "cover",
        format!("PSU cover {:.0}×{:.0} mm, {}", length / MM, width / MM, if painted { "steel, painted black" } else { "galvanized steel" }),
    );
    let m = part.material(material);
    let (hx, hz) = (0.5 * length, 0.5 * width);
    let outline = vec![Vec2::new(-hx, -hz - t), Vec2::new(hx, -hz - t), Vec2::new(hx, hz + t), Vec2::new(-hx, hz + t)];
    let mut slots = Vec::new();
    let (rows, cols) = (((length - 40.0 * MM) / (6.0 * MM)) as i32, if width > 90.0 * MM { 3 } else { 2 });
    let slot_len = (width - 20.0 * MM) / cols as f32 - 4.0 * MM;
    for i in 0..rows.max(0) {
        for j in 0..cols {
            let c = Vec2::new(-hx + 30.0 * MM + i as f32 * 6.0 * MM, -0.5 * width + 10.0 * MM + (j as f32 + 0.5) * (slot_len + 4.0 * MM));
            slots.push(rounded_rect(Vec2::new(2.5 * MM, slot_len), 1.2 * MM).into_iter().map(|p| p + c).collect::<Vec<_>>());
        }
    }
    part.add(m, &plate_xz(&outline, &slots, height - t, height, 0.0));
    part.add(m, &cuboid(Vec3::new(hx - t, tb, -hz - t), Vec3::new(hx, height, hz + t)));
    for s in [-1.0f32, 1.0] {
        let (z0, z1) = if s < 0.0 { (-hz - t, -hz) } else { (hz, hz + t) };
        part.add(m, &cuboid(Vec3::new(-hx, height - 12.0 * MM, z0), Vec3::new(hx, height, z1)));
        part.hull(hull::cuboid(Vec3::new(-hx, height - 12.0 * MM, z0), Vec3::new(hx, height, z1)));
    }
    part.hull(hull::cuboid(Vec3::new(-hx, height - t, -hz - t), Vec3::new(hx, height, hz + t)));
    part.hull(hull::cuboid(Vec3::new(hx - t, tb, -hz - t), Vec3::new(hx, height, hz + t)));
    part
}
