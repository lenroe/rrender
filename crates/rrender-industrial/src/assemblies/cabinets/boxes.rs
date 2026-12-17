use glam::{Affine3A, Mat3, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use super::fasteners;
use super::{Builder, Core, RailRow, WirePort, terminal_strip};
use crate::assembly::Assembly;
use crate::cabling::kinds::WIRE_COLORS;
use crate::cabling::{Cable, End, Lay};
use crate::families::electrical::{ButtonStyle, CableGland, EmergencyStop, PANEL_HOLE, Pushbutton, SelectorSwitch, Signal, ral};
use crate::families::housings::{BoxMaterial, Entry, JunctionBox, Wall};
use crate::families::screws::{Coating, MachineForm, length_into};
use crate::mesh::{along, circle_at, plate_xz, rounded_rect};
use crate::mesh::{cap, lathe};
use crate::metric::{MM, Metric};
use crate::{Part, finish, hull};

pub(super) fn terminal_box(rng: &mut Rng) -> Assembly {
    let mut jb = if rng.chance(0.6) { JunctionBox::polymer(rng) } else { JunctionBox::die_cast(rng) };
    jb.open = false;
    jb.lugs = jb.material == BoxMaterial::Polymer && rng.chance(0.5);
    let section = *rng.choose(&[1.5, 2.5, 2.5, 4.0]);
    let block = crate::families::electrical::TerminalBlock::for_section(section, rng);
    jb.depth = jb.depth.max(block.length + 2.0 * (jb.wall + 32.0 * MM));
    jb.width = jb.width.max(140.0 * MM).max(0.8 * jb.depth);
    let inside = jb.wall + 7.5 * MM + block.height + 12.0 * MM;
    jb.lid_height = jb.lid_height.clamp(12.0 * MM, 25.0 * MM);
    jb.height = jb.height.max(inside + jb.lid_height);
    jb.corner = jb.corner.min(0.2 * jb.depth);
    let body_h = jb.body_height();
    let gland_d = *rng.choose(&[16.0, 20.0, 20.0, 25.0]);
    jb.entries.clear();
    let per_wall = if jb.depth > 110.0 * MM { 2 } else { 1 };
    for wall in [Wall::NegX, Wall::PosX] {
        for k in 0..per_wall {
            let along = (k as f32 - 0.5 * (per_wall - 1) as f32) * 0.45 * jb.depth;
            jb.entries.push(Entry {
                wall,
                along,
                y: (jb.wall + 0.5 * gland_d * MM + 6.0 * MM).max(0.35 * body_h),
                d: gland_d * MM,
                double: false,
            });
        }
    }

    let frame = Affine3A::from_mat3_translation(Mat3::from_cols(Vec3::X, Vec3::NEG_Z, Vec3::Y), Vec3::new(0.0, jb.floor_top(), 0.0));
    let mut b = Builder::new("terminal_box", frame);
    let body = b.a.part(jb.build_body(rng));
    let body_m = b.a.place(body, Affine3A::IDENTITY, &[]);

    let inner = jb.inner_size();
    let rail_len = ((inner.x - 12.0 * MM) / (5.0 * MM)).floor() * 5.0 * MM;
    let mut row = RailRow::new(rail_len, -0.5 * rail_len, 0.0, 0.0, rng);
    row.reach = jb.wall;
    row.place(&mut b, rng, &[body_m]);
    let after = row.members.clone();
    let w = block.width();
    let fit = ((rail_len - 30.0 * MM) / w).floor() as usize;
    let blocks = fit.min(rng.count(&(6..21)) as usize).max(3);
    let earth = 1 + rng.below(2).min(blocks / 4);
    let neutral = rng.below(2).min(blocks / 4);
    let strip_w = 20.0 * MM + blocks as f32 * w;
    let plan = super::StripPlan { blocks, neutral, earth, fuses: 0, section };
    let strip = terminal_strip(&mut b, &row, -0.5 * strip_w.min(rail_len), &plan, &after, rng);

    let gland = {
        let mut g = CableGland::metric(gland_d as u32, rng);
        g.lock_nut = true;
        g
    };
    let gland_part = b.part_rigid(gland.build(rng));
    let entries = jb.entry_holes();
    let mut gland_members = Vec::new();
    for e in &entries {
        let m = b.a.place(gland_part, along(e.at, -e.axis), &[body_m]);
        b.a.uncollided(m);
        gland_members.push(m);
    }

    let to_panel = frame.inverse();
    let lay = Lay::sample(Vec3::NEG_Z, rng).with_floor(0.0);
    let surface = Lay { floor: Some(-jb.floor_top()), ..lay };
    let ports: Vec<WirePort> = strip.bottom.iter().chain(&strip.top).copied().collect();
    let mut used = vec![false; ports.len()];
    let cables = rng.count(&(2..entries.len() as u32 + 1)) as usize;
    let core_section = if section > 2.5 { 2.5 } else { section.min(1.5) };
    let ferrules = super::Ferrules::new(&mut b, core_section, rng);
    let mut cable_count = 0;
    for (k, e) in entries.iter().enumerate().take(cables) {
        let size = gland.size;
        let cores = (2 + rng.below(4)).min(5);
        let exits = gland.cable_exits(rng.range(&(size.cable_min..size.cable_max)) * MM).map(|x| x.placed(to_panel * along(e.at, -e.axis)));
        let strip_at = jb.wall + rng.range(&(12.0..28.0)) * MM;
        let jacket_end = exits[1].point() + exits[1].dir() * strip_at;
        let mut targets: Vec<usize> = (0..ports.len()).filter(|&i| !used[i]).collect();
        targets.sort_by(|&i, &j| ports[i].tip.distance(jacket_end).total_cmp(&ports[j].tip.distance(jacket_end)));
        targets.truncate(cores);
        if targets.len() < 2 {
            continue;
        }
        targets.sort_by(|&i, &j| ports[i].tip.x.total_cmp(&ports[j].tip.x));
        let mut cable = Cable::multicore(targets.len() as u32, core_section, rng);
        cable.diameter = exits[0].diameter;
        let colors = [WIRE_COLORS[6].1, WIRE_COLORS[0].1, WIRE_COLORS[5].1, WIRE_COLORS[3].1];
        let core_list: Vec<Core> = targets
            .iter()
            .enumerate()
            .map(|(c, &t)| {
                used[t] = true;
                let earth = c + 1 == targets.len() && targets.len() >= 3;
                let core = if earth { Cable::earth(core_section) } else { Cable::wire(core_section, colors[c % colors.len()]) };
                let (member, to) = super::ferrule_end(&mut b, &ferrules, &ports[t], core.diameter, &[gland_members[k]]);
                Core { cable: core, to, member }
            })
            .collect();
        let out = exits[0].point();
        let away = Vec3::new(exits[0].dir().x, exits[0].dir().y, 0.0).normalize_or(Vec3::X);
        let far_at = out + away * rng.range(&(0.12..0.35)) + away.cross(Vec3::Z) * rng.range(&(-0.12..0.12));
        let far_at = Vec3::new(far_at.x, far_at.y, -jb.floor_top() + 0.5 * cable.diameter);
        let far = End::new(far_at, (out - far_at).with_z(0.0).normalize_or(-away));
        super::cable_in(&mut b, &cable, exits, gland_members[k], (far, &surface), strip_at, &core_list, &lay, rng);
        cable_count += 1;
    }

    let lid = b.a.part(jb.build_lid_bare(rng));
    let mut lid_deps = vec![body_m];
    lid_deps.extend(&strip.members);
    let lid_m = b.a.place(lid, Affine3A::from_translation(Vec3::Y * jb.lid_seat()), &lid_deps);
    let screws = jb.lid_screws();
    let grip = jb.lid_height - (jb.lid_seat() + jb.lid_height - screws[0].at.y);
    let length = length_into(jb.screw, grip.max(2.0 * MM), 2.0).min(40.0);
    let kit = if jb.material == BoxMaterial::Polymer { b.kit } else { b.kit.with_coating(Coating::Stainless) };
    let form = if rng.chance(0.5) { MachineForm::SlottedCheese } else { MachineForm::CrossPan };
    let screw = kit.machine_screw(&mut b.a, rng, form, jb.screw, length);
    for s in &screws {
        fasteners::place(&mut b.a, 0, screw, along(s.at, -s.axis), &[lid_m]);
    }

    let mut a = b.a;
    a.name = format!(
        "Terminal box {:.0}×{:.0}×{:.0} mm, {} terminals {} mm², {} glands M{gland_d}, {cable_count} cables",
        jb.width / MM,
        jb.depth / MM,
        jb.height / MM,
        blocks,
        section,
        entries.len()
    );
    a
}

pub(super) fn operator_station(rng: &mut Rng) -> Assembly {
    let estop_only = rng.chance(0.2);
    let n = if estop_only { 1 } else { rng.count(&(1..7)) as usize };
    let lid_t = rng.range(&(3.0..4.5)) * MM;
    let mut ops: Vec<(Part, f32, u32)> = Vec::new();
    for k in 0..n {
        let estop = estop_only || (k == 0 && rng.chance(0.35));
        let (part, pitch, blocks) = if estop {
            let mut s = EmergencyStop::sample(rng);
            s.mount.panel = lid_t;
            let p = s.plate + 8.0 * MM;
            (s.build(rng), p, s.blocks)
        } else if rng.chance(0.25) {
            let mut s = SelectorSwitch::sample(rng);
            s.mount.panel = lid_t;
            s.color = Signal::Black;
            (s.build(rng), 40.0 * MM, s.blocks)
        } else {
            let mut s = Pushbutton::sample(rng);
            s.mount.panel = lid_t;
            if rng.chance(0.3) {
                s.style = ButtonStyle::IndicatorLamp;
                s.blocks = 0;
            }
            (s.build(rng), 40.0 * MM, s.blocks)
        };
        ops.push((part, pitch, blocks));
    }
    let rows = if n >= 4 && rng.chance(0.5) { 2 } else { 1 };
    let per_row = n.div_ceil(rows);
    let row_len = |r: usize| ops.iter().skip(r * per_row).take(per_row).map(|o| o.1).sum::<f32>();
    let width = (0..rows).map(row_len).fold(0.0, f32::max) + rng.range(&(16.0..30.0)) * MM;
    let widest = ops.iter().map(|o| o.1).fold(0.0, f32::max);
    let depth = rows as f32 * widest.max(45.0 * MM) + rng.range(&(16.0..30.0)) * MM;
    let behind = ops.iter().map(|o| -o.0.bounds().min.y).fold(0.0, f32::max);
    let floor = 3.0 * MM;
    let height = (behind - lid_t + floor + 8.0 * MM).max(45.0 * MM);

    let (body_color, lid_color, cast) = match rng.below(6) {
        0..=2 => (ral::LIGHT_GRAY, ral::LIGHT_GRAY, false),
        3 => (ral::LIGHT_GRAY, Vec3::new(0.85, 0.6, 0.02), false),
        4 => (Vec3::new(0.85, 0.6, 0.02), Vec3::new(0.85, 0.6, 0.02), false),
        _ => (Vec3::new(0.5, 0.52, 0.53), Vec3::new(0.5, 0.52, 0.53), true),
    };
    let body_color = if estop_only { Vec3::new(0.85, 0.6, 0.02) } else { body_color };
    let lid_color = if estop_only { body_color } else { lid_color };
    let corner = rng.range(&(4.0..8.0)) * MM;
    let outline = rounded_rect(Vec2::new(width, depth), corner);
    let wall = if cast { 3.5 * MM } else { 2.5 * MM };
    let mut b = Builder::new("operator_station", Affine3A::IDENTITY);

    let mut body = Part::new(
        "station_box",
        format!(
            "Control station box {:.0}×{:.0}×{:.0} mm, {}",
            width / MM,
            depth / MM,
            height / MM,
            if cast { "die-cast aluminium, painted" } else { "molded polycarbonate" }
        ),
    );
    let m = body.material(if cast { Material::plastic(body_color, rng.range(&(0.3..0.5))) } else { finish::molded(rng, body_color) });
    let profile = [Vec2::new(0.0, 0.0), Vec2::new(0.0, height), Vec2::new(-wall, height), Vec2::new(-wall, floor)];
    body.add(m, &lathe(&outline, &profile));
    body.add(m, &cap(&outline, 0.0, 0.0, false, &[]));
    body.add(m, &cap(&outline, -wall, floor, true, &[]));
    let screw_d = 4.0;
    let spots: Vec<Vec2> = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
        .iter()
        .map(|&(sx, sz)| Vec2::new(sx * (0.5 * width - wall - 3.5 * MM), sz * (0.5 * depth - wall - 3.5 * MM)))
        .collect();
    for s in &spots {
        let boss = crate::mesh::tube(1.7 * MM, 4.5 * MM, floor - 0.2 * MM, height - 1.0 * MM, 0.3 * MM, 24);
        body.add(m, &boss.transformed(Affine3A::from_translation(Vec3::new(s.x, 0.0, s.y))));
    }
    body.hull(hull::cuboid(Vec3::new(-0.5 * width, 0.0, -0.5 * depth), Vec3::new(0.5 * width, floor, 0.5 * depth)));
    for (lo, hi) in [
        (Vec3::new(-0.5 * width, 0.0, -0.5 * depth), Vec3::new(0.5 * width, height, -0.5 * depth + wall)),
        (Vec3::new(-0.5 * width, 0.0, 0.5 * depth - wall), Vec3::new(0.5 * width, height, 0.5 * depth)),
        (Vec3::new(-0.5 * width, 0.0, -0.5 * depth), Vec3::new(-0.5 * width + wall, height, 0.5 * depth)),
        (Vec3::new(0.5 * width - wall, 0.0, -0.5 * depth), Vec3::new(0.5 * width, height, 0.5 * depth)),
    ] {
        body.hull(hull::cuboid(lo, hi));
    }
    let body = b.a.part(body);
    let body_m = b.a.place(body, Affine3A::IDENTITY, &[]);
    let gland = CableGland::metric(if height > 55.0 * MM { 20 } else { 16 }, rng);
    let gland_at = along(Vec3::new(0.0, (0.45 * height).max(floor + 0.5 * gland.size.af * MM + 2.0 * MM), -0.5 * depth), Vec3::NEG_Z);
    let gland_m = {
        let part = b.part_rigid(gland.build(rng));
        b.place_covered(part, gland_at, &[body_m])
    };

    let mut holes: Vec<Vec<Vec2>> = Vec::new();
    let mut placed: Vec<(usize, Vec2)> = Vec::new();
    for r in 0..rows {
        let z = if rows == 1 { 0.0 } else { (r as f32 - 0.5) * (depth - 16.0 * MM) * 0.5 };
        let len = row_len(r);
        let mut x = -0.5 * len;
        for (k, (_, pitch, _)) in ops.iter().enumerate().skip(r * per_row).take(per_row) {
            let c = Vec2::new(x + 0.5 * pitch, z);
            holes.push(circle_at(c, 0.5 * PANEL_HOLE, 40));
            placed.push((k, c));
            x += pitch;
        }
    }
    for s in &spots {
        holes.push(circle_at(*s, 0.5 * Metric::of(screw_d).clearance_hole(crate::metric::Fit::Medium), 16));
    }
    let mut lid = Part::new("station_lid", format!("Control station lid {:.0}×{:.0} mm, {} holes", width / MM, depth / MM, placed.len()));
    let lm = lid.material(if cast { Material::plastic(lid_color, rng.range(&(0.3..0.5))) } else { finish::molded(rng, lid_color) });
    lid.add(lm, &plate_xz(&outline, &holes, 0.0, lid_t, 0.8 * MM));
    let lip = rounded_rect(Vec2::new(width - 2.0 * wall - 0.6 * MM, depth - 2.0 * wall - 0.6 * MM), (corner - wall).max(1.0 * MM));
    let lip_in =
        rounded_rect(Vec2::new(width - 2.0 * wall - 3.6 * MM, depth - 2.0 * wall - 3.6 * MM), (corner - wall - 1.5 * MM).max(0.5 * MM));
    lid.add(lm, &plate_xz(&lip, &[lip_in], -3.0 * MM, 0.1 * MM, 0.0));
    lid.hull(hull::cuboid(Vec3::new(-0.5 * width, 0.0, -0.5 * depth), Vec3::new(0.5 * width, lid_t, 0.5 * depth)));
    let lid = b.a.part(lid);
    let lid_m = b.a.place(lid, Affine3A::from_translation(Vec3::Y * height), &[body_m, gland_m]);
    let blocks: Vec<u32> = ops.iter().map(|o| o.2).collect();
    let op_parts: Vec<usize> = ops.into_iter().map(|(part, _, _)| b.a.part(part)).collect();
    let mut op_members = Vec::new();
    for &(k, c) in &placed {
        let at = Affine3A::from_translation(Vec3::new(c.x, height + lid_t, c.y));
        let m = b.a.place(op_parts[k], at, &[lid_m]);
        b.a.collide_box(m);
        op_members.push(m);
    }

    let cable_d = rng.range(&(gland.size.cable_min..gland.size.cable_max)) * MM;
    let exits = gland.cable_exits(cable_d).map(|e| e.placed(gland_at));
    let room = rrender_model::Aabb {
        min: Vec3::new(-0.5 * width + wall, floor, -0.5 * depth + wall),
        max: Vec3::new(0.5 * width - wall, height - 4.0 * MM, 0.5 * depth - wall),
    };
    let lay = Lay::sample(Vec3::NEG_Y, rng).with_floor(floor).with_inside(room);
    let surface = Lay { floor: Some(0.0), inside: None, ..lay };
    let section = *rng.choose(&[0.5, 0.75, 1.0]);
    let colors = [WIRE_COLORS[1].1, WIRE_COLORS[1].1, WIRE_COLORS[2].1, WIRE_COLORS[0].1];
    let mut cores = Vec::new();
    for (&(k, c), &m) in placed.iter().zip(&op_members) {
        if blocks[k] == 0 || cores.len() >= 7 {
            continue;
        }
        let x = c.x + if blocks[k] == 1 { 0.0 } else { -41.0 * MM / 3.0 };
        let color = if lay.outlier(0.15, rng) { rng.choose(&WIRE_COLORS).1 } else { colors[cores.len() % colors.len()] };
        for (side, drop) in [(-1.0f32, 20.0), (1.0, 35.0)] {
            let at = Vec3::new(x + rng.range(&(-2.0..2.0)) * MM, height - drop * MM, c.y + side * 15.5 * MM);
            cores.push(Core { cable: Cable::wire(section, color), to: End::new(at, Vec3::NEG_Y), member: m });
        }
    }
    if !cores.is_empty() {
        let mut cable = Cable::multicore(cores.len() as u32, section, rng);
        cable.diameter = cable_d;
        let out = exits[0].point();
        let far_at = out + Vec3::new(rng.range(&(-0.12..0.12)), 0.0, -rng.range(&(0.12..0.35)));
        let far_at = Vec3::new(far_at.x, 0.5 * cable_d, far_at.z);
        let far = End::new(far_at, (out - far_at).with_y(0.0).normalize_or(Vec3::Z));
        let strip = wall + rng.range(&(10.0..25.0)) * MM;
        super::cable_in(&mut b, &cable, exits, gland_m, (far, &surface), strip, &cores, &lay, rng);
    }
    let size = Metric::of(screw_d);
    let screw = b.kit.with_coating(Coating::Stainless).machine_screw(
        &mut b.a,
        rng,
        MachineForm::CrossPan,
        size,
        length_into(size, lid_t, 2.5).min(16.0),
    );
    for s in &spots {
        fasteners::place(&mut b.a, 0, screw, along(Vec3::new(s.x, height + lid_t, s.y), Vec3::Y), &[lid_m]);
    }

    let mut a = b.a;
    a.name = format!("Operator station {:.0}×{:.0}×{:.0} mm, {n} operators", width / MM, depth / MM, (height + lid_t) / MM);
    a
}
