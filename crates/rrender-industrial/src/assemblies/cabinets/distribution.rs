use glam::{Affine3A, Mat3, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use super::{Builder, Core, Ferrules, RailRow, WirePort};
use crate::assembly::Assembly;
use crate::cabling::kinds::WIRE_COLORS;
use crate::cabling::{Cable, End, Lay};
use crate::families::electrical::{CableGland, CircuitBreaker, TerminalBar};
use crate::families::screws::MachineForm;
use crate::families::switchgear::CombBusbar;
use crate::mesh::{along, circle_at, cylinder, extrude_x, rect, rounded_box, rounded_rect};
use crate::mesh::{cap, lathe};
use crate::metric::{MM, Metric};
use crate::{Joint, Part, finish, hull};

fn upright(z: f32) -> Affine3A {
    Affine3A::from_mat3_translation(Mat3::from_cols(Vec3::X, Vec3::Z, Vec3::NEG_Y), Vec3::Z * z)
}

pub(super) fn distribution_box(rng: &mut Rng) -> Assembly {
    let modules = if rng.chance(0.55) { 12 } else { 18 };
    let rows = 1 + rng.below(3);
    let module = *rng.choose(&[17.5, 18.0]) * MM;
    let rail_len = modules as f32 * module + 20.0 * MM;
    let side = rng.range(&(40.0..55.0)) * MM;
    let pitch = rng.range(&(125.0..150.0)) * MM;
    let (top, bottom) = (rng.range(&(40.0..55.0)) * MM, rng.range(&(70.0..85.0)) * MM);
    let width = rail_len + 2.0 * side;
    let height = top + rows as f32 * pitch + bottom;
    let dev_depth = rng.range(&(66.0..74.0)) * MM;
    let (wall, back) = (rng.range(&(2.5..3.2)) * MM, 3.0 * MM);
    let standoff = rng.range(&(12.0..20.0)) * MM;
    let rail_z = back + standoff;
    let rail_top = rail_z + 7.5 * MM;
    let cover_front = rail_top + dev_depth - 12.0 * MM;
    let depth = cover_front;
    let corner = rng.range(&(8.0..16.0)) * MM;
    let (color_name, color) =
        if rng.chance(0.7) { ("RAL 9010 white", Vec3::new(0.82, 0.82, 0.78)) } else { ("RAL 7035 gray", Vec3::new(0.6, 0.62, 0.6)) };
    let mut b = Builder::new("distribution_box", Affine3A::IDENTITY);
    let row_y = |r: usize| 0.5 * height - top - (r as f32 + 0.5) * pitch;

    let outline = rounded_rect(Vec2::new(width, height), corner);
    let mut body = Part::new(
        "distribution_box",
        format!(
            "Distribution board enclosure {}×{} modules, {:.0}×{:.0}×{:.0} mm, {color_name}",
            rows,
            modules,
            width / MM,
            height / MM,
            depth / MM
        ),
    );
    let plastic = finish::molded(rng, color);
    let m = body.material(plastic.clone());
    let profile = [Vec2::new(0.0, 0.0), Vec2::new(0.0, depth), Vec2::new(-wall, depth), Vec2::new(-wall, back)];
    let mut shell = lathe(&outline, &profile);
    shell.append(&cap(&outline, 0.0, 0.0, false, &[]));
    shell.append(&cap(&outline, -wall, back, true, &[]));
    body.add(m, &shell.transformed(upright(0.0)));
    let mut rails: Vec<RailRow> = (0..rows).map(|r| RailRow::new(rail_len, -0.5 * rail_len, row_y(r), rail_z, rng)).collect();
    for r in &rails {
        for p in r.screws() {
            body.add(m, &cylinder(4.0 * MM, back - 0.2 * MM, rail_z, 0.4 * MM, 20).transformed(along(Vec3::new(p.x, p.y, 0.0), Vec3::Z)));
        }
    }
    let bar_y = -0.5 * height + 0.55 * bottom;
    let ways = if modules > 12 { 12 } else { 8 };
    let mut bars = Vec::new();
    for earth in [false, true] {
        let mut bar = TerminalBar::sample(rng);
        (bar.earth, bar.ways) = (earth, ways + rows as u32 * 2);
        let x = if earth { 0.25 } else { -0.25 } * rail_len;
        bars.push((bar, Vec3::new(x, bar_y, back + 2.0 * MM)));
    }
    for (bar, at) in &bars {
        for f in bar.feet() {
            body.add(
                m,
                &cylinder(4.0 * MM, back - 0.2 * MM, at.z, 0.4 * MM, 20).transformed(along(Vec3::new(at.x + f.x, at.y, 0.0), Vec3::Z)),
            );
        }
    }
    let cover_spots: Vec<Vec2> = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
        .iter()
        .map(|&(sx, sy)| Vec2::new(sx * (0.5 * width - wall - 7.0 * MM), sy * (0.5 * height - wall - 7.0 * MM)))
        .collect();
    let cover_t = 2.5 * MM;
    for s in &cover_spots {
        body.add(
            m,
            &crate::mesh::tube(1.8 * MM, 5.0 * MM, back - 0.2 * MM, depth - cover_t, 0.3 * MM, 20)
                .transformed(along(Vec3::new(s.x, s.y, 0.0), Vec3::Z)),
        );
    }
    let hinge_at = Vec3::new(-0.5 * width - 3.0 * MM, 0.0, depth + 1.0 * MM);
    let hinge_ys = [-0.35 * height, 0.35 * height];
    for &y in &hinge_ys {
        body.add(
            m,
            &rounded_box(
                Vec3::new(-0.5 * width - 6.0 * MM, y - 12.0 * MM, depth - 10.0 * MM),
                Vec3::new(-0.5 * width + 0.5 * MM, y - 2.0 * MM, depth + 3.0 * MM),
                1.5 * MM,
            ),
        );
    }
    let (hw, hh) = (0.5 * width, 0.5 * height);
    body.hull(hull::cuboid(Vec3::new(-hw, -hh, 0.0), Vec3::new(hw, hh, back)));
    for (lo, hi) in [
        (Vec3::new(-hw, -hh, 0.0), Vec3::new(hw, -hh + wall, depth)),
        (Vec3::new(-hw, hh - wall, 0.0), Vec3::new(hw, hh, depth)),
        (Vec3::new(-hw, -hh, 0.0), Vec3::new(-hw + wall, hh, depth)),
        (Vec3::new(hw - wall, -hh, 0.0), Vec3::new(hw, hh, depth)),
    ] {
        body.hull(hull::cuboid(lo, hi));
    }
    let body = b.a.part(body);
    let body_m = b.place(body, Affine3A::IDENTITY, &[]);

    for r in rails.iter_mut() {
        r.place(&mut b, rng, &[body_m]);
    }
    let bar_screw = b.kit.machine_screw(&mut b.a, rng, MachineForm::CrossPan, Metric::of(4.0), 12.0);
    let mut bar_ports: Vec<Vec<WirePort>> = Vec::new();
    for (bar, at) in &bars {
        let frame = Affine3A::from_mat3_translation(Mat3::from_cols(Vec3::X, Vec3::Z, Vec3::NEG_Y), *at);
        let part = b.a.part(bar.build(rng));
        let bm = b.place(part, frame, &[body_m]);
        b.a.collide_box(bm);
        for f in bar.feet() {
            b.place_covered(bar_screw, along(frame.transform_point3(f + Vec3::Y * 6.0 * MM), Vec3::Z), &[bm]);
        }
        let l = bar.length();
        let ports = (0..bar.ways)
            .map(|k| {
                let x = -0.5 * l + (k as f32 + 1.0) * bar.pitch;
                let p = frame.transform_point3(Vec3::new(x, bar.standoff + 0.5 * bar.bar.y, 0.0));
                WirePort { tip: p + Vec3::Y * 2.0 * MM, dir: Vec3::NEG_Y, member: bm }
            })
            .collect();
        bar_ports.push(ports);
    }

    let white = rng.chance(0.6);
    let make = |rcd: bool, poles: u32, on: bool, rng: &mut Rng| {
        let mut s = CircuitBreaker::with_poles(rcd, poles, rng);
        (s.white, s.module, s.depth, s.on) = (white, module, dev_depth, on);
        s
    };
    let model = |b: &mut Builder, s: CircuitBreaker, rng: &mut Rng| -> usize {
        let key = format!("breaker {} {} {} {:?}", s.rcd, s.poles, s.on, s.rating);
        b.a.part_keyed(key, || {
            let mut p = s.build(rng);
            p.make_rigid();
            p
        })
    };
    let rcd_poles = if rng.chance(0.6) { 2 } else { 4 };
    let mcb_types: Vec<CircuitBreaker> = (0..2).map(|_| make(false, 1, true, rng)).collect();
    let mut row_tops: Vec<Vec<WirePort>> = Vec::new();
    let mut row_bottoms: Vec<Vec<WirePort>> = Vec::new();
    let mut device_members: Vec<usize> = Vec::new();
    let mut used_modules = Vec::new();
    for rail in &rails {
        let after = rail.members.clone();
        let mut x = rail.x0 + 10.0 * MM;
        let (mut tops, mut bottoms) = (Vec::new(), Vec::new());
        let mut place = |b: &mut Builder, s: CircuitBreaker, part: usize, x: &mut f32, deps: &[usize]| -> usize {
            let at = rail.device_at(*x + 0.5 * s.width());
            let m = b.place(part, at, deps);
            for k in 0..s.poles {
                let px = *x + (k as f32 + 0.5) * s.module;
                for (sgn, list) in [(1.0f32, &mut tops), (-1.0, &mut bottoms)] {
                    list.push(WirePort {
                        tip: Vec3::new(px, rail.y + sgn * (0.5 * s.height - 8.0 * MM), rail.top() + 0.45 * dev_depth),
                        dir: Vec3::Y * sgn,
                        member: m,
                    });
                }
            }
            *x += s.width();
            m
        };
        let rcd = make(true, rcd_poles, rng.chance(0.85), rng);
        let rcd_part = model(&mut b, rcd, rng);
        let rcd_m = place(&mut b, rcd, rcd_part, &mut x, &after);
        b.a.collide_box(rcd_m);
        device_members.push(rcd_m);
        let room = modules - rcd_poles as usize;
        let n = (room as f32 * rng.range(&(0.4..1.0))).round().max(1.0) as usize;
        let first_x = x;
        let mut group = Vec::new();
        for k in 0..n {
            let mut s = mcb_types[if k % 3 == 2 { 1 } else { 0 }];
            s.on = rng.chance(0.9);
            let part = model(&mut b, s, rng);
            let m = place(&mut b, s, part, &mut x, &after);
            if k == 0 {
                let hh = 0.5 * s.height;
                b.collide(
                    m,
                    vec![hull::cuboid(
                        Vec3::new(first_x, rail.y - hh, rail.top()),
                        Vec3::new(first_x + n as f32 * module, rail.y + hh, rail.top() + dev_depth),
                    )],
                );
            } else {
                b.a.uncollided(m);
            }
            group.push(m);
            device_members.push(m);
        }
        used_modules.push(rcd_poles as usize + n);
        if n >= 2 && rng.chance(0.8) {
            let mut comb = CombBusbar::new(if rcd_poles == 4 { 3.min(n as u32) } else { 1 }, n as u32, rng);
            comb.pitch = module;
            let s = mcb_types[0];
            let at = Affine3A::from_translation(Vec3::new(
                first_x + 0.5 * comb.width(),
                rail.y + 0.5 * s.height - 8.0 * MM,
                rail.top() + 0.45 * dev_depth + 4.0 * MM,
            ));
            let part = b.a.part(comb.build(rng));
            device_members.push(b.place_covered(part, at, &group));
        }
        row_tops.push(tops);
        row_bottoms.push(bottoms);
    }

    let gland = {
        let mut g = CableGland::metric(*rng.choose(&[20, 25]), rng);
        g.lock_nut = true;
        g
    };
    let gland_part = b.part_rigid(gland.build(rng));
    let lay = Lay::sample(Vec3::NEG_Y, rng).with_inside(rrender_model::Aabb {
        min: Vec3::new(-0.5 * width + wall, -0.5 * height + wall, back),
        max: Vec3::new(0.5 * width - wall, 0.5 * height - wall, depth - 4.0 * MM),
    });
    let wall_lay = Lay { inside: None, ..lay };
    let ferrules = [Ferrules::new(&mut b, 2.5, rng), Ferrules::new(&mut b, 1.5, rng)];
    let mut cores_in = Vec::new();
    let mut cables = 0;
    let mut taken = [0usize; 2];
    let outgoing = rng.count(&(1..4)) as usize;
    let last = rows - 1;
    let sheath = *rng.choose(&[Vec3::new(0.85, 0.85, 0.83), Vec3::new(0.35, 0.36, 0.36), Vec3::splat(0.03)]);
    for c in 0..=outgoing {
        let supply = c == 0;
        let x = if supply { -0.5 * rail_len + 30.0 * MM } else { -0.5 * rail_len + 40.0 * MM + (c as f32 - 1.0) * 45.0 * MM };
        let (wall_y, inward) = if supply { (0.5 * height, Vec3::NEG_Y) } else { (-0.5 * height, Vec3::Y) };
        let entry = Vec3::new(x, wall_y, 0.45 * depth);
        let gland_at = along(entry, -inward);
        let gm = b.place_covered(gland_part, gland_at, &[body_m]);
        let target = if supply { row_tops[0].first().copied() } else { row_bottoms[last].get(rcd_poles as usize + c - 1).copied() };
        let Some(line) = target else { continue };
        let section = if supply { 2.5 } else { 1.5 };
        let ferrule = &ferrules[usize::from(!supply)];
        let n_port = if supply { row_tops[0].get(1).copied() } else { bar_ports[0].get(taken[0]).copied() };
        let pe_port = bar_ports[1].get(taken[1]).copied();
        if !supply {
            taken[0] += 1;
        }
        taken[1] += 1;
        let mut cores = Vec::new();
        for (k, port) in [Some(line), n_port, pe_port].into_iter().enumerate() {
            let Some(port) = port else { continue };
            let core = match k {
                0 => Cable::wire(section, WIRE_COLORS[6].1),
                1 => Cable::wire(section, WIRE_COLORS[3].1),
                _ => Cable::earth(section),
            };
            let (member, to) = super::ferrule_end(&mut b, ferrule, &port, core.diameter, &[gm]);
            cores_in.push(member);
            cores.push(Core { cable: core, to, member });
        }
        let cable_d = rng.range(&(gland.size.cable_min..gland.size.cable_max)) * MM;
        let cable = Cable {
            name: format!("Installation cable NYM-J 3×{section} mm², {}", if supply { "supply" } else { "circuit" }),
            diameter: cable_d,
            color: sheath,
            ..Cable::multicore(3, section, rng)
        };
        let exits = gland.cable_exits(cable_d).map(|e| e.placed(gland_at));
        let out = exits[0].point();
        let far_at = Vec3::new(
            out.x + rng.range(&(-0.06..0.06)),
            out.y - inward.y * rng.range(&(0.08..0.2)),
            0.5 * cable_d + rng.range(&(0.0..0.01)),
        );
        let far = End::new(far_at, inward);
        let strip = wall + rng.range(&(15.0..35.0)) * MM;
        super::cable_in(&mut b, &cable, exits, gm, (far, &wall_lay), strip, &cores, &lay, rng);
        cables += 1;
    }

    let slot_w = rail_len - 10.0 * MM;
    let slot = Vec2::new(0.5 * slot_w, 0.5 * 45.5 * MM);
    let cuts: Vec<Vec<Vec2>> = (0..rows).map(|r| rect(Vec2::new(0.0, row_y(r)) - slot, Vec2::new(0.0, row_y(r)) + slot)).collect();
    let mut cover = Part::new("distribution_cover", format!("Distribution board cover, {rows} rows of {modules} modules"));
    let cm_mat = cover.material(plastic.clone());
    let inner = rounded_rect(Vec2::new(width - 2.0 * wall - 0.6 * MM, height - 2.0 * wall - 0.6 * MM), (corner - wall).max(1.0 * MM));
    let mut holes = cuts.clone();
    holes.extend(cover_spots.iter().map(|s| circle_at(*s, 2.2 * MM, 16)));
    cover.add(cm_mat, &crate::mesh::prism(&inner, &holes, depth - cover_t, depth, 0.6 * MM));
    let label_m = cover.material(Material::plastic(Vec3::new(0.9, 0.9, 0.88), 0.5));
    for r in 0..rows {
        let y = row_y(r) + 45.5 * MM * 0.5 + 9.0 * MM;
        cover.add(
            label_m,
            &crate::mesh::cuboid(
                Vec3::new(-0.5 * slot_w, y - 5.0 * MM, depth - 0.1 * MM),
                Vec3::new(0.5 * slot_w, y + 5.0 * MM, depth + 0.4 * MM),
            ),
        );
    }
    cover.hull(hull::cuboid(Vec3::new(-hw + wall, -hh + wall, depth - cover_t), Vec3::new(hw - wall, hh - wall, depth)));
    let cover = b.a.part(cover);
    let mut cover_deps = device_members.clone();
    cover_deps.extend(&cores_in);
    cover_deps.push(body_m);
    let cover_m = b.place(cover, Affine3A::IDENTITY, &cover_deps);
    let screw = b.kit.machine_screw(&mut b.a, rng, MachineForm::SlottedCheese, Metric::of(4.0), 16.0);
    for s in &cover_spots {
        b.place_covered(screw, along(Vec3::new(s.x, s.y, depth), Vec3::Z), &[cover_m]);
    }
    let mut strips = 0;
    for (r, &used) in used_modules.iter().enumerate() {
        let free = modules - used;
        if free == 0 {
            continue;
        }
        let w = free as f32 * module;
        let x0 = -0.5 * rail_len + 10.0 * MM + used as f32 * module;
        let mut strip = Part::new("blanking_strip", format!("Blanking strip, {free} modules"));
        let sm = strip.material(plastic.clone());
        let section =
            [Vec2::new(0.0, -22.5 * MM), Vec2::new(0.0, 22.5 * MM), Vec2::new(3.5 * MM, 22.0 * MM), Vec2::new(3.5 * MM, -22.0 * MM)];
        strip.add(sm, &extrude_x(&section, &[], 0.0, w, 0.4 * MM));
        for k in 0..free.div_ceil(3) {
            let cx = (k as f32 * 3.0 + 1.0) * module;
            strip.add(
                sm,
                &crate::mesh::cuboid(Vec3::new(cx - 2.0 * MM, -24.0 * MM, -cover_t - 2.0 * MM), Vec3::new(cx + 2.0 * MM, 24.0 * MM, 0.0)),
            );
        }
        strip.hull(hull::cuboid(Vec3::new(0.0, -22.5 * MM, -cover_t - 2.0 * MM), Vec3::new(w, 22.5 * MM, 3.5 * MM)));
        let part = b.a.part(strip);
        let at = Affine3A::from_translation(Vec3::new(x0, row_y(r), depth));
        b.place_covered(part, at, &[cover_m]);
        strips += 1;
    }

    let clear = rng.chance(0.5);
    let door_h = rng.range(&(16.0..22.0)) * MM;
    let t = 2.5 * MM;
    let mut door = Part::new(
        "distribution_door",
        format!("Distribution board door, {}", if clear { "smoked clear polycarbonate" } else { color_name }),
    );
    let dm = door.material(if clear { Material::glass(1.585).tint(Vec3::new(0.72, 0.74, 0.76)).roughness(0.04) } else { plastic.clone() });
    let profile = [Vec2::new(-t, door_h - t), Vec2::new(-t, 0.0), Vec2::new(0.0, 0.0), Vec2::new(0.0, door_h)];
    let mut pan = lathe(&outline, &profile);
    pan.append(&cap(&outline, 0.0, door_h, true, &[]));
    pan.append(&cap(&outline, -t, door_h - t, false, &[]));
    door.add(dm, &pan.transformed(upright(depth + 1.0 * MM)));
    let frame_m = door.material(plastic);
    let z_front = depth + 1.0 * MM + door_h;
    door.add(
        frame_m,
        &rounded_box(
            Vec3::new(0.5 * width - 4.0 * MM, -18.0 * MM, z_front - 6.0 * MM),
            Vec3::new(0.5 * width + 4.0 * MM, 18.0 * MM, z_front + 2.0 * MM),
            1.5 * MM,
        ),
    );
    for &y in &hinge_ys {
        door.add(
            frame_m,
            &rounded_box(
                Vec3::new(-0.5 * width - 6.0 * MM, y - 1.5 * MM, depth + 1.0 * MM),
                Vec3::new(-0.5 * width + 4.0 * MM, y + 10.0 * MM, depth + 9.0 * MM),
                1.5 * MM,
            ),
        );
        door.add(
            frame_m,
            &cylinder(2.0 * MM, -13.0 * MM, 10.0 * MM, 0.3 * MM, 16).transformed(Affine3A::from_translation(Vec3::new(
                hinge_at.x,
                y,
                hinge_at.z + 2.0 * MM,
            ))),
        );
    }
    door.hull(hull::cuboid(Vec3::new(-hw, -hh, depth + 1.0 * MM), Vec3::new(hw, hh, z_front)));
    let door = b.a.part(door);
    let link = b.a.joint("door", Joint::revolute("door", 0, 0, Vec3::Y, hinge_at + Vec3::Z * 2.0 * MM, -1.9..0.0));
    b.place_on(link, door, Affine3A::IDENTITY, &[body_m]);

    let mut a = b.a;
    a.name = format!(
        "Distribution board {rows}×{modules} modules, {:.0}×{:.0}×{:.0} mm, {color_name}, {} breakers, {} cables, {strips} blanking strips, {} door",
        width / MM,
        height / MM,
        (depth + door_h) / MM,
        used_modules.iter().map(|u| u - rcd_poles as usize).sum::<usize>(),
        cables,
        if clear { "clear" } else { "opaque" }
    );
    a
}
