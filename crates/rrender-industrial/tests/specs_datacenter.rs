use glam::{Vec3, Vec3Swizzles};
use rrender_industrial::Part;
use rrender_industrial::families::datacenter::*;
use rrender_model::Aabb;
use rrender_model::Rng;

mod common;

use common::{assert_deterministic, assert_seeds_checked, near};

const MM: f32 = 0.001;

fn base_bounds(part: &Part) -> Aabb {
    part.pieces.iter().filter(|p| p.link == 0 && !p.mesh.positions.is_empty()).fold(Aabb::EMPTY, |b, p| b.union(p.mesh.bounds()))
}

#[test]
fn rack_units_follow_eia_310() {
    assert!(near(U, 44.45 * MM, 1e-6));
    let steps = [U_HOLES[1] - U_HOLES[0], U_HOLES[2] - U_HOLES[1], U + U_HOLES[0] - U_HOLES[2]];
    for (s, want) in steps.iter().zip([15.875, 15.875, 12.7]) {
        assert!(near(*s, want * MM, 1e-5), "hole step {s}");
    }
    assert!(near(PANEL_WIDTH, 482.6 * MM, 1e-6) && near(HOLE_SPACING, 465.1 * MM, 1e-6) && near(OPENING, 450.0 * MM, 1e-6));
}

#[test]
fn drives_have_their_sff_outlines_and_holes() {
    for seed in 0..8 {
        let mut rng = Rng::new(seed);
        for s in [
            DiskDrive::lff(&mut rng),
            DiskDrive::sff(Media::Hdd, &mut rng),
            DiskDrive::sff(Media::Ssd, &mut rng),
            DiskDrive::sff(Media::Nvme, &mut rng),
        ] {
            let size = s.size();
            let (w, l) = if s.form == DriveForm::Lff { (101.6, 147.0) } else { (69.85, 100.45) };
            assert!(near(size.x, w * MM, 1e-5) && near(size.z, l * MM, 1e-5), "{size}");
            let b = s.build(&mut rng).bounds();
            assert!(near(b.max.x - b.min.x, size.x, 0.05 * MM), "{s:?}: width {}", b.max.x - b.min.x);
            assert!(near(b.min.z, -size.z, 0.05 * MM) && near(b.max.z, 0.0, 0.05 * MM), "{s:?}: {b:?}");
            assert!(b.min.y >= -0.01 * MM && b.max.y <= size.y + 0.6 * MM, "{s:?}: height {b:?}");
            let bottom = s.bottom_holes();
            let across = bottom.iter().map(|p| p.x).fold(f32::MIN, f32::max) - bottom.iter().map(|p| p.x).fold(f32::MAX, f32::min);
            assert!(near(across, if s.form == DriveForm::Lff { 95.25 } else { 61.72 } * MM, 1e-4), "{across}");
            for p in s.side_holes() {
                assert!(near(p.x.abs(), 0.5 * size.x, 1e-6) && p.z < 0.0 && p.z > -size.z);
            }
            let c = s.connector();
            assert!(near(c.z, -size.z, 1e-6) && c.x.abs() < 0.5 * size.x);
        }
    }
}

#[test]
fn drives_fit_their_carriers() {
    for seed in 0..6 {
        let mut rng = Rng::new(seed);
        for form in [DriveForm::Lff, DriveForm::Sff] {
            let carrier = DriveCarrier::new(form, &mut rng);
            let drive = if form == DriveForm::Lff { DiskDrive::lff(&mut rng) } else { DiskDrive::sff(Media::Hdd, &mut rng) };
            let c = base_bounds(&carrier.build(&mut rng));
            let size = carrier.size();
            assert!(near(c.max.x - c.min.x, size.x, 0.2 * MM) && near(c.min.z, -size.z, 0.2 * MM), "{form:?}: {c:?}");
            let d = drive.build(&mut rng).bounds().transform(&carrier.drive_at());
            assert!(d.min.x >= c.min.x && d.max.x <= c.max.x && d.max.y <= size.y + 0.1 * MM, "{form:?}: drive {d:?} in {c:?}");
            assert!(d.max.z < -10.0 * MM && d.min.z > -size.z - 1.0 * MM, "{form:?}: drive {d:?}");
        }
    }
}

#[test]
fn e1s_and_m2_follow_their_form_factors() {
    let mut rng = Rng::new(3);
    let e = E1sSsd::sample(&mut rng);
    let b = e.build(&mut rng).bounds();
    assert!(near(b.max.x - b.min.x, 31.5 * MM, 0.05 * MM) && near(b.min.z, -e.size().z, 0.05 * MM), "{b:?}");
    for length in [42.0, 60.0, 80.0, 110.0] {
        let s = M2Ssd::new(length * MM, &mut rng);
        let b = s.build(&mut rng).bounds();
        assert!(
            near(b.max.z - b.min.z, 22.0 * MM, 0.05 * MM) && near(b.min.x, 0.0, 1e-5) && near(b.max.x, length * MM, 1e-5),
            "{length}: {b:?}"
        );
        assert!(near(s.mount().x, length * MM, 1e-6));
    }
}

#[test]
fn dimms_follow_jedec_and_seat_in_their_slots() {
    for seed in 0..6 {
        let mut rng = Rng::new(seed);
        let dimm = Dimm::sample(&mut rng);
        let part = dimm.build(&mut rng);
        let b = part.bounds();
        assert!(near(b.max.x - b.min.x, 133.35 * MM, 0.05 * MM), "length {}", b.max.x - b.min.x);
        assert!(near(b.max.y, dimm.height, 0.05 * MM) && b.min.y >= -1e-5, "height {b:?}");
        assert!(b.max.z - b.min.z <= dimm.thickness() + 0.9 * MM, "thickness {}", b.max.z - b.min.z);
        let slot = DimmSlot::new(dimm.generation, &mut rng);
        let seated = part.bounds().transform(&slot.seat());
        assert!(seated.min.y > 1.0 * MM && seated.min.y < 2.0 * MM, "seat {seated:?}");
        assert!(near(dimm.generation.key(), if dimm.generation == DimmGeneration::Ddr4 { -3.85 } else { -1.65 } * MM, 1e-6));
        let s = slot.build(&mut rng);
        assert!(s.articulation.joints.iter().all(|j| j.limits.end <= 0.4), "latches open about 20°");
    }
}

#[test]
fn cpus_seat_in_their_sockets_under_their_coolers() {
    for (k, row) in SOCKETS.iter().enumerate() {
        let mut rng = Rng::new(k as u64);
        let cpu = CpuPackage::for_socket(k, &mut rng);
        let b = cpu.build(&mut rng).bounds();
        assert!(near(b.max.x - b.min.x, (row.package.x + 6.0 + 3.0 + 2.0).max(row.package.x) * MM, 12.0 * MM), "{}: {b:?}", row.name);
        assert!(near(b.max.y, cpu.lid_top(), 0.05 * MM), "{}: lid top {} of {}", row.name, b.max.y, cpu.lid_top());
        let socket = CpuSocket::new(k, &mut rng);
        let lid = socket.seat().transform_point3(Vec3::new(0.0, cpu.lid_top(), 0.0));
        assert!(near(lid.y, socket.cooler().translation.y, 1e-6), "{}", row.name);
        let cooler = CpuCooler::new(CoolerStyle::Passive1U, k, &mut rng);
        for (a, b) in cooler.screws().iter().zip(socket.studs()) {
            assert!(a.xz().distance(b.xz()) < 1e-6, "{}: screw {a} over stud {b}", row.name);
        }
        let c = cooler.build(&mut rng).bounds();
        assert!(near(c.max.y, cooler.height() + 2.0 * MM, 4.0 * MM) && c.max.y < 1.5 * 44.45 * MM, "{}: 1U cooler {c:?}", row.name);
    }
}

#[test]
fn pcie_cards_follow_cem() {
    for seed in 0..9 {
        let mut rng = Rng::new(seed);
        let card = PcieCard::sample(&mut rng);
        let part = card.build(&mut rng);
        let b = part.bounds();
        let h = if card.low_profile { 68.9 } else { 111.15 };
        assert!(near(card.height(), h * MM, 1e-6));
        assert!(
            near(b.max.y - b.min.y, card.bracket_height(), 2.0 * MM) && near(b.max.y, card.tab_top(), 0.1 * MM),
            "{:?}: {b:?}",
            card.kind
        );
        assert!(near(b.min.x, card.bracket_face() - 11.43 * MM, 0.1 * MM), "{:?}: bracket {b:?}", card.kind);
        let slot = PcieSlot::new(card.lanes, &mut rng);
        assert!(slot.length() >= card.finger_length(), "fingers fit the slot");
        let seated = b.transform(&slot.seat());
        assert!(seated.min.y < 0.0, "the bracket's tongue reaches below the board's top");
    }
}

#[test]
fn psus_have_the_crps_outline() {
    let mut rng = Rng::new(1);
    let psu = ServerPsu::crps(&mut rng);
    assert_eq!(psu.size(), Vec3::new(73.5, 39.0, 185.0) * MM);
    let part = psu.build(&mut rng);
    let b = base_bounds(&part);
    assert!(near(b.max.x - b.min.x, 73.5 * MM, 0.1 * MM) && near(b.max.y, 39.0 * MM, 0.05 * MM), "{b:?}");
    assert!(near(b.min.z, psu.connector().z, 0.05 * MM), "{b:?}");
    let names: Vec<&str> = part.articulation.links.iter().map(String::as_str).collect();
    assert_eq!(names, ["base", "handle", "latch"]);
}

#[test]
fn chassis_parts_fit_the_rack() {
    for seed in 0..8 {
        let mut rng = Rng::new(seed);
        let tub = ChassisTub::sample(&mut rng);
        let b = tub.build(&mut rng).bounds();
        assert!(near(b.max.x - b.min.x, tub.width + 6.4 * MM, 0.1 * MM) && b.max.x - b.min.x < OPENING, "width {b:?}");
        assert!(near(b.max.y, tub.wall_height(), 0.05 * MM) && near(b.min.y, 0.0, 1e-6), "height {b:?}");
        assert!(near(tub.height(), tub.units as f32 * U - 0.8 * MM, 1e-6));
        if let Some(carrier) = tub.carrier(&mut rng) {
            let size = carrier.size();
            let boxes: Vec<Aabb> = tub
                .bays()
                .iter()
                .map(|at| Aabb { min: Vec3::new(-0.5 * size.x, 0.0, -size.z), max: Vec3::new(0.5 * size.x, size.y, 0.0) }.transform(at))
                .collect();
            for (i, a) in boxes.iter().enumerate() {
                assert!(
                    a.min.x > -0.5 * tub.width && a.max.x < 0.5 * tub.width && a.min.y > 0.0 && a.max.y < tub.wall_height(),
                    "bay {i} {a:?}"
                );
                assert!(a.min.z > -tub.cage_depth() - 1e-4, "bay {i} reaches past the backplane");
                for c in &boxes[i + 1..] {
                    let overlap = (a.max - c.min).min(c.max - a.min);
                    assert!(overlap.min_element() < 1e-5, "bays overlap: {a:?} {c:?}");
                }
            }
        }
        let ear = RackEar::new(tub.units, false, tub.width, &mut rng);
        let e = ear.build(&mut rng).bounds();
        assert!(near(e.max.x, 0.5 * PANEL_WIDTH, 0.05 * MM), "ear {e:?}");
        for s in ear.screws() {
            assert!(near(s.x, 0.5 * HOLE_SPACING, 1e-6) && near((s.y / U).fract() * U, U_HOLES[1], 1e-5));
        }
        let left = RackEar::new(tub.units, true, tub.width, &mut rng).build(&mut rng).bounds();
        assert!(near(left.min.x, -0.5 * PANEL_WIDTH, 0.05 * MM));
        let cover = TopCover::for_tub(&tub, &mut rng);
        let c = cover.build(&mut rng).bounds();
        assert!(near(c.max.y, tub.height(), 1.2 * MM) && c.max.y <= tub.units as f32 * U, "cover {c:?}");
        let rail = SlideRail {
            studs: tub.rail_studs().iter().filter(|s| s.x > 0.0).map(|s| s.z - (RackEar::flange_z() - 2.0 * MM)).collect(),
            ..SlideRail::new(tub.depth - 60.0 * MM, tub.width, &mut rng)
        };
        assert!(2.0 * rail.thickness() + tub.width <= OPENING, "slides fit the opening");
        assert!(near(rail.hole_offset + 0.5 * tub.width, 0.5 * HOLE_SPACING, 1e-6));
    }
}

#[test]
fn slide_rails_telescope() {
    let mut rng = Rng::new(4);
    let rail = SlideRail::sample(&mut rng);
    let part = rail.build(&mut rng);
    let joints = &part.articulation.joints;
    assert_eq!(joints.len(), 2);
    assert!(joints.iter().all(|j| j.axis == Vec3::Z && near(j.limits.end, 0.5 * rail.travel, 1e-6)));
    let t = part.articulation.link_transforms(&[0.5 * rail.travel, 0.5 * rail.travel]);
    assert!(near(t[2].translation.z, rail.travel, 1e-5));
    let members: f32 = [RailMember::Outer, RailMember::Intermediate, RailMember::Inner]
        .iter()
        .map(|&m| rail.member(m, &mut rng).triangle_count() as f32)
        .sum();
    assert!(near(members, part.triangle_count() as f32, 1.0));
    let b = part.bounds();
    assert!(b.max.x - b.min.x <= rail.hole_offset + 9.5 * MM && near(b.max.z, 4.0 * MM, 0.1 * MM), "{b:?}");
}

#[test]
fn fan_modules_take_their_fans() {
    for fan in [40, 60, 80] {
        let mut rng = Rng::new(fan as u64);
        let m = FanModule::new(fan, &mut rng);
        let b = base_bounds(&m.build(&mut rng));
        let s = m.size();
        assert!(near(b.max.x - b.min.x, s.x, 0.2 * MM) && near(b.min.z, -s.z, 0.2 * MM) && b.min.y >= -0.1 * MM, "{fan}: {b:?}");
        assert!(s.x > fan as f32 * MM && s.y > fan as f32 * MM);
    }
}

#[test]
fn builds_are_deterministic() {
    let tub = ChassisTub::new(2, &mut Rng::new(9));
    assert_deterministic(|r| tub.build(r));
    let card = PcieCard::gpu(&mut Rng::new(2));
    assert_deterministic(|r| card.build(r));
}

#[test]
fn cold_plate_hoses_leave_their_fittings() {
    let mut rng = Rng::new(6);
    for socket in 0..SOCKETS.len() {
        let plate = CpuCooler::new(CoolerStyle::ColdPlate, socket, &mut rng);
        let part = plate.build(&mut rng);
        let exits = plate.cable_exits();
        assert_eq!(exits.len(), 2);
        for e in &exits {
            let barb: Vec<Vec3> =
                part.pieces.iter().flat_map(|p| p.mesh.positions.iter()).filter(|v| v.y > e.point().y + 1.0 * MM).copied().collect();
            assert!(barb.iter().any(|v| v.xz().distance(e.point().xz()) < 0.5 * e.diameter), "socket {socket}");
        }
        assert!(CpuCooler::new(CoolerStyle::Passive2U, socket, &mut rng).cable_exits().is_empty());
    }
}

#[test]
fn a_vented_4u_front_stays_within_the_triangle_limit() {
    assert_seeds_checked("chassis_tub", &[(202, "4U server chassis"), (210, "4U server chassis")]);
}
