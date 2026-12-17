use rrender_industrial::families::molded::{
    ControlKnob, FuseHolder, HingedBox, HousingHalf, InstallationBox, Opening, PartsBin, PipeClip, PlugHousing, Resin, ScrewCap, Snaps,
    TerminalCover, WiringDuct,
};
use rrender_model::Rng;

mod common;

use common::{assert_deterministic, assert_near, assert_seeds_checked, assert_symmetry_holds, half_width_at, positions, slice};

const MM: f32 = 0.001;

#[test]
fn pipe_clips_follow_the_pipe() {
    let rng = &mut Rng::new(3);
    let resin = Resin::technical(rng);
    let mut widths = Vec::new();
    for od in [12.0 * MM, 25.0 * MM] {
        let mut clip = PipeClip::for_pipe(od, resin, rng);
        clip.double = false;
        clip.peg = false;
        let part = clip.build(rng);
        let b = part.bounds();
        assert_near(b.min.y, 0.0, 0.3 * MM, "base");
        let foot = positions(&part).iter().filter(|p| p.y < 0.5 * MM).map(|p| p.x).fold(0.0, f32::max);
        assert_near(foot, 0.485 * od + clip.wall() + MM, 0.3 * MM, "base's half width");
        assert_near(b.max.z - b.min.z, clip.width, 0.4 * MM, "width along the pipe");
        let bore = clip.bores()[0];
        assert_near(bore.y, clip.base_height + 0.485 * od, 1e-6, "bore axis");
        widths.push(b.max.x - b.min.x);
    }
    assert!(widths[1] > widths[0] + 12.0 * MM, "{widths:?}");
}

#[test]
fn terminal_covers_open_over_each_pole() {
    let rng = &mut Rng::new(8);
    let cover = TerminalCover::for_terminals(5, 5.08 * MM, Resin::electrical(rng), rng);
    let x = cover.poles_x();
    assert_eq!(x.len(), 5);
    assert_near(x[0] + x[4], 0.0, 1e-7, "centered");
    for w in x.windows(2) {
        assert_near(w[1] - w[0], 5.08 * MM, 1e-6, "pole pitch");
    }
    let b = cover.build(rng).bounds();
    assert!(b.min.x < x[0] - 0.4 * cover.pitch && b.max.x > x[4] + 0.4 * cover.pitch, "the cover spans its poles");
}

#[test]
fn builds_are_deterministic() {
    let clip = PipeClip::sample(&mut Rng::new(11));
    assert_deterministic(|r| clip.build(r));
    let knob = ControlKnob::sample(&mut Rng::new(12));
    assert_deterministic(|r| knob.build(r));
}

#[test]
fn knobs_stand_on_their_foot() {
    let rng = &mut Rng::new(7);
    let mut knob = ControlKnob::for_shaft(6.0 * MM, false, rng);
    knob.cap = false;
    knob.skirt = true;
    let part = knob.build(rng);
    let b = part.bounds();
    assert_near(b.min.y, 0.0, 0.3 * MM, "foot");
    assert_near(b.max.y, knob.height, 0.4 * MM, "top");
    assert_near(b.max.x.max(-b.min.x), knob.skirt_radius, 0.4 * MM, "skirt");
    assert!(knob.bore_depth() < knob.height);
    assert_eq!(knob.shaft, 6.0 * MM);
}

#[test]
fn screw_caps_open_at_the_origin() {
    let rng = &mut Rng::new(21);
    let mut cap = ScrewCap::for_neck(28.0 * MM, rng);
    cap.band = false;
    let part = cap.build(rng);
    let b = part.bounds();
    assert_near(b.min.y, 0.0, 0.3 * MM, "open edge");
    assert_near(b.max.y, cap.height, 0.3 * MM, "top");
    assert_near(cap.thread().0, 28.0 * MM, 1e-6, "thread");
}

#[test]
fn wiring_ducts_are_cut_to_length() {
    let rng = &mut Rng::new(4);
    let mut duct = WiringDuct::new(40.0 * MM, 60.0 * MM, 200.0 * MM, rng);
    duct.covered = false;
    assert_near(duct.length(), 200.0 * MM, 0.5 * duct.pitch, "length");
    let part = duct.build(rng);
    let b = part.bounds();
    assert_near(b.max.z - b.min.z, duct.length(), 0.3 * MM, "length");
    assert_near(b.min.y, 0.0, 0.3 * MM, "base");
    assert_near(b.max.y, 60.0 * MM, 0.3 * MM, "height");
    assert_near(b.max.x - b.min.x, 40.0 * MM, 0.3 * MM, "width");
    let slots = duct.mounting_slots();
    assert_eq!(slots.len(), 5);
    assert!(slots.iter().all(|s| s.z.abs() < 0.5 * duct.length()));
}

#[test]
fn sockets_have_their_contacts_on_the_mating_face() {
    let rng = &mut Rng::new(9);
    let mut socket = PlugHousing::sample(rng);
    (socket.socket, socket.cols, socket.rows, socket.pitch) = (true, 6, 2, 2.54 * MM);
    let part = socket.build(rng);
    let b = part.bounds();
    let size = socket.size();
    assert_near(b.max.x - b.min.x, size.x, 0.3 * MM, "width");
    assert_near(b.max.z - b.min.z, size.y, 0.3 * MM, "depth");
    assert_near(b.max.y, socket.height, 0.3 * MM, "mating face");
    assert_near(b.min.y, -2.0 * MM - 0.4 * socket.height, 0.05 * MM, "pin tails");
    let contacts = socket.contacts();
    assert_eq!(contacts.len(), 12);
    assert_near(contacts[5].x - contacts[0].x, 5.0 * 2.54 * MM, 1e-5, "pitch");
}

#[test]
fn fuse_holder_nuts_reach_the_panel() {
    let rng = &mut Rng::new(2);
    let resin = Resin::electrical(rng);
    let holder = FuseHolder::for_fuse(true, resin, rng);
    assert_eq!(holder.thread(), (16.0 * MM, 1.0 * MM));
    let part = holder.build(rng);
    let nut = &part.articulation.joints[1];
    assert_eq!(nut.name, "nut");
    let panels = holder.panel_thickness();
    for p in [panels.start, 0.5 * (panels.start + panels.end), panels.end] {
        let q = holder.nut_value(p);
        assert!(nut.limits.start - 1e-3 <= q && q <= nut.limits.end + 1e-3, "{p}: {q} outside {:?}", nut.limits);
    }
    let flange = part.pieces[0].mesh.positions.iter().filter(|p| p.y > -0.1 * MM).map(|p| p.y).fold(f32::INFINITY, f32::min);
    assert_near(flange, 0.0, 0.2 * MM, "flange underside");
}

#[test]
fn installation_boxes_space_their_gangs() {
    let rng = &mut Rng::new(6);
    let mut b = InstallationBox::sample(rng);
    b.gangs = 2;
    let part = b.build(rng);
    let bounds = part.bounds();
    assert_near(bounds.max.y, b.depth, 0.3 * MM, "rim");
    assert_near(bounds.min.y, 0.0, 0.3 * MM, "floor");
    let rim = positions(&part).iter().filter(|p| p.y > b.depth - 0.5 * MM).map(|p| p.x).fold(0.0, f32::max);
    assert_near(rim, 0.5 * (InstallationBox::PITCH + InstallationBox::INSIDE) + b.wall, 0.4 * MM, "half length");
    let screws = b.device_screws();
    assert_eq!(screws.len(), 4);
    assert_near(screws[1].x - screws[0].x, InstallationBox::SCREWS, 1e-5, "device screws");
}

#[test]
fn parts_bins_narrow_towards_the_floor() {
    for seed in 0..8 {
        let rng = &mut Rng::new(seed);
        let b = PartsBin::sample(rng);
        let part = b.build(rng);
        for at in [0.25, 0.5] {
            let y = at * b.height;
            let wall = 0.5 * b.width - (b.height + b.edge - y) * b.draft.tan();
            assert_near(half_width_at(&part, y), wall, 0.15 * MM, "bin wall");
        }
    }
}

#[test]
fn housing_halves_narrow_towards_the_floor() {
    for seed in 0..8 {
        let rng = &mut Rng::new(seed);
        let mut h = HousingHalf::sample(rng);
        (h.ears, h.snaps, h.opening, h.draft) = (false, Snaps::None, Opening::None, 1.5f32.to_radians());
        let part = h.build(rng);
        for at in [0.3, 0.7] {
            let y = h.edge + at * (h.height - h.edge);
            let wall = 0.5 * h.width - (h.height + h.edge - y) * h.draft.tan();
            assert_near(half_width_at(&part, y), wall, 0.08 * MM, "housing wall");
        }
    }
}

#[test]
fn hinged_boxes_narrow_away_from_the_parting_line() {
    for seed in 0..8 {
        let rng = &mut Rng::new(seed);
        let b = HingedBox::sample(rng);
        let part = b.build(rng);
        let top = b.base_height + b.lid_height + 0.2 * MM;
        for (height, y) in [(b.base_height, 0.5 * b.base_height), (b.lid_height, top - 0.5 * b.lid_height)] {
            let wall = 0.5 * b.width - (0.5 * height + b.edge) * b.draft.tan();
            assert_near(half_width_at(&part, y), wall, 0.1 * MM, "box wall");
        }
    }
}

#[test]
fn installation_boxes_narrow_towards_the_back() {
    for seed in 0..8 {
        let rng = &mut Rng::new(seed);
        let mut b = InstallationBox::sample(rng);
        b.gangs = 1;
        let part = b.build(rng);
        let radius = |y: f32| slice(&part, y).iter().filter(|p| p.x.abs() < 2.0 * MM).map(|p| p.z.abs()).fold(0.0, f32::max);
        let rim = 0.5 * InstallationBox::INSIDE + b.wall;
        for at in [0.2, 0.7] {
            let y = at * b.depth;
            assert_near(radius(y), rim - (b.depth + 2.0 * b.wall - y) * b.draft.tan(), 0.15 * MM, "box radius");
        }
    }
}

#[test]
fn knobs_and_caps_declare_only_the_symmetry_their_bores_and_bands_keep() {
    assert_symmetry_holds("control_knob", 0..24);
    assert_symmetry_holds("screw_cap", 0..24);
}

#[test]
fn clips_grilles_and_housing_halves_pass_their_checks() {
    assert_seeds_checked("pipe_clip", &[(203, "snap-in"), (166_312, "fir-tree peg")]);
    assert_seeds_checked("vent_grille", &[(214, "204×204, louvered"), (166_312, "204×204, louvered")]);
    assert_seeds_checked("plastic_housing", &[(220, "housing half")]);
}
