use glam::{Affine3A, Mat3, Vec2, Vec3};
use rrender_model::Rng;

use super::enclosure::SteelCabinet;
use super::fasteners::Fasteners;
use super::{Builder, Ferrules, RailRow, WirePort, terminal_strip};
use crate::Joint;
use crate::assembly::{Assembly, Dressing};
use crate::cabling::kinds::WIRE_COLORS;
use crate::cabling::{Cable, Lay, Via, dress, layout};
use crate::families::consumables::PushRivet;
use crate::families::electrical::{
    ButtonStyle, CableGland, CircuitBreaker, Contactor, EmergencyStop, PlcModule, PowerSupply, Pushbutton, Relay, SelectorSwitch, Signal,
    TERMINAL_SIZES,
};
use crate::families::handling::QuarterTurnLock;
use crate::families::molded::WiringDuct;
use crate::families::screws::{Coating, MachineForm};
use crate::families::switchgear::{CabinetPlate, CabinetPlateHole, CombBusbar, FilterFan, StackLight, StackMount};
use crate::hull;
use crate::mesh::{along, circle_at, rect};
use crate::metric::{MM, Metric};

#[derive(Clone)]
struct Model {
    part: usize,
    width: f32,
    half_h: f32,
    depth: f32,
    ports: Vec<f32>,
    port_z: f32,
}

impl Model {
    fn new(b: &mut Builder, part: crate::Part, half_h: f32, ports: Vec<f32>, port_z: f32) -> Self {
        let bb = part.bounds();
        let (width, depth) = (bb.max.x - bb.min.x, bb.max.z);
        Self { part: b.a.part(part), width, half_h, depth, ports, port_z: port_z * depth }
    }
}

fn spread(width: f32, n: usize) -> Vec<f32> {
    (0..n).map(|k| -0.5 * width + (k as f32 + 0.5) * width / n as f32).collect()
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum RowKind {
    Protection,
    Control,
    Terminals,
}

struct Row {
    kind: RowKind,
    items: Vec<(usize, f32)>,
    blocks: (usize, usize, usize),
    half_h: f32,
    depth: f32,
    comb: Option<(usize, usize)>,
    tail: usize,
}

struct Catalog {
    models: Vec<Model>,
    breaker_module: f32,
}

fn protection_row(b: &mut Builder, cat: &mut Catalog, length: f32, rng: &mut Rng) -> Row {
    let mut items = Vec::new();
    let mut used = 0.0;
    let push = |items: &mut Vec<(usize, f32)>, m: usize, gap: f32, cat: &Catalog, used: &mut f32| -> bool {
        let w = cat.models[m].width + gap;
        if *used + w > length {
            return false;
        }
        *used += w;
        items.push((m, gap));
        true
    };
    let white = rng.chance(0.4);
    let module = *rng.choose(&[17.5, 18.0]) * MM;
    cat.breaker_module = module;
    let make = |b: &mut Builder, rcd: bool, poles: u32, rng: &mut Rng| {
        let mut s = CircuitBreaker::with_poles(rcd, poles, rng);
        (s.white, s.module) = (white, module);
        let part = s.build(rng);
        Model::new(b, part, 0.5 * s.height, spread(s.width(), poles as usize), 0.45)
    };
    if rng.chance(0.8) {
        let main = make(b, rng.chance(0.3), if rng.chance(0.3) { 4 } else { 3 }, rng);
        cat.models.push(main);
        push(&mut items, cat.models.len() - 1, 0.0, cat, &mut used);
    }
    let mcb = make(b, false, 1, rng);
    cat.models.push(mcb);
    let mcb_m = cat.models.len() - 1;
    let n = rng.count(&(2..9)) as usize;
    let start = items.len();
    let gap = if items.is_empty() { 0.0 } else { rng.range(&(0.0..12.0)) * MM };
    for k in 0..n {
        if !push(&mut items, mcb_m, if k == 0 { gap } else { 0.0 }, cat, &mut used) {
            break;
        }
    }
    let comb = (items.len() - start >= 2 && rng.chance(0.7)).then_some((start, items.len()));
    if rng.chance(0.65) {
        let s = PowerSupply::rated(*rng.choose(&[30, 60, 60, 100, 120, 240]), rng);
        let part = s.build(rng);
        let ports = spread(s.width, if s.width > 50.0 * MM { 4 } else { 2 });
        cat.models.push(Model::new(b, part, 0.5 * s.height, ports, 0.55));
        let gap = rng.range(&(5.0..20.0)) * MM;
        push(&mut items, cat.models.len() - 1, gap, cat, &mut used);
    }
    finish_row(RowKind::Protection, items, comb, cat)
}

fn control_row(b: &mut Builder, cat: &mut Catalog, length: f32, rng: &mut Rng) -> Row {
    let mut items = Vec::new();
    let mut used = 0.0;
    let mut add = |items: &mut Vec<(usize, f32)>, m: usize, gap: f32, cat: &Catalog| -> bool {
        let w = cat.models[m].width + gap;
        if used + w > length {
            return false;
        }
        used += w;
        items.push((m, gap));
        true
    };
    if rng.chance(0.45) {
        let cpu = PlcModule { cpu: true, channels: 14, function: "CPU", ..PlcModule::sample(rng) };
        let cpu = PlcModule { width: rng.range(&(70.0..110.0)) * MM, ..cpu };
        let part = cpu.build(rng);
        cat.models.push(Model::new(b, part, 0.5 * cpu.height, spread(cpu.width, 4), 0.8));
        add(&mut items, cat.models.len() - 1, 0.0, cat);
        let io = cpu.io_module(rng);
        let part = io.build(rng);
        cat.models.push(Model::new(b, part, 0.5 * io.height, spread(io.width, 2), 0.8));
        let io_m = cat.models.len() - 1;
        for _ in 0..rng.count(&(1..5)) {
            if !add(&mut items, io_m, 0.0, cat) {
                break;
            }
        }
    }
    if rng.chance(0.7) || items.is_empty() {
        let s = Contactor { auxiliary: false, ..Contactor::sample(rng) };
        let part = s.build(rng);
        cat.models.push(Model::new(b, part, 0.5 * s.height, spread(s.width, 4), 0.4));
        let m = cat.models.len() - 1;
        let gap = if items.is_empty() { 0.0 } else { rng.range(&(5.0..15.0)) * MM };
        for k in 0..rng.count(&(1..4)) {
            if !add(&mut items, m, if k == 0 { gap } else { rng.range(&(0.0..3.0)) * MM }, cat) {
                break;
            }
        }
    }
    let slim = rng.chance(0.5);
    let s = Relay::new(slim, rng);
    let part = s.build(rng);
    cat.models.push(Model::new(b, part, 0.5 * s.height, if slim { vec![0.0] } else { spread(s.width, 2) }, 0.35));
    let m = cat.models.len() - 1;
    let gap = rng.range(&(5.0..15.0)) * MM;
    for k in 0..if slim { rng.count(&(3..9)) } else { rng.count(&(1..5)) } {
        if !add(&mut items, m, if k == 0 { gap } else { 0.0 }, cat) {
            break;
        }
    }
    finish_row(RowKind::Control, items, None, cat)
}

fn finish_row(kind: RowKind, items: Vec<(usize, f32)>, comb: Option<(usize, usize)>, cat: &Catalog) -> Row {
    let half_h = items.iter().map(|&(m, _)| cat.models[m].half_h).fold(0.0, f32::max);
    let depth = items.iter().map(|&(m, _)| cat.models[m].depth).fold(0.0, f32::max);
    Row { kind, items, blocks: (0, 0, 0), half_h, depth, comb, tail: 0 }
}

struct Duct {
    spec: WiringDuct,
    center: Vec3,
    vertical: bool,
    member: usize,
    wires: Vec<usize>,
}

impl Duct {
    fn frame(&self) -> Affine3A {
        let m = if self.vertical { Mat3::from_cols(Vec3::NEG_X, Vec3::Z, Vec3::Y) } else { Mat3::from_cols(Vec3::Y, Vec3::Z, Vec3::X) };
        Affine3A::from_mat3_translation(m, self.center)
    }

    fn slot(&self, along: f32) -> f32 {
        let (l, p) = (self.spec.length(), self.spec.pitch);
        let c = if self.vertical { self.center.y } else { self.center.x };
        let k = ((along - c + 0.5 * l - 0.5 * p) / p).round().clamp(0.0, (self.spec.slots - 1) as f32);
        c - 0.5 * l + (k + 0.5) * p
    }

    fn slot_z(&self, r: f32, rng: &mut Rng) -> f32 {
        let top = self.center.z + self.spec.height;
        let (lo, hi) = (top - self.spec.finger + 0.5 * self.spec.slot + r, top - 2.5 * MM - r);
        if hi > lo { rng.range(&(lo..hi)) } else { 0.5 * (lo + hi) }
    }

    fn across(&self, r: f32, rng: &mut Rng) -> f32 {
        let room = self.room(r);
        rng.range(&(-room..room.max(-room + 1e-4)))
    }

    fn room(&self, r: f32) -> f32 {
        (0.5 * self.spec.width - self.spec.wall - r - 1.0 * MM).max(0.0)
    }

    fn inside(&self) -> rrender_model::Aabb {
        let (half, w) = (0.5 * self.spec.length(), 0.5 * self.spec.width - self.spec.wall);
        let (lo, hi) = (self.center.z + self.spec.wall, self.center.z + self.spec.height - 1.5 * MM);
        let (x, y) = if self.vertical { (w, half) } else { (half, w) };
        rrender_model::Aabb {
            min: Vec3::new(self.center.x - x, self.center.y - y, lo),
            max: Vec3::new(self.center.x + x, self.center.y + y, hi),
        }
    }

    fn through(&self, port: &WirePort, r: f32, rng: &mut Rng) -> [Via; 2] {
        let (off, z) = (self.across(r, rng), self.slot_z(r, rng));
        let x = self.slot(port.tip.x);
        let wall = self.center.y - port.dir.y * (0.5 * self.spec.width + 3.0 * MM);
        let slot = (0.5 * self.spec.slot - r).clamp(0.0, 3.0 * MM);
        [
            Via::at(Vec3::new(x, wall, z)).room(Vec3::new(slot, 0.0, 2.0 * MM)),
            Via::at(Vec3::new(x, self.center.y + off, z)).room(Vec3::new(slot, 0.3 * self.room(r), 2.0 * MM)).taut(),
        ]
    }
}

struct Wiring {
    ferrules: Vec<(f32, Ferrules)>,
    lay: Lay,
}

impl Wiring {
    #[allow(clippy::too_many_arguments)]
    fn wire(
        &mut self,
        b: &mut Builder,
        (p, q): (&WirePort, &WirePort),
        via: &[Via],
        d: &[usize],
        ducts: &mut [Duct],
        section: f32,
        cable: &Cable,
        rng: &mut Rng,
    ) {
        let k = match self.ferrules.iter().position(|(s, _)| *s == section) {
            Some(k) => k,
            None => {
                self.ferrules.push((section, Ferrules::new(b, section, rng)));
                self.ferrules.len() - 1
            }
        };
        let inside: Vec<rrender_model::Aabb> = d.iter().map(|&k| ducts[k].inside()).collect();
        let members: Vec<usize> = d.iter().map(|&k| ducts[k].member).collect();
        let fs = super::wire(b, [p, q], via, &inside, cable, &self.ferrules[k].1, &members, &self.lay, rng);
        for &k in d {
            ducts[k].wires.extend(fs);
        }
    }
}

pub(super) fn control_panel(rng: &mut Rng) -> Assembly {
    let width = *rng.choose(&[300.0, 380.0, 400.0, 500.0, 600.0]) * MM;
    let height = *rng.choose(&[300.0, 380.0, 400.0, 500.0, 600.0, 600.0]) * MM;
    let mut cab = SteelCabinet::new(width, height, 0.0, rng);
    let mut b = Builder::new("control_panel", Affine3A::IDENTITY);
    let plate_size = cab.plate_size();
    let (px, py) = (0.5 * plate_size.x, 0.5 * plate_size.y);
    let zp = cab.plate_z();

    let dw = if width < 400.0 * MM { *rng.choose(&[25.0, 30.0]) } else { *rng.choose(&[30.0, 40.0, 40.0]) } * MM;
    let dh = *rng.choose(&[40.0, 60.0, 60.0]) * MM;
    let sides = rng.chance(0.75);
    let side_x = px - 6.0 * MM - 0.5 * dw;
    let (hx0, hx1) = if sides { (-side_x + 0.5 * dw, side_x - 0.5 * dw) } else { (-px + 6.0 * MM, px - 6.0 * MM) };
    let rail_x0 = hx0 + 6.0 * MM;
    let rail_len = hx1 - hx0 - 12.0 * MM;
    let gap = rng.range(&(20.0..26.0)) * MM;

    let mut cat = Catalog { models: Vec::new(), breaker_module: 17.5 * MM };
    let mut kinds = vec![RowKind::Protection, RowKind::Control];
    if rng.chance(0.3) {
        kinds.push(RowKind::Control);
    }
    kinds.push(RowKind::Terminals);
    let mut rows: Vec<Row> = Vec::new();
    for kind in kinds {
        let row = match kind {
            RowKind::Protection => protection_row(&mut b, &mut cat, rail_len - 10.0 * MM, rng),
            RowKind::Control => control_row(&mut b, &mut cat, rail_len - 10.0 * MM, rng),
            RowKind::Terminals => {
                let feed = 5 * rng.count(&(1..4)) as usize;
                let (n, pe) = (rng.below(3), 1 + rng.below(3));
                Row { kind, items: Vec::new(), blocks: (feed, n, pe), half_h: 27.0 * MM, depth: 60.0 * MM, comb: None, tail: 0 }
            }
        };
        if !row.items.is_empty() || kind == RowKind::Terminals {
            rows.push(row);
        }
    }
    let room = 2.0 * py - 12.0 * MM - dw;
    let need = |rows: &[Row]| rows.iter().map(|r| 2.0 * gap + 2.0 * r.half_h + dw).sum::<f32>();
    while need(&rows) > room && rows.len() > 1 {
        let drop = rows.iter().rposition(|r| r.kind == RowKind::Control).unwrap_or(rows.len() - 1);
        rows.remove(drop);
    }
    let y = py - 6.0 * MM - dw - need(&rows);
    if rows.len() == 1 && rows[0].kind == RowKind::Protection {
        let used: f32 = rows[0].items.iter().map(|&(m, g)| cat.models[m].width + g).sum();
        let room = rail_len - used - 45.0 * MM;
        rows[0].tail = ((room / (5.2 * MM)).floor() as usize).min(12);
        if rows[0].tail < 4 {
            rows[0].tail = 0;
        }
    }
    let spare = (y - (-py + 6.0 * MM)).max(0.0);
    let gap = gap + spare / (2 * rows.len()).max(1) as f32 * 0.5;

    let deepest = rows.iter().map(|r| r.depth).fold(0.0, f32::max);
    let front_of_devices = zp + 7.5 * MM + deepest + 12.0 * MM;

    let mut ops: Vec<(crate::Part, f32)> = Vec::new();
    if rng.chance(0.75) {
        for _ in 0..rng.count(&(1..6)) {
            let (part, pitch) = operator(cab.sheet, rng);
            ops.push((part, pitch));
        }
    }
    let filters = (height >= 380.0 * MM && rng.chance(0.4)).then(|| {
        let size = if width >= 500.0 * MM && height >= 500.0 * MM { 1 } else { 0 };
        (FilterFan::with_size(size, true, rng), FilterFan::with_size(size, false, rng))
    });
    let behind = ops.iter().map(|(p, _)| -p.bounds().min.y).fold(0.0, f32::max).max(filters.as_ref().map_or(0.0, |f| f.0.depth()));
    let depth_for = |behind: f32| front_of_devices + behind + cab.sheet - 1.5 * MM - cab.door_depth;
    let depths = [150.0, 200.0, 210.0, 250.0, 300.0].map(|d| d * MM);
    let (depth, ops, filters) = match depths.iter().find(|&&d| d >= depth_for(behind)) {
        Some(&d) => (d, ops, filters),
        None => (depths.iter().copied().find(|&d| d >= depth_for(0.0)).unwrap_or(300.0 * MM), Vec::new(), None),
    };
    cab.depth = depth;

    let (gland_c, gland_size) = cab.gland_cutout();
    let glands: Vec<CableGland> = (0..rng.count(&(2..6))).map(|_| CableGland::metric(*rng.choose(&[16, 20, 20, 25]), rng)).collect();
    let gland_pitch = glands.iter().map(|g| g.size.af * MM * 1.25 + 4.0 * MM).fold(0.0, f32::max);
    let n_glands = glands.len().min(((gland_size.x - 20.0 * MM) / gland_pitch).floor() as usize).max(1);
    let gland_xs: Vec<f32> = (0..n_glands).map(|k| (k as f32 - 0.5 * (n_glands - 1) as f32) * gland_pitch).collect();
    let screw_spots: Vec<Vec2> = cab.gland_plate_screws().iter().map(|p| Vec2::new(gland_c.x + p.x, gland_c.z + p.y)).collect();

    let body = b.a.part(cab.body(&screw_spots, rng));
    let body_m = b.place(body, Affine3A::IDENTITY, &[]);

    let mut plate = CabinetPlate::new(plate_size.x, plate_size.y, rng);
    plate.thickness = cab.plate_thickness();
    plate.fixing_inset = cab.plate_inset();
    let plate_at = Affine3A::from_mat3_translation(Mat3::from_cols(Vec3::X, Vec3::Z, Vec3::NEG_Y), Vec3::new(0.0, 0.0, zp));
    let mut holes: Vec<Vec3> = Vec::new();

    let mut duct_specs: Vec<(WiringDuct, Vec3, bool)> = Vec::new();
    let mut y = py - 6.0 * MM - 0.5 * dw;
    let duct = |len: f32, rng: &mut Rng| {
        let mut d = WiringDuct::new(dw, dh, len, rng);
        d.covered = false;
        d.slots = ((len / d.pitch).floor() as u32).max(1);
        d
    };
    let rivets = rng.chance(0.4);
    let fixings = |d: &WiringDuct| -> Vec<Vec3> {
        let all = d.mounting_slots();
        let n = all.len();
        let every = (5usize).min(n.max(1));
        (0..n).filter(|&i| i == 0 || i == n - 1 || i % every == 0).map(|i| all[i]).collect()
    };
    duct_specs.push((duct(hx1 - hx0 - 1.0 * MM, rng), Vec3::new(0.5 * (hx0 + hx1), y, zp), false));
    let mut rail_rows: Vec<RailRow> = Vec::new();
    for row in &rows {
        let center = y - 0.5 * dw - gap - row.half_h;
        rail_rows.push(RailRow::new(rail_len, rail_x0, center, zp, rng));
        y = center - row.half_h - gap - 0.5 * dw;
        duct_specs.push((duct(hx1 - hx0 - 1.0 * MM, rng), Vec3::new(0.5 * (hx0 + hx1), y, zp), false));
    }
    if sides {
        let top = py - 6.0 * MM;
        let bottom = (y - 0.5 * dw).max(-py + 6.0 * MM);
        for s in [-1.0, 1.0] {
            let spec = duct(top - bottom, rng);
            duct_specs.push((spec, Vec3::new(s * side_x, 0.5 * (top + bottom), zp), true));
        }
    }
    for (spec, center, vertical) in &duct_specs {
        let d = Duct { spec: *spec, center: *center, vertical: *vertical, member: 0, wires: Vec::new() };
        for s in fixings(spec) {
            holes.push(d.frame().transform_point3(s));
        }
    }
    let duct_holes = holes.len();
    for r in &rail_rows {
        holes.extend(r.screws());
    }
    let rivet = PushRivet::for_hole(5.0, rng);
    plate.holes = holes
        .iter()
        .enumerate()
        .map(|(i, p)| {
            let at = Vec2::new(p.x, -p.y);
            if rivets && i < duct_holes {
                CabinetPlateHole { at, diameter: rivet.hole_diameter() }
            } else {
                CabinetPlateHole::tapped(at, 4.0)
            }
        })
        .collect();
    let plate_part = b.a.part(plate.build(rng));
    let plate_m = b.place(plate_part, plate_at, &[body_m]);
    let m6 = Metric::of(6.0);
    let washer = b.kit.washer(&mut b.a, rng, m6);
    let nut = b.kit.nut(&mut b.a, rng, m6);
    let washer_t = Fasteners::washer_thickness(m6);
    for f in plate.fixings() {
        let at = plate_at.transform_point3(f);
        let wm = b.place_covered(washer, along(at, Vec3::Z), &[plate_m]);
        b.place_covered(nut, along(at + Vec3::Z * washer_t, Vec3::Z), &[wm]);
    }

    let duct_fixing = if rivets {
        b.part_rigid(rivet.build(rng))
    } else {
        b.kit.machine_screw(&mut b.a, rng, MachineForm::CrossPan, Metric::of(4.0), 10.0)
    };
    let mut ducts: Vec<Duct> = Vec::new();
    for (spec, center, vertical) in duct_specs {
        let mut d = Duct { spec, center, vertical, member: 0, wires: Vec::new() };
        let part = b.a.part(spec.build_light(rng));
        d.member = b.place(part, d.frame(), &[plate_m]);
        b.a.collide_box(d.member);
        for s in fixings(&spec) {
            let p = d.frame().transform_point3(s + Vec3::Y * spec.wall);
            b.place_covered(duct_fixing, along(p, Vec3::Z), &[d.member]);
        }
        ducts.push(d);
    }

    let mut row_ports: Vec<(Vec<WirePort>, Vec<WirePort>)> = Vec::new();
    let mut tail_ports: Vec<WirePort> = Vec::new();
    let mut described = Vec::new();
    for (k, row) in rows.iter().enumerate() {
        let rail = &mut rail_rows[k];
        rail.place(&mut b, rng, &[plate_m]);
        let after = rail.members.clone();
        let (mut top, mut bottom) = (Vec::new(), Vec::new());
        if row.kind == RowKind::Terminals {
            let (feed, n, pe) = row.blocks;
            let mut fuses = if rng.chance(0.4) { rng.count(&(2..5)) as usize } else { 0 };
            let section = *rng.choose(&[1.5, 2.5, 2.5, 4.0]);
            let w = TERMINAL_SIZES.iter().find(|t| t.0 >= section - 1e-3).map_or(12.2, |t| t.1) * MM;
            let mut feed = feed;
            while (feed + n + pe) as f32 * w + fuses as f32 * 10.2 * MM + 30.0 * MM > rail_len - 20.0 * MM && (fuses > 0 || feed > 5) {
                if fuses > 0 { fuses = 0 } else { feed -= 5 }
            }
            let plan = super::StripPlan { blocks: feed + n + pe, neutral: n, earth: pe, fuses, section };
            let strip = terminal_strip(&mut b, rail, rail_x0 + rng.range(&(0.0..20.0)) * MM, &plan, &after, rng);
            described.push(format!("{} terminals", plan.blocks + plan.fuses));
            top = strip.top;
            bottom = strip.bottom;
        } else {
            let (ry, rtop) = (rail.y, rail.top());
            let port = |model: &Model, x: f32, px: f32, s: f32, member: usize| WirePort {
                tip: Vec3::new(x + 0.5 * model.width + px, ry + s * (model.half_h - 8.0 * MM), rtop + model.port_z),
                dir: Vec3::Y * s,
                member,
            };
            let mut x = rail_x0 + rng.range(&(0.0..15.0)) * MM;
            let mut group_start: Option<(usize, f32, usize)> = None;
            let mut placed = Vec::new();
            for (i, &(m, item_gap)) in row.items.iter().enumerate() {
                let model = cat.models[m].clone();
                x += item_gap;
                let at = rail.device_at(x + 0.5 * model.width);
                let member = b.place(model.part, at, &after);
                if !b.a.parts[model.part].articulation.is_rigid() {
                    b.a.collide_box(member);
                    group_start = None;
                    top.extend(model.ports.iter().map(|&px| port(&model, x, px, 1.0, member)));
                    bottom.extend(model.ports.iter().map(|&px| port(&model, x, px, -1.0, member)));
                    placed.push((member, x));
                    x += model.width;
                    continue;
                }
                match group_start {
                    Some((gm, _, _)) if gm == m && item_gap == 0.0 => b.a.uncollided(member),
                    _ => group_start = Some((m, x, member)),
                }
                let (gm, gx, first) = group_start.unwrap();
                let run_end = row.items[i + 1..].iter().take_while(|&&(n, g)| n == gm && g == 0.0).count();
                if first == member {
                    let w = model.width * (1 + run_end) as f32;
                    let half = model.half_h;
                    b.collide(
                        member,
                        vec![hull::cuboid(
                            Vec3::new(gx, rail.y - half, rail.top()),
                            Vec3::new(gx + w, rail.y + half, rail.top() + model.depth),
                        )],
                    );
                }
                top.extend(model.ports.iter().map(|&px| port(&model, x, px, 1.0, member)));
                bottom.extend(model.ports.iter().map(|&px| port(&model, x, px, -1.0, member)));
                placed.push((member, x));
                x += model.width;
            }
            if let Some((from, to)) = row.comb {
                let n = (to - from) as u32;
                let mut comb = CombBusbar::new(n.min(3), n, rng);
                comb.pitch = cat.breaker_module;
                let model = &cat.models[row.items[from].0];
                let x0 = placed[from].1;
                let at = Affine3A::from_translation(Vec3::new(
                    x0 + 0.5 * comb.width(),
                    rail.y + model.half_h - 8.0 * MM,
                    rail.top() + model.port_z + 4.0 * MM,
                ));
                let part = b.a.part(comb.build(rng));
                let deps: Vec<usize> = placed[from..to].iter().map(|p| p.0).collect();
                b.place_covered(part, at, &deps);
            }
            described.push(match row.kind {
                RowKind::Protection => format!("{} breakers", row.items.len()),
                _ => format!("{} control devices", row.items.len()),
            });
            if row.tail > 0 {
                let plan = super::StripPlan { blocks: row.tail, neutral: 1, earth: 1, fuses: 0, section: 2.5 };
                let strip = terminal_strip(&mut b, rail, x + 12.0 * MM, &plan, &after, rng);
                tail_ports = strip.bottom;
                described.push(format!("{} terminals", row.tail));
            }
        }
        row_ports.push((top, bottom));
    }

    let lay = Lay::sample(Vec3::NEG_Y, rng).with_inside(rrender_model::Aabb {
        min: Vec3::new(-0.5 * width + cab.sheet, -0.5 * height + cab.sheet, zp),
        max: Vec3::new(0.5 * width - cab.sheet, 0.5 * height - cab.sheet, cab.depth),
    });
    let colors = [WIRE_COLORS[0].1, WIRE_COLORS[1].1, WIRE_COLORS[2].1];
    let color = |main: Vec3, rng: &mut Rng| if lay.outlier(0.1, rng) { rng.choose(&WIRE_COLORS).1 } else { main };
    let mut wiring = Wiring { ferrules: Vec::new(), lay };
    let mut wires = 0;
    for k in 0..rows.len().saturating_sub(1) {
        let (from, to) = (&row_ports[k].1, &row_ports[k + 1].0);
        let n = from.len().min(to.len()).min(rng.count(&(2..9)) as usize);
        let pick = |ports: &Vec<WirePort>, n: usize| -> Vec<WirePort> {
            (0..n).map(|i| ports[(i as f32 * ports.len() as f32 / n as f32 + 0.5 * ports.len() as f32 / n as f32) as usize]).collect()
        };
        let (a, z) = (pick(from, n), pick(to, n));
        let (section, main) = if rows[k].kind == RowKind::Protection {
            (*rng.choose(&[1.5, 2.5]), colors[0])
        } else {
            (*rng.choose(&[0.75, 1.0]), colors[1 + rng.below(2)])
        };
        let d = k + 1;
        for (p, q) in a.iter().zip(&z) {
            let cable = Cable::wire(section, color(main, rng));
            let r = 0.5 * cable.diameter;
            let mut via = ducts[d].through(p, r, rng).to_vec();
            let mut back = ducts[d].through(q, r, rng).to_vec();
            back.reverse();
            via.extend(back.into_iter().map(|v| Via { taut: false, ..v }));
            wiring.wire(&mut b, (p, q), &via, &[d], &mut ducts, section, &cable, rng);
            wires += 1;
        }
    }
    if !tail_ports.is_empty() {
        let devices: Vec<WirePort> = row_ports[0].1.iter().filter(|p| !tail_ports.iter().any(|t| t.member == p.member)).copied().collect();
        let n = devices.len().min(tail_ports.len()).min(rng.count(&(2..7)) as usize);
        for i in 0..n {
            let (p, q) = (&devices[i * devices.len() / n], &tail_ports[i]);
            let cable = Cable::wire(1.5, color(colors[0], rng));
            let r = 0.5 * cable.diameter;
            let mut via = ducts[1].through(p, r, rng).to_vec();
            let mut back = ducts[1].through(q, r, rng).to_vec();
            back.reverse();
            via.extend(back.into_iter().map(|v| Via { taut: false, ..v }));
            wiring.wire(&mut b, (p, q), &via, &[1], &mut ducts, 1.5, &cable, rng);
            wires += 1;
        }
    }
    if sides && rows.len() >= 2 && rows[rows.len() - 1].kind == RowKind::Terminals {
        let last = rows.len() - 1;
        let (terms, firsts) = (&row_ports[last].0, &row_ports[0].0);
        let n = terms.len().min(firsts.len()).min(rng.count(&(2..5)) as usize);
        let side = ducts.len() - 2;
        for i in 0..n {
            let (p, q) = (&terms[i], &firsts[i]);
            let cable = Cable::wire(2.5, color(crate::cabling::kinds::CORE_COLORS[i % 4], rng));
            let r = 0.5 * cable.diameter;
            let (lo, top) = (last, 0);
            let mut via = ducts[lo].through(p, r, rng).to_vec();
            let x_side = ducts[side].center.x + ducts[side].across(r, rng);
            let zs = ducts[side].slot_z(r, rng);
            via.push(
                Via::at(Vec3::new(x_side, ducts[lo].center.y, zs))
                    .room(Vec3::new(ducts[side].room(r), 0.3 * ducts[lo].room(r), 3.0 * MM))
                    .taut(),
            );
            via.push(
                Via::at(Vec3::new(x_side, ducts[top].center.y, zs))
                    .room(Vec3::new(ducts[side].room(r), 0.3 * ducts[top].room(r), 3.0 * MM))
                    .taut(),
            );
            let mut back = ducts[top].through(q, r, rng).to_vec();
            back.reverse();
            via.extend(back.into_iter().map(|v| Via { taut: false, ..v }));
            wiring.wire(&mut b, (p, q), &via, &[lo, top, side], &mut ducts, 2.5, &cable, rng);
            wires += 1;
        }
    }
    for d in &ducts {
        let cover = b.a.part(d.spec.build_cover(rng));
        let mut deps = vec![d.member];
        deps.extend(&d.wires);
        b.place_covered(cover, d.frame(), &deps);
    }

    let plate_holes: Vec<(Vec2, f32)> = gland_xs.iter().zip(&glands).map(|(&x, g)| (Vec2::new(x, 0.0), g.size.d * MM + 0.5 * MM)).collect();
    let gp = b.a.part(cab.gland_plate(&plate_holes, rng));
    let gp_at = cab.gland_plate_at();
    let gp_m = b.place(gp, gp_at, &[body_m]);
    let gp_screw = b.kit.machine_screw(&mut b.a, rng, MachineForm::CrossPan, Metric::of(4.0), 8.0);
    for p in cab.gland_plate_screws() {
        b.place_covered(gp_screw, along(gp_at.transform_point3(Vec3::new(p.x, 0.0, p.y)), Vec3::NEG_Y), &[gp_m]);
    }
    let bottom_duct = rows.len();
    for (k, &x) in gland_xs.iter().enumerate() {
        let g = CableGland { lock_nut: true, ..glands[k] };
        let part = b.a.part_keyed(format!("gland M{}", g.size.d), || {
            let mut p = g.build(rng);
            p.make_rigid();
            p
        });
        let at = gp_at * along(Vec3::new(x, 0.0, 0.0), Vec3::NEG_Y);
        let gm = b.place_covered(part, at, &[gp_m]);
        if rng.chance(0.8) {
            gland_cable(&mut b, &g, at, gm, &ducts[bottom_duct], &lay, rng);
        }
    }

    let (hinge_at, axis) = cab.hinge();
    let door_link = b.a.joint("door", Joint::revolute("door", 0, 0, axis, hinge_at, cab.door_opening()));
    let lock = QuarterTurnLock::sample(rng);
    let s = if cab.hinge_left { 1.0 } else { -1.0 };
    let lock_at = Vec2::new(s * (0.5 * width - 25.0 * MM), 0.0);
    let mut cuts = vec![circle_at(lock_at, 0.5 * lock.cutout().0, 40)];
    let zf = cab.front();
    let on_door = |at: Vec2| Affine3A::from_mat3_translation(Mat3::from_cols(Vec3::X, Vec3::Z, Vec3::NEG_Y), Vec3::new(at.x, at.y, zf));
    let mut door_items: Vec<(usize, Affine3A, bool)> = Vec::new();
    if let Some((fan, outlet)) = &filters {
        let o = 0.5 * fan.outer() + cab.flange + 12.0 * MM;
        for (f, y) in [(fan, -0.5 * height + o), (outlet, 0.5 * height - o)] {
            let h = Vec2::new(0.0, y);
            cuts.push(rect(h - Vec2::splat(0.5 * f.cutout()), h + Vec2::splat(0.5 * f.cutout())));
            let part = b.a.part(f.build(rng));
            door_items.push((part, on_door(Vec2::new(0.0, y)), false));
        }
    }
    let ops_y = match &filters {
        Some((fan, _)) => 0.5 * height - (fan.outer() + cab.flange + 12.0 * MM) - 45.0 * MM,
        None => 0.28 * height,
    };
    let ops_span: f32 = ops.iter().map(|(_, p)| p).sum();
    let room = width - 2.0 * (cab.flange + 40.0 * MM);
    let mut x = -0.5 * ops_span.min(room);
    for (part, pitch) in ops {
        if x + pitch > 0.5 * room {
            break;
        }
        let at = Vec2::new(x + 0.5 * pitch, ops_y);
        cuts.push(circle_at(at, 0.5 * crate::families::electrical::PANEL_HOLE, 40));
        let p = b.a.part(part);
        door_items.push((p, on_door(at), true));
        x += pitch;
    }
    let door = b.a.part(cab.door(&cuts, rng));
    let door_m = b.place_on(door_link, door, Affine3A::IDENTITY, &[body_m]);
    let lock_frame = if s > 0.0 { Mat3::from_cols(Vec3::X, Vec3::Z, Vec3::NEG_Y) } else { Mat3::from_cols(Vec3::NEG_X, Vec3::Z, Vec3::Y) };
    let lock_part = b.a.part(lock.build(rng));
    let lm = b.place_on(door_link, lock_part, Affine3A::from_mat3_translation(lock_frame, Vec3::new(lock_at.x, lock_at.y, zf)), &[door_m]);
    b.a.collide_box(lm);
    let n_ops = door_items.iter().filter(|i| i.2).count();
    for (part, at, op) in door_items {
        let m = b.place_on(door_link, part, at, &[door_m]);
        if op {
            b.a.collide_box(m);
        }
    }

    let tower = (rng.chance(0.3) && depth >= 150.0 * MM).then(|| {
        let mut s = StackLight::tower(1 + rng.below(4), rng);
        s.mount = StackMount::Foot;
        s.diameter = s.diameter.min(depth - 70.0 * MM).max(40.0 * MM);
        s
    });
    if let Some(s) = &tower {
        let side = if cab.hinge_left { 1.0 } else { -1.0 };
        let at = Vec3::new(side * (0.5 * width - 0.5 * s.diameter - 30.0 * MM), 0.5 * height, 0.5 * depth);
        let part = b.a.part(s.build(rng));
        let tm = b.place(part, Affine3A::from_translation(at), &[body_m]);
        let screw = b.kit.with_coating(Coating::Stainless).machine_screw(&mut b.a, rng, MachineForm::CrossPan, Metric::of(4.0), 10.0);
        let (holes, _) = s.holes();
        for h in holes {
            b.place_covered(screw, along(at + h + Vec3::Y * 3.0 * MM, Vec3::Y), &[tm]);
        }
    }

    let mut a = b.a;
    a.name = format!(
        "Control cabinet {:.0}×{:.0}×{:.0} mm, {}, {} rows ({}), {wires} wires, {} operators{}",
        width / MM,
        height / MM,
        depth / MM,
        cab.color_name,
        rows.len(),
        described.join(", "),
        n_ops,
        if filters.is_some() { ", filter fan" } else { "" }
    ) + if tower.is_some() { ", signal tower" } else { "" };
    a
}

fn gland_cable(b: &mut Builder, g: &CableGland, at: Affine3A, gm: usize, duct: &Duct, lay: &Lay, rng: &mut Rng) {
    let cores = rng.count(&(3..6));
    let section = *rng.choose(&[0.75, 1.0, 1.5, 1.5, 2.5]);
    let mut cable = Cable::multicore(cores, section, rng);
    cable.diameter = cable.diameter.clamp(g.size.cable_min * MM, g.size.cable_max * MM);
    let [outer, inner] = g.cable_exits(cable.diameter).map(|e| e.placed(at));
    let r = 0.5 * cable.diameter;
    let outside = Lay { floor: None, inside: None, ..*lay };
    let wall = outer.point() + Vec3::new(rng.range(&(-0.04..0.04)), -rng.range(&(0.08..0.25)), 0.0);
    let wall = Vec3::new(wall.x, wall.y, r + rng.range(&(0.0..0.015)));
    let hanging = layout::route(outer.end(0.1 * g.size.height * MM), &[], crate::cabling::End::new(wall, Vec3::Y), &cable, &outside, rng);
    let strip = rng.range(&(30.0..90.0)) * MM;
    let top = inner.point() + inner.dir() * strip;
    let jacket = [inner.point() - inner.dir() * 2.0 * MM, top];
    b.a.dress(Dressing::new(cable.laid(&hanging, Vec3::Z, rng), &[gm]).external(outer, cable.clone()));
    let mut part = cable.laid(&jacket, Vec3::Z, rng);
    if rng.chance(lay.tidiness) {
        dress::sleeve(&mut part, &jacket, strip - 12.0 * MM, 14.0 * MM, r, Vec3::splat(0.03), false, rng);
    }
    b.a.dress(Dressing::new(part, &[gm]));
    let mut wires = crate::Part::new("dressing", format!("{cores} cores"));
    let colors: Vec<Vec3> = crate::cabling::kinds::CORE_COLORS.iter().copied().cycle().take(cores as usize - 1).collect();
    let along_x = if rng.chance(0.5) { 1.0 } else { -1.0 };
    for c in 0..cores {
        let core = if c + 1 == cores { Cable::earth(section) } else { Cable::wire(section, colors[c as usize]) };
        let rc = 0.5 * core.diameter;
        let offset = glam::Vec2::from_angle(std::f32::consts::TAU * c as f32 / cores as f32) * (r - rc).max(0.0) * 0.6;
        let start = top - inner.dir() * 3.0 * MM + Vec3::new(offset.x, 0.0, offset.y);
        let port = WirePort { tip: start, dir: inner.dir(), member: gm };
        let via = duct.through(&port, rc, rng);
        let end_at = via[1].at + Vec3::X * along_x * rng.range(&(0.03..0.12));
        let path = layout::route(
            crate::cabling::End::new(start, inner.dir()),
            &via,
            crate::cabling::End::new(end_at, Vec3::X * -along_x),
            &core,
            lay,
            rng,
        );
        let path: Vec<Vec3> = path.iter().map(|p| b.frame.transform_point3(super::keep_in(*p, &duct.inside(), rc))).collect();
        core.add(&mut wires, &path, Vec3::Z, rng);
    }
    b.a.dress(Dressing::new(wires, &[gm, duct.member]));
}

fn operator(sheet: f32, rng: &mut Rng) -> (crate::Part, f32) {
    match rng.below(10) {
        0..=4 => {
            let mut s = Pushbutton::sample(rng);
            s.mount.panel = sheet;
            if rng.chance(0.4) {
                s.style = ButtonStyle::IndicatorLamp;
                s.blocks = 0;
            }
            (s.build(rng), 35.0 * MM)
        }
        5..=7 => {
            let mut s = SelectorSwitch::sample(rng);
            s.mount.panel = sheet;
            s.color = Signal::Black;
            (s.build(rng), 40.0 * MM)
        }
        _ => {
            let mut s = EmergencyStop::sample(rng);
            s.mount.panel = sheet;
            let pitch = s.plate + 10.0 * MM;
            (s.build(rng), pitch)
        }
    }
}
