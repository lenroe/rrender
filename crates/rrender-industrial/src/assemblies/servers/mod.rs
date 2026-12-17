mod parts;

use std::f32::consts::{FRAC_PI_2, PI};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;

use super::fasteners::{self, Fasteners};
use crate::Part;
use crate::assembly::{Assembly, AssemblyKind, Dressing};
use crate::cabling::{Cable, CableExit, End, Lay, Via, layout};
use crate::detail::Detail;
use crate::families::datacenter::{
    Bay, ChassisTub, CoolerStyle, CpuCooler, CpuPackage, CpuSocket, Dimm, DimmSlot, DiskDrive, DriveCarrier, DriveForm, EarStyle,
    FanModule, FrontBezel, M2Ssd, Media, PcieCard, PcieRiser, PcieSlot, RackEar, RailMember, RearCut, SOCKETS, ServerPsu, SlideRail,
    TopCover, Touch, U,
};
use crate::families::electrical::AxialFan;
use crate::families::electronics::{BgaIc, BoardHeatsink, Inductor, InductorStyle, OnBoard, Rj45Jack, UsbConnector, UsbStyle};
use crate::families::networking::Coupler;
use crate::families::pins::{Standoff, StandoffStyle};
use crate::families::screws::{Coating, MachineForm};
use crate::metric::{MM, Metric};

pub const KINDS: &[AssemblyKind] = &[
    AssemblyKind {
        name: "rack_server",
        description: "Rack server 1U/2U/4U: tub, board, CPUs and coolers, DIMMs, risers and cards, fans, backplane, drives in carriers, PSUs, cover, ears, bezel, slide rails",
        generate: catalog_server,
    },
    AssemblyKind {
        name: "storage_shelf",
        description: "Storage shelf (JBOD) 2U/4U: 12–24 drives in carriers on a backplane, I/O modules, fan modules, PSUs, cover, ears",
        generate: catalog_shelf,
    },
    AssemblyKind {
        name: "drive_in_carrier",
        description: "Hot-swap drive in its carrier: 3.5\" or 2.5\" drive, tool-less pins or screws from below, the carrier's lever",
        generate: catalog_drive,
    },
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ServerRole {
    Compute,
    Storage,
}

#[derive(Clone, Debug)]
pub struct RiserSpec {
    pub riser: PcieRiser,
    pub cards: Vec<Option<PcieCard>>,
}

#[derive(Clone, Debug)]
pub struct ServerSpec {
    pub role: ServerRole,
    pub tub: ChassisTub,
    pub carrier: Option<DriveCarrier>,
    pub drive: DiskDrive,
    pub screwed_drives: bool,
    pub sockets: u32,
    pub socket: usize,
    pub cooler: CoolerStyle,
    pub bank: u32,
    pub dimm: Dimm,
    pub psu: ServerPsu,
    pub psus: u32,
    pub fan: u32,
    pub risers: Vec<RiserSpec>,
    pub ears: (RackEar, RackEar),
    pub bezel: Option<FrontBezel>,
    pub cover: TopCover,
    pub rails: bool,
    pub post_flange: f32,
    pub rail_span: Option<f32>,
    pub bay_slides: bool,
}

impl ServerSpec {
    pub fn sample(rng: &mut Rng) -> Self {
        let units = *rng.choose(&[1, 1, 1, 2, 2, 2, 4]);
        Self::compute(units, rng)
    }

    pub fn compute(units: u32, rng: &mut Rng) -> Self {
        let mut tub = ChassisTub::new(units, rng);
        if tub.bay == Bay::Vented && rng.chance(0.5) {
            tub = ChassisTub::new(units, rng);
        }
        let mut s = Self::with_tub(ServerRole::Compute, tub, rng);
        let socket = rng.below(SOCKETS.len());
        s.socket = socket;
        s.sockets = if rng.chance(0.75) { 2 } else { 1 };
        s.cooler = match units {
            1 => CoolerStyle::Passive1U,
            _ if rng.chance(0.2) => CoolerStyle::ColdPlate,
            _ => CoolerStyle::Passive2U,
        };
        s.bank = if s.sockets == 2 { *rng.choose(&[4, 6, 6]) } else { *rng.choose(&[4, 6, 8]) };
        let (count, slots, full) = match units {
            1 => (1 + rng.below(2), 1, false),
            _ => (1 + rng.below(2), 2 + rng.below(2) as u32, true),
        };
        for k in 0..count {
            let full = full && k == 0;
            let mut riser = PcieRiser::sample(rng);
            riser.slots = if full { slots } else { slots.min(2) };
            riser.full_height = full;
            riser.finish = s.tub.finish;
            let cards = (0..riser.slots)
                .map(|_| {
                    rng.chance(0.7).then(|| {
                        let mut card = if rng.chance(0.6) { PcieCard::nic(rng) } else { PcieCard::hba(rng) };
                        card.low_profile = !full;
                        card.length = card.length.min(riser.depth - 15.0 * MM);
                        card
                    })
                })
                .collect();
            s.risers.push(RiserSpec { riser, cards });
        }
        s
    }

    pub fn storage(units: u32, rng: &mut Rng) -> Self {
        let mut tub = ChassisTub::new(units, rng);
        let form = if rng.chance(0.6) { DriveForm::Lff } else { DriveForm::Sff };
        tub.bay = Bay::Drives(form);
        (tub.columns, tub.rows) = match (form, units) {
            (DriveForm::Lff, 2) => (4, 3),
            (DriveForm::Lff, _) => (4, 6),
            (DriveForm::Sff, 2) => (24, 1),
            (DriveForm::Sff, _) => (24, 2),
        };
        let mut s = Self::with_tub(ServerRole::Storage, tub, rng);
        s.sockets = 0;
        s.drive = if form == DriveForm::Lff { DiskDrive::lff(rng) } else { DiskDrive::sff(Media::Hdd, rng) };
        s.carrier = Some(DriveCarrier::new(form, rng));
        s
    }

    fn with_tub(role: ServerRole, mut tub: ChassisTub, rng: &mut Rng) -> Self {
        let units = tub.units;
        tub.depth = tub.depth.max(tub.cage_depth() + 500.0 * MM);
        let carrier = tub.carrier(rng);
        let drive = match tub.bay {
            Bay::Drives(DriveForm::Lff) => DiskDrive::lff(rng),
            _ => DiskDrive::sff(*rng.choose(&[Media::Hdd, Media::Ssd, Media::Ssd, Media::Nvme]), rng),
        };
        let psu = if rng.chance(0.65) { ServerPsu::crps(rng) } else { ServerPsu::slim(rng) };
        let left_style = if rng.chance(0.6) { EarStyle::ControlPanel } else { EarStyle::Handle };
        let mut left = RackEar::new(units, true, tub.width, rng);
        left.style = left_style;
        let mut right = RackEar::new(units, false, tub.width, rng);
        right.finish = left.finish;
        if right.style == EarStyle::ControlPanel {
            right.style = EarStyle::Handle;
        }
        let cover = TopCover::for_tub(&tub, rng);
        let bezel = rng.chance(0.35).then(|| FrontBezel::new(units, rng));
        Self {
            role,
            carrier,
            drive,
            screwed_drives: rng.chance(0.4),
            sockets: 0,
            socket: 0,
            cooler: CoolerStyle::Passive1U,
            bank: 4,
            dimm: Dimm::sample(rng),
            psu,
            psus: if rng.chance(0.85) { 2 } else { 1 },
            fan: if units == 1 {
                40
            } else if units >= 4 && rng.chance(0.5) {
                80
            } else {
                60
            },
            risers: Vec::new(),
            ears: (left, right),
            bezel,
            cover,
            rails: rng.chance(0.3),
            post_flange: *rng.choose(&[1.5, 2.0, 2.0, 2.5]) * MM,
            rail_span: None,
            bay_slides: false,
            tub,
        }
    }

    pub fn units(&self) -> u32 {
        self.tub.units
    }

    pub fn ear_holes(&self) -> Vec<Vec3> {
        self.ears.1.screws().iter().flat_map(|s| [Vec3::new(s.x, s.y, 0.0), Vec3::new(-s.x, s.y, 0.0)]).collect()
    }

    pub fn rail_length(&self) -> f32 {
        self.tub.depth - 60.0 * MM
    }

    pub fn depth(&self) -> f32 {
        self.tub.depth + RackEar::flange_z()
    }

    pub fn slide_rails(&self, rng: &mut Rng) -> (SlideRail, SlideRail) {
        let mut right = SlideRail::new(self.rail_length(), self.tub.width, rng);
        right.left = false;
        let shift = -RackEar::flange_z() + self.post_flange;
        right.studs = self.tub.rail_studs().iter().filter(|s| s.x > 0.0).map(|s| s.z + shift).collect();
        right.height = 38.0 * MM;
        if let Some(span) = self.rail_span {
            right.span = span;
        }
        let left = SlideRail { left: true, ..right.clone() };
        (right, left)
    }
}

fn nic_jack() -> Rj45Jack {
    Rj45Jack { shielded: true, tab_down: true, leds: Some((Vec3::new(0.1, 0.9, 0.2), Vec3::new(1.0, 0.75, 0.1))), magnetics: true }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum RearPlug {
    Power(Coupler),
    Network,
}

pub fn rear_ports(a: &Assembly, members: &[usize], spec: &ServerSpec) -> Vec<(RearPlug, Affine3A, usize)> {
    let coupler = if spec.psu.c20 { Coupler::C19 } else { Coupler::C13 };
    members
        .iter()
        .filter_map(|&m| {
            let at = a.members[m].at;
            match a.parts[a.members[m].part].kind {
                "server_psu" => Some((RearPlug::Power(coupler), at * spec.psu.inlet(), m)),
                "rj45_jack" => Some((RearPlug::Network, at * nic_jack().plug_port(), m)),
                _ => None,
            }
        })
        .collect()
}

fn rack() -> Affine3A {
    Affine3A::from_translation(Vec3::Z * -RackEar::flange_z())
}

fn mostly_closed(mut part: Part) -> Part {
    for j in &mut part.articulation.joints {
        j.rest = 0.85;
    }
    part
}

struct Build {
    a: Assembly,
    link: usize,
    kit: Fasteners,
}

impl Build {
    fn part(&mut self, part: Part) -> usize {
        self.a.part(part)
    }

    fn place(&mut self, k: usize, at: Affine3A, after: &[usize]) -> usize {
        self.a.place_on(self.link, k, rack() * at, after)
    }

    fn inside(&mut self, k: usize, at: Affine3A, after: &[usize]) -> usize {
        let m = self.place(k, at, after);
        self.a.uncollided(m);
        m
    }

    fn boxed(&mut self, k: usize, at: Affine3A, after: &[usize]) -> usize {
        let m = self.place(k, at, after);
        self.a.collide_box(m);
        m
    }

    fn fastener(&mut self, k: usize, at: Affine3A, after: &[usize]) -> usize {
        fasteners::place(&mut self.a, self.link, k, rack() * at, after)
    }

    fn pan_screw(&mut self, d: f32, length: f32, rng: &mut Rng) -> usize {
        self.kit.machine_screw(&mut self.a, rng, MachineForm::CrossPan, Metric::of(d), length)
    }

    fn screws(&mut self, k: usize, seats: &[Vec3], into: Vec3, after: &[usize]) {
        for &s in seats {
            self.fastener(k, crate::mesh::screw_at(s, into), after);
        }
    }
}

pub fn rack_server(spec: &ServerSpec, rng: &mut Rng) -> Assembly {
    let mut tub = spec.tub.clone();
    let units = tub.units;
    let (hw, t) = (0.5 * tub.width, tub.sheet);
    let kind = if spec.role == ServerRole::Storage { "storage_shelf" } else { "rack_server" };
    let mut b = Build { a: Assembly::new(kind, String::new()), link: 0, kit: Fasteners::new(Coating::Zinc, Detail::Hidden) };

    let mut outer = Vec::new();
    let rails = spec.rails.then(|| spec.slide_rails(rng));
    if let Some((right, left)) = &rails {
        for (rail, x) in [(right, hw), (left, -hw)] {
            let k = b.part(rail.member(RailMember::Outer, rng));
            let m = b.a.place(k, Affine3A::from_translation(Vec3::new(x, 0.5 * U, -spec.post_flange)), &[]);
            b.a.collide_box(m);
            outer.push(m);
        }
        let travel = right.travel;
        b.link = b.a.joint("server", crate::Joint::prismatic("pull", 0, 0, Vec3::Z, 0.0..travel).spread(0.35).held());
        let pull = b.a.articulation.joints.len() - 1;
        let mid = b.a.joint("rails", crate::Joint::prismatic("rails", 0, 0, Vec3::Z, 0.0..0.5 * travel).mimic(pull, 0.5, 0.0));
        for (rail, x, &o) in [(right, hw, &outer[0]), (left, -hw, &outer[1])] {
            let k = b.part(rail.member(RailMember::Intermediate, rng));
            let m = b.a.place_on(mid, k, Affine3A::from_translation(Vec3::new(x, 0.5 * U, -spec.post_flange)), &[o]);
            b.a.collide_box(m);
        }
    }

    let cage = tub.cage_depth();
    let fan_zone = 92.0 * MM;
    let board_top = t + 5.6 * MM;
    let interior = tub.wall_height() - t;
    let z_board = -(cage + fan_zone);
    let z_cpu = z_board - 75.0 * MM;
    let crps = spec.psu.crps;
    let psu_size = spec.psu.size();
    let mut cuts: Vec<RearCut> = Vec::new();

    let psu_frames: Vec<Affine3A> = match spec.role {
        ServerRole::Compute => tub.psu_bays(spec.psus, crps),
        ServerRole::Storage => [1.0f32, -1.0]
            .iter()
            .take(spec.psus as usize)
            .map(|&s| {
                Affine3A::from_translation(Vec3::new(s * (hw - t - 1.5 * MM - 0.5 * psu_size.x), t + 0.5 * MM, -tub.depth))
                    * Affine3A::from_rotation_y(PI)
            })
            .collect(),
    };
    for at in &psu_frames {
        cuts.push(tub.psu_cut(at, &spec.psu));
    }
    let psu_left = psu_frames.iter().map(|f| f.translation.x - 0.5 * psu_size.x).fold(hw, f32::min) - 4.0 * MM;
    let iom = (spec.role == ServerRole::Storage).then(|| {
        let w = (2.0 * (hw - t - psu_size.x - 6.0 * MM)).min(220.0 * MM);
        let h = (0.5 * (interior - 3.0 * MM)).min(42.0 * MM);
        (Vec3::new(w, h - 1.0 * MM, 260.0 * MM), h)
    });
    if let Some((size, h)) = iom {
        for k in 0..2 {
            let y = t + 1.0 * MM + k as f32 * h;
            cuts.push(RearCut {
                min: Vec2::new(-0.5 * size.x - 0.5 * MM, y - 0.3 * MM),
                max: Vec2::new(0.5 * size.x + 0.5 * MM, y + size.y + 0.3 * MM),
            });
        }
    }

    let z_rear = -tub.depth + t + 1.0 * MM;
    let z_psu_front = -tub.depth + psu_size.z + 14.0 * MM;
    let io_x = -hw + t + 8.0 * MM;
    let mut riser_slots: Vec<(f32, &RiserSpec)> = Vec::new();
    if spec.role == ServerRole::Compute {
        let mut right_edge = psu_left - 4.0 * MM;
        for r in &spec.risers {
            let reach = if r.riser.full_height { 111.15 * MM } else { 68.9 * MM } + 12.0 * MM;
            let x = right_edge - 9.0 * MM;
            if x - reach < io_x + 95.0 * MM {
                break;
            }
            riser_slots.push((x, r));
            right_edge = x - reach - 6.0 * MM;
        }
        let x0 = io_x - 2.0 * MM;
        cuts.push(RearCut { min: Vec2::new(x0, board_top), max: Vec2::new(x0 + 88.0 * MM, board_top + 16.0 * MM) });
        for &(x, r) in &riser_slots {
            let reach = if r.riser.full_height { 111.15 * MM } else { 68.9 * MM } + 12.0 * MM;
            let top = board_top + 3.0 * MM + r.riser.slots().last().map_or(0.0, |s| s.translation.y) + 16.0 * MM;
            cuts.push(RearCut {
                min: Vec2::new(x - reach + 1.0 * MM, board_top + 8.0 * MM),
                max: Vec2::new(x + 6.0 * MM, top.min(tub.wall_height() - 1.0 * MM)),
            });
        }
    }
    tub.rear = cuts;
    let board_outline = vec![
        Vec2::new(-hw + t + 3.0 * MM, z_rear),
        Vec2::new(psu_left, z_rear),
        Vec2::new(psu_left, z_psu_front),
        Vec2::new(hw - t - 3.0 * MM, z_psu_front),
        Vec2::new(hw - t - 3.0 * MM, z_board),
        Vec2::new(-hw + t + 3.0 * MM, z_board),
    ];
    if spec.role == ServerRole::Compute {
        let (zf, zr) = (z_board - 6.0 * MM, z_rear + 6.0 * MM);
        let (xl, xr) = (-hw + t + 9.0 * MM, hw - t - 9.0 * MM);
        tub.board_holes = vec![
            Vec2::new(xl, zf),
            Vec2::new(0.0, zf),
            Vec2::new(xr, zf),
            Vec2::new(xl, z_cpu - 80.0 * MM),
            Vec2::new(xr, z_psu_front + 6.0 * MM),
            Vec2::new(xl, zr),
            Vec2::new(psu_left - 6.0 * MM, zr),
            Vec2::new(0.5 * (xl + psu_left), z_cpu - 80.0 * MM),
        ];
    } else {
        tub.board_holes.clear();
    }

    let tub_part = b.part(tub.build(rng));
    let tub_m = b.place(tub_part, Affine3A::IDENTITY, &outer);
    let mut name = format!("{}U {}", units, if spec.role == ServerRole::Storage { "storage shelf" } else { "rack server" });

    let mut under_cover = vec![tub_m];
    let mut board_m = None;

    if let Some((right, left)) = &rails {
        for (rail, x) in [(right, hw), (left, -hw)] {
            let k = b.part(rail.member(RailMember::Inner, rng));
            let at = Affine3A::from_translation(Vec3::new(x, 0.5 * U, -spec.post_flange + RackEar::flange_z()));
            let m = b.place(k, at, &[tub_m]);
            b.a.collide_box(m);
        }
    }

    if spec.role == ServerRole::Compute {
        let board_part = b.part(parts::main_board(&board_outline, &tub.board_holes, board_top, rng));
        let board = b.inside(board_part, Affine3A::IDENTITY, &[tub_m]);
        under_cover.push(board);
        board_m = Some(board);
        let screw = b.kit.machine_screw(&mut b.a, rng, MachineForm::CrossPan, Metric::of(3.0), 6.0);
        for h in tub.board_holes.clone() {
            b.fastener(screw, crate::mesh::screw_at(Vec3::new(h.x, board_top, h.y), Vec3::NEG_Y), &[board]);
        }
        let on_board = |x: f32, z: f32| Affine3A::from_translation(Vec3::new(x, board_top, z));
        let along_z = Affine3A::from_rotation_y(-FRAC_PI_2);

        let socket = CpuSocket { cover: false, ..CpuSocket::new(spec.socket, rng) };
        let mut cooler = CpuCooler::new(spec.cooler, spec.socket, rng);
        cooler.captive = false;
        let bank_w = spec.bank as f32 * DimmSlot::new(spec.dimm.generation, rng).pitch();
        let room = if spec.sockets == 2 { hw - t - 6.0 * MM } else { 2.0 * (hw - t - 6.0 * MM) };
        cooler.footprint.x = cooler.footprint.x.min(room - 2.0 * bank_w - 12.0 * MM).max(SOCKETS[spec.socket].screws.x * MM + 12.0 * MM);
        cooler.footprint.y = cooler.footprint.y.min(150.0 * MM - 20.0 * MM);
        let mut socket_part = socket.build(rng);
        socket_part.make_rigid();
        let socket_k = b.part(socket_part);
        let cpu = CpuPackage::for_socket(spec.socket, rng);
        let cpu_k = b.part(cpu.build(rng));
        let cooler_k = b.part(cooler.build(rng));
        let length = ((cooler.screw_head() + 3.0 * MM) / MM).round();
        let cooler_screw =
            b.kit.with_coating(Coating::BlackOxide).machine_screw(&mut b.a, rng, MachineForm::TorxPan, Metric::of(4.0), length);
        let mut slot = DimmSlot::new(spec.dimm.generation, rng);
        slot.two_latches = true;
        let mut slot_part = slot.build(rng);
        slot_part.make_rigid();
        let slot_k = b.part(slot_part);
        let dimm_k = b.part(spec.dimm.build(rng));
        let choke = Inductor::new(InductorStyle::Shielded, rng);
        let choke_k = b.part(choke.build(rng));
        let pitch = slot.pitch();
        let xs: Vec<f32> = if spec.sockets == 2 { vec![-0.5 * hw, 0.5 * hw] } else { vec![0.0] };
        let mut dimms = 0;
        let mut plates = Vec::new();
        for &x in &xs {
            let s = b.inside(socket_k, on_board(x, z_cpu), &[board]);
            let c = b.inside(cpu_k, on_board(x, z_cpu) * socket.seat(), &[s]);
            let k = b.inside(cooler_k, on_board(x, z_cpu) * socket.cooler(), &[c]);
            plates.push((k, on_board(x, z_cpu) * socket.cooler()));
            under_cover.push(k);
            let seats: Vec<Vec3> = cooler
                .screws()
                .iter()
                .map(|s| (on_board(x, z_cpu) * socket.cooler()).transform_point3(*s + Vec3::Y * cooler.screw_head()))
                .collect();
            b.screws(cooler_screw, &seats, Vec3::NEG_Y, &[k]);
            for i in 0..6 {
                let cx = x + (i as f32 - 2.5) * (choke.size.x + 1.5 * MM);
                b.inside(choke_k, on_board(cx, z_cpu + 0.5 * cooler.footprint.y + 0.5 * choke.size.z + 2.0 * MM), &[board]);
            }
            for side in [-1.0f32, 1.0] {
                for i in 0..spec.bank {
                    let sx = x + side * (0.5 * cooler.footprint.x + 4.0 * MM + (i as f32 + 0.5) * pitch);
                    let sm = b.inside(slot_k, on_board(sx, z_cpu) * along_z, &[board]);
                    let d = b.inside(dimm_k, on_board(sx, z_cpu) * along_z * slot.seat(), &[sm]);
                    under_cover.push(d);
                    dimms += 1;
                }
            }
        }
        if !cooler.cable_exits().is_empty() {
            let room = rrender_model::Aabb {
                min: Vec3::new(-hw + t, board_top + 1.6 * MM, -tub.depth + t),
                max: Vec3::new(hw - t, tub.wall_height() - 2.0 * MM, -cage - fan_zone),
            };
            cold_plate_hoses(&mut b, &cooler, &plates, room, io_x + 25.0 * MM, rng);
        }
        let pch = BgaIc::of("BGA-676 27×27", rng);
        let pch_k = b.part(pch.build(rng));
        let pch_at = on_board(if spec.sockets == 2 { 0.0 } else { 0.55 * hw }, z_cpu - 105.0 * MM);
        let pch_m = b.inside(pch_k, pch_at, &[board]);
        let sink = BoardHeatsink::chip(27.0 * MM, rng);
        let sink_k = b.part(sink.build(rng));
        b.inside(sink_k, pch_at * Affine3A::from_translation(Vec3::Y * pch.height()), &[pch_m]);
        let bmc = BgaIc::of("BGA-324 19×19", rng);
        let bmc_k = b.part(bmc.build(rng));
        b.inside(bmc_k, on_board(io_x + 40.0 * MM, z_rear + 40.0 * MM), &[board]);
        let m2 = M2Ssd::new(*rng.choose(&[42.0, 80.0, 80.0]) * MM, rng);
        let m2_at = on_board(-hw + t + 18.0 * MM, z_cpu - 105.0 * MM);
        let socket_m2 = b.part(parts::m2_socket(rng));
        let sm = b.inside(socket_m2, m2_at, &[board]);
        let mut standoff = Standoff::hex(Metric::of(2.0), parts::M2_HEIGHT / MM, false, rng);
        (standoff.style, standoff.across, standoff.coating) = (StandoffStyle::Round, 4.5, Coating::Brass);
        let standoff_m2 = b.part(standoff.build(rng));
        let so = b.inside(standoff_m2, m2_at * Affine3A::from_translation(Vec3::X * m2.length), &[board]);
        let card_m2 = b.part(m2.build(rng));
        let cm = b.inside(card_m2, m2_at * Affine3A::from_translation(Vec3::Y * parts::M2_HEIGHT), &[sm, so]);
        under_cover.push(cm);
        let m2_screw = b.pan_screw(2.0, 3.0, rng);
        b.screws(m2_screw, &[m2_at.transform_point3(m2.mount() + Vec3::Y * (parts::M2_HEIGHT + 0.8 * MM))], Vec3::NEG_Y, &[cm]);
        let jack = nic_jack();
        let jack_k = b.part(jack.build(rng));
        for i in 0..2 {
            b.inside(jack_k, on_board(io_x + 10.0 * MM + i as f32 * 17.0 * MM, -tub.depth + t + 1.5 * MM), &[board]);
        }
        let usb = UsbConnector::new(UsbStyle::AStacked, rng);
        let usb_k = b.part(usb.build(rng));
        b.inside(usb_k, on_board(io_x + 52.0 * MM, -tub.depth + t + 1.5 * MM), &[board]);

        let mut risers = 0;
        let mut cards = 0;
        let riser_screw = b.pan_screw(3.0, 5.0, rng);
        let bracket_screw = b.pan_screw(3.0, 5.0, rng);
        for &(x, r) in &riser_slots {
            let slot = PcieSlot { latch: false, ..PcieSlot::new(16, rng) };
            let slot_k = b.part(slot.build(rng));
            let z = -tub.depth - r.riser.rear();
            let slot_at = on_board(x, z) * along_z;
            let sm = b.inside(slot_k, slot_at, &[board]);
            let riser_k = b.part(r.riser.build(rng));
            let riser_at = slot_at * slot.seat();
            let rm = b.place(riser_k, riser_at, &[sm]);
            b.a.collide_box(rm);
            under_cover.push(rm);
            risers += 1;
            let seats: Vec<Vec3> = r.riser.board_screws().iter().map(|s| riser_at.transform_point3(*s)).collect();
            b.screws(riser_screw, &seats, riser_at.transform_vector3(Vec3::NEG_Z), &[rm]);
            for (card, at) in r.cards.iter().zip(r.riser.slots()) {
                if let Some(card) = card {
                    let k = b.part(card.build(rng));
                    let shift = Affine3A::from_translation(Vec3::X * -0.5 * (82.0 * MM - card.finger_length()));
                    let card_at = riser_at * at * shift;
                    let c = b.inside(k, card_at, &[rm]);
                    under_cover.push(c);
                    b.screws(
                        bracket_screw,
                        &[card_at.transform_point3(card.bracket_screw())],
                        card_at.transform_vector3(Vec3::NEG_Y),
                        &[c],
                    );
                    cards += 1;
                }
            }
        }
        name = format!(
            "{name}, {}× {}, {dimms} DIMMs, {risers} riser{}, {cards} card{}",
            spec.sockets,
            SOCKETS[spec.socket].name,
            if risers == 1 { "" } else { "s" },
            if cards == 1 { "" } else { "s" }
        );
    }

    let z_fans = -cage - 4.0 * MM;
    let (fan_w, fan_d, fan_k, bare, fan_h) = if spec.fan == 40 {
        let mut fan = AxialFan::side(40, rng);
        fan.guard = false;
        let fan_d = fan.frame().1;
        let mut part = fan.build(rng);
        part.make_rigid();
        (42.0 * MM, 2.0 * fan_d, b.part(part), Some(fan), interior)
    } else {
        let module = FanModule::new(spec.fan, rng);
        let mut part = module.build(rng);
        part.make_rigid();
        (module.size().x, module.size().z, b.part(part), None, module.size().y)
    };
    let count = (((2.0 * (hw - t) - 8.0 * MM) / (fan_w + 2.0 * MM)) as u32).min(8);
    let fan_xs: Vec<f32> = (0..count).map(|k| (k as f32 - 0.5 * (count - 1) as f32) * (fan_w + 2.0 * MM)).collect();
    let fan_y = if spec.fan == 40 { t + 0.5 * (interior - t) } else { t };
    let wall_z = z_fans - fan_d - 2.0 * MM;
    let centers: Vec<Vec2> =
        fan_xs.iter().map(|&x| Vec2::new(x, if spec.fan == 40 { fan_y } else { t + 10.0 * MM + 0.5 * spec.fan as f32 * MM })).collect();
    let wall_k =
        b.part(parts::fan_wall(hw - t, (t, tub.wall_height() - 1.0 * MM), wall_z, &centers, 0.48 * spec.fan as f32 * MM, tub.finish, rng));
    let wall = b.inside(wall_k, Affine3A::IDENTITY, &[tub_m]);
    under_cover.push(wall);
    let sheet_screw = b.pan_screw(3.0, ((t + 1.0 * MM) / MM).floor(), rng);
    b.screws(sheet_screw, &parts::fan_wall_screws(hw - t, t, wall_z), Vec3::NEG_Y, &[wall]);
    let mut fans = Vec::new();
    for &x in &fan_xs {
        let at = if spec.fan == 40 {
            [0.0, 1.0]
                .map(|k| {
                    Affine3A::from_translation(Vec3::new(x, fan_y, z_fans - (k + 1.0) * 0.5 * fan_d)) * Affine3A::from_rotation_x(FRAC_PI_2)
                })
                .to_vec()
        } else {
            vec![Affine3A::from_translation(Vec3::new(x, fan_y, z_fans))]
        };
        for at in at {
            let f = b.inside(fan_k, at, &[wall]);
            under_cover.push(f);
            fans.push((f, at));
        }
    }
    if let Some(fan) = &bare {
        fan_leads(&mut b, fan, &fans, wall, wall_z, rng);
    }

    let mut drives = 0;
    if let Some(carrier) = &spec.carrier {
        let bays = tub.bays();
        let plug = spec.drive.connector();
        let receptacles: Vec<parts::Receptacle> = bays
            .iter()
            .map(|bay| {
                let at = *bay * carrier.drive_at();
                parts::Receptacle { at: at.transform_point3(plug), along: at.transform_vector3(Vec3::X), up: at.transform_vector3(Vec3::Y) }
            })
            .collect();
        let bp_min = Vec2::new(-hw + t + 2.0 * MM, t + 0.5 * MM);
        let bp_max = Vec2::new(hw - t - 2.0 * MM, tub.wall_height() - 2.0 * MM);
        let z_back = -cage - 1.6 * MM;
        let bp_k = b.part(parts::backplane(bp_min, bp_max, z_back, &receptacles, rng));
        let bp = b.inside(bp_k, Affine3A::IDENTITY, &[tub_m]);
        under_cover.push(bp);
        let band = (t + fan_h + 1.0 * MM, tub.wall_height() - 2.0 * MM);
        if let Some(board) = board_m {
            backplane_cables(&mut b, [bp, board], (bp_min, bp_max, z_back), band, (z_fans - 0.5 * fan_d, z_board, board_top), rng);
        }
        let bp_screw = b.pan_screw(3.0, 6.0, rng);
        b.screws(bp_screw, &parts::backplane_screws(bp_min, bp_max, z_back), Vec3::Z, &[bp]);
        let mut unit = drive_in_carrier(carrier, &spec.drive, spec.screwed_drives, rng);
        unit.parts[unit.members[0].part] = mostly_closed(unit.parts[unit.members[0].part].clone());
        let travel = 0.75 * carrier.size().z;
        for (k, bay) in bays.iter().enumerate() {
            let mut sub = unit.clone();
            sub.members[0].hulls = Some(Vec::new());
            let link = if spec.bay_slides {
                b.a.joint(
                    format!("bay{k}"),
                    crate::Joint::prismatic(format!("bay{k}"), b.link, 0, Vec3::Z, 0.0..travel).held().at_rest(0.97),
                )
            } else {
                b.link
            };
            b.a.insert(sub, rack() * *bay, link, &[bp]);
            drives += 1;
        }
    }

    let edges: Vec<Vec3> = psu_frames.iter().map(|f| f.transform_point3(spec.psu.connector())).collect();
    if !psu_frames.is_empty() {
        let (lo, hi) = psu_frames.iter().fold((Vec2::MAX, Vec2::MIN), |(lo, hi), f| {
            let c = f.translation;
            (lo.min(Vec2::new(c.x - 0.5 * psu_size.x, c.y)), hi.max(Vec2::new(c.x + 0.5 * psu_size.x, c.y + psu_size.y)))
        });
        let z = edges.iter().map(|e| e.z).fold(f32::MIN, f32::max) + 1.0 * MM;
        let pdb_k = b.part(parts::power_board(lo, hi, z, &edges, rng));
        let pdb = b.inside(pdb_k, Affine3A::IDENTITY, &[tub_m]);
        let pdb_screw = b.pan_screw(3.0, 6.0, rng);
        b.screws(pdb_screw, &parts::power_board_screws(lo, hi, z), Vec3::NEG_Z, &[pdb]);
        let psu_k = b.part(mostly_closed(spec.psu.build(rng)));
        for at in &psu_frames {
            b.boxed(psu_k, *at, &[pdb]);
        }
    }
    if let Some((size, h)) = iom {
        let iom_k = b.part(mostly_closed(parts::io_module(size, 2 + rng.below(3) as u32, Touch::HotSwap, rng)));
        for k in 0..2 {
            let at = Affine3A::from_translation(Vec3::new(0.0, t + 1.0 * MM + k as f32 * h, -tub.depth - 0.5 * MM));
            let m = b.place(iom_k, at, &[tub_m]);
            b.a.collide_box(m);
        }
        name = format!("{name}, {drives} × {}", if spec.drive.form == DriveForm::Lff { "3.5\"" } else { "2.5\"" });
    } else if drives > 0 {
        name = format!("{name}, {drives} drive bays");
    }

    let cover_k = b.part(mostly_closed(spec.cover.build(rng)));
    b.boxed(cover_k, Affine3A::IDENTITY, &under_cover);
    let ear_screw = b.kit.machine_screw(&mut b.a, rng, MachineForm::CrossCountersunk, Metric::of(4.0), 6.0);
    let mut ears = Vec::new();
    for (ear, s) in [(&spec.ears.0, -1.0f32), (&spec.ears.1, 1.0)] {
        let k = b.part(ear.build(rng));
        let e = b.boxed(k, Affine3A::IDENTITY, &[tub_m]);
        ears.push(e);
        let h = ear.units as f32 * U;
        for y in [0.3 * h, 0.7 * h] {
            b.fastener(
                ear_screw,
                crate::mesh::screw_at(Vec3::new(s * (hw + 1.5 * MM), y, RackEar::flange_z() - 15.0 * MM), Vec3::X * -s),
                &[e],
            );
        }
    }
    if let Some(bezel) = &spec.bezel {
        let k = b.part(bezel.build(rng));
        b.boxed(k, Affine3A::IDENTITY, &ears);
    }
    if spec.rails {
        name.push_str(", on slide rails");
    }
    b.a.name = name;
    b.a
}

fn fan_leads(b: &mut Build, fan: &AxialFan, fans: &[(usize, Affine3A)], wall: usize, wall_z: f32, rng: &mut Rng) {
    let lay = Lay::sample(Vec3::NEG_Y, rng);
    for (k, &(m, at)) in fans.iter().enumerate() {
        let exits: Vec<CableExit> = fan.cable_exits().into_iter().map(|e| e.placed(at)).collect();
        let (lo, hi) = exits.iter().fold((Vec3::MAX, Vec3::MIN), |(lo, hi), e| (lo.min(e.point()), hi.max(e.point())));
        let drop = if k % 2 == 0 { (exits.len() as f32 + 1.0) * FAN_LEAD_GAP } else { 0.0 };
        let room = rrender_model::Aabb {
            min: Vec3::new(lo.x + 0.2 * MM, lo.y - 2.0 * drop - 6.0 * MM, wall_z),
            max: Vec3::new(lo.x + 3.8 * MM, hi.y + 6.0 * MM, hi.z + 3.0 * MM),
        };
        let lay = lay.with_inside(room);
        for (exit, color) in exits.iter().zip(fan.lead_colors()) {
            let lead = Cable::lead(exit.diameter, color);
            let to = End::new(Vec3::new(lo.x + 2.0 * MM, exit.point().y - drop, wall_z - 0.5 * MM), Vec3::Z);
            let path: Vec<Vec3> =
                layout::route(exit.end(0.5 * MM), &[], to, &lead, &lay, rng).iter().map(|p| rack().transform_point3(*p)).collect();
            b.a.dress(Dressing::new(lead.laid(&path, Vec3::Y, rng), &[m, wall]).on_link(b.link));
        }
    }
}

const FAN_LEAD_GAP: f32 = 1.4 * MM;

fn backplane_cables(
    b: &mut Build,
    [bp, board]: [usize; 2],
    (min, max, z_back): (Vec2, Vec2, f32),
    band: (f32, f32),
    (z_fans, z_board, board_top): (f32, f32, f32),
    rng: &mut Rng,
) {
    let power = Cable { name: "Backplane power cable 2 × 4-pin".into(), ..Cable::multicore(4, 0.75, rng) };
    let power = Cable { diameter: power.diameter.min(6.5 * MM), color: Vec3::splat(0.02), min_bend: 25.0 * MM, ..power };
    let data_color = *rng.choose(&[Vec3::splat(0.02), Vec3::new(0.02, 0.08, 0.3), Vec3::new(0.5, 0.02, 0.02)]);
    let data = Cable { name: "Internal mini-SAS HD cable".into(), min_bend: 25.0 * MM, ..Cable::twinax(5.0 * MM, data_color) };
    let mut cables = vec![power];
    cables.extend(std::iter::repeat_n(data, 1 + rng.below(3)));
    let widest = cables.iter().map(|c| c.diameter).fold(0.0, f32::max);
    if band.1 - band.0 < widest + 2.0 * MM {
        return;
    }
    let lay = Lay::sample(Vec3::NEG_Y, rng)
        .with_inside(rrender_model::Aabb { min: Vec3::new(min.x, board_top, z_board - 60.0 * MM), max: Vec3::new(max.x, band.1, z_back) });
    let n = cables.len();
    for (k, cable) in cables.iter().enumerate() {
        let r = 0.5 * cable.diameter;
        let x = min.x + (max.x - min.x) * (k as f32 + 0.5 + rng.range(&(-0.2..0.2))) / n as f32;
        let from = End::new(Vec3::new(x, max.y - 10.0 * MM, z_back - 0.5 * MM), Vec3::NEG_Z);
        let over = Via::at(Vec3::new(x + rng.range(&(-20.0..20.0)) * MM, 0.5 * (band.0 + band.1), z_fans)).room(Vec3::new(
            10.0 * MM,
            (0.5 * (band.1 - band.0) - r).max(0.0),
            15.0 * MM,
        ));
        let to =
            End::new(Vec3::new(x + rng.range(&(-40.0..40.0)) * MM, board_top + 1.0 * MM, z_board - rng.range(&(12.0..30.0)) * MM), Vec3::Y);
        let path: Vec<Vec3> = layout::route(from, &[over], to, cable, &lay, rng).iter().map(|p| rack().transform_point3(*p)).collect();
        b.a.dress(Dressing::new(cable.laid(&path, Vec3::Y, rng), &[bp, board]).on_link(b.link));
    }
}

fn cold_plate_hoses(b: &mut Build, cooler: &CpuCooler, plates: &[(usize, Affine3A)], room: rrender_model::Aabb, x: f32, rng: &mut Rng) {
    let exits: Vec<[CableExit; 2]> = plates
        .iter()
        .map(|(_, at)| {
            let e = cooler.cable_exits();
            [e[0].placed(*at), e[1].placed(*at)]
        })
        .collect();
    let hose = Cable { name: "Coolant tube EPDM 10×6 mm".into(), stiffness: 0.55, stripe: None, ..Cable::hose(10.0 * MM) };
    let lay = Lay::sample(Vec3::NEG_Y, rng).with_inside(room).with_floor(room.min.y);
    let up = Vec3::Y;
    let rear = |k: f32, rng: &mut Rng| {
        let y = (room.min.y + 0.5 * hose.diameter + rng.range(&(22.0..30.0)) * MM).min(room.max.y - 0.5 * hose.diameter);
        End::new(Vec3::new(x + k * 16.0 * MM, y, room.min.z), Vec3::Z)
    };
    let mut runs: Vec<(End, End, Vec<usize>)> = vec![(exits[0][0].end(0.0), rear(0.0, rng), vec![plates[0].0])];
    for i in 1..plates.len() {
        runs.push((exits[i - 1][1].end(0.0), exits[i][0].end(0.0), vec![plates[i - 1].0, plates[i].0]));
    }
    let last = plates.len() - 1;
    runs.push((exits[last][1].end(0.0), rear(1.0, rng), vec![plates[last].0]));
    for (from, to, needs) in runs {
        let lift = Via::at(from.at + Vec3::Y * 18.0 * MM + (to.at - from.at).with_y(0.0) * 0.3).room(Vec3::new(8.0, 4.0, 8.0) * MM);
        let path: Vec<Vec3> = layout::route(from, &[lift], to, &hose, &lay, rng).iter().map(|p| rack().transform_point3(*p)).collect();
        b.a.dress(Dressing::new(hose.laid(&path, up, rng), &needs).on_link(b.link));
    }
}

pub fn drive_in_carrier(carrier: &DriveCarrier, drive: &DiskDrive, screwed: bool, rng: &mut Rng) -> Assembly {
    let what = drive.build(rng);
    let mut a = Assembly::new(
        "drive_in_carrier",
        format!("{} in a {}", what.name, if carrier.form == DriveForm::Lff { "3.5\" carrier" } else { "2.5\" carrier" }),
    );
    let c = a.part(carrier.build(rng));
    let carrier_m = a.place(c, Affine3A::IDENTITY, &[]);
    let d = a.part(what);
    let drive_m = a.place(d, carrier.drive_at(), &[carrier_m]);
    a.uncollided(drive_m);
    if screwed {
        let kit = Fasteners::new(Coating::BlackOxide, Detail::Hidden);
        let size = drive.thread();
        let length = if size.unified_inch() { 4.7625 } else { 4.0 };
        let screw = kit.machine_screw(&mut a, rng, MachineForm::CrossCountersunk, size, length);
        for s in carrier.screws(drive) {
            fasteners::place(&mut a, 0, screw, crate::mesh::screw_at(s, Vec3::Y), &[drive_m]);
        }
        a.name.push_str(", screwed");
    }
    a
}

pub fn service_state(a: &Assembly, rng: &mut Rng) -> Vec<bool> {
    let of = |kind: &str| -> Vec<usize> { (0..a.members.len()).filter(|&m| a.parts[a.members[m].part].kind == kind).collect() };
    let mut out = of("top_cover");
    for (kind, chance, most) in [
        ("dimm", 0.35, 4),
        ("fan_module", 0.2, 1),
        ("axial_fan", 0.15, 1),
        ("drive_carrier", 0.3, 2),
        ("server_psu", 0.15, 1),
        ("pcie_riser", 0.1, 1),
    ] {
        let mut members = of(kind);
        if members.is_empty() || !rng.chance(chance) {
            continue;
        }
        rng.shuffle(&mut members);
        out.extend(members.into_iter().take(1 + rng.below(most)));
    }
    without(a, &out)
}

fn without(a: &Assembly, out: &[usize]) -> Vec<bool> {
    let mut present = a.complete();
    for &m in out {
        present[m] = false;
    }
    for m in 0..a.members.len() {
        if a.members[m].after.iter().any(|&d| !present[d]) {
            present[m] = false;
        }
    }
    present
}

fn catalog_server(rng: &mut Rng) -> Assembly {
    let spec = ServerSpec::sample(rng);
    rack_server(&spec, rng)
}

fn catalog_shelf(rng: &mut Rng) -> Assembly {
    let spec = ServerSpec::storage(*rng.choose(&[2, 2, 4]), rng);
    rack_server(&spec, rng)
}

fn catalog_drive(rng: &mut Rng) -> Assembly {
    let form = if rng.chance(0.5) { DriveForm::Lff } else { DriveForm::Sff };
    let carrier = DriveCarrier::new(form, rng);
    let drive = match form {
        DriveForm::Lff => DiskDrive::lff(rng),
        DriveForm::Sff => DiskDrive::sff(*rng.choose(&[Media::Hdd, Media::Ssd, Media::Nvme]), rng),
    };
    drive_in_carrier(&carrier, &drive, rng.chance(0.4), rng)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bay_slides_pull_drives_out_and_service_states_open_the_cover() {
        let mut rng = Rng::new(5);
        for units in [1, 2] {
            let mut spec = ServerSpec::compute(units, &mut rng);
            (spec.rails, spec.bay_slides) = (true, true);
            let a = rack_server(&spec, &mut rng);
            a.validate().unwrap();
            let bays = a.articulation.joints.iter().filter(|j| j.name.starts_with("bay")).count();
            assert_eq!(bays, spec.tub.bays().len(), "{units}U: a slide per bay");
            for _ in 0..8 {
                let present = service_state(&a, &mut rng);
                let kind = |m: usize| a.parts[a.members[m].part].kind;
                assert!((0..a.members.len()).all(|m| !present[m] || kind(m) != "top_cover"), "{units}U: the cover off");
                for m in (0..a.members.len()).filter(|&m| present[m]) {
                    assert!(a.members[m].after.iter().all(|&d| present[d]), "{units}U: member {m} without what it comes after");
                }
                a.build(&present);
            }
        }
    }
}
