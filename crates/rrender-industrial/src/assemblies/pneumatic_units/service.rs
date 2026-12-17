use std::f32::consts::PI;

use glam::{Affine3A, Vec3};
use rrender_model::Rng;

use super::{Tubing, dress_leaving, floor, kit, plug_size, silencer_size, stud_for, trail, tube_end, tube_for};
use crate::assemblies::fasteners::{self, length_in, screw_at};
use crate::assembly::Assembly;
use crate::cabling::{Lay, Via};
use crate::families::fluid::{DIN_908, PipeThread, PlugStyle, PortThread, PushInFitting, PushInStyle, ScrewPlug, Silencer};
use crate::families::pneumatics::{FRL_SERIES, LinkForm, PressureGauge, ServiceFunction, ServiceLink, ServiceModule};
use crate::metric::{MM, Metric};

fn layout(rng: &mut Rng) -> Vec<ServiceFunction> {
    use ServiceFunction::*;
    let mut f = Vec::new();
    if rng.chance(0.4) {
        f.push(ShutOff);
    }
    if rng.chance(0.65) {
        f.push(FilterRegulator);
    } else {
        f.extend([Filter, Regulator]);
    }
    if rng.chance(0.4) {
        f.push(Lubricator);
    }
    if f.len() < 4 && rng.chance(0.2) {
        f.push(SoftStart);
    }
    if f.len() < 4 && rng.chance(0.2) {
        f.push(Branch);
    }
    f
}

pub fn service_unit(rng: &mut Rng) -> Assembly {
    let series = &FRL_SERIES[[0, 1, 1, 2][rng.below(4)]];
    let functions = layout(rng);
    let screws = kit(rng);
    let first = ServiceModule::new(series, functions[0], rng);
    let port = first.port;
    let (color, knob_color, metal_bowl, auto_drain) = (first.color, first.knob_color, first.metal_bowl, first.auto_drain);
    let adapters = rng.chance(0.5);
    let mounting = rng.below(3);
    let has_regulator = functions.iter().any(|f| matches!(f, ServiceFunction::Regulator | ServiceFunction::FilterRegulator));
    let panel = mounting == 2 && has_regulator;
    let panel_link = ServiceLink::new(series, LinkForm::PanelBracket, rng);
    let link_color = ServiceLink::new(series, LinkForm::FrontJaw, rng).color;
    let names: Vec<&str> = functions.iter().map(|f| f.name()).collect();
    let mut a = Assembly::new(
        "service_unit",
        format!(
            "Service unit {} series, {}, {}{}",
            series.name,
            port.designation(PipeThread::G),
            names.join(" + "),
            match (mounting, panel) {
                (_, true) => ", panel bracket",
                (1, _) => ", wall bracket",
                _ => "",
            }
        ),
    );

    let specs: Vec<ServiceModule> = functions
        .iter()
        .map(|&function| {
            let mut m = ServiceModule { function, port, color, knob_color, metal_bowl, auto_drain, ..first };
            if panel && matches!(function, ServiceFunction::Regulator | ServiceFunction::FilterRegulator) {
                m.panel = panel_link.plate();
            }
            m
        })
        .collect();
    let gap = series.gap();
    let total: f32 = specs.iter().map(|m| m.pitch()).sum::<f32>() - gap;
    let mut x = -0.5 * total;
    let mut modules = Vec::new();
    for m in &specs {
        let p = a.part_keyed(format!("module {:?} {}", m.function, m.panel), || m.build(rng));
        let cx = x + m.half_width();
        let after: Vec<usize> = modules.last().map(|&(member, _, _)| vec![member]).unwrap_or_default();
        let member = a.place(p, Affine3A::from_translation(Vec3::new(cx, 0.0, 0.0)), &after);
        modules.push((member, cx, *m));
        x += m.pitch();
    }

    let (lx, rx) = (modules[0].1 - modules[0].2.half_width() - 0.5 * gap, x - 0.5 * gap);
    let mut ends = Vec::new();
    let mut joints: Vec<(f32, Vec<usize>)> =
        modules.windows(2).map(|w| (w[0].1 + w[0].2.half_width() + 0.5 * gap, vec![w[0].0, w[1].0])).collect();
    if adapters {
        for (jx, turn, module) in [(lx, true, modules[0].0), (rx, false, modules[modules.len() - 1].0)] {
            let link = ServiceLink { series, form: LinkForm::PortAdapter(port), color: link_color };
            let p = a.part_keyed("adapter", || link.build(rng));
            let at =
                Affine3A::from_translation(Vec3::new(jx, 0.0, 0.0)) * if turn { Affine3A::from_rotation_y(PI) } else { Affine3A::IDENTITY };
            let m = a.place(p, at, &[module]);
            joints.push((jx, vec![module, m]));
            ends.push((m, at * link.port().expect("an adapter's port").at));
        }
    } else {
        for (k, module) in [(0, modules[0]), (1, modules[modules.len() - 1])] {
            let (member, cx, spec) = module;
            ends.push((member, Affine3A::from_translation(Vec3::new(cx, 0.0, 0.0)) * spec.side_ports()[k].at));
        }
    }
    let bracket_joint = (mounting == 1 && !joints.is_empty()).then(|| rng.below(joints.len()));
    let jaw_screw = Metric::of(series.screw);
    for (j, (jx, sides)) in joints.iter().enumerate() {
        let at = Affine3A::from_translation(Vec3::new(*jx, 0.0, 0.0));
        let front = ServiceLink { series, form: LinkForm::FrontJaw, color: link_color };
        let back_form = if bracket_joint == Some(j) { LinkForm::BracketJaw } else { LinkForm::BackJaw };
        let back = ServiceLink { series, form: back_form, color: link_color };
        let fp = a.part_keyed("front jaw", || front.build(rng));
        let bp = a.part_keyed(format!("back jaw {}", bracket_joint == Some(j)), || back.build(rng));
        let fm = a.place(fp, at, sides);
        a.collide_box(fm);
        let bm = a.place(bp, at, sides);
        if bracket_joint != Some(j) {
            a.collide_box(bm);
        }
        for (seat, dir, _, room) in front.screws() {
            let grip = seat.z + series.boss().2;
            let depth = (room - grip).max(1.5 * series.screw * MM);
            let s = screws.cap_screw(&mut a, rng, jaw_screw, length_in(jaw_screw, grip, depth));
            fasteners::place(&mut a, 0, s, at * screw_at(seat, dir), &[fm, bm]);
        }
    }

    let mut gauge = None;
    for &(member, cx, spec) in &modules {
        let at = Affine3A::from_translation(Vec3::new(cx, 0.0, 0.0));
        for (k, port) in spec.gauge_ports().iter().enumerate() {
            let t = port.thread().expect("a tapped port");
            let pat = at * port.at;
            let m = if k == 0 && spec.function != ServiceFunction::Branch {
                let g = *gauge.get_or_insert_with(|| PressureGauge::for_port(t, rng));
                let gp = a.part_keyed("gauge", || g.build(rng));
                a.place(gp, pat, &[member])
            } else {
                let mut plug = ScrewPlug::sample(rng);
                let i = plug_size(t);
                (plug.style, plug.size, plug.pipe) = (PlugStyle::Din908, &DIN_908[i], Some(PipeThread::G));
                let pp = a.part_keyed(format!("plug {i}"), || plug.build(rng));
                a.place(pp, pat, &[member])
            };
            a.collide_box(m);
        }
        if let Some(port) = spec.exhaust_port() {
            let mut s = Silencer::sample(rng);
            s.size = silencer_size(port.thread().expect("a tapped port"));
            let sp = a.part(s.build(rng));
            let pat = at * port.at;
            let m = a.place(sp, pat, &[member]);
            a.collide_box(m);
        }
    }

    let t = PortThread::G(port);
    let od = tube_for(t);
    let fitting = PushInFitting { stud: Some(stud_for(t)), ..PushInFitting::new(od / MM, PushInStyle::Male, rng) };
    let fp = a.part(fitting.build(rng));
    let exit = fitting.tube_exits()[0];
    let mut fittings = Vec::new();
    for (member, pat) in ends {
        let fm = a.place(fp, pat, &[member]);
        a.collide_box(fm);
        fittings.push((fm, exit.placed(pat)));
    }

    if panel {
        let &(member, cx, spec) = modules
            .iter()
            .find(|(_, _, m)| matches!(m.function, ServiceFunction::Regulator | ServiceFunction::FilterRegulator))
            .expect("a regulator");
        let (y, _, _) = spec.ring_nut().expect("a regulator's ring nut");
        let bp = a.part(panel_link.build(rng));
        a.place(bp, Affine3A::from_translation(Vec3::new(cx, y + 2.0 * MM, 0.0)), &[member]);
    }

    let bench = floor(&a);
    let lay = Lay::sample(Vec3::NEG_Y, rng).with_floor(bench);
    let tubing = Tubing::sample(rng);
    let (_, bottom) = specs.iter().map(|m| m.extent()).fold((0.0f32, 0.0f32), |acc, e| (acc.0.max(e.0), acc.1.min(e.1)));
    for (k, (fm, exit)) in fittings.into_iter().enumerate() {
        let supply = k == 0;
        let tube = tubing.tube(od, usize::from(supply && rng.chance(0.5)));
        let from = tube_end(&exit);
        let dir = Vec3::new(exit.dir().x, 0.0, 0.0).normalize_or(Vec3::X);
        let out = rng.range(&(30.0..90.0)) * MM + 2.0 * tube.min_bend;
        let low = Via::at(
            exit.point() + dir * out + Vec3::new(0.0, bottom - exit.point().y + rng.range(&(0.2..0.6)) * (exit.point().y - bottom), 0.0),
        )
        .room(Vec3::new(15.0, 10.0, 25.0) * MM);
        let rest = if supply { rng.range(&(0.15..0.5)) } else { rng.range(&(0.08..0.35)) };
        let (path, at) = trail(from, &[low], rest, &tube, &lay, rng);
        dress_leaving(&mut a, &path, at, &tube, &[fm], &[], rng);
    }
    a
}
