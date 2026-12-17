use std::f32::consts::FRAC_PI_2;

use glam::{Affine3A, Quat, Vec2, Vec3};
use rrender_model::Rng;

use super::parts::printed_part;
use super::wiring::lead;
use super::{Kit, bolt_length};
use crate::assemblies::fasteners::{self, screw_at};
use crate::assembly::Assembly;
use crate::cabling::kinds::Jacket;
use crate::cabling::path::bundle_radius;
use crate::cabling::{Cable, CableExit, End, Via, layout};
use crate::families::bearings::{GuideCarriage, GuideRail, LinearBushing, LinearBushingStyle};
use crate::families::electrical::{AxialFan, Stepper};
use crate::families::housings::{Cut, LaserPlate, PlateFinish, PlateShape};
use crate::families::printing::{
    BlowerFan, CoolingDuct, EccentricSpacer, Extruder, ExtruderStyle, Hotend, HotendStyle, VWheel, WheelStyle, plain_wheel_spacer,
    print_color,
};
use crate::families::screws::{SetScrew, length_into};
use crate::finish;
use crate::mesh::{Corner, along, basis};
use crate::metric::{MM, Metric};
use crate::sdf::Sdf;

#[derive(Clone, Debug)]
pub enum Carriage {
    Wheels { wheel: VWheel, spread: f32 },
    Rods { spacing: f32 },
    Rail { rail: GuideRail },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Belts {
    Loop { z: f32, pitch: f32 },
    Stacked { y: [f32; 2], z: f32 },
}

#[derive(Clone, Debug)]
pub struct PrintHead {
    pub carriage: Carriage,
    pub hotend: Hotend,
    pub extruder: Option<(Extruder, Stepper)>,
    pub blower: BlowerFan,
    pub fan: AxialFan,
    pub belts: Belts,
    pub print: (&'static str, Vec3),
    pub anodize: Option<Vec3>,
}

#[derive(Clone, Debug)]
pub struct HeadFit {
    pub cable: End,
    pub filament: End,
    pub leads: Vec<(Cable, End, usize)>,
}

impl HeadFit {
    pub fn wired(&self) -> Vec<usize> {
        let mut out: Vec<usize> = self.leads.iter().map(|l| l.2).collect();
        out.dedup();
        out
    }

    pub fn loom(&self) -> Cable {
        let r = self.leads.iter().map(|l| 0.5 * l.0.diameter).fold(0.0, f32::max);
        let d = 2.0 * bundle_radius(self.leads.len(), r) + 1.0 * MM;
        Cable {
            name: format!("Hotend loom, {} leads", self.leads.len()),
            min_bend: 6.0 * d,
            stiffness: 0.5,
            ..lead("", d, Vec3::splat(0.03), Jacket::Pvc)
        }
    }
}

impl PrintHead {
    pub fn new(carriage: Carriage, belts: Belts, rng: &mut Rng) -> Self {
        let style = *rng.choose(&[HotendStyle::V6, HotendStyle::V6, HotendStyle::Volcano, HotendStyle::Mk8]);
        let hotend = Hotend::new(style, rng);
        let extruder = rng.chance(0.35).then(|| {
            let style = *rng.choose(&[ExtruderStyle::Lever, ExtruderStyle::DualGearLever, ExtruderStyle::Geared, ExtruderStyle::Geared]);
            let mut e = Extruder::new(style, false, rng);
            e.with_gear = false;
            e.with_couplers = false;
            let mut motor = Stepper::nema(17, rng);
            motor.length = *rng.choose(&[34.0, 40.0]) * MM;
            motor.dual = false;
            (e, motor)
        });
        let blower = BlowerFan::with_size(*rng.choose(&[0, 0, 1, 2]), rng);
        let mut fan = AxialFan::side(40, rng);
        fan.size = 0;
        fan.guard = false;
        let anodize = rng.weighted(&[
            (Some(Vec3::splat(0.03)), 2.0),
            (None, 1.0),
            (Some(Vec3::new(0.5, 0.03, 0.03)), 1.0),
            (Some(Vec3::new(0.03, 0.12, 0.5)), 1.0),
        ]);
        Self { carriage, hotend, extruder, blower, fan, belts, print: print_color(rng), anodize }
    }

    pub fn nozzle(&self) -> Vec3 {
        Vec3::new(0.0, self.tip_y(), self.hotend_z())
    }

    fn plate(&self) -> (f32, f32, f32, f32) {
        let stacked_top = match self.belts {
            Belts::Stacked { y, .. } => y[1] + 8.0 * MM,
            Belts::Loop { .. } => f32::MIN,
        };
        match &self.carriage {
            Carriage::Wheels { wheel, spread } => {
                let r = 10.0 * MM + wheel.seat_distance() + 14.0 * MM;
                (23.5 * MM, -r, r.max(stacked_top), spread + 14.0 * MM)
            }
            Carriage::Rods { spacing } => (12.0 * MM, -0.5 * spacing - 11.0 * MM, (0.5 * spacing + 11.0 * MM).max(stacked_top), 26.0 * MM),
            Carriage::Rail { rail } => {
                let c = GuideCarriage { size: rail.size, miniature: rail.miniature, flanged: false, long: false, finish: rail.finish };
                let half = 0.5 * c.width();
                (c.height() + 6.0 * MM, -half - 24.0 * MM, (half + 8.0 * MM).max(stacked_top), 28.0 * MM)
            }
        }
    }

    fn hotend_z(&self) -> f32 {
        let (zf, ..) = self.plate();
        let mut zh = if self.hotend.style == HotendStyle::Mk8 { zf + 23.0 * MM } else { zf + 16.0 * MM };
        if let Some((e, _)) = &self.extruder {
            zh = zh.max(zf + e.depth() - e.path().x + 4.0 * MM);
        }
        zh
    }

    fn tip_y(&self) -> f32 {
        let (_, yb, ..) = self.plate();
        match self.hotend.groove() {
            Some((_, g1, _)) => yb + 18.0 * MM - g1,
            None => yb - 6.0 * MM - self.hotend.heatsink_extent().0,
        }
    }
}

pub fn print_head(rng: &mut Rng) -> Assembly {
    let (carriage, belts) = match rng.below(3) {
        0 => {
            let wheel = VWheel::new(if rng.chance(0.8) { WheelStyle::Solid } else { WheelStyle::Xtreme }, rng);
            (Carriage::Wheels { wheel, spread: rng.range(&(20.0..28.0)) * MM }, Belts::Loop { z: 14.5 * MM, pitch: 12.73 * MM })
        }
        1 => {
            let spacing = *rng.choose(&[45.0, 45.0, 50.0]) * MM;
            let stacked = rng.chance(0.4);
            let reach = 0.5 * spacing + 4.0 * MM;
            let belts = if stacked {
                Belts::Stacked { y: [reach + 8.0 * MM, reach + 17.0 * MM], z: 0.0 }
            } else {
                Belts::Loop { z: 0.0, pitch: 12.73 * MM }
            };
            (Carriage::Rods { spacing }, belts)
        }
        _ => {
            let rail = GuideRail::new(12, true, 300.0, rng).expect("MGN12");
            let half = 10.0 * MM;
            (Carriage::Rail { rail }, Belts::Stacked { y: [half + 16.0 * MM, half + 25.0 * MM], z: -10.0 * MM })
        }
    };
    let spec = PrintHead::new(carriage, belts, rng);
    let mut kit = Kit::new("print_head", String::new(), rng);
    kit.lay = kit.lay.with_floor(spec.tip_y());
    let (fit, _) = build(&spec, &mut kit, 0, Affine3A::IDENTITY, &[]);
    let lay = kit.lay;
    for (cable, end, member) in &fit.leads {
        let long = kit.rng.range(&(0.04..0.2));
        let path = layout::hang(*end, long, cable, &lay, kit.rng);
        kit.dress(0, cable, &path, &[*member], &[]);
    }
    kit.a.name = name(&spec);
    kit.finish()
}

pub fn name(spec: &PrintHead) -> String {
    let carriage = match &spec.carriage {
        Carriage::Wheels { .. } => "V-wheel carriage",
        Carriage::Rods { .. } => "LM8UU carriage on rods",
        Carriage::Rail { .. } => "MGN12 rail carriage",
    };
    format!(
        "Print head, {carriage}, {} hotend, {}, {} blower",
        spec.hotend.style.name(),
        if spec.extruder.is_some() { "direct drive" } else { "bowden" },
        spec.blower.name()
    )
}

pub(crate) fn build(spec: &PrintHead, kit: &mut Kit, link: usize, at: Affine3A, after: &[usize]) -> (HeadFit, usize) {
    let (zf, _, yt, half) = spec.plate();
    let zh = spec.hotend_z();
    let tip = spec.tip_y();
    let p = |v: Vec3| at.transform_point3(v);
    let d = |v: Vec3| at.transform_vector3(v);
    let fr = |f: Affine3A| at * f;
    let print = spec.print.1;
    let key = format!("{:?}{:?}", spec.print.0, spec.anodize);

    let carriage = match &spec.carriage {
        Carriage::Wheels { wheel, spread } => wheel_carriage(spec, kit, link, at, *wheel, *spread, after),
        Carriage::Rods { spacing } => rod_carriage(spec, kit, link, at, *spacing, after),
        Carriage::Rail { rail } => rail_carriage(spec, kit, link, at, rail, after),
    };

    belt_clamps(spec, kit, link, at, carriage);

    let hotend_at = Vec3::new(0.0, tip, zh);
    let members = spec.hotend.members(kit.rng);
    let mut groove = None;
    let mount = match spec.hotend.groove() {
        Some((g0, g1, _)) => {
            let (g0, g1) = (tip + g0, tip + g1);
            let block = groove_mount(zf, zh, g0, g1, false);
            let mount = kit.small(
                link,
                format!("groove mount {key} {zf:.4} {zh:.4} {g0:.4}"),
                |rng| printed_part("hotend_mount", "Groove mount block, printed", &block, print, rng),
                at,
                &[carriage],
            );
            for x in [-14.0 * MM, 14.0 * MM] {
                kit.cap_screw(link, 3.0, 10.0, p(Vec3::new(x, g0 - 4.0 * MM, zf + 5.0 * MM)), d(-Vec3::Z), &[mount]);
            }
            groove = Some((g0, g1));
            mount
        }
        None => {
            let b = spec.hotend.heatsink.block();
            let (s0, s1) = spec.hotend.heatsink_extent();
            let (y0, y1) = (tip + s0, tip + s1);
            let adapter = Sdf::rounded_box(
                Vec3::new(0.0, 0.5 * (y0 + y1), zf + 6.0 * MM),
                Vec3::new(2.0 * b.x + 10.0 * MM, y1 - y0, 12.0 * MM),
                1.5 * MM,
            ) - Sdf::union_all([-1.0f32, 1.0].map(|s| {
                Sdf::cylinder(
                    Vec3::new(s * (b.x + 2.5 * MM), y0 + 6.0 * MM, zf - MM),
                    Vec3::new(s * (b.x + 2.5 * MM), y0 + 6.0 * MM, zf + 13.0 * MM),
                    1.7 * MM,
                )
            }));
            let mount = kit.small(
                link,
                format!("mk8 adapter {key} {zf:.4} {y0:.4}"),
                |rng| printed_part("hotend_mount", "Bolt-on hotend adapter, printed", &adapter, print, rng),
                at,
                &[carriage],
            );
            for s in [-1.0f32, 1.0] {
                kit.cap_screw(
                    link,
                    3.0,
                    length_into(Metric::of(3.0), 12.0 * MM, 1.5),
                    p(Vec3::new(s * (b.x + 2.5 * MM), y0 + 6.0 * MM, zf + 12.0 * MM)),
                    d(-Vec3::Z),
                    &[mount],
                );
            }
            mount
        }
    };
    let mut hm = Vec::new();
    for (k, (part, f)) in members.into_iter().enumerate() {
        let deps: Vec<usize> = match k {
            0 => vec![mount],
            1 => vec![hm[0]],
            2 => vec![hm[1]],
            _ => vec![hm[2]],
        };
        let key = format!("hotend {k} {}", part.name);
        let place = fr(Affine3A::from_translation(hotend_at) * f);
        let m = if k == 0 { kit.put(link, key, |_| part, place, &deps) } else { kit.small(link, key, |_| part, place, &deps) };
        hm.push(m);
    }
    let block_y = tip + spec.hotend.block_extent().0.y;
    let block = &spec.hotend.block;
    for (k, (at_s, dir, depth)) in block.screws().into_iter().enumerate() {
        let head = hotend_at.with_y(block_y) + at_s;
        if k == 0 && block.style == HotendStyle::Mk8 {
            let s = SetScrew::cup(Metric::of(3.0), ((depth - 0.5 * block.heater_d) / MM).floor().clamp(3.0, 8.0));
            let sp = kit.part(format!("{s:?}"), |rng| s.build(rng));
            fasteners::place(&mut kit.a, link, sp, screw_at(p(head), d(dir)), &[hm[2]]);
            continue;
        }
        let len = (depth / MM).round().clamp(3.0, 8.0);
        kit.cap_screw(link, 3.0, len, p(head), d(dir), &[hm[2]]);
    }
    if let Some((g0, g1)) = groove {
        let cap = groove_mount(zf, zh, g0, g1, true);
        let cap_m = kit.small(
            link,
            format!("groove cap {key} {zh:.4} {g0:.4}"),
            |rng| printed_part("hotend_mount", "Groove mount cap, printed", &cap, print, rng),
            at,
            &[hm[0]],
        );
        for x in [-13.0 * MM, 13.0 * MM] {
            kit.cap_screw(link, 3.0, 20.0, p(Vec3::new(x, 0.5 * (g0 + g1), zh + 9.0 * MM)), d(-Vec3::Z), &[cap_m]);
        }
    }

    let fins = spec.hotend.heatsink.fins();
    let fin_y = tip + spec.hotend.heatsink_extent().0 + 0.5 * (fins.0 + fins.1);
    let mut shroud_spec = CoolingDuct::fan_shroud(40.0 * MM, kit.rng);
    shroud_spec.color = spec.print;
    if spec.hotend.style == HotendStyle::Mk8 {
        shroud_spec.fins = 34.0 * MM;
    }
    let shroud_at = Vec3::new(0.0, fin_y, zh);
    let shroud = kit.put(
        link,
        format!("shroud {key} {:.4}", shroud_spec.fins),
        |rng| shroud_spec.build(rng),
        fr(Affine3A::from_translation(shroud_at)),
        &[hm[0]],
    );
    let face = zh + shroud_spec.shroud_depth();
    let fan_spec = spec.fan;
    let fan_at = Affine3A::from_rotation_translation(Quat::from_rotation_x(FRAC_PI_2), Vec3::new(0.0, fin_y, face));
    let fan = kit.boxed(link, format!("fan {fan_spec:?}"), |rng| fan_spec.build(rng), fr(fan_at), &[shroud]);
    let depth = fan_spec.frame().1;
    for h in fan_spec.holes().into_iter().step_by(2) {
        let w = fan_at.transform_point3(h) + Vec3::Z * depth;
        kit.cap_screw(link, 3.0, 16.0, p(w), d(-Vec3::Z), &[fan]);
    }

    let blower = spec.blower;
    let bh = blower.height();
    let (mouth, _) = blower.outlet();
    let turn = basis(Vec3::NEG_Y, Vec3::NEG_X, Vec3::ZERO);
    let reach = 18.0 * MM;
    let mouth_w = Vec3::new(22.0 * MM + 0.5 * bh, tip + 6.0 * MM + reach, zh);
    let t = mouth_w - turn.transform_vector3(mouth);
    let blower_at = Affine3A::from_translation(t) * turn;
    let ears: Vec<Vec3> = blower.holes().iter().map(|h| blower_at.transform_point3(*h)).collect();
    let foot = Vec3::new(half.min(t.x) - 6.0 * MM, ears[0].y.max(ears[1].y).min(yt - 6.0 * MM), zf + 3.0 * MM);
    let bracket_sdf = Sdf::union_all(ears.iter().map(|e| {
        let outer = e.with_x(t.x + 2.0 * MM);
        Sdf::cylinder(outer - Vec3::X * 2.0 * MM, outer + Vec3::X * 2.0 * MM, 4.0 * MM) | Sdf::capsule(outer, foot, 2.5 * MM)
    })) | Sdf::rounded_box(foot, Vec3::new(12.0 * MM, 12.0 * MM, 6.0 * MM), 1.5 * MM);
    let bracket_sdf = bracket_sdf
        - Sdf::union_all(ears.iter().map(|e| Sdf::cylinder(e.with_x(t.x - MM), e.with_x(t.x + 6.0 * MM), 0.5 * blower.hole_diameter())));
    let bracket = kit.small(
        link,
        format!("blower bracket {key} {:?}", (t.x, t.y, t.z, foot.x, foot.y)),
        |rng| printed_part("fan_bracket", "Blower bracket, printed", &bracket_sdf, print, rng),
        at,
        &[carriage],
    );
    kit.cap_screw(link, 3.0, 10.0, p(foot + Vec3::Z * 3.0 * MM), d(-Vec3::Z), &[bracket]);
    let blower_m = kit.boxed(link, format!("blower {blower:?}"), |rng| blower.build(rng), fr(blower_at), &[bracket]);
    for e in &ears {
        let len = bolt_length(3.0, bh + 4.0 * MM);
        let s = kit.cap_screw(link, 3.0, len, p(e.with_x(t.x + 4.0 * MM)), d(-Vec3::X), &[blower_m]);
        kit.lock_nut(link, 3.0, p(e.with_x(t.x - bh)), d(-Vec3::X), &[s]);
    }
    let mut duct = CoolingDuct::for_blower(blower.size, kit.rng);
    duct.color = spec.print;
    duct.reach = reach;
    duct.drop = 6.0 * MM - mouth_w.x;
    let duct_at = Affine3A::from_translation(mouth_w) * turn;
    kit.put(
        link,
        format!("duct {key} {:?} {:.4} {:.4}", blower.size, duct.reach, duct.drop),
        |rng| duct.build(rng),
        fr(duct_at),
        &[blower_m],
    );

    let side = if spec.extruder.is_some() { -24.0 * MM } else { -15.0 * MM };
    let gather = Vec3::new(side + 4.0 * MM, yt + 6.0 * MM, zf + 5.0 * MM);
    let silicone = kit.rng.chance(0.5);
    let heater = if silicone {
        lead("Heater lead, silicone 0.5 mm²", 1.9 * MM, Vec3::new(0.6, 0.03, 0.02), Jacket::Rubber)
    } else {
        lead("Heater lead, fiberglass sleeved", 1.8 * MM, Vec3::new(0.8, 0.78, 0.7), Jacket::Pvc)
    };
    let mut leads: Vec<(CableExit, Cable, usize)> = Vec::new();
    let exits = spec.hotend.lead_exits();
    let place = fr(Affine3A::from_translation(hotend_at));
    for (k, exit) in exits.iter().enumerate() {
        let (cable, member) = if k < 2 {
            (heater.clone(), hm[4])
        } else {
            let white = lead("Thermistor lead, PTFE", exit.diameter, Vec3::new(0.85, 0.85, 0.82), Jacket::Nylon);
            (white, hm[5])
        };
        leads.push((exit.placed(place), cable, member));
    }
    let red_black = [Vec3::new(0.55, 0.02, 0.02), Vec3::splat(0.02)];
    for (exit, color) in blower.cable_exits().iter().zip(red_black) {
        leads.push((exit.placed(fr(blower_at)), lead("Fan lead UL1007 26 AWG", exit.diameter, color, Jacket::Pvc), blower_m));
    }
    for (exit, color) in fan_spec.cable_exits().iter().zip(fan_spec.lead_colors()) {
        leads.push((exit.placed(fr(fan_at)), lead("Fan lead UL1007 24 AWG", exit.diameter, color, Jacket::Pvc), fan));
    }
    let lay = kit.lay;
    let up = d(Vec3::new(0.0, 1.0, -0.5).normalize());
    let mut gathered = Vec::new();
    for (exit, cable, member) in leads {
        let e = exit.end(0.5 * MM);
        let jitter = Vec3::new(kit.rng.range(&(-1.5..1.5)), 0.0, kit.rng.range(&(-1.5..1.5))) * MM;
        let to = End::new(p(gather + jitter), -up);
        let rise = p(Vec3::new(side + kit.rng.range(&(-3.0..3.0)) * MM, 0.5 * (yt + tip), zf + kit.rng.range(&(4.0..9.0)) * MM));
        let via = [Via::at(e.at + e.dir * 6.0 * MM), Via::at(rise).room(Vec3::splat(2.0 * MM))];
        let path = layout::route(e, &via, to, &cable, &lay, kit.rng);
        kit.dress(link, &cable, &path, &[member], &[]);
        gathered.push((cable, End::new(to.at, up), member));
    }

    let top = tip + spec.hotend.height();
    let filament;
    if let Some((e, motor)) = &spec.extruder {
        let path = e.path();
        let turn = basis(Vec3::NEG_Z, Vec3::Y, Vec3::ZERO);
        let ty = top + 22.0 * MM;
        let t = Vec3::new(-path.z, ty, zh + path.x);
        let motor_at = Affine3A::from_translation(t) * turn;
        let back = t.z - e.depth();
        let low = (ty - 21.0 * MM).min(yt - 12.0 * MM);
        let mount_sdf = Sdf::rounded_box(
            Vec3::new(0.0, 0.5 * (low + ty + 21.0 * MM), 0.5 * (zf + back)),
            Vec3::new(42.0 * MM, ty + 21.0 * MM - low, back - zf),
            2.0 * MM,
        ) - Sdf::cylinder(Vec3::new(0.0, low - MM, zh), Vec3::new(0.0, top + 0.5 * MM, zh), 9.5 * MM);
        let em = kit.put(
            link,
            format!("extruder mount {key} {back:.4} {low:.4} {ty:.4}"),
            |rng| printed_part("extruder_mount", "Direct-drive mount, printed", &mount_sdf, print, rng),
            at,
            &[carriage],
        );
        for x in [-15.0 * MM, 15.0 * MM] {
            kit.cap_screw(
                link,
                3.0,
                length_into(Metric::of(3.0), back - zf, 2.0),
                p(Vec3::new(x, 0.5 * (low + yt.min(ty)), back)),
                d(-Vec3::Z),
                &[em],
            );
        }
        let motor = *motor;
        let mm = kit.boxed(link, format!("stepper {motor:?}"), |rng| motor.build(rng), fr(motor_at), &[em]);
        let (gear, gear_at) = e.gear();
        let gm = kit.small(link, format!("{gear:?}"), |rng| gear.build(rng), fr(motor_at * gear_at), &[mm]);
        let e2 = *e;
        let body = kit.boxed(link, format!("extruder {e2:?}"), |rng| e2.build(rng), fr(motor_at), &[gm]);
        for (seat, grip) in e.screws() {
            kit.cap_screw(
                link,
                3.0,
                length_into(Metric::of(3.0), grip, 1.5),
                p(motor_at.transform_point3(seat)),
                d(motor_at.transform_vector3(-Vec3::X)),
                &[body],
            );
        }
        let inlet = Vec3::new(0.0, ty + 21.0 * MM, zh);
        filament = match e.couplers().first() {
            Some((c, c_at)) => {
                let w = motor_at * *c_at;
                let c = *c;
                kit.small(link, format!("coupler {c:?}"), |rng| c.coupler(rng).build(rng), fr(w), &[body]);
                End::of(at, w.transform_point3(Vec3::Y * c.height()), Vec3::Y)
            }
            None => End::of(at, inlet, Vec3::Y),
        };
    } else {
        filament = End::of(at, Vec3::new(0.0, top, zh), Vec3::Y);
    }
    (HeadFit { cable: End::new(p(gather), up), filament, leads: gathered }, carriage)
}

fn groove_mount(zf: f32, zh: f32, g0: f32, g1: f32, cap: bool) -> Sdf {
    let groove = Sdf::cylinder(Vec3::new(0.0, g0 - 10.0 * MM, zh), Vec3::new(0.0, g1 + 10.0 * MM, zh), 6.1 * MM);
    let collars = Sdf::cylinder(Vec3::new(0.0, g1, zh), Vec3::new(0.0, g1 + 10.0 * MM, zh), 8.3 * MM)
        | Sdf::cylinder(Vec3::new(0.0, g0 - 10.0 * MM, zh), Vec3::new(0.0, g0, zh), 8.3 * MM);
    let holes = Sdf::union_all(
        [-13.0f32, 13.0]
            .map(|x| Sdf::cylinder(Vec3::new(x * MM, 0.5 * (g0 + g1), zf), Vec3::new(x * MM, 0.5 * (g0 + g1), zh + 10.0 * MM), 1.6 * MM)),
    );
    if cap {
        return Sdf::rounded_box(Vec3::new(0.0, 0.5 * (g0 + g1), zh + 4.5 * MM), Vec3::new(36.0 * MM, g1 - g0, 9.0 * MM), 1.0 * MM)
            - groove
            - holes;
    }
    let flange = Sdf::rounded_box(
        Vec3::new(0.0, 0.5 * (g0 - 8.0 * MM + g1), zf + 3.0 * MM),
        Vec3::new(40.0 * MM, g1 - g0 + 8.0 * MM, 6.0 * MM),
        1.5 * MM,
    );
    let tongue = Sdf::rounded_box(Vec3::new(0.0, 0.5 * (g0 + g1), 0.5 * (zf + zh)), Vec3::new(36.0 * MM, g1 - g0, zh - zf), 1.0 * MM);
    let screws = Sdf::union_all(
        [-14.0f32, 14.0]
            .map(|x| Sdf::cylinder(Vec3::new(x * MM, g0 - 4.0 * MM, zf - MM), Vec3::new(x * MM, g0 - 4.0 * MM, zf + 7.0 * MM), 1.7 * MM)),
    );
    (flange | tongue) - groove - collars - holes - screws
}

fn wheel_carriage(spec: &PrintHead, kit: &mut Kit, link: usize, at: Affine3A, wheel: VWheel, spread: f32, after: &[usize]) -> usize {
    let (zf, yb, yt, half) = spec.plate();
    let t = 4.0 * MM;
    let zp = zf - t;
    let wy = 10.0 * MM + wheel.seat_distance();
    let wheels = [Vec3::new(-spread, wy, 0.0), Vec3::new(spread, wy, 0.0), Vec3::new(0.0, -wy, 0.0)];
    let pitch = match spec.belts {
        Belts::Loop { pitch, .. } => pitch,
        Belts::Stacked { .. } => 12.73 * MM,
    };
    let mut cuts: Vec<Cut> = wheels
        .iter()
        .enumerate()
        .map(|(k, w)| if k == 2 { Cut::hole(w.truncate(), 7.2 * MM) } else { Cut::clearance(w.truncate(), 5.0) })
        .collect();
    for x in [-1.0f32, 1.0] {
        cuts.push(Cut::hole(Vec2::new(x * (spread - 8.0 * MM), 0.5 * pitch + 7.0 * MM), 3.4 * MM));
    }
    let yc = 0.5 * (yt + yb);
    let cuts = cuts.iter().map(|c| c.mapped(|v| v - Vec2::new(0.0, yc))).collect();
    let plate = plate_spec(spec, 2.0 * half, yt - yb, t, cuts, kit.rng);
    let plate_frame = plate_frame(yc, zp);
    let base =
        kit.put(link, format!("head plate {:?} {:.4} {:.4}", spec.anodize, spread, yt), |rng| plate.build(rng), at * plate_frame, after);
    let hw = 0.5 * wheel.width();
    let stack = zp - hw;
    for (k, w) in wheels.iter().enumerate() {
        let to_back = along(Vec3::ZERO, Vec3::NEG_Z);
        let mut deps = vec![base];
        let mut z = zp;
        if k == 2 {
            let ecc = EccentricSpacer { length: 6.35 * MM, stainless: true };
            let e =
                kit.small(link, format!("{ecc:?}"), |rng| ecc.build(rng), at * Affine3A::from_translation(w.with_z(zp)) * to_back, &deps);
            deps = vec![e];
            z -= ecc.length;
        }
        let plain = ((z - hw) / (0.05 * MM)).round() * 0.05 * MM;
        let s = kit.small(
            link,
            format!("wheel spacer {plain}"),
            |rng| plain_wheel_spacer(plain, rng).build(rng),
            at * Affine3A::from_translation(w.with_z(z)) * to_back,
            &deps,
        );
        let wm = kit.small(link, format!("{wheel:?}"), |rng| wheel.build(rng), at * along(*w, Vec3::Z), &[s]);
        let len = bolt_length(5.0, t + stack + wheel.width());
        let screw = kit.button_screw(link, 5.0, len, at.transform_point3(w.with_z(zf)), at.transform_vector3(Vec3::NEG_Z), &[wm]);
        kit.lock_nut(link, 5.0, at.transform_point3(w.with_z(-hw)), at.transform_vector3(Vec3::NEG_Z), &[screw]);
    }
    base
}

fn plate_frame(yc: f32, z: f32) -> Affine3A {
    Affine3A::from_cols(Vec3::X.into(), Vec3::Z.into(), Vec3::NEG_Y.into(), Vec3::new(0.0, yc, z).into())
}

fn plate_spec(spec: &PrintHead, w: f32, h: f32, t: f32, cuts: Vec<Cut>, rng: &mut Rng) -> LaserPlate {
    let face = finish::anodized(rng, spec.anodize);
    let name = if spec.anodize.is_some() { "EN AW-6061, anodized" } else { "EN AW-6061, clear anodized" };
    LaserPlate {
        shape: PlateShape::Rect { corner: Corner::Fillet(4.0 * MM) },
        w,
        h,
        thickness: t,
        finish: PlateFinish { name: name.into(), face, edge: None },
        cuts,
    }
}

fn rod_carriage(spec: &PrintHead, kit: &mut Kit, link: usize, at: Affine3A, spacing: f32, after: &[usize]) -> usize {
    let (zf, yb, yt, half) = spec.plate();
    let s2 = 0.5 * spacing;
    let bushing = LinearBushing::for_shaft(8.0, LinearBushingStyle::Lm, kit.rng).expect("LM8UU");
    let (od, len) = bushing.outside();
    let positions =
        [Vec3::new(-half + 0.5 * len + 2.0 * MM, s2, 0.0), Vec3::new(half - 0.5 * len - 2.0 * MM, s2, 0.0), Vec3::new(0.0, -s2, 0.0)];
    let body =
        Sdf::rounded_box(Vec3::new(0.0, 0.5 * (yb + yt), 0.5 * (zf - 10.0 * MM)), Vec3::new(2.0 * half, yt - yb, zf + 10.0 * MM), 3.0 * MM);
    let rods = Sdf::union_all([s2, -s2].map(|y| Sdf::cylinder(Vec3::new(-half - MM, y, 0.0), Vec3::new(half + MM, y, 0.0), 5.0 * MM)));
    let pockets = Sdf::union_all(positions.map(|c| {
        Sdf::cylinder(c - Vec3::X * (0.5 * len + 0.1 * MM), c + Vec3::X * (0.5 * len + 0.1 * MM), 0.5 * od + 0.1 * MM)
            | Sdf::cuboid(c + Vec3::new(-0.5 * len, -0.4 * od, -12.0 * MM), c + Vec3::new(0.5 * len, 0.4 * od, 0.0))
    }));
    let channel = match spec.belts {
        Belts::Loop { .. } => Sdf::cuboid(Vec3::new(-half - MM, -9.0 * MM, -4.0 * MM), Vec3::new(half + MM, 9.0 * MM, 4.0 * MM)),
        Belts::Stacked { y, z } => Sdf::union_all(
            y.map(|y| Sdf::cuboid(Vec3::new(-half - MM, y - 3.5 * MM, z - 1.0 * MM), Vec3::new(half + MM, y + 3.5 * MM, z + 1.0 * MM))),
        ),
    };
    let sdf = body - rods - pockets - channel;
    let base = kit.put(
        link,
        format!("rod carriage {} {:.4} {:.4}", spec.print.0, spacing, yt),
        |rng| printed_part("printer_carriage", "X carriage for 8 mm rods, printed", &sdf, spec.print.1, rng),
        at,
        after,
    );
    for c in positions {
        kit.small(
            link,
            format!("{bushing:?}"),
            |rng| bushing.build(rng),
            at * Affine3A::from_translation(c) * Affine3A::from_rotation_z(-FRAC_PI_2),
            &[base],
        );
    }
    base
}

fn rail_carriage(spec: &PrintHead, kit: &mut Kit, link: usize, at: Affine3A, rail: &GuideRail, after: &[usize]) -> usize {
    let (zf, yb, yt, half) = spec.plate();
    let block = GuideCarriage { size: rail.size, miniature: rail.miniature, flanged: false, long: false, finish: rail.finish };
    let rail_frame = Affine3A::from_cols(Vec3::Y.into(), Vec3::Z.into(), Vec3::X.into(), Vec3::ZERO.into());
    let b = block.clone();
    let car = kit.put(link, format!("{block:?}"), |rng| b.build(rng), at * rail_frame, after);
    let (holes, thread) = block.holes();
    let h = block.height();
    let t = zf - h;
    let cuts: Vec<Cut> = holes
        .iter()
        .map(|q| Cut::clearance(rail_frame.transform_point3(*q).truncate() - Vec2::new(0.0, 0.5 * (yt + yb)), thread / MM))
        .collect();
    let plate = plate_spec(spec, 2.0 * half, yt - yb, t, cuts, kit.rng);
    let plate_frame = plate_frame(0.5 * (yt + yb), zf - t);
    let plate_m =
        kit.put(link, format!("head plate {:?} {:.4} {:.4}", spec.anodize, half, yt), |rng| plate.build(rng), at * plate_frame, &[car]);
    for q in holes.into_iter().step_by(2) {
        let w = rail_frame.transform_point3(q);
        kit.cap_screw(
            link,
            thread / MM,
            length_into(Metric::of(thread / MM), t, 1.5),
            at.transform_point3(w.with_z(zf)),
            at.transform_vector3(Vec3::NEG_Z),
            &[plate_m],
        );
    }
    plate_m
}

fn belt_clamps(spec: &PrintHead, kit: &mut Kit, link: usize, at: Affine3A, carriage: usize) {
    let (zf, _, yt, half) = spec.plate();
    let key = spec.print.0;
    match (spec.belts, &spec.carriage) {
        (Belts::Loop { z, pitch }, Carriage::Wheels { spread, .. }) => {
            let zp = zf - 4.0 * MM;
            let y = 0.5 * pitch;
            for s in [-1.0f32, 1.0] {
                let x = s * (spread - 8.0 * MM);
                let sdf = Sdf::rounded_box(
                    Vec3::new(x, y + 3.0 * MM, 0.5 * (10.6 * MM + zp)),
                    Vec3::new(14.0 * MM, 14.0 * MM, zp - 10.6 * MM),
                    1.0 * MM,
                ) - Sdf::cuboid(
                    Vec3::new(x - 8.0 * MM, y - 1.2 * MM, z - 3.4 * MM),
                    Vec3::new(x + 8.0 * MM, y + 1.2 * MM, z + 3.4 * MM),
                ) - Sdf::cylinder(Vec3::new(x, y + 7.0 * MM, zp - 8.0 * MM), Vec3::new(x, y + 7.0 * MM, zp + MM), 1.25 * MM);
                let c = kit.small(
                    link,
                    format!("belt clamp {key} {x:.4} {y:.4}"),
                    |rng| printed_part("printed_belt_clamp", "Belt clamp, printed", &sdf, spec.print.1, rng),
                    at,
                    &[carriage],
                );
                kit.cap_screw(
                    link,
                    3.0,
                    10.0,
                    at.transform_point3(Vec3::new(x, y + 7.0 * MM, zf)),
                    at.transform_vector3(Vec3::NEG_Z),
                    &[c],
                );
            }
        }
        (Belts::Stacked { y, z }, Carriage::Rail { .. } | Carriage::Wheels { .. }) => {
            let back = match &spec.carriage {
                Carriage::Rail { rail } => {
                    GuideCarriage { size: rail.size, miniature: rail.miniature, flanged: false, long: false, finish: rail.finish }.height()
                }
                _ => zf - 4.0 * MM,
            };
            let low = y[0] - 6.0 * MM;
            for s in [-1.0f32, 1.0] {
                let x = s * (half - 9.0 * MM);
                let arm = Sdf::rounded_box(
                    Vec3::new(x, 0.5 * (low + yt), 0.5 * (z - 6.0 * MM + back)),
                    Vec3::new(14.0 * MM, yt - low, back - z + 6.0 * MM),
                    1.5 * MM,
                );
                let slots = Sdf::union_all(y.map(|yy| {
                    Sdf::cuboid(Vec3::new(x - 8.0 * MM, yy - 3.4 * MM, z - 1.2 * MM), Vec3::new(x + 8.0 * MM, yy + 3.4 * MM, z + 1.2 * MM))
                }));
                let sdf = arm - slots;
                let c = kit.small(
                    link,
                    format!("belt arm {key} {x:.4} {:.4} {:.4}", y[0], z),
                    |rng| printed_part("printed_belt_clamp", "Belt clamp arm, printed", &sdf, spec.print.1, rng),
                    at,
                    &[carriage],
                );
                kit.cap_screw(
                    link,
                    3.0,
                    12.0,
                    at.transform_point3(Vec3::new(x, yt - 5.0 * MM, zf)),
                    at.transform_vector3(Vec3::NEG_Z),
                    &[c],
                );
            }
        }
        _ => {}
    }
}
