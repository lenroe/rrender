use std::f32::consts::{FRAC_PI_2, PI};
use std::sync::{Arc, OnceLock};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;
use rrender_model::{Material, Texture};

use super::{FramedPort, PIPES, Pipe, PipeThread, PortKind};
use crate::families::fluid::PortThread;
use crate::families::fluid::lathe::{Lathe, segments};
use crate::finish::{self, Grain};
use crate::mesh::{self, along};
use crate::metric::{self, MM};
use crate::text::stroke_segments;
use crate::{Part, hull};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GaugeRange {
    pub min: f32,
    pub max: f32,
    pub major: f32,
    pub minor: u32,
    pub label: f32,
}

const fn range(min: f32, max: f32, major: f32, minor: u32, label: f32) -> GaugeRange {
    GaugeRange { min, max, major, minor, label }
}

pub const RANGES: [GaugeRange; 11] = [
    range(-1.0, 0.0, 0.2, 2, 0.2),
    range(0.0, 2.5, 0.5, 5, 0.5),
    range(0.0, 4.0, 1.0, 5, 1.0),
    range(0.0, 6.0, 1.0, 5, 1.0),
    range(0.0, 10.0, 1.0, 5, 2.0),
    range(0.0, 16.0, 2.0, 4, 4.0),
    range(0.0, 25.0, 5.0, 5, 5.0),
    range(0.0, 100.0, 10.0, 5, 20.0),
    range(0.0, 160.0, 20.0, 4, 40.0),
    range(0.0, 250.0, 50.0, 5, 50.0),
    range(0.0, 400.0, 50.0, 5, 100.0),
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Connection {
    Bottom,
    Back,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GaugeCase {
    Plastic,
    Steel,
    Stainless,
}

#[derive(Clone, Copy, Debug)]
pub struct PressureGauge {
    pub size: f32,
    pub connection: Connection,
    pub pipe: &'static Pipe,
    pub thread: PipeThread,
    pub case: GaugeCase,
    pub filled: bool,
    pub range: &'static GaugeRange,
    pub reading: f32,
}

impl PressureGauge {
    pub fn sample(rng: &mut Rng) -> Self {
        let size = *rng.choose(&[40.0, 40.0, 50.0, 63.0, 63.0, 63.0, 100.0]);
        let mut g = Self::sized(size, rng);
        if rng.chance(0.3) {
            g.range = &RANGES[7 + rng.below(4)];
            g.case = GaugeCase::Stainless;
            g.filled = true;
        }
        g
    }

    pub fn sized(size: f32, rng: &mut Rng) -> Self {
        let pipe = match size as u32 {
            40 => &PIPES[if rng.chance(0.7) { 0 } else { 1 }],
            50 => &PIPES[if rng.chance(0.3) { 0 } else { 1 }],
            63 => &PIPES[1],
            100 => &PIPES[3],
            _ => panic!("gauge NG {size}: 40, 50, 63 or 100"),
        };
        let thread = rng.weighted(&[(PipeThread::G, 6.0), (PipeThread::R, 3.0), (PipeThread::Npt, 1.0)]);
        let case = match rng.below(10) {
            0..=4 if size <= 63.0 => GaugeCase::Plastic,
            0..=6 => GaugeCase::Steel,
            _ => GaugeCase::Stainless,
        };
        let range = &RANGES[*rng.choose(&[0, 1, 2, 3, 4, 4, 4, 5, 5, 6])];
        let connection = if rng.chance(0.55) { Connection::Bottom } else { Connection::Back };
        Self {
            size,
            connection,
            pipe,
            thread,
            case,
            filled: case == GaugeCase::Stainless && rng.chance(0.6),
            range,
            reading: rng.range(&(0.0..0.8)),
        }
    }

    pub fn for_port(thread: PortThread, rng: &mut Rng) -> Self {
        let pipe = match thread {
            PortThread::G(p) => p,
            _ => &PIPES[0],
        };
        let size = if pipe.index() == 0 { 40.0 } else { *rng.choose(&[40.0, 50.0]) };
        Self { pipe, thread: PipeThread::G, connection: Connection::Back, ..Self::sized(size, rng) }
    }

    fn depth(&self) -> f32 {
        (0.2 * self.size + 16.0) * MM
    }

    fn flats(&self) -> (f32, f32) {
        let across = MM
            * match self.pipe.index() {
                0 => 12.0,
                1 | 2 => 14.0,
                _ => 22.0,
            };
        (across, 0.7 * across)
    }

    fn thread_length(&self) -> f32 {
        MM * match self.pipe.index() {
            0 => 10.0,
            1 | 2 => 13.0,
            _ => 20.0,
        }
    }

    pub fn port(&self) -> FramedPort {
        FramedPort::new("", along(Vec3::ZERO, Vec3::NEG_Y), PortKind::Stud(PortThread::G(self.pipe)))
    }

    pub fn thread_name(&self) -> String {
        match self.thread {
            PipeThread::G => format!("{}B", self.pipe.designation(PipeThread::G)),
            t => self.pipe.designation(t),
        }
    }

    fn case_frame(&self) -> Affine3A {
        let (_, h) = self.flats();
        let r = 0.5 * self.size * MM;
        match self.connection {
            Connection::Bottom => {
                Affine3A::from_translation(Vec3::new(0.0, h + r + 2.0 * MM, -0.45 * self.depth())) * Affine3A::from_rotation_x(FRAC_PI_2)
            }
            Connection::Back => Affine3A::from_translation(Vec3::new(0.0, h + 4.0 * MM, 0.0)),
        }
    }

    pub fn dial_center(&self) -> (Vec3, Vec3) {
        let f = self.case_frame();
        (f.transform_point3(Vec3::new(0.0, self.depth(), 0.0)), f.transform_vector3(Vec3::Y))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        gauge(self, rng)
    }
}

fn dial(index: usize) -> Arc<Texture> {
    static DIALS: [OnceLock<Arc<Texture>>; RANGES.len()] = [const { OnceLock::new() }; RANGES.len()];
    DIALS[index]
        .get_or_init(|| {
            let range = &RANGES[index];
            let n = 512usize;
            let sweep = 1.5 * PI;
            let span = range.max - range.min;
            let mut strokes: Vec<(Vec2, Vec2)> = Vec::new();
            let labels = (span / range.label).round() as u32;
            for k in 0..=labels {
                let v = range.min + k as f32 * range.label;
                let a = -0.75 * PI + sweep * (v - range.min) / span;
                let text = metric::decimal(v, 1);
                let h = if text.len() > 3 { 0.095 } else { 0.11 };
                strokes.extend(stroke_segments(&text, Vec2::new(a.sin(), a.cos()) * 0.56, h));
            }
            strokes.extend(stroke_segments("bar", Vec2::new(0.0, -0.36), 0.1));
            let bounds: Vec<(Vec2, Vec2)> =
                strokes.iter().map(|(a, b)| (a.min(*b) - Vec2::splat(0.02), a.max(*b) + Vec2::splat(0.02))).collect();
            let majors = (span / range.major).round() as u32;
            let minors = majors * range.minor;
            let mut data = vec![255u8; n * n * 4];
            for y in 0..n {
                for x in 0..n {
                    let p = Vec2::new((x as f32 + 0.5) / n as f32 * 2.0 - 1.0, 1.0 - (y as f32 + 0.5) / n as f32 * 2.0);
                    let r = p.length();
                    let px = 2.0 / n as f32;
                    let mut ink = 0.0f32;
                    let mut red = 0.0f32;
                    let value = (p.x.atan2(p.y) + 0.75 * PI) / sweep;
                    if (-0.01..=1.01).contains(&value) {
                        let cover = |d: f32, w: f32| (0.5 + (w - d) / px).clamp(0.0, 1.0);
                        let tick = |count: u32, r0: f32, w: f32| {
                            let t = value * count as f32;
                            let d = (t - t.round()).abs() * sweep / count as f32 * r;
                            if r > r0 && r < 0.86 { cover(d, w) } else { 0.0 }
                        };
                        ink = ink.max(tick(majors, 0.72, 0.011)).max(tick(minors, 0.79, 0.005));
                        if (0.0..=1.0).contains(&value) {
                            ink = ink.max(cover((r - 0.86).abs(), 0.005));
                            if value >= 0.8 && r > 0.87 && r < 0.92 {
                                red = 1.0;
                            }
                        }
                    }
                    for ((a, b), (lo, hi)) in strokes.iter().zip(&bounds) {
                        if p.x < lo.x || p.y < lo.y || p.x > hi.x || p.y > hi.y {
                            continue;
                        }
                        let t = ((p - *a).dot(*b - *a) / (*b - *a).length_squared().max(1e-12)).clamp(0.0, 1.0);
                        let d = p.distance(*a + (*b - *a) * t);
                        ink = ink.max((0.5 + (0.0095 - d) / px).clamp(0.0, 1.0));
                    }
                    let paper = Vec3::splat(0.95);
                    let base = paper.lerp(Vec3::new(0.78, 0.1, 0.08), red);
                    let c = base.lerp(Vec3::splat(0.04), ink);
                    let i = (y * n + x) * 4;
                    data[i] = (c.x * 255.0) as u8;
                    data[i + 1] = (c.y * 255.0) as u8;
                    data[i + 2] = (c.z * 255.0) as u8;
                }
            }
            Arc::new(Texture::from_rgba8(n as u32, n as u32, data).expect("dial texture"))
        })
        .clone()
}

fn gauge(g: &PressureGauge, rng: &mut Rng) -> Part {
    let unit = |v: f32| metric::decimal(v, 1);
    let filled = if g.filled { ", glycerine filled" } else { "" };
    let mut part = Part::new(
        "pressure_gauge",
        format!(
            "Pressure gauge NG{:.0}, {} to {} bar, {} {}, {}{filled}",
            g.size,
            unit(g.range.min),
            unit(g.range.max),
            g.thread_name(),
            if g.connection == Connection::Bottom { "bottom" } else { "back" },
            match g.case {
                GaugeCase::Plastic => "ABS case",
                GaugeCase::Steel => "steel case",
                GaugeCase::Stainless => "stainless case",
            }
        ),
    );
    let brass = part.material(if g.case == GaugeCase::Stainless { finish::stainless(rng, Grain::U) } else { finish::brass(rng, Grain::U) });
    g.add_head(&mut part, rng, g.case_frame());

    let depth = g.depth();
    let cf = g.case_frame();
    let (across, flats_h) = g.flats();
    let length = g.thread_length();
    let thread = g.pipe.thread(g.thread, true, -0.4 * length, -1.0);
    let mut s = Lathe::at(0.0, -length);
    s.to(0.25 * thread.d, -length).male(&thread, 0.0, -length);
    s.to(0.5 * across * 0.95, 0.0).polygon(4, across, 0.0, flats_h, (true, true)).to(0.32 * across, flats_h);
    let stem_top = match g.connection {
        Connection::Bottom => cf.transform_point3(Vec3::new(0.0, 0.45 * depth, 0.0)).y,
        Connection::Back => cf.transform_point3(Vec3::new(0.0, 0.5 * MM, 0.0)).y,
    };
    s.to(0.32 * across, stem_top).to(0.0, stem_top);
    part.add(brass, &s.shape(segments(0.5 * across)));
    part.hull(hull::polygon_prism(4, across, 0.0, flats_h, 0.0));
    part.hull(hull::cylinder(0.5 * thread.d, -length, 0.0));
    part
}

impl PressureGauge {
    pub(crate) fn add_head(&self, part: &mut Part, rng: &mut Rng, cf: Affine3A) {
        let g = self;
        let (case_m, bezel_m) = match g.case {
            GaugeCase::Plastic => {
                let m = finish::molded(rng, Vec3::splat(0.025));
                (m.clone(), m)
            }
            GaugeCase::Steel => (finish::paint(rng, Vec3::splat(0.03)), finish::chrome(rng)),
            GaugeCase::Stainless => (finish::stainless(rng, Grain::None), finish::stainless(rng, Grain::None)),
        };
        let case = part.material(case_m);
        let bezel = part.material(bezel_m);
        let index = RANGES.iter().position(|r| r == g.range).unwrap_or(4);
        let tex = part.texture(dial(index));
        let face = part.material(Material::plastic(Vec3::ONE, 0.45).base_texture(tex));
        let glass = part.material(if g.case == GaugeCase::Plastic {
            Material::thin_glass(Vec3::splat(0.94))
        } else {
            Material::thin_glass(Vec3::splat(0.96))
        });
        let needle_color = if rng.chance(0.7) { Vec3::splat(0.03) } else { Vec3::new(0.7, 0.05, 0.03) };
        let needle = part.material(Material::plastic(needle_color, 0.4));

        let r = 0.5 * g.size * MM;
        let depth = g.depth();
        let wall = 1.0 * MM;
        let bezel_h = 3.0 * MM + 0.02 * r;
        let floor = depth - 6.0 * MM;
        let mut c = Lathe::at(0.0, 0.0);
        c.round(r, 0.0, 1.5 * MM).to(r, depth - bezel_h).to(r - wall, depth - bezel_h).to(r - wall, floor).to(0.0, floor);
        let segs = segments(r);
        part.add(case, &c.shape(segs).transformed(cf));
        let mut b = Lathe::at(r - wall - 0.6 * MM, depth - 1.2 * MM);
        b.to(r - wall - 0.6 * MM, depth - bezel_h - 0.5 * MM)
            .to(r + 0.8 * MM, depth - bezel_h - 0.5 * MM)
            .round(r + 0.8 * MM, depth, 1.0 * MM)
            .round(r - wall - 1.5 * MM, depth, 0.5 * MM)
            .to(r - wall - 1.5 * MM, depth - 1.2 * MM);
        part.add(bezel, &b.shape(segs).transformed(cf));
        part.hull(hull::transformed(&hull::cylinder(r + 0.8 * MM, 0.0, depth), cf));
        let open = r - wall - 1.5 * MM;
        part.add(face, &mesh::disc(r - wall, floor + 0.05 * MM, segs).transformed(cf));
        part.add(glass, &mesh::disc(open, depth - 1.0 * MM, segs).transformed(cf));
        let a = -0.75 * PI + 1.5 * PI * g.reading.clamp(0.0, 1.0);
        let (dir, side) = (Vec2::new(a.sin(), a.cos()), Vec2::new(a.cos(), -a.sin()));
        let outline = [
            dir * -0.18 * r + side * 0.025 * r,
            dir * -0.18 * r - side * 0.025 * r,
            -side * 0.022 * r,
            dir * 0.84 * r - side * 0.004 * r,
            dir * 0.84 * r + side * 0.004 * r,
            side * 0.022 * r,
        ];
        let ny = floor + 1.5 * MM;
        part.add(needle, &mesh::plate(&outline, &[], ny, ny + 0.3 * MM, 0.0).transformed(cf));
        let mut hub = Lathe::at(0.0, floor);
        hub.to(0.06 * r, floor).round(0.06 * r, ny + 0.8 * MM, 0.3 * MM).to(0.0, ny + 0.8 * MM);
        part.add(needle, &hub.shape(24).transformed(cf));
        if g.filled {
            let rubber = part.material(finish::black_rubber(rng));
            let top = cf * along(Vec3::new(0.0, 0.5 * depth, -r + 0.5 * MM), Vec3::NEG_Z);
            let mut p = Lathe::at(0.0, -MM);
            p.to(3.5 * MM, -MM)
                .round(3.5 * MM, 2.0 * MM, 0.8 * MM)
                .to(1.2 * MM, 2.0 * MM)
                .round(1.0 * MM, 5.0 * MM, 0.5 * MM)
                .to(0.0, 5.0 * MM);
            part.add(rubber, &p.shape(24).transformed(top));
        }
    }
}

pub fn pressure_gauge(rng: &mut Rng) -> Part {
    PressureGauge::sample(rng).build(rng)
}
