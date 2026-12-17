use std::f32::consts::FRAC_PI_2;
use std::sync::Arc;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;

use super::{board_green, solder_mask, srgb};
use crate::cabling::CableExit;
use crate::finish::{self, Grain};
use crate::mesh::{Shape, circle_at, cuboid, cylinder, hollow_sweep, plate_xz, rect, rounded_box, rounded_rect, segments_for};
use crate::metric::MM;
use crate::text::code;
use crate::text::{Canvas, marking};
use crate::{Joint, Part, hull};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SocketRow {
    pub name: &'static str,
    pub package: Vec2,
    pub lid: Vec2,
    pub screws: Vec2,
    pub force_frame: bool,
}

const fn row(name: &'static str, package: (f32, f32), lid: (f32, f32), screws: (f32, f32), force_frame: bool) -> SocketRow {
    SocketRow {
        name,
        package: Vec2::new(package.0, package.1),
        lid: Vec2::new(lid.0, lid.1),
        screws: Vec2::new(screws.0, screws.1),
        force_frame,
    }
}

pub const SOCKETS: [SocketRow; 5] = [
    row("LGA3647", (76.0, 56.5), (64.0, 46.0), (80.0, 51.0), false),
    row("LGA4189", (77.5, 56.5), (65.0, 46.5), (80.0, 51.0), false),
    row("LGA4677", (77.5, 56.5), (66.0, 47.5), (80.0, 51.0), false),
    row("SP3", (75.4, 58.5), (68.0, 52.0), (92.0, 54.0), true),
    row("SP5", (75.4, 72.0), (68.0, 65.0), (98.0, 70.0), true),
];

#[derive(Clone, Debug)]
pub struct CpuPackage {
    pub socket: usize,
    pub cores: u32,
    pub ghz: f32,
    pub substrate: Vec3,
}

impl CpuPackage {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::for_socket(rng.below(SOCKETS.len()), rng)
    }

    pub fn for_socket(socket: usize, rng: &mut Rng) -> Self {
        let substrate = if rng.chance(0.6) { board_green(rng) } else { Vec3::new(0.2, 0.1, 0.04) };
        Self { socket, cores: *rng.choose(&[16, 24, 28, 32, 48, 64, 96]), ghz: *rng.choose(&[2.0, 2.1, 2.4, 2.6, 2.9, 3.1]), substrate }
    }

    fn row(&self) -> &'static SocketRow {
        &SOCKETS[self.socket]
    }

    pub fn substrate(&self) -> f32 {
        1.6 * MM
    }

    pub fn lid_top(&self) -> f32 {
        self.substrate() + 4.4 * MM
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let row = self.row();
        let (p, lid) = (row.package * MM, row.lid * MM);
        let st = self.substrate();
        let mut part =
            Part::new("cpu_package", format!("Server processor, {} package, {} cores, {:.1} GHz", row.name, self.cores, self.ghz));
        let substrate = part.material(solder_mask(rng, self.substrate));
        part.add(substrate, &rounded_box(Vec3::new(-0.5 * p.x, 0.05 * MM, -0.5 * p.y), Vec3::new(0.5 * p.x, st, 0.5 * p.y), 0.3 * MM));
        let mut lands = Canvas::new(256, (256.0 * p.y / p.x) as u32, srgb(finish::f0::GOLD));
        let resist = srgb(self.substrate * 0.8);
        let pitch = (256.0 / (p.x / MM)) * 1.0;
        let (cw, ch) = (lands.w as f32, lands.h as f32);
        lands.rect(0, 0, lands.w as i32, lands.h as i32, resist, true);
        let mut y = 0.6 * pitch;
        let mut row_k = 0;
        while y < ch - 0.5 * pitch {
            let mut x = 0.6 * pitch + if row_k % 2 == 1 { 0.5 * pitch } else { 0.0 };
            while x < cw - 0.5 * pitch {
                let (dx, dy) = ((x - 0.5 * cw).abs(), (y - 0.5 * ch).abs());
                if dx > 0.12 * cw || dy > 0.12 * ch {
                    lands.rect(
                        x as i32,
                        y as i32,
                        (x + 0.6 * pitch).ceil() as i32,
                        (y + 0.6 * pitch).ceil() as i32,
                        srgb(finish::f0::GOLD),
                        false,
                    );
                }
                x += pitch;
            }
            y += 0.87 * pitch;
            row_k += 1;
        }
        let (color, mr) = lands.textures(0.22, 0.35, true);
        let color = part.texture(Arc::new(color));
        let mr = part.texture(Arc::new(mr));
        let mut land_m = Material::metal(Vec3::ONE, 1.0).base_texture(color).uv_scale(Vec2::new(1.0 / p.x, 1.0 / p.y));
        land_m.metallic_roughness_texture = Some(mr);
        let land_slot = part.material(land_m);
        let field = crate::mesh::prism(&rect(Vec2::ZERO, p - Vec2::splat(1.0 * MM)), &[], 0.0, 0.06 * MM, 0.0);
        let at = Affine3A::from_cols(
            Vec3::X.into(),
            Vec3::Z.into(),
            Vec3::NEG_Y.into(),
            Vec3::new(-0.5 * p.x + 0.5 * MM, 0.06 * MM, -0.5 * p.y + 0.5 * MM).into(),
        );
        part.add(land_slot, &field.transformed(at));

        let nickel = part.material(finish::nickel(rng));
        let lt = self.lid_top();
        let skirt = lid + Vec2::splat(3.0 * MM);
        part.add(
            nickel,
            &rounded_box(
                Vec3::new(-0.5 * skirt.x, st - 0.1 * MM, -0.5 * skirt.y),
                Vec3::new(0.5 * skirt.x, st + 1.2 * MM, 0.5 * skirt.y),
                1.5 * MM,
            ),
        );
        part.add(nickel, &rounded_box(Vec3::new(-0.5 * lid.x, st, -0.5 * lid.y), Vec3::new(0.5 * lid.x, lt, 0.5 * lid.y), 1.2 * MM));
        if !row.force_frame {
            for sx in [-1.0f32, 1.0] {
                for sz in [-1.0f32, 1.0] {
                    let c = Vec3::new(sx * (0.5 * skirt.x + 1.5 * MM), st, sz * (0.5 * skirt.y - 5.0 * MM));
                    part.add(
                        nickel,
                        &rounded_box(c - Vec3::new(3.0 * MM, 0.1 * MM, 3.0 * MM), c + Vec3::new(3.0 * MM, 1.2 * MM, 3.0 * MM), 1.0 * MM),
                    );
                }
            }
        }
        let mark = part.material(Material::metal(finish::f0::NICKEL * 0.7, 0.45));
        let lines =
            vec![format!("CPU {}C {:.1}GHZ", self.cores, self.ghz), code(rng, 2, 6), format!("{} {}", code(rng, 1, 4), code(rng, 0, 5))];
        let face = Affine3A::from_translation(Vec3::new(0.0, lt + 0.005 * MM, 0.0));
        part.add(mark, &marking(&lines, 2.6 * MM, face));
        let caps = part.material(Material::plastic(Vec3::new(0.35, 0.25, 0.15), 0.5));
        let mut field = Shape::new();
        for k in 0..24 {
            let x = -0.5 * p.x + 2.5 * MM + (k % 12) as f32 * (p.x - 5.0 * MM) / 11.0;
            let z = if k < 12 { -0.5 * p.y + 1.6 * MM } else { 0.5 * p.y - 2.4 * MM };
            field.append(&cuboid(Vec3::new(x - 0.5 * MM, st, z), Vec3::new(x + 0.5 * MM, st + 0.5 * MM, z + 0.8 * MM)));
        }
        part.add(caps, &field);
        let tri = part.material(Material::metal(finish::f0::GOLD, 0.3));
        let c = Vec3::new(-0.5 * p.x + 2.0 * MM, st, -0.5 * p.y + 4.0 * MM);
        part.add(tri, &cuboid(c, c + Vec3::new(1.5 * MM, 0.04 * MM, 1.5 * MM)));
        part.hull(hull::cuboid(Vec3::new(-0.5 * p.x, 0.0, -0.5 * p.y), Vec3::new(0.5 * p.x, st, 0.5 * p.y)));
        part.hull(hull::cuboid(Vec3::new(-0.5 * skirt.x, st, -0.5 * skirt.y), Vec3::new(0.5 * skirt.x, lt, 0.5 * skirt.y)));
        part
    }
}

pub fn cpu_package(rng: &mut Rng) -> Part {
    CpuPackage::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct CpuSocket {
    pub socket: usize,
    pub housing: Vec3,
    pub cover: bool,
}

impl CpuSocket {
    pub fn sample(rng: &mut Rng) -> Self {
        Self::new(rng.below(SOCKETS.len()), rng)
    }

    pub fn new(socket: usize, rng: &mut Rng) -> Self {
        let housing = if rng.chance(0.6) { Vec3::splat(0.025) } else { Vec3::new(0.62, 0.55, 0.42) };
        Self { socket, housing, cover: rng.chance(0.25) }
    }

    pub fn row(&self) -> &'static SocketRow {
        &SOCKETS[self.socket]
    }

    pub fn seat(&self) -> Affine3A {
        Affine3A::from_translation(Vec3::new(0.0, 2.9 * MM, 0.0))
    }

    pub fn cooler(&self) -> Affine3A {
        let package = CpuPackage { socket: self.socket, cores: 0, ghz: 0.0, substrate: Vec3::ZERO };
        Affine3A::from_translation(Vec3::new(0.0, 2.9 * MM + package.lid_top(), 0.0))
    }

    pub fn studs(&self) -> [Vec3; 4] {
        let s = 0.5 * self.row().screws * MM;
        [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].map(|(x, z)| Vec3::new(x * s.x, 0.0, z * s.y))
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let row = self.row();
        let p = row.package * MM;
        let mut part = Part::new(
            "cpu_socket",
            format!(
                "Socket {}, {} housing, {}{}",
                row.name,
                if self.housing.x > 0.3 { "beige" } else { "black" },
                if row.force_frame { "rail and force frames" } else { "bolster plate" },
                if self.cover { ", pick-and-place cover" } else { "" }
            ),
        );
        let housing = part.material(finish::molded_batch(rng, self.housing));
        let outer = p + Vec2::splat(9.0 * MM);
        let h = 4.2 * MM;
        let rim = rounded_rect(outer, 1.5 * MM);
        let opening = rounded_rect(p + Vec2::splat(0.6 * MM), 0.8 * MM);
        part.add(housing, &plate_xz(&rim, std::slice::from_ref(&opening), 0.0, h, 0.2 * MM));
        part.add(housing, &cuboid(Vec3::new(-0.5 * p.x, 0.0, -0.5 * p.y), Vec3::new(0.5 * p.x, 1.8 * MM, 0.5 * p.y)));
        let contacts = part.material(Material::metal(finish::f0::GOLD * 0.9, 0.3));
        let mut field = Shape::new();
        let rows = (p.y / (2.0 * MM)) as u32;
        for k in 0..rows {
            let z = -0.5 * p.y + 1.5 * MM + k as f32 * (p.y - 3.0 * MM) / (rows - 1) as f32;
            if z.abs() < 0.12 * p.y {
                for side in [-1.0f32, 1.0] {
                    let (a, b) = (side * 0.12 * p.x, side * (0.5 * p.x - 1.5 * MM));
                    field.append(&cuboid(Vec3::new(a.min(b), 1.8 * MM, z - 0.3 * MM), Vec3::new(a.max(b), 2.7 * MM, z + 0.3 * MM)));
                }
            } else {
                field.append(&cuboid(
                    Vec3::new(-0.5 * p.x + 1.5 * MM, 1.8 * MM, z - 0.3 * MM),
                    Vec3::new(0.5 * p.x - 1.5 * MM, 2.7 * MM, z + 0.3 * MM),
                ));
            }
        }
        part.add(contacts, &field);

        let steel = part.material(if rng.chance(0.6) { finish::stainless(rng, Grain::None) } else { finish::black_oxide(rng) });
        let studs = self.studs();
        let stud_r = 3.0 * MM;
        if !row.force_frame {
            let span = row.screws * MM + Vec2::splat(14.0 * MM);
            let outline = rounded_rect(span, 6.0 * MM);
            let cutout = rounded_rect(outer + Vec2::splat(1.0 * MM), 1.5 * MM);
            part.add(steel, &plate_xz(&outline, &[cutout], 0.0, 1.5 * MM, 0.3 * MM));
            for s in studs {
                part.add(
                    steel,
                    &cylinder(stud_r, 0.0, 9.0 * MM, 0.5 * MM, segments_for(stud_r)).transformed(Affine3A::from_translation(s)),
                );
            }
            for sx in [-1.0f32, 1.0] {
                let c = Vec3::new(sx * 0.5 * span.x - sx * 5.0 * MM, 0.0, 0.0);
                part.add(steel, &cylinder(1.5 * MM, 0.0, 6.0 * MM, 0.4 * MM, 16).transformed(Affine3A::from_translation(c)));
            }
            part.hull(hull::cuboid(Vec3::new(-0.5 * span.x, 0.0, -0.5 * span.y), Vec3::new(0.5 * span.x, h, 0.5 * span.y)));
        } else {
            for s in studs {
                part.add(
                    steel,
                    &cylinder(stud_r, 0.0, 6.0 * MM, 0.5 * MM, segments_for(stud_r)).transformed(Affine3A::from_translation(s)),
                );
            }
            part.hull(hull::cuboid(Vec3::new(-0.5 * outer.x, 0.0, -0.5 * outer.y), Vec3::new(0.5 * outer.x, h, 0.5 * outer.y)));
            let ff_out = outer + Vec2::new(10.0 * MM, 6.0 * MM);
            let ff_in = row.lid * MM + Vec2::splat(2.0 * MM);
            let hinge = Vec3::new(-0.5 * ff_out.x, h + 1.0 * MM, 0.0);
            let ff = part.joint("force_frame", Joint::revolute("force_frame", 0, 0, Vec3::Z, hinge, 0.0..1.9).spread(0.5));
            let ff_m = part.material_on(ff, finish::stainless(rng, Grain::None));
            let ft = 2.0 * MM;
            part.add(
                ff_m,
                &plate_xz(&rounded_rect(ff_out, 3.0 * MM), &[rounded_rect(ff_in, 2.0 * MM)], h + 2.4 * MM, h + 2.4 * MM + ft, 0.3 * MM),
            );
            part.add(
                ff_m,
                &cylinder(2.0 * MM, -0.4 * ff_out.y, 0.4 * ff_out.y, 0.3 * MM, 16)
                    .transformed(Affine3A::from_translation(hinge) * Affine3A::from_rotation_x(FRAC_PI_2)),
            );
            let torx = part.material_on(ff, finish::black_oxide(rng));
            for z in [-0.3 * ff_out.y, 0.0, 0.3 * ff_out.y] {
                let c = Vec3::new(0.5 * ff_out.x - 5.0 * MM, h + 2.4 * MM + ft, z);
                part.add(torx, &cylinder(3.2 * MM, 0.0, 2.5 * MM, 0.4 * MM, 24).transformed(Affine3A::from_translation(c)));
            }
            part.hull_on(
                ff,
                hull::cuboid(
                    Vec3::new(-0.5 * ff_out.x - 2.0 * MM, h + 1.0 * MM, -0.5 * ff_out.y),
                    Vec3::new(0.5 * ff_out.x, h + 2.4 * MM + ft + 2.5 * MM, 0.5 * ff_out.y),
                ),
            );
            let rail_hinge = Vec3::new(0.5 * outer.x - 1.0 * MM, h + 0.6 * MM, 0.0);
            let rf = part.joint("rail_frame", Joint::revolute("rail_frame", 0, 0, Vec3::NEG_Z, rail_hinge, 0.0..1.4).mimic(0, 0.7, 0.0));
            let rf_m = part.material_on(rf, finish::molded_batch(rng, Vec3::new(0.7, 0.3, 0.05)));
            for sz in [-1.0f32, 1.0] {
                let z0 = sz * (0.5 * p.y + 1.0 * MM);
                let z1 = sz * (0.5 * p.y + 3.5 * MM);
                part.add(
                    rf_m,
                    &cuboid(
                        Vec3::new(-0.5 * outer.x + 2.0 * MM, h, z0.min(z1)),
                        Vec3::new(0.5 * outer.x - 1.0 * MM, h + 2.2 * MM, z0.max(z1)),
                    ),
                );
            }
            part.add(
                rf_m,
                &cuboid(
                    Vec3::new(0.5 * outer.x - 4.0 * MM, h, -0.5 * p.y - 3.5 * MM),
                    Vec3::new(0.5 * outer.x - 1.0 * MM, h + 2.2 * MM, 0.5 * p.y + 3.5 * MM),
                ),
            );
            part.hull_on(
                rf,
                hull::cuboid(
                    Vec3::new(-0.5 * outer.x + 2.0 * MM, h, -0.5 * p.y - 3.5 * MM),
                    Vec3::new(0.5 * outer.x - 1.0 * MM, h + 2.2 * MM, 0.5 * p.y + 3.5 * MM),
                ),
            );
        }
        if self.cover {
            let cover = part.material(finish::molded_batch(rng, Vec3::splat(0.02)));
            part.add(
                cover,
                &rounded_box(
                    Vec3::new(-0.5 * p.x - 2.0 * MM, h - 0.5 * MM, -0.5 * p.y - 2.0 * MM),
                    Vec3::new(0.5 * p.x + 2.0 * MM, h + 1.8 * MM, 0.5 * p.y + 2.0 * MM),
                    1.0 * MM,
                ),
            );
            part.add(
                cover,
                &rounded_box(Vec3::new(-8.0 * MM, h + 1.0 * MM, -8.0 * MM), Vec3::new(8.0 * MM, h + 2.6 * MM, 8.0 * MM), 1.0 * MM),
            );
        }
        part
    }
}

pub fn cpu_socket(rng: &mut Rng) -> Part {
    CpuSocket::sample(rng).build(rng)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CoolerStyle {
    Passive1U,
    Passive2U,
    ColdPlate,
}

#[derive(Clone, Debug)]
pub struct CpuCooler {
    pub style: CoolerStyle,
    pub socket: usize,
    pub footprint: Vec2,
    pub pipes: u32,
    pub captive: bool,
}

impl CpuCooler {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = match rng.below(5) {
            0 | 1 => CoolerStyle::Passive1U,
            2 | 3 => CoolerStyle::Passive2U,
            _ => CoolerStyle::ColdPlate,
        };
        Self::new(style, rng.below(SOCKETS.len()), rng)
    }

    pub fn new(style: CoolerStyle, socket: usize, rng: &mut Rng) -> Self {
        let screws = SOCKETS[socket].screws * MM;
        let footprint = Vec2::new(screws.x + rng.range(&(16.0..30.0)) * MM, screws.y + rng.range(&(24.0..40.0)) * MM);
        Self { style, socket, footprint, pipes: 3 + rng.below(4) as u32, captive: true }
    }

    pub fn screws(&self) -> [Vec3; 4] {
        let s = 0.5 * SOCKETS[self.socket].screws * MM;
        [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].map(|(x, z)| Vec3::new(x * s.x, 0.0, z * s.y))
    }

    fn lug_y(&self) -> f32 {
        if self.style == CoolerStyle::ColdPlate { 6.0 * MM } else { 5.0 * MM + 2.0 * MM }
    }

    pub fn screw_head(&self) -> f32 {
        self.lug_y() + 6.0 * MM
    }

    pub fn cable_exits(&self) -> Vec<CableExit> {
        if self.style != CoolerStyle::ColdPlate {
            return Vec::new();
        }
        let x = 0.22 * (SOCKETS[self.socket].lid.x * MM + 6.0 * MM);
        [-x, x].iter().map(|&x| CableExit::new(Vec3::new(x, 20.0 * MM, 0.0), Vec3::Y, 10.0 * MM)).collect()
    }

    pub fn height(&self) -> f32 {
        match self.style {
            CoolerStyle::Passive1U => 20.0 * MM,
            CoolerStyle::Passive2U => 64.0 * MM,
            CoolerStyle::ColdPlate => 22.0 * MM,
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let row = &SOCKETS[self.socket];
        let base = row.lid * MM + Vec2::splat(6.0 * MM);
        let h = self.height();
        let mut part = Part::new(
            "cpu_cooler",
            match self.style {
                CoolerStyle::Passive1U => format!("1U passive CPU heat sink for {}, {} heat pipes", row.name, self.pipes),
                CoolerStyle::Passive2U => format!("2U passive CPU heat sink for {}, {} heat pipes", row.name, self.pipes),
                CoolerStyle::ColdPlate => format!("Liquid cold plate for {}", row.name),
            },
        );
        let copper = part.material(Material::metal(finish::f0::COPPER * rng.range(&(0.85..1.0)), rng.range(&(0.2..0.35))));
        let screw_m = part.material(finish::black_oxide(rng));
        let spring_m = part.material(finish::zinc_plated(rng));
        let fp = self.footprint;
        let base_t = 5.0 * MM;
        let lug_y = self.lug_y();
        let mut screws = Shape::new();
        let mut springs = Shape::new();
        for s in self.screws() {
            let at = Affine3A::from_translation(s);
            screws.append_at(&cylinder(2.0 * MM, -3.0 * MM, self.screw_head(), 0.2 * MM, 16), at);
            screws.append_at(&cylinder(4.5 * MM, self.screw_head(), self.screw_head() + 4.0 * MM, 0.6 * MM, 24), at);
            springs.append_at(&hollow_sweep(&crate::mesh::helix(3.4 * MM, 1.6 * MM, lug_y, 3.5, 12), 0.45 * MM, 0.0, 6), at);
        }
        if self.captive {
            part.add(screw_m, &screws);
        }
        part.add(spring_m, &springs);
        match self.style {
            CoolerStyle::ColdPlate => {
                part.add(
                    copper,
                    &rounded_box(Vec3::new(-0.5 * base.x, 0.0, -0.5 * base.y), Vec3::new(0.5 * base.x, 8.0 * MM, 0.5 * base.y), 1.0 * MM),
                );
                let cover =
                    part.material(if rng.chance(0.6) { finish::anodized(rng, Some(Vec3::splat(0.03))) } else { finish::nickel(rng) });
                part.add(
                    cover,
                    &rounded_box(
                        Vec3::new(-0.5 * base.x + 3.0 * MM, 7.5 * MM, -0.5 * base.y + 3.0 * MM),
                        Vec3::new(0.5 * base.x - 3.0 * MM, 16.0 * MM, 0.5 * base.y - 3.0 * MM),
                        3.0 * MM,
                    ),
                );
                let span = row.screws * MM + Vec2::splat(12.0 * MM);
                part.add(
                    cover,
                    &plate_xz(
                        &rounded_rect(span, 6.0 * MM),
                        &[rounded_rect(base - Vec2::splat(8.0 * MM), 2.0 * MM)],
                        4.0 * MM,
                        6.0 * MM,
                        0.3 * MM,
                    ),
                );
                let fitting = part.material(finish::nickel(rng));
                for exit in self.cable_exits() {
                    let at = Affine3A::from_translation(Vec3::new(exit.point().x, 0.0, 0.0));
                    part.add(fitting, &cylinder(6.0 * MM, 16.0 * MM, 20.0 * MM, 0.6 * MM, 6).transformed(at));
                    part.add(fitting, &cylinder(3.4 * MM, 20.0 * MM, 28.0 * MM, 0.8 * MM, 16).transformed(at));
                }
                part.hull(hull::cuboid(Vec3::new(-0.5 * span.x, 0.0, -0.5 * span.y), Vec3::new(0.5 * span.x, 22.0 * MM, 0.5 * span.y)));
                let x = 0.22 * base.x + 6.0 * MM;
                part.hull(hull::cuboid(Vec3::new(-x, 16.0 * MM, -6.0 * MM), Vec3::new(x, 28.0 * MM, 6.0 * MM)));
            }
            _ => {
                part.add(copper, &cuboid(Vec3::new(-0.5 * base.x, 0.0, -0.5 * base.y), Vec3::new(0.5 * base.x, base_t, 0.5 * base.y)));
                let alu = part.material(finish::aluminium(rng, Grain::None));
                let span = row.screws * MM + Vec2::splat(12.0 * MM);
                part.add(
                    alu,
                    &plate_xz(
                        &rounded_rect(span, 6.0 * MM),
                        &self.screws().iter().map(|s| circle_at(Vec2::new(s.x, s.z), 2.4 * MM, 16)).collect::<Vec<_>>(),
                        base_t - 0.5 * MM,
                        lug_y,
                        0.3 * MM,
                    ),
                );
                let fin_y0 = lug_y;
                let fins = (fp.x / (1.6 * MM)) as u32;
                let mut stack = Shape::new();
                for k in 0..fins {
                    let x = -0.5 * fp.x + (k as f32 + 0.5) * fp.x / fins as f32;
                    let notched = self.screws().iter().any(|s| (s.x - x).abs() < 5.5 * MM);
                    if notched {
                        stack.append(&cuboid(
                            Vec3::new(x - 0.15 * MM, fin_y0, -0.5 * fp.y + 9.0 * MM),
                            Vec3::new(x + 0.15 * MM, h, 0.5 * fp.y - 9.0 * MM),
                        ));
                        stack.append(&cuboid(
                            Vec3::new(x - 0.15 * MM, lug_y + 11.0 * MM, -0.5 * fp.y),
                            Vec3::new(x + 0.15 * MM, h, 0.5 * fp.y),
                        ));
                    } else {
                        stack.append(&cuboid(Vec3::new(x - 0.15 * MM, fin_y0, -0.5 * fp.y), Vec3::new(x + 0.15 * MM, h, 0.5 * fp.y)));
                    }
                }
                let fin_m = part.material(finish::aluminium(rng, Grain::None));
                part.add(fin_m, &stack);
                part.add(
                    fin_m,
                    &cuboid(Vec3::new(-0.5 * fp.x, h - 0.4 * MM, -0.5 * fp.y + 9.0 * MM), Vec3::new(0.5 * fp.x, h, 0.5 * fp.y - 9.0 * MM)),
                );
                let pipe_r = 3.0 * MM;
                let nickel = part.material(finish::nickel(rng));
                for k in 0..self.pipes {
                    let z = -0.5 * base.y + 6.0 * MM + k as f32 * (base.y - 12.0 * MM) / (self.pipes - 1).max(1) as f32;
                    if self.style == CoolerStyle::Passive2U {
                        let reach = 0.45 * fp.x;
                        let path: Vec<Vec3> = [
                            Vec3::new(-reach, h - 3.0 * MM, z),
                            Vec3::new(-reach, base_t + 8.0 * MM, z),
                            Vec3::new(-reach + 6.0 * MM, base_t + 2.0 * MM, z),
                            Vec3::new(reach - 6.0 * MM, base_t + 2.0 * MM, z),
                            Vec3::new(reach, base_t + 8.0 * MM, z),
                            Vec3::new(reach, h + 1.5 * MM, z),
                        ]
                        .into_iter()
                        .collect();
                        part.add(copper, &crate::mesh::sweep(&path, &crate::mesh::circle(pipe_r, 16), false, true, Vec3::Z));
                        part.add(
                            nickel,
                            &cylinder(pipe_r, h - 0.5 * MM, h + 2.0 * MM, 1.0 * MM, 16)
                                .transformed(Affine3A::from_translation(Vec3::new(-reach, 0.0, z))),
                        );
                    } else {
                        part.add(
                            copper,
                            &cylinder(pipe_r, -0.5 * fp.x + 2.0 * MM, 0.5 * fp.x - 2.0 * MM, 1.0 * MM, 16).transformed(
                                Affine3A::from_translation(Vec3::new(0.0, base_t + 1.0 * MM, z)) * Affine3A::from_rotation_z(-FRAC_PI_2),
                            ),
                        );
                    }
                }
                part.hull(hull::cuboid(
                    Vec3::new(-0.5 * span.x.max(fp.x), 0.0, -0.5 * span.y.max(fp.y)),
                    Vec3::new(0.5 * span.x.max(fp.x), h + 2.0 * MM, 0.5 * span.y.max(fp.y)),
                ));
            }
        }
        part
    }
}

pub fn cpu_cooler(rng: &mut Rng) -> Part {
    CpuCooler::sample(rng).build(rng)
}
