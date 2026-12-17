use std::f32::consts::FRAC_PI_2;

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Material;
use rrender_model::Rng;
use rrender_model::Symmetry;

use super::{
    SheetFinish, Touch, barcode, black_plastic, board_green, epoxy, gold, honeycomb, label, light_pipe, matrix_code, solder_mask, srgb,
    status_color,
};
use crate::finish::{self, Grain};
use crate::hole::{Block, Bore, Feature};
use crate::mesh::{Corner, cuboid, cylinder, prism, rect, rounded, rounded_box, rounded_rect};
use crate::metric::{MM, Metric};
use crate::text::Canvas;
use crate::text::code;
use crate::{Joint, Part, hull};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DriveForm {
    Lff,
    Sff,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Media {
    Hdd,
    Ssd,
    Nvme,
}

#[derive(Clone, Debug)]
pub struct DiskDrive {
    pub form: DriveForm,
    pub media: Media,
    pub height: f32,
    pub sas: bool,
    pub sealed: bool,
    pub capacity: u32,
    pub label: (Vec3, Vec3),
    pub case: Option<Vec3>,
    pub model: String,
}

impl DiskDrive {
    pub fn sample(rng: &mut Rng) -> Self {
        match rng.below(4) {
            0 | 1 => Self::lff(rng),
            2 => Self::sff(Media::Hdd, rng),
            _ => Self::sff(Media::Ssd, rng),
        }
    }

    pub fn lff(rng: &mut Rng) -> Self {
        let capacity = *rng.choose(&[1000, 2000, 4000, 8000, 10000, 12000, 14000, 16000, 18000, 20000, 22000, 24000]);
        Self::with(DriveForm::Lff, Media::Hdd, 26.1 * MM, capacity, rng)
    }

    pub fn sff(media: Media, rng: &mut Rng) -> Self {
        let (height, capacity) = match media {
            Media::Hdd => (*rng.choose(&[9.5, 15.0, 15.0]), *rng.choose(&[600, 900, 1200, 1800, 2400])),
            Media::Ssd => (*rng.choose(&[7.0, 7.0, 15.0]), *rng.choose(&[480, 960, 1920, 3840, 7680])),
            Media::Nvme => (*rng.choose(&[7.0, 15.0, 15.0]), *rng.choose(&[1600, 3200, 3840, 6400, 7680, 15360, 30720])),
        };
        Self::with(DriveForm::Sff, media, height * MM, capacity, rng)
    }

    fn with(form: DriveForm, media: Media, height: f32, capacity: u32, rng: &mut Rng) -> Self {
        let label = match rng.below(6) {
            0..=2 => (Vec3::splat(0.82), Vec3::splat(0.02)),
            3 => (Vec3::splat(0.5), Vec3::splat(0.01)),
            4 => (Vec3::new(0.02, 0.05, 0.16), Vec3::splat(0.8)),
            _ => (Vec3::splat(0.03), Vec3::splat(0.75)),
        };
        let case = match media {
            Media::Hdd => None,
            _ => *rng.choose(&[None, None, Some(Vec3::splat(0.02)), Some(Vec3::splat(0.12)), Some(Vec3::new(0.03, 0.04, 0.08))]),
        };
        let sas = media != Media::Nvme && rng.chance(0.45);
        let sealed = media == Media::Hdd && form == DriveForm::Lff && capacity >= 10000 && rng.chance(0.8);
        let model = format!("{}-{}", code(rng, 2, 4), code(rng, 1, 3));
        Self { form, media, height, sas, sealed, capacity, label, case, model }
    }

    pub fn size(&self) -> Vec3 {
        match self.form {
            DriveForm::Lff => Vec3::new(101.6 * MM, self.height, 147.0 * MM),
            DriveForm::Sff => Vec3::new(69.85 * MM, self.height, 100.45 * MM),
        }
    }

    pub fn side_holes(&self) -> Vec<Vec3> {
        let w = 0.5 * self.size().x;
        let (y, zs): (f32, &[f32]) = match self.form {
            DriveForm::Lff => (6.35, &[28.5, 70.1, 130.1]),
            DriveForm::Sff if self.height < 9.0 * MM => (0.0, &[]),
            DriveForm::Sff => (3.0, &[14.0, 90.6]),
        };
        [-w, w].iter().flat_map(|&x| zs.iter().map(move |&z| Vec3::new(x, y * MM, -z * MM))).collect()
    }

    pub fn bottom_holes(&self) -> Vec<Vec3> {
        let (x, zs): (f32, &[f32]) = match self.form {
            DriveForm::Lff => (47.625, &[41.28, 85.73, 117.48]),
            DriveForm::Sff => (30.86, &[9.4, 86.0]),
        };
        [-x, x].iter().flat_map(|&x| zs.iter().map(move |&z| Vec3::new(x * MM, 0.0, -z * MM))).collect()
    }

    pub fn thread(&self) -> &'static Metric {
        if self.form == DriveForm::Lff { Metric::unified("6-32") } else { Metric::of(3.0) }
    }

    pub fn connector(&self) -> Vec3 {
        let s = self.size();
        let y = if self.form == DriveForm::Lff { 4.0 * MM } else { (0.5 * s.y).min(4.2 * MM) };
        Vec3::new(0.5 * s.x - if self.form == DriveForm::Lff { 30.0 * MM } else { 23.0 * MM }, y, -s.z)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        drive_part(self, rng)
    }
}

pub fn disk_drive(rng: &mut Rng) -> Part {
    DiskDrive::sample(rng).build(rng)
}

pub fn u2_ssd(rng: &mut Rng) -> Part {
    DiskDrive::sff(Media::Nvme, rng).build(rng)
}

fn capacity_text(gb: u32) -> String {
    if gb >= 1000 && gb.is_multiple_of(1000) {
        format!("{}TB", gb / 1000)
    } else if gb >= 1000 {
        format!("{}.{}TB", gb / 1000, (gb % 1000) / 100)
    } else {
        format!("{gb}GB")
    }
}

fn drive_part(s: &DiskDrive, rng: &mut Rng) -> Part {
    let size = s.size();
    let (w, h, l) = (size.x, size.y, size.z);
    let form = if s.form == DriveForm::Lff { "3.5\"" } else { "2.5\"" };
    let (what, iface) = match s.media {
        Media::Hdd => ("HDD", if s.sas { "SAS 12Gb/s" } else { "SATA 6Gb/s" }),
        Media::Ssd => ("SSD", if s.sas { "SAS 12Gb/s" } else { "SATA 6Gb/s" }),
        Media::Nvme => ("U.2 NVMe SSD", "PCIe x4"),
    };
    let mut part = Part::new(
        if s.media == Media::Nvme { "u2_ssd" } else { "disk_drive" },
        format!(
            "{form} {what} {}, {iface}, {} mm{}",
            capacity_text(s.capacity),
            crate::metric::decimal(h / MM, 1),
            if s.sealed { ", helium sealed" } else { "" }
        ),
    );
    let lid_t = match s.media {
        Media::Hdd => 0.8 * MM,
        Media::Nvme if h > 10.0 * MM => h - 9.0 * MM,
        _ => 0.0,
    };
    let finned = lid_t > 0.0 && s.media == Media::Nvme;
    let base_top = h - lid_t;

    let mut base = Block::between(Vec3::new(-0.5 * w, 0.0, -l), Vec3::new(0.5 * w, base_top, 0.0), 0.5 * MM);
    let hole = Bore::blind(0.5 * s.thread().d * MM * 0.85, 4.0 * MM, 0.3 * MM);
    for p in s.side_holes() {
        base.bore(if p.x > 0.0 { 0 } else { 1 }, p, &hole);
    }
    for p in s.bottom_holes() {
        base.bore(3, p, &hole);
    }
    let plug = s.connector();
    let (plug_w, plug_h) = (if s.form == DriveForm::Lff { 36.0 * MM } else { 34.0 * MM }, 5.8 * MM);
    let plug_c = Vec2::new(plug.x, plug.y.max(0.5 * plug_h + 0.8 * MM).min(base_top - 0.5 * plug_h - 0.8 * MM));
    let face = |b: &Block, p: Vec2| b.at(5, Vec3::new(p.x, p.y, -l));
    let (a0, a1) =
        (face(&base, plug_c - Vec2::new(0.5 * plug_w, 0.5 * plug_h)), face(&base, plug_c + Vec2::new(0.5 * plug_w, 0.5 * plug_h)));
    base.add(5, Feature::pocket(&rect(a0.min(a1), a0.max(a1)), 6.0 * MM, 0.0));
    let board = (s.media == Media::Hdd).then(|| {
        let margin = if s.form == DriveForm::Lff { 9.0 * MM } else { 5.0 * MM };
        let (z0, z1) = (-l + 10.0 * MM, -l + 0.62 * l);
        (Vec2::new(-0.5 * w + margin, z0), Vec2::new(0.5 * w - margin, z1))
    });
    if let Some((lo, hi)) = board {
        let (b0, b1) = (base.at(3, Vec3::new(lo.x, 0.0, lo.y)), base.at(3, Vec3::new(hi.x, 0.0, hi.y)));
        base.add(
            3,
            Feature::pocket(&rounded_rect(b1 - b0, 1.5 * MM).iter().map(|p| *p + 0.5 * (b0 + b1)).collect::<Vec<_>>(), 2.6 * MM, 0.5 * MM),
        );
    }
    if lid_t == 0.0 {
        let outline = rounded_rect(Vec2::new(w, l) - Vec2::splat(3.0 * MM), 2.0 * MM);
        base.add(2, Feature::pocket(&outline.iter().map(|p| Vec2::new(p.x, p.y)).collect::<Vec<_>>(), 0.3 * MM, 0.0));
    }
    let base_m = match (s.media, s.case) {
        (Media::Hdd, _) => finish::cast_aluminium(rng),
        (_, None) => finish::blasted_aluminium(rng),
        (_, Some(c)) => finish::anodized(rng, Some(c)),
    };
    let base_slot = part.material(base_m);
    part.add(base_slot, &base.shape());

    let lid_slot = match s.media {
        Media::Hdd => part.material(finish::stainless(rng, Grain::None)),
        _ => base_slot,
    };
    let inset = 0.6 * MM;
    match s.media {
        Media::Hdd => {
            let outline = rounded_rect(Vec2::new(w - 2.0 * inset, l - 2.0 * inset), 2.5 * MM);
            let lid = crate::mesh::plate_xz(&outline, &[], base_top - 0.05 * MM, h, 0.2 * MM)
                .transformed(Affine3A::from_translation(Vec3::new(0.0, 0.0, -0.5 * l)));
            part.add(lid_slot, &lid);
            if !s.sealed {
                let head = part.material(finish::zinc_plated(rng));
                let recess = part.material(Material::plastic(Vec3::splat(0.03), 0.6));
                let r = if s.form == DriveForm::Lff { 2.4 * MM } else { 2.0 * MM };
                let (ex, ez) = (0.5 * w - 4.0 * MM, 4.0 * MM);
                let mut spots = vec![Vec2::new(-ex, -ez), Vec2::new(ex, -ez), Vec2::new(-ex, -l + ez), Vec2::new(ex, -l + ez)];
                if s.form == DriveForm::Lff {
                    spots.extend([Vec2::new(-ex, -0.5 * l), Vec2::new(ex, -0.45 * l)]);
                }
                for p in spots {
                    part.add(
                        head,
                        &cylinder(r, h - 0.4 * MM, h + 0.2 * MM, 0.2 * MM, 24)
                            .transformed(Affine3A::from_translation(Vec3::new(p.x, 0.0, p.y))),
                    );
                    part.add(
                        recess,
                        &cylinder(0.45 * r, h + 0.2 * MM, h + 0.22 * MM, 0.0, 12)
                            .transformed(Affine3A::from_translation(Vec3::new(p.x, 0.0, p.y))),
                    );
                }
            } else {
                let seam = part.material(finish::stainless(rng, Grain::None));
                let outline = rounded_rect(Vec2::new(w - 5.0 * MM, l - 5.0 * MM), 3.0 * MM);
                part.add(
                    seam,
                    &crate::mesh::plate_xz(&outline, &[], h - 0.1 * MM, h + 0.25 * MM, 0.2 * MM)
                        .transformed(Affine3A::from_translation(Vec3::new(0.0, 0.0, -0.5 * l))),
                );
            }
        }
        _ if !finned => {}
        _ => {
            part.add(
                lid_slot,
                &cuboid(
                    Vec3::new(-0.5 * w + 0.3 * MM, base_top - 0.2 * MM, -l + 0.3 * MM),
                    Vec3::new(0.5 * w - 0.3 * MM, base_top + 0.8 * MM, -0.3 * MM),
                ),
            );
            let fins = ((w - 6.0 * MM) / (2.6 * MM)) as u32;
            let pitch = (w - 6.0 * MM) / fins as f32;
            for k in 0..=fins {
                let x = -0.5 * w + 3.0 * MM + k as f32 * pitch;
                part.add(lid_slot, &cuboid(Vec3::new(x - 0.5 * MM, base_top, -l + 4.0 * MM), Vec3::new(x + 0.5 * MM, h, -0.36 * l)));
            }
        }
    }

    if let Some((lo, hi)) = board {
        let mask = if rng.chance(0.6) { Vec3::splat(0.015) } else { board_green(rng) };
        let pcb = part.material(solder_mask(rng, mask));
        part.add(
            pcb,
            &cuboid(Vec3::new(lo.x + 0.4 * MM, 1.0 * MM, lo.y + 0.4 * MM), Vec3::new(hi.x - 0.4 * MM, 2.2 * MM, hi.y - 0.4 * MM)),
        );
        let chips = part.material(epoxy(rng));
        let n = 2 + rng.below(3);
        for k in 0..n {
            let c = Vec2::new(lo.x + (hi.x - lo.x) * (k as f32 + 0.5) / n as f32, lo.y + (hi.y - lo.y) * rng.range(&(0.3..0.7)));
            let half = Vec2::new(rng.range(&(3.0..7.0)), rng.range(&(3.0..7.0))) * MM;
            part.add(chips, &cuboid(Vec3::new(c.x - half.x, 0.4 * MM, c.y - half.y), Vec3::new(c.x + half.x, 1.0 * MM, c.y + half.y)));
        }
    }

    let shroud = part.material(black_plastic(rng));
    let contacts = part.material(gold());
    let segments: Vec<(f32, f32, u32)> = if s.sas || s.media == Media::Nvme {
        vec![(-0.5 * plug_w + 0.4 * MM, 0.5 * plug_w - 0.4 * MM, 29)]
    } else {
        let split = -0.5 * plug_w + 11.0 * MM;
        vec![(-0.5 * plug_w + 0.4 * MM, split - 0.8 * MM, 7), (split + 0.8 * MM, 0.5 * plug_w - 0.4 * MM, 15)]
    };
    for (x0, x1, pins) in segments {
        let (x0, x1) = (plug_c.x + x0, plug_c.x + x1);
        let (y0, y1) = (plug_c.y - 0.5 * plug_h + 0.3 * MM, plug_c.y + 0.5 * plug_h - 0.3 * MM);
        let wall = 0.7 * MM;
        part.add(shroud, &cuboid(Vec3::new(x0, y0, -l - 0.0), Vec3::new(x1, y0 + wall, -l + 5.5 * MM)));
        part.add(shroud, &cuboid(Vec3::new(x0, y1 - wall, -l), Vec3::new(x1, y1, -l + 5.5 * MM)));
        part.add(shroud, &cuboid(Vec3::new(x0, y0, -l), Vec3::new(x0 + wall, y1, -l + 5.5 * MM)));
        part.add(shroud, &cuboid(Vec3::new(x1 - wall, y0, -l), Vec3::new(x1, y1, -l + 5.5 * MM)));
        part.add(shroud, &cuboid(Vec3::new(x0, y0, -l + 4.5 * MM), Vec3::new(x1, y1, -l + 5.5 * MM)));
        let ty = 0.5 * (y0 + y1);
        part.add(
            shroud,
            &cuboid(Vec3::new(x0 + 1.4 * MM, ty - 0.6 * MM, -l + 0.6 * MM), Vec3::new(x1 - 1.4 * MM, ty + 0.6 * MM, -l + 4.6 * MM)),
        );
        let pitch = (x1 - x0 - 3.2 * MM) / pins as f32;
        let both = if s.media == Media::Nvme { [true, false].as_slice() } else { [true].as_slice() };
        for &up in both {
            for k in 0..pins {
                let x = x0 + 1.6 * MM + (k as f32 + 0.5) * pitch;
                let (c0, c1) = if up { (ty + 0.6 * MM, ty + 0.66 * MM) } else { (ty - 0.66 * MM, ty - 0.6 * MM) };
                part.add(contacts, &cuboid(Vec3::new(x - 0.3 * pitch, c0, -l + 0.8 * MM), Vec3::new(x + 0.3 * pitch, c1, -l + 4.0 * MM)));
            }
        }
    }

    let (lw, ll) = match (s.media, s.form) {
        (Media::Hdd, DriveForm::Lff) => (w - 16.0 * MM, 0.68 * l),
        (Media::Hdd, DriveForm::Sff) => (w - 14.0 * MM, 0.72 * l),
        (Media::Nvme, _) if finned => (w - 8.0 * MM, 0.3 * l),
        _ => (w - 10.0 * MM, 0.6 * l),
    };
    let top = match s.media {
        Media::Hdd => h + if s.sealed { 0.25 * MM } else { 0.0 },
        _ if finned => base_top + 0.8 * MM,
        _ => h - 0.3 * MM,
    };
    let z_front = if finned { -2.5 * MM } else { -0.5 * (l - ll) };
    let canvas = drive_label(s, rng, lw, ll);
    let at = Affine3A::from_cols(Vec3::X.into(), Vec3::NEG_Z.into(), Vec3::Y.into(), Vec3::new(-0.5 * lw, top, z_front).into());
    label(&mut part, &canvas, Vec2::new(lw, ll), at, 0.35);

    part.hull(hull::cuboid(Vec3::new(-0.5 * w, 0.0, -l), Vec3::new(0.5 * w, h, 0.0)));
    part
}

fn drive_label(s: &DiskDrive, rng: &mut Rng, w: f32, h: f32) -> Canvas {
    let px = (5.0 / MM).min(560.0 / w.max(h)) * MM;
    let (tw, th) = ((w / MM * px) as i32, (h / MM * px) as i32);
    let (ground, ink) = (srgb(s.label.0), srgb(s.label.1));
    let mut c = Canvas::new(tw as u32, th as u32, ground);
    let m = (2.0 * px) as i32;
    let band = (th as f32 * 0.16) as i32;
    c.rect(m, th - m - band, tw - m, th - m, ink, true);
    c.text(0.3 * tw as f32, (th - m - band / 2) as f32, 0.6 * band as f32, 0.5 * tw as f32, &capacity_text(s.capacity), ground);
    let kind = match s.media {
        Media::Hdd => "HDD",
        Media::Ssd => "SSD",
        Media::Nvme => "NVME",
    };
    c.text(0.78 * tw as f32, (th - m - band / 2) as f32, 0.4 * band as f32, 0.35 * tw as f32, kind, ground);
    let sp = ((th as f32 / 90.0).max(1.0)) as i32;
    let mut y = th - m - band - 7 * sp;
    let lines = [
        format!("MODEL {}", s.model),
        format!("S/N {}", code(rng, 2, 8)),
        format!("FW {}  DATE {}-{:02}", code(rng, 1, 3), 2019 + rng.below(7), 1 + rng.below(12)),
        format!("{}V {}.{}A", if s.form == DriveForm::Lff { "12" } else { "5" }, rng.below(2), 3 + rng.below(6)),
    ];
    for line in &lines {
        if y < m + th / 3 {
            break;
        }
        c.small_text(m + sp, y, sp, line, ink);
        y -= 7 * sp;
    }
    let code_h = (th / 4).min(tw / 3);
    barcode(&mut c, rng, m, m, tw / 2, code_h / 2, ink);
    barcode(&mut c, rng, m, m + code_h / 2 + sp * 2, tw / 2, code_h / 3, ink);
    matrix_code(&mut c, rng, tw - m - code_h, m, code_h, ink);
    for k in 0..3 {
        let x = tw / 2 + m + k * (code_h / 2 + sp);
        c.frame(x, m + code_h / 2, x + code_h / 3, m + code_h / 2 + code_h / 3, sp.max(1), ink);
    }
    c
}

#[derive(Clone, Debug)]
pub struct E1sSsd {
    pub thickness: f32,
    pub latch: Vec3,
    pub capacity: u32,
}

impl E1sSsd {
    pub fn sample(rng: &mut Rng) -> Self {
        let thickness = *rng.choose(&[5.9, 9.5, 15.0, 15.0, 25.0]) * MM;
        let latch = if rng.chance(0.75) { Touch::HotSwap.color() } else { Vec3::splat(0.02) };
        Self { thickness, latch, capacity: *rng.choose(&[1920, 3840, 7680, 15360]) }
    }

    pub fn size(&self) -> Vec3 {
        Vec3::new(31.5 * MM, self.thickness, 118.75 * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let size = self.size();
        let (w, t, l) = (size.x, size.y, size.z);
        let case_l = 111.49 * MM;
        let mut part =
            Part::new("e1s_ssd", format!("E1.S NVMe SSD {}, {} mm", capacity_text(self.capacity), crate::metric::decimal(t / MM, 1)));
        let case =
            part.material(if rng.chance(0.6) { finish::blasted_aluminium(rng) } else { finish::anodized(rng, Some(Vec3::splat(0.03))) });
        let board_y = (0.5 * t).min(2.0 * MM);
        let green = board_green(rng);
        let pcb = part.material(solder_mask(rng, green));
        part.add(
            pcb,
            &cuboid(
                Vec3::new(-0.5 * w + 1.0 * MM, board_y - 0.4 * MM, -l),
                Vec3::new(0.5 * w - 1.0 * MM, board_y + 0.4 * MM, -case_l + 1.0 * MM),
            ),
        );
        let fingers = part.material(gold());
        let n = 28;
        for k in 0..n {
            let x = -0.5 * w + 4.0 * MM + (k as f32 + 0.5) * (w - 8.0 * MM) / n as f32;
            for (y0, y1) in [(board_y + 0.4 * MM, board_y + 0.43 * MM), (board_y - 0.43 * MM, board_y - 0.4 * MM)] {
                part.add(fingers, &cuboid(Vec3::new(x - 0.25 * MM, y0, -l + 0.4 * MM), Vec3::new(x + 0.25 * MM, y1, -l + 4.6 * MM)));
            }
        }
        let body_t = t.min(9.5 * MM);
        part.add(case, &rounded_box(Vec3::new(-0.5 * w, 0.0, -case_l), Vec3::new(0.5 * w, body_t, -6.0 * MM), 0.6 * MM));
        if t > 10.0 * MM {
            let fins = 8;
            for k in 0..fins {
                let x = -0.5 * w + 1.5 * MM + (k as f32 + 0.5) * (w - 3.0 * MM) / fins as f32;
                part.add(
                    case,
                    &cuboid(Vec3::new(x - 0.5 * MM, body_t - 0.2 * MM, -case_l + 2.0 * MM), Vec3::new(x + 0.5 * MM, t, -8.0 * MM)),
                );
            }
        }
        let latch = part.material(finish::molded_batch(rng, self.latch));
        let ht = t.min(9.5 * MM);
        part.add(latch, &rounded_box(Vec3::new(-0.5 * w, 0.2 * MM, -7.0 * MM), Vec3::new(0.5 * w, ht - 0.2 * MM, 0.0), 1.0 * MM));
        part.add(
            latch,
            &rounded_box(
                Vec3::new(-0.5 * w + 4.0 * MM, 0.5 * ht - 1.2 * MM, -2.0 * MM),
                Vec3::new(0.5 * w - 9.0 * MM, 0.5 * ht + 1.2 * MM, 3.0 * MM),
                1.0 * MM,
            ),
        );
        let (color, lit) = (status_color(rng), rng.chance(0.5));
        let pipe = part.material(light_pipe(rng, color, lit));
        part.add(
            pipe,
            &cylinder(1.0 * MM, 0.0, 0.6 * MM, 0.2 * MM, 16).transformed(
                Affine3A::from_translation(Vec3::new(0.5 * w - 4.5 * MM, 0.5 * ht, 0.0)) * Affine3A::from_rotation_x(FRAC_PI_2),
            ),
        );
        let mut canvas = Canvas::new(240, 64, srgb(Vec3::splat(0.85)));
        canvas.text(70.0, 44.0, 14.0, 120.0, &capacity_text(self.capacity), [10, 10, 10]);
        barcode(&mut canvas, rng, 8, 6, 140, 18, [10, 10, 10]);
        matrix_code(&mut canvas, rng, 175, 4, 56, [10, 10, 10]);
        let (lw, ll) = (w - 4.0 * MM, 60.0 * MM);
        let at =
            Affine3A::from_cols(Vec3::NEG_X.into(), Vec3::NEG_Z.into(), Vec3::NEG_Y.into(), Vec3::new(0.5 * lw, 0.0, -20.0 * MM).into());
        label(&mut part, &canvas, Vec2::new(lw, ll), at, 0.4);
        part.hull(hull::cuboid(Vec3::new(-0.5 * w, 0.0, -l), Vec3::new(0.5 * w, t, 3.0 * MM)));
        part
    }
}

pub fn e1s_ssd(rng: &mut Rng) -> Part {
    E1sSsd::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct M2Ssd {
    pub length: f32,
    pub nand: u32,
    pub dram: bool,
    pub heatsink: bool,
    pub mask: Vec3,
    pub capacity: u32,
}

impl M2Ssd {
    pub fn sample(rng: &mut Rng) -> Self {
        let length = *rng.choose(&[42.0, 60.0, 80.0, 80.0, 80.0, 110.0]) * MM;
        Self::new(length, rng)
    }

    pub fn new(length: f32, rng: &mut Rng) -> Self {
        let room = ((length - 22.0 * MM) / (14.0 * MM)).floor().max(1.0) as u32;
        let nand = (1 + rng.below(room.min(4) as usize) as u32).max(1);
        let mask = if rng.chance(0.6) { Vec3::splat(0.012) } else { board_green(rng) };
        Self {
            length,
            nand,
            dram: length >= 80.0 * MM && rng.chance(0.6),
            heatsink: rng.chance(0.25),
            mask,
            capacity: *rng.choose(&[480, 960, 1920, 3840]),
        }
    }

    pub fn mount(&self) -> Vec3 {
        Vec3::new(self.length, 0.0, 0.0)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let (l, w, t) = (self.length, 22.0 * MM, 0.8 * MM);
        let mut part = Part::new(
            "m2_ssd",
            format!("M.2 22{:.0} NVMe SSD {}{}", l / MM, capacity_text(self.capacity), if self.heatsink { ", heat sink" } else { "" }),
        );
        let pcb = part.material(solder_mask(rng, self.mask));
        let key = Vec2::new(0.0, -5.25 * MM);
        let mut outline = vec![
            Vec2::new(0.0, -0.5 * w + 0.5 * MM),
            Vec2::new(0.0, key.y - 0.6 * MM),
            Vec2::new(4.0 * MM, key.y - 0.6 * MM),
            Vec2::new(4.0 * MM, key.y + 0.6 * MM),
            Vec2::new(0.0, key.y + 0.6 * MM),
            Vec2::new(0.0, 0.5 * w - 0.5 * MM),
            Vec2::new(0.5 * MM, 0.5 * w),
            Vec2::new(l - 1.0 * MM, 0.5 * w),
            Vec2::new(l, 0.5 * w - 1.0 * MM),
        ];
        outline.extend(crate::mesh::arc(Vec2::new(l, 0.0), 1.75 * MM, FRAC_PI_2, 1.5 * std::f32::consts::PI, 8));
        outline.extend([Vec2::new(l, -0.5 * w + 1.0 * MM), Vec2::new(l - 1.0 * MM, -0.5 * w), Vec2::new(0.5 * MM, -0.5 * w)]);
        let board = prism(&outline, &[], 0.0, t, 0.0).transformed(Affine3A::from_cols(
            Vec3::X.into(),
            Vec3::Z.into(),
            Vec3::NEG_Y.into(),
            Vec3::ZERO.into(),
        ));
        part.add(pcb, &board.transformed(Affine3A::from_translation(Vec3::new(0.0, t, 0.0))));
        let fingers = part.material(gold());
        for k in 0..37 {
            let z = -0.5 * w + 1.4 * MM + k as f32 * 0.5 * MM;
            if (z - key.y).abs() < 1.0 * MM {
                continue;
            }
            for (y0, y1) in [(t, t + 0.03 * MM), (-0.03 * MM, 0.0)] {
                part.add(fingers, &cuboid(Vec3::new(0.3 * MM, y0, z - 0.17 * MM), Vec3::new(3.0 * MM, y1, z + 0.17 * MM)));
            }
        }
        let chips = part.material(epoxy(rng));
        let mut x = 5.5 * MM;
        let mut boxes = vec![(x, 8.5 * MM, 8.5 * MM, 1.1 * MM)];
        x += 9.5 * MM;
        if self.dram {
            boxes.push((x, 8.0 * MM, 10.0 * MM, 1.0 * MM));
            x += 9.0 * MM;
        }
        let nand_l = ((l - x - 4.0 * MM) / self.nand as f32).min(16.0 * MM);
        for _ in 0..self.nand {
            boxes.push((x, nand_l - 1.0 * MM, 13.0 * MM, 1.2 * MM));
            x += nand_l;
        }
        for &(x0, len, wid, ht) in &boxes {
            part.add(chips, &cuboid(Vec3::new(x0, t, -0.5 * wid), Vec3::new(x0 + len, t + ht, 0.5 * wid)));
        }
        let passives = part.material(Material::plastic(Vec3::new(0.45, 0.33, 0.2), 0.5));
        for _ in 0..12 {
            let (px, pz) = (rng.range(&(5.0 * MM..l - 3.0 * MM)), rng.range(&(-10.0 * MM..10.0 * MM)));
            if pz.abs() < 7.0 * MM {
                continue;
            }
            part.add(passives, &cuboid(Vec3::new(px, t, pz), Vec3::new(px + 1.0 * MM, t + 0.5 * MM, pz + 0.5 * MM)));
        }
        let top = t + 1.25 * MM;
        if self.heatsink {
            let sink = part.material(finish::anodized(rng, Some(Vec3::splat(0.03))));
            let (x0, x1) = (5.0 * MM, l - 3.0 * MM);
            part.add(sink, &cuboid(Vec3::new(x0, top, -0.5 * w + 0.5 * MM), Vec3::new(x1, top + 1.5 * MM, 0.5 * w - 0.5 * MM)));
            for k in 0..9 {
                let z = -0.5 * w + 1.5 * MM + k as f32 * (w - 3.0 * MM) / 8.0;
                part.add(sink, &cuboid(Vec3::new(x0, top + 1.4 * MM, z - 0.5 * MM), Vec3::new(x1, top + 4.5 * MM, z + 0.5 * MM)));
            }
        } else {
            let (lw, ll) = (w - 2.0 * MM, l - 10.0 * MM);
            let mut canvas =
                Canvas::new((ll / MM * 6.0) as u32, (lw / MM * 6.0) as u32, srgb(Vec3::splat(if rng.chance(0.5) { 0.02 } else { 0.8 })));
            let ink = if canvas.pixel(0, 0)[0] > 100 { [10, 10, 10] } else { [220, 220, 220] };
            let (cw, ch) = (canvas.w as f32, canvas.h as f32);
            canvas.text(0.3 * cw, 0.7 * ch, 0.22 * ch, 0.5 * cw, &capacity_text(self.capacity), ink);
            canvas.small_text(6, (0.35 * ch) as i32, 2, &format!("NVME {}", code(rng, 2, 6)), ink);
            matrix_code(&mut canvas, rng, (cw - 0.6 * ch) as i32, (0.2 * ch) as i32, (0.55 * ch) as i32, ink);
            barcode(&mut canvas, rng, 6, 6, (0.5 * cw) as i32, (0.2 * ch) as i32, ink);
            let at = Affine3A::from_cols(Vec3::X.into(), Vec3::NEG_Z.into(), Vec3::Y.into(), Vec3::new(5.0 * MM, top, 0.5 * lw).into());
            label(&mut part, &canvas, Vec2::new(ll, lw), at, 0.4);
        }
        part.hull(hull::cuboid(Vec3::new(0.0, 0.0, -0.5 * w), Vec3::new(l, if self.heatsink { top + 4.5 * MM } else { top }, 0.5 * w)));
        part
    }
}

pub fn m2_ssd(rng: &mut Rng) -> Part {
    M2Ssd::sample(rng).build(rng)
}

#[derive(Clone, Debug)]
pub struct DriveCarrier {
    pub form: DriveForm,
    pub drive_height: f32,
    pub touch: Touch,
    pub honeycomb: bool,
    pub steel_rails: bool,
    pub color: Vec3,
    pub lit: bool,
}

impl DriveCarrier {
    pub fn sample(rng: &mut Rng) -> Self {
        let form = if rng.chance(0.55) { DriveForm::Sff } else { DriveForm::Lff };
        Self::new(form, rng)
    }

    pub fn new(form: DriveForm, rng: &mut Rng) -> Self {
        Self {
            form,
            drive_height: if form == DriveForm::Lff { 26.1 * MM } else { 15.0 * MM },
            touch: if rng.chance(0.8) { Touch::HotSwap } else { Touch::ColdSwap },
            honeycomb: rng.chance(0.6),
            steel_rails: rng.chance(0.5),
            color: if rng.chance(0.8) { Vec3::splat(0.02) } else { Vec3::new(0.28, 0.29, 0.3) },
            lit: rng.chance(0.4),
        }
    }

    pub fn size(&self) -> Vec3 {
        match self.form {
            DriveForm::Lff => Vec3::new(105.0 * MM, self.drive_height + 1.6 * MM, 175.0 * MM),
            DriveForm::Sff => Vec3::new(76.0 * MM, self.drive_height + 1.4 * MM, 124.0 * MM),
        }
    }

    fn front(&self) -> f32 {
        if self.form == DriveForm::Lff { 24.0 * MM } else { 20.0 * MM }
    }

    pub fn drive_at(&self) -> Affine3A {
        Affine3A::from_translation(Vec3::new(0.0, 0.8 * MM, -self.front()))
    }

    pub fn pivot(&self) -> Vec3 {
        let s = self.size();
        Vec3::new(-0.5 * s.x + 3.5 * MM, 0.5 * s.y, -3.5 * MM)
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let s = self.size();
        let (w, h, l) = (s.x, s.y, s.z);
        let f = self.front();
        let mut part = Part::new(
            "drive_carrier",
            format!(
                "{} hot-swap drive carrier, {} rails, {} lever",
                if self.form == DriveForm::Lff { "3.5\"" } else { "2.5\"" },
                if self.steel_rails { "steel" } else { "plastic" },
                if self.honeycomb { "honeycomb" } else { "slotted" }
            ),
        );
        let body = part.material(finish::molded_batch(rng, self.color));
        part.add(body, &rounded_box(Vec3::new(-0.5 * w, 0.0, -f), Vec3::new(0.5 * w, h, -6.5 * MM), 0.8 * MM));
        let rail = part.material(if self.steel_rails { SheetFinish::Zinc.material(rng) } else { black_plastic(rng) });
        let rt = if self.steel_rails { 0.8 * MM } else { 1.6 * MM };
        let rail_h = (0.55 * h).min(12.0 * MM);
        let drive_w = if self.form == DriveForm::Lff { 101.6 * MM } else { 69.85 * MM };
        let gap = 0.5 * (w - drive_w);
        for side in [-1.0f32, 1.0] {
            let x0 = side * 0.5 * w;
            let x1 = side * (0.5 * w - gap.min(rt + 0.3 * MM));
            let (lo, hi) = (x0.min(x1), x0.max(x1));
            part.add(rail, &cuboid(Vec3::new(lo, 0.0, -l), Vec3::new(hi, rail_h, -f + 0.5 * MM)));
            let inner = side * (0.5 * drive_w - 7.0 * MM);
            let (a, b) = (inner.min(x1), inner.max(x1));
            part.add(rail, &cuboid(Vec3::new(a, 0.0, -l), Vec3::new(b, rt, -f + 0.5 * MM)));
            let pin = part.material(finish::zinc_plated(rng));
            let ys = if self.form == DriveForm::Lff { 6.35 * MM } else { 3.0 * MM };
            let zs: &[f32] = if self.form == DriveForm::Lff { &[28.5, 130.1] } else { &[14.0, 90.6] };
            for &z in zs {
                let at = Affine3A::from_translation(Vec3::new(side * 0.5 * drive_w, 0.8 * MM + ys, -f - z * MM))
                    * Affine3A::from_rotation_z(side * FRAC_PI_2);
                part.add(pin, &cylinder(1.3 * MM, -0.2 * MM, gap + 0.2 * MM, 0.2 * MM, 16).transformed(at));
            }
        }
        part.add(rail, &cuboid(Vec3::new(-0.5 * w, 0.0, -l), Vec3::new(0.5 * w, rt.max(1.0 * MM), -l + 6.0 * MM)));

        let (color, lit) = (status_color(rng), self.lit && rng.chance(0.4));
        let pipes = (part.material(light_pipe(rng, Vec3::new(0.1, 0.9, 0.15), self.lit)), part.material(light_pipe(rng, color, lit)));
        for (k, slot) in [pipes.0, pipes.1].into_iter().enumerate() {
            let y = h * (0.3 + 0.4 * k as f32);
            let at = Affine3A::from_translation(Vec3::new(-0.5 * w + 2.2 * MM, y, -6.6 * MM)) * Affine3A::from_rotation_x(FRAC_PI_2);
            part.add(slot, &cylinder(1.0 * MM, -6.0 * MM, 0.0, 0.2 * MM, 12).transformed(at));
        }
        part.hull(hull::cuboid(Vec3::new(-0.5 * w, 0.0, -l), Vec3::new(0.5 * w, h, -6.5 * MM)));

        let pivot = self.pivot();
        let lever = part.joint("lever", Joint::revolute("lever", 0, 0, Vec3::NEG_Y, pivot, 0.0..1.75).spread(0.6));
        let lever_m = part.material_on(lever, finish::molded_batch(rng, self.color));
        let (x0, x1) = (-0.5 * w + 5.0 * MM, 0.5 * w - 0.4 * MM);
        let (y0, y1) = (0.4 * MM, h - 0.4 * MM);
        let face_t = 1.8 * MM;
        let tab_w = if self.form == DriveForm::Lff { 22.0 * MM } else { 16.0 * MM };
        let grille_lo = Vec2::new(x0 + 3.0 * MM, y0 + 1.8 * MM);
        let grille_hi = Vec2::new(x1 - tab_w - 2.0 * MM, y1 - 1.8 * MM);
        let outline =
            rounded(&[Vec2::new(x0, y0), Vec2::new(x1, y0), Vec2::new(x1, y1), Vec2::new(x0, y1)], &[Corner::Fillet(1.0 * MM); 4], true);
        let opening = rect(grille_lo, grille_hi);
        let face = prism(&outline, &[opening], -face_t - 0.3 * MM, 0.0, 0.3 * MM);
        part.add(lever_m, &face);
        if self.honeycomb {
            part.add(lever_m, &honeycomb(grille_lo, grille_hi, 3.2 * MM, 0.7 * MM, -face_t, -0.6 * MM));
        } else {
            let n = ((grille_hi.x - grille_lo.x) / (3.0 * MM)) as u32;
            for k in 0..=n {
                let x = grille_lo.x + k as f32 * (grille_hi.x - grille_lo.x) / n as f32;
                part.add(
                    lever_m,
                    &cuboid(
                        Vec3::new(x - 0.5 * MM, grille_lo.y - 0.2 * MM, -face_t),
                        Vec3::new(x + 0.5 * MM, grille_hi.y + 0.2 * MM, -0.6 * MM),
                    ),
                );
            }
        }
        part.add(
            lever_m,
            &cuboid(Vec3::new(pivot.x - 2.5 * MM, y0 + 1.0 * MM, -6.5 * MM), Vec3::new(x0 + 3.0 * MM, y1 - 1.0 * MM, -face_t)),
        );
        part.add(
            lever_m,
            &cylinder(2.5 * MM, y0 + 1.0 * MM, y1 - 1.0 * MM, 0.3 * MM, 16)
                .transformed(Affine3A::from_translation(Vec3::new(pivot.x, 0.0, pivot.z))),
        );
        part.add(lever_m, &cuboid(Vec3::new(x1 - 3.0 * MM, y0 + 1.5 * MM, -6.4 * MM), Vec3::new(x1, y1 - 1.5 * MM, -face_t)));
        let tab = part.material_on(lever, self.touch.material(rng));
        part.add(tab, &rounded_box(Vec3::new(x1 - tab_w, y0, -face_t - 0.6 * MM), Vec3::new(x1, y1, 0.6 * MM), 1.0 * MM));
        part.hull_on(lever, hull::cuboid(Vec3::new(pivot.x - 2.5 * MM, y0, -6.5 * MM), Vec3::new(x1, y1, 0.6 * MM)));

        let button_m = part.material_on(lever, self.touch.material(rng));
        let bw = (0.45 * tab_w).min(8.0 * MM);
        let bc = Vec2::new(x1 - 0.5 * tab_w, 0.5 * (y0 + y1));
        let bh = (0.55 * (y1 - y0)).min(10.0 * MM);
        part.add(
            button_m,
            &rounded_box(Vec3::new(bc.x - 0.5 * bw, bc.y - 0.5 * bh, -MM), Vec3::new(bc.x + 0.5 * bw, bc.y + 0.5 * bh, 1.4 * MM), 0.8 * MM),
        );
        part.symmetry(Symmetry::none());
        part
    }

    pub fn flange(&self) -> f32 {
        if self.steel_rails { 0.8 * MM } else { 1.6 * MM }
    }

    pub fn screws(&self, drive: &DiskDrive) -> Vec<Vec3> {
        let at = self.drive_at();
        drive.bottom_holes().iter().map(|&p| at.transform_point3(p) * Vec3::new(1.0, 0.0, 1.0)).collect()
    }
}

pub fn drive_carrier(rng: &mut Rng) -> Part {
    DriveCarrier::sample(rng).build(rng)
}
