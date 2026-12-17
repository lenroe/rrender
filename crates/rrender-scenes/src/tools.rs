use std::collections::VecDeque;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::str::FromStr;
use std::sync::atomic::{AtomicU32, Ordering};

use glam::{Affine3A, Vec3};
use image::codecs::jpeg::JpegEncoder;
use rrender::{Camera, InstanceId, Scene};
use rrender_industrial::assembly::AssemblyKind;
use rrender_industrial::text::glyph5x7;
use rrender_industrial::{Kind, Part, assemblies, check};
use rrender_model::articulation::Links;
use rrender_model::{Aabb, Rng};

#[derive(Debug, PartialEq, Eq)]
pub struct UsageError(pub String);

impl std::fmt::Display for UsageError {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for UsageError {}

fn misuse<T>(message: String) -> Result<T, UsageError> {
    Err(UsageError(message))
}

pub fn run(usage: &str, main: impl FnOnce() -> Result<(), Box<dyn std::error::Error>>) -> ExitCode {
    if std::env::args().skip(1).any(|a| a == "--help" || a == "-h") {
        println!("{usage}");
        return ExitCode::SUCCESS;
    }
    match main() {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) if e.is::<UsageError>() => {
            eprintln!("{e}\nusage: {usage}");
            ExitCode::from(2)
        }
        Err(e) => {
            eprintln!("{e}");
            ExitCode::FAILURE
        }
    }
}

pub struct Args {
    positional: VecDeque<String>,
    values: Vec<(String, String)>,
    switches: Vec<String>,
}

impl Args {
    pub fn from_env(valued: &[&str], switches: &[&str]) -> Result<Self, UsageError> {
        Self::parse(std::env::args().skip(1), valued, switches)
    }

    pub fn parse(args: impl IntoIterator<Item = String>, valued: &[&str], switches: &[&str]) -> Result<Self, UsageError> {
        let mut parsed = Self { positional: VecDeque::new(), values: Vec::new(), switches: Vec::new() };
        let mut args = args.into_iter();
        while let Some(arg) = args.next() {
            let Some(name) = arg.strip_prefix("--") else {
                parsed.positional.push_back(arg);
                continue;
            };
            if valued.contains(&name) {
                let Some(value) = args.next() else { return misuse(format!("--{name} needs a value")) };
                parsed.values.push((name.to_string(), value));
            } else if switches.contains(&name) {
                parsed.switches.push(name.to_string());
            } else {
                return misuse(format!("unknown option --{name}"));
            }
        }
        Ok(parsed)
    }

    pub fn text(&self, name: &str) -> Option<&str> {
        self.values.iter().rev().find(|(n, _)| n == name).map(|(_, v)| v.as_str())
    }

    pub fn optional<T: FromStr>(&self, name: &str) -> Result<Option<T>, UsageError> {
        self.text(name).map(|v| read(&format!("--{name}"), v)).transpose()
    }

    pub fn get<T: FromStr>(&self, name: &str, default: T) -> Result<T, UsageError> {
        Ok(self.optional(name)?.unwrap_or(default))
    }

    pub fn has(&self, name: &str) -> bool {
        self.switches.iter().any(|n| n == name)
    }

    pub fn peek(&self) -> Option<&str> {
        self.positional.front().map(String::as_str)
    }

    pub fn next_text(&mut self) -> Option<String> {
        self.positional.pop_front()
    }

    pub fn required(&mut self, what: &str) -> Result<String, UsageError> {
        self.next_text().map_or_else(|| misuse(format!("{what} is missing")), Ok)
    }

    pub fn next<T: FromStr>(&mut self, what: &str, default: T) -> Result<T, UsageError> {
        self.next_text().map_or(Ok(default), |v| read(what, &v))
    }

    pub fn rest(&mut self) -> Vec<String> {
        self.positional.drain(..).collect()
    }

    pub fn finish(&self) -> Result<(), UsageError> {
        self.positional.front().map_or(Ok(()), |extra| misuse(format!("unexpected argument {extra:?}")))
    }
}

fn read<T: FromStr>(what: &str, value: &str) -> Result<T, UsageError> {
    value.parse().map_or_else(|_| misuse(format!("{what}: cannot read {value:?}")), Ok)
}

pub fn image_size(text: &str) -> Result<(u32, u32), UsageError> {
    let size = text.split_once('x').and_then(|(w, h)| Some((w.parse().ok()?, h.parse().ok()?)));
    size.filter(|&(w, h)| w > 0 && h > 0).map_or_else(|| misuse(format!("{text:?} is not a size like 1280x720")), Ok)
}

pub fn fnv1a(bytes: impl IntoIterator<Item = u8>) -> u64 {
    bytes.into_iter().fold(0xcbf2_9ce4_8422_2325, |h, b| (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3))
}

pub struct ScratchDir(PathBuf);

impl ScratchDir {
    pub fn new(name: &str) -> std::io::Result<Self> {
        Self::inside(&std::env::temp_dir(), name)
    }

    pub fn inside(parent: &Path, name: &str) -> std::io::Result<Self> {
        static NEXT: AtomicU32 = AtomicU32::new(0);
        std::fs::create_dir_all(parent)?;
        loop {
            let k = NEXT.fetch_add(1, Ordering::Relaxed);
            let dir = parent.join(format!("rrender-{name}-{}-{k}", std::process::id()));
            match std::fs::create_dir(&dir) {
                Ok(()) => return Ok(Self(dir)),
                Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => {}
                Err(e) => return Err(e),
            }
        }
    }

    pub fn path(&self) -> &Path {
        &self.0
    }
}

impl Drop for ScratchDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

#[derive(Clone, Copy)]
pub enum Source {
    Part(&'static Kind),
    Assembly(&'static AssemblyKind),
}

impl Source {
    pub fn resolve(target: &str) -> Option<Vec<Source>> {
        let parts = |kinds: &'static [Kind]| kinds.iter().map(Source::Part).collect();
        let groups = |kinds: &'static [AssemblyKind]| kinds.iter().map(Source::Assembly).collect();
        match target {
            "all" => Some(rrender_industrial::kinds().map(Source::Part).chain(assemblies::kinds().map(Source::Assembly)).collect()),
            "parts" => Some(rrender_industrial::kinds().map(Source::Part).collect()),
            "assemblies" => Some(assemblies::kinds().map(Source::Assembly).collect()),
            _ => rrender_industrial::family(target)
                .map(parts)
                .or_else(|| rrender_industrial::find(target).map(|k| vec![Source::Part(k)]))
                .or_else(|| assemblies::family(target).map(groups))
                .or_else(|| assemblies::find(target).map(|k| vec![Source::Assembly(k)])),
        }
    }

    pub fn name(&self) -> &'static str {
        match self {
            Source::Part(k) => k.name,
            Source::Assembly(k) => k.name,
        }
    }

    pub fn description(&self) -> &'static str {
        match self {
            Source::Part(k) => k.description,
            Source::Assembly(k) => k.description,
        }
    }

    pub fn is_assembly(&self) -> bool {
        matches!(self, Source::Assembly(_))
    }

    pub fn generate(&self, rng: &mut Rng) -> Part {
        match self {
            Source::Part(k) => k.generate(rng),
            Source::Assembly(k) => {
                let a = k.generate(rng);
                a.build(&a.complete()).part
            }
        }
    }

    pub fn complete(&self, variant: u64) -> Part {
        match self {
            Source::Part(k) => check::part_variant(k, variant),
            Source::Assembly(k) => {
                let a = check::assembly_variant(k, variant);
                a.build(&a.complete()).part
            }
        }
    }

    pub fn mixed(&self, variant: u64) -> Part {
        match self {
            Source::Assembly(k) if !variant.is_multiple_of(2) => {
                let a = check::assembly_variant(k, variant);
                a.build(&a.partial(&mut Rng::new(variant))).part
            }
            _ => self.complete(variant),
        }
    }

    pub fn default_variants(&self) -> u64 {
        match self {
            Source::Part(_) => check::VARIANTS,
            Source::Assembly(_) => check::ASSEMBLY_VARIANTS,
        }
    }

    pub fn inspect(&self, variants: u64) -> (Vec<Part>, Vec<String>) {
        match self {
            Source::Part(k) => {
                let parts: Vec<Part> = (0..variants).map(|v| check::part_variant(k, v)).collect();
                let problems = check::kind_problems(k, &parts);
                (parts, problems)
            }
            Source::Assembly(k) => {
                let all: Vec<_> = (0..variants).map(|v| check::assembly_variant(k, v)).collect();
                let problems = check::assembly_kind_problems(k, &all);
                (all.iter().map(|a| a.build(&a.complete()).part).collect(), problems)
            }
        }
    }
}

pub fn size_text(part: &Part) -> String {
    let b = part.bounds();
    let s = (b.max - b.min) * 1000.0;
    format!("{:.1}x{:.1}x{:.1} mm", s.x, s.y, s.z)
}

const JPEG_QUALITY: u8 = 88;

pub fn save_rgba(path: impl AsRef<Path>, rgba: &[u8], width: u32, height: u32) -> image::ImageResult<()> {
    if path.as_ref().extension().is_none_or(|e| e != "jpg") {
        return image::save_buffer(path, rgba, width, height, image::ColorType::Rgba8);
    }
    let rgb: Vec<u8> = rgba.as_chunks::<4>().0.iter().flat_map(|&[r, g, b, _]| [r, g, b]).collect();
    let file = std::io::BufWriter::new(std::fs::File::create(path)?);
    JpegEncoder::new_with_quality(file, JPEG_QUALITY).encode(&rgb, width, height, image::ExtendedColorType::Rgb8)
}

pub struct Canvas {
    width: u32,
    height: u32,
    rgba: Vec<u8>,
}

impl Canvas {
    pub fn new(width: u32, height: u32, background: u8) -> Self {
        Self { width, height, rgba: vec![background; (width * height * 4) as usize] }
    }

    pub fn paste(&mut self, x: u32, y: u32, width: u32, rgba: &[u8]) {
        let row = (width * 4) as usize;
        for (k, source) in rgba.chunks_exact(row).enumerate() {
            let at = (((y + k as u32) * self.width + x) * 4) as usize;
            self.rgba[at..at + row].copy_from_slice(source);
        }
    }

    pub fn label(&mut self, x: u32, y: u32, scale: u32, text: &str) {
        let advance = 6 * scale;
        let columns = (self.width.saturating_sub(x) / advance) as usize;
        let shown: Vec<char> = text.chars().take(columns).map(|c| if c == '×' { 'X' } else { c.to_ascii_uppercase() }).collect();
        let (band_w, band_h) = (shown.len() as u32 * advance + 2 * scale, 9 * scale);
        self.rect(x, y, band_w, band_h, [0, 0, 0]);
        for (k, &c) in shown.iter().enumerate() {
            for (row, bits) in glyph5x7(c).into_iter().enumerate() {
                for column in 0..5u32 {
                    if bits & (0x10 >> column) != 0 {
                        self.rect(
                            x + scale + k as u32 * advance + column * scale,
                            y + scale + row as u32 * scale,
                            scale,
                            scale,
                            [255, 255, 255],
                        );
                    }
                }
            }
        }
    }

    fn rect(&mut self, x: u32, y: u32, width: u32, height: u32, color: [u8; 3]) {
        for py in y..(y + height).min(self.height) {
            for px in x..(x + width).min(self.width) {
                let at = ((py * self.width + px) * 4) as usize;
                self.rgba[at..at + 4].copy_from_slice(&[color[0], color[1], color[2], 255]);
            }
        }
    }

    pub fn save(&self, path: impl AsRef<Path>) -> image::ImageResult<()> {
        if let Some(dir) = path.as_ref().parent() {
            std::fs::create_dir_all(dir)?;
        }
        save_rgba(path, &self.rgba, self.width, self.height)
    }
}

pub struct TileGrid {
    pub canvas: Canvas,
    pub columns: u32,
    tile: (u32, u32),
}

impl TileGrid {
    pub fn square(tiles: u32, tile: (u32, u32)) -> Self {
        let columns = ((tiles as f32).sqrt().ceil() as u32).max(1);
        Self { canvas: Canvas::new(columns * tile.0, tiles.div_ceil(columns) * tile.1, 0), columns, tile }
    }

    pub fn paste(&mut self, t: u32, rgba: &[u8]) {
        let (x, y) = self.corner(t);
        self.canvas.paste(x, y, self.tile.0, rgba);
    }

    pub fn corner(&self, t: u32) -> (u32, u32) {
        ((t % self.columns) * self.tile.0, (t / self.columns) * self.tile.1)
    }
}

pub fn part_poses(links: Option<&Links>, q: &[f32], parts: usize) -> Vec<Affine3A> {
    match links {
        Some(l) => {
            let transforms = l.articulation.link_transforms(q);
            (0..parts).map(|i| transforms[l.of_part[i]]).collect()
        }
        None => vec![Affine3A::IDENTITY; parts],
    }
}

pub fn posed_bounds(scene: &Scene, instances: &[InstanceId], poses: &[Affine3A]) -> Aabb {
    instances
        .iter()
        .zip(poses)
        .fold(Aabb::EMPTY, |b, (&p, t)| b.union(scene.mesh_bounds(scene.instance(p).mesh).transform(&(*t * scene.instance(p).local))))
}

pub fn framed(bounds: Aabb, toward: Vec3, up: Vec3, vfov: f32, (width, height): (u32, u32), margin: f32) -> Camera {
    let center = bounds.center();
    let right = up.cross(toward).normalize();
    let top = toward.cross(right);
    let (half, aspect) = ((0.5 * vfov).tan(), width as f32 / height as f32);
    let mut distance = 1e-3f32;
    for corner in 0..8 {
        let at = Vec3::new(
            if corner & 1 == 0 { bounds.min.x } else { bounds.max.x },
            if corner & 2 == 0 { bounds.min.y } else { bounds.max.y },
            if corner & 4 == 0 { bounds.min.z } else { bounds.max.z },
        ) - center;
        distance = distance.max(at.dot(toward) + margin * (at.dot(right).abs() / aspect).max(at.dot(top).abs()) / half);
    }
    Camera::look_at(center + toward * distance, center, up, vfov, width, height)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn args(args: &[&str]) -> Result<Args, UsageError> {
        Args::parse(args.iter().map(|s| s.to_string()), &["tiles"], &["review"])
    }

    #[test]
    fn options_are_read_by_name_and_mistakes_are_errors() {
        let mut a = args(&["fork", "--tiles", "4", "--review"]).unwrap();
        assert_eq!(a.get("tiles", 16u32), Ok(4));
        assert_eq!(a.get("spp", 64u32), Ok(64));
        assert_eq!(a.optional::<u32>("spp"), Ok(None));
        assert!(a.has("review"));
        assert_eq!(a.next_text().as_deref(), Some("fork"));
        assert_eq!(a.finish(), Ok(()));
        assert!(args(&["--oops"]).is_err());
        assert!(args(&["--tiles"]).is_err());
        assert!(args(&["--tiles", "many"]).unwrap().get("tiles", 1u32).is_err());
    }

    #[test]
    fn positional_arguments_are_read_in_order_and_never_fall_back() {
        let mut a = args(&["5", "out/mydata"]).unwrap();
        assert_eq!(a.next("scenes", 1u32), Ok(5));
        assert_eq!(a.peek(), Some("out/mydata"));
        assert!(a.next("images", 10u32).is_err(), "a path is not a number of images");
        let mut a = args(&["5"]).unwrap();
        assert_eq!((a.next("scenes", 1u32), a.next("images", 10u32)), (Ok(5), Ok(10)));
        assert!(a.required("out").is_err());
        assert!(args(&["a", "b"]).unwrap().finish().is_err());
        assert_eq!(image_size("640x480"), Ok((640, 480)));
        assert!(image_size("640").is_err() && image_size("0x480").is_err());
    }

    #[test]
    fn scratch_directories_are_new_and_removed_when_dropped() {
        let (a, b) = (ScratchDir::new("tools").unwrap(), ScratchDir::new("tools").unwrap());
        assert!(a.path().is_dir() && b.path().is_dir() && a.path() != b.path());
        let kept = a.path().to_path_buf();
        std::fs::write(kept.join("file"), "x").unwrap();
        drop(a);
        assert!(!kept.exists() && b.path().is_dir());
    }

    #[test]
    fn a_framed_view_holds_the_whole_box() {
        let b = Aabb { min: Vec3::new(-0.1, 0.0, -0.01), max: Vec3::new(0.1, 0.02, 0.01) };
        for (toward, up, size) in
            [(Vec3::Z, Vec3::Y, (64, 64)), (Vec3::Y, Vec3::NEG_Z, (64, 64)), (Vec3::new(0.6, 0.53, 0.6), Vec3::Y, (160, 90))]
        {
            let toward = toward.normalize();
            let camera = framed(b, toward, up, 0.3, size, 1.1);
            for corner in 0..8 {
                let at = Vec3::new(
                    if corner & 1 == 0 { b.min.x } else { b.max.x },
                    if corner & 2 == 0 { b.min.y } else { b.max.y },
                    if corner & 4 == 0 { b.min.z } else { b.max.z },
                );
                let pixel = camera.project(at).expect("in front of the camera");
                assert!((0.0..size.0 as f32).contains(&pixel.x) && (0.0..size.1 as f32).contains(&pixel.y), "{toward} {at}: {pixel}");
            }
        }
    }

    #[test]
    fn a_grid_of_no_tiles_is_empty() {
        let grid = TileGrid::square(0, (8, 8));
        assert_eq!((grid.columns, grid.corner(0)), (1, (0, 0)));
    }

    #[test]
    fn sources_resolve_by_kind_family_and_group() {
        assert_eq!(Source::resolve("fork").unwrap().len(), 1);
        assert!(Source::resolve("cutlery").unwrap().len() > 1);
        assert!(Source::resolve("trays").is_some() || Source::resolve("parts_tray").is_some());
        assert!(Source::resolve("all").unwrap().len() > Source::resolve("parts").unwrap().len());
        assert!(Source::resolve("nonsense").is_none());
    }

    #[test]
    fn a_label_draws_its_text_and_stays_on_the_canvas() {
        let mut canvas = Canvas::new(40, 10, 128);
        canvas.label(0, 0, 1, "HELLO WORLD THAT DOES NOT FIT");
        let pixel = |x: u32, y: u32, c: &Canvas| c.rgba[((y * c.width + x) * 4) as usize];
        assert!((0..40).any(|x| (0..9).any(|y| pixel(x, y, &canvas) == 255)));
        assert!((0..40).any(|x| (0..9).any(|y| pixel(x, y, &canvas) == 0)));
        assert_eq!(pixel(0, 9, &canvas), 128);
    }
}
