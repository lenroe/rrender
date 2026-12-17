use std::collections::HashMap;
use std::f32::consts::TAU;
use std::ops::Range;
use std::path::{Path, PathBuf};
use std::sync::{Arc, LazyLock, Mutex};

use glam::Vec3;

use rrender::scene::{Environment, HdrImage, MaterialId, Scene};
use rrender::{Error, Result};
use rrender_model::{FinishLayer, Material, Rng, Texture, TextureId};

struct Decoded {
    files: HashMap<PathBuf, (Arc<Texture>, u64)>,
    bytes: usize,
    budget: usize,
    clock: u64,
}

static DECODED: LazyLock<Mutex<Decoded>> =
    LazyLock::new(|| Mutex::new(Decoded { files: HashMap::new(), bytes: 0, budget: DEFAULT_TEXTURE_CACHE_BUDGET, clock: 0 }));

const DEFAULT_TEXTURE_CACHE_BUDGET: usize = 512 << 20;

pub const ASSETS: &str = "third_party";

pub fn assets_dir() -> PathBuf {
    let here = std::env::current_dir().unwrap_or_default();
    assets_above(&here).unwrap_or_else(|| PathBuf::from(ASSETS))
}

fn assets_above(dir: &Path) -> Option<PathBuf> {
    dir.ancestors().map(|d| d.join(ASSETS)).find(|d| d.is_dir())
}

impl Decoded {
    fn evict(&mut self) {
        while self.bytes > self.budget {
            let Some(oldest) = self.files.iter().min_by_key(|(_, (_, used))| *used).map(|(p, _)| p.clone()) else { break };
            let (t, _) = self.files.remove(&oldest).expect("listed");
            self.bytes -= t.data.len();
        }
    }
}

fn load_texture(path: &Path) -> Result<Texture> {
    shared_texture(path).map(|t| Texture::clone(&t))
}

pub(crate) fn shared_texture(path: &Path) -> Result<Arc<Texture>> {
    {
        let mut d = DECODED.lock().unwrap_or_else(|e| e.into_inner());
        d.clock += 1;
        let now = d.clock;
        if let Some((t, used)) = d.files.get_mut(path) {
            *used = now;
            return Ok(t.clone());
        }
    }
    let t = Arc::new(Texture::load(path)?);
    let mut d = DECODED.lock().unwrap_or_else(|e| e.into_inner());
    if t.data.len() <= d.budget {
        let now = d.clock;
        if let Some((old, _)) = d.files.insert(path.to_path_buf(), (t.clone(), now)) {
            d.bytes -= old.data.len();
        }
        d.bytes += t.data.len();
        d.evict();
    }
    Ok(t)
}

pub struct HdriLibrary {
    files: Vec<PathBuf>,
    cache: Vec<(usize, Arc<HdrImage>, f32)>,
    pub cache_size: usize,
}

impl HdriLibrary {
    pub fn open(dir: impl AsRef<Path>) -> Result<Self> {
        let files = list(dir.as_ref(), |p| p.extension().is_some_and(|e| e.eq_ignore_ascii_case("hdr")))?;
        Ok(Self { files, cache: Vec::new(), cache_size: 8 })
    }

    pub fn sample(&mut self, rng: &mut Rng) -> Result<(Arc<HdrImage>, f32)> {
        let i = rng.below(self.files.len());
        if let Some(k) = self.cache.iter().position(|(j, _, _)| *j == i) {
            let hit = self.cache.remove(k);
            self.cache.push(hit.clone());
            return Ok((hit.1, hit.2));
        }
        let image = Arc::new(HdrImage::load(&self.files[i])?);
        let irradiance = image.upward_irradiance();
        if self.cache.len() >= self.cache_size.max(1) {
            self.cache.remove(0);
        }
        self.cache.push((i, image.clone(), irradiance));
        Ok((image, irradiance))
    }

    pub fn apply(&mut self, scene: &mut Scene, irradiance: &Range<f32>, rng: &mut Rng) -> Result<f32> {
        let (image, own) = self.sample(rng)?;
        let target = rng.log_range(irradiance);
        scene.set_environment(Environment::Hdri { image, intensity: target / own.max(1e-6), rotation: rng.f32() * TAU });
        Ok(target)
    }
}

pub struct TextureLibrary {
    sets: Vec<PathBuf>,
    loaded: HashMap<usize, (MaterialId, f32)>,
}

impl TextureLibrary {
    pub fn open(dir: impl AsRef<Path>) -> Result<Self> {
        let sets = list(dir.as_ref(), |p| p.is_dir() && find_map(p, "diff").is_some())?;
        Ok(Self { sets, loaded: HashMap::new() })
    }

    pub fn forget(&mut self, checkpoint: rrender::Checkpoint) {
        self.loaded.retain(|_, (m, _)| (m.0 as usize) < checkpoint.materials());
    }

    pub fn sample(&mut self, scene: &mut Scene, rng: &mut Rng) -> Result<(MaterialId, f32)> {
        let i = rng.below(self.sets.len());
        self.load(scene, i)
    }

    pub fn sample_named(&mut self, scene: &mut Scene, names: &[&str], rng: &mut Rng) -> Result<Option<(MaterialId, f32)>> {
        let matching: Vec<usize> = (0..self.sets.len())
            .filter(|&i| self.sets[i].file_name().is_some_and(|f| names.iter().any(|n| f.to_string_lossy() == *n)))
            .collect();
        if matching.is_empty() {
            return Ok(None);
        }
        let i = matching[rng.below(matching.len())];
        self.load(scene, i).map(Some)
    }

    fn load(&mut self, scene: &mut Scene, i: usize) -> Result<(MaterialId, f32)> {
        if let Some(&m) = self.loaded.get(&i) {
            return Ok(m);
        }
        let dir = &self.sets[i];
        let mut load =
            |name| -> Result<Option<TextureId>> { find_map(dir, name).map(|p| scene.add_texture(load_texture(&p)?)).transpose() };
        let base = load("diff")?;
        let arm = load("arm")?;
        let normal = load("nor_gl")?;
        let mut material = Material {
            base_color_texture: base,
            normal_texture: normal,
            metallic_roughness_texture: arm,
            ..Material::plastic(Vec3::ONE, 0.6)
        };
        if arm.is_some() {
            (material.roughness, material.metallic) = (1.0, 1.0);
        }
        let m = scene.add_material(material);
        let width = std::fs::read_to_string(dir.join("info.json")).ok().and_then(|s| first_dimension_mm(&s)).map_or(1.5, |mm| mm / 1000.0);
        self.loaded.insert(i, (m, width));
        Ok((m, width))
    }
}

fn first_dimension_mm(json: &str) -> Option<f32> {
    let rest = &json[json.find("\"dimensions_mm\"")?..];
    let rest = &rest[rest.find('[')? + 1..];
    let end = rest.find([',', ']'])?;
    rest[..end].trim().parse().ok().filter(|&mm: &f32| mm > 0.0)
}

#[derive(Clone, Debug)]
pub struct FinishLibrary {
    prints: Vec<PathBuf>,
    grime: Vec<PathBuf>,
    loaded: Arc<Mutex<HashMap<PathBuf, TextureId>>>,
}

impl FinishLibrary {
    pub fn open(dir: impl AsRef<Path>) -> Result<Self> {
        let all = list(dir.as_ref(), |p| p.is_dir() && find_map(p, "mask").is_some())?;
        let is_print = |p: &PathBuf| {
            p.file_name().is_some_and(|n| n.to_string_lossy().starts_with("Fingerprints") || n.to_string_lossy().starts_with("Smear"))
        };
        let (prints, grime) = all.into_iter().partition(is_print);
        Ok(Self { prints, grime, loaded: Arc::default() })
    }

    pub fn forget(&mut self, checkpoint: rrender::Checkpoint) {
        self.loaded().retain(|_, t| (t.0 as usize) < checkpoint.textures());
    }

    fn loaded(&self) -> std::sync::MutexGuard<'_, HashMap<PathBuf, TextureId>> {
        self.loaded.lock().unwrap_or_else(std::sync::PoisonError::into_inner)
    }

    pub fn prints(&mut self, scene: &mut Scene, amount: f32, rng: &mut Rng) -> Result<Option<FinishLayer>> {
        let Some(t) = self.pick(scene, true, rng)? else { return Ok(None) };
        Ok(Some(FinishLayer::prints(t, amount).scale(rng.log_range(&(0.05..0.2)))))
    }

    pub fn grime(&mut self, scene: &mut Scene, amount: f32, rng: &mut Rng) -> Result<Option<FinishLayer>> {
        let Some(t) = self.pick(scene, false, rng)? else { return Ok(None) };
        Ok(Some(FinishLayer::grime(t, amount).scale(rng.log_range(&(0.1..0.4)))))
    }

    fn pick(&mut self, scene: &mut Scene, prints: bool, rng: &mut Rng) -> Result<Option<TextureId>> {
        let dirs = if prints { &self.prints } else { &self.grime };
        if dirs.is_empty() {
            return Ok(None);
        }
        let dir = dirs[rng.below(dirs.len())].clone();
        if let Some(&t) = self.loaded().get(&dir) {
            return Ok(Some(t));
        }
        let path = find_map(&dir, "mask").expect("checked when opened");
        let t = scene.add_texture(load_texture(&path)?)?;
        self.loaded().insert(dir, t);
        Ok(Some(t))
    }
}

fn list(dir: &Path, keep: impl Fn(&Path) -> bool) -> Result<Vec<PathBuf>> {
    let mut out: Vec<PathBuf> = std::fs::read_dir(dir)?.filter_map(|e| Some(e.ok()?.path())).filter(|p| keep(p)).collect();
    out.sort();
    if out.is_empty() {
        return Err(Error::InvalidInput(format!("no assets in {}", dir.display())));
    }
    Ok(out)
}

fn find_map(dir: &Path, name: &str) -> Option<PathBuf> {
    ["png", "jpg", "jpeg"].iter().map(|e| dir.join(format!("{name}.{e}"))).find(|p| p.exists())
}

const YCBV_OBJECTS: [&str; 21] = [
    "002_master_chef_can",
    "003_cracker_box",
    "004_sugar_box",
    "005_tomato_soup_can",
    "006_mustard_bottle",
    "007_tuna_fish_can",
    "008_pudding_box",
    "009_gelatin_box",
    "010_potted_meat_can",
    "011_banana",
    "019_pitcher_base",
    "021_bleach_cleanser",
    "024_bowl",
    "025_mug",
    "035_power_drill",
    "036_wood_block",
    "037_scissors",
    "040_large_marker",
    "051_large_clamp",
    "052_extra_large_clamp",
    "061_foam_brick",
];

const GSO_FIRST_ID: u32 = 22;

#[derive(Clone, Debug, PartialEq)]
pub struct ObjectEntry {
    pub obj_id: u32,
    pub name: String,
    pub path: PathBuf,
    pub size: Option<f32>,
}

#[derive(Clone, Debug, Default)]
pub struct ObjectLibrary {
    pub entries: Vec<ObjectEntry>,
}

impl ObjectLibrary {
    pub fn ycbv(dir: impl AsRef<Path>) -> Self {
        let entries = YCBV_OBJECTS
            .iter()
            .enumerate()
            .map(|(k, name)| ObjectEntry {
                obj_id: k as u32 + 1,
                name: name.to_string(),
                path: dir.as_ref().join(name).join("google_16k/textured.obj"),
                size: None,
            })
            .filter(|e| e.path.exists())
            .collect();
        Self { entries }
    }

    pub fn gso(dir: impl AsRef<Path>) -> Self {
        let dir = dir.as_ref();
        let Ok(index) = std::fs::read_to_string(dir.join("index.json")) else { return Self::default() };
        let mut entries: Vec<ObjectEntry> = parse_index(&index)
            .into_iter()
            .map(|(name, i)| ObjectEntry { obj_id: GSO_FIRST_ID + i, path: dir.join(&name).join("model.obj"), name, size: None })
            .filter(|e| e.path.exists())
            .collect();
        entries.sort_by_key(|e| e.obj_id);
        Self { entries }
    }

    pub fn objaverse(dir: impl AsRef<Path>) -> Self {
        let entries = crate::objaverse::accepted(dir.as_ref())
            .into_iter()
            .map(|(obj_id, name, path, size)| ObjectEntry { obj_id, name, path, size: Some(size) })
            .collect();
        Self { entries }
    }

    pub fn ycbv_and_gso(assets: impl AsRef<Path>) -> Self {
        let mut lib = Self::ycbv(assets.as_ref().join("ycb"));
        lib.entries.extend(Self::gso(assets.as_ref().join("gso")).entries);
        lib
    }

    pub fn discover(assets: impl AsRef<Path>) -> Self {
        let mut lib = Self::ycbv_and_gso(assets.as_ref());
        lib.entries.extend(Self::objaverse(assets.as_ref().join("objaverse")).entries);
        lib
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    pub fn sample(&self, n: usize, rng: &mut Rng) -> Vec<ObjectEntry> {
        let mut order: Vec<usize> = (0..self.entries.len()).collect();
        rng.shuffle(&mut order);
        order.truncate(n);
        order.sort_unstable();
        order.into_iter().map(|i| self.entries[i].clone()).collect()
    }
}

fn parse_index(json: &str) -> Vec<(String, u32)> {
    json.split(',')
        .filter_map(|item| {
            let (key, value) = item.split_once(':')?;
            let name = key.trim().trim_start_matches('{').trim().trim_matches('"');
            let index = value.trim().trim_end_matches('}').trim().parse().ok()?;
            (!name.is_empty()).then(|| (name.to_string(), index))
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn assets_are_found_from_a_folder_below_them() {
        let root = crate::tools::ScratchDir::new("assets").unwrap();
        let (assets, deep) = (root.path().join(ASSETS), root.path().join("crates/some/src"));
        std::fs::create_dir_all(&deep).unwrap();
        assert_eq!(assets_above(&deep).filter(|d| d.starts_with(root.path())), None);
        std::fs::create_dir_all(&assets).unwrap();
        assert_eq!(assets_above(&deep), Some(assets.clone()));
        assert_eq!(assets_above(root.path()), Some(assets));
    }

    #[test]
    fn copies_of_a_finish_library_load_a_mask_once() {
        let root = crate::tools::ScratchDir::new("finishes").unwrap();
        let dir = root.path().join("Fingerprints001");
        std::fs::create_dir_all(&dir).unwrap();
        image::save_buffer(dir.join("mask.png"), &[128u8; 16], 2, 2, image::ColorType::Rgba8).unwrap();
        let mut library = FinishLibrary::open(root.path()).unwrap();
        let mut copy = library.clone();
        let mut scene = Scene::new();
        let mut rng = Rng::new(1);
        library.prints(&mut scene, 0.5, &mut rng).unwrap().expect("a print");
        copy.prints(&mut scene, 0.5, &mut rng).unwrap().expect("the same print");
        assert_eq!(scene.textures().len(), 1);
        copy.forget(Scene::new().checkpoint());
        library.prints(&mut scene, 0.5, &mut rng).unwrap();
        assert_eq!(scene.textures().len(), 2, "forgetting reaches every copy");
    }

    #[test]
    fn decoded_textures_beyond_the_budget_go_least_recently_used_first() {
        let texture = |n: usize| Arc::new(Texture { width: 1, height: n as u32, data: vec![0; 4 * n] });
        let mut d = Decoded { files: HashMap::new(), bytes: 0, budget: 40, clock: 0 };
        for (name, used) in [("a", 1), ("b", 3), ("c", 2)] {
            d.files.insert(PathBuf::from(name), (texture(4), used));
            d.bytes += 16;
        }
        d.evict();
        let mut kept: Vec<_> = d.files.keys().map(|p| p.to_string_lossy().into_owned()).collect();
        kept.sort();
        assert_eq!((kept, d.bytes), (vec!["b".to_string(), "c".to_string()], 32));
        d.budget = 20;
        d.evict();
        assert_eq!((d.files.len(), d.bytes), (1, 16));
        assert!(d.files.contains_key(Path::new("b")), "the most recently used stays");
    }

    #[test]
    fn texture_dimensions_parse() {
        assert_eq!(first_dimension_mm(r#"{"name": "x", "dimensions_mm": [1500, 1500.0001], "c": []}"#), Some(1500.0));
        assert_eq!(first_dimension_mm(r#"{"dimensions_mm": null}"#), None);
    }

    #[test]
    fn gso_index_parses() {
        let json = "{\n\"3D_Dollhouse_Sink\": 0,\n\"Weisshai_Great_White_Shark\": 1032\n}";
        assert_eq!(parse_index(json), vec![("3D_Dollhouse_Sink".into(), 0), ("Weisshai_Great_White_Shark".into(), 1032)]);
    }
}
