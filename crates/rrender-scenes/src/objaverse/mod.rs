use std::path::{Path, PathBuf};
use std::sync::Arc;

use glam::{Affine3A, Vec3};
use serde_json::Value;

use rrender::{Error, Result};
use rrender_model::{Mesh, Model, Piece};

mod atlas;
mod dress;
mod measure;

pub use atlas::atlased;
pub use dress::dressed;
pub use measure::{Appearance, Shape, Surface};

const FIRST_ID: u32 = 50_000;

const MAX_TEXTURE_SIZE: u32 = 1024;

const SIZE_RANGE: (f32, f32) = (0.02, 0.40);

pub fn object_size(uid: &str) -> f32 {
    let (min, max) = SIZE_RANGE;
    min + unit(uid) * (max - min)
}

fn unit(key: &str) -> f32 {
    (seed(key) >> 40) as f32 / (1u64 << 24) as f32
}

fn seed(key: &str) -> u64 {
    let mut h = crate::tools::fnv1a(key.bytes());
    h = (h ^ (h >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    h = (h ^ (h >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    h ^ (h >> 31)
}

pub struct Index {
    pub dir: PathBuf,
    json: Value,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Entry<'a> {
    pub uid: &'a str,
    pub obj_id: u32,
    pub category: &'a str,
    pub title: &'a str,
    pub creator: &'a str,
    pub url: &'a str,
    pub license: &'a str,
    pub stage1: Vec<&'a str>,
    pub check: Option<Vec<&'a str>>,
}

impl Entry<'_> {
    pub fn accepted(&self) -> bool {
        self.stage1.is_empty() && self.check.as_ref().is_some_and(|c| c.is_empty())
    }

    fn credit(&self) -> String {
        let (license, url) = license(self.license);
        format!("\"{}\" by {} ({}), {license} ({url}); BOP id {}", self.title, self.creator, self.url, self.obj_id)
    }
}

fn strings(v: &Value) -> Option<Vec<&str>> {
    v.as_array().map(|a| a.iter().filter_map(Value::as_str).collect())
}

fn license(code: &str) -> (&str, &str) {
    match code {
        "cc0" => ("CC0 1.0", "https://creativecommons.org/publicdomain/zero/1.0/"),
        "by" => ("CC BY 4.0", "https://creativecommons.org/licenses/by/4.0/"),
        other => (other, ""),
    }
}

impl Index {
    pub fn open(dir: impl AsRef<Path>) -> Result<Self> {
        let dir = dir.as_ref().to_path_buf();
        let text = std::fs::read_to_string(dir.join("index.json"))?;
        let json: Value =
            serde_json::from_str(&text).map_err(|e| Error::InvalidInput(format!("{}: {e}", dir.join("index.json").display())))?;
        if !json["objects"].is_object() {
            return Err(Error::InvalidInput(format!("{}: no objects", dir.join("index.json").display())));
        }
        Ok(Self { dir, json })
    }

    pub fn entries(&self) -> impl Iterator<Item = Entry<'_>> {
        let first = self.json["first_id"].as_u64().map_or(FIRST_ID, |f| f as u32);
        self.json["objects"].as_object().into_iter().flatten().map(move |(uid, o)| {
            let text = |key: &str| o[key].as_str().unwrap_or("");
            Entry {
                uid,
                obj_id: first + o["i"].as_u64().unwrap_or(0) as u32,
                category: text("category"),
                title: text("name"),
                creator: text("user"),
                url: text("url"),
                license: text("license"),
                stage1: strings(&o["stage1"]).unwrap_or_default(),
                check: strings(&o["check"]["reasons"]),
            }
        })
    }

    pub fn glb(&self, uid: &str) -> PathBuf {
        self.dir.join("glbs").join(format!("{uid}.glb"))
    }

    pub fn set_check(&mut self, uid: &str, check: Value) {
        if let Some(o) = self.json["objects"].get_mut(uid) {
            o["check"] = check;
        }
    }

    pub fn save(&self) -> Result<()> {
        let path = self.dir.join("index.json");
        let partial = path.with_extension("json.partial");
        std::fs::write(&partial, serde_json::to_string(&self.json).map_err(|e| Error::InvalidInput(e.to_string()))?)?;
        std::fs::rename(&partial, &path)?;
        Ok(())
    }

    pub fn write_attribution(&self, dir: impl AsRef<Path>, obj_ids: &[u32]) -> Result<usize> {
        let wanted: std::collections::HashSet<u32> = obj_ids.iter().copied().collect();
        let ours: Vec<Entry> = self.entries().filter(|e| wanted.contains(&e.obj_id)).collect();
        if ours.is_empty() {
            return Ok(0);
        }
        let mut md = String::from(ATTRIBUTION_HEADER);
        let mut json = Vec::new();
        for e in &ours {
            md += &format!("- {}\n", e.credit());
            let (license, license_url) = license(e.license);
            json.push(serde_json::json!({
                "uid": e.uid, "obj_id": e.obj_id, "title": e.title, "creator": e.creator, "url": e.url,
                "license": license, "license_url": license_url, "changes": "converted, rescaled",
            }));
        }
        let dir = dir.as_ref();
        std::fs::create_dir_all(dir)?;
        std::fs::write(dir.join("objaverse_attribution.md"), md)?;
        let json = serde_json::to_string_pretty(&json).map_err(|e| Error::InvalidInput(e.to_string()))?;
        std::fs::write(dir.join("objaverse_attribution.json"), json)?;
        Ok(ours.len())
    }
}

const ATTRIBUTION_HEADER: &str = "# Objaverse objects\n\nFrom Objaverse (Deitke et al., 2023, https://objaverse.allenai.org), \
    LVIS subset, as uploaded to Sketchfab by their creators. Changes: converted from GLB and rescaled by \
    rrender.\n\n";

pub fn load(path: &Path, size: f32, assets: &Path) -> Result<(Model, Appearance)> {
    let model = load_normalized(path, size, Some(&assets.join("texture_cache")))?;
    let appearance = Appearance::of(&Surface::measure(&model));
    let uid = path.file_stem().map_or_else(String::new, |s| s.to_string_lossy().into_owned());
    Ok((atlased(dressed(model, appearance, &uid, assets)), appearance))
}

pub fn load_normalized(path: &Path, size: f32, cache_dir: Option<&Path>) -> Result<Model> {
    let import = rrender_model::gltf::load_with(path, Affine3A::IDENTITY, Some(MAX_TEXTURE_SIZE), cache_dir)?;
    let model = normalized(import.model, size).ok_or_else(|| Error::InvalidInput(format!("{}: no triangles", path.display())))?;
    Ok(atlased(simplified(model)))
}

const MAX_TRIANGLES: usize = 100_000;

const MAX_ERROR: f32 = 5e-5;

fn simplified(model: Model) -> Model {
    let total: usize = model.pieces.iter().map(|p| p.mesh.triangle_count()).sum();
    if total <= MAX_TRIANGLES {
        return model;
    }
    let pieces = model
        .pieces
        .iter()
        .map(|p| {
            let target = p.mesh.triangle_count() * MAX_TRIANGLES / total;
            Piece { mesh: Arc::new(p.mesh.simplified(target, MAX_ERROR)), ..p.clone() }
        })
        .collect();
    Model { pieces, ..model }
}

pub fn normalized(model: Model, size: f32) -> Option<Model> {
    let mut merged: Vec<Option<Mesh>> = vec![None; model.materials.len()];
    for p in model.pieces.iter().filter(|p| p.mesh.triangle_count() > 0 && !p.dressing) {
        merged[p.material].get_or_insert_with(Mesh::default).append_transformed(&p.mesh, p.local);
    }
    let bounds = merged.iter().flatten().fold(rrender_model::Aabb::EMPTY, |b, m| b.union(m.bounds()));
    let extent = (bounds.max - bounds.min).max_element();
    if bounds.is_empty() || extent <= 0.0 || !extent.is_finite() {
        return None;
    }
    let s = size / extent;
    let to_size = Affine3A::from_scale(Vec3::splat(s)) * Affine3A::from_translation(-bounds.center());
    let pieces = merged.into_iter().enumerate().filter_map(|(material, m)| Some(Piece::new(m?.transformed(to_size), material))).collect();
    Some(Model { pieces, ..model })
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct GlbInfo {
    pub animations: usize,
    pub skins: usize,
    pub vertex_colors: bool,
    pub extensions: Vec<String>,
}

impl GlbInfo {
    pub fn read(path: &Path) -> Result<Self> {
        let bytes = std::fs::read(path)?;
        let bad = || Error::InvalidInput(format!("{}: not a GLB file", path.display()));
        let word = |at: usize| bytes.get(at..at + 4).map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as usize);
        if bytes.get(0..4) != Some(b"glTF") || word(16) != Some(0x4E4F_534A) {
            return Err(bad());
        }
        let length = word(12).ok_or_else(bad)?;
        let json: Value = serde_json::from_slice(bytes.get(20..20 + length).ok_or_else(bad)?).map_err(|_| bad())?;
        let count = |key: &str| json[key].as_array().map_or(0, Vec::len);
        let vertex_colors = json["meshes"]
            .as_array()
            .into_iter()
            .flatten()
            .flat_map(|m| m["primitives"].as_array().into_iter().flatten())
            .any(|p| p["attributes"].get("COLOR_0").is_some());
        let extensions = json["extensionsUsed"].as_array().into_iter().flatten().filter_map(|e| e.as_str().map(str::to_string)).collect();
        Ok(Self { animations: count("animations"), skins: count("skins"), vertex_colors, extensions })
    }
}

pub(crate) fn accepted(dir: &Path) -> Vec<(u32, String, PathBuf, f32)> {
    let Ok(index) = Index::open(dir) else { return Vec::new() };
    index
        .entries()
        .filter(|e| e.accepted())
        .filter_map(|e| {
            let path = index.glb(e.uid);
            path.exists().then(|| (e.obj_id, format!("objaverse_{}_{}", e.category, e.uid), path, object_size(e.uid)))
        })
        .collect()
}

pub(crate) fn load_many(objects: &[(&Path, f32)], assets: &Path) -> Result<Vec<(Model, Appearance)>> {
    rrender_model::par_map(objects, |&(path, size)| load(path, size, assets)).into_iter().collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use rrender_model::Material;

    fn model(meshes: Vec<(Mesh, Affine3A)>) -> Model {
        let mut m = Model::default();
        m.materials.push(Material::default());
        m.pieces = meshes.into_iter().map(|(mesh, at)| Piece { local: at, ..Piece::new(mesh, 0) }).collect();
        m
    }

    #[test]
    fn sizes_spread_uniformly_over_the_range() {
        let (min, max) = SIZE_RANGE;
        let sizes: Vec<f32> = (0..4000).map(|i| object_size(&format!("{i:032x}"))).collect();
        assert!(sizes.iter().all(|s| (min..max).contains(s)));
        for q in [0.25, 0.5, 0.75] {
            let below = sizes.iter().filter(|&&s| s < min + q * (max - min)).count() as f32 / sizes.len() as f32;
            assert!((below - q).abs() < 0.03, "{q}: {below}");
        }
        assert_eq!(object_size("abc"), object_size("abc"), "the same every time");
    }

    #[test]
    fn normalized_models_are_centered_at_their_size() {
        let m = model(vec![
            (Mesh::cuboid(Vec3::new(2.0, 1.0, 1.0)), Affine3A::from_translation(Vec3::new(10.0, 5.0, 0.0))),
            (Mesh::cuboid(Vec3::ONE), Affine3A::from_translation(Vec3::new(12.0, 5.0, 0.0))),
        ]);
        let n = normalized(m, 0.3).unwrap();
        assert_eq!(n.pieces.len(), 1, "one mesh per material");
        let b = n.bounds();
        assert!((b.max - b.min - Vec3::new(0.3, 0.3 / 3.5, 0.3 / 3.5)).abs().max_element() < 1e-5, "{b:?}");
        assert!(b.center().length() < 1e-5);
    }

    #[test]
    fn index_entries_and_attribution() {
        let scratch = crate::tools::ScratchDir::new("objaverse").unwrap();
        let dir = scratch.path();
        let json = r#"{"first_id": 50000, "uids": ["a", "b"], "objects": {
            "a": {"i": 0, "category": "mug", "name": "Mug", "user": "Ann", "url": "https://sketchfab.com/3d-models/a", "license": "by", "stage1": [], "check": {"reasons": []}},
            "b": {"i": 1, "category": "car_(automobile)", "name": "Car", "user": "Bo", "url": "u", "license": "by-nc", "stage1": ["license"]}}}"#;
        std::fs::write(dir.join("index.json"), json).unwrap();
        let mut index = Index::open(dir).unwrap();
        let e: Vec<Entry> = index.entries().collect();
        assert_eq!((e[0].obj_id, e[0].accepted(), e[1].obj_id, e[1].accepted()), (50000, true, 50001, false));
        assert_eq!(e[1].check, None);
        index.set_check("a", serde_json::json!({"reasons": ["plane"]}));
        index.save().unwrap();
        let index = Index::open(dir).unwrap();
        assert!(!index.entries().next().unwrap().accepted());
        assert_eq!(index.write_attribution(dir.join("models"), &[50000, 7]).unwrap(), 1);
        let md = std::fs::read_to_string(dir.join("models/objaverse_attribution.md")).unwrap();
        assert!(md.contains("- \"Mug\" by Ann (https://sketchfab.com/3d-models/a), CC BY 4.0"), "{md}");
    }
}
