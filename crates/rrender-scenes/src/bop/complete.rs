use std::collections::HashMap;
use std::fs;
use std::io::{BufWriter, Write};
use std::path::Path;

use glam::{Affine3A, Mat3, Vec3};
use rrender::{Error, Result};
use rrender_model::articulation::{Articulation, Joint};
use serde_json::Value;

use super::models::{PLY_COLORS, PLY_FORMAT, PLY_TEXTURE, PLY_UVS, ply_face, ply_header};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Completed {
    pub models: usize,
    pub links: usize,
}

pub fn complete_models(dir: impl AsRef<Path>) -> Result<Completed> {
    let dir = dir.as_ref();
    let text = fs::read_to_string(dir.join("models_info.json"))?;
    let infos: Value = serde_json::from_str(&text).map_err(|e| Error::InvalidInput(format!("models_info.json: {e}")))?;
    let ids: Vec<u32> = infos.as_object().map_or_else(Vec::new, |o| o.keys().filter_map(|k| k.parse().ok()).collect());
    let mut done = Completed::default();
    let mut members = HashMap::new();
    for id in ids {
        let name = format!("obj_{id:06}");
        let info = &infos[id.to_string()];
        let whole = dir.join(format!("{name}.ply"));
        let assembly = info.get("assembly").is_some();
        let links_missing = assembly
            && info.get("links").is_some()
            && (0..link_count(info)).any(|l| !dir.join(&name).join(format!("link_{l}.ply")).exists());
        if whole.exists() && !links_missing {
            continue;
        }
        let links = model_links(dir, &infos, id, &mut members)?;
        if !whole.exists() {
            let mut all = Mesh::default();
            for l in &links {
                all.append(l, Affine3A::IDENTITY);
            }
            all.write(&whole)?;
            done.models += 1;
        }
        if links_missing {
            fs::create_dir_all(dir.join(&name))?;
            for (l, (mesh, frame)) in links.iter().zip(link_frames(info)).enumerate() {
                let path = dir.join(&name).join(format!("link_{l}.ply"));
                if !path.exists() {
                    let mut own = Mesh::default();
                    own.append(mesh, Affine3A::from_translation(-frame));
                    own.write(&path)?;
                    done.links += 1;
                }
            }
        }
    }
    Ok(done)
}

fn model_links(dir: &Path, infos: &Value, id: u32, cache: &mut HashMap<u32, Vec<Mesh>>) -> Result<Vec<Mesh>> {
    let info = &infos[id.to_string()];
    let name = format!("obj_{id:06}");
    let Some(assembly) = info.get("assembly") else {
        if let Some(links) = cache.get(&id) {
            return Ok(links.clone());
        }
        let links = if info.get("links").is_some() {
            let frames = link_frames(info);
            let mut links = Vec::with_capacity(frames.len());
            for (l, frame) in frames.into_iter().enumerate() {
                let mut mesh = Mesh::default();
                mesh.append(&Mesh::read(&dir.join(&name).join(format!("link_{l}.ply")))?, Affine3A::from_translation(frame));
                links.push(mesh);
            }
            links
        } else {
            vec![Mesh::read(&dir.join(format!("{name}.ply")))?]
        };
        cache.insert(id, links.clone());
        return Ok(links);
    };
    let names: Vec<&str> = info["links"].as_array().map_or_else(|| vec!["base"], |l| l.iter().filter_map(Value::as_str).collect());
    let joints = info["joints"].as_array().map_or(&[][..], Vec::as_slice);
    let invalid = |what: &str| Error::InvalidInput(format!("models_info.json: model {id}: {what}"));
    let mut out = vec![Mesh::default(); names.len()];
    for m in assembly["members"].as_array().ok_or_else(|| invalid("no members"))? {
        let part = m["obj_id"].as_u64().ok_or_else(|| invalid("member without obj_id"))? as u32;
        let links = model_links(dir, infos, part, cache)?;
        let base = names.iter().position(|&n| m["link"].as_str() == Some(n)).ok_or_else(|| invalid("member on an unknown link"))?;
        let mut to = vec![base; links.len()];
        let own = infos[part.to_string()]["joints"].as_array().map_or(&[][..], Vec::as_slice);
        for (j, name) in own.iter().zip(m["joints"].as_array().map_or(&[][..], Vec::as_slice)) {
            let joint = joints.iter().find(|a| a["name"] == *name).ok_or_else(|| invalid("member joint not in the assembly"))?;
            let (from, onto) = (j["child"].as_u64(), joint["child"].as_u64());
            if let (Some(from), Some(onto)) = (from, onto) {
                to[from as usize] = onto as usize;
            }
        }
        let at = pose(&m["R_p2m"], &m["t_p2m"]).ok_or_else(|| invalid("member without its pose"))?;
        for (l, mesh) in links.iter().enumerate() {
            out[to[l]].append(mesh, at);
        }
    }
    Ok(out)
}

fn link_count(info: &Value) -> usize {
    info["links"].as_array().map_or(1, Vec::len)
}

fn link_frames(info: &Value) -> Vec<Vec3> {
    let joints = info["joints"].as_array().map_or(&[][..], Vec::as_slice);
    let joint = |j: &Value| {
        let (parent, child) = (j["parent"].as_u64()? as usize, j["child"].as_u64()? as usize);
        Some(if j["type"] == "prismatic" {
            Joint::prismatic("", parent, child, Vec3::X, 0.0..0.0)
        } else {
            Joint::revolute("", parent, child, Vec3::X, vec3(&j["origin"]).unwrap_or(Vec3::ZERO), 0.0..0.0)
        })
    };
    Articulation { links: vec![String::new(); link_count(info)], joints: joints.iter().filter_map(joint).collect() }.link_frames()
}

fn vec3(v: &Value) -> Option<Vec3> {
    let a = v.as_array()?;
    Some(Vec3::new(a.first()?.as_f64()? as f32, a.get(1)?.as_f64()? as f32, a.get(2)?.as_f64()? as f32))
}

fn pose(r: &Value, t: &Value) -> Option<Affine3A> {
    let r: Vec<f32> = r.as_array()?.iter().map(|x| x.as_f64().map(|x| x as f32)).collect::<Option<_>>()?;
    let r: [f32; 9] = r.try_into().ok()?;
    Some(Affine3A::from_mat3_translation(Mat3::from_cols_array(&r).transpose(), vec3(t)?))
}

#[derive(Clone, Debug, Default)]
struct Mesh {
    positions: Vec<Vec3>,
    normals: Vec<Vec3>,
    colors: Vec<[u8; 3]>,
    faces: Vec<[u32; 3]>,
}

impl Mesh {
    fn append(&mut self, other: &Mesh, at: Affine3A) {
        let base = self.positions.len() as u32;
        self.positions.extend(other.positions.iter().map(|&p| at.transform_point3(p)));
        self.normals.extend(other.normals.iter().map(|&n| at.transform_vector3(n)));
        self.colors.extend_from_slice(&other.colors);
        self.faces.extend(other.faces.iter().map(|f| f.map(|i| i + base)));
    }

    fn read(path: &Path) -> Result<Self> {
        let bytes = fs::read(path)?;
        let invalid = |what: &str| Error::InvalidInput(format!("{}: {what}", path.display()));
        let end = bytes.windows(11).position(|w| w == b"end_header\n").ok_or_else(|| invalid("no PLY header"))? + 11;
        let header = std::str::from_utf8(&bytes[..end]).map_err(|_| invalid("no PLY header"))?;
        let textured = header.contains(PLY_UVS);
        if !header.starts_with(PLY_FORMAT) || !(textured || header.contains(PLY_COLORS)) {
            return Err(invalid("not a binary PLY with vertex colors or texture coordinates"));
        }
        let texture = match header.lines().find_map(|l| l.strip_prefix(PLY_TEXTURE)).filter(|_| textured) {
            Some(file) => Some(image::open(path.with_file_name(file)).map_err(|e| invalid(&format!("texture {file}: {e}")))?.into_rgb8()),
            None if textured => return Err(invalid("texture coordinates without a texture file")),
            None => None,
        };
        let count = |e: &str| header.lines().find_map(|l| l.strip_prefix(e)).and_then(|n| n.parse::<usize>().ok());
        let (nv, nf) =
            (count("element vertex ").ok_or_else(|| invalid("no vertices"))?, count("element face ").ok_or_else(|| invalid("no faces"))?);
        let stride = if textured { 32 } else { 27 };
        let body = &bytes[end..];
        if body.len() != nv * stride + nf * 13 {
            return Err(invalid("unexpected size"));
        }
        let float = |b: &[u8], i: usize| f32::from_le_bytes(b[4 * i..4 * i + 4].try_into().expect("4 bytes"));
        let mut mesh = Self {
            positions: Vec::with_capacity(nv),
            normals: Vec::with_capacity(nv),
            colors: Vec::with_capacity(nv),
            faces: Vec::with_capacity(nf),
        };
        for v in body[..nv * stride].chunks_exact(stride) {
            mesh.positions.push(Vec3::new(float(v, 0), float(v, 1), float(v, 2)));
            mesh.normals.push(Vec3::new(float(v, 3), float(v, 4), float(v, 5)));
            mesh.colors.push(match &texture {
                Some(t) => {
                    let texel = |u: f32, size: u32| (((u - u.floor()) * size as f32) as u32).min(size - 1);
                    t.get_pixel(texel(float(v, 6), t.width()), texel(1.0 - float(v, 7), t.height())).0
                }
                None => [v[24], v[25], v[26]],
            });
        }
        for f in body[nv * stride..].as_chunks::<13>().0 {
            let index = |k: usize| u32::from_le_bytes(f[1 + 4 * k..5 + 4 * k].try_into().expect("4 bytes"));
            mesh.faces.push([index(0), index(1), index(2)]);
        }
        Ok(mesh)
    }

    fn write(&self, path: &Path) -> Result<()> {
        let mut out = BufWriter::with_capacity(1 << 20, fs::File::create(path)?);
        out.write_all(ply_header(self.positions.len(), self.faces.len(), None).as_bytes())?;
        for ((p, n), c) in self.positions.iter().zip(&self.normals).zip(&self.colors) {
            for x in p.to_array().into_iter().chain(n.to_array()) {
                out.write_all(&x.to_le_bytes())?;
            }
            out.write_all(c)?;
        }
        for f in &self.faces {
            out.write_all(&ply_face(*f))?;
        }
        out.flush()?;
        Ok(())
    }
}
