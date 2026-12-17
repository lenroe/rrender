use std::f32::consts::{PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender::Result;
use rrender::scene::{HdrImage, MaterialId, Scene};
use rrender_model::{FinishLayer, Mask, Mesh};

use super::mesh::MeshBuilder;
use super::noise::{fbm2, smooth};

pub fn cube(a: Vec3, b: Vec3) -> Mesh {
    let (lo, hi) = (a.min(b), a.max(b));
    let mut m = Mesh::cuboid(hi - lo);
    let c = (lo + hi) * 0.5;
    for p in &mut m.positions {
        *p += c;
    }
    m
}

pub fn world_uvs(mesh: &mut Mesh) {
    for ((p, n), uv) in mesh.positions.iter().zip(&mesh.normals).zip(&mut mesh.uvs) {
        let a = n.abs();
        *uv = if a.y >= a.x && a.y >= a.z {
            Vec2::new(p.x, p.z)
        } else if a.x >= a.z {
            Vec2::new(p.z, -p.y)
        } else {
            Vec2::new(p.x, -p.y)
        };
    }
}

#[derive(Default)]
pub struct Batch {
    parts: Vec<(String, MaterialId, bool, MeshBuilder)>,
}

impl Batch {
    pub fn get(&mut self, name: &str, mat: MaterialId) -> &mut MeshBuilder {
        self.entry(name, mat, true)
    }

    pub fn raw(&mut self, name: &str, mat: MaterialId) -> &mut MeshBuilder {
        self.entry(name, mat, false)
    }

    fn entry(&mut self, name: &str, mat: MaterialId, world_uv: bool) -> &mut MeshBuilder {
        let i = match self.parts.iter().position(|(n, m, w, _)| n == name && *m == mat && *w == world_uv) {
            Some(i) => i,
            None => {
                self.parts.push((name.to_string(), mat, world_uv, MeshBuilder::new()));
                self.parts.len() - 1
            }
        };
        &mut self.parts[i].3
    }

    pub fn flush(self, scene: &mut Scene) -> Result<()> {
        for (name, mat, world_uv, mb) in self.parts {
            if mb.is_empty() {
                continue;
            }
            let mut mesh = mb.build();
            if world_uv {
                world_uvs(&mut mesh);
            }
            let id = scene.add_mesh(mesh)?;
            let i = scene.add_instance(id, mat, Affine3A::IDENTITY);
            scene.instance_mut(i).name = name;
        }
        Ok(())
    }
}

pub fn cut_rects(bounds: [f32; 4], holes: &[[f32; 4]]) -> Vec<[f32; 4]> {
    let mut ys = vec![bounds[1], bounds[3]];
    for h in holes {
        ys.extend([h[1], h[3]]);
    }
    ys.sort_by(f32::total_cmp);
    ys.dedup();
    let mut out = Vec::new();
    for band in ys.windows(2) {
        let (ya, yb) = (band[0], band[1]);
        if yb - ya < 1e-5 {
            continue;
        }
        let ym = 0.5 * (ya + yb);
        let mut cuts: Vec<[f32; 2]> = holes.iter().filter(|h| h[1] < ym && h[3] > ym).map(|h| [h[0], h[2]]).collect();
        cuts.sort_by(|a, b| a[0].total_cmp(&b[0]));
        let mut x = bounds[0];
        for c in cuts {
            if c[0] > x {
                out.push([x, ya, c[0], yb]);
            }
            x = x.max(c[1]);
        }
        if x < bounds[2] {
            out.push([x, ya, bounds[2], yb]);
        }
    }
    out
}

pub fn grime(scale: f32, amount: f32, color: Vec3, roughness: f32) -> FinishLayer {
    FinishLayer {
        threshold: 0.5,
        softness: 0.3,
        strength: amount,
        color: Some(color),
        roughness: Some(roughness),
        ..FinishLayer::new(Mask::Noise, scale)
    }
}

pub struct NightSky {
    pub size: [u32; 2],
    pub horizon: Vec3,
    pub zenith: Vec3,
    pub falloff: f32,
    pub cloud_lift: f32,
    pub cloud_scale: Vec2,
    pub cloud_edges: [f32; 2],
    pub cloud_seed: u32,
    pub brighten: [f32; 2],
    pub glow: Vec3,
    pub glow_fade: f32,
    pub ground: Vec3,
}

impl NightSky {
    pub fn image(&self) -> HdrImage {
        let [w, h] = self.size;
        let mut data = Vec::with_capacity((w * h) as usize);
        for y in 0..h {
            for x in 0..w {
                let (u, v) = ((x as f32 + 0.5) / w as f32, (y as f32 + 0.5) / h as f32);
                let (phi, theta) = ((u - 0.5) * TAU, v * PI);
                let d = Vec3::new(theta.sin() * phi.sin(), theta.cos(), -theta.sin() * phi.cos());
                let c = if d.y > 0.0 {
                    let t = d.y.powf(self.falloff);
                    let base = self.horizon.lerp(self.zenith, t);
                    let q = Vec2::new(d.x, d.z) / (d.y + self.cloud_lift) * self.cloud_scale;
                    let cloud = smooth(self.cloud_edges[0], self.cloud_edges[1], fbm2(q, 5, self.cloud_seed));
                    base * (self.brighten[0] + self.brighten[1] * cloud) + self.glow * cloud * (1.0 - self.glow_fade * t)
                } else {
                    self.ground
                };
                data.push(c);
            }
        }
        HdrImage { width: w, height: h, data }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cut_rects_cover_the_wall_around_its_holes() {
        let bounds = [0.0, 0.0, 10.0, 6.0];
        let holes = [[1.0, 1.0, 3.0, 4.0], [5.0, 2.0, 7.0, 5.0], [6.0, 1.0, 8.0, 3.0]];
        let rects = cut_rects(bounds, &holes);
        let area = |r: &[f32; 4]| (r[2] - r[0]) * (r[3] - r[1]);
        let union_of_holes = 6.0 + 6.0 + 4.0 - 1.0;
        let covered: f32 = rects.iter().map(area).sum();
        assert!((covered - (60.0 - union_of_holes)).abs() < 1e-4, "{covered}");
        for r in &rects {
            let c = Vec2::new(0.5 * (r[0] + r[2]), 0.5 * (r[1] + r[3]));
            assert!(!holes.iter().any(|h| c.x > h[0] && c.x < h[2] && c.y > h[1] && c.y < h[3]), "{r:?}");
        }
    }
}
