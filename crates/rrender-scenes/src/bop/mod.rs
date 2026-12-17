use std::fmt::Write as _;
use std::fs;
use std::io::BufWriter;
use std::path::{Path, PathBuf};

use glam::{Affine3A, Vec3};

use rrender::{Camera, Error, Frame, InstanceId, Outputs, RenderSettings, Renderer, Result, Scene};
use rrender_model::articulation::Articulation;
use rrender_model::{Aabb, Symmetry};

mod complete;
mod json;
mod models;
mod rle;

use json::{cam_k, mm, num, rotation};
use rle::rle_in;

pub use complete::{Completed, complete_models};
pub use models::{measure_models, write_articulation, write_model_files, write_models, write_models_info, write_urdf};
pub use rle::{decode_rle, rle};

pub const DEPTH_SCALE: f32 = 0.1;
const CANVAS: i32 = 3;
const MASK_PIXELS_PER_PASS: usize = 1 << 28;
const MASK_WORDS_PER_PASS: usize = 1 << 25;
const NEAR: f32 = 1e-4;

#[derive(Clone, Debug, Default)]
pub struct BopObject {
    pub obj_id: u32,
    pub instances: Vec<InstanceId>,
    pub joints: Vec<(String, f32)>,
    pub frame: Affine3A,
    pub part_of: Option<(usize, u32)>,
}

impl BopObject {
    pub fn object_instances(scene: &Scene, model: rrender::ModelId, instances: &[InstanceId]) -> Vec<InstanceId> {
        instances.iter().zip(scene.model_parts(model)).filter(|(_, p)| !p.dressing).map(|(&i, _)| i).collect()
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct ModelInfo {
    pub obj_id: u32,
    pub diameter: f32,
    pub min: Vec3,
    pub size: Vec3,
    pub symmetry: Symmetry,
    pub links: Option<Articulation>,
    pub assembly: Option<Assembly>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Assembly {
    pub kind: String,
    pub complete: u32,
    pub members: Vec<AssemblyMember>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct AssemblyMember {
    pub index: u32,
    pub obj_id: u32,
    pub link: usize,
    pub at: Affine3A,
    pub parts: Vec<usize>,
    pub joints: Vec<(String, usize)>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum MaskFormat {
    #[default]
    Compact,
    PerObject,
}

pub struct BopScene {
    dir: PathBuf,
    next_image: u32,
    scene_camera: Vec<String>,
    scene_gt: Vec<String>,
    scene_gt_info: Vec<String>,
    scene_mask: Vec<String>,
    pub exposure: f32,
    pub exact_depth: bool,
    pub masks: MaskFormat,
    visible_fractions: Vec<f32>,
}

impl BopScene {
    pub fn create(split_dir: impl AsRef<Path>, scene_id: u32) -> Result<Self> {
        let dir = split_dir.as_ref().join(format!("{scene_id:06}"));
        for sub in ["rgb", "depth"] {
            fs::create_dir_all(dir.join(sub))?;
        }
        #[cfg(feature = "exr")]
        fs::create_dir_all(dir.join("rgb_hdr"))?;
        Ok(Self {
            dir,
            next_image: 0,
            scene_camera: Vec::new(),
            scene_gt: Vec::new(),
            scene_gt_info: Vec::new(),
            scene_mask: Vec::new(),
            exposure: 1.0,
            exact_depth: false,
            masks: MaskFormat::default(),
            visible_fractions: Vec::new(),
        })
    }

    pub fn add_image(
        &mut self,
        renderer: &mut Renderer,
        scene: &mut Scene,
        camera: &Camera,
        settings: &RenderSettings,
        objects: &[BopObject],
    ) -> Result<Frame> {
        let kept: Vec<usize> = (0..objects.len()).filter(|&k| objects[k].instances.iter().any(|&i| scene.instance(i).visible)).collect();
        let objects: Vec<&BopObject> = kept.iter().map(|&k| &objects[k]).collect();
        check_rigid(scene, &objects)?;
        let mut outputs = settings.outputs | Outputs::COLOR | Outputs::DEPTH | Outputs::IDS;
        if settings.depth_sensor.is_some() {
            outputs = outputs | Outputs::SENSOR_DEPTH;
        }
        let mut _t = rrender::timing::span("img.render");
        let scope = rrender::timing::scope("img.");
        let mut frame = renderer.render(scene, camera, &settings.clone().outputs(outputs))?;
        drop(scope);
        _t = rrender::timing::span("img.convert+visible_masks");
        frame.index = self.next_image as u64;
        let (w, h) = (frame.width, frame.height);
        let im = self.next_image;
        self.next_image += 1;

        let mut objects_of: Vec<Vec<usize>> = vec![Vec::new(); scene.instances().len() + 1];
        for (g, o) in objects.iter().enumerate() {
            for &i in &o.instances {
                objects_of[scene.instance(i).label as usize].push(g);
            }
        }
        if objects.len() >= u16::MAX as usize {
            return Err(Error::InvalidInput(format!("{} objects in one image; a label image holds 65534", objects.len())));
        }
        let mut visible = vec![Extent::default(); objects.len()];
        let mut labels = vec![0u16; (w * h) as usize];
        for (px, &id) in frame.instance_id.iter().enumerate() {
            for &g in objects_of.get(id as usize).into_iter().flatten() {
                visible[g].add(px as u32 % w, px as u32 / w, 1, 0);
                labels[px] = labels[px].max(g as u16 + 1);
            }
        }
        _t = rrender::timing::span("img.masks");
        let (full, outside) = with_hidden_shown(scene, &objects, |scene| {
            let groups: Vec<Vec<InstanceId>> = objects.iter().map(|o| o.instances.clone()).collect();
            let scope = rrender::timing::scope("masks.");
            let full = renderer.instance_masks(scene, camera, &groups)?;
            drop(scope);
            let _t = rrender::timing::span("img.outside_frame");
            let scope = rrender::timing::scope("outside.");
            let outside = outside_frame(renderer, scene, camera, &groups)?;
            drop(scope);
            Ok((full, outside))
        })?;
        _t = rrender::timing::span("img.full_masks");
        let depth = if frame.sensor_depth.is_empty() { &frame.depth } else { &frame.sensor_depth };
        let compact = self.masks == MaskFormat::Compact;
        let measured = rrender_model::par_map(&full, |mask| measure_mask(mask, depth, w, h, compact));
        _t = rrender::timing::span("img.write_files");
        self.write_images(im, &frame, depth, &labels, &full, &objects_of)?;
        _t = rrender::timing::span("img.gt_info");
        if compact {
            let rles: Vec<&str> = measured.iter().filter_map(|(_, rle)| rle.as_deref()).collect();
            self.scene_mask.push(format!("\"{im}\": [{}]", rles.join(", ")));
        }

        let (fractions, gt_info): (Vec<f32>, Vec<String>) =
            measured.iter().zip(&outside).zip(&visible).map(|(((inside, _), outside), visib)| gt_info(inside, outside, visib)).unzip();
        self.visible_fractions = fractions;
        let world_to_cam = camera.world_to_camera_cv();
        let gt: Vec<String> = objects.iter().map(|o| gt_entry(o, scene, &world_to_cam, &kept)).collect();
        self.scene_camera.push(format!(
            "\"{im}\": {{\"cam_K\": {}, \"depth_scale\": {}, \"cam_R_w2c\": {}, \"cam_t_w2c\": {}, \"exposure\": {}}}",
            cam_k(camera),
            num(DEPTH_SCALE),
            rotation(&world_to_cam),
            mm(world_to_cam.translation.into()),
            num(self.exposure)
        ));
        self.scene_gt.push(format!("\"{im}\": [{}]", gt.join(", ")));
        self.scene_gt_info.push(format!("\"{im}\": [{}]", gt_info.join(", ")));
        _t = rrender::timing::span("img.write_json");
        self.write_annotations()?;
        drop(_t);
        Ok(frame)
    }

    fn write_images(
        &self,
        im: u32,
        frame: &Frame,
        depth: &[f32],
        labels: &[u16],
        full: &[Vec<bool>],
        objects_of: &[Vec<usize>],
    ) -> Result<()> {
        let (w, h) = (frame.width, frame.height);
        let rgba = frame.color_rgba8(self.exposure);
        let rgb: Vec<u8> = rgba.as_chunks::<4>().0.iter().flat_map(|p| [p[0], p[1], p[2]]).collect();
        let depth16 = depth_png(depth);
        let exact16 = if self.exact_depth { depth_png(&frame.depth) } else { Vec::new() };
        let mut files = vec![
            Image::Rgb(self.dir.join(format!("rgb/{im:06}.png")), &rgb),
            Image::Depth(self.dir.join(format!("depth/{im:06}.png")), &depth16),
        ];
        #[cfg(feature = "exr")]
        files.push(Image::Hdr(self.dir.join(format!("rgb_hdr/{im:06}.exr")), &frame.color));
        if self.exact_depth {
            fs::create_dir_all(self.dir.join("depth_gt"))?;
            files.push(Image::Depth(self.dir.join(format!("depth_gt/{im:06}.png")), &exact16));
        }
        let mut visible_masks: Vec<Vec<bool>>;
        match self.masks {
            MaskFormat::Compact => {
                fs::create_dir_all(self.dir.join("label_visib"))?;
                files.push(Image::Labels(self.dir.join(format!("label_visib/{im:06}.png")), labels));
            }
            MaskFormat::PerObject => {
                for sub in ["mask", "mask_visib"] {
                    fs::create_dir_all(self.dir.join(sub))?;
                }
                visible_masks = vec![vec![false; (w * h) as usize]; full.len()];
                for (px, &id) in frame.instance_id.iter().enumerate() {
                    for &g in objects_of.get(id as usize).into_iter().flatten() {
                        visible_masks[g][px] = true;
                    }
                }
                for g in 0..full.len() {
                    files.push(Image::Mask(self.dir.join(format!("mask/{im:06}_{g:06}.png")), &full[g]));
                    files.push(Image::Mask(self.dir.join(format!("mask_visib/{im:06}_{g:06}.png")), &visible_masks[g]));
                }
            }
        }
        rrender::timing::count("img.write_files", files.len() as u64);
        rrender_model::par_map(&files, |f| f.save(w, h)).into_iter().collect::<Result<()>>()
    }

    pub fn visible_fractions(&self) -> &[f32] {
        &self.visible_fractions
    }

    pub fn finish(self) -> Result<()> {
        self.write_annotations()
    }

    fn write_annotations(&self) -> Result<()> {
        let mut files = vec![("scene_camera", &self.scene_camera), ("scene_gt", &self.scene_gt), ("scene_gt_info", &self.scene_gt_info)];
        if self.masks == MaskFormat::Compact {
            files.push(("scene_mask", &self.scene_mask));
        }
        for (name, entries) in files {
            write_whole(&self.dir.join(format!("{name}.json")), &format!("{{\n  {}\n}}\n", entries.join(",\n  ")))?;
        }
        Ok(())
    }
}

pub(crate) fn write_whole(path: &Path, text: &str) -> Result<()> {
    let partial = path.with_extension("partial");
    fs::write(&partial, text)?;
    fs::rename(&partial, path)?;
    Ok(())
}

pub fn write_camera(dir: impl AsRef<Path>, camera: &Camera) -> Result<()> {
    let (cx, cy) = (camera.cx - 0.5, camera.cy - 0.5);
    let json = format!(
        "{{\"cx\": {}, \"cy\": {}, \"depth_scale\": {}, \"fx\": {}, \"fy\": {}, \"height\": {}, \"width\": {}}}\n",
        num(cx),
        num(cy),
        num(DEPTH_SCALE),
        num(camera.fx),
        num(camera.fy),
        camera.height,
        camera.width
    );
    fs::create_dir_all(dir.as_ref())?;
    fs::write(dir.as_ref().join("camera.json"), json)?;
    Ok(())
}

fn check_rigid(scene: &Scene, objects: &[&BopObject]) -> Result<()> {
    for o in objects {
        let t = scene.instance(o.instances[0]).transform;
        if t.matrix3.determinant() < 0.0 || !(t.matrix3 * t.matrix3.transpose()).abs_diff_eq(glam::Mat3A::IDENTITY, 1e-3) {
            return Err(Error::InvalidInput(format!("object {} has a non-rigid transform; bake scale into the model", o.obj_id)));
        }
    }
    Ok(())
}

fn with_hidden_shown<T>(scene: &mut Scene, objects: &[&BopObject], measure: impl FnOnce(&mut Scene) -> Result<T>) -> Result<T> {
    let hidden: Vec<InstanceId> = objects.iter().flat_map(|o| &o.instances).copied().filter(|&i| !scene.instance(i).visible).collect();
    for &i in &hidden {
        scene.instance_mut(i).visible = true;
    }
    let measured = measure(scene);
    for &i in &hidden {
        scene.instance_mut(i).visible = false;
    }
    measured
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct Outside {
    pixels: usize,
    bbox: Option<[i32; 4]>,
}

fn canvas_box(camera: &Camera) -> [i32; 4] {
    let (w, h) = (camera.width as i32, camera.height as i32);
    let border = (CANVAS - 1) / 2;
    [-border * w, -border * h, (border + 1) * w, (border + 1) * h]
}

fn projected_box(camera: &Camera, world_to_cam: &Affine3A, bounds: Aabb) -> Option<[i32; 4]> {
    let canvas = canvas_box(camera);
    if bounds.is_empty() {
        return None;
    }
    if camera.distortion != rrender::Distortion::None {
        return Some(canvas);
    }
    let (mut lo, mut hi) = (glam::Vec2::INFINITY, glam::Vec2::NEG_INFINITY);
    for corner in 0..8 {
        let p = world_to_cam.transform_point3(Vec3::new(
            if corner & 1 == 0 { bounds.min.x } else { bounds.max.x },
            if corner & 2 == 0 { bounds.min.y } else { bounds.max.y },
            if corner & 4 == 0 { bounds.min.z } else { bounds.max.z },
        ));
        if p.z < NEAR {
            return Some(canvas);
        }
        let pixel = glam::Vec2::new(camera.fx * p.x / p.z + camera.cx, camera.fy * p.y / p.z + camera.cy);
        (lo, hi) = (lo.min(pixel), hi.max(pixel));
    }
    let limit = |v: f32, to: i32| if v.is_finite() { v.clamp(-1e9, 1e9) as i32 } else { to };
    let b = [
        (limit(lo.x.floor(), canvas[0]) - 1).max(canvas[0]),
        (limit(lo.y.floor(), canvas[1]) - 1).max(canvas[1]),
        (limit(hi.x.ceil(), canvas[2]) + 1).min(canvas[2]),
        (limit(hi.y.ceil(), canvas[3]) + 1).min(canvas[3]),
    ];
    (b[0] < b[2] && b[1] < b[3]).then_some(b)
}

fn outside_frame(renderer: &mut Renderer, scene: &Scene, camera: &Camera, groups: &[Vec<InstanceId>]) -> Result<Vec<Outside>> {
    let (w, h) = (camera.width as i32, camera.height as i32);
    let world_to_cam = camera.world_to_camera_cv();
    let mut outside = vec![Outside::default(); groups.len()];
    let mut region: Option<[i32; 4]> = None;
    let mut cut = Vec::new();
    for (g, group) in groups.iter().enumerate() {
        let bounds = group.iter().fold(Aabb::EMPTY, |b, &i| b.union(scene.world_bounds(i)));
        let Some(b) = projected_box(camera, &world_to_cam, bounds) else { continue };
        if b[0] >= 0 && b[1] >= 0 && b[2] <= w && b[3] <= h {
            continue;
        }
        region = Some(region.map_or(b, |r| [r[0].min(b[0]), r[1].min(b[1]), r[2].max(b[2]), r[3].max(b[3])]));
        cut.push(g);
    }
    let Some([x0, y0, x1, y1]) = region else { return Ok(outside) };
    let wide =
        Camera { width: (x1 - x0) as u32, height: (y1 - y0) as u32, cx: camera.cx - x0 as f32, cy: camera.cy - y0 as f32, ..*camera };
    rrender::timing::count("img.outside_frame", cut.len() as u64);
    let columns = (x1 - x0) as usize;
    let pixels = columns * (y1 - y0) as usize;
    for some in mask_passes(groups, &cut, (MASK_PIXELS_PER_PASS / pixels).max(1), 32 * (MASK_WORDS_PER_PASS / pixels).max(1)) {
        let masks = renderer.instance_masks(scene, &wide, &some.iter().map(|&g| groups[g].clone()).collect::<Vec<_>>())?;
        let counted = rrender_model::par_map(&masks, |mask| {
            let mut out = Outside::default();
            for (row, y) in mask.chunks(columns).zip(y0..) {
                let in_rows = (0..h).contains(&y);
                for (_, x) in row.iter().zip(x0..).filter(|&(&set, x)| set && !(in_rows && (0..w).contains(&x))) {
                    out.pixels += 1;
                    let b = out.bbox.get_or_insert([x, y, x, y]);
                    *b = [b[0].min(x), b[1].min(y), b[2].max(x), b[3].max(y)];
                }
            }
            out
        });
        for (&g, out) in some.iter().zip(counted) {
            outside[g] = out;
        }
    }
    Ok(outside)
}

fn mask_passes(groups: &[Vec<InstanceId>], wanted: &[usize], most_groups: usize, most_instances: usize) -> Vec<Vec<usize>> {
    let mut passes: Vec<Vec<usize>> = Vec::new();
    let mut instances = 0;
    for &g in wanted {
        let fits = passes.last().is_some_and(|p| p.len() < most_groups && instances + groups[g].len() <= most_instances);
        if !fits {
            passes.push(Vec::new());
            instances = 0;
        }
        passes.last_mut().expect("just added").push(g);
        instances += groups[g].len();
    }
    passes
}

fn measure_mask(mask: &[bool], depth: &[f32], w: u32, h: u32, compact: bool) -> (Extent, Option<String>) {
    let mut extent = Extent::default();
    for (y, row) in mask.chunks(w as usize).enumerate() {
        let (Some(x0), Some(x1)) = (row.iter().position(|&p| p), row.iter().rposition(|&p| p)) else { continue };
        let depth = &depth[y * w as usize..][x0..=x1];
        let set = row[x0..=x1].iter().filter(|&&p| p).count();
        let valid = row[x0..=x1].iter().zip(depth).filter(|&(&p, &z)| p && depth_value(z) > 0).count();
        extent.add(x0 as u32, y as u32, set, valid);
        extent.add(x1 as u32, y as u32, 0, 0);
    }
    let columns = extent.bbox.map(|[x0, _, x1, _]| (x0 as usize, x1 as usize));
    let rle = compact.then(|| format!("{{\"size\": [{h}, {w}], \"counts\": \"{}\"}}", rle_in(mask, w, h, columns).replace('\\', "\\\\")));
    (extent, rle)
}

fn depth_value(metres: f32) -> u16 {
    let value = (metres * 1000.0 / DEPTH_SCALE).round();
    if (1.0..=f32::from(u16::MAX)).contains(&value) { value as u16 } else { 0 }
}

fn depth_png(depth: &[f32]) -> Vec<u16> {
    depth.iter().map(|&z| depth_value(z)).collect()
}

fn gt_info(inside: &Extent, outside: &Outside, visib: &Extent) -> (f32, String) {
    let all = inside.pixels + outside.pixels;
    let fract = if all > 0 { visib.pixels as f32 / all as f32 } else { 0.0 };
    let silhouette = [inside.bbox.map(|b| b.map(|v| v as i32)), outside.bbox];
    let whole = silhouette.into_iter().flatten().reduce(|a, b| [a[0].min(b[0]), a[1].min(b[1]), a[2].max(b[2]), a[3].max(b[3])]);
    let info = format!(
        "{{\"bbox_obj\": {}, \"bbox_visib\": {}, \"px_count_all\": {all}, \"px_count_valid\": {}, \"px_count_visib\": {}, \"visib_fract\": {}}}",
        bbox_json(whole.filter(|_| visib.pixels > 0)),
        bbox_json(visib.bbox.map(|b| b.map(|v| v as i32))),
        inside.valid,
        visib.pixels,
        num(fract)
    );
    (fract, info)
}

fn bbox_json(bbox: Option<[i32; 4]>) -> String {
    match bbox {
        Some([x0, y0, x1, y1]) => format!("[{x0}, {y0}, {}, {}]", x1 - x0, y1 - y0),
        None => "[-1, -1, -1, -1]".into(),
    }
}

fn gt_entry(o: &BopObject, scene: &Scene, world_to_cam: &Affine3A, kept: &[usize]) -> String {
    let pose = *world_to_cam * scene.instance(o.instances[0]).transform * o.frame;
    let mut joints = if o.joints.is_empty() {
        String::new()
    } else {
        let values: Vec<String> = o.joints.iter().map(|(name, value)| format!("\"{name}\": {}", num(*value))).collect();
        format!(", \"joints\": {{{}}}", values.join(", "))
    };
    if let Some((assembly, member)) = o.part_of
        && let Some(g) = kept.iter().position(|&j| j == assembly)
    {
        let _ = write!(joints, ", \"assembly\": {{\"gt_id\": {g}, \"member\": {member}}}");
    }
    format!("{{\"cam_R_m2c\": {}, \"cam_t_m2c\": {}, \"obj_id\": {}{joints}}}", rotation(&pose), mm(pose.translation.into()), o.obj_id)
}

enum Image<'a> {
    Rgb(PathBuf, &'a [u8]),
    Depth(PathBuf, &'a [u16]),
    Mask(PathBuf, &'a [bool]),
    Labels(PathBuf, &'a [u16]),
    #[cfg(feature = "exr")]
    Hdr(PathBuf, &'a [[f32; 4]]),
}

impl Image<'_> {
    fn save(&self, w: u32, h: u32) -> Result<()> {
        let started = std::time::Instant::now();
        let r = self.save_untimed(w, h);
        let name = match self {
            Image::Rgb(..) => "img.write_files(thread-s).rgb_png",
            Image::Depth(..) => "img.write_files(thread-s).depth_png",
            Image::Mask(..) => "img.write_files(thread-s).mask_png",
            Image::Labels(..) => "img.write_files(thread-s).label_png",
            #[cfg(feature = "exr")]
            Image::Hdr(..) => "img.write_files(thread-s).hdr_exr",
        };
        rrender::timing::add(name, started.elapsed());
        r
    }

    fn save_untimed(&self, w: u32, h: u32) -> Result<()> {
        match self {
            Image::Rgb(path, rgb) => image::save_buffer(path, rgb, w, h, image::ColorType::Rgb8)?,
            Image::Depth(path, values) | Image::Labels(path, values) => {
                use image::ImageEncoder;
                use image::codecs::png::{CompressionType, FilterType, PngEncoder};
                let bytes: Vec<u8> = values.iter().flat_map(|v| v.to_ne_bytes()).collect();
                let out = BufWriter::new(fs::File::create(path)?);
                PngEncoder::new_with_quality(out, CompressionType::Best, FilterType::Adaptive).write_image(
                    &bytes,
                    w,
                    h,
                    image::ExtendedColorType::L16,
                )?;
            }
            Image::Mask(path, mask) => {
                let bytes: Vec<u8> = mask.iter().map(|&m| if m { 255 } else { 0 }).collect();
                image::save_buffer(path, &bytes, w, h, image::ColorType::L8)?;
            }
            #[cfg(feature = "exr")]
            Image::Hdr(path, color) => {
                use exr::prelude::*;
                let channel = |name: &str, i: usize| {
                    AnyChannel::new(name, FlatSamples::F16(color.iter().map(|c| half::f16::from_f32(c[i])).collect()))
                };
                let channels = AnyChannels::sort(SmallVec::from_vec(vec![channel("R", 0), channel("G", 1), channel("B", 2)]));
                let layer = Layer::new((w as usize, h as usize), LayerAttributes::default(), Encoding::SMALL_FAST_LOSSLESS, channels);
                exr::prelude::Image::from_layer(layer).write().to_file(path).map_err(|e| rrender::Error::Exr(e.to_string()))?;
            }
        }
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, Default)]
struct Extent {
    pixels: usize,
    valid: usize,
    bbox: Option<[u32; 4]>,
}

impl Extent {
    fn add(&mut self, x: u32, y: u32, pixels: usize, valid: usize) {
        (self.pixels, self.valid) = (self.pixels + pixels, self.valid + valid);
        let b = self.bbox.get_or_insert([x, y, x, y]);
        *b = [b[0].min(x), b[1].min(y), b[2].max(x), b[3].max(y)];
    }
}
