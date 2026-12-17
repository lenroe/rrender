use std::collections::{BTreeMap, HashMap};
use std::time::Instant;

use eframe::egui;
use rrender::{Camera, InstanceId, Outputs, Renderer, Scene};
use rrender_scenes::random_scene::RandomScene;

const HOVERED: egui::Color32 = egui::Color32::from_rgb(90, 200, 255);
const SELECTED: egui::Color32 = egui::Color32::from_rgb(255, 160, 40);
const OUTLINE: usize = 2;

#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Target {
    pub(crate) instances: Vec<InstanceId>,
    pub(crate) name: String,
    pub(crate) annotation: Option<Annotation>,
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Annotation {
    pub(crate) obj_id: u32,
    pub(crate) assembly: Option<(String, usize)>,
    pub(crate) member_of: Option<MemberOf>,
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) struct MemberOf {
    pub(crate) index: u32,
    pub(crate) kind: String,
    pub(crate) obj_id: u32,
    pub(crate) name: String,
}

impl Target {
    pub(crate) fn details(&self) -> Vec<String> {
        let Some(a) = &self.annotation else {
            return vec![format!("{} instances, not annotated", self.instances.len())];
        };
        let mut lines = vec![format!("BOP obj_id {}", a.obj_id)];
        if let Some((kind, members)) = &a.assembly {
            lines.push(format!("assembly {kind} of {members} members"));
        }
        if let Some(m) = &a.member_of {
            lines.push(format!("member {} of {} (obj_id {})", m.index, m.kind, m.obj_id));
            lines.push(m.name.clone());
        }
        lines
    }
}

#[derive(Default)]
pub(crate) struct Targets {
    list: Vec<Target>,
    by_label: HashMap<u32, (usize, usize)>,
}

impl Targets {
    pub(crate) fn new(scene: &Scene, annotations: Option<&RandomScene>) -> Self {
        let mut targets = Self::default();
        match annotations {
            Some(table) => {
                let name = |obj_id| table.name(obj_id).unwrap_or_default().to_string();
                let objects = table.bop_objects(scene);
                for (i, o) in objects.iter().enumerate() {
                    let assembly = match o.part_of {
                        None => table.assembly(o.obj_id).map(|a| (a.kind.clone(), a.members.len())),
                        Some(_) => None,
                    };
                    let member_of = o.part_of.map(|(whole, index)| {
                        let obj_id = objects[whole].obj_id;
                        let kind = table.assembly(obj_id).map_or_else(String::new, |a| a.kind.clone());
                        MemberOf { index, kind, obj_id, name: name(obj_id) }
                    });
                    let whole = o.part_of.map_or(i, |(whole, _)| whole);
                    for &inst in &o.instances {
                        targets.by_label.insert(scene.instance(inst).label, (i, whole));
                    }
                    let annotation = Some(Annotation { obj_id: o.obj_id, assembly, member_of });
                    targets.list.push(Target { instances: o.instances.clone(), name: name(o.obj_id), annotation });
                }
            }
            None => {
                let mut named: BTreeMap<&str, Vec<InstanceId>> = BTreeMap::new();
                for (i, inst) in scene.instances().iter().enumerate().filter(|(_, inst)| inst.visible && !inst.name.is_empty()) {
                    named.entry(&inst.name).or_default().push(InstanceId(i as u32));
                }
                for (name, instances) in named {
                    let k = targets.list.len();
                    for &i in &instances {
                        targets.by_label.insert(scene.instance(i).label, (k, k));
                    }
                    targets.list.push(Target { instances, name: name.to_string(), annotation: None });
                }
            }
        }
        targets
    }

    pub(crate) fn at(&self, label: u32, whole: bool) -> Option<&Target> {
        let &(own, object) = self.by_label.get(&label)?;
        Some(&self.list[if whole { object } else { own }])
    }
}

pub(crate) struct Ids {
    generation: u64,
    camera: Camera,
    labels: Vec<u32>,
    boxes: HashMap<u32, [usize; 4]>,
    targets: Targets,
}

impl Ids {
    pub(crate) fn read(
        renderer: &mut Renderer,
        scene: &Scene,
        camera: &Camera,
        annotations: Option<&RandomScene>,
    ) -> rrender::Result<Self> {
        let generation = renderer.generation();
        let frame = renderer.read_outputs(Outputs::IDS)?;
        let boxes = boxes(&frame.instance_id, camera.width as usize);
        Ok(Self { generation, camera: *camera, labels: frame.instance_id, boxes, targets: Targets::new(scene, annotations) })
    }

    pub(crate) fn at(&self, uv: egui::Vec2, whole: bool) -> Option<&Target> {
        let (w, h) = (self.camera.width, self.camera.height);
        if !(0.0..1.0).contains(&uv.x) || !(0.0..1.0).contains(&uv.y) {
            return None;
        }
        let (x, y) = ((uv.x * w as f32) as u32, (uv.y * h as f32) as u32);
        self.targets.at(self.labels[(y.min(h - 1) * w + x.min(w - 1)) as usize], whole)
    }
}

fn boxes(labels: &[u32], width: usize) -> HashMap<u32, [usize; 4]> {
    let mut boxes = HashMap::new();
    for (y, row) in labels.chunks_exact(width).enumerate() {
        let mut x = 0;
        while x < width {
            let (label, start) = (row[x], x);
            while x < width && row[x] == label {
                x += 1;
            }
            let b = boxes.entry(label).or_insert([start, y, x, y + 1]);
            *b = [b[0].min(start), b[1], b[2].max(x), y + 1];
        }
    }
    boxes
}

struct Overlay {
    generation: u64,
    instances: Vec<InstanceId>,
    hidden: bool,
    color: egui::Color32,
    texture: egui::TextureHandle,
    uv: egui::Rect,
}

pub(crate) struct Picker {
    ids: Option<Ids>,
    hovered: Option<Target>,
    pub(crate) selected: Option<Target>,
    pub(crate) whole_assemblies: bool,
    pub(crate) hidden_parts: bool,
    overlays: Vec<Overlay>,
    pub(crate) read_ms: Option<f32>,
    pub(crate) mask_ms: Option<f32>,
    pub(crate) error: Option<String>,
}

impl Picker {
    pub(crate) fn new() -> Self {
        Self {
            ids: None,
            hovered: None,
            selected: None,
            whole_assemblies: false,
            hidden_parts: false,
            overlays: Vec::new(),
            read_ms: None,
            mask_ms: None,
            error: None,
        }
    }

    pub(crate) fn clear(&mut self) {
        (self.ids, self.hovered, self.selected) = (None, None, None);
        self.overlays.clear();
    }

    pub(crate) fn refresh(
        &mut self,
        response: &egui::Response,
        renderer: &mut Renderer,
        scene: &Scene,
        annotations: Option<&RandomScene>,
        camera: &Camera,
    ) {
        let current = self.ids.as_ref().is_some_and(|ids| ids.generation == renderer.generation());
        if current || (response.hover_pos().is_none() && self.selected.is_none()) {
            return;
        }
        let start = Instant::now();
        match Ids::read(renderer, scene, camera, annotations) {
            Ok(ids) => {
                self.read_ms = Some(start.elapsed().as_secs_f32() * 1e3);
                self.selected = self.selected.take().filter(|s| ids.targets.list.contains(s));
                self.ids = Some(ids);
                self.error = None;
            }
            Err(e) => self.error = Some(format!("picking: {e}")),
        }
    }

    pub(crate) fn update(&mut self, ui: &egui::Ui, response: &egui::Response, rect: egui::Rect, renderer: &mut Renderer, scene: &Scene) {
        if ui.input(|i| i.key_pressed(egui::Key::Escape)) {
            self.selected = None;
        }
        let pointer = response.hover_pos();
        let Some(ids) = self.ids.as_ref().filter(|ids| ids.generation == renderer.generation()) else {
            self.hovered = None;
            return;
        };
        let whole = self.whole_assemblies != ui.input(|i| i.modifiers.alt);
        let uv = |p: egui::Pos2| (p - rect.min) / rect.size();
        self.hovered = pointer.and_then(|p| ids.at(uv(p), whole)).cloned();
        if response.clicked() {
            self.selected = self.hovered.clone();
        }

        let hovered = self.hovered.clone().filter(|h| self.selected.as_ref() != Some(h));
        let shown = [(self.selected.clone(), SELECTED, self.hidden_parts), (hovered, HOVERED, false)];
        let mut overlays = Vec::new();
        for (target, color, hidden) in shown.into_iter().filter_map(|(t, c, h)| Some((t?, c, h))) {
            if let Some(overlay) = self.overlay(ui.ctx(), renderer, scene, &target, color, hidden) {
                let to_screen = |p: egui::Pos2| rect.min + p.to_vec2() * rect.size();
                let at = egui::Rect::from_min_max(to_screen(overlay.uv.min), to_screen(overlay.uv.max));
                let full = egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0));
                ui.painter().image(overlay.texture.id(), at, full, egui::Color32::WHITE);
                overlays.push(overlay);
            }
        }
        self.overlays = overlays;
        if let (Some(target), Some(p)) = (&self.hovered, pointer) {
            name_tag(ui, rect, p, target);
        }
    }

    fn overlay(
        &mut self,
        ctx: &egui::Context,
        renderer: &mut Renderer,
        scene: &Scene,
        target: &Target,
        color: egui::Color32,
        hidden: bool,
    ) -> Option<Overlay> {
        let ids = self.ids.as_ref()?;
        let same =
            |o: &Overlay| o.generation == ids.generation && o.instances == target.instances && o.hidden == hidden && o.color == color;
        if let Some(k) = self.overlays.iter().position(same) {
            return Some(self.overlays.swap_remove(k));
        }
        let mask = if hidden {
            let start = Instant::now();
            match renderer.instance_masks(scene, &ids.camera, std::slice::from_ref(&target.instances)) {
                Ok(mut masks) => {
                    self.mask_ms = Some(start.elapsed().as_secs_f32() * 1e3);
                    masks.pop()
                }
                Err(e) => {
                    self.error = Some(format!("hidden parts: {e}"));
                    None
                }
            }
        } else {
            None
        };
        let (image, uv) = highlight(ids, scene, target, mask.as_deref(), color)?;
        let texture = ctx.load_texture("highlight", image, egui::TextureOptions::NEAREST);
        Some(Overlay { generation: ids.generation, instances: target.instances.clone(), hidden, color, texture, uv })
    }
}

fn highlight(
    ids: &Ids,
    scene: &Scene,
    target: &Target,
    hidden: Option<&[bool]>,
    color: egui::Color32,
) -> Option<(egui::ColorImage, egui::Rect)> {
    let (w, h) = (ids.camera.width as usize, ids.camera.height as usize);
    let mut own: Vec<u32> = target.instances.iter().map(|&i| scene.instance(i).label).collect();
    own.sort_unstable();
    let state = |i: usize| -> u8 { if own.binary_search(&ids.labels[i]).is_ok() { 2 } else { u8::from(hidden.is_some_and(|m| m[i])) } };
    let [mut x0, mut y0, mut x1, mut y1] = own
        .iter()
        .filter_map(|l| ids.boxes.get(l))
        .fold([w, h, 0, 0], |a, b| [a[0].min(b[0]), a[1].min(b[1]), a[2].max(b[2]), a[3].max(b[3])]);
    for (i, _) in hidden.iter().flat_map(|m| m.iter().enumerate()).filter(|(_, m)| **m) {
        let (x, y) = (i % w, i / w);
        (x0, y0, x1, y1) = (x0.min(x), y0.min(y), x1.max(x + 1), y1.max(y + 1));
    }
    if x0 >= x1 {
        return None;
    }
    let (bw, bh) = (x1 - x0, y1 - y0);
    let states: Vec<u8> = (y0..y1).flat_map(|y| (x0..x1).map(move |x| (x, y))).map(|(x, y)| state(y * w + x)).collect();
    let at = |x: isize, y: isize| -> u8 {
        if x < 0 || y < 0 || x >= bw as isize || y >= bh as isize { 0 } else { states[y as usize * bw + x as usize] }
    };
    let tint = |alpha: u8| egui::Color32::from_rgba_unmultiplied(color.r(), color.g(), color.b(), alpha);
    let mut pixels = Vec::with_capacity(bw * bh);
    for y in 0..bh as isize {
        for x in 0..bw as isize {
            let s = at(x, y);
            let edge =
                s > 0 && (1..=OUTLINE as isize).any(|d| [(d, 0), (-d, 0), (0, d), (0, -d)].iter().any(|&(dx, dy)| at(x + dx, y + dy) < s));
            let dash = (x0 as isize + x + y0 as isize + y) / 4 % 2 == 0;
            pixels.push(match (s, edge) {
                (0, _) => egui::Color32::TRANSPARENT,
                (2, true) => tint(255),
                (2, false) => tint(70),
                (_, true) if dash => tint(200),
                _ => tint(30),
            });
        }
    }
    let uv = egui::Rect::from_min_max(
        egui::pos2(x0 as f32 / w as f32, y0 as f32 / h as f32),
        egui::pos2(x1 as f32 / w as f32, y1 as f32 / h as f32),
    );
    Some((egui::ColorImage::new([bw, bh], pixels), uv))
}

fn name_tag(ui: &egui::Ui, rect: egui::Rect, p: egui::Pos2, target: &Target) {
    let mut text = target.name.clone();
    for line in target.details() {
        text += &format!("\n{line}");
    }
    if target.annotation.as_ref().is_some_and(|a| a.assembly.is_some() || a.member_of.is_some()) {
        text += "\nAlt: member or whole assembly";
    }
    let painter = ui.painter();
    let galley = painter.layout_no_wrap(text, egui::FontId::proportional(13.0), egui::Color32::WHITE);
    let size = galley.size() + egui::vec2(12.0, 8.0);
    let mut min = p + egui::vec2(16.0, 16.0);
    if min.x + size.x > rect.max.x {
        min.x = p.x - 16.0 - size.x;
    }
    if min.y + size.y > rect.max.y {
        min.y = p.y - 16.0 - size.y;
    }
    let frame = egui::Rect::from_min_size(min, size);
    painter.rect_filled(frame, 4.0, egui::Color32::from_black_alpha(200));
    painter.galley(frame.min + egui::vec2(6.0, 4.0), galley, egui::Color32::WHITE);
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use glam::{Affine3A, Vec3};
    use rrender::{Context, RenderSettings};
    use rrender_model::{Material, Mesh, Model, Piece, Rng};
    use rrender_scenes::bop::{Assembly, AssemblyMember};
    use rrender_scenes::random_scene::SceneModel;

    use super::*;

    fn model(scene: &mut Scene, obj_id: u32, name: &str, pieces: &[(Mesh, Vec3)], copies: u32) -> SceneModel {
        let pieces =
            pieces.iter().map(|(mesh, at)| Piece { local: Affine3A::from_translation(*at), ..Piece::new(mesh.clone(), 0) }).collect();
        let model = Model { pieces, materials: vec![Material::plastic(Vec3::splat(0.5), 0.4)], ..Default::default() };
        SceneModel {
            obj_id,
            name: name.into(),
            model: scene.add_model(&model).unwrap(),
            symmetry: rrender_model::Symmetry::none(),
            hulls: None,
            copies,
            own_materials: true,
            links: None,
            assembly: None,
            weight: 1.0,
            mount: None,
            outlets: Vec::new(),
        }
    }

    fn uv(ids: &Ids, i: usize) -> egui::Vec2 {
        let w = ids.camera.width as usize;
        egui::vec2(((i % w) as f32 + 0.5) / w as f32, ((i / w) as f32 + 0.5) / ids.camera.height as f32)
    }

    #[test]
    fn pixels_pick_the_annotated_object_its_member_and_assembly() {
        let ctx = match Context::headless() {
            Ok(ctx) => ctx,
            Err(e) => return eprintln!("skipping GPU test: {e}"),
        };
        let scratch = rrender_scenes::tools::ScratchDir::new("viewer-pick").unwrap();
        let dir = scratch.path();
        let mut scene = Scene::new();
        let plate = (Mesh::cuboid(Vec3::new(0.12, 0.01, 0.12)), Vec3::new(0.0, 0.005, 0.0));
        let pin = (Mesh::cuboid(Vec3::new(0.02, 0.08, 0.02)), Vec3::new(0.0, 0.05, 0.0));
        let mut assembly = model(&mut scene, 3, "plate with pin", &[plate.clone(), pin.clone()], 1);
        let member = |index: u32, obj_id: u32| AssemblyMember {
            index,
            obj_id,
            link: 0,
            at: Affine3A::IDENTITY,
            parts: vec![index as usize],
            joints: Vec::new(),
        };
        let members = vec![member(0, 1), member(1, 2)];
        assembly.assembly = Some(Arc::new(Assembly { kind: "test_fixture".into(), complete: 3, members }));
        let models = vec![
            model(&mut scene, 1, "plate", &[plate], 0),
            model(&mut scene, 2, "pin", &[pin], 0),
            assembly,
            model(&mut scene, 4, "cube", &[(Mesh::cuboid(Vec3::splat(0.05)), Vec3::new(0.0, 0.025, 0.0))], 1),
        ];
        let mut table = RandomScene::with_models(&mut scene, models, dir).unwrap();
        table.physics = None;
        table.at_rest = 2..3;
        table.composition.single_model_probability = 0.0;
        table.randomize(&mut scene, &mut Rng::new(5)).unwrap();
        let objects = table.bop_objects(&scene);
        let ids_of: Vec<u32> = objects.iter().map(|o| o.obj_id).collect();
        assert!(ids_of.contains(&3) && ids_of.contains(&4), "the assembly and the cube rest: {ids_of:?}");

        let at = Vec3::from(scene.instance(objects.iter().find(|o| o.obj_id == 3).unwrap().instances[0]).transform.translation);
        let camera = Camera::look_at(at + Vec3::new(0.0, 0.35, 0.3), at + Vec3::new(0.0, 0.04, 0.0), Vec3::Y, 0.9, 320, 240);
        let mut renderer = Renderer::new(&ctx);
        renderer.prepare(&scene, &camera, &RenderSettings::ground_truth());
        renderer.step();
        let ids = Ids::read(&mut renderer, &scene, &camera, Some(&table)).unwrap();
        let label = |obj_id: u32| scene.instance(objects.iter().find(|o| o.obj_id == obj_id).unwrap().instances[0]).label;
        let pixel = |label: u32| ids.labels.iter().position(|&l| l == label);

        let on_pin = pixel(label(2)).expect("the pin is in view");
        let pin = ids.at(uv(&ids, on_pin), false).unwrap();
        assert_eq!(pin.name, "pin");
        let member_of = MemberOf { index: 1, kind: "test_fixture".into(), obj_id: 3, name: "plate with pin".into() };
        assert_eq!(pin.annotation, Some(Annotation { obj_id: 2, assembly: None, member_of: Some(member_of) }));
        let whole = ids.at(uv(&ids, on_pin), true).unwrap();
        assert_eq!(whole.name, "plate with pin");
        assert_eq!(whole.annotation, Some(Annotation { obj_id: 3, assembly: Some(("test_fixture".into(), 2)), member_of: None }));
        assert_eq!(whole.details()[1], "assembly test_fixture of 2 members");
        let on_plate = pixel(label(1)).expect("the plate is in view");
        assert_eq!(ids.at(uv(&ids, on_plate), false).unwrap().name, "plate");
        assert_eq!(ids.at(uv(&ids, on_plate), true).unwrap().name, "plate with pin");
        if let Some(on_cube) = pixel(label(4)) {
            assert_eq!(ids.at(uv(&ids, on_cube), false).unwrap().name, "cube");
            assert_eq!(ids.at(uv(&ids, on_cube), true).unwrap().name, "cube");
        }
        let stage = ids.labels.iter().position(|&l| l != 0 && ids.targets.at(l, true).is_none()).expect("the stage is in view");
        assert_eq!(ids.at(uv(&ids, stage), false), None);
        if let Some(sky) = pixel(0) {
            assert_eq!(ids.at(uv(&ids, sky), false), None);
        }

        let (image, rect) = highlight(&ids, &scene, pin, None, SELECTED).unwrap();
        let w = camera.width as usize;
        let x0 = (rect.min.x * w as f32).round() as usize;
        let y0 = (rect.min.y * camera.height as f32).round() as usize;
        let shown = |x: usize, y: usize| image.pixels[(y - y0) * image.size[0] + x - x0].a() > 0;
        for (i, &l) in ids.labels.iter().enumerate() {
            let (x, y) = (i % w, i / w);
            let inside = (x0..x0 + image.size[0]).contains(&x) && (y0..y0 + image.size[1]).contains(&y);
            assert_eq!(l == label(2), inside && shown(x, y), "pixel {x}, {y}");
        }
        let hidden = renderer.instance_masks(&scene, &camera, std::slice::from_ref(&pin.instances)).unwrap().pop().unwrap();
        assert!(ids.labels.iter().zip(&hidden).all(|(&l, &h)| l != label(2) || h));
        let (with_hidden, _) = highlight(&ids, &scene, pin, Some(&hidden), SELECTED).unwrap();
        let count = |image: &egui::ColorImage| image.pixels.iter().filter(|p| p.a() > 0).count();
        assert_eq!(count(&with_hidden), hidden.iter().filter(|&&h| h).count());
        assert!(count(&with_hidden) >= count(&image));
    }

    #[test]
    fn unannotated_scenes_pick_instances_by_name() {
        let mut scene = Scene::new();
        let mesh = scene.add_mesh(Mesh::cuboid(Vec3::ONE)).unwrap();
        let material = scene.add_material(Material::plastic(Vec3::ONE, 0.5));
        let names = ["chair", "", "chair", "lamp", "lamp"];
        let instances: Vec<InstanceId> = names
            .iter()
            .map(|name| {
                let i = scene.add_instance(mesh, material, Affine3A::IDENTITY);
                scene.instance_mut(i).name = name.to_string();
                i
            })
            .collect();
        scene.instance_mut(instances[4]).visible = false;
        let targets = Targets::new(&scene, None);
        let label = |k: usize| scene.instance(instances[k]).label;
        let chair = targets.at(label(2), false).unwrap();
        assert_eq!((chair.name.as_str(), chair.instances.clone()), ("chair", vec![instances[0], instances[2]]));
        assert_eq!(chair.details(), ["2 instances, not annotated"]);
        assert_eq!(targets.at(label(3), true).unwrap().instances, [instances[3]]);
        assert!(targets.at(label(1), false).is_none() && targets.at(label(4), false).is_none());
    }
}
