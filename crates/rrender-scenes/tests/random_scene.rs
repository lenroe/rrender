mod common;

use glam::Vec3;
use rrender::{Camera, Scene};
use rrender_model::Rng;
use rrender_scenes::assets::ObjectEntry;
use rrender_scenes::random_scene::RandomScene;
use rrender_scenes::tools::ScratchDir;

fn cube_objects(dir: &std::path::Path) -> Vec<ObjectEntry> {
    let mut obj = String::new();
    for i in 0..8 {
        let c = |b: i32| if i & b != 0 { 0.05 } else { -0.05 };
        obj += &format!("v {} {} {}\n", c(1), c(2), c(4) + 0.05);
    }
    for f in ["1 3 4 2", "5 6 8 7", "1 2 6 5", "3 7 8 4", "1 5 7 3", "2 4 8 6"] {
        obj += &format!("f {f}\n");
    }
    (0..6)
        .map(|k| {
            let path = dir.join(format!("cube{k}.obj"));
            std::fs::write(&path, &obj).unwrap();
            ObjectEntry { obj_id: 100 + k, name: format!("cube{k}"), path, size: None }
        })
        .collect()
}

#[test]
fn floating_objects_are_aimed_at_each_other() {
    let tmp = ScratchDir::new("random-scene").unwrap();
    let objects = cube_objects(tmp.path());
    let mut scene = Scene::new();
    let mut table = RandomScene::new(&mut scene, &objects, tmp.path()).unwrap();
    table.at_rest = 1..2;
    table.foreground.probability = 1.0;
    table.foreground.objects = 3..4;
    table.foreground.overlap = 1.0;
    let camera = Camera::look_at(Vec3::new(0.0, 0.8, 1.0), Vec3::ZERO, Vec3::Y, 0.8, 640, 480);
    let mut rng = Rng::new(3);
    for _ in 0..5 {
        table.randomize(&mut scene, &mut rng).unwrap();
        let resting: Vec<u32> = table.bop_objects(&scene).iter().map(|o| o.obj_id).collect();
        assert_eq!(resting.len(), 1);
        table.randomize_view(&mut scene, &camera, &mut rng);
        let floating: Vec<_> = table.bop_objects(&scene).into_iter().filter(|o| !resting.contains(&o.obj_id)).collect();
        assert_eq!(floating.len(), 3, "three objects float");
        let discs: Vec<(glam::Vec2, f32)> = floating
            .iter()
            .map(|o| {
                let p: Vec3 = scene.instance(o.instances[0]).transform.translation.into();
                let d = (p - camera.position()).length();
                (camera.project(p).unwrap(), 0.05 * camera.fy / d)
            })
            .collect();
        let overlapping = (0..3).any(|i| (i + 1..3).any(|j| discs[i].0.distance(discs[j].0) < discs[i].1 + discs[j].1));
        assert!(overlapping, "no two floating objects overlap in the image: {discs:?}");
        let ground = table.support().center.y;
        for o in &floating {
            let p: Vec3 = scene.instance(o.instances[0]).transform.translation.into();
            assert!(p.y - 0.087 > ground + table.foreground.lift - 1e-4, "floating at {p} above the support at {ground}");
            let d = (p - camera.position()).length();
            assert!(2.0 * 0.087 * camera.fy / d <= table.foreground.max_size * 480.0 + 1e-2, "{d} m from the camera");
        }
    }
}

#[test]
fn object_materials_are_drawn_anew_each_variation() {
    let tmp = ScratchDir::new("random-scene-materials").unwrap();
    let objects = cube_objects(tmp.path());
    let mut scene = Scene::new();
    let mut table = RandomScene::new(&mut scene, &objects, tmp.path()).unwrap();
    table.at_rest = 6..7;
    let mut rng = Rng::new(7);
    let materials = |scene: &Scene, table: &RandomScene| -> Vec<rrender_model::Material> {
        table.bop_objects(scene).iter().map(|o| scene.material(scene.instance(o.instances[0]).material).clone()).collect()
    };
    (table.materials.sheen_probability, table.materials.subsurface_probability) = (1.0, 1.0);
    table.randomize(&mut scene, &mut rng).unwrap();
    for m in materials(&scene, &table) {
        assert!(m.sheen_color.max_element() > 0.0 && m.subsurface > 0.0, "sheen and subsurface on every object: {m:?}");
        assert!(table.materials.ior.contains(&m.ior));
    }
    (table.materials.sheen_probability, table.materials.subsurface_probability) = (0.0, 0.0);
    table.randomize(&mut scene, &mut rng).unwrap();
    for m in materials(&scene, &table) {
        assert!(m.sheen_color == glam::Vec3::ZERO && m.sheen_color_texture.is_none() && m.subsurface == 0.0, "{m:?}");
    }
}

#[test]
fn models_in_copies_rest_as_one_part_or_a_mix_and_keep_their_materials() {
    use rrender_scenes::random_scene::{Composition, SceneModel};
    let tmp = ScratchDir::new("random-scene-copies").unwrap();
    let mut scene = Scene::new();
    let models: Vec<SceneModel> = (0..3)
        .map(|k| {
            let steel = rrender_model::Material::metal(Vec3::splat(0.6), 0.3)
                .with_finish(rrender_model::FinishLayer::new(rrender_model::Mask::Noise, 0.01).strength(0.5));
            let cube = rrender_model::Model {
                pieces: vec![rrender_model::Piece::new(rrender_model::Mesh::cuboid(Vec3::splat(0.02)), 0)],
                materials: vec![steel],
                ..Default::default()
            };
            SceneModel {
                obj_id: 100_000 + k,
                name: format!("cube{k}"),
                model: scene.add_model(&cube).unwrap(),
                symmetry: rrender_model::Symmetry::cyclic(Vec3::Y, 4),
                hulls: Some(vec![
                    (0..8)
                        .map(|i| Vec3::new(0.01, 0.01, 0.01) * Vec3::new([-1.0, 1.0][i & 1], [-1.0, 1.0][i >> 1 & 1], [-1.0, 1.0][i >> 2]))
                        .collect(),
                ]),
                copies: 20,
                own_materials: true,
                outlets: Vec::new(),
                links: None,
                assembly: None,
                weight: 1.0,
                mount: None,
            }
        })
        .collect();
    let mut table = RandomScene::with_models(&mut scene, models, tmp.path()).unwrap();
    (table.at_rest, table.sparse_probability) = (12..13, 0.0);
    assert_eq!(table.bop_models(&scene).len(), 3);
    assert_eq!(table.symmetry(100_001).map(|s| s.discrete.len()), Some(3));
    let mut rng = Rng::new(11);
    let count = |table: &mut RandomScene, scene: &mut Scene, rng: &mut Rng| {
        table.randomize(scene, rng).unwrap();
        let mut ids: Vec<u32> = table.bop_objects(scene).iter().map(|o| o.obj_id).collect();
        ids.dedup();
        ids.len()
    };
    table.composition = Composition { single_model_probability: 1.0, models: 2..4 };
    for _ in 0..3 {
        assert_eq!(count(&mut table, &mut scene, &mut rng), 1, "one model's copies only");
    }
    (table.sparse_probability, table.composition) = (1.0, Composition { single_model_probability: 0.0, models: 3..4 });
    for _ in 0..3 {
        table.randomize(&mut scene, &mut rng).unwrap();
        let objects = table.bop_objects(&scene);
        assert!((1..4).contains(&objects.len()), "{} at rest", objects.len());
        assert!(objects.iter().all(|o| o.obj_id == objects[0].obj_id), "one model");
    }
    table.sparse_probability = 0.0;
    table.composition = Composition { single_model_probability: 0.0, models: 3..4 };
    for _ in 0..3 {
        table.randomize(&mut scene, &mut rng).unwrap();
        let objects = table.bop_objects(&scene);
        let models: std::collections::HashSet<u32> = objects.iter().map(|o| o.obj_id).collect();
        assert_eq!(models.len(), 3, "all three models rest");
        assert!(objects.len() >= 10, "{} at rest", objects.len());
        for o in &objects {
            let m = scene.material(scene.instance(o.instances[0]).material);
            assert_eq!(m.metallic, 1.0);
            assert_eq!(m.finish.first().map(|l| l.mask), Some(rrender_model::Mask::Noise));
        }
    }
}

#[test]
fn dressing_is_in_no_annotated_object() {
    use rrender_scenes::bop::{Assembly, AssemblyMember};
    use rrender_scenes::random_scene::SceneModel;
    let tmp = ScratchDir::new("random-scene-dressing").unwrap();
    let mut scene = Scene::new();
    let pin_at = glam::Affine3A::from_translation(Vec3::new(0.0, 0.03, 0.0));
    let cable =
        rrender_model::Piece { dressing: true, ..rrender_model::Piece::new(rrender_model::Mesh::cuboid(Vec3::new(0.12, 0.01, 0.01)), 0) };
    let model = rrender_model::Model {
        pieces: vec![
            rrender_model::Piece::new(rrender_model::Mesh::cuboid(Vec3::new(0.1, 0.02, 0.1)), 0),
            rrender_model::Piece { local: pin_at, ..rrender_model::Piece::new(rrender_model::Mesh::cuboid(Vec3::splat(0.02)), 0) },
            cable,
        ],
        materials: vec![rrender_model::Material::default()],
        ..Default::default()
    };
    let pin = rrender_model::Model {
        pieces: vec![rrender_model::Piece::new(rrender_model::Mesh::cuboid(Vec3::splat(0.02)), 0)],
        materials: vec![rrender_model::Material::default()],
        ..Default::default()
    };
    let member = AssemblyMember { index: 0, obj_id: 100_001, link: 0, at: pin_at, parts: vec![1], joints: Vec::new() };
    let dressed = SceneModel {
        obj_id: 100_000,
        name: "dressed".into(),
        model: scene.add_model(&model).unwrap(),
        symmetry: rrender_model::Symmetry::none(),
        hulls: Some(vec![(0..8).map(|i| Vec3::new([-0.05, 0.05][i & 1], [-0.01, 0.04][i >> 1 & 1], [-0.05, 0.05][i >> 2])).collect()]),
        copies: 3,
        own_materials: true,
        links: None,
        assembly: Some(std::sync::Arc::new(Assembly { kind: "test".into(), complete: 100_000, members: vec![member] })),
        weight: 1.0,
        mount: None,
        outlets: Vec::new(),
    };
    let pin = SceneModel {
        obj_id: 100_001,
        name: "pin".into(),
        model: scene.add_model(&pin).unwrap(),
        hulls: None,
        copies: 0,
        assembly: None,
        ..dressed.clone()
    };
    let models = vec![dressed, pin];
    let mut table = RandomScene::with_models(&mut scene, models, tmp.path()).unwrap();
    table.at_rest = 3..4;
    table.randomize(&mut scene, &mut Rng::new(5)).unwrap();
    let objects = table.bop_objects(&scene);
    assert!(objects.len() >= 2, "{} objects", objects.len());
    for o in &objects {
        let expected = if o.obj_id == 100_000 { 2 } else { 1 };
        assert_eq!(o.instances.len(), expected, "object {}", o.obj_id);
        assert!(o.instances.iter().all(|&i| scene.instance(i).semantic != 0), "no cable among object {}'s instances", o.obj_id);
    }
}

#[test]
fn loose_parts_carry_cables_laid_anew_each_variation_as_no_object() {
    use rrender_industrial::cabling::{Cable, CableExit, Outlet};
    use rrender_scenes::random_scene::SceneModel;
    let tmp = ScratchDir::new("random-scene-cables").unwrap();
    let mut scene = Scene::new();
    let block = rrender_model::Model {
        pieces: vec![rrender_model::Piece::new(rrender_model::Mesh::cuboid(Vec3::new(0.06, 0.02, 0.03)), 0)],
        materials: vec![rrender_model::Material::default()],
        ..Default::default()
    };
    let exit = CableExit::new(Vec3::new(0.03, 0.0, 0.0), Vec3::X, 0.005);
    let cable = Cable { diameter: 0.005, ..Cable::cordset(&mut Rng::new(1)) };
    let models = vec![SceneModel {
        obj_id: 100_000,
        name: "sensor".into(),
        model: scene.add_model(&block).unwrap(),
        symmetry: rrender_model::Symmetry::none(),
        hulls: None,
        copies: 6,
        own_materials: true,
        links: None,
        assembly: None,
        weight: 1.0,
        mount: None,
        outlets: vec![Outlet::new(exit, cable).length(0.3..0.8).carried(1.0)],
    }];
    let mut table = RandomScene::with_models(&mut scene, models, tmp.path()).unwrap();
    table.at_rest = 4..5;
    table.cable.loose = 1.0;
    let mut rng = Rng::new(3);
    let mut meshes = Vec::new();
    for _ in 0..4 {
        table.randomize(&mut scene, &mut rng).unwrap();
        let cables: Vec<usize> =
            (0..scene.instances().len()).filter(|&i| scene.instances()[i].visible && scene.instances()[i].name == "cable").collect();
        assert!(!cables.is_empty(), "the resting parts carry their cables");
        assert!(table.cable_triangles() > 0);
        let objects = table.bop_objects(&scene);
        for &i in &cables {
            assert_eq!(scene.instances()[i].semantic, 0);
            assert!(objects.iter().all(|o| o.instances.iter().all(|k| k.0 as usize != i)), "a cable is no object's");
        }
        let surface = table.support().center.y;
        for &i in &cables {
            let b = scene.world_bounds(rrender::scene::InstanceId(i as u32));
            assert!(b.min.y > surface - 0.01 || b.min.y < surface - 0.3, "on the table or fallen off it: {b:?}");
        }
        meshes.push(scene.meshes().len());
    }
    assert!(meshes[3] <= meshes[0] + 8, "the cables' meshes are reused: {meshes:?}");
}

struct MountedTable {
    table: Box<dyn rrender_scenes::stage::Stage>,
    mounts: Vec<rrender_scenes::stage::Mount>,
}

impl rrender_scenes::stage::Stage for MountedTable {
    fn name(&self) -> &str {
        "mounted table"
    }
    fn supports(&self) -> &[rrender_scenes::stage::Support] {
        self.table.supports()
    }
    fn camera_space(&self) -> &rrender_scenes::stage::CameraSpace {
        self.table.camera_space()
    }
    fn randomize(
        &mut self,
        scene: &mut Scene,
        assets: &mut rrender_scenes::stage::StageAssets,
        rng: &mut Rng,
    ) -> rrender::Result<rrender_scenes::stage::Lighting> {
        self.table.randomize(scene, assets, rng)
    }
    fn mounts(&self) -> &[rrender_scenes::stage::Mount] {
        &self.mounts
    }
}

#[test]
fn mounts_hold_an_annotated_model_of_their_role_that_fits() {
    use rrender_scenes::random_scene::{Mounting, SceneModel};
    use rrender_scenes::stage::{Mount, Role, StageAssets};
    let tmp = ScratchDir::new("random-scene-mounts").unwrap();
    let mut scene = Scene::new();
    let model = |scene: &mut Scene, k: u32, size: Vec3, copies: u32, mount: Option<Mounting>| {
        let block = rrender_model::Model {
            pieces: vec![rrender_model::Piece::new(rrender_model::Mesh::cuboid(size), 0)],
            materials: vec![rrender_model::Material::default()],
            ..Default::default()
        };
        SceneModel {
            obj_id: 100_000 + k,
            name: format!("model{k}"),
            model: scene.add_model(&block).unwrap(),
            symmetry: rrender_model::Symmetry::none(),
            hulls: None,
            copies,
            own_materials: true,
            links: None,
            assembly: None,
            weight: 1.0,
            mount,
            outlets: Vec::new(),
        }
    };
    let light = Some(Mounting { role: Role::StackLight, upright: glam::Quat::IDENTITY, loose: false });
    let models = vec![
        model(&mut scene, 0, Vec3::splat(0.03), 5, None),
        model(&mut scene, 1, Vec3::new(0.05, 0.4, 0.05), 0, light),
        model(&mut scene, 2, Vec3::new(0.5, 0.1, 0.5), 0, light),
    ];
    let mut table = RandomScene::with_models(&mut scene, models, tmp.path()).unwrap();
    #[cfg(feature = "physics")]
    {
        table.physics = None;
    }
    assert_eq!(table.assets.mounts, vec![Role::StackLight]);
    fn build(scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> rrender::Result<Box<dyn rrender_scenes::stage::Stage>> {
        let table = rrender_scenes::stages::table::Table::build(scene, assets, rng)?;
        let pose = glam::Affine3A::from_translation(Vec3::new(1.5, 0.9, 0.0));
        let mount = Mount::new(pose, Role::StackLight, glam::Vec2::splat(0.06), 0.5, None);
        Ok(Box::new(MountedTable { table, mounts: vec![mount] }))
    }
    let mut rng = Rng::new(3);
    table.set_stage(&mut scene, build, &mut rng).unwrap();
    for _ in 0..4 {
        table.randomize(&mut scene, &mut rng).unwrap();
        assert_eq!(table.mounted().collect::<Vec<_>>(), ["model1"], "the slim model; the wide one does not fit");
        let objects = table.bop_objects(&scene);
        let pole: Vec<_> = objects.iter().filter(|o| o.obj_id == 100_001).collect();
        assert_eq!(pole.len(), 1, "annotated once");
        assert!(objects.iter().all(|o| o.obj_id != 100_002), "the slab never rests");
        let i = pole[0].instances[0];
        let b = scene.mesh_bounds(scene.instance(i).mesh).transform(&scene.instance(i).transform);
        assert!((b.min.y - 0.9).abs() < 0.002 && b.max.y < 0.9 + 0.5, "stands on the face: {b:?}");
        assert!(b.min.x > 1.5 - 0.061 && b.max.x < 1.5 + 0.061, "within the envelope: {b:?}");
    }
}

#[test]
fn scenes_draw_their_models_from_the_pool() {
    use rrender_scenes::stages::industrial::{FIRST_PART_ID, PartsPool, PoolSize};
    let tmp = ScratchDir::new("pool").unwrap();
    let library = rrender_scenes::assets::ObjectLibrary::discover(tmp.path());
    let (mut next_id, mut rng) = (FIRST_PART_ID, Rng::new(4));
    let pool = PartsPool::generate(PoolSize { parts: 40, assemblies: 3, mounts: 2, racks: 2, household: 0 }, &mut next_id, &mut rng);
    let ids: std::collections::HashSet<u32> = pool.models().map(|m| m.obj_id).collect();
    assert_eq!(ids.len(), pool.models().count(), "each model once");
    let robots: Vec<u32> = pool.models().filter(|m| m.name.starts_with("six_axis_robot")).map(|m| m.obj_id).collect();
    assert_eq!(robots.len(), 2);
    let mut drawn: Vec<std::collections::BTreeSet<u32>> = Vec::new();
    let mut seen_robots = std::collections::BTreeSet::new();
    for _ in 0..6 {
        let mut scene = Scene::new();
        let random = pool.random_scene(&mut scene, 8, &library, tmp.path(), &mut rng).unwrap();
        let models: std::collections::BTreeSet<u32> = random.bop_models(&scene).iter().map(|m| m.0).collect();
        assert!(models.iter().all(|id| ids.contains(id)), "only the pool's models");
        let robot: Vec<&u32> = robots.iter().filter(|r| models.contains(r)).collect();
        assert_eq!(robot.len(), 1, "one robot model of the two");
        seen_robots.insert(*robot[0]);
        drawn.push(models);
    }
    assert!(drawn.windows(2).all(|w| w[0] != w[1]), "each scene draws its own");
    assert_eq!(seen_robots.len(), 2, "both robots in some scene");

    let mut scene = Scene::new();
    let random = pool.datacenter_scene(&mut scene, tmp.path(), &mut rng).unwrap();
    let models: Vec<u32> = random.bop_models(&scene).iter().map(|m| m.0).collect();
    assert!(models.iter().all(|id| ids.contains(id)));
    assert!(!models.iter().any(|id| robots.contains(id)), "no industrial mount models in the data hall");
}

#[test]
fn scanned_scenes_draw_household_models() {
    use rrender_scenes::stage::Role;
    use rrender_scenes::stages::industrial::{FIRST_PART_ID, PartsPool, PoolSize, part_models};
    let tmp = ScratchDir::new("household").unwrap();
    let (mut next_id, mut rng) = (FIRST_PART_ID, Rng::new(6));
    let pool = PartsPool::generate(PoolSize { parts: 0, assemblies: 0, mounts: 0, racks: 0, household: 30 }, &mut next_id, &mut rng);
    let household: Vec<(u32, String)> = pool.models().map(|m| (m.obj_id, m.name.clone())).collect();
    assert_eq!(household.len(), 30);
    let family = |name: &str| rrender_industrial::family_of(name.split(' ').next().unwrap_or_default()).unwrap_or_default();
    assert!(household.iter().all(|(_, n)| rrender_industrial::HOUSEHOLD.contains(&family(n))), "{household:?}");
    assert!(pool.models().any(|m| matches!(m.mount.map(|m| m.role), Some(Role::Household(_)))), "some stand on household mounts");
    assert!(pool.models().all(|m| (1..=6).contains(&m.copies)));
    let mut scene = Scene::new();
    let random = pool.scanned_scene(&mut scene, &[], 4, tmp.path(), &mut rng).unwrap();
    let models: Vec<u32> = random.bop_models(&scene).iter().map(|m| m.0).collect();
    assert_eq!(models.len(), 4);
    assert!(models.iter().all(|id| household.iter().any(|(h, _)| h == id)));

    let parts = part_models(300, &mut next_id, &mut rng);
    let families: Vec<&str> = parts.iter().map(|m| family(&m.name)).collect();
    assert!(families.iter().all(|f| !["glassware", "cutlery", "cookware", "retail"].contains(f)), "{families:?}");
}

fn assert_poses_are_of_the_roots(table: &RandomScene, scene: &Scene) -> usize {
    use glam::Affine3A;
    use rrender_model::articulation::JointKind;
    let near = |a: Affine3A, b: Affine3A| a.abs_diff_eq(b, 1e-3);
    let objects = table.bop_objects(scene);
    let mut roots: Vec<Option<(Affine3A, Vec<Affine3A>)>> = Vec::new();
    let mut first_off_root = 0;
    for o in &objects {
        let first = scene.instance(o.instances[0]).transform;
        let pose = first * o.frame;
        if let Some((whole, index)) = o.part_of {
            let (root, links) = roots[whole].as_ref().expect("the assembly comes before its members");
            let assembly = table.assembly(objects[whole].obj_id).expect("an assembly");
            let member = assembly.members.iter().find(|m| m.index == index).expect("the member");
            assert!(near(pose, *root * links[member.link] * member.at), "member {index} of model {}", objects[whole].obj_id);
            roots.push(None);
            continue;
        }
        let links = match table.links(o.obj_id) {
            Some(links) => {
                let joints = &links.articulation.joints;
                assert_eq!(o.joints.len(), joints.len());
                let q: Vec<f32> =
                    joints.iter().zip(&o.joints).map(|(j, (_, v))| if j.kind == JointKind::Prismatic { v / 1000.0 } else { *v }).collect();
                links.articulation.link_transforms(&q)
            }
            None => vec![Affine3A::IDENTITY],
        };
        for &i in &o.instances {
            let at = scene.instance(i).transform;
            assert!(links.iter().any(|link| near(pose * *link, at)), "model {}: a piece is on none of its links", o.obj_id);
        }
        first_off_root += usize::from(!near(first, pose));
        roots.push(Some((pose, links)));
    }
    first_off_root
}

#[test]
fn jointed_parts_are_posed_by_their_root_whatever_link_the_first_piece_is_on() {
    use rrender_scenes::stages::industrial::{FIRST_PART_ID, part_model};
    const KINDS: [&str; 7] =
        ["rod_end", "spherical_plain_bearing", "conveyor_roller", "levelling_foot", "bldc_motor", "castor", "conveyor_drum"];
    let tmp = ScratchDir::new("random-scene-roots").unwrap();
    let (mut posed_off_root, mut kinds_posed) = (0, 0);
    for name in KINDS {
        let kind = rrender_industrial::find(name).unwrap();
        let mut rng = Rng::new(9);
        let off_root = |part: &rrender_industrial::Part| part.to_model().links().is_some_and(|l| l.of_part[0] != 0);
        let part =
            (0..24).map(|_| kind.generate(&mut rng)).find(off_root).unwrap_or_else(|| panic!("{name}: the first piece is on the root"));
        let mut scene = Scene::new();
        let model = part_model(&part, &mut FIRST_PART_ID.clone()).add_to(&mut scene).unwrap();
        let mut table = RandomScene::with_models(&mut scene, vec![model], tmp.path()).unwrap();
        let before = posed_off_root;
        for _ in 0..2 {
            table.randomize(&mut scene, &mut rng).unwrap();
            posed_off_root += assert_poses_are_of_the_roots(&table, &scene);
        }
        kinds_posed += usize::from(posed_off_root > before);
    }
    assert!(
        kinds_posed >= 5 && posed_off_root > 20,
        "{posed_off_root} parts of {kinds_posed} kinds had their first piece moved by a joint"
    );
}

#[test]
fn assemblies_and_their_members_are_posed_by_their_roots() {
    use rrender_scenes::stages::industrial::{FIRST_PART_ID, assembly_group};
    let tmp = ScratchDir::new("random-scene-assembly-roots").unwrap();
    let (mut next_id, mut rng) = (FIRST_PART_ID, Rng::new(12));
    let (mut members, mut jointed) = (0, 0);
    for _ in 0..10 {
        let mut scene = Scene::new();
        let models = assembly_group(&mut next_id, &mut rng).iter().map(|m| m.add_to(&mut scene).unwrap()).collect();
        let mut table = RandomScene::with_models(&mut scene, models, tmp.path()).unwrap();
        table.randomize(&mut scene, &mut rng).unwrap();
        assert_poses_are_of_the_roots(&table, &scene);
        let objects = table.bop_objects(&scene);
        members += objects.iter().filter(|o| o.part_of.is_some()).count();
        jointed += objects.iter().filter(|o| o.part_of.is_none() && !o.joints.is_empty()).count();
    }
    assert!(members > 20 && jointed > 0, "{members} members and {jointed} jointed assemblies were checked");
}

#[test]
fn every_member_of_a_data_hall_assembly_has_its_model_in_the_scene() {
    use rrender_scenes::stages::industrial::{FIRST_PART_ID, PartsPool, PoolSize};
    let tmp = ScratchDir::new("random-scene-hall-models").unwrap();
    let (mut next_id, mut rng) = (FIRST_PART_ID, Rng::new(2));
    let pool = PartsPool::generate(PoolSize { parts: 0, assemblies: 0, mounts: 0, racks: 3, household: 0 }, &mut next_id, &mut rng);
    for _ in 0..12 {
        let mut scene = Scene::new();
        let random = pool.datacenter_scene(&mut scene, tmp.path(), &mut rng).unwrap();
        let models: std::collections::HashSet<u32> = random.bop_models(&scene).iter().map(|m| m.0).collect();
        for id in &models {
            for member in random.assembly(*id).iter().flat_map(|a| &a.members) {
                assert!(models.contains(&member.obj_id), "model {id} has a member of model {}, which is not written", member.obj_id);
            }
        }
    }
}

#[test]
fn an_assembly_without_its_members_models_is_refused() {
    use rrender_scenes::bop::{Assembly, AssemblyMember};
    use rrender_scenes::random_scene::SceneModel;
    let tmp = ScratchDir::new("random-scene-members").unwrap();
    let mut scene = Scene::new();
    let cube = rrender_model::Model {
        pieces: vec![rrender_model::Piece::new(rrender_model::Mesh::cuboid(Vec3::splat(0.02)), 0)],
        materials: vec![rrender_model::Material::default()],
        ..Default::default()
    };
    let member = AssemblyMember { index: 0, obj_id: 7, link: 0, at: glam::Affine3A::IDENTITY, parts: vec![0], joints: Vec::new() };
    let model = SceneModel {
        obj_id: 3,
        name: "boxed".into(),
        model: scene.add_model(&cube).unwrap(),
        symmetry: rrender_model::Symmetry::none(),
        hulls: None,
        copies: 1,
        own_materials: true,
        outlets: Vec::new(),
        links: None,
        assembly: Some(std::sync::Arc::new(Assembly { kind: "test".into(), complete: 3, members: vec![member] })),
        weight: 1.0,
        mount: None,
    };
    let refused = RandomScene::with_models(&mut scene, vec![model], tmp.path()).err().expect("model 7 is missing");
    assert!(refused.to_string().contains("model 7"), "{refused}");
}

#[test]
fn the_same_seed_gives_the_same_scene() {
    use rrender_scenes::stages::industrial::{SetSize, object_set};
    use rrender_scenes::stages::{Objects, find};
    let tmp = ScratchDir::new("random-scene-seed").unwrap();
    let library = rrender_scenes::assets::ObjectLibrary::discover(tmp.path());
    let poses = |seed: u64| {
        let (mut scene, mut rng) = (Scene::new(), Rng::new(seed));
        let size = SetSize { parts: 6, ..SetSize::default() };
        let mut table = object_set(Objects::Parts, size, &mut scene, &library, tmp.path(), &mut rng).unwrap();
        let mut all = Vec::new();
        for stage in ["table", "bin"] {
            table.set_stage(&mut scene, find(stage).unwrap().build, &mut rng).unwrap();
            table.randomize(&mut scene, &mut rng).unwrap();
            let objects = table.bop_objects(&scene);
            all.extend(
                objects.iter().map(|o| (o.obj_id, (scene.instance(o.instances[0]).transform * o.frame).to_cols_array(), o.joints.clone())),
            );
        }
        all
    };
    let first = poses(31);
    assert!(first.len() > 8, "{} objects at rest", first.len());
    assert_eq!(first, poses(31), "a seed fixes the models, the stage and where everything comes to rest");
}
