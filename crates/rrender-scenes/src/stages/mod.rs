use crate::stage::StageBuilder;

mod bin;
mod cell;
mod counter;
mod datacenter;
pub(crate) mod fits;
mod hall;
pub mod industrial;
mod line;
mod machine;
mod room;
mod room_table;
mod shelf;
mod shell;
mod stores;
pub mod table;
mod workbench;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Objects {
    Scanned,
    Parts,
    Datacenter,
}

const SCANNED: &[Objects] = &[Objects::Scanned];
const PARTS: &[Objects] = &[Objects::Parts];
const EITHER: &[Objects] = &[Objects::Scanned, Objects::Parts];
const DATACENTER: &[Objects] = &[Objects::Datacenter];

pub struct StageKind {
    pub name: &'static str,
    pub description: &'static str,
    pub build: StageBuilder,
    pub objects: &'static [Objects],
    pub share: f32,
}

impl StageKind {
    pub fn holds(&self, objects: Objects) -> bool {
        self.objects.contains(&objects)
    }
}

pub const STAGES: &[StageKind] = &[
    StageKind {
        name: "table",
        description: "Open table under an HDRI (FoundationPose's recipe)",
        build: table::Table::build,
        objects: EITHER,
        share: 1.0,
    },
    StageKind {
        name: "room_table",
        description: "Table or desk in a room with windows and ceiling lights",
        build: room_table::build,
        objects: SCANNED,
        share: 1.0,
    },
    StageKind {
        name: "shelf",
        description: "Bookcase, wire or steel shelving, pantry or wall shelves in a room, cluttered",
        build: shelf::build,
        objects: SCANNED,
        share: 1.0,
    },
    StageKind {
        name: "bin",
        description: "Tote, carton, basket or crate: floor, table, pallet, conveyor, robot cell",
        build: bin::build,
        objects: EITHER,
        share: 1.0,
    },
    StageKind {
        name: "cell",
        description: "Robot bin-picking cell in a factory hall: KLTs, trays, gitterboxes",
        build: cell::build,
        objects: PARTS,
        share: 1.0,
    },
    StageKind {
        name: "counter",
        description: "Kitchen, workshop or lab counter run against a wall",
        build: counter::build,
        objects: SCANNED,
        share: 1.0,
    },
    StageKind {
        name: "line",
        description: "Conveyor line in a factory hall: belts, inspection camera, feeders, robot",
        build: line::build,
        objects: PARTS,
        share: 1.0,
    },
    StageKind {
        name: "stores",
        description: "Small-parts store in a factory hall: boxes, flow racks, drawers, bin shelving, rack bay",
        build: stores::build,
        objects: PARTS,
        share: 1.0,
    },
    StageKind {
        name: "machine",
        description: "CNC machine tending: table, vise, fixture plate, chip pan, drawers, cobot and pallet stations",
        build: machine::build,
        objects: PARTS,
        share: 1.0,
    },
    StageKind {
        name: "workbench",
        description: "Assembly and inspection workbenches with kitting in a factory hall",
        build: workbench::build,
        objects: PARTS,
        share: 1.0,
    },
    StageKind {
        name: "datacenter",
        description: "Data hall: server cabinets in rows, a server pulled out for service, drives, DIMMs and optics on a cart",
        build: datacenter::build,
        objects: DATACENTER,
        share: 0.5,
    },
];

#[cfg(all(test, feature = "physics"))]
pub(crate) struct BoxDrop {
    pub size: glam::Vec3,
    pub boxes: usize,
    pub seeds: &'static [u64],
    pub min_kept: usize,
    pub randomize: bool,
    pub every_support: bool,
}

#[cfg(all(test, feature = "physics"))]
impl BoxDrop {
    pub fn check(&self, build: StageBuilder, inside: impl Fn(&crate::stage::Support, glam::Vec3) -> bool) {
        use glam::Affine3A;
        use rrender::Scene;
        use rrender::scene::InstanceId;
        use rrender_model::{Material, Mesh, Rng};

        let mut assets = crate::stage::StageAssets::open("missing");
        let mut physics = crate::physics::Physics::new(None);
        for &seed in self.seeds {
            let mut scene = Scene::new();
            let cube = scene.add_mesh(Mesh::cuboid(self.size)).unwrap();
            let mat = scene.add_material(Material::default());
            let objects: Vec<Vec<InstanceId>> = (0..self.boxes).map(|_| vec![scene.add_instance(cube, mat, Affine3A::IDENTITY)]).collect();
            let mut rng = Rng::new(seed);
            let mut stage = build(&mut scene, &mut assets, &mut rng).unwrap();
            if self.randomize {
                stage.randomize(&mut scene, &mut assets, &mut rng).unwrap();
            }
            let supports = stage.supports();
            for support in if self.every_support { supports } else { &supports[..1] } {
                let kept = physics.drop_objects(&mut scene, &objects, support, &mut rng).unwrap();
                assert!(kept >= self.min_kept, "seed {seed}: {kept} of {} kept", self.boxes);
                let to_support = support.frame().inverse();
                for o in objects.iter().filter(|o| scene.instance(o[0]).visible) {
                    let p = to_support.transform_point3(scene.instance(o[0]).transform.translation.into());
                    assert!(inside(support, p), "seed {seed}: off the support: {p}");
                }
            }
        }
    }
}

pub fn find(name: &str) -> Option<&'static StageKind> {
    STAGES.iter().find(|s| s.name == name)
}
