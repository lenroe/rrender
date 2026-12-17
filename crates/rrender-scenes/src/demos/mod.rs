use std::path::Path;

use rrender::scene::{Camera, Scene};

mod alley;
mod kitchen;
mod lab;
mod living_room;
mod ruins;
mod warehouse;
mod workshop;

pub struct DemoScene {
    pub name: &'static str,
    pub description: &'static str,
    pub build: fn(assets: &Path, width: u32, height: u32) -> rrender::Result<(Scene, Camera)>,
}

pub const SCENES: &[DemoScene] = &[
    DemoScene {
        name: "sphere_test",
        description: "Material spheres on a checkered floor",
        build: |_, w, h| Ok(rrender::demo::sphere_test(w, h)),
    },
    DemoScene { name: "kitchen", description: "Kitchen counter corner in late sun, YCB groceries", build: kitchen::build },
    DemoScene { name: "living_room", description: "Living room at dusk, lamps and furniture", build: living_room::build },
    DemoScene { name: "workshop", description: "Cluttered workbench with tools", build: workshop::build },
    DemoScene { name: "lab", description: "Chemistry lab glassware and liquids", build: lab::build },
    DemoScene { name: "warehouse", description: "Warehouse aisle with racks and pallets", build: warehouse::build },
    DemoScene { name: "ruins", description: "Temple ruins at sunset", build: ruins::build },
    DemoScene { name: "alley", description: "Neon-lit alley at night after rain", build: alley::build },
];

pub fn find(name: &str) -> Option<&'static DemoScene> {
    SCENES.iter().find(|s| s.name == name)
}
