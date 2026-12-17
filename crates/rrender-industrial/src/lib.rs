//! Procedural industrial parts and assemblies at standard sizes, built as meshes with collision hulls and joints.

pub mod assemblies;
pub mod assembly;
pub mod cabling;
pub mod check;
pub mod detail;
pub mod families;
pub mod finish;
pub mod hole;
pub mod hull;
pub mod mesh;
pub mod metric;
mod part;
pub mod sdf;
pub mod text;
pub mod vessel;

pub use part::{Part, Piece};
use rrender_model::Rng;
pub use rrender_model::{Joint, JointKind};

pub struct Kind {
    pub name: &'static str,
    pub description: &'static str,
    pub generate: fn(&mut Rng) -> Part,
}

impl Kind {
    pub fn generate(&self, rng: &mut Rng) -> Part {
        let mut part = (self.generate)(rng);
        part.recenter();
        part
    }
}

pub const FAMILIES: &[(&str, &[Kind])] = &[
    ("screws", families::screws::KINDS),
    ("nuts", families::nuts::KINDS),
    ("washers", families::washers::KINDS),
    ("pins", families::pins::KINDS),
    ("transmission", families::transmission::KINDS),
    ("bearings", families::bearings::KINDS),
    ("seals", families::seals::KINDS),
    ("springs", families::springs::KINDS),
    ("housings", families::housings::KINDS),
    ("fluid", families::fluid::KINDS),
    ("electrical", families::electrical::KINDS),
    ("handling", families::handling::KINDS),
    ("consumables", families::consumables::KINDS),
    ("molded", families::molded::KINDS),
    ("printing", families::printing::KINDS),
    ("motion", families::motion::KINDS),
    ("drives", families::drives::KINDS),
    ("switchgear", families::switchgear::KINDS),
    ("electronics", families::electronics::KINDS),
    ("pneumatics", families::pneumatics::KINDS),
    ("workholding", families::workholding::KINDS),
    ("packaging", families::packaging::KINDS),
    ("robotics", families::robotics::KINDS),
    ("datacenter", families::datacenter::KINDS),
    ("networking", families::networking::KINDS),
    ("glassware", families::glassware::KINDS),
    ("cutlery", families::cutlery::KINDS),
    ("cookware", families::cookware::KINDS),
    ("hand_tools", families::hand_tools::KINDS),
    ("retail", families::retail::KINDS),
];

pub fn kinds() -> impl Iterator<Item = &'static Kind> {
    FAMILIES.iter().flat_map(|(_, kinds)| kinds.iter())
}

pub fn find(name: &str) -> Option<&'static Kind> {
    kinds().find(|k| k.name == name)
}

pub fn family(name: &str) -> Option<&'static [Kind]> {
    FAMILIES.iter().find(|(f, _)| *f == name).map(|(_, k)| *k)
}

pub const HOUSEHOLD: &[&str] = &["glassware", "cutlery", "cookware", "hand_tools", "retail"];

pub fn household_kinds() -> impl Iterator<Item = &'static Kind> {
    FAMILIES.iter().filter(|(f, _)| HOUSEHOLD.contains(f)).flat_map(|(_, kinds)| kinds.iter())
}

pub fn family_of(name: &str) -> Option<&'static str> {
    FAMILIES.iter().find(|(_, kinds)| kinds.iter().any(|k| k.name == name)).map(|(f, _)| *f)
}

pub fn sample(rng: &mut Rng) -> Part {
    let all: Vec<&Kind> = kinds().collect();
    rng.choose(&all).generate(rng)
}
