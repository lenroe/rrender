pub mod bottles;
pub mod drinking;
pub mod jars;
pub mod label;
pub mod shell;

pub use bottles::{BeerBottle, BeerLabel, BeerShape, BottleClosure, LabelStyle, WaterBottle, WaterForm, Wine, WineBottle, WineShape};
pub use drinking::{
    BeerMug, JugForm, MeasuringJug, MugForm, MugMaterial, Relief, StemStyle, Tint, Tumbler, TumblerForm, WineForm, WineGlass,
};
pub use jars::{Contents, JarForm, LidStyle, ScrewJar, Vase, VaseForm, VaseSurface};

use glam::{Vec2, Vec3};
use rrender_model::{Rng, Symmetry};

use crate::Kind;
use crate::finish::GlassTint;
use crate::mesh;

pub const KINDS: &[Kind] = &[
    Kind {
        name: "tumbler",
        description: "Drinking glass in 19 forms: water, rocks, cut crystal, highball, shaker and nonic pints, beaker, paneled, faceted, fluted, ringed, hobnail, hammered, hand-blown, jar, printed, tucked heel, bodega, basket cut",
        generate: drinking::tumbler,
    },
    Kind {
        name: "shot_glass",
        description: "Shot glass 20–100 ml: straight, tapered, paneled, heavy, printed, measured with pour lines, tall, square or stemmed cordial, thick sham base",
        generate: drinking::shot_glass,
    },
    Kind {
        name: "wine_glass",
        description: "Wine and stem glass: Bordeaux, Burgundy, white, flute, trumpet, coupe, tulip, goblet, port, cocktail, roemer or stemless; pulled, knopped, baluster, twist, faceted or prunted stems; etched, gilt or cut decoration",
        generate: drinking::wine_glass,
    },
    Kind {
        name: "beer_mug",
        description: "Beer mug 0.25–1.5 l with a handle: straight seidel, dimpled pint, thumbprint litre, paneled, footed glass, stoneware stein with optional pewter lid, metal tankard or hammered copper",
        generate: drinking::beer_mug,
    },
    Kind {
        name: "measuring_jug",
        description: "Measuring jug 250 ml–2 l: borosilicate, pressed glass, polypropylene, clear plastic, stainless, enamel or aluminium, with pour spout, handle and scales in ml, cups and ounces",
        generate: drinking::measuring_jug,
    },
    Kind {
        name: "wine_bottle",
        description: "Wine bottle 187–1500 ml: Bordeaux, Burgundy, flute, sparkling or bocksbeutel; punt, cork, foil capsule, wax dip, screw cap or sparkling foil; paper labels, liquid fill",
        generate: bottles::wine_bottle,
    },
    Kind {
        name: "beer_bottle",
        description: "Beer bottle 330–750 ml: longneck, steinie, euro, stubby, swing-top or abbey shape, crown cap, foil neck or wire bail stopper, printed labels, embossing, beer fill",
        generate: bottles::beer_bottle,
    },
    Kind {
        name: "water_bottle",
        description: "Water bottle 0.33–2 l: ribbed, smooth, waisted, sport-cap or ultralight PET, soft squeeze, glass with aluminium cap or stainless with loop lid; labels and water fill",
        generate: bottles::water_bottle,
    },
    Kind {
        name: "screw_jar",
        description: "Glass jar: straight, shouldered, canning, quilted, hexagonal, squat or tall; threaded neck, twist-off or two-piece band lid on a screw joint, food contents, paper labels, embossing",
        generate: jars::screw_jar,
    },
    Kind {
        name: "vase",
        description: "Glass vase: cylinder, bud, bulb, flared, trumpet, ginger, tapered or hand-blown; cut, swirled, hobnail, pressed or ruffled; clear, tinted, frosted, opaque or iridescent",
        generate: jars::vase,
    },
];

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Pattern {
    Plain,
    Fluted(u32),
    Faceted(u32),
    Dimpled(u32),
    Ribbed(f32),
}

impl Pattern {
    pub fn sample(rng: &mut Rng) -> Self {
        match rng.below(10) {
            0..=5 => Self::Plain,
            6 => Self::Fluted(*rng.choose(&[12, 16, 20, 24])),
            7 | 8 => Self::Faceted(*rng.choose(&[6, 8, 10, 12, 14])),
            _ => Self::Ribbed(rng.range(&(0.004..0.008))),
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Self::Plain => "plain",
            Self::Fluted(_) => "fluted",
            Self::Faceted(_) => "faceted",
            Self::Dimpled(_) => "dimpled",
            Self::Ribbed(_) => "ribbed",
        }
    }

    fn around(self) -> u32 {
        match self {
            Self::Fluted(n) | Self::Faceted(n) | Self::Dimpled(n) => n,
            Self::Plain | Self::Ribbed(_) => 0,
        }
    }

    pub fn segments(self, r: f32) -> u32 {
        let base = mesh::segments_for(r).max(64);
        match self.around() {
            0 => base,
            n => {
                let per = match self {
                    Self::Faceted(_) => 4,
                    _ => 8,
                };
                (base.div_ceil(n) * n).max(per * n)
            }
        }
    }

    pub fn symmetry(self) -> Symmetry {
        match self.around() {
            0 => Symmetry::revolution(Vec3::Y),
            n => Symmetry::cyclic(Vec3::Y, n),
        }
    }

    pub fn radius(self, r: f32, theta: f32, y: f32, band: (f32, f32), depth: f32) -> f32 {
        let fade = 0.003f32.min(0.25 * (band.1 - band.0));
        let w = mesh::ease((y - band.0) / fade) * mesh::ease((band.1 - y) / fade);
        if w <= 0.0 {
            return r;
        }
        let cut = match self {
            Self::Plain => 0.0,
            Self::Fluted(n) => depth * (0.5 + 0.5 * (n as f32 * theta).cos()).powi(3),
            Self::Faceted(n) => (r - mesh::polygon_radius(n, r - depth, 0.0, theta)).max(0.0),
            Self::Dimpled(n) => {
                let pitch = std::f32::consts::TAU * r / n as f32;
                let row = ((y - band.0) / pitch).floor();
                let v = (y - band.0) / pitch - row - 0.5;
                let shift = if row as i32 % 2 == 0 { 0.0 } else { 0.5 };
                let u = (theta * n as f32 / std::f32::consts::TAU + shift).rem_euclid(1.0) - 0.5;
                let d2 = (u * u + v * v) / 0.16;
                depth * (1.0 - d2).max(0.0)
            }
            Self::Ribbed(pitch) => depth * (0.5 + 0.5 * (std::f32::consts::TAU * (y - band.0) / pitch).cos()).powi(4),
        };
        r - cut * w
    }
}

pub fn capacity(inside: &[Vec2]) -> f32 {
    inside
        .windows(2)
        .map(|w| {
            let (a, b) = (w[0], w[1]);
            std::f32::consts::PI * (a.x * a.x + a.x * b.x + b.x * b.x) / 3.0 * (a.y - b.y).abs()
        })
        .sum()
}

fn glass_name(tint: GlassTint, frosted: bool) -> String {
    match (frosted, tint) {
        (true, GlassTint::Clear) => "frosted".into(),
        (true, _) => format!("frosted {}", tint.name()),
        (false, _) => tint.name().into(),
    }
}
