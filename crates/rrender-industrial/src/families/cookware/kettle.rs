use std::f32::consts::{PI, TAU};

use glam::{Affine3A, Vec2, Vec3};
use rrender_model::{Joint, Material, Rng, Symmetry};

use super::hardware::{chunk_hulls, rivet, wall_plate};
use super::lid::{KnobStyle, Lid, LidSlots, LidStyle};
use super::shell::{self, Rim, Section, Walls};
use super::{range, surface};
use crate::Part;
use crate::families::handling::shapes::loft;
use crate::finish::{self, Grain};
use crate::hull::{self, Hull};
use crate::mesh::{self, Corner, Shape};
use crate::metric::MM;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum KettleStyle {
    Whistling,
    Enamel,
    Gooseneck,
    Electric,
    Copper,
    Tetsubin,
}

#[derive(Clone, Debug)]
pub struct Spout {
    pub length: f32,
    pub rise: f32,
    pub root_radius: f32,
    pub tip_radius: f32,
    pub root_height: f32,
    pub sway: f32,
    pub cut: f32,
    pub whistle: bool,
}

#[derive(Clone, Debug)]
pub struct Bail {
    pub rise: f32,
    pub wire: f32,
    pub grip_width: f32,
    pub grip_length: f32,
    pub wood: bool,
}

#[derive(Clone, Debug)]
pub struct Strap {
    pub rise: f32,
    pub width: f32,
    pub thick: f32,
    pub wood: bool,
}

#[derive(Clone, Debug)]
pub struct Rear {
    pub reach: f32,
    pub top: f32,
    pub bottom: f32,
    pub width: f32,
    pub thick: f32,
}

#[derive(Clone, Debug)]
pub enum KettleHandle {
    Bail(Bail),
    Strap(Strap),
    Rear(Rear),
    Electric { reach: f32, width: f32, thick: f32 },
}

#[derive(Clone, Debug)]
pub struct Kettle {
    pub style: KettleStyle,
    pub radius: f32,
    pub height: f32,
    pub opening: f32,
    pub shoulder: f32,
    pub taper: f32,
    pub dome: f32,
    pub collar: f32,
    pub wall: f32,
    pub spout: Spout,
    pub handle: KettleHandle,
    pub lid: Lid,
    pub folding: bool,
    pub color: Vec3,
    pub hobnail: Option<(f32, f32)>,
    pub base_height: f32,
}

impl Kettle {
    pub fn sample(rng: &mut Rng) -> Self {
        let style = rng.weighted(&[
            (KettleStyle::Whistling, 2.6),
            (KettleStyle::Enamel, 2.2),
            (KettleStyle::Gooseneck, 1.6),
            (KettleStyle::Electric, 2.2),
            (KettleStyle::Copper, 1.0),
            (KettleStyle::Tetsubin, 1.0),
        ]);
        match style {
            KettleStyle::Whistling => Self::whistling(rng),
            KettleStyle::Enamel => Self::enamel(rng),
            KettleStyle::Gooseneck => Self::gooseneck(rng),
            KettleStyle::Electric => Self::electric(rng),
            KettleStyle::Copper => Self::copper(rng),
            KettleStyle::Tetsubin => Self::tetsubin(rng),
        }
    }

    fn whistling(rng: &mut Rng) -> Self {
        let radius = range(rng, 85.0, 112.0) * MM;
        let height = radius * range(rng, 1.1, 1.45);
        let folding = rng.chance(0.55);
        let handle = KettleHandle::Bail(Bail {
            rise: range(rng, 62.0, 96.0) * MM,
            wire: range(rng, 2.4, 3.4) * MM,
            grip_width: range(rng, 16.0, 26.0) * MM,
            grip_length: range(rng, 0.46, 0.62),
            wood: rng.chance(0.2),
        });
        Self {
            style: KettleStyle::Whistling,
            radius,
            height,
            opening: range(rng, 44.0, 58.0) * MM,
            shoulder: range(rng, 0.28, 0.42),
            taper: range(rng, 0.0, 0.04),
            dome: range(rng, 1.7, 2.5),
            collar: range(rng, 4.0, 9.0) * MM,
            wall: range(rng, 0.7, 1.1) * MM,
            spout: Spout {
                length: range(rng, 80.0, 112.0) * MM,
                rise: range(rng, 0.9, 1.3),
                root_radius: range(rng, 13.0, 18.0) * MM,
                tip_radius: range(rng, 7.5, 11.0) * MM,
                root_height: height * range(rng, 0.22, 0.34),
                sway: 0.0,
                cut: range(rng, 0.3, 0.8),
                whistle: true,
            },
            lid: Lid::sample(rng, LidStyle::PressedSteel, KnobStyle::Mushroom, 2.0 * 50.0 * MM),
            handle,
            folding,
            color: Vec3::ONE,
            hobnail: None,
            base_height: range(rng, 2.0, 5.0) * MM,
        }
    }

    fn enamel(rng: &mut Rng) -> Self {
        let radius = range(rng, 90.0, 122.0) * MM;
        let height = radius * range(rng, 0.92, 1.25);
        let wood = rng.chance(0.4);
        let knob = if rng.chance(0.5) { KnobStyle::Mushroom } else { KnobStyle::Ball };
        let handle = if rng.chance(0.6) {
            KettleHandle::Strap(Strap {
                rise: range(rng, 55.0, 85.0) * MM,
                width: range(rng, 14.0, 22.0) * MM,
                thick: range(rng, 2.5, 4.0) * MM,
                wood,
            })
        } else {
            KettleHandle::Bail(Bail {
                rise: range(rng, 66.0, 96.0) * MM,
                wire: range(rng, 2.6, 3.6) * MM,
                grip_width: range(rng, 18.0, 28.0) * MM,
                grip_length: range(rng, 0.4, 0.6),
                wood,
            })
        };
        Self {
            style: KettleStyle::Enamel,
            radius,
            height,
            opening: range(rng, 44.0, 62.0) * MM,
            shoulder: range(rng, 0.22, 0.34),
            taper: range(rng, 0.0, 0.05),
            dome: range(rng, 1.7, 2.6),
            collar: range(rng, 5.0, 10.0) * MM,
            wall: range(rng, 0.9, 1.4) * MM,
            spout: Spout {
                length: range(rng, 90.0, 130.0) * MM,
                rise: range(rng, 0.75, 1.05),
                root_radius: range(rng, 15.0, 22.0) * MM,
                tip_radius: range(rng, 9.0, 14.0) * MM,
                root_height: height * range(rng, 0.2, 0.32),
                sway: 0.0,
                cut: range(rng, 0.4, 1.0),
                whistle: rng.chance(0.25),
            },
            lid: Lid::sample(rng, LidStyle::PressedSteel, knob, 2.0 * 54.0 * MM),
            handle,
            folding: false,
            color: surface::cookware_color(rng),
            hobnail: None,
            base_height: range(rng, 1.5, 3.5) * MM,
        }
    }

    fn gooseneck(rng: &mut Rng) -> Self {
        let radius = range(rng, 66.0, 86.0) * MM;
        let height = radius * range(rng, 1.45, 2.05);
        Self {
            style: KettleStyle::Gooseneck,
            radius,
            height,
            opening: range(rng, 40.0, 52.0) * MM,
            shoulder: range(rng, 0.0, 0.06),
            taper: range(rng, 0.2, 0.36),
            dome: 2.0,
            collar: range(rng, 6.0, 14.0) * MM,
            wall: range(rng, 0.8, 1.2) * MM,
            spout: Spout {
                length: range(rng, 95.0, 135.0) * MM,
                rise: range(rng, 0.92, 1.25),
                root_radius: range(rng, 8.0, 11.0) * MM,
                tip_radius: range(rng, 3.5, 5.0) * MM,
                root_height: height * range(rng, 0.12, 0.22),
                sway: range(rng, 0.65, 1.0),
                cut: range(rng, 0.3, 0.7),
                whistle: false,
            },
            lid: Lid::sample(rng, LidStyle::PressedSteel, KnobStyle::Ball, 2.0 * 46.0 * MM),
            handle: KettleHandle::Rear(Rear {
                reach: range(rng, 46.0, 66.0) * MM,
                top: height * range(rng, 0.78, 0.94),
                bottom: height * range(rng, 0.3, 0.42),
                width: range(rng, 16.0, 26.0) * MM,
                thick: range(rng, 11.0, 18.0) * MM,
            }),
            folding: false,
            color: *rng.choose(&[
                Vec3::splat(0.025),
                Vec3::new(0.02, 0.03, 0.06),
                Vec3::new(0.72, 0.72, 0.72),
                Vec3::new(0.84, 0.82, 0.76),
            ]),
            hobnail: None,
            base_height: range(rng, 1.5, 3.5) * MM,
        }
    }

    fn electric(rng: &mut Rng) -> Self {
        let radius = range(rng, 72.0, 92.0) * MM;
        let height = radius * range(rng, 2.0, 2.6);
        Self {
            style: KettleStyle::Electric,
            radius,
            height,
            opening: radius * range(rng, 0.68, 0.82),
            shoulder: range(rng, 0.0, 0.08),
            taper: range(rng, 0.0, 0.14),
            dome: 2.0,
            collar: range(rng, 10.0, 26.0) * MM,
            wall: range(rng, 1.8, 3.0) * MM,
            spout: Spout {
                length: 0.0,
                rise: 1.0,
                root_radius: 0.0,
                tip_radius: 0.0,
                root_height: 0.0,
                sway: 0.0,
                cut: 0.0,
                whistle: false,
            },
            lid: Lid::sample(rng, LidStyle::PressedSteel, KnobStyle::Mushroom, 2.0 * 40.0 * MM),
            handle: KettleHandle::Electric {
                reach: range(rng, 46.0, 64.0) * MM,
                width: range(rng, 28.0, 40.0) * MM,
                thick: range(rng, 18.0, 26.0) * MM,
            },
            folding: false,
            color: *rng.choose(&[
                Vec3::new(0.86, 0.85, 0.82),
                Vec3::splat(0.03),
                Vec3::new(0.05, 0.06, 0.09),
                Vec3::new(0.62, 0.1, 0.07),
                Vec3::new(0.42, 0.56, 0.54),
            ]),
            hobnail: None,
            base_height: range(rng, 14.0, 22.0) * MM,
        }
    }

    fn copper(rng: &mut Rng) -> Self {
        let radius = range(rng, 90.0, 118.0) * MM;
        let height = radius * range(rng, 0.95, 1.2);
        let wood = rng.chance(0.4);
        Self {
            style: KettleStyle::Copper,
            radius,
            height,
            opening: range(rng, 44.0, 60.0) * MM,
            shoulder: range(rng, 0.28, 0.42),
            taper: range(rng, 0.0, 0.05),
            dome: range(rng, 1.8, 2.8),
            collar: range(rng, 5.0, 9.0) * MM,
            wall: range(rng, 1.0, 1.6) * MM,
            spout: Spout {
                length: range(rng, 95.0, 130.0) * MM,
                rise: range(rng, 0.8, 1.1),
                root_radius: range(rng, 16.0, 22.0) * MM,
                tip_radius: range(rng, 9.0, 13.0) * MM,
                root_height: height * range(rng, 0.22, 0.32),
                sway: 0.0,
                cut: range(rng, 0.4, 1.0),
                whistle: false,
            },
            lid: Lid::sample(rng, LidStyle::PressedSteel, KnobStyle::Mushroom, 2.0 * 54.0 * MM),
            handle: KettleHandle::Strap(Strap {
                rise: range(rng, 62.0, 92.0) * MM,
                width: range(rng, 14.0, 20.0) * MM,
                thick: range(rng, 3.0, 5.0) * MM,
                wood,
            }),
            folding: false,
            color: Vec3::ONE,
            hobnail: None,
            base_height: range(rng, 1.5, 3.0) * MM,
        }
    }

    fn tetsubin(rng: &mut Rng) -> Self {
        let radius = range(rng, 72.0, 98.0) * MM;
        let height = radius * range(rng, 0.95, 1.3);
        Self {
            style: KettleStyle::Tetsubin,
            radius,
            height,
            opening: radius * range(rng, 0.48, 0.62),
            shoulder: range(rng, 0.4, 0.55),
            taper: range(rng, 0.0, 0.03),
            dome: range(rng, 1.6, 2.2),
            collar: range(rng, 3.0, 7.0) * MM,
            wall: range(rng, 3.5, 5.5) * MM,
            spout: Spout {
                length: range(rng, 55.0, 85.0) * MM,
                rise: range(rng, 0.75, 1.0),
                root_radius: range(rng, 13.0, 19.0) * MM,
                tip_radius: range(rng, 8.5, 12.0) * MM,
                root_height: height * range(rng, 0.3, 0.42),
                sway: 0.0,
                cut: range(rng, 0.2, 0.6),
                whistle: false,
            },
            lid: Lid::sample(rng, LidStyle::Cast, KnobStyle::Ball, 2.0 * 58.0 * MM),
            handle: KettleHandle::Bail(Bail {
                rise: range(rng, 62.0, 92.0) * MM,
                wire: range(rng, 3.0, 4.5) * MM,
                grip_width: 0.0,
                grip_length: 0.0,
                wood: false,
            }),
            folding: rng.chance(0.6),
            color: Vec3::ONE,
            hobnail: rng.chance(0.75).then(|| (range(rng, 8.0, 13.0) * MM, range(rng, 1.4, 2.4) * MM)),
            base_height: range(rng, 2.0, 5.0) * MM,
        }
    }

    fn pear_profile(&self) -> Vec<Vec2> {
        let (r, h, ro) = (self.radius, self.height, self.opening);
        let bottom = r * (1.0 - self.taper);
        let belly_y = h * (0.2 + 0.5 * self.shoulder);
        let top = h - self.collar;
        let lower = shell::profile(
            &[
                Vec2::new(bottom - 10.0 * MM, 0.0),
                Vec2::new(bottom - 2.0 * MM, 0.0),
                Vec2::new(bottom, self.base_height + 8.0 * MM),
                Vec2::new(r, belly_y),
            ],
            &[Corner::Sharp, Corner::Fillet(4.0 * MM), Corner::Fillet(9.0 * MM), Corner::Sharp],
            3.5 * MM,
        );
        let n = 40;
        let mut outside = lower;
        outside.extend((1..=n).map(|k| {
            let t = k as f32 / n as f32;
            let x = ro + (r - ro) * (1.0 - t.powf(self.dome)).max(0.0).powf(1.0 / self.dome);
            Vec2::new(x, belly_y + (top - belly_y) * t)
        }));
        outside.push(Vec2::new(ro, h));
        outside
    }

    fn straight_profile(&self) -> Vec<Vec2> {
        let (r, h, ro) = (self.radius, self.height, self.opening);
        let shoulder = r * (1.0 - self.taper);
        shell::profile(
            &[
                Vec2::new(r - 10.0 * MM, 0.0),
                Vec2::new(r - 2.0 * MM, 0.0),
                Vec2::new(r, self.base_height.min(6.0 * MM) + 8.0 * MM),
                Vec2::new(shoulder.max(ro + 6.0 * MM), h - self.collar),
                Vec2::new(ro, h),
            ],
            &[Corner::Sharp, Corner::Fillet(4.0 * MM), Corner::Fillet(10.0 * MM), Corner::Fillet(0.16 * r), Corner::Sharp],
            3.5 * MM,
        )
    }

    fn walls(&self) -> Walls {
        let outside = match self.style {
            KettleStyle::Gooseneck | KettleStyle::Electric => self.straight_profile(),
            _ => self.pear_profile(),
        };
        shell::walls(outside, self.wall, 1.5 * self.wall, 6.0 * MM, Rim::Rolled(1.2 * MM))
    }

    pub fn pivot(&self) -> f32 {
        self.height - 6.0 * MM
    }

    pub fn capacity(&self) -> f32 {
        0.8 * crate::families::glassware::capacity(&self.walls().vessel.inside())
    }

    fn surfaces(&self, rng: &mut Rng) -> KettleSurfaces {
        match self.style {
            KettleStyle::Whistling => {
                let body = finish::kitchen_stainless(rng, Grain::U).1;
                KettleSurfaces {
                    spout: body.clone(),
                    lid: finish::polished_stainless(rng),
                    knob: surface::phenolic(rng),
                    steel: finish::polished_stainless(rng),
                    body,
                }
            }
            KettleStyle::Enamel => {
                let body = surface::enamel(rng, self.color);
                KettleSurfaces {
                    spout: body.clone(),
                    lid: body.clone(),
                    knob: surface::phenolic(rng),
                    steel: finish::polished_stainless(rng),
                    body,
                }
            }
            KettleStyle::Gooseneck => {
                let body =
                    if self.color.length() < 0.2 { surface::enamel(rng, self.color) } else { finish::kitchen_stainless(rng, Grain::U).1 };
                KettleSurfaces {
                    spout: body.clone(),
                    lid: body.clone(),
                    knob: finish::wood(rng, Grain::V).1,
                    steel: finish::polished_stainless(rng),
                    body,
                }
            }
            KettleStyle::Electric => {
                let body =
                    if rng.chance(0.5) { surface::molded_plastic(rng, self.color) } else { finish::kitchen_stainless(rng, Grain::U).1 };
                let plastic = surface::molded_plastic(rng, Vec3::splat(0.03));
                KettleSurfaces { spout: body.clone(), lid: plastic.clone(), knob: plastic.clone(), steel: plastic, body }
            }
            KettleStyle::Copper => {
                let body = surface::hammered(surface::copper(rng), rng);
                KettleSurfaces {
                    spout: surface::copper(rng),
                    lid: body.clone(),
                    knob: finish::brass(rng, Grain::U),
                    steel: finish::brass(rng, Grain::U),
                    body,
                }
            }
            KettleStyle::Tetsubin => {
                let body = surface::seasoned_iron(rng);
                KettleSurfaces { spout: body.clone(), lid: body.clone(), knob: body.clone(), steel: body.clone(), body }
            }
        }
    }

    fn style_name(&self) -> &'static str {
        match self.style {
            KettleStyle::Whistling => "Whistling kettle",
            KettleStyle::Enamel => "Enamel kettle",
            KettleStyle::Gooseneck => "Gooseneck kettle",
            KettleStyle::Electric => "Electric kettle",
            KettleStyle::Copper => "Copper kettle",
            KettleStyle::Tetsubin => "Cast iron kettle",
        }
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let surfaces = self.surfaces(rng);
        let handle_kind = match (&self.handle, self.folding) {
            (KettleHandle::Bail(_), true) => "folding bail",
            (KettleHandle::Bail(_), false) => "fixed bail",
            (KettleHandle::Strap(_), _) => "strap handle",
            (KettleHandle::Rear(_), _) => "rear handle",
            (KettleHandle::Electric { .. }, _) => "side handle",
        };
        let mut part = Part::new("kettle", format!("{} {:.1} l, {handle_kind}", self.style_name(), self.capacity() * 1000.0));
        let body = part.material(surfaces.body);
        let spout_m = part.material(surfaces.spout);
        let lid_m = part.material(surfaces.lid);
        let knob_m = part.material(surfaces.knob.clone());
        let steel = part.material(surfaces.steel.clone());
        let walls = self.walls();
        let electric = self.style == KettleStyle::Electric;
        if electric {
            self.add_electric_shell(&mut part, rng, &walls, body, knob_m);
        } else {
            part.add(body, &walls.whole(160));
            self.add_lid(&mut part, rng, &walls, lid_m, steel, knob_m);
            self.add_spout(&mut part, rng, &walls, spout_m, knob_m);
        }
        part.hulls(shell::ring_hulls(&walls.vessel.outside, 3, 2.0 * self.wall, 10));
        if let Some((pitch, radius)) = self.hobnail {
            self.add_hobnails(&mut part, &walls, body, pitch, radius);
        }
        let kit = HandleKit { steel, steel_material: surfaces.steel.clone(), knob: knob_m, knob_material: surfaces.knob.clone() };
        self.add_handle(&mut part, rng, &kit);
        part.symmetry(Symmetry::none());
        part
    }

    fn add_lid(&self, part: &mut Part, rng: &mut Rng, walls: &Walls, lid: usize, metal: usize, knob: usize) {
        self.lid.add(part, rng, self.opening - 0.6 * MM, walls.rim_top + 0.3 * MM, LidSlots { shell: lid, metal, knob });
    }

    fn add_spout(&self, part: &mut Part, rng: &mut Rng, walls: &Walls, slot: usize, knob: usize) {
        let s = &self.spout;
        let y = s.root_height;
        let base = Vec3::new(walls.radius_at(y) - 4.0 * MM, y, 0.0);
        let path = spout_path(base, s);
        let radii: Vec<f32> = (0..path.len())
            .map(|i| {
                let t = i as f32 / (path.len() - 1) as f32;
                s.tip_radius + (s.root_radius - s.tip_radius) * (1.0 - t).powf(2.0)
            })
            .collect();
        part.add(slot, &spout_shape(&path, &radii, 0.5 * s.cut * s.tip_radius));
        let halves: Vec<Vec2> = radii.iter().map(|&r| Vec2::splat(r)).collect();
        part.hulls(chunk_hulls(&path, &halves, 2.0, Vec3::Z, 7));
        if s.whistle {
            add_whistle(part, rng, &path, s.tip_radius, knob);
        }
    }

    fn add_hobnails(&self, part: &mut Part, walls: &Walls, body: usize, pitch: f32, radius: f32) {
        let outside = Section::new(walls.vessel.outside.clone());
        let total = outside.length();
        let (from, to) = (0.34 * total, 0.86 * total);
        let dome: Vec<Vec2> =
            (0..=5).map(|k| 0.5 * PI * k as f32 / 5.0).map(|a| Vec2::new(radius * a.cos(), 0.75 * radius * a.sin())).collect();
        let mut profile = vec![Vec2::new(0.0, -0.5 * radius), Vec2::new(radius, -0.5 * radius)];
        profile.extend(dome);
        let stud = mesh::revolve(&profile, 10);
        let mut shape = Shape::new();
        let mut row = 0;
        let mut s = from;
        while s < to {
            let p = outside.point(s);
            let q = outside.point(s + 0.5 * MM);
            let tangent = (q - p).normalize_or(Vec2::Y);
            let normal = Vec2::new(tangent.y, -tangent.x);
            let count = (TAU * p.x / pitch).floor().max(6.0) as u32;
            let shift = if row % 2 == 1 { 0.5 } else { 0.0 };
            for k in 0..count {
                let a = TAU * (k as f32 + shift) / count as f32;
                let pos = Vec3::new(p.x * a.cos(), p.y, -p.x * a.sin());
                let out = Vec3::new(normal.x * a.cos(), normal.y, -normal.x * a.sin());
                shape.append(&stud.clone().transformed(mesh::along(pos, out)));
            }
            s += pitch * 0.92;
            row += 1;
        }
        part.add(body, &shape);
    }

    fn add_electric_shell(&self, part: &mut Part, rng: &mut Rng, walls: &Walls, body: usize, knob: usize) {
        let top = walls.rim_top;
        part.add(
            body,
            &shell::pour_lips(
                walls.whole(160),
                &[0.0],
                0.8 * self.height,
                self.height,
                rng.range(&(10.0..18.0)) * MM,
                rng.range(&(0.4..0.65)),
            ),
        );
        let cap = self.opening + 0.8 * MM;
        let dome = rng.range(&(2.0..7.0)) * MM;
        let section: Vec<Vec2> = (0..=16)
            .map(|k| {
                let x = cap * (1.0 - k as f32 / 16.0);
                Vec2::new(x, top + 3.0 * MM + dome * (1.0 - (x / cap).powi(2)).max(0.0).sqrt())
            })
            .collect();
        let mut profile = vec![Vec2::new(cap, top - 1.5 * MM)];
        profile.extend(section);
        part.add(knob, &mesh::revolve(&profile, 72));
        let button_radius = rng.range(&(10.0..16.0)) * MM;
        let button_at = Vec3::new(-0.55 * cap, top + 2.0 * MM + 0.8 * dome, 0.0);
        part.add(knob, &mesh::cylinder(button_radius, 0.0, 5.0 * MM, 1.2 * MM, 28).transformed(Affine3A::from_translation(button_at)));
        part.hull(hull::cylinder(cap, top - 1.5 * MM, top + 3.0 * MM + dome + 3.0 * MM));
        let base_r = self.radius * rng.range(&(1.0..1.05));
        let base = mesh::revolve(
            &mesh::rounded(
                &[
                    Vec2::new(0.0, -self.base_height),
                    Vec2::new(base_r, -self.base_height),
                    Vec2::new(base_r * 0.98, -0.2 * self.base_height),
                    Vec2::new(0.8 * base_r, 0.0),
                    Vec2::new(0.0, 0.0),
                ],
                &[Corner::Sharp, Corner::Fillet(1.5 * MM), Corner::Fillet(2.5 * MM), Corner::Fillet(1.5 * MM), Corner::Sharp],
                false,
            ),
            72,
        );
        part.add(knob, &base);
        part.hull(hull::cylinder(base_r, -self.base_height, 0.0));
        let tint = part.material(Material::plastic(Vec3::new(0.16, 0.24, 0.3), 0.08).clearcoat(1.0, 0.03));
        let window_y = 0.5 * self.height;
        let window =
            wall_plate(walls.radius_at(window_y), window_y, rng.range(&(7.0..12.0)) * MM, rng.range(&(0.38..0.56)) * self.height, 1.0 * MM);
        part.add(tint, &window.transformed(Affine3A::from_rotation_y(0.72 * PI)));
    }

    fn add_handle(&self, part: &mut Part, rng: &mut Rng, kit: &HandleKit) {
        match &self.handle {
            KettleHandle::Bail(bail) => self.add_bail(part, rng, bail, kit),
            KettleHandle::Strap(strap) => self.add_strap(part, rng, strap, kit),
            KettleHandle::Rear(rear) => self.add_rear(part, rear, kit.knob),
            KettleHandle::Electric { reach, width, thick } => self.add_electric_handle(part, *reach, *width, *thick, kit.knob),
        }
    }

    fn add_bail(&self, part: &mut Part, rng: &mut Rng, bail: &Bail, kit: &HandleKit) {
        let Bail { rise, wire, grip_width, grip_length, wood } = *bail;
        let y = self.pivot();
        let lug_x = self.opening + 12.0 * MM;
        for x in [-lug_x, lug_x] {
            part.add(
                kit.steel,
                &mesh::rounded_box(
                    Vec3::new(x - 3.0 * MM, y - 12.0 * MM, -5.0 * MM),
                    Vec3::new(x + 3.0 * MM, y + 5.0 * MM, 5.0 * MM),
                    1.0 * MM,
                ),
            );
            part.add(kit.steel, &rivet(2.4 * MM, Vec3::new(x, y - 5.0 * MM, 5.0 * MM), Vec3::Z));
        }
        let link = if self.folding {
            part.joint("handle", Joint::revolute("handle", 0, 0, Vec3::X, Vec3::new(0.0, y, 0.0), -1.35..1.35).at_rest(0.3))
        } else {
            0
        };
        let n = 32;
        let arch: Vec<Vec3> = (0..=n)
            .map(|k| {
                let t = k as f32 / n as f32;
                let x = -lug_x + 2.0 * lug_x * t;
                Vec3::new(x, y + rise * (1.0 - (2.0 * t - 1.0).powi(4)), 0.0)
            })
            .collect();
        let wire_m = part.material_on(link, kit.steel_material.clone());
        let half = vec![Vec2::splat(wire); arch.len()];
        part.add(wire_m, &loft(&arch, &half, 2.2, Vec3::Y, 16));
        for h in chunk_hulls(&arch, &half, 2.2, Vec3::Y, 8) {
            part.hull_on(link, h);
        }
        if grip_width > 0.0 && grip_length > 0.0 {
            let material = if wood { finish::wood(rng, Grain::U).1 } else { kit.knob_material.clone() };
            let grip_m = part.material_on(link, material);
            let span = (grip_length * n as f32 * 0.5).round() as usize;
            let (a, b) = (n as usize / 2 - span, n as usize / 2 + span);
            let path: Vec<Vec3> = arch[a..=b].iter().map(|p| *p + Vec3::Y * 2.5 * MM).collect();
            let halves: Vec<Vec2> = (0..path.len())
                .map(|i| {
                    let t = 2.0 * i as f32 / (path.len() - 1) as f32 - 1.0;
                    let round = (1.0 - t.powi(6)).max(0.05).sqrt();
                    Vec2::new(0.45 * grip_width, 0.5 * grip_width + 2.0 * MM * (t * 3.0).cos().abs()) * round
                })
                .collect();
            part.add(grip_m, &loft(&path, &halves, 2.4, Vec3::Y, 18));
            for h in chunk_hulls(&path, &halves, 2.4, Vec3::Y, 6) {
                part.hull_on(link, h);
            }
        }
    }

    fn add_strap(&self, part: &mut Part, rng: &mut Rng, strap: &Strap, kit: &HandleKit) {
        let Strap { rise, width, thick, wood } = *strap;
        let y = self.pivot();
        let x_back = -(self.opening + 8.0 * MM);
        let x_front = self.opening + 8.0 * MM;
        let n = 28;
        let arch: Vec<Vec3> = (0..=n)
            .map(|k| {
                let t = k as f32 / n as f32;
                Vec3::new(x_back + (x_front - x_back) * t, y + rise * (1.0 - (2.0 * t - 1.0).powi(4)), 0.0)
            })
            .collect();
        let halves = vec![Vec2::new(0.5 * thick, 0.5 * width); arch.len()];
        let shape = loft(&arch, &halves, 3.0, Vec3::Y, 14);
        part.add(kit.steel, &shape);
        for x in [x_back, x_front] {
            part.add(kit.steel, &rivet(0.2 * width, Vec3::new(x, y, 0.45 * width), Vec3::Z));
        }
        let span = n as usize / 4;
        let (a, b) = (n as usize / 2 - span, n as usize / 2 + span);
        let grip_path: Vec<Vec3> = arch[a..=b].iter().map(|p| *p + Vec3::Y * 0.5 * thick).collect();
        let grip_half: Vec<Vec2> = (0..grip_path.len())
            .map(|i| {
                let t = 2.0 * i as f32 / (grip_path.len() - 1) as f32 - 1.0;
                let round = (1.0 - t.powi(6)).max(0.05).sqrt();
                Vec2::new(0.7 * width, 0.55 * width) * round
            })
            .collect();
        let grip_slot = if wood { part.material(finish::wood(rng, Grain::U).1) } else { kit.knob };
        part.add(grip_slot, &loft(&grip_path, &grip_half, 2.4, Vec3::Y, 18));
        part.hulls(chunk_hulls(&arch, &halves, 3.0, Vec3::Y, 6));
        part.hulls(chunk_hulls(&grip_path, &grip_half, 2.4, Vec3::Y, 6));
    }

    fn add_rear(&self, part: &mut Part, rear: &Rear, grip: usize) {
        let Rear { reach, top, bottom, width, thick } = *rear;
        let rt = crate::vessel::radius_at(&self.walls().vessel.outside, top);
        let rb = crate::vessel::radius_at(&self.walls().vessel.outside, bottom);
        let pts = [
            Vec2::new(-(rt - 2.0 * MM), top),
            Vec2::new(-(rt + 0.55 * reach), top + 4.0 * MM),
            Vec2::new(-(rb.max(rt) + reach), 0.55 * (top + bottom) + 6.0 * MM),
            Vec2::new(-(rb + 0.55 * reach), bottom - 2.0 * MM),
            Vec2::new(-(rb - 2.0 * MM), bottom),
        ];
        let path: Vec<Vec3> = mesh::densify(
            &mesh::rounded(
                &pts,
                &[Corner::Sharp, Corner::Fillet(0.5 * reach), Corner::Fillet(0.7 * reach), Corner::Fillet(0.5 * reach), Corner::Sharp],
                false,
            ),
            4.0 * MM,
            false,
        )
        .into_iter()
        .map(|p| p.extend(0.0))
        .collect();
        let n = path.len() - 1;
        let halves: Vec<Vec2> = (0..=n)
            .map(|i| {
                let t = i as f32 / n as f32;
                let waist = 1.0 + 0.5 * ((2.0 * t - 1.0).abs().powi(4));
                Vec2::new(0.5 * width * waist, 0.5 * thick)
            })
            .collect();
        let shape = loft(&path, &halves, 2.6, Vec3::Z, 18);
        part.add(grip, &shape);
        part.hulls(chunk_hulls(&path, &halves, 2.6, Vec3::Z, 8));
    }

    fn add_electric_handle(&self, part: &mut Part, reach: f32, width: f32, thick: f32, grip: usize) {
        let (top, bottom) = (self.height * 0.8, self.height * 0.16);
        let outside = &self.walls().vessel.outside;
        let (rt, rb) = (crate::vessel::radius_at(outside, top), crate::vessel::radius_at(outside, bottom));
        let r = rt.max(rb);
        let pts = [
            Vec2::new(-(rt - 3.0 * MM), top),
            Vec2::new(-(r + reach), top + 6.0 * MM),
            Vec2::new(-(r + 0.85 * reach), bottom + 2.0 * MM),
            Vec2::new(-(rb - 3.0 * MM), bottom - 6.0 * MM),
        ];
        let path: Vec<Vec3> = mesh::densify(
            &mesh::rounded(&pts, &[Corner::Sharp, Corner::Fillet(0.7 * reach), Corner::Fillet(0.8 * reach), Corner::Sharp], false),
            5.0 * MM,
            false,
        )
        .into_iter()
        .map(|p| p.extend(0.0))
        .collect();
        let n = path.len() - 1;
        let halves: Vec<Vec2> = (0..=n)
            .map(|i| {
                let t = (2.0 * i as f32 / n as f32 - 1.0).abs();
                let thick_end = 1.0 + 0.8 * ((t - 0.75) / 0.25).max(0.0).powi(2);
                Vec2::new(0.5 * width * thick_end, 0.5 * thick)
            })
            .collect();
        part.add(grip, &loft(&path, &halves, 2.8, Vec3::Z, 20));
        part.hulls(chunk_hulls(&path, &halves, 2.8, Vec3::Z, 8));
    }
}

struct HandleKit {
    steel: usize,
    steel_material: Material,
    knob: usize,
    knob_material: Material,
}

struct KettleSurfaces {
    body: Material,
    spout: Material,
    lid: Material,
    knob: Material,
    steel: Material,
}

fn spout_path(base: Vec3, s: &Spout) -> Vec<Vec3> {
    let lean = s.rise.atan();
    let dir = Vec3::new(lean.cos(), lean.sin(), 0.0);
    let n = 28;
    (0..=n)
        .map(|k| {
            let t = k as f32 / n as f32;
            if s.sway > 0.0 {
                let up = t * t * (3.0 - 2.0 * t);
                let droop = 0.1 * s.sway * ((t - 0.82) / 0.18).max(0.0).powi(2);
                base + Vec3::new(s.length * (0.3 * t + 0.7 * t.powi(3)), s.length * s.rise * (up - droop), 0.0)
            } else {
                let c1 = base + Vec3::new(0.62 * s.length * dir.x, 0.05 * s.length, 0.0);
                let tip = base + dir * s.length;
                base * (1.0 - t) * (1.0 - t) + c1 * 2.0 * t * (1.0 - t) + tip * t * t
            }
        })
        .collect()
}

fn spout_shape(path: &[Vec3], radii: &[f32], cut: f32) -> Shape {
    let n = path.len();
    let sides = 22;
    let tangent = |i: usize| (path[(i + 1).min(n - 1)] - path[i.saturating_sub(1)]).normalize_or(Vec3::Y);
    let ring = |c: Vec3, t: Vec3, r: f32, cut: f32| -> Vec<Vec3> {
        let side = Vec3::Z;
        let up = t.cross(side).normalize_or(Vec3::Y);
        (0..sides)
            .map(|k| {
                let a = TAU * k as f32 / sides as f32;
                let (s, co) = a.sin_cos();
                c + side * (r * co) + up * (r * s) + t * (-cut * s)
            })
            .collect()
    };
    let mut rows: Vec<Vec<Vec3>> = Vec::with_capacity(n + 6);
    for i in 0..n {
        rows.push(ring(path[i], tangent(i), radii[i], if i == n - 1 { cut } else { 0.0 }));
    }
    let (tip, t, r) = (path[n - 1], tangent(n - 1), radii[n - 1]);
    let lip = 0.7 * MM;
    rows.push(ring(tip + t * lip, t, r - lip, cut));
    rows.push(ring(tip, t, r - 2.0 * lip, cut));
    rows.push(ring(tip - t * 6.0 * MM, t, r - 2.5 * lip, 0.0));
    rows.push(ring(tip - t * 28.0 * MM, t, r - 2.5 * lip, 0.0));
    let mut shape = mesh::grid(&rows, true).flipped();
    let last = rows[rows.len() - 1].clone();
    shape.fan(&last, true);
    shape
}

fn add_whistle(part: &mut Part, rng: &mut Rng, path: &[Vec3], tip_radius: f32, slot: usize) {
    let n = path.len();
    let tip = path[n - 1];
    let dir = (path[n - 1] - path[n - 3]).normalize_or(Vec3::Y);
    let length = rng.range(&(14.0..22.0)) * MM;
    let cap_r = tip_radius * rng.range(&(1.15..1.45));
    let section = mesh::rounded(
        &[Vec2::new(0.0, -2.0 * MM), Vec2::new(cap_r, -2.0 * MM), Vec2::new(cap_r, length), Vec2::new(0.0, length + 3.0 * MM)],
        &[Corner::Sharp, Corner::Fillet(2.0 * MM), Corner::Fillet(0.5 * cap_r), Corner::Sharp],
        false,
    );
    let placed = mesh::along(tip - dir * 2.0 * MM, dir);
    part.add(slot, &mesh::revolve(&section, 28).transformed(placed));
    let dark = part.material(Material::plastic(Vec3::splat(0.01), 0.8));
    let hole = mesh::cylinder(0.45 * cap_r, length + 2.8 * MM, length + 3.1 * MM, 0.0, 16);
    part.add(dark, &hole.transformed(placed));
    let side = Vec3::Z;
    let up = dir.cross(side).normalize_or(Vec3::Y);
    let lever_from = tip + up * cap_r * 0.9 - dir * 2.0 * MM;
    let lever_to = lever_from - dir * rng.range(&(28.0..44.0)) * MM + up * rng.range(&(6.0..12.0)) * MM;
    let lever: Vec<Vec3> = (0..=8).map(|k| lever_from.lerp(lever_to, k as f32 / 8.0)).collect();
    let lever_half: Vec<Vec2> = (0..=8).map(|k| Vec2::new(1.6 * MM, 6.0 * MM - 0.25 * MM * k as f32)).collect();
    part.add(slot, &loft(&lever, &lever_half, 2.4, up, 10));
    let hull_cap: Hull = hull::transformed(&hull::cylinder(cap_r, 0.0, length + 3.0 * MM), placed);
    part.hull(hull_cap);
}

pub fn kettle(rng: &mut Rng) -> Part {
    Kettle::sample(rng).build(rng)
}
