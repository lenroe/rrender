use std::f32::consts::{FRAC_PI_2, PI};

use crate::stage::{Cabling, CameraSpace, Fill, Lighting, Mount, Stage, StageAssets, Support, Views};
use glam::{Affine3A, Vec2, Vec3};
use rrender::Result;
use rrender::scene::Scene;
use rrender_model::{Aabb, Material, Rng};

use super::hall::{Hall, Look, Request};
use crate::parts::fixtures::Stock;
use crate::parts::place::{at, at_yaw, yaw_of};
use crate::parts::print;
use crate::parts::stores::{self, Bed, Ctx, Level, Place, Unit};

#[derive(Clone, Copy, Debug, PartialEq)]
enum Theme {
    Boxes,
    Supermarket,
    Drawers,
    Bins,
    Rack,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Kind {
    Shelving,
    Louvre,
    FlowRack,
    Drawers,
    RackBay,
}

#[derive(Clone, Copy, Debug)]
enum Spec {
    Shelving { size: Vec3, theme: Theme },
    Louvre { width: f32, depth: f32 },
    FlowRack { lanes: usize, klt: Vec2, lane: f32, pick: f32 },
    Drawers { size: Vec3, pull: f32 },
    RackBay { depth: f32 },
}

impl Spec {
    fn draw(kind: Kind, theme: Theme, rng: &mut Rng) -> Self {
        match kind {
            Kind::Shelving => {
                let depths: &[f32] = match theme {
                    Theme::Boxes => &[0.4, 0.5, 0.5, 0.6],
                    Theme::Bins => &[0.3, 0.4, 0.4, 0.5],
                    _ => &[0.4, 0.5, 0.6],
                };
                let size = Vec3::new(*rng.choose(&[0.75, 1.0, 1.0, 1.3]), rng.range(&(1.8..2.4)), *rng.choose(depths));
                Spec::Shelving { size, theme }
            }
            Kind::Louvre => Spec::Louvre { width: rng.range(&(1.0..2.0)), depth: rng.range(&(0.5..0.6)) },
            Kind::FlowRack => {
                let klt = *rng.choose(&[Vec2::new(0.4, 0.3), Vec2::new(0.4, 0.3), Vec2::new(0.3, 0.2), Vec2::new(0.6, 0.4)]);
                let lanes = ((2.2 - 0.09) / (klt.y + 0.035)).floor().min(2.0 + rng.below(4) as f32) as usize;
                let deep = 2 + rng.below(3);
                let lane = (deep as f32 * (klt.x + 0.004) + 0.03).clamp(0.7, 1.6);
                let pick = if rng.chance(0.65) { rng.range(&(0.3..0.45)) } else { 0.0 };
                Spec::FlowRack { lanes, klt, lane, pick }
            }
            Kind::Drawers => {
                let size =
                    Vec3::new(*rng.choose(&[0.56, 0.72, 0.72, 1.02]), *rng.choose(&[0.8, 1.0, 1.0, 1.2, 1.45]), *rng.choose(&[0.57, 0.72]));
                Spec::Drawers { size, pull: rng.range(&(0.6..0.95)) * (size.z - 0.05) }
            }
            Kind::RackBay => Spec::RackBay { depth: 1.1 },
        }
    }

    fn footprint(&self) -> Vec2 {
        match *self {
            Spec::Shelving { size, .. } => Vec2::new(size.x, size.z + 0.02),
            Spec::Louvre { width, depth } => Vec2::new(width, depth),
            Spec::FlowRack { lanes, klt, lane, pick } => Vec2::new(lanes as f32 * (klt.y + 0.035) + 0.09, lane + pick + 0.02),
            Spec::Drawers { size, pull } => Vec2::new(size.x + 0.02, size.z + pull + 0.04),
            Spec::RackBay { depth } => Vec2::new(2.88, depth + 0.05),
        }
    }

    fn mix(theme: Theme) -> &'static [(Level, f32)] {
        match theme {
            Theme::Boxes => &[(Level::Boxes, 0.75), (Level::Klts, 0.1), (Level::Dividers, 0.1), (Level::Cartons, 0.05)],
            Theme::Supermarket => &[(Level::Klts, 0.6), (Level::Boxes, 0.25), (Level::Cartons, 0.15)],
            Theme::Bins => &[(Level::Dividers, 0.7), (Level::Boxes, 0.2), (Level::Cartons, 0.1)],
            _ => &[(Level::Boxes, 0.4), (Level::Dividers, 0.3), (Level::Klts, 0.2), (Level::Cartons, 0.1)],
        }
    }

    fn build(&self, ctx: &mut Ctx, pose: Affine3A, max_height: f32, rng: &mut Rng) -> Result<Unit> {
        match *self {
            Spec::Shelving { size, theme } => stores::shelving(ctx, pose, size, Self::mix(theme), rng),
            Spec::Louvre { width, depth } => stores::louvre_rack(ctx, pose, width, depth, rng),
            Spec::FlowRack { lanes, klt, lane, pick } => stores::flow_rack(ctx, pose, lanes, klt, lane, pick, rng),
            Spec::Drawers { size, pull } => stores::drawer_cabinet(ctx, pose, size, pull, rng),
            Spec::RackBay { depth } => stores::rack_bay(ctx, pose, depth, max_height, rng),
        }
    }
}

struct Run {
    theme: Theme,
    pieces: Vec<(f32, Spec)>,
    cart_side: f32,
    cart: bool,
}

const CART_SPACE: f32 = 1.2;

impl Run {
    fn draw(rng: &mut Rng) -> Self {
        let theme = rng.weighted(&[
            (Theme::Boxes, 0.25),
            (Theme::Supermarket, 0.22),
            (Theme::Drawers, 0.2),
            (Theme::Bins, 0.18),
            (Theme::Rack, 0.15),
        ]);
        let (first, others): (Kind, &[(Kind, f32)]) = match theme {
            Theme::Boxes => (Kind::Shelving, &[(Kind::Shelving, 0.5), (Kind::Louvre, 0.4), (Kind::Drawers, 0.1)]),
            Theme::Supermarket => (Kind::FlowRack, &[(Kind::FlowRack, 0.6), (Kind::Shelving, 0.25), (Kind::Louvre, 0.15)]),
            Theme::Drawers => (Kind::Drawers, &[(Kind::Drawers, 0.55), (Kind::Shelving, 0.3), (Kind::Louvre, 0.15)]),
            Theme::Bins => (Kind::Shelving, &[(Kind::Shelving, 0.75), (Kind::Drawers, 0.15), (Kind::Louvre, 0.1)]),
            Theme::Rack => (Kind::RackBay, &[(Kind::Shelving, 0.5), (Kind::FlowRack, 0.3), (Kind::Drawers, 0.2)]),
        };
        let target = rng.range(&(2.4..4.8));
        let mut pieces = vec![(0.0, Spec::draw(first, theme, rng))];
        let mut length = pieces[0].1.footprint().x;
        for _ in 0..8 {
            let spec = Spec::draw(rng.weighted(others), theme, rng);
            let gap = if rng.chance(0.6) { rng.range(&(0.0..0.08)) } else { rng.range(&(0.2..0.6)) };
            let width = spec.footprint().x;
            if length + gap + width > target + 0.3 {
                break;
            }
            pieces.push((gap, spec));
            length += gap + width;
        }
        rng.shuffle(&mut pieces);
        pieces[0].0 = 0.0;
        let cart = rng.chance(if theme == Theme::Supermarket { 0.75 } else { 0.5 });
        Self { theme, pieces, cart_side: if rng.chance(0.5) { 1.0 } else { -1.0 }, cart }
    }

    fn length(&self) -> f32 {
        self.pieces.iter().map(|(gap, s)| gap + s.footprint().x).sum()
    }

    fn depth(&self) -> f32 {
        self.pieces.iter().map(|(_, s)| s.footprint().y).fold(0.0, f32::max)
    }
}

struct Placed {
    volume: Aabb,
    solids: Vec<Aabb>,
    bodies: Vec<Option<Aabb>>,
}

struct Spot {
    unit: usize,
    index: usize,
    bed: Bed,
    fill: usize,
    bounds: Aabb,
}

pub struct Stores {
    hall: Hall,
    units: Vec<Placed>,
    spots: Vec<Spot>,
    fills: Vec<Fill>,
    supports: Vec<Support>,
    space: CameraSpace,
    cabling: Cabling,
}

pub fn build(scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<Box<dyn Stage>> {
    Ok(Box::new(build_stores(scene, assets, rng)?))
}

fn build_stores(scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<Stores> {
    let run = Run::draw(rng);
    let aisle = rng.range(&(1.0..1.4));
    let half = Vec2::new((run.length() + CART_SPACE) * 0.5 + 0.05, (run.depth() + aisle) * 0.5);
    let look = (run.theme == Theme::Rack && rng.chance(0.6)).then_some(Look::Logistics);
    let wall = rng.chance(0.6).then_some(true);
    let mut plan = None;
    let hall = Hall::build_with(scene, assets, rng, Request { half, wall, look }, |hall, scene, _, rng| {
        plan = Some(lay_out(hall, scene, &run, rng)?);
        Ok(())
    })?;
    let (units, spots, fills) = plan.expect("laid out in the shell");
    let space = hall.space.clone();
    let cabling = hall.cabling(Vec::new(), Vec::new());
    Ok(Stores { hall, units, spots, fills, supports: Vec::new(), space, cabling })
}

fn weight(place: Place) -> f32 {
    match place {
        Place::SightBox | Place::Drawer | Place::Gitterbox => 1.0,
        Place::Board | Place::Ledge => 0.9,
        Place::Klt => 0.7,
        Place::Cart => 0.6,
    }
}

fn reach(bed: &Bed) -> (f32, f32) {
    let open = match bed.place {
        Place::Gitterbox => 0.75,
        Place::Drawer | Place::Cart | Place::Ledge => 0.45,
        Place::Board => 0.15,
        Place::SightBox | Place::Klt => -0.15,
    };
    let lo = (bed.rim / (1.3 * bed.half.y.max(0.03))).atan().max(open);
    let hi = if bed.clearance.is_finite() { bed.clearance.atan2(bed.cover.max(0.02)) } else { 1.5 };
    (lo, hi.min(1.5))
}

fn can_hold(bed: &Bed) -> bool {
    let (lo, hi) = reach(bed);
    bed.level
        && (0.15..1.75).contains(&bed.y())
        && bed.half.min_element() >= 0.06
        && bed.clearance > 0.1
        && !(matches!(bed.place, Place::Drawer | Place::Cart) && bed.clearance.is_finite())
        && hi - lo >= 0.15
}

fn pick_beds(beds: &[Bed], rng: &mut Rng) -> Vec<usize> {
    let mut fit: Vec<usize> = (0..beds.len()).filter(|&b| can_hold(&beds[b])).collect();
    rng.shuffle(&mut fit);
    let mut places: Vec<Place> = Vec::new();
    for &b in &fit {
        if !places.contains(&beds[b].place) {
            places.push(beds[b].place);
        }
    }
    let Some(&place) = places.get(rng.below(places.len().max(1))) else { return Vec::new() };
    let first = *fit.iter().find(|&&b| beds[b].place == place).expect("a bed of each place");
    let mut out = vec![first];
    if rng.chance(0.6) {
        let other = fit.iter().find(|&&b| beds[b].place != place).or(fit.iter().find(|&&b| b != first));
        out.extend(other.copied());
    }
    out
}

fn lay_out(hall: &mut Hall, scene: &mut Scene, run: &Run, rng: &mut Rng) -> Result<(Vec<Placed>, Vec<Spot>, Vec<Fill>)> {
    let (zone, half) = (hall.zone, hall.zone_half);
    let tex = scene.add_texture(print::bin_labels(rng.below(1000) as u32))?;
    let labels = scene.add_material(Material { base_color_texture: Some(tex), ..Material::plastic(Vec3::ONE, 0.5) });
    hall.supplies.worn(scene, labels, rng)?;
    let max_height = (hall.size.y - 1.7).min(4.5);
    let mut ctx = Ctx::new(&mut *scene, &mut hall.supplies, &hall.shop, &hall.palette, labels);

    let mut built: Vec<(Unit, Affine3A)> = Vec::new();
    let start = -half.x + 0.05 + if run.cart_side < 0.0 { CART_SPACE } else { 0.0 };
    let mut x = start;
    for (gap, spec) in &run.pieces {
        x += gap;
        let width = spec.footprint().x;
        let pose = zone * at(Vec3::new(x + width * 0.5, 0.0, -half.y));
        built.push((spec.build(&mut ctx, pose, max_height, rng)?, pose));
        x += width;
    }
    let mut stock = Stock::new(ctx.scene, ctx.supplies, rng)?;
    let mut chosen: Vec<(usize, usize)> = Vec::new();
    for (u, (unit, _)) in built.iter().enumerate() {
        chosen.extend(pick_beds(&unit.beds, rng).into_iter().map(|b| (u, b)));
    }
    if run.cart || chosen.is_empty() {
        let end = if run.cart_side < 0.0 { -half.x + 0.05 + CART_SPACE * 0.5 } else { x + CART_SPACE * 0.5 };
        let turn = if rng.chance(0.5) { 0.0 } else { FRAC_PI_2 } + rng.range(&(-0.15..0.15));
        let z = -half.y + rng.range(&(0.65..0.9)).min(2.0 * half.y - 0.6);
        let pose = zone * at_yaw(Vec3::new(end, 0.0, z), turn);
        let cart = stores::picking_cart(&mut ctx, pose, rng)?;
        let u = built.len();
        chosen.extend(pick_beds(&cart.beds, rng).into_iter().map(|b| (u, b)));
        built.push((cart, pose));
    }

    let mut spots = Vec::new();
    for (u, (unit, _)) in built.iter().enumerate() {
        for (b, bed) in unit.beds.iter().enumerate() {
            let amount = rng.range(&(0.3..0.9));
            if chosen.contains(&(u, b)) {
                spots.push(Spot { unit: u, index: b, bed: bed.clone(), fill: stock.fills.len(), bounds: Aabb::EMPTY });
                stock.fills.push(bed.fill(amount));
            } else if bed.y() < 2.0 && rng.chance(0.85) {
                stock.add(bed.fill(amount), rng);
            }
        }
    }
    let kit = std::mem::take(&mut ctx.kit);
    hall.triangles += kit.build(scene, "stores")?;
    let (fills, triangles) = stock.finish(scene)?;
    hall.triangles += triangles;

    let mut placed = Vec::new();
    let mut reserved = Vec::new();
    for (unit, pose) in &built {
        let volume = unit.extent.transform(pose);
        reserved.push(volume);
        placed.push(Placed { volume, solids: unit.solids.clone(), bodies: unit.beds.iter().map(|b| b.body).collect() });
    }
    for spot in &mut spots {
        let (unit, _) = &built[spot.unit];
        let z0 = unit.front.map_or(-half.y - 0.5, |f| -half.y + f);
        spot.bounds = Aabb { min: Vec3::new(-half.x - 0.8, 0.25, z0), max: Vec3::new(half.x + 0.8, 2.1, half.y + 1.1) }.transform(&zone);
    }
    reserved.push(Aabb { min: Vec3::new(-half.x, 0.0, -half.y), max: Vec3::new(half.x, 2.5, half.y) }.transform(&zone));
    hall.reserve("stores", reserved, false);
    hall.focus = zone.transform_point3(Vec3::new(0.0, 1.0, -half.y + 0.5 * run.depth()));
    Ok((placed, spots, fills))
}

fn views(bed: &Bed, robot: bool) -> Views {
    let (g0, g1) = reach(bed);
    let big = bed.place == Place::Gitterbox;
    let distance = match (big, robot) {
        (false, false) => 0.55..1.1,
        (false, true) => 0.4..0.75,
        (true, false) => 0.75..1.3,
        (true, true) => 0.5..1.0,
    };
    let mid = (distance.start + distance.end) * 0.5;
    let (e0, e1) = if robot { (0.35, 1.5) } else { (1.35, 1.85) };
    let el = |e: f32| ((e - bed.y()) / mid).clamp(-1.0, 1.0).asin();
    let (lo, hi) = (g0.max(el(e0)), g1.min(el(e1)));
    let (lo, hi) = if hi - lo >= 0.12 {
        (lo, hi)
    } else if el(e0) > g1 - 0.12 {
        ((g1 - 0.2).max(g0), g1)
    } else if el(e1) < g0 + 0.12 {
        (g0, (g0 + 0.2).min(g1))
    } else {
        let c = (lo + hi) * 0.5;
        ((c - 0.1).max(g0), (c + 0.1).min(g1))
    };
    let side = match bed.place {
        Place::SightBox => 0.5,
        Place::Board | Place::Klt => 0.6,
        Place::Gitterbox => 0.7,
        Place::Ledge => 1.0,
        Place::Drawer => 1.1,
        Place::Cart => PI,
    };
    Views { azimuth: -side..side, elevation: lo..hi, distance, target_jitter: (bed.half.min_element() * 0.3).clamp(0.01, 0.12) }
}

impl Stage for Stores {
    fn name(&self) -> &str {
        "stores"
    }

    fn supports(&self) -> &[Support] {
        &self.supports
    }

    fn camera_space(&self) -> &CameraSpace {
        &self.space
    }

    fn bright_spots(&self) -> &[Vec3] {
        &self.hall.bright
    }

    fn fills(&self) -> &[Fill] {
        &self.fills
    }

    fn mounts(&self) -> &[Mount] {
        &self.hall.mounts
    }

    fn cabling(&self) -> Option<&Cabling> {
        Some(&self.cabling)
    }

    fn randomize(&mut self, scene: &mut Scene, assets: &mut StageAssets, rng: &mut Rng) -> Result<Lighting> {
        self.hall.randomize_light(scene, assets, rng)?;
        let count = |place: Place| self.spots.iter().filter(|s| s.bed.place == place).count() as f32;
        let weights: Vec<f32> = self.spots.iter().map(|s| weight(s.bed.place) / count(s.bed.place)).collect();
        let k = rng.weighted_index(&weights);
        for (i, s) in self.spots.iter().enumerate() {
            self.fills[s.fill].support = (i == k).then_some(0);
        }
        let spot = &self.spots[k];
        let bed = &spot.bed;
        let support = Support {
            center: bed.pose.translation.into(),
            yaw: yaw_of(bed.pose),
            half: (bed.half - Vec2::splat(0.006)).max(Vec2::splat(0.01)),
            surface: bed.half,
            clearance: bed.clearance,
            obstacles: bed.obstacles.clone(),
            views: views(bed, rng.chance(0.45)),
        };
        let base = &self.hall.space;
        let mut blockers = base.blockers.clone();
        for (u, unit) in self.units.iter().enumerate() {
            if u != spot.unit {
                blockers.push(unit.volume);
                continue;
            }
            blockers.extend(unit.solids.iter().copied());
            blockers.extend(unit.bodies.iter().enumerate().filter(|&(b, _)| b != spot.index).filter_map(|(_, b)| *b));
        }
        blockers.extend(bed.front);
        let bounds = Aabb { min: base.bounds.min.max(spot.bounds.min), max: base.bounds.max.min(spot.bounds.max) };
        self.space = CameraSpace { bounds, blockers };
        self.supports = vec![support];
        Ok(Lighting { exposure: None })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stores_build_with_views_of_every_spot() {
        let mut assets = crate::stages::room::tests::no_assets();
        let intrinsics = rrender::Camera::look_at(Vec3::Z, Vec3::ZERO, Vec3::Y, 0.44, 64, 48);
        let (mut missed, mut tried) = (0, 0);
        let mut places = std::collections::HashMap::new();
        for seed in 0..24 {
            let mut scene = Scene::new();
            let mut rng = Rng::new(seed);
            let start = std::time::Instant::now();
            let mut stage = build_stores(&mut scene, &mut assets, &mut rng).unwrap();
            let triangles: usize = scene.meshes().map(|m| m.triangle_count()).sum();
            eprintln!(
                "seed {seed}: {:?}, {} spots, built in {:.2} s, {triangles} triangles",
                stage.hall.look,
                stage.spots.len(),
                start.elapsed().as_secs_f32()
            );
            assert!(triangles < 1_500_000, "seed {seed}: {triangles} triangles");
            assert!(!stage.spots.is_empty(), "seed {seed}: nowhere to drop parts");
            for _ in 0..6 {
                stage.randomize(&mut scene, &mut assets, &mut rng).unwrap();
                let space = stage.camera_space();
                let s = &stage.supports()[0];
                let place = stage.spots.iter().find(|p| p.bed.pose.translation == s.center.into()).unwrap().bed.place;
                let count = places.entry(format!("{place:?}")).or_insert((0, 0));
                assert!(
                    space.blockers.iter().all(|b| !(s.center.cmpge(b.min).all() && s.center.cmple(b.max).all())),
                    "seed {seed}: support in a blocker ({place:?})"
                );
                let miss = 5 - (0..5).filter(|_| crate::stage::sample_view(s, space, &intrinsics, &mut rng).is_some()).count();
                *count = (count.0 + 5, count.1 + miss);
                tried += 5;
                missed += miss;
            }
        }
        eprintln!("{places:?}");
        assert!(missed * 50 <= tried, "{missed} of {tried} views found no camera");
    }

    #[cfg(feature = "physics")]
    #[test]
    fn dropped_boxes_stay_on_the_bed() {
        let drop = crate::stages::BoxDrop {
            size: Vec3::new(0.03, 0.015, 0.02),
            boxes: 8,
            seeds: &[1, 4, 9, 13],
            min_kept: 3,
            randomize: true,
            every_support: false,
        };
        drop.check(build, |support, p| {
            let edge = support.surface + Vec2::splat(0.03);
            p.x.abs() < edge.x && p.z.abs() < edge.y && p.y > -0.01 && p.y < support.clearance
        });
    }
}
