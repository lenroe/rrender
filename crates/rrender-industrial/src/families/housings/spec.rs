use glam::{Vec2, Vec3};

use super::clearance;
use crate::mesh::{area2, circle_at, rounded_rect, segments_for, slot};
use crate::metric::{MM, Metric};

pub use crate::finish::Named as Finish;

#[derive(Clone, Debug, PartialEq)]
pub enum Cut {
    Hole { at: Vec2, d: f32 },
    Slot { a: Vec2, b: Vec2, width: f32 },
    Rect { center: Vec2, size: Vec2, radius: f32 },
    Outline(Vec<Vec2>),
}

impl Cut {
    pub fn hole(at: Vec2, d: f32) -> Self {
        Cut::Hole { at, d }
    }

    pub fn clearance(at: Vec2, bolt: f32) -> Self {
        Cut::Hole { at, d: clearance(bolt) * MM }
    }

    pub fn slot(a: Vec2, b: Vec2, bolt: f32) -> Self {
        Cut::Slot { a, b, width: clearance(bolt) * MM }
    }

    pub fn center(&self) -> Vec2 {
        match self {
            Cut::Hole { at, .. } => *at,
            Cut::Slot { a, b, .. } => 0.5 * (*a + *b),
            Cut::Rect { center, .. } => *center,
            Cut::Outline(points) => points.iter().sum::<Vec2>() / points.len().max(1) as f32,
        }
    }

    pub fn outline(&self) -> Vec<Vec2> {
        let mut points = match self {
            Cut::Hole { at, d } => {
                let r = 0.5 * d;
                circle_at(*at, r, segments_for(r))
            }
            Cut::Slot { a, b, width } => {
                let r = 0.5 * width;
                slot(*a, *b, r, (segments_for(r) / 2).clamp(6, 16))
            }
            Cut::Rect { center, size, radius } => {
                rounded_rect(*size, radius.min(0.5 * size.min_element() - 1e-5).max(0.0)).into_iter().map(|p| p + *center).collect()
            }
            Cut::Outline(points) => points.clone(),
        };
        if area2(&points) < 0.0 {
            points.reverse();
        }
        points
    }

    pub fn mapped(&self, f: impl Fn(Vec2) -> Vec2) -> Self {
        match self {
            Cut::Hole { at, d } => Cut::Hole { at: f(*at), d: *d },
            Cut::Slot { a, b, width } => Cut::Slot { a: f(*a), b: f(*b), width: *width },
            Cut::Rect { center, size, radius } => {
                let c = f(*center);
                let x = f(*center + Vec2::X) - c;
                if x.x.abs() > 1.0 - 1e-4 {
                    Cut::Rect { center: c, size: *size, radius: *radius }
                } else if x.y.abs() > 1.0 - 1e-4 {
                    Cut::Rect { center: c, size: Vec2::new(size.y, size.x), radius: *radius }
                } else {
                    Cut::Outline(self.outline().iter().map(|p| f(*p)).collect())
                }
            }
            Cut::Outline(points) => Cut::Outline(points.iter().map(|p| f(*p)).collect()),
        }
    }

    fn matches(&self, other: &Cut) -> bool {
        let near = |a: Vec2, b: Vec2| a.distance(b) < 1e-6;
        let same = |a: f32, b: f32| (a - b).abs() < 1e-6;
        match (self, other) {
            (Cut::Hole { at, d }, Cut::Hole { at: at2, d: d2 }) => near(*at, *at2) && same(*d, *d2),
            (Cut::Slot { a, b, width }, Cut::Slot { a: a2, b: b2, width: w2 }) => {
                same(*width, *w2) && ((near(*a, *a2) && near(*b, *b2)) || (near(*a, *b2) && near(*b, *a2)))
            }
            (Cut::Rect { center, size, radius }, Cut::Rect { center: c2, size: s2, radius: r2 }) => {
                near(*center, *c2) && near(*size, *s2) && same(*radius, *r2)
            }
            (Cut::Outline(p), Cut::Outline(q)) => p.len() == q.len() && p.iter().all(|a| q.iter().any(|b| near(*a, *b))),
            _ => false,
        }
    }
}

pub fn maps_onto(from: &[Cut], to: &[Cut], f: impl Fn(Vec2) -> Vec2) -> bool {
    from.len() == to.len()
        && from.iter().all(|c| {
            let m = c.mapped(&f);
            to.iter().any(|o| o.matches(&m))
        })
}

pub fn invariant(cuts: &[Cut], f: impl Fn(Vec2) -> Vec2) -> bool {
    maps_onto(cuts, cuts, f)
}

pub fn outlines(cuts: &[Cut]) -> Vec<Vec<Vec2>> {
    cuts.iter().map(Cut::outline).collect()
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BoltHole {
    pub at: Vec3,
    pub axis: Vec3,
    pub d: f32,
    pub depth: f32,
    pub thread: Option<&'static Metric>,
}
