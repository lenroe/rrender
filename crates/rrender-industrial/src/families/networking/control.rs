use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Rng;

use super::{CabinetDoor, CabinetFrame, CabinetKind, CabinetPanel, DoorStyle, PanelRole, RackFinish, U};
use crate::mesh::cuboid;
use crate::metric::MM;
use crate::{Part, finish, hull};

#[derive(Clone, Debug)]
pub struct ControlCabinet {
    pub frame: CabinetFrame,
    pub doors: u32,
    pub window: bool,
    pub plinth: f32,
}

impl ControlCabinet {
    pub fn new(width: f32, height: f32, depth: f32, window: bool) -> Self {
        let plinth = 100.0 * MM;
        let units = ((height - plinth - 100.0 * MM) / U).floor().max(6.0) as u32;
        let frame = CabinetFrame { kind: CabinetKind::Floor, units, width, depth, finish: RackFinish::Gray };
        Self { frame, doors: if width >= 0.999 { 2 } else { 1 }, window, plinth }
    }

    pub fn height(&self) -> f32 {
        self.plinth + self.frame.height()
    }

    pub fn build(&self, rng: &mut Rng) -> Part {
        let f = &self.frame;
        let (w, d, p) = (f.width, f.depth, self.plinth);
        let mut part = Part::new(
            "floor_control_cabinet",
            format!(
                "Floor control cabinet {:.0}×{:.0}×{:.0} mm, {} door{}{}, {}, on a {:.0} mm plinth",
                w / MM,
                self.height() / MM,
                d / MM,
                self.doors,
                if self.doors > 1 { "s" } else { "" },
                if self.window { " with windows" } else { "" },
                f.finish.name(),
                p / MM
            ),
        );
        let up = Affine3A::from_translation(Vec3::Y * p);
        part.append(&f.build(rng), up, 0);
        let size = f.door_size();
        let leaf = Vec2::new((size.x - (self.doors - 1) as f32 * 4.0 * MM) / self.doors as f32, size.y);
        let style = if self.window { DoorStyle::Glass } else { DoorStyle::Solid };
        for k in 0..self.doors {
            let x = if self.doors == 1 { 0.0 } else { (k as f32 - 0.5) * (leaf.x + 4.0 * MM) };
            let door = CabinetDoor { style, size: leaf, hinge_left: k == 0, finish: f.finish, open: 0.7 };
            part.append(&door.build(rng), up * f.door_frame() * Affine3A::from_translation(Vec3::X * x), 0);
        }
        for side in f.side_frames() {
            part.append(&CabinetPanel::for_frame(f, PanelRole::Side, rng).build(rng), up * side, 0);
        }
        let roof = CabinetPanel { fans: 0, ..CabinetPanel::for_frame(f, PanelRole::Roof, rng) };
        part.append(&roof.build(rng), up * f.roof_frame(), 0);
        let sheet = part.material(f.finish.material(rng));
        let (lo, hi) =
            (Vec3::new(-0.5 * w + 2.0 * MM, p + 2.0 * MM, -d), Vec3::new(0.5 * w - 2.0 * MM, p + f.height() - 2.0 * MM, -d + 1.5 * MM));
        part.add(sheet, &cuboid(lo, hi));
        let dark = part.material(finish::paint(rng, Vec3::splat(0.035)));
        let (c, t) = (60.0 * MM, 2.0 * MM);
        for (lo, hi) in [
            (Vec3::new(-0.5 * w, 0.0, -d), Vec3::new(0.5 * w, p, -d + t)),
            (Vec3::new(-0.5 * w, 0.0, -d), Vec3::new(-0.5 * w + t, p, 0.0)),
            (Vec3::new(0.5 * w - t, 0.0, -d), Vec3::new(0.5 * w, p, 0.0)),
            (Vec3::new(-0.5 * w, 0.0, -c), Vec3::new(-0.5 * w + c, p, 0.0)),
            (Vec3::new(0.5 * w - c, 0.0, -c), Vec3::new(0.5 * w, p, 0.0)),
            (Vec3::new(-0.5 * w + c, 0.0, -6.0 * MM), Vec3::new(0.5 * w - c, p - 4.0 * MM, -6.0 * MM + t)),
        ] {
            part.add(dark, &cuboid(lo, hi));
        }
        part.hull(hull::cuboid(Vec3::new(-0.5 * w, 0.0, -d), Vec3::new(0.5 * w, p, 0.0)));
        part
    }
}
