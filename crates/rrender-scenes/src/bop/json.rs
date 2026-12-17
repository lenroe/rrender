use glam::{Affine3A, Vec3};
use rrender::Camera;

pub(super) fn rotation(m: &Affine3A) -> String {
    let c = m.matrix3;
    let r = [c.x_axis.x, c.y_axis.x, c.z_axis.x, c.x_axis.y, c.y_axis.y, c.z_axis.y, c.x_axis.z, c.y_axis.z, c.z_axis.z];
    format!("[{}]", r.map(num).join(", "))
}

pub(super) fn mm(t: Vec3) -> String {
    format!("[{}]", (t * 1000.0).to_array().map(num).join(", "))
}

pub(super) fn plain(v: Vec3) -> String {
    format!("[{}]", v.to_array().map(num).join(", "))
}

pub(super) fn matrix4(m: &Affine3A) -> String {
    let (c, t) = (m.matrix3, Vec3::from(m.translation) * 1000.0);
    let r = [
        c.x_axis.x, c.y_axis.x, c.z_axis.x, t.x, c.x_axis.y, c.y_axis.y, c.z_axis.y, t.y, c.x_axis.z, c.y_axis.z, c.z_axis.z, t.z, 0.0,
        0.0, 0.0, 1.0,
    ];
    format!("[{}]", r.map(num).join(", "))
}

pub(super) fn cam_k(c: &Camera) -> String {
    let k = [c.fx, 0.0, c.cx - 0.5, 0.0, c.fy, c.cy - 0.5, 0.0, 0.0, 1.0];
    format!("[{}]", k.map(num).join(", "))
}

pub(super) fn num(x: f32) -> String {
    if x.is_finite() { format!("{x}") } else { "null".into() }
}
