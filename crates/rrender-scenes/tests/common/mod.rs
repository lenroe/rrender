#![allow(dead_code)]

use rrender::Context;

pub fn context() -> Option<Context> {
    Context::headless().map_err(|e| eprintln!("skipping GPU test: {e}")).ok()
}

pub fn hardware_and_software() -> Option<(Context, Context)> {
    let hw = Context::headless_with(true).map_err(|e| eprintln!("skipping GPU test: {e}")).ok()?;
    if !hw.hardware_ray_tracing() {
        eprintln!("skipping: no hardware ray tracing on {}", hw.adapter_name());
        return None;
    }
    Some((hw, Context::headless_with(false).ok()?))
}
