use crate::{Error, Result};

#[derive(Clone, Debug)]
pub struct Context {
    pub device: wgpu::Device,
    pub queue: wgpu::Queue,
}

impl Context {
    pub fn headless() -> Result<Self> {
        Self::headless_with(hardware_rt_allowed())
    }

    pub fn headless_with(hardware_ray_tracing: bool) -> Result<Self> {
        pollster::block_on(async {
            let instance = wgpu::Instance::new(wgpu::InstanceDescriptor::new_without_display_handle());
            let adapter = instance
                .request_adapter(&wgpu::RequestAdapterOptions {
                    power_preference: wgpu::PowerPreference::HighPerformance,
                    ..Default::default()
                })
                .await
                .map_err(|e| Error::Gpu(format!("no suitable GPU adapter: {e}")))?;
            let (device, queue) =
                adapter.request_device(&Self::descriptor(&adapter, hardware_ray_tracing)).await.map_err(|e| Error::Gpu(e.to_string()))?;
            Ok(Self { device, queue })
        })
    }

    pub fn from_device(device: wgpu::Device, queue: wgpu::Queue) -> Self {
        Self { device, queue }
    }

    pub fn device_descriptor(adapter: &wgpu::Adapter) -> wgpu::DeviceDescriptor<'static> {
        Self::descriptor(adapter, hardware_rt_allowed())
    }

    fn descriptor(adapter: &wgpu::Adapter, hardware_ray_tracing: bool) -> wgpu::DeviceDescriptor<'static> {
        let rt = hardware_ray_tracing && adapter.features().contains(wgpu::Features::EXPERIMENTAL_RAY_QUERY);
        wgpu::DeviceDescriptor {
            label: Some("rrender"),
            required_features: if rt { wgpu::Features::EXPERIMENTAL_RAY_QUERY } else { wgpu::Features::empty() },
            required_limits: adapter.limits(),
            // SAFETY: opting in to wgpu's experimental ray-query API, as documented on
            // `ExperimentalFeatures::enabled`; it is only used when the adapter reports support.
            experimental_features: if rt {
                unsafe { wgpu::ExperimentalFeatures::enabled() }
            } else {
                wgpu::ExperimentalFeatures::disabled()
            },
            ..Default::default()
        }
    }

    pub fn hardware_ray_tracing(&self) -> bool {
        self.device.features().contains(wgpu::Features::EXPERIMENTAL_RAY_QUERY)
    }

    pub fn adapter_name(&self) -> String {
        self.device.adapter_info().name
    }
}

fn hardware_rt_allowed() -> bool {
    std::env::var("RRENDER_RAY_QUERY").map_or(true, |v| v != "0")
}
