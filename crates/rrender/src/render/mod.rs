mod display;
mod masks;
mod params;
mod readback;
mod settings;

use bytemuck::Zeroable;

use params::Params;

pub(crate) use params::shader_source;
pub use settings::{Outputs, RenderSettings, ViewMode};

use crate::gpu::SceneGpu;
use crate::gpu::util::{UNIFORM_BINDING, compute_entry, storage_binding};
use crate::{Camera, Context, Environment, Error, Frame, Result, Scene};

pub(crate) const WORKGROUP: u32 = 8;
pub(crate) const AOV_STRIDE: u64 = 48;

#[derive(Clone, Copy)]
enum Pass {
    Aov,
    Trace(u32),
    Resolve,
    Pack,
}

struct Pipelines {
    aov: wgpu::ComputePipeline,
    trace: [Option<wgpu::ComputePipeline>; 2],
    resolve: wgpu::ComputePipeline,
    pack: wgpu::ComputePipeline,
    module: wgpu::ShaderModule,
    layout: wgpu::PipelineLayout,
}

impl Pipelines {
    fn new(device: &wgpu::Device, module: wgpu::ShaderModule, layout: wgpu::PipelineLayout) -> Self {
        let mut trace = [None, None];
        trace[0] = Some(Self::create(device, &module, &layout, "trace_main", 0));
        Self {
            aov: Self::create(device, &module, &layout, "aov_main", 0),
            trace,
            resolve: Self::create(device, &module, &layout, "resolve_main", 0),
            pack: Self::create(device, &module, &layout, "pack_main", 0),
            module,
            layout,
        }
    }

    fn create(
        device: &wgpu::Device,
        module: &wgpu::ShaderModule,
        layout: &wgpu::PipelineLayout,
        entry_point: &str,
        variant: usize,
    ) -> wgpu::ComputePipeline {
        device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
            label: Some(entry_point),
            layout: Some(layout),
            module,
            entry_point: Some(entry_point),
            compilation_options: wgpu::PipelineCompilationOptions { constants: &[("SUBSURFACE", variant as f64)], ..Default::default() },
            cache: None,
        })
    }

    fn ensure_trace(&mut self, device: &wgpu::Device, variant: usize) {
        if self.trace[variant].is_none() {
            self.trace[variant] = Some(Self::create(device, &self.module, &self.layout, "trace_main", variant));
        }
    }

    fn get(&self, pass: Pass, variant: usize) -> &wgpu::ComputePipeline {
        match pass {
            Pass::Aov => &self.aov,
            Pass::Trace(_) => self.trace[variant].as_ref().expect("created by ensure_trace()"),
            Pass::Resolve => &self.resolve,
            Pass::Pack => &self.pack,
        }
    }
}

struct Target {
    width: u32,
    height: u32,
    accum: wgpu::Buffer,
    aov: wgpu::Buffer,
    aux: wgpu::Buffer,
    packed: wgpu::Buffer,
    display: wgpu::Texture,
    display_view: wgpu::TextureView,
    bind_group: wgpu::BindGroup,
}

fn output_buffer(device: &wgpu::Device, label: &str, size: u64) -> wgpu::Buffer {
    device.create_buffer(&wgpu::BufferDescriptor {
        label: Some(label),
        size,
        usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_SRC,
        mapped_at_creation: false,
    })
}

impl Target {
    fn new(device: &wgpu::Device, layout: &wgpu::BindGroupLayout, width: u32, height: u32) -> Self {
        let pixels = width as u64 * height as u64;
        let accum = output_buffer(device, "accumulation", pixels * 16);
        let aov = output_buffer(device, "aov", pixels * AOV_STRIDE);
        let aux = output_buffer(device, "denoiser features", pixels * 32);
        let packed = output_buffer(device, "packed outputs", 4);
        let display = device.create_texture(&wgpu::TextureDescriptor {
            label: Some("display"),
            size: wgpu::Extent3d { width, height, depth_or_array_layers: 1 },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: wgpu::TextureFormat::Rgba8Unorm,
            usage: wgpu::TextureUsages::STORAGE_BINDING | wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_SRC,
            view_formats: &[],
        });
        let display_view = display.create_view(&Default::default());
        let bind_group = Self::bind(device, layout, [&accum, &aov, &packed, &aux], &display_view);
        Self { width, height, accum, aov, aux, packed, display, display_view, bind_group }
    }

    fn bind(
        device: &wgpu::Device,
        layout: &wgpu::BindGroupLayout,
        [accum, aov, packed, aux]: [&wgpu::Buffer; 4],
        display_view: &wgpu::TextureView,
    ) -> wgpu::BindGroup {
        let resources = [
            accum.as_entire_binding(),
            aov.as_entire_binding(),
            wgpu::BindingResource::TextureView(display_view),
            packed.as_entire_binding(),
            aux.as_entire_binding(),
        ];
        let entries: Vec<_> =
            resources.into_iter().enumerate().map(|(b, resource)| wgpu::BindGroupEntry { binding: b as u32, resource }).collect();
        device.create_bind_group(&wgpu::BindGroupDescriptor { label: Some("output"), layout, entries: &entries })
    }

    fn reserve_packed(&mut self, device: &wgpu::Device, layout: &wgpu::BindGroupLayout, size: u64) {
        if self.packed.size() < size {
            self.packed = output_buffer(device, "packed outputs", size);
            self.bind_group = Self::bind(device, layout, [&self.accum, &self.aov, &self.packed, &self.aux], &self.display_view);
        }
    }
}

fn scene_layout(device: &wgpu::Device, hardware_ray_tracing: bool) -> wgpu::BindGroupLayout {
    let texture = |view_dimension| wgpu::BindingType::Texture {
        sample_type: wgpu::TextureSampleType::Float { filterable: true },
        view_dimension,
        multisampled: false,
    };
    let sampler = wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering);
    let mut entries = vec![compute_entry(0, UNIFORM_BINDING)];
    entries.extend((1..=8).map(|b| compute_entry(b, storage_binding(true))));
    entries.push(compute_entry(9, sampler));
    entries.push(compute_entry(10, sampler));
    entries.push(compute_entry(11, texture(wgpu::TextureViewDimension::D2)));
    entries.extend((12..17).map(|b| compute_entry(b, texture(wgpu::TextureViewDimension::D2Array))));
    entries.push(compute_entry(17, UNIFORM_BINDING));
    entries.extend((19..=21).map(|b| compute_entry(b, storage_binding(true))));
    entries.extend((22..27).map(|b| compute_entry(b, texture(wgpu::TextureViewDimension::D2Array))));
    if hardware_ray_tracing {
        entries.push(compute_entry(18, wgpu::BindingType::AccelerationStructure { vertex_return: false }));
    }
    device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor { label: Some("scene"), entries: &entries })
}

fn output_layout(device: &wgpu::Device) -> wgpu::BindGroupLayout {
    let display = wgpu::BindingType::StorageTexture {
        access: wgpu::StorageTextureAccess::WriteOnly,
        format: wgpu::TextureFormat::Rgba8Unorm,
        view_dimension: wgpu::TextureViewDimension::D2,
    };
    let entries: Vec<_> = (0..5).map(|b| compute_entry(b, if b == 2 { display } else { storage_binding(false) })).collect();
    device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor { label: Some("output"), entries: &entries })
}

pub struct Renderer {
    ctx: Context,
    scene_layout: wgpu::BindGroupLayout,
    output_layout: wgpu::BindGroupLayout,
    pipelines: Pipelines,
    params_buf: wgpu::Buffer,
    scene: SceneGpu,
    target: Option<Target>,
    params: Params,
    accumulated: u32,
    aov_valid: bool,
    target_spp: u32,
    samples_per_pass: u32,
    rows_per_step: Option<u32>,
    next_row: u32,
    pass_samples: u32,
    generation: u64,
    readback: readback::Readback,
    masks: Option<masks::MaskPass>,
}

impl Renderer {
    pub fn new(ctx: &Context) -> Self {
        let device = &ctx.device;
        let hw = ctx.hardware_ray_tracing();
        let module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("rrender"),
            source: wgpu::ShaderSource::Wgsl(shader_source(hw).into()),
        });

        let scene_layout = scene_layout(device, hw);
        let output_layout = output_layout(device);
        let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("rrender"),
            bind_group_layouts: &[Some(&scene_layout), Some(&output_layout)],
            immediate_size: 0,
        });
        let pipelines = Pipelines::new(device, module, layout);
        let params_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("params"),
            size: size_of::<Params>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        Self {
            scene: SceneGpu::new(ctx),
            ctx: ctx.clone(),
            scene_layout,
            output_layout,
            pipelines,
            params_buf,
            target: None,
            params: Params::zeroed(),
            accumulated: 0,
            aov_valid: false,
            target_spp: 0,
            samples_per_pass: 1,
            rows_per_step: None,
            next_row: 0,
            pass_samples: 0,
            generation: 0,
            readback: readback::Readback::new(),
            masks: None,
        }
    }

    pub fn render(&mut self, scene: &Scene, camera: &Camera, settings: &RenderSettings) -> Result<Frame> {
        let pending = self.queue_frame(scene, camera, settings)?;
        self.finish(pending)
    }

    fn queue_frame(&mut self, scene: &Scene, camera: &Camera, settings: &RenderSettings) -> Result<readback::Pending> {
        self.check(scene, camera)?;
        if settings.denoise && settings.outputs.contains(Outputs::COLOR) && settings.samples_per_pixel > 0 {
            readback::denoiser_available()?;
        }
        let t = crate::timing::scoped("r.prepare(sync)");
        self.prepare_checked(scene, camera, settings)?;
        drop(t);
        self.reset_accumulation();
        let _t = crate::timing::scoped("r.encode_submit");
        while self.step() {}
        self.queue_readback(settings.outputs, settings.denoise)
    }

    fn check_buffer(&self, what: &str, bytes: u64) -> Result<()> {
        let limits = self.ctx.device.limits();
        let max = limits.max_buffer_size.min(limits.max_storage_buffer_binding_size);
        if bytes > max {
            return Err(Error::InvalidInput(format!("{what} needs {bytes} bytes, above this device's limit of {max}")));
        }
        Ok(())
    }

    fn check(&self, scene: &Scene, camera: &Camera) -> Result<()> {
        scene.validate()?;
        let max = self.ctx.device.limits().max_texture_dimension_2d;
        let (width, height) = (camera.width, camera.height);
        if width == 0 || height == 0 || width.max(height) > max {
            return Err(Error::InvalidInput(format!("camera resolution {width}x{height} is outside 1..={max} per side")));
        }
        if let Environment::Hdri { image, .. } = scene.environment()
            && image.width.max(image.height) > max
        {
            return Err(Error::InvalidInput(format!("environment image {}x{} exceeds {max} per side", image.width, image.height)));
        }
        self.check_buffer("a frame of this resolution", width as u64 * height as u64 * AOV_STRIDE)
    }

    /// Panics where [`Renderer::render`] returns an error.
    pub fn prepare(&mut self, scene: &Scene, camera: &Camera, settings: &RenderSettings) {
        if let Err(e) = self.check(scene, camera).and_then(|()| self.prepare_checked(scene, camera, settings)) {
            panic!("{e}");
        }
    }

    fn prepare_checked(&mut self, scene: &Scene, camera: &Camera, settings: &RenderSettings) -> Result<()> {
        let scene_changed = self.scene.sync(&self.ctx, scene)?;
        self.ensure_target(camera.width, camera.height);
        let params = Params::new(camera, settings, &self.scene);
        if scene_changed || params != self.params {
            self.reset_accumulation();
        }
        self.params = params;
        self.target_spp = settings.samples_per_pixel;
        self.samples_per_pass = settings.samples_per_pass.max(1);
        Ok(())
    }

    pub fn reset_accumulation(&mut self) {
        self.accumulated = 0;
        self.next_row = 0;
        self.aov_valid = false;
        self.generation += 1;
    }

    pub fn generation(&self) -> u64 {
        self.generation
    }

    pub fn wait(&self) -> Result<()> {
        crate::gpu::util::wait_for_queue(&self.ctx.device)
    }

    pub fn set_rows_per_step(&mut self, rows: Option<u32>) {
        self.rows_per_step = rows;
    }

    pub fn samples(&self) -> u32 {
        self.accumulated
    }

    pub fn is_converged(&self) -> bool {
        self.aov_valid && self.accumulated >= self.target_spp
    }

    pub fn step(&mut self) -> bool {
        let Some(height) = self.target.as_ref().map(|t| t.height) else { return false };
        let run_aov = !self.aov_valid;
        if self.next_row == 0 {
            self.pass_samples = self.samples_per_pass.min(self.target_spp.saturating_sub(self.accumulated));
        }
        let n = self.pass_samples;
        if !run_aov && n == 0 {
            return false;
        }
        let remaining = height - self.next_row;
        let rows = self.rows_per_step.map_or(remaining, |r| r.max(1).next_multiple_of(WORKGROUP).min(remaining));
        let params = Params { sample_offset: self.accumulated, samples_this_pass: n, row_offset: self.next_row, ..self.params };
        let trace = (n > 0).then_some(Pass::Trace(rows));
        let passes: Vec<Pass> = [run_aov.then_some(Pass::Aov), trace].into_iter().flatten().collect();
        self.run(&params, &passes, |_, _| {});
        self.aov_valid = true;
        if n > 0 {
            self.next_row += rows;
        }
        if self.next_row == height {
            self.accumulated += n;
            self.next_row = 0;
        }
        !self.is_converged()
    }

    fn accumulation_params(&self) -> Params {
        Params { accumulated: self.accumulated, samples_this_pass: self.pass_samples, row_offset: self.next_row, ..self.params }
    }

    fn run(&mut self, params: &Params, passes: &[Pass], after: impl FnOnce(&mut wgpu::CommandEncoder, &Target)) -> wgpu::SubmissionIndex {
        self.ctx.queue.write_buffer(&self.params_buf, 0, bytemuck::bytes_of(params));
        let scene_bg = self.scene.bind_group(&self.ctx.device, &self.scene_layout, &self.params_buf).clone();
        let variant = usize::from(self.scene.subsurface);
        self.pipelines.ensure_trace(&self.ctx.device, variant);
        let target = self.target.as_ref().expect("prepare() creates the target");
        let mut enc = self.ctx.device.create_command_encoder(&Default::default());
        for &pass in passes {
            let mut cpass = enc.begin_compute_pass(&Default::default());
            cpass.set_pipeline(self.pipelines.get(pass, variant));
            cpass.set_bind_group(0, &scene_bg, &[]);
            cpass.set_bind_group(1, &target.bind_group, &[]);
            let rows = if let Pass::Trace(rows) = pass { rows } else { target.height };
            cpass.dispatch_workgroups(target.width.div_ceil(WORKGROUP), rows.div_ceil(WORKGROUP), 1);
        }
        after(&mut enc, target);
        self.ctx.queue.submit([enc.finish()])
    }

    fn ensure_target(&mut self, width: u32, height: u32) {
        if self.target.as_ref().is_some_and(|t| t.width == width && t.height == height) {
            return;
        }
        self.readback.resolution_changed();
        self.target = Some(Target::new(&self.ctx.device, &self.output_layout, width, height));
        self.reset_accumulation();
    }
}
