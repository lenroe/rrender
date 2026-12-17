use std::collections::VecDeque;

use super::{Outputs, Params, Pass, RenderSettings, Renderer};
use crate::gpu::util::{Mapped, gpu_err, map_for_reading, wait_mapped};
use crate::{Camera, Error, Frame, Result, Scene};

struct Guides {
    albedo: Vec<f32>,
    normal: Vec<f32>,
}

pub(super) struct Pending {
    index: u64,
    width: u32,
    height: u32,
    samples: u32,
    outputs: Outputs,
    denoise: bool,
    staging: wgpu::Buffer,
    size: u64,
    submission: wgpu::SubmissionIndex,
    mapped: Mapped,
}

pub(super) struct Readback {
    pending: VecDeque<Pending>,
    staging_pool: Vec<wgpu::Buffer>,
    next_index: u64,
    max_in_flight: usize,
    #[cfg(feature = "oidn")]
    denoiser: Option<crate::denoise::Denoiser>,
}

pub(super) fn denoiser_available() -> Result<()> {
    if cfg!(feature = "oidn") { Ok(()) } else { Err(Error::Denoise("rrender was built without the `oidn` feature".into())) }
}

impl Readback {
    pub fn new() -> Self {
        Self {
            pending: VecDeque::new(),
            staging_pool: Vec::new(),
            next_index: 0,
            max_in_flight: 2,
            #[cfg(feature = "oidn")]
            denoiser: None,
        }
    }

    pub fn resolution_changed(&mut self) {
        self.staging_pool.clear();
    }
}

impl Renderer {
    pub fn submit(&mut self, scene: &Scene, camera: &Camera, settings: &RenderSettings) -> Result<Option<Frame>> {
        let pending = self.queue_frame(scene, camera, settings)?;
        self.readback.pending.push_back(pending);
        if self.readback.pending.len() > self.readback.max_in_flight {
            let oldest = self.readback.pending.pop_front().expect("non-empty");
            return self.finish(oldest).map(Some);
        }
        Ok(None)
    }

    pub fn flush(&mut self) -> Result<Vec<Frame>> {
        let mut frames = Vec::with_capacity(self.readback.pending.len());
        while let Some(p) = self.readback.pending.pop_front() {
            frames.push(self.finish(p)?);
        }
        Ok(frames)
    }

    pub fn set_max_in_flight(&mut self, n: usize) {
        self.readback.max_in_flight = n.max(1);
    }

    pub fn read_frame(&mut self) -> Result<Frame> {
        self.read_outputs(Outputs::ALL)
    }

    pub fn read_outputs(&mut self, outputs: Outputs) -> Result<Frame> {
        let pending = self.queue_readback(outputs, false)?;
        self.finish(pending)
    }

    pub(super) fn queue_readback(&mut self, requested: Outputs, denoise: bool) -> Result<Pending> {
        let Some(target) = &self.target else { return Err(Error::Gpu("nothing rendered yet".into())) };
        let (width, height) = (target.width, target.height);
        let denoise = denoise && requested.contains(Outputs::COLOR) && self.accumulated > 0;
        let mut outputs = if denoise { requested | Outputs::AUX_ALBEDO | Outputs::AUX_NORMAL } else { requested };
        if !self.params.has_sensor() {
            outputs = outputs.without(Outputs::SENSOR_DEPTH);
        }
        let size = (outputs.words_per_pixel() * width as u64 * height as u64 * 4).max(4);
        self.check_buffer("reading these outputs at this resolution", size)?;
        if let Some(target) = &mut self.target {
            target.reserve_packed(&self.ctx.device, &self.output_layout, size);
        }
        let pool = &mut self.readback.staging_pool;
        let staging = match pool.iter().position(|b| b.size() >= size) {
            Some(i) => pool.swap_remove(i),
            None => self.ctx.device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("readback"),
                size,
                usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            }),
        };

        if !self.aov_valid {
            let params = self.accumulation_params();
            self.run(&params, &[Pass::Aov], |_, _| {});
            self.aov_valid = true;
        }
        if outputs.contains(Outputs::COLOR) && self.accumulated == 0 && self.next_row > 0 {
            let rows = self.rows_per_step.take();
            self.step();
            self.rows_per_step = rows;
        }
        let params = Params { outputs: outputs.0, ..self.accumulation_params() };
        let submission = self.run(&params, &[Pass::Pack], |enc, target| {
            enc.copy_buffer_to_buffer(&target.packed, 0, &staging, 0, size);
        });
        let mapped = map_for_reading(&staging, size);
        let index = self.readback.next_index;
        self.readback.next_index += 1;
        Ok(Pending { index, width, height, samples: self.accumulated, outputs, denoise, staging, size, submission, mapped })
    }

    pub(super) fn finish(&mut self, p: Pending) -> Result<Frame> {
        let (mut frame, guides) = self.read_back(p)?;
        if let Some(g) = guides {
            let _t = crate::timing::scoped("r.denoise");
            self.denoise_color(&mut frame, &g.albedo, &g.normal)?;
        }
        Ok(frame)
    }

    #[cfg(feature = "oidn")]
    pub fn read_for_denoising(&mut self) -> Result<crate::DenoiseInput> {
        if self.accumulated == 0 {
            return Err(Error::Gpu("no samples to denoise yet".into()));
        }
        let pending = self.queue_readback(Outputs::COLOR, true)?;
        let (frame, guides) = self.read_back(pending)?;
        let Guides { albedo, normal } = guides.expect("requested for denoising");
        Ok(crate::DenoiseInput { frame, albedo, normal })
    }

    fn read_back(&mut self, p: Pending) -> Result<(Frame, Option<Guides>)> {
        {
            let _t = crate::timing::scoped("r.gpu_wait(trace)");
            wait_mapped(&self.ctx.device, p.submission, &p.mapped)?;
        }
        let _t = crate::timing::scoped("r.unpack");

        let mut frame = Frame::empty(p.index, p.width, p.height, p.samples);
        let mut guides = None;
        {
            let n = (p.width * p.height) as usize;
            let view = p.staging.get_mapped_range(..p.size).map_err(gpu_err)?;
            let words: &[u32] = bytemuck::cast_slice(&view);
            let mut offset = 0;
            let mut take = |output: Outputs, width: usize| -> Option<&[u32]> {
                if !p.outputs.contains(output) {
                    return None;
                }
                let block = &words[offset..offset + width * n];
                offset += width * n;
                Some(block)
            };
            let floats = |w: &[u32]| -> Vec<f32> { bytemuck::cast_slice(w).to_vec() };
            if let Some(w) = take(Outputs::COLOR, 4) {
                frame.color = bytemuck::cast_slice::<u32, [f32; 4]>(w).to_vec();
            }
            if let Some(w) = take(Outputs::DEPTH, 1) {
                frame.depth = floats(w);
            }
            if let Some(w) = take(Outputs::DISTANCE, 1) {
                frame.distance = floats(w);
            }
            if let Some(w) = take(Outputs::NORMAL, 3) {
                frame.normal = bytemuck::cast_slice::<u32, [f32; 3]>(w).to_vec();
            }
            if let Some(w) = take(Outputs::ALBEDO, 3) {
                frame.albedo = bytemuck::cast_slice::<u32, [f32; 3]>(w).to_vec();
            }
            if let Some(w) = take(Outputs::IDS, 3) {
                let ids: &[[u32; 3]] = bytemuck::cast_slice(w);
                frame.instance_id = ids.iter().map(|i| i[0]).collect();
                frame.semantic_id = ids.iter().map(|i| i[1]).collect();
                frame.material_id = ids.iter().map(|i| i[2]).collect();
            }
            if let Some(w) = take(Outputs::SENSOR_DEPTH, 1) {
                frame.sensor_depth = floats(w);
            }
            if p.denoise {
                let albedo = floats(take(Outputs::AUX_ALBEDO, 3).expect("requested for denoising"));
                let normal = floats(take(Outputs::AUX_NORMAL, 3).expect("requested for denoising"));
                guides = Some(Guides { albedo, normal });
            }
        }
        p.staging.unmap();
        self.readback.staging_pool.push(p.staging);
        Ok((frame, guides))
    }

    #[cfg(feature = "oidn")]
    fn denoise_color(&mut self, frame: &mut Frame, albedo: &[f32], normal: &[f32]) -> Result<()> {
        let denoiser = match &mut self.readback.denoiser {
            Some(d) => d,
            None => self.readback.denoiser.insert(crate::denoise::Denoiser::new()?),
        };
        denoiser.denoise_in_place(frame, albedo, normal)
    }

    #[cfg(not(feature = "oidn"))]
    fn denoise_color(&mut self, _: &mut Frame, _: &[f32], _: &[f32]) -> Result<()> {
        denoiser_available()
    }
}
