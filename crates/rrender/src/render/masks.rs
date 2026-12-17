use std::collections::{BTreeMap, HashMap};

use super::params::Params;
use super::{RenderSettings, Renderer, WORKGROUP};
use crate::gpu::NONE;
use crate::gpu::util::{UNIFORM_BINDING, compute_entry, gpu_err, map_for_reading, storage_binding, wait_mapped};
use crate::{Camera, Error, InstanceId, Result, Scene};

const MAX_WORDS: u32 = 32;

pub(super) struct MaskPass {
    layout: wgpu::BindGroupLayout,
    pipeline: wgpu::ComputePipeline,
    params: wgpu::Buffer,
    classes: wgpu::Buffer,
    bits: wgpu::Buffer,
    staging: wgpu::Buffer,
}

impl MaskPass {
    fn new(device: &wgpu::Device, module: &wgpu::ShaderModule, scene_layout: &wgpu::BindGroupLayout) -> Self {
        let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("masks"),
            entries: &[
                compute_entry(0, UNIFORM_BINDING),
                compute_entry(1, storage_binding(true)),
                compute_entry(2, storage_binding(false)),
            ],
        });
        let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("masks"),
            bind_group_layouts: &[Some(scene_layout), None, None, Some(&layout)],
            immediate_size: 0,
        });
        let pipeline = device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
            label: Some("masks_main"),
            layout: Some(&pipeline_layout),
            module,
            entry_point: Some("masks_main"),
            compilation_options: Default::default(),
            cache: None,
        });
        let buffer = |label, size, usage| {
            device.create_buffer(&wgpu::BufferDescriptor { label: Some(label), size, usage, mapped_at_creation: false })
        };
        use wgpu::BufferUsages as U;
        Self {
            layout,
            pipeline,
            params: buffer("mask params", 16, U::UNIFORM | U::COPY_DST),
            classes: buffer("mask classes", 256, U::STORAGE | U::COPY_DST),
            bits: buffer("mask bits", 256, U::STORAGE | U::COPY_SRC),
            staging: buffer("mask readback", 256, U::MAP_READ | U::COPY_DST),
        }
    }

    fn reserve(device: &wgpu::Device, buf: &mut wgpu::Buffer, size: u64) {
        if buf.size() < size {
            *buf = device.create_buffer(&wgpu::BufferDescriptor {
                label: Some("masks"),
                size: size.next_power_of_two(),
                usage: buf.usage(),
                mapped_at_creation: false,
            });
        }
    }
}

fn groups_by_label(scene: &Scene, groups: &[Vec<InstanceId>]) -> Result<BTreeMap<u32, Vec<usize>>> {
    let mut groups_of: BTreeMap<u32, Vec<usize>> = BTreeMap::new();
    for (g, instances) in groups.iter().enumerate() {
        for &i in instances {
            let instance = scene.instances().get(i.0 as usize).ok_or_else(|| Error::InvalidInput(format!("no instance {}", i.0)))?;
            let of_label = groups_of.entry(instance.label).or_default();
            if of_label.last() != Some(&g) {
                of_label.push(g);
            }
        }
    }
    Ok(groups_of)
}

fn mask_classes(groups_of: &BTreeMap<u32, Vec<usize>>) -> (HashMap<u32, u32>, Vec<&[usize]>) {
    let mut class_of = HashMap::new();
    let mut members: Vec<&[usize]> = Vec::new();
    let mut classes: BTreeMap<&[usize], u32> = BTreeMap::new();
    for (&label, g) in groups_of {
        let class = *classes.entry(g).or_insert_with(|| {
            members.push(g);
            members.len() as u32 - 1
        });
        class_of.insert(label, class);
    }
    (class_of, members)
}

fn mark_pixels(bits: &[u32], words: usize, first_class: usize, members: &[&[usize]], masks: &mut [Vec<bool>]) {
    for (px, pixel) in bits.chunks_exact(words).enumerate() {
        for (w, &word) in pixel.iter().enumerate() {
            let mut word = word;
            while word != 0 {
                let c = first_class + w * 32 + word.trailing_zeros() as usize;
                for &g in members[c] {
                    masks[g][px] = true;
                }
                word &= word - 1;
            }
        }
    }
}

impl Renderer {
    pub fn instance_masks(&mut self, scene: &Scene, camera: &Camera, groups: &[Vec<InstanceId>]) -> Result<Vec<Vec<bool>>> {
        self.check(scene, camera)?;
        let n = camera.width as usize * camera.height as usize;
        let groups_of = groups_by_label(scene, groups)?;
        let (class_of_label, members) = mask_classes(&groups_of);
        let per_pass = MAX_WORDS * 32;
        self.check_buffer("instance masks at this resolution", n as u64 * (members.len() as u64).min(per_pass as u64).div_ceil(32) * 4)?;
        let mut masks = vec![vec![false; n]; groups.len()];
        if members.is_empty() {
            return Ok(masks);
        }

        if self.scene.sync(&self.ctx, scene)? {
            self.reset_accumulation();
        }
        let class_of: Vec<u32> =
            self.scene.instance_labels.iter().map(|label| class_of_label.get(label).copied().unwrap_or(NONE)).collect();
        let params = Params::new(camera, &RenderSettings::ground_truth(), &self.scene);
        let device = self.ctx.device.clone();
        let pass = self.masks.get_or_insert_with(|| MaskPass::new(&device, &self.pipelines.module, &self.scene_layout));
        for first in (0..members.len() as u32).step_by(per_pass as usize) {
            let count = (members.len() as u32 - first).min(per_pass);
            let words = count.div_ceil(32);
            let in_pass: Vec<u32> = class_of.iter().map(|&c| if (first..first + count).contains(&c) { c - first } else { NONE }).collect();
            let size = n as u64 * words as u64 * 4;
            MaskPass::reserve(&device, &mut pass.classes, in_pass.len() as u64 * 4);
            MaskPass::reserve(&device, &mut pass.bits, size);
            MaskPass::reserve(&device, &mut pass.staging, size);
            self.ctx.queue.write_buffer(&self.params_buf, 0, bytemuck::bytes_of(&params));
            self.ctx.queue.write_buffer(&pass.params, 0, bytemuck::cast_slice(&[words, 0, 0, 0]));
            self.ctx.queue.write_buffer(&pass.classes, 0, bytemuck::cast_slice(&in_pass));
            let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
                label: Some("masks"),
                layout: &pass.layout,
                entries: &[
                    wgpu::BindGroupEntry { binding: 0, resource: pass.params.as_entire_binding() },
                    wgpu::BindGroupEntry { binding: 1, resource: pass.classes.as_entire_binding() },
                    wgpu::BindGroupEntry { binding: 2, resource: pass.bits.as_entire_binding() },
                ],
            });
            let scene_bg = self.scene.bind_group(&device, &self.scene_layout, &self.params_buf);
            let mut enc = device.create_command_encoder(&Default::default());
            {
                let mut cpass = enc.begin_compute_pass(&Default::default());
                cpass.set_pipeline(&pass.pipeline);
                cpass.set_bind_group(0, scene_bg, &[]);
                cpass.set_bind_group(3, &bind_group, &[]);
                cpass.dispatch_workgroups(camera.width.div_ceil(WORKGROUP), camera.height.div_ceil(WORKGROUP), 1);
            }
            enc.copy_buffer_to_buffer(&pass.bits, 0, &pass.staging, 0, size);
            let submission = self.ctx.queue.submit([enc.finish()]);
            let mapped = map_for_reading(&pass.staging, size);
            {
                let _t = crate::timing::span("masks.gpu_wait");
                wait_mapped(&device, submission, &mapped)?;
            }
            {
                let _t = crate::timing::span("masks.decode");
                let view = pass.staging.get_mapped_range(..size).map_err(gpu_err)?;
                mark_pixels(bytemuck::cast_slice(&view), words as usize, first as usize, &members, &mut masks);
            }
            pass.staging.unmap();
        }
        Ok(masks)
    }
}
