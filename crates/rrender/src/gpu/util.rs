use std::sync::mpsc;

pub(crate) type Mapped = mpsc::Receiver<Result<(), wgpu::BufferAsyncError>>;

pub(crate) const UNIFORM_BINDING: wgpu::BindingType =
    wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Uniform, has_dynamic_offset: false, min_binding_size: None };

pub(crate) const fn storage_binding(read_only: bool) -> wgpu::BindingType {
    wgpu::BindingType::Buffer { ty: wgpu::BufferBindingType::Storage { read_only }, has_dynamic_offset: false, min_binding_size: None }
}

pub(crate) fn compute_entry(binding: u32, ty: wgpu::BindingType) -> wgpu::BindGroupLayoutEntry {
    wgpu::BindGroupLayoutEntry { binding, visibility: wgpu::ShaderStages::COMPUTE, ty, count: None }
}

pub(crate) fn gpu_err(e: impl std::fmt::Display) -> crate::Error {
    crate::Error::Gpu(e.to_string())
}

pub(crate) fn map_for_reading(staging: &wgpu::Buffer, size: u64) -> Mapped {
    let (tx, mapped) = mpsc::channel();
    staging.map_async(wgpu::MapMode::Read, ..size, move |r| {
        let _ = tx.send(r);
    });
    mapped
}

pub(crate) fn wait_mapped(device: &wgpu::Device, submission: wgpu::SubmissionIndex, mapped: &Mapped) -> crate::Result<()> {
    device.poll(wgpu::PollType::Wait { submission_index: Some(submission), timeout: None }).map_err(gpu_err)?;
    mapped.recv().map_err(gpu_err)?.map_err(gpu_err)
}

pub(crate) fn wait_for_queue(device: &wgpu::Device) -> crate::Result<()> {
    device.poll(wgpu::PollType::wait_indefinitely()).map(|_| ()).map_err(gpu_err)
}
