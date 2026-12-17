use glam::Affine3A;

use super::util::wait_for_queue;
use super::{SceneGpu, affine_rows};

pub(super) struct HwMesh {
    pub(super) size: wgpu::BlasTriangleGeometrySizeDescriptor,
    pub(super) first_vertex: u32,
    pub(super) opaque: wgpu::Blas,
    pub(super) alpha: Option<wgpu::Blas>,
}

pub(super) struct HwAccel {
    pub(super) vertices: wgpu::Buffer,
    pub(super) meshes: Vec<Option<HwMesh>>,
    pub(super) tlas: wgpu::Tlas,
    pub(super) tlas_capacity: u32,
}

impl HwAccel {
    pub(super) fn create_blas(device: &wgpu::Device, size: &wgpu::BlasTriangleGeometrySizeDescriptor) -> wgpu::Blas {
        device.create_blas(
            &wgpu::CreateBlasDescriptor {
                label: Some("mesh blas"),
                flags: wgpu::AccelerationStructureFlags::PREFER_FAST_TRACE,
                update_mode: wgpu::AccelerationStructureUpdateMode::Build,
            },
            wgpu::BlasGeometrySizeDescriptors::Triangles { descriptors: vec![size.clone()] },
        )
    }

    pub(super) fn create_tlas(device: &wgpu::Device, capacity: u32) -> wgpu::Tlas {
        device.create_tlas(&wgpu::CreateTlasDescriptor {
            label: Some("scene tlas"),
            max_instances: capacity,
            flags: wgpu::AccelerationStructureFlags::PREFER_FAST_TRACE,
            update_mode: wgpu::AccelerationStructureUpdateMode::Build,
        })
    }
}

impl SceneGpu {
    pub(super) fn build_hw_meshes(&mut self, ctx: &crate::Context, corners: &[[f32; 3]]) -> crate::Result<()> {
        let hw = self.hw.as_mut().expect("hardware ray tracing");
        let triangles = corners.len() as u32 / 3;
        hw.vertices = ctx.device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("rt vertices"),
            size: ((corners.len() * 12) as u64).max(256),
            usage: wgpu::BufferUsages::BLAS_INPUT | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        ctx.queue.write_buffer(&hw.vertices, 0, bytemuck::cast_slice(corners));

        let counts: Vec<u32> = self
            .mesh_offsets
            .iter()
            .enumerate()
            .map(|(k, &(_, base))| {
                let next = self.mesh_offsets.get(k + 1).map_or(triangles, |o| o.1);
                next - base
            })
            .collect();
        hw.meshes = self
            .mesh_offsets
            .iter()
            .zip(&counts)
            .map(|(&(_, tri_base), &count)| {
                (count > 0).then(|| {
                    let size = wgpu::BlasTriangleGeometrySizeDescriptor {
                        vertex_format: wgpu::VertexFormat::Float32x3,
                        vertex_count: count * 3,
                        index_format: None,
                        index_count: None,
                        flags: wgpu::AccelerationStructureGeometryFlags::OPAQUE,
                    };
                    let opaque = HwAccel::create_blas(&ctx.device, &size);
                    HwMesh { size, first_vertex: tri_base * 3, opaque, alpha: None }
                })
            })
            .collect();
        let geometry = hw.meshes.iter().flatten().map(|m| (&m.opaque, triangle_geometry(&hw.vertices, &m.size, m.first_vertex))).collect();
        build(ctx, geometry, None)
    }

    pub(super) fn build_hw_tlas(&mut self, ctx: &crate::Context, live: &[(usize, Affine3A, bool)]) -> crate::Result<bool> {
        let hw = self.hw.as_mut().expect("hardware ray tracing");
        let mut size_alpha = Vec::new();
        for &(mesh, _, alpha) in live {
            if let Some(m) = hw.meshes[mesh].as_mut().filter(|m| alpha && m.alpha.is_none()) {
                let size =
                    wgpu::BlasTriangleGeometrySizeDescriptor { flags: wgpu::AccelerationStructureGeometryFlags::empty(), ..m.size.clone() };
                m.alpha = Some(HwAccel::create_blas(&ctx.device, &size));
                size_alpha.push((mesh, size));
            }
        }
        let recreated = live.len() as u32 > hw.tlas_capacity;
        if recreated {
            hw.tlas_capacity = (live.len() as u32).next_power_of_two();
            hw.tlas = HwAccel::create_tlas(&ctx.device, hw.tlas_capacity);
        }
        for slot in 0..hw.tlas_capacity as usize {
            hw.tlas[slot] = live.get(slot).map(|&(mesh, transform, alpha)| {
                let m = hw.meshes[mesh].as_ref().expect("live instances have geometry");
                let blas = if alpha { m.alpha.as_ref().expect("built above") } else { &m.opaque };
                let rows = affine_rows(&transform);
                let flat: [f32; 12] = std::array::from_fn(|i| rows[i / 4][i % 4]);
                wgpu::TlasInstance::new(blas, flat, slot as u32, 0xff)
            });
        }
        let geometry = size_alpha
            .iter()
            .map(|(mesh, size)| {
                let m = hw.meshes[*mesh].as_ref().expect("mesh");
                (m.alpha.as_ref().expect("built above"), triangle_geometry(&hw.vertices, size, m.first_vertex))
            })
            .collect();
        build(ctx, geometry, Some(&hw.tlas))?;
        Ok(recreated)
    }
}

fn build(ctx: &crate::Context, blases: Vec<(&wgpu::Blas, wgpu::BlasTriangleGeometry)>, tlas: Option<&wgpu::Tlas>) -> crate::Result<()> {
    let entries: Vec<wgpu::BlasBuildEntry> = blases
        .into_iter()
        .map(|(blas, g)| wgpu::BlasBuildEntry { blas, geometry: wgpu::BlasGeometries::TriangleGeometries(vec![g]) })
        .collect();
    let mut enc = ctx.device.create_command_encoder(&Default::default());
    enc.build_acceleration_structures(entries.iter(), tlas);
    ctx.queue.submit([enc.finish()]);
    let _t = crate::timing::scoped(if tlas.is_some() { "r.sync.tlas_build_wait" } else { "r.sync.blas_build_wait" });
    // Passes submitted before the build has finished can miss the new geometry (seen on Metal).
    wait_for_queue(&ctx.device)
}

fn triangle_geometry<'a>(
    vertices: &'a wgpu::Buffer,
    size: &'a wgpu::BlasTriangleGeometrySizeDescriptor,
    first_vertex: u32,
) -> wgpu::BlasTriangleGeometry<'a> {
    wgpu::BlasTriangleGeometry {
        size,
        vertex_buffer: vertices,
        first_vertex,
        vertex_stride: 12,
        index_buffer: None,
        first_index: None,
        transform_buffer: None,
        transform_buffer_offset: None,
    }
}
