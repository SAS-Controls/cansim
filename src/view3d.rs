//! Instant STL preview: GPU mesh draw when wgpu can open an adapter, otherwise
//! a depth-buffered triangle rasterizer. Neither path slices the solid on the CPU.

use crate::mesh::LoadedCan;
use crate::stl::Tri;
use bytemuck::{Pod, Zeroable};

#[derive(Clone, Copy, Debug)]
pub struct OrbitCamera {
    pub yaw: f32,
    pub pitch: f32,
    pub distance: f32,
    pub pan_x: f32,
    pub pan_y: f32,
    pub target: [f32; 3],
}

impl OrbitCamera {
    pub fn fit(can: &LoadedCan) -> Self {
        let c = can.bbox.center();
        // Negative yaw puts the breech on the left and the muzzle on the right,
        // matching the half-section under the viewer.
        let mut cam = Self {
            yaw: -1.08,
            pitch: 0.20,
            distance: (can.length.max(can.od) * 1.35).max(0.08),
            pan_x: 0.0,
            pan_y: 0.0,
            target: [c[0], c[1], c[2]],
        };
        let corners = bbox_corners(can);
        for _ in 0..24 {
            let (span_x, span_y) = projected_span(&cam, &corners, 1000.0, 620.0);
            // Ignore a fit step that throws a corner up against the camera.
            if !span_x.is_finite() || span_x > 1400.0 || span_y > 900.0 {
                cam.distance *= 1.08;
            } else if span_x > 800.0 || span_y > 540.0 {
                cam.distance *= 1.05;
            } else if span_x < 740.0 && span_y < 500.0 {
                cam.distance *= 0.95;
            } else {
                break;
            }
        }
        cam.distance = cam.distance.clamp(0.05, 2.4);
        // The half-section keeps the lower half, so lift the model toward the middle.
        cam.pan_y = -can.od * 0.18;
        cam
    }

    pub fn reset_fit(&mut self, can: &LoadedCan) {
        *self = Self::fit(can);
    }
}

#[derive(Clone, Debug)]
pub struct MeshPreview {
    pub positions: Vec<[f32; 3]>,
    pub normals: Vec<[f32; 3]>,
    pub indices: Vec<u32>,
}

impl MeshPreview {
    pub fn from_can(can: &LoadedCan) -> Self {
        let mut positions = Vec::with_capacity(can.tris.len() * 3);
        let mut normals = Vec::with_capacity(can.tris.len() * 3);
        let mut indices = Vec::with_capacity(can.tris.len() * 3);
        // Keep the surface continuous. Skipping triangles punched holes in the
        // x-ray shell. Only very large meshes are thinned, and only then.
        let step = if can.tris.len() > 320_000 {
            (can.tris.len() / 280_000).max(2)
        } else {
            1
        };
        for (ti, t) in can.tris.iter().enumerate() {
            if ti % step != 0 {
                continue;
            }
            let base = positions.len() as u32;
            let n = face_normal(t);
            for p in [t.a, t.b, t.c] {
                positions.push(p);
                normals.push(n);
            }
            indices.extend_from_slice(&[base, base + 1, base + 2]);
        }
        Self {
            positions,
            normals,
            indices,
        }
    }
}

fn face_normal(t: &Tri) -> [f32; 3] {
    let n = t.n;
    let l = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
    if l > 1e-8 {
        [n[0] / l, n[1] / l, n[2] / l]
    } else {
        [0.0, 1.0, 0.0]
    }
}

#[derive(Clone, Copy, Debug)]
pub struct ViewOptions {
    pub xray: bool,
    pub half_section: bool,
    pub width: u32,
    pub height: u32,
}

/// RGBA8 image, row-major.
pub struct RgbaFrame {
    pub width: u32,
    pub height: u32,
    pub pixels: Vec<u8>,
}

pub fn render_mesh(mesh: &MeshPreview, cam: &OrbitCamera, opt: ViewOptions) -> RgbaFrame {
    use std::sync::atomic::{AtomicBool, Ordering};
    static GPU_FAILED: AtomicBool = AtomicBool::new(false);
    if !GPU_FAILED.load(Ordering::Relaxed) {
        let rendered = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            render_wgpu(mesh, cam, opt)
        }))
        .ok()
        .flatten();
        if let Some(frame) = rendered {
            return frame;
        }
        GPU_FAILED.store(true, Ordering::Relaxed);
    }
    render_cpu(mesh, cam, opt)
}

fn bbox_corners(can: &LoadedCan) -> [[f32; 3]; 8] {
    let a = can.bbox.min;
    let b = can.bbox.max;
    [
        [a[0], a[1], a[2]],
        [b[0], a[1], a[2]],
        [a[0], b[1], a[2]],
        [b[0], b[1], a[2]],
        [a[0], a[1], b[2]],
        [b[0], a[1], b[2]],
        [a[0], b[1], b[2]],
        [b[0], b[1], b[2]],
    ]
}

fn projected_span(cam: &OrbitCamera, corners: &[[f32; 3]], width: f32, height: f32) -> (f32, f32) {
    let mut min_x = f32::MAX;
    let mut max_x = f32::MIN;
    let mut min_y = f32::MAX;
    let mut max_y = f32::MIN;
    for p in corners {
        if let Some((x, y, _)) = project(cam, *p, width, height) {
            min_x = min_x.min(x);
            max_x = max_x.max(x);
            min_y = min_y.min(y);
            max_y = max_y.max(y);
        }
    }
    ((max_x - min_x).max(0.0), (max_y - min_y).max(0.0))
}

pub fn project(cam: &OrbitCamera, p: [f32; 3], width: f32, height: f32) -> Option<(f32, f32, f32)> {
    let (eye, right, up, fwd) = camera_basis(cam);
    let rel = [p[0] - eye[0], p[1] - eye[1], p[2] - eye[2]];
    let z = dot(rel, fwd);
    if z < 0.01 {
        return None;
    }
    let x = dot(rel, right);
    let y = dot(rel, up);
    let f = 1.7;
    let aspect = width / height.max(1.0);
    let ndc_x = (x * f / aspect) / z;
    let ndc_y = (y * f) / z;
    let sx = (ndc_x * 0.5 + 0.5) * width;
    let sy = (0.5 - ndc_y * 0.5) * height;
    Some((sx, sy, z))
}

fn camera_basis(cam: &OrbitCamera) -> ([f32; 3], [f32; 3], [f32; 3], [f32; 3]) {
    let cy = cam.yaw.cos();
    let sy = cam.yaw.sin();
    let cp = cam.pitch.cos();
    let sp = cam.pitch.sin();
    let fwd = [-sy * cp, -sp, -cy * cp];
    let eye = [
        cam.target[0] - fwd[0] * cam.distance + cam.pan_x,
        cam.target[1] - fwd[1] * cam.distance + cam.pan_y,
        cam.target[2] - fwd[2] * cam.distance,
    ];
    let world_up = [0.0, 1.0, 0.0];
    let mut right = cross(fwd, world_up);
    let rl = len(right).max(1e-6);
    right = [right[0] / rl, right[1] / rl, right[2] / rl];
    let up = cross(right, fwd);
    (eye, right, up, fwd)
}

fn render_cpu(mesh: &MeshPreview, cam: &OrbitCamera, opt: ViewOptions) -> RgbaFrame {
    let w = opt.width.max(8);
    let h = opt.height.max(8);
    let mut pixels = vec![0u8; (w * h * 4) as usize];
    for px in pixels.chunks_exact_mut(4) {
        px.copy_from_slice(&[12, 12, 14, 255]);
    }
    let mut depth = vec![f32::INFINITY; (w * h) as usize];
    let step = 1;
    let light = normalize([-0.35, 0.75, 0.45]);
    let mut tri_i = 0;
    while tri_i + 2 < mesh.indices.len() {
        let ia = mesh.indices[tri_i] as usize;
        let ib = mesh.indices[tri_i + 1] as usize;
        let ic = mesh.indices[tri_i + 2] as usize;
        tri_i += 3 * step;
        let pa = mesh.positions[ia];
        let pb = mesh.positions[ib];
        let pc = mesh.positions[ic];
        if opt.half_section && pa[1] > 0.0 && pb[1] > 0.0 && pc[1] > 0.0 {
            continue;
        }
        let Some(sa) = project(cam, pa, w as f32, h as f32) else {
            continue;
        };
        let Some(sb) = project(cam, pb, w as f32, h as f32) else {
            continue;
        };
        let Some(sc) = project(cam, pc, w as f32, h as f32) else {
            continue;
        };
        let n = mesh.normals[ia];
        let ndot = dot(n, light).abs();
        let shade = 0.42 + 0.58 * ndot;
        // Low alpha keeps stacked baffle walls from turning the tube solid white.
        let alpha = if opt.xray { 26 } else { 235 };
        let col = [
            (214.0 * shade) as u8,
            (218.0 * shade) as u8,
            (224.0 * shade) as u8,
            alpha,
        ];
        fill_tri(
            &mut pixels,
            &mut depth,
            w,
            h,
            sa,
            sb,
            sc,
            [pa[1], pb[1], pc[1]],
            col,
            opt.xray,
            opt.half_section,
        );
    }
    RgbaFrame {
        width: w,
        height: h,
        pixels,
    }
}

fn fill_tri(
    pixels: &mut [u8],
    depth: &mut [f32],
    w: u32,
    h: u32,
    a: (f32, f32, f32),
    b: (f32, f32, f32),
    c: (f32, f32, f32),
    world_y: [f32; 3],
    col: [u8; 4],
    xray: bool,
    half_section: bool,
) {
    let min_x = a.0.min(b.0).min(c.0).floor().max(0.0) as i32;
    let max_x = a.0.max(b.0).max(c.0).ceil().min(w as f32 - 1.0) as i32;
    let min_y = a.1.min(b.1).min(c.1).floor().max(0.0) as i32;
    let max_y = a.1.max(b.1).max(c.1).ceil().min(h as f32 - 1.0) as i32;
    let area = edge(a, b, c);
    if area.abs() < 1e-4 {
        return;
    }
    for y in min_y..=max_y {
        for x in min_x..=max_x {
            let p = (x as f32 + 0.5, y as f32 + 0.5, 0.0);
            let w0 = edge(b, c, p);
            let w1 = edge(c, a, p);
            let w2 = edge(a, b, p);
            if (w0 >= 0.0 && w1 >= 0.0 && w2 >= 0.0) || (w0 <= 0.0 && w1 <= 0.0 && w2 <= 0.0) {
                let inv = 1.0 / area;
                let z = (w0 * a.2 + w1 * b.2 + w2 * c.2) * inv;
                if half_section {
                    let y_world = (w0 * world_y[0] + w1 * world_y[1] + w2 * world_y[2]) * inv;
                    if y_world > 0.0 {
                        continue;
                    }
                }
                let i = (y as u32 * w + x as u32) as usize;
                if z < depth[i] || xray {
                    if !xray {
                        depth[i] = z;
                    } else if z < depth[i] {
                        depth[i] = z;
                    }
                    let o = i * 4;
                    if xray {
                        let src_a = col[3] as f32 / 255.0;
                        for k in 0..3 {
                            let dst = pixels[o + k] as f32;
                            let blended = col[k] as f32 * src_a + dst * (1.0 - src_a);
                            pixels[o + k] = blended.min(196.0) as u8;
                        }
                    } else {
                        pixels[o..o + 4].copy_from_slice(&col);
                    }
                }
            }
        }
    }
}

fn edge(a: (f32, f32, f32), b: (f32, f32, f32), c: (f32, f32, f32)) -> f32 {
    (c.0 - a.0) * (b.1 - a.1) - (c.1 - a.1) * (b.0 - a.0)
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct GpuVert {
    pos: [f32; 3],
    nrm: [f32; 3],
}

fn render_wgpu(mesh: &MeshPreview, cam: &OrbitCamera, opt: ViewOptions) -> Option<RgbaFrame> {
    pollster::block_on(render_wgpu_async(mesh, cam, opt))
}

async fn render_wgpu_async(
    mesh: &MeshPreview,
    cam: &OrbitCamera,
    opt: ViewOptions,
) -> Option<RgbaFrame> {
    if mesh.positions.is_empty() {
        return None;
    }
    let instance = wgpu::Instance::new(&wgpu::InstanceDescriptor {
        backends: wgpu::Backends::all(),
        ..Default::default()
    });
    let adapter = instance
        .request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: wgpu::PowerPreference::HighPerformance,
            compatible_surface: None,
            force_fallback_adapter: false,
        })
        .await?;
    let (device, queue) = adapter
        .request_device(
            &wgpu::DeviceDescriptor {
                label: Some("cansim-preview"),
                required_features: wgpu::Features::empty(),
                required_limits: wgpu::Limits::downlevel_defaults(),
                memory_hints: wgpu::MemoryHints::Performance,
            },
            None,
        )
        .await
        .ok()?;
    let _ = &queue;

    let w = opt.width.max(8);
    let h = opt.height.max(8);
    let mut verts = Vec::with_capacity(mesh.positions.len());
    for i in 0..mesh.positions.len() {
        if opt.half_section && mesh.positions[i][1] > 0.0002 {
            // Keep the vertex; the fragment clip below drops the far half.
        }
        verts.push(GpuVert {
            pos: mesh.positions[i],
            nrm: mesh.normals[i],
        });
    }
    let vbuf = buffer_from(&device, "mesh-v", bytemuck::cast_slice(&verts), wgpu::BufferUsages::VERTEX);
    let ibuf = buffer_from(
        &device,
        "mesh-i",
        bytemuck::cast_slice(&mesh.indices),
        wgpu::BufferUsages::INDEX,
    );

    let mvp = mvp_matrix(cam, w as f32, h as f32);
    let mut ubo = [0f32; 20];
    ubo[..16].copy_from_slice(&mvp);
    ubo[16] = if opt.xray { 1.0 } else { 0.0 };
    ubo[17] = if opt.half_section { 1.0 } else { 0.0 };
    let ubuf = buffer_from(
        &device,
        "mesh-u",
        bytemuck::cast_slice(&ubo),
        wgpu::BufferUsages::UNIFORM,
    );

    let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("preview"),
        source: wgpu::ShaderSource::Wgsl(PREVIEW_WGSL.into()),
    });
    let bgl = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
        label: None,
        entries: &[wgpu::BindGroupLayoutEntry {
            binding: 0,
            visibility: wgpu::ShaderStages::VERTEX_FRAGMENT,
            ty: wgpu::BindingType::Buffer {
                ty: wgpu::BufferBindingType::Uniform,
                has_dynamic_offset: false,
                min_binding_size: None,
            },
            count: None,
        }],
    });
    let bg = device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: None,
        layout: &bgl,
        entries: &[wgpu::BindGroupEntry {
            binding: 0,
            resource: ubuf.as_entire_binding(),
        }],
    });
    let pl = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: None,
        bind_group_layouts: &[&bgl],
        push_constant_ranges: &[],
    });
    let format = wgpu::TextureFormat::Rgba8Unorm;
    let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some("preview-pipe"),
        layout: Some(&pl),
        vertex: wgpu::VertexState {
            module: &shader,
            entry_point: Some("vs"),
            buffers: &[wgpu::VertexBufferLayout {
                array_stride: std::mem::size_of::<GpuVert>() as u64,
                step_mode: wgpu::VertexStepMode::Vertex,
                attributes: &wgpu::vertex_attr_array![0 => Float32x3, 1 => Float32x3],
            }],
            compilation_options: Default::default(),
        },
        fragment: Some(wgpu::FragmentState {
            module: &shader,
            entry_point: Some("fs"),
            targets: &[Some(wgpu::ColorTargetState {
                format,
                blend: Some(wgpu::BlendState::ALPHA_BLENDING),
                write_mask: wgpu::ColorWrites::ALL,
            })],
            compilation_options: Default::default(),
        }),
        primitive: wgpu::PrimitiveState {
            cull_mode: None,
            ..Default::default()
        },
        depth_stencil: Some(wgpu::DepthStencilState {
            format: wgpu::TextureFormat::Depth32Float,
            depth_write_enabled: !opt.xray,
            depth_compare: wgpu::CompareFunction::Less,
            stencil: wgpu::StencilState::default(),
            bias: wgpu::DepthBiasState::default(),
        }),
        multisample: wgpu::MultisampleState::default(),
        multiview: None,
        cache: None,
    });

    let color = device.create_texture(&wgpu::TextureDescriptor {
        label: Some("preview-color"),
        size: wgpu::Extent3d {
            width: w,
            height: h,
            depth_or_array_layers: 1,
        },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
        view_formats: &[],
    });
    let depth = device.create_texture(&wgpu::TextureDescriptor {
        label: Some("preview-depth"),
        size: wgpu::Extent3d {
            width: w,
            height: h,
            depth_or_array_layers: 1,
        },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format: wgpu::TextureFormat::Depth32Float,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
        view_formats: &[],
    });
    let color_view = color.create_view(&wgpu::TextureViewDescriptor::default());
    let depth_view = depth.create_view(&wgpu::TextureViewDescriptor::default());
    let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor { label: None });
    {
        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: None,
            color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                view: &color_view,
                resolve_target: None,
                ops: wgpu::Operations {
                    load: wgpu::LoadOp::Clear(wgpu::Color {
                        r: 0.047,
                        g: 0.047,
                        b: 0.055,
                        a: 1.0,
                    }),
                    store: wgpu::StoreOp::Store,
                },
            })],
            depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment {
                view: &depth_view,
                depth_ops: Some(wgpu::Operations {
                    load: wgpu::LoadOp::Clear(1.0),
                    store: wgpu::StoreOp::Store,
                }),
                stencil_ops: None,
            }),
            timestamp_writes: None,
            occlusion_query_set: None,
        });
        pass.set_pipeline(&pipeline);
        pass.set_bind_group(0, &bg, &[]);
        pass.set_vertex_buffer(0, vbuf.slice(..));
        pass.set_index_buffer(ibuf.slice(..), wgpu::IndexFormat::Uint32);
        pass.draw_indexed(0..mesh.indices.len() as u32, 0, 0..1);
    }
    let padded = align_256(w * 4);
    let buf_size = (padded * h) as u64;
    let readback = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("preview-read"),
        size: buf_size,
        usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
        mapped_at_creation: false,
    });
    encoder.copy_texture_to_buffer(
        wgpu::ImageCopyTexture {
            texture: &color,
            mip_level: 0,
            origin: wgpu::Origin3d::ZERO,
            aspect: wgpu::TextureAspect::All,
        },
        wgpu::ImageCopyBuffer {
            buffer: &readback,
            layout: wgpu::ImageDataLayout {
                offset: 0,
                bytes_per_row: Some(padded),
                rows_per_image: Some(h),
            },
        },
        wgpu::Extent3d {
            width: w,
            height: h,
            depth_or_array_layers: 1,
        },
    );
    queue.submit(Some(encoder.finish()));
    let slice = readback.slice(..);
    let (tx, rx) = std::sync::mpsc::channel();
    slice.map_async(wgpu::MapMode::Read, move |r| {
        let _ = tx.send(r);
    });
    device.poll(wgpu::Maintain::Wait);
    rx.recv().ok()?.ok()?;
    let mapped = slice.get_mapped_range();
    let mut pixels = vec![0u8; (w * h * 4) as usize];
    for y in 0..h {
        let src = (y * padded) as usize;
        let dst = (y * w * 4) as usize;
        pixels[dst..dst + (w * 4) as usize].copy_from_slice(&mapped[src..src + (w * 4) as usize]);
    }
    drop(mapped);
    readback.unmap();
    Some(RgbaFrame {
        width: w,
        height: h,
        pixels,
    })
}

fn mvp_matrix(cam: &OrbitCamera, width: f32, height: f32) -> [f32; 16] {
    let (eye, right, up, fwd) = camera_basis(cam);
    let f = 1.7;
    let aspect = width / height.max(1.0);
    let view = [
        right[0], up[0], fwd[0], 0.0, right[1], up[1], fwd[1], 0.0, right[2], up[2], fwd[2], 0.0,
        -dot(right, eye),
        -dot(up, eye),
        -dot(fwd, eye),
        1.0,
    ];
    let near = 0.01;
    let far = 8.0;
    let proj = [
        f / aspect,
        0.0,
        0.0,
        0.0,
        0.0,
        f,
        0.0,
        0.0,
        0.0,
        0.0,
        far / (far - near),
        1.0,
        0.0,
        0.0,
        -near * far / (far - near),
        0.0,
    ];
    mul4(proj, view)
}

fn mul4(a: [f32; 16], b: [f32; 16]) -> [f32; 16] {
    let mut o = [0f32; 16];
    for c in 0..4 {
        for r in 0..4 {
            o[c * 4 + r] = a[r] * b[c * 4] + a[4 + r] * b[c * 4 + 1] + a[8 + r] * b[c * 4 + 2]
                + a[12 + r] * b[c * 4 + 3];
        }
    }
    o
}

fn align_256(n: u32) -> u32 {
    (n + 255) & !255
}

fn buffer_from(
    device: &wgpu::Device,
    label: &str,
    bytes: &[u8],
    usage: wgpu::BufferUsages,
) -> wgpu::Buffer {
    let size = bytes.len().max(4) as u64;
    let buf = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some(label),
        size,
        usage,
        mapped_at_creation: true,
    });
    {
        let mut mapped = buf.slice(..).get_mapped_range_mut();
        mapped[..bytes.len()].copy_from_slice(bytes);
    }
    buf.unmap();
    buf
}

fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}
fn len(a: [f32; 3]) -> f32 {
    dot(a, a).sqrt()
}
fn normalize(a: [f32; 3]) -> [f32; 3] {
    let l = len(a).max(1e-8);
    [a[0] / l, a[1] / l, a[2] / l]
}

const PREVIEW_WGSL: &str = r#"
struct Ubo {
    mvp: mat4x4<f32>,
    xray: f32,
    half: f32,
    pad0: f32,
    pad1: f32,
};
@group(0) @binding(0) var<uniform> u: Ubo;
struct VsIn {
    @location(0) pos: vec3<f32>,
    @location(1) nrm: vec3<f32>,
};
struct VsOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) nrm: vec3<f32>,
    @location(1) world: vec3<f32>,
};
@vertex
fn vs(v: VsIn) -> VsOut {
    var o: VsOut;
    o.clip = u.mvp * vec4<f32>(v.pos, 1.0);
    o.nrm = v.nrm;
    o.world = v.pos;
    return o;
}
@fragment
fn fs(v: VsOut) -> @location(0) vec4<f32> {
    if (u.half > 0.5 && v.world.y > 0.0) {
        discard;
    }
    let light = normalize(vec3<f32>(-0.35, 0.75, 0.45));
    let nd = abs(dot(normalize(v.nrm), light));
    let shade = 0.28 + 0.72 * nd;
    let rgb = vec3<f32>(0.59, 0.61, 0.64) * shade;
    let a = select(0.94, 0.16, u.xray > 0.5);
    return vec4<f32>(rgb, a);
}
"#;

