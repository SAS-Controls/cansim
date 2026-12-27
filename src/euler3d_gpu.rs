//! Portable 3D Euler backend: wgpu compute when a compatible GPU is present,
//! otherwise the multi-core CPU solver.

use crate::ammo::BlastDrive;
use crate::bullet::BulletSpec;
use crate::euler3d::{Euler3D, Field3D};
use crate::gas::{Prim, P_AMB, R_AIR, RHO_AMB};
use crate::mesh::Grid3;
use bytemuck::{Pod, Zeroable};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::{Arc, Mutex, OnceLock};

static BACKEND: OnceLock<BackendInfo> = OnceLock::new();

#[derive(Clone, Debug)]
struct BackendInfo {
    gpu: bool,
    label: String,
    max_storage_buffer_binding_size: u64,
    max_buffer_size: u64,
}

fn probe_backend() -> BackendInfo {
    match GpuEuler3D::probe() {
        Ok((label, binding, buffer)) => BackendInfo {
            gpu: true,
            label: format!("GPU: {label}"),
            max_storage_buffer_binding_size: binding,
            max_buffer_size: buffer,
        },
        Err(_) => BackendInfo {
            gpu: false,
            label: "CPU".into(),
            max_storage_buffer_binding_size: 0,
            max_buffer_size: 0,
        },
    }
}

fn backend_info() -> &'static BackendInfo {
    BACKEND.get_or_init(probe_backend)
}

/// Compact UI / notes label: `GPU: <adapter>` or `CPU`.
pub fn backend_label() -> String {
    backend_info().label.clone()
}

pub fn gpu_available() -> bool {
    backend_info().gpu
}

/// Bytes in the largest 3D storage buffer: 8 packed f32 primitives per cell.
pub const GPU_FIELD_BYTES_PER_CELL: u64 = 32;
/// All 3D solver buffers: four field buffers plus four u32 masks.
pub const GPU_TOTAL_BYTES_PER_CELL: u64 = 32 * 4 + 4 * 4;

/// Largest Cartesian cell count that fits the adapter's storage-buffer limits,
/// with headroom so a smaller GPU coarsens `dx` instead of failing allocation.
pub fn max_cells_for_gpu_limits(max_storage_binding: u64, max_buffer_size: u64) -> usize {
    let usable_binding = max_storage_binding.saturating_mul(85) / 100;
    let usable_buffer = max_buffer_size.saturating_mul(85) / 100;
    let by_binding = usable_binding / GPU_FIELD_BYTES_PER_CELL;
    let by_buffer = usable_buffer / GPU_FIELD_BYTES_PER_CELL;
    // Keep a floor so Fast still runs on a downlevel adapter that can bind the shader.
    by_binding.min(by_buffer).max(80_000) as usize
}

/// Adapter cell cap when a GPU is present. `None` on the CPU path.
pub fn gpu_max_grid_cells() -> Option<usize> {
    let info = backend_info();
    if !info.gpu {
        return None;
    }
    Some(max_cells_for_gpu_limits(
        info.max_storage_buffer_binding_size,
        info.max_buffer_size,
    ))
}

/// Split huge dispatches so one Windows DX12 submit stays well under the 2 s TDR.
pub fn tdr_chunk_cells(n: usize) -> u32 {
    if n > 2_000_000 {
        1_048_576
    } else {
        n.max(1) as u32
    }
}

/// Unified 3D solver used by `run_simulation`.
pub enum Solver3D {
    Cpu(Euler3D),
    Gpu(GpuEuler3D),
}

impl Solver3D {
    pub fn new(
        grid: &Grid3,
        drive: BlastDrive,
        muzzle_z: f64,
        breech_z: f64,
        mic: [f64; 3],
        active: &[bool],
    ) -> Self {
        let mut cpu = Euler3D::new(grid, drive.clone(), muzzle_z, breech_z, mic);
        if !active.is_empty() {
            cpu.field.set_active_mask(active.to_vec());
        }
        if gpu_available() {
            let built = catch_unwind(AssertUnwindSafe(|| GpuEuler3D::from_cpu(&cpu)));
            match built {
                Ok(Ok(gpu)) => return Solver3D::Gpu(gpu),
                Ok(Err(_)) | Err(_) => {}
            }
        }
        Solver3D::Cpu(cpu)
    }

    pub fn backend_label(&self) -> String {
        match self {
            Solver3D::Cpu(_) => "CPU".into(),
            Solver3D::Gpu(g) => format!("GPU: {}", g.adapter_name),
        }
    }

    pub fn sync_host_field(&mut self) {
        if let Solver3D::Gpu(s) = self {
            let _ = s.sync_cpu_field();
        }
    }

    pub fn field(&self) -> &Field3D {
        match self {
            Solver3D::Cpu(s) => &s.field,
            Solver3D::Gpu(s) => &s.cpu.field,
        }
    }

    pub fn gamma(&self) -> f64 {
        match self {
            Solver3D::Cpu(s) => s.gamma,
            Solver3D::Gpu(s) => s.cpu.gamma,
        }
    }

    pub fn t(&self) -> f64 {
        match self {
            Solver3D::Cpu(s) => s.t,
            Solver3D::Gpu(s) => s.cpu.t,
        }
    }

    pub fn enable_bullet(&mut self, spec: BulletSpec) {
        match self {
            Solver3D::Cpu(s) => s.enable_bullet(spec),
            Solver3D::Gpu(s) => {
                s.cpu.enable_bullet(spec);
                let _ = s.upload_field();
            }
        }
    }

    pub fn bullet_pose(&self) -> Option<(f32, f32, f32)> {
        match self {
            Solver3D::Cpu(s) => s.bullet_pose(),
            Solver3D::Gpu(s) => s.cpu.bullet_pose(),
        }
    }

    /// Solver bullet span `[z_base, z_tip]`. `bullet_nose_z` is the tip.
    pub fn bullet_z_span(&self) -> Option<(f64, f64)> {
        match self {
            Solver3D::Cpu(s) => s.bullet_z_span(),
            Solver3D::Gpu(s) => s.cpu.bullet_z_span(),
        }
    }

    pub fn cfl_dt(&self) -> f64 {
        match self {
            Solver3D::Cpu(s) => s.cfl_dt(),
            Solver3D::Gpu(s) => s.cfl_dt(),
        }
    }

    pub fn step(&mut self, dt: f64) -> Result<(), String> {
        match self {
            Solver3D::Cpu(s) => s.step(dt),
            Solver3D::Gpu(s) => match s.step(dt) {
                Ok(()) => Ok(()),
                Err(_) => {
                    // Mid-run GPU failure: finish this step and the rest of the run on the CPU.
                    let mut cpu = s.take_cpu();
                    let result = cpu.step(dt);
                    *self = Solver3D::Cpu(cpu);
                    result
                }
            },
        }
    }

    pub fn mic_pressure(&self) -> f64 {
        match self {
            Solver3D::Cpu(s) => s.mic_pressure(),
            Solver3D::Gpu(s) => s.mic_pressure(),
        }
    }

    pub fn breech_pressure(&self) -> f64 {
        match self {
            Solver3D::Cpu(s) => s.breech_pressure(),
            Solver3D::Gpu(s) => s.breech_pressure(),
        }
    }

    pub fn muzzle_speed(&self) -> f64 {
        match self {
            Solver3D::Cpu(s) => s.muzzle_speed(),
            Solver3D::Gpu(s) => s.muzzle_speed(),
        }
    }
}

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
struct GpuParams {
    nx: u32,
    ny: u32,
    nz: u32,
    n: u32,
    dx: f32,
    dt: f32,
    gamma: f32,
    bullet_speed: f32,
    origin_x: f32,
    origin_y: f32,
    origin_z: f32,
    bore_r: f32,
    inlet_rho: f32,
    inlet_p: f32,
    inlet_w: f32,
    breech_z: f32,
    muzzle_z: f32,
    p_amb: f32,
    rho_amb: f32,
    r_air: f32,
    inlet_open: u32,
    dispatch_x: u32,
    bullet_on: u32,
    cell_base: u32,
    bullet_nose_z: f32,
    bullet_len: f32,
    bullet_radius: f32,
    bullet_nose_len: f32,
    mic_x: f32,
    mic_y: f32,
    mic_z: f32,
    pad3: f32,
}

pub struct GpuEuler3D {
    cpu: Euler3D,
    adapter_name: String,
    device: wgpu::Device,
    queue: wgpu::Queue,
    params_buf: wgpu::Buffer,
    prim_buf: wgpu::Buffer,
    solid_buf: wgpu::Buffer,
    bullet_buf: wgpu::Buffer,
    active_buf: wgpu::Buffer,
    _cons_buf: wgpu::Buffer,
    _resid_buf: wgpu::Buffer,
    _scratch_buf: wgpu::Buffer,
    bind: wgpu::BindGroup,
    pipe_residual: wgpu::ComputePipeline,
    pipe_store: wgpu::ComputePipeline,
    pipe_save: wgpu::ComputePipeline,
    pipe_euler: wgpu::ComputePipeline,
    pipe_heun: wgpu::ComputePipeline,
    pipe_post: wgpu::ComputePipeline,
    pipe_bullet_mark: wgpu::ComputePipeline,
    pipe_bullet: wgpu::ComputePipeline,
    pipe_probe: wgpu::ComputePipeline,
    static_solid_buf: wgpu::Buffer,
    probe_buf: wgpu::Buffer,
    error_flag: Arc<Mutex<Option<String>>>,
    max_groups: u32,
    dispatch: (u32, u32, u32),
    field_dirty: bool,
    probe: GpuProbe,
    steps_since_poll: u32,
    n: usize,
    last_dt: f64,
}

#[derive(Clone, Copy, Debug, Default)]
struct GpuProbe {
    mic_p: f64,
    breech_p: f64,
    muzzle_speed: f64,
    max_s: f64,
    bad: bool,
    valid: bool,
}

/// 2D workgroup grid so a flat cell count can exceed 65,535 groups.
pub fn dispatch_grid(n: u32, max_groups_per_dim: u32) -> (u32, u32, u32) {
    let groups = n.div_ceil(64).max(1);
    let max_x = max_groups_per_dim.max(1);
    let gx = groups.min(max_x);
    let gy = groups.div_ceil(gx).max(1);
    (gx, gy, 1)
}

/// Device limits requested for the 3D compute solver.
/// Returns `None` when the adapter cannot bind the shader's storage buffers.
pub fn required_compute_limits(adapter: &wgpu::Limits) -> Option<wgpu::Limits> {
    if adapter.max_storage_buffers_per_shader_stage < 9 {
        return None;
    }
    if adapter.max_compute_invocations_per_workgroup < 64 {
        return None;
    }
    if adapter.max_compute_workgroups_per_dimension < 1 {
        return None;
    }
    Some(adapter.clone())
}

impl GpuEuler3D {
    pub(crate) fn probe() -> Result<(String, u64, u64), String> {
        let instance = wgpu::Instance::new(&wgpu::InstanceDescriptor {
            backends: wgpu::Backends::PRIMARY,
            ..Default::default()
        });
        let adapter = pollster::block_on(request_best_adapter(&instance))
            .ok_or_else(|| "no wgpu adapter".to_string())?;
        let info = adapter.get_info();
        if info.device_type == wgpu::DeviceType::Cpu {
            return Err("CPU adapter skipped".into());
        }
        let limits = adapter.limits();
        if required_compute_limits(&limits).is_none() {
            return Err("adapter cannot run the 3D compute shader".into());
        }
        Ok((
            info.name,
            limits.max_storage_buffer_binding_size as u64,
            limits.max_buffer_size,
        ))
    }

    fn from_cpu(cpu: &Euler3D) -> Result<Self, String> {
        let instance = wgpu::Instance::new(&wgpu::InstanceDescriptor {
            backends: wgpu::Backends::PRIMARY,
            ..Default::default()
        });
        let adapter = pollster::block_on(request_best_adapter(&instance))
            .ok_or_else(|| "no wgpu adapter".to_string())?;
        let info = adapter.get_info();
        if info.device_type == wgpu::DeviceType::Cpu {
            return Err("CPU adapter skipped".into());
        }
        Self::from_cpu_on_adapter(cpu, adapter, info)
    }

    fn from_cpu_on_adapter(
        cpu: &Euler3D,
        adapter: wgpu::Adapter,
        info: wgpu::AdapterInfo,
    ) -> Result<Self, String> {
        let n = cpu.field.w.len();
        let bytes = (n * 8 * 4) as u64;
        let limits = adapter.limits();
        let Some(required_limits) = required_compute_limits(&limits) else {
            return Err("adapter cannot run the 3D compute shader".into());
        };
        let max_cells = max_cells_for_gpu_limits(
            limits.max_storage_buffer_binding_size as u64,
            limits.max_buffer_size,
        );
        if n > max_cells
            || bytes > limits.max_storage_buffer_binding_size as u64
            || bytes > limits.max_buffer_size
        {
            return Err("3D field exceeds GPU buffer limits".into());
        }
        let desc = wgpu::DeviceDescriptor {
            label: Some("cansim-euler3d"),
            required_features: wgpu::Features::empty(),
            required_limits,
            memory_hints: wgpu::MemoryHints::Performance,
        };
        let (device, queue) = pollster::block_on(adapter.request_device(&desc, None))
            .map_err(|e| format!("wgpu device: {e}"))?;
        let error_flag = Arc::new(Mutex::new(None));
        let error_slot = error_flag.clone();
        device.on_uncaptured_error(Box::new(move |err| {
            if let Ok(mut slot) = error_slot.lock() {
                *slot = Some(err.to_string());
            }
        }));
        device.push_error_scope(wgpu::ErrorFilter::Validation);
        device.push_error_scope(wgpu::ErrorFilter::OutOfMemory);

        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("euler3d"),
            source: wgpu::ShaderSource::Wgsl(include_str!("shaders/euler3d.wgsl").into()),
        });

        let bind_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("euler3d-layout"),
            entries: &[
                uniform_entry(0),
                storage_entry(1, false),
                storage_entry(2, false),
                storage_entry(3, false),
                storage_entry(4, true),
                storage_entry(5, false),
                storage_entry(6, false),
                storage_entry(7, false),
                storage_entry(8, true),
                storage_entry(9, false),
            ],
        });
        let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("euler3d-pipe-layout"),
            bind_group_layouts: &[&bind_layout],
            push_constant_ranges: &[],
        });
        let make_pipe = |entry: &str| {
            device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
                label: Some(entry),
                layout: Some(&pipeline_layout),
                module: &shader,
                entry_point: Some(entry),
                compilation_options: Default::default(),
                cache: None,
            })
        };
        let pipe_residual = make_pipe("cs_residual");
        let pipe_store = make_pipe("cs_store_cons");
        let pipe_save = make_pipe("cs_save_resid");
        let pipe_euler = make_pipe("cs_euler");
        let pipe_heun = make_pipe("cs_heun");
        let pipe_post = make_pipe("cs_post");
        let pipe_bullet_mark = make_pipe("cs_bullet_mark");
        let pipe_bullet = make_pipe("cs_bullet");
        let pipe_probe = make_pipe("cs_probe");

        let params_buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("params"),
            size: std::mem::size_of::<GpuParams>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let prim_buf = storage_buf(&device, "prim", bytes, true);
        let solid_buf = storage_buf(&device, "solid", (n * 4) as u64, false);
        let bullet_buf = storage_buf(&device, "bullet", (n * 4) as u64, false);
        let active_buf = storage_buf(&device, "active", (n * 4) as u64, false);
        let cons_buf = storage_buf(&device, "cons", bytes, false);
        let resid_buf = storage_buf(&device, "resid", bytes, false);
        let scratch_buf = storage_buf(&device, "scratch", bytes, false);
        let static_solid_buf = storage_buf(&device, "static-solid", (n * 4) as u64, false);
        let max_groups = limits.max_compute_workgroups_per_dimension.max(1);
        let dispatch = dispatch_grid(n as u32, max_groups);
        let probe_groups = dispatch.0.saturating_mul(dispatch.1).max(1);
        let probe_buf = storage_buf(&device, "probe", ((4 + probe_groups) * 4) as u64, true);

        let bind = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("euler3d-bind"),
            layout: &bind_layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: params_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: prim_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: solid_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 3,
                    resource: bullet_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 4,
                    resource: active_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 5,
                    resource: cons_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 6,
                    resource: resid_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 7,
                    resource: scratch_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 8,
                    resource: static_solid_buf.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 9,
                    resource: probe_buf.as_entire_binding(),
                },
            ],
        });

        if let Some(err) = pollster::block_on(device.pop_error_scope())
            .or(pollster::block_on(device.pop_error_scope()))
        {
            return Err(format!("wgpu setup: {err}"));
        }
        if let Ok(slot) = error_flag.lock() {
            if let Some(err) = slot.as_ref() {
                return Err(format!("wgpu setup: {err}"));
            }
        }

        let mut gpu = Self {
            cpu: clone_solver(cpu),
            adapter_name: info.name,
            device,
            queue,
            params_buf,
            prim_buf,
            solid_buf,
            bullet_buf,
            active_buf,
            _cons_buf: cons_buf,
            _resid_buf: resid_buf,
            _scratch_buf: scratch_buf,
            bind,
            pipe_residual,
            pipe_store,
            pipe_save,
            pipe_euler,
            pipe_heun,
            pipe_post,
            pipe_bullet_mark,
            pipe_bullet,
            pipe_probe,
            static_solid_buf,
            probe_buf,
            error_flag,
            max_groups,
            dispatch,
            field_dirty: false,
            probe: GpuProbe::default(),
            steps_since_poll: 0,
            n,
            last_dt: 0.0,
        };
        gpu.upload_field()?;
        gpu.refresh_probe()?;
        Ok(gpu)
    }

    fn upload_field(&mut self) -> Result<(), String> {
        let n = self.n;
        let mut prim = vec![0.0f32; n * 8];
        let mut solid = vec![0u32; n];
        let mut bullet = vec![0u32; n];
        let mut active = vec![1u32; n];
        let mut static_solid = vec![0u32; n];
        for i in 0..n {
            let w = self.cpu.field.w[i];
            prim[i * 8] = w.rho as f32;
            prim[i * 8 + 1] = w.u as f32;
            prim[i * 8 + 2] = w.v as f32;
            prim[i * 8 + 3] = w.w as f32;
            prim[i * 8 + 4] = w.p as f32;
            solid[i] = self.cpu.field.solid[i] as u32;
            bullet[i] = self.cpu.field.bullet[i] as u32;
            static_solid[i] = self.cpu.field.static_solid[i] as u32;
            active[i] = self.cpu.field.active.get(i).copied().unwrap_or(true) as u32;
        }
        self.queue
            .write_buffer(&self.prim_buf, 0, bytemuck::cast_slice(&prim));
        self.queue
            .write_buffer(&self.solid_buf, 0, bytemuck::cast_slice(&solid));
        self.queue
            .write_buffer(&self.bullet_buf, 0, bytemuck::cast_slice(&bullet));
        self.queue
            .write_buffer(&self.active_buf, 0, bytemuck::cast_slice(&active));
        self.queue.write_buffer(
            &self.static_solid_buf,
            0,
            bytemuck::cast_slice(&static_solid),
        );
        self.field_dirty = false;
        Ok(())
    }

    fn download_field(&mut self) -> Result<(), String> {
        let bytes = (self.n * 8 * 4) as u64;
        let staging = self.device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("prim-read"),
            size: bytes,
            usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let mut encoder = self
            .device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("dl") });
        encoder.copy_buffer_to_buffer(&self.prim_buf, 0, &staging, 0, bytes);
        self.queue.submit(Some(encoder.finish()));
        let slice = staging.slice(..);
        let (tx, rx) = std::sync::mpsc::channel();
        slice.map_async(wgpu::MapMode::Read, move |r| {
            let _ = tx.send(r);
        });
        self.device.poll(wgpu::Maintain::Wait);
        rx.recv()
            .map_err(|_| "GPU download cancelled".to_string())?
            .map_err(|e| format!("GPU map failed: {e}"))?;
        let data = slice.get_mapped_range();
        let vals: &[f32] = bytemuck::cast_slice(&data);
        for i in 0..self.n {
            let b = i * 8;
            self.cpu.field.w[i] = Prim {
                rho: vals[b] as f64,
                u: vals[b + 1] as f64,
                v: vals[b + 2] as f64,
                w: vals[b + 3] as f64,
                p: vals[b + 4] as f64,
            };
        }
        drop(data);
        staging.unmap();
        self.field_dirty = false;
        Ok(())
    }

    fn sync_cpu_field(&mut self) -> Result<(), String> {
        if self.field_dirty {
            self.download_field()?;
            self.cpu.sync_bullet_public();
        }
        Ok(())
    }

    fn take_cpu(&mut self) -> Euler3D {
        let _ = self.sync_cpu_field();
        clone_solver(&self.cpu)
    }

    fn check_gpu_error(&self) -> Result<(), String> {
        if let Ok(slot) = self.error_flag.lock() {
            if let Some(err) = slot.as_ref() {
                return Err(format!("GPU error: {err}"));
            }
        }
        Ok(())
    }

    fn read_buffer(&self, buf: &wgpu::Buffer, bytes: u64) -> Result<Vec<u8>, String> {
        let staging = self.device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("readback"),
            size: bytes.max(16),
            usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let mut encoder = self
            .device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("probe-dl"),
            });
        encoder.copy_buffer_to_buffer(buf, 0, &staging, 0, bytes);
        self.queue.submit(Some(encoder.finish()));
        let slice = staging.slice(..);
        let (tx, rx) = std::sync::mpsc::channel();
        slice.map_async(wgpu::MapMode::Read, move |r| {
            let _ = tx.send(r);
        });
        self.device.poll(wgpu::Maintain::Wait);
        rx.recv()
            .map_err(|_| "GPU download cancelled".to_string())?
            .map_err(|e| format!("GPU map failed: {e}"))?;
        let data = slice.get_mapped_range().to_vec();
        staging.unmap();
        Ok(data)
    }

    fn refresh_probe(&mut self) -> Result<(), String> {
        self.last_dt = 0.0;
        self.write_params(0.0, 0);
        let pipe = self.pipe_probe.clone();
        self.dispatch_full(&pipe);
        self.device.poll(wgpu::Maintain::Wait);
        self.check_gpu_error()?;
        let groups = self.dispatch.0.saturating_mul(self.dispatch.1).max(1);
        let bytes = ((4 + groups) * 4) as u64;
        let raw = self.read_buffer(&self.probe_buf, bytes)?;
        let vals: &[f32] = bytemuck::cast_slice(&raw[..bytes as usize]);
        let mut max_s = 1e-9f32;
        for v in vals.iter().skip(4) {
            if v.is_finite() {
                max_s = max_s.max(*v);
            }
        }
        if self.cpu.field.bullet_speed > 0.0 {
            max_s = max_s.max((self.cpu.field.bullet_speed / self.cpu.field.dx) as f32);
        }
        self.probe = GpuProbe {
            mic_p: vals[0] as f64,
            breech_p: vals[1] as f64,
            muzzle_speed: vals[2] as f64,
            max_s: max_s as f64,
            bad: vals[3] > 0.5,
            valid: true,
        };
        Ok(())
    }

    fn cfl_dt(&self) -> f64 {
        if self.probe.valid {
            crate::solver::CFL / self.probe.max_s.max(1e-9)
        } else {
            self.cpu.cfl_dt()
        }
    }

    fn mic_pressure(&self) -> f64 {
        if self.probe.valid {
            self.probe.mic_p
        } else {
            self.cpu.mic_pressure()
        }
    }

    fn breech_pressure(&self) -> f64 {
        if self.probe.valid {
            self.probe.breech_p
        } else {
            self.cpu.breech_pressure()
        }
    }

    fn muzzle_speed(&self) -> f64 {
        if self.probe.valid {
            self.probe.muzzle_speed
        } else {
            self.cpu.muzzle_speed()
        }
    }

    fn write_params(&self, dt: f64, cell_base: u32) {
        let t_drive = if self.cpu.bullet.is_some() {
            (self.cpu.t - self.cpu.t_uncork).max(0.0)
        } else {
            self.cpu.t
        };
        let inlet_open = self.cpu.bullet.is_none() || self.cpu.t >= self.cpu.t_uncork;
        let p_in = self.cpu.drive.pressure_at(t_drive);
        let t_in = self.cpu.drive.temperature_at(t_drive);
        let inlet_w = if inlet_open {
            self.cpu.drive.jet_speed_mps * (-t_drive / self.cpu.drive.tau_s.max(1e-6)).exp()
        } else {
            0.0
        };
        let params = GpuParams {
            nx: self.cpu.field.nx as u32,
            ny: self.cpu.field.ny as u32,
            nz: self.cpu.field.nz as u32,
            n: self.n as u32,
            dx: self.cpu.field.dx as f32,
            dt: dt as f32,
            gamma: self.cpu.gamma as f32,
            bullet_speed: self.cpu.field.bullet_speed as f32,
            origin_x: self.cpu.field.origin[0] as f32,
            origin_y: self.cpu.field.origin[1] as f32,
            origin_z: self.cpu.field.origin[2] as f32,
            bore_r: self.cpu.drive.bore_radius() as f32,
            inlet_rho: (p_in / (R_AIR * t_in)) as f32,
            inlet_p: p_in as f32,
            inlet_w: inlet_w as f32,
            breech_z: self.cpu.breech_z as f32,
            muzzle_z: self.cpu.muzzle_z as f32,
            p_amb: P_AMB as f32,
            rho_amb: RHO_AMB as f32,
            r_air: R_AIR as f32,
            inlet_open: inlet_open as u32,
            dispatch_x: self.dispatch.0.saturating_mul(64),
            bullet_on: self.cpu.bullet.is_some() as u32,
            cell_base,
            bullet_nose_z: self.cpu.bullet_nose_z as f32,
            bullet_len: self.cpu.bullet.map(|b| b.length_m as f32).unwrap_or(0.0),
            bullet_radius: self
                .cpu
                .bullet
                .map(|b| b.radius_m() as f32)
                .unwrap_or(0.0),
            bullet_nose_len: self
                .cpu
                .bullet
                .map(|b| b.nose_length_m() as f32)
                .unwrap_or(0.0),
            mic_x: self.cpu.mic[0] as f32,
            mic_y: self.cpu.mic[1] as f32,
            mic_z: self.cpu.mic[2] as f32,
            pad3: 0.0,
        };
        self.queue
            .write_buffer(&self.params_buf, 0, bytemuck::bytes_of(&params));
    }

    fn dispatch(&mut self, pipe: &wgpu::ComputePipeline) {
        self.dispatch_range(pipe, true);
    }

    fn dispatch_full(&mut self, pipe: &wgpu::ComputePipeline) {
        self.dispatch_range(pipe, false);
    }

    fn dispatch_range(&mut self, pipe: &wgpu::ComputePipeline, chunked: bool) {
        let n = self.n as u32;
        let chunk = if chunked {
            tdr_chunk_cells(self.n)
        } else {
            n.max(1)
        };
        let saved = self.dispatch;
        let mut base = 0u32;
        while base < n {
            let count = (n - base).min(chunk);
            // Match dispatch_x to this launch so cell_id = local + cell_base.
            self.dispatch = dispatch_grid(count, self.max_groups);
            self.write_params(self.last_dt, base);
            let mut encoder = self
                .device
                .create_command_encoder(&wgpu::CommandEncoderDescriptor { label: Some("step") });
            {
                let mut pass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
                    label: Some("euler"),
                    timestamp_writes: None,
                });
                pass.set_pipeline(pipe);
                pass.set_bind_group(0, &self.bind, &[]);
                let (gx, gy, gz) = self.dispatch;
                pass.dispatch_workgroups(gx, gy, gz);
            }
            self.queue.submit(Some(encoder.finish()));
            if chunked && n > 2_000_000 {
                // Finish this slice before the next submit so a 10–18 M cell
                // residual cannot sit on the Windows TDR clock as one long job.
                self.device.poll(wgpu::Maintain::Wait);
            }
            base = base.saturating_add(count);
        }
        self.dispatch = saved;
        self.write_params(self.last_dt, 0);
    }

    fn step(&mut self, dt: f64) -> Result<(), String> {
        let stepped = catch_unwind(AssertUnwindSafe(|| self.step_gpu(dt)));
        match stepped {
            Ok(result) => result,
            Err(_) => Err("GPU 3D solver panicked".into()),
        }
    }

    fn step_gpu(&mut self, dt: f64) -> Result<(), String> {
        self.check_gpu_error()?;
        self.last_dt = dt;
        if let Some(spec) = self.cpu.bullet {
            self.cpu.bullet_nose_z = spec.nose_after(self.cpu.bullet_nose_z, dt);
            let mark = self.pipe_bullet_mark.clone();
            let bullet = self.pipe_bullet.clone();
            self.dispatch(&mark);
            self.dispatch(&bullet);
        }
        let store = self.pipe_store.clone();
        let residual = self.pipe_residual.clone();
        let save = self.pipe_save.clone();
        let euler = self.pipe_euler.clone();
        let heun = self.pipe_heun.clone();
        let post = self.pipe_post.clone();
        self.dispatch(&store);
        self.dispatch(&residual);
        self.dispatch(&save);
        self.dispatch(&euler);
        // Second RK stage. Inlet drive uses t+dt.
        self.cpu.t += dt;
        self.dispatch(&residual);
        self.cpu.t -= dt;
        self.dispatch(&heun);
        self.dispatch(&post);
        if self.cpu.bullet.is_some() {
            let mark = self.pipe_bullet_mark.clone();
            let bullet = self.pipe_bullet.clone();
            self.dispatch(&mark);
            self.dispatch(&bullet);
        }
        self.cpu.t += dt;
        self.field_dirty = true;
        self.steps_since_poll = self.steps_since_poll.saturating_add(1);
        // Tiny probe readback keeps CFL and mic traces current without copying the volume.
        self.refresh_probe()?;
        if self.probe.bad {
            return Err("GPU 3D solver produced a non-physical state".into());
        }
        Ok(())
    }
}

async fn request_best_adapter(instance: &wgpu::Instance) -> Option<wgpu::Adapter> {
    let high = instance
        .request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: wgpu::PowerPreference::HighPerformance,
            compatible_surface: None,
            force_fallback_adapter: false,
        })
        .await;
    if high.is_some() {
        return high;
    }
    instance
        .request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: wgpu::PowerPreference::LowPower,
            compatible_surface: None,
            force_fallback_adapter: false,
        })
        .await
}

fn uniform_entry(binding: u32) -> wgpu::BindGroupLayoutEntry {
    wgpu::BindGroupLayoutEntry {
        binding,
        visibility: wgpu::ShaderStages::COMPUTE,
        ty: wgpu::BindingType::Buffer {
            ty: wgpu::BufferBindingType::Uniform,
            has_dynamic_offset: false,
            min_binding_size: None,
        },
        count: None,
    }
}

fn storage_entry(binding: u32, read_only: bool) -> wgpu::BindGroupLayoutEntry {
    wgpu::BindGroupLayoutEntry {
        binding,
        visibility: wgpu::ShaderStages::COMPUTE,
        ty: wgpu::BindingType::Buffer {
            ty: wgpu::BufferBindingType::Storage { read_only },
            has_dynamic_offset: false,
            min_binding_size: None,
        },
        count: None,
    }
}

fn storage_buf(device: &wgpu::Device, label: &str, size: u64, copy_src: bool) -> wgpu::Buffer {
    let mut usage = wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST;
    if copy_src {
        usage |= wgpu::BufferUsages::COPY_SRC;
    }
    device.create_buffer(&wgpu::BufferDescriptor {
        label: Some(label),
        size: size.max(16),
        usage,
        mapped_at_creation: false,
    })
}

fn clone_solver(src: &Euler3D) -> Euler3D {
    Euler3D {
        field: src.field.clone(),
        gamma: src.gamma,
        drive: src.drive.clone(),
        t: src.t,
        muzzle_z: src.muzzle_z,
        breech_z: src.breech_z,
        mic: src.mic,
        bullet: src.bullet,
        bullet_nose_z: src.bullet_nose_z,
        t_uncork: src.t_uncork,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn backend_probe_always_returns_a_label() {
        let label = backend_label();
        assert!(
            label == "CPU" || label.starts_with("GPU:"),
            "unexpected backend label {label}"
        );
    }

    #[test]
    fn gpu_solver_steps_when_a_device_is_present() {
        let instance = wgpu::Instance::new(&wgpu::InstanceDescriptor {
            backends: wgpu::Backends::PRIMARY,
            ..Default::default()
        });
        let Some(adapter) = pollster::block_on(request_best_adapter(&instance)) else {
            return;
        };
        let info = adapter.get_info();
        let grid = crate::mesh::Grid3 {
            nx: 8,
            ny: 8,
            nz: 12,
            dx: 0.002,
            origin: [-0.008, -0.008, -0.004],
            solid: vec![false; 8 * 8 * 12],
        };
        let drive =
            crate::ammo::BlastDrive::from_preset(crate::ammo::AmmoPreset::Lr22Standard, 16.0);
        let cpu = Euler3D::new(&grid, drive, 0.012, 0.0, [0.0, 0.02, 0.014]);
        let mut gpu = GpuEuler3D::from_cpu_on_adapter(&cpu, adapter, info).expect("GPU solver");
        gpu.step(1.0e-7).expect("GPU step");
        gpu.sync_cpu_field().expect("download");
        assert!(gpu.cpu.field.w.iter().all(|w| w.p.is_finite() && w.rho > 0.0));
    }

    #[test]
    fn gpu_bullet_mask_uses_nose_as_the_tip() {
        let instance = wgpu::Instance::new(&wgpu::InstanceDescriptor {
            backends: wgpu::Backends::PRIMARY,
            ..Default::default()
        });
        let Some(adapter) = pollster::block_on(request_best_adapter(&instance)) else {
            return;
        };
        let info = adapter.get_info();
        let grid = crate::mesh::Grid3 {
            nx: 10,
            ny: 10,
            nz: 36,
            dx: 0.001,
            origin: [-0.005, -0.005, 0.0],
            solid: vec![false; 10 * 10 * 36],
        };
        let drive =
            crate::ammo::BlastDrive::from_preset(crate::ammo::AmmoPreset::Lr22Standard, 16.0);
        let spec = crate::bullet::spec_for(&drive);
        let mut cpu = Euler3D::new(&grid, drive, 0.040, 0.012, [0.0, 0.02, 0.030]);
        cpu.enable_bullet(spec);
        let mut gpu = GpuEuler3D::from_cpu_on_adapter(&cpu, adapter, info).expect("GPU solver");
        gpu.step(2.0e-6).expect("GPU step");
        gpu.sync_cpu_field().expect("download");
        let span = gpu.cpu.bullet_z_span().expect("GPU bullet span");
        let (base, tip) = spec.z_span(gpu.cpu.bullet_nose_z);
        assert!((span.0 - base).abs() < 1e-9);
        assert!((span.1 - tip).abs() < 1e-9);
        let mut z_min = f64::INFINITY;
        let mut z_max = f64::NEG_INFINITY;
        let field = &gpu.cpu.field;
        for k in 0..field.nz {
            let z = field.origin[2] + (k as f64 + 0.5) * field.dx;
            for j in 0..field.ny {
                for i in 0..field.nx {
                    if field.bullet[field.idx(i, j, k)] {
                        z_min = z_min.min(z);
                        z_max = z_max.max(z);
                    }
                }
            }
        }
        assert!(z_min.is_finite() && z_max.is_finite(), "GPU bullet mask empty");
        assert!(z_min + 1e-9 >= span.0 - 0.51 * field.dx);
        assert!(z_max - 1e-9 <= span.1 + 0.51 * field.dx);
        let mut frame = crate::viz::CutawayFrame::from_3d_cut(field, gpu.cpu.gamma, gpu.cpu.t, false);
        frame.set_bullet(gpu.cpu.bullet_pose());
        let drawn = frame.drawn_bullet_z_span().expect("GPU drawn span");
        assert!((drawn.0 as f64 - span.0).abs() < 1e-6);
        assert!((drawn.1 as f64 - span.1).abs() < 1e-6);
    }

    #[test]
    fn required_limits_reject_downlevel_storage_buffers() {
        let down = wgpu::Limits::downlevel_defaults();
        assert!(
            down.max_storage_buffers_per_shader_stage < 8,
            "downlevel defaults only allow {} storage buffers",
            down.max_storage_buffers_per_shader_stage
        );
        assert!(required_compute_limits(&down).is_none());
        let mut capable = wgpu::Limits::default();
        capable.max_storage_buffers_per_shader_stage = 9;
        capable.max_compute_invocations_per_workgroup = 64;
        let requested = required_compute_limits(&capable).expect("capable adapter");
        assert!(requested.max_storage_buffers_per_shader_stage >= 9);
    }

    #[test]
    fn dispatch_2d_covers_more_than_five_million_cells() {
        let n = 5_000_001u32;
        let (gx, gy, gz) = dispatch_grid(n, 65_535);
        assert_eq!(gz, 1);
        assert!(gx <= 65_535 && gy <= 65_535);
        assert!(gx as u64 * gy as u64 * 64 >= n as u64);
        let stride = gx * 64;
        let last = n - 1;
        let lx = last % stride;
        let ly = last / stride;
        assert!(lx < stride);
        assert!(ly < gy);
        let one_d = n.div_ceil(64);
        assert!(
            one_d > 65_535,
            "1D dispatch would exceed the 65535 workgroup limit"
        );
        let huge = 18_000_001u32;
        let (gx, gy, gz) = dispatch_grid(huge, 65_535);
        assert_eq!(gz, 1);
        assert!(gx as u64 * gy as u64 * 64 >= huge as u64);
    }

    #[test]
    fn gpu_limits_clamp_small_adapters_and_keep_max_on_large_ones() {
        let laptop = max_cells_for_gpu_limits(128 * 1024 * 1024, 256 * 1024 * 1024);
        assert!(
            laptop < 4_000_000,
            "128 MB binding must clamp below Ultra/Max, got {laptop}"
        );
        assert!(laptop >= 80_000);
        let workstation = max_cells_for_gpu_limits(2_147_483_647, 2_147_483_647);
        assert!(
            workstation > 18_000_000,
            "a discrete GPU should keep the Max grid, got {workstation}"
        );
        let field_bytes = (laptop as u64) * GPU_FIELD_BYTES_PER_CELL;
        assert!(field_bytes < 128 * 1024 * 1024);
        let total = (laptop as u64) * GPU_TOTAL_BYTES_PER_CELL;
        assert!(total > field_bytes);
    }

    #[test]
    fn tdr_chunks_keep_large_grids_in_short_submits() {
        assert_eq!(tdr_chunk_cells(500_000), 500_000);
        assert_eq!(tdr_chunk_cells(10_000_000), 1_048_576);
        assert_eq!(tdr_chunk_cells(18_000_000), 1_048_576);
        let n = 18_000_000usize;
        let chunk = tdr_chunk_cells(n) as usize;
        let launches = n.div_ceil(chunk);
        assert!(launches >= 17);
        let mut covered = 0usize;
        let mut base = 0usize;
        while base < n {
            let count = (n - base).min(chunk);
            covered += count;
            base += count;
        }
        assert_eq!(covered, n);
    }
}
