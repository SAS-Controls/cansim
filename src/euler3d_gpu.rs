//! Portable 3D Euler backend: wgpu compute when a compatible GPU is present,
//! otherwise the multi-core CPU solver.

use crate::ammo::BlastDrive;
use crate::bullet::BulletSpec;
use crate::euler3d::{Euler3D, Field3D};
use crate::gas::{Prim, P_AMB, R_AIR, RHO_AMB};
use crate::mesh::Grid3;
use bytemuck::{Pod, Zeroable};
use std::sync::OnceLock;

static BACKEND: OnceLock<BackendInfo> = OnceLock::new();

#[derive(Clone, Debug)]
struct BackendInfo {
    gpu: bool,
    label: String,
}

fn probe_backend() -> BackendInfo {
    match GpuEuler3D::probe() {
        Ok(label) => BackendInfo {
            gpu: true,
            label: format!("GPU: {label}"),
        },
        Err(_) => BackendInfo {
            gpu: false,
            label: "CPU".into(),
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
            match GpuEuler3D::from_cpu(&cpu) {
                Ok(gpu) => return Solver3D::Gpu(gpu),
                Err(_) => {}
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

    pub fn cfl_dt(&self) -> f64 {
        match self {
            Solver3D::Cpu(s) => s.cfl_dt(),
            Solver3D::Gpu(s) => s.cpu.cfl_dt(),
        }
    }

    pub fn step(&mut self, dt: f64) -> Result<(), String> {
        match self {
            Solver3D::Cpu(s) => s.step(dt),
            Solver3D::Gpu(s) => match s.step(dt) {
                Ok(()) => Ok(()),
                Err(_) => {
                    // Mid-run GPU failure: finish on the CPU from the last good field.
                    s.cpu.step(dt)
                }
            },
        }
    }

    pub fn mic_pressure(&self) -> f64 {
        match self {
            Solver3D::Cpu(s) => s.mic_pressure(),
            Solver3D::Gpu(s) => s.cpu.mic_pressure(),
        }
    }

    pub fn breech_pressure(&self) -> f64 {
        match self {
            Solver3D::Cpu(s) => s.breech_pressure(),
            Solver3D::Gpu(s) => s.cpu.breech_pressure(),
        }
    }

    pub fn muzzle_speed(&self) -> f64 {
        match self {
            Solver3D::Cpu(s) => s.muzzle_speed(),
            Solver3D::Gpu(s) => s.cpu.muzzle_speed(),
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
    pad0: u32,
    pad1: u32,
    pad2: u32,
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
    n: usize,
}

impl GpuEuler3D {
    fn probe() -> Result<String, String> {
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
        if limits.max_compute_invocations_per_workgroup < 64 {
            return Err("compute workgroup too small".into());
        }
        Ok(info.name)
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
        let n = cpu.field.w.len();
        let bytes = (n * 8 * 4) as u64;
        let limits = adapter.limits();
        if bytes > limits.max_storage_buffer_binding_size as u64
            || bytes > limits.max_buffer_size
        {
            return Err("3D field exceeds GPU buffer limits".into());
        }
        let mut desc = wgpu::DeviceDescriptor {
            label: Some("cansim-euler3d"),
            required_features: wgpu::Features::empty(),
            required_limits: wgpu::Limits::downlevel_defaults().using_resolution(adapter.limits()),
            memory_hints: wgpu::MemoryHints::Performance,
        };
        desc.required_limits.max_storage_buffer_binding_size =
            limits.max_storage_buffer_binding_size;
        desc.required_limits.max_buffer_size = limits.max_buffer_size;
        let (device, queue) = pollster::block_on(adapter.request_device(&desc, None))
            .map_err(|e| format!("wgpu device: {e}"))?;

        let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("euler3d"),
            source: wgpu::ShaderSource::Wgsl(include_str!("shaders/euler3d.wgsl").into()),
        });

        let bind_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("euler3d-layout"),
            entries: &[
                uniform_entry(0),
                storage_entry(1, false),
                storage_entry(2, true),
                storage_entry(3, true),
                storage_entry(4, true),
                storage_entry(5, false),
                storage_entry(6, false),
                storage_entry(7, false),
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
            ],
        });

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
            n,
        };
        gpu.upload_field()?;
        Ok(gpu)
    }

    fn upload_field(&mut self) -> Result<(), String> {
        let n = self.n;
        let mut prim = vec![0.0f32; n * 8];
        let mut solid = vec![0u32; n];
        let mut bullet = vec![0u32; n];
        let mut active = vec![1u32; n];
        for i in 0..n {
            let w = self.cpu.field.w[i];
            prim[i * 8] = w.rho as f32;
            prim[i * 8 + 1] = w.u as f32;
            prim[i * 8 + 2] = w.v as f32;
            prim[i * 8 + 3] = w.w as f32;
            prim[i * 8 + 4] = w.p as f32;
            solid[i] = self.cpu.field.solid[i] as u32;
            bullet[i] = self.cpu.field.bullet[i] as u32;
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
        Ok(())
    }

    fn write_params(&self, dt: f64) {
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
            pad0: 0,
            pad1: 0,
            pad2: 0,
        };
        self.queue
            .write_buffer(&self.params_buf, 0, bytemuck::bytes_of(&params));
    }

    fn dispatch(&self, pipe: &wgpu::ComputePipeline) {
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
            let groups = (self.n as u32).div_ceil(64);
            pass.dispatch_workgroups(groups, 1, 1);
        }
        self.queue.submit(Some(encoder.finish()));
    }

    fn step(&mut self, dt: f64) -> Result<(), String> {
        if let Some(spec) = self.cpu.bullet {
            self.cpu.bullet_nose_z = spec.nose_after(self.cpu.bullet_nose_z, dt);
            self.cpu.sync_bullet_public();
            self.upload_field()?;
        }
        self.write_params(dt);
        self.dispatch(&self.pipe_store);
        self.dispatch(&self.pipe_residual);
        self.dispatch(&self.pipe_save);
        self.dispatch(&self.pipe_euler);
        // Second RK stage. Inlet drive uses t+dt.
        self.cpu.t += dt;
        self.write_params(dt);
        self.dispatch(&self.pipe_residual);
        self.cpu.t -= dt;
        self.dispatch(&self.pipe_heun);
        self.write_params(dt);
        self.dispatch(&self.pipe_post);
        self.device.poll(wgpu::Maintain::Wait);
        self.download_field()?;
        if self.cpu.bullet.is_some() {
            self.cpu.sync_bullet_public();
            self.upload_field()?;
        }
        self.cpu.t += dt;
        if self.cpu.field.any_bad() {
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
}
