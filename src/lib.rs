//! CanSim — compressible muzzle-blast CFD for suppressor STLs, with an optional moving bullet.

/// Package version from `Cargo.toml`, used by the window title and docs.
pub const APP_VERSION: &str = env!("CARGO_PKG_VERSION");

/// Window and header title, for example `CanSim v0.2.40`.
pub fn app_title() -> String {
    format!("CanSim v{APP_VERSION}")
}

pub mod afterburn;
pub mod ammo;
pub mod axi;
pub mod baseline;
pub mod bullet;
pub mod cli;
pub mod compare;
pub mod euler3d;
pub mod euler3d_gpu;
pub mod export;
pub mod farfield;
pub mod gas;
pub mod idle;
pub mod jet;
pub mod layout;
pub mod mesh;
pub mod metrics;
pub mod mp4;
pub mod playback;
pub mod session;
pub mod sim;
pub mod solver;
pub mod stl;
pub mod viz;
pub mod walls;

pub use ammo::{AmmoPreset, BlastDrive};
pub use baseline::{BareBaseline, BareDelta};
pub use farfield::FarFieldReport;
pub use mesh::{LoadedCan, OrientOptions, SliceMode};
pub use sim::{run_simulation, CompareResult, Quality, SimConfig, SimMode, SimResult};
