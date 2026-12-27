//! CanSim — compressible muzzle-blast CFD for suppressor STLs, with an optional moving bullet.

pub mod ammo;
pub mod axi;
pub mod bullet;
pub mod cli;
pub mod compare;
pub mod euler3d;
pub mod export;
pub mod gas;
pub mod idle;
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
pub use mesh::{LoadedCan, OrientOptions, SliceMode};
pub use sim::{run_simulation, CompareResult, Quality, SimConfig, SimMode, SimResult};
