# CanSim

Portable suppressor muzzle-blast CFD. Drop in an STL, pick ammo and barrel length, hit **Run**.

CanSim is a single native desktop executable. There is no Docker, no OpenFOAM, no Python runtime, and no installer. On Windows 10/11, double-click `CanSim.exe`.

The solver is a gas-only compressible Euler blast model (no moving bullet): a time-varying breech blowdown pulse enters a short stub barrel and expands through a voxelized suppressor into an exterior air domain with a virtual microphone.

## What it does

- Reads binary and ASCII STL files
- Auto-detects the can axis, centres the bore, and finds breech (threads / wider opening) vs muzzle
- **Flip Breech ↔ Muzzle** and **Rotate Axis (X/Y/Z)** overrides
- Instant 2D axial cutaway preview before Run
- Immersed-boundary voxel rasterizer that tolerates slightly messy STLs
- **2D axisymmetric** mode (default) with cylindrical geometric terms, MUSCL-HLLC, and RK2
- Grid: Fast ~0.50 mm, Standard ~0.35 mm, High ~0.25 mm
- Open-clip cutaway so baffle chambers and lattice ports stay connected to the bore
- **Full 3D** mode for clips, helixes, and lattices
- Ammo presets: `.22 LR` Quiet / SV / HV, `9mm` 147 / 115, `.300 BLK` subsonic, `5.56 NATO`, Custom
- Barrel length slider (3–20 in) scales uncorking pressure, jet speed, and blowdown time
- Live cutaway playback with OpenFOAM Pro composite, Turbo velocity/Mach, Inferno log-overpressure, Magma temperature, Coolwarm Δp, and numerical Schlieren
- CAD overlays: gunmetal walls, scale bar, timestamp, colorbar, virtual-mic marker, and a synced mic waveform
- Virtual-mic waveform, positive peak overpressure (Pa and dB SPL), max |Δp| swing, A-weighted SEL estimate, exit-jet speed, breech backpressure impulse
- Compare mode: Slot A vs Slot B with Δ dB
- **Reset** clears the loaded cans and returns to idle without restarting
- **Save Sim** / **Open Sim** store a finished single or Compare run as a `.cansim` file and reopen it with the same frames, metrics, and crisp walls
- Export MP4 (H.264), PNG sequence, and CSV waveform

## Windows

Copy `CanSim.exe` anywhere and double-click it. No extra DLLs and no ffmpeg install. Animation export writes a portable H.264 `.mp4`.

Headless:

```text
CanSim.exe --headless --stl mycan.stl --ammo 22lr-sv --barrel 16 --mode 2d --quality fast --mic-dist 35 --mic-angle 90 --out out
CanSim.exe --e2e --out out
```

## Linux build (native)

```bash
cargo build --release
./target/release/CanSim
cargo test --release
./target/release/CanSim --self-test
./target/release/CanSim --e2e --out /tmp/cansim_e2e
```

## Windows cross-compile from Linux

```bash
rustup target add x86_64-pc-windows-gnu
sudo apt-get install -y mingw-w64
cargo build --release --target x86_64-pc-windows-gnu
# binary: target/x86_64-pc-windows-gnu/release/CanSim.exe
```

`.cargo/config.toml` statically links the MinGW C runtime so the `.exe` does not depend on `libgcc_s_seh-1.dll`, `libwinpthread-1.dll`, or `libstdc++-6.dll`.

## Test STLs

`testdata/` contains two `.22 LR` Form 1 cans used for end-to-end checks:

- `V21_Slim_CF_30mm_180mm_9baffle_PRINT_threads_up.stl`
- `V22_Scorpius_CF_30mm_180mm_PRINT_threads_up.stl`

Both files are stored threads-up (`Z = 180` breech, `Z = 0` muzzle). CanSim flips them so flow runs breech → muzzle.

## Physics notes

This is an engineering blast model for ranking cans, not a certified metrology tool. Peak pressures are interior-ballistics muzzle / uncorking states scaled by barrel length. The virtual microphone sits beside the muzzle (default 35 mm at 90°). Reported peak SPL uses positive overpressure; max |Δp| swing is listed separately. Quietness vs backpressure is the tradeoff to watch: a lower mic peak with a higher breech impulse is the usual suppressor compromise.
