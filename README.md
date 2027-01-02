# CanSim

<p>
  <img src="docs/screenshots/cansim_icon_preview.png" alt="CanSim icon: a suppressor cutaway with a muzzle blast ring" width="96">
</p>

**CanSim** is a fast, portable Windows desktop simulator for suppressor muzzle blast. Drop in an STL, pick a caliber and barrel length, and compare can designs from the cutaway, the virtual-mic waveform, and the acoustic numbers.

See the [User Guide](docs/USER_GUIDE.md) for setup instructions and a detailed explanation of every setting, including 2D and 3D modes, quality levels, and Slice angle.

It ships as one file, `CanSim.exe`. There is no Docker, no OpenFOAM install, no Python runtime, no `ffmpeg`, and no extra DLL folder. On Windows 10/11, copy the executable anywhere and double-click it.

The solver is a compressible Euler blast model with a moving bullet, on by default. A rigid caliber-sized bullet travels down the bore, plugs each baffle hole as it passes, and pushes a precursor wave ahead of the nose. High-pressure gas trails the bullet once its base clears the barrel stub. Uncheck **Simulate bullet** for a gas-only run that matches older CanSim versions.

![v0.2.25 cutaway preview with 2D Axi Fast and Bare-muzzle baseline checked](docs/screenshots/cansim_v0225_preview.png)

*v0.2.25 cutaway preview. Mode is **2D Axi**, Quality is **Fast**, and **Bare-muzzle baseline** is checked under Virtual Mic. Thread reads the seated depth.*

## Key features

- **Full 3D** voxel solver for clips, ports, and lattices, with a wgpu GPU path and automatic CPU fallback
- **2D axisymmetric** solver for fast screening of baffle count, cone angle, spacing, and blast-chamber volume
- **Simulate bullet**, on by default, with a copper bullet silhouette in the cutaway, 3-Panel, Compare, and exports. Gas-only remains available for older-run comparison
- **Thread depth** seats a cylindrical barrel inside the rear thread socket, so the blast chamber and bullet start at the barrel muzzle instead of the rear face. Auto-detect stops at the thread shoulder. 0 mm is flush with the breech face, and the cutaway always matches the live Thread value after a drag, typed millimetres, preset, or click on the can
- Cutaway modes: **Open clips**, **Slice 0°**, **Slice 90°**, and **Azimuthal average**
- **Slice angle** rotates the can from 0° to 359° so the cutaway can pass through ports, clips, or bypass holes. After a 3D run, the same control re-cuts the stored volume during playback
- Cutaway Preview, **Open clips**, **Slice 0°**, and **Slice 90°** draw one flat cut through the true axis center, so threads, baffle throats, and the muzzle bore stay sharp on off-origin STLs
- Single-can cutaway fills a widescreen window without stretching millimetres. The mic waveform spans the full viewport under the image
- Smooth masked bilinear rendering with a razor-sharp STL wall overlay, so baffle cones and threads stay crisp on top of the coarse solver grid
- **Compare A vs B** with both cans on the same ammo, barrel, mic distance, and mic angle. Stacked and Side by side Fit both cutaways in the viewport
- **Bare-muzzle baseline** with the same load, barrel, mode, quality, and bullet setting. Results report how many dB and dB(A) quieter the can is. The bare solve is cached per load, barrel, quality, and mode
- **Far-field meters** at 1 m beside the muzzle and at the SAAMI Z299.6 shooter's ear, carried out from a Kirchhoff surface because the CFD mesh cannot reach 1 m. The ear station uses can length minus barrel insertion, so it stays on the rifle when the barrel seats in the threads
- **A-weighted peak** dB(A) at the near mic, at 1 m, and at the ear, beside the existing dB SPL and A-weighted SEL
- **Zoom** with Fit, `-`, `+`, a percent readout, and Ctrl+mouse wheel. Past Fit, the viewport scrolls and drags so baffles stay inspectable
- **Saved comparison**: keep a finished can as a baseline, simulate a new STL against it, or open two `.cansim` files and play them side by side on one shared timestamp
- **3-Panel** view that stacks three field modes at once. The slots start as Pressure, Velocity, and Schlieren, and each slot can be switched to any field mode
- **Reset** stops a run and clears both cans so a new STL can be loaded without restarting
- **Save Sim** / **Open Sim** store a finished single or Compare run as a `.cansim` file
- **Keep Baseline**, **Open 2nd Sim**, and **Open Two Sims** reuse a saved run so the same can does not have to be solved again
- Self-contained **H.264 MP4** export, plus PNG frames and CSV waveforms
- Built-in **? Help** guide and hover tooltips on the controls
- Numbered left sidebar with a pinned **Run** / **Stop** dock, so the solve controls stay visible at 1280×800

## Screenshots

![Compare preview of two threaded cans at Slice 45°](docs/screenshots/cansim_v0220_compare_preview.png)

*Compare preview. Can A and Can B share the same ammo, barrel, and Slice angle. Auto Thread shows each can's detected insertion depth.*

![Slice angle panel at 45 degrees](docs/screenshots/cansim_v0220_slice_angle.png)

*Slice angle sits in its own Solver panel. The 45° shortcut rotates the cutaway, and the caption reports the active angle.*

![Finished 2D Axi Fast run with far-field and bare-muzzle metrics](docs/screenshots/cansim_v0225_metrics.png)

*Finished 2D Axi Fast run. The acoustics strip shows the near-mic peak, A-weighted peak, 1 m and shooter's-ear levels, and how many dB quieter the can is than the bare muzzle.*

![Virtual Mic card with the bare-muzzle baseline checkbox](docs/screenshots/cansim_v0225_virtualmic.png)

*Virtual Mic keeps the near probe at 35 mm and 90°. **Bare-muzzle baseline** attaches a cached bare run for the same load, barrel, mode, and quality.*

![3-Panel view stacking Pressure, Velocity, and Schlieren](docs/screenshots/cansim_v0220_threepanel.png)

***3-Panel** stacks three field modes for the same frame. Panel 1 / 2 / 3 menus can put any field mode in any slot.*

![Built-in Help and Settings Guide](docs/screenshots/help_guide.png)

*The **? Help** guide explains solver modes, the near mic, the 1 m and ear meters, bare-muzzle comparison, views, and metrics. Esc closes it.*

## Quick Start (Windows)

1. Download `CanSim.exe` from [Releases](https://github.com/SAS-Controls/cansim/releases). It is a single portable executable and needs only Windows system DLLs.
2. Double-click `CanSim.exe`.
3. Click **Browse A** and load a suppressor `.stl`. To screen two designs, also click **Browse B** or turn on **Compare A vs B**.
4. Check the cutaway preview. The breech should be on the left and the muzzle on the right. Use **Flip Breech / Muzzle** or **Axis** if the STL is reversed or lying on the wrong axis.
5. Pick the caliber, barrel length, solver mode, quality, and slice mode. Check **Thread** so the barrel muzzle sits at the end of the mount, not in the blast-chamber taper.
6. Leave the virtual mic at the same distance and angle for every can you want to compare.
7. Click **Run**. When the status pill says **DONE**, play the frames, switch views, and export.

**Reset** clears the session. **Save Sim** writes the finished run. **Open Sim** brings that run back without solving again.

## Controls and settings

| Control | What it does |
| --- | --- |
| **Browse A** / **Browse B** | Load the primary STL, or a second STL for Compare. |
| **Compare A vs B** | Show both cans together. Use the same ammo, barrel, and mic settings so the delta is meaningful. |
| **Reset** | Stop any run and clear loaded STLs, previews, frames, waveforms, metrics, and Compare deltas. Status returns to **IDLE**. |
| **Save Sim** | Write the finished single or Compare run to a `.cansim` file. |
| **Open Sim** | Reopen a `.cansim` file in the viewer. Frames, charts, playback, and export work without the solver. |
| **Keep Baseline** | Hold the current Can A result. The next **Run** solves only Can B and matches the saved frames to the live timestamp. |
| **Open 2nd Sim** | Load a second `.cansim` into Can B and compare it with the current baseline. |
| **Open Two Sims** | Open two saved simulations and compare them without solving again. |
| **Close Compare** | Leave comparison mode and return to the single-can view. Can A stays loaded. |
| **Stacked / Side by side** | Choose the Compare layout. Stacked splits the viewport so Can A and Can B both stay fully visible. Side by side places the cutaways in two columns that fit the pane. |
| **Fit / − / + / zoom %** | Fit shows the whole cutaway, or both Compare cans. `−` and `+` zoom, the readout is relative to Fit, and Ctrl+mouse wheel zooms while the pointer is over the viewport. Past Fit, scroll or drag to pan. |
| **Flip Breech / Muzzle** | Swap the ends if the cutaway shows the muzzle on the left. |
| **Axis** | Auto uses the longest STL axis. X, Y, or Z forces the bore axis. |
| **Load / Caliber** | Presets: `.22 LR` Quiet / Standard / High Velocity, `9mm` 147 gr subsonic, `9mm` 115 gr supersonic, `.300 BLK` subsonic, `5.56 NATO`, and Custom. Custom exposes peak pressure, gas temperature, blowdown time, and bore diameter. |
| **Barrel** | 3–20 in. A shorter barrel raises uncorking pressure and sharpens the blast. A longer barrel lowers uncorking pressure. |
| **Mode: 2D Axi** | Fast high-resolution axisymmetric slice. |
| **Mode: 3D** | Default full voxel solver for asymmetric clips, ports, and lattices. Exterior air along the tube is skipped; the muzzle blast zone stays wide enough for the virtual mic. |
| **Quality: Fast / Standard / High / Ultra / Max** | 2D cell size about 0.50 mm, 0.35 mm, 0.25 mm, 0.22 mm, and 0.20 mm. 3D GPU High, Ultra, and Max can reach about 0.50 mm, 0.40 mm, and 0.32 mm. A smaller GPU clamps the 3D grid coarser so the run still starts. Crisp CAD walls render at every quality. |
| **View slice: Open clips** | Keeps clips, ports, and lattice passages open in the 2D cutaway. |
| **Slice 0°** / **Slice 90°** | Literal flat X-Z or Y-Z cut through the suppressor. |
| **Slice angle** | Continuous 0°–359° rotation of the cutaway around the bore. Presets: 0°, 30°, 45°, 60°, 90°. The canvas title shows the current angle, for example `SLICE 30°`. After a 3D run, drag it during playback to re-cut the stored volume. 2D Axi needs a new Run for a new flow cut. |
| **Azimuthal avg** | 360° circumferential average of the solid wall. |
| **Distance** | Range from the muzzle exit to the virtual mic. Default 35 mm. Keep it identical between cans. |
| **Angle** | 0° is straight downrange in the jet. 90° is beside the muzzle and is the default. |
| **Bare-muzzle baseline** | On by default. Runs or reuses a bare muzzle with the same load, barrel, mode, quality, and bullet setting, then shows dB quieter than bare. |
| **Run / Stop** | Pinned at the bottom of the left sidebar with the progress bar and elapsed / ETA, so they stay visible when the settings scroll. |
| **Play / Pause, step, Loop, Speed, Timeline** | Review the saved frames after a run. Speed runs from 0.02× to 4.00× on a log slider, and Export MP4 follows that speed. |
| **View menu** | OpenFOAM Pro, Velocity, Mach, Pressure, Temperature, Schlieren, Overpressure, and 3-Panel. |
| **3-Panel slots** | When 3-Panel is selected, Panel 1 / 2 / 3 menus choose the field in each stacked slot. Defaults are Pressure, Velocity, and Schlieren. Live view, playback, PNG, and MP4 follow the chosen slots. |
| **MP4 / PNG / CSV** | Export the animation, the current frame, or the mic waveform. MP4 is self-contained H.264. |
| **? Help** | Opens the built-in guide. Esc closes it. |

## Reading the acoustic metrics

| Metric | Meaning |
| --- | --- |
| **Peak +OP** | Highest pressure above ambient at the near mic, in pascals and dB SPL. This is the primary near-field blast peak. |
| **Max swing \|dp\|** | Largest absolute change from ambient, including the negative phase. |
| **A-weighted SEL** | A-weighted sound exposure from the IEC 61672 filtered waveform. |
| **A-weighted peak** | Instantaneous peak of the A-weighted waveform, in dB(A). This is not Fast or Impulse time-weighted RMS. |
| **1 m 90°** | MIL-STD-1474E / SAAMI Z299.6 muzzle meter: 1 m from the blast exit, beside the bore, at bore height. Propagated from the near-field surface. |
| **Shooter's ear** | SAAMI Z299.6 long-gun ear: 152 mm off the bore and 305 mm behind the breech, at bore height. The station follows the configured barrel length. |
| **Quieter than bare** | Bare-muzzle level minus can level. A positive number means the can is quieter. Reported in dB SPL and dB(A) at the near mic, at 1 m, and at the ear. |
| **Exit jet peak** | Peak gas speed leaving the muzzle, in m/s. |
| **Breech impulse** | Pressure-time load at the breech, in Pa·s, with peak breech pressure beside it. A quieter mic peak with a higher breech impulse is the usual suppressor tradeoff. |
| **Compare delta (B − A)** | Can B minus Can A for peak SPL, A-SEL, breech impulse, and exit jet. Negative dB means Can B is quieter at the mic. |

Absolute dB depends on the STL, the ammo and barrel assumptions, the mic placement, and the grid resolution. Relative ranking is the useful result: cans run with the same settings can be ordered against each other, and that ordering follows the same trends as a 3D OpenFOAM blast comparison. Treat the absolute numbers as engineering estimates for ranking designs.

## Saved sessions (`.cansim`)

**Save Sim** writes the completed run, single or Compare, to a compressed `.cansim` file. The file stores:

- Solver settings: ammo, barrel length, mode, quality, slice, slice angle, mic distance and angle, and whether the bullet was simulated
- Per-frame bullet nose position when the bullet was on
- STL name, bounds, and metadata
- The crisp cutaway wall mask, so the reopened view keeps sharp walls even if the original STL was moved or deleted
- Recorded frames for pressure, velocity, and Schlieren
- Mic and breech waveforms, plus the acoustic summary and Compare deltas

**Open Sim** loads that file straight into the **DONE** viewer. You can switch Pressure, Velocity, Schlieren, and 3-Panel, pick the field in each 3-Panel slot, scrub or play the animation, and export MP4, PNG, or CSV without running the solver again. A damaged or incompatible `.cansim` file shows an error in the status line. Files saved by v0.2.10 and v0.2.11 still open; those runs load as gas-only, with no bullet.

To reuse a saved can as a baseline, open it, click **Keep Baseline**, load a new STL with **Browse B**, and click **Run**. CanSim solves only the new design and shows the saved frames at the live timestamp. After the new run finishes, Play, step, Loop, Speed, and the timeline keep both cans on the same physical time `t`. **Open 2nd Sim** or **Open Two Sims** does the same comparison with two saved files. Both panels share the current colormap. Each caption shows the can name, cartridge, mode, quality, and timestamp. A **Settings differ** badge appears when cartridge, barrel, 2D/3D mode, Fast/Standard/High, bullet, or mic placement do not match. The metrics strip lists both cans and the **B − A** deltas, including peak dB and breech pressure. **Close Compare** returns to the single-can view.

## Building from source

Native release build:

```bash
cargo test
cargo build --release
./target/release/CanSim --self-test
```

Windows cross-compile from Linux:

```bash
rustup target add x86_64-pc-windows-gnu
sudo apt-get install -y mingw-w64 nasm
cargo build --release --target x86_64-pc-windows-gnu
# binary: target/x86_64-pc-windows-gnu/release/CanSim.exe
```

`.cargo/config.toml` statically links the MinGW C and C++ runtimes so the `.exe` does not depend on `libgcc_s_seh-1.dll`, `libwinpthread-1.dll`, or `libstdc++-6.dll`.

Headless CLI:

```text
CanSim --self-test
CanSim --headless --stl mycan.stl --ammo 22lr-sv --barrel 16 --mode 2d --quality fast --mic-dist 35 --mic-angle 90 --out out
CanSim --headless --stl mycan.stl --ammo 9mm-sub --barrel 16 --bare --out out
CanSim --headless --stl mycan.stl --no-bullet --no-bare --out out
CanSim --headless --stl mycan.stl --mode 2d --afterburn both --out out
CanSim --headless --stl mycan.stl --ammo 22lr-sv --barrel 16 --mode 2d --quality fast --recording-mic --out out
CanSim --headless --stl mycan.stl --receiver 1.83@0 --receiver 1.0@90 --out out
CanSim --help
```

`--mic-dist` is the mic distance in millimetres, from 10 to 400. A value outside that range is rejected. `--mic-angle` is the mic angle in degrees. `--receiver 1.83@0` adds a far-field station, distance in metres and angle from the bore. Repeat the flag for more stations. `--recording-mic` adds the 1.83 m, 0° phone-recording station. `--no-bullet` turns off the moving bullet for a gas-only solve. `--bare` is the default and attaches the cached bare-muzzle baseline. `--no-bare` skips that baseline. `--self-test` checks the shock tube, axisymmetric conservation, MP4 writer, playback speed timing, cutaway polarity, the six-hole slice check, the open-seam rotated slice, `.cansim` round-trip, and configurable 3-Panel slot modes without opening the window.

Drag the right edge of the settings panel to change its width. The width is remembered the next time CanSim opens.

![Bore-axis controls and detected offset](docs/images/bore_offset.png)

*Geometry bore controls. Auto shows the detected offset from the outer center.*

![Far-field receiver editor](docs/images/receiver_editor.png)

*Virtual Mic keeps the near probe. The recording mic and custom receivers are off until you add them. 0° is straight downrange.*

## Test STLs

`testdata/` contains two `.22 LR` cans used for geometry checks:

- `V21_Slim_CF_30mm_180mm_9baffle_PRINT_threads_up.stl`
- `V22_Scorpius_CF_30mm_180mm_PRINT_threads_up.stl`

Both files are stored threads-up (`Z = 180` breech, `Z = 0` muzzle). CanSim flips them so flow runs breech to muzzle.

## Changelog

- **v0.2.40** — Far-field receivers can be placed by distance, angle from the bore, and height. The default stations stay 1 m at 90° and the shooter's ear. A recording-mic preset sits 1.83 m straight downrange, and custom stations can be added in the window or with `--receiver`. Each extra station reports peak SPL, peak dB(A), A-weighted SEL over −2 to +40 ms around arrival, and a waveform CSV. Near 0° the bullet passage is reported separately, and it is left out of the gas-blast level when the two peaks are separated. `--mic-dist` outside 10–400 mm is rejected instead of clamped.
- **v0.2.39** — Auto bore-axis centering for offset cans, with Outer center and manual X/Y overrides. Afterburn heat uses temperature-dependent mixture cv, follow-up keeps the can interior oxygen-depleted, and baffle drag stays off when a free jet has no solid walls. The status line reports the time actually solved, plus the frame count and frame time span. Pause holds a running solve, Continue resumes it, and a run that ends early says so instead of printing the planned end time.
- **v0.2.38** — Optional **Afterburn**, off by default. The 2D axisymmetric solver can burn muzzle-gas CO and H2 with the oxygen in the can. First shot, Follow-up, and Both report first-round pop. `--afterburn first|follow|both` does the same from the command line. With Afterburn off, the v0.2.37 blast result is unchanged.
- **v0.2.37** — The shooter's-ear station subtracts barrel insertion from the can length. A seated barrel already occupies the rear threads, so the blast exit sits `can length − insertion` ahead of the bare muzzle and the ear stays on the rifle. Near-mic and 1 m levels stay the same, and the cutaway and v0.2.25 controls stay the same.
- **v0.2.25** — Results now include a bare-muzzle baseline, far-field levels at 1 m and the shooter's ear, and A-weighted peak dB(A). The near-mic probe stays at the chosen distance and angle. A closed Kirchhoff surface around the muzzle carries the blast out to those meter positions, and the run lengthens automatically so the surface pulse can finish. **Bare-muzzle baseline** is on by default in the GUI and CLI, cached per load, barrel, quality, and mode. Compare, the acoustics panel, `.cansim` files, and CSV export show dB and dB(A) quieter than bare. A short run that misses the far-field peak prints a warning.
- **v0.2.24** — Fine STL cuts keep short wall chords, so rotated slices no longer drop a crossing and paint vertical streaks through the chamber or outside the tube. Multi-body STLs fill each closed shell and union the solids, so overlapping baffle or clip bodies no longer cancel into criss-cross walls. The white cutaway outline follows that gray solid boundary, and the seated barrel still shows the STL thread teeth. Compare Stacked Fit splits the viewport evenly so both cans stay on screen at 1920×1080 and on shorter laptop windows. Side by side fits both columns. The view bar adds Fit, zoom out, a percent readout, zoom in, and Ctrl+mouse wheel, and a zoomed viewport scrolls and pans. The Acoustics and Backpressure strip keeps waveforms, metrics, deltas, and the Settings differ badge reachable, and it scrolls when the window is too short.
- **v0.2.23** — After a 3D run, rotating Slice angle keeps the copper bullet on the solver's solid body. Re-slice snapshots now store the bullet nose from the same instant as the fluid, so the overlay no longer sits one step ahead of a trailing blue ghost.
- **v0.2.22** — 3D GPU High, Ultra, and Max now target about 0.50 mm / 4.0M cells, 0.40 mm / 10.0M cells, and 0.32 mm / 18.0M cells. Fast and Standard stay on the quicker grids. CanSim reads the GPU storage-buffer limits and coarsens `dx` when a laptop or integrated adapter cannot hold the chosen grid. Large 3D submits are split and polled so a Windows DX12 run stays under the TDR timeout. Playback upsamples the 3D fluid slice and draws the crisp STL wall at the current Slice angle, including live re-slice after a run.
- **v0.2.21** — Typing a Thread depth and pressing Enter, or dragging the Thread slider, now seats the barrel at that exact millimetre value. The cutaway no longer keeps a stale insertion from an earlier preview job, so the same 20.0 mm always draws the same barrel position whether it was reached by sliding up, sliding down, typing, or a preset.
- **v0.2.20** — The Windows GPU solver requests enough storage-buffer limits for the 3D shader, dispatches large grids in two dimensions, keeps the field on the GPU between steps, and falls back to the CPU if the device reports an error. The left sidebar is wide enough for **5/8×24**, **Ultra**, and **Run**. Auto Thread shows the detected insertion depth, and Thread and Slice angle update the cutaway immediately. The app icon baffle cones point toward the breech. Saved simulations can be reused as a baseline. Keep a finished can, simulate a new STL against it, or open two `.cansim` files and compare them on one shared timestamp, with metric deltas and a settings-mismatch badge. Startup mode is 3D. The 3D grid drops unused exterior air along the suppressor body and keeps a wide muzzle-blast zone for the virtual mic. A wgpu compute solver runs on DirectX 12 or Vulkan when a compatible GPU is present and falls back to the CPU otherwise. The header shows `GPU: <adapter>` or `CPU`. 3D High/Ultra can reach sub-millimetre cells on GPU, and 3D cutaways use fluid-only interpolation with a soft fade into the dark background outside the tube.
- **v0.2.19** — The window title shows `CanSim v0.2.19`. Slice angle sits in its own Solver panel with a short note that it rotates the can to show different view angles. After a 3D run, that control re-cuts the stored volume during playback. Setting hover tooltips are larger, higher-contrast, and easier to read. The seated barrel is a true cylinder at the thread opening. It no longer widens into the blast chamber, auto-detect stops at the thread shoulder instead of a downstream taper, and the cutaway preview shows the barrel in a distinct color with a gold muzzle mark. Insertion depth updates live from the slider, a typed millimetre value, 1/2×28 and 5/8×24 presets, or a click on the preview.
- **v0.2.18** — Playback Speed goes down to 0.02× on a logarithmic slider. Slow-motion values can be typed directly, live playback advances on the matching frame interval, and Export MP4 repeats frames so the clip stays a valid slow-motion movie.
- **v0.2.17** — Rotated slices keep the outer shell, baffles, and white outline. The cutaway fills from every plane-triangle segment, including slightly open or T-junction meshes, instead of dropping any chain that fails to close.
- **v0.2.16** — Slice angle rotates the cutaway from 0° to 359°. The preview updates while you drag, 2D Axi solves the STL cross-section at that angle, and a finished 3D run can re-slice without solving again. Older `.cansim` files reopen at 0°, or at 90° when they were saved as Slice 90°.
- **v0.2.15** — The stub barrel seats inside the rear threads. Thread depth is measured from the STL, shown in Ballistics, and saved in `.cansim` files. Older sessions reopen with a flush rear face.
- **v0.2.14** — Single-can view fills the widescreen pane. The cutaway keeps a 1:1 millimetre scale, unused far-field sky is cropped while the tube, mic, and plume stay in frame, and the mic waveform spans the full viewport width.
- **v0.2.13** — Cutaway Preview, Open clips, Slice 0°, and Slice 90° use one flat slice through the true axis center. Thread teeth, baffle throats, and the muzzle bore stay open and sharp, including on STLs that are not centered at the origin.
- **v0.2.12** — Moving bullet physics, on by default. The bullet plugs baffle bores, pushes a precursor wave, and is drawn as a copper silhouette. Gas-only remains available with **Simulate bullet** unchecked. `.cansim` files store the bullet toggle and nose position, and older sessions still open.
- **v0.2.11** — Left settings sidebar is numbered and easier to scan. **Run** / **Stop**, the progress bar, and elapsed / ETA stay pinned at the bottom so they do not clip at 1280×800.
- **v0.2.10** — **Reset** clears a session back to idle. **Save Sim** / **Open Sim** store and reopen `.cansim` runs, including Compare.
- **v0.2.9** — Animation export writes a self-contained H.264 MP4. Cutaway fill and the 3D solid mask keep the bore and chamber as air and the wall as solid.
- **v0.2.8** — Compare panels stay full width from preview through the finished run.
- **v0.2.7** — Smoother CFD contours, aligned Compare overlays, and unclipped headers.
- **v0.2.6** — Crisp STL walls during a 3D run, and Compare keeps Can A and Can B in the correct slots.
- **v0.2.5** — Hover tooltips and the built-in **? Help** guide, with idle CPU staying near zero.

## Physics notes

This is an engineering blast model for ranking cans. Peak pressures are interior-ballistics muzzle uncorking states scaled by barrel length. With **Simulate bullet** on, a rigid ogive-and-cylinder bullet of the selected caliber moves along the bore at muzzle velocity. Cells inside the bullet are a translating wall, so the bullet blocks axial flow through each baffle bore and drives gas into the chamber. Newly uncovered cells behind the tail are filled from neighboring fluid and clamped so density and pressure stay positive. Blowdown starts when the bullet base clears the barrel stub. Uncheck **Simulate bullet** for the older gas-only pulse. The virtual microphone sits beside the muzzle by default, 35 mm at 90°. Reported peak SPL uses positive overpressure; max \|Δp\| swing is listed separately. Far-field 1 m and ear levels come from a stationary-surface Kirchhoff integral of pressure and normal velocity recorded on a closed surface around the muzzle. The shooter's ear follows SAAMI Z299.6: 152 mm off the bore and 305 mm behind the breech face, at bore height. With a can fitted, the blast exit is the can length minus the barrel insertion depth ahead of the bare muzzle, so the ear stays fixed on the rifle. Absolute far-field dB is an engineering estimate; the quieter-than-bare delta under the same settings is the comparison to use.

## License

CanSim is released under the [MIT License](LICENSE). Anyone is free to copy, clone, modify, share, or build on it. Keep the copyright notice and the license text with copies of the software.
