# CanSim v0.2.40 User Guide

How to set up CanSim, what every setting does, and how to choose between 2D and 3D and between the five quality levels.

CanSim v0.2.40 · Windows 10/11 · Portable desktop app

## Contents

- [Quick start](#quick-start)
- [Geometry and import settings](#geometry-and-import-settings)
- [Ballistics and gas settings](#ballistics-and-gas-settings)
- [Solver, microphone, and compute settings](#solver-microphone-and-compute-settings)
- [Afterburn](#afterburn)
- [2D Axi versus 3D](#2d-axi-versus-3d)
- [Rotating the cutaway with Slice angle](#rotating-the-cutaway-with-slice-angle)
- [Fast, Standard, High, Ultra, and Max](#fast-standard-high-ultra-and-max)
- [Viewing, comparing, and saving results](#viewing-comparing-and-saving-results)
- [Command-line runs](#command-line-runs)
- [Troubleshooting](#troubleshooting)

## Screenshots

![Cutaway preview with 2D Axi Fast and bare-muzzle baseline](screenshots/cansim_v0225_preview.png)

*Cutaway preview in v0.2.25. Mode is 2D Axi, Quality is Fast, and Bare-muzzle baseline is checked. Thread shows the seated barrel depth.*

![Virtual Mic card with bare-muzzle baseline](screenshots/cansim_v0225_virtualmic.png)

*Virtual Mic keeps Distance and Angle for the near probe. Bare-muzzle baseline is on by default.*

![Far-field receiver editor](images/receiver_editor.png)

*Recording mic and custom receivers sit under the near-probe sliders. They stay off until checked or added. Distance is from the blast exit, 0° is straight downrange, and height is above the bore.*

![Compare preview of Can A and Can B](screenshots/cansim_v0220_compare_preview.png)

*Compare preview. Both cans use the same settings, and Auto Thread shows each detected insertion depth.*

![Slice angle set to 45 degrees](screenshots/cansim_v0220_slice_angle.png)

*Slice angle and its shortcut buttons. After a 3D run, the same control re-cuts the stored volume.*

![Finished run metrics with far-field and bare-muzzle comparison](screenshots/cansim_v0225_metrics.png)

*Finished 2D Axi Fast run. The acoustics strip lists the near-mic peak, A-weighted peak, 1 m and shooter's-ear levels, and the quieter-than-bare deltas.*

![3-Panel Compare view](screenshots/cansim_v0220_threepanel.png)

*3-Panel stacks Pressure, Velocity, and Schlieren for both cans.*

![Help and Settings Guide](screenshots/help_guide.png)

*The built-in Help guide, including the 1 m meter, the SAAMI ear station, and the bare-muzzle baseline. Esc closes it.*

## Quick start

> **Before you click Run:** The breech must be on the left of the preview and the muzzle on the right. If the ends are reversed, the blast enters the wrong end of the can.

1. **Open CanSim.** Download [CanSim.exe from the CanSim releases](https://github.com/SAS-Controls/cansim/releases), extract it if it came in a ZIP, copy it to any folder, and double-click it. It is a single 64-bit Windows executable. No installer, OpenFOAM, WSL, Docker, Python, or FFmpeg is needed.
2. **Export your model as STL.** Export the complete suppressor, including its outer tube and internal baffles, from CAD as a binary or ASCII STL in millimetres. CanSim imports only STL files, so convert STEP or other CAD formats first.
3. **Load the STL.** In 1. Geometry, click Browse A, or drag the STL into the window. To compare two designs, turn on Compare A vs B and load the second file with Browse B. Check the overall length and outside diameter shown in the status line.
4. **Check orientation.** Leave Axis on Auto unless the preview is sideways; then choose X, Y, or Z. If the muzzle is on the left, click Flip Breech / Muzzle.
5. **Set the ballistics.** In 2. Ballistics, choose Load / Caliber and Barrel length. Check that Thread ends where the barrel should end inside the rear socket. Leave Simulate bullet on for a normal shot.
6. **Choose the solver.** In 3. Solver, 3D is the default. Use 2D Axi for a fast axisymmetric screen. Adjust Slice angle to inspect clips, ports, or helical passages.
7. **Place the virtual microphone.** In 4. Virtual Mic, keep the default 35 mm and 90°, or choose another position and use it for every design you compare.
8. **Run and save.** Click Run at the bottom of the left sidebar. When the run is DONE, review the animation and metrics, then click Save Sim to keep a .cansim file. Export MP4, PNG, or CSV as needed.

Hover over any control for a short explanation. ? Help opens the built-in guide, and Esc closes it. The repository's testdata folder contains two .22 LR STL files for a first test.

## Geometry and import settings

| Control | Options and default | What it does |
| --- | --- | --- |
| Browse A | Binary or ASCII .stl; none loaded | Loads the primary suppressor, Can A. |
| Compare A vs B | Off by default | Shows Can B and runs both cans with the same settings. Can A solves first, then Can B. |
| Browse B | Binary or ASCII .stl | Loads the second suppressor. Shown when Compare A vs B is on. |
| Drag and drop | .stl or .cansim | A dropped STL replaces Can A, unless Compare is on and Can B is empty, in which case it loads Can B. A dropped .cansim file opens the saved run. |
| Axis | Auto (default), X, Y, Z | Selects the STL axis that runs along the bore. Auto picks the longest side of the model's bounding box. |
| Flip Breech / Muzzle | Automatic direction; click to reverse | Swaps the inlet and outlet ends. CanSim initially treats the end with the wider opening as the threaded breech. |
| Reset | Button | Stops any run, clears both cans and all results, and restores the default simulation settings. Save first if you want to keep the run. |

STL files do not store units. If the longest dimension is greater than 2, CanSim reads the coordinates as millimetres; otherwise it reads them as metres. There is no unit or scale setting. The model does not need to sit at the CAD origin: CanSim centers it on its bounding box and places the breech at the start of the flow axis. Align the bore with X, Y, or Z in CAD, because Axis cannot correct a model exported at an arbitrary diagonal angle.

A closed, clean mesh gives the most reliable walls. The display can still draw slightly open seams and T-junctions, but large gaps can change which areas the solver treats as solid or open.

## Ballistics and gas settings

| Control | Options and default | What it does |
| --- | --- | --- |
| Load / Caliber | .22 LR Standard Velocity (1070 fps) by default | Sets muzzle gas pressure, gas temperature, blowdown time, bore diameter, and bullet properties. |
| Barrel | 3–20 in; default 16 in | Adjusts preset gas conditions and bullet speed. A shorter barrel gives higher pressure and a sharper blast; a longer barrel gives the gas more time to expand. |
| Thread (Thread A in Compare) | 0–35 mm; measured from the STL | Sets how far the simulated barrel enters the rear thread socket. 0 mm is flush with the breech face, and X mm places the barrel muzzle exactly X mm into the can. Type a value and press Enter, drag the slider, or pick a preset. The blast chamber and bullet start at the end of this barrel. |
| Thread B | 0–35 mm; measured from Can B | Separate thread depth for Can B in Compare mode. |
| Simulate bullet | On by default | Moves a rigid bullet along the bore. The bullet blocks each baffle hole as it passes and pushes a precursor wave ahead of it. High-pressure gas follows after the bullet base clears the barrel. Turn it off for a gas-only run or to match older CanSim versions. |

If CanSim finds no clear step where the rear socket opens into the blast chamber, Thread is set to 0. Changing Axis or Flip Breech / Muzzle measures the thread depth again and replaces a manual thread value.

### Ammunition presets

| Load / Caliber | Command-line name | Bore | Reference barrel |
| --- | --- | --- | --- |
| .22 LR Quiet (710 fps) | 22lr-quiet | 5.60 mm | 4 in |
| .22 LR Standard Velocity (1070 fps) | 22lr-sv | 5.60 mm | 16 in |
| .22 LR High Velocity (1250 fps) | 22lr-hv | 5.60 mm | 16 in |
| 9mm 147gr Subsonic | 9mm-sub | 9.00 mm | 4.5 in |
| 9mm 115gr Supersonic | 9mm-super | 9.00 mm | 4.5 in |
| .300 BLK Subsonic | 300blk | 7.82 mm | 8 in |
| 5.56 NATO | 556 | 5.70 mm | 16 in |
| Custom | custom | Set by Bore | Set by user |

Each preset defines its gas state at the reference barrel length and scales it to the barrel you choose. The pressure is the gas pressure as the bullet leaves the muzzle, not the chamber pressure.

### Custom load

| Control | Range | Default | What it does |
| --- | --- | --- | --- |
| Peak | 2–600 bar | 16.3 bar | Initial absolute gas pressure at the muzzle. |
| Gas T | 400–3200 K | 960 K | Initial propellant gas temperature. |
| Decay | 0.4–3.0 ms | 1.25 ms | Time constant of the exponential pressure drop. A smaller value makes the pressure fall faster. |
| Bore | 4–12 mm | 5.60 mm | Diameter of the simulated barrel bore. It also sets the custom bullet diameter. |

In Custom mode, changing Barrel does not rescale Peak, Gas T, or Decay, but it still changes the simulated bullet speed. Ambient air is fixed at 101,325 Pa and 288.15 K. The simulation duration is chosen automatically, from 2.5 to 3.5 ms plus the time for the bullet to clear the barrel, up to 4.5 ms. Only the command line can override the duration.

## Settings panel width

Drag the right edge of the left settings panel to make it narrower or wider. The pointer changes to a resize cursor, and a short handle marks the edge. The panel stays between 280 and 680 points. Settings controls stretch to the panel width, and the cutaway and results use the remaining window. CanSim remembers the width the next time it opens.

![Narrow settings panel with the cutaway filling the remaining window](images/sidebar_narrow.png)

*Narrow settings panel. The bore controls and Run button stretch to the panel, and the cutaway uses the rest of the window.*

![Wide settings panel with the cutaway still filling the remaining window](images/sidebar_wide.png)

*Wide settings panel. Sliders and buttons stay full width, and the preview resizes into the leftover space.*

## Bore axis

**Bore** in Geometry chooses how the can is centered. **Auto** fits the baffle-hole axis and shows the offset from the outer bounding-box center, for example `Bore offset 5.63 mm`. **Outer center** keeps the v0.2.38 bounding-box center. **Manual** shifts by X and Y millimetres from that outer center. Concentric cans such as V21 and V22 stay on the outer center. The command line uses `--bore-axis auto|outer|manual` and, for manual, `--bore-x` and `--bore-y` in millimetres.

![Geometry panel showing Auto bore centering and the detected bore offset](images/bore_offset.png)

*Bore controls. Auto is selected and the detected offset is shown under the mode buttons.*

## Solver, microphone, and compute settings

| Control | Options and default | What it does |
| --- | --- | --- |
| Mode | 3D (default), 2D Axi | Chooses a full three-dimensional flow calculation or an axisymmetric approximation. |
| Afterburn | Off by default | Optional CO and H2 afterburn on the 2D axisymmetric solver. See [Afterburn](#afterburn). |
| Quality | Fast, Standard (default), High, Ultra, Max | Sets the solver grid size. Higher quality uses smaller cells and takes longer. |
| View slice | Open clips (default), Slice 0°, Slice 90° | Chooses how the cutaway is taken. In 2D Axi it also determines the wall shape used by the solver. |
| Slice angle | 0–359°, in 1° steps; default 0° | Rotates the can to show different view angles. Shortcut buttons: 0°, 30°, 45°, 60°, 90°. After a 3D run, drag it during playback to re-cut the stored volume. The copper bullet stays on the solver body in that re-cut. 2D Axi needs a new Run for a new flow cut. |
| Azimuthal avg | Off by default | Builds a 2D wall profile from samples taken all the way around the bore. Unchecking it returns to the previous slice mode. |
| Virtual Mic: Distance | 10–400 mm; default 35 mm | Distance from the muzzle exit to the virtual microphone. |
| Recording mic | Off by default | Adds a far-field station 1.83 m straight downrange, about 6 ft in front of the muzzle. |
| Add receiver | Off by default | Adds a custom station: distance in metres, angle from the bore, and height above the bore. |
| Virtual Mic: Angle | 0–90°; default 90° | 0° points straight downrange into the jet; 90° is beside the muzzle. This is separate from Slice angle. |
| Bare-muzzle baseline | On by default | After the can solve, CanSim runs or reuses a bare muzzle with the same load, barrel length, mode, quality, and bullet setting. The acoustics panel then shows how many dB and dB(A) quieter the can is. The bare result is cached for that load, barrel, quality, and mode. |
| Run | Button | Builds the mesh and starts the solve using the current settings. Starting a new run clears the previous results, so save them first. |
| Stop | Button | Stops the current solve and keeps the loaded cans and settings. A stopped run covers only part of the shot; rerun before comparing it with completed runs. |

3D runs use a GPU compute solver when a compatible DirectX 12 or Vulkan adapter is present, and fall back to the multi-core CPU solver otherwise. The header shows `GPU: <adapter>` or `CPU`. If the GPU rejects the 3D shader or reports a device error, CanSim continues the run on the CPU instead of closing. High, Ultra, and Max ask for a finer GPU grid; if that adapter cannot bind the buffers, CanSim coarsens the cells instead of failing the allocation. There is no thread-count setting. On a multi-core computer, close other heavy jobs during long 3D runs and run simulations one at a time. The app uses very little CPU while idle.

## Afterburn

**Afterburn** is off by default. Leave it off to keep the v0.2.37 blast result. Turn it on to let hot muzzle gas burn the oxygen already in the can.

The Solver panel checkbox turns the model on. The mode picker then offers **First shot**, **Follow-up**, and **Both**.

![Solver panel with Afterburn off](images/afterburn_off.png)

Afterburn is unchecked in the Solver panel. The mode picker stays hidden, and the run matches v0.2.37.

![Solver panel with Afterburn on and Both selected](images/afterburn_both.png)

Checking Afterburn shows First shot, Follow-up, and Both. Both is selected here.

- **First shot** fills the can with fresh air, 23.2% oxygen by mass.
- **Follow-up** starts with the can interior oxygen-depleted. Air outside the can stays fresh.
- **Both** solves those two cases and reports the first-round pop, first shot minus follow-up.

The model carries propellant gas, CO, H2, and O2 with the same mass fluxes as the axisymmetric solver. A cell ignites at 960 K when fuel and oxygen are both present, and burning continues while the cell stays at or above 700 K. CO releases 283 kJ/mol and H2 releases 242 kJ/mol. The burn rate follows the resolved strain, with prefactor 4. `.22 LR` uses a published single-base muzzle-gas table. 9 mm, .300 BLK, and 5.56 use the Carfagno M2 double-base table. The bare-muzzle baseline uses the same afterburn settings.

A 3D run with Afterburn on solves the 2D axisymmetric model, because the scalars are carried by that solver. The command line uses `--afterburn first`, `--afterburn follow`, or `--afterburn both`.

## 2D Axi versus 3D

| Aspect | 2D Axi | 3D |
| --- | --- | --- |
| What is calculated | Gas flow along the bore and outward from it, on an axial-and-radial grid. Cylindrical terms make that profile represent a round suppressor. | Gas flow in all three directions through a volume of cubic cells. |
| Geometry represented | One radial wall profile, treated as if the same profile extended all the way around the bore. | The actual arrangement of walls and openings at different positions around the bore. |
| Grid detail | Fine: 0.50, 0.35, 0.25, 0.22, or 0.20 mm. | Coarser than 2D, but GPU High, Ultra, and Max can reach about 0.50 mm, 0.40 mm, and 0.32 mm. A smaller GPU clamps the grid coarser. |
| Effect of Slice angle | A literal slice angle changes the geometry that is solved. | Changes only where the result is displayed. |
| Changing angle after a run | Requires a new run to calculate a different literal slice. | Re-cuts stored 3D snapshots without solving again, until the session is closed. |
| Resources | Much faster and lighter. The app describes 2D Fast as a run of seconds. | Slower and uses more memory. Each can also keeps a budgeted set of snapshots, targeting 160 MB, for later re-slicing. |
| Best use | Screening baffle count, cone angle, spacing, and blast-chamber volume. | Checking asymmetric clips, round ports, bypass holes, and helical or flow-through lattices. |

Both modes use the same compressible Euler physics: an HLLC solver with MUSCL reconstruction and two-stage Runge-Kutta time stepping, plus the optional moving bullet. Neither mode is a viscous turbulence simulation. The sharp white wall outlines are drawn from the STL cutaway boundary in both modes and at every quality, so a crisp outline does not mean the flow itself was calculated at that resolution. The outline follows the gray solid fill. Multi-body STLs fill each closed shell and union the solids, so overlapping baffle or clip bodies keep a single matching outline. The seated barrel still draws the STL thread teeth.

### Which mode fits the geometry

| Geometry | Recommended mode | Reason |
| --- | --- | --- |
| Round cones and chambers, the same all around the bore | 2D Axi | The axisymmetric assumption closely matches this shape, and the finer grid resolves small features. |
| Clipped baffles or ports, for an early screening run | 2D Axi with Open clips, then 3D | Open clips keeps some openings available in 2D, but spreads those openings around the bore instead of placing them where they really are. |
| One-sided clips, round side ports, or bypass holes | 3D | Gas can move sideways around the bore and through the actual openings. |
| Helical lattices and other flow-through passages | 3D | These passages change position along the length of the can, which a single revolved profile cannot reproduce. |
| Bore offset from the center of the outer body | Check alignment in CAD first | Both modes put the bore and bullet on the center of the bounding box. Neither mode offers an eccentric-bore setting. |

3D represents asymmetric geometry more faithfully, but its larger cells can obscure very thin walls or narrow gaps. 2D resolves those small features better along the profile it uses. Because the grids differ, compare designs within the same mode and quality rather than treating a 2D number and a 3D number as interchangeable.

## Rotating the cutaway with Slice angle

CanSim has no control literally named Rotation. The rotation control is Slice angle, under 3. Solver, in its own panel below View slice. It turns the cutting plane around the bore axis so the can shows a different view angle. It does not rotate or reorient the STL itself: use Axis to choose the bore direction and Flip Breech / Muzzle to swap the ends.

| Setting | Position of the cut |
| --- | --- |
| 0° (Slice 0°) | Internal X-Z plane through the center of the bore. |
| 30°, 45°, 60° | Intermediate planes, available as shortcut buttons. |
| 90° (Slice 90°) | Internal Y-Z plane, perpendicular to the 0° plane. |
| 180° | The same cutting plane as 0°, but looking along the opposite side of the bore. |
| 270° | The same cutting plane as 90°, looking along the side opposite 90°. |

CanSim first maps the chosen bore axis onto its internal Z axis. The internal Z axis always runs from breech to muzzle. The angle starts at internal +X and turns toward internal +Y.

| Axis selected for the bore | Direction of 0° in the STL | Direction of 90° in the STL |
| --- | --- | --- |
| Z | +X | +Y |
| X | +Y | +Z |
| Y | +Z | +X |

### How Slice angle interacts with View slice

| View slice | 2D Axi solver | 3D solver | Displayed wall |
| --- | --- | --- | --- |
| Open clips (default) | Samples 16 directions around the bore. A cell is solid only if at least 12 of the 16 samples are solid, which keeps more clips and ports open. Independent of Slice angle. | Full 3D geometry. | A flat CAD cut at the current angle. |
| Slice 0°, Slice 90°, or any angle chosen with the slider | Samples the chosen direction and the opposite direction. A cell is solid if either side is solid. The resulting profile is applied all around the bore. | Full 3D geometry; the angle selects the displayed cut. | A flat CAD cut at the current angle. |
| Azimuthal avg | Samples 16 directions. A cell is solid if at least 8 are solid. Independent of Slice angle. | Full 3D geometry. The 3D flow cut still follows the current angle. | An averaged wall in 2D Axi; a flat cut at the current angle in 3D. |

Moving Slice angle, or clicking one of its preset buttons, switches View slice to a literal flat cut and turns off Azimuthal avg. In 2D Axi, this means the next run solves that flat cut rather than the default Open clips approximation. If you want to return to Open clips, click Open clips again.

### Changing the angle before and after a run

| When | What happens |
| --- | --- |
| Before Run | The preview updates as you drag. The canvas title shows the angle, for example SLICE 30°. |
| After a 2D Axi run | The wall preview can change, but the saved flow frames remain on the original slice. The status line asks you to re-run. Click Run to solve the new cut. |
| After a 3D run, in the same session | CanSim re-cuts stored volume snapshots and updates the wall overlay while playback or scrubbing continues. Microphone readings and metrics stay the same because the underlying 3D solution and microphone position do not change. |
| After reopening a saved .cansim file | The saved cut is restored, but the 3D volume snapshots are not stored in the file. To view another angle, reload the original STL and run again. |

To limit memory, CanSim may store only every few 3D frames for re-slicing and then use the nearest stored snapshot. The run summary reports this, for example as "3D re-slice uses every 4 frame". If you need every displayed frame taken directly at a particular angle, set that angle before running.

### How to use Slice angle

1. **Set the bore and ends first.** Choose Axis and correct the direction with Flip Breech / Muzzle before choosing a slice angle.
2. **Find the feature.** Drag Slice angle while watching the preview until the cut passes through the clip, port, or bypass hole. Start with the 0°, 30°, 45°, 60°, and 90° buttons, then fine-tune.
3. **Check the opposite side.** Add or subtract 180° to inspect the opposite side. A one-sided clip appears on only one of those two sides.
4. **Run with the intended mode.** For 2D Axi, run each literal angle you want to compare, or use Open clips for a broader approximation. For 3D, run once and then rotate through the result during playback.
5. **Keep comparisons consistent.** Compare A vs B applies the same Axis, flip, and Slice angle to both cans. Export both models in the same rotational orientation, or compare them in separate runs.

The viewer draws one radial half of the flow and mirrors it across the bore, so the image is symmetric even when the real 3D flow differs between opposite sides. Use the opposite angle to see the other side. For a fully round suppressor, leave Slice angle at 0°.

## Fast, Standard, High, Ultra, and Max

| Setting | Fast | Standard (default) | High | Ultra | Max |
| --- | --- | --- | --- | --- | --- |
| 2D Axi cell size | 0.50 mm | 0.35 mm | 0.25 mm | 0.22 mm | 0.20 mm |
| 2D base radial extent | 64 mm | 82 mm | 96 mm | 104 mm | 112 mm |
| 3D CPU cell budget | 180,000 | 340,000 | 620,000 | 860,000 | 1,200,000 |
| 3D GPU cell budget | 420,000 | 1,100,000 | 4,000,000 | 10,000,000 | 18,000,000 |
| 3D GPU cell size floor | 0.95 mm | 0.75 mm | 0.50 mm | 0.40 mm | 0.32 mm |
| When to use | Trying many early variations and checking that a new STL runs correctly. | Normal design comparisons and the first 3D check of a promising design. | Checking a final design, resolving smaller features, or seeing whether a Standard result changes on a finer grid. | Very fine 3D mesh when a GPU is available. | Finest 3D mesh on a GPU that can hold the grid. |

The example counts are calculated from CanSim's meshing rules for a 30 mm diameter, 180 mm long can with .22 LR Standard Velocity ammunition and the default microphone. The 1.92 mm Standard value matches a recorded run of that size. These are grid counts, not measured runtimes.

### What changes under the hood

- Uniform grid: every preset uses the same cell size throughout the domain. CanSim does not add local or adaptive refinement around walls.
- 2D sizing: the preset sets the cell size directly. The radial domain also expands if needed to include a microphone placed farther away.
- 3D sizing: CanSim sizes the Cartesian box for the can, the virtual mic, and a modest outflow buffer, then skips unused exterior air along the suppressor body. The remaining solved volume is divided by the preset budget. GPU High, Ultra, and Max can reach about 0.50 mm, 0.40 mm, and 0.32 mm cells. The unused body exterior is drawn as a dark background with a short fade at the muzzle-blast rim.
- GPU clamp: before the 3D grid is built, CanSim reads the adapter `max_storage_buffer_binding_size` and `max_buffer_size` and leaves headroom for every solver buffer. If the chosen Ultra or Max grid would not fit, `dx` grows slightly so the run still starts on a laptop or integrated GPU.
- Long models: in either mode, the cell size is never smaller than the can length divided by 900. This affects 2D only for models longer than 180 mm on Max, 198 mm on Ultra, 225 mm on High, 315 mm on Standard, and 450 mm on Fast.
- Time step: both modes adjust each time step automatically using the same Courant number, 0.43. Smaller cells require shorter time steps, so a finer grid costs more both because it has more cells and because it needs more steps.
- Unchanged physics: the solver method, bullet model, gas inputs, and automatic simulation duration are the same at every quality.
- Recording: every preset records about 100 animation frames. Playback upsamples the fluid slice and draws the same sharp CAD wall overlay at every quality. After a 3D run, Slice angle rebuilds that wall at the new cut so clips, ports, and threads stay aligned with the fluid.

On a fixed 2D area, Standard has about twice as many cells as Fast and High has four times as many. Including the smaller time steps, the work grows roughly with the cube of the refinement: about 3 times for Standard and 8 times for High, before accounting for High's larger radial domain. In 3D, the target budget doubles from Fast to Standard and is about 3.7 times Fast at High, again with somewhat shorter time steps.

As a real timing reference, one 3D Standard run of a 30 × 180 mm can on a Core i9-13950HX took 618 seconds, about 10 minutes, for 3.2 ms of simulated time. Other models and settings will differ. Even in 2D mode, CanSim first builds a temporary 3D voxel grid around the can and then extracts the 2D profile, so 2D High also needs extra memory while the mesh is being built.

### Recommended workflow

1. Load the model and check its orientation, dimensions, and thread depth in the preview.
2. Screen many variations in 2D Axi on Fast, keeping ammunition, barrel, microphone, and slice settings identical.
3. Rerun the better candidates in 2D Axi on Standard.
4. Run the finalists in 3D on Standard, especially if they have clips, ports, or lattices. Use 3D Fast first if you only need to check setup.
5. Use High for the final candidate or when two designs are too close to separate. If the ranking changes between Standard and High, rely on the finer result and check whether small passages are resolved.
6. Use Ultra or Max on a discrete GPU when you need the finest 3D cells. If the adapter cannot hold that grid, CanSim coarsens the cells and still runs.

## Viewing, comparing, and saving results

### Playback and views

| Control | Options and default | What it does |
| --- | --- | --- |
| Play / Pause | Plays automatically after a run | Starts or pauses the recorded animation. |
| < and > | Buttons | Moves one frame backward or forward. |
| Timeline | Slider | Moves directly to any recorded frame. The label beside it shows the frame count and the time span those frames cover. The status line after a run reports the time actually solved. If the run stops early, the status says Stopped and names the planned end time. |
| Pause / Continue | While a solve is running | Pause holds the solver at the current step. Continue resumes that same run. End stops it and keeps the frames collected so far. |

![Stopped run status showing solved time, frame count, and frame span](images/run_status.png)

*A run ended early. The status line says Stopped and reports the solved time, step count, frame count, and frame span. The timeline label repeats the frame count and span.*
| Loop | On by default | Restarts from the first frame at the end. |
| Speed | 0.02×–4.00×; default 1.00× | Logarithmic slider; you can also type a value. Changes playback and MP4 export speed only, not the simulation. |
| Fit / − / + | Fit is 100% | Fit shows the whole cutaway. In Compare, Stacked Fit splits the viewport so Can A and Can B both stay fully visible, including on 1366×768 and 1280×800 windows. Side by side fits both columns in the pane. − and + zoom, and the percent readout is relative to Fit. Ctrl+mouse wheel zooms while the pointer is over the viewport. Past Fit, scroll or drag to pan. |
| OpenFOAM Pro | Default view | Gas speed in m/s with a Turbo color scale and light Schlieren contrast. |
| Velocity (m/s) | View | Local gas speed. |
| Mach number | View | Local gas speed divided by the local speed of sound. |
| Log overpressure | View | Pressure above ambient on a logarithmic scale, showing both the strong pulse and weaker distant waves. |
| Pressure (bar) | View | Uses the same logarithmic overpressure display as Log overpressure in this version. |
| Temperature (K) | View | Gas temperature in kelvin. |
| Numerical Schlieren | View | Magnitude of density changes, which makes shock waves visible. |
| Overpressure Δp | View | Signed difference from ambient pressure, in bar, including the negative phase. |
| 3-Panel (Press / Vel / Schlieren) | View | Stacks three synchronized field images. The slots start as Pressure, Velocity, and Schlieren. |
| Panel 1 / 2 / 3 | Shown in 3-Panel | Chooses the field mode in each stacked slot. Any field view can go in any slot. Live view, playback, PNG, and MP4 follow the chosen slots. |

### Metrics

| Metric | Meaning |
| --- | --- |
| Peak +OP | Highest pressure above ambient at the near microphone, in Pa and dB SPL. The main near-field blast peak. The default probe is 35 mm at 90°. |
| Max swing \|dp\| | Largest absolute difference from ambient pressure, including the negative phase. |
| A-weighted SEL | A-weighted sound exposure from the IEC 61672 filtered waveform. |
| A-weighted peak | Instantaneous peak of the A-weighted waveform, in dB(A) re 20 µPa. CanSim resamples to 48 kHz, applies A-weighting, and takes the largest absolute sample. This is not Fast (125 ms) or Impulse (35 ms) RMS. A meter on Fast or Impulse reads lower on a blast. |
| 1 m 90° | Far-field level 1 m from the blast exit, beside the muzzle, at bore height. This is the MIL-STD-1474E / SAAMI Z299.6 muzzle position. The CFD mesh cannot reach 1 m, so CanSim records pressure and velocity on a closed surface around the muzzle and propagates with a Kirchhoff surface integral. |
| Shooter's ear | SAAMI Z299.6 long-gun user's ear: 152 mm from the bore on the ejection-port side, at bore height, and 305 mm behind the breech face. With barrel length L, the ear is L + 305 mm behind the bare muzzle. A can moves the blast exit forward by the can length minus the barrel insertion depth, because the barrel already occupies the rear threads. The ear stays fixed on the rifle. |
| Quieter than bare | Bare-muzzle level minus the can level, in dB SPL and dB(A), at the near mic, at 1 m, and at the ear. A positive number means the can is quieter than the bare muzzle. |
| Exit jet peak | Highest gas speed leaving the muzzle, in m/s. |
| Breech impulse | Positive pressure above ambient at the breech, accumulated over time, in Pa·s. Peak breech pressure is shown beside it. A quieter design may have a higher breech impulse. |
| B − A | Can B minus Can A for peak SPL, A-weighted SEL, breech impulse, and exit jet speed. A negative dB value means Can B is quieter at the microphone. Compare also shows each can's quieter-than-bare dB(A) at 1 m and at the ear. |

If the run ends before the blast finishes crossing the recording surface, or before the far-field peak arrives, the acoustics panel and CLI print a warning. CanSim lengthens the automatic run so the surface pulse can finish. A very short `--t-end` can still be too short; lengthen it and rerun.

The Kirchhoff surface sits in the near field, a few tens of millimetres from the muzzle. The outgoing wave there can still be weakly nonlinear, and CanSim neglects volume sources outside the surface. Treat absolute far-field dB as an engineering estimate. Rank cans, and compare each can with its bare baseline, under the same settings.

Extra receivers use the same surface. The reconstructed window is long enough for the station range, about 5.5 ms of travel to 1.83 m plus the pulse. Peak SPL, peak dB(A), and A-weighted SEL for an extra receiver use a −2 to +40 ms window around the geometric arrival. A station within 12° of the bore can see the bullet cross the surface and the line of sight. CanSim reports that passage peak separately. When the passage is separated from the blast peak, it is left out of the gas-blast level. At 1.83 m a .22 LR bullet and the blast can arrive within a fraction of a millisecond, and the receiver level then keeps both. The 1 m and ear stations keep the previous window, so leaving receivers off does not change those numbers.

Use CanSim to rank designs run under identical conditions. Absolute decibel values are estimates and change with the model, ammunition, barrel, microphone position, and grid.

### Saving and exporting

| Control | Output | Details |
| --- | --- | --- |
| Save Sim | .cansim | Saves a finished single or Compare run: settings, recorded frames, waveforms, metrics, and wall display. |
| Open Sim | .cansim | Reopens a saved run for viewing and export without the original STL. Reload the STL if you want to run the simulation again. |
| Keep Baseline | Button | Holds the current Can A result. Browse B, then Run, solves only the new STL and matches the saved frames to the live timestamp. |
| Open 2nd Sim | .cansim | Loads a second saved run into Can B and compares it with the current baseline. |
| Open Two Sims | Two .cansim files | Opens two saved simulations and compares them without solving again. |
| Close Compare | Button | Leaves comparison mode and returns to the single-can view. Can A stays loaded. |
| Stacked / Side by side | Layout toggle | Stacked places Can A above Can B and Fit splits the available height evenly so both cans stay on screen together. Side by side uses two columns that fit the pane. Both panels share the colormap and the same simulation time. |
| MP4 / Export MP4 | H.264 .mp4 | Exports the current view as an animation, including Compare and the chosen 3-Panel slots, at the selected playback Speed. |
| PNG / Export Frame (PNG) | .png | Saves the current frame, including the chosen 3-Panel slots. |
| CSV / Export CSV | .csv | Saves the near-mic waveform plus 1 m and ear pressures, then a metrics block with A-weighted peaks, bare-muzzle levels, and quieter-than-bare deltas. |

The CSV waveform columns are `t_s`, `p_mic_Pa`, `dp_mic_Pa`, `p_breech_Pa`, `v_exit_m_s`, `p_1m_Pa`, and `p_ear_Pa`. After a blank line the file lists peak SPL, A-weighted peak, A-weighted SEL, and the quieter-than-bare deltas. Saved files from v0.2.10 and v0.2.11 reopen as gas-only runs. Sessions saved before thread detection was added reopen with the barrel flush against the rear face. Older `.cansim` files reopen without far-field or bare-baseline numbers.

Saved comparison aligns both cans by physical time `t`, even when the two runs have different frame counts. Play, Pause, step, Loop, Speed, and the timeline stay locked to that shared clock. Each panel caption shows the can name, cartridge, solver mode, quality preset, and timestamp. If cartridge, barrel length, 2D versus 3D, Fast/Standard/High, bullet, or mic placement differ, a **Settings differ** badge appears so the delta is not read as a same-setup ranking. The metrics strip shows both cans and B − A deltas for peak SPL, peak overpressure, A-weighted SEL, breech impulse, peak breech pressure, and exit jet speed. The Acoustics and Backpressure strip stays on screen with the waveforms, metrics, delta badges, and Settings differ badge. If the window is too short for that strip, the strip itself scrolls so nothing is left unreachable.

## Command-line runs

The same executable runs without opening the window, which is useful for batch comparisons. In PowerShell, wait for the Windows app with Start-Process:

```powershell
Start-Process ".\CanSim.exe" -Wait -ArgumentList '--headless --stl "C:\Sims\can.stl" --mode 2d --quality standard --ammo 22lr-sv --barrel 16 --slice-angle 30 --mic-dist 35 --mic-angle 90 --out "C:\Sims\result"'
```

| Argument | Values and default | Details |
| --- | --- | --- |
| --headless | Required for a batch run | Runs without the desktop window. |
| --stl | File path; required | Input STL. |
| --mode | 2d or 3d; default 2d | Solver mode. |
| --quality | fast, standard, high, ultra, max; default standard | Use lowercase. An unrecognized value silently selects Fast. |
| --ammo | Names in the ammunition table; default 22lr-sv | Ammunition preset. |
| --barrel | Inches; default 16 | Barrel length. |
| --slice | 0, 90, avg, open; default open | Literal 0° cut, literal 90° cut, azimuthal average, or Open clips. |
| --slice-angle | Degrees; default 0 | Sets the slice angle. Unless combined with --slice avg, it selects a literal flat cut. |
| --mic-dist | 10–400 mm; default 35 | Microphone distance. Values outside this range are rejected. |
| --receiver | `distance@angle` or `distance@angle+height` | Adds a far-field station. Distance is metres, angle is degrees from the bore, height is metres. Repeatable. |
| --recording-mic | Flag; off by default | Adds the 1.83 m, 0° recording station. |
| --mic-angle | 0–90°; default 90 | Microphone angle. |
| --no-bullet | Flag; off by default | Runs a gas-only simulation. |
| --bare | Flag; on by default | Attaches the bare-muzzle baseline and prints quieter-than-bare deltas. |
| --no-bare | Flag | Skips the bare-muzzle baseline. |
| --afterburn | `first`, `follow`, or `both` | Turns on the optional afterburn model. `both` reports first-round pop. |
| --t-end | 0.2–12 ms; default automatic | Overrides the simulated duration. The automatic duration already lengthens so the far-field surface pulse can finish. |
| --out | Folder; default out | Writes waveform.csv, cutaway.png, a frames folder, and blast.mp4. When receivers are on, also writes receivers.csv and one waveform CSV per receiver. |
| --self-test | Separate command | Checks the solver, MP4 writer, playback, cutaways, and saved sessions without opening the window. |
| --help | Separate command | Prints the main command-line options. The --slice and --slice-angle options work but are not listed in that help text. |

Command-line runs detect orientation and thread depth automatically. They have no options for forcing the axis, flipping the ends, or setting a manual thread depth.

## Troubleshooting

| Problem | Cause and fix |
| --- | --- |
| STL read failed, or the file does not appear in Browse | CanSim reads only binary and ASCII STL. Export or convert the model to STL and make sure the file contains triangles. |
| The model is sideways or the wrong size | Choose the bore direction with Axis. Check the length and diameter in the status line, and re-export in millimetres if the size is wrong. |
| The muzzle is on the left | Click Flip Breech / Muzzle, then recheck Thread. |
| Thread shows 0 or the barrel sits at the wrong depth | CanSim could not find the step at the end of the rear socket, or the orientation is wrong. Correct the orientation or set Thread manually between 0 and 35 mm. |
| A clip or port is missing from the 2D result | The selected flat cut may miss it, or the opposite side of that cut may be solid. Try another Slice angle, use Open clips, or run in 3D. |
| Changing Slice angle changed the 2D setup | Moving the slider switches from Open clips or Azimuthal avg to a literal flat cut. Click Open clips to restore the default. |
| Re-run to solve the fluid on this cut | The displayed 2D flow, or a reopened saved run, cannot be re-sliced. Reload the STL if needed and click Run. |
| Load a suppressor STL first. | Load Can A with Browse A. A reopened .cansim file can be viewed, but rerunning requires the original STL. |
| Compare mode needs STL B | Load Can B with Browse B or turn off Compare A vs B. |
| Narrow gaps look closed, or thin features are missing | The solver grid may be too coarse. Try a higher quality. Remember that the sharp wall overlay is only a display layer. |
| Solver reports a non-physical state, collapsed time step, or inverted solid mask | The calculation stopped because the mesh or flow became invalid. Check the STL for damaged geometry, verify orientation and thread depth, and review any Custom gas values before rerunning. |
| Open Sim failed | The file is damaged, truncated, incompatible, or too large. Open another saved copy or rerun from the STL. |
| Run a simulation before saving. | Save Sim is available only after a run has produced results and is no longer running. |
| Results differ between two runs of similar cans | Check that mode, quality, slice mode and angle, ammunition, barrel, bullet setting, and microphone position all match. |

---

Based on the CanSim v0.2.40 README and source code.
