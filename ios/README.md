# AeroLab for iPad (and iPhone)

Native SwiftUI + Metal front end for the shared AeroLab C++ core
(`../core`, C API in `../core/include/aerocore.h`). Bundle ID
`com.user.aerolab`, version 1.4 (build 5), deployment target iOS 17,
iPad-first with a compact layout on iPhone.

## Build

The Xcode project is generated, not hand-maintained, so its file list can
never drift from the sources on disk:

```sh
cd ios
sh ci_prepare.sh        # copies ../core into AeroLab/Core/, regenerates the project
open AeroLab.xcodeproj  # then build/run, or:
xcodebuild -project AeroLab.xcodeproj -scheme AeroLab \
  -configuration Release -sdk iphoneos \
  CODE_SIGNING_ALLOWED=NO build
```

`ci_prepare.sh` fails loudly if `../core/src` has no sources — the app
cannot link without the shared core. Re-run it whenever core files are
added, renamed, or removed. `gen_pbxproj.py` (Python 3, no dependencies)
scans `AeroLab/` and emits a deterministic single-target
`project.pbxproj` plus a shared scheme.

CI (`.github/workflows/build.yml`, macos-26 runner) runs the same prepare
step, builds unsigned for iphoneos/arm64, packages `Payload/AeroLab.app`
into `AeroLab.ipa`, and uploads it as a build artifact. The IPA is
unsigned: sideload/sign it with your usual tool before installing.

## Architecture

| File | Role |
| --- | --- |
| `AeroLab/AeroLabApp.swift` | App entry point |
| `AeroLab/Models.swift` | Value types, project-file schema, colour map |
| `AeroLab/CoreBridge.swift` | Careful wrappers over the `aerocore.h` C API; LBM progress/cancel box |
| `AeroLab/AppState.swift` | All app state, solver dispatch (background queues), sweeps, projects, CSV/PDF export |
| `AeroLab/ContentView.swift` | Split-view layout, viewport overlays (legend, views, run banner), shared controls |
| `AeroLab/Panels.swift` | Model, Environment, Airflow Sources, Forces panels |
| `AeroLab/Panels2.swift` | Solver, Results, Will It Fly, Learn, Projects panels |
| `AeroLab/LiveCFD.swift` | Live CFD view: snapshot store, slice cutting, particle/slice controls, live/final banners |
| `AeroLab/GraphsView.swift` | Swift Charts sweeps (core aero_sweep series) |
| `AeroLab/MetalView.swift` | MTKView renderer, orbit/pan/pinch + Pencil gestures, axes/arrows/force vectors, CPU streamline advection through the LBM field |
| `AeroLab/Shaders.metal` | Mesh (two-sided diffuse) and line pipelines |
| `AeroLab/AeroLab-Bridging-Header.h` | Imports `aerocore.h` from `AeroLab/Core/` |
| `gen_pbxproj.py`, `ci_prepare.sh` | Project generation + core copy |

Conventions: SI units everywhere, in the core's frame: **+X aft** (nose
toward -X), **+Y up**, **+Z starboard/span**. Wind is air velocity
relative to the object: at AoA `a` and zero yaw it is
`V*(cos a, sin a, 0)` (positive AoA = nose up = +Y wind component);
positive yaw/sideslip adds a +Z component. Drag acts along the wind,
lift perpendicular to it in the +Y sense (`(-sin a, cos a, 0)` at zero
yaw), side force along +Z at zero yaw. Gravity acts in -Y. Moments are
about the mesh centroid (X roll, Y yaw, Z pitch; Cm reported nose-up
positive). Forces are by the air on the object. Imported meshes are
assumed to be in metres and oriented the same way. Camera azimuth is
the eye position in the XZ plane (0 = behind the tail/Rear, 90 =
starboard/Side, 180 = ahead of the nose/Front), elevation toward +Y
(89 = Top, nose screen-up); airflow-source azimuth/elevation use the
same axes (azimuth 0 = +X toward +Z, elevation toward +Y).

## What it does

- Import STL/OBJ/PLY/3MF through the Files picker or Open In/share sheet (copied into Documents/Models, the Files-visible Model Library folder (On My iPad > AeroLab > Models), which also lists files dropped in via the Files app), or load built-in samples (wing, aircraft,
  airfoil, sphere, cylinder, cube); mesh statistics and watertightness.
- ISA or custom atmosphere, wind speed/AoA/yaw, multiple local airflow
  sources, gravity + point forces with a live resultant.
- Level 1 basic equations, Level 2 panel method + VLM + lifting-line +
  NACA section + drag buildup, Level 3 lattice-Boltzmann D3Q19 CFD with
  grid presets. Level 3 runs as a live session: the viewport shows
  thin flow lines only (1px, no dots) tracing particle paths through
  the solver's own snapshot field (pulled at ~15 Hz with its solid
  mask, `aero_lbm_live_snapshot2`; core particle system
  `aero_particles_*`, so lines never enter the solid model), a
  velocity-magnitude slice plane cut from the same snapshot, and
  step/residual/lift/drag readouts from the same publish. Lines do
  not fade; each makes 3 passes through the domain (random upstream
  respawns between passes), then despawns and is replaced by a fresh
  random particle. Pause freezes solver and lines together; cancel
  leaves a clean state; after finish lines keep flowing through the
  FINAL snapshot, labelled FINAL (steady-field advection, not a
  replay). Flow-line count (500–8000), trail length (4–64 history
  points per line) and the labelled display time scale are
  adjustable; directions and speed ratios are always the field's.
  Solvers run off the main thread.
- Metal viewport with per-vertex Cp/velocity/pressure colour maps and
  legend, wireframe, wind/source arrows, force vectors, streamlines
  advected through the LBM field, standard views, exact numeric
  placement/camera fields.
- AoA and speed sweeps with Swift Charts, a Will-It-Fly screening check,
  plain-language Learn topics, JSON projects in Documents (mesh embedded
  as base64), CSV and PDF export via the share sheet.

## Honest limitations

- **CI green is not device verification.** This code was written without
  a local Swift compiler; the first macos-26 CI build and the first run
  on a real iPad are the real tests. Expect possible small compile fixes
  on first CI run.
- STEP import is not supported (CAD B-rep vs. surface mesh); export a
  mesh from CAD instead. The app says this in the Model panel.
- **Level 2 panel method cannot produce wing lift**: it is source-panel
  potential flow with no wake and no Kutta condition, so panel lift/Cl
  are ~0 (possibly slightly negative) by construction. The app labels
  this in the Solver and Results panels, in exports, and in the
  Will-It-Fly check; wing lift comes from the VLM diagnostic in the same
  run. Panel drag is pressure drag only and under-predicts total drag;
  use the drag-buildup total. Potential flow cannot model separation or
  stall; the app warns when AoA exceeds the section stall estimate.
- Level 3 is lattice-Boltzmann CFD, not RANS k-omega/SST. Accuracy is
  limited by grid resolution, domain size (auto: ~3×2.2×2.2 bounding
  boxes), and step count. High grids are slow and memory-hungry; the app
  warns before you run them.
- Airflow sources drive every solver via effective wind (spatial weight at
  the model centre for Level 1/2/sweeps/fly; spatially resolved in Level 3).
  Streamlines appear only from a current Level 3 field and hide when stale.
  Velocity/pressure colouring after Level 2 is derived from Cp via
  Bernoulli and labelled as such.
- Placement feeds aerodynamics: rotation turns wind/sources into the body
  frame, scale scales area/forces/moments, position changes source weights.
- Input changes mark results/sweeps/fly/fields stale; stale data is never
  presented as current, including in CSV/PDF exports.
- The LBM viscosity argument is **dynamic viscosity mu (Pa·s)**
  (`atmosphere[3]`), per `aerocore.h`; the core derives nu = mu/rho
  internally. Do not pass kinematic viscosity.
- Built-in samples and imported meshes must follow the frame above
  (nose toward -X, up +Y, span along Z); a model built nose-+X or Z-up
  will show wrong lift/side signs until it is reoriented.
