# AeroLab v1.1 full input-sensitivity audit

This audit was triggered by a device report that aiming airflow away from a
wing produced the same graphs/results. It traces every user-facing control in
the iPad app and website through UI state, the C API, the shared C++ core, and
the displayed output. Host/CI evidence is labelled as such; the iPad remains
the final judge.

## Root cause found

In v1.0 the airflow-source controls were only fully wired into Level 3 LBM.
On iPad, Level 1, Level 2, sweeps/graphs, and Will-It-Fly used environment
speed/AoA/yaw only; source direction/position/radius, placement rotation and
scale did not drive those results, and no output was marked stale when inputs
changed. On the web, the first global source direction reached panel/LBM, but
VLM, lifting-line, section, drag buildup, sweep, and fly used scalar AoA/speed
only, and local sources were ignored outside LBM.

The core solvers themselves were mostly input-sensitive. The defect was the
wiring and presentation layer, plus several solver safeguards below.

## v1.1 mechanism

- `aero_effective_wind` superposes environment/freestream wind and every
  airflow source at the model centre. Global sources have full weight; local
  sources have weight 1 inside their radius and Gaussian falloff outside it.
  The UIs display each source weight.
- `aero_wind_angles` decomposes effective wind into speed, effective AoA,
  sideslip, and validity flags (reversed, |AoA| > 15 degrees,
  |sideslip| > 30 degrees, near-zero speed).
- `aero_vlm_wind` solves VLM for an arbitrary wind vector and returns the full
  force vector including side force.
- `aero_sweep` is the single core graph-data path. AoA sweeps rotate the
  current effective wind; speed sweeps scale it without changing direction.
  Refused/invalid points are NaN/omitted and counted, never replaced with a
  previous series.
- iPad placement rotation rotates wind/sources into the body frame; placement
  scale scales reference area/forces/moments; placement position changes
  source weights.
- Any relevant input change marks results, sweeps, fly output, colour fields,
  force arrows, and streamlines stale. Stale fields/streamlines are hidden or
  labelled; CSV/PDF exports carry stale markers and effective-wind data.
- Solvers that cannot represent a configuration refuse or label it. They do
  not silently return headwind numbers.

## Direction-matrix evidence (host core)

Environment 25 m/s at 4 degrees plus a 20 m/s source at the model centre:

| Configuration | Effective speed | Effective AoA / beta | VLM lift | Sweep Cl at +5 degree offset |
|---|---:|---:|---:|---:|
| Source toward wing | 45.0 m/s | about 4 degrees / 0 | +127.4 N | +0.594 |
| Source away | 5.2 m/s | 19.4 degrees / 0 | +15.8 N | +2.084, flagged outside linear range |
| Source crosswind | direction-dependent | beta 38.7 degrees | side force appears | distinct series |
| Source downward | direction-dependent | alpha -36.2 degrees | negative | -2.637 |
| Source far away | environment only | weight about 0 | environment result | environment series |

Source-only checks: reversed flow has alpha 180 degrees and Cl -0.323
(headwind +0.326; an early v1.1 build measured +0.595 because the VLM
Kutta discretization was at the wrong edge in reversed flow — fixed by
solving reversed flow in mirrored coordinates);
pure crosswind VLM refuses because the wake lies along the span; flow from
above gives Cl about -1.93 and from below about +1.85 for the test wing.

## Control-by-control audit

| Feature/control | v1.0 finding | v1.1 behaviour | Proof |
|---|---|---|---|
| Environment speed | Drove scalar solvers; source direction could be ignored | Part of effective wind for every solver/graph/fly | Core sensitivity tests; web Node tests |
| AoA / yaw / sideslip | Scalar AoA reused by VLM/section/sweep/fly | Rotates freestream, then effective alpha/beta are derived in core | Direction matrix |
| Altitude / density / viscosity | Mostly real | ISA density/viscosity feed q, Re, forces, LBM | L1/VLM scaling tests |
| Custom temperature (iPad) | Mach only, not labelled clearly | Labelled Mach-only | UI text audit |
| Custom pressure (iPad) | Colour offset only | Labelled pressure-offset only; forces use density | UI text audit |
| Airflow source speed | LBM only on iPad; partial on web | Effective wind + spatial LBM | Toward/away matrix |
| Source direction | LBM only on iPad; partial on web | Every solver/graph; reversed flips lift | Direction matrix |
| Source position/radius | LBM only / local ignored elsewhere | Spatial weight displayed; far source weight about 0 | Effective-wind test |
| Source name | Persistence/label only | Used as label in weights/results/exports; no physics claimed | UI/export audit |
| Model/sample geometry | Real mesh pipeline | Changing mesh clears prior outputs | Adopt-mesh code path |
| Sample scale | Applied only on sample tap | Reloads current sample when changed | iPad/web wiring |
| Placement position | Visual only on iPad | Changes source-to-model weights | Effective-wind centroid |
| Placement rotation | Visual only on iPad | Rotates wind/sources into body frame | Body-frame wind code |
| Placement scale | Visual only on iPad | Scales reference area, force, moment | Solver dispatch |
| Wing span/chords/sweep/dihedral/Cd0/NACA | Real parametric inputs | Feed VLM/LL/section/drag/sweep at effective wind | Sensitivity tests |
| Level 1 equations | Ignored sources/placement | q/Re/Mach from effective speed and density | Exact V-squared/rho scaling test |
| Panel method | Direction reached core, but GMRES could return garbage Cp with success | Preconditioned GMRES, residual gate, Cp singularity gate, refusal UI | Panel direction/refusal tests |
| VLM | Scalar AoA/speed only in UIs; e clamped at 1.000 | Arbitrary wind vector, side force, wake-energy e below 1 | VLM matrix/scaling/e tests |
| Lifting-line | Scalar AoA only | Effective AoA; reversed/pure-crosswind refused; sideslip labelled | Section/LL sensitivity test |
| Thin-airfoil + BL | Scalar AoA/Re | Effective AoA/Re; reversed refused; validity labelled | Section sensitivity test |
| Drag buildup | VLM scalar inputs; fallback coefficients possible on web | VLM-wind coefficients; refusal propagates, no invented fallback | Drag sensitivity test |
| LBM CFD | Sources real, but local jet overlapping body could blow up | Finite-rate source relaxation and no forcing inside expanded mesh box | Jet sign/sane-force test |
| Cp / pressure / velocity colours | Could remain from prior run/config | Captured run metadata; stale field hidden/labelled | Stale-state wiring |
| Streamlines | Could remain after input changes | Only current LBM field; hidden when stale | Stale-state wiring |
| Force arrows | Could use current wind with old force | Captured force wind; hidden when stale | Stale-state wiring |
| AoA graph | Hardcoded scalar sweep, source-independent | Core `aero_sweep` rotating current effective wind | Sweep direction test |
| Speed graph | Scalar speed sweep | Core sweep scaling current wind direction | Core sweep path |
| Will-It-Fly | Environment speed only; manual coefficients could look active while ignored | Effective speed; manual fields disabled when result coefficients active; stale marked | UI wiring audit |
| Projects | Restored results could look fresh; prior fly/sweeps could remain | Restored results stale; fly/sweeps cleared | Project-load code path |
| CSV/PDF export | Could export stale data unmarked / mixed config | Stale markers, effective wind, source weights | Export code path |
| Files import (iPad) | Generic data picker; no Open-In document types | UTType picker for STL/OBJ/PLY/3MF, security-scoped copy to Documents/Models, Open-In/share-sheet handler, plain errors. v1.2: Models folder created on every launch (visible in Files > On My iPad > AeroLab > Models with README.txt), v1.1 ImportedModels migrated in, in-app Model Library lists/loads/renames/deletes folder files and refreshes on panel appear + app foreground | CI bundle plist check + standalone ModelLibrary logic tests (folder creation, migration, filtering); picker/folder visibility needs device confirmation |
| Web import | Picker + drag-drop existed | Same STL/OBJ/PLY/3MF picker and drag-drop retained; errors surfaced | Page code + Node parse tests |
| Gravity / mass / point forces (iPad) | Resultant could mix current point forces with stale aero force unmarked | Resultant recomputes live; stale aero component banner-marked | Forces panel wiring |
| Buttons/toggles | Streamlines toggle could imply a field before LBM; some labels overstated scope | Labels state current-field requirement; dead/global radius/centre controls disabled on web | UI audit |

## Additional defects fixed

1. Panel GMRES silently returned extreme Cp values at some directions.
   v1.1 refuses when residual or Cp gates fail.
2. LBM local source overlapping the body produced Cd about 163. The same
   regime now produces Fx +7.4 N / -7.4 N for jet direction +x/-x in the
validation suite.
3. VLM span efficiency was clamped at exactly 1.000. Wake-energy calculation
   gives physical e below 1 (0.968 for the tapered test wing).
4. Async/project/export paths could mix current inputs with old outputs.
   Captured inputs and stale markers now prevent silent mixing.
5. Fly glide/sink could go negative for non-positive Cl; now zeroed/labelled
   by the core result.

## Known honest limitations

- Effective-wind superposition at the model centre is an idealization for
  Level 1/2/sweeps/fly. LBM is the spatially resolved interaction model.
- Panel method still has no wake/Kutta condition, so panel wing lift is about
  zero by construction and is labelled as such; VLM/LBM are lift paths.
- Linear VLM/lifting-line/section methods do not model stall/separation.
  Outside-range configurations are flagged or refused.
- LBM remains coarse-grid weakly compressible CFD, not RANS k-epsilon/k-omega/SST.
- STEP import remains unsupported. 3MF build-item transforms and PLY
  big-endian remain documented limitations.
- No humidity, object-velocity, angular-velocity, or direct Mach input is
  presented as a control; Mach is derived from effective speed and sound speed.

## v1.2 adversarial audit (device report: "still all faked")

Independent trace of every control to its runtime solver call, iOS + web.
Findings fixed in v1.2: Models import folder never created until first
picker import and never listed (now created every launch + Model Library
UI + legacy migration); results only marked STALE on input change, never
recomputed (now debounced auto-rerun for Level 1/2, sweeps, fly; LBM stays
manual + banner); placement/sample scale corrupted Cl/Cd on wing samples
(reference area/length and wing-definition solvers now scale consistently,
coefficients invariant); numeric fields could run on uncommitted values
(keyboard Done + significant-digit formatter); project load during a run
could free the mesh under the solver (guarded); moment hybrid from live
scale (captured); resultant frame mixing (world frame); viewport
arrows/streamlines ignored placement (world transform; stale aero arrow
greyed); blanket stale-marking scoped per output; cancel/progress keyed
to running job; LBM source radius scaled; export staleness completed.
Web: checked-in docs WASM was a stale v1.0 binary beside the v1.1 page
(CI deploy rebuilt it; page now verifies core exports and fails loudly);
sideslip sign inverted in page wind rotation (fixed + page-level test);
panel run resurrected stale LBM streamlines (split stale flags); Airspeed
desync, unit-switch stale cards, Clear incompleteness, LBM fingerprint
mesh identity, solver-scope labels (sweep/fly wing-definition inputs).
Known remaining scope limits, now labelled in UI: wing definition, mesh,
sweeps and fly check are separate models by design; panel headline lift
~0 (no wake/Kutta), VLM is the wing-lift path.

## v1.3 live CFD view (device request: show the CFD actually running)
Core live session API (aero_lbm_live_*): solver thread publishes downsampled
(<=64/axis) velocity/pressure snapshots + step/residual/force at most every
~50 ms; UIs pull at ~15-20 Hz. Particles advect via core aero_advect (RK2,
trilinear) through the latest snapshot; slice plane cut from the same
snapshot; readouts from the same publish as the field on screen. Pause
freezes solver step and particles; cancel terminates (incl. while paused);
after finish the frozen final snapshot is labelled FINAL (steady field, not
playback). Gates: advect uniform-field exact, solid-body rotation orbit vs
analytic, zero-field no motion, live snapshots evolve with step, paused
snapshots byte-identical, live finish matches blocking aero_lbm exactly,
cancel running/paused. Web: pthread WASM build + COOP/COEP service worker for
GitHub Pages; if the session thread cannot run, page says so and falls back
to blocking run with progress only — no JS physics, no decorative animation.

## v1.4 flow lines (device feedback: clipping, lines not balls, no fade, 3 passes)
Particle system moved into the core (aero_particles_* + aero_lbm_live_snapshot2
solid mask: snapshot cell solid if ANY solver cell in its block is solid,
conservative by <=1 snapshot cell). Lines only: thin 1px trails of recorded
positions, alpha exactly 1.0 (no fade, no head marker), colour by speed.
Solid exclusion: substeps <=~0.4 snapshot cell, candidate/segment crossing
solid never accepted, tangent slide retry, stuck ~1.5 display-seconds then
despawn/replace; spawns rejection-sampled out of solid. Random spawn:
uniform in upstream slab (3-8% of extent), no grid lanes, seed injectable
for tests. Lifetime: 3 passes (any box exit completes a pass; respawn
upstream with trail cleared between passes), then despawn + fresh random
replacement; max-age/stuck fallback labelled in header. Gates: uniform
trail exact + alpha=1, rotation trail on circle, 0 positions/trail vertices
inside solid sphere (500x300 steps), spawn seed/coverage, dt=0 byte-identical,
3-passes respawn pattern, web Node equivalents. Host/CI evidence only;
device look/feel is the owner's verdict.
