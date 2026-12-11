# AeroLab web app

Single-page virtual wind tunnel in `docs/index.html` (GitHub Pages serves
`docs/`). All physics comes from the shared C++ core (`core/`, C API in
`core/include/aerocore.h`) compiled to WebAssembly — there is no second
physics engine in JavaScript. JS does UI, WebGL2 rendering, unit conversion,
colour mapping, and streamline tracing through the core's LBM field.

If `aerocore.js`/`aerocore.wasm` are missing, the page shows a clear
"simulation core not loaded" banner and computes nothing. It never fakes
results.

## Files

| File | What |
|---|---|
| `docs/index.html` | The whole app: inline CSS/JS, raw WebGL2 renderer, no CDN deps (works offline once the core is beside it) |
| `docs/aerocore.js` + `docs/aerocore.wasm` | Single-threaded Emscripten build of `core/src/*.cpp` (generated, not hand-written) |
| `docs/aerocore-mt.js` + `docs/aerocore-mt.wasm` | Pthread build for the v1.3 live LBM session worker (generated) |
| `docs/coi.js` | Service worker injecting COOP/COEP headers client-side so GitHub Pages pages become cross-origin-isolated (SharedArrayBuffer for pthreads); caches nothing |
| `web/build_wasm.sh` | Builds the core into `docs/` |
| `web/test_node.mjs` | Node verification: page logic + mock marshalling + real-core smoke tests when built |
| `web/WORKFLOW-WEB.yml` | CI snippet for the coordinator to merge into `.github/workflows/` (builds WASM, smoke-tests, deploys `docs/` to Pages) |

## Build

Needs Emscripten (`emcc` on PATH, or `EMSDK` pointing at an emsdk checkout):

```sh
bash web/build_wasm.sh
python3 -m http.server -d docs 8000   # http://localhost:8000
node web/test_node.mjs                # verification
```

The build uses `-sMODULARIZE=1 -sEXPORT_NAME=createAeroCore`, exports the
`aero_*` C API plus `malloc/free`, and the runtime methods the page needs
(`cwrap`, `addFunction` for the LBM progress callback, heap views).

**Threads / live CFD view (v1.3):** `build_wasm.sh` produces two builds.
`aerocore.*` is single-threaded (main thread + fallback) and
`aerocore-mt.*` is the pthread build (`-pthread -sPTHREAD_POOL_SIZE=8`;
`AEROLAB_SKIP_MT=1` skips it). Level 3 first tries a **live session**:
the solver runs on a core-owned thread inside a Web Worker
(`aero_lbm_live_*`), snapshots (downsampled field ≤64³, step/residual/
force/state) post to the page at ≤20 Hz, particles are advected per
render frame through the latest snapshot by core `aero_advect` (RK2,
trilinear — no JS physics), and a slice plane colours the same snapshot
(velocity magnitude, or vorticity magnitude computed from snapshot
gradients and labelled as such). Pause freezes solver and particles;
cancel ends the session; after finish the field is labelled FINAL and
particles advect through the frozen final snapshot — there is no
playback loop. Particle time scale is a labelled display multiplier;
the field is real m/s.

Emscripten pthreads need SharedArrayBuffer, i.e. a cross-origin-isolated
page (COOP/COEP headers) — GitHub Pages cannot set those, so
`docs/coi.js` is a service worker that injects them client-side (the
page registers it and reloads once). The pthread build must not be the
only build: without SharedArrayBuffer it fails to instantiate at all.
If isolation is unavailable, or live snapshots observably never advance
(step stays 0 for 3 s after session start — e.g. single-threaded WASM
where the core session thread cannot run), the page says so plainly and
falls back to the blocking `aero_lbm` worker run (progress only, no live
view). It never fakes motion. Note for core: the live session thread
must not be compiled out under `__EMSCRIPTEN__` for the pthread build,
or the web live view can never light up (the fallback will engage).

## Architecture

- **Core wrapper** (`wrapCore` in index.html): marshals the C API —
  allocates scratch doubles, copies mesh positions/indices and per-triangle
  Cp out of the heap, registers the LBM progress callback via
  `addFunction`. The same wrapper source is stringified into the LBM worker,
  so page and worker can never drift apart.
- **Worker**: LBM runs in a Blob-URL Web Worker with its own core instance.
  The mesh is recreated there from the sample kind/scale or the original
  imported file bytes. Live sessions poll `aero_lbm_live_snapshot` every
  50 ms and post changed snapshots; pause/cancel are messages to the
  session (cancel falls back to terminate after a 4 s grace period).
  Blocking fallback runs post progress throttled; cancel = terminate.
  If workers are unavailable, it falls back to the main thread and says so.
  A stale core (missing any required `aero_*` export, including the v1.3
  live symbols) fails loudly at load instead of silently degrading.
- **Renderer**: raw WebGL2. Mesh with smooth normals and per-vertex colours
  (per-triangle Cp averaged onto vertices), colour modes Cp / surface
  pressure (p∞ + Cp·q) / surface speed (Bernoulli from Cp, labelled as
  derived), legend, wireframe, axes, wind arrow, local-source arrows,
  lift/drag/total force vectors, and streamlines (RK2 through the LBM
  field). Orbit/pan/zoom via mouse and touch (pinch).
- **Solvers UI**: Level 1 fundamentals; Level 2 panel method, VLM,
  Prandtl lifting-line, NACA section + boundary layer, drag buildup;
  Level 3 LBM with grid presets. Every result card is labelled with solver
  and assumptions. AoA sweep (core aero_sweep at current effective wind) with hand-plotted canvas chart,
  will-it-fly assessment, CSV export, project save/load (localStorage +
  JSON file, mesh embedded base64 up to ~6 MB), SI/imperial toggle,
  learn explainers.

## Conventions & assumptions (check against core)

- Object frame (core convention, verified in `core/src/geometry.cpp` /
  VLM): **x aft, y up, z lateral/span**. Wind vector = air velocity
  relative to the object; at AoA α > 0 it is `(V cosα, V sinα, 0)`.
- Imported mesh units are assumed to be **metres**.
- Reference area auto = x·z (planform) footprint of the mesh bounding box; reference
  length auto = x extent. Both overridable; the values used are shown.
- **LBM field layout**: `field_out` is indexed `((z*ny)+y)*nx+x`, 4 floats
  per cell (u,v,w,p), domain box centred on the mesh centroid — verified
  against `core/src/lbm.cpp`. Worth pinning in `aerocore.h` too.
- Airflow sources: the first global source is the freestream; additional
  global/local sources superpose at the model centre with displayed spatial
  weights for Level 1/2/sweeps/fly, and act spatially in LBM. Input changes
  mark results/sweeps/fly/fields stale.

## Limitations

- No RANS k-ω/SST — Level 3 is lattice-Boltzmann; the UI says so.
- Panel method has **no wake and no Kutta condition**: wing lift is ~0 (possibly
  slightly negative) by construction — the UI labels this on the solver button, the
  result card, and in Learn, and points to VLM for lift. Panel output is for surface
  Cp / bluff-body pressure (sphere Cp_min ≈ −1.29).
- VLM/lifting-line are inviscid/linear: no separation or stall. VLM span efficiency
  e comes from wake energy and is below 1 by construction.
- `aero_lbm` viscosity argument is **dynamic viscosity mu (Pa·s)** (`isa[3]`), not
  kinematic nu = mu/rho — the web wrapper/worker/test pass `mu`.
- Live view needs cross-origin isolation + the pthread build (see Threads
  above); without it Level 3 is a blocking worker run with progress only,
  labelled as such. Fine LBM grids are slow either way. Grid presets cap
  at 144×80×96 — progress/pause/cancel are provided, and Coarse/Medium
  are the interactive scales. The live/final field shown (particles,
  slice, streamlines) is the downsampled snapshot (≤64³), labelled with
  its dims on the result card.
- Project JSON embeds imported meshes only up to ~6 MB.
- Colour-map surface speed is derived from Cp via Bernoulli, not measured
  by the solver; labelled as such.

## Verification

`node web/test_node.mjs` — extracts the inline scripts, syntax-checks them,
unit-tests the pure helpers (including v1.3 sampleBox/slice/vorticity/
particle seeding against analytic values), tests core marshalling against
a mock module (including live-session/advect layouts), and, when
`docs/aerocore.js` is built, runs the real core (ISA, samples,
panel honest limits (|Cl| small on wing, Cp range, sphere Cp_min ≈ −1.29), LBM smoke (mu, finite force/diag/field), VLM (e ≤ 1), section, fly, and v1.1 direction sensitivity: effective wind toward/away/cross/down/far, VLM lift flip/refusal, core sweep series differing by direction, Level 1 V-squared/rho scaling). v1.3 gates: a core missing the live exports
fails loudly (stale core); `aero_advect` is checked against independent
analytic expectations (uniform field exact displacement, zero field no
motion, outside-box stays, solid-body rotation orbit angle/radius); the
live session is exercised on the pthread build (`docs/aerocore-mt.js`,
required — missing MT build fails): snapshot step advances, snapshot
field differs between steps, pause snapshots are byte-identical with the
step frozen, resume runs to done, finish returns finite force/diag/Cp
with drag +x. Exit 2 means page logic passed but the core was not built
in that environment.
