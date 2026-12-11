# AeroLab core

Portable C++17 numerical core behind the pinned C API in
`include/aerocore.h`. One physics engine for the iPad app, the web build,
and host tests. No UI dependencies, no filesystem access; threading via
`std::thread` with a single-thread fallback under `__EMSCRIPTEN__`.

## Conventions

- SI units everywhere.
- Object frame for procedural samples: **+X aft** (cruise airflow
  direction), **+Y up**, **+Z starboard**. Wind vectors are the velocity of
  the air relative to the object, in the object frame. Forces are exerted
  by the air on the object; moments are about the mesh centroid (volume
  centroid for closed meshes, area centroid otherwise).
- `aero_lbm`'s `viscosity` argument is **dynamic** viscosity (Pa·s);
  kinematic viscosity is `viscosity / rho`.
- LBM `field_out` layout: index `((z*ny + y)*nx + x)*4`, components
  `u, v, w, p` in object frame, SI units, pressure as gauge pressure.
- Return codes: panel/VLM/section/etc. `0` success, nonzero on bad input
  or singular system (see `aero_last_error()`). LBM additionally returns
  `2` on divergence and `3` on progress-callback cancellation.

## Geometry (`src/geometry.cpp`)

- Loaders: STL (binary + ASCII), OBJ (polygon faces fan-triangulated,
  negative indices supported), PLY (ASCII + binary little-endian; big-endian
  is rejected), 3MF (zip container with stored or deflated entries — the
  inflate implementation is original, in-tree, ~150 lines; model units are
  converted to meters, defaulting to millimeters per the 3MF spec).
  3MF build-item transforms and component references are **not** applied;
  all `<vertex>`/`<triangle>` elements in the model file are merged.
- Vertices are welded on load (1e-7 m quantization).
- Stats: bounding box, surface area, signed volume (0 if open), centroid,
  connected components (union-find over shared vertices), degenerate
  triangles, non-manifold edges (>2 triangles), boundary edges (1
  triangle), watertight flag. Note overlapping closed shells (e.g. the
  aircraft sample's wing through fuselage) report watertight with
  components > 1; intersections are not booleaned.
- Procedural samples, all watertight with outward normals:
  `wing` (tapered NACA0012, span = scale, root chord scale/6, tip half
  root), `aircraft` (wing + fuselage tube + horizontal/vertical tails,
  span = scale), `sphere` (diameter = scale), `cylinder` (axis Y,
  diameter = scale, height 4·scale so mid-height pressure approaches the
  2D value), `cube` (side = scale, subdivided faces), `airfoil`
  (extruded NACA0012, chord = scale, span 0.6·scale).

## Level 1

- `aero_isa`: ISA troposphere (lapse −6.5 K/km) + isothermal stratosphere
  to 20 km; Sutherland viscosity.
- `aero_basic`: dynamic pressure, Reynolds, Mach, lift/drag from given
  coefficients.

## Level 2 (`src/aero.cpp`)

- **Panel method** (`aero_panel`): constant-strength source panels on the
  mesh triangles, Neumann boundary condition (Hess & Smith style,
  source-only variant). The triangular-panel influence is analytic:
  normal component from the signed solid angle, tangential components
  from exact edge line integrals. Up to 2600 panels: dense Gaussian
  elimination with partial pivoting. Above that: Jacobi-preconditioned
  restarted GMRES, matrix-free, with a point-source approximation for far panels
  (distance > 6 panel radii); meshes over 6000 triangles are first
  grid-clustered by centroid and normal bucket (area/centroid/normal
  preserved, equivalent equilateral panel shape) — clustering degrades
  Cp accuracy on thin bodies, so prefer meshes under ~6000 triangles.
  Matrix fill, matvecs, and velocity evaluation are multithreaded.
  v1.1 adds hard quality gates: excessive boundary-condition residual or
  singular Cp (for example flow normal to a thin wing) returns an error
  instead of silently presenting garbage pressures.
  **Limitation (important): there is no wake or Kutta condition**, so pure
  potential flow around a closed wing gives near-zero lift at incidence —
  that is the correct answer for the model as posed, but it means panel
  `Cl` for lifting wings is not meaningful. Use the VLM/section tools for
  lift; the panel method is validated for surface Cp and forces on
  non-lifting bodies (sphere Cp_min ≈ −1.25, cylinder Cp_min ≈ −3 in the
  validation suite) and for fuselage-style bodies.
- **Effective wind** (`aero_effective_wind`, `aero_wind_angles`):
  superposes freestream/environment wind and every airflow source at the
  model centre (global full weight; local weight 1 inside radius, Gaussian
  falloff outside), and reports speed/effective AoA/sideslip/validity flags.
  This is the single wind definition consumed by Level 1/2, sweeps, graphs,
  and fly checks in both UIs.
- **VLM** (`aero_vlm`, `aero_vlm_wind`): horseshoe vortices (bound segment at panel
  quarter-chord, control point at three-quarter chord, trailing legs
  aligned with the freestream). The wind-vector form accepts reversed,
  cross, and vertical flow, returns the full force vector, and refuses
  singular pure-crosswind geometry. Forces by Kutta–Joukowski; induced drag
  and span efficiency from wake-energy/Fourier circulation fit (e < 1 by
  construction); spanwise cl, root-bending proxy, mean downwash angle, and
  Cl_alpha by finite difference. Incompressible, thin-wing assumptions; no
  stall modelling.
- **Sweeps** (`aero_sweep`): the exact graph-data path for both UIs. Mode 0
  rotates the current effective wind by AoA offsets; mode 1 scales it to
  requested speeds while keeping direction. Invalid points are NaN markers
  for UIs to omit/count.
- **Lifting line** (`aero_lifting_line`): Prandtl Fourier collocation
  (odd harmonics), symmetric section (zero-lift angle 0), given section
  cl_alpha. Returns Cl, Cdi, e, Cl_alpha, mean induced angle, AR.
- **Section** (`aero_section`): NACA 4-digit thin-airfoil theory
  (numerical camber-line integration for cl, cm_c/4, zero-lift angle;
  cl_alpha = 2π/rad) plus a boundary-layer **estimate**: Thwaites laminar
  integration over a modelled suction-peak edge-velocity distribution,
  Michel transition criterion, Head entrainment turbulent integration,
  Squire–Young profile drag from TE momentum thickness (both surfaces).
  Stall angle is an empirical estimate (thickness/Re based), labelled as
  such; separation is reported only if the turbulent layer separates
  (a reattaching laminar bubble is not flagged). This is not a coupled
  viscous–inviscid solver and does not model stall lift loss — cl keeps
  following thin-airfoil theory past the estimated stall angle, so
  callers should treat results beyond `stall_alpha_est` as invalid.
- **Drag buildup** (`aero_drag_buildup`): Schlichting turbulent flat-plate
  Cf (laminar 1.328/√Re below 5·10⁵), form-factor parasite drag, induced
  drag Cl²/(π·AR·e).

## Level 3 LBM (`src/lbm.cpp`)

D3Q19 regularized BGK lattice Boltzmann with Smagorinsky LES (Cs = 0.07, tau_eff from
the non-equilibrium stress). Weakly compressible: lattice reference speed
0.07 (Mach ≈ 0.12), so density variations of order Mach² are present in
the solution — this is not an incompressible RANS solver and there is no
wall model; near-wall resolution is whatever the grid gives (Bouzidi interpolated bounce-back
on voxelized solid, momentum-exchange force/moment).

- Voxelization by per-component ray casting along +X (overlapping
  components union correctly).
- Sources: a global source (radius ≤ 0) imposes an equilibrium inlet on
  the upwind face, zero-gradient outflow opposite, and far-field
  equilibrium on side faces — or slip walls on a side face the solid
  touches (so a span-filling cylinder behaves as a 2D tunnel section).
  Multiple global sources sum their inlet velocity vectors. A local
  source relaxes fluid velocity toward the source velocity at a finite
  rate inside its sphere (density preserved), with forcing suppressed
  inside the expanded mesh bounding box so an overlapping jet cannot act
  as an infinite momentum source inside the body. It remains a
  fan/momentum-source model that does not conserve mass locally. All
  sources act in one field and interact through the solve.
- Viscosity maps to tau via the lattice scaling; **tau is clamped to
  ≥ 0.51** for BGK stability. At high nominal Reynolds number on a coarse
  grid the clamp raises the effective viscosity (effective Re below
  nominal) and the LES term carries the unresolved stress. Reported
  Cd/Cl are measured from the actual simulated force (averaged over the
  last fifth of the run), so they reflect the effective behaviour.
- Residual is the relative change of window-averaged force; divergence
  (NaN or lattice speed > 0.45) sets `diag[5]` and stops the run.
  Progress callback fires every 50 steps and can cancel.
- `cp_out` samples pressure from the nearest fluid cell to each triangle
  centroid.
- Multithreaded collide/stream over z-slabs with a persistent thread
  pool (single-thread under Emscripten). Cells are assumed roughly cubic;
  the mean spacing is used for force/viscosity scaling.

Validation targets (see `tests/validation.cpp` for measured numbers):
sphere Cd at Re ≈ 1000 in the 0.43–0.6 band and cylinder Cd ≈ 1.0–1.2 on
modest grids (96×72×72 / 112×64×112, ~2000 steps). Measured on the
development VM: sphere Cd = 0.688, cylinder Cd = 1.199. The sphere value
is above the reference band — at 20 cells across the diameter the tau
clamp (≥ 0.51) caps the effective Reynolds number near 420, and domain
blockage adds drag; finer grids move it toward the reference. The suite
prints what was actually measured and flags out-of-band results as CHECK
rather than hiding them.

## Rigid body + fly analysis

- `aero_rigid_step`: semi-implicit Euler translation, body-frame Euler
  equations with gyroscopic term, quaternion integration with
  renormalization.
- `aero_fly`: verdict codes per the header. Lift/stability/thrust are
  checked in that order; missing thrust or stability data yields
  "additional analysis" (5) rather than a guess. Stall/min-level speed
  from cl_max; glide ratio cl/cd; sink rate from the glide geometry.

## Build & test

```sh
./build.sh          # host build (clang++ -O3) + run validation
./build.sh demo     # end-to-end demo numbers
```

or CMake (`cmake -B build && cmake --build build`). The core also
compiles with `clang++ -std=c++17 -O2 -pthread -Wall -Wextra` with no
warnings, for iOS (no platform headers; `std::thread` only), and for
wasm32/Emscripten (threading guarded, no filesystem use).
