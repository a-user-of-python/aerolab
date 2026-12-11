# AeroLab

A virtual wind tunnel: import a 3D model (STL/OBJ/PLY/3MF), configure airflow
(including multiple interacting airflow sources), run genuine aerodynamic
analysis, and inspect forces, coefficients, and engineering color maps.

Platforms: native iPad app (Swift/SwiftUI/Metal) and web app, sharing ONE
portable C++17 numerical core (`core/`, C API in `core/include/aerocore.h`).

## Solvers (honestly labelled)
- Level 1: fundamental equations (dynamic pressure, Reynolds, Mach, ISA atmosphere).
- Level 2: 3D panel method (potential flow), vortex-lattice, Prandtl lifting-line,
  thin-airfoil theory, integral boundary-layer approximations, drag buildup.
- Level 3: Lattice-Boltzmann D3Q19 CFD (BGK + Smagorinsky LES subgrid model),
  weakly compressible Navier-Stokes on a Cartesian grid with immersed-boundary
  bounce-back. This is real CFD; it is NOT RANS k-omega/SST — those are
  future/progressive work and are never claimed.

Every result is labelled with its solver and assumptions. All solvers,
sweeps/graphs, colour fields, and Will-It-Fly consume the same effective wind
(environment/freestream plus every airflow source, with spatial weights);
changing an input marks prior outputs stale. Validation against
theory/reference cases lives in `core/tests/` and `VALIDATION.md`; the v1.1
full input-sensitivity audit is in `docs/AUDIT.md`.

## Status
v1.4: flow lines — live CFD particles are now thin lines only (no dots/balls, no fade): core particle system (aero_particles_*) advects through the live snapshot with solid exclusion (lines never enter the model; slide/stuck/respawn at the surface), random upstream spawning, each line makes 3 passes through the domain then despawns and is replaced by a fresh random particle; trail-length control on iPad + web. v1.3: live CFD view — during Level 3 LBM runs, particles advect through the solver's own published snapshot field (core aero_advect RK2), velocity slice plane with live legend, live step/residual/force readouts, pause freezes solver and particles; final field labelled FINAL, no fake playback. v1.2: Files-visible Documents/Models import folder created on launch + in-app Model Library (list/load/rename/delete, refresh on foreground). v1.1: effective-wind/stale-result fix, Files/Open-In import on iPad, panel/LBM/VLM safeguards. Website: https://a-user-of-python.github.io/aerolab/ . CI green is not device verification; the iPad is the final judge.

License: all rights reserved, viewing only (see LICENSE).
