# AeroLab validation report (v1.1)

Measured on the build VM (throttled, ~1.5 shared CPUs) with
`core/tests/validation.cpp` against the production `aerocore` solvers.
40/40 checks pass (28 reference/geometry/import checks from v1.0 plus 12
v1.1 input-sensitivity checks). Numbers below are measured, not target values.

| Case | Measured | Reference | Notes |
|---|---|---|---|
| ISA sea level rho / T / p / a | 1.2250 kg/m3 / 288.15 K / 101325 Pa / 340.29 m/s | 1.225 / 288.15 / 101325 / 340.3 | exact |
| ISA 11 km T / p | 216.65 K / 22632 Pa | 216.65 / 22632 | exact |
| NACA 0012 section cl @5 deg | 0.5483 | thin-airfoil 2*pi*alpha = 0.548 | |
| NACA 0012 cl_alpha | 6.283 /rad | 2*pi = 6.283 | |
| NACA 0012 cd_est @Re 1e6 | 0.00759 | ~0.006-0.008 typical | BL estimate, labelled |
| NACA 4412 alpha_0 / cm_c4 | -4.15 deg / -0.1062 | ~-4.2 / ~-0.10 | thin-airfoil |
| Panel sphere Cp_min | -1.290 | potential flow -1.25 | net force ~0 as required |
| Panel cylinder Cp_min | -2.744 | -3.0 (2D) | finite height 4D raises it |
| VLM AR=8 rect wing Cl_alpha | 4.812 /rad | 2*pi*AR/(AR+2) = 5.027 | -4.3% |
| VLM e (AR=8) | 0.930 | <1 | wake-energy/Fourier fit; v1.0 clamped e at 1.000 |
| Lifting-line taper 0.45 e | 0.975 | ~0.97 | |
| Flat-plate Cf @Re 1e6 | 0.00277 | Schlichting 0.00277 | |
| LBM sphere Cd @Re~1000 nominal | 0.688 | ~0.43-0.47 subcritical | ABOVE reference: D=20 cells, tau clamp caps effective Re ~420, blockage. Coarse-grid deviation, documented; finer grid moves toward reference |
| LBM cylinder Cd @Re~1000 nominal | 1.199 | ~1.0-1.2 | inside reference band |
| Geometry samples | all 6 watertight, 0 degenerate | sphere area pi, vol pi/6 matched | |
| Import round-trips | STL bin/ASCII, OBJ, PLY ASCII/binary, deflated 3MF | volume/area preserved | 3MF mm->m applied |
| Fly: model plane / brick | verdict 2 (L/W 1.96, stall 7.06 m/s) / verdict 1 (L/W 0.005) | sane | |

## End-to-end demo (sample aircraft, span 1.6 m, 15 m/s)
- Panel @5 deg: 3996 panels, Cp in [-7.04, 0.99], Cl=-0.082, Cd_press=-0.017.
  Panel method has NO wake/Kutta condition: wing lift ~0 by construction.
  Use VLM/section for lift. This limitation is labelled in both UIs.
- VLM sweep -2..12 deg: Cl -0.167 -> 1.024, Cd_tot 0.0131 -> 0.0535.
  Span efficiency is now wake-energy based (e=0.968 tapered test wing,
  0.930 AR=8 rectangle), never clamped at exactly 1.000.
- LBM quick coarse grid: Cd=0.572 (qualitative voxel resolution, labelled).
- Drag buildup total Cd=0.0255. Fly verdict 2: L/W 1.90, stall 7.39 m/s,
  glide ratio 23.0, sink 0.65 m/s.

## v1.1 sensitivity checks (host core)

| Case | Measured | Expected |
|---|---|---|
| Effective wind, env 25 m/s @4 deg + 20 m/s source toward / away | 45.0 / 5.2 m/s | toward much faster; far source weight 0.0000 |
| Wind validity flags | reversed=3, crosswind=4 | reversed+outside-linear / strong-crosswind bits |
| VLM Cl head / reversed / above / below | +0.326 / -0.323 / -1.931 / +1.849 | lift flips reversed and from above |
| VLM pure crosswind | refused (rc=2) | singular wake labelled, no headwind numbers |
| VLM lift scaling | x4.00 at 2x speed, x0.50 at half density | V^2 and rho scaling |
| Core sweep Cl at +5 deg offset, source toward / away / down | +0.594 / +2.084 / -2.637 | graph series distinct; down negative |
| Level 1 q/lift at 2x speed | ratio 4.000 | exact V^2 |
| Section / lifting-line / drag buildup | cl +0.666/-0.211; LL Cl +0.340/-0.340; Cd tot 0.0067->0.0572 | sign/magnitude response |
| Panel Cp head vs crosswind | max Cp diff 1.185, residual 6.6e-15 | direction-sensitive, converged |
| Panel flow normal to thin wing | refused (rc=2) | no garbage Cp presented |
| LBM local jet +x / -x on sphere | Fx +7.4 / -7.4 N | sign flips, sane magnitude (v1.0 overlapping jet: 4409 N) |

Full control-by-control audit: `docs/AUDIT.md`.

## Honest limitations
- LBM: weakly compressible (lattice Mach ~0.12), BGK + Smagorinsky LES, no wall
  model; tau clamp lowers effective Re at coarse resolution; local airflow
  sources are an imposed-velocity fan model (mass not locally conserved).
  NOT RANS k-epsilon/k-omega/SST; those remain future work, never claimed.
- Panel: incompressible potential flow, no wake/Kutta, no separation.
  Residual/Cp gates refuse configurations the method cannot represent.
- Effective-wind superposition at the model centre idealizes Level 1/2,
  sweeps, and fly checks; LBM resolves source interaction spatially.
- Linear VLM/lifting-line/section methods do not model stall; reversed,
  crosswind, and outside-linear-range cases are flagged or refused.
- Section cd/stall/separation: engineering estimates (Thwaites/Head), labelled.
- STEP import unsupported in v1.1 (needs CAD kernel conversion pipeline).
- 3MF build-item transforms/component refs not applied; PLY big-endian rejected.
- CI green is not device verification; the iPad is the final judge.
