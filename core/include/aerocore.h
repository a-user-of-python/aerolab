// AeroLab shared numerical core — C API. One physics engine for iPad, web, host tests.
// All SI units. Wind vector = velocity of air relative to object, in object frame (m/s).
// Forces are force exerted BY air ON object (N). Moments about mesh centroid (N*m).
// Frame: +X aft, +Y up, +Z starboard/span. Wind at AoA a: V*(cos a, sin a, 0).
// aero_lbm viscosity argument is DYNAMIC viscosity mu (Pa*s).
// LBM field_out layout: index ((z*ny)+y)*nx+x, 4 floats per cell (u,v,w,p).
#ifndef AEROCORE_H
#define AEROCORE_H
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif

const char* aero_version(void);
const char* aero_last_error(void);

// ISA standard atmosphere. out[6] = rho(kg/m3), T(K), p(Pa), mu(Pa*s), a(m/s), nu(m2/s)
void aero_isa(double altitude_m, double out[6]);
// Basic quantities. out[5] = q(Pa), Re, Mach, drag(N), lift(N) given Cd,Cl,ref area,ref length
void aero_basic(double rho,double speed,double mu,double sound,double ref_area,double ref_len,
                double cd,double cl,double out[5]);

// Mesh handle management. format: "stl","obj","ply","3mf". Returns handle >=0 or -1.
int  aero_mesh_load(const char* format, const unsigned char* data, size_t len);
// Procedural samples: "wing" (tapered NACA0012 wing), "aircraft" (wing+fuselage+tail),
// "sphere","cylinder","cube","airfoil" (extruded NACA0012). scale = characteristic size (m).
int  aero_mesh_sample(const char* kind, double scale);
void aero_mesh_free(int h);
int  aero_mesh_vertex_count(int h);
int  aero_mesh_triangle_count(int h);
// Copies positions (3*vc floats) and indices (3*tc uint32). Either pointer may be NULL.
void aero_mesh_copy(int h, float* positions, unsigned int* indices);
// stats[16]: minx,miny,minz,maxx,maxy,maxz, surface_area, volume(signed,0 if open),
// centroid xyz, components, degenerate_tris, nonmanifold_edges, boundary_edges, watertight(0/1)
void aero_mesh_stats(int h, double stats[16]);

// 3D constant-strength source/doublet panel method (incompressible potential flow).
// cp_out: per-triangle Cp (tc doubles, may be NULL). diag[4]: panels used, Cl, Cd(pressure), residual.
// ref_area for coefficients. Returns 0 on success.
int aero_panel(int h, double vx,double vy,double vz, double rho, double ref_area,
               double* cp_out, double force[3], double moment[3], double diag[4]);

// Vortex-lattice wing analysis. Wing defined parametrically (also used for sweeps).
// out[10]: Cl, Cdi, Cd_total_est, lift N, drag N, span efficiency e, root bending proxy,
//          downwash angle deg at wing, Cl_alpha per rad, aspect ratio
// spanwise_cl: n_span doubles (may be NULL).
int aero_vlm(double span,double root_chord,double tip_chord,double sweep_deg,double dihedral_deg,
             double alpha_deg,double speed,double rho,double cd_profile,
             int n_span,int n_chord,double* spanwise_cl,double out[10]);

// Prandtl lifting-line (elliptic/general via Fourier, taper input). out[6]: Cl,Cdi,e,Cl_alpha,alpha_i_deg,AR
int aero_lifting_line(double span,double root_chord,double tip_chord,double alpha_deg,
                      double cl_alpha_section,double out[6]);

// Thin airfoil + boundary layer section analysis (NACA 4-digit).
// out[10]: cl, cd_est, cm_c4, alpha_zero_lift_deg, cl_alpha_per_rad, transition_x/c,
//          theta_te/c, H_te, separation_x/c (-1 none), stall_alpha_est_deg
int aero_section(const char* naca4, double alpha_deg, double reynolds, double out[10]);

// Skin-friction / component drag buildup.
// out[6]: Cf, parasite Cd, pressure Cd est, induced Cd, total Cd, friction drag N
int aero_drag_buildup(double reynolds,double wetted_area,double ref_area,double form_factor,
                      double cl,double aspect_ratio,double efficiency,double q,double out[6]);

// Lattice-Boltzmann D3Q19 CFD. Grid nx,ny,nz cells over domain box (meters) centered on mesh centroid.
// sources: n_sources * 8 doubles: cx,cy,cz (center, m, object frame), dirx,diry,dirz (unit), speed, radius(m;<=0 = global inlet)
// diag[8]: steps done, residual, Cd, Cl, max velocity, diverged(0/1), solid cells, mean density
// field_out: optional (nx*ny*nz*4 floats: u,v,w,p) in object frame; caller allocates. May be NULL.
// cp_out: optional per-triangle Cp sampled from near-surface pressure. May be NULL.
// progress_cb may be NULL; return nonzero from it to cancel.
typedef int (*aero_progress_cb)(double fraction, double residual, void* user);
int aero_lbm(int h, int nx,int ny,int nz, double domain_x,double domain_y,double domain_z,
             double rho,double viscosity,double ref_area,int steps,
             const double* sources,int n_sources,
             double force[3], double moment[3], double diag[8],
             float* field_out, double* cp_out,
             aero_progress_cb progress_cb, void* user);

// Effective relative wind at the model centre: environment wind plus every
// airflow source's contribution. Global sources (radius<=0) contribute their
// full velocity vector; local sources contribute with a spatial weight that
// is 1 inside their radius and falls off Gaussianly outside it, so a jet
// aimed at the model drives Level 1/2/sweeps/graphs, a jet aimed away or
// positioned far away does not, and reversing a source reverses its effect.
// This is an idealized superposition at the model centre, labelled as such
// in the UIs; the LBM solver resolves the spatial interaction instead.
// sources: n_sources * 8 doubles, same records as aero_lbm.
// weights_out: optional per-source weight actually applied (may be NULL).
void aero_effective_wind(const double env_wind[3], const double* sources, int n_sources,
                         const double centroid[3], double out_wind[3], double* weights_out);

// Decompose a relative-wind vector. out[6]: speed, effective AoA deg
// (atan2(vy,vx), -180..180), sideslip beta deg (asin(vz/speed)),
// in-plane speed sqrt(vx^2+vy^2), validity flags, dynamic-pressure factor
// (speed^2). Flags: 1 = flow from behind (vx<0, reversed), 2 = |AoA|>15 deg
// (outside linear attached-flow range), 4 = |beta|>30 deg (strong crosswind),
// 8 = near-zero speed. Solvers that assume attached flow from ahead must
// label results when flags 1/2/4 are set; they must never silently return
// the headwind numbers.
void aero_wind_angles(const double wind[3], double out[6]);

// Vortex-lattice wing analysis for an arbitrary relative-wind vector
// (object frame). Same out[10] layout as aero_vlm; lift/drag are decomposed
// on wind axes (drag along wind, lift perpendicular in the +Y sense), and
// force[3] receives the full Kutta-Joukowski force vector including side
// force. Reversed/cross/vertical winds produce physically signed results;
// validity labelling is via aero_wind_angles flags.
int aero_vlm_wind(double span,double root_chord,double tip_chord,double sweep_deg,double dihedral_deg,
                  double vx,double vy,double vz,double rho,double cd_profile,
                  int n_span,int n_chord,double* spanwise_cl,double out[10],double force[3]);

// Sweep series exactly as plotted by the UIs (single core implementation so
// graphs can never diverge from the solvers). wing[6]: span, root_chord,
// tip_chord, sweep_deg, dihedral_deg, cd_profile. base_wind is the current
// effective relative wind: mode 0 rotates it about the span (Z) axis by each
// x (AoA offset, degrees); mode 1 scales it to each x (speed, m/s) keeping
// direction. Cd = VLM induced + section profile drag when the section solve
// is in its valid range, else induced + cd_profile.
// out: n * 7 doubles per point: x, Cl, Cd, L/D, lift N, drag N, q Pa.
int aero_sweep(const double wing[6], const char* naca4, double rho, double mu,
               const double base_wind[3], int mode, const double* xs, int n, double* out);

// 6-DOF rigid body step. state[13]: pos xyz, vel xyz, quat wxyz, angvel xyz (body frame)
// force_world[3], torque_body[3], mass, inertia diag[3], dt. Integrates in place (RK4 for rotation approx: semi-implicit).
void aero_rigid_step(double state[13], const double force_world[3], const double torque_body[3],
                     double mass, const double inertia[3], double dt);

// "Will this object fly?" in[12]: mass, wing_area, rho, speed, cl, cd, cl_max, thrust_available,
//   cg_x_from_le, mac, neutral_point_x_from_le, prop_efficiency
// out[12]: verdict code (0 insufficient info,1 insufficient lift,2 potentially capable,
//   3 adequate lift insufficient thrust,4 potentially unstable,5 additional analysis),
//   lift N, weight N, lift/weight, min level speed, stall speed, drag N, thrust required N,
//   power required W, glide ratio, glide angle deg, sink rate m/s
void aero_fly(const double in[12], double out[12]);

// ---- Live LBM session (v1.3): watch Level 3 CFD actually running ----
// Same solver, geometry/domain/source params and numerics as aero_lbm, but
// stepping runs on a core-owned thread and the caller pulls snapshots of the
// real solver state. There is no decorative/interpolated animation: every
// snapshot field is copied from the distributions at the reported step, and
// the reported force is the momentum-exchange force of those same
// distributions. Setup (voxelization etc.) runs synchronously in
// aero_lbm_live_start; the mesh and sources are copied, so the caller may
// free the mesh handle once start returns. Returns session id >=0, or -1 on
// bad inputs / if the solver thread cannot be spawned.
int aero_lbm_live_start(int h, int nx,int ny,int nz,
                        double domain_x,double domain_y,double domain_z,
                        double rho,double viscosity,double ref_area,int steps,
                        const double* sources,int n_sources);
// Snapshot grid dims (each <=64, point-sampled from the solver grid: each
// snapshot cell holds the actual macroscopic values of the solver cell at
// its centre, solid cells zero) + domain box. box[6]: minx,miny,minz,
// maxx,maxy,maxz (object frame, meters, centered on mesh centroid).
// Either output pointer may be NULL. Returns 0 ok, -1 bad id.
int aero_lbm_live_dims(int id, int dims[3], double box[6]);
// Copy latest published snapshot into field_out (dims product *4 floats:
// u,v,w,p, layout ((z*ny)+y)*nx+x, object frame m/s + Pa gauge; may be NULL
// to poll info only). Thread-safe double buffer; never blocks the solver
// beyond a pointer swap. The solver publishes at most every ~50 ms of wall
// time, plus the step-0 initial condition before start returns, one when
// pausing (so the frozen snapshot is the state at the frozen step), and a
// final snapshot when it stops. info[10] (may be NULL): step, steps_total,
// residual, force_x, force_y, force_z (N, instantaneous at that step),
// max_velocity (m/s, over snapshot fluid cells), state (0 running,
// 1 paused, 2 done, 3 cancelled, 4 diverged; current session state, all
// other fields are from the publish), mean_density (lattice units, over
// snapshot fluid cells), snapshot_seq (increments every publish).
// Returns 0 ok, -1 bad id.
int aero_lbm_live_snapshot(int id, float* field_out, double info[10]);
// As aero_lbm_live_snapshot, plus a solid mask for particle exclusion:
// solid_out (dims[0]*dims[1]*dims[2] bytes, same ((z*ny)+y)*nx+x layout;
// may be NULL) receives 1 for a snapshot cell if ANY solver cell in that
// snapshot cell's downsample block is solid, else 0. This is deliberately
// conservative: a snapshot cell only partly covered by the body still
// counts as solid, so the mask body can be up to one snapshot cell thicker
// than the voxelized body on each side (never thinner). The mask is static
// geometry: identical for every snapshot of a session. field_out and info
// behave exactly as in aero_lbm_live_snapshot (either may be NULL).
// Returns 0 ok, -1 bad id.
int aero_lbm_live_snapshot2(int id, float* field_out, unsigned char* solid_out,
                            double info[10]);
// Pause/resume stepping. Pause blocks until the solver has parked between
// steps (or finished); while paused the step is frozen and repeated
// snapshots are byte-identical. Resume is non-blocking.
// Returns 0 ok, -1 bad id.
int aero_lbm_live_pause(int id, int pause);   // 1 pause, 0 resume
// Request cancellation (non-blocking; wakes a paused solver). The solver
// stops between steps, publishes a final snapshot with state 3, and the
// thread exits; collect results with aero_lbm_live_finish.
// Returns 0 ok, -1 bad id.
int aero_lbm_live_cancel(int id);
// Join the solver thread (resuming it first if paused, so call cancel
// before finish to stop early), write final force/moment/diag (same layouts
// and averaging semantics as aero_lbm; any of the three may be NULL) and
// optional per-triangle cp_out (may be NULL). Frees the session; the id is
// invalid afterwards, so pull the final snapshot before calling finish.
// Returns 0 ok, 2 diverged, 3 cancelled, -1 bad id.
int aero_lbm_live_finish(int id, double force[3], double moment[3], double diag[8], double* cp_out);

// Advect particles through a snapshot field: RK2 (midpoint), trilinear
// interpolation of u,v,w (samples sit at snapshot cell centres; coordinates
// clamp at the box faces). particles: n*3 floats xyz in/out (object frame
// m). dt seconds (display-scaled by caller; field is real m/s, so motion
// direction and speed ratios are the field's). A particle outside the box,
// or whose interpolated velocity is near-zero (<1e-9 m/s, e.g. inside the
// solid), stays put; if the midpoint lands outside the box an Euler step
// with the starting velocity is taken instead (so it leaves and the caller
// can reseed), and if the midpoint velocity is near-zero the particle
// stays (it does not penetrate the solid). Returns count moved, -1 on bad
// inputs.
int aero_advect(const float* field, const int dims[3], const double box[6],
                float* particles, int n, double dt);

// ---- Particle trails (v1.4): shared core particle system ----
// Tracer particles with line trails through a snapshot field, so iOS and
// web render identical motion. Field layout/interpolation conventions are
// aero_advect's: dims[3] cells over box[6] (min xyz, max xyz), 4 floats per
// cell (u,v,w,p), samples at cell centres, trilinear interpolation, RK2
// (midpoint) advection. dt is display-seconds (caller scales); the field
// is real m/s, so directions and speed ratios are the field's.
//
// Lifetime is counted in passes, and trails do NOT fade: every trail
// vertex carries alpha exactly 1.0. Each particle makes 3 passes through
// the domain (its initial pass plus 2 more). A pass completes when the
// particle exits the box (any face counts). If passes remain, it respawns
// at a fresh uniformly random point in the upstream slab (the 3%-8% of
// domain extent nearest the inflow side along wind_dir, random across the
// full cross-section, no grid lanes) and starts the next pass. After the
// 3rd pass exits, the particle despawns and is replaced by a fresh
// particle spawned uniformly at random through the domain volume (like
// the initial spawn) with passes reset to 3 and a randomized age stagger.
// Particle count is constant. Every (re)spawn clears the trail, so no
// line segment ever connects two lives or two passes. A respawned
// particle does not advect further during the step that respawned it; its
// trail that step is the single spawn point.
//
// Fallback despawn (generous limits, meant to be rare): a particle whose
// age exceeds max_age (when max_age > 0), or that has been stuck for
// ~1.5 display-seconds (pressed against the solid with no tangential
// progress, or in near-zero velocity), despawns and is replaced fresh
// exactly as after a 3rd pass. Pass respawns reset age to 0; initial and
// replacement spawns start at a random age in [0, max_age) when
// max_age > 0 (a random stagger up to 10 s when max_age <= 0, so enabling
// a limit later still desyncs them).
//
// Solid exclusion: when solid is non-NULL (dims product bytes, 1 = solid,
// e.g. from aero_lbm_live_snapshot2), advection substeps so no substep
// moves more than ~0.4 snapshot cell (substep count capped per particle
// per call, so an extreme dt*speed stops advancing rather than tunnelling),
// and a candidate position inside a
// solid cell (by containing cell), or whose straight substep segment
// crosses one, is never accepted. On collision the displacement is
// projected onto the tangent plane estimated from the solid-mask gradient
// and retried once (slide along the surface); if that still lands in
// solid or makes negligible progress, the particle stays at its last
// fluid position and accumulates stuck time (see fallback above).
// Particle positions and trail vertices are therefore never inside a
// solid cell, and spawn points inside solid are rejection-sampled away.
// (A rendered trail segment is the straight chord between two step
// positions; keep dt small enough that one step moves ~a cell or less
// and the chord hugs the surface the particle slid around.)
// solid == NULL means NO exclusion (particles follow the field through
// wherever it points); pass the mask whenever the field has a body in it.
//
// Create n particles (1..20000) each keeping trail_len history points
// (2..128). seed drives a splitmix64 RNG: same seed + same call sequence
// reproduces the same spawns; different seeds give different spawn sets;
// seed 0 selects a fixed default seed (still reproducible). Particles
// start unspawned: before the first aero_particles_step with dt > 0,
// positions read (0,0,0) and trails are empty. The first such step spawns
// them uniformly at random through the domain volume (not just the
// inlet) with randomized ages, then advects them. Returns id >= 0, or -1
// on bad inputs. Ids are never reused.
int aero_particles_create(int n, int trail_len, unsigned long long seed);
// Advance all particles by dt display-seconds through field. wind_dir is
// the effective wind direction (need not be unit; NULL or a zero vector
// means +X) and only chooses the upstream respawn slab. max_age <= 0
// means no age limit. One trail point (position + speed there) is
// recorded per particle per call when dt > 0. dt == 0 is a strict no-op
// (paused): positions and trails are byte-identical across such calls,
// and unspawned particles stay unspawned. Returns 0 ok, -1 on bad inputs
// (bad id, NULL field/dims/box, non-positive dims or box extent, dt < 0
// or non-finite, non-finite wind_dir/max_age). Calls on one id must be
// serialized by the caller (different ids are independent).
int aero_particles_step(int id, const float* field, const unsigned char* solid,
                        const int dims[3], const double box[6],
                        const double wind_dir[3], double dt, double max_age);
// Write trail line segments into verts_out: vertex pairs (segment start,
// segment end) between consecutive recorded points of the same particle
// pass, particles in index order, each segment oldest-to-newest within a
// particle. 5 floats per vertex: x, y, z, speed (m/s at record time),
// alpha (always exactly 1.0; trails do not fade). There is no head/tail
// marker vertex: segments only. Returns the number of vertices written
// (always even), capped at max_verts by truncating whole segments.
// verts_out == NULL returns the full vertex count that would be written
// (max_verts ignored), for sizing a buffer. Returns -1 on bad id or
// max_verts < 0.
int aero_particles_trails(int id, float* verts_out, int max_verts);
// Write current particle positions (3 floats xyz per particle, index
// order) into pos_out, at most max_n particles. pos_out == NULL returns
// the particle count (max_n ignored). Returns particles written, or -1
// on bad id or max_n < 0.
int aero_particles_positions(int id, float* pos_out, int max_n);
// Free a particle system. Bad/already-freed ids are a no-op.
void aero_particles_free(int id);

#ifdef __cplusplus
}
#endif
#endif
