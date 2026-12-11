// AeroLab core: D3Q19 lattice-Boltzmann CFD (BGK + Smagorinsky LES).
//
// Model summary (see core/README.md for full discussion):
//  - Weakly compressible LBM; lattice reference speed 0.07 (Mach ~0.12).
//  - Bouzidi linear interpolated bounce-back on voxelized solid
//    (wall distance fraction per boundary link from ray-triangle hits),
//    momentum-exchange forces (incoming + reflected distributions).
//  - Global source (radius<=0): equilibrium inlet on the upwind face(s),
//    zero-gradient outlet opposite, far-field equilibrium on side faces
//    (slip instead if the solid touches that face, e.g. a span-filling
//    cylinder, which then behaves as a 2D tunnel section).
//  - Local sources: velocity imposed as equilibrium in cells inside the
//    source sphere each step (a momentum source / fan model; it does not
//    conserve mass locally and is documented as such). Multiple sources act
//    in the same field and interact through the flow solve.
//  - tau is clamped to >= 0.51 for BGK stability; when the physical
//    viscosity would give a smaller tau, the effective Reynolds number is
//    lower than nominal and the Smagorinsky term covers unresolved stress.
//    Reported Cd/Cl are measured from the actual simulated force, so they
//    reflect the effective (clamped) behaviour, not the nominal Re.
//  - viscosity argument is dynamic viscosity (Pa*s); nu = viscosity / rho.
//  - aero_lbm and the live session API (aero_lbm_live_*) share this one
//    solver object/stepper; live snapshots are copied from the actual
//    distributions at the reported step (no decorative animation).
#include "internal.h"
#include "aerocore.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <thread>

using namespace aero;

namespace {
// D3Q19 velocities, weights, opposites.
const int CX[19] = {0, 1,-1, 0, 0, 0, 0, 1,-1, 1,-1, 1,-1, 1,-1, 0, 0, 0, 0};
const int CY[19] = {0, 0, 0, 1,-1, 0, 0, 1,-1,-1, 1, 0, 0, 0, 0, 1,-1, 1,-1};
const int CZ[19] = {0, 0, 0, 0, 0, 1,-1, 0, 0, 0, 0, 1,-1,-1, 1, 1,-1,-1, 1};
const double W[19] = {1.0/3,
    1.0/18,1.0/18,1.0/18,1.0/18,1.0/18,1.0/18,
    1.0/36,1.0/36,1.0/36,1.0/36,1.0/36,1.0/36,1.0/36,1.0/36,1.0/36,1.0/36,1.0/36,1.0/36};
const int OPP[19] = {0, 2,1, 4,3, 6,5, 8,7, 10,9, 12,11, 14,13, 16,15, 18,17};
const float WF[19] = {1.0f/3, 1.0f/18,1.0f/18,1.0f/18,1.0f/18,1.0f/18,1.0f/18,
    1.0f/36,1.0f/36,1.0f/36,1.0f/36,1.0f/36,1.0f/36,1.0f/36,1.0f/36,1.0f/36,1.0f/36,1.0f/36,1.0f/36};
const float CXF[19] = {0,1,-1,0,0,0,0,1,-1,1,-1,1,-1,1,-1,0,0,0,0};
const float CYF[19] = {0,0,0,1,-1,0,0,1,-1,-1,1,0,0,0,0,1,-1,1,-1};
const float CZF[19] = {0,0,0,0,0,1,-1,0,0,0,0,1,-1,-1,1,1,-1,-1,1};

inline double feq_q(int q, double rho, double ux, double uy, double uz) {
    double cu = CX[q] * ux + CY[q] * uy + CZ[q] * uz;
    double u2 = ux * ux + uy * uy + uz * uz;
    return W[q] * rho * (1.0 + 3.0 * cu + 4.5 * cu * cu - 1.5 * u2);
}


#ifndef __EMSCRIPTEN__
// Persistent thread pool: spawning threads every LBM step would dominate.
// Workers each own a fixed z-slab; run() is a barrier-synchronized dispatch.
struct SlabPool {
    std::vector<std::thread> workers;
    std::mutex mu;
    std::condition_variable cv_start, cv_done;
    std::function<void(int, int)> job;
    int nz = 0, chunk = 0, done_count = 0, generation = 0;
    bool stop = false;
    explicit SlabPool(unsigned nthreads) {
        for (unsigned t = 0; t < nthreads; t++) {
            workers.emplace_back([this, t] {
                int seen_gen = 0;
                while (true) {
                    std::function<void(int, int)> local_job;
                    int z0, z1;
                    {
                        std::unique_lock<std::mutex> lk(mu);
                        cv_start.wait(lk, [&] { return stop || generation != seen_gen; });
                        if (stop) return;
                        seen_gen = generation;
                        local_job = job;
                        z0 = (int)t * chunk;
                        z1 = std::min(nz, z0 + chunk);
                    }
                    if (z0 < z1) local_job(z0, z1);
                    {
                        std::lock_guard<std::mutex> lk(mu);
                        if (++done_count == (int)workers.size()) cv_done.notify_one();
                    }
                }
            });
        }
    }
    void run(std::function<void(int, int)> j, int nz_) {
        {
            std::lock_guard<std::mutex> lk(mu);
            job = std::move(j);
            nz = nz_;
            chunk = (nz + (int)workers.size() - 1) / (int)workers.size();
            done_count = 0;
            generation++;
        }
        cv_start.notify_all();
        std::unique_lock<std::mutex> lk(mu);
        cv_done.wait(lk, [&] { return done_count == (int)workers.size(); });
    }
    ~SlabPool() {
        {
            std::lock_guard<std::mutex> lk(mu);
            stop = true;
        }
        cv_start.notify_all();
        for (auto& t : workers) t.join();
    }
};
#endif

struct Source { Vec3 center, dir; double speed = 0, radius = 0; };
struct BoundaryLink { int cell; int dir; Vec3 r; }; // r = cell center - centroid (m)

// ---------------------------------------------------------------------------
// Solver session object: all state for one LBM run. aero_lbm drives it
// synchronously; the live API drives the identical stepper on a core-owned
// thread and publishes snapshots of the real distributions. Keeping one
// code path is what makes live final results match aero_lbm exactly.
// ---------------------------------------------------------------------------
struct LbmSolver {
    LbmSolver() = default;
    LbmSolver(const LbmSolver&) = delete;
    LbmSolver& operator=(const LbmSolver&) = delete;

    // Configuration / derived setup state (set by setup()).
    Mesh mesh_storage;          // copied at setup; caller may free its handle
    Mesh* m = nullptr;          // == &mesh_storage after setup
    int nx = 0, ny = 0, nz = 0, steps = 0, N = 0;
    double domain_x = 0, domain_y = 0, domain_z = 0;
    double rho = 0, viscosity = 0, ref_area = 0;
    std::vector<Source> src;
    Vec3 inlet_vel{}, inlet_lat{}, ref_dir{};
    bool have_global = false;
    double u_ref = 0, vel_scale = 0;
    static constexpr double u_lat_ref = 0.07;
    double dx = 0, dy = 0, dz = 0, dx_avg = 0;
    Vec3 centroid{}, origin{};  // origin = domain min corner (object frame)
    std::vector<char> solid;
    long solid_cells = 0;
    int inlet_axis = -1, inlet_side = 0;
    bool face_solid[3][2] = {};
    std::vector<char> in_source;
    std::vector<std::array<float, 3>> source_vel;
    std::vector<BoundaryLink> links;
    double tau0 = 0;
    static constexpr double Cs = 0.07;  // Smagorinsky constant
    std::vector<float> f_old, f_new, link_q;
    int offset[19] = {};
    std::vector<double> max_u2_per_z;
    std::atomic<bool> nan_seen{false};
    double force_scale = 0;
#ifndef __EMSCRIPTEN__
    std::unique_ptr<SlabPool> pool;
#endif

    // Run state.
    Vec3 force_avg{}, moment_avg{};
    long avg_count = 0;
    int avg_start = 0;
    Vec3 prev_window_force{};
    bool have_prev_window = false;
    Vec3 window_force_sum{};
    long window_count = 0;
    double residual = 1.0, max_vel_phys = 0;
    int steps_done = 0;
    bool diverged = false, cancelled = false;

    // Hooks. progress_cb: aero_lbm only (nonzero return cancels, checked
    // every 50 steps as before). between_steps: live session only, called
    // before each step (publish / pause-park / cancel check); returning
    // false stops the run as cancelled.
    aero_progress_cb progress_cb = nullptr;
    void* progress_user = nullptr;
    std::function<bool()> between_steps;

    bool setup(int h, int nx_, int ny_, int nz_,
               double domain_x_, double domain_y_, double domain_z_,
               double rho_, double viscosity_, double ref_area_, int steps_,
               const double* sources, int n_sources);
    Vec3 cell_center(int ix, int iy, int iz) const {
        return Vec3{origin.x + (ix + 0.5) * dx, origin.y + (iy + 0.5) * dy,
                    origin.z + (iz + 0.5) * dz};
    }
    int idx(int ix, int iy, int iz) const { return (iz * ny + iy) * nx + ix; }
    float reflected(const float* fo, int cell, int i) const;
    void step_range(int iz0, int iz1, const float* fo, float* fn);
    // Instantaneous momentum-exchange force/moment (N, N*m) of the current
    // distributions f_old -- the same sum the run loop accumulates.
    Vec3 instantaneous_force(Vec3* moment_out) const;
    void run();
    // Final force/moment/diag (+ optional full field / per-triangle Cp),
    // identical layouts and averaging semantics for both entry points.
    void finalize(double force[3], double moment[3], double diag[8],
                  float* field_out, double* cp_out) const;
    // Downsampled snapshot of f_old: sdims cells (point-sampled solver
    // cells), 4 floats each (u,v,w,p), solid cells zero. Also reports max
    // velocity and mean lattice density over the snapshot fluid cells.
    void snapshot_field(const int sdims[3], float* out,
                        double& max_vel, double& mean_density) const;
    // Conservative solid mask at snapshot resolution: 1 if ANY solver cell
    // in the snapshot cell's downsample block is solid, else 0. Static
    // geometry (the voxelized body never moves), so a live session computes
    // it once. Can thicken the body by up to one snapshot cell per side.
    void snapshot_solid(const int sdims[3], unsigned char* out) const;
};

bool LbmSolver::setup(int h, int nx_, int ny_, int nz_,
                      double domain_x_, double domain_y_, double domain_z_,
                      double rho_, double viscosity_, double ref_area_, int steps_,
                      const double* sources, int n_sources) {
    nx = nx_; ny = ny_; nz = nz_; steps = steps_;
    domain_x = domain_x_; domain_y = domain_y_; domain_z = domain_z_;
    rho = rho_; viscosity = viscosity_; ref_area = ref_area_;
    Mesh* src_mesh = mesh_get(h);
    if (!src_mesh || src_mesh->t.empty()) { set_error("lbm: bad mesh handle"); return false; }
    mesh_storage = *src_mesh;  // copy: live sessions outlive the handle
    m = &mesh_storage;
    if (nx < 8 || ny < 8 || nz < 8 || domain_x <= 0 || domain_y <= 0 || domain_z <= 0 ||
        rho <= 0 || ref_area <= 0 || steps <= 0 || !sources || n_sources <= 0) {
        set_error("lbm: bad grid/domain/source inputs"); return false;
    }
    src.clear();
    inlet_vel = Vec3{0, 0, 0};
    have_global = false;
    double max_local_speed = 0;
    for (int i = 0; i < n_sources; i++) {
        const double* s = sources + i * 8;
        Source so;
        so.center = {s[0], s[1], s[2]};
        so.dir = normalized(Vec3{s[3], s[4], s[5]});
        so.speed = s[6];
        so.radius = s[7];
        if (norm(so.dir) == 0 || so.speed <= 0) continue;
        src.push_back(so);
        if (so.radius <= 0) { have_global = true; inlet_vel += so.dir * so.speed; }
        else max_local_speed = std::max(max_local_speed, so.speed);
    }
    if (src.empty()) { set_error("lbm: no valid sources"); return false; }
    u_ref = have_global ? norm(inlet_vel) : max_local_speed;
    if (u_ref <= 0) { // cancelling global sources: fall back to max speed
        u_ref = 0;
        for (auto& s : src) u_ref = std::max(u_ref, s.speed);
        inlet_vel = src[0].dir * src[0].speed;
    }
    ref_dir = have_global ? normalized(inlet_vel) : src[0].dir;

    vel_scale = u_lat_ref / u_ref; // physical -> lattice velocity
    inlet_lat = inlet_vel * vel_scale;
    dx = domain_x / nx; dy = domain_y / ny; dz = domain_z / nz;
    dx_avg = (dx + dy + dz) / 3.0;
    centroid = mesh_centroid(*m);
    origin = centroid - Vec3{domain_x, domain_y, domain_z} * 0.5; // min corner
    N = nx * ny * nz;

    // ---- Voxelize: ray casting along +X per (y,z) row, per component ----
    solid.assign(N, 0);
    {
        // Component id per triangle via union-find on vertices.
        std::vector<uint32_t> parent(m->v.size());
        for (size_t i = 0; i < parent.size(); i++) parent[i] = (uint32_t)i;
        std::function<uint32_t(uint32_t)> find = [&](uint32_t a) {
            while (parent[a] != a) { parent[a] = parent[parent[a]]; a = parent[a]; }
            return a;
        };
        for (auto& tr : m->t) {
            uint32_t r0 = find(tr[0]);
            for (int k = 1; k < 3; k++) { uint32_t rk = find(tr[k]); if (rk != r0) parent[rk] = r0; }
        }
        std::map<uint32_t, int> comp_id;
        std::vector<int> tri_comp(m->t.size());
        for (size_t i = 0; i < m->t.size(); i++) {
            uint32_t r = find(m->t[i][0]);
            auto it = comp_id.find(r);
            if (it == comp_id.end()) { int id = (int)comp_id.size(); comp_id[r] = id; tri_comp[i] = id; }
            else tri_comp[i] = it->second;
        }
        int ncomp = (int)comp_id.size();
        auto voxelize_rows = [&](int iz0, int iz1) {
            std::vector<std::vector<double>> crossings(ncomp);
            for (int iz = iz0; iz < iz1; iz++) {
                for (int iy = 0; iy < ny; iy++) {
                    Vec3 c = cell_center(0, iy, iz);
                    for (auto& v : crossings) v.clear();
                    for (size_t ti = 0; ti < m->t.size(); ti++) {
                        const Vec3& a = m->v[m->t[ti][0]];
                        const Vec3& b = m->v[m->t[ti][1]];
                        const Vec3& d = m->v[m->t[ti][2]];
                        // Barycentric test in the (y,z) projection.
                        double den = (b.y - d.y) * (a.z - d.z) + (d.z - b.z) * (a.y - d.y);
                        if (std::fabs(den) < 1e-300) continue;
                        double w0 = ((b.y - d.y) * (c.z - d.z) + (d.z - b.z) * (c.y - d.y)) / den;
                        double w1 = ((d.y - a.y) * (c.z - d.z) + (a.z - d.z) * (c.y - d.y)) / den;
                        double w2 = 1.0 - w0 - w1;
                        if (w0 < -1e-10 || w1 < -1e-10 || w2 < -1e-10) continue;
                        double xhit = w0 * a.x + w1 * b.x + w2 * d.x;
                        crossings[tri_comp[ti]].push_back(xhit);
                    }
                    for (int comp = 0; comp < ncomp; comp++) {
                        auto& cr = crossings[comp];
                        if (cr.size() < 2) continue;
                        std::sort(cr.begin(), cr.end());
                        // Dedupe coincident crossings (ray through shared edge).
                        std::vector<double> uniq;
                        for (double x : cr)
                            if (uniq.empty() || std::fabs(x - uniq.back()) > 1e-9) uniq.push_back(x);
                        for (size_t k = 0; k + 1 < uniq.size(); k += 2) {
                            int ix0 = (int)std::ceil((uniq[k] - origin.x) / dx - 0.5);
                            int ix1 = (int)std::floor((uniq[k + 1] - origin.x) / dx - 0.5);
                            ix0 = std::max(ix0, 0); ix1 = std::min(ix1, nx - 1);
                            for (int ix = ix0; ix <= ix1; ix++) solid[idx(ix, iy, iz)] = 1;
                        }
                    }
                }
            }
        };
#ifndef __EMSCRIPTEN__
        unsigned hw = std::thread::hardware_concurrency();
        if (hw > 1 && nz >= 8) {
            std::vector<std::thread> th;
            int chunk = (nz + (int)hw - 1) / (int)hw;
            for (unsigned t = 0; t < hw; t++) {
                int z0 = (int)t * chunk, z1 = std::min(nz, z0 + chunk);
                if (z0 < z1) th.emplace_back(voxelize_rows, z0, z1);
            }
            for (auto& t : th) t.join();
        } else
#endif
            voxelize_rows(0, nz);
    }
    solid_cells = 0;
    for (char s : solid) solid_cells += s;

    // Face classification.
    inlet_axis = -1; inlet_side = 0; // side 0 = min face, 1 = max face
    if (have_global) {
        double comps[3] = {inlet_vel.x, inlet_vel.y, inlet_vel.z};
        inlet_axis = 0;
        for (int a = 1; a < 3; a++) if (std::fabs(comps[a]) > std::fabs(comps[inlet_axis])) inlet_axis = a;
        inlet_side = comps[inlet_axis] > 0 ? 0 : 1;
    }
    std::memset(face_solid, 0, sizeof face_solid);
    for (int iz = 0; iz < nz; iz++) for (int iy = 0; iy < ny; iy++) for (int ix = 0; ix < nx; ix++) {
        if (!solid[idx(ix, iy, iz)]) continue;
        if (ix == 0) face_solid[0][0] = true;
        if (ix == nx - 1) face_solid[0][1] = true;
        if (iy == 0) face_solid[1][0] = true;
        if (iy == ny - 1) face_solid[1][1] = true;
        if (iz == 0) face_solid[2][0] = true;
        if (iz == nz - 1) face_solid[2][1] = true;
    }

    // Mesh bounding box (expanded): local-source forcing is suppressed
    // inside it. Forcing cells that surround/overlap the body injects
    // momentum directly into the boundary layer and produced absurd
    // forces (Cd > 20 even with finite-rate relaxation); a fan/jet must
    // develop outside the body and impinge on it through the flow field.
    Vec3 bb_mn = m->v[0], bb_mx = m->v[0];
    for (auto& v : m->v) {
        bb_mn.x = std::min(bb_mn.x, v.x); bb_mn.y = std::min(bb_mn.y, v.y); bb_mn.z = std::min(bb_mn.z, v.z);
        bb_mx.x = std::max(bb_mx.x, v.x); bb_mx.y = std::max(bb_mx.y, v.y); bb_mx.z = std::max(bb_mx.z, v.z);
    }
    double bb_margin = 2.0 * dx_avg;
    bb_mn = bb_mn - Vec3{bb_margin, bb_margin, bb_margin};
    bb_mx = bb_mx + Vec3{bb_margin, bb_margin, bb_margin};

    // Local-source imposed velocity per cell (lattice units); flag array.
    in_source.assign(N, 0);
    source_vel.assign(N, std::array<float, 3>{});
    for (auto& s : src) {
        if (s.radius <= 0) continue;
        Vec3 u = s.dir * (s.speed * vel_scale);
        double um = norm(u);
        if (um > 0.15) u = u * (0.15 / um); // stability clamp, documented
        for (int iz = 0; iz < nz; iz++) for (int iy = 0; iy < ny; iy++) for (int ix = 0; ix < nx; ix++) {
            Vec3 c = cell_center(ix, iy, iz);
            bool in_body_box = c.x > bb_mn.x && c.x < bb_mx.x && c.y > bb_mn.y &&
                               c.y < bb_mx.y && c.z > bb_mn.z && c.z < bb_mx.z;
            if (norm(c - s.center) <= s.radius && !solid[idx(ix, iy, iz)] && !in_body_box) {
                int id = idx(ix, iy, iz);
                if (in_source[id]) { // overlapping sources: average velocities
                    source_vel[id] = {(source_vel[id][0] + (float)u.x) * 0.5f,
                                      (source_vel[id][1] + (float)u.y) * 0.5f,
                                      (source_vel[id][2] + (float)u.z) * 0.5f};
                } else {
                    in_source[id] = 1;
                    source_vel[id] = {(float)u.x, (float)u.y, (float)u.z};
                }
            }
        }
    }

    // Boundary links for momentum exchange.
    links.clear();
    for (int iz = 0; iz < nz; iz++) for (int iy = 0; iy < ny; iy++) for (int ix = 0; ix < nx; ix++) {
        int id = idx(ix, iy, iz);
        if (solid[id]) continue;
        for (int q = 1; q < 19; q++) {
            int jx = ix + CX[q], jy = iy + CY[q], jz = iz + CZ[q];
            if (jx < 0 || jy < 0 || jz < 0 || jx >= nx || jy >= ny || jz >= nz) continue;
            if (solid[idx(jx, jy, jz)])
                links.push_back({id, q, cell_center(ix, iy, iz) - centroid});
        }
    }

    // Viscosity / tau.
    double nu_phys = (viscosity > 0 ? viscosity : 1.81e-5) / rho;
    double nu_lat = nu_phys * vel_scale / dx_avg;
    tau0 = 0.5 + 3.0 * nu_lat;
    tau0 = std::max(0.51, std::min(tau0, 2.0)); // stability clamp (see header comment)

    f_old.assign((size_t)19 * N, 0.0f);
    f_new.assign((size_t)19 * N, 0.0f);
    Vec3 u_init = have_global ? inlet_lat : Vec3{0, 0, 0};
    for (int i = 0; i < N; i++) {
        Vec3 u = solid[i] ? Vec3{0, 0, 0} : u_init;
        for (int q = 0; q < 19; q++) {
            float v = (float)feq_q(q, 1.0, u.x, u.y, u.z);
            f_old[(size_t)i * 19 + q] = v;
            f_new[(size_t)i * 19 + q] = v;
        }
    }
    for (int q = 0; q < 19; q++) offset[q] = CZ[q] * ny * nx + CY[q] * nx + CX[q];

    // Wall-distance fraction q for each boundary link (Bouzidi interpolation):
    // ray from the fluid cell centre along the link direction, first mesh hit.
    link_q.assign((size_t)N * 19, 0.5f);
    {
        // Triangle bounding boxes for quick rejection.
        struct TriBox { Vec3 mn, mx; };
        std::vector<TriBox> boxes(m->t.size());
        for (size_t ti = 0; ti < m->t.size(); ti++) {
            Vec3 a = m->v[m->t[ti][0]], b = m->v[m->t[ti][1]], c = m->v[m->t[ti][2]];
            boxes[ti].mn = {std::min({a.x,b.x,c.x}), std::min({a.y,b.y,c.y}), std::min({a.z,b.z,c.z})};
            boxes[ti].mx = {std::max({a.x,b.x,c.x}), std::max({a.y,b.y,c.y}), std::max({a.z,b.z,c.z})};
        }
        for (auto& lk : links) {
            Vec3 o = centroid + lk.r; // cell centre
            Vec3 d{CX[lk.dir] * dx, CY[lk.dir] * dy, CZ[lk.dir] * dz}; // one link step
            Vec3 seg_mn{std::min(o.x, o.x + d.x), std::min(o.y, o.y + d.y), std::min(o.z, o.z + d.z)};
            Vec3 seg_mx{std::max(o.x, o.x + d.x), std::max(o.y, o.y + d.y), std::max(o.z, o.z + d.z)};
            double best_t = 1.0;
            for (size_t ti = 0; ti < m->t.size(); ti++) {
                const TriBox& bx = boxes[ti];
                if (bx.mx.x < seg_mn.x || bx.mn.x > seg_mx.x || bx.mx.y < seg_mn.y ||
                    bx.mn.y > seg_mx.y || bx.mx.z < seg_mn.z || bx.mn.z > seg_mx.z) continue;
                Vec3 a = m->v[m->t[ti][0]], b = m->v[m->t[ti][1]], c = m->v[m->t[ti][2]];
                Vec3 e1 = b - a, e2 = c - a;
                Vec3 pvec = cross(d, e2);
                double det = dot(e1, pvec);
                if (std::fabs(det) < 1e-300) continue;
                double inv_det = 1.0 / det;
                Vec3 tvec = o - a;
                double u = dot(tvec, pvec) * inv_det;
                if (u < -1e-9 || u > 1.0 + 1e-9) continue;
                Vec3 qvec = cross(tvec, e1);
                double vv = dot(d, qvec) * inv_det;
                if (vv < -1e-9 || u + vv > 1.0 + 1e-9) continue;
                double t = dot(e2, qvec) * inv_det;
                if (t > 1e-9 && t < best_t) best_t = t;
            }
            double q = std::max(0.1, std::min(best_t, 1.0));
            // The q<0.5 branch reads the node behind the fluid cell; if that
            // node is outside the domain or solid, force the q>=0.5 branch
            // (which only uses distributions at this cell).
            int cx = lk.cell % nx, cy = (lk.cell / nx) % ny, cz = lk.cell / (nx * ny);
            int bx = cx - CX[lk.dir], by = cy - CY[lk.dir], bz = cz - CZ[lk.dir];
            if (bx < 0 || by < 0 || bz < 0 || bx >= nx || by >= ny || bz >= nz ||
                solid[idx(bx, by, bz)])
                q = std::max(q, 0.5);
            link_q[(size_t)lk.cell * 19 + lk.dir] = (float)q;
        }
    }
    // Run-state initialisation.
    max_u2_per_z.assign(nz, 0.0);
    nan_seen = false;
    force_scale = rho * dx_avg * dx_avg * u_ref * u_ref / (u_lat_ref * u_lat_ref);
    force_avg = Vec3{}; moment_avg = Vec3{};
    avg_count = 0;
    avg_start = steps - std::max(50, steps / 5);
    prev_window_force = Vec3{};
    have_prev_window = false;
    window_force_sum = Vec3{};
    window_count = 0;
    residual = 1.0;
    max_vel_phys = 0;
    steps_done = 0;
    diverged = false;
    cancelled = false;
    return true;
}

    // Reflected distribution for a boundary link (direction i into solid),
    // Bouzidi linear interpolation. fo = post-collision distributions.
float LbmSolver::reflected(const float* fo, int cell, int i) const {
    float q = link_q[(size_t)cell * 19 + i];
    float f_i = fo[(size_t)cell * 19 + i];
    float bouzidi;
    if (q < 0.5f) {
        int back = cell - offset[i]; // fluid node away from wall; link
        // setup forces q>=0.5 when that node is outside/solid.
        float f_back = (back >= 0 && back < N && !solid[back]) ? fo[(size_t)back * 19 + i] : f_i;
        bouzidi = 2.0f * q * f_i + (1.0f - 2.0f * q) * f_back;
    } else {
        float f_opp = fo[(size_t)cell * 19 + OPP[i]];
        bouzidi = f_i / (2.0f * q) + (2.0f * q - 1.0f) / (2.0f * q) * f_opp;
    }
    return bouzidi;
}

void LbmSolver::step_range(int iz0, int iz1, const float* fo, float* fn) {
    for (int iz = iz0; iz < iz1; iz++) {
        double local_max_u2 = 0;
        for (int iy = 0; iy < ny; iy++) {
            for (int ix = 0; ix < nx; ix++) {
                int id = idx(ix, iy, iz);
                if (solid[id]) continue;
                float g[19];
                bool interior = ix > 0 && iy > 0 && iz > 0 && ix < nx - 1 && iy < ny - 1 && iz < nz - 1;
                float rho_l = 0, mx = 0, my = 0, mz = 0;
                if (interior) {
                    for (int q = 0; q < 19; q++) {
                        int sid = id - offset[q];
                        float gv = solid[sid] ? reflected(fo, id, OPP[q])
                                              : fo[(size_t)sid * 19 + q];
                        g[q] = gv;
                        rho_l += gv; mx += CXF[q] * gv; my += CYF[q] * gv; mz += CZF[q] * gv;
                    }
                } else {
                    for (int q = 0; q < 19; q++) {
                        int sx = ix - CX[q], sy = iy - CY[q], sz = iz - CZ[q];
                        float gv;
                        if (sx >= 0 && sy >= 0 && sz >= 0 && sx < nx && sy < ny && sz < nz) {
                            int sid = idx(sx, sy, sz);
                            gv = solid[sid] ? reflected(fo, id, OPP[q])
                                            : fo[(size_t)sid * 19 + q];
                        } else {
                            // Source cell outside the domain: boundary condition.
                            int axis = (sx < 0 || sx >= nx) ? 0 : (sy < 0 || sy >= ny) ? 1 : 2;
                            int side = (axis == 0 ? sx : axis == 1 ? sy : sz) < 0 ? 0 : 1;
                            if (have_global && axis == inlet_axis && side == inlet_side) {
                                gv = (float)feq_q(q, 1.0, inlet_lat.x, inlet_lat.y, inlet_lat.z);
                            } else if (have_global && axis == inlet_axis) {
                                gv = fo[(size_t)id * 19 + q]; // zero-gradient outlet
                            } else if (face_solid[axis][side]) {
                                // Slip wall: specular reflection of q across face.
                                int rc[3] = {CX[q], CY[q], CZ[q]};
                                rc[axis] = -rc[axis];
                                int rq = q;
                                for (int k = 0; k < 19; k++)
                                    if (CX[k] == rc[0] && CY[k] == rc[1] && CZ[k] == rc[2]) { rq = k; break; }
                                gv = fo[(size_t)id * 19 + rq];
                            } else {
                                Vec3 uf = have_global ? inlet_lat : Vec3{0, 0, 0};
                                gv = (float)feq_q(q, 1.0, uf.x, uf.y, uf.z); // far-field
                            }
                        }
                        g[q] = gv;
                        rho_l += gv; mx += CXF[q] * gv; my += CYF[q] * gv; mz += CZF[q] * gv;
                    }
                }
                if (!(rho_l > 0) || !std::isfinite(rho_l)) { nan_seen = true; rho_l = 1; mx = my = mz = 0; }
                float inv_rho = 1.0f / rho_l;
                float ux = mx * inv_rho, uy = my * inv_rho, uz = mz * inv_rho;
                double u2 = (double)ux * ux + (double)uy * uy + (double)uz * uz;
                if (u2 > local_max_u2) local_max_u2 = u2;
                float* dst = fn + (size_t)id * 19;
                if (in_source[id]) {
                    // Finite-rate fan model: relax the local velocity
                    // toward the source target instead of resetting it
                    // outright every step. An instant reset is an
                    // infinite momentum source -- a jet overlapping the
                    // body produced Cd > 160 in testing. Relaxation
                    // (8%/step) lets a real jet develop while keeping
                    // momentum injection finite and forces physical.
                    const float k = 0.08f;
                    float sux = ux + k * (source_vel[id][0] - ux);
                    float suy = uy + k * (source_vel[id][1] - uy);
                    float suz = uz + k * (source_vel[id][2] - uz);
                    float su2 = sux * sux + suy * suy + suz * suz;
                    for (int q = 0; q < 19; q++) {
                        float cu = CXF[q] * sux + CYF[q] * suy + CZF[q] * suz;
                        dst[q] = WF[q] * rho_l * (1.0f + 3.0f * cu + 4.5f * cu * cu - 1.5f * su2);
                    }
                    continue;
                }
                // Smagorinsky LES: tau_eff from non-equilibrium stress.
                float fe[19];
                float pixx = 0, piyy = 0, pizz = 0, pixy = 0, pixz = 0, piyz = 0;
                float u2f = ux * ux + uy * uy + uz * uz;
                float base = rho_l * (1.0f - 1.5f * u2f);
                for (int q = 0; q < 19; q++) {
                    float cu = CXF[q] * ux + CYF[q] * uy + CZF[q] * uz;
                    fe[q] = WF[q] * (base + rho_l * (3.0f * cu + 4.5f * cu * cu));
                    float d = g[q] - fe[q];
                    pixx += CXF[q] * CXF[q] * d; piyy += CYF[q] * CYF[q] * d;
                    pizz += CZF[q] * CZF[q] * d; pixy += CXF[q] * CYF[q] * d;
                    pixz += CXF[q] * CZF[q] * d; piyz += CYF[q] * CZF[q] * d;
                }
                float pi_norm = std::sqrt(pixx * pixx + piyy * piyy + pizz * pizz +
                                          2.0f * (pixy * pixy + pixz * pixz + piyz * piyz));
                float tau_eff = 0.5f * ((float)tau0 + std::sqrt((float)(tau0 * tau0) +
                    18.0f * (float)(Cs * Cs) * 1.41421356f * pi_norm * inv_rho));
                float omega = 1.0f / tau_eff;
                // Regularized BGK: project the non-equilibrium part onto
                // its second-order Hermite component (from Pi_neq). This
                // filters ghost modes and stabilizes tau near 0.5.
                for (int q = 0; q < 19; q++) {
                    float f_neq_reg = WF[q] * 4.5f *
                        ((CXF[q] * CXF[q] - 1.0f / 3.0f) * pixx +
                         (CYF[q] * CYF[q] - 1.0f / 3.0f) * piyy +
                         (CZF[q] * CZF[q] - 1.0f / 3.0f) * pizz +
                         2.0f * CXF[q] * CYF[q] * pixy +
                         2.0f * CXF[q] * CZF[q] * pixz +
                         2.0f * CYF[q] * CZF[q] * piyz);
                    dst[q] = fe[q] + (1.0f - omega) * f_neq_reg;
                }
            }
        }
        max_u2_per_z[iz] = local_max_u2;
    }
}
Vec3 LbmSolver::instantaneous_force(Vec3* moment_out) const {
    Vec3 F_lat{}, M_lat{};
    for (auto& lk : links) {
        double fv = (double)f_old[(size_t)lk.cell * 19 + lk.dir] +
                    reflected(f_old.data(), lk.cell, lk.dir);
        Vec3 fl{CX[lk.dir] * fv, CY[lk.dir] * fv, CZ[lk.dir] * fv};
        F_lat += fl;
        M_lat += cross(lk.r, fl);
    }
    if (moment_out) *moment_out = M_lat * force_scale;
    return F_lat * force_scale;
}

void LbmSolver::snapshot_field(const int sdims[3], float* out,
                               double& max_vel, double& mean_density) const {
    max_vel = 0;
    double rho_sum = 0;
    long fluid_cells = 0;
    for (int sz = 0; sz < sdims[2]; sz++)
    for (int sy = 0; sy < sdims[1]; sy++)
    for (int sx = 0; sx < sdims[0]; sx++) {
        // Solver cell nearest the snapshot cell centre (point sample: the
        // snapshot holds actual solver-cell values, never averaged/faked).
        int ix = std::min(nx - 1, (int)((sx + 0.5) * nx / sdims[0]));
        int iy = std::min(ny - 1, (int)((sy + 0.5) * ny / sdims[1]));
        int iz = std::min(nz - 1, (int)((sz + 0.5) * nz / sdims[2]));
        int id = idx(ix, iy, iz);
        float* dst = out + ((size_t)(sz * sdims[1] + sy) * sdims[0] + sx) * 4;
        double rho_l = 0, mx = 0, my = 0, mz = 0;
        for (int q = 0; q < 19; q++) {
            double fv = f_old[(size_t)id * 19 + q];
            rho_l += fv; mx += CX[q] * fv; my += CY[q] * fv; mz += CZ[q] * fv;
        }
        if (solid[id] || rho_l <= 0) { dst[0] = dst[1] = dst[2] = dst[3] = 0; continue; }
        double u = mx / rho_l / vel_scale;
        double v = my / rho_l / vel_scale;
        double w = mz / rho_l / vel_scale;
        dst[0] = (float)u; dst[1] = (float)v; dst[2] = (float)w;
        dst[3] = (float)((rho_l - 1.0) / 3.0 * rho / (vel_scale * vel_scale));
        max_vel = std::max(max_vel, std::sqrt(u * u + v * v + w * w));
        rho_sum += rho_l;
        fluid_cells++;
    }
    mean_density = fluid_cells ? rho_sum / fluid_cells : 0;
}

void LbmSolver::snapshot_solid(const int sdims[3], unsigned char* out) const {
    const int n[3] = {nx, ny, nz};
    for (int sz = 0; sz < sdims[2]; sz++)
    for (int sy = 0; sy < sdims[1]; sy++)
    for (int sx = 0; sx < sdims[0]; sx++) {
        const int s[3] = {sx, sy, sz};
        int lo[3], hi[3];  // solver-cell block [lo, hi) per axis
        for (int a = 0; a < 3; a++) {
            lo[a] = (int)((long long)s[a] * n[a] / sdims[a]);
            hi[a] = (int)((long long)(s[a] + 1) * n[a] / sdims[a]);
            if (hi[a] <= lo[a]) hi[a] = lo[a] + 1;  // sdims <= n, defensive
            if (hi[a] > n[a]) hi[a] = n[a];
        }
        unsigned char v = 0;
        for (int iz = lo[2]; iz < hi[2] && !v; iz++)
        for (int iy = lo[1]; iy < hi[1] && !v; iy++)
        for (int ix = lo[0]; ix < hi[0] && !v; ix++)
            if (solid[idx(ix, iy, iz)]) v = 1;
        out[((size_t)sz * sdims[1] + sy) * sdims[0] + sx] = v;
    }
}

void LbmSolver::run() {
#ifndef __EMSCRIPTEN__
unsigned hw_threads = std::thread::hardware_concurrency();
if (hw_threads > 1 && nz >= 8 && N > 20000) pool = std::make_unique<SlabPool>(hw_threads);
#endif
for (int step = 0; step < steps; step++) {
    // Live-session hook (publish / pause / cancel) before the step;
    // the published field+force are f_old as it stands at steps_done.
    if (between_steps && !between_steps()) { cancelled = true; break; }
    // Momentum-exchange force from post-collision distributions.
    Vec3 M_phys{};
    Vec3 F_phys = instantaneous_force(&M_phys);
    window_force_sum += F_phys;
    window_count++;
    if (step >= avg_start) {
        force_avg += F_phys;
        moment_avg += M_phys;
        avg_count++;
    }
#ifndef __EMSCRIPTEN__
    if (pool) {
        const float* fo = f_old.data();
        float* fn = f_new.data();
        pool->run([&](int z0, int z1) { step_range(z0, z1, fo, fn); }, nz);
    } else
#endif
        step_range(0, nz, f_old.data(), f_new.data());
    f_old.swap(f_new);
    steps_done = step + 1;

    if ((step + 1) % 50 == 0 || step == steps - 1) {
        double max_u2 = 0;
        for (double v : max_u2_per_z) max_u2 = std::max(max_u2, v);
        double max_u_lat = std::sqrt(max_u2);
        max_vel_phys = max_u_lat / vel_scale;
        Vec3 window_force = window_count ? window_force_sum / (double)window_count : Vec3{};
        if (have_prev_window) {
            double denom = norm(window_force) + 1e-12;
            residual = norm(window_force - prev_window_force) / denom;
        }
        prev_window_force = window_force;
        have_prev_window = true;
        window_force_sum = {};
        window_count = 0;
        if (nan_seen || !(max_u_lat < 0.45)) { diverged = true; break; }
        if (progress_cb) {
            if (progress_cb((double)(step + 1) / steps, residual, progress_user) != 0) {
                cancelled = true; break;
            }
        }
    }
}
}

void LbmSolver::finalize(double force[3], double moment[3], double diag[8],
                         float* field_out, double* cp_out) const {
Vec3 F = avg_count ? force_avg / (double)avg_count : prev_window_force;
Vec3 M = avg_count ? moment_avg / (double)avg_count : Vec3{};
force[0] = F.x; force[1] = F.y; force[2] = F.z;
moment[0] = M.x; moment[1] = M.y; moment[2] = M.z;
double q_ref = 0.5 * rho * u_ref * u_ref;
Vec3 up{0, 1, 0};
if (std::fabs(dot(up, ref_dir)) > 0.95) up = {0, 0, 1};
Vec3 lift_dir = normalized(up - ref_dir * dot(up, ref_dir));
diag[0] = steps_done;
diag[1] = residual;
diag[2] = dot(F, ref_dir) / (q_ref * ref_area);
diag[3] = dot(F, lift_dir) / (q_ref * ref_area);
diag[4] = max_vel_phys;
    diag[5] = diverged ? 1 : 0;
    diag[6] = (double)solid_cells;
// Mean density + field output from final distributions.
double rho_sum = 0;
long fluid_cells = 0;
for (int iz = 0; iz < nz; iz++) for (int iy = 0; iy < ny; iy++) for (int ix = 0; ix < nx; ix++) {
    int id = idx(ix, iy, iz);
    double rho_l = 0, mx = 0, my = 0, mz = 0;
    for (int q = 0; q < 19; q++) {
        double fv = f_old[(size_t)id * 19 + q];
        rho_l += fv; mx += CX[q] * fv; my += CY[q] * fv; mz += CZ[q] * fv;
    }
    if (!solid[id]) { rho_sum += rho_l; fluid_cells++; }
    if (field_out) {
        float* dst = field_out + (size_t)id * 4;
        if (solid[id] || rho_l <= 0) { dst[0] = dst[1] = dst[2] = dst[3] = 0; }
        else {
            dst[0] = (float)(mx / rho_l / vel_scale);
            dst[1] = (float)(my / rho_l / vel_scale);
            dst[2] = (float)(mz / rho_l / vel_scale);
            dst[3] = (float)((rho_l - 1.0) / 3.0 * rho / (vel_scale * vel_scale));
        }
    }
}
diag[7] = fluid_cells ? rho_sum / fluid_cells : 0;
if (cp_out) {
    for (size_t ti = 0; ti < m->t.size(); ti++) {
        Vec3 c = (m->v[m->t[ti][0]] + m->v[m->t[ti][1]] + m->v[m->t[ti][2]]) / 3.0;
        int cx = (int)std::floor((c.x - origin.x) / dx);
        int cy = (int)std::floor((c.y - origin.y) / dy);
        int cz = (int)std::floor((c.z - origin.z) / dz);
        double cp = 0;
        bool found = false;
        for (int rad = 0; rad <= 6 && !found; rad++) {
            double best_d2 = 1e300;
            for (int jz = cz - rad; jz <= cz + rad; jz++)
            for (int jy = cy - rad; jy <= cy + rad; jy++)
            for (int jx = cx - rad; jx <= cx + rad; jx++) {
                if (jx < 0 || jy < 0 || jz < 0 || jx >= nx || jy >= ny || jz >= nz) continue;
                int id = idx(jx, jy, jz);
                if (solid[id]) continue;
                Vec3 cc = cell_center(jx, jy, jz);
                double d2 = dot(cc - c, cc - c);
                if (d2 < best_d2) {
                    double rho_l = 0;
                    for (int q = 0; q < 19; q++) rho_l += f_old[(size_t)id * 19 + q];
                    cp = 2.0 * (rho_l - 1.0) / (3.0 * u_lat_ref * u_lat_ref);
                    best_d2 = d2;
                    found = true;
                }
            }
        }
        cp_out[ti] = cp;
    }
}
}

// ---------------------------------------------------------------------------
// Live session: LbmSolver stepping on a core-owned thread, publishing
// downsampled snapshots of the real distributions into a double buffer.
// The solver thread fills the back buffer without holding any lock, then
// swaps it to front under snap_mu; readers copy the front buffer under the
// same lock. A swap is therefore the only point where a reader can delay
// the solver, and the solver can never overwrite a buffer being copied
// (every swap is serialized with copies, so a buffer only becomes the back
// buffer after any copy of it has finished).
// ---------------------------------------------------------------------------
struct LiveSession {
    LbmSolver solver;
    std::thread worker;
    int sdims[3] = {0, 0, 0};
    double box[6] = {0, 0, 0, 0, 0, 0};

    std::atomic<int> state{0};  // 0 running, 1 paused, 2 done, 3 cancelled, 4 diverged
    std::atomic<bool> pause_requested{false};
    std::atomic<bool> cancel_requested{false};

    std::mutex pause_mu;
    std::condition_variable pause_cv;
    bool parked = false;       // guarded by pause_mu
    bool thread_done = false;  // guarded by pause_mu

    std::mutex snap_mu;
    std::vector<float> buf[2];
    std::vector<unsigned char> solid_mask;  // static geometry, set at start
    double info[2][10] = {};
    int front_idx = 0;         // guarded by snap_mu
    int back_idx = 0;          // publisher thread only (start, then worker)
    uint64_t seq = 0;          // publisher thread only; mirrored in info[9]
    std::chrono::steady_clock::time_point last_publish{};

    ~LiveSession() {
        request_cancel();
        if (worker.joinable()) worker.join();
    }

    void request_cancel() {
        {
            std::lock_guard<std::mutex> lk(pause_mu);
            cancel_requested = true;
            pause_requested = false;  // wake a parked solver so it can stop
        }
        pause_cv.notify_all();
    }

    // Copy current solver state into the back buffer and swap it front.
    // Field and force come from the same distributions (f_old at
    // steps_done), so info force is the solver force at the reported step.
    void publish(int state_for_info) {
        double max_vel = 0, mean_density = 0;
        solver.snapshot_field(sdims, buf[back_idx].data(), max_vel, mean_density);
        Vec3 F = solver.instantaneous_force(nullptr);
        double inf[10] = {(double)solver.steps_done, (double)solver.steps,
                          solver.residual, F.x, F.y, F.z, max_vel,
                          (double)state_for_info, mean_density, (double)(seq + 1)};
        {
            std::lock_guard<std::mutex> lk(snap_mu);
            std::memcpy(info[back_idx], inf, sizeof inf);
            front_idx = back_idx;
            seq++;
        }
        back_idx = 1 - back_idx;
        last_publish = std::chrono::steady_clock::now();
    }

    // Solver hook, called before each step on the worker thread.
    bool between_steps() {
        if (cancel_requested.load()) return false;
        bool want_pause = pause_requested.load();
        auto now = std::chrono::steady_clock::now();
        // Publish at most every ~50 ms, plus once when parking so the
        // frozen snapshot is the solver state at the frozen step.
        if (want_pause || now - last_publish >= std::chrono::milliseconds(50))
            publish(want_pause ? 1 : 0);
        if (want_pause) {
            std::unique_lock<std::mutex> lk(pause_mu);
            parked = true;
            state.store(1);
            pause_cv.notify_all();  // release aero_lbm_live_pause waiter
            pause_cv.wait(lk, [&] {
                return !pause_requested.load() || cancel_requested.load();
            });
            parked = false;
            if (!cancel_requested.load()) state.store(0);
        }
        return !cancel_requested.load();
    }

    void thread_main() {
        solver.run();
        int final_state = solver.diverged ? 4 : (solver.cancelled ? 3 : 2);
        // Publish before flipping state: a reader that observes a terminal
        // state must see the final field/info, never the previous publish
        // relabelled done/cancelled/diverged.
        publish(final_state);  // final snapshot: FINAL field, never looped
        state.store(final_state);
        {
            std::lock_guard<std::mutex> lk(pause_mu);
            parked = false;
            thread_done = true;
        }
        pause_cv.notify_all();
    }
};

struct LiveRegistry {
    std::mutex mu;
    std::map<int, std::shared_ptr<LiveSession>> sessions;
    int next_id = 0;  // ids are never reused, so a stale id cannot alias
};
LiveRegistry& live_registry() {
    static LiveRegistry r;
    return r;
}
std::shared_ptr<LiveSession> live_lookup(int id, bool erase = false) {
    LiveRegistry& r = live_registry();
    std::lock_guard<std::mutex> lk(r.mu);
    auto it = r.sessions.find(id);
    if (it == r.sessions.end()) return nullptr;
    std::shared_ptr<LiveSession> s = it->second;
    if (erase) r.sessions.erase(it);
    return s;
}

// Shared snapshot copy for aero_lbm_live_snapshot / _snapshot2; solid_out
// may be NULL (plain snapshot) and is otherwise the static mask.
int live_snapshot_impl(int id, float* field_out, unsigned char* solid_out,
                       double info[10]) {
    auto session = live_lookup(id);
    if (!session) { set_error("lbm live: bad session id"); return -1; }
    std::lock_guard<std::mutex> lk(session->snap_mu);
    int front = session->front_idx;
    if (field_out)
        std::memcpy(field_out, session->buf[front].data(),
                    session->buf[front].size() * sizeof(float));
    if (solid_out)
        std::memcpy(solid_out, session->solid_mask.data(),
                    session->solid_mask.size());
    if (info) {
        std::memcpy(info, session->info[front], sizeof session->info[front]);
        // State is the current session state (e.g. paused while the frozen
        // field is from the park publish); every other field is from the
        // same publish as the field above.
        info[7] = (double)session->state.load();
    }
    return 0;
}

} // namespace

extern "C" int aero_lbm(int h, int nx, int ny, int nz,
                        double domain_x, double domain_y, double domain_z,
                        double rho, double viscosity, double ref_area, int steps,
                        const double* sources, int n_sources,
                        double force[3], double moment[3], double diag[8],
                        float* field_out, double* cp_out,
                        aero_progress_cb progress_cb, void* user) {
    for (int i = 0; i < 3; i++) { force[i] = 0; moment[i] = 0; }
    for (int i = 0; i < 8; i++) diag[i] = 0;
    LbmSolver solver;
    if (!solver.setup(h, nx, ny, nz, domain_x, domain_y, domain_z,
                      rho, viscosity, ref_area, steps, sources, n_sources))
        return 1;
    solver.progress_cb = progress_cb;
    solver.progress_user = user;
    solver.run();
    solver.finalize(force, moment, diag, field_out, cp_out);
    if (solver.diverged) { set_error("lbm: diverged (max velocity / NaN)"); return 2; }
    if (solver.cancelled) { set_error("lbm: cancelled by progress callback"); return 3; }
    return 0;
}

extern "C" int aero_lbm_live_start(int h, int nx, int ny, int nz,
                                   double domain_x, double domain_y, double domain_z,
                                   double rho, double viscosity, double ref_area, int steps,
                                   const double* sources, int n_sources) {
    auto session = std::make_shared<LiveSession>();
    // Setup (voxelization etc.) is synchronous so bad inputs fail here with
    // -1 and dims/box/initial snapshot are valid as soon as start returns.
    if (!session->solver.setup(h, nx, ny, nz, domain_x, domain_y, domain_z,
                               rho, viscosity, ref_area, steps, sources, n_sources))
        return -1;
    const LbmSolver& s = session->solver;
    session->sdims[0] = std::min(nx, 64);
    session->sdims[1] = std::min(ny, 64);
    session->sdims[2] = std::min(nz, 64);
    session->box[0] = s.origin.x;
    session->box[1] = s.origin.y;
    session->box[2] = s.origin.z;
    session->box[3] = s.origin.x + domain_x;
    session->box[4] = s.origin.y + domain_y;
    session->box[5] = s.origin.z + domain_z;
    size_t field_floats = (size_t)session->sdims[0] * session->sdims[1] *
                          session->sdims[2] * 4;
    session->buf[0].assign(field_floats, 0.0f);
    session->buf[1].assign(field_floats, 0.0f);
    session->solid_mask.assign(field_floats / 4, 0);
    session->solver.snapshot_solid(session->sdims, session->solid_mask.data());
    LiveSession* raw = session.get();
    session->solver.between_steps = [raw] { return raw->between_steps(); };
    session->publish(0);  // step-0 initial condition, real solver state
    try {
        session->worker = std::thread([raw] { raw->thread_main(); });
    } catch (...) {
        // e.g. single-threaded wasm build: refuse honestly rather than
        // pretending to run live.
        set_error("lbm live: cannot spawn solver thread");
        return -1;
    }
    LiveRegistry& r = live_registry();
    std::lock_guard<std::mutex> lk(r.mu);
    int id = r.next_id++;
    r.sessions[id] = session;
    return id;
}

extern "C" int aero_lbm_live_dims(int id, int dims[3], double box[6]) {
    auto session = live_lookup(id);
    if (!session) { set_error("lbm live: bad session id"); return -1; }
    if (dims) for (int i = 0; i < 3; i++) dims[i] = session->sdims[i];
    if (box) for (int i = 0; i < 6; i++) box[i] = session->box[i];
    return 0;
}

extern "C" int aero_lbm_live_snapshot(int id, float* field_out, double info[10]) {
    return live_snapshot_impl(id, field_out, nullptr, info);
}

extern "C" int aero_lbm_live_snapshot2(int id, float* field_out,
                                       unsigned char* solid_out, double info[10]) {
    return live_snapshot_impl(id, field_out, solid_out, info);
}

extern "C" int aero_lbm_live_pause(int id, int pause) {
    auto session = live_lookup(id);
    if (!session) { set_error("lbm live: bad session id"); return -1; }
    if (pause) {
        // Block until the solver has actually parked between steps (or
        // finished): after pause returns, step and snapshots are frozen.
        std::unique_lock<std::mutex> lk(session->pause_mu);
        if (session->thread_done) return 0;
        session->pause_requested = true;
        session->pause_cv.wait(lk, [&] {
            return session->parked || session->thread_done;
        });
    } else {
        {
            std::lock_guard<std::mutex> lk(session->pause_mu);
            session->pause_requested = false;
        }
        session->pause_cv.notify_all();
    }
    return 0;
}

extern "C" int aero_lbm_live_cancel(int id) {
    auto session = live_lookup(id);
    if (!session) { set_error("lbm live: bad session id"); return -1; }
    session->request_cancel();
    return 0;
}

extern "C" int aero_lbm_live_finish(int id, double force[3], double moment[3],
                                    double diag[8], double* cp_out) {
    auto session = live_lookup(id, /*erase=*/true);  // frees the session
    if (!session) { set_error("lbm live: bad session id"); return -1; }
    {
        // Resume a paused solver so finish can join it; callers that want
        // to stop early cancel first (then this still exits as cancelled).
        std::lock_guard<std::mutex> lk(session->pause_mu);
        session->pause_requested = false;
    }
    session->pause_cv.notify_all();
    if (session->worker.joinable()) session->worker.join();
    double fbuf[3], mbuf[3], dbuf[8];
    session->solver.finalize(force ? force : fbuf, moment ? moment : mbuf,
                             diag ? diag : dbuf, nullptr, cp_out);
    if (session->solver.diverged) {
        set_error("lbm: diverged (max velocity / NaN)");
        return 2;
    }
    if (session->solver.cancelled) {
        set_error("lbm: cancelled");
        return 3;
    }
    return 0;
}

extern "C" int aero_advect(const float* field, const int dims[3],
                           const double box[6], float* particles, int n,
                           double dt) {
    if (!field || !dims || !box || !particles || n < 0 ||
        dims[0] < 1 || dims[1] < 1 || dims[2] < 1 ||
        !(box[3] > box[0]) || !(box[4] > box[1]) || !(box[5] > box[2]) ||
        !std::isfinite(dt)) {
        set_error("advect: bad inputs");
        return -1;
    }
    if (n == 0 || dt == 0) return 0;
    // Trilinear sample of u,v,w; samples sit at snapshot cell centres.
    // Returns false outside the box (or for non-finite positions).
    auto sample = [&](double px, double py, double pz, double v[3]) {
        double p[3] = {px, py, pz};
        int i0[3], i1[3];
        double t[3];
        for (int a = 0; a < 3; a++) {
            if (!std::isfinite(p[a]) || p[a] < box[a] || p[a] > box[a + 3])
                return false;
            double g = (p[a] - box[a]) / (box[a + 3] - box[a]) * dims[a] - 0.5;
            g = std::max(0.0, std::min(g, (double)dims[a] - 1.0));
            i0[a] = (int)std::floor(g);
            if (i0[a] >= dims[a] - 1) { i0[a] = dims[a] - 1; i1[a] = i0[a]; t[a] = 0; }
            else { i1[a] = i0[a] + 1; t[a] = g - i0[a]; }
        }
        v[0] = v[1] = v[2] = 0;
        for (int cz = 0; cz < 2; cz++)
        for (int cy = 0; cy < 2; cy++)
        for (int cx = 0; cx < 2; cx++) {
            double w = (cx ? t[0] : 1.0 - t[0]) * (cy ? t[1] : 1.0 - t[1]) *
                       (cz ? t[2] : 1.0 - t[2]);
            if (w == 0) continue;
            int ix = cx ? i1[0] : i0[0];
            int iy = cy ? i1[1] : i0[1];
            int iz = cz ? i1[2] : i0[2];
            const float* c = field + ((size_t)(iz * dims[1] + iy) * dims[0] + ix) * 4;
            v[0] += w * c[0];
            v[1] += w * c[1];
            v[2] += w * c[2];
        }
        return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
    };
    const double kNearZero2 = 1e-18;  // (1e-9 m/s)^2: solid / stagnation
    int moved = 0;
    for (int i = 0; i < n; i++) {
        float* p = particles + (size_t)i * 3;
        double v1[3];
        if (!sample(p[0], p[1], p[2], v1)) continue;  // outside box: stays
        if (v1[0] * v1[0] + v1[1] * v1[1] + v1[2] * v1[2] < kNearZero2)
            continue;  // solid / near-zero velocity: stays
        double mid[3] = {p[0] + 0.5 * dt * v1[0], p[1] + 0.5 * dt * v1[1],
                         p[2] + 0.5 * dt * v1[2]};
        double v2[3], disp[3];
        if (!sample(mid[0], mid[1], mid[2], v2)) {
            // Midpoint left the box: Euler step so the particle leaves too
            // (caller reseeds) instead of sticking at the face.
            disp[0] = dt * v1[0]; disp[1] = dt * v1[1]; disp[2] = dt * v1[2];
        } else if (v2[0] * v2[0] + v2[1] * v2[1] + v2[2] * v2[2] < kNearZero2) {
            continue;  // midpoint in solid/stagnation: do not penetrate
        } else {
            disp[0] = dt * v2[0]; disp[1] = dt * v2[1]; disp[2] = dt * v2[2];
        }
        float np[3] = {(float)(p[0] + disp[0]), (float)(p[1] + disp[1]),
                       (float)(p[2] + disp[2])};
        if (np[0] != p[0] || np[1] != p[1] || np[2] != p[2]) {
            p[0] = np[0]; p[1] = np[1]; p[2] = np[2];
            moved++;
        }
    }
    return moved;
}
