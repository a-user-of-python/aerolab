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
#include "internal.h"
#include "aerocore.h"

#include <algorithm>
#include <atomic>
#include <cstring>
#include <functional>
#include <map>
#include <memory>
#ifndef __EMSCRIPTEN__
#include <condition_variable>
#include <mutex>
#include <thread>
#endif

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
    Mesh* m = mesh_get(h);
    if (!m || m->t.empty()) { set_error("lbm: bad mesh handle"); return 1; }
    if (nx < 8 || ny < 8 || nz < 8 || domain_x <= 0 || domain_y <= 0 || domain_z <= 0 ||
        rho <= 0 || ref_area <= 0 || steps <= 0 || !sources || n_sources <= 0) {
        set_error("lbm: bad grid/domain/source inputs"); return 1;
    }
    std::vector<Source> src;
    Vec3 inlet_vel{0, 0, 0};
    bool have_global = false;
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
    if (src.empty()) { set_error("lbm: no valid sources"); return 1; }
    double u_ref = have_global ? norm(inlet_vel) : max_local_speed;
    if (u_ref <= 0) { // cancelling global sources: fall back to max speed
        u_ref = 0;
        for (auto& s : src) u_ref = std::max(u_ref, s.speed);
        inlet_vel = src[0].dir * src[0].speed;
    }
    Vec3 ref_dir = have_global ? normalized(inlet_vel) : src[0].dir;

    const double u_lat_ref = 0.07;
    double vel_scale = u_lat_ref / u_ref; // physical -> lattice velocity
    Vec3 inlet_lat = inlet_vel * vel_scale;
    double dx = domain_x / nx, dy = domain_y / ny, dz = domain_z / nz;
    double dx_avg = (dx + dy + dz) / 3.0;
    Vec3 centroid = mesh_centroid(*m);
    Vec3 origin = centroid - Vec3{domain_x, domain_y, domain_z} * 0.5; // min corner
    auto cell_center = [&](int ix, int iy, int iz) {
        return Vec3{origin.x + (ix + 0.5) * dx, origin.y + (iy + 0.5) * dy,
                    origin.z + (iz + 0.5) * dz};
    };
    const int N = nx * ny * nz;
    auto idx = [&](int ix, int iy, int iz) { return (iz * ny + iy) * nx + ix; };

    // ---- Voxelize: ray casting along +X per (y,z) row, per component ----
    std::vector<char> solid(N, 0);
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
    long solid_cells = 0;
    for (char s : solid) solid_cells += s;
    diag[6] = (double)solid_cells;

    // Face classification.
    int inlet_axis = -1, inlet_side = 0; // side 0 = min face, 1 = max face
    if (have_global) {
        double comps[3] = {inlet_vel.x, inlet_vel.y, inlet_vel.z};
        inlet_axis = 0;
        for (int a = 1; a < 3; a++) if (std::fabs(comps[a]) > std::fabs(comps[inlet_axis])) inlet_axis = a;
        inlet_side = comps[inlet_axis] > 0 ? 0 : 1;
    }
    bool face_solid[3][2] = {};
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
    std::vector<char> in_source(N, 0);
    std::vector<std::array<float, 3>> source_vel(N);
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
    std::vector<BoundaryLink> links;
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
    double tau0 = 0.5 + 3.0 * nu_lat;
    tau0 = std::max(0.51, std::min(tau0, 2.0)); // stability clamp (see header comment)
    const double Cs = 0.07;

    std::vector<float> f_old((size_t)19 * N), f_new((size_t)19 * N);
    Vec3 u_init = have_global ? inlet_lat : Vec3{0, 0, 0};
    for (int i = 0; i < N; i++) {
        Vec3 u = solid[i] ? Vec3{0, 0, 0} : u_init;
        for (int q = 0; q < 19; q++) {
            float v = (float)feq_q(q, 1.0, u.x, u.y, u.z);
            f_old[(size_t)i * 19 + q] = v;
            f_new[(size_t)i * 19 + q] = v;
        }
    }
    int offset[19];
    for (int q = 0; q < 19; q++) offset[q] = CZ[q] * ny * nx + CY[q] * nx + CX[q];

    // Wall-distance fraction q for each boundary link (Bouzidi interpolation):
    // ray from the fluid cell centre along the link direction, first mesh hit.
    std::vector<float> link_q((size_t)N * 19, 0.5f);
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
    // Reflected distribution for a boundary link (direction i into solid),
    // Bouzidi linear interpolation. fo = post-collision distributions.
    auto reflected = [&](const float* fo, int cell, int i) -> float {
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
    };


    std::vector<double> max_u2_per_z(nz, 0);
    std::atomic<bool> nan_seen{false};
    double force_scale = rho * dx_avg * dx_avg * u_ref * u_ref / (u_lat_ref * u_lat_ref);
    Vec3 force_avg{}, moment_avg{};
    long avg_count = 0;
    int avg_start = steps - std::max(50, steps / 5);
    Vec3 prev_window_force{};
    bool have_prev_window = false;
    Vec3 window_force_sum{};
    long window_count = 0;
    double residual = 1.0;
    int steps_done = 0;
    bool diverged = false, cancelled = false;

    auto step_range = [&](int iz0, int iz1, const float* fo, float* fn) {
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
    };

#ifndef __EMSCRIPTEN__
    unsigned hw_threads = std::thread::hardware_concurrency();
    std::unique_ptr<SlabPool> pool;
    if (hw_threads > 1 && nz >= 8 && N > 20000) pool = std::make_unique<SlabPool>(hw_threads);
#endif
    for (int step = 0; step < steps; step++) {
        // Momentum-exchange force from post-collision distributions.
        Vec3 F_lat{}, M_lat{};
        for (auto& lk : links) {
            double fv = (double)f_old[(size_t)lk.cell * 19 + lk.dir] +
                        reflected(f_old.data(), lk.cell, lk.dir);
            Vec3 fl{CX[lk.dir] * fv, CY[lk.dir] * fv, CZ[lk.dir] * fv};
            F_lat += fl;
            M_lat += cross(lk.r, fl);
        }
        Vec3 F_phys = F_lat * force_scale;
        window_force_sum += F_phys;
        window_count++;
        if (step >= avg_start) {
            force_avg += F_phys;
            moment_avg += M_lat * force_scale;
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
            diag[4] = max_u_lat / vel_scale;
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
                if (progress_cb((double)(step + 1) / steps, residual, user) != 0) {
                    cancelled = true; break;
                }
            }
        }
    }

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
    diag[5] = diverged ? 1 : 0;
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
    if (diverged) { set_error("lbm: diverged (max velocity / NaN)"); return 2; }
    if (cancelled) { set_error("lbm: cancelled by progress callback"); return 3; }
    return 0;
}
