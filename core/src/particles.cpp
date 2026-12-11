// AeroLab core: tracer particles with line trails through a snapshot field
// (v1.4). One shared implementation for iPad/web/host tests; see the
// aero_particles_* contract in aerocore.h. Summary of the semantics that
// matter here:
//  - Trails never fade (alpha exactly 1.0) and have no head/tail marker.
//  - Lifetime is 3 passes through the domain; pass respawns are uniformly
//    random in the upstream slab, replacement after the 3rd pass (or the
//    generous max_age / stuck fallbacks) is a fresh volume-random spawn.
//  - With a solid mask, positions and trail vertices never enter a solid
//    cell: substepped RK2, candidate + segment rejection, one tangential
//    slide retry, then stay-and-accumulate-stuck.
#include "internal.h"
#include "aerocore.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <vector>

using namespace aero;

namespace {

// splitmix64: small, fast, reproducible across platforms (integer only).
struct Rng {
    uint64_t s;
    uint64_t next() {
        s += 0x9E3779B97F4A7C15ULL;
        uint64_t z = s;
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
        return z ^ (z >> 31);
    }
    double uniform() {  // [0, 1)
        return (double)(next() >> 11) * (1.0 / 9007199254740992.0);
    }
};
constexpr uint64_t kDefaultSeed = 0xA0761D6478BD642FULL;
constexpr int kPassesPerLife = 3;       // initial pass + 2 more
constexpr double kStuckLimit = 1.5;     // display-seconds
constexpr double kNearZero = 1e-9;      // m/s, as in aero_advect
constexpr int kMaxSubsteps = 10000;     // per particle per step call

struct TrailPt {
    double p[3] = {0, 0, 0};
    float speed = 0;
};
struct Particle {
    double pos[3] = {0, 0, 0};
    bool spawned = false;
    double age = 0;        // display-seconds since (re)spawn + stagger
    double stuck = 0;      // display-seconds without progress
    int passes = kPassesPerLife;  // passes remaining, including current
    std::vector<TrailPt> ring;    // size = trail_len
    int head = 0;                 // next write index
    int count = 0;                // valid points, <= trail_len
};
struct System {
    int n = 0;
    int trail_len = 0;
    Rng rng{0};
    std::vector<Particle> ps;
    std::mutex mu;  // serializes calls on this id
};

struct Registry {
    std::mutex mu;
    std::map<int, std::shared_ptr<System>> systems;
    int next_id = 0;  // ids are never reused, so a stale id cannot alias
};
Registry& registry() {
    static Registry r;
    return r;
}
std::shared_ptr<System> lookup(int id, bool erase = false) {
    Registry& r = registry();
    std::lock_guard<std::mutex> lk(r.mu);
    auto it = r.systems.find(id);
    if (it == r.systems.end()) return nullptr;
    std::shared_ptr<System> s = it->second;
    if (erase) r.systems.erase(it);
    return s;
}

// Read-only view of one snapshot field + optional solid mask for a step.
struct FieldView {
    const float* field = nullptr;
    const unsigned char* solid = nullptr;  // NULL = no exclusion
    int dims[3] = {0, 0, 0};
    double box[6] = {0, 0, 0, 0, 0, 0};
    double ext[3] = {0, 0, 0};
    double cell[3] = {0, 0, 0};
    double min_cell = 0;

    bool inside(const double p[3]) const {
        for (int a = 0; a < 3; a++)
            if (!std::isfinite(p[a]) || p[a] < box[a] || p[a] > box[a + 3])
                return false;
        return true;
    }
    void cell_of(const double p[3], int idx[3]) const {
        for (int a = 0; a < 3; a++) {
            int i = (int)std::floor((p[a] - box[a]) / ext[a] * dims[a]);
            idx[a] = std::max(0, std::min(i, dims[a] - 1));
        }
    }
    bool is_solid(const double p[3]) const {
        if (!solid || !inside(p)) return false;
        int idx[3];
        cell_of(p, idx);
        return solid[((size_t)idx[2] * dims[1] + idx[1]) * dims[0] + idx[0]] != 0;
    }
    bool solid_cell(int ix, int iy, int iz) const {
        ix = std::max(0, std::min(ix, dims[0] - 1));
        iy = std::max(0, std::min(iy, dims[1] - 1));
        iz = std::max(0, std::min(iz, dims[2] - 1));
        return solid[((size_t)iz * dims[1] + iy) * dims[0] + ix] != 0;
    }
    // First solid sample point along segment a->b (interior samples every
    // ~0.2 cell), so a substep cannot tunnel through a cell corner even
    // when both endpoints are fluid. Returns false if the segment is clear.
    bool segment_hits_solid(const double a[3], const double b[3],
                            double hit[3]) const {
        if (!solid) return false;
        double d[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
        double dist = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
        int steps = (int)std::ceil(dist / (0.2 * min_cell));
        for (int i = 1; i < steps; i++) {
            double t = (double)i / steps;
            double p[3] = {a[0] + t * d[0], a[1] + t * d[1], a[2] + t * d[2]};
            if (is_solid(p)) {
                hit[0] = p[0]; hit[1] = p[1]; hit[2] = p[2];
                return true;
            }
        }
        return false;
    }
    // Outward surface normal estimate at a solid point, from the mask
    // gradient (solid indicator increases into the body, so the outward
    // normal is the negated gradient). False if the gradient vanishes
    // (e.g. deep inside a large solid block).
    bool surface_normal(const double p[3], double n[3]) const {
        if (!solid) return false;
        int idx[3];
        cell_of(p, idx);
        double g[3];
        for (int a = 0; a < 3; a++) {
            int plus[3] = {idx[0], idx[1], idx[2]};
            int minus[3] = {idx[0], idx[1], idx[2]};
            plus[a]++; minus[a]--;
            g[a] = (solid_cell(plus[0], plus[1], plus[2]) ? 1.0 : 0.0) -
                   (solid_cell(minus[0], minus[1], minus[2]) ? 1.0 : 0.0);
        }
        double len = std::sqrt(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]);
        if (len == 0) return false;
        n[0] = -g[0] / len; n[1] = -g[1] / len; n[2] = -g[2] / len;
        return true;
    }
    // Trilinear sample of u,v,w; samples sit at snapshot cell centres,
    // coordinates clamp at the box faces (aero_advect conventions).
    // False outside the box or for non-finite position/velocity.
    bool sample(const double p[3], double v[3]) const {
        int i0[3], i1[3];
        double t[3];
        for (int a = 0; a < 3; a++) {
            if (!std::isfinite(p[a]) || p[a] < box[a] || p[a] > box[a + 3])
                return false;
            double g = (p[a] - box[a]) / ext[a] * dims[a] - 0.5;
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
    }
};

void record(System& sys, Particle& p, const FieldView& fv) {
    double v[3];
    TrailPt pt;
    pt.p[0] = p.pos[0]; pt.p[1] = p.pos[1]; pt.p[2] = p.pos[2];
    pt.speed = fv.sample(p.pos, v)
                   ? (float)std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
                   : 0.0f;
    p.ring[p.head] = pt;
    p.head = (p.head + 1) % sys.trail_len;
    if (p.count < sys.trail_len) p.count++;
}

// Uniformly random point in the box, rejection-sampled outside solid.
// Fallback (nearly-all-solid domain): first fluid cell centre found from
// a random scan offset. False only if every cell is solid.
bool spawn_volume_point(System& sys, const FieldView& fv, double pos[3]) {
    for (int tries = 0; tries < 256; tries++) {
        for (int a = 0; a < 3; a++)
            pos[a] = fv.box[a] + sys.rng.uniform() * fv.ext[a];
        if (!fv.is_solid(pos)) return true;
    }
    if (!fv.solid) return true;  // unreachable: first try accepted
    size_t total = (size_t)fv.dims[0] * fv.dims[1] * fv.dims[2];
    size_t start = (size_t)(sys.rng.next() % total);
    for (size_t k = 0; k < total; k++) {
        size_t i = (start + k) % total;
        if (fv.solid[i]) continue;
        int ix = (int)(i % (size_t)fv.dims[0]);
        int iy = (int)((i / (size_t)fv.dims[0]) % (size_t)fv.dims[1]);
        int iz = (int)(i / ((size_t)fv.dims[0] * fv.dims[1]));
        pos[0] = fv.box[0] + (ix + 0.5) * fv.cell[0];
        pos[1] = fv.box[1] + (iy + 0.5) * fv.cell[1];
        pos[2] = fv.box[2] + (iz + 0.5) * fv.cell[2];
        return true;
    }
    return false;
}

// Uniformly random point in the upstream slab: projection along the unit
// wind direction w within the 3%-8% of domain extent nearest the inflow
// side, random across the full cross-section. Constructive sampling in a
// wind-aligned frame with rejection to the box / outside solid; falls
// back to volume rejection, then to a volume spawn (slab all solid).
bool spawn_upstream_point(System& sys, const FieldView& fv, const double w[3],
                          double pos[3]) {
    double centre[3], half_w = 0;
    for (int a = 0; a < 3; a++) {
        centre[a] = 0.5 * (fv.box[a] + fv.box[a + 3]);
        half_w += std::fabs(w[a]) * fv.ext[a] * 0.5;
    }
    double s_lo = -half_w + 0.03 * 2.0 * half_w;
    double s_hi = -half_w + 0.08 * 2.0 * half_w;
    // Orthonormal basis (w, u, v): u from the axis least aligned with w.
    int axis = 0;
    if (std::fabs(w[1]) < std::fabs(w[axis])) axis = 1;
    if (std::fabs(w[2]) < std::fabs(w[axis])) axis = 2;
    double e[3] = {0, 0, 0};
    e[axis] = 1.0;
    double u[3] = {w[1] * e[2] - w[2] * e[1], w[2] * e[0] - w[0] * e[2],
                   w[0] * e[1] - w[1] * e[0]};
    double ulen = std::sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]);
    for (int a = 0; a < 3; a++) u[a] /= ulen;
    double v[3] = {w[1] * u[2] - w[2] * u[1], w[2] * u[0] - w[0] * u[2],
                   w[0] * u[1] - w[1] * u[0]};
    double half_u = 0, half_v = 0;
    for (int a = 0; a < 3; a++) {
        half_u += std::fabs(u[a]) * fv.ext[a] * 0.5;
        half_v += std::fabs(v[a]) * fv.ext[a] * 0.5;
    }
    for (int tries = 0; tries < 1024; tries++) {
        double s = s_lo + sys.rng.uniform() * (s_hi - s_lo);
        double tu = (2.0 * sys.rng.uniform() - 1.0) * half_u;
        double tv = (2.0 * sys.rng.uniform() - 1.0) * half_v;
        for (int a = 0; a < 3; a++)
            pos[a] = centre[a] + s * w[a] + tu * u[a] + tv * v[a];
        if (fv.inside(pos) && !fv.is_solid(pos)) return true;
    }
    for (int tries = 0; tries < 4096; tries++) {
        double cand[3];
        for (int a = 0; a < 3; a++)
            cand[a] = fv.box[a] + sys.rng.uniform() * fv.ext[a];
        double s = 0;
        for (int a = 0; a < 3; a++) s += (cand[a] - centre[a]) * w[a];
        if (s >= s_lo && s <= s_hi && !fv.is_solid(cand)) {
            pos[0] = cand[0]; pos[1] = cand[1]; pos[2] = cand[2];
            return true;
        }
    }
    return spawn_volume_point(sys, fv, pos);
}

// Place a particle at a spawn point, clear its trail, record the spawn
// point. fresh=true: new life (passes reset, randomized age stagger,
// volume spawn). fresh=false: next pass (upstream spawn, age 0, passes
// already decremented by the caller). False if no fluid spawn exists
// (all-solid domain): particle stays unspawned and retries next step.
bool spawn_particle(System& sys, Particle& p, const FieldView& fv,
                    const double w[3], double max_age, bool fresh) {
    double pos[3];
    bool ok = fresh ? spawn_volume_point(sys, fv, pos)
                    : spawn_upstream_point(sys, fv, w, pos);
    p.head = 0;
    p.count = 0;
    p.stuck = 0;
    if (!ok) {
        p.spawned = false;
        return false;
    }
    p.pos[0] = pos[0]; p.pos[1] = pos[1]; p.pos[2] = pos[2];
    p.spawned = true;
    if (fresh) {
        p.passes = kPassesPerLife;
        p.age = sys.rng.uniform() * (max_age > 0 ? max_age : 10.0);
    } else {
        p.age = 0;
    }
    record(sys, p, fv);
    return true;
}

void step_particle(System& sys, Particle& p, const FieldView& fv,
                   const double w[3], double dt, double max_age) {
    if (!p.spawned) {
        // Initial spawn (volume-random, staggered age), then advect in
        // this same step so the trail starts growing immediately.
        if (!spawn_particle(sys, p, fv, w, max_age, /*fresh=*/true)) return;
    } else {
        p.age += dt;
        if (max_age > 0 && p.age > max_age) {
            // Age fallback: despawn + fresh replacement, no advection
            // this step (trail is the single spawn point).
            spawn_particle(sys, p, fv, w, max_age, /*fresh=*/true);
            return;
        }
    }

    double remaining = dt;
    for (int iter = 0; remaining > 0 && iter < kMaxSubsteps; iter++) {
        double v1[3];
        if (!fv.sample(p.pos, v1)) {  // outside box / non-finite field
            p.stuck += remaining;
            break;
        }
        double speed = std::sqrt(v1[0] * v1[0] + v1[1] * v1[1] + v1[2] * v1[2]);
        if (speed < kNearZero) {  // stagnation / zero-field body interior
            p.stuck += remaining;
            break;
        }
        // Substep so the nominal move is at most ~0.4 snapshot cell.
        double h = std::min(remaining, 0.4 * fv.min_cell / speed);
        double mid[3] = {p.pos[0] + 0.5 * h * v1[0], p.pos[1] + 0.5 * h * v1[1],
                         p.pos[2] + 0.5 * h * v1[2]};
        double disp[3];
        double v2[3];
        if (!fv.inside(mid) || !fv.sample(mid, v2)) {
            // Midpoint left the box: Euler step so the particle leaves
            // too (completing its pass) instead of sticking at the face.
            disp[0] = h * v1[0]; disp[1] = h * v1[1]; disp[2] = h * v1[2];
        } else {
            disp[0] = h * v2[0]; disp[1] = h * v2[1]; disp[2] = h * v2[2];
        }
        double cand[3] = {p.pos[0] + disp[0], p.pos[1] + disp[1],
                          p.pos[2] + disp[2]};
        if (!fv.inside(cand)) {
            // Pass complete (any face). Respawn upstream if passes
            // remain, else despawn + fresh replacement. No further
            // advection this step; trail was cleared by the spawn.
            if (--p.passes > 0)
                spawn_particle(sys, p, fv, w, max_age, /*fresh=*/false);
            else
                spawn_particle(sys, p, fv, w, max_age, /*fresh=*/true);
            return;
        }
        double hit[3] = {0, 0, 0};
        bool collides = fv.solid &&
                        (fv.is_solid(cand) ||
                         fv.segment_hits_solid(p.pos, cand, hit));
        if (collides) {
            // Slide: project the displacement onto the tangent plane at
            // the collision point and retry once.
            const double* at = fv.is_solid(cand) ? cand : hit;
            double n[3];
            bool slid = false;
            if (fv.surface_normal(at, n)) {
                double dn = disp[0] * n[0] + disp[1] * n[1] + disp[2] * n[2];
                double td[3] = {disp[0] - dn * n[0], disp[1] - dn * n[1],
                                disp[2] - dn * n[2]};
                double tlen = std::sqrt(td[0] * td[0] + td[1] * td[1] +
                                        td[2] * td[2]);
                double dlen = std::sqrt(disp[0] * disp[0] + disp[1] * disp[1] +
                                        disp[2] * disp[2]);
                double cand2[3] = {p.pos[0] + td[0], p.pos[1] + td[1],
                                   p.pos[2] + td[2]};
                double hit2[3] = {0, 0, 0};
                if (tlen >= 0.1 * dlen && fv.inside(cand2) &&
                    !fv.is_solid(cand2) &&
                    !fv.segment_hits_solid(p.pos, cand2, hit2)) {
                    p.pos[0] = cand2[0]; p.pos[1] = cand2[1]; p.pos[2] = cand2[2];
                    p.stuck = 0;  // tangential progress around the body
                    slid = true;
                }
            }
            if (!slid) {
                // Stay at the last fluid position; the rest of this
                // step's time counts as stuck.
                p.stuck += remaining;
                break;
            }
            remaining -= h;
            continue;
        }
        // Accept the RK2 candidate (fluid, segment clear of solid).
        double moved = std::sqrt(disp[0] * disp[0] + disp[1] * disp[1] +
                                 disp[2] * disp[2]);
        p.pos[0] = cand[0]; p.pos[1] = cand[1]; p.pos[2] = cand[2];
        if (moved < 0.1 * speed * h)
            p.stuck += h;  // midpoint velocity collapsed (stagnation)
        else
            p.stuck = 0;
        remaining -= h;
    }

    if (p.stuck > kStuckLimit) {
        // Stuck fallback: despawn + fresh replacement.
        spawn_particle(sys, p, fv, w, max_age, /*fresh=*/true);
        return;
    }
    record(sys, p, fv);
}

}  // namespace

extern "C" int aero_particles_create(int n, int trail_len,
                                     unsigned long long seed) {
    if (n < 1 || n > 20000 || trail_len < 2 || trail_len > 128) {
        set_error("particles: n must be 1..20000, trail_len 2..128");
        return -1;
    }
    auto sys = std::make_shared<System>();
    sys->n = n;
    sys->trail_len = trail_len;
    sys->rng.s = seed != 0 ? (uint64_t)seed : kDefaultSeed;
    sys->ps.resize(n);
    for (Particle& p : sys->ps) p.ring.resize(trail_len);
    Registry& r = registry();
    std::lock_guard<std::mutex> lk(r.mu);
    int id = r.next_id++;
    r.systems[id] = sys;
    return id;
}

extern "C" int aero_particles_step(int id, const float* field,
                                   const unsigned char* solid,
                                   const int dims[3], const double box[6],
                                   const double wind_dir[3], double dt,
                                   double max_age) {
    auto sys = lookup(id);
    if (!sys) { set_error("particles: bad id"); return -1; }
    if (!field || !dims || !box || dims[0] < 1 || dims[1] < 1 || dims[2] < 1 ||
        !std::isfinite(dt) || dt < 0 || !std::isfinite(max_age)) {
        set_error("particles: bad inputs");
        return -1;
    }
    FieldView fv;
    fv.field = field;
    fv.solid = solid;
    for (int a = 0; a < 3; a++) {
        fv.dims[a] = dims[a];
        fv.box[a] = box[a];
        fv.box[a + 3] = box[a + 3];
        fv.ext[a] = box[a + 3] - box[a];
        if (!std::isfinite(fv.box[a]) || !std::isfinite(fv.box[a + 3]) ||
            !(fv.ext[a] > 0)) {
            set_error("particles: bad box");
            return -1;
        }
        fv.cell[a] = fv.ext[a] / fv.dims[a];
    }
    fv.min_cell = std::min(fv.cell[0], std::min(fv.cell[1], fv.cell[2]));
    double w[3] = {1, 0, 0};  // NULL / zero wind_dir means +X
    if (wind_dir) {
        if (!std::isfinite(wind_dir[0]) || !std::isfinite(wind_dir[1]) ||
            !std::isfinite(wind_dir[2])) {
            set_error("particles: bad wind_dir");
            return -1;
        }
        double len = std::sqrt(wind_dir[0] * wind_dir[0] +
                               wind_dir[1] * wind_dir[1] +
                               wind_dir[2] * wind_dir[2]);
        if (len > 0) {
            w[0] = wind_dir[0] / len;
            w[1] = wind_dir[1] / len;
            w[2] = wind_dir[2] / len;
        }
    }
    if (dt == 0) return 0;  // paused: strict no-op, nothing spawns/moves
    std::lock_guard<std::mutex> lk(sys->mu);
    for (Particle& p : sys->ps) step_particle(*sys, p, fv, w, dt, max_age);
    return 0;
}

extern "C" int aero_particles_trails(int id, float* verts_out, int max_verts) {
    auto sys = lookup(id);
    if (!sys || max_verts < 0) { set_error("particles: bad id/max_verts"); return -1; }
    std::lock_guard<std::mutex> lk(sys->mu);
    long long total = 0;
    for (const Particle& p : sys->ps)
        if (p.count >= 2) total += 2LL * (p.count - 1);
    if (!verts_out) return (int)total;  // sizing query, max_verts ignored
    long long budget = max_verts / 2;   // whole segments only
    long long written = 0;
    for (const Particle& p : sys->ps) {
        if (p.count < 2 || budget <= 0) continue;
        int start = (p.head - p.count + sys->trail_len) % sys->trail_len;
        for (int i = 0; i + 1 < p.count && budget > 0; i++, budget--) {
            const TrailPt& a = p.ring[(start + i) % sys->trail_len];
            const TrailPt& b = p.ring[(start + i + 1) % sys->trail_len];
            float* dst = verts_out + (size_t)written * 5;
            dst[0] = (float)a.p[0]; dst[1] = (float)a.p[1];
            dst[2] = (float)a.p[2]; dst[3] = a.speed; dst[4] = 1.0f;
            dst[5] = (float)b.p[0]; dst[6] = (float)b.p[1];
            dst[7] = (float)b.p[2]; dst[8] = b.speed; dst[9] = 1.0f;
            written += 2;
        }
    }
    return (int)written;
}

extern "C" int aero_particles_positions(int id, float* pos_out, int max_n) {
    auto sys = lookup(id);
    if (!sys || max_n < 0) { set_error("particles: bad id/max_n"); return -1; }
    if (!pos_out) return sys->n;  // sizing query, max_n ignored
    std::lock_guard<std::mutex> lk(sys->mu);
    int count = std::min(max_n, sys->n);
    for (int i = 0; i < count; i++) {
        pos_out[i * 3 + 0] = (float)sys->ps[i].pos[0];
        pos_out[i * 3 + 1] = (float)sys->ps[i].pos[1];
        pos_out[i * 3 + 2] = (float)sys->ps[i].pos[2];
    }
    return count;
}

extern "C" void aero_particles_free(int id) { lookup(id, /*erase=*/true); }
