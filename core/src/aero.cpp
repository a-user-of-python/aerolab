// AeroLab core: ISA, panel method, VLM, lifting line, section analysis,
// drag buildup, rigid-body step, fly analysis.
// Conventions: +X aft, +Y up, +Z starboard. Wind = air velocity rel. object.
#include "internal.h"
#include "aerocore.h"

#include <algorithm>
#include <cstring>
#include <map>
#ifndef __EMSCRIPTEN__
#include <thread>
#endif

using namespace aero;

namespace aero {
// Dense Gaussian elimination with partial pivoting; A and b destroyed.
bool solve_dense(std::vector<double>& A, std::vector<double>& b, std::vector<double>& x, int n) {
    x.assign(n, 0);
    std::vector<int> perm(n);
    for (int i = 0; i < n; i++) perm[i] = i;
    for (int col = 0; col < n; col++) {
        int piv = col;
        double best = std::fabs(A[(size_t)col * n + col]);
        for (int r = col + 1; r < n; r++) {
            double v = std::fabs(A[(size_t)r * n + col]);
            if (v > best) { best = v; piv = r; }
        }
        if (best < 1e-14) return false;
        if (piv != col) {
            for (int c = col; c < n; c++) std::swap(A[(size_t)col * n + c], A[(size_t)piv * n + c]);
            std::swap(b[col], b[piv]);
        }
        double d = A[(size_t)col * n + col];
        auto eliminate_rows = [&](int r0, int r1) {
            for (int r = r0; r < r1; r++) {
                double f = A[(size_t)r * n + col] / d;
                if (f == 0) continue;
                A[(size_t)r * n + col] = 0;
                double* row = &A[(size_t)r * n];
                const double* prow = &A[(size_t)col * n];
                for (int c = col + 1; c < n; c++) row[c] -= f * prow[c];
                b[r] -= f * b[col];
            }
        };
#ifndef __EMSCRIPTEN__
        int remaining = n - col - 1;
        unsigned hw = std::thread::hardware_concurrency();
        if (remaining > 256 && hw > 1) {
            unsigned nt = std::min(hw, 8u);
            std::vector<std::thread> th;
            int chunk = (remaining + (int)nt - 1) / (int)nt;
            for (unsigned t = 0; t < nt; t++) {
                int r0 = col + 1 + (int)t * chunk;
                int r1 = std::min(n, r0 + chunk);
                if (r0 < r1) th.emplace_back(eliminate_rows, r0, r1);
            }
            for (auto& t : th) t.join();
        } else
#endif
            eliminate_rows(col + 1, n);
    }
    for (int i = n - 1; i >= 0; i--) {
        double s = b[i];
        for (int c = i + 1; c < n; c++) s -= A[(size_t)i * n + c] * x[c];
        x[i] = s / A[(size_t)i * n + i];
    }
    return true;
}
} // namespace aero

namespace {
// Run fn(begin,end) over [0,n) split across threads (single-thread on wasm).
template <typename F>
void parallel_for(int n, F fn) {
#ifndef __EMSCRIPTEN__
    unsigned hw = std::thread::hardware_concurrency();
    if (n > 512 && hw > 1) {
        unsigned nt = std::min(hw, 8u);
        std::vector<std::thread> th;
        int chunk = (n + (int)nt - 1) / (int)nt;
        for (unsigned t = 0; t < nt; t++) {
            int b = (int)t * chunk, e = std::min(n, b + chunk);
            if (b < e) th.emplace_back([&, b, e] { fn(b, e); });
        }
        for (auto& t : th) t.join();
        return;
    }
#endif
    fn(0, n);
}
} // namespace

// ---------------- ISA / basic ----------------
extern "C" void aero_isa(double altitude_m, double out[6]) {
    const double T0 = 288.15, p0 = 101325.0, lapse = 0.0065, R = 287.05287, g = 9.80665;
    double h = std::max(-500.0, std::min(altitude_m, 20000.0));
    double T, p;
    if (h <= 11000.0) {
        T = T0 - lapse * h;
        p = p0 * std::pow(T / T0, g / (R * lapse));
    } else {
        T = 216.65;
        double p11 = p0 * std::pow(T / T0, g / (R * lapse));
        p = p11 * std::exp(-g * (h - 11000.0) / (R * T));
    }
    double rho = p / (R * T);
    // Sutherland viscosity.
    double mu = 1.458e-6 * std::pow(T, 1.5) / (T + 110.4);
    double a = std::sqrt(1.4 * R * T);
    out[0] = rho; out[1] = T; out[2] = p; out[3] = mu; out[4] = a; out[5] = mu / rho;
}

extern "C" void aero_basic(double rho, double speed, double mu, double sound,
                           double ref_area, double ref_len, double cd, double cl, double out[5]) {
    double q = 0.5 * rho * speed * speed;
    out[0] = q;
    out[1] = (mu > 0) ? rho * speed * ref_len / mu : 0;
    out[2] = (sound > 0) ? speed / sound : 0;
    out[3] = q * ref_area * cd;
    out[4] = q * ref_area * cl;
}

// ---------------- Panel method ----------------
// Constant-strength source panels, Neumann BC (Hess & Smith style, source-only
// variant). Exact analytic influence of a triangular source panel:
//   V(r) = (sigma/4pi) * integral_panel (r-r')/|r-r'|^3 dS'
// Normal component uses the signed solid angle; tangential components reduce
// to edge line integrals  (sigma/4pi) * sum_edges n'_edge * int ds/|r-r'|
// where n'_edge is the outward in-plane edge normal.
// Limitation: no wake/Kutta condition, so a closed wing section produces
// (correctly for pure potential flow without circulation) near-zero lift.
// Use VLM / section analysis for lifting wings. Cp on non-lifting bodies
// (sphere, cylinder, fuselage) is the validated regime.
namespace {
struct Panel {
    Vec3 c, n;
    double area = 0;
    Vec3 v[3];
};

Vec3 source_panel_velocity(const Panel& p, const Vec3& r) {
    // Solid angle (signed; negative when r is on the +n side for CCW winding).
    Vec3 A = p.v[0] - r, B = p.v[1] - r, C = p.v[2] - r;
    double la = norm(A), lb = norm(B), lc = norm(C);
    double num = dot(A, cross(B, C));
    double den = la * lb * lc + la * dot(B, C) + lb * dot(C, A) + lc * dot(A, B);
    double omega = -2.0 * std::atan2(num, den); // positive on +n side
    // Coplanar point inside the triangle (the self-panel case): the solid
    // angle jumps by 4*pi across the sheet; the principal-value (average)
    // normal velocity is zero, and the exterior limit is added separately
    // as +sigma/2 along n by the caller.
    if (std::fabs(dot(r - p.v[0], p.n)) < 1e-12) {
        Vec3 e0 = p.v[1] - p.v[0], e1 = p.v[2] - p.v[0], w = r - p.v[0];
        double d00 = dot(e0, e0), d01 = dot(e0, e1), d11 = dot(e1, e1);
        double d20 = dot(w, e0), d21 = dot(w, e1);
        double denom = d00 * d11 - d01 * d01;
        if (denom > 0) {
            double vv = (d11 * d20 - d01 * d21) / denom;
            double ww = (d00 * d21 - d01 * d20) / denom;
            if (vv >= -1e-9 && ww >= -1e-9 && vv + ww <= 1.0 + 1e-9) omega = 0;
        }
    }
    Vec3 vel = p.n * (omega / (4.0 * kPi));
    for (int e = 0; e < 3; e++) {
        Vec3 a = p.v[e], b = p.v[(e + 1) % 3];
        Vec3 edge = b - a;
        double L = norm(edge);
        if (L == 0) continue;
        Vec3 ehat = edge / L;
        Vec3 n_edge = cross(ehat, p.n); // outward in-plane normal (CCW winding)
        Vec3 w = r - a;
        double u = dot(w, ehat);
        double d2 = dot(w, w) - u * u;
        double d = std::sqrt(std::max(d2, 1e-24));
        double integral = std::asinh((L - u) / d) - std::asinh(-u / d);
        vel += n_edge * (integral / (4.0 * kPi));
    }
    return vel;
}
} // namespace

extern "C" int aero_panel(int h, double vx, double vy, double vz, double rho, double ref_area,
                          double* cp_out, double force[3], double moment[3], double diag[4]) {
    Mesh* m = mesh_get(h);
    if (!m || m->t.empty()) { set_error("panel: bad mesh handle"); return 1; }
    Vec3 vinf{vx, vy, vz};
    double speed = norm(vinf);
    if (speed <= 0 || rho <= 0 || ref_area <= 0) { set_error("panel: bad flow inputs"); return 1; }
    const int kMaxPanels = 6000;
    int tc = (int)m->t.size();
    std::vector<Panel> panels;
    std::vector<int> tri_panel(tc, -1);
    if (tc <= kMaxPanels) {
        panels.resize(tc);
        for (int i = 0; i < tc; i++) {
            auto& tr = m->t[i];
            Panel& p = panels[i];
            p.v[0] = m->v[tr[0]]; p.v[1] = m->v[tr[1]]; p.v[2] = m->v[tr[2]];
            p.c = (p.v[0] + p.v[1] + p.v[2]) / 3.0;
            Vec3 cr = cross(p.v[1] - p.v[0], p.v[2] - p.v[0]);
            p.area = 0.5 * norm(cr);
            p.n = p.area > 0 ? cr / (2.0 * p.area) : Vec3{0, 1, 0};
            tri_panel[i] = i;
        }
    } else {
        // Grid-cluster triangles by centroid into <= kMaxPanels panels.
        Vec3 mn = m->v[0], mx = m->v[0];
        for (auto& p : m->v) {
            mn.x = std::min(mn.x, p.x); mn.y = std::min(mn.y, p.y); mn.z = std::min(mn.z, p.z);
            mx.x = std::max(mx.x, p.x); mx.y = std::max(mx.y, p.y); mx.z = std::max(mx.z, p.z);
        }
        (void)mx;
        double total_area = 0;
        for (auto& tr : m->t)
            total_area += 0.5 * norm(cross(m->v[tr[1]] - m->v[tr[0]], m->v[tr[2]] - m->v[tr[0]]));
        // Voxel size from surface area (thin bodies like wings occupy few
        // 3D voxels for their triangle count, so a bbox-based size would
        // cluster far too aggressively).
        double cell = std::sqrt(total_area / kMaxPanels) * 0.8;
        std::vector<Panel> clusters;
        for (int attempt = 0; attempt < 60; attempt++) {
            std::map<std::array<long, 4>, int> grid;
            clusters.clear();
            std::fill(tri_panel.begin(), tri_panel.end(), -1);
            for (int i = 0; i < tc; i++) {
                auto& tr = m->t[i];
                Vec3 a = m->v[tr[0]], b = m->v[tr[1]], c = m->v[tr[2]];
                Vec3 cen = (a + b + c) / 3.0;
                Vec3 cr = cross(b - a, c - a);
                double area = 0.5 * norm(cr);
                // Normal bucket (dominant axis + sign) keeps opposite sides
                // of thin bodies (wing upper/lower) in separate clusters.
                Vec3 nrm = normalized(cr);
                double ax = std::fabs(nrm.x), ay = std::fabs(nrm.y), az = std::fabs(nrm.z);
                long bucket = (ax >= ay && ax >= az) ? (nrm.x >= 0 ? 0 : 1)
                            : (ay >= az) ? (nrm.y >= 0 ? 2 : 3)
                                         : (nrm.z >= 0 ? 4 : 5);
                std::array<long, 4> key{(long)std::floor((cen.x - mn.x) / cell),
                                        (long)std::floor((cen.y - mn.y) / cell),
                                        (long)std::floor((cen.z - mn.z) / cell), bucket};
                auto it = grid.find(key);
                int id;
                if (it == grid.end()) {
                    id = (int)clusters.size();
                    grid.emplace(key, id);
                    clusters.push_back(Panel{});
                } else id = it->second;
                Panel& p = clusters[id];
                p.c += cen * area;
                p.n += cr * 0.5; // area-weighted normal accumulator
                p.area += area;
                tri_panel[i] = id;
            }
            if ((int)clusters.size() > kMaxPanels) { cell *= 1.2; continue; }
            if ((int)clusters.size() < kMaxPanels * 0.55 && attempt < 20) { cell *= 0.8; continue; }
            break;
        }
        panels = clusters;
        for (auto& p : panels) {
            if (p.area > 0) p.c = p.c / p.area;
            p.n = normalized(p.n);
            if (norm(p.n) == 0) p.n = {0, 1, 0};
            // Equivalent equilateral triangle of the same area in the tangent plane.
            double side = std::sqrt(4.0 * p.area / std::sqrt(3.0));
            double R = side / std::sqrt(3.0);
            Vec3 t1 = normalized(cross(p.n, std::fabs(p.n.y) < 0.9 ? Vec3{0, 1, 0} : Vec3{1, 0, 0}));
            Vec3 t2 = cross(p.n, t1);
            for (int k = 0; k < 3; k++) {
                double th = kPi / 2 + k * 2 * kPi / 3;
                p.v[k] = p.c + (t1 * std::cos(th) + t2 * std::sin(th)) * R;
            }
        }
    }
    int n = (int)panels.size();
    std::vector<double> rhs(n), sigma(n, 0);
    for (int i = 0; i < n; i++) rhs[i] = -dot(panels[i].n, vinf);
    if (n <= 2600) {
        // Direct dense solve.
        std::vector<double> A((size_t)n * n);
        parallel_for(n, [&](int i0, int i1) {
            for (int i = i0; i < i1; i++) {
                for (int j = 0; j < n; j++) {
                    Vec3 v = source_panel_velocity(panels[j], panels[i].c);
                    double aij = dot(panels[i].n, v);
                    if (i == j) aij += 0.5; // source-sheet jump: exterior limit
                    A[(size_t)i * n + j] = aij;
                }
            }
        });
        std::vector<double> b = rhs;
        if (!solve_dense(A, b, sigma, n)) { set_error("panel: singular influence matrix"); return 2; }
    } else {
        // Restarted GMRES, matrix-free, Jacobi-preconditioned. Far panels
        // use a point-source approximation (distance > 6 panel radii);
        // near panels exact. Thin bodies at non-headwind directions are
        // ill-conditioned: the old unpreconditioned m=40 GMRES silently
        // returned garbage Cp (residual ~9) as success. Preconditioning +
        // a larger Krylov space + the residual gate below fix that.
        std::vector<double> panel_radius(n);
        for (int j = 0; j < n; j++) panel_radius[j] = std::sqrt(panels[j].area / kPi);
        std::vector<double> jacobi(n, 1.0);
        for (int i = 0; i < n; i++) {
            double d = 0.5 + dot(panels[i].n, source_panel_velocity(panels[i], panels[i].c));
            jacobi[i] = std::fabs(d) > 1e-12 ? 1.0 / d : 1.0;
        }
        for (int i = 0; i < n; i++) rhs[i] *= jacobi[i];
        auto matvec = [&](const std::vector<double>& x, std::vector<double>& y) {
            parallel_for(n, [&](int i0, int i1) {
                for (int i = i0; i < i1; i++) {
                    double sum = 0.5 * x[i];
                    for (int j = 0; j < n; j++) {
                        if (x[j] == 0) continue;
                        Vec3 rvec = panels[i].c - panels[j].c;
                        double dist2 = dot(rvec, rvec);
                        double aij;
                        if (i != j && dist2 > 36.0 * panel_radius[j] * panel_radius[j]) {
                            double dist = std::sqrt(dist2);
                            aij = dot(panels[i].n, rvec) * panels[j].area /
                                  (4.0 * kPi * dist2 * dist);
                        } else {
                            aij = dot(panels[i].n, source_panel_velocity(panels[j], panels[i].c));
                        }
                        sum += aij * x[j];
                    }
                    y[i] = sum * jacobi[i];
                }
            });
        };
        const int m = 80;
        double rhs_norm = 0;
        for (double v : rhs) rhs_norm += v * v;
        rhs_norm = std::sqrt(rhs_norm);
        bool converged = false;
        std::vector<double> r(n), y(n);
        for (int restart = 0; restart < 80 && !converged; restart++) {
            matvec(sigma, y);
            double beta = 0;
            for (int i = 0; i < n; i++) { r[i] = rhs[i] - y[i]; beta += r[i] * r[i]; }
            beta = std::sqrt(beta);
            if (beta < 1e-10 * rhs_norm) { converged = true; break; }
            std::vector<std::vector<double>> V(m + 1, std::vector<double>(n));
            std::vector<std::vector<double>> H(m + 1, std::vector<double>(m, 0));
            for (int i = 0; i < n; i++) V[0][i] = r[i] / beta;
            std::vector<double> g(m + 1, 0), cs(m, 0), sn(m, 0);
            g[0] = beta;
            int inner = 0;
            for (int j = 0; j < m; j++) {
                inner = j + 1;
                matvec(V[j], y);
                for (int k = 0; k <= j; k++) {
                    double hij = 0;
                    for (int i = 0; i < n; i++) hij += y[i] * V[k][i];
                    H[k][j] = hij;
                    for (int i = 0; i < n; i++) y[i] -= hij * V[k][i];
                }
                double hnext = 0;
                for (int i = 0; i < n; i++) hnext += y[i] * y[i];
                hnext = std::sqrt(hnext);
                H[j + 1][j] = hnext;
                if (hnext > 0) for (int i = 0; i < n; i++) V[j + 1][i] = y[i] / hnext;
                for (int k = 0; k < j; k++) {
                    double t1 = cs[k] * H[k][j] + sn[k] * H[k + 1][j];
                    double t2 = -sn[k] * H[k][j] + cs[k] * H[k + 1][j];
                    H[k][j] = t1; H[k + 1][j] = t2;
                }
                double denom = std::sqrt(H[j][j] * H[j][j] + H[j + 1][j] * H[j + 1][j]);
                if (denom == 0) { converged = true; break; }
                cs[j] = H[j][j] / denom;
                sn[j] = H[j + 1][j] / denom;
                H[j][j] = cs[j] * H[j][j] + sn[j] * H[j + 1][j];
                H[j + 1][j] = 0;
                double tg = cs[j] * g[j];
                g[j + 1] = -sn[j] * g[j];
                g[j] = tg;
                if (std::fabs(g[j + 1]) < 1e-10 * rhs_norm) { converged = true; break; }
            }
            std::vector<double> coef(inner, 0);
            for (int j = inner - 1; j >= 0; j--) {
                double sum = g[j];
                for (int k = j + 1; k < inner; k++) sum -= H[j][k] * coef[k];
                coef[j] = H[j][j] != 0 ? sum / H[j][j] : 0;
            }
            for (int j = 0; j < inner; j++)
                for (int i = 0; i < n; i++) sigma[i] += coef[j] * V[j][i];
        }
        if (!converged) { set_error("panel: GMRES did not converge"); return 2; }
    }

    double q = 0.5 * rho * speed * speed;
    Vec3 centroid = mesh_centroid(*m);
    Vec3 F{}, M{};
    std::vector<double> panel_cp(n, 0), panel_res(n, 0);
    double max_residual = 0;
    parallel_for(n, [&](int i0, int i1) {
        for (int i = i0; i < i1; i++) {
            Vec3 v = vinf;
            for (int j = 0; j < n; j++)
                v += source_panel_velocity(panels[j], panels[i].c) * sigma[j];
            v += panels[i].n * (0.5 * sigma[i]); // exterior limit of self term
            panel_cp[i] = 1.0 - dot(v, v) / (speed * speed);
            panel_res[i] = std::fabs(dot(panels[i].n, v)) / speed;
        }
    });
    for (double r : panel_res) max_residual = std::max(max_residual, r);
    if (max_residual > 0.05) {
        set_error("panel: boundary-condition residual too large; mesh too thin/degenerate for the panel method at this wind direction");
        return 2;
    }
    {
        double cp_min = 0;
        for (double c : panel_cp) cp_min = std::min(cp_min, c);
        if (cp_min < -25.0) {
            // Edge singularity: e.g. flow normal to a thin wing. Potential
            // flow is singular at the sharp edge and the real flow is fully
            // separated; printing these numbers would be fabrication.
            set_error("panel: Cp singularity (flow normal to a thin/sharp-edged body); panel method not valid here, use Level 3 LBM");
            return 2;
        }
    }
    for (int i = 0; i < n; i++) {
        Vec3 f = panels[i].n * (-panel_cp[i] * q * panels[i].area);
        F += f;
        M += cross(panels[i].c - centroid, f);
    }
    if (cp_out) for (int i = 0; i < tc; i++) cp_out[i] = panel_cp[tri_panel[i]];
    force[0] = F.x; force[1] = F.y; force[2] = F.z;
    moment[0] = M.x; moment[1] = M.y; moment[2] = M.z;
    Vec3 drag_dir = vinf / speed;
    Vec3 up{0, 1, 0};
    if (std::fabs(dot(up, drag_dir)) > 0.95) up = {0, 0, 1};
    Vec3 lift_dir = normalized(up - drag_dir * dot(up, drag_dir));
    diag[0] = n;
    diag[1] = dot(F, lift_dir) / (q * ref_area);
    diag[2] = dot(F, drag_dir) / (q * ref_area);
    diag[3] = max_residual;
    return 0;
}

// ---------------- VLM ----------------
namespace {
Vec3 vortex_segment(const Vec3& A, const Vec3& B, const Vec3& P, double gamma) {
    Vec3 r1 = P - A, r2 = P - B, r0 = B - A;
    Vec3 cr = cross(r1, r2);
    double cr2 = dot(cr, cr);
    if (cr2 < 1e-20) return {};
    double factor = dot(r0, r1 / norm(r1) - r2 / norm(r2));
    return cr * (gamma / (4.0 * kPi) * factor / cr2);
}
Vec3 vortex_semi_infinite(const Vec3& S, const Vec3& dir, const Vec3& P, double gamma) {
    // Ray S + t*dir, t>=0, filament direction +dir.
    Vec3 r = P - S;
    double rl = norm(r);
    if (rl < 1e-14) return {};
    Vec3 cr = cross(dir, r);
    double cr2 = dot(cr, cr);
    if (cr2 < 1e-20) return {};
    double cosang = dot(dir, r) / rl;
    return cr * (gamma / (4.0 * kPi) * (1.0 + cosang) / cr2);
}

struct VlmResult {
    double Cl = 0, Cdi = 0, e = 0, downwash_deg = 0, root_bending = 0, area = 0, AR = 0;
    Vec3 force{};
    std::vector<double> spanwise_cl;
};

// Wind axes: drag along wind, lift perpendicular in the +Y sense, side = rest.
void wind_axes(const Vec3& wind, Vec3& drag_dir, Vec3& lift_dir, Vec3& side_dir) {
    drag_dir = normalized(wind);
    if (norm(drag_dir) == 0) drag_dir = {1, 0, 0};
    Vec3 up{0, 1, 0};
    if (std::fabs(dot(up, drag_dir)) > 0.95) up = {0, 0, 1};
    lift_dir = normalized(up - drag_dir * dot(up, drag_dir));
    side_dir = cross(lift_dir, drag_dir);
}

bool vlm_solve(double span, double root_chord, double tip_chord, double sweep_deg,
               double dihedral_deg, const Vec3& vinf_in, double rho,
               int n_span, int n_chord, VlmResult& res) {
    double speed = norm(vinf_in);
    if (span <= 0 || root_chord <= 0 || tip_chord <= 0 || speed <= 0 || rho <= 0) return false;
    n_span = std::max(2, std::min(n_span, 120));
    n_chord = std::max(1, std::min(n_chord, 24));
    Vec3 vinf = vinf_in;
    Vec3 wake_dir = normalized(vinf);
    auto chord_at = [&](double z) {
        double f = std::fabs(z) / (span * 0.5);
        return root_chord + (tip_chord - root_chord) * f;
    };
    auto le_x_at = [&](double z) { return std::fabs(z) * std::tan(deg2rad(sweep_deg)); };
    auto y_at = [&](double z) { return std::fabs(z) * std::tan(deg2rad(dihedral_deg)); };
    int np = n_span * n_chord;
    struct VP { Vec3 A, B, ctrl, normal; int strip; };
    std::vector<VP> panels(np);
    double dz = span / n_span;
    for (int s = 0; s < n_span; s++) {
        double z0 = -span / 2 + s * dz, z1 = z0 + dz, zc = 0.5 * (z0 + z1);
        for (int k = 0; k < n_chord; k++) {
            VP& p = panels[s * n_chord + k];
            p.strip = s;
            double fx_bound = (k + 0.25) / n_chord;
            double fx_ctrl = (k + 0.75) / n_chord;
            p.A = {le_x_at(z0) + fx_bound * chord_at(z0), y_at(z0), z0};
            p.B = {le_x_at(z1) + fx_bound * chord_at(z1), y_at(z1), z1};
            p.ctrl = {le_x_at(zc) + fx_ctrl * chord_at(zc), y_at(zc), zc};
            // Panel normal from surface tangents.
            Vec3 tz{le_x_at(z1) - le_x_at(z0), y_at(z1) - y_at(z0), dz};
            Vec3 tx{1, 0, 0};
            p.normal = normalized(cross(tz, tx));
            if (p.normal.y < 0) p.normal = p.normal * -1.0;
        }
    }
    auto induced = [&](const VP& src, const Vec3& P, double gamma) {
        Vec3 v = vortex_segment(src.A, src.B, P, gamma);
        v += vortex_semi_infinite(src.A, wake_dir, P, -gamma);
        v += vortex_semi_infinite(src.B, wake_dir, P, gamma);
        return v;
    };
    std::vector<double> A((size_t)np * np), rhs(np), gamma;
    parallel_for(np, [&](int i0, int i1) {
        for (int i = i0; i < i1; i++) {
            rhs[i] = -dot(panels[i].normal, vinf);
            for (int j = 0; j < np; j++)
                A[(size_t)i * np + j] = dot(panels[i].normal, induced(panels[j], panels[i].ctrl, 1.0));
        }
    });
    std::vector<double> b = rhs;
    if (!solve_dense(A, b, gamma, np)) return false;

    double area = span * 0.5 * (root_chord + tip_chord);
    double q = 0.5 * rho * speed * speed;
    Vec3 F{};
    std::vector<double> strip_G(n_span, 0); // conventional circulation magnitude (-sum gamma)
    std::vector<double> strip_lift(n_span, 0);
    Vec3 drag_dir, lift_dir, side_dir;
    wind_axes(vinf, drag_dir, lift_dir, side_dir);
    for (int j = 0; j < np; j++) {
        Vec3 bound = panels[j].B - panels[j].A;
        Vec3 mid = (panels[j].A + panels[j].B) * 0.5;
        // Local velocity at the bound vortex: freestream + induced from every
        // horseshoe. This is what makes the drag component (induced drag)
        // and side force real instead of identically zero/perpendicular.
        Vec3 vloc = vinf;
        for (int k = 0; k < np; k++) vloc += induced(panels[k], mid, gamma[k]);
        Vec3 fj = cross(vloc, bound * gamma[j]) * rho; // Kutta-Joukowski
        F += fj;
        strip_lift[panels[j].strip] += dot(fj, lift_dir);
        strip_G[panels[j].strip] -= gamma[j];
    }
    res.force = F;
    // Near-vertical wind: "lift perpendicular to wind in +Y sense" is
    // degenerate, so report the vertical force coefficient Fy/(qS)
    // (normal force) instead of a meaningless projection.
    if (std::fabs(vinf.y) > std::fabs(vinf.x) && std::fabs(vinf.y) > std::fabs(vinf.z))
        res.Cl = F.y / (q * area);
    else
        res.Cl = dot(F, lift_dir) / (q * area);
    res.area = area;
    res.AR = span * span / area;
    // Trefftz-plane induced drag: trailing filaments at strip edges with
    // strength G_right - G_left (G = conventional circulation, 0 outside tips).
    // Downwash in the Trefftz plane w_T(z) = (1/2pi) sum Gamma_f/(z-z_edge);
    // Di = (rho/2) int G w_T dz. Downwash at the wing is w_T/2.
    std::vector<double> zc(n_span);
    for (int s = 0; s < n_span; s++) zc[s] = -span / 2 + (s + 0.5) * dz;
    double Di = 0, w_weighted = 0, g_sum = 0;
    for (int s = 0; s < n_span; s++) {
        double w_trefftz = 0;
        for (int e = 0; e <= n_span; e++) {
            double z_edge = -span / 2 + e * dz;
            double g_right = e < n_span ? strip_G[e] : 0;
            double g_left = e > 0 ? strip_G[e - 1] : 0;
            w_trefftz += (g_right - g_left) / (zc[s] - z_edge);
        }
        w_trefftz /= (2.0 * kPi);
        Di += 0.5 * rho * strip_G[s] * w_trefftz * dz;
        w_weighted += strip_G[s] * (0.5 * w_trefftz);
        g_sum += strip_G[s];
    }
    (void)Di; // Trefftz midpoint sum retained for downwash only: as an
    // induced-drag estimate it runs ~2-3% low (e > 1, unphysical). Use the
    // wake-energy (Fourier) form instead: fit the strip circulation to
    // G(theta) = 2*b*V*sum A_n sin(n theta), then
    // Cdi = pi*AR*sum n*A_n^2, e = A_1^2 / sum n*A_n^2 (<= 1 by construction).
    {
        int nt = std::min(n_span, 20);
        std::vector<double> AtA((size_t)nt * nt, 0), Atb(nt, 0);
        for (int si = 0; si < n_span; si++) {
            double theta = std::acos(std::max(-1.0, std::min(1.0, -2.0 * zc[si] / span)));
            double basis[20];
            for (int nn = 0; nn < nt; nn++) basis[nn] = 2.0 * span * speed * std::sin((nn + 1) * theta);
            for (int a = 0; a < nt; a++) {
                Atb[a] += basis[a] * strip_G[si];
                for (int b = 0; b < nt; b++) AtA[(size_t)a * nt + b] += basis[a] * basis[b];
            }
        }
        std::vector<double> Acoef;
        if (solve_dense(AtA, Atb, Acoef, nt) && !Acoef.empty()) {
            double sum_nA2 = 0;
            for (int nn = 0; nn < nt; nn++) sum_nA2 += (nn + 1) * Acoef[nn] * Acoef[nn];
            res.Cdi = kPi * res.AR * sum_nA2;
            res.e = sum_nA2 > 1e-18 ? Acoef[0] * Acoef[0] / sum_nA2 : 0;
        } else {
            res.Cdi = std::max(0.0, dot(F, drag_dir) / (q * area));
            res.e = (res.Cdi > 1e-12) ? res.Cl * res.Cl / (kPi * res.AR * res.Cdi) : 0;
        }
    }
    res.downwash_deg = (g_sum != 0) ? rad2deg(std::atan2(w_weighted / g_sum, speed)) : 0;
    res.spanwise_cl.assign(n_span, 0);
    double bend_left = 0, bend_right = 0;
    for (int s = 0; s < n_span; s++) {
        double lift_strip = strip_lift[s];
        res.spanwise_cl[s] = lift_strip / (q * chord_at(zc[s]) * dz);
        if (zc[s] < 0) bend_left += lift_strip * std::fabs(zc[s]);
        else bend_right += lift_strip * std::fabs(zc[s]);
    }
    res.root_bending = std::max(bend_left, bend_right);
    return true;
}
// Arbitrary-wind VLM. Reversed flow (vx<0) is solved in mirrored
// coordinates (x'=-x, z'=-z) where the original trailing edge is the
// leading edge and the quarter/three-quarter-chord Kutta discretization
// is again at the correct edge; force/Cl are mapped back. Solving the
// unmirrored discretization in reversed flow gave the wrong lift sign
// (Cl +0.595 instead of negative, measured in validation).
bool vlm_solve_wind(double span, double root_chord, double tip_chord, double sweep_deg,
                    double dihedral_deg, const Vec3& vinf, double rho,
                    int n_span, int n_chord, VlmResult& res) {
    if (vinf.x >= 0)
        return vlm_solve(span, root_chord, tip_chord, sweep_deg, dihedral_deg,
                         vinf, rho, n_span, n_chord, res);
    double sweep2 = rad2deg(std::atan(-std::tan(deg2rad(sweep_deg))
                                      - (tip_chord - root_chord) / (span * 0.5)));
    Vec3 vinf2{-vinf.x, vinf.y, -vinf.z};
    if (!vlm_solve(span, root_chord, tip_chord, sweep2, dihedral_deg,
                   vinf2, rho, n_span, n_chord, res)) return false;
    res.force = {-res.force.x, res.force.y, -res.force.z};
    double speed = norm(vinf);
    double q = 0.5 * rho * speed * speed;
    Vec3 drag_dir, lift_dir, side_dir;
    wind_axes(vinf, drag_dir, lift_dir, side_dir);
    if (std::fabs(vinf.y) > std::fabs(vinf.x) && std::fabs(vinf.y) > std::fabs(vinf.z))
        res.Cl = res.force.y / (q * res.area);
    else
        res.Cl = dot(res.force, lift_dir) / (q * res.area);
    // Spanwise strips map z -> -z (reverse order); lift sign follows Cl.
    std::reverse(res.spanwise_cl.begin(), res.spanwise_cl.end());
    return true;
}
} // namespace

namespace {
int vlm_fill(const VlmResult& r, double cl_alpha, double speed, double rho,
             double cd_profile, int n_span, double* spanwise_cl, double out[10],
             double* force) {
    double q = 0.5 * rho * speed * speed;
    double cd_total = r.Cdi + cd_profile;
    out[0] = r.Cl;
    out[1] = r.Cdi;
    out[2] = cd_total;
    out[3] = q * r.area * r.Cl;
    out[4] = q * r.area * cd_total;
    out[5] = r.e;
    out[6] = r.root_bending;
    out[7] = r.downwash_deg;
    out[8] = cl_alpha;
    out[9] = r.AR;
    if (force) { force[0] = r.force.x; force[1] = r.force.y; force[2] = r.force.z; }
    if (spanwise_cl) {
        size_t count = std::min(r.spanwise_cl.size(), (size_t)std::max(n_span, 0));
        for (size_t i = 0; i < count; i++) spanwise_cl[i] = r.spanwise_cl[i];
    }
    return 0;
}
Vec3 rotate_z(const Vec3& v, double deg) {
    double a = deg2rad(deg), c = std::cos(a), sn = std::sin(a);
    return {v.x * c - v.y * sn, v.x * sn + v.y * c, v.z};
}
} // namespace

extern "C" int aero_vlm_wind(double span, double root_chord, double tip_chord, double sweep_deg,
                             double dihedral_deg, double vx, double vy, double vz, double rho,
                             double cd_profile, int n_span, int n_chord, double* spanwise_cl,
                             double out[10], double force[3]) {
    Vec3 vinf{vx, vy, vz};
    double speed = norm(vinf);
    if (speed > 0 && std::fabs(vz) / speed > 0.866) {
        // Wake aligned with the span: horseshoe system is singular.
        set_error("vlm: wind nearly along the span (crosswind); vortex-lattice not valid, use panel/LBM");
        return 2;
    }
    VlmResult r, r2;
    if (!vlm_solve_wind(span, root_chord, tip_chord, sweep_deg, dihedral_deg, vinf, rho,
                        n_span, n_chord, r)) { set_error("vlm: bad inputs or singular system"); return 1; }
    if (!std::isfinite(r.Cl) || std::fabs(r.Cl) > 8.0) {
        set_error("vlm: solution outside linear validity (near-singular wake geometry)");
        return 2;
    }
    double cl_alpha = 0;
    // dCl/dalpha: rotate the wind vector about the span axis by +0.5 deg.
    if (vlm_solve_wind(span, root_chord, tip_chord, sweep_deg, dihedral_deg, rotate_z(vinf, 0.5), rho,
                       n_span, n_chord, r2))
        cl_alpha = (r2.Cl - r.Cl) / deg2rad(0.5);
    return vlm_fill(r, cl_alpha, speed, rho, cd_profile, n_span, spanwise_cl, out, force);
}

extern "C" int aero_vlm(double span, double root_chord, double tip_chord, double sweep_deg,
                        double dihedral_deg, double alpha_deg, double speed, double rho,
                        double cd_profile, int n_span, int n_chord, double* spanwise_cl,
                        double out[10]) {
    double a = deg2rad(alpha_deg);
    return aero_vlm_wind(span, root_chord, tip_chord, sweep_deg, dihedral_deg,
                         speed * std::cos(a), speed * std::sin(a), 0, rho, cd_profile,
                         n_span, n_chord, spanwise_cl, out, nullptr);
}

extern "C" void aero_effective_wind(const double env_wind[3], const double* sources,
                                    int n_sources, const double centroid[3],
                                    double out_wind[3], double* weights_out) {
    Vec3 w{env_wind[0], env_wind[1], env_wind[2]};
    Vec3 c{centroid[0], centroid[1], centroid[2]};
    for (int i = 0; i < n_sources; i++) {
        const double* s = sources + i * 8;
        Vec3 center{s[0], s[1], s[2]};
        Vec3 dir = normalized(Vec3{s[3], s[4], s[5]});
        double speed = s[6], radius = s[7];
        double weight = 0;
        if (norm(dir) > 0 && speed > 0) {
            if (radius <= 0) weight = 1.0;
            else {
                double d = norm(c - center);
                if (d <= radius) weight = 1.0;
                else {
                    double t = (d - radius) / radius;
                    weight = std::exp(-t * t);
                }
            }
            w += dir * (speed * weight);
        }
        if (weights_out) weights_out[i] = weight;
    }
    out_wind[0] = w.x; out_wind[1] = w.y; out_wind[2] = w.z;
}

extern "C" void aero_wind_angles(const double wind[3], double out[6]) {
    Vec3 v{wind[0], wind[1], wind[2]};
    double speed = norm(v);
    double alpha = rad2deg(std::atan2(v.y, v.x));
    double beta = speed > 0 ? rad2deg(std::asin(std::max(-1.0, std::min(1.0, v.z / speed)))) : 0;
    double flags = 0;
    if (v.x < 0) flags += 1;
    if (std::fabs(alpha) > 15) flags += 2;
    if (std::fabs(beta) > 30) flags += 4;
    if (speed < 0.1) flags += 8;
    out[0] = speed;
    out[1] = alpha;
    out[2] = beta;
    out[3] = std::sqrt(v.x * v.x + v.y * v.y);
    out[4] = flags;
    out[5] = speed * speed;
}

extern "C" int aero_sweep(const double wing[6], const char* naca4, double rho, double mu,
                          const double base_wind[3], int mode, const double* xs, int n,
                          double* out) {
    if (!wing || !xs || !out || n <= 0 || rho <= 0) { set_error("sweep: bad inputs"); return 1; }
    Vec3 base{base_wind[0], base_wind[1], base_wind[2]};
    double mean_chord = 0.5 * (wing[1] + wing[2]);
    for (int i = 0; i < n; i++) {
        Vec3 wind;
        if (mode == 0) wind = rotate_z(base, xs[i]);           // AoA offset
        else {
            Vec3 dir = normalized(base);
            if (norm(dir) == 0) dir = {1, 0, 0};
            wind = dir * xs[i];                                 // speed along base direction
        }
        double speed = norm(wind);
        double o[10] = {0}, force[3] = {0};
        int rc = aero_vlm_wind(wing[0], wing[1], wing[2], wing[3], wing[4],
                               wind.x, wind.y, wind.z, rho, wing[5], 24, 6,
                               nullptr, o, force);
        double* dst = out + i * 7;
        if (rc != 0 || speed <= 0) {
            dst[0] = xs[i];
            dst[1] = dst[2] = dst[3] = dst[4] = dst[5] = NAN; // invalid point, UIs must skip + label
            dst[6] = 0.5 * rho * speed * speed;
            continue;
        }
        // Section profile drag replaces the flat cd_profile guess only when
        // the section solve is in its valid (attached, from-ahead) range.
        double cd = o[2];
        double wa[6]; double warr[3] = {wind.x, wind.y, wind.z}; aero_wind_angles(warr, wa);
        if (naca4 && wa[4] == 0) {
            double re = mu > 0 ? rho * speed * mean_chord / mu : 0;
            double sec[10];
            if (aero_section(naca4, wa[1], re, sec) == 0) cd = o[1] + sec[1];
        }
        double q = 0.5 * rho * speed * speed;
        double area = wing[0] * mean_chord;
        dst[0] = xs[i];
        dst[1] = o[0];
        dst[2] = cd;
        dst[3] = cd > 1e-9 ? o[0] / cd : 0;
        dst[4] = o[3];
        dst[5] = q * area * cd;
        dst[6] = q;
    }
    return 0;
}

// ---------------- Lifting line ----------------
extern "C" int aero_lifting_line(double span, double root_chord, double tip_chord,
                                 double alpha_deg, double cl_alpha_section, double out[6]) {
    if (span <= 0 || root_chord <= 0 || tip_chord <= 0 || cl_alpha_section <= 0) {
        set_error("lifting_line: bad inputs"); return 1;
    }
    double area = span * 0.5 * (root_chord + tip_chord);
    double AR = span * span / area;
    auto solve_at = [&](double alpha_rad, double& Cl, double& Cdi, double& e) {
        const int N = 24; // odd harmonics 1,3,...,47
        std::vector<double> A((size_t)N * N), rhs(N), coef;
        for (int i = 0; i < N; i++) {
            double theta = (i + 0.5) * kPi / N; // collocation stations (0..pi)
            // Map theta to span station: z = -(span/2) cos(theta)
            double z = -0.5 * span * std::cos(theta);
            double f = std::fabs(z) / (span * 0.5);
            double chord = root_chord + (tip_chord - root_chord) * f;
            rhs[i] = alpha_rad;
            for (int j = 0; j < N; j++) {
                int n = 2 * j + 1;
                A[(size_t)i * N + j] = std::sin(n * theta) *
                    (4.0 * span / (cl_alpha_section * chord) + n / std::sin(theta));
            }
        }
        std::vector<double> b = rhs;
        if (!solve_dense(A, b, coef, N)) return false;
        Cl = kPi * AR * coef[0];
        double sum = 0;
        for (int j = 0; j < N; j++) { int n = 2 * j + 1; sum += n * coef[j] * coef[j]; }
        Cdi = kPi * AR * sum;
        e = sum > 0 ? coef[0] * coef[0] / sum : 0;
        return true;
    };
    double Cl, Cdi, e, Cl2, Cdi2, e2;
    double alpha = deg2rad(alpha_deg);
    if (!solve_at(alpha, Cl, Cdi, e)) { set_error("lifting_line: singular"); return 2; }
    double cl_alpha = 0;
    if (solve_at(alpha + deg2rad(0.5), Cl2, Cdi2, e2))
        cl_alpha = (Cl2 - Cl) / deg2rad(0.5);
    out[0] = Cl;
    out[1] = Cdi;
    out[2] = e;
    out[3] = cl_alpha;
    out[4] = (AR > 0 && e > 0) ? rad2deg(Cl / (kPi * AR * e)) : 0; // mean induced angle
    out[5] = AR;
    return 0;
}

// ---------------- Section (thin airfoil + boundary layer estimate) ----------------
namespace {
struct BlResult {
    double theta_te = 0, H_te = 1.4, transition_x = 1.0, separation_x = -1;
};
// Boundary-layer estimate on one surface. Edge velocity model: suction peak
// near the leading edge decaying to freestream at the TE:
//   Ue/U = 1 + suction * exp(-x/0.25)  (suction>0 upper surface at +alpha)
// Thwaites laminar integration, Michel transition criterion, then Head
// entrainment turbulent integration. This is an engineering estimate, not a
// RANS/BL solver with a coupled inviscid edge velocity.
BlResult boundary_layer(double reynolds, double suction) {
    BlResult res;
    const int N = 600;
    double dx = 1.0 / N;
    auto Ue = [&](double x) { return 1.0 + suction * std::exp(-x / 0.25); };
    auto dUe = [&](double x) { return -suction / 0.25 * std::exp(-x / 0.25); };
    double nu = 1.0 / reynolds; // U=c=1 units
    double integral = 0;        // int Ue^5 dx
    double theta = 0, H = 2.6;
    bool turbulent = false;
    double laminar_sep_x = -1;
    double H1 = 3.3;
    for (int i = 1; i <= N; i++) {
        double x = i * dx;
        double ue = Ue(x);
        if (!turbulent) {
            integral += std::pow(Ue(x - dx * 0.5), 5) * dx;
            double theta2 = 0.47 * nu * integral / std::pow(ue, 6);
            theta = std::sqrt(std::max(theta2, 0.0));
            double lambda = theta2 / nu * dUe(x);
            lambda = std::max(-0.18, std::min(0.13, lambda));
            // Thwaites correlations H(lambda), l(lambda).
            if (lambda >= 0) H = 2.61 - 3.75 * lambda + 5.24 * lambda * lambda;
            else H = 2.088 + 0.0731 / (0.14 + lambda);
            double re_theta = ue * theta / nu;
            double re_x = ue * x / nu;
            double re_theta_tr = 1.174 * (1.0 + 22400.0 / std::max(re_x, 1.0)) *
                                 std::pow(std::max(re_x, 1.0), 0.46);
            if (lambda <= -0.09) {
                // Laminar separation bubble: transition + turbulent
                // reattachment assumed; only reported as separation if the
                // turbulent layer then fails to stay attached (H > 2.4).
                laminar_sep_x = x;
                turbulent = true;
                res.transition_x = x;
                H = 1.8;
            } else if (re_theta >= re_theta_tr) {
                turbulent = true;
                res.transition_x = x;
                H = std::min(H, 1.6);
            }
        } else {
            // Head entrainment method, explicit steps on theta and H1.
            auto H1_of_H = [](double h) {
                if (h <= 1.6) return 3.3 + 0.8234 * std::pow(h - 1.1, -1.287);
                return 3.3 + 1.5501 * std::pow(h - 0.6778, -3.064);
            };
            auto H_of_H1 = [](double h1) {
                // Invert H1(H) by bisection on H in [1.05, 3.0].
                double lo = 1.05, hi = 3.0;
                for (int it = 0; it < 40; it++) {
                    double mid = 0.5 * (lo + hi);
                    double v = (mid <= 1.6) ? 3.3 + 0.8234 * std::pow(mid - 1.1, -1.287)
                                            : 3.3 + 1.5501 * std::pow(mid - 0.6778, -3.064);
                    if (v > h1) lo = mid; else hi = mid;
                }
                return 0.5 * (lo + hi);
            };
            H1 = H1_of_H(H);
            double re_theta = std::max(ue * theta / nu, 1.0);
            double cf = 0.246 * std::pow(10.0, -0.678 * H) * std::pow(re_theta, -0.268);
            double dtheta = (cf * 0.5 - (H + 2.0) * theta / ue * dUe(x)) * dx;
            double entrain = 0.0306 * std::pow(std::max(H1 - 3.0, 0.01), -0.653);
            // d/dx (Ue theta H1) = Ue * entrain
            double dH1 = (ue * entrain - H1 * (dUe(x) * theta + ue * (dtheta / dx))) /
                         std::max(ue * theta, 1e-12) * dx;
            theta = std::max(theta + dtheta, 1e-7);
            H1 = std::max(H1 + dH1, 3.05);
            H = H_of_H1(H1);
            if (H > 2.4 && res.separation_x < 0) res.separation_x = x;
        }
        if (i == N) { res.theta_te = theta; res.H_te = H; }
    }
    if (!turbulent) { res.transition_x = 1.0; res.separation_x = laminar_sep_x; }
    return res;
}
} // namespace

extern "C" int aero_section(const char* naca4, double alpha_deg, double reynolds, double out[10]) {
    if (!naca4 || std::strlen(naca4) != 4 || reynolds <= 0) {
        set_error("section: need 4-digit NACA code and Re>0"); return 1;
    }
    for (int i = 0; i < 4; i++)
        if (!std::isdigit((unsigned char)naca4[i])) { set_error("section: non-digit in NACA code"); return 1; }
    double m = (naca4[0] - '0') / 100.0;      // max camber
    double p = (naca4[1] - '0') / 10.0;       // camber position
    double t = ((naca4[2] - '0') * 10 + (naca4[3] - '0')) / 100.0; // thickness
    auto dzdx = [&](double x) {
        if (m == 0 || p == 0) return 0.0;
        if (x < p) return 2 * m / (p * p) * (p - x);
        return 2 * m / ((1 - p) * (1 - p)) * (p - x);
    };
    // Thin-airfoil integrals over theta, x = (1-cos theta)/2 (Simpson).
    const int N = 2000;
    double i_alpha0 = 0, i_a1 = 0, i_a2 = 0;
    for (int i = 0; i <= N; i++) {
        double th = kPi * i / N;
        double x = 0.5 * (1 - std::cos(th));
        double s = dzdx(x);
        double w = (i == 0 || i == N) ? 1 : (i % 2 ? 4 : 2);
        i_alpha0 += w * s * (std::cos(th) - 1);
        i_a1 += w * s * std::cos(th);
        i_a2 += w * s * std::cos(2 * th);
    }
    double h = kPi / N / 3.0;
    double alpha0 = -(1.0 / kPi) * i_alpha0 * h;          // rad
    double A1 = (2.0 / kPi) * i_a1 * h;
    double A2 = (2.0 / kPi) * i_a2 * h;
    double alpha = deg2rad(alpha_deg);
    double cl = 2 * kPi * (alpha - alpha0);
    double cm_c4 = -(kPi / 4.0) * (A1 - A2);
    // Suction estimate scales with lift + thickness (engineering estimate).
    double suction_upper = std::max(0.0, 0.9 * cl + 2.2 * t);
    double suction_lower = std::max(0.0, -0.9 * cl + 2.2 * t);
    BlResult upper = boundary_layer(reynolds, suction_upper);
    BlResult lower = boundary_layer(reynolds, suction_lower);
    // Squire-Young profile drag from TE momentum thickness, both surfaces.
    auto sy = [](const BlResult& bl) {
        return 2.0 * bl.theta_te * std::pow(1.0, (bl.H_te + 5.0) / 2.0);
    };
    double cd = sy(upper) + sy(lower);
    // Empirical stall estimate (labelled estimate): thicker sections and
    // higher Re stall later; early separation pulls it down.
    double stall = 10.0 + 35.0 * t + 1.2 * std::log10(reynolds / 1e6);
    if (upper.separation_x > 0 && upper.separation_x < 0.5) stall -= 2.0;
    stall = std::max(6.0, std::min(18.0, stall));
    out[0] = cl;
    out[1] = cd;
    out[2] = cm_c4;
    out[3] = rad2deg(alpha0);
    out[4] = 2 * kPi;
    out[5] = upper.transition_x;
    out[6] = upper.theta_te;
    out[7] = upper.H_te;
    out[8] = upper.separation_x;
    out[9] = stall;
    return 0;
}

// ---------------- Drag buildup ----------------
extern "C" int aero_drag_buildup(double reynolds, double wetted_area, double ref_area,
                                 double form_factor, double cl, double aspect_ratio,
                                 double efficiency, double q, double out[6]) {
    if (reynolds <= 0 || wetted_area <= 0 || ref_area <= 0) {
        set_error("drag_buildup: bad inputs"); return 1;
    }
    double cf;
    if (reynolds < 5e5) cf = 1.328 / std::sqrt(reynolds); // laminar flat plate
    else {
        // Schlichting turbulent flat-plate skin friction (one side).
        cf = 0.455 / std::pow(std::log10(reynolds), 2.58) - 1700.0 / reynolds;
        cf = std::max(cf, 1e-5);
    }
    double friction_cd = cf * wetted_area / ref_area;
    double parasite_cd = friction_cd * std::max(form_factor, 1.0);
    double pressure_cd = parasite_cd - friction_cd;
    double induced_cd = (aspect_ratio > 0 && efficiency > 0)
        ? cl * cl / (kPi * aspect_ratio * efficiency) : 0;
    out[0] = cf;
    out[1] = parasite_cd;
    out[2] = pressure_cd;
    out[3] = induced_cd;
    out[4] = parasite_cd + induced_cd;
    out[5] = q * wetted_area * cf; // friction drag N
    return 0;
}

// ---------------- Rigid body ----------------
extern "C" void aero_rigid_step(double state[13], const double force_world[3],
                                const double torque_body[3], double mass,
                                const double inertia[3], double dt) {
    if (mass <= 0 || dt <= 0) return;
    // Semi-implicit Euler: velocity first, then position with new velocity.
    for (int i = 0; i < 3; i++) state[3 + i] += force_world[i] / mass * dt;
    for (int i = 0; i < 3; i++) state[i] += state[3 + i] * dt;
    double w[3] = {state[10], state[11], state[12]};
    double Iw[3] = {inertia[0] * w[0], inertia[1] * w[1], inertia[2] * w[2]};
    double gyro[3] = {w[1] * Iw[2] - w[2] * Iw[1],
                      w[2] * Iw[0] - w[0] * Iw[2],
                      w[0] * Iw[1] - w[1] * Iw[0]};
    for (int i = 0; i < 3; i++) {
        if (inertia[i] > 0) w[i] += (torque_body[i] - gyro[i]) / inertia[i] * dt;
        state[10 + i] = w[i];
    }
    // Quaternion (w,x,y,z): qdot = 0.5 * q (x) (0, omega_body).
    double qw = state[6], qx = state[7], qy = state[8], qz = state[9];
    double dqw = 0.5 * (-qx * w[0] - qy * w[1] - qz * w[2]);
    double dqx = 0.5 * (qw * w[0] + qy * w[2] - qz * w[1]);
    double dqy = 0.5 * (qw * w[1] + qz * w[0] - qx * w[2]);
    double dqz = 0.5 * (qw * w[2] + qx * w[1] - qy * w[0]);
    qw += dqw * dt; qx += dqx * dt; qy += dqy * dt; qz += dqz * dt;
    double n = std::sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
    if (n > 0) { qw /= n; qx /= n; qy /= n; qz /= n; }
    state[6] = qw; state[7] = qx; state[8] = qy; state[9] = qz;
}

// ---------------- Fly analysis ----------------
extern "C" void aero_fly(const double in[12], double out[12]) {
    for (int i = 0; i < 12; i++) out[i] = 0;
    double mass = in[0], wing_area = in[1], rho = in[2], speed = in[3];
    double cl = in[4], cd = in[5], cl_max = in[6], thrust = in[7];
    double cg = in[8], mac = in[9], np = in[10], prop_eff = in[11];
    if (mass <= 0 || wing_area <= 0 || rho <= 0 || speed <= 0 || cl_max <= 0 || cd < 0) {
        out[0] = 0; // insufficient info
        return;
    }
    const double g = 9.80665;
    double weight = mass * g;
    double q = 0.5 * rho * speed * speed;
    double lift = q * wing_area * cl;
    double drag = q * wing_area * cd;
    double stall_speed = std::sqrt(2 * weight / (rho * wing_area * cl_max));
    double eff = (prop_eff > 0 && prop_eff <= 1) ? prop_eff : 1.0;
    out[1] = lift;
    out[2] = weight;
    out[3] = lift / weight;
    out[4] = stall_speed; // min level-flight speed = stall speed at cl_max
    out[5] = stall_speed;
    out[6] = drag;
    out[7] = drag; // thrust required for level flight at this speed
    out[8] = drag * speed / eff;
    out[9] = (cd > 0 && cl > 0) ? cl / cd : 0;
    out[10] = (cl > 0) ? rad2deg(std::atan2(cd, cl)) : 90.0;
    out[11] = (out[9] > 0) ? speed / std::sqrt(1.0 + out[9] * out[9]) : 0;
    // Verdict, in priority order.
    bool have_stability = mac > 0 && np > 0;
    bool have_thrust = thrust > 0;
    if (cl <= 0 || cl > cl_max || lift < weight) out[0] = 1;         // insufficient lift
    else if (have_stability && (np - cg) / mac < 0) out[0] = 4;      // potentially unstable
    else if (have_thrust && thrust < drag) out[0] = 3;               // lift ok, thrust short
    else if (!have_stability || !have_thrust) out[0] = 5;            // additional analysis
    else out[0] = 2;                                                 // potentially capable
}
