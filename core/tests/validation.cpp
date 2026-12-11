// AeroLab core validation suite. Prints measured values vs reference targets
// with PASS/CHECK per line. Exit code = number of CHECK lines (0 = all pass).
// LBM cases are the slow part (tens of seconds on a 4-core host).
#include "../include/aerocore.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

static int g_checks = 0;
static void report(bool ok, const char* name, const std::string& detail) {
    std::printf("%s  %-34s %s\n", ok ? "PASS " : "CHECK", name, detail.c_str());
    if (!ok) g_checks++;
}
static std::string fmt(const char* f, double a) { char b[256]; std::snprintf(b, sizeof b, f, a); return b; }
static std::string fmt2(const char* f, double a, double c) { char b[256]; std::snprintf(b, sizeof b, f, a, c); return b; }
static std::string fmt3(const char* f, double a, double c, double d) { char b[320]; std::snprintf(b, sizeof b, f, a, c, d); return b; }
static bool near(double v, double target, double tol) { return std::fabs(v - target) <= tol; }

int main() {
    auto t_start = std::chrono::steady_clock::now();
    std::printf("AeroLab core validation (%s)\n", aero_version());
    std::printf("------------------------------------------------------------------\n");

    // ISA sea level + 11 km.
    {
        double o[6]; aero_isa(0, o);
        report(near(o[0], 1.225, 0.002) && near(o[1], 288.15, 0.01) && near(o[2], 101325, 5) &&
               near(o[4], 340.3, 0.5), "ISA sea level",
               fmt3("rho=%.4f (1.225) T=%.2f (288.15) p=%.0f (101325)", o[0], o[1], o[2]) +
               fmt(" a=%.2f (340.3)", o[4]));
        aero_isa(11000, o);
        report(near(o[1], 216.65, 0.01) && near(o[2], 22632, 30), "ISA 11 km",
               fmt2("T=%.2f (216.65) p=%.0f (22632)", o[1], o[2]));
    }
    // Section: NACA0012 thin-airfoil cl at 5 deg = 2*pi*alpha = 0.548.
    {
        double o[10]; aero_section("0012", 5, 1e6, o);
        report(near(o[0], 0.548, 0.02), "NACA0012 cl @5deg", fmt("cl=%.4f (0.548 thin-airfoil)", o[0]));
        report(near(o[4], 2 * 3.14159265, 0.05), "NACA0012 cl_alpha", fmt("cl_alpha=%.4f/rad (2pi=6.283)", o[4]));
        report(o[1] > 0.004 && o[1] < 0.012, "NACA0012 cd_est @Re1e6", fmt("cd_est=%.5f (expect ~0.006-0.009)", o[1]));
        double o2[10]; aero_section("4412", 0, 1e6, o2);
        report(near(o2[3], -4.15, 0.3) && near(o2[2], -0.106, 0.02), "NACA4412 alpha0/cm",
               fmt2("alpha0=%.2f deg (-4.15) cm_c4=%.4f (-0.106)", o2[3], o2[2]));
    }
    // Geometry stats vs analytic sphere/cube.
    {
        int h = aero_mesh_sample("sphere", 1.0);
        double st[16]; aero_mesh_stats(h, st);
        double area_ref = 3.14159265, vol_ref = 3.14159265 / 6;
        report(near(st[6], area_ref, 0.03) && near(st[7], vol_ref, 0.015) && st[15] == 1,
               "sphere geometry stats",
               fmt2("area=%.4f (pi) vol=%.4f (pi/6)", st[6], st[7]) + fmt(" watertight=%.0f", st[15]));
        aero_mesh_free(h);
        h = aero_mesh_sample("cube", 2.0);
        aero_mesh_stats(h, st);
        report(near(st[6], 24, 1e-9) && near(st[7], 8, 1e-9), "cube geometry stats",
               fmt2("area=%.3f (24) vol=%.3f (8)", st[6], st[7]));
        aero_mesh_free(h);
        const char* kinds[] = {"wing", "airfoil", "cylinder", "aircraft"};
        for (const char* k : kinds) {
            h = aero_mesh_sample(k, 1.0);
            aero_mesh_stats(h, st);
            char name[64]; std::snprintf(name, sizeof name, "sample %s watertight", k);
            report(h >= 0 && st[15] == 1 && st[12] == 0, name,
                   fmt3("tris=%.0f area=%.4f vol=%.5f", (double)aero_mesh_triangle_count(h), st[6], st[7]) +
                   fmt(" components=%.0f", st[11]));
            aero_mesh_free(h);
        }
    }
    // Panel method: sphere and cylinder Cp minima, near-zero net force.
    {
        int h = aero_mesh_sample("sphere", 0.2);
        int tc = aero_mesh_triangle_count(h);
        std::vector<double> cp(tc);
        double F[3], M[3], d[4];
        int rc = aero_panel(h, 10, 0, 0, 1.225, 3.14159265 * 0.01, cp.data(), F, M, d);
        double mn = 1e9; for (double v : cp) mn = std::min(mn, v);
        double qA = 0.5 * 1.225 * 100 * 3.14159265 * 0.01;
        double fmag = std::sqrt(F[0]*F[0] + F[1]*F[1] + F[2]*F[2]);
        report(rc == 0 && near(mn, -1.25, 0.15), "panel sphere Cp_min",
               fmt("Cp_min=%.3f (-1.25 +/- 0.15)", mn) + fmt(" panels=%.0f", d[0]));
        report(fmag / qA < 0.01, "panel sphere net force ~0",
               fmt("|F|/(qA)=%.5f (potential flow, expect <0.01)", fmag / qA));
        aero_mesh_free(h);

        h = aero_mesh_sample("cylinder", 0.1); // axis Y, flow +X, height 4*D
        tc = aero_mesh_triangle_count(h);
        cp.assign(tc, 0);
        rc = aero_panel(h, 10, 0, 0, 1.225, 0.1 * 0.4, cp.data(), F, M, d);
        mn = 1e9; for (double v : cp) mn = std::min(mn, v);
        report(rc == 0 && near(mn, -3.0, 0.4), "panel cylinder Cp_min",
               fmt("Cp_min=%.3f (-3 +/- 0.4, finite height)", mn));
        aero_mesh_free(h);
    }
    // VLM: AR=8 rectangular wing Cl_alpha vs 2*pi*AR/(AR+2) = 5.03/rad.
    {
        double o[10]; std::vector<double> sc(40);
        int rc = aero_vlm(8, 1, 1, 0, 0, 5, 20, 1.225, 0.01, 40, 4, sc.data(), o);
        double theory = 2 * 3.14159265 * 8 / 10;
        report(rc == 0 && near(o[8], theory, 0.10 * theory), "VLM AR8 Cl_alpha",
               fmt2("Cl_alpha=%.3f/rad (theory %.3f +/-10%%)", o[8], theory) +
               fmt2(" Cl@5deg=%.3f e=%.3f", o[0], o[5]));
        report(o[5] > 0.8 && o[5] <= 1.02, "VLM AR8 span efficiency", fmt("e=%.3f", o[5]));
    }
    // Lifting line: taper 0.45, AR~8.3, e > 0.9.
    {
        double o[6];
        int rc = aero_lifting_line(8, 1.333, 0.6, 5, 2 * 3.14159265, o);
        report(rc == 0 && o[2] > 0.9 && o[2] <= 1.0, "lifting-line e (taper 0.45)",
               fmt3("e=%.3f (>0.9) Cl=%.3f Cdi=%.4f", o[2], o[0], o[1]));
    }
    // Flat-plate Cf vs Schlichting at Re=1e6.
    {
        double o[6];
        aero_drag_buildup(1e6, 10, 2, 1.0, 0, 8, 0.85, 100, o);
        double schlichting = 0.455 / std::pow(std::log10(1e6), 2.58) - 1700.0 / 1e6;
        report(near(o[0], schlichting, 1e-6), "flat-plate Cf Re=1e6",
               fmt2("Cf=%.5f (Schlichting %.5f)", o[0], schlichting));
    }
    // Format round-trips: build sphere, serialize STL/OBJ/PLY in memory, reload.
    {
        int h = aero_mesh_sample("sphere", 0.5);
        int vc = aero_mesh_vertex_count(h), tc = aero_mesh_triangle_count(h);
        std::vector<float> pos(3 * vc);
        std::vector<unsigned int> idx(3 * tc);
        aero_mesh_copy(h, pos.data(), idx.data());
        double st0[16]; aero_mesh_stats(h, st0);
        auto check_reload = [&](const char* format, const std::vector<unsigned char>& bytes,
                                const char* name) {
            int h2 = aero_mesh_load(format, bytes.data(), bytes.size());
            bool ok = h2 >= 0 && aero_mesh_triangle_count(h2) == tc;
            double st[16] = {0};
            if (h2 >= 0) { aero_mesh_stats(h2, st); ok = ok && near(st[7], st0[7], 0.01 * st0[7]); }
            report(ok, name, fmt2("tris=%.0f vol=%.5f", h2 >= 0 ? (double)aero_mesh_triangle_count(h2) : -1, st[7]));
            if (h2 >= 0) aero_mesh_free(h2);
        };
        {   // binary STL
            std::vector<unsigned char> b(84 + (size_t)tc * 50, 0);
            uint32_t n = (uint32_t)tc; std::memcpy(b.data() + 80, &n, 4);
            for (int i = 0; i < tc; i++) {
                unsigned char* p = b.data() + 84 + (size_t)i * 50;
                for (int k = 0; k < 3; k++)
                    std::memcpy(p + 12 + k * 12, &pos[3 * idx[3 * i + k]], 12);
            }
            check_reload("stl", b, "round-trip binary STL");
        }
        {   // ASCII STL
            std::string s = "solid sphere\n";
            char line[256];
            for (int i = 0; i < tc; i++) {
                s += " facet normal 0 0 0\n  outer loop\n";
                for (int k = 0; k < 3; k++) {
                    unsigned int vi = idx[3 * i + k];
                    std::snprintf(line, sizeof line, "   vertex %.7g %.7g %.7g\n",
                                  pos[3*vi], pos[3*vi+1], pos[3*vi+2]);
                    s += line;
                }
                s += "  endloop\n endfacet\n";
            }
            s += "endsolid sphere\n";
            check_reload("stl", std::vector<unsigned char>(s.begin(), s.end()), "round-trip ASCII STL");
        }
        {   // OBJ
            std::string s; char line[256];
            for (int i = 0; i < vc; i++) {
                std::snprintf(line, sizeof line, "v %.7g %.7g %.7g\n", pos[3*i], pos[3*i+1], pos[3*i+2]);
                s += line;
            }
            for (int i = 0; i < tc; i++) {
                std::snprintf(line, sizeof line, "f %u %u %u\n", idx[3*i]+1, idx[3*i+1]+1, idx[3*i+2]+1);
                s += line;
            }
            check_reload("obj", std::vector<unsigned char>(s.begin(), s.end()), "round-trip OBJ");
        }
        {   // PLY ascii
            std::string s; char line[256];
            std::snprintf(line, sizeof line,
                "ply\nformat ascii 1.0\nelement vertex %d\nproperty float x\nproperty float y\n"
                "property float z\nelement face %d\nproperty list uchar int vertex_indices\nend_header\n",
                vc, tc);
            s += line;
            for (int i = 0; i < vc; i++) {
                std::snprintf(line, sizeof line, "%.7g %.7g %.7g\n", pos[3*i], pos[3*i+1], pos[3*i+2]);
                s += line;
            }
            for (int i = 0; i < tc; i++) {
                std::snprintf(line, sizeof line, "3 %u %u %u\n", idx[3*i], idx[3*i+1], idx[3*i+2]);
                s += line;
            }
            check_reload("ply", std::vector<unsigned char>(s.begin(), s.end()), "round-trip PLY ascii");
        }
        {   // PLY binary little-endian
            std::string hdr; char line[256];
            std::snprintf(line, sizeof line,
                "ply\nformat binary_little_endian 1.0\nelement vertex %d\nproperty float x\n"
                "property float y\nproperty float z\nelement face %d\n"
                "property list uchar int vertex_indices\nend_header\n", vc, tc);
            hdr = line;
            std::vector<unsigned char> b(hdr.begin(), hdr.end());
            for (int i = 0; i < vc; i++)
                for (int k = 0; k < 3; k++) {
                    float f = pos[3*i+k];
                    unsigned char fb[4]; std::memcpy(fb, &f, 4);
                    b.insert(b.end(), fb, fb + 4);
                }
            for (int i = 0; i < tc; i++) {
                b.push_back(3);
                for (int k = 0; k < 3; k++) {
                    int32_t vi = (int32_t)idx[3*i+k];
                    unsigned char fb[4]; std::memcpy(fb, &vi, 4);
                    b.insert(b.end(), fb, fb + 4);
                }
            }
            check_reload("ply", b, "round-trip PLY binary LE");
        }
        aero_mesh_free(h);
        // 3MF with deflated model entry (tetrahedron, unit=mm, 1000mm edges
        // -> 1 m; expected volume 1/6 m^3). Deflate stream produced by zlib.
        {
            static const unsigned char deflated[] = {
                125,144,77,78,195,48,16,133,247,61,133,229,61,153,56,17,18,66,182,187,227,4,112,128,
                212,153,54,70,254,169,108,39,74,57,61,142,13,20,4,101,51,30,233,155,153,247,252,248,
                126,181,134,44,24,162,246,78,80,214,180,148,160,83,126,212,238,36,232,203,243,211,221,
                3,221,203,29,183,126,68,67,102,167,147,160,86,27,163,45,38,12,148,228,109,23,5,157,82,
                58,63,2,68,53,161,29,98,99,181,10,62,250,99,106,148,183,208,143,118,112,243,113,80,105,
                14,249,44,40,31,16,186,150,221,67,219,209,124,59,96,244,115,80,24,37,247,135,87,84,137,
                232,49,91,161,36,93,206,152,229,54,105,42,185,197,56,73,158,173,38,189,205,238,74,139,
                43,89,5,205,166,47,165,190,109,21,228,55,196,218,246,31,90,81,157,185,69,43,42,51,144,
                85,225,203,1,79,65,15,238,100,138,153,207,158,44,172,172,44,157,160,93,126,250,237,39,
                32,255,228,172,242,254,22,239,43,239,126,113,246,227,126,95,125,93,221,112,168,89,65,
                141,51,55,215,136,119,252,48,107,51,74,174,19,90,82,7,106,220,89,4,62,24,148,204,229,59};
            const char* name = "3D/3dmodel.model";
            size_t name_len = std::strlen(name);
            std::vector<unsigned char> zip;
            auto put16 = [&](uint32_t v) { zip.push_back(v & 0xff); zip.push_back((v >> 8) & 0xff); };
            auto put32 = [&](uint32_t v) { put16(v & 0xffff); put16((v >> 16) & 0xffff); };
            // local header
            put32(0x04034b50); put16(20); put16(0); put16(8); put16(0); put16(0);
            put32(0); put32((uint32_t)sizeof(deflated)); put32(541);
            put16((uint32_t)name_len); put16(0);
            zip.insert(zip.end(), name, name + name_len);
            zip.insert(zip.end(), deflated, deflated + sizeof(deflated));
            size_t cd_off = zip.size();
            // central directory
            put32(0x02014b50); put16(20); put16(20); put16(0); put16(8); put16(0); put16(0);
            put32(0); put32((uint32_t)sizeof(deflated)); put32(541);
            put16((uint32_t)name_len); put16(0); put16(0); put16(0); put16(0);
            put32(0); put32(0);
            zip.insert(zip.end(), name, name + name_len);
            size_t cd_size = zip.size() - cd_off;
            put32(0x06054b50); put16(0); put16(0); put16(1); put16(1);
            put32((uint32_t)cd_size); put32((uint32_t)cd_off); put16(0);
            int h3 = aero_mesh_load("3mf", zip.data(), zip.size());
            double st[16] = {0};
            if (h3 >= 0) aero_mesh_stats(h3, st);
            report(h3 >= 0 && aero_mesh_triangle_count(h3) == 4 && near(std::fabs(st[7]), 1.0/6, 0.01),
                   "3MF deflated tetrahedron (mm->m)",
                   fmt2("tris=%.0f |vol|=%.4f (1/6)", h3 >= 0 ? (double)aero_mesh_triangle_count(h3) : -1, std::fabs(st[7])));
            if (h3 >= 0) aero_mesh_free(h3);
        }
    }
    // Fly verdict sanity.
    {
        // Known-good model plane: 1.2 kg, 0.35 m2 wing, 14 m/s, healthy cl/cd,
        // thrust margin, CG ahead of neutral point.
        double in[12] = {1.2, 0.35, 1.225, 14, 0.55, 0.045, 1.1, 8.0, 0.06, 0.25, 0.11, 0.75};
        double o[12]; aero_fly(in, o);
        report(o[0] == 2, "fly: model plane verdict",
               fmt3("verdict=%.0f (2=capable) L/W=%.2f stall=%.2f m/s", o[0], o[3], o[5]));
        // Brick: heavy, tiny area, poor cl, huge cd.
        double in2[12] = {2.5, 0.02, 1.225, 14, 0.05, 0.9, 0.1, 0, 0.05, 0.1, 0.06, 0.7};
        aero_fly(in2, o);
        report(o[0] == 1, "fly: brick verdict", fmt2("verdict=%.0f (1=insufficient lift) L/W=%.3f", o[0], o[3]));
    }
    // ---- Input-sensitivity regression suite (v1.1) ----
    // Defect reported from device: aiming airflow away changed nothing in
    // graphs/results. Every solver must respond to every input it depends
    // on, physically; no two distinct configurations may return identical
    // result sets. These tests exercise the exact UI data paths
    // (aero_effective_wind -> aero_vlm_wind / aero_sweep / aero_panel).
    {
        double env[3] = {25 * std::cos(4 * 3.14159265 / 180), 25 * std::sin(4 * 3.14159265 / 180), 0};
        double cen[3] = {0, 0, 0};
        auto eff = [&](double dx, double dy, double dz, double cy, double w[3], double* wt) {
            double src[8] = {0, cy, 0, dx, dy, dz, 20, 0.5};
            aero_effective_wind(env, src, 1, cen, w, wt);
        };
        double w_toward[3], w_away[3], w_cross[3], w_far[3], wt = -1;
        eff(1, 0, 0, 0, w_toward, &wt);
        eff(-1, 0, 0, 0, w_away, nullptr);
        eff(0, 0, 1, 0, w_cross, nullptr);
        double wt_far = -1; eff(1, 0, 0, 3.0, w_far, &wt_far);
        auto sp = [](double w[3]) { return std::sqrt(w[0]*w[0] + w[1]*w[1] + w[2]*w[2]); };
        report(sp(w_toward) > 44 && sp(w_away) < 6 && w_cross[2] == 20 && wt == 1.0 && wt_far < 0.01,
               "effective wind: source direction",
               fmt3("|toward|=%.1f |away|=%.1f cross_z=%.1f", sp(w_toward), sp(w_away), w_cross[2]) +
               fmt(" far_weight=%.4f", wt_far));
        double wa[6]; double rev[3] = {-20, 0, 0}; aero_wind_angles(rev, wa);
        double crs[3] = {0, 0, 20}; double wa2[6]; aero_wind_angles(crs, wa2);
        report(((int)wa[4] & 1) && ((int)wa[4] & 2) && ((int)wa2[4] & 4),
               "wind angles validity flags",
               fmt2("reversed flags=%.0f crosswind flags=%.0f", wa[4], wa2[4]));
        // VLM wind-direction matrix (source-only winds, 20 m/s).
        auto vlm_w = [&](double vx, double vy, double vz, double o[10], double F[3]) {
            return aero_vlm_wind(2, 0.35, 0.22, 5, 3, vx, vy, vz, 1.225, 0.008, 24, 6, nullptr, o, F);
        };
        double o_head[10], o_rev[10], o_above[10], o_below[10], F[3];
        double a4 = 4 * 3.14159265 / 180;
        vlm_w(20 * std::cos(a4), 20 * std::sin(a4), 0, o_head, F);
        vlm_w(-20 * std::cos(a4), -20 * std::sin(a4), 0, o_rev, F);
        vlm_w(0, -20, 0, o_above, F);
        vlm_w(0, 20, 0, o_below, F);
        double o_cross[10]; int rc_cross = vlm_w(0, 0, 20, o_cross, F);
        report(o_head[0] > 0.25 && o_rev[0] < -0.1 && o_above[0] < -0.5 && o_below[0] > 0.5,
               "VLM wind direction matrix",
               fmt3("Cl head=%+.3f reversed=%+.3f above=%+.3f", o_head[0], o_rev[0], o_above[0]) +
               fmt(" below=%+.3f", o_below[0]));
        report(rc_cross != 0, "VLM crosswind refuses (singular wake)",
               fmt("rc=%.0f (nonzero = labelled refusal)", (double)rc_cross));
        // Speed/density scaling: lift ~ V^2 and ~ rho.
        double o_fast[10], o_thin[10];
        vlm_w(40 * std::cos(a4), 40 * std::sin(a4), 0, o_fast, F);
        aero_vlm_wind(2, 0.35, 0.22, 5, 3, 20 * std::cos(a4), 20 * std::sin(a4), 0,
                      0.6125, 0.008, 24, 6, nullptr, o_thin, F);
        report(near(o_fast[3] / o_head[3], 4.0, 0.05) && near(o_thin[3] / o_head[3], 0.5, 0.02),
               "VLM lift scaling V^2 / rho",
               fmt2("2x speed lift x%.2f, half rho lift x%.2f", o_fast[3] / o_head[3], o_thin[3] / o_head[3]));
        report(o_head[5] > 0.8 && o_head[5] < 1.0, "VLM span efficiency physical",
               fmt("e=%.3f (0.8..1.0, not clamped 1.000)", o_head[5]));
        // Sweep series (the exact graph data) must differ by base wind.
        double wing[6] = {2, 0.35, 0.22, 5, 3, 0.008};
        double xs[3] = {-5, 5, 15};
        double sw_head[21], sw_away[21], sw_down[21];
        aero_sweep(wing, "2412", 1.225, 1.81e-5, w_toward, 0, xs, 3, sw_head);
        aero_sweep(wing, "2412", 1.225, 1.81e-5, w_away, 0, xs, 3, sw_away);
        double w_down[3]; eff(0, -1, 0, 0, w_down, nullptr);
        aero_sweep(wing, "2412", 1.225, 1.81e-5, w_down, 0, xs, 3, sw_down);
        bool sweep_differs = std::fabs(sw_head[8] - sw_away[8]) > 0.1 &&
                             std::fabs(sw_head[8] - sw_down[8]) > 0.5 && sw_down[8] < 0;
        report(sweep_differs, "sweep graph responds to wind direction",
               fmt3("Cl@+5 toward=%+.3f away=%+.3f down=%+.3f", sw_head[8], sw_away[8], sw_down[8]));
        // Level 1 scaling exactness.
        double b1[5], b2[5];
        aero_basic(1.225, 25, 1.81e-5, 340.3, 0.57, 0.285, 0.03, 0.5, b1);
        aero_basic(1.225, 50, 1.81e-5, 340.3, 0.57, 0.285, 0.03, 0.5, b2);
        report(near(b2[4] / b1[4], 4.0, 1e-9) && near(b2[0] / b1[0], 4.0, 1e-9),
               "Level1 q/lift scale with V^2", fmt("lift ratio=%.3f", b2[4] / b1[4]));
        // Section / lifting-line / buildup / fly sensitivity (no identical sets).
        double sec1[10], sec2[10], ll1[6], ll2[6], db1[6], db2[6];
        aero_section("2412", 4, 1e6, sec1); aero_section("2412", -4, 1e6, sec2);
        aero_lifting_line(2, 0.35, 0.22, 4, 6.283, ll1);
        aero_lifting_line(2, 0.35, 0.22, -4, 6.283, ll2);
        aero_drag_buildup(1e6, 1.2, 0.57, 1.15, 0.0, 7, 0.9, 383, db1);
        aero_drag_buildup(1e6, 1.2, 0.57, 1.15, 1.0, 7, 0.9, 383, db2);
        report(sec1[0] > 0.5 && sec2[0] < 0 && ll1[0] > 0.3 && ll2[0] < -0.3 && db2[4] > db1[4] * 3,
               "section/LL/buildup sensitivity",
               fmt3("cl %+.3f/%+.3f LL Cl %+.3f", sec1[0], sec2[0], ll1[0]) +
               fmt3("/%+.3f Cd tot %.4f->%.4f", ll2[0], db1[4], db2[4]));
    }
    // Panel direction sensitivity + honest refusal normal to thin wing.
    {
        int h = aero_mesh_sample("wing", 1.0);
        int tc = aero_mesh_triangle_count(h);
        std::vector<double> cp_head(tc), cp_cross(tc);
        double F[3], M[3], d[4];
        int rc1 = aero_panel(h, 25, 0, 0, 1.225, 0.125, cp_head.data(), F, M, d);
        double resid_head = d[3];
        int rc2 = aero_panel(h, 0, 0, 25, 1.225, 0.125, cp_cross.data(), F, M, d);
        double maxdiff = 0;
        for (int i = 0; i < tc; i++) maxdiff = std::max(maxdiff, std::fabs(cp_head[i] - cp_cross[i]));
        int rc3 = aero_panel(h, 0, -25, 0, 1.225, 0.125, nullptr, F, M, d);
        report(rc1 == 0 && rc2 == 0 && maxdiff > 0.2 && resid_head < 1e-6,
               "panel Cp responds to wind direction",
               fmt2("max Cp diff head-vs-cross=%.3f resid=%.1e", maxdiff, resid_head));
        report(rc3 != 0, "panel refuses flow normal to thin wing",
               fmt("rc=%.0f (nonzero = labelled refusal, not garbage Cp)", (double)rc3));
        aero_mesh_free(h);
    }
    // LBM local jet: sign flips with direction, magnitude physical.
    {
        int h = aero_mesh_sample("sphere", 0.5);
        double F1[3], F2[3], M[3], d[8];
        double src1[8] = {0,0,0, 1,0,0, 15, 0.4};
        double src2[8] = {0,0,0, -1,0,0, 15, 0.4};
        int rc1 = aero_lbm(h, 48, 32, 32, 2.0, 1.4, 1.4, 1.225, 1.81e-5, 0.196, 200,
                           src1, 1, F1, M, d, nullptr, nullptr, nullptr, nullptr);
        int rc2 = aero_lbm(h, 48, 32, 32, 2.0, 1.4, 1.4, 1.225, 1.81e-5, 0.196, 200,
                           src2, 1, F2, M, d, nullptr, nullptr, nullptr, nullptr);
        report(rc1 == 0 && rc2 == 0 && F1[0] > 1 && F2[0] < -1 && std::fabs(F1[0]) < 300,
               "LBM local jet direction + sane force",
               fmt2("Fx jet+x=%.1f N jet-x=%.1f N (was 4409 N in v1.0)", F1[0], F2[0]));
        aero_mesh_free(h);
    }
    // LBM sphere Cd at Re ~ 1000 (reference ~0.43-0.5; coarse grid + tau
    // clamp make the effective Re lower, reported honestly).
    {
        int h = aero_mesh_sample("sphere", 0.2);
        double src[8] = {0,0,0, 1,0,0, 10, 0};
        double F[3], M[3], d[8];
        double mu = 1.225 * 10 * 0.2 / 1000.0;
        auto t0 = std::chrono::steady_clock::now();
        int rc = aero_lbm(h, 96, 72, 72, 0.96, 0.72, 0.72, 1.225, mu, 3.14159265 * 0.01,
                          2000, src, 1, F, M, d, nullptr, nullptr, nullptr, nullptr);
        double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        report(rc == 0 && d[5] == 0 && d[2] > 0.40 && d[2] < 0.70, "LBM sphere Cd Re~1000",
               fmt3("Cd=%.3f (ref 0.43-0.6) res=%.4f solid=%.0f", d[2], d[1], d[6]) +
               fmt(" %.1fs", secs));
        aero_mesh_free(h);
    }
    // LBM cylinder Cd at Re ~ 1000 (reference ~1.0-1.2), span-filling in Y.
    {
        int h = aero_mesh_sample("cylinder", 0.1); // D=0.1, height 0.4
        double src[8] = {0,0,0, 1,0,0, 10, 0};
        double F[3], M[3], d[8];
        double mu = 1.225 * 10 * 0.1 / 1000.0;
        auto t0 = std::chrono::steady_clock::now();
        int rc = aero_lbm(h, 112, 64, 112, 0.7, 0.4, 0.7, 1.225, mu, 0.1 * 0.4,
                          1800, src, 1, F, M, d, nullptr, nullptr, nullptr, nullptr);
        double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        report(rc == 0 && d[5] == 0 && d[2] > 0.90 && d[2] < 1.35, "LBM cylinder Cd Re~1000",
               fmt3("Cd=%.3f (ref 1.0-1.2) res=%.4f solid=%.0f", d[2], d[1], d[6]) +
               fmt(" %.1fs", secs));
        aero_mesh_free(h);
    }

    // ---- Live CFD view (v1.3): aero_advect + aero_lbm_live_* ----
    // Expectations are analytic (uniform displacement, solid-body orbit)
    // or physical (drag sign, Cd range, downstream particle motion), never
    // derived from the code under test. Live-vs-aero_lbm equality is the
    // one cross-check: same config must give the same final results.
    {
        // Advect: uniform field -> exact displacement; outside stays;
        // midpoint leaving the box -> Euler step out (caller reseeds).
        {
            int dims[3] = {8, 8, 8};
            double box[6] = {-1, -1, -1, 1, 1, 1};
            std::vector<float> field(8 * 8 * 8 * 4, 0);
            for (size_t i = 0; i < 8 * 8 * 8; i++) {
                field[i * 4 + 0] = 2.0f; field[i * 4 + 1] = -1.0f; field[i * 4 + 2] = 0.5f;
            }
            float p[12] = {0, 0, 0,  -0.5f, 0.25f, -0.25f,  2, 0, 0,  0.95f, 0, 0};
            int moved = aero_advect(field.data(), dims, box, p, 4, 0.1);
            bool ok = moved == 3 &&
                      near(p[0], 0.2, 1e-6) && near(p[1], -0.1, 1e-6) && near(p[2], 0.05, 1e-6) &&
                      near(p[3], -0.3, 1e-6) && near(p[4], 0.15, 1e-6) && near(p[5], -0.2, 1e-6) &&
                      p[6] == 2 && p[7] == 0 && p[8] == 0 &&
                      near(p[9], 1.15, 1e-6) && near(p[10], -0.1, 1e-6);
            report(ok, "advect uniform field exact",
                   fmt("moved=%.0f (3; outside stays)", (double)moved) +
                   fmt3(" p0=(%.4f,%.4f,%.4f) expect (0.2,-0.1,0.05)", p[0], p[1], p[2]));
        }
        // Advect: solid-body rotation u = omega x r, omega = 1 rad/s about
        // Z. Trilinear interpolation reproduces a linear field exactly, so
        // the orbit error is RK2 truncation only: radius/angle analytic.
        {
            int dims[3] = {33, 33, 5};
            double box[6] = {-1, -1, -0.25, 1, 1, 0.25};
            std::vector<float> field((size_t)33 * 33 * 5 * 4, 0);
            for (int iz = 0; iz < 5; iz++)
            for (int iy = 0; iy < 33; iy++)
            for (int ix = 0; ix < 33; ix++) {
                double x = -1 + (ix + 0.5) * 2.0 / 33;
                double y = -1 + (iy + 0.5) * 2.0 / 33;
                float* c = &field[((size_t)(iz * 33 + iy) * 33 + ix) * 4];
                c[0] = (float)(-y); c[1] = (float)x; c[2] = 0;
            }
            float p[3] = {0.5f, 0, 0};
            double quarter[2] = {0, 0};
            for (int i = 1; i <= 628; i++) {
                aero_advect(field.data(), dims, box, p, 1, 0.01);
                if (i == 157) { quarter[0] = p[0]; quarter[1] = p[1]; }
            }
            // t=1.57: angle 1.57 rad -> (0.5cos, 0.5sin) ~ (0.0004, 0.5).
            // t=6.28: angle 6.28-2pi = -0.00319 rad, radius still 0.5.
            double radius = std::sqrt((double)p[0] * p[0] + (double)p[1] * p[1]);
            double angle = std::atan2((double)p[1], (double)p[0]);
            bool ok = near(quarter[0], 0.5 * std::cos(1.57), 2e-3) &&
                      near(quarter[1], 0.5 * std::sin(1.57), 2e-3) &&
                      near(radius, 0.5, 1e-3) && near(angle, 6.28 - 2 * 3.14159265, 2e-3);
            report(ok, "advect solid-body rotation orbit",
                   fmt3("quarter=(%.4f,%.4f) radius=%.5f (0.5)", quarter[0], quarter[1], radius) +
                   fmt(" angle=%.5f rad (expect -0.00319)", angle));
        }
        // Advect: zero field (solid/stagnation) -> no motion at all.
        {
            int dims[3] = {4, 4, 4};
            double box[6] = {-1, -1, -1, 1, 1, 1};
            std::vector<float> field(4 * 4 * 4 * 4, 0);
            float p[6] = {0.1f, -0.2f, 0.3f, -0.4f, 0.5f, -0.6f};
            float before[6]; std::memcpy(before, p, sizeof p);
            int moved = aero_advect(field.data(), dims, box, p, 2, 1.0);
            report(moved == 0 && std::memcmp(before, p, sizeof p) == 0,
                   "advect zero field no motion", fmt("moved=%.0f (0)", (double)moved));
            report(aero_advect(nullptr, dims, box, p, 2, 1.0) == -1 &&
                   aero_lbm_live_snapshot(999999, nullptr, nullptr) == -1 &&
                   aero_lbm_live_start(999999, 16, 16, 16, 1, 1, 1, 1.225, 1.81e-5,
                                       0.1, 10, box, 1) == -1,
                   "live/advect bad inputs rejected", "rc=-1 for bad field/id/mesh");
        }
        // Live session: impulsive-start cylinder (uniform 10 m/s initial
        // condition, wake develops). Snapshot evolution, pause freeze,
        // resume to done, finish == aero_lbm on the same config.
        {
            int h = aero_mesh_sample("cylinder", 0.1);  // D=0.1, height 0.4, axis Y
            int tc = aero_mesh_triangle_count(h);
            double st[16]; aero_mesh_stats(h, st);  // centroid st[8..10]
            double src[8] = {0, 0, 0, 1, 0, 0, 10, 0};
            double mu = 1.225 * 10 * 0.1 / 1000.0;  // Re ~ 1000 as above
            const int NX = 80, NY = 20, NZ = 80, STEPS = 600;
            int id = aero_lbm_live_start(h, NX, NY, NZ, 0.7, 0.4, 0.7, 1.225, mu,
                                         0.1 * 0.4, STEPS, src, 1);
            int dims[3] = {0, 0, 0}; double box[6] = {0};
            int rc_dims = id >= 0 ? aero_lbm_live_dims(id, dims, box) : -1;
            bool dims_ok = rc_dims == 0 && dims[0] == 64 && dims[1] == NY && dims[2] == 64 &&
                           near(box[3] - box[0], 0.7, 1e-12) &&
                           near(0.5 * (box[0] + box[3]), st[8], 1e-9) &&
                           near(0.5 * (box[2] + box[5]), st[10], 1e-9);
            report(id >= 0 && dims_ok, "live dims capped at 64 + box",
                   fmt3("dims=%.0fx%.0fx%.0f (64 cap)", dims[0], dims[1], dims[2]) +
                   fmt2(" box_x=[%.3f,%.3f]", box[0], box[3]));
            size_t nf = (size_t)dims[0] * dims[1] * dims[2] * 4;
            std::vector<float> field_a(nf), field_b(nf), field_b2(nf);
            double info_a[10] = {0}, info_b[10] = {0}, info_b2[10] = {0};
            auto wait_step = [&](double target, double timeout_s) {
                auto t0 = std::chrono::steady_clock::now();
                double info[10] = {0};
                while (std::chrono::duration<double>(
                           std::chrono::steady_clock::now() - t0).count() < timeout_s) {
                    if (aero_lbm_live_snapshot(id, nullptr, info) != 0) return false;
                    if (info[0] >= target || info[7] >= 2) return info[0] >= target;
                    std::this_thread::sleep_for(std::chrono::milliseconds(5));
                }
                return false;
            };
            bool got_a = id >= 0 && wait_step(30, 120);
            if (got_a) aero_lbm_live_snapshot(id, field_a.data(), info_a);
            bool got_b = id >= 0 && wait_step(200, 120);
            int rc_pause = id >= 0 ? aero_lbm_live_pause(id, 1) : -1;
            if (rc_pause == 0) aero_lbm_live_snapshot(id, field_b.data(), info_b);
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            if (rc_pause == 0) aero_lbm_live_snapshot(id, field_b2.data(), info_b2);
            bool differ = got_a && got_b && info_b[0] > info_a[0] &&
                          std::memcmp(field_a.data(), field_b.data(),
                                      nf * sizeof(float)) != 0;
            report(differ, "live snapshots evolve (real solver state)",
                   fmt2("step %.0f -> %.0f, fields differ", info_a[0], info_b[0]) +
                   fmt2(" seq %.0f -> %.0f", info_a[9], info_b[9]));
            bool frozen = rc_pause == 0 && info_b[7] == 1 && info_b2[7] == 1 &&
                          info_b[0] == info_b2[0] && info_b[9] == info_b2[9] &&
                          info_b[3] == info_b2[3] && info_b[4] == info_b2[4] &&
                          std::memcmp(field_b.data(), field_b2.data(),
                                      nf * sizeof(float)) == 0;
            report(frozen, "live pause freezes step + snapshot",
                   fmt2("step=%.0f state=%.0f (1=paused), byte-identical",
                        info_b[0], info_b[7]));
            // snapshot2: conservative solid mask. Cylinder axis is Y through
            // the domain centre, so the centre snapshot cell must be solid,
            // a corner cell fluid, and the mask a minority of cells; field
            // and info must match the plain snapshot while paused.
            {
                size_t ncells = (size_t)dims[0] * dims[1] * dims[2];
                std::vector<unsigned char> solid(ncells, 0xFF);
                std::vector<float> field2(nf);
                double info2[10] = {0};
                int rc2 = aero_lbm_live_snapshot2(id, field2.data(), solid.data(), info2);
                long solid_count = 0;
                bool mask_binary = true;
                for (unsigned char s : solid) {
                    if (s > 1) mask_binary = false;
                    solid_count += s;
                }
                size_t centre = ((size_t)(dims[2] / 2) * dims[1] + dims[1] / 2) *
                                    dims[0] + dims[0] / 2;
                bool ok = rc2 == 0 && mask_binary && solid[centre] == 1 &&
                          solid[0] == 0 && solid_count > 0 &&
                          solid_count < (long)ncells / 2 &&
                          std::memcmp(field2.data(), field_b.data(),
                                      nf * sizeof(float)) == 0 &&
                          info2[0] == info_b[0] && info2[9] == info_b[9] &&
                          aero_lbm_live_snapshot2(id, nullptr, nullptr, nullptr) == 0 &&
                          aero_lbm_live_snapshot2(999999, nullptr, solid.data(),
                                                  nullptr) == -1;
                report(ok, "live snapshot2 solid mask (cylinder)",
                       fmt3("solid cells=%.0f/%.0f centre=%.0f (1)", (double)solid_count,
                            (double)ncells, (double)solid[centre]) +
                       fmt(" corner=%.0f (0), field==snapshot", (double)solid[0]));
            }
            double qA = 0.5 * 1.225 * 100 * 0.04;  // Cd=1 force scale, N
            bool phys = info_b[3] > 0.05 * qA && info_b[3] < 10 * qA &&
                        info_b[6] > 5 && info_b[6] < 30 &&
                        info_b[8] > 0.95 && info_b[8] < 1.05;
            report(phys, "live snapshot force/maxvel/density physical",
                   fmt3("Fx=%.3f N (qA=%.2f) max|u|=%.1f m/s", info_b[3], qA, info_b[6]) +
                   fmt(" mean_rho_lat=%.4f (~1)", info_b[8]));
            // Particles advected through the paused snapshot move downstream.
            {
                const int NP = 81;
                std::vector<float> pts(NP * 3);
                for (int i = 0; i < NP; i++) {
                    pts[i * 3 + 0] = -0.30f;
                    pts[i * 3 + 1] = 0;
                    pts[i * 3 + 2] = -0.25f + 0.5f * i / (NP - 1);
                }
                int moved = aero_advect(field_b.data(), dims, box, pts.data(), NP, 0.005);
                double mean_dx = 0;
                for (int i = 0; i < NP; i++) mean_dx += pts[i * 3] + 0.30;
                mean_dx /= NP;
                report(moved == NP && mean_dx / 0.005 > 5 && mean_dx / 0.005 < 15,
                       "advect through live snapshot downstream",
                       fmt3("moved=%.0f/%.0f mean u=%.1f m/s (inlet 10)",
                            (double)moved, (double)NP, mean_dx / 0.005));
            }
            int rc_resume = id >= 0 ? aero_lbm_live_pause(id, 0) : -1;
            double info_f[10] = {0};
            bool done = false;
            {
                auto t0 = std::chrono::steady_clock::now();
                while (std::chrono::duration<double>(
                           std::chrono::steady_clock::now() - t0).count() < 180) {
                    if (aero_lbm_live_snapshot(id, nullptr, info_f) != 0) break;
                    if (info_f[7] >= 2) { done = true; break; }
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                }
            }
            report(rc_resume == 0 && done && info_f[7] == 2 && info_f[0] == STEPS &&
                   info_f[1] == STEPS && info_f[9] > info_b[9],
                   "live resume runs to done, final snapshot",
                   fmt3("step=%.0f/%.0f state=%.0f (2=done)", info_f[0], info_f[1], info_f[7]));
            std::vector<double> cp_live(tc, 0), cp_sync(tc, 0);
            double F_live[3], M_live[3], d_live[8];
            int rc_fin = id >= 0 ? aero_lbm_live_finish(id, F_live, M_live, d_live,
                                                        cp_live.data()) : -1;
            report(rc_fin == 0 && d_live[0] == STEPS && d_live[5] == 0 &&
                   d_live[2] > 0.6 && d_live[2] < 1.8 &&
                   near(d_live[2], F_live[0] / qA, 1e-9),
                   "live finish Cd physical + consistent",
                   fmt3("Cd=%.3f (cyl ref 1.0-1.2) Fx=%.3f N steps=%.0f",
                        d_live[2], F_live[0], d_live[0]));
            report(id >= 0 && aero_lbm_live_snapshot(id, nullptr, nullptr) == -1,
                   "live finish frees session", "snapshot after finish rc=-1");
            double F_sync[3], M_sync[3], d_sync[8];
            int rc_sync = aero_lbm(h, NX, NY, NZ, 0.7, 0.4, 0.7, 1.225, mu, 0.1 * 0.4,
                                   STEPS, src, 1, F_sync, M_sync, d_sync, nullptr,
                                   cp_sync.data(), nullptr, nullptr);
            double max_diff = 0;
            for (int i = 0; i < 3; i++) {
                max_diff = std::max(max_diff, std::fabs(F_live[i] - F_sync[i]));
                max_diff = std::max(max_diff, std::fabs(M_live[i] - M_sync[i]));
            }
            for (int i = 0; i < 8; i++)
                max_diff = std::max(max_diff, std::fabs(d_live[i] - d_sync[i]));
            double cp_diff = 0;
            for (int i = 0; i < tc; i++)
                cp_diff = std::max(cp_diff, std::fabs(cp_live[i] - cp_sync[i]));
            report(rc_sync == 0 && max_diff < 1e-6 && cp_diff < 1e-9,
                   "live finish matches aero_lbm same config",
                   fmt2("max force/moment/diag diff=%.3g cp diff=%.3g (expect ~0)",
                        max_diff, cp_diff));
            aero_mesh_free(h);
        }
        // Live cancel: while running and while paused; finish reports 3.
        {
            int h = aero_mesh_sample("cylinder", 0.1);
            double src[8] = {0, 0, 0, 1, 0, 0, 10, 0};
            double mu = 1.225 * 10 * 0.1 / 1000.0;
            for (int trial = 0; trial < 2; trial++) {
                int id = aero_lbm_live_start(h, 48, 16, 48, 0.7, 0.4, 0.7, 1.225, mu,
                                             0.04, 100000, src, 1);
                double info[10] = {0};
                bool ok = id >= 0;
                if (ok && trial == 0) {
                    auto t0 = std::chrono::steady_clock::now();
                    while (info[0] < 20 && std::chrono::duration<double>(
                               std::chrono::steady_clock::now() - t0).count() < 60) {
                        aero_lbm_live_snapshot(id, nullptr, info);
                        std::this_thread::sleep_for(std::chrono::milliseconds(5));
                    }
                    ok = info[0] >= 20;
                }
                if (ok && trial == 1) ok = aero_lbm_live_pause(id, 1) == 0;
                auto t_cancel = std::chrono::steady_clock::now();
                if (ok) ok = aero_lbm_live_cancel(id) == 0;
                double F[3], M[3], d[8];
                int rc = id >= 0 ? aero_lbm_live_finish(id, F, M, d, nullptr) : -1;
                double secs = std::chrono::duration<double>(
                    std::chrono::steady_clock::now() - t_cancel).count();
                char name[64];
                std::snprintf(name, sizeof name, "live cancel %s terminates",
                              trial == 0 ? "while running" : "while paused");
                report(ok && rc == 3 && d[0] < 100000 && secs < 10, name,
                       fmt2("rc=%.0f (3=cancelled) steps_done=%.0f", (double)rc, d[0]) +
                       fmt(" finish in %.2fs", secs));
            }
            aero_mesh_free(h);
        }
    }

    // ---- Particle trails (v1.4): aero_particles_* + snapshot2 mask ----
    // Expectations are analytic (uniform displacement, solid-body orbit,
    // slab geometry, pass pattern) or geometric (never inside the mask),
    // never derived from the code under test. Trails must not fade:
    // alpha is exactly 1.0 on every vertex checked below.
    {
        auto make_field = [](const int dims[3], double u, double v, double w) {
            std::vector<float> f((size_t)dims[0] * dims[1] * dims[2] * 4, 0);
            for (size_t i = 0; i < (size_t)dims[0] * dims[1] * dims[2]; i++) {
                f[i * 4 + 0] = (float)u; f[i * 4 + 1] = (float)v; f[i * 4 + 2] = (float)w;
            }
            return f;
        };
        // Uniform field: every trail segment is exactly u*dt (straight
        // line, spacing |u|*dt), head displacement per step exact except
        // on respawn steps, alpha 1, speed |u|. Query/cap semantics too.
        {
            int dims[3] = {8, 8, 8};
            double box[6] = {0, 0, 0, 10, 10, 10};
            double wind[3] = {1, 0, 0};
            std::vector<float> field = make_field(dims, 1.0, 0.2, -0.1);
            const int NP = 20;
            int id = aero_particles_create(NP, 32, 99);
            std::vector<float> prev(NP * 3, 0), pos(NP * 3, 0);
            long exact_steps = 0, transitions = 0;
            for (int step = 0; step < 30; step++) {
                aero_particles_step(id, field.data(), nullptr, dims, box, wind, 0.05, 0);
                aero_particles_positions(id, pos.data(), NP);
                if (step > 0)
                    for (int i = 0; i < NP; i++) {
                        transitions++;
                        if (near(pos[i*3] - prev[i*3], 0.05, 1e-5) &&
                            near(pos[i*3+1] - prev[i*3+1], 0.01, 1e-5) &&
                            near(pos[i*3+2] - prev[i*3+2], -0.005, 1e-5))
                            exact_steps++;
                    }
                prev = pos;
            }
            int nv = aero_particles_trails(id, nullptr, 0);
            std::vector<float> verts((size_t)std::max(nv, 0) * 5, 0);
            int written = aero_particles_trails(id, verts.data(), nv);
            double expect_speed = std::sqrt(1.0 + 0.04 + 0.01);
            bool segs_ok = nv > 0 && nv % 2 == 0 && written == nv;
            for (int i = 0; i + 1 < nv && segs_ok; i += 2) {
                const float* a = &verts[(size_t)i * 5];
                const float* b = &verts[(size_t)(i + 1) * 5];
                segs_ok = near(b[0] - a[0], 0.05, 2e-5) &&
                          near(b[1] - a[1], 0.01, 2e-5) &&
                          near(b[2] - a[2], -0.005, 2e-5) &&
                          a[4] == 1.0f && b[4] == 1.0f &&
                          near(a[3], expect_speed, 1e-5) &&
                          near(b[3], expect_speed, 1e-5);
            }
            float small[25];
            bool caps_ok = aero_particles_trails(id, small, 5) == 4 &&
                           aero_particles_positions(id, small, 3) == 3 &&
                           aero_particles_positions(id, nullptr, 0) == NP;
            report(segs_ok && caps_ok && exact_steps >= 0.9 * transitions,
                   "particles uniform trail exact, alpha=1",
                   fmt3("verts=%.0f exact head steps=%.0f/%.0f", (double)nv,
                        (double)exact_steps, (double)transitions) +
                   fmt(" speed=%.4f (|u|)", expect_speed));
            aero_particles_free(id);
        }
        // Solid-body rotation u = omega x r (omega=1 about Z through the
        // box centre): trail segment endpoints lie on a constant-radius
        // circle and the angle advances by omega*dt per segment.
        {
            int dims[3] = {64, 64, 4};
            double box[6] = {-1, -1, -0.25, 1, 1, 0.25};
            double wind[3] = {1, 0, 0};
            std::vector<float> field((size_t)64 * 64 * 4 * 4, 0);
            for (int iz = 0; iz < 4; iz++)
            for (int iy = 0; iy < 64; iy++)
            for (int ix = 0; ix < 64; ix++) {
                double x = -1 + (ix + 0.5) * 2.0 / 64;
                double y = -1 + (iy + 0.5) * 2.0 / 64;
                float* c = &field[((size_t)(iz * 64 + iy) * 64 + ix) * 4];
                c[0] = (float)(-y); c[1] = (float)x; c[2] = 0;
            }
            int id = aero_particles_create(100, 32, 7);
            for (int step = 0; step < 40; step++)
                aero_particles_step(id, field.data(), nullptr, dims, box, wind, 0.01, 0);
            int nv = aero_particles_trails(id, nullptr, 0);
            std::vector<float> verts((size_t)std::max(nv, 0) * 5, 0);
            aero_particles_trails(id, verts.data(), nv);
            long checked = 0, passed = 0;
            double angle_err = 0;
            for (int i = 0; i + 1 < nv; i += 2) {
                const float* a = &verts[(size_t)i * 5];
                const float* b = &verts[(size_t)(i + 1) * 5];
                double ra = std::sqrt((double)a[0] * a[0] + (double)a[1] * a[1]);
                double rb = std::sqrt((double)b[0] * b[0] + (double)b[1] * b[1]);
                if (ra < 0.15 || ra > 0.92) continue;  // centre / face clamp
                double cross = (double)a[0] * b[1] - (double)a[1] * b[0];
                double dot = (double)a[0] * b[0] + (double)a[1] * b[1];
                double dtheta = std::atan2(cross, dot);
                checked++;
                angle_err += std::fabs(dtheta - 0.01);
                if (std::fabs(rb - ra) < 2e-3 && near(dtheta, 0.01, 2e-3) &&
                    a[4] == 1.0f && b[4] == 1.0f)
                    passed++;
            }
            report(checked > 1000 && passed >= 0.99 * checked,
                   "particles rotation trail on circle",
                   fmt3("segments checked=%.0f passed=%.0f mean |dtheta-0.01|=%.2g",
                        (double)checked, (double)passed,
                        checked ? angle_err / checked : 0));
            aero_particles_free(id);
        }
        // Solid exclusion: uniform +x flow, solid sphere mask (field zero
        // inside, as a snapshot publishes). Zero positions and zero trail
        // vertices inside solid cells over 300 steps, yet particles get
        // around the sphere to downstream and respawn upstream.
        {
            int dims[3] = {64, 32, 32};
            double box[6] = {0, -0.5, -0.5, 2, 0.5, 0.5};
            double wind[3] = {1, 0, 0};
            std::vector<float> field((size_t)64 * 32 * 32 * 4, 0);
            std::vector<unsigned char> solid((size_t)64 * 32 * 32, 0);
            for (int iz = 0; iz < 32; iz++)
            for (int iy = 0; iy < 32; iy++)
            for (int ix = 0; ix < 64; ix++) {
                double x = (ix + 0.5) * 2.0 / 64;
                double y = -0.5 + (iy + 0.5) / 32;
                double z = -0.5 + (iz + 0.5) / 32;
                size_t i = ((size_t)iz * 32 + iy) * 64 + ix;
                double r2 = (x - 1) * (x - 1) + y * y + z * z;
                if (r2 < 0.25 * 0.25) solid[i] = 1; else field[i * 4] = 1.0f;
            }
            auto in_solid = [&](float px, float py, float pz) {
                int ix = (int)(px / 2.0 * 64);
                int iy = (int)((py + 0.5) * 32);
                int iz = (int)((pz + 0.5) * 32);
                if (ix < 0 || iy < 0 || iz < 0 || ix >= 64 || iy >= 32 || iz >= 32)
                    return false;
                return solid[((size_t)iz * 32 + iy) * 64 + ix] != 0;
            };
            const int NP = 500;
            int id = aero_particles_create(NP, 16, 777);
            std::vector<float> pos(NP * 3, 0), prev(NP * 3, 0), verts;
            long pos_viol = 0, trail_viol = 0, downstream = 0, respawns = 0;
            bool alpha_ok = true;
            double max_x = 0;
            for (int step = 0; step < 300; step++) {
                aero_particles_step(id, field.data(), solid.data(), dims, box,
                                    wind, 0.02, 0);
                aero_particles_positions(id, pos.data(), NP);
                for (int i = 0; i < NP; i++) {
                    if (in_solid(pos[i*3], pos[i*3+1], pos[i*3+2])) pos_viol++;
                    if (pos[i*3] > 1.4) downstream++;
                    if (pos[i*3] > max_x) max_x = pos[i*3];
                    if (step > 0 && pos[i*3] < prev[i*3] - 0.5) respawns++;
                }
                prev = pos;
                if (step % 50 == 49) {
                    int nv = aero_particles_trails(id, nullptr, 0);
                    verts.assign((size_t)nv * 5, 0);
                    aero_particles_trails(id, verts.data(), nv);
                    for (int i = 0; i < nv; i++) {
                        if (in_solid(verts[i*5], verts[i*5+1], verts[i*5+2]))
                            trail_viol++;
                        if (verts[i*5+4] != 1.0f) alpha_ok = false;
                    }
                }
            }
            report(pos_viol == 0 && trail_viol == 0 && alpha_ok &&
                   downstream > 0 && max_x > 1.8 && respawns > 0,
                   "particles never inside solid sphere",
                   fmt3("pos viol=%.0f trail viol=%.0f downstream obs=%.0f",
                        (double)pos_viol, (double)trail_viol, (double)downstream) +
                   fmt2(" max_x=%.2f respawns=%.0f", max_x, (double)respawns));
            aero_particles_free(id);
            // Documented opposite: solid == NULL means no exclusion, so
            // particles follow the field through the sphere region.
            std::vector<float> open_field = make_field(dims, 1.0, 0, 0);
            id = aero_particles_create(200, 8, 778);
            long inside_obs = 0;
            for (int step = 0; step < 100; step++) {
                aero_particles_step(id, open_field.data(), nullptr, dims, box,
                                    wind, 0.02, 0);
                if (step < 50) continue;  // initial volume spawns have moved on
                aero_particles_positions(id, pos.data(), 200);
                for (int i = 0; i < 200; i++) {
                    double dx = pos[i*3] - 1, dy = pos[i*3+1], dz = pos[i*3+2];
                    if (dx * dx + dy * dy + dz * dz < 0.2 * 0.2) inside_obs++;
                }
            }
            report(inside_obs > 0, "particles solid=NULL: no exclusion",
                   fmt("obs inside sphere region=%.0f (>0)", (double)inside_obs));
            aero_particles_free(id);
        }
        // Spawn randomness: seed determines the set, different seeds
        // differ, spawns cover the cross-section and are not on a grid.
        {
            int dims[3] = {8, 8, 8};
            double box[6] = {0, -1, -1, 2, 1, 1};
            double wind[3] = {1, 0, 0};
            std::vector<float> field = make_field(dims, 1.0, 0, 0);
            const int NP = 1000;
            auto spawn_set = [&](unsigned long long seed) {
                int id = aero_particles_create(NP, 4, seed);
                aero_particles_step(id, field.data(), nullptr, dims, box, wind,
                                    0.0001, 0);
                std::vector<float> p(NP * 3, 0);
                aero_particles_positions(id, p.data(), NP);
                aero_particles_free(id);
                return p;
            };
            std::vector<float> a = spawn_set(12345), a2 = spawn_set(12345),
                               b = spawn_set(67890);
            bool same_seed = std::memcmp(a.data(), a2.data(),
                                         NP * 3 * sizeof(float)) == 0;
            double mean_abs_dy = 0, mean_y = 0, mean_z = 0;
            for (int i = 0; i < NP; i++) {
                mean_abs_dy += std::fabs(a[i*3+1] - b[i*3+1]);
                mean_y += a[i*3+1]; mean_z += a[i*3+2];
            }
            mean_abs_dy /= NP; mean_y /= NP; mean_z /= NP;
            double var_y = 0, var_z = 0;
            std::vector<float> ys(NP);
            for (int i = 0; i < NP; i++) {
                var_y += (a[i*3+1] - mean_y) * (a[i*3+1] - mean_y);
                var_z += (a[i*3+2] - mean_z) * (a[i*3+2] - mean_z);
                ys[i] = a[i*3+1];
            }
            var_y /= NP; var_z /= NP;  // uniform on [-1,1]: variance 1/3
            std::sort(ys.begin(), ys.end());
            long distinct_y = 1;
            for (int i = 1; i < NP; i++) if (ys[i] - ys[i-1] > 1e-7f) distinct_y++;
            report(same_seed && mean_abs_dy > 0.1 && var_y > 0.15 && var_z > 0.15 &&
                   distinct_y > 950,
                   "particles spawn random, seed-determined",
                   fmt2("same-seed identical, mean|dy| seeds=%.2f var_y=%.2f",
                        mean_abs_dy, var_y) +
                   fmt2(" var_z=%.2f (1/3) distinct_y=%.0f/1000", var_z,
                        (double)distinct_y));
        }
        // Upstream slab follows wind_dir: wind -X (non-unit) respawns in
        // the 3%-8% slab at the +X side, random across the cross-section.
        // Run is short enough that no particle completes 3 passes, so
        // every respawn observed is a pass respawn into the slab.
        {
            int dims[3] = {16, 16, 16};
            double box[6] = {0, 0, 0, 1, 1, 1};
            double wind[3] = {-2, 0, 0};
            std::vector<float> field = make_field(dims, -1.0, 0, 0);
            const int NP = 50;
            int id = aero_particles_create(NP, 8, 4242);
            std::vector<float> pos(NP * 3, 0), prev(NP * 3, 0);
            long respawns = 0;
            bool slab_ok = true;
            double mean_y = 0;
            std::vector<float> respawn_y;
            for (int step = 0; step < 60; step++) {
                aero_particles_step(id, field.data(), nullptr, dims, box, wind,
                                    0.02, 0);
                aero_particles_positions(id, pos.data(), NP);
                if (step > 0)
                    for (int i = 0; i < NP; i++)
                        if (pos[i*3] > prev[i*3] + 0.2) {
                            respawns++;
                            if (pos[i*3] < 0.92 - 1e-6 || pos[i*3] > 0.97 + 1e-6)
                                slab_ok = false;
                            respawn_y.push_back(pos[i*3+1]);
                            mean_y += pos[i*3+1];
                        }
                prev = pos;
            }
            double var_y = 0;
            if (respawns > 0) {
                mean_y /= respawns;
                for (float y : respawn_y) var_y += (y - mean_y) * (y - mean_y);
                var_y /= respawns;  // uniform on [0,1]: variance 1/12
            }
            report(respawns >= 50 && slab_ok && var_y > 0.01,
                   "particles respawn slab follows wind -X",
                   fmt2("respawns=%.0f all x in [0.92,0.97] var_y=%.3f (1/12)",
                        (double)respawns, var_y));
            aero_particles_free(id);
        }
        // Pause: dt=0 is a strict no-op (byte-identical trails/positions,
        // and unspawned particles stay unspawned).
        {
            int dims[3] = {8, 8, 8};
            double box[6] = {0, 0, 0, 1, 1, 1};
            double wind[3] = {1, 0, 0};
            std::vector<float> field = make_field(dims, 1.0, 0, 0);
            int id = aero_particles_create(50, 16, 31);
            float p0[3] = {-1, -1, -1};
            aero_particles_step(id, field.data(), nullptr, dims, box, wind, 0, 0);
            bool unspawned = aero_particles_trails(id, nullptr, 0) == 0 &&
                             aero_particles_positions(id, p0, 1) == 1 &&
                             p0[0] == 0 && p0[1] == 0 && p0[2] == 0;
            for (int step = 0; step < 5; step++)
                aero_particles_step(id, field.data(), nullptr, dims, box, wind,
                                    0.02, 0);
            int nv = aero_particles_trails(id, nullptr, 0);
            std::vector<float> verts_a((size_t)nv * 5), verts_b((size_t)nv * 5);
            std::vector<float> pos_a(50 * 3), pos_b(50 * 3);
            aero_particles_trails(id, verts_a.data(), nv);
            aero_particles_positions(id, pos_a.data(), 50);
            for (int i = 0; i < 3; i++)
                aero_particles_step(id, field.data(), nullptr, dims, box, wind, 0, 0);
            int nv2 = aero_particles_trails(id, verts_b.data(), nv);
            aero_particles_positions(id, pos_b.data(), 50);
            bool frozen = nv > 0 && nv2 == nv &&
                          std::memcmp(verts_a.data(), verts_b.data(),
                                      (size_t)nv * 5 * sizeof(float)) == 0 &&
                          std::memcmp(pos_a.data(), pos_b.data(),
                                      50 * 3 * sizeof(float)) == 0;
            report(unspawned && frozen, "particles dt=0 pause byte-identical",
                   fmt("verts=%.0f frozen across paused steps", (double)nv));
            aero_particles_free(id);
        }
        // Respawn trail break under a tiny max_age: no segment longer
        // than one step of travel (no cross-domain streak), ever.
        {
            int dims[3] = {16, 8, 8};
            double box[6] = {0, 0, 0, 2, 1, 1};
            double wind[3] = {1, 0, 0};
            std::vector<float> field = make_field(dims, 1.0, 0, 0);
            const int NP = 100;
            int id = aero_particles_create(NP, 16, 5150);
            std::vector<float> pos(NP * 3, 0), prev(NP * 3, 0), verts;
            double max_seg = 0;
            long jumps = 0;
            bool in_box = true;
            for (int step = 0; step < 60; step++) {
                aero_particles_step(id, field.data(), nullptr, dims, box, wind,
                                    0.02, 0.05);
                aero_particles_positions(id, pos.data(), NP);
                for (int i = 0; i < NP; i++) {
                    if (pos[i*3] < 0 || pos[i*3] > 2 || pos[i*3+1] < 0 ||
                        pos[i*3+1] > 1 || pos[i*3+2] < 0 || pos[i*3+2] > 1)
                        in_box = false;
                    if (step > 0) {
                        double dx = pos[i*3] - prev[i*3];
                        double dy = pos[i*3+1] - prev[i*3+1];
                        double dz = pos[i*3+2] - prev[i*3+2];
                        if (dx * dx + dy * dy + dz * dz > 0.01) jumps++;
                    }
                }
                prev = pos;
                int nv = aero_particles_trails(id, nullptr, 0);
                verts.assign((size_t)nv * 5, 0);
                aero_particles_trails(id, verts.data(), nv);
                for (int i = 0; i + 1 < nv; i += 2) {
                    const float* a = &verts[(size_t)i * 5];
                    const float* b = &verts[(size_t)(i + 1) * 5];
                    double dx = b[0] - a[0], dy = b[1] - a[1], dz = b[2] - a[2];
                    max_seg = std::max(max_seg, std::sqrt(dx*dx + dy*dy + dz*dz));
                }
            }
            report(in_box && jumps > 0 && max_seg <= 0.021,
                   "particles max_age respawn: no streak",
                   fmt2("max segment=%.4f (u*dt=0.02) respawn jumps=%.0f",
                        max_seg, (double)jumps));
            aero_particles_free(id);
        }
        // Pass counting: 3 passes per life. Single particle, uniform +X,
        // no age limit. Respawn pattern must be upstream-slab, slab,
        // volume replacement (despawn after the 3rd exit), then slab,
        // slab, volume again -- passes reset on replacement. A volume
        // spawn could in principle land inside the slab range (5% of the
        // volume) and be indistinguishable; the fixed seed's volume
        // spawns land outside it. Trail is empty at every respawn step
        // (single spawn point: no connecting segment).
        {
            int dims[3] = {16, 16, 16};
            double box[6] = {0, 0, 0, 1, 1, 1};
            double wind[3] = {1, 0, 0};
            std::vector<float> field = make_field(dims, 1.0, 0, 0);
            int id = aero_particles_create(1, 16, 2026);
            float prev[3] = {0, 0, 0};
            std::vector<float> spawn_x;
            std::vector<std::vector<float>> spawns;
            bool trail_breaks = true;
            for (int step = 0; step < 2000 && spawn_x.size() < 6; step++) {
                aero_particles_step(id, field.data(), nullptr, dims, box, wind,
                                    0.01, 0);
                float p[3];
                aero_particles_positions(id, p, 1);
                if (step > 0 && p[0] < prev[0] - 0.2) {
                    spawn_x.push_back(p[0]);
                    spawns.push_back({p[0], p[1], p[2]});
                    if (aero_particles_trails(id, nullptr, 0) != 0)
                        trail_breaks = false;
                }
                prev[0] = p[0]; prev[1] = p[1]; prev[2] = p[2];
            }
            auto in_slab = [](float x) { return x >= 0.03f - 1e-6f && x <= 0.08f + 1e-6f; };
            bool pattern = spawn_x.size() == 6 && in_slab(spawn_x[0]) &&
                           in_slab(spawn_x[1]) && !in_slab(spawn_x[2]) &&
                           in_slab(spawn_x[3]) && in_slab(spawn_x[4]) &&
                           !in_slab(spawn_x[5]);
            bool replacement_differs = spawn_x.size() == 6 &&
                std::fabs(spawns[2][1] - spawns[1][1]) +
                std::fabs(spawns[2][2] - spawns[1][2]) > 1e-3;
            std::string xs;
            for (float x : spawn_x) xs += fmt(" %.3f", x);
            report(pattern && trail_breaks && replacement_differs,
                   "particles 3 passes then despawn/replace",
                   "respawn x:" + xs + " (slab,slab,volume x2)");
            aero_particles_free(id);
        }
        // Bad inputs rejected; NULL/zero wind_dir means +X (accepted).
        {
            int dims[3] = {8, 8, 8};
            double box[6] = {0, 0, 0, 1, 1, 1};
            double zero_wind[3] = {0, 0, 0};
            std::vector<float> field = make_field(dims, 1.0, 0, 0);
            int id = aero_particles_create(10, 8, 1);
            bool ok = aero_particles_create(0, 8, 1) == -1 &&
                      aero_particles_create(20001, 8, 1) == -1 &&
                      aero_particles_create(10, 1, 1) == -1 &&
                      aero_particles_create(10, 129, 1) == -1 &&
                      aero_particles_step(999999, field.data(), nullptr, dims,
                                          box, zero_wind, 0.01, 0) == -1 &&
                      aero_particles_step(id, nullptr, nullptr, dims, box,
                                          zero_wind, 0.01, 0) == -1 &&
                      aero_particles_step(id, field.data(), nullptr, dims, box,
                                          zero_wind, -0.01, 0) == -1 &&
                      aero_particles_trails(999999, nullptr, 0) == -1 &&
                      aero_particles_trails(id, nullptr, -1) == -1 &&
                      aero_particles_positions(999999, nullptr, 0) == -1 &&
                      aero_particles_step(id, field.data(), nullptr, dims, box,
                                          zero_wind, 0.01, 0) == 0 &&
                      aero_particles_step(id, field.data(), nullptr, dims, box,
                                          nullptr, 0.01, 0) == 0;
            aero_particles_free(999999);  // no-op, must not crash
            aero_particles_free(id);
            report(ok, "particles bad inputs rejected",
                   "rc=-1 bad n/trail/id/field/dt; zero/NULL wind ok");
        }
    }

    double total = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
    std::printf("------------------------------------------------------------------\n");
    std::printf("%s: %d CHECK line(s), total %.1fs\n", g_checks == 0 ? "ALL PASS" : "SOME CHECKS",
                g_checks, total);
    return g_checks;
}
