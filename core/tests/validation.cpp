// AeroLab core validation suite. Prints measured values vs reference targets
// with PASS/CHECK per line. Exit code = number of CHECK lines (0 = all pass).
// LBM cases are the slow part (tens of seconds on a 4-core host).
#include "../include/aerocore.h"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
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

    double total = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
    std::printf("------------------------------------------------------------------\n");
    std::printf("%s: %d CHECK line(s), total %.1fs\n", g_checks == 0 ? "ALL PASS" : "SOME CHECKS",
                g_checks, total);
    return g_checks;
}
