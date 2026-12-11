// AeroLab core end-to-end demo: sample aircraft -> panel + quick LBM +
// VLM AoA sweep + fly verdict. Prints measured numbers only.
#include "../include/aerocore.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

int main() {
    std::printf("AeroLab core demo (%s)\n", aero_version());
    double isa[6];
    aero_isa(0, isa);
    std::printf("ISA sea level: rho=%.3f kg/m3, T=%.2f K, p=%.0f Pa, a=%.1f m/s\n",
                isa[0], isa[1], isa[2], isa[4]);

    // Sample aircraft, span 1.6 m. Wing: root chord span/6, tip half root.
    const double span = 1.6;
    int h = aero_mesh_sample("aircraft", span);
    double st[16];
    aero_mesh_stats(h, st);
    std::printf("aircraft sample: %d tris, area=%.3f m2, vol=%.4f m3, components=%.0f, watertight=%.0f\n",
                aero_mesh_triangle_count(h), st[6], st[7], st[11], st[15]);
    double root_chord = span / 6.0, tip_chord = root_chord * 0.5;
    double wing_area = span * 0.5 * (root_chord + tip_chord);
    const double speed = 15.0, rho = isa[0];

    // Panel method at 5 deg AoA (wind vector in object frame: +X aft, +Y up).
    {
        double alpha = 5.0 * 3.14159265 / 180.0;
        int tc = aero_mesh_triangle_count(h);
        std::vector<double> cp(tc);
        double F[3], M[3], d[4];
        int rc = aero_panel(h, speed * std::cos(alpha), speed * std::sin(alpha), 0,
                            rho, wing_area, cp.data(), F, M, d);
        double mn = 1e9, mx = -1e9;
        for (double v : cp) { mn = std::min(mn, v); mx = std::max(mx, v); }
        std::printf("panel @5deg: rc=%d panels=%.0f Cp[%.2f, %.2f] F=(%.2f, %.2f, %.2f) N "
                    "Cl=%.3f Cd_press=%.4f (no wake: lift understated, see README)\n",
                    rc, d[0], mn, mx, F[0], F[1], F[2], d[1], d[2]);
    }

    // VLM sweep -2..12 deg.
    std::printf("VLM sweep (span %.2f m, root %.3f, tip %.3f, %.0f m/s):\n",
                span, root_chord, tip_chord, speed);
    std::printf("  alpha    Cl      Cdi     Cd_tot  lift(N)  drag(N)   e\n");
    double cl_at_5 = 0, cd_at_5 = 0;
    for (double alpha = -2; alpha <= 12.01; alpha += 2) {
        double o[10];
        aero_vlm(span, root_chord, tip_chord, 8, 3, alpha, speed, rho, 0.012, 40, 4, nullptr, o);
        std::printf("  %5.1f  %7.3f  %7.4f  %7.4f  %7.2f  %7.3f  %.3f\n",
                    alpha, o[0], o[1], o[2], o[3], o[4], o[5]);
        if (std::fabs(alpha - 6) < 0.01) { cl_at_5 = o[0]; cd_at_5 = o[2]; }
    }

    // Quick LBM on the aircraft (coarse grid, short run: qualitative force).
    {
        double src[8] = {0, 0, 0, 1, 0, 0, speed, 0};
        double F[3], M[3], d[8];
        int rc = aero_lbm(h, 72, 40, 72, 2.4, 1.333, 2.4, rho, isa[3], wing_area,
                          900, src, 1, F, M, d, nullptr, nullptr, nullptr, nullptr);
        std::printf("LBM quick coarse voxel grid (72x40x72, 900 steps, qualitative): rc=%d F=(%.2f, %.2f, %.2f) N "
                    "Cd=%.3f Cl=%.3f res=%.3f solid=%.0f diverged=%.0f\n",
                    rc, F[0], F[1], F[2], d[2], d[3], d[1], d[6], d[5]);
    }
    aero_mesh_free(h);

    // Section + drag buildup at cruise.
    {
        double sec[10];
        double re = rho * speed * root_chord / isa[3];
        aero_section("4412", 4, re, sec);
        std::printf("NACA4412 @4deg Re=%.2e: cl=%.3f cd_est=%.5f cm=%.3f transition x/c=%.2f stall_est=%.1f deg\n",
                    re, sec[0], sec[1], sec[2], sec[5], sec[9]);
        double db[6];
        aero_drag_buildup(re, st[6], wing_area, 1.15, cl_at_5, span * span / wing_area, 0.85,
                          0.5 * rho * speed * speed, db);
        std::printf("drag buildup: Cf=%.5f parasite Cd=%.4f induced Cd=%.4f total Cd=%.4f\n",
                    db[0], db[1], db[3], db[4]);
    }

    // Fly verdict for a 1.2 kg model using VLM numbers near cruise alpha.
    {
        double in[12] = {1.2, wing_area, rho, speed, cl_at_5, cd_at_5, 1.1, 9.0,
                         0.07, 0.22, 0.12, 0.75};
        double o[12];
        aero_fly(in, o);
        const char* verdicts[] = {"insufficient info", "insufficient lift", "potentially capable",
                                  "adequate lift, insufficient thrust", "potentially unstable",
                                  "additional analysis needed"};
        int v = (int)o[0];
        std::printf("fly verdict: %d (%s), L/W=%.2f, stall=%.2f m/s, drag=%.2f N, "
                    "power req=%.1f W, glide=%.1f, sink=%.2f m/s\n",
                    v, (v >= 0 && v <= 5) ? verdicts[v] : "?", o[3], o[5], o[6], o[8], o[9], o[11]);
    }
    return 0;
}
