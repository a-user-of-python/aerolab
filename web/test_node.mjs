// AeroLab web verification.
// 1. Extracts the inline <script> blocks from docs/index.html, syntax-checks
//    and evaluates the DOM-free parts (pure helpers + core wrapper) in Node.
// 2. Tests pure helpers and the core marshalling wrapper against a mock module.
// 3. If docs/aerocore.js exists (built by web/build_wasm.sh / CI), loads the
//    REAL WASM core and runs physics smoke checks through the same wrapper
//    the page uses. Exit code 2 = page logic OK but core not built here.
import { readFileSync, existsSync } from "node:fs";
import { createRequire } from "node:module";
import vm from "node:vm";
import path from "node:path";
import { fileURLToPath } from "node:url";

const root = path.join(path.dirname(fileURLToPath(import.meta.url)), "..");
const html = readFileSync(path.join(root, "docs/index.html"), "utf8");
let failures = 0;
const check = (name, cond, extra = "") => {
  console.log(`${cond ? "PASS" : "FAIL"}  ${name}${extra ? "  " + extra : ""}`);
  if (!cond) failures++;
};
const near = (a, b, tol) => Math.abs(a - b) <= tol;

// --- extract + evaluate inline scripts (no document -> UI init is skipped,
//     but later blocks reference document at top level via $("gl")... guard:
//     provide a minimal document stub whose getElementById returns null-ish
//     objects only where needed. The app blocks define functions; only the
//     renderer block touches the DOM immediately ($("gl").getContext).)
const scripts = [...html.matchAll(/<script>([\s\S]*?)<\/script>/g)].map(m => m[1]);
check("inline script blocks found", scripts.length >= 3, `(${scripts.length})`);
scripts.forEach((s, i) => { new vm.Script(s, { filename: `inline-${i}.js` }); });
check("all inline scripts parse", true);

// Evaluate only block 1 (pure helpers + wrapCore): it is DOM-free by design.
const ctx = vm.createContext({ console });
vm.runInContext(scripts[0], ctx);
const Pure = ctx.AeroLabPure, wrapCore = ctx.AeroLabWrapCore;
check("pure helpers exported", !!Pure && !!wrapCore);

// --- pure helper tests ---
check("colormap endpoints differ", Pure.colormap(0)[2] > 0.4 && Pure.colormap(1)[0] > 0.6);
check("colormap clamps", Pure.colormap(-5).join() === Pure.colormap(0).join());
const w = Pure.windVector(30, 0, 0);
check("wind vector alpha=0 is +x", near(w[0], 30, 1e-9) && near(w[1], 0, 1e-9));
const w2 = Pure.windVector(30, 10, 0);
check("wind vector alpha>0 gains +y (core frame)", w2[1] > 0 && near(Math.hypot(...w2), 30, 1e-9));
const ld = Pure.liftDrag([2, 10, 0], [30, 0, 0]);
check("lift/drag decomposition", near(ld.drag, 2, 1e-9) && near(ld.lift, 10, 1e-9));
check("csv escaping", Pure.toCsv([["a,b", 'c"d']]) === '"a,b","c""d"\n');
const tv = Pure.triToVertex(new Float64Array([3, 6]), new Uint32Array([0, 1, 2, 1, 2, 3]), 4);
check("tri->vertex averaging", tv[0] === 3 && tv[1] === 4.5 && tv[3] === 6);
// uniform field streamline goes straight
{
  const nx = 8, ny = 4, nz = 4, f = new Float32Array(nx * ny * nz * 4);
  for (let i = 0; i < nx * ny * nz; i++) f[i * 4] = 10;
  const line = Pure.streamline(f, nx, ny, nz, [8, 4, 4], [0, 0, 0], [-3, 0, 0], 0.5, 20);
  check("streamline in uniform field", line.length > 5 &&
    line.every(p => Math.abs(p[1]) < 1e-9 && Math.abs(p[2]) < 1e-9));
  check("sampleField outside -> null",
    Pure.sampleField(f, nx, ny, nz, [8, 4, 4], [0, 0, 0], [99, 0, 0]) === null);
}

// --- mock-module marshalling test for wrapCore ---
{
  const mem = new ArrayBuffer(1 << 20);
  let bump = 1024;
  const M = {
    HEAPU8: new Uint8Array(mem), HEAPF32: new Float32Array(mem),
    HEAPF64: new Float64Array(mem), HEAPU32: new Uint32Array(mem),
    _malloc: n => { const p = bump; bump += (n + 7) & ~7; return p; },
    _free: () => {},
    cwrap: name => ({
      aero_version: () => "mock-1",
      aero_last_error: () => "",
      aero_isa: (alt, out) => { M.HEAPF64.set([1.225, 288.15, 101325, 1.8e-5, 340, 1.47e-5], out / 8); },
      aero_mesh_sample: () => 7,
      aero_mesh_vertex_count: () => 3,
      aero_mesh_triangle_count: () => 1,
      aero_mesh_copy: (h, pp, ip) => {
        M.HEAPF32.set([0, 0, 0, 1, 0, 0, 0, 1, 0], pp / 4);
        M.HEAPU32.set([0, 1, 2], ip / 4);
      },
      aero_fly: (pin, pout) => {
        const inp = M.HEAPF64.subarray(pin / 8, pin / 8 + 12);
        M.HEAPF64.set([2, inp[0] * 9.81, inp[0] * 9.81, 1, 20, 18, 100, 100, 2000, 10, 5.7, 2], pout / 8);
      },
    }[name] || (() => 0)),
  };
  const core = wrapCore(M);
  check("mock: version", core.version() === "mock-1");
  check("mock: isa marshalling", near(core.isa(0)[0], 1.225, 1e-12));
  const md = core.meshData(7);
  check("mock: meshData copies", md.vc === 3 && md.tc === 1 && md.positions[3] === 1 && md.indices[2] === 2);
  const fly = core.fly([600, 13, 1.225, 30, 0.5, 0.04, 1.4, 2500, 0.35, 1.3, 0.55, 0.8]);
  check("mock: fly marshalling", fly[0] === 2 && near(fly[3], 1, 1e-12));
}

// --- real WASM core, if built ---
const coreJs = path.join(root, "docs/aerocore.js");
if (!existsSync(coreJs)) {
  console.log("\nNOTE: docs/aerocore.js not built here — real-core checks skipped.");
  console.log("Build with web/build_wasm.sh (needs Emscripten) or via CI (web/WORKFLOW-WEB.yml).");
  
// Page-level sideslip sign: extract the env() rotation lines from the
// shipped page and verify beta=+10deg produces vz>0 with
// asin(vz/|v|)=+10deg (core convention), independently of core code.
{
  const fs = await import("node:fs");
  const page = fs.readFileSync(new URL("../docs/index.html", import.meta.url), "utf8");
  const m = page.match(/let r=\[u\[0\][^;]+;\s*r=\[[^;]+;/);
  check("page env() rotation lines found", !!m, m ? "" : "regex missed");
  if (m) {
    const u = [1, 0, 0], a = 4 * Math.PI / 180, b = 10 * Math.PI / 180;
    const r = eval(m[0] + " r");
    const speed = Math.hypot(...r);
    const betaDeg = Math.asin(r[2] / speed) * 180 / Math.PI;
    check("page beta sign: +10deg sideslip gives beta_eff +10deg",
      Math.abs(betaDeg - 10) < 0.5, `beta_eff=${betaDeg.toFixed(2)}`);
  }
}

console.log(failures ? `\n${failures} FAILURE(S)` : "\nPage-logic checks all passed.");
  process.exit(failures ? 1 : 2);
}
const require = createRequire(import.meta.url);
const createAeroCore = require(coreJs);
const M = await createAeroCore();
const core = wrapCore(M);
console.log("\nReal core:", core.version());
const isa = core.isa(0);
check("ISA sea level rho", near(isa[0], 1.225, 0.01), `rho=${isa[0]}`);
check("ISA sea level p", near(isa[2], 101325, 500), `p=${isa[2]}`);
const basic = core.basic(isa[0], 30, isa[3], isa[4], 13, 1.3, 0.04, 0.5);
check("basic q", near(basic[0], 0.5 * isa[0] * 900, 1), `q=${basic[0]}`);
check("basic Mach", near(basic[2], 30 / isa[4], 0.005), `M=${basic[2]}`);
for (const kind of ["wing", "aircraft", "sphere", "cylinder", "cube", "airfoil"]) {
  const h = core.meshSample(kind, 3);
  check(`sample ${kind} loads`, h >= 0, h < 0 ? core.lastError() : "");
  if (h >= 0) {
    const md = core.meshData(h), st = core.meshStats(h);
    check(`sample ${kind} geometry`, md.vc > 0 && md.tc > 0 && st[6] > 0,
      `${md.vc} verts ${md.tc} tris area=${st[6].toFixed(2)} watertight=${st[15]}`);
    if (kind === "wing") {
      const wind = Pure.windVector(30, 4, 0);
      const r = core.panel(h, wind, isa[0], 4.5, md.tc);
      check("panel on wing runs", r.rc === 0, r.rc ? core.lastError() : `force=${r.force.map(x => x.toFixed(1))}`);
      if (r.rc === 0) {
        // Honest expectation: the panel method has NO wake / NO Kutta condition,
        // so wing lift is ~0 (here slightly negative) BY CONSTRUCTION -- it is
        // not a lift solver. VLM (checked below) is the lift path. What panel
        // must get right is a sane Cp distribution.
        const ld2 = Pure.liftDrag(r.force, wind);
        const q = 0.5 * isa[0] * 900;
        const cl = ld2.lift / (q * 4.5), cd = ld2.drag / (q * 4.5);
        check("panel wing |Cl| small (no wake/Kutta: lift ~0 by construction)",
          Math.abs(cl) < 0.05, `Cl=${cl.toFixed(4)} Cd=${cd.toFixed(4)} lift=${ld2.lift.toFixed(1)}N`);
        check("panel Cp finite", r.cp.every(Number.isFinite));
        const cpMin = Math.min(...r.cp), cpMax = Math.max(...r.cp);
        // Dense exact solve (1848 panels, residual ~1e-14) resolves the
        // leading-edge suction peak Cp~-3.17; the v1.0 GMRES path was
        // under-converged and smoothed it to -1.46.
        check("panel wing Cp range sane (suction present, stagnation Cp<=~1)",
          cpMin < -0.5 && cpMin > -4.0 && cpMax > 0.8 && cpMax <= 1.05,
          `Cp=[${cpMin.toFixed(3)}, ${cpMax.toFixed(3)}]`);
      }
    }
    if (kind === "sphere") {
      // Bluff-body panel check: potential-flow sphere Cp_min = -1.25 theory;
      // this discretisation measures approx -1.29.
      const r = core.panel(h, Pure.windVector(30, 0, 0), isa[0], 4.5, md.tc);
      check("panel on sphere runs", r.rc === 0, r.rc ? core.lastError() : "");
      if (r.rc === 0) {
        const cpMin = Math.min(...r.cp), cpMax = Math.max(...r.cp);
        check("panel sphere Cp_min approx -1.29", near(cpMin, -1.29, 0.15),
          `Cp_min=${cpMin.toFixed(3)}`);
        check("panel sphere Cp range sane", r.cp.every(Number.isFinite) &&
          cpMax > 0.8 && cpMax <= 1.05, `Cp=[${cpMin.toFixed(3)}, ${cpMax.toFixed(3)}]`);
      }
      // LBM smoke on the sphere (bluff body: solid cells + real drag at coarse
      // grid; a thin wing voxelises to 0 solid cells here and would be vacuous).
      // mu = dynamic viscosity Pa*s (isa[3]), NOT nu -- aerocore.h contract.
      const t0 = Date.now();
      const lbm = core.lbm(h, { nx: 56, ny: 32, nz: 32, dom: [12, 8, 8],
        rho: isa[0], mu: isa[3], refArea: Math.PI * 1.5 * 1.5, steps: 120, tc: md.tc,
        sources: new Float64Array([0, 0, 0, 1, 0, 0, 30, 0]),
        onProgress: () => false });
      const lbmMs = Date.now() - t0;
      check("LBM smoke runs (sphere, mu)", lbm.rc === 0, lbm.rc ? core.lastError() :
        `steps=${lbm.diag[0]} Cd=${lbm.diag[2].toFixed(3)} Cl=${lbm.diag[3].toExponential(2)} ` +
        `solid=${lbm.diag[6]} diverged=${lbm.diag[5]} ${lbmMs}ms`);
      if (lbm.rc === 0) {
        check("LBM field finite", lbm.field.every(Number.isFinite));
        check("LBM force/diag finite, solid cells > 0, drag +x, Cd sane",
          [...lbm.force, ...lbm.moment, ...lbm.diag].every(Number.isFinite) &&
          lbm.diag[6] > 0 && lbm.force[0] > 0 && lbm.diag[2] > 0.2 && lbm.diag[2] < 2.5 &&
          lbm.diag[5] === 0,
          `force=${lbm.force.map(x => x.toFixed(1))} diag=${lbm.diag.map(x => +x.toFixed(4))}`);
      }
    }
    core.meshFree(h);
  }
}
const vlm = core.vlm(10, 1.6, 1.0, 0, 3, 4, 30, isa[0], 0.008, 24, 6);
check("VLM span efficiency clamped (0<e<=1)", vlm.out[5] > 0 && vlm.out[5] <= 1 + 1e-9, `e=${vlm.out[5].toFixed(3)}`);
check("VLM runs, Cl>0 at alpha=4", vlm.rc === 0 && vlm.out[0] > 0.1,
  vlm.rc ? core.lastError() : `Cl=${vlm.out[0].toFixed(3)} Cdi=${vlm.out[1].toFixed(4)} e=${vlm.out[5].toFixed(3)}`);
const sec = core.section("2412", 4, 1e6);
check("section 2412 cl>0", sec.rc === 0 && sec.out[0] > 0.3,
  sec.rc ? core.lastError() : `cl=${sec.out[0].toFixed(3)} cd=${sec.out[1].toFixed(4)}`);
const fly = core.fly([600, 13, isa[0], 40, 0.5, 0.04, 1.4, 2500, 0.35, 1.3, 0.55, 0.8]);
check("fly verdict sane", fly[0] >= 0 && fly[0] <= 5 && fly[2] > 5000,
  `verdict=${fly[0]} lift=${fly[1].toFixed(0)} weight=${fly[2].toFixed(0)}`);
// --- v1.1 sensitivity: direction must drive every solver/graph path ---
{
  const envWind=Pure.windVector(25,4,0), cen=[0,0,0];
  const src=(dx,dy,dz,c=[0,0,0])=>new Float64Array([...c,dx,dy,dz,20,0.5]);
  const cases={
    toward:core.effectiveWind(envWind,src(1,0,0),cen),
    away:core.effectiveWind(envWind,src(-1,0,0),cen),
    cross:core.effectiveWind(envWind,src(0,0,1),cen),
    down:core.effectiveWind(envWind,src(0,-1,0),cen),
    far:core.effectiveWind(envWind,src(1,0,0,[0,3,0]),cen),
  };
  const speeds=Object.fromEntries(Object.entries(cases).map(([k,v])=>[k,core.windAngles(v.wind)]));
  check("effective wind: toward faster than away", speeds.toward[0]>40&&speeds.away[0]<10,
    `toward=${speeds.toward[0].toFixed(1)} away=${speeds.away[0].toFixed(1)}`);
  check("effective wind: crosswind beta, down negative alpha, far weight~0",
    speeds.cross[2]>30&&speeds.down[1]<-20&&cases.far.weights[0]<0.01,
    `beta=${speeds.cross[2].toFixed(1)} alphaDown=${speeds.down[1].toFixed(1)} farW=${cases.far.weights[0]}`);
  const vlmToward=core.vlmWind(2,0.35,0.22,5,3,cases.toward.wind,isa[0],0.008,24,6);
  const vlmAway=core.vlmWind(2,0.35,0.22,5,3,cases.away.wind,isa[0],0.008,24,6);
  const vlmDown=core.vlmWind(2,0.35,0.22,5,3,cases.down.wind,isa[0],0.008,24,6);
  check("VLM wind: lift changes toward/away and flips down",
    vlmToward.rc===0&&vlmAway.rc===0&&vlmDown.rc===0&&
    Math.abs(vlmToward.out[3]-vlmAway.out[3])>50&&vlmDown.out[3]<0,
    `lift toward=${vlmToward.out[3].toFixed(1)} away=${vlmAway.out[3].toFixed(1)} down=${vlmDown.out[3].toFixed(1)}`);
  const rev=core.vlmWind(2,0.35,0.22,5,3,[-20*Math.cos(4*Math.PI/180),-20*Math.sin(4*Math.PI/180),0],isa[0],0.008,24,6); // exact reverse of headwind @4deg; pure [-20,0,0] has ~0 incidence
  const crossOnly=core.vlmWind(2,0.35,0.22,5,3,[0,0,20],isa[0],0.008,24,6);
  check("VLM wind: reversed lift negative, pure crosswind refused",
    rev.rc===0&&rev.out[3]<0&&crossOnly.rc!==0,
    `revLift=${rev.out[3].toFixed(1)} crossRc=${crossOnly.rc}`);
  const wing=[2,0.35,0.22,5,3,0.008], xs=[-5,5,15];
  const swT=core.sweep(wing,"2412",isa[0],isa[3],cases.toward.wind,0,xs);
  const swA=core.sweep(wing,"2412",isa[0],isa[3],cases.away.wind,0,xs);
  const swD=core.sweep(wing,"2412",isa[0],isa[3],cases.down.wind,0,xs);
  check("core sweep graph series differ by source direction",
    swT.rc===0&&swA.rc===0&&swD.rc===0&&
    Math.abs(swT.rows[1][1]-swA.rows[1][1])>0.5&&swD.rows[1][1]<0,
    `Cl@+5 toward=${swT.rows[1][1].toFixed(3)} away=${swA.rows[1][1].toFixed(3)} down=${swD.rows[1][1].toFixed(3)}`);
  const q1=core.basic(isa[0],20,isa[3],isa[4],1,1,0,0)[0];
  const q2=core.basic(isa[0],40,isa[3],isa[4],1,1,0,0)[0];
  const qHalfRho=core.basic(isa[0]/2,20,isa[3],isa[4],1,1,0,0)[0];
  check("Level 1 scaling: q x4 at 2x speed, x0.5 at half density",
    near(q2/q1,4,1e-6)&&near(qHalfRho/q1,0.5,1e-6),`q=${q1.toFixed(1)}->${q2.toFixed(1)}`);
}
console.log(failures ? `\n${failures} FAILURE(S)` : "\nAll checks passed (page logic + real WASM core).");
process.exit(failures ? 1 : 0);
