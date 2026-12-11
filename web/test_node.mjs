// AeroLab web verification.
// 1. Extracts the inline <script> blocks from docs/index.html, syntax-checks
//    and evaluates the DOM-free parts (pure helpers + core wrapper) in Node.
// 2. Tests pure helpers and the core marshalling wrapper against a mock module.
// 3. If docs/aerocore.js exists (built by web/build_wasm.sh / CI), loads the
//    REAL WASM core and runs physics smoke checks through the same wrapper
//    the page uses. Exit code 2 = page logic OK but core not built here.
//    v1.4 particle-system tests are guarded: a core build without the
//    aero_particles_*/snapshot2 exports (the checked-in docs/*.wasm
//    predates them) skips them with a clear message; CI rebuilds the
//    WASM before running this suite, so there they run for real.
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
// --- v1.3 pure helpers: sampleBox / slice / vorticity ---
// (particle seeding moved into the core in v1.4; tested below)
{
  // Linear field u = x (node values), box [-1,1]^3, dims 9^3: trilinear
  // interpolation of a linear field is exact at any interior point.
  const dims = [9, 9, 9], box = [-1, -1, -1, 1, 1, 1];
  const f = new Float32Array(9 * 9 * 9 * 4);
  for (let z = 0; z < 9; z++) for (let y = 0; y < 9; y++) for (let x = 0; x < 9; x++) {
    const i = ((z * 9 + y) * 9 + x) * 4;
    f[i] = -1 + x / 4; f[i + 3] = 7;
  }
  const s = Pure.sampleBox(f, dims, box, [0.3, -0.2, 0.9]);
  check("sampleBox linear field exact", s && near(s[0], 0.3, 1e-6) && near(s[3], 7, 1e-5),
    s ? `u=${s[0]} p=${s[3]}` : "null");
  check("sampleBox outside -> null", Pure.sampleBox(f, dims, box, [2, 0, 0]) === null);
  // Uniform field u=3,v=4: slice speed = 5 everywhere, vorticity = 0.
  const fu = new Float32Array(9 * 9 * 9 * 4);
  for (let i = 0; i < 9 * 9 * 9; i++) { fu[i * 4] = 3; fu[i * 4 + 1] = 4; }
  const sl = Pure.sliceValues(fu, dims, box, "xz", 0.5, "speed");
  check("slice uniform speed = 5", sl && near(sl.min, 5, 1e-6) && near(sl.max, 5, 1e-6),
    sl ? `min=${sl.min} max=${sl.max}` : "null");
  const sv = Pure.sliceValues(fu, dims, box, "xy", 0.5, "vorticity");
  check("slice uniform vorticity = 0", sv && sv.max < 1e-9, sv ? `max=${sv.max}` : "null");
  // Solid-body rotation omega=2 about z: u=-2y, v=2x -> |curl u| = 4.
  const fr = new Float32Array(9 * 9 * 9 * 4);
  for (let z = 0; z < 9; z++) for (let y = 0; y < 9; y++) for (let x = 0; x < 9; x++) {
    const i = ((z * 9 + y) * 9 + x) * 4;
    fr[i] = -2 * (-1 + y / 4); fr[i + 1] = 2 * (-1 + x / 4);
  }
  const w = Pure.vorticityMag(fr, dims, box, [0.1, -0.1, 0]);
  check("vorticity of solid rotation = 2*omega", w !== null && near(w, 4, 1e-5), `w=${w}`);
}

// --- mock-module marshalling test for wrapCore ---
{
  const mem = new ArrayBuffer(1 << 20);
  let bump = 1024;
  const mockCalls = {};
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
      // v1.3 live API mocks: record/echo known values for marshalling checks
      aero_lbm_live_start: (h, nx, ny, nz) => (h === 7 && nx === 48 ? 3 : -1),
      aero_lbm_live_dims: (id, dp, bp) => {
        M.HEAPU32.set([16, 8, 8], dp / 4);
        M.HEAPF64.set([-4, -2, -2, 4, 2, 2], bp / 8);
        return id === 3 ? 0 : -1;
      },
      aero_lbm_live_snapshot: (id, fp, ip) => {
        for (let i = 0; i < 16 * 8 * 8; i++) M.HEAPF32[fp / 4 + i * 4] = 10;
        M.HEAPF64.set([120, 600, 1e-4, 5, 2, 0, 31, 0, 1.0, 9], ip / 8);
        return 0;
      },
      aero_lbm_live_pause: () => 0,
      aero_lbm_live_cancel: () => 0,
      aero_lbm_live_finish: (id, fp, mp, dp, cp) => {
        M.HEAPF64.set([5, 2, 0], fp / 8);
        M.HEAPF64.set([0.1, 0.2, 0.3], mp / 8);
        M.HEAPF64.set([600, 1e-5, 0.5, 0.1, 31, 0, 1000, 1.0], dp / 8);
        M.HEAPF64.set([0.25, -0.5], cp / 8);
        return 0;
      },
      aero_lbm_live_snapshot2: (id, fp, sp, ip) => {
        for (let i = 0; i < 16 * 8 * 8; i++) {
          M.HEAPF32[fp / 4 + i * 4] = 10;
          M.HEAPU8[sp + i] = i % 97 === 0 ? 1 : 0;
        }
        M.HEAPF64.set([120, 600, 1e-4, 5, 2, 0, 31, 0, 1.0, 9], ip / 8);
        return 0;
      },
      aero_particles_create: (n, trail, seed) => {
        mockCalls.create = [n, trail, seed]; return 5; },
      aero_particles_step: (id, fp, sp, dp, bp, wp, dt, maxAge) => {
        mockCalls.step = { id, dt, maxAge, solid0: M.HEAPU8[sp],
          dims: Array.from(M.HEAPU32.subarray(dp / 4, dp / 4 + 3)),
          box: Array.from(M.HEAPF64.subarray(bp / 8, bp / 8 + 6)),
          wind: Array.from(M.HEAPF64.subarray(wp / 8, wp / 8 + 3)) };
        return 0; },
      aero_particles_trails: (id, vp, max) => {
        mockCalls.trailsMax = max;
        M.HEAPF32.set([0, 0, 0, 10, 1, 0.1, 0, 0, 10, 1,
                        0.1, 0, 0, 10, 1, 0.2, 0, 0, 10, 1], vp / 4);
        return 4; },
      aero_particles_positions: (id, pp, max) => {
        M.HEAPF32.set([0.2, 0, 0, 1, 2, 3], pp / 4); return 2; },
      aero_particles_free: id => { mockCalls.freed = id; },
      aero_advect: (fp, dp, bp, pp, n, dt) => {
        // mock physics: uniform +x at 10 m/s (marshalling check only;
        // real-core analytic advect checks are below)
        for (let i = 0; i < n; i++) M.HEAPF32[pp / 4 + i * 3] += 10 * dt;
        return n;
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
  // v1.3 live marshalling
  const id = core.lbmLiveStart(7, { nx: 48, ny: 32, nz: 32, dom: [12, 8, 8],
    rho: 1.225, mu: 1.8e-5, refArea: 7, steps: 600,
    sources: new Float64Array([0, 0, 0, 1, 0, 0, 30, 0]) });
  check("mock: liveStart id", id === 3);
  const dims = core.lbmLiveDims(id);
  check("mock: liveDims dims+box", dims.rc === 0 &&
    dims.dims.join() === "16,8,8" && dims.box[0] === -4 && dims.box[5] === 2);
  const snap = core.lbmLiveSnapshot(id, 16 * 8 * 8 * 4);
  check("mock: liveSnapshot info+field", snap.rc === 0 && snap.info[0] === 120 &&
    snap.info[1] === 600 && snap.info[7] === 0 && snap.info[9] === 9 &&
    snap.field[0] === 10 && snap.field.length === 16 * 8 * 8 * 4);
  check("mock: livePause/cancel rc", core.lbmLivePause(id, true) === 0 &&
    core.lbmLiveCancel(id) === 0);
  const fin = core.lbmLiveFinish(id, 2);
  check("mock: liveFinish layouts", fin.rc === 0 && fin.force[0] === 5 &&
    fin.moment[2] === 0.3 && fin.diag[0] === 600 && fin.cp[1] === -0.5);
  const parts = new Float32Array([0, 0, 0, 1, 2, 3]);
  const moved = core.advect(new Float32Array(16 * 8 * 8 * 4), [16, 8, 8],
    [-4, -2, -2, 4, 2, 2], parts, 0.1);
  check("mock: advect marshalling (in-place update, moved count)",
    moved === 2 && near(parts[0], 1, 1e-6) && near(parts[3], 2, 1e-6));
  // v1.4 snapshot2 + particle system marshalling
  const snap2 = core.lbmLiveSnapshot2(id, 16 * 8 * 8 * 4, 16 * 8 * 8);
  check("mock: liveSnapshot2 field+solid+info", snap2.rc === 0 &&
    snap2.field[0] === 10 && snap2.solid.length === 16 * 8 * 8 &&
    snap2.solid[0] === 1 && snap2.solid[1] === 0 && snap2.info[9] === 9);
  const ps = core.makeParticles(2, 3, 0x123456789);
  check("mock: particles create (u64 seed crosses as BigInt)",
    ps.id === 5 && mockCalls.create[0] === 2 && mockCalls.create[1] === 3 &&
    mockCalls.create[2] === 0x123456789n, `create=${mockCalls.create}`);
  ps.setField(snap2.field, snap2.solid);
  ps.step([16, 8, 8], [-4, -2, -2, 4, 2, 2], [1, 0, 0], 0.016, 30);
  check("mock: particles step marshalling (dims/box/wind/dt/maxAge/solid)",
    mockCalls.step.id === 5 && near(mockCalls.step.dt, 0.016, 1e-12) &&
    mockCalls.step.maxAge === 30 && mockCalls.step.solid0 === 1 &&
    mockCalls.step.dims.join() === "16,8,8" &&
    mockCalls.step.box[0] === -4 && mockCalls.step.wind[0] === 1);
  const tr = ps.trails();
  check("mock: particles trails layout (x,y,z,speed,alpha; alpha=1)",
    tr.count === 4 && mockCalls.trailsMax === 8 &&
    near(tr.verts[5], 0.1, 1e-6) && tr.verts[3] === 10 &&
    tr.verts[4] === 1 && tr.verts[19] === 1);
  const pos = ps.positions();
  check("mock: particles positions", pos.count === 2 &&
    near(pos.pos[0], 0.2, 1e-6) && pos.pos[5] === 3);
  ps.dispose();
  check("mock: particles free on dispose", mockCalls.freed === 5);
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
// --- v1.4 core particle system (guarded: stale wasm skips loudly) ---
{
  const NEW_API = ["_aero_lbm_live_snapshot2", "_aero_particles_create",
    "_aero_particles_step", "_aero_particles_trails",
    "_aero_particles_positions", "_aero_particles_free"];
  const missing = NEW_API.filter(sym => typeof M[sym] !== "function");
  if (missing.length) {
    console.log(`\nSKIP v1.4 particle-system tests: this core build is ` +
      `missing ${missing.map(x => x.slice(1)).join(", ")}. The checked-in ` +
      `docs/*.wasm predates the v1.4 API; CI rebuilds the WASM ` +
      `(web/build_wasm.sh) before running this suite, where these ` +
      `tests run against the real core.`);
  } else {
    console.log("\nReal core particle system (v1.4):");
    const dims = [32, 16, 16], box = [-4, -2, -2, 4, 2, 2];
    const nCells = dims[0] * dims[1] * dims[2];
    const uniformField = u => {
      const f = new Float32Array(nCells * 4);
      for (let i = 0; i < nCells; i++) f[i * 4] = u;
      return f;
    };
    const noSolid = new Uint8Array(nCells);
    const cellOf = (x, y, z) => {
      const ix = Math.min(dims[0] - 1, Math.max(0,
        Math.floor((x - box[0]) / (box[3] - box[0]) * dims[0])));
      const iy = Math.min(dims[1] - 1, Math.max(0,
        Math.floor((y - box[1]) / (box[4] - box[1]) * dims[1])));
      const iz = Math.min(dims[2] - 1, Math.max(0,
        Math.floor((z - box[2]) / (box[5] - box[2]) * dims[2])));
      return (iz * dims[1] + iy) * dims[0] + ix;
    };
    const runParticles = (seed, n, trail, field, solid, steps, dt) => {
      const ps = core.makeParticles(n, trail, seed);
      ps.setField(field, solid);
      for (let s = 0; s < steps; s++)
        ps.step(dims, box, [1, 0, 0], dt, 0);
      return ps;
    };
    const median = a => { const b = [...a].sort((x, y) => x - y);
      return b.length ? b[Math.floor(b.length / 2)] : NaN; };
    // Uniform field u=10, dt=0.01: trails are straight lines along +x,
    // segment spacing = u*dt = 0.1 m, vertex speed = 10, alpha = 1.
    {
      const ps = runParticles(123456789, 60, 28, uniformField(10),
        noSolid, 80, 0.01);
      const { count, verts } = ps.trails();
      const v = new Float32Array(verts);
      const pos = ps.positions();
      let alphaOk = count > 0, straight = count > 0;
      const dxs = [], speeds = [];
      for (let i = 0; i + 1 < count; i += 2) {
        const a = i * 5, b = (i + 1) * 5;
        if (v[a + 4] !== 1 || v[b + 4] !== 1) alphaOk = false;
        if (Math.abs(v[b + 1] - v[a + 1]) > 1e-5 ||
            Math.abs(v[b + 2] - v[a + 2]) > 1e-5 ||
            !(v[b] > v[a])) straight = false;
        dxs.push(v[b] - v[a]); speeds.push(v[a + 3], v[b + 3]);
      }
      check("particles uniform: trail verts within cap, segments present",
        count > 0 && count <= 60 * 27 * 2, `verts=${count}`);
      check("particles uniform: alpha exactly 1.0 everywhere (no fade)",
        alphaOk);
      check("particles uniform: trails straight along +x", straight);
      check("particles uniform: segment spacing = u*dt (median)",
        near(median(dxs), 0.1, 0.025), `median dx=${median(dxs)}`);
      check("particles uniform: vertex speed = field speed (median)",
        near(median(speeds), 10, 2), `median speed=${median(speeds)}`);
      let inside = pos.count === 60;
      for (let i = 0; i < pos.count; i++) {
        const [x, y, z] = [pos.pos[i * 3], pos.pos[i * 3 + 1], pos.pos[i * 3 + 2]];
        if (x < box[0] || x > box[3] || y < box[1] || y > box[4] ||
            z < box[2] || z > box[5]) inside = false;
      }
      check("particles uniform: positions inside domain box", inside,
        `count=${pos.count}`);
      ps.dispose();
    }
    // Solid block: no position or trail vertex inside a solid cell,
    // even after many passes; flow still reaches downstream.
    {
      const solid = new Uint8Array(nCells);
      const field = uniformField(10);
      for (let z = 6; z < 10; z++) for (let y = 6; y < 10; y++)
        for (let x = 14; x < 18; x++) {
          const i = (z * dims[1] + y) * dims[0] + x;
          solid[i] = 1; field[i * 4] = 0;
        }
      const ps = runParticles(987654321, 80, 28, field, solid, 300, 0.01);
      const { count, verts } = ps.trails();
      const v = new Float32Array(verts);
      const pos = ps.positions();
      let inSolid = 0, alphaOk = count > 0, downstream = 0;
      for (let i = 0; i < count; i++) {
        const [x, y, z] = [v[i * 5], v[i * 5 + 1], v[i * 5 + 2]];
        if (solid[cellOf(x, y, z)]) inSolid++;
        if (v[i * 5 + 4] !== 1) alphaOk = false;
        if (x > 0.5) downstream++;
      }
      for (let i = 0; i < pos.count; i++)
        if (solid[cellOf(pos.pos[i * 3], pos.pos[i * 3 + 1],
            pos.pos[i * 3 + 2])]) inSolid++;
      check("particles solid block: zero positions/trail verts in solid",
        inSolid === 0 && count > 0, `inSolid=${inSolid} verts=${count}`);
      check("particles solid block: alpha exactly 1.0, flow downstream",
        alphaOk && downstream > 0, `downstreamVerts=${downstream}`);
      ps.dispose();
    }
    // Seeds: same seed identical, different seed differs.
    {
      const grab = seed => {
        const ps = runParticles(seed, 40, 16, uniformField(10),
          noSolid, 50, 0.01);
        const t = ps.trails();
        const out = { verts: new Float32Array(t.verts),
                      pos: ps.positions().pos };
        ps.dispose();
        return out;
      };
      const a = grab(424242), b = grab(424242), c = grab(424243);
      const same = (x, y) => x.length === y.length &&
        x.every((val, i) => val === y[i]);
      check("particles seeds: same seed identical trails+positions",
        same(a.verts, b.verts) && same(a.pos, b.pos),
        `verts=${a.verts.length / 5}`);
      let differs = a.pos.length !== c.pos.length;
      if (!differs) for (let i = 0; i < a.pos.length; i++)
        if (Math.abs(a.pos[i] - c.pos[i]) > 1e-6) { differs = true; break; }
      check("particles seeds: different seed differs", differs);
    }
    // dt=0 is a no-op: trails and positions byte-identical.
    {
      const ps = runParticles(777, 30, 20, uniformField(10),
        noSolid, 30, 0.01);
      const t0 = new Float32Array(ps.trails().verts);
      const p0 = ps.positions().pos;
      for (let s = 0; s < 5; s++) ps.step(dims, box, [1, 0, 0], 0, 0);
      const t1 = new Float32Array(ps.trails().verts);
      const p1 = ps.positions().pos;
      const same = (x, y) => x.length === y.length &&
        x.every((val, i) => val === y[i]);
      check("particles dt=0: trails+positions unchanged",
        t0.length > 0 && same(t0, t1) && same(p0, p1));
      ps.dispose();
    }
    // Passes: one particle in uniform flow respawns upstream at
    // random (x jumps back, y/z change), the trail breaks at each
    // respawn (no segment spans the domain), and the system keeps
    // going past 3 passes (despawn + fresh replacement).
    {
      const ps = core.makeParticles(1, 28, 20261211);
      ps.setField(uniformField(10), noSolid);
      let prev = null, jumps = 0, lateralChange = false, inside = true;
      for (let s = 0; s < 400; s++) {
        ps.step(dims, box, [1, 0, 0], 0.01, 0);
        const p = ps.positions().pos;
        if (p[0] < box[0] || p[0] > box[3]) inside = false;
        if (prev && prev[0] - p[0] > 1) {
          jumps++;
          if (Math.abs(p[1] - prev[1]) > 1e-4 ||
              Math.abs(p[2] - prev[2]) > 1e-4) lateralChange = true;
        }
        prev = [p[0], p[1], p[2]];
      }
      const { count, verts } = ps.trails();
      const v = new Float32Array(verts);
      let maxSeg = 0, alphaOk = count > 0;
      for (let i = 0; i + 1 < count; i += 2) {
        const a = i * 5, b = (i + 1) * 5;
        maxSeg = Math.max(maxSeg, Math.hypot(v[b] - v[a],
          v[b + 1] - v[a + 1], v[b + 2] - v[a + 2]));
        if (v[a + 4] !== 1 || v[b + 4] !== 1) alphaOk = false;
      }
      check("particles passes: repeated upstream respawns (>=3 jumps " +
        "in ~5 crossing times, system does not die after 3 passes)",
        jumps >= 3 && inside, `jumps=${jumps}`);
      check("particles passes: respawn is random (lateral position " +
        "changes), trail breaks (no cross-domain segment), alpha=1",
        lateralChange && maxSeg <= 0.5 && alphaOk,
        `maxSeg=${maxSeg.toFixed(3)}`);
      ps.dispose();
    }
  }
}
// Loud failure on a stale core (same rule as the page): a wasm without
// the v1.3 live symbols must fail here, not silently skip the live gates.
for (const sym of ["_aero_lbm_live_start", "_aero_lbm_live_dims",
    "_aero_lbm_live_snapshot", "_aero_lbm_live_pause", "_aero_lbm_live_cancel",
    "_aero_lbm_live_finish", "_aero_advect"]) {
  check(`core exports ${sym.slice(1)}`, typeof M[sym] === "function",
    typeof M[sym] === "function" ? "" :
      "STALE CORE — rebuild with web/build_wasm.sh (core must implement the v1.3 live API)");
}
if (failures) {
  console.log(`\n${failures} FAILURE(S) — stale core, real-core checks aborted.`);
  process.exit(1);
}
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
// --- v1.3 aero_advect analytic gates (independent expected values) ---
{
  const dims = [16, 8, 8], box = [-4, -2, -2, 4, 2, 2], n = 16 * 8 * 8;
  // Uniform field u=10: exact displacement dx = u*dt (RK2 + trilinear are
  // both exact for a constant field).
  const fu = new Float32Array(n * 4);
  for (let i = 0; i < n; i++) fu[i * 4] = 10;
  const p1 = new Float32Array([0, 0.5, -0.5, -3, 0, 0]);
  const moved1 = core.advect(fu, dims, box, p1, 0.1);
  check("advect uniform field: exact displacement",
    moved1 === 2 && near(p1[0], 1, 1e-5) && near(p1[1], 0.5, 1e-6) &&
    near(p1[3], -2, 1e-5), `p=[${p1}] moved=${moved1}`);
  // Zero field: no motion, moved = 0.
  const p2 = new Float32Array([0, 0, 0, 1, 1, 1]);
  const moved2 = core.advect(new Float32Array(n * 4), dims, box, p2, 0.1);
  check("advect zero field: no motion",
    moved2 === 0 && p2[0] === 0 && p2[3] === 1, `moved=${moved2}`);
  // Outside the box: stays put; inside neighbour still moves.
  const p3 = new Float32Array([100, 0, 0, 0, 0, 0]);
  const moved3 = core.advect(fu, dims, box, p3, 0.1);
  check("advect outside box: stays put",
    moved3 === 1 && p3[0] === 100 && near(p3[3], 1, 1e-5), `moved=${moved3}`);
  // Solid-body rotation omega=1 about z (u=-y, v=x at CELL CENTRES — the
  // snapshot field convention aero_advect interpolates; trilinear
  // interpolation of this linear field is then exact). 100 steps of
  // dt=0.01 from (1,0,0) must land on the analytic orbit at angle 1 rad.
  // RK2 truncation at omega*dt=0.01 is ~1e-4 rad; tolerance 2e-3.
  const fr = new Float32Array(n * 4);
  for (let z = 0; z < 8; z++) for (let y = 0; y < 8; y++) for (let x = 0; x < 16; x++) {
    const i = ((z * 8 + y) * 16 + x) * 4;
    const px = -4 + (x + 0.5) * (8 / 16), py = -2 + (y + 0.5) * (4 / 8);
    fr[i] = -py; fr[i + 1] = px;
  }
  const p4 = new Float32Array([1, 0, 0]);
  const buf = core.makeAdvectBuffer(fr.length, 1);
  buf.setField(fr);
  for (let s = 0; s < 100; s++) buf.advect(dims, box, p4, 0.01);
  buf.dispose();
  const ang = Math.atan2(p4[1], p4[0]), rad = Math.hypot(p4[0], p4[1]);
  check("advect rotation: analytic orbit angle/radius",
    near(ang, 1, 2e-3) && near(rad, 1, 2e-3) && near(p4[2], 0, 1e-6),
    `angle=${ang.toFixed(5)} radius=${rad.toFixed(5)} p=[${p4}]`);
}
// --- v1.3 live session gates (pthread build: solver on core thread) ---
{
  const mtJs = path.join(root, "docs/aerocore-mt.js");
  check("pthread build docs/aerocore-mt.js exists", existsSync(mtJs),
    existsSync(mtJs) ? "" :
      "build_wasm.sh must produce it — the live session thread cannot run in the single-threaded build");
  if (existsSync(mtJs)) {
    const sleep = ms => new Promise(r => setTimeout(r, ms));
    const createMt = require(mtJs);
    const coreMt = wrapCore(await createMt());
    const h = coreMt.meshSample("sphere", 3);
    check("live: sphere loads (MT core)", h >= 0, h < 0 ? coreMt.lastError() : "");
    const tc = h >= 0 ? coreMt.meshData(h).tc : 0;
    const id = h >= 0 ? coreMt.lbmLiveStart(h, { nx: 48, ny: 32, nz: 32,
      dom: [12, 8, 8], rho: isa[0], mu: isa[3],
      refArea: Math.PI * 1.5 * 1.5, steps: 600,
      sources: new Float64Array([0, 0, 0, 1, 0, 0, 30, 0]) }) : -1;
    check("live: session starts", id >= 0, id < 0 ? coreMt.lastError() : `id=${id}`);
    if (id >= 0) {
      const d = coreMt.lbmLiveDims(id);
      const nFloats = d.dims[0] * d.dims[1] * d.dims[2] * 4;
      check("live: dims/box sane", d.rc === 0 && d.dims.every(x => x > 0 && x <= 64) &&
        d.box[3] > d.box[0] && d.box[4] > d.box[1] && d.box[5] > d.box[2],
        `dims=${d.dims} box=${d.box.map(x => +x.toFixed(2))}`);
      const pollUntil = async (pred, deadlineMs) => {
        const t0 = Date.now(); let snap = null;
        while (Date.now() - t0 < deadlineMs) {
          snap = coreMt.lbmLiveSnapshot(id, nFloats);
          if (snap.rc === 0 && pred(snap)) return snap;
          await sleep(50);
        }
        return snap;
      };
      const a = await pollUntil(s => s.info[0] >= 50, 30000);
      check("live: snapshot step advances (core thread running)",
        !!a && a.info[0] >= 50,
        a ? `step=${a.info[0]} state=${a.info[7]} seq=${a.info[9]}` : "no snapshot");
      if (a && a.info[0] >= 50) {
        const b = await pollUntil(s => s.info[0] >= a.info[0] + 50, 30000);
        let maxDiff = 0;
        if (b) for (let i = 0; i < nFloats; i++)
          maxDiff = Math.max(maxDiff, Math.abs(b.field[i] - a.field[i]));
        check("live: snapshot field differs between steps (real solver state)",
          !!b && b.info[0] > a.info[0] && maxDiff > 0 && b.info[9] > a.info[9],
          b ? `step ${a.info[0]}->${b.info[0]} maxDiff=${maxDiff.toExponential(2)}` : "no second snapshot");
        if (typeof coreMt.module._aero_lbm_live_snapshot2 === "function") {
          const nCells = d.dims[0] * d.dims[1] * d.dims[2];
          const s2 = coreMt.lbmLiveSnapshot2(id, nFloats, nCells);
          let solidCells = 0;
          for (const byte of s2.solid) if (byte) solidCells++;
          check("live: snapshot2 solid mask (sphere has solid cells)",
            s2.rc === 0 && s2.solid.length === nCells && solidCells > 0 &&
            s2.field.every(Number.isFinite),
            `rc=${s2.rc} solid=${solidCells}/${nCells} step=${s2.info[0]}`);
        } else {
          console.log("SKIP live snapshot2 check: MT core build predates " +
            "aero_lbm_live_snapshot2 (CI rebuilds before testing).");
        }
        check("live: snapshot force finite",
          !!b && [b.info[3], b.info[4], b.info[5], b.info[6]].every(Number.isFinite),
          b ? `force=[${b.info.slice(3, 6).map(x => x.toFixed(1))}] maxV=${b.info[6].toFixed(1)}` : "");
        // Pause gate: two snapshots while paused byte-identical, step frozen.
        coreMt.lbmLivePause(id, true);
        await sleep(400);
        const p1 = coreMt.lbmLiveSnapshot(id, nFloats);
        await sleep(400);
        const p2 = coreMt.lbmLiveSnapshot(id, nFloats);
        let identical = p1.field.length === p2.field.length;
        if (identical) for (let i = 0; i < nFloats; i++)
          if (p1.field[i] !== p2.field[i]) { identical = false; break; }
        check("live: pause freezes step + field byte-identical",
          p1.info[0] === p2.info[0] && identical && Math.round(p2.info[7]) === 1,
          `step=${p1.info[0]}->${p2.info[0]} state=${p2.info[7]} identical=${identical}`);
        coreMt.lbmLivePause(id, false);
        const done = await pollUntil(s => Math.round(s.info[7]) === 2, 120000);
        check("live: resume runs to done", !!done && Math.round(done.info[7]) === 2,
          done ? `step=${done.info[0]}/${done.info[1]} state=${done.info[7]}` : "timeout");
        const fin = coreMt.lbmLiveFinish(id, tc);
        check("live: finish rc=0, drag +x, diag/cp finite",
          fin.rc === 0 && fin.force[0] > 0 &&
          [...fin.force, ...fin.moment, ...fin.diag].every(Number.isFinite) &&
          fin.cp.every(Number.isFinite) && fin.diag[6] > 0,
          `rc=${fin.rc} force=${fin.force.map(x => x.toFixed(1))} Cd=${fin.diag[2].toFixed(3)} solid=${fin.diag[6]}`);
      } else {
        coreMt.lbmLiveCancel(id);
        // Do not finish(): joining a thread that never ran could hang the
        // suite; the failure above already names the threading problem.
      }
    }
    if (h >= 0) coreMt.meshFree(h);
  }
}
console.log(failures ? `\n${failures} FAILURE(S)` : "\nAll checks passed (page logic + real WASM core).");
process.exit(failures ? 1 : 0);
