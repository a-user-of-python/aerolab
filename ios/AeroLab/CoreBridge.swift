import Foundation

// Thin, careful wrappers over the shared C API in aerocore.h.
// All SI units. Frame: +X aft (nose toward -X), +Y up, +Z starboard/span.
// Wind = velocity of air relative to object (object frame); at AoA a and
// zero yaw it is V*(cos a, sin a, 0). Forces are by the air on the object;
// moments about the mesh centroid (x roll, y yaw, z pitch).

enum Core {
    static var version: String {
        guard let c = aero_version() else { return "unknown" }
        return String(cString: c)
    }
    static var lastError: String {
        guard let c = aero_last_error() else { return "" }
        return String(cString: c)
    }

    // out: rho, T, p, mu, a (speed of sound), nu
    static func isa(altitudeM: Double) -> [Double] {
        var out = [Double](repeating: 0, count: 6)
        aero_isa(altitudeM, &out)
        return out
    }

    // out: q, Re, Mach, drag, lift
    static func basic(rho: Double, speed: Double, mu: Double, sound: Double,
                      refArea: Double, refLength: Double,
                      cd: Double, cl: Double) -> [Double] {
        var out = [Double](repeating: 0, count: 5)
        aero_basic(rho, speed, mu, sound, refArea, refLength, cd, cl, &out)
        return out
    }

    static func meshLoad(format: String, data: Data) -> Int32 {
        if data.isEmpty { return -1 }
        return data.withUnsafeBytes { raw -> Int32 in
            guard let base = raw.baseAddress else { return -1 }
            return aero_mesh_load(format, base.assumingMemoryBound(to: UInt8.self), data.count)
        }
    }

    static func meshSample(kind: String, scale: Double) -> Int32 {
        aero_mesh_sample(kind, scale)
    }

    static func meshFree(_ h: Int32) {
        if h >= 0 { aero_mesh_free(h) }
    }

    static func meshGeometry(_ h: Int32) -> (positions: [Float], indices: [UInt32]) {
        let vc = Int(aero_mesh_vertex_count(h))
        let tc = Int(aero_mesh_triangle_count(h))
        guard vc > 0, tc > 0 else { return ([], []) }
        var positions = [Float](repeating: 0, count: vc * 3)
        var indices = [UInt32](repeating: 0, count: tc * 3)
        positions.withUnsafeMutableBufferPointer { p in
            indices.withUnsafeMutableBufferPointer { i in
                aero_mesh_copy(h, p.baseAddress, i.baseAddress)
            }
        }
        return (positions, indices)
    }

    static func meshStats(_ h: Int32) -> MeshStats {
        var s = [Double](repeating: 0, count: 16)
        aero_mesh_stats(h, &s)
        var st = MeshStats()
        st.minB = Vec3(x: s[0], y: s[1], z: s[2])
        st.maxB = Vec3(x: s[3], y: s[4], z: s[5])
        st.surfaceArea = s[6]
        st.volume = s[7]
        st.centroid = Vec3(x: s[8], y: s[9], z: s[10])
        st.components = Int(s[11].rounded())
        st.degenerateTris = Int(s[12].rounded())
        st.nonmanifoldEdges = Int(s[13].rounded())
        st.boundaryEdges = Int(s[14].rounded())
        st.watertight = s[15] != 0
        st.vertexCount = Int(aero_mesh_vertex_count(h))
        st.triangleCount = Int(aero_mesh_triangle_count(h))
        return st
    }

    struct PanelOutput {
        var ok: Bool
        var cp: [Double]
        var force: Vec3
        var moment: Vec3
        var panelsUsed: Double
        var cl: Double
        var cdPressure: Double
        var residual: Double
    }

    static func panel(handle: Int32, wind: Vec3, rho: Double, refArea: Double,
                      triangleCount: Int) -> PanelOutput {
        var cp = [Double](repeating: 0, count: max(triangleCount, 0))
        var force = [Double](repeating: 0, count: 3)
        var moment = [Double](repeating: 0, count: 3)
        var diag = [Double](repeating: 0, count: 4)
        let rc: Int32
        if triangleCount > 0 {
            rc = aero_panel(handle, wind.x, wind.y, wind.z, rho, refArea,
                            &cp, &force, &moment, &diag)
        } else {
            rc = aero_panel(handle, wind.x, wind.y, wind.z, rho, refArea,
                            nil, &force, &moment, &diag)
        }
        return PanelOutput(ok: rc == 0, cp: cp,
                           force: Vec3(x: force[0], y: force[1], z: force[2]),
                           moment: Vec3(x: moment[0], y: moment[1], z: moment[2]),
                           panelsUsed: diag[0], cl: diag[1],
                           cdPressure: diag[2], residual: diag[3])
    }

    // out: Cl, Cdi, Cd_total_est, lift, drag, e, root bending proxy,
    //      downwash deg, Cl_alpha/rad, AR
    static func vlm(wing: WingParams, alphaDeg: Double, speed: Double,
                    rho: Double) -> (ok: Bool, out: [Double], spanwiseCl: [Double]) {
        let nSpan = 24
        var spanwise = [Double](repeating: 0, count: nSpan)
        var out = [Double](repeating: 0, count: 10)
        let rc = aero_vlm(wing.span, wing.rootChord, wing.tipChord,
                          wing.sweepDeg, wing.dihedralDeg, alphaDeg, speed, rho,
                          wing.cdProfile, Int32(nSpan), 6, &spanwise, &out)
        return (rc == 0, out, spanwise)
    }

    // Effective wind at model centre: env wind + all sources (core superposition).
    static func effectiveWind(envWind: Vec3, sources: [AirSource],
                              centroid: Vec3) -> (wind: Vec3, weights: [Double]) {
        var records: [Double] = []
        for s in sources {
            let d = s.direction
            records += [s.center.x, s.center.y, s.center.z, d.x, d.y, d.z, s.speed, s.radius]
        }
        var out = [Double](repeating: 0, count: 3)
        var weights = [Double](repeating: 0, count: sources.count)
        let env = [envWind.x, envWind.y, envWind.z]
        let cen = [centroid.x, centroid.y, centroid.z]
        records.withUnsafeBufferPointer { rec in
            weights.withUnsafeMutableBufferPointer { w in
                aero_effective_wind(env, sources.isEmpty ? nil : rec.baseAddress,
                                    Int32(sources.count), cen, &out,
                                    sources.isEmpty ? nil : w.baseAddress)
            }
        }
        return (Vec3(x: out[0], y: out[1], z: out[2]), weights)
    }

    // out: speed, alpha_eff deg, beta deg, in-plane speed, flags, speed^2
    static func windAngles(_ wind: Vec3) -> [Double] {
        var out = [Double](repeating: 0, count: 6)
        aero_wind_angles([wind.x, wind.y, wind.z], &out)
        return out
    }

    static func vlmWind(wing: WingParams, wind: Vec3,
                        rho: Double) -> (ok: Bool, out: [Double], force: Vec3, spanwiseCl: [Double]) {
        let nSpan = 24
        var spanwise = [Double](repeating: 0, count: nSpan)
        var out = [Double](repeating: 0, count: 10)
        var force = [Double](repeating: 0, count: 3)
        let rc = aero_vlm_wind(wing.span, wing.rootChord, wing.tipChord,
                               wing.sweepDeg, wing.dihedralDeg,
                               wind.x, wind.y, wind.z, rho,
                               wing.cdProfile, Int32(nSpan), 6, &spanwise, &out, &force)
        return (rc == 0, out, Vec3(x: force[0], y: force[1], z: force[2]), spanwise)
    }

    // Core sweep series (exact graph data). mode 0 = AoA offsets, 1 = speeds.
    static func sweep(wing: WingParams, rho: Double, mu: Double, baseWind: Vec3,
                      mode: Int32, xs: [Double]) -> [[Double]] {
        let wingArr = [wing.span, wing.rootChord, wing.tipChord,
                       wing.sweepDeg, wing.dihedralDeg, wing.cdProfile]
        var out = [Double](repeating: 0, count: xs.count * 7)
        let rc = aero_sweep(wingArr, wing.naca, rho, mu,
                            [baseWind.x, baseWind.y, baseWind.z], mode, xs, Int32(xs.count), &out)
        guard rc == 0 else { return [] }
        return (0..<xs.count).map { Array(out[$0 * 7..<($0 + 1) * 7]) }
    }

    // out: Cl, Cdi, e, Cl_alpha, alpha_i deg, AR
    static func liftingLine(wing: WingParams, alphaDeg: Double,
                            sectionClAlpha: Double) -> (ok: Bool, out: [Double]) {
        var out = [Double](repeating: 0, count: 6)
        let rc = aero_lifting_line(wing.span, wing.rootChord, wing.tipChord,
                                   alphaDeg, sectionClAlpha, &out)
        return (rc == 0, out)
    }

    // out: cl, cd_est, cm_c4, alpha_zero_lift, cl_alpha/rad, transition x/c,
    //      theta_te/c, H_te, separation x/c (-1 none), stall alpha est
    static func section(naca4: String, alphaDeg: Double,
                        reynolds: Double) -> (ok: Bool, out: [Double]) {
        var out = [Double](repeating: 0, count: 10)
        let rc = aero_section(naca4, alphaDeg, reynolds, &out)
        return (rc == 0, out)
    }

    // out: Cf, parasite Cd, pressure Cd est, induced Cd, total Cd, friction drag
    static func dragBuildup(reynolds: Double, wettedArea: Double, refArea: Double,
                            formFactor: Double, cl: Double, aspectRatio: Double,
                            efficiency: Double, q: Double) -> (ok: Bool, out: [Double]) {
        var out = [Double](repeating: 0, count: 6)
        let rc = aero_drag_buildup(reynolds, wettedArea, refArea, formFactor,
                                   cl, aspectRatio, efficiency, q, &out)
        return (rc == 0, out)
    }

    static func fly(inputs: FlyInputs, rho: Double, speed: Double,
                    cl: Double, cd: Double) -> FlyResult {
        let inp: [Double] = [inputs.massKg, inputs.wingArea, rho, speed, cl, cd,
                             inputs.clMax, inputs.thrustN, inputs.cgXFromLE,
                             inputs.mac, inputs.neutralPointXFromLE,
                             inputs.propEfficiency]
        var out = [Double](repeating: 0, count: 12)
        aero_fly(inp, &out)
        var r = FlyResult()
        r.verdictCode = Int(out[0].rounded())
        r.lift = out[1]; r.weight = out[2]; r.liftOverWeight = out[3]
        r.minLevelSpeed = out[4]; r.stallSpeed = out[5]; r.drag = out[6]
        r.thrustRequired = out[7]; r.powerRequired = out[8]
        r.glideRatio = out[9]; r.glideAngleDeg = out[10]; r.sinkRate = out[11]
        r.clUsed = cl; r.cdUsed = cd
        return r
    }
}

// MARK: - LBM progress / cancellation (C callback cannot capture context)

final class LBMProgressBox {
    static let shared = LBMProgressBox()
    private let lock = NSLock()
    private var _fraction: Double = 0
    private var _residual: Double = 0
    private var _cancelled: Bool = false

    func reset() {
        lock.lock(); _fraction = 0; _residual = 0; _cancelled = false; lock.unlock()
    }
    func requestCancel() {
        lock.lock(); _cancelled = true; lock.unlock()
    }
    var cancelled: Bool { lock.lock(); defer { lock.unlock() }; return _cancelled }
    var fraction: Double { lock.lock(); defer { lock.unlock() }; return _fraction }
    var residual: Double { lock.lock(); defer { lock.unlock() }; return _residual }
    func update(fraction: Double, residual: Double) {
        lock.lock(); _fraction = fraction; _residual = residual; lock.unlock()
    }
}

// Top-level function: converts to the C function pointer aero_progress_cb.
// Returning nonzero cancels the run.
func aeroLBMProgressCallback(_ fraction: Double, _ residual: Double,
                             _ user: UnsafeMutableRawPointer?) -> Int32 {
    LBMProgressBox.shared.update(fraction: fraction, residual: residual)
    return LBMProgressBox.shared.cancelled ? 1 : 0
}

struct LBMOutput {
    var ok: Bool
    var cancelled: Bool
    var force: Vec3
    var moment: Vec3
    var diag: [Double]        // steps, residual, Cd, Cl, maxVel, diverged, solidCells, meanDensity
    var field: [Float]        // nx*ny*nz*4 (u,v,w,p), may be empty
    var cp: [Double]
}

extension Core {
    // dynamicViscosityMu is DYNAMIC viscosity mu in Pa·s: that is what
    // aero_lbm's viscosity argument is (the core derives nu = mu/rho).
    // Do not pass kinematic viscosity nu here.
    static func lbm(handle: Int32, preset: LBMGridPreset,
                    domain: Vec3, rho: Double, dynamicViscosityMu: Double,
                    refArea: Double, steps: Int,
                    records: [Double],
                    triangleCount: Int, wantField: Bool) -> LBMOutput {
        let (nx, ny, nz) = preset.dims
        // Source records (cx,cy,cz, dirx,diry,dirz, speed, radius) are built
        // by AppState in the body frame, placement rotation included.
        let nSources = Int32(records.count / 8)

        var force = [Double](repeating: 0, count: 3)
        var moment = [Double](repeating: 0, count: 3)
        var diag = [Double](repeating: 0, count: 8)
        var cp = [Double](repeating: 0, count: max(triangleCount, 0))
        var field: [Float] = wantField
            ? [Float](repeating: 0, count: nx * ny * nz * 4) : []

        let rc: Int32 = records.withUnsafeBufferPointer { rec in
            cp.withUnsafeMutableBufferPointer { cpBuf in
                field.withUnsafeMutableBufferPointer { fieldBuf in
                    aero_lbm(handle, Int32(nx), Int32(ny), Int32(nz),
                             domain.x, domain.y, domain.z,
                             rho, dynamicViscosityMu, refArea, Int32(steps),
                             rec.baseAddress, nSources,
                             &force, &moment, &diag,
                             wantField ? fieldBuf.baseAddress : nil,
                             triangleCount > 0 ? cpBuf.baseAddress : nil,
                             aeroLBMProgressCallback, nil)
                }
            }
        }
        return LBMOutput(ok: rc == 0,
                         cancelled: LBMProgressBox.shared.cancelled,
                         force: Vec3(x: force[0], y: force[1], z: force[2]),
                         moment: Vec3(x: moment[0], y: moment[1], z: moment[2]),
                         diag: diag, field: field, cp: cp)
    }
}

// MARK: - Live LBM session (v1.3: watch the CFD actually run)
//
// Pinned core API (aerocore.h): the solver runs on a core-owned thread and
// publishes downsampled snapshots (each dim <= 64, u/v/w/p floats, layout
// ((z*ny)+y)*nx+x, object frame, m/s + Pa gauge). The UI pulls snapshots
// at ~15 Hz and advects particles through the latest one with aero_advect.
// Every visual element derives from these snapshot fields; nothing is
// decorative animation.

/// info[10] from aero_lbm_live_snapshot, decoded.
struct LiveSnapshotInfo {
    var step: Int = 0
    var stepsTotal: Int = 0
    var residual: Double = 0
    var force: Vec3 = .zero        // N, current, body frame (unscaled)
    var maxVelocity: Double = 0    // m/s, in the snapshot field
    var state: Int = 0             // 0 running, 1 paused, 2 done, 3 cancelled, 4 diverged
    var meanDensity: Double = 0
    var seq: Int = 0               // snapshot sequence number
    var isTerminal: Bool { state >= 2 }
}

struct LiveFinishOutput {
    var ok: Bool                   // false when diverged or cancelled
    var force: Vec3
    var moment: Vec3
    var diag: [Double]             // same layout as aero_lbm diag[8]
    var cp: [Double]
}

extension Core {
    /// Start a live session. Same geometry/domain/source params as
    /// aero_lbm (dynamic viscosity mu in Pa·s). Returns session id >= 0
    /// or -1. The solver runs on a core-owned thread.
    static func lbmLiveStart(handle: Int32, preset: LBMGridPreset,
                             domain: Vec3, rho: Double,
                             dynamicViscosityMu: Double,
                             refArea: Double, steps: Int,
                             records: [Double]) -> Int32 {
        let (nx, ny, nz) = preset.dims
        let nSources = Int32(records.count / 8)
        return records.withUnsafeBufferPointer { rec in
            aero_lbm_live_start(handle, Int32(nx), Int32(ny), Int32(nz),
                                domain.x, domain.y, domain.z,
                                rho, dynamicViscosityMu, refArea,
                                Int32(steps), rec.baseAddress, nSources)
        }
    }

    /// Snapshot grid dims + domain box [minx,miny,minz,maxx,maxy,maxz]
    /// (object frame, metres, centred on the mesh centroid).
    static func lbmLiveDims(id: Int32) -> (dims: (Int, Int, Int), box: [Double])? {
        var dims = [Int32](repeating: 0, count: 3)
        var box = [Double](repeating: 0, count: 6)
        let rc = aero_lbm_live_dims(id, &dims, &box)
        guard rc == 0, dims[0] > 0, dims[1] > 0, dims[2] > 0 else { return nil }
        return ((Int(dims[0]), Int(dims[1]), Int(dims[2])), box)
    }

    /// Copy the latest published snapshot into `field` (resized to
    /// dims product * 4). Thread-safe in the core (double buffer); never
    /// blocks the solver beyond a pointer swap. Before the first publish
    /// the field is all zeros and step is 0. Returns nil on a bad id.
    static func lbmLiveSnapshot(id: Int32, dims: (Int, Int, Int),
                                field: inout [Float]) -> LiveSnapshotInfo? {
        let count = dims.0 * dims.1 * dims.2 * 4
        if field.count != count {
            field = [Float](repeating: 0, count: count)
        }
        var info = [Double](repeating: 0, count: 10)
        let rc = field.withUnsafeMutableBufferPointer { buf in
            aero_lbm_live_snapshot(id, buf.baseAddress, &info)
        }
        guard rc == 0 else { return nil }
        var s = LiveSnapshotInfo()
        s.step = Int(info[0].rounded())
        s.stepsTotal = Int(info[1].rounded())
        s.residual = info[2]
        s.force = Vec3(x: info[3], y: info[4], z: info[5])
        s.maxVelocity = info[6]
        s.state = Int(info[7].rounded())
        s.meanDensity = info[8]
        s.seq = Int(info[9].rounded())
        return s
    }

    static func lbmLivePause(id: Int32, pause: Bool) {
        _ = aero_lbm_live_pause(id, pause ? 1 : 0)
    }

    static func lbmLiveCancel(id: Int32) {
        _ = aero_lbm_live_cancel(id)
    }

    /// Join the solver thread, collect final force/moment/diag and the
    /// optional per-triangle Cp, and free the session. The id is invalid
    /// after this call. Nonzero core return = diverged or cancelled.
    static func lbmLiveFinish(id: Int32, triangleCount: Int) -> LiveFinishOutput {
        var force = [Double](repeating: 0, count: 3)
        var moment = [Double](repeating: 0, count: 3)
        var diag = [Double](repeating: 0, count: 8)
        var cp = [Double](repeating: 0, count: max(triangleCount, 0))
        let rc = cp.withUnsafeMutableBufferPointer { cpBuf in
            aero_lbm_live_finish(id, &force, &moment, &diag,
                                 triangleCount > 0 ? cpBuf.baseAddress : nil)
        }
        return LiveFinishOutput(
            ok: rc == 0,
            force: Vec3(x: force[0], y: force[1], z: force[2]),
            moment: Vec3(x: moment[0], y: moment[1], z: moment[2]),
            diag: diag, cp: cp)
    }

    /// Advect particles through a snapshot field: RK2 (midpoint) with
    /// trilinear interpolation in the core. `particles` is n*3 floats
    /// (xyz, object frame, metres), updated in place. `dt` is seconds,
    /// display-scaled by the caller; the field itself is real m/s, so
    /// direction and speed ratios between particles are the field's.
    /// Particles outside the box or in near-zero velocity stay put.
    /// Returns the count moved.
    @discardableResult
    static func advect(field: [Float], dims: (Int, Int, Int), box: [Double],
                       particles: inout [Float], dt: Double) -> Int {
        let n = particles.count / 3
        guard n > 0, dt > 0, box.count == 6,
              field.count >= dims.0 * dims.1 * dims.2 * 4 else { return 0 }
        let dimsArr: [Int32] = [Int32(dims.0), Int32(dims.1), Int32(dims.2)]
        let moved = field.withUnsafeBufferPointer { f in
            particles.withUnsafeMutableBufferPointer { p in
                aero_advect(f.baseAddress, dimsArr, box,
                            p.baseAddress, Int32(n), dt)
            }
        }
        return Int(moved)
    }
}
