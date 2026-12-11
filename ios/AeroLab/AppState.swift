import Foundation
import SwiftUI
import UIKit
import UniformTypeIdentifiers

enum PanelSection: String, CaseIterable, Identifiable {
    case model = "Model"
    case environment = "Environment"
    case sources = "Airflow Sources"
    case forces = "Forces"
    case solver = "Solver"
    case results = "Results"
    case graphs = "Graphs"
    case fly = "Will It Fly?"
    case learn = "Learn"
    case projects = "Projects"
    var id: String { rawValue }
    var symbol: String {
        switch self {
        case .model: return "cube"
        case .environment: return "wind"
        case .sources: return "fan"
        case .forces: return "arrow.down.to.line"
        case .solver: return "cpu"
        case .results: return "list.bullet.rectangle"
        case .graphs: return "chart.xyaxis.line"
        case .fly: return "paperplane"
        case .learn: return "book"
        case .projects: return "folder"
        }
    }
}

final class AppState: ObservableObject {
    // Inputs
    @Published var section: PanelSection = .model
    @Published var environment = EnvironmentSettings()
    @Published var wing = WingParams()
    @Published var solver = SolverSettings()
    @Published var flyInputs = FlyInputs()
    @Published var sources: [AirSource] = []
    @Published var pointForces: [PointForce] = []
    @Published var gravityOn: Bool = true
    @Published var massKg: Double = 3.0
    @Published var placement = Placement()
    @Published var colorMode: ColorMode = .cp
    @Published var wireframe: Bool = false
    @Published var showStreamlines: Bool = true
    @Published var camera = CameraState()

    // Mesh
    @Published var meshName: String = "Built-in wing"
    @Published var meshKind: String = "sample"
    @Published var sampleKind: String = "wing"
    @Published var sampleScale: Double = 1.0
    @Published var stats: MeshStats? = nil
    @Published var meshError: String? = nil
    private(set) var meshHandle: Int32 = -1
    private(set) var positions: [Float] = []
    private(set) var indices: [UInt32] = []
    private var meshFileName: String = ""
    private var meshFormat: String = ""
    private var meshData: Data? = nil

    // Solver state
    @Published var isRunning: Bool = false
    @Published var runStatus: String = ""
    @Published var progressFraction: Double = 0
    @Published var progressResidual: Double = 0
    @Published var results: AeroResults? = nil
    @Published var flyResult: FlyResult? = nil
    @Published var aoaSweep: [SweepPoint] = []
    @Published var speedSweep: [SweepPoint] = []
    @Published var sweepStatus: String = ""

    // Colour field: per-triangle scalars for the active mode.
    @Published var scalarMin: Double = 0
    @Published var scalarMax: Double = 0
    @Published var scalarLabel: String = "Run a solver to colour the model."
    private(set) var vertexColors: [Float] = []   // rgb per vertex
    private var triCp: [Double] = []
    private var triSpeed: [Double] = []
    private var triPressure: [Double] = []
    private var scalarSourceLabel: String = ""

    // LBM field for streamlines
    private(set) var field: [Float] = []
    private(set) var fieldDims: (Int, Int, Int) = (0, 0, 0)
    private(set) var fieldDomain: Vec3 = .zero
    private(set) var fieldCenter: Vec3 = .zero
    @Published var hasField: Bool = false

    // Renderer invalidation counters
    private(set) var geometryVersion: Int = 0
    private(set) var colorVersion: Int = 0
    private(set) var lineVersion: Int = 0

    // Projects
    @Published var projectName: String = "Untitled"
    @Published var savedProjects: [String] = []
    @Published var projectStatus: String = ""

    private var progressTimer: Timer? = nil

    init() {
        loadSample(kind: "wing", scale: 1.0)
        refreshProjectList()
    }

    // MARK: Derived environment values

    /// rho, T, p, mu, a, nu — from ISA or the custom values.
    var atmosphere: [Double] {
        if environment.useISA {
            return Core.isa(altitudeM: environment.altitudeM)
        }
        let rho = max(environment.rho, 1e-6)
        let mu = max(environment.mu, 1e-9)
        let a = (1.4 * 287.05 * max(environment.temperatureK, 1)).squareRoot()
        return [rho, environment.temperatureK, environment.pressurePa, mu, a, mu / rho]
    }
    var wind: Vec3 {
        windVector(speed: environment.speed, aoaDeg: environment.aoaDeg,
                   yawDeg: environment.yawDeg)
    }
    var dynamicPressure: Double { 0.5 * atmosphere[0] * environment.speed * environment.speed }

    var refArea: (value: Double, provenance: String) {
        if solver.refAreaOverride > 0 {
            return (solver.refAreaOverride, "user override")
        }
        if meshKind == "sample" && (sampleKind == "wing" || sampleKind == "aircraft" || sampleKind == "airfoil") {
            return (wing.area, "wing planform area (span x mean chord)")
        }
        if let s = stats {
            let xy = s.size.x * s.size.y, xz = s.size.x * s.size.z, yz = s.size.y * s.size.z
            return (max(xy, max(xz, yz)), "largest bounding-box projection (no planform known)")
        }
        return (wing.area, "wing planform area (span x mean chord)")
    }
    var refLength: (value: Double, provenance: String) {
        if solver.refLengthOverride > 0 {
            return (solver.refLengthOverride, "user override")
        }
        if meshKind == "sample" && (sampleKind == "wing" || sampleKind == "aircraft" || sampleKind == "airfoil") {
            return (wing.meanChord, "mean chord")
        }
        if let s = stats, s.size.x > 0 {
            return (s.size.x, "bounding-box length (X, aft)")
        }
        return (wing.meanChord, "mean chord")
    }

    // MARK: Mesh loading

    func loadSample(kind: String, scale: Double) {
        guard !isRunning else { return }
        let h = Core.meshSample(kind: kind, scale: scale)
        guard h >= 0 else {
            meshError = "Core could not build the \(kind) sample. \(Core.lastError)"
            return
        }
        adoptMesh(handle: h, name: "Built-in \(kind)")
        meshKind = "sample"; sampleKind = kind; sampleScale = scale
        meshData = nil; meshFileName = ""; meshFormat = ""
    }

    func importMesh(url: URL) {
        guard !isRunning else { return }
        let ext = url.pathExtension.lowercased()
        guard ["stl", "obj", "ply", "3mf"].contains(ext) else {
            meshError = "Unsupported format .\(ext). Supported: STL, OBJ, PLY, 3MF. STEP is not supported (see the note in the Model panel)."
            return
        }
        let scoped = url.startAccessingSecurityScopedResource()
        defer { if scoped { url.stopAccessingSecurityScopedResource() } }
        do {
            let data = try Data(contentsOf: url)
            loadMeshData(data, format: ext, name: url.lastPathComponent)
        } catch {
            meshError = "Could not read \(url.lastPathComponent): \(error.localizedDescription)"
        }
    }

    func loadMeshData(_ data: Data, format: String, name: String) {
        let h = Core.meshLoad(format: format, data: data)
        guard h >= 0 else {
            meshError = "Core could not parse \(name) as \(format.uppercased()). \(Core.lastError)"
            return
        }
        adoptMesh(handle: h, name: name)
        meshKind = "file"; meshFileName = name; meshFormat = format; meshData = data
    }

    private func adoptMesh(handle: Int32, name: String) {
        if meshHandle >= 0 { Core.meshFree(meshHandle) }
        meshHandle = handle
        meshName = name
        meshError = nil
        let geo = Core.meshGeometry(handle)
        positions = geo.positions
        indices = geo.indices
        stats = Core.meshStats(handle)
        results = nil
        triCp = []; triSpeed = []; triPressure = []
        field = []; hasField = false
        scalarLabel = "Run a solver to colour the model."
        rebuildVertexColors()
        geometryVersion += 1
        lineVersion += 1
        fitCamera()
    }

    func fitCamera() {
        guard let s = stats else { return }
        camera.target = s.centroid
        camera.distance = max(s.maxDimension * 2.2, 0.5)
    }

    func setStandardView(_ name: String) {
        switch name {
        // Eye positions in object axes (+X aft, +Y up, +Z starboard):
        // Front = ahead of the nose (-X), Side = to starboard (+Z,
        // nose pointing screen-left, +Y up), Top = overhead (+Y, nose
        // screen-up), Rear = behind the tail (+X).
        case "Front": camera.azimuthDeg = 180; camera.elevationDeg = 0
        case "Side": camera.azimuthDeg = 90; camera.elevationDeg = 0
        case "Top": camera.azimuthDeg = 0; camera.elevationDeg = 89
        case "Rear": camera.azimuthDeg = 0; camera.elevationDeg = 0
        default: camera.azimuthDeg = -35; camera.elevationDeg = 22
        }
    }

    // MARK: Colour field

    func setColorMode(_ mode: ColorMode) {
        colorMode = mode
        rebuildVertexColors()
    }

    private func rebuildVertexColors() {
        let vc = positions.count / 3
        let tc = indices.count / 3
        var colors = [Float](repeating: 0, count: vc * 3)
        let scalars: [Double]
        switch colorMode {
        case .cp: scalars = triCp
        case .velocity: scalars = triSpeed
        case .pressure: scalars = triPressure
        case .solid: scalars = []
        }
        if colorMode == .solid || scalars.count != tc || tc == 0 {
            for i in 0..<vc {
                colors[i * 3] = 0.55; colors[i * 3 + 1] = 0.65; colors[i * 3 + 2] = 0.78
            }
            if colorMode != .solid && tc > 0 {
                scalarLabel = "No \(colorMode.label) data yet — run Level 2 or Level 3."
            } else if colorMode == .solid {
                scalarLabel = "Solid shading."
            }
            scalarMin = 0; scalarMax = 0
        } else {
            var lo = scalars.min() ?? 0
            var hi = scalars.max() ?? 1
            if hi - lo < 1e-12 { hi = lo + 1 }
            // Robust range: clip the outer 1% so one bad panel cannot wash
            // out the whole map. The legend shows the clipped range.
            let sorted = scalars.sorted()
            let loIdx = min(sorted.count - 1, max(0, sorted.count / 100))
            let hiIdx = max(0, min(sorted.count - 1, sorted.count - 1 - sorted.count / 100))
            if sorted[hiIdx] > sorted[loIdx] {
                lo = sorted[loIdx]; hi = sorted[hiIdx]
            }
            scalarMin = lo; scalarMax = hi
            scalarLabel = scalarSourceLabel
            var sum = [Double](repeating: 0, count: vc)
            var cnt = [Double](repeating: 0, count: vc)
            for t in 0..<tc {
                for k in 0..<3 {
                    let vi = Int(indices[t * 3 + k])
                    if vi < vc { sum[vi] += scalars[t]; cnt[vi] += 1 }
                }
            }
            for i in 0..<vc {
                let v = cnt[i] > 0 ? sum[i] / cnt[i] : lo
                let c = colorMap((v - lo) / (hi - lo))
                colors[i * 3] = Float(c.0); colors[i * 3 + 1] = Float(c.1); colors[i * 3 + 2] = Float(c.2)
            }
        }
        vertexColors = colors
        colorVersion += 1
    }

    /// Fill velocity/pressure triangle scalars from Cp (Bernoulli, labelled
    /// as derived) unless real LBM field samples are supplied.
    private func deriveScalarsFromCp(q: Double, pInf: Double, vInf: Double) {
        triSpeed = triCp.map { vInf * max(0, 1 - $0).squareRoot() }
        triPressure = triCp.map { pInf + $0 * q }
    }

    // MARK: Solver dispatch

    func runSolver() {
        guard !isRunning else { return }
        switch solver.level {
        case 1: runLevel1()
        case 3: runLevel3()
        default: runLevel2()
        }
    }

    func cancelRun() {
        LBMProgressBox.shared.requestCancel()
        runStatus = "Cancelling…"
    }

    private func decompose(force: Vec3, moment: Vec3, q: Double,
                           refArea: Double, refLength: Double) -> AeroResults {
        var r = AeroResults()
        // Drag along the wind, lift perpendicular to it in the +Y (up)
        // sense, side along +Z (starboard) at zero yaw. See windAxes.
        let axes = windAxes(wind)
        let drag = force.dot(axes.drag)
        let lift = force.dot(axes.lift)
        r.force = force; r.moment = moment
        r.drag = drag; r.lift = lift
        r.sideForce = force.dot(axes.side)
        let qs = q * refArea
        r.cl = qs > 0 ? lift / qs : 0
        r.cd = qs > 0 ? drag / qs : 0
        // Pitch is about Z (span axis). Cm is reported nose-up positive
        // (the usual convention, matching the section cm,c/4): an upward
        // force aft of the centroid gives moment.z > 0 but pitches the
        // nose down, hence the minus sign.
        r.cm = qs > 0 && refLength > 0 ? -moment.z / (qs * refLength) : 0
        r.q = q
        let atm = atmosphere
        r.reynolds = atm[3] > 0 ? atm[0] * environment.speed * refLength / atm[3] : 0
        r.mach = atm[4] > 0 ? environment.speed / atm[4] : 0
        r.refArea = refArea; r.refLength = refLength
        r.windSpeed = environment.speed; r.aoaDeg = environment.aoaDeg
        return r
    }

    private func runLevel1() {
        let atm = atmosphere
        let ra = refArea, rl = refLength
        let out = Core.basic(rho: atm[0], speed: environment.speed, mu: atm[3],
                             sound: atm[4], refArea: ra.value, refLength: rl.value,
                             cd: solver.level1Cd, cl: solver.level1Cl)
        // Resolve lift/drag back into a force vector along wind axes:
        // drag along the wind, lift perpendicular in the +Y sense.
        let axes = windAxes(wind)
        let force = axes.drag * out[3] + axes.lift * out[4]
        var r = decompose(force: force, moment: .zero, q: out[0],
                          refArea: ra.value, refLength: rl.value)
        r.solverLabel = "Level 1 — fundamental equations"
        r.assumptions = "Lift = q·S·Cl and drag = q·S·Cd with the Cl/Cd you entered. No geometry is solved; this checks units and magnitudes only."
        r.coefficientProvenance = "Cl/Cd entered by user; reference area: \(ra.provenance); reference length: \(rl.provenance)."
        r.diagnostics = [
            "q = \(fmt(out[0], 2)) Pa",
            "Re (ref length) = \(fmt(out[1], 4))",
            "Mach = \(fmt(out[2], 3))",
            "Entered Cl = \(fmt(solver.level1Cl)), Cd = \(fmt(solver.level1Cd))",
        ]
        results = r
        runStatus = "Level 1 complete."
        section = .results
    }

    private func runLevel2() {
        guard meshHandle >= 0 else {
            runStatus = "Load a model first."
            return
        }
        isRunning = true
        runStatus = "Running panel method + VLM + section analysis…"
        let handle = meshHandle
        let w = wind
        let atm = atmosphere
        let ra = refArea, rl = refLength
        let wingCopy = wing
        let env = environment
        let tc = stats?.triangleCount ?? 0
        let wetted = stats?.surfaceArea ?? 0
        DispatchQueue.global(qos: .userInitiated).async { [weak self] in
            guard let self = self else { return }
            let panel = Core.panel(handle: handle, wind: w, rho: atm[0],
                                   refArea: ra.value, triangleCount: tc)
            let vlm = Core.vlm(wing: wingCopy, alphaDeg: env.aoaDeg,
                               speed: env.speed, rho: atm[0])
            let q = 0.5 * atm[0] * env.speed * env.speed
            let reChord = atm[3] > 0 ? atm[0] * env.speed * wingCopy.meanChord / atm[3] : 0
            let section = Core.section(naca4: wingCopy.naca, alphaDeg: env.aoaDeg,
                                       reynolds: reChord)
            let ll = Core.liftingLine(wing: wingCopy, alphaDeg: env.aoaDeg,
                                      sectionClAlpha: section.ok ? section.out[4] : 2 * Double.pi)
            let buildup = Core.dragBuildup(
                reynolds: reChord, wettedArea: wetted, refArea: ra.value,
                formFactor: 1.15, cl: vlm.ok ? vlm.out[0] : 0,
                aspectRatio: wingCopy.aspectRatio,
                efficiency: vlm.ok ? vlm.out[5] : 0.8, q: q)

            DispatchQueue.main.async {
                self.isRunning = false
                if !panel.ok {
                    self.runStatus = "Panel method failed. \(Core.lastError)"
                    return
                }
                var r = self.decompose(force: panel.force, moment: panel.moment,
                                       q: q, refArea: ra.value, refLength: rl.value)
                r.solverLabel = "Level 2 — 3D panel method (primary) + VLM + section"
                r.panelLiftLimitation = true
                r.assumptions = "Incompressible, inviscid potential flow on the surface mesh. IMPORTANT: the panel method has no wake and no Kutta condition, so it cannot produce wing lift — panel lift/Cl above are ~0 (possibly slightly negative) by construction, not a measurement of the wing. Use the VLM Cl/lift in Diagnostics for wing lift; use the panel solve for surface Cp/pressure, especially on non-lifting bodies. Panel drag is pressure drag only and under-predicts total drag; use the drag-buildup total Cd for performance estimates. No separation or stall modelling in the panel solve."
                r.coefficientProvenance = "Cl/Cd from panel force projected on wind axes (panel Cl ~0 by construction — no wake/Kutta; VLM Cl in Diagnostics is the wing-lift estimate); reference area: \(ra.provenance); reference length: \(rl.provenance)."
                var diag: [String] = [
                    "Panels used: \(fmt(panel.panelsUsed, 0)), solver residual \(fmt(panel.residual, 4))",
                    "Panel-method Cl = \(fmt(panel.cl)) (≈0 for a wing by construction: no wake/Kutta — do not use as wing lift), pressure Cd = \(fmt(panel.cdPressure))",
                ]
                if vlm.ok {
                    diag.append("VLM wing (use this for wing lift): Cl \(fmt(vlm.out[0])), lift \(fmt(vlm.out[3], 2)) N, Cdi \(fmt(vlm.out[1])), Cd total est \(fmt(vlm.out[2])), drag \(fmt(vlm.out[4], 2)) N, e \(fmt(vlm.out[5])), AR \(fmt(vlm.out[9], 2)), downwash \(fmt(vlm.out[7], 2))°, Cl-alpha \(fmt(vlm.out[8], 2))/rad")
                } else {
                    diag.append("VLM failed: \(Core.lastError)")
                }
                if ll.ok {
                    diag.append("Lifting-line: Cl \(fmt(ll.out[0])), Cdi \(fmt(ll.out[1])), e \(fmt(ll.out[2])), induced angle \(fmt(ll.out[4], 2))°")
                }
                if section.ok {
                    let sep = section.out[8] < 0 ? "none predicted" : "x/c = \(fmt(section.out[8], 2))"
                    diag.append("Section NACA \(wingCopy.naca): cl \(fmt(section.out[0])), cd est \(fmt(section.out[1], 4)), cm,c/4 \(fmt(section.out[2])), zero-lift angle \(fmt(section.out[3], 2))°, transition x/c \(fmt(section.out[5], 2)), separation \(sep), stall alpha est \(fmt(section.out[9], 1))°")
                    if env.aoaDeg > section.out[9] {
                        r.warning = "AoA \(fmt(env.aoaDeg, 1))° exceeds the section stall estimate \(fmt(section.out[9], 1))°. Potential-flow results past stall are not physical."
                    }
                } else {
                    diag.append("Section analysis failed (check the NACA code is 4 digits): \(Core.lastError)")
                }
                if buildup.ok {
                    diag.append("Drag buildup: Cf \(fmt(buildup.out[0], 5)), parasite Cd \(fmt(buildup.out[1], 4)), pressure Cd est \(fmt(buildup.out[2], 4)), induced Cd \(fmt(buildup.out[3], 4)), total Cd \(fmt(buildup.out[4], 4)), friction drag \(fmt(buildup.out[5], 2)) N")
                }
                r.diagnostics = diag
                self.results = r
                self.triCp = panel.cp
                self.deriveScalarsFromCp(q: q, pInf: atm[2], vInf: env.speed)
                self.scalarSourceLabel = "Per-triangle Cp from the panel method; velocity/pressure derived from Cp (Bernoulli)."
                self.rebuildVertexColors()
                self.lineVersion += 1
                self.runStatus = "Level 2 complete."
                self.section = .results
            }
        }
    }

    private func runLevel3() {
        guard meshHandle >= 0, let s = stats else {
            runStatus = "Load a model first."
            return
        }
        isRunning = true
        progressFraction = 0
        progressResidual = 0
        LBMProgressBox.shared.reset()
        let preset = solver.lbmPreset
        runStatus = "Running LBM CFD (\(preset.label) \(preset.dims.0)×\(preset.dims.1)×\(preset.dims.2), \(solver.lbmSteps) steps)…"
        progressTimer?.invalidate()
        progressTimer = Timer.scheduledTimer(withTimeInterval: 0.2, repeats: true) { [weak self] _ in
            guard let self = self else { return }
            self.progressFraction = LBMProgressBox.shared.fraction
            self.progressResidual = LBMProgressBox.shared.residual
        }
        let handle = meshHandle
        let atm = atmosphere
        let ra = refArea, rl = refLength
        let env = environment
        let w = wind
        let srcs = sources
        let steps = max(solver.lbmSteps, 1)
        let size = s.size
        // Domain box in object axes: x streamwise/aft (longest, for the
        // wake), y up, z span/starboard.
        let domain = Vec3(x: max(size.x * 3.0, 1.0),
                          y: max(size.y * 2.2, 1.0),
                          z: max(size.z * 2.2, 1.0))
        let centroid = s.centroid
        let tc = s.triangleCount
        // aero_lbm takes DYNAMIC viscosity mu (Pa·s), not nu.
        let mu = atm[3]
        DispatchQueue.global(qos: .userInitiated).async { [weak self] in
            guard let self = self else { return }
            let out = Core.lbm(handle: handle, preset: preset, domain: domain,
                               rho: atm[0], dynamicViscosityMu: mu,
                               refArea: ra.value, steps: steps,
                               sources: srcs, globalWind: w,
                               triangleCount: tc, wantField: true)
            DispatchQueue.main.async {
                self.progressTimer?.invalidate()
                self.progressTimer = nil
                self.isRunning = false
                if out.cancelled {
                    self.runStatus = "LBM run cancelled after \(fmt(out.diag[0], 0)) steps. Previous results kept."
                    return
                }
                if !out.ok {
                    self.runStatus = "LBM failed. \(Core.lastError)"
                    return
                }
                let q = 0.5 * atm[0] * env.speed * env.speed
                var r = self.decompose(force: out.force, moment: out.moment,
                                       q: q, refArea: ra.value, refLength: rl.value)
                r.solverLabel = "Level 3 — Lattice-Boltzmann D3Q19 CFD (\(preset.label) grid)"
                r.assumptions = "Weakly compressible Navier-Stokes via D3Q19 lattice-Boltzmann (BGK + Smagorinsky LES), immersed-boundary bounce-back on a Cartesian grid. Not RANS k-omega/SST. Domain \(fmt(domain.x, 2))×\(fmt(domain.y, 2))×\(fmt(domain.z, 2)) m (x aft × y up × z span) centred on the mesh centroid; \(steps) steps. Dynamic viscosity mu = \(fmt(mu, 6)) Pa·s passed to aero_lbm (the core derives nu = mu/rho internally)."
                r.coefficientProvenance = "Cl/Cd from LBM force projected on wind axes (core diag Cl \(fmt(out.diag[3])), Cd \(fmt(out.diag[2]))); reference area: \(ra.provenance); reference length: \(rl.provenance)."
                r.diagnostics = [
                    "Steps done: \(fmt(out.diag[0], 0)), residual \(fmt(out.diag[1], 4))",
                    "Core diag Cd = \(fmt(out.diag[2])), Cl = \(fmt(out.diag[3]))",
                    "Max velocity \(fmt(out.diag[4], 2)) m/s, solid cells \(fmt(out.diag[6], 0)), mean density \(fmt(out.diag[7], 4))",
                    "Grid \(preset.dims.0)×\(preset.dims.1)×\(preset.dims.2) = \(preset.cellCount) cells",
                ]
                if out.diag[5] != 0 {
                    r.warning = "The LBM run diverged (core flag set). Treat these numbers as unreliable: reduce speed, use a finer grid, or check the mesh is watertight."
                }
                self.results = r
                self.field = out.field
                self.fieldDims = preset.dims
                self.fieldDomain = domain
                self.fieldCenter = centroid
                self.hasField = !out.field.isEmpty
                if out.cp.count == tc && tc > 0 {
                    self.triCp = out.cp
                    self.sampleFieldScalars()
                    self.scalarSourceLabel = "Per-triangle Cp sampled from LBM near-surface pressure; velocity/pressure sampled from the LBM field at triangle centroids."
                } else {
                    self.scalarSourceLabel = "LBM field available for streamlines; no per-triangle Cp returned."
                }
                self.rebuildVertexColors()
                self.lineVersion += 1
                self.progressFraction = 1
                self.runStatus = "Level 3 complete."
                self.section = .results
            }
        }
    }

    /// Sample velocity magnitude and pressure at each triangle centroid
    /// from the LBM field (nearest cell).
    private func sampleFieldScalars() {
        let tc = indices.count / 3
        guard hasField, tc > 0 else { return }
        var speeds = [Double](repeating: 0, count: tc)
        var pressures = [Double](repeating: 0, count: tc)
        for t in 0..<tc {
            var c = Vec3.zero
            for k in 0..<3 {
                let vi = Int(indices[t * 3 + k]) * 3
                if vi + 2 < positions.count {
                    c.x += Double(positions[vi]) / 3
                    c.y += Double(positions[vi + 1]) / 3
                    c.z += Double(positions[vi + 2]) / 3
                }
            }
            if let v = sampleField(at: c) {
                speeds[t] = v.velocity.length
                pressures[t] = v.pressure
            }
        }
        triSpeed = speeds
        triPressure = pressures
    }

    /// Trilinear sample of the LBM field. Nil outside the domain.
    func sampleField(at p: Vec3) -> (velocity: Vec3, pressure: Double)? {
        let (nx, ny, nz) = fieldDims
        guard hasField, nx > 1, ny > 1, nz > 1 else { return nil }
        let rel = p - fieldCenter
        let fx = (rel.x / fieldDomain.x + 0.5) * Double(nx - 1)
        let fy = (rel.y / fieldDomain.y + 0.5) * Double(ny - 1)
        let fz = (rel.z / fieldDomain.z + 0.5) * Double(nz - 1)
        guard fx >= 0, fy >= 0, fz >= 0,
              fx <= Double(nx - 1), fy <= Double(ny - 1), fz <= Double(nz - 1)
        else { return nil }
        let x0 = min(Int(fx), nx - 2), y0 = min(Int(fy), ny - 2), z0 = min(Int(fz), nz - 2)
        let tx = fx - Double(x0), ty = fy - Double(y0), tz = fz - Double(z0)
        func cell(_ x: Int, _ y: Int, _ z: Int) -> (Double, Double, Double, Double) {
            let idx = ((z * ny + y) * nx + x) * 4
            guard idx + 3 < field.count else { return (0, 0, 0, 0) }
            return (Double(field[idx]), Double(field[idx + 1]),
                    Double(field[idx + 2]), Double(field[idx + 3]))
        }
        var acc = (0.0, 0.0, 0.0, 0.0)
        for dz in 0...1 {
            for dy in 0...1 {
                for dx in 0...1 {
                    let wgt = (dx == 0 ? 1 - tx : tx) * (dy == 0 ? 1 - ty : ty) * (dz == 0 ? 1 - tz : tz)
                    let c = cell(x0 + dx, y0 + dy, z0 + dz)
                    acc.0 += c.0 * wgt; acc.1 += c.1 * wgt
                    acc.2 += c.2 * wgt; acc.3 += c.3 * wgt
                }
            }
        }
        return (Vec3(x: acc.0, y: acc.1, z: acc.2), acc.3)
    }

    // MARK: Forces panel helpers

    // +Y is up, so gravity acts in -Y.
    var gravityForce: Vec3 { gravityOn ? Vec3(x: 0, y: -massKg * 9.80665, z: 0) : .zero }
    var resultantForce: Vec3 {
        var total = gravityForce
        for pf in pointForces { total = total + pf.force }
        if let r = results { total = total + r.force }
        return total
    }
    var resultantMomentAboutCentroid: Vec3 {
        let c = stats?.centroid ?? .zero
        var total = results?.moment ?? .zero
        for pf in pointForces {
            total = total + (pf.position - c).cross(pf.force)
        }
        return total
    }

    // MARK: Sweeps (real solver calls)

    func runSweeps() {
        guard !isRunning else { return }
        isRunning = true
        sweepStatus = "Running AoA and speed sweeps (VLM + section)…"
        let wingCopy = wing
        let env = environment
        let atm = atmosphere
        DispatchQueue.global(qos: .userInitiated).async { [weak self] in
            guard let self = self else { return }
            var aoa: [SweepPoint] = []
            var alpha = -5.0
            while alpha <= 15.01 {
                let vlm = Core.vlm(wing: wingCopy, alphaDeg: alpha,
                                   speed: env.speed, rho: atm[0])
                let re = atm[3] > 0 ? atm[0] * env.speed * wingCopy.meanChord / atm[3] : 0
                let sec = Core.section(naca4: wingCopy.naca, alphaDeg: alpha, reynolds: re)
                if vlm.ok {
                    // Section profile drag replaces the flat cd_profile guess
                    // when the section solve succeeds.
                    var cd = vlm.out[2]
                    if sec.ok {
                        cd = vlm.out[1] + sec.out[1]
                    }
                    aoa.append(SweepPoint(x: alpha, cl: vlm.out[0], cd: cd,
                                          liftDrag: cd > 1e-9 ? vlm.out[0] / cd : 0,
                                          lift: vlm.out[3], drag: vlm.out[4],
                                          q: 0.5 * atm[0] * env.speed * env.speed))
                }
                alpha += 1.0
            }
            var speed: [SweepPoint] = []
            var v = 5.0
            while v <= 60.01 {
                let vlm = Core.vlm(wing: wingCopy, alphaDeg: env.aoaDeg,
                                   speed: v, rho: atm[0])
                if vlm.ok {
                    speed.append(SweepPoint(x: v, cl: vlm.out[0], cd: vlm.out[2],
                                            liftDrag: vlm.out[2] > 1e-9 ? vlm.out[0] / vlm.out[2] : 0,
                                            lift: vlm.out[3], drag: vlm.out[4],
                                            q: 0.5 * atm[0] * v * v))
                }
                v += 2.5
            }
            DispatchQueue.main.async {
                self.isRunning = false
                self.aoaSweep = aoa
                self.speedSweep = speed
                self.sweepStatus = aoa.isEmpty
                    ? "Sweep failed: \(Core.lastError)"
                    : "Sweeps complete: \(aoa.count) AoA points, \(speed.count) speed points."
            }
        }
    }

    // MARK: Will it fly

    func runFlyCheck() {
        let atm = atmosphere
        var cl = flyInputs.manualCl
        var cd = flyInputs.manualCd
        if flyInputs.useResultCoefficients, let r = results {
            cl = r.cl; cd = r.cd
        }
        flyResult = Core.fly(inputs: flyInputs, rho: atm[0],
                             speed: environment.speed, cl: cl, cd: cd)
    }

    // MARK: Projects

    private var projectsDir: URL {
        let docs = FileManager.default.urls(for: .documentDirectory, in: .userDomainMask)[0]
        let dir = docs.appendingPathComponent("Projects", isDirectory: true)
        try? FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true)
        return dir
    }

    func refreshProjectList() {
        let files = (try? FileManager.default.contentsOfDirectory(atPath: projectsDir.path)) ?? []
        savedProjects = files.filter { $0.hasSuffix(".json") }
            .map { String($0.dropLast(5)) }.sorted()
    }

    private func currentProject() -> ProjectFile {
        var p = ProjectFile()
        p.name = projectName
        p.savedAt = Date()
        p.environment = environment
        p.wing = wing
        p.solver = solver
        p.fly = flyInputs
        p.sources = sources
        p.pointForces = pointForces
        p.gravityOn = gravityOn
        p.massKg = massKg
        p.placement = placement
        p.colorMode = colorMode
        p.meshKind = meshKind
        p.meshSampleKind = sampleKind
        p.meshScale = sampleScale
        p.meshFileName = meshFileName
        p.meshFormat = meshFormat
        p.meshBase64 = meshData?.base64EncodedString() ?? ""
        p.lastResults = results
        return p
    }

    func saveProject() {
        let name = projectName.trimmingCharacters(in: .whitespaces)
        guard !name.isEmpty else {
            projectStatus = "Give the project a name first."
            return
        }
        do {
            let encoder = JSONEncoder()
            encoder.outputFormatting = [.prettyPrinted, .sortedKeys]
            encoder.dateEncodingStrategy = .iso8601
            let data = try encoder.encode(currentProject())
            let url = projectsDir.appendingPathComponent(name + ".json")
            try data.write(to: url, options: .atomic)
            projectStatus = "Saved “\(name)” (\(data.count / 1024) KB)."
            refreshProjectList()
        } catch {
            projectStatus = "Save failed: \(error.localizedDescription)"
        }
    }

    func loadProject(named name: String) {
        let url = projectsDir.appendingPathComponent(name + ".json")
        do {
            let data = try Data(contentsOf: url)
            try applyProjectData(data)
            projectStatus = "Loaded “\(name)”."
        } catch {
            projectStatus = "Load failed: \(error.localizedDescription)"
        }
    }

    func importProject(url: URL) {
        let scoped = url.startAccessingSecurityScopedResource()
        defer { if scoped { url.stopAccessingSecurityScopedResource() } }
        do {
            let data = try Data(contentsOf: url)
            try applyProjectData(data)
            projectStatus = "Imported \(url.lastPathComponent)."
        } catch {
            projectStatus = "Import failed: \(error.localizedDescription)"
        }
    }

    private func applyProjectData(_ data: Data) throws {
        let decoder = JSONDecoder()
        decoder.dateDecodingStrategy = .iso8601
        let p = try decoder.decode(ProjectFile.self, from: data)
        projectName = p.name
        environment = p.environment
        wing = p.wing
        solver = p.solver
        flyInputs = p.fly
        sources = p.sources
        pointForces = p.pointForces
        gravityOn = p.gravityOn
        massKg = p.massKg
        placement = p.placement
        colorMode = p.colorMode
        if p.meshKind == "file", let raw = Data(base64Encoded: p.meshBase64), !raw.isEmpty {
            loadMeshData(raw, format: p.meshFormat, name: p.meshFileName)
        } else if p.meshKind == "sample" {
            loadSample(kind: p.meshSampleKind, scale: p.meshScale)
        }
        results = p.lastResults
        lineVersion += 1
    }

    func duplicateProject(named name: String) {
        let src = projectsDir.appendingPathComponent(name + ".json")
        var copyName = name + " copy"
        var n = 2
        while FileManager.default.fileExists(
            atPath: projectsDir.appendingPathComponent(copyName + ".json").path) {
            copyName = name + " copy \(n)"; n += 1
        }
        do {
            try FileManager.default.copyItem(
                at: src, to: projectsDir.appendingPathComponent(copyName + ".json"))
            projectStatus = "Duplicated as “\(copyName)”."
            refreshProjectList()
        } catch {
            projectStatus = "Duplicate failed: \(error.localizedDescription)"
        }
    }

    func deleteProject(named name: String) {
        try? FileManager.default.removeItem(
            at: projectsDir.appendingPathComponent(name + ".json"))
        refreshProjectList()
    }

    // MARK: Export

    func exportCSV() -> URL? {
        var lines: [String] = []
        lines.append("AeroLab export,\(projectName)")
        lines.append("model,\(meshName)")
        lines.append("core version,\(Core.version)")
        if let r = results {
            lines.append("")
            lines.append("solver,\(r.solverLabel)")
            lines.append("quantity,value,unit")
            lines.append("lift,\(r.lift),N")
            lines.append("drag,\(r.drag),N")
            lines.append("side force,\(r.sideForce),N")
            lines.append("frame,+X aft; +Y up; +Z starboard/span,")
            if r.panelLiftLimitation == true {
                lines.append("panel lift limitation,no wake/Kutta - panel lift/Cl approx 0 by construction; use VLM for wing lift,")
            }
            lines.append("force x (aft),\(r.force.x),N")
            lines.append("force y (up),\(r.force.y),N")
            lines.append("force z (starboard),\(r.force.z),N")
            lines.append("moment x (roll),\(r.moment.x),N*m")
            lines.append("moment y (yaw),\(r.moment.y),N*m")
            lines.append("moment z (pitch),\(r.moment.z),N*m")
            lines.append("Cl,\(r.cl),-")
            lines.append("Cd,\(r.cd),-")
            lines.append("Cm,\(r.cm),-")
            lines.append("q,\(r.q),Pa")
            lines.append("Re,\(r.reynolds),-")
            lines.append("Mach,\(r.mach),-")
            lines.append("ref area,\(r.refArea),m2")
            lines.append("ref length,\(r.refLength),m")
            lines.append("wind speed,\(r.windSpeed),m/s")
            lines.append("AoA,\(r.aoaDeg),deg")
        }
        if !aoaSweep.isEmpty {
            lines.append("")
            lines.append("AoA sweep (deg),Cl,Cd,L/D,lift N,drag N,q Pa")
            for p in aoaSweep {
                lines.append("\(p.x),\(p.cl),\(p.cd),\(p.liftDrag),\(p.lift),\(p.drag),\(p.q)")
            }
        }
        if !speedSweep.isEmpty {
            lines.append("")
            lines.append("Speed sweep (m/s),Cl,Cd,L/D,lift N,drag N,q Pa")
            for p in speedSweep {
                lines.append("\(p.x),\(p.cl),\(p.cd),\(p.liftDrag),\(p.lift),\(p.drag),\(p.q)")
            }
        }
        let url = FileManager.default.temporaryDirectory
            .appendingPathComponent("\(projectName)-results.csv")
        do {
            try lines.joined(separator: "\n").write(to: url, atomically: true, encoding: .utf8)
            return url
        } catch {
            projectStatus = "CSV export failed: \(error.localizedDescription)"
            return nil
        }
    }

    func exportPDF() -> URL? {
        let page = CGRect(x: 0, y: 0, width: 612, height: 792)  // US Letter
        let renderer = UIGraphicsPDFRenderer(bounds: page)
        var text: [String] = []
        text.append("AeroLab report — \(projectName)")
        text.append("Model: \(meshName)   Core: \(Core.version)")
        text.append("Generated: \(Date().formatted(date: .abbreviated, time: .shortened))")
        text.append("")
        let atm = atmosphere
        text.append("Environment")
        text.append("  rho \(fmt(atm[0], 4)) kg/m3, T \(fmt(atm[1], 2)) K, p \(fmt(atm[2], 0)) Pa, mu \(fmt(atm[3], 6)) Pa*s")
        text.append("  wind \(fmt(environment.speed, 2)) m/s, AoA \(fmt(environment.aoaDeg, 2)) deg, yaw \(fmt(environment.yawDeg, 2)) deg")
        if let s = stats {
            text.append("  mesh: \(s.triangleCount) triangles, \(s.vertexCount) vertices, area \(fmt(s.surfaceArea)) m2, watertight: \(s.watertight ? "yes" : "no")")
        }
        text.append("")
        if let r = results {
            text.append("Results — \(r.solverLabel)")
            text.append("  Lift \(fmt(r.lift, 2)) N, drag \(fmt(r.drag, 2)) N, side \(fmt(r.sideForce, 2)) N")
            text.append("  Frame: +X aft, +Y up, +Z starboard/span. Lift is perpendicular to the wind in the +Y sense; side force is +Z at zero yaw.")
            if r.panelLiftLimitation == true {
                text.append("  PANEL LIFT LIMITATION: no wake/Kutta, so panel lift/Cl are ~0 by construction; use the VLM values in Diagnostics for wing lift.")
            }
            text.append("  Force (x aft, y up, z starboard) (\(fmt(r.force.x, 2)), \(fmt(r.force.y, 2)), \(fmt(r.force.z, 2))) N")
            text.append("  Moment (x roll, y yaw, z pitch) (\(fmt(r.moment.x, 3)), \(fmt(r.moment.y, 3)), \(fmt(r.moment.z, 3))) N*m about centroid; Cm is nose-up positive")
            text.append("  Cl \(fmt(r.cl)), Cd \(fmt(r.cd)), Cm \(fmt(r.cm))")
            text.append("  q \(fmt(r.q, 2)) Pa, Re \(fmt(r.reynolds, 4)), Mach \(fmt(r.mach))")
            text.append("  Reference area \(fmt(r.refArea)) m2, length \(fmt(r.refLength)) m")
            text.append("  Coefficients: \(r.coefficientProvenance)")
            text.append("  Assumptions: \(r.assumptions)")
            if let w = r.warning { text.append("  WARNING: \(w)") }
            for d in r.diagnostics { text.append("  \(d)") }
        } else {
            text.append("No solver results yet.")
        }
        if let f = flyResult {
            text.append("")
            text.append("Will it fly: \(f.verdict)")
            text.append("  Lift/weight \(fmt(f.liftOverWeight, 2)), stall \(fmt(f.stallSpeed, 2)) m/s, min level \(fmt(f.minLevelSpeed, 2)) m/s")
            text.append("  Glide ratio \(fmt(f.glideRatio, 2)), sink \(fmt(f.sinkRate, 2)) m/s, power required \(fmt(f.powerRequired, 1)) W")
        }
        text.append("")
        text.append("Screening-level engineering estimates. Validate before flight.")

        let url = FileManager.default.temporaryDirectory
            .appendingPathComponent("\(projectName)-report.pdf")
        do {
            try renderer.writePDF(to: url) { ctx in
                let titleFont = UIFont.boldSystemFont(ofSize: 17)
                let bodyFont = UIFont.systemFont(ofSize: 11)
                var y: CGFloat = 48
                ctx.beginPage()
                for (i, line) in text.enumerated() {
                    if y > page.height - 56 {
                        ctx.beginPage()
                        y = 48
                    }
                    let font = i == 0 ? titleFont : bodyFont
                    let attrs: [NSAttributedString.Key: Any] = [.font: font]
                    let height = (line as NSString).boundingRect(
                        with: CGSize(width: page.width - 96, height: 200),
                        options: [.usesLineFragmentOrigin],
                        attributes: attrs, context: nil).height
                    (line as NSString).draw(
                        in: CGRect(x: 48, y: y, width: page.width - 96, height: height + 4),
                        withAttributes: attrs)
                    y += height + 5
                }
            }
            return url
        } catch {
            projectStatus = "PDF export failed: \(error.localizedDescription)"
            return nil
        }
    }

    func bumpLines() { lineVersion += 1 }
}
