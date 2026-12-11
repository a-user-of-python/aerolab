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
    @Published var runningLevel: Int = 0
    @Published var runStatus: String = ""
    @Published var progressFraction: Double = 0
    @Published var progressResidual: Double = 0
    @Published var results: AeroResults? = nil
    @Published var flyResult: FlyResult? = nil
    @Published var aoaSweep: [SweepPoint] = []
    @Published var speedSweep: [SweepPoint] = []
    @Published var sweepStatus: String = ""
    // Staleness: set whenever any solver input changes after results exist.
    // Stale results stay visible but are banner-marked, never shown as fresh.
    @Published var resultsStale: Bool = false
    @Published var sweepsStale: Bool = false
    @Published var flyStale: Bool = false
    private var inputGeneration: Int = 0

    func markStale(results staleResults: Bool = true,
                   sweeps staleSweeps: Bool = true,
                   fly staleFly: Bool = true) {
        inputGeneration += 1
        // A FINAL live field describes the inputs it was run with; any
        // input change hides it rather than showing it as current. A
        // running session is untouched (it uses captured inputs and the
        // generation check marks its results stale on completion).
        if liveFinal { clearLiveDisplay() }
        if staleResults && results != nil { resultsStale = true }
        if staleSweeps && (!aoaSweep.isEmpty || !speedSweep.isEmpty) { sweepsStale = true }
        if staleFly && flyResult != nil { flyStale = true }
        bumpLines()
        scheduleAutoRerun()
    }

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

    // Live CFD view (v1.4): snapshot-driven flow lines + slice plane.
    // See LiveCFD.swift. liveActive = a core live session is running or
    // paused; liveFinal = lines/slice show the finished snapshot.
    @Published var liveActive: Bool = false
    @Published var livePaused: Bool = false
    @Published var liveFinal: Bool = false
    @Published var liveStep: Int = 0
    @Published var liveStepsTotal: Int = 0
    @Published var liveResidual: Double = 0
    @Published var liveLift: Double = 0       // N, current snapshot force on wind axes
    @Published var liveDrag: Double = 0       // N, current snapshot force on wind axes
    @Published var liveMaxVelocity: Double = 0
    @Published var liveBox: [Double] = []     // snapshot domain box, metres
    @Published var liveSliceMin: Double = 0
    @Published var liveSliceMax: Double = 0
    @Published var showLiveParticles: Bool = true
    @Published var liveParticleCount: Double = 3000   // flow-line slider, 500...8000
    @Published var liveTrailLength: Double = 28       // history points per line, 4...64
    @Published var liveTimeScale: Double = 0.1        // display dt scale, labelled in UI
    @Published var liveSliceEnabled: Bool = true
    @Published var liveSliceAxis: LiveSliceAxis = .xy
    @Published var liveSlicePosition: Double = 0.5    // 0...1 along the normal axis
    let liveStore = LiveFieldStore()
    // Internal (not private): LiveCFD.swift's extension drives these.
    var liveSessionId: Int32 = -1
    @Published var liveCancelRequested: Bool = false

    // Renderer invalidation counters
    private(set) var geometryVersion: Int = 0
    private(set) var colorVersion: Int = 0
    private(set) var lineVersion: Int = 0

    // Model library: Documents/Models, visible in Files (On My iPad >
    // AeroLab > Models). Created on every launch so the folder is there
    // to drop files into even before the first import.
    @Published var libraryEntries: [ModelLibraryEntry] = []
    @Published var libraryStatus: String = ""

    // Projects
    @Published var projectName: String = "Untitled"
    @Published var savedProjects: [String] = []
    @Published var projectStatus: String = ""


    init() {
        ModelLibrary.ensureFolder(documents: Self.documentsDir)
        loadSample(kind: "wing", scale: 1.0)
        refreshProjectList()
        refreshLibrary()
    }

    static var documentsDir: URL {
        FileManager.default.urls(for: .documentDirectory, in: .userDomainMask)[0]
    }

    var modelsFolder: URL { ModelLibrary.folder(documents: Self.documentsDir) }

    /// Re-read the Models folder. Called on launch, when the Model panel
    /// appears, when the app returns to the foreground (files may have
    /// been added in Files while AeroLab was backgrounded), and from the
    /// library Refresh button.
    func refreshLibrary() {
        ModelLibrary.ensureFolder(documents: Self.documentsDir)
        libraryEntries = ModelLibrary.entries(in: modelsFolder)
    }

    /// Load a model from the library folder through the same geometry
    /// pipeline as picker imports.
    func loadLibraryEntry(_ entry: ModelLibraryEntry) {
        guard !isRunning else { return }
        do {
            let data = try Data(contentsOf: entry.url)
            if data.isEmpty {
                meshError = "\(entry.name) is empty (0 bytes), so there is no model to load."
                return
            }
            loadMeshData(data, format: entry.format, name: entry.name)
            if meshError == nil {
                libraryStatus = "Loaded \(entry.name) from the Models folder."
            }
        } catch {
            meshError = "Could not read \(entry.name) from the Models folder: \(error.localizedDescription)"
        }
    }

    func deleteLibraryEntry(_ entry: ModelLibraryEntry) {
        do {
            try FileManager.default.removeItem(at: entry.url)
            libraryStatus = "Deleted \(entry.name) from the Models folder."
        } catch {
            libraryStatus = "Could not delete \(entry.name): \(error.localizedDescription)"
        }
        refreshLibrary()
    }

    /// Rename within the Models folder, keeping the extension. Refuses
    /// to overwrite an existing file.
    func renameLibraryEntry(_ entry: ModelLibraryEntry, to newBaseName: String) {
        let base = newBaseName.trimmingCharacters(in: .whitespacesAndNewlines)
        guard !base.isEmpty, !base.contains("/") else {
            libraryStatus = "Rename cancelled: give the file a name without slashes."
            return
        }
        let dest = modelsFolder.appendingPathComponent("\(base).\(entry.format)")
        guard dest.path != entry.url.path else { return }
        guard !FileManager.default.fileExists(atPath: dest.path) else {
            libraryStatus = "Rename failed: \(dest.lastPathComponent) already exists in the Models folder."
            return
        }
        do {
            try FileManager.default.moveItem(at: entry.url, to: dest)
            libraryStatus = "Renamed \(entry.name) to \(dest.lastPathComponent)."
        } catch {
            libraryStatus = "Rename failed: \(error.localizedDescription)"
        }
        refreshLibrary()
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
    /// Environment wind alone (world frame), before airflow sources.
    var envWind: Vec3 {
        windVector(speed: environment.speed, aoaDeg: environment.aoaDeg,
                   yawDeg: environment.yawDeg)
    }
    /// Model centroid in world coordinates (placement applied).
    var worldCentroid: Vec3 {
        let c = stats?.centroid ?? .zero
        return placement.position +
            placementRotate(c, rotationDeg: placement.rotationDeg, inverse: false) * placement.scale
    }
    /// Effective relative wind in the BODY frame: environment wind plus every
    /// airflow source (core superposition with spatial falloff), rotated by
    /// the inverse placement rotation. This is what every solver, sweep,
    /// graph and the fly check consume. Aiming a source away, reversing it,
    /// or rotating the model therefore changes every result.
    var wind: Vec3 {
        let eff = Core.effectiveWind(envWind: envWind, sources: sources,
                                     centroid: worldCentroid)
        return placementRotate(eff.wind, rotationDeg: placement.rotationDeg, inverse: true)
    }
    var sourceWeights: [Double] {
        Core.effectiveWind(envWind: envWind, sources: sources,
                           centroid: worldCentroid).weights
    }
    /// speed, alpha_eff, beta, in-plane speed, validity flags, speed^2
    var windInfo: [Double] { Core.windAngles(wind) }
    var windValidityWarning: String? {
        let flags = Int(windInfo[4])
        var parts: [String] = []
        if flags & 1 != 0 { parts.append("flow is from behind the model (reversed)") }
        if flags & 2 != 0 { parts.append("effective AoA \(fmt(windInfo[1], 1))° is outside the linear attached-flow range (|AoA| > 15°)") }
        if flags & 4 != 0 { parts.append("strong crosswind (sideslip \(fmt(windInfo[2], 1))°)") }
        if flags & 8 != 0 { parts.append("effective wind speed is near zero") }
        return parts.isEmpty ? nil :
            "Wind validity: " + parts.joined(separator: "; ") +
            ". Level 1/2 magnitudes are linear extrapolations there; Level 3 LBM is the trustworthy tier."
    }
    var dynamicPressure: Double { 0.5 * atmosphere[0] * wind.length * wind.length }

    /// Geometric scale actually applied to the model: placement scale,
    /// times sample scale for the wing-like built-in samples (their mesh
    /// is rebuilt at sampleScale). Wing-definition solvers and reference
    /// area/length use this so coefficients stay invariant under scaling.
    var effectiveScale: Double {
        let sampleFactor = (meshKind == "sample" &&
            (sampleKind == "wing" || sampleKind == "aircraft" || sampleKind == "airfoil"))
            ? sampleScale : 1.0
        return max(placement.scale, 0) * sampleFactor
    }
    var scaledWing: WingParams {
        var w = wing
        let k = effectiveScale
        w.span *= k; w.rootChord *= k; w.tipChord *= k
        return w
    }

    var refArea: (value: Double, provenance: String) {
        if solver.refAreaOverride > 0 {
            return (solver.refAreaOverride, "user override")
        }
        if meshKind == "sample" && (sampleKind == "wing" || sampleKind == "aircraft" || sampleKind == "airfoil") {
            return (wing.area * effectiveScale * effectiveScale, "wing planform area x effective scale^2 (placement/sample)")
        }
        if let s = stats {
            let xy = s.size.x * s.size.y, xz = s.size.x * s.size.z, yz = s.size.y * s.size.z
            let sc = placement.scale
            return (max(xy, max(xz, yz)) * sc * sc, "largest bounding-box projection x placement scale^2 (no planform known)")
        }
        return (wing.area, "wing planform area (span x mean chord)")
    }
    var refLength: (value: Double, provenance: String) {
        if solver.refLengthOverride > 0 {
            return (solver.refLengthOverride, "user override")
        }
        if meshKind == "sample" && (sampleKind == "wing" || sampleKind == "aircraft" || sampleKind == "airfoil") {
            return (wing.meanChord * effectiveScale, "mean chord x effective scale")
        }
        if let s = stats, s.size.x > 0 {
            return (s.size.x * placement.scale, "bounding-box length (X, aft) x placement scale")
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

    /// Import a model picked in the Files app / handed over via Open In.
    /// Copies the file into Documents/Models (the Files-visible library
    /// folder) so it persists after the security-scoped access ends and
    /// shows up in the Model Library list.
    func importMesh(url: URL) {
        guard !isRunning else { return }
        let ext = url.pathExtension.lowercased()
        guard ["stl", "obj", "ply", "3mf"].contains(ext) else {
            meshError = "\(url.lastPathComponent) is not a supported model file. AeroLab imports STL, OBJ, PLY and 3MF meshes (STEP is not supported — export a mesh from your CAD tool)."
            return
        }
        let scoped = url.startAccessingSecurityScopedResource()
        defer { if scoped { url.stopAccessingSecurityScopedResource() } }
        do {
            let data = try Data(contentsOf: url)
            if data.isEmpty {
                meshError = "\(url.lastPathComponent) is empty (0 bytes), so there is no model to import."
                return
            }
            // Persist a copy in the Models library folder. If the picked
            // file already lives there, load it in place.
            let dir = ModelLibrary.ensureFolder(documents: Self.documentsDir)
            let dest = dir.appendingPathComponent(url.lastPathComponent)
            if dest.standardizedFileURL.path != url.standardizedFileURL.path {
                let target = FileManager.default.fileExists(atPath: dest.path)
                    && (try? Data(contentsOf: dest)) == data
                    ? dest
                    : ModelLibrary.uniqueDestination(for: url.lastPathComponent, in: dir)
                try? data.write(to: target, options: .atomic)
            }
            loadMeshData(data, format: ext, name: url.lastPathComponent)
            refreshLibrary()
        } catch {
            meshError = "Could not read \(url.lastPathComponent) from Files: \(error.localizedDescription)"
        }
    }

    /// Open In / share-sheet handover (Info.plist document types).
    func handleOpenURL(_ url: URL) {
        if url.pathExtension.lowercased() == "json" {
            importProject(url: url)
        } else {
            importMesh(url: url)
        }
        section = .model
    }

    func loadMeshData(_ data: Data, format: String, name: String) {
        guard !isRunning else {
            meshError = "A solver is running — wait for it to finish or cancel it before loading another model."
            return
        }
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
        resultsStale = false; sweepsStale = false; flyStale = false
        flyResult = nil; aoaSweep = []; speedSweep = []; sweepStatus = ""
        triCp = []; triSpeed = []; triPressure = []
        field = []; hasField = false
        clearLiveDisplay()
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

    func runSolver(switchToResults: Bool = true) {
        guard !isRunning else { return }
        guard placement.scale > 0 else {
            runStatus = "Placement scale must be greater than zero."
            return
        }
        if solver.level == 2 && (wing.span <= 0 || wing.rootChord <= 0 || wing.tipChord <= 0) {
            runStatus = "Wing span and chords must be greater than zero for Level 2."
            return
        }
        runningLevel = solver.level
        switch solver.level {
        case 1: runLevel1(switchToResults: switchToResults)
        case 3: runLevel3()
        default: runLevel2(switchToResults: switchToResults)
        }
    }

    private var autoRerunTimer: Timer? = nil
    private var autoRerunPending: Bool = false

    private func consumeAutoRerunPending() {
        guard autoRerunPending, !isRunning else { return }
        autoRerunPending = false
        if !aoaSweep.isEmpty || !speedSweep.isEmpty {
            runSweeps()
        }
        if flyResult != nil {
            runFlyCheck()
        }
    }

    /// Inputs changed after results exist: recompute automatically
    /// (debounced) so the numbers on screen always describe the current
    /// configuration. Level 3 LBM is too heavy to auto-run; it stays
    /// banner-marked STALE until run manually. Never switches panels:
    /// the user may be mid-edit on the Sources/Environment panel.
    func scheduleAutoRerun() {
        guard results != nil || !aoaSweep.isEmpty || !speedSweep.isEmpty
                || flyResult != nil else { return }
        autoRerunTimer?.invalidate()
        autoRerunTimer = Timer.scheduledTimer(withTimeInterval: 0.8,
                                              repeats: false) { [weak self] _ in
            guard let self = self, !self.isRunning else { return }
            if self.results != nil && self.solver.level != 3 {
                // Async Level 2 completion consumes the pending flag and
                // runs sweeps/fly after; Level 1 is synchronous.
                self.autoRerunPending = true
                self.runSolver(switchToResults: false)
                if !self.isRunning { self.consumeAutoRerunPending() }
            } else {
                self.autoRerunPending = true
                self.consumeAutoRerunPending()
            }
        }
    }

    func cancelRun() {
        LBMProgressBox.shared.requestCancel()
        if liveActive {
            cancelLiveSession()
        } else {
            runStatus = "Cancelling…"
        }
    }

    /// Decompose a body-frame force on wind axes using CAPTURED run inputs
    /// (never re-reads live UI state, so editing during a run cannot create
    /// hybrid results).
    private func decompose(force: Vec3, moment: Vec3, wind: Vec3, atm: [Double],
                           q: Double, refArea: Double, refLength: Double) -> AeroResults {
        var r = AeroResults()
        let axes = windAxes(wind)
        let drag = force.dot(axes.drag)
        let lift = force.dot(axes.lift)
        r.force = force; r.moment = moment
        r.drag = drag; r.lift = lift
        r.sideForce = force.dot(axes.side)
        let qs = q * refArea
        r.cl = qs > 0 ? lift / qs : 0
        r.cd = qs > 0 ? drag / qs : 0
        r.cm = qs > 0 && refLength > 0 ? -moment.z / (qs * refLength) : 0
        r.q = q
        let speed = wind.length
        r.reynolds = atm[3] > 0 ? atm[0] * speed * refLength / atm[3] : 0
        r.mach = atm[4] > 0 ? speed / atm[4] : 0
        r.refArea = refArea; r.refLength = refLength
        r.windSpeed = speed
        r.aoaDeg = Core.windAngles(wind)[1]
        return r
    }

    private func sourceSummary(weights: [Double]) -> String {
        if sources.isEmpty { return "Airflow sources: none (environment wind only)." }
        let parts = zip(sources, weights).map { (src, w) in
            "\(src.name): \(fmt(src.speed, 1)) m/s az \(fmt(src.azimuthDeg, 0))° el \(fmt(src.elevationDeg, 0))° weight \(fmt(w, 2))"
        }
        return "Airflow sources: " + parts.joined(separator: "; ") + "."
    }

    private func runLevel1(switchToResults: Bool = true) {
        let atm = atmosphere
        let ra = refArea, rl = refLength
        let w = wind
        let speed = w.length
        let out = Core.basic(rho: atm[0], speed: speed, mu: atm[3],
                             sound: atm[4], refArea: ra.value, refLength: rl.value,
                             cd: solver.level1Cd, cl: solver.level1Cl)
        let axes = windAxes(w)
        let force = axes.drag * out[3] + axes.lift * out[4]
        var r = decompose(force: force, moment: .zero, wind: w, atm: atm, q: out[0],
                          refArea: ra.value, refLength: rl.value)
        r.solverLabel = "Level 1 — fundamental equations"
        r.assumptions = "Lift = q·S·Cl and drag = q·S·Cd with the Cl/Cd you entered, at the EFFECTIVE wind (environment + airflow sources, placement rotation included): \(fmt(speed, 2)) m/s, effective AoA \(fmt(r.aoaDeg, 1))°. No geometry is solved; this checks units and magnitudes only."
        r.coefficientProvenance = "Cl/Cd entered by user; reference area: \(ra.provenance); reference length: \(rl.provenance)."
        r.diagnostics = [
            "Effective wind (\(fmt(w.x, 2)), \(fmt(w.y, 2)), \(fmt(w.z, 2))) m/s, |V| = \(fmt(speed, 2)) m/s",
            sourceSummary(weights: sourceWeights),
            "q = \(fmt(out[0], 2)) Pa",
            "Re (ref length) = \(fmt(out[1], 4))",
            "Mach = \(fmt(out[2], 3))",
            "Entered Cl = \(fmt(solver.level1Cl)), Cd = \(fmt(solver.level1Cd))",
        ]
        r.warning = windValidityWarning
        // Level 1 produces no surface field: clear colours/streamlines so a
        // previous run's map is never shown next to these numbers.
        triCp = []; triSpeed = []; triPressure = []
        field = []; hasField = false
        clearLiveDisplay()
        scalarLabel = "Level 1 has no surface field — run Level 2 or 3 for colour maps."
        rebuildVertexColors()
        results = r
        resultsStale = false
        runStatus = "Level 1 complete."
        runningLevel = 0
        if switchToResults { section = .results }
    }

    private func runLevel2(switchToResults: Bool = true) {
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
        let wingCopy = scaledWing
        let capturedScale = placement.scale
        let tc = stats?.triangleCount ?? 0
        let wetted = (stats?.surfaceArea ?? 0) * placement.scale * placement.scale
        let weights = sourceWeights
        let summary = sourceSummary(weights: weights)
        let validity = windValidityWarning
        let scale2 = placement.scale * placement.scale
        let generation = inputGeneration
        DispatchQueue.global(qos: .userInitiated).async { [weak self] in
            guard let self = self else { return }
            let panel = Core.panel(handle: handle, wind: w, rho: atm[0],
                                   refArea: ra.value, triangleCount: tc)
            let panelError = panel.ok ? "" : Core.lastError
            let vlm = Core.vlmWind(wing: wingCopy, wind: w, rho: atm[0])
            let vlmError = vlm.ok ? "" : Core.lastError
            let speed = w.length
            let wa = Core.windAngles(w)
            let alphaEff = wa[1]
            let q = 0.5 * atm[0] * speed * speed
            let reChord = atm[3] > 0 ? atm[0] * wa[3] * wingCopy.meanChord / atm[3] : 0
            let section = Core.section(naca4: wingCopy.naca, alphaDeg: alphaEff,
                                       reynolds: reChord)
            let ll = Core.liftingLine(wing: wingCopy, alphaDeg: alphaEff,
                                      sectionClAlpha: section.ok ? section.out[4] : 2 * Double.pi)
            let buildup = Core.dragBuildup(
                reynolds: reChord, wettedArea: wetted, refArea: ra.value,
                formFactor: 1.15, cl: vlm.ok ? vlm.out[0] : 0,
                aspectRatio: wingCopy.aspectRatio,
                efficiency: vlm.ok ? vlm.out[5] : 0.8, q: q)

            DispatchQueue.main.async {
                self.isRunning = false
                self.runningLevel = 0
                var diag: [String] = [
                    "Effective wind (\(fmt(w.x, 2)), \(fmt(w.y, 2)), \(fmt(w.z, 2))) m/s, |V| = \(fmt(speed, 2)) m/s, effective AoA \(fmt(alphaEff, 1))°, sideslip \(fmt(wa[2], 1))°",
                    summary,
                ]
                var r: AeroResults
                if panel.ok {
                    r = self.decompose(force: panel.force * scale2,
                                       moment: panel.moment * scale2 * capturedScale,
                                       wind: w, atm: atm, q: q,
                                       refArea: ra.value, refLength: rl.value)
                    r.solverLabel = "Level 2 — 3D panel method (primary) + VLM + section"
                    r.panelLiftLimitation = true
                    diag.append("Panels used: \(fmt(panel.panelsUsed, 0)), solver residual \(fmt(panel.residual, 4))")
                    diag.append("Panel-method Cl = \(fmt(panel.cl)) (≈0 for a wing by construction: no wake/Kutta — do not use as wing lift), pressure Cd = \(fmt(panel.cdPressure))")
                    self.triCp = panel.cp
                    self.deriveScalarsFromCp(q: q, pInf: atm[2], vInf: speed)
                    self.scalarSourceLabel = "Per-triangle Cp from the panel method at the current effective wind; velocity/pressure derived from Cp (Bernoulli)."
                } else if vlm.ok {
                    // Panel refused (e.g. flow normal to a thin wing): show the
                    // VLM result with the refusal stated, never stale numbers.
                    r = self.decompose(force: vlm.force, moment: .zero,
                                       wind: w, atm: atm, q: q,
                                       refArea: ra.value, refLength: rl.value)
                    r.solverLabel = "Level 2 — VLM only (panel method refused)"
                    r.warning = "Panel method refused this configuration: \(panelError) Showing the vortex-lattice result instead; use Level 3 LBM for surface pressures here."
                    self.triCp = []; self.triSpeed = []; self.triPressure = []
                    self.scalarLabel = "No panel Cp for this configuration (panel refused). Run Level 3 for a surface field."
                } else {
                    self.runStatus = "Level 2 failed. Panel: \(panelError) VLM: \(vlmError)"
                    return
                }
                // Level 2 has no volumetric field: drop old LBM streamlines
                // and any final live field from a previous Level 3 run.
                self.field = []; self.hasField = false
                self.clearLiveDisplay()
                r.assumptions = "Incompressible, inviscid potential flow on the surface mesh at the effective wind (environment + airflow sources superposed at the model centre, placement rotation included). IMPORTANT: the panel method has no wake and no Kutta condition, so it cannot produce wing lift — panel lift/Cl are ~0 by construction. Use the VLM Cl/lift in Diagnostics for wing lift; use the panel solve for surface Cp/pressure, especially on non-lifting bodies. Panel drag is pressure drag only; use the drag-buildup total Cd for performance estimates."
                r.coefficientProvenance = "Cl/Cd from force projected on effective-wind axes; reference area: \(ra.provenance); reference length: \(rl.provenance)."
                if vlm.ok {
                    diag.append("VLM wing (use this for wing lift): Cl \(fmt(vlm.out[0])), lift \(fmt(vlm.out[3], 2)) N, Cdi \(fmt(vlm.out[1])), Cd total est \(fmt(vlm.out[2])), drag \(fmt(vlm.out[4], 2)) N, side force \(fmt(vlm.force.z, 2)) N, e \(fmt(vlm.out[5])), AR \(fmt(vlm.out[9], 2)), downwash \(fmt(vlm.out[7], 2))°, Cl-alpha \(fmt(vlm.out[8], 2))/rad")
                } else {
                    diag.append("VLM refused: \(vlmError)")
                }
                if ll.ok {
                    diag.append("Lifting-line at effective AoA: Cl \(fmt(ll.out[0])), Cdi \(fmt(ll.out[1])), e \(fmt(ll.out[2])), induced angle \(fmt(ll.out[4], 2))°")
                }
                if section.ok {
                    let sep = section.out[8] < 0 ? "none predicted" : "x/c = \(fmt(section.out[8], 2))"
                    diag.append("Section NACA \(wingCopy.naca) at effective AoA: cl \(fmt(section.out[0])), cd est \(fmt(section.out[1], 4)), cm,c/4 \(fmt(section.out[2])), zero-lift angle \(fmt(section.out[3], 2))°, transition x/c \(fmt(section.out[5], 2)), separation \(sep), stall alpha est \(fmt(section.out[9], 1))°")
                    if alphaEff > section.out[9] && r.warning == nil {
                        r.warning = "Effective AoA \(fmt(alphaEff, 1))° exceeds the section stall estimate \(fmt(section.out[9], 1))°. Potential-flow results past stall are not physical."
                    }
                } else {
                    diag.append("Section analysis failed (check the NACA code is 4 digits): \(Core.lastError)")
                }
                if buildup.ok {
                    diag.append("Drag buildup (form factor 1.15 assumed; Cl/e from VLM" + (vlm.ok ? "" : " — VLM failed, Cl=0/e=0.8 fallbacks used") + "): Cf \(fmt(buildup.out[0], 5)), parasite Cd \(fmt(buildup.out[1], 4)), pressure Cd est \(fmt(buildup.out[2], 4)), induced Cd \(fmt(buildup.out[3], 4)), total Cd \(fmt(buildup.out[4], 4)), friction drag \(fmt(buildup.out[5], 2)) N")
                }
                if r.warning == nil { r.warning = validity }
                r.diagnostics = diag
                self.results = r
                self.resultsStale = self.inputGeneration != generation
                self.rebuildVertexColors()
                self.lineVersion += 1
                self.runStatus = self.resultsStale
                    ? "Level 2 complete, but inputs changed during the run — results are STALE."
                    : "Level 2 complete."
                if switchToResults { self.section = .results }
                self.consumeAutoRerunPending()
            }
        }
    }

    /// Level 3 via the live session API: the solver runs on a core-owned
    /// thread, this app pulls snapshots at ~15 Hz for the flow-line/slice
    /// view and live readouts, and aero_lbm_live_finish collects the same
    /// final force/moment/diag/Cp the old blocking aero_lbm returned.
    /// All inputs are captured before the run starts, exactly as before,
    /// so editing during the run cannot create hybrid results (the
    /// generation check marks them stale on completion).
    private func runLevel3() {
        guard meshHandle >= 0, let s = stats else {
            runStatus = "Load a model first."
            return
        }
        let preset = solver.lbmPreset
        let handle = meshHandle
        let atm = atmosphere
        let ra = refArea, rl = refLength
        let w = wind
        let steps = max(solver.lbmSteps, 1)
        let size = s.size
        let domain = Vec3(x: max(size.x * 3.0, 1.0),
                          y: max(size.y * 2.2, 1.0),
                          z: max(size.z * 2.2, 1.0))
        let tc = s.triangleCount
        let mu = atm[3]
        let summary = sourceSummary(weights: sourceWeights)
        let validity = windValidityWarning
        let scale2 = placement.scale * placement.scale
        let capturedScale = placement.scale
        let generation = inputGeneration
        // LBM records in the BODY frame: environment wind and every source
        // rotated by the inverse placement rotation; source centres mapped
        // from world into mesh coordinates.
        var records: [Double] = []
        let envBody = placementRotate(envWind, rotationDeg: placement.rotationDeg, inverse: true)
        if envBody.length > 0.01 {
            records += [0, 0, 0, envBody.unit.x, envBody.unit.y, envBody.unit.z, envBody.length, 0]
        }
        for src in sources {
            let dBody = placementRotate(src.direction, rotationDeg: placement.rotationDeg, inverse: true)
            let cBody = placementRotate(src.center - placement.position,
                                        rotationDeg: placement.rotationDeg, inverse: true) *
                        (1.0 / max(placement.scale, 1e-6))
            records += [cBody.x, cBody.y, cBody.z, dBody.x, dBody.y, dBody.z, src.speed, src.radius / max(placement.scale, 1e-6)]
        }
        if records.isEmpty {
            runStatus = "Level 3 needs airflow: environment speed is zero and there are no sources."
            return
        }

        isRunning = true
        progressFraction = 0
        progressResidual = 0
        LBMProgressBox.shared.reset()
        clearLiveDisplay()
        liveActive = true
        liveStep = 0
        liveStepsTotal = steps
        liveResidual = 0
        liveLift = 0
        liveDrag = 0
        liveMaxVelocity = 0
        runStatus = "Running LBM CFD live (\(preset.label) \(preset.dims.0)×\(preset.dims.1)×\(preset.dims.2), \(steps) steps) — flow lines show the solver's own field…"
        let axes = windAxes(w)
        let windDir = w.length > 1e-9 ? w.unit : Vec3(x: 1, y: 0, z: 0)
        let windSpeed = w.length

        DispatchQueue.global(qos: .userInitiated).async { [weak self] in
            guard let self = self else { return }
            let sessionId = Core.lbmLiveStart(
                handle: handle, preset: preset, domain: domain,
                rho: atm[0], dynamicViscosityMu: mu,
                refArea: ra.value, steps: steps, records: records)
            guard sessionId >= 0, let dimsBox = Core.lbmLiveDims(id: sessionId) else {
                let error = Core.lastError
                if sessionId >= 0 {
                    // Started but unusable: cancel and join so no solver
                    // thread or session leaks.
                    Core.lbmLiveCancel(id: sessionId)
                    _ = Core.lbmLiveFinish(id: sessionId, triangleCount: 0)
                }
                DispatchQueue.main.async {
                    self.isRunning = false
                    self.runningLevel = 0
                    self.clearLiveDisplay()
                    self.runStatus = "LBM failed to start. \(error)"
                }
                return
            }
            let dims = dimsBox.dims
            let box = dimsBox.box
            DispatchQueue.main.async {
                self.liveSessionId = sessionId
                self.liveBox = box
                if self.liveCancelRequested {
                    // Cancel was pressed before the session id landed.
                    Core.lbmLiveCancel(id: sessionId)
                }
            }

            // Snapshot poll loop (~15 Hz). Each publish updates the
            // renderer store and the live readouts from the SAME info
            // block, so picture and numbers always describe one solver
            // state. The final snapshot is kept for the FINAL field.
            var field: [Float] = []
            var solid: [UInt8] = []
            var lastInfo = LiveSnapshotInfo()
            var lastField: [Float] = []
            var lastSolid: [UInt8] = []
            var lastPublishedSeq: Int? = nil
            while true {
                guard let info = Core.lbmLiveSnapshot2(id: sessionId,
                                                       dims: dims,
                                                       field: &field,
                                                       solid: &solid) else {
                    break
                }
                lastInfo = info
                lastField = field
                lastSolid = solid
                // Unchanged publish (e.g. while paused): the field on
                // screen is already this exact snapshot; skip the
                // republish and slice rebuild. Terminal states always
                // publish so the final field/readouts land.
                if info.seq == lastPublishedSeq && !info.isTerminal {
                    Thread.sleep(forTimeInterval: 1.0 / 15.0)
                    continue
                }
                lastPublishedSeq = info.seq
                let snapshotField = field
                let snapshotSolid = solid
                self.liveStore.publish(field: snapshotField,
                                       solid: snapshotSolid, dims: dims,
                                       box: box, info: info, isFinal: false,
                                       windDir: windDir, windSpeed: windSpeed)
                DispatchQueue.main.async {
                    self.liveStep = info.step
                    self.liveStepsTotal = max(info.stepsTotal, 1)
                    self.liveResidual = info.residual
                    self.liveMaxVelocity = info.maxVelocity
                    // Current force on the CAPTURED wind axes, scaled
                    // like the final result (placement scale^2).
                    let f = info.force * scale2
                    self.liveLift = f.dot(axes.lift)
                    self.liveDrag = f.dot(axes.drag)
                    self.progressFraction = info.stepsTotal > 0
                        ? Double(info.step) / Double(info.stepsTotal) : 0
                    self.progressResidual = info.residual
                    self.rebuildLiveSlice()
                }
                if info.isTerminal { break }
                Thread.sleep(forTimeInterval: 1.0 / 15.0)
            }

            // Join the solver thread and collect final outputs. The
            // session id is invalid after this call, so stop handing it
            // to pause/cancel first (they guard on liveSessionId >= 0).
            self.liveSessionId = -1
            let out = Core.lbmLiveFinish(id: sessionId, triangleCount: tc)
            let finalState = lastInfo.state
            let finalField = lastField
            let finalSolid = lastSolid
            let finalInfo = lastInfo
            DispatchQueue.main.async {
                self.isRunning = false
                self.runningLevel = 0
                self.liveSessionId = -1
                let wasCancelled = self.liveCancelRequested || finalState == 3
                self.liveActive = false
                self.livePaused = false
                self.liveCancelRequested = false
                self.liveStore.setPaused(false)
                if wasCancelled {
                    // Clean state: no live/final field, no hybrid result.
                    // Previous results stay, marked stale (as before).
                    self.clearLiveDisplay()
                    self.runStatus = "LBM run cancelled at step \(finalInfo.step) of \(finalInfo.stepsTotal). Previous results kept and marked stale."
                    self.resultsStale = self.results != nil
                    self.bumpLines()
                    return
                }
                if !out.ok && finalState != 4 {
                    self.clearLiveDisplay()
                    self.runStatus = "LBM failed. \(Core.lastError)"
                    return
                }
                let speed = w.length
                let q = 0.5 * atm[0] * speed * speed
                var r = self.decompose(force: out.force * scale2,
                                       moment: out.moment * scale2 * capturedScale,
                                       wind: w, atm: atm, q: q,
                                       refArea: ra.value, refLength: rl.value)
                r.solverLabel = "Level 3 — Lattice-Boltzmann D3Q19 CFD (\(preset.label) grid, live view)"
                r.assumptions = "Weakly compressible Navier-Stokes via D3Q19 lattice-Boltzmann (BGK + Smagorinsky LES), immersed-boundary bounce-back on a Cartesian grid. Not RANS k-omega/SST. All airflow sources act spatially and interact in the flow field; placement rotation is applied to wind/source directions. Domain \(fmt(domain.x, 2))×\(fmt(domain.y, 2))×\(fmt(domain.z, 2)) m centred on the mesh centroid; \(steps) steps. The live/final flow-line and slice views and the streamline field use the solver's downsampled snapshot grid (\(dims.0)×\(dims.1)×\(dims.2)); forces and Cp are the solver's full-grid outputs."
                r.coefficientProvenance = "Cl/Cd from LBM force projected on effective-wind axes; reference area: \(ra.provenance); reference length: \(rl.provenance)."
                r.diagnostics = [
                    "Effective wind (\(fmt(w.x, 2)), \(fmt(w.y, 2)), \(fmt(w.z, 2))) m/s, |V| = \(fmt(speed, 2)) m/s",
                    summary,
                    "Steps done: \(fmt(out.diag[0], 0)), residual \(fmt(out.diag[1], 4))",
                    "Max velocity \(fmt(out.diag[4], 2)) m/s, solid cells \(fmt(out.diag[6], 0)), mean density \(fmt(out.diag[7], 4))",
                    "Grid \(preset.dims.0)×\(preset.dims.1)×\(preset.dims.2) = \(preset.cellCount) cells; live snapshot grid \(dims.0)×\(dims.1)×\(dims.2)",
                ]
                if out.diag[5] != 0 || finalState == 4 {
                    r.warning = "The LBM run diverged (core flag set). Treat these numbers as unreliable: reduce speed, use a finer grid, or check the mesh is watertight."
                } else {
                    r.warning = validity
                }
                self.results = r
                self.resultsStale = self.inputGeneration != generation
                // Streamline/scalar field = final snapshot (downsampled).
                // Box is centred on the mesh centroid in the object frame.
                self.field = finalField
                self.fieldDims = dims
                self.fieldDomain = Vec3(x: box[3] - box[0],
                                        y: box[4] - box[1],
                                        z: box[5] - box[2])
                self.fieldCenter = Vec3(x: (box[0] + box[3]) / 2,
                                        y: (box[1] + box[4]) / 2,
                                        z: (box[2] + box[5]) / 2)
                self.hasField = !finalField.isEmpty
                if out.cp.count == tc && tc > 0 {
                    self.triCp = out.cp
                    self.sampleFieldScalars()
                    self.scalarSourceLabel = "Per-triangle Cp sampled from LBM near-surface pressure at the current configuration; velocity/pressure sampled from the final LBM snapshot field."
                } else {
                    self.triCp = []; self.triSpeed = []; self.triPressure = []
                    self.scalarLabel = "LBM field available for streamlines; no per-triangle Cp returned."
                }
                self.rebuildVertexColors()
                self.lineVersion += 1
                self.progressFraction = 1
                // Keep flowing through the FINAL snapshot, labelled as
                // such. If inputs changed mid-run the results are stale
                // and the final field is not shown as current either.
                if self.resultsStale {
                    self.clearLiveDisplay()
                    self.runStatus = "Level 3 complete, but inputs changed during the run — results are STALE."
                } else {
                    self.liveStore.publish(field: finalField,
                                           solid: finalSolid, dims: dims,
                                           box: box, info: finalInfo,
                                           isFinal: true,
                                           windDir: windDir,
                                           windSpeed: windSpeed)
                    self.liveFinal = true
                    self.liveMaxVelocity = finalInfo.maxVelocity
                    self.rebuildLiveSlice()
                    self.runStatus = "Level 3 complete. Viewport shows the FINAL field."
                }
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
    /// World-frame resultant: gravity and point forces are world-frame;
    /// the aero force/moment are body-frame and rotated by placement.
    var resultantForce: Vec3 {
        var total = gravityForce
        for pf in pointForces { total = total + pf.force }
        if let r = results {
            total = total + placementRotate(r.force, rotationDeg: placement.rotationDeg, inverse: false)
        }
        return total
    }
    var resultantMomentAboutCentroid: Vec3 {
        let c = worldCentroid
        var total = results.map {
            placementRotate($0.moment, rotationDeg: placement.rotationDeg, inverse: false)
        } ?? .zero
        for pf in pointForces {
            total = total + (pf.position - c).cross(pf.force)
        }
        return total
    }

    /// Copy wing area (at effective scale) and Forces-panel mass into
    /// the fly check, which otherwise uses its own independent inputs.
    func syncFlyFromWing() {
        flyInputs.wingArea = scaledWing.area
        flyInputs.massKg = massKg
        markStale(results: false, sweeps: false, fly: true)
    }

    // MARK: Sweeps (core aero_sweep: exact graph data path)

    func runSweeps() {
        guard !isRunning else { return }
        isRunning = true
        sweepStatus = "Running AoA and speed sweeps at the current effective wind…"
        let wingCopy = scaledWing
        let atm = atmosphere
        let baseWind = wind
        let wa = windInfo
        let generation = inputGeneration
        DispatchQueue.global(qos: .userInitiated).async { [weak self] in
            guard let self = self else { return }
            // AoA sweep: offsets -9...+11 deg about the CURRENT effective
            // wind, plotted at absolute effective AoA. Aiming a source away
            // shifts/flips this curve; it is never the stored headwind curve.
            let offsets = stride(from: -9.0, through: 11.0, by: 1.0).map { $0 }
            let aoaRows = Core.sweep(wing: wingCopy, rho: atm[0], mu: atm[3],
                                     baseWind: baseWind, mode: 0, xs: offsets)
            var aoa: [SweepPoint] = []
            var invalid = 0
            for row in aoaRows {
                if row[1].isNaN { invalid += 1; continue }
                aoa.append(SweepPoint(x: wa[1] + row[0], cl: row[1], cd: row[2],
                                      liftDrag: row[3], lift: row[4], drag: row[5], q: row[6]))
            }
            let speeds = stride(from: 5.0, through: 60.0, by: 2.5).map { $0 }
            let speedRows = Core.sweep(wing: wingCopy, rho: atm[0], mu: atm[3],
                                       baseWind: baseWind, mode: 1, xs: speeds)
            var speed: [SweepPoint] = []
            for row in speedRows {
                if row[1].isNaN { invalid += 1; continue }
                speed.append(SweepPoint(x: row[0], cl: row[1], cd: row[2],
                                        liftDrag: row[3], lift: row[4], drag: row[5], q: row[6]))
            }
            DispatchQueue.main.async {
                self.isRunning = false
                self.runningLevel = 0
                self.aoaSweep = aoa
                self.speedSweep = speed
                self.sweepsStale = self.inputGeneration != generation
                self.sweepStatus = (self.sweepsStale ? "STALE — inputs changed during sweep. " : "") + ( aoa.isEmpty && speed.isEmpty
                    ? "Sweep failed: \(Core.lastError)"
                    : "Sweeps at effective wind \(fmt(baseWind.length, 1)) m/s, AoA \(fmt(wa[1], 1))°, sideslip \(fmt(wa[2], 1))°: \(aoa.count) AoA points, \(speed.count) speed points" +
                      (invalid > 0 ? ", \(invalid) invalid point(s) omitted (solver refused that configuration)." : "."))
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
        // Speed is the EFFECTIVE wind speed (sources + placement included),
        // so aiming airflow away changes the verdict inputs too.
        flyResult = Core.fly(inputs: flyInputs, rho: atm[0],
                             speed: wind.length, cl: cl, cd: cd)
        flyStale = false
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
        resultsStale = p.lastResults != nil  // restored, not recomputed
        flyResult = nil; aoaSweep = []; speedSweep = []
        sweepsStale = false; flyStale = false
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
            lines.append("results stale (inputs changed since run),\(resultsStale ? "YES" : "no")")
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
            lines.append("sweeps stale (inputs changed since sweep),\(sweepsStale ? "YES" : "no")")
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
        text.append("  environment wind \(fmt(environment.speed, 2)) m/s, AoA \(fmt(environment.aoaDeg, 2)) deg, yaw \(fmt(environment.yawDeg, 2)) deg")
        text.append("  effective wind (\(fmt(wind.x, 2)), \(fmt(wind.y, 2)), \(fmt(wind.z, 2))) m/s, |V| \(fmt(wind.length, 2)) m/s, effective AoA \(fmt(windInfo[1], 1)) deg, sideslip \(fmt(windInfo[2], 1)) deg")
        text.append("  " + sourceSummary(weights: sourceWeights))
        if resultsStale { text.append("  NOTE: results below are STALE (inputs changed since the run).") }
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
            if flyStale { text.append("NOTE: fly verdict below is STALE (inputs changed since the check).") }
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
