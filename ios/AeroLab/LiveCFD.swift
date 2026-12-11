import Foundation
import SwiftUI

// MARK: - Live CFD view (v1.4)
//
// While a Level 3 LBM run executes on the core's solver thread, the UI
// pulls downsampled snapshots of the actual solver field at ~15 Hz
// (aero_lbm_live_snapshot2, field + solid mask) and:
//   * draws thin flow lines only: the core particle system
//     (aero_particles_*) advects particles through the latest snapshot
//     and returns each particle's recent path as line segments,
//     coloured by speed. No dots or balls at the line ends. Lines do
//     not fade; each line makes 3 passes through the domain (initial
//     pass + 2 more random upstream respawns, the line breaking at
//     each respawn), then despawns and is replaced by a fresh random
//     particle. Particles cannot enter the solid model.
//   * shows a velocity-magnitude slice plane cut from the same snapshot;
//   * reads out step / residual / current lift & drag from the same
//     publish (info[10]), so numbers and picture can never disagree.
// Pause freezes the solver AND the lines exactly. After finish, lines
// keep flowing through the FINAL snapshot field, labelled FINAL —
// steady advection through real final data, never a fake loop playback.
// Display time is scaled (labelled in the UI); directions and speed
// ratios between lines are exactly the field's.

enum LiveSliceAxis: String, CaseIterable, Identifiable {
    case xy = "XY"
    case xz = "XZ"
    case yz = "YZ"
    var id: String { rawValue }
    /// Axis the slice position moves along.
    var normalLabel: String {
        switch self {
        case .xy: return "Z (span)"
        case .xz: return "Y (up)"
        case .yz: return "X (aft)"
        }
    }
    var planeDescription: String {
        switch self {
        case .xy: return "side profile plane (X aft × Y up)"
        case .xz: return "plan plane (X aft × Z span)"
        case .yz: return "cross-section plane (Z span × Y up)"
        }
    }
}

/// One colour-mapped slice image cut from a snapshot field.
/// bytes is RGBA8, row 0 = top of the plane (max in-plane vertical).
struct LiveSliceImage {
    var bytes: [UInt8] = []
    var width: Int = 0
    var height: Int = 0
    var minSpeed: Double = 0
    var maxSpeed: Double = 0
    var axis: LiveSliceAxis = .xy
    var position: Double = 0.5   // 0...1 along the normal axis
    var version: Int = 0
}

/// Thread-safe holder for the latest snapshot. The poll loop publishes
/// from a background queue; the Metal renderer reads a frame per draw.
/// Arrays are copy-on-write, so handing out a frame is cheap and the
/// renderer can never see a half-written field.
final class LiveFieldStore {
    struct Frame {
        var field: [Float] = []
        var solid: [UInt8] = []         // dims product bytes, 1 = solid
        var dims: (Int, Int, Int) = (0, 0, 0)
        var box: [Double] = []          // minx,miny,minz,maxx,maxy,maxz (m)
        var seq: Int = -1
        var state: Int = 0              // core state code, see LiveSnapshotInfo
        var step: Int = 0
        var maxVelocity: Double = 0
        var isFinal: Bool = false
        var paused: Bool = false
        var windDir: Vec3 = Vec3(x: 1, y: 0, z: 0)  // captured effective wind, body frame
        var windSpeed: Double = 0
        var slice: LiveSliceImage? = nil
        var hasField: Bool {
            dims.0 > 1 && dims.1 > 1 && dims.2 > 1 && box.count == 6
                && field.count >= dims.0 * dims.1 * dims.2 * 4
        }
    }

    private let lock = NSLock()
    private var current: Frame? = nil
    private var sliceVersion: Int = 0

    func publish(field: [Float], solid: [UInt8],
                 dims: (Int, Int, Int), box: [Double],
                 info: LiveSnapshotInfo, isFinal: Bool,
                 windDir: Vec3, windSpeed: Double) {
        lock.lock()
        var f = current ?? Frame()
        f.field = field
        f.solid = solid
        f.dims = dims
        f.box = box
        f.seq = info.seq
        f.state = info.state
        f.step = info.step
        f.maxVelocity = info.maxVelocity
        f.isFinal = isFinal
        f.windDir = windDir
        f.windSpeed = windSpeed
        // Keep the previous slice until AppState cuts a new one from
        // this snapshot (same publish cycle, on the main queue).
        current = f
        lock.unlock()
    }

    func setPaused(_ paused: Bool) {
        lock.lock()
        current?.paused = paused
        lock.unlock()
    }

    func setSlice(_ slice: LiveSliceImage?) {
        lock.lock()
        sliceVersion += 1
        var s = slice
        s?.version = sliceVersion
        current?.slice = s
        lock.unlock()
    }

    func frame() -> Frame? {
        lock.lock()
        defer { lock.unlock() }
        return current
    }

    func clear() {
        lock.lock()
        current = nil
        lock.unlock()
    }
}

// MARK: - AppState live controls

extension AppState {
    /// Headline state for banners: LIVE / PAUSED / FINAL / CANCELLING.
    var liveHeadline: String {
        if liveActive {
            if liveCancelRequested { return "CANCELLING" }
            return livePaused ? "PAUSED — solver and flow lines frozen" : "LIVE CFD"
        }
        if liveFinal { return "FINAL field" }
        return ""
    }

    func toggleLivePause() {
        guard liveActive, liveSessionId >= 0, !liveCancelRequested else { return }
        let target = !livePaused
        livePaused = target
        // Freeze the lines immediately, in the same instant as the core
        // pause request, so motion visibly stops with the button press.
        liveStore.setPaused(target)
        // Core pause blocks until the solver parks between steps, so it
        // goes on a background queue, never the main thread.
        let sessionId = liveSessionId
        DispatchQueue.global(qos: .userInitiated).async {
            Core.lbmLivePause(id: sessionId, pause: target)
        }
        runStatus = target
            ? "Paused at step \(liveStep) of \(liveStepsTotal). Field and flow lines are frozen."
            : "Resumed LBM CFD…"
    }

    /// Cancel the live session (called from cancelRun). Resumes first so
    /// a solver parked in the pause wait still sees the cancel promptly;
    /// the display stays frozen while cancelling.
    func cancelLiveSession() {
        guard liveActive else { return }
        // Set the flag even if the session id has not landed yet (the
        // start call is on a background queue); runLevel3 checks the
        // flag the moment the id arrives and cancels then.
        liveCancelRequested = true
        if liveSessionId >= 0 {
            Core.lbmLivePause(id: liveSessionId, pause: false)
            Core.lbmLiveCancel(id: liveSessionId)
        }
        runStatus = "Cancelling…"
    }

    /// Drop the live/final display entirely (new mesh, Level 1/2 result,
    /// inputs changed after a final field, or the user hides it). Never
    /// called on a running session except by its own completion path.
    func clearLiveDisplay() {
        liveActive = false
        liveFinal = false
        livePaused = false
        liveCancelRequested = false
        liveSliceMin = 0
        liveSliceMax = 0
        liveStore.clear()
    }

    /// Cut the velocity-magnitude slice from the latest snapshot at the
    /// current axis/position. Values are the snapshot cells' speed
    /// magnitudes; the legend min/max are this slice's actual extrema.
    /// Called on the main queue after each snapshot publish and whenever
    /// the axis/position controls move.
    func rebuildLiveSlice() {
        guard liveSliceEnabled, let frame = liveStore.frame(), frame.hasField else {
            liveStore.setSlice(nil)
            liveSliceMin = 0
            liveSliceMax = 0
            return
        }
        let (nx, ny, nz) = frame.dims
        let axis = liveSliceAxis
        let pos = min(max(liveSlicePosition, 0), 1)
        let width: Int
        let height: Int
        let normalCount: Int
        switch axis {
        case .xy: width = nx; height = ny; normalCount = nz
        case .xz: width = nx; height = nz; normalCount = ny
        case .yz: width = nz; height = ny; normalCount = nx
        }
        let k = min(max(Int((pos * Double(normalCount - 1)).rounded()), 0),
                    normalCount - 1)
        func speedAt(u: Int, v: Int) -> Double {
            let x: Int, y: Int, z: Int
            switch axis {
            case .xy: x = u; y = v; z = k
            case .xz: x = u; y = k; z = v
            case .yz: x = k; y = v; z = u
            }
            let idx = ((z * ny + y) * nx + x) * 4
            guard idx + 2 < frame.field.count else { return 0 }
            let a = Double(frame.field[idx])
            let b = Double(frame.field[idx + 1])
            let c = Double(frame.field[idx + 2])
            return (a * a + b * b + c * c).squareRoot()
        }
        var speeds = [Double](repeating: 0, count: width * height)
        var lo = Double.greatestFiniteMagnitude
        var hi = 0.0
        for v in 0..<height {
            for u in 0..<width {
                let s = speedAt(u: u, v: v)
                speeds[v * width + u] = s
                if s < lo { lo = s }
                if s > hi { hi = s }
            }
        }
        if lo == Double.greatestFiniteMagnitude { lo = 0 }
        let range = hi - lo
        var bytes = [UInt8](repeating: 0, count: width * height * 4)
        for row in 0..<height {
            // Texture row 0 is the top of the plane (largest v).
            let v = height - 1 - row
            for u in 0..<width {
                let s = speeds[v * width + u]
                let t = range > 1e-12 ? (s - lo) / range : 0
                let c = colorMap(t)
                let o = (row * width + u) * 4
                bytes[o] = UInt8(min(max(c.0, 0), 1) * 255)
                bytes[o + 1] = UInt8(min(max(c.1, 0), 1) * 255)
                bytes[o + 2] = UInt8(min(max(c.2, 0), 1) * 255)
                bytes[o + 3] = 255
            }
        }
        var image = LiveSliceImage()
        image.bytes = bytes
        image.width = width
        image.height = height
        image.minSpeed = lo
        image.maxSpeed = hi
        image.axis = axis
        image.position = pos
        liveStore.setSlice(image)
        liveSliceMin = lo
        liveSliceMax = hi
    }
}

// MARK: - Live CFD views

/// Gradient legend shared by the line-speed and slice-speed scales.
/// Both use the same five-stop colour map as the model colouring.
struct LiveSpeedLegend: View {
    var title: String
    var minValue: Double
    var maxValue: Double
    var body: some View {
        VStack(alignment: .leading, spacing: 4) {
            Text(title).font(.subheadline.weight(.semibold))
            LinearGradient(
                colors: (0...4).map { i in
                    let c = colorMap(Double(i) / 4.0)
                    return Color(red: c.0, green: c.1, blue: c.2)
                },
                startPoint: .leading, endPoint: .trailing)
                .frame(height: 14)
                .clipShape(RoundedRectangle(cornerRadius: 4))
            HStack {
                Text(fmt(minValue, 1))
                Spacer()
                Text("speed m/s").foregroundStyle(.secondary)
                Spacer()
                Text(fmt(maxValue, 1))
            }
            .font(.footnote.monospacedDigit())
        }
    }
}

/// Flow-line + slice controls and live readouts. Shown in the Solver
/// panel for Level 3 and usable during a run, while paused, and on the
/// final field. Natural proportions, Dynamic Type throughout.
struct LiveCFDControls: View {
    @ObservedObject var state: AppState

    var body: some View {
        VStack(alignment: .leading, spacing: 12) {
            Text("Live CFD view").font(.headline)
            NoteText(text: "Each thin line is one particle's path through the solver's own snapshot field, coloured by speed — lines only, no dots. Lines do not fade. Each line makes 3 passes through the domain: after a pass it respawns at a random upstream spot (the line breaks there), and after the third pass it despawns and is replaced by a fresh random particle, so the flow never repeats exactly. Particles cannot enter the solid model. The slice plane is cut from the same snapshot. Nothing here is decorative animation.")

            if state.liveActive || state.liveFinal {
                InfoRow(label: "State", value: state.liveHeadline)
                if state.liveActive {
                    InfoRow(label: "Step",
                            value: "\(state.liveStep) of \(state.liveStepsTotal)")
                    InfoRow(label: "Residual", value: fmt(state.liveResidual, 4))
                    InfoRow(label: "Lift now", value: "\(fmt(state.liveLift, 2)) N")
                    InfoRow(label: "Drag now", value: "\(fmt(state.liveDrag, 2)) N")
                }
                InfoRow(label: "Max snapshot speed",
                        value: "\(fmt(state.liveMaxVelocity, 1)) m/s")
            }

            Toggle("Show flow lines", isOn: $state.showLiveParticles)
            VStack(alignment: .leading, spacing: 4) {
                HStack {
                    Text("Flow lines")
                    Spacer()
                    Text("\(Int(state.liveParticleCount))")
                        .font(.body.monospacedDigit())
                }
                Slider(value: $state.liveParticleCount,
                       in: 500...8000, step: 250)
                    .accessibilityLabel("Flow line count")
                    .accessibilityValue("\(Int(state.liveParticleCount)) flow lines")
                    .disabled(!state.showLiveParticles)
            }
            VStack(alignment: .leading, spacing: 4) {
                HStack {
                    Text("Trail length")
                    Spacer()
                    Text("\(Int(state.liveTrailLength)) points")
                        .font(.body.monospacedDigit())
                }
                Slider(value: $state.liveTrailLength,
                       in: 4...64, step: 1)
                    .accessibilityLabel("Trail length")
                    .accessibilityValue("\(Int(state.liveTrailLength)) history points per line")
                    .disabled(!state.showLiveParticles)
                NoteText(text: "History points kept per line: longer trails draw more of each particle's path through the field over time.")
            }
            VStack(alignment: .leading, spacing: 4) {
                HStack {
                    Text("Flow-line time")
                    Spacer()
                    Text("×\(fmt(state.liveTimeScale, 2))")
                        .font(.body.monospacedDigit())
                }
                Slider(value: $state.liveTimeScale, in: 0.01...1.0, step: 0.01)
                    .accessibilityLabel("Flow-line display time scale")
                    .accessibilityValue("times \(fmt(state.liveTimeScale, 2))")
                    .disabled(!state.showLiveParticles)
                NoteText(text: "Display time only, so the flow is watchable: at ×1 lines move at true field speed. Directions and speed ratios between lines are always the solver field's.")
            }
            if state.showLiveParticles && (state.liveActive || state.liveFinal) {
                LiveSpeedLegend(title: "Line colour",
                                minValue: 0,
                                maxValue: state.liveMaxVelocity)
            }

            Toggle("Show velocity slice plane", isOn: $state.liveSliceEnabled)
                .onChange(of: state.liveSliceEnabled) { _ in
                    state.rebuildLiveSlice()
                }
            if state.liveSliceEnabled {
                Picker("Slice plane", selection: $state.liveSliceAxis) {
                    ForEach(LiveSliceAxis.allCases) { axis in
                        Text(axis.rawValue).tag(axis)
                    }
                }
                .pickerStyle(.segmented)
                .onChange(of: state.liveSliceAxis) { _ in
                    state.rebuildLiveSlice()
                }
                VStack(alignment: .leading, spacing: 4) {
                    HStack {
                        Text("Position along \(state.liveSliceAxis.normalLabel)")
                        Spacer()
                        Text(slicePositionText)
                            .font(.body.monospacedDigit())
                    }
                    Slider(value: $state.liveSlicePosition, in: 0...1, step: 0.01)
                        .accessibilityLabel("Slice position along \(state.liveSliceAxis.normalLabel)")
                        .accessibilityValue(slicePositionText)
                        .onChange(of: state.liveSlicePosition) { _ in
                            state.rebuildLiveSlice()
                        }
                }
                NoteText(text: "Velocity magnitude on the \(state.liveSliceAxis.planeDescription), from the latest snapshot cells (GPU-smoothed between cells). Legend range is this slice's actual min/max and updates as the solver runs.")
                if state.liveActive || state.liveFinal {
                    LiveSpeedLegend(title: "Slice colour (\(state.liveSliceAxis.rawValue) plane)",
                                    minValue: state.liveSliceMin,
                                    maxValue: state.liveSliceMax)
                }
            }
        }
    }

    private var slicePositionText: String {
        let box = state.liveBox
        guard box.count == 6 else {
            return "\(Int(state.liveSlicePosition * 100))%"
        }
        let lo: Double
        let hi: Double
        switch state.liveSliceAxis {
        case .xy: lo = box[2]; hi = box[5]
        case .xz: lo = box[1]; hi = box[4]
        case .yz: lo = box[0]; hi = box[3]
        }
        let coord = lo + state.liveSlicePosition * (hi - lo)
        return "\(fmt(coord, 2)) m"
    }
}

/// Viewport banner while a live session runs or is paused.
struct LiveRunBanner: View {
    @ObservedObject var state: AppState

    var body: some View {
        VStack(alignment: .leading, spacing: 8) {
            HStack(spacing: 10) {
                Text(state.liveHeadline)
                    .font(.headline)
                    .foregroundStyle(state.livePaused ? Color.orange : Color.green)
                Spacer()
                Text("step \(state.liveStep)/\(state.liveStepsTotal)")
                    .font(.subheadline.monospacedDigit())
            }
            ProgressView(value: state.liveStepsTotal > 0
                         ? Double(state.liveStep) / Double(state.liveStepsTotal)
                         : 0)
            Text("residual \(fmt(state.liveResidual, 4)) · lift \(fmt(state.liveLift, 2)) N · drag \(fmt(state.liveDrag, 2)) N · max speed \(fmt(state.liveMaxVelocity, 1)) m/s")
                .font(.subheadline.monospacedDigit())
                .fixedSize(horizontal: false, vertical: true)
            Text("Flow lines through the live solver snapshot · flow-line time ×\(fmt(state.liveTimeScale, 2)) (display scale; ratios are the field's)")
                .font(.footnote)
                .foregroundStyle(.secondary)
                .fixedSize(horizontal: false, vertical: true)
            HStack(spacing: 10) {
                Button {
                    state.toggleLivePause()
                } label: {
                    Label(state.livePaused ? "Resume" : "Pause",
                          systemImage: state.livePaused ? "play.fill" : "pause.fill")
                }
                .buttonStyle(.borderedProminent)
                .disabled(state.liveCancelRequested)
                Button(role: .destructive) {
                    state.cancelRun()
                } label: {
                    Label("Cancel", systemImage: "stop.fill")
                }
                .buttonStyle(.bordered)
                .disabled(state.liveCancelRequested)
                Spacer()
            }
        }
        .padding(12)
        .background(.regularMaterial, in: RoundedRectangle(cornerRadius: 12))
    }
}

/// Viewport banner on the finished field. Lines keep flowing
/// through the final snapshot — real steady-field advection, labelled
/// FINAL, not a replay of the run.
struct LiveFinalBanner: View {
    @ObservedObject var state: AppState

    var body: some View {
        VStack(alignment: .leading, spacing: 8) {
            HStack(spacing: 10) {
                Text("FINAL field")
                    .font(.headline)
                Spacer()
                Button("Hide") { state.clearLiveDisplay() }
                    .buttonStyle(.bordered)
                    .controlSize(.small)
            }
            Text("Flow lines are moving through the final solver snapshot (steady field, flow-line time ×\(fmt(state.liveTimeScale, 2))). This is the finished flow field, not a replay. Changing any input hides it as stale.")
                .font(.footnote)
                .foregroundStyle(.secondary)
                .fixedSize(horizontal: false, vertical: true)
        }
        .padding(12)
        .background(.regularMaterial, in: RoundedRectangle(cornerRadius: 12))
    }
}
