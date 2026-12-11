import SwiftUI
import UIKit
import UniformTypeIdentifiers

// Model file types declared in Info.plist (UTImportedTypeDeclarations).
extension UTType {
    static var stlModel: UTType { UTType(importedAs: "com.user.aerolab.stl") }
    static var objModel: UTType { UTType(importedAs: "com.user.aerolab.obj") }
    static var plyModel: UTType { UTType(importedAs: "com.user.aerolab.ply") }
    static var threeMFModel: UTType { UTType(importedAs: "com.user.aerolab.3mf") }
}

// MARK: - Shared controls

private let numberFormatter: NumberFormatter = {
    let f = NumberFormatter()
    f.numberStyle = .decimal
    f.usesSignificantDigits = true
    f.maximumSignificantDigits = 6
    f.minimumSignificantDigits = 1
    f.usesGroupingSeparator = false
    return f
}()

/// Exact numeric entry: label, text field, unit. Respects Dynamic Type.
struct NumField: View {
    var label: String
    @Binding var value: Double
    var unit: String = ""
    var body: some View {
        HStack {
            Text(label)
            Spacer()
            TextField(label, value: $value, formatter: numberFormatter)
                .keyboardType(.numbersAndPunctuation)
                .multilineTextAlignment(.trailing)
                .frame(width: 110)
                .textFieldStyle(.roundedBorder)
            if !unit.isEmpty {
                Text(unit).foregroundStyle(.secondary).frame(width: 52, alignment: .leading)
            }
        }
    }
}

struct Vec3Field: View {
    var label: String
    @Binding var value: Vec3
    var unit: String = ""
    // Per-axis labels in the core frame (+X aft, +Y up, +Z starboard);
    // callers pass e.g. ["X (roll)", "Y (yaw)", "Z (pitch)"] for rotations.
    var axisLabels: [String] = ["X (aft)", "Y (up)", "Z (starboard)"]
    var body: some View {
        VStack(alignment: .leading, spacing: 6) {
            Text(label).font(.subheadline.weight(.semibold))
            NumField(label: axisLabels[0], value: $value.x, unit: unit)
            NumField(label: axisLabels[1], value: $value.y, unit: unit)
            NumField(label: axisLabels[2], value: $value.z, unit: unit)
        }
    }
}

struct InfoRow: View {
    var label: String
    var value: String
    var body: some View {
        HStack(alignment: .firstTextBaseline) {
            Text(label).foregroundStyle(.secondary)
            Spacer()
            Text(value).fontWeight(.medium).multilineTextAlignment(.trailing)
        }
    }
}

struct NoteText: View {
    var text: String
    var body: some View {
        Text(text).font(.footnote).foregroundStyle(.secondary)
            .fixedSize(horizontal: false, vertical: true)
    }
}

// MARK: - Main layout

struct ContentView: View {
    @EnvironmentObject var state: AppState
    @State private var showInspector: Bool = true

    var body: some View {
        NavigationSplitView {
            List(PanelSection.allCases, selection: Binding<PanelSection?>(
                get: { state.section },
                set: { if let v = $0 { state.section = v } })) { section in
                Label(section.rawValue, systemImage: section.symbol)
                    .tag(section)
            }
            .navigationTitle("AeroLab")
            .navigationSplitViewColumnWidth(min: 190, ideal: 220, max: 280)
        } detail: {
            GeometryReader { geo in
                if geo.size.width >= 760 {
                    HStack(spacing: 0) {
                        viewport
                        if showInspector {
                            Divider()
                            inspector.frame(width: 380)
                        }
                    }
                } else {
                    VStack(spacing: 0) {
                        viewport.frame(height: geo.size.height * 0.42)
                        Divider()
                        inspector
                    }
                }
            }
            .navigationTitle(state.section.rawValue)
            .navigationBarTitleDisplayMode(.inline)
            // Any solver-input change marks existing outputs stale.
            .onChange(of: state.environment) { _ in state.markStale() }
            .onChange(of: state.wing) { _ in state.markStale(fly: false) }
            .onChange(of: state.solver) { _ in state.markStale(sweeps: false, fly: false) }
            .onChange(of: state.sources) { old, new in
                // Renaming a source is a label change, not physics.
                var a = old, b = new
                for i in a.indices { a[i].name = "" }
                for i in b.indices where i < a.count { b[i].name = "" }
                if a != b { state.markStale() }
            }
            .onChange(of: state.placement) { _ in state.markStale() }
            .onChange(of: state.flyInputs) { _ in state.markStale(results: false, sweeps: false) }
            .toolbar {
                // Numeric fields commit on editing-end; Done forces the
                // commit so Run never uses the previous value.
                ToolbarItemGroup(placement: .keyboard) {
                    Spacer()
                    Button("Done") {
                        UIApplication.shared.sendAction(
                            #selector(UIResponder.resignFirstResponder),
                            to: nil, from: nil, for: nil)
                    }
                }
                ToolbarItem(placement: .navigationBarTrailing) {
                    Button {
                        showInspector.toggle()
                    } label: {
                        Label(showInspector ? "Hide Panel" : "Show Panel",
                              systemImage: "sidebar.right")
                    }
                }
            }
        }
    }

    private var viewport: some View {
        ZStack(alignment: .topLeading) {
            MetalViewport(state: state)
                .ignoresSafeArea(edges: [.bottom, .trailing])
            VStack(alignment: .leading, spacing: 8) {
                viewBar
                Spacer()
                legend
            }
            .padding(10)
            if state.isRunning && state.runningLevel == 3 && state.liveActive {
                VStack {
                    Spacer()
                    LiveRunBanner(state: state)
                }
                .padding(10)
            } else if state.isRunning {
                VStack {
                    Spacer()
                    runBanner
                }
                .padding(10)
            } else if state.liveFinal {
                VStack {
                    Spacer()
                    LiveFinalBanner(state: state)
                }
                .padding(10)
            }
        }
    }

    private var viewBar: some View {
        HStack(spacing: 8) {
            ForEach(["Iso", "Front", "Side", "Top", "Rear"], id: \.self) { name in
                Button(name) { state.setStandardView(name) }
                    .buttonStyle(.bordered)
                    .controlSize(.small)
            }
            Button("Fit") { state.fitCamera() }
                .buttonStyle(.bordered)
                .controlSize(.small)
            Toggle("Wireframe", isOn: $state.wireframe)
                .toggleStyle(.button)
                .controlSize(.small)
            Toggle("Streamlines", isOn: $state.showStreamlines)
                .toggleStyle(.button)
                .controlSize(.small)
                .onChange(of: state.showStreamlines) { _ in state.bumpLines() }
        }
        .padding(6)
        .background(.regularMaterial, in: RoundedRectangle(cornerRadius: 10))
    }

    private var legend: some View {
        VStack(alignment: .leading, spacing: 6) {
            Picker("Colour", selection: Binding(
                get: { state.colorMode },
                set: { state.setColorMode($0) })) {
                ForEach(ColorMode.allCases) { mode in
                    Text(mode.label).tag(mode)
                }
            }
            .pickerStyle(.segmented)
            .frame(width: 320)
            if state.colorMode != .solid && state.scalarMax > state.scalarMin {
                LinearGradient(
                    colors: (0...4).map { i in
                        let c = colorMap(Double(i) / 4.0)
                        return Color(red: c.0, green: c.1, blue: c.2)
                    },
                    startPoint: .leading, endPoint: .trailing)
                    .frame(width: 320, height: 14)
                    .clipShape(RoundedRectangle(cornerRadius: 4))
                HStack {
                    Text(fmt(state.scalarMin))
                    Spacer()
                    Text(state.colorMode.unit).foregroundStyle(.secondary)
                    Spacer()
                    Text(fmt(state.scalarMax))
                }
                .font(.footnote.monospacedDigit())
                .frame(width: 320)
            }
            Text(state.resultsStale && state.colorMode != .solid
                 ? "STALE colour field — inputs changed since this run."
                 : state.scalarLabel)
                .font(.footnote)
                .frame(width: 320, alignment: .leading)
                .fixedSize(horizontal: false, vertical: true)
            Text("Drag / Pencil: orbit · two fingers: pan · pinch: zoom. Axes: X aft (red), Y up (green), Z starboard/span (blue). Cyan arrow: wind. Magenta: aero force, white: gravity (down, -Y), yellow: resultant.")
                .font(.footnote)
                .foregroundStyle(.secondary)
                .frame(width: 320, alignment: .leading)
                .fixedSize(horizontal: false, vertical: true)
        }
        .padding(8)
        .background(.regularMaterial, in: RoundedRectangle(cornerRadius: 10))
    }

    private var runBanner: some View {
        HStack(spacing: 12) {
            ProgressView(value: state.runningLevel == 3 ? state.progressFraction : nil)
                .frame(width: 160)
            VStack(alignment: .leading) {
                Text(state.runStatus).font(.subheadline.weight(.semibold))
                if state.runningLevel == 3 {
                    Text("\(Int(state.progressFraction * 100))% · residual \(fmt(state.progressResidual, 4))")
                        .font(.footnote.monospacedDigit())
                }
            }
            Spacer()
            if state.runningLevel == 3 {
                Button("Cancel", role: .destructive) { state.cancelRun() }
                    .buttonStyle(.bordered)
            }
        }
        .padding(10)
        .background(.regularMaterial, in: RoundedRectangle(cornerRadius: 12))
    }

    @ViewBuilder
    private var inspector: some View {
        ScrollView {
            VStack(alignment: .leading, spacing: 16) {
                switch state.section {
                case .model: ModelPanel()
                case .environment: EnvironmentPanel()
                case .sources: SourcesPanel()
                case .forces: ForcesPanel()
                case .solver: SolverPanel()
                case .results: ResultsPanel()
                case .graphs: GraphsPanel()
                case .fly: FlyPanel()
                case .learn: LearnPanel()
                case .projects: ProjectsPanel()
                }
            }
            .padding(16)
            .frame(maxWidth: .infinity, alignment: .leading)
        }
    }
}
