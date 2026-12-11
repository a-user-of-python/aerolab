import SwiftUI
import UniformTypeIdentifiers

// MARK: - Model

struct ModelPanel: View {
    @EnvironmentObject var state: AppState
    @State private var showImporter = false
    @State private var renameTarget: ModelLibraryEntry? = nil
    @State private var renameText: String = ""

    private let samples: [(kind: String, label: String)] = [
        ("wing", "Wing (tapered NACA 0012)"),
        ("aircraft", "Aircraft (wing + fuselage + tail)"),
        ("airfoil", "Airfoil (extruded NACA 0012)"),
        ("sphere", "Sphere"),
        ("cylinder", "Cylinder"),
        ("cube", "Cube"),
    ]

    var body: some View {
        VStack(alignment: .leading, spacing: 16) {
            Text("Model").font(.title2.weight(.bold))
            InfoRow(label: "Current", value: state.meshName)
            if let error = state.meshError {
                Text(error).foregroundStyle(.red).font(.footnote)
                    .fixedSize(horizontal: false, vertical: true)
            }

            Button {
                showImporter = true
            } label: {
                Label("Import from Files (STL / OBJ / PLY / 3MF)", systemImage: "square.and.arrow.down")
            }
            .buttonStyle(.borderedProminent)
            .disabled(state.isRunning)
            .fileImporter(isPresented: $showImporter,
                          allowedContentTypes: [.stlModel, .objModel, .plyModel, .threeMFModel],
                          allowsMultipleSelection: false) { result in
                switch result {
                case .success(let urls):
                    if let url = urls.first { state.importMesh(url: url) }
                case .failure(let error):
                    state.meshError = "Import from Files failed: \(error.localizedDescription)"
                }
            }
            NoteText(text: "STEP import is not supported: STEP is a CAD B-rep format and AeroLab's core works on surface meshes. Export an STL/OBJ/PLY/3MF mesh from your CAD tool instead. Units are assumed to be metres.")

            Divider()
            HStack {
                Text("Model Library").font(.headline)
                Spacer()
                Button {
                    state.refreshLibrary()
                } label: {
                    Label("Refresh", systemImage: "arrow.clockwise")
                }
                .buttonStyle(.bordered)
            }
            NoteText(text: "Files in the Models folder (Files app > On My iPad > AeroLab > Models). Drop STL/OBJ/PLY/3MF files in there, then tap one here to load it. Imports from the button above are copied into the same folder.")
            if state.libraryEntries.isEmpty {
                NoteText(text: "The Models folder is empty. Open the Files app, go to On My iPad > AeroLab > Models, and copy a .stl, .obj, .ply or .3mf file in — then come back here and tap Refresh.")
            } else {
                ForEach(state.libraryEntries) { entry in
                    HStack(alignment: .center, spacing: 12) {
                        Button {
                            state.loadLibraryEntry(entry)
                        } label: {
                            VStack(alignment: .leading, spacing: 2) {
                                Text(entry.name).font(.body.weight(.medium))
                                    .multilineTextAlignment(.leading)
                                Text(libraryDetail(entry))
                                    .font(.footnote).foregroundStyle(.secondary)
                            }
                            .frame(maxWidth: .infinity, alignment: .leading)
                            .contentShape(Rectangle())
                        }
                        .buttonStyle(.plain)
                        .disabled(state.isRunning)
                        Button {
                            renameText = String(entry.name.dropLast(entry.format.count + 1))
                            renameTarget = entry
                        } label: {
                            Image(systemName: "pencil")
                        }
                        .buttonStyle(.bordered)
                        .accessibilityLabel("Rename \(entry.name)")
                        Button(role: .destructive) {
                            state.deleteLibraryEntry(entry)
                        } label: {
                            Image(systemName: "trash")
                        }
                        .buttonStyle(.bordered)
                        .accessibilityLabel("Delete \(entry.name)")
                    }
                    .padding(.vertical, 4)
                }
            }
            if !state.libraryStatus.isEmpty {
                NoteText(text: state.libraryStatus)
            }

            Divider()
            Text("Built-in samples").font(.headline)
            NumField(label: "Sample scale", value: $state.sampleScale, unit: "m")
                .onChange(of: state.sampleScale) { newScale in
                    if state.meshKind == "sample" && newScale > 0 && !state.isRunning {
                        state.loadSample(kind: state.sampleKind, scale: newScale)
                    }
                }
            ForEach(Array(samples.enumerated()), id: \.offset) { pair in
                let sample = pair.element
                Button(sample.label) {
                    state.loadSample(kind: sample.kind, scale: state.sampleScale)
                }
                .buttonStyle(.bordered)
                .disabled(state.isRunning)
            }

            if let s = state.stats {
                Divider()
                Text("Mesh statistics").font(.headline)
                InfoRow(label: "Vertices", value: "\(s.vertexCount)")
                InfoRow(label: "Triangles", value: "\(s.triangleCount)")
                InfoRow(label: "Components", value: "\(s.components)")
                InfoRow(label: "Bounding box (x aft × y up × z span)", value: "\(fmt(s.size.x, 3)) × \(fmt(s.size.y, 3)) × \(fmt(s.size.z, 3)) m")
                InfoRow(label: "Min corner", value: "(\(fmt(s.minB.x)), \(fmt(s.minB.y)), \(fmt(s.minB.z)))")
                InfoRow(label: "Max corner", value: "(\(fmt(s.maxB.x)), \(fmt(s.maxB.y)), \(fmt(s.maxB.z)))")
                InfoRow(label: "Centroid", value: "(\(fmt(s.centroid.x)), \(fmt(s.centroid.y)), \(fmt(s.centroid.z))) m")
                InfoRow(label: "Surface area", value: "\(fmt(s.surfaceArea)) m²")
                InfoRow(label: "Volume (signed)", value: s.volume == 0 ? "open mesh" : "\(fmt(s.volume)) m³")
                InfoRow(label: "Watertight", value: s.watertight ? "Yes" : "No")
                InfoRow(label: "Degenerate triangles", value: "\(s.degenerateTris)")
                InfoRow(label: "Non-manifold edges", value: "\(s.nonmanifoldEdges)")
                InfoRow(label: "Boundary edges", value: "\(s.boundaryEdges)")
                if !s.watertight {
                    NoteText(text: "This mesh is not watertight. The panel method still runs, but LBM solid detection and volume are less reliable. Closing holes in a mesh tool usually improves results.")
                }
            }

            Divider()
            Text("Placement").font(.headline)
            NoteText(text: "Placement feeds the solvers: rotation turns the model relative to the wind (the wind is rotated into the body frame), scale scales reference area/forces, and position changes how strongly each airflow source reaches the model. Rotation axes: X roll (about the aft axis, + = starboard wing down), Y yaw (about the up axis, + = nose toward starboard), Z pitch (about the span axis, + = nose down).")
            Vec3Field(label: "Position", value: $state.placement.position, unit: "m")
            Vec3Field(label: "Rotation (Euler XYZ)", value: $state.placement.rotationDeg, unit: "°",
                      axisLabels: ["X (roll)", "Y (yaw)", "Z (pitch)"])
            NumField(label: "Scale", value: $state.placement.scale, unit: "×")
            Button("Reset placement") { state.placement = Placement() }
                .buttonStyle(.bordered)

            Divider()
            Text("Camera (exact)").font(.headline)
            NoteText(text: "Azimuth is the eye position in the XZ plane: 0° behind the tail (+X, Rear), 90° to starboard (+Z, Side), 180° ahead of the nose (-X, Front). Elevation is above that plane toward +Y; 89° is the Top view.")
            NumField(label: "Azimuth", value: $state.camera.azimuthDeg, unit: "°")
            NumField(label: "Elevation", value: $state.camera.elevationDeg, unit: "°")
            NumField(label: "Distance", value: $state.camera.distance, unit: "m")
            Vec3Field(label: "Target", value: $state.camera.target, unit: "m")
        }
        .onAppear { state.refreshLibrary() }
        .alert("Rename model file", isPresented: Binding(
            get: { renameTarget != nil },
            set: { if !$0 { renameTarget = nil } })) {
            TextField("File name", text: $renameText)
            Button("Rename") {
                if let target = renameTarget {
                    state.renameLibraryEntry(target, to: renameText)
                }
                renameTarget = nil
            }
            Button("Cancel", role: .cancel) { renameTarget = nil }
        } message: {
            Text("The .\(renameTarget?.format ?? "") extension is kept.")
        }
    }

    private func libraryDetail(_ entry: ModelLibraryEntry) -> String {
        let size = ByteCountFormatter.string(fromByteCount: entry.sizeBytes,
                                             countStyle: .file)
        if let modified = entry.modified {
            let date = modified.formatted(date: .abbreviated, time: .shortened)
            return "\(entry.format.uppercased()) · \(size) · \(date)"
        }
        return "\(entry.format.uppercased()) · \(size)"
    }
}

// MARK: - Environment

struct EnvironmentPanel: View {
    @EnvironmentObject var state: AppState

    var body: some View {
        VStack(alignment: .leading, spacing: 16) {
            Text("Environment").font(.title2.weight(.bold))
            Toggle("ISA standard atmosphere", isOn: $state.environment.useISA)
            if state.environment.useISA {
                NumField(label: "Altitude", value: $state.environment.altitudeM, unit: "m")
                HStack(spacing: 8) {
                    ForEach([0.0, 1000, 3000, 6000, 10000], id: \.self) { alt in
                        Button("\(Int(alt)) m") { state.environment.altitudeM = alt }
                            .buttonStyle(.bordered).controlSize(.small)
                    }
                }
            } else {
                NumField(label: "Density rho", value: $state.environment.rho, unit: "kg/m³")
                NumField(label: "Temperature", value: $state.environment.temperatureK, unit: "K")
                NumField(label: "Pressure", value: $state.environment.pressurePa, unit: "Pa")
                NumField(label: "Viscosity mu", value: $state.environment.mu, unit: "Pa·s")
            }

            let atm = state.atmosphere
            Divider()
            Text("Air properties").font(.headline)
            InfoRow(label: "Density rho", value: "\(fmt(atm[0], 4)) kg/m³")
            InfoRow(label: "Temperature", value: "\(fmt(atm[1], 2)) K")
            InfoRow(label: "Pressure", value: "\(fmt(atm[2], 0)) Pa")
            InfoRow(label: "Viscosity mu", value: "\(fmt(atm[3], 6)) Pa·s")
            InfoRow(label: "Speed of sound", value: "\(fmt(atm[4], 1)) m/s")
            InfoRow(label: "Kinematic viscosity", value: "\(fmt(atm[5], 6)) m²/s")

            Divider()
            Text("Wind").font(.headline)
            NumField(label: "Speed", value: $state.environment.speed, unit: "m/s")
            Slider(value: $state.environment.speed, in: 0...80)
            NumField(label: "Angle of attack", value: $state.environment.aoaDeg, unit: "°")
            Slider(value: $state.environment.aoaDeg, in: -10...25)
            NumField(label: "Yaw / sideslip (+ = wind toward +Z)", value: $state.environment.yawDeg, unit: "°")
            Slider(value: $state.environment.yawDeg, in: -30...30)
            let w = state.wind
            let wa = state.windInfo
            InfoRow(label: "Effective wind (body frame)", value: "(\(fmt(w.x, 2)), \(fmt(w.y, 2)), \(fmt(w.z, 2))) m/s")
            InfoRow(label: "Effective speed / AoA / sideslip", value: "\(fmt(wa[0], 1)) m/s / \(fmt(wa[1], 1))° / \(fmt(wa[2], 1))°")
            InfoRow(label: "Dynamic pressure q", value: "\(fmt(state.dynamicPressure, 2)) Pa")
            InfoRow(label: "Mach (effective)", value: fmt(atm[4] > 0 ? wa[0] / atm[4] : 0))
            if let warning = state.windValidityWarning {
                Text(warning).foregroundStyle(.orange).font(.footnote)
                    .fixedSize(horizontal: false, vertical: true)
            }
            NoteText(text: "Effective wind = environment wind + every airflow source (superposed at the model centre with spatial falloff), rotated by placement. Every solver, graph and the fly check use it. Custom temperature sets Mach only; custom pressure sets the pressure colour-map offset only — neither changes forces (density and viscosity do).")
            NoteText(text: "Convention: +X aft (nose toward -X), +Y up, +Z starboard/span. The wind vector is air velocity relative to the object: at zero AoA/yaw it is (+speed, 0, 0); positive AoA (nose up) gives it a +Y (upward) component, V·(cos AoA, sin AoA, 0) at zero yaw; positive yaw/sideslip gives it a +Z (starboard) component. Imported models should be oriented the same way, in metres.")
                .onChange(of: state.environment) { _ in state.bumpLines() }
        }
    }
}

// MARK: - Airflow sources

struct SourcesPanel: View {
    @EnvironmentObject var state: AppState

    var body: some View {
        VStack(alignment: .leading, spacing: 16) {
            Text("Airflow Sources").font(.title2.weight(.bold))
            NoteText(text: "Fans/jets/propwash added on top of the environment wind. EVERY solver uses them: Level 1/2, sweeps, graphs and the fly check superpose each source at the model centre (weight 1 inside its radius, falling off with distance — shown per source below); Level 3 LBM resolves them spatially in the flow field. Aim a source away or reverse it and every result changes. Radius 0 means a global inlet (full weight everywhere). Direction is where the air flows toward (+X aft, +Y up, +Z starboard): azimuth 0 = +X, 180 = reversed (toward the nose), 90 = crosswind toward +Z; elevation positive toward +Y (up).")
            Button {
                var s = AirSource()
                s.name = "Source \(state.sources.count + 1)"
                state.sources.append(s)
                state.bumpLines()
            } label: {
                Label("Add source", systemImage: "plus.circle")
            }
            .buttonStyle(.borderedProminent)

            ForEach($state.sources) { $source in
                VStack(alignment: .leading, spacing: 8) {
                    HStack {
                        TextField("Name", text: $source.name)
                            .font(.headline)
                        Spacer()
                        Button(role: .destructive) {
                            state.sources.removeAll { $0.id == source.id }
                            state.bumpLines()
                        } label: {
                            Label("Remove", systemImage: "trash")
                        }
                        .buttonStyle(.bordered)
                    }
                    NumField(label: "Azimuth (0 = +X aft, + toward +Z)", value: $source.azimuthDeg, unit: "°")
                    NumField(label: "Elevation (+ toward +Y up)", value: $source.elevationDeg, unit: "°")
                    NumField(label: "Speed", value: $source.speed, unit: "m/s")
                    NumField(label: "Radius (0 = global)", value: $source.radius, unit: "m")
                    Vec3Field(label: "Centre", value: $source.center, unit: "m")
                    let d = source.direction
                    InfoRow(label: "Direction", value: "(\(fmt(d.x, 2)), \(fmt(d.y, 2)), \(fmt(d.z, 2)))")
                    let idx = state.sources.firstIndex(where: { $0.id == source.id }) ?? -1
                    let weight = idx >= 0 && idx < state.sourceWeights.count ? state.sourceWeights[idx] : 0
                    InfoRow(label: "Weight at model", value: fmt(weight, 2) + (weight < 0.01 ? " (too far away to matter)" : ""))
                }
                .padding(10)
                .background(Color.secondary.opacity(0.12),
                            in: RoundedRectangle(cornerRadius: 10))
            }
            if state.sources.isEmpty {
                Text("No extra sources. The global wind from Environment still applies.")
                    .foregroundStyle(.secondary)
            }
        }
    }
}

// MARK: - Forces

struct ForcesPanel: View {
    @EnvironmentObject var state: AppState

    var body: some View {
        VStack(alignment: .leading, spacing: 16) {
            Text("Forces").font(.title2.weight(.bold))
            Toggle("Gravity", isOn: $state.gravityOn)
                .onChange(of: state.gravityOn) { _ in state.bumpLines() }
            NumField(label: "Mass", value: $state.massKg, unit: "kg")
                .onChange(of: state.massKg) { _ in state.bumpLines() }
            InfoRow(label: "Gravity force (down, -Y)",
                    value: "(0, \(fmt(state.gravityForce.y, 2)), 0) N")

            Divider()
            HStack {
                Text("Point forces").font(.headline)
                Spacer()
                Button {
                    var pf = PointForce()
                    pf.name = "Force \(state.pointForces.count + 1)"
                    state.pointForces.append(pf)
                    state.bumpLines()
                } label: {
                    Label("Add", systemImage: "plus.circle")
                }
                .buttonStyle(.bordered)
            }
            NoteText(text: "Thrust, tether, payload weight at a point, etc. These add to the aerodynamic force in the resultant below; they do not change the airflow solve.")
            ForEach($state.pointForces) { $pf in
                VStack(alignment: .leading, spacing: 8) {
                    HStack {
                        TextField("Name", text: $pf.name).font(.headline)
                        Spacer()
                        Button(role: .destructive) {
                            state.pointForces.removeAll { $0.id == pf.id }
                            state.bumpLines()
                        } label: {
                            Label("Remove", systemImage: "trash")
                        }
                        .buttonStyle(.bordered)
                    }
                    Vec3Field(label: "Force", value: $pf.force, unit: "N")
                    Vec3Field(label: "Applied at", value: $pf.position, unit: "m")
                    InfoRow(label: "Magnitude", value: "\(fmt(pf.force.length, 2)) N")
                }
                .padding(10)
                .background(Color.secondary.opacity(0.12),
                            in: RoundedRectangle(cornerRadius: 10))
            }

            Divider()
            Text("Resultant").font(.headline)
            if state.results == nil {
                NoteText(text: "No aerodynamic result yet — the resultant below is gravity + point forces only. Run a solver to include air forces.")
            } else if state.resultsStale {
                Text("STALE aerodynamic component — inputs changed since that solver run. Gravity/point forces below are current; rerun the solver for a current resultant.")
                    .foregroundStyle(.orange).font(.footnote.weight(.semibold))
                    .fixedSize(horizontal: false, vertical: true)
            }
            let r = state.resultantForce
            InfoRow(label: "Resultant force", value: "(\(fmt(r.x, 2)), \(fmt(r.y, 2)), \(fmt(r.z, 2))) N")
            InfoRow(label: "Magnitude", value: "\(fmt(r.length, 2)) N")
            let m = state.resultantMomentAboutCentroid
            InfoRow(label: "Moment about centroid (x roll, y yaw, z pitch)", value: "(\(fmt(m.x, 3)), \(fmt(m.y, 3)), \(fmt(m.z, 3))) N·m")
            if state.massKg > 0 {
                let a = r * (1.0 / state.massKg)
                InfoRow(label: "Acceleration if free", value: "(\(fmt(a.x, 2)), \(fmt(a.y, 2)), \(fmt(a.z, 2))) m/s²")
            }
        }
    }
}
