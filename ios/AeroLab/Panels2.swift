import SwiftUI
import UniformTypeIdentifiers

// MARK: - Solver

struct SolverPanel: View {
    @EnvironmentObject var state: AppState

    var body: some View {
        VStack(alignment: .leading, spacing: 16) {
            Text("Solver").font(.title2.weight(.bold))
            Picker("Level", selection: $state.solver.level) {
                Text("1 Basic").tag(1)
                Text("2 Panel+VLM").tag(2)
                Text("3 LBM CFD").tag(3)
            }
            .pickerStyle(.segmented)

            switch state.solver.level {
            case 1:
                NoteText(text: "Fundamental equations only: q, Re, Mach, lift = q·S·Cl, drag = q·S·Cd using coefficients you enter. No geometry is solved.")
                NumField(label: "Cl (entered)", value: $state.solver.level1Cl)
                NumField(label: "Cd (entered)", value: $state.solver.level1Cd)
            case 3:
                NoteText(text: "Lattice-Boltzmann D3Q19 CFD (BGK + Smagorinsky LES) on a Cartesian grid (x aft × y up × z span) — real CFD, not RANS k-omega/SST. Includes your airflow sources and produces the velocity/pressure field behind the streamlines. The core is passed dynamic viscosity mu (Pa·s) from Environment.")
                Picker("Grid", selection: $state.solver.lbmPreset) {
                    ForEach(LBMGridPreset.allCases) { preset in
                        Text("\(preset.label) \(preset.dims.0)×\(preset.dims.1)×\(preset.dims.2)")
                            .tag(preset)
                    }
                }
                .pickerStyle(.menu)
                .onChange(of: state.solver.lbmPreset) { preset in
                    state.solver.lbmSteps = preset.defaultSteps
                }
                NumField(label: "Steps", value: Binding(
                    get: { Double(state.solver.lbmSteps) },
                    set: { state.solver.lbmSteps = max(1, Int($0)) }))
                let preset = state.solver.lbmPreset
                InfoRow(label: "Cells", value: "\(preset.cellCount)")
                InfoRow(label: "Field memory", value: "\(fmt(preset.fieldMegabytes, 0)) MB")
                if preset == .advanced || preset == .high {
                    Text("Cost warning: \(preset.label) grids take minutes and significant battery on device, and the field alone is \(fmt(preset.fieldMegabytes, 0)) MB. Start with Quick/Standard to check the setup, then refine.")
                        .font(.footnote).foregroundStyle(.orange)
                        .fixedSize(horizontal: false, vertical: true)
                }
                if state.stats?.watertight == false {
                    NoteText(text: "Mesh is not watertight: LBM solid detection may leak. Results carry that caveat.")
                }
                NoteText(text: "While it runs, the viewport shows the CFD itself: thin flow lines tracing particle paths through the solver's live snapshot field (lines only, no dots; they cannot enter the solid model) plus a velocity slice plane, with step/residual/lift/drag readouts. Pause freezes solver and lines together; after finish the lines keep flowing through the FINAL field, labelled as such.")
                LiveCFDControls(state: state)
            default:
                NoteText(text: "3D constant-strength panel method on your mesh (incompressible potential flow, per-triangle Cp) plus vortex-lattice, lifting-line, NACA section and drag-buildup analysis of the wing below. Fast; no separation/stall physics in the panel solve. Panel limitation: no wake and no Kutta condition, so the panel method cannot produce wing lift (its lift/Cl are ~0 by construction) — read wing lift from the VLM diagnostic, and use the panel solve for surface Cp/pressure.")
            }

            Divider()
            Text("Wing definition (VLM / section / sweeps)").font(.headline)
            NoteText(text: "These fields define the wing analysed by VLM, lifting-line, section, drag buildup and the Graphs sweeps. They do NOT change the displayed mesh or the panel/LBM surface solve — load or import a mesh for that. Headline Level 2 lift is the panel value (~0 for a wing, no wake/Kutta); wing lift is the VLM line in Diagnostics.")
            NoteText(text: "Span is along Z (starboard), chord along X (leading edge toward -X/nose), lift toward +Y (up); positive dihedral raises the tips in +Y, positive sweep moves them aft (+X).")
            NumField(label: "Span", value: $state.wing.span, unit: "m")
            NumField(label: "Root chord", value: $state.wing.rootChord, unit: "m")
            NumField(label: "Tip chord", value: $state.wing.tipChord, unit: "m")
            NumField(label: "Sweep", value: $state.wing.sweepDeg, unit: "°")
            NumField(label: "Dihedral", value: $state.wing.dihedralDeg, unit: "°")
            NumField(label: "Profile Cd", value: $state.wing.cdProfile)
            HStack {
                Text("NACA 4-digit")
                Spacer()
                TextField("2412", text: $state.wing.naca)
                    .keyboardType(.numberPad)
                    .multilineTextAlignment(.trailing)
                    .frame(width: 110)
                    .textFieldStyle(.roundedBorder)
            }
            InfoRow(label: "Planform area", value: "\(fmt(state.wing.area)) m²")
            InfoRow(label: "Aspect ratio", value: fmt(state.wing.aspectRatio, 2))

            Divider()
            Text("Reference values").font(.headline)
            NumField(label: "Ref area override (0 = auto)", value: $state.solver.refAreaOverride, unit: "m²")
            NumField(label: "Ref length override (0 = auto)", value: $state.solver.refLengthOverride, unit: "m")
            InfoRow(label: "Ref area used", value: "\(fmt(state.refArea.value)) m² — \(state.refArea.provenance)")
            InfoRow(label: "Ref length used", value: "\(fmt(state.refLength.value)) m — \(state.refLength.provenance)")

            Divider()
            if state.isRunning {
                if state.runningLevel == 3 {
                    ProgressView(value: state.progressFraction)
                    InfoRow(label: "Progress", value: "\(Int(state.progressFraction * 100))%")
                    InfoRow(label: "Residual", value: fmt(state.progressResidual, 4))
                } else {
                    ProgressView()
                }
                Text(state.runStatus).font(.footnote)
                    .fixedSize(horizontal: false, vertical: true)
                if state.runningLevel == 3 {
                    HStack(spacing: 10) {
                        Button {
                            state.toggleLivePause()
                        } label: {
                            Label(state.livePaused ? "Resume" : "Pause",
                                  systemImage: state.livePaused ? "play.fill" : "pause.fill")
                        }
                        .buttonStyle(.borderedProminent)
                        .disabled(state.liveCancelRequested)
                        Button("Cancel run", role: .destructive) { state.cancelRun() }
                            .buttonStyle(.bordered)
                            .disabled(state.liveCancelRequested)
                    }
                    if state.livePaused {
                        Text("PAUSED — solver and flow lines are frozen at step \(state.liveStep).")
                            .font(.footnote.weight(.semibold))
                            .foregroundStyle(.orange)
                    }
                }
            } else {
                Button {
                    state.runSolver()
                } label: {
                    Label("Run Level \(state.solver.level)", systemImage: "play.fill")
                        .frame(maxWidth: .infinity)
                }
                .buttonStyle(.borderedProminent)
                if !state.runStatus.isEmpty {
                    Text(state.runStatus).font(.footnote)
                        .fixedSize(horizontal: false, vertical: true)
                }
            }
            NoteText(text: "Core \(Core.version). Solvers run off the main thread; the interface stays responsive.")
        }
    }
}

// MARK: - Results

struct ResultsPanel: View {
    // (stale banner inserted at top of body below)
    @EnvironmentObject var state: AppState

    var body: some View {
        VStack(alignment: .leading, spacing: 16) {
            Text("Results").font(.title2.weight(.bold))
            if state.resultsStale {
                Text("STALE — inputs changed since this run. These numbers do not describe the current configuration; run the solver again.")
                    .foregroundStyle(.orange).font(.footnote.weight(.semibold))
                    .fixedSize(horizontal: false, vertical: true)
            }
            if let r = state.results {
                Text(r.solverLabel).font(.headline)
                if let warning = r.warning {
                    Text(warning).font(.footnote).foregroundStyle(.orange)
                        .fixedSize(horizontal: false, vertical: true)
                }
                if r.panelLiftLimitation == true {
                    Text("Panel lift limitation: the panel method has no wake/Kutta condition, so the lift/Cl below are ~0 by construction and are NOT the wing's lift. Use the VLM Cl/lift in Diagnostics for wing lift; the panel result is surface Cp/pressure (and pressure drag).")
                        .font(.footnote.weight(.semibold)).foregroundStyle(.orange)
                        .fixedSize(horizontal: false, vertical: true)
                }
                InfoRow(label: r.panelLiftLimitation == true ? "Lift (panel — see limitation)" : "Lift",
                        value: "\(fmt(r.lift, 2)) N")
                InfoRow(label: "Drag (along wind)", value: "\(fmt(r.drag, 2)) N")
                InfoRow(label: "Side force (+Z starboard at zero yaw)", value: "\(fmt(r.sideForce, 2)) N")
                if r.cd > 1e-9 {
                    InfoRow(label: r.panelLiftLimitation == true ? "L/D (panel — not meaningful)" : "L/D",
                            value: fmt(r.lift / r.drag, 2))
                }
                Divider()
                InfoRow(label: "Force (x aft, y up, z starboard)", value: "(\(fmt(r.force.x, 2)), \(fmt(r.force.y, 2)), \(fmt(r.force.z, 2))) N")
                InfoRow(label: "Moment about centroid (x roll, y yaw, z pitch)", value: "(\(fmt(r.moment.x, 3)), \(fmt(r.moment.y, 3)), \(fmt(r.moment.z, 3))) N·m")
                Divider()
                InfoRow(label: r.panelLiftLimitation == true ? "Cl (panel — ~0 by construction)" : "Cl",
                        value: fmt(r.cl))
                InfoRow(label: "Cd", value: fmt(r.cd))
                InfoRow(label: "Cm (pitch about Z, + nose-up)", value: fmt(r.cm))
                InfoRow(label: "q", value: "\(fmt(r.q, 2)) Pa")
                InfoRow(label: "Reynolds (ref length)", value: fmt(r.reynolds, 4))
                InfoRow(label: "Mach", value: fmt(r.mach))
                InfoRow(label: "Wind / AoA", value: "\(fmt(r.windSpeed, 2)) m/s at \(fmt(r.aoaDeg, 2))°")
                InfoRow(label: "Ref area", value: "\(fmt(r.refArea)) m²")
                InfoRow(label: "Ref length", value: "\(fmt(r.refLength)) m")
                Divider()
                Text("Coefficient provenance").font(.headline)
                NoteText(text: r.coefficientProvenance)
                Text("Assumptions").font(.headline)
                NoteText(text: r.assumptions)
                if !r.diagnostics.isEmpty {
                    Text("Diagnostics").font(.headline)
                    ForEach(r.diagnostics, id: \.self) { line in
                        Text(line).font(.footnote)
                            .fixedSize(horizontal: false, vertical: true)
                    }
                }
            } else {
                Text("No results yet. Configure the model and environment, then run a solver level.")
                    .foregroundStyle(.secondary)
                Button("Go to Solver") { state.section = .solver }
                    .buttonStyle(.borderedProminent)
            }
        }
    }
}

// MARK: - Will it fly

struct FlyPanel: View {
    @EnvironmentObject var state: AppState

    var body: some View {
        VStack(alignment: .leading, spacing: 16) {
            Text("Will It Fly?").font(.title2.weight(.bold))
            NoteText(text: "Screening check at the current EFFECTIVE wind speed (environment + sources + placement) and density: lift (toward +Y, up) against weight (toward -Y), thrust against drag. It is not a flight clearance.")
            NoteText(text: "Mass and wing area here are this check's own inputs — they are not read from the mesh, wing definition, or Forces panel unless you sync them:")
            Button("Sync mass + wing area from Forces / wing definition") {
                state.syncFlyFromWing()
            }
            .buttonStyle(.bordered)
            NumField(label: "Mass", value: $state.flyInputs.massKg, unit: "kg")
            NumField(label: "Wing area", value: $state.flyInputs.wingArea, unit: "m²")
            NumField(label: "Thrust available", value: $state.flyInputs.thrustN, unit: "N")
            NumField(label: "Cl max", value: $state.flyInputs.clMax)
            NumField(label: "CG from leading edge (+X aft)", value: $state.flyInputs.cgXFromLE, unit: "m")
            NumField(label: "Mean aerodynamic chord", value: $state.flyInputs.mac, unit: "m")
            NumField(label: "Neutral point from LE (+X aft)", value: $state.flyInputs.neutralPointXFromLE, unit: "m")
            NumField(label: "Propeller efficiency", value: $state.flyInputs.propEfficiency)
            Toggle("Use Cl/Cd from last solver result", isOn: $state.flyInputs.useResultCoefficients)
            if state.flyInputs.useResultCoefficients {
                if let r = state.results {
                    InfoRow(label: "Cl / Cd from result", value: "\(fmt(r.cl)) / \(fmt(r.cd))")
                    if r.panelLiftLimitation == true {
                        Text("Warning: that result is panel-method, whose Cl is ~0 by construction (no wake/Kutta). This check will understate lift — enter the VLM Cl from Results ▸ Diagnostics as Manual Cl and turn the toggle off.")
                            .font(.footnote.weight(.semibold)).foregroundStyle(.orange)
                            .fixedSize(horizontal: false, vertical: true)
                    }
                } else {
                    NoteText(text: "No solver result yet — manual Cl/Cd below will be used until you run a solver.")
                }
            }
            NumField(label: "Manual Cl", value: $state.flyInputs.manualCl)
                .disabled(state.flyInputs.useResultCoefficients && state.results != nil)
            NumField(label: "Manual Cd", value: $state.flyInputs.manualCd)
                .disabled(state.flyInputs.useResultCoefficients && state.results != nil)
            if state.flyInputs.useResultCoefficients && state.resultsStale {
                Text("The solver result supplying Cl/Cd is STALE (inputs changed since that run).")
                    .foregroundStyle(.orange).font(.footnote)
            }
            if state.flyStale {
                Text("STALE — inputs changed since this check. Run it again.")
                    .foregroundStyle(.orange).font(.footnote.weight(.semibold))
            }
            Button {
                state.runFlyCheck()
            } label: {
                Label("Check", systemImage: "paperplane.fill")
                    .frame(maxWidth: .infinity)
            }
            .buttonStyle(.borderedProminent)

            if let f = state.flyResult {
                Divider()
                Text(f.verdict).font(.title3.weight(.bold))
                    .foregroundStyle(f.verdictCode == 2 ? .green : .orange)
                NoteText(text: f.verdictDetail)
                InfoRow(label: "Cl / Cd used", value: "\(fmt(f.clUsed)) / \(fmt(f.cdUsed))")
                InfoRow(label: "Lift / weight", value: "\(fmt(f.lift, 2)) N / \(fmt(f.weight, 2)) N")
                InfoRow(label: "Lift ÷ weight", value: fmt(f.liftOverWeight, 2))
                InfoRow(label: "Minimum level speed", value: "\(fmt(f.minLevelSpeed, 2)) m/s")
                InfoRow(label: "Stall speed", value: "\(fmt(f.stallSpeed, 2)) m/s")
                InfoRow(label: "Drag / thrust required", value: "\(fmt(f.drag, 2)) N / \(fmt(f.thrustRequired, 2)) N")
                InfoRow(label: "Power required", value: "\(fmt(f.powerRequired, 1)) W")
                InfoRow(label: "Glide ratio", value: fmt(f.glideRatio, 2))
                InfoRow(label: "Glide angle", value: "\(fmt(f.glideAngleDeg, 2))°")
                InfoRow(label: "Sink rate", value: "\(fmt(f.sinkRate, 2)) m/s")
            }
        }
    }
}

// MARK: - Learn

struct LearnPanel: View {
    private let topics: [(String, String)] = [
        ("Cl — lift coefficient",
         "Lift divided by q·S. It captures how hard the wing is working for its size and speed. Typical cruise 0.3–0.6; flapped wings can exceed 2. Cl grows roughly linearly with angle of attack until stall."),
        ("Cd — drag coefficient",
         "Drag divided by q·S. It has a profile part (skin friction + form, present at zero lift) and an induced part that grows with Cl². A clean small aircraft might total 0.03; a flat plate facing the flow is about 1.1."),
        ("Re — Reynolds number",
         "Re = rho·V·L/mu compares inertia to viscosity. It sets boundary-layer behaviour: transition, separation and skin friction all depend on it. A model wing chord at 25 m/s is around Re 500,000; a full-size wing is tens of millions."),
        ("AoA — angle of attack",
         "Angle between the wing chord line and the relative wind. Lift rises with AoA until the flow separates over the top surface and the wing stalls, typically around 12–16° for a plain airfoil. In AeroLab's frame, positive AoA (nose up) means the wind vector V·(cos AoA, sin AoA, 0) has a +Y (upward) component; lift acts perpendicular to the wind in the upward sense, (-sin AoA, cos AoA, 0) at zero yaw."),
        ("q — dynamic pressure",
         "q = ½·rho·V², the kinetic energy per unit volume of the airflow. Every aerodynamic force scales with q, which is why doubling speed quadruples forces at the same coefficients."),
        ("Separation",
         "Where the boundary layer leaves the surface because pressure rises downstream faster than the slow near-wall flow can climb. Separation raises drag sharply and, over a wing, causes stall. Potential-flow solvers (Level 2 panel) cannot predict it; the section model estimates it, LBM can show it."),
        ("Aspect ratio",
         "Span² divided by wing area (span/mean chord for a simple wing). Higher aspect ratio means less induced drag for the same lift — gliders use very long, narrow wings for exactly this reason."),
        ("Stall",
         "Past the critical AoA, lift stops growing and falls while drag jumps. Stall speed is the slowest speed at which Cl max still supports the weight: V = sqrt(2·W/(rho·S·Cl max))."),
        ("CG and neutral point",
         "The centre of gravity must sit ahead of the neutral point (toward the nose, -X) for pitch stability; the gap, as a fraction of mean chord, is the static margin. CG behind the neutral point (further +X, aft) means any pitch disturbance grows instead of recovering."),
        ("Coordinate convention",
         "AeroLab uses +X aft (nose toward -X), +Y up, +Z to starboard along the span — the same frame as the numerical core and the web app. Wind is the velocity of air relative to the object, so at zero AoA/yaw it points in +X; positive AoA (nose up) gives it a +Y component and positive yaw/sideslip a +Z component. Gravity acts in -Y. Drag acts along the wind, lift perpendicular to it in the +Y sense, side force along +Z at zero yaw. Moments: X roll, Y yaw, Z pitch; Cm is reported nose-up positive. Imported models should be oriented the same way, in metres."),
        ("Panel method and lift",
         "The Level 2 panel method is source-panel potential flow with no wake and no Kutta condition, so a closed wing section produces near-zero lift in it — by construction, not because the wing makes no lift. Its honest outputs are surface Cp/pressure (best on non-lifting bodies like spheres and fuselages) and pressure drag. For wing lift use the vortex-lattice (VLM) result in the same run's Diagnostics, or Level 3 LBM."),
        ("Solver levels, honestly",
         "Level 1 is arithmetic with coefficients you supply. Level 2 is incompressible potential flow (panel/VLM) plus section and drag-buildup estimates — fast and good for trends, blind to separation, and the panel part cannot make wing lift at all (see above). Level 3 is lattice-Boltzmann CFD: real viscous flow physics on a grid, limited by grid resolution and run time. None of these replace wind-tunnel or flight testing."),
    ]

    var body: some View {
        VStack(alignment: .leading, spacing: 16) {
            Text("Learn").font(.title2.weight(.bold))
            ForEach(Array(topics.enumerated()), id: \.offset) { pair in
                let topic = pair.element
                DisclosureGroup(topic.0) {
                    Text(topic.1)
                        .font(.body)
                        .fixedSize(horizontal: false, vertical: true)
                        .padding(.top, 4)
                }
                .font(.headline)
            }
        }
    }
}

// MARK: - Projects

struct ShareItem: Identifiable {
    var id = UUID()
    var url: URL
}

struct ActivityView: UIViewControllerRepresentable {
    var url: URL
    func makeUIViewController(context: Context) -> UIActivityViewController {
        UIActivityViewController(activityItems: [url], applicationActivities: nil)
    }
    func updateUIViewController(_ vc: UIActivityViewController, context: Context) {}
}

struct ProjectsPanel: View {
    @EnvironmentObject var state: AppState
    @State private var shareItem: ShareItem? = nil
    @State private var showImporter = false

    var body: some View {
        VStack(alignment: .leading, spacing: 16) {
            Text("Projects").font(.title2.weight(.bold))
            HStack {
                Text("Name")
                Spacer()
                TextField("Project name", text: $state.projectName)
                    .multilineTextAlignment(.trailing)
                    .frame(width: 180)
                    .textFieldStyle(.roundedBorder)
            }
            HStack(spacing: 10) {
                Button {
                    state.saveProject()
                } label: {
                    Label("Save", systemImage: "square.and.arrow.down")
                }
                .buttonStyle(.borderedProminent)
                Button {
                    showImporter = true
                } label: {
                    Label("Import JSON", systemImage: "folder")
                }
                .buttonStyle(.bordered)
                .fileImporter(isPresented: $showImporter,
                              allowedContentTypes: [.json],
                              allowsMultipleSelection: false) { result in
                    if case .success(let urls) = result, let url = urls.first {
                        state.importProject(url: url)
                    }
                }
            }
            NoteText(text: "Projects save as JSON in the app's Documents/Projects folder, including the imported mesh bytes (base64) so a project reopens exactly. Files are visible in the Files app.")
            if !state.projectStatus.isEmpty {
                Text(state.projectStatus).font(.footnote)
                    .fixedSize(horizontal: false, vertical: true)
            }

            Divider()
            Text("Saved projects").font(.headline)
            if state.savedProjects.isEmpty {
                Text("None saved yet.").foregroundStyle(.secondary)
            }
            ForEach(state.savedProjects, id: \.self) { name in
                HStack {
                    Text(name).fontWeight(.medium)
                    Spacer()
                    Button("Load") { state.loadProject(named: name) }
                        .buttonStyle(.bordered).controlSize(.small)
                    Button("Duplicate") { state.duplicateProject(named: name) }
                        .buttonStyle(.bordered).controlSize(.small)
                    Button(role: .destructive) {
                        state.deleteProject(named: name)
                    } label: {
                        Image(systemName: "trash")
                    }
                    .buttonStyle(.bordered).controlSize(.small)
                }
            }

            Divider()
            Text("Export").font(.headline)
            HStack(spacing: 10) {
                Button {
                    if let url = state.exportCSV() { shareItem = ShareItem(url: url) }
                } label: {
                    Label("CSV results", systemImage: "tablecells")
                }
                .buttonStyle(.bordered)
                Button {
                    if let url = state.exportPDF() { shareItem = ShareItem(url: url) }
                } label: {
                    Label("PDF report", systemImage: "doc.richtext")
                }
                .buttonStyle(.bordered)
            }
            NoteText(text: "CSV includes results and any sweeps you have run. The PDF is a one-report summary with solver label, assumptions and diagnostics.")
        }
        .sheet(item: $shareItem) { item in
            ActivityView(url: item.url)
        }
        .onAppear { state.refreshProjectList() }
    }
}
