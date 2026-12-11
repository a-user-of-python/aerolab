import SwiftUI
import Charts

struct GraphsPanel: View {
    @EnvironmentObject var state: AppState

    var body: some View {
        VStack(alignment: .leading, spacing: 16) {
            Text("Graphs").font(.title2.weight(.bold))
            NoteText(text: "Sweeps analyse the WING DEFINITION (Solver panel span/chords/NACA), not the loaded mesh. They are computed by the core (aero_sweep) at the CURRENT effective wind — environment + airflow sources + placement. AoA sweep rotates the current wind −9°…+11° and plots absolute effective AoA; speed sweep scales it 5–60 m/s keeping direction. Aim a source away and the curves shift/flip. Cd = induced + section profile drag.")
            Button {
                state.runSweeps()
            } label: {
                Label(state.isRunning ? "Running…" : "Run sweeps",
                      systemImage: "chart.xyaxis.line")
                    .frame(maxWidth: .infinity)
            }
            .buttonStyle(.borderedProminent)
            .disabled(state.isRunning)
            if state.sweepsStale {
                Text("STALE — inputs changed since these sweeps were run. Run sweeps again.")
                    .foregroundStyle(.orange).font(.footnote.weight(.semibold))
            }
            if !state.sweepStatus.isEmpty {
                Text(state.sweepStatus).font(.footnote)
                    .fixedSize(horizontal: false, vertical: true)
            }

            if !state.aoaSweep.isEmpty {
                Text("Cl and Cd vs angle of attack").font(.headline)
                Chart {
                    ForEach(state.aoaSweep) { p in
                        LineMark(x: .value("AoA (deg)", p.x),
                                 y: .value("Cl", p.cl),
                                 series: .value("Series", "Cl"))
                            .foregroundStyle(by: .value("Series", "Cl"))
                        PointMark(x: .value("AoA (deg)", p.x),
                                  y: .value("Cl", p.cl))
                            .foregroundStyle(by: .value("Series", "Cl"))
                            .symbolSize(18)
                    }
                    ForEach(state.aoaSweep) { p in
                        LineMark(x: .value("AoA (deg)", p.x),
                                 y: .value("Cd", p.cd),
                                 series: .value("Series", "Cd"))
                            .foregroundStyle(by: .value("Series", "Cd"))
                    }
                }
                .chartXAxisLabel("Angle of attack (deg)")
                .chartYAxisLabel("Coefficient")
                .frame(height: 240)

                Text("L/D vs angle of attack").font(.headline)
                Chart(state.aoaSweep) { p in
                    LineMark(x: .value("AoA (deg)", p.x),
                             y: .value("L/D", p.liftDrag))
                        .foregroundStyle(.green)
                    PointMark(x: .value("AoA (deg)", p.x),
                              y: .value("L/D", p.liftDrag))
                        .foregroundStyle(.green)
                        .symbolSize(18)
                }
                .chartXAxisLabel("Angle of attack (deg)")
                .chartYAxisLabel("L/D")
                .frame(height: 200)

                if let best = state.aoaSweep.max(by: { $0.liftDrag < $1.liftDrag }) {
                    InfoRow(label: "Best L/D in sweep",
                            value: "\(fmt(best.liftDrag, 2)) at \(fmt(best.x, 0))° (Cl \(fmt(best.cl)), Cd \(fmt(best.cd, 4)))")
                }
            }

            if !state.speedSweep.isEmpty {
                Text("Lift and drag vs speed").font(.headline)
                Chart {
                    ForEach(state.speedSweep) { p in
                        LineMark(x: .value("Speed (m/s)", p.x),
                                 y: .value("Force (N)", p.lift),
                                 series: .value("Series", "Lift"))
                            .foregroundStyle(by: .value("Series", "Lift"))
                    }
                    ForEach(state.speedSweep) { p in
                        LineMark(x: .value("Speed (m/s)", p.x),
                                 y: .value("Force (N)", p.drag),
                                 series: .value("Series", "Drag"))
                            .foregroundStyle(by: .value("Series", "Drag"))
                    }
                }
                .chartXAxisLabel("Speed (m/s)")
                .chartYAxisLabel("Force (N)")
                .frame(height: 240)

                Text("Dynamic pressure vs speed").font(.headline)
                Chart(state.speedSweep) { p in
                    LineMark(x: .value("Speed (m/s)", p.x),
                             y: .value("q (Pa)", p.q))
                        .foregroundStyle(.purple)
                }
                .chartXAxisLabel("Speed (m/s)")
                .chartYAxisLabel("q (Pa)")
                .frame(height: 180)
            }
        }
    }
}
