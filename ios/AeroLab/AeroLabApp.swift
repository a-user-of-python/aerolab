import SwiftUI

@main
struct AeroLabApp: App {
    @StateObject private var state = AppState()
    @Environment(\.scenePhase) private var scenePhase

    var body: some Scene {
        WindowGroup {
            ContentView()
                .environmentObject(state)
                .onOpenURL { url in state.handleOpenURL(url) }
        }
        .onChange(of: scenePhase) { phase in
            // Files may have been dropped into Documents/Models in the
            // Files app while AeroLab was backgrounded.
            if phase == .active {
                state.refreshLibrary()
            }
        }
    }
}
