import SwiftUI

@main
struct AeroLabApp: App {
    @StateObject private var state = AppState()

    var body: some Scene {
        WindowGroup {
            ContentView()
                .environmentObject(state)
                .onOpenURL { url in state.handleOpenURL(url) }
        }
    }
}
