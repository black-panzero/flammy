import SwiftUI

@main
struct FlamyApp: App {
    @State private var model = AppModel()
    @Environment(\.scenePhase) private var scenePhase

    var body: some Scene {
        WindowGroup {
            RootView()
                .environment(model)
                .task { model.start() }
        }
        .onChange(of: scenePhase) { _, phase in
            // Docked on a robot the app stays foreground; when it leaves, release the camera.
            switch phase {
            case .active:
                if model.settings.perceptionEnabled { model.perception.start(worldMap: model.places.savedWorldMap) }
                if model.settings.wakePhraseEnabled { model.listener.startWakeWatch() }
            case .background:
                model.brain.stopEverything(reason: nil)
                model.perception.stop()
                model.listener.stopAll()
            default:
                break
            }
        }
    }
}
