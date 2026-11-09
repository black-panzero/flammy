import SwiftUI
import UIKit

struct RootView: View {
    @Environment(AppModel.self) private var model
    @State private var showControls = false
    @State private var section: ControlSection = .drive

    var body: some View {
        GeometryReader { proxy in
            Group {
                if model.settings.hasOnboarded {
                    FaceView { showControls = true }
                } else {
                    OnboardingView()
                }
            }
            .onChange(of: proxy.size, initial: true) { _, _ in reportOrientation() }
        }
        .ignoresSafeArea()
        .sheet(isPresented: $showControls) {
            ControlSheet(section: $section)
                .presentationDetents([.height(420), .large])
                .presentationDragIndicator(.visible)
                .presentationCornerRadius(Theme.Radius.sheet)
                .presentationBackground(Theme.Palette.bg)
                .presentationBackgroundInteraction(.enabled(upThrough: .height(420)))
                .presentationContentInteraction(.scrolls)
        }
        .preferredColorScheme(model.settings.hasOnboarded ? nil : .dark)
    }

    /// Camera axes depend on how the phone is mounted on screen; tell Perception.
    private func reportOrientation() {
        let scene = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }.first
        let orientation: ScreenOrientation = switch scene?.effectiveGeometry.interfaceOrientation {
        case .landscapeLeft: .landscapeLeft
        case .landscapeRight: .landscapeRight
        case .portraitUpsideDown: .portraitUpsideDown
        default: .portrait
        }
        model.perception.setOrientation(orientation)
    }
}
