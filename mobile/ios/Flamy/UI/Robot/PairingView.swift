import SwiftUI

/// Scan → pick → the pairing moment. The face does the talking: it looks around while
/// searching, perks up when it finds a Flamy, and lights up when they meet.
struct PairingView: View {
    @Environment(AppModel.self) private var model
    @Environment(\.dismiss) private var dismiss
    @Environment(\.accessibilityReduceMotion) private var reduceMotion
    @State private var chosen: DiscoveredRobot?
    @State private var met = false

    private var emote: Emote {
        if met { return .happy }
        if chosen != nil { return .focused }
        return model.link.discovered.isEmpty ? .curious : .surprised
    }

    var body: some View {
        ZStack {
            Theme.Palette.faceBlack.ignoresSafeArea()
            VStack(spacing: Theme.Space.xl) {
                HStack {
                    Spacer()
                    Button("Close") { dismiss() }
                        .foregroundStyle(Theme.Palette.eye.opacity(0.7))
                }
                FaceCanvas(emote: emote, lookAt: nil, compact: true)
                    .frame(height: 220)

                Text(headline)
                    .font(Theme.Font.flamyLarge)
                    .foregroundStyle(Theme.Palette.eye)
                    .multilineTextAlignment(.center)
                    .contentTransition(.opacity)

                if met {
                    VStack(spacing: Theme.Space.m) {
                        Text("You can give me Wi-Fi in Robot settings so Studio can reach me too.")
                            .font(.subheadline)
                            .foregroundStyle(Theme.Palette.eye.opacity(0.6))
                            .multilineTextAlignment(.center)
                        Button("Done") { dismiss() }
                            .buttonStyle(.borderedProminent)
                            .controlSize(.large)
                    }
                    .transition(.opacity)
                } else {
                    robotList
                }
                Spacer(minLength: 0)
            }
            .padding(Theme.Space.xl)
        }
        .environment(\.colorScheme, .dark)
        .animation(Theme.Motion.adaptive(reduceMotion, Theme.Motion.gentle), value: met)
        .animation(Theme.Motion.adaptive(reduceMotion), value: model.link.discovered.map(\.id))
        .onAppear {
            model.settings.transport = .bluetooth
            model.link.scanForRobots()
        }
        .onChange(of: model.link.isConnected) { _, connected in
            guard connected, chosen != nil, !met else { return }
            met = true
            Haptics.success()
            model.face.flash(.happy, for: .seconds(3))
            Task { await model.brain.say("Hi! I'm \(model.link.robotName).") }
        }
    }

    private var headline: String {
        if met { return "Hi, I'm \(model.link.robotName)." }
        if let chosen { return "Saying hello to \(chosen.name)…" }
        if case .unavailable(let why) = model.link.status { return why }
        return model.link.discovered.isEmpty ? "Looking for Flamy…\nSwitch it on and keep it close." : "Found you. Which one am I?"
    }

    private var robotList: some View {
        VStack(spacing: Theme.Space.s) {
            ForEach(model.link.discovered) { robot in
                Button {
                    chosen = robot
                    Haptics.tap()
                    model.link.pair(with: robot.id)
                } label: {
                    HStack {
                        Text(robot.name)
                            .font(.body.weight(.semibold))
                        Spacer()
                        SignalBars(rssi: robot.rssi)
                    }
                    .foregroundStyle(Theme.Palette.eye)
                    .padding(.horizontal, Theme.Space.l)
                    .frame(minHeight: 52)
                    .background(Color(white: 0.09), in: RoundedRectangle(cornerRadius: Theme.Radius.card, style: .continuous))
                }
                .buttonStyle(.plain)
                .disabled(chosen != nil)
                .transition(.opacity.combined(with: .scale(scale: 0.97)))
                .accessibilityLabel("\(robot.name), signal \(SignalBars.description(robot.rssi))")
            }
        }
    }
}

private struct SignalBars: View {
    var rssi: Int
    var bars: Int { rssi > -60 ? 3 : rssi > -75 ? 2 : 1 }

    var body: some View {
        HStack(alignment: .bottom, spacing: 2) {
            ForEach(0..<3, id: \.self) { i in
                RoundedRectangle(cornerRadius: 1)
                    .frame(width: 4, height: CGFloat(6 + i * 4))
                    .opacity(i < bars ? 1 : 0.25)
            }
        }
        .accessibilityHidden(true)
    }

    static func description(_ rssi: Int) -> String { rssi > -60 ? "strong" : rssi > -75 ? "good" : "weak" }
}
