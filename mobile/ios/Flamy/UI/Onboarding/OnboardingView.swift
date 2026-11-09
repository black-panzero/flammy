import SwiftUI

/// First run, three screens, introduced by the face itself: it wakes, it notices you, it asks
/// for its senses, then for its body.
struct OnboardingView: View {
    @Environment(AppModel.self) private var model
    @Environment(\.accessibilityReduceMotion) private var reduceMotion
    @State private var page = 0
    @State private var pairing = false
    @State private var awake = false

    private var emote: Emote {
        switch page {
        case 0: awake ? .happy : .sleepy
        case 1: .curious
        default: .listening
        }
    }

    var body: some View {
        ZStack {
            Theme.Palette.faceBlack.ignoresSafeArea()
            VStack(spacing: Theme.Space.xl) {
                Spacer(minLength: Theme.Space.xl)
                FaceCanvas(emote: emote, lookAt: model.perception.gazeTarget)
                    .frame(maxHeight: 320)
                    .accessibilityHidden(true)

                VStack(spacing: Theme.Space.m) {
                    Text(title)
                        .font(.system(.largeTitle, design: .rounded).weight(.semibold))
                    Text(message)
                        .font(.body)
                        .foregroundStyle(Theme.Palette.eye.opacity(0.65))
                }
                .foregroundStyle(Theme.Palette.eye)
                .multilineTextAlignment(.center)
                .id(page)
                .transition(reduceMotion ? .opacity : .opacity.combined(with: .offset(y: 8)))

                Spacer()
                actions
                PageDots(count: 3, current: page)
            }
            .padding(.horizontal, Theme.Space.xl)
            .padding(.bottom, Theme.Space.xl)
        }
        .environment(\.colorScheme, .dark)
        .animation(Theme.Motion.adaptive(reduceMotion, Theme.Motion.gentle), value: page)
        .task {
            try? await Task.sleep(for: .seconds(1.2))
            awake = true
        }
        .fullScreenCover(isPresented: $pairing, onDismiss: finish) { PairingView() }
    }

    private var title: String {
        switch page {
        case 0: "Hi. I'm Flamy."
        case 1: "I see and hear\nthrough your iPhone."
        default: "Let's find my body."
        }
    }

    private var message: String {
        switch page {
        case 0: "Your iPhone is my face and my brain. Dock it on my wheels and I'll come to life."
        case 1: "The camera lets me find you and the room. The microphone lets you say \u{201C}Hey Flamy.\u{201D} Both stay on this phone unless you ask me to check something."
        default: "Switch Flamy on and keep it close. No robot yet? Try me in simulation."
        }
    }

    @ViewBuilder private var actions: some View {
        VStack(spacing: Theme.Space.m) {
            switch page {
            case 0:
                primary("Nice to meet you") { page = 1 }
            case 1:
                primary("Allow camera and microphone") {
                    Task {
                        _ = await model.listener.requestAuthorization()
                        model.setPerception(true)   // ARKit triggers the camera prompt
                        page = 2
                    }
                }
                secondary("Not now") { page = 2 }
            default:
                primary("Pair my Flamy") { pairing = true }
                secondary("Try without a robot") {
                    model.setTransport(.simulated)
                    finish()
                }
            }
        }
    }

    private func primary(_ title: String, action: @escaping () -> Void) -> some View {
        Button(action: { Haptics.tap(); action() }) {
            Text(title)
                .font(.body.weight(.semibold))
                .frame(maxWidth: .infinity, minHeight: 52)
                .foregroundStyle(Color.black)
                .background(Theme.Palette.eye, in: Capsule())
        }
        .buttonStyle(.plain)
    }

    private func secondary(_ title: String, action: @escaping () -> Void) -> some View {
        Button(title, action: action)
            .font(.body.weight(.medium))
            .foregroundStyle(Theme.Palette.eye.opacity(0.7))
            .frame(minHeight: 44)
    }

    private func finish() {
        model.settings.hasOnboarded = true
        model.brain.greet()
    }
}

private struct PageDots: View {
    var count: Int
    var current: Int

    var body: some View {
        HStack(spacing: 6) {
            ForEach(0..<count, id: \.self) { i in
                Capsule()
                    .fill(Theme.Palette.eye.opacity(i == current ? 0.9 : 0.25))
                    .frame(width: i == current ? 16 : 6, height: 6)
            }
        }
        .accessibilityElement(children: .ignore)
        .accessibilityLabel("Step \(current + 1) of \(count)")
    }
}
