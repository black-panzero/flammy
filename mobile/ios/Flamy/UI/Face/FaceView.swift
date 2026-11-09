import SwiftUI

/// The default screen: Flamy's eyes on true black.
/// Tap → controls rise. Double-tap → "Hey Flamy" listening. Press and hold 0.6 s → stop.
struct FaceView: View {
    @Environment(AppModel.self) private var model
    @Environment(\.accessibilityReduceMotion) private var reduceMotion
    var onOpenControls: () -> Void

    @State private var holdProgress: Double = 0
    @State private var stopConfirmed = false

    var body: some View {
        ZStack {
            Theme.Palette.faceBlack.ignoresSafeArea()

            FaceCanvas(emote: model.face.emote, lookAt: model.face.gaze,
                       acceleration: model.face.acceleration, level: model.face.listeningLevel,
                       peek: model.face.peek)
                .ignoresSafeArea()

            VStack(spacing: Theme.Space.m) {
                StatusGlyphs()
                Spacer()
                SpeechCaption()
            }
            .padding(.horizontal, Theme.Space.xl)
            .padding(.vertical, Theme.Space.l)

            HoldToStopRing(progress: holdProgress, confirmed: stopConfirmed)
                .allowsHitTesting(false)
        }
        .contentShape(Rectangle())
        .onTapGesture(count: 2) { startListening() }
        .onTapGesture(count: 1) { onOpenControls() }
        .onLongPressGesture(minimumDuration: 0.6, maximumDistance: 40) {
            stop()
        } onPressingChanged: { pressing in
            if pressing {
                stopConfirmed = false
                withAnimation(.linear(duration: 0.6)) { holdProgress = 1 }   // progress is the one linear thing
            } else if !stopConfirmed {
                withAnimation(Theme.Motion.adaptive(reduceMotion, Theme.Motion.snappy)) { holdProgress = 0 }
            }
        }
        .statusBarHidden()
        .persistentSystemOverlays(.hidden)
        .accessibilityElement(children: .contain)
        .accessibilityAction(named: "Open controls") { onOpenControls() }
        .accessibilityAction(named: "Listen") { startListening() }
        .accessibilityAction(named: "Stop") { stop() }
    }

    private func startListening() {
        Haptics.tap()
        model.listener.beginCommand()
        model.brain.didWake()
    }

    private func stop() {
        Haptics.stop()
        stopConfirmed = true
        model.brain.stopEverything(reason: "Stopped")
        model.face.flash(.surprised, for: .seconds(0.8))
        withAnimation(Theme.Motion.adaptive(reduceMotion, Theme.Motion.gentle).delay(0.35)) { holdProgress = 0 }
    }
}

/// A thin ring that fills while you hold, then flashes once when the stop lands.
private struct HoldToStopRing: View {
    var progress: Double
    var confirmed: Bool

    var body: some View {
        ZStack {
            Circle()
                .stroke(Theme.Palette.eye.opacity(0.12), lineWidth: 3)
            Circle()
                .trim(from: 0, to: progress)
                .stroke(confirmed ? Theme.Palette.danger : Theme.Palette.eye.opacity(0.8),
                        style: StrokeStyle(lineWidth: 3, lineCap: .round))
                .rotationEffect(.degrees(-90))
            if confirmed {
                Text("Stopped")
                    .font(Theme.Font.flamy)
                    .foregroundStyle(Theme.Palette.eye)
            }
        }
        .frame(width: 120, height: 120)
        .opacity(progress > 0.02 || confirmed ? 1 : 0)
        .accessibilityHidden(true)
    }
}

/// Link, battery and state at the top edge — small, quiet, only loud when something is wrong.
private struct StatusGlyphs: View {
    @Environment(AppModel.self) private var model

    var body: some View {
        HStack(spacing: Theme.Space.m) {
            linkGlyph
            Spacer(minLength: 0)
            stateChip
            Spacer(minLength: 0)
            batteryGlyph
        }
        .font(.footnote)
        .foregroundStyle(Theme.Palette.eye.opacity(0.45))
    }

    private var linkGlyph: some View {
        let link = model.link
        let symbol: String = switch link.transportKind {
        case .simulated: "cube.transparent"
        case .studioSim: link.isConnected ? "wifi" : "wifi.slash"
        case .bluetooth: link.isConnected ? "antenna.radiowaves.left.and.right" : "antenna.radiowaves.left.and.right.slash"
        }
        return Image(systemName: symbol)
            .symbolRenderingMode(.monochrome)
            .opacity(link.isConnected ? 1 : 0.7)
            .accessibilityLabel(link.isConnected ? "Connected to \(link.robotName)" : link.status.label)
    }

    @ViewBuilder private var stateChip: some View {
        let robot = model.robot
        if model.face.peek != nil, model.link.isConnected, !robot.isFallen, !robot.isEstopped {
            // Reversing camera-first: a quiet glyph, not an alarm.
            Image(systemName: "arrow.uturn.backward")
                .font(.caption.weight(.semibold))
                .foregroundStyle(Theme.Palette.eye.opacity(0.6))
                .transition(.opacity)
                .accessibilityLabel("Reversing, camera first")
        } else if model.link.isConnected {
            let (text, color): (String?, Color) =
                if robot.isFallen { ("Fallen", Theme.Palette.danger) }
                else if robot.isEstopped { ("E-stop", Theme.Palette.danger) }
                else if robot.faults.contains(.lowBattery) { ("Low battery", Theme.Palette.warn) }
                else if robot.isArmed { ("Armed", Theme.Palette.ember) }
                else { (nil, .clear) }
            if let text {
                Text(text)
                    .font(.caption.weight(.medium))
                    .foregroundStyle(color)
                    .transition(.opacity)
            }
        }
    }

    @ViewBuilder private var batteryGlyph: some View {
        if let f = model.robot.batteryFraction, model.link.isConnected {
            HStack(spacing: Theme.Space.xs) {
                Text("\(Int(f * 100))")
                    .font(Theme.Font.telemetry)
                    .monospacedDigit()
                Image(systemName: Self.symbol(for: f))
            }
            .foregroundStyle(f < 0.15 ? Theme.Palette.warn : Theme.Palette.eye.opacity(0.45))
            .accessibilityElement(children: .ignore)
            .accessibilityLabel("Robot battery \(Int(f * 100)) percent")
        }
    }

    static func symbol(for fraction: Double) -> String {
        switch fraction {
        case ..<0.13: "battery.0percent"
        case ..<0.38: "battery.25percent"
        case ..<0.63: "battery.50percent"
        case ..<0.88: "battery.75percent"
        default: "battery.100percent"
        }
    }
}

/// What Flamy is saying (a bubble) or what it is hearing (live caption), under the eyes.
private struct SpeechCaption: View {
    @Environment(AppModel.self) private var model
    @Environment(\.accessibilityReduceMotion) private var reduceMotion

    var body: some View {
        VStack(spacing: Theme.Space.s) {
            if let bubble = model.face.bubble {
                Text(bubble.text)
                    .font(Theme.Font.flamyLarge)
                    .foregroundStyle(Theme.Palette.eye)
                    .multilineTextAlignment(.center)
                    .lineLimit(4)
                    .padding(.horizontal, Theme.Space.l)
                    .padding(.vertical, Theme.Space.m)
                    .background(Color(white: 0.09), in: RoundedRectangle(cornerRadius: Theme.Radius.sheet, style: .continuous))
                    .id(bubble.id)
                    .transition(reduceMotion ? .opacity : .scale(scale: 0.92, anchor: .top).combined(with: .opacity))
            } else if model.listener.isListening {
                Text(model.listener.partial.isEmpty ? "Listening…" : model.listener.partial)
                    .font(Theme.Font.flamy)
                    .foregroundStyle(Theme.Palette.eye.opacity(0.6))
                    .multilineTextAlignment(.center)
                    .lineLimit(2)
                    .transition(.opacity)
            } else if let note = model.arbiter.safetyNote, model.link.isConnected {
                Label(note, systemImage: "exclamationmark.triangle")
                    .font(.footnote.weight(.medium))
                    .foregroundStyle(Theme.Palette.warn)
                    .transition(.opacity)
            }
        }
        .frame(maxWidth: 560)
        .animation(Theme.Motion.adaptive(reduceMotion), value: model.face.bubble)
        .animation(Theme.Motion.adaptive(reduceMotion), value: model.listener.isListening)
        .accessibilityElement(children: .combine)
    }
}
