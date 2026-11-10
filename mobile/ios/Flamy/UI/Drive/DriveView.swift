import SwiftUI

struct DriveView: View {
    @Environment(AppModel.self) private var model

    var body: some View {
        @Bindable var settings = model.settings
        ScrollView {
            VStack(spacing: Theme.Space.xl) {
                header
                if model.link.isConnected {
                    Joystick(enabled: model.robot.isArmed) { vector in
                        model.arbiter.setManual(vector.map { Self.command(for: $0, preset: settings.speedPreset) })
                    }
                    .padding(.vertical, Theme.Space.s)

                    Picker("Speed", selection: $settings.speedPreset) {
                        ForEach(SpeedPreset.allCases) { Text($0.title).tag($0) }
                    }
                    .pickerStyle(.segmented)
                    .sensoryFeedback(.selection, trigger: settings.speedPreset)

                    TelemetryRow()

                    HoldButton(title: "Hold to e-stop", symbol: "stop.fill", tint: Theme.Palette.danger) {
                        model.brain.emergencyStop()
                    }
                } else {
                    NotConnectedCard()
                }
            }
            .padding(.horizontal, Theme.Space.l)
            .padding(.bottom, Theme.Space.xl)
        }
        .scrollBounceBehavior(.basedOnSize)
        .onDisappear { model.arbiter.setManual(nil) }
    }

    private var header: some View {
        HStack(alignment: .firstTextBaseline) {
            VStack(alignment: .leading, spacing: 2) {
                Text(model.link.robotName)
                    .font(.title3.weight(.semibold))
                    .foregroundStyle(Theme.Palette.text)
                Text(statusLine)
                    .font(.subheadline)
                    .foregroundStyle(Theme.Palette.text2)
            }
            Spacer()
            if model.link.isConnected {
                ArmSwitch()
            }
        }
    }

    private var statusLine: String {
        guard model.link.isConnected else { return model.link.status.label }
        if let note = model.arbiter.safetyNote { return note }
        return switch model.robot.status {
        case .balancing: "Balancing"
        case .armedWait: "Hold me upright…"
        case .fallen: "Fallen. Stand me up"
        case .estop: "Emergency stopped. Arm to recover"
        case .calibrating: "Calibrating. Keep me still"
        case .wheelsTest: "Wheels test"
        case .active: "Active"
        case .gettingUp: "Getting up…"
        case .lowering: "Lying down on my stand…"
        case .resting: "Resting on my stand. Arm to get up"
        case .idle, .boot: "Resting"
        }
    }

    /// Joystick → body velocity. A soft response curve keeps small deflections gentle.
    static func command(for vector: CGVector, preset: SpeedPreset) -> DriveCommand {
        func curve(_ x: Double) -> Double { x.sign == .minus ? -pow(-x, 1.6) : pow(x, 1.6) }
        return DriveCommand(v: curve(Double(vector.dy)) * preset.maxV, w: -curve(Double(vector.dx)) * preset.maxW)
    }
}

/// Arm = claim + balance mode + ARM. A real switch, because arming is a state, not an action.
private struct ArmSwitch: View {
    @Environment(AppModel.self) private var model

    var body: some View {
        let armed = model.robot.isArmed
        Toggle(isOn: Binding(get: { armed }, set: { model.link.arm($0) })) {
            Text(armed ? "Armed" : "Arm")
                .font(Theme.Font.label)
                .foregroundStyle(armed ? Theme.Palette.ember : Theme.Palette.text2)
        }
        .toggleStyle(.switch)
        .fixedSize()
        .sensoryFeedback(.impact(weight: .medium), trigger: armed)
        .accessibilityHint("Flamy balances when armed. Hold it upright as you arm.")
    }
}

/// Tilt, speed, battery — small and monospaced, because they're instruments, not headlines.
private struct TelemetryRow: View {
    @Environment(AppModel.self) private var model

    var body: some View {
        let robot = model.robot
        HStack(spacing: Theme.Space.l) {
            readout("Tilt", String(format: "%+.1f°", robot.pitchDeg))
            readout("Speed", String(format: "%.2f m/s", robot.speed))
            readout("Battery", robot.telemetry.vbatMv > 0 ? String(format: "%.1f V", robot.batteryVolts) : "–")
            if let rssi = model.link.rssi { readout("Signal", "\(rssi) dBm") }
        }
        .frame(maxWidth: .infinity)
    }

    private func readout(_ label: String, _ value: String) -> some View {
        VStack(spacing: 2) {
            Text(value)
                .font(Theme.Font.telemetry)
                .monospacedDigit()
                .foregroundStyle(Theme.Palette.text)
            Text(label)
                .font(.caption2)
                .foregroundStyle(Theme.Palette.text2)
        }
        .accessibilityElement(children: .combine)
    }
}

struct NotConnectedCard: View {
    @Environment(AppModel.self) private var model

    var body: some View {
        VStack(spacing: Theme.Space.m) {
            Image(systemName: "antenna.radiowaves.left.and.right.slash")
                .font(.title2)
                .foregroundStyle(Theme.Palette.text2)
            Text(model.link.status.label)
                .font(.headline)
                .foregroundStyle(Theme.Palette.text)
                .multilineTextAlignment(.center)
            Text("Pair Flamy in Robot, or try the simulated robot to explore.")
                .font(.subheadline)
                .foregroundStyle(Theme.Palette.text2)
                .multilineTextAlignment(.center)
            Button("Use simulated robot") { model.setTransport(.simulated) }
                .buttonStyle(.bordered)
        }
        .padding(Theme.Space.xl)
        .frame(maxWidth: .infinity)
        .cardSurface()
    }
}
