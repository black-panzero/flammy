import SwiftUI

/// A springy, physical joystick: 1:1 under the finger inside the well, rubber-banding past
/// the rim with a haptic tick as you cross it, and a velocity-carrying spring home on release.
struct Joystick: View {
    var enabled: Bool
    /// Normalised deflection (x right, y up, length ≤ 1), or nil when released.
    var onChange: (CGVector?) -> Void

    @State private var offset: CGSize = .zero
    @State private var pastEdge = false
    @State private var engaged = false
    @Environment(\.accessibilityReduceMotion) private var reduceMotion

    private let well: CGFloat = 216
    private let knob: CGFloat = 84
    private var travel: CGFloat { (well - knob) / 2 }

    var body: some View {
        ZStack {
            Circle()
                .fill(Theme.Palette.surface2)
                .overlay(Circle().strokeBorder(Theme.Palette.line, lineWidth: 1))
            // Faint guides: forward / turn axes.
            Path { p in
                p.move(to: CGPoint(x: well / 2, y: 18)); p.addLine(to: CGPoint(x: well / 2, y: well - 18))
                p.move(to: CGPoint(x: 18, y: well / 2)); p.addLine(to: CGPoint(x: well - 18, y: well / 2))
            }
            .stroke(Theme.Palette.line, lineWidth: 1)
            Image(systemName: "chevron.up")
                .font(.caption.weight(.semibold))
                .foregroundStyle(Theme.Palette.text2.opacity(0.6))
                .offset(y: -well / 2 + 14)

            knobView
                .offset(offset)
        }
        .frame(width: well, height: well)
        .contentShape(Circle())
        .gesture(drag)
        .opacity(enabled ? 1 : 0.45)
        .allowsHitTesting(enabled)
        .accessibilityElement(children: .ignore)
        .accessibilityLabel("Drive joystick")
        .accessibilityHint(enabled ? "Drag to drive. Or use the actions to nudge Flamy." : "Arm Flamy to drive")
        .accessibilityAction(named: "Forward") { nudge(CGVector(dx: 0, dy: 0.6)) }
        .accessibilityAction(named: "Back") { nudge(CGVector(dx: 0, dy: -0.6)) }
        .accessibilityAction(named: "Turn left") { nudge(CGVector(dx: -0.6, dy: 0)) }
        .accessibilityAction(named: "Turn right") { nudge(CGVector(dx: 0.6, dy: 0)) }
    }

    private var knobView: some View {
        Circle()
            .fill(Theme.Palette.surface)
            .overlay(Circle().strokeBorder(Theme.Palette.line, lineWidth: 1))
            .overlay(
                Circle()
                    .fill(engaged ? Theme.Palette.ember : Theme.Palette.text2.opacity(0.35))
                    .frame(width: 10, height: 10)
            )
            .frame(width: knob, height: knob)
            .scaleEffect(engaged && !reduceMotion ? 0.96 : 1)
            .shadow(color: .black.opacity(0.08), radius: 10, y: 6)
    }

    private var drag: some Gesture {
        DragGesture(minimumDistance: 0)
            .onChanged { value in
                if !engaged {
                    withAnimation(Theme.Motion.snappy) { engaged = true }
                    Haptics.tap()
                }
                let t = value.translation
                let r = hypot(t.width, t.height)
                if r <= travel {
                    offset = t
                    if pastEdge { pastEdge = false }
                } else {
                    // Progressive resistance past the rim (Apple's rubber-band curve).
                    let over = r - travel
                    let banded = travel + (over * travel * 0.55) / (travel + 0.55 * over)
                    offset = CGSize(width: t.width / r * banded, height: t.height / r * banded)
                    if !pastEdge { pastEdge = true; Haptics.edge() }
                }
                let n = min(1, r / travel)
                let scale = r > 0 ? n / r : 0
                onChange(CGVector(dx: t.width * scale, dy: -t.height * scale))
            }
            .onEnded { value in
                onChange(nil)
                pastEdge = false
                // Spring home, carrying the release velocity so there's no seam.
                let v = value.velocity
                let distance = max(1, hypot(offset.width, offset.height))
                let relative = hypot(v.width, v.height) / distance
                withAnimation(reduceMotion ? .easeOut(duration: 0.15)
                              : .interpolatingSpring(mass: 1, stiffness: 260, damping: 22, initialVelocity: min(relative, 8))) {
                    offset = .zero
                    engaged = false
                }
            }
    }

    private func nudge(_ vector: CGVector) {
        guard enabled else { return }
        onChange(vector)
        Task { @MainActor in
            try? await Task.sleep(for: .milliseconds(600))
            onChange(nil)
        }
    }
}
