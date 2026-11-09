import SwiftUI

/// Press-and-hold to confirm. The fill tracks the hold; release early and it springs back.
struct HoldButton: View {
    var title: String
    var symbol: String
    var tint: Color
    var duration: Double = 0.4
    var action: () -> Void

    @State private var progress: Double = 0
    @State private var fired = false
    @Environment(\.accessibilityReduceMotion) private var reduceMotion

    var body: some View {
        ZStack(alignment: .leading) {
            Capsule().fill(tint.opacity(0.14))
            GeometryReader { proxy in
                Capsule()
                    .fill(tint)
                    .frame(width: max(0, proxy.size.width * progress))
            }
            Label(title, systemImage: symbol)
                .font(.body.weight(.semibold))
                .foregroundStyle(progress > 0.5 ? Color.white : tint)
                .frame(maxWidth: .infinity)
        }
        .frame(height: 56)
        .clipShape(Capsule())
        .contentShape(Capsule())
        .onLongPressGesture(minimumDuration: duration, maximumDistance: 40) {
            fired = true
            Haptics.stop()
            action()
            withAnimation(Theme.Motion.adaptive(reduceMotion, Theme.Motion.gentle).delay(0.4)) { progress = 0 }
        } onPressingChanged: { pressing in
            if pressing {
                fired = false
                Haptics.tap()
                withAnimation(.linear(duration: duration)) { progress = 1 }
            } else if !fired {
                withAnimation(Theme.Motion.adaptive(reduceMotion, Theme.Motion.snappy)) { progress = 0 }
            }
        }
        .accessibilityElement(children: .ignore)
        .accessibilityLabel(title)
        .accessibilityAddTraits(.isButton)
        .accessibilityAction { action() }
    }
}
