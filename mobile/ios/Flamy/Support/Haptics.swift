import UIKit

/// Haptics fire on the same frame as the visual change that caused them.
@MainActor
enum Haptics {
    private static let light = UIImpactFeedbackGenerator(style: .light)
    private static let rigid = UIImpactFeedbackGenerator(style: .rigid)
    private static let heavy = UIImpactFeedbackGenerator(style: .heavy)
    private static let notify = UINotificationFeedbackGenerator()
    private static let select = UISelectionFeedbackGenerator()

    static func prepare() { light.prepare(); rigid.prepare(); heavy.prepare() }
    static func tick() { select.selectionChanged() }
    static func edge() { rigid.impactOccurred(intensity: 0.7) }
    static func tap() { light.impactOccurred() }
    static func stop() { heavy.impactOccurred() }
    static func success() { notify.notificationOccurred(.success) }
    static func warning() { notify.notificationOccurred(.warning) }
    static func error() { notify.notificationOccurred(.error) }
}
