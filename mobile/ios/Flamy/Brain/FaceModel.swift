import CoreGraphics
import Foundation
import Observation

/// What the face shows. The Brain writes intentions here; the face view only reads.
///
/// Emote priority: fallen (dizzy) > a brief flash (happy after success…) > activity
/// (listening / thinking / focused while driving) > mood from robot state > neutral.
@MainActor
@Observable
final class FaceModel {
    struct Bubble: Equatable, Identifiable {
        let id = UUID()
        var text: String
    }

    /// Which screen edge the eyes slide to while Flamy reverses camera-first.
    enum Peek: Equatable, Sendable { case left, right }

    private(set) var emote: Emote = .neutral
    /// Set while driving camera-first: the eyes look "over the shoulder" toward one edge.
    var peek: Peek?
    private(set) var bubble: Bubble?
    /// −1…1 gaze target (+x right, +y up); nil = wander.
    var gaze: CGPoint?
    /// Forward acceleration, m/s², for the squash-and-stretch.
    var acceleration: Double = 0
    /// Mic level 0…1 for the listening ring.
    var listeningLevel: Double = 0

    var activity: Emote? { didSet { resolve() } }
    var mood: Emote = .neutral { didSet { resolve() } }
    var isFallen = false { didSet { resolve() } }

    @ObservationIgnored private var flashEmote: Emote?
    @ObservationIgnored private var flashTask: Task<Void, Never>?
    @ObservationIgnored private var bubbleTask: Task<Void, Never>?

    func flash(_ e: Emote, for duration: Duration = .seconds(2)) {
        flashTask?.cancel()
        flashEmote = e
        resolve()
        flashTask = Task { [weak self] in
            try? await Task.sleep(for: duration)
            guard !Task.isCancelled else { return }
            self?.flashEmote = nil
            self?.resolve()
        }
    }

    /// Show what Flamy is saying; it lingers a moment after speech ends.
    func showBubble(_ text: String) {
        bubbleTask?.cancel()
        bubble = Bubble(text: text)
    }

    func hideBubble(after delay: Duration = .seconds(1.2)) {
        bubbleTask?.cancel()
        bubbleTask = Task { [weak self] in
            try? await Task.sleep(for: delay)
            guard !Task.isCancelled else { return }
            self?.bubble = nil
        }
    }

    private func resolve() {
        let next: Emote = if isFallen { .dizzy } else { flashEmote ?? activity ?? mood }
        if next != emote { emote = next }
    }
}
