import CoreGraphics
import Foundation

/// Frame-by-frame life for the face: emote morphs, blinks, saccades, gaze and squash.
///
/// Deliberately not `@Observable`: it is stepped from inside a `TimelineView` closure, and
/// mutating observed state during body evaluation would loop. It is held in `@State`.
@MainActor
final class FaceAnimator {
    struct Frame {
        var left: EyePose
        var right: EyePose
        var ring: Double
        /// Smoothed mic level 0…1.
        var level: Double
        var gaze: CGPoint
        /// 0 = open, 1 = shut.
        var blink: Double
        /// −1…1 forward acceleration squash.
        var squash: Double
        var time: Double
    }

    private var left = VectorSpring<SIMD16<Double>>(value: EyePose().v, response: 0.26, damping: 0.82)
    private var right = VectorSpring<SIMD16<Double>>(value: EyePose().v, response: 0.26, damping: 0.82)
    private var ring = VectorSpring<SIMD2<Double>>(value: .zero, response: 0.3, damping: 0.9)
    private var gaze = VectorSpring<SIMD2<Double>>(value: .zero, response: 0.14, damping: 0.9)
    private var squash = VectorSpring<SIMD2<Double>>(value: .zero, response: 0.18, damping: 0.6)

    private var lastTime: Double?
    private var nextBlink: Double = 2
    private var blinkStart: Double?
    private var doubleBlinkPending = false
    private var nextSaccade: Double = 1
    private var saccadeTarget = SIMD2<Double>(0, 0)
    private var lastEmote: Emote = .neutral

    /// `peek`: −1 / +1 slides the eyes to the left / right edge ("looking over its shoulder"
    /// while reversing camera-first), 0 = no peek.
    func step(time t: Double, emote: Emote, lookAt: CGPoint?, acceleration: Double, level: Double,
              peek: Double = 0, reduceMotion: Bool) -> Frame {
        let dt = min(1.0 / 20, max(0, t - (lastTime ?? t)))
        lastTime = t

        // Emote morph. Reduce Motion: critically damped, no overshoot.
        var target = FacePose.target(for: emote)
        if peek != 0 {
            // The eye nearer the edge opens a little; the far eye narrows, as if glancing back.
            var near = peek < 0 ? target.left : target.right
            var far = peek < 0 ? target.right : target.left
            near.height *= 1.04
            far.height *= 0.82
            far.upperLid = max(far.upperLid, 0.18)
            if peek < 0 { target.left = near; target.right = far } else { target.right = near; target.left = far }
        }
        let damping = reduceMotion ? 1.0 : 0.82
        left.damping = damping; right.damping = damping
        left.step(toward: target.left.v, dt: dt)
        right.step(toward: target.right.v, dt: dt)
        ring.step(toward: SIMD2(target.ring, level), dt: dt)

        // Gaze: a person beats wandering; wandering is saccades around the emote's resting gaze.
        var goal: SIMD2<Double>
        if peek != 0 {
            goal = SIMD2(peek * 0.98, 0.12)
        } else if let lookAt {
            goal = SIMD2(Double(lookAt.x), Double(lookAt.y)) * 0.85
        } else if reduceMotion || emote == .dizzy {
            goal = target.restingGaze
        } else {
            if t >= nextSaccade {
                let returnHome = Double.random(in: 0...1) < 0.35
                saccadeTarget = returnHome ? .zero : SIMD2(Double.random(in: -0.55...0.55), Double.random(in: -0.3...0.3))
                nextSaccade = t + Double.random(in: 1.2...3.4)
            }
            goal = target.restingGaze + saccadeTarget * (emote == .sleepy ? 0.3 : 1)
        }
        gaze.step(toward: goal, dt: dt)

        // Squash and stretch with forward acceleration (off for Reduce Motion).
        let s = reduceMotion ? 0 : (acceleration / 2).clamped(to: -1...1)
        squash.step(toward: SIMD2(s, 0), dt: dt)

        // Blinks every 3–6 s, sometimes doubled; an emote change also blinks (it reads as a thought).
        if emote != lastEmote {
            if ![.love, .dizzy].contains(emote), blinkStart == nil { blinkStart = t }
            lastEmote = emote
        }
        if blinkStart == nil, t >= nextBlink, emote != .dizzy {
            blinkStart = t
            doubleBlinkPending = Double.random(in: 0...1) < 0.15
            let sleepyFactor: Double = emote == .sleepy ? 1.6 : 1
            nextBlink = t + Double.random(in: 3...6) * sleepyFactor
        }
        var blink = 0.0
        if let start = blinkStart {
            let close = 0.07, open = 0.11
            let e = t - start
            if e < close { blink = e / close }
            else if e < close + open { blink = 1 - (e - close) / open }
            else {
                blinkStart = nil
                if doubleBlinkPending { doubleBlinkPending = false; blinkStart = t + 0.08 }
            }
            if e < 0 { blink = 0 }
        }

        return Frame(left: EyePose(v: left.value), right: EyePose(v: right.value), ring: ring.value.x, level: ring.value.y,
                     gaze: CGPoint(x: gaze.value.x, y: gaze.value.y), blink: blink, squash: squash.value.x, time: t)
    }
}
