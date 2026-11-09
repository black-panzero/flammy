import SwiftUI

/// Flamy's procedural eyes. A `TimelineView` drives `FaceAnimator`, a `Canvas` draws the frame.
struct FaceCanvas: View {
    var emote: Emote
    var lookAt: CGPoint?
    var acceleration: Double = 0
    var level: Double = 0
    var peek: FaceModel.Peek?
    /// Smaller faces (pairing, onboarding) use a slightly calmer frame rate.
    var compact = false

    @State private var animator = FaceAnimator()
    @Environment(\.accessibilityReduceMotion) private var reduceMotion

    var body: some View {
        TimelineView(.animation(minimumInterval: compact ? 1.0 / 30 : nil)) { timeline in
            let frame = animator.step(time: timeline.date.timeIntervalSinceReferenceDate, emote: emote, lookAt: lookAt,
                                      acceleration: acceleration, level: level,
                                      peek: peek == .left ? -1 : (peek == .right ? 1 : 0), reduceMotion: reduceMotion)
            Canvas { context, size in
                FaceRenderer.draw(frame, in: &context, size: size, spinSpiral: !reduceMotion)
            }
        }
        .accessibilityElement()
        .accessibilityLabel("Flamy")
        .accessibilityValue(Self.description(of: emote))
    }

    static func description(of emote: Emote) -> String {
        switch emote {
        case .neutral: "Calm, looking around"
        case .happy: "Happy"
        case .curious: "Curious"
        case .focused: "Concentrating"
        case .surprised: "Surprised"
        case .sleepy: "Sleepy"
        case .sad: "Sad"
        case .love: "Full of love"
        case .dizzy: "Dizzy, has fallen over"
        case .listening: "Listening"
        case .thinking: "Thinking"
        }
    }
}

enum FaceRenderer {
    static func draw(_ f: FaceAnimator.Frame, in ctx: inout GraphicsContext, size: CGSize, spinSpiral: Bool) {
        guard size.width > 10, size.height > 10 else { return }
        let portrait = size.height >= size.width
        let base = portrait ? size.width * 0.2 : min(size.height * 0.3, size.width * 0.15)
        let halfSpacing = portrait ? size.width * 0.19 : base * 1.15
        let center = CGPoint(x: size.width / 2, y: size.height * (portrait ? 0.42 : 0.47))
        let gazeOffset = CGPoint(x: f.gaze.x * base * 0.6, y: -f.gaze.y * base * 0.42)

        // Squash on acceleration: wider and shorter, pressed slightly back.
        let s = abs(f.squash)
        let sx = 1 + 0.08 * s, sy = 1 - 0.14 * s
        let squashShift = -f.squash * base * 0.05

        for (pose, side) in [(f.left, -1.0), (f.right, 1.0)] {
            // Perspective: the eye nearer the gaze direction grows a touch.
            let perspective = 1 + 0.06 * f.gaze.x * side
            let w = base * pose.width * sx * perspective
            let h = max(base * 0.05, base * 1.3 * pose.height * sy * perspective * (1 - 0.92 * f.blink))
            let cx = center.x + side * halfSpacing + gazeOffset.x + pose.dx * base
            let cy = center.y + gazeOffset.y + pose.dy * base + squashShift
            let rect = CGRect(x: cx - w / 2, y: cy - h / 2, width: w, height: h)
            drawEye(pose, in: rect, innerSign: -side, blink: f.blink, time: f.time, base: base, spin: spinSpiral, ctx: &ctx)
        }

        if f.ring > 0.01 {
            let r = base * 0.15 * (1 + 0.4 * f.level)
            let ringCenter = CGPoint(x: center.x + gazeOffset.x * 0.5, y: center.y + base * 1.25)
            let circle = Path(ellipseIn: CGRect(x: ringCenter.x - r, y: ringCenter.y - r, width: 2 * r, height: 2 * r))
            ctx.stroke(circle, with: .color(Theme.Palette.ember.opacity(f.ring)), lineWidth: max(2, base * 0.035))
        }
    }

    private static func drawEye(_ pose: EyePose, in rect: CGRect, innerSign: Double, blink: Double, time: Double,
                                base: CGFloat, spin: Bool, ctx: inout GraphicsContext) {
        let eye = Theme.Palette.eye
        let heart = pose.heart.clamped(to: 0...1), spiral = pose.spiral.clamped(to: 0...1)
        let plain = (1 - heart) * (1 - spiral)

        if plain > 0.01 {
            ctx.drawLayer { layer in
                layer.opacity = plain
                let radius = min(rect.width, rect.height) / 2 * pose.corner.clamped(to: 0.05...1)
                layer.fill(Path(roundedRect: rect, cornerRadius: radius, style: .continuous), with: .color(eye))
                layer.blendMode = .destinationOut
                if pose.upperLid > 0.005 {
                    layer.fill(upperLid(rect, amount: pose.upperLid, tilt: pose.lidTilt, innerSign: innerSign), with: .color(.black))
                }
                if pose.lowerLid > 0.005 {
                    let lift = rect.height * pose.lowerLid.clamped(to: 0...1) * 0.95
                    let ellipse = CGRect(x: rect.midX - rect.width * 0.85, y: rect.maxY - lift,
                                         width: rect.width * 1.7, height: rect.height * 1.2)
                    layer.fill(Path(ellipseIn: ellipse), with: .color(.black))
                }
            }
        }

        if heart > 0.01 {
            ctx.drawLayer { layer in
                layer.opacity = heart
                let side = min(rect.width, rect.height * 0.9) * (0.75 + 0.25 * heart) * (1 - 0.6 * blink)
                let box = CGRect(x: rect.midX - side / 2, y: rect.midY - side / 2, width: side, height: side)
                layer.fill(heartPath(in: box), with: .color(eye))
            }
        }

        if spiral > 0.01 {
            ctx.drawLayer { layer in
                layer.opacity = spiral
                let r = min(rect.width, rect.height) * 0.48
                let angle = spin ? time * 4 * innerSign : 0
                layer.stroke(spiralPath(center: CGPoint(x: rect.midX, y: rect.midY), radius: r, rotation: angle),
                             with: .color(eye), style: StrokeStyle(lineWidth: max(2, base * 0.085), lineCap: .round))
            }
        }
    }

    /// Region above a sloped lid line. `innerSign` is +1 when the inner corner is toward +x.
    private static func upperLid(_ rect: CGRect, amount: Double, tilt: Double, innerSign: Double) -> Path {
        let y = rect.minY + rect.height * amount.clamped(to: 0...1)
        let slope = tan(tilt.clamped(to: -0.8...0.8)) * innerSign
        let left = CGPoint(x: rect.minX - 4, y: y + slope * (rect.minX - 4 - rect.midX))
        let right = CGPoint(x: rect.maxX + 4, y: y + slope * (rect.maxX + 4 - rect.midX))
        var p = Path()
        p.move(to: CGPoint(x: rect.minX - 4, y: rect.minY - rect.height))
        p.addLine(to: CGPoint(x: rect.maxX + 4, y: rect.minY - rect.height))
        p.addLine(to: right)
        p.addLine(to: left)
        p.closeSubpath()
        return p
    }

    private static func heartPath(in r: CGRect) -> Path {
        var p = Path()
        let w = r.width, h = r.height
        p.move(to: CGPoint(x: r.midX, y: r.minY + h * 0.95))
        p.addCurve(to: CGPoint(x: r.minX, y: r.minY + h * 0.32),
                   control1: CGPoint(x: r.midX - w * 0.1, y: r.minY + h * 0.82),
                   control2: CGPoint(x: r.minX, y: r.minY + h * 0.6))
        p.addArc(center: CGPoint(x: r.minX + w * 0.25, y: r.minY + h * 0.3), radius: w * 0.25,
                 startAngle: .degrees(175), endAngle: .degrees(355), clockwise: false)
        p.addArc(center: CGPoint(x: r.minX + w * 0.75, y: r.minY + h * 0.3), radius: w * 0.25,
                 startAngle: .degrees(185), endAngle: .degrees(5), clockwise: false)
        p.addCurve(to: CGPoint(x: r.midX, y: r.minY + h * 0.95),
                   control1: CGPoint(x: r.maxX, y: r.minY + h * 0.6),
                   control2: CGPoint(x: r.midX + w * 0.1, y: r.minY + h * 0.82))
        p.closeSubpath()
        return p
    }

    private static func spiralPath(center: CGPoint, radius: CGFloat, rotation: Double) -> Path {
        var p = Path()
        let turns = 2.6, steps = 90
        for i in 0...steps {
            let t = Double(i) / Double(steps)
            let a = rotation + t * turns * 2 * .pi
            let r = radius * t
            let point = CGPoint(x: center.x + r * cos(a), y: center.y + r * sin(a))
            i == 0 ? p.move(to: point) : p.addLine(to: point)
        }
        return p
    }
}
