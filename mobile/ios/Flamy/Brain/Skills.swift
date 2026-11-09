import Foundation

/// Flamy's motion skills. Each is a small closed-loop controller over `SkillContext`.
/// Speeds are deliberately low: a balancer with a phone on top should feel calm, not quick.
///
/// Two frames:
/// - **Face-forward (body)** for engaging with a person: look at me, come here. Screen-forward,
///   the person comes from the FRONT camera (ARKit user-face tracking).
/// - **Camera-first** for vision-guided travel: go to, check, follow me, obstacle stop. The rear
///   camera leads, which screen-forward means reversing (`driveCameraFirst`).
@MainActor
enum Skills {

    // MARK: Look at me (yaw only, face-forward)

    static func lookAtMe(_ ctx: SkillContext, timeout: Duration = .seconds(12)) async throws {
        ctx.setTimeout(timeout)
        guard try await search(ctx, for: { $0.perception.primaryPerson }) else {
            throw MissionError.failed("I can't see you")
        }
        var settled = 0.0
        while settled < 0.8 {
            try await ctx.tick()
            guard let person = ctx.perception.primaryPerson else { ctx.halt(); settled = 0; continue }
            let err = person.bearing
            ctx.drive(v: 0, w: (2.2 * err).clamped(to: -1.2...1.2))
            settled = abs(err) < 0.06 ? settled + ctx.dt : 0
        }
        ctx.halt()
    }

    // MARK: Come here (face-forward: Flamy arrives facing you)

    static func comeHere(_ ctx: SkillContext) async throws {
        ctx.setTimeout(.seconds(45))
        guard try await search(ctx, for: { $0.perception.primaryPerson }) else {
            throw MissionError.failed("I can't see you. Look at my face?")
        }
        var lost = 0.0, arrived = 0.0
        while arrived < 0.5 {
            try await ctx.tick()
            guard let person = ctx.perception.primaryPerson else {
                ctx.halt()
                lost += ctx.dt
                if lost > 6 { throw MissionError.failed("I lost sight of you") }
                continue
            }
            lost = 0
            let (v, w) = approach(person, standoff: 1.0, maxV: 0.25)
            ctx.drive(v: v, w: w)
            arrived = person.distance < 1.1 && abs(person.bearing) < 0.25 ? arrived + ctx.dt : 0
        }
        ctx.halt()
    }

    // MARK: Follow me (rear camera, camera-first, until stopped)

    static func followMe(_ ctx: SkillContext) async throws {
        ctx.setTimeout(.seconds(600))
        // Screen-forward and you're at the face: turn around so the camera can follow you.
        if ctx.mount == .screenForward, ctx.perception.cameraPerson == nil, ctx.perception.screenPerson != nil {
            try await rotate(ctx, by: .pi)
        }
        guard try await search(ctx, for: { $0.perception.cameraPerson }) else {
            throw MissionError.failed("I can't see anyone to follow")
        }
        var lost = 0.0
        while true {
            try await ctx.tick()
            guard let person = ctx.perception.cameraPerson else {
                ctx.halt()
                lost += ctx.dt
                if lost > 1.5 { ctx.services.emote(.curious, .seconds(1)) }
                if lost > 8 { throw MissionError.failed("I lost you") }
                continue
            }
            lost = 0
            let (v, w) = approach(person, standoff: 1.0, maxV: 0.3, allowReverse: true)
            ctx.driveCameraFirst(v: v, w: w)
        }
    }

    // MARK: Turn around

    static func turnAround(_ ctx: SkillContext) async throws {
        ctx.setTimeout(.seconds(8))
        try await rotate(ctx, by: .pi)
    }

    // MARK: Go to a place (camera-first)

    static func goTo(_ ctx: SkillContext, place: Place) async throws {
        try await goTo(ctx, target: place.pose, frame: place.frame, label: place.name, alignYaw: true)
    }

    /// Drives with the camera leading; `target.yaw` is a body heading, restored on arrival so the
    /// camera sees what it saw when the place was saved.
    static func goTo(_ ctx: SkillContext, target: Pose2D, frame: Localization.Frame, label: String,
                     alignYaw: Bool) async throws {
        ctx.setTimeout(.seconds(120))
        var blockedFor = 0.0
        var warned = false
        while true {
            try await ctx.tick()
            guard let camera = ctx.cameraPose(in: frame) else {
                ctx.halt()
                throw MissionError.failed("I don't know where I am right now")
            }
            if frame == .vio, ctx.localization.tracking == .none {
                ctx.halt()
                continue
            }
            let distance = camera.distance(to: target)
            if distance < 0.15 { break }
            let bearing = camera.relativeBearing(to: target)
            if ctx.perception.cameraSideBlocked, abs(bearing) < 0.5 {
                ctx.halt()
                blockedFor += ctx.dt
                if blockedFor > 4, !warned {
                    warned = true
                    ctx.services.emote(.surprised, .seconds(1.5))
                    Task { await ctx.services.speak("Something's in my way.") }
                }
                if blockedFor > 25 { throw MissionError.failed("My path to \(label) stayed blocked") }
                continue
            }
            blockedFor = 0
            if abs(bearing) > 0.5 {
                ctx.driveCameraFirst(v: 0, w: (1.8 * bearing).clamped(to: -1.0...1.0))   // turn on the spot first
            } else {
                let v = min(0.2, 0.45 * distance) * cos(bearing)
                ctx.driveCameraFirst(v: v, w: (1.6 * bearing).clamped(to: -0.8...0.8))
            }
        }
        ctx.release()
        if alignYaw, let pose = ctx.pose(in: frame) {
            try await rotate(ctx, by: AngleMath.wrap(target.yaw - pose.yaw))
        }
    }

    // MARK: Dance

    static func dance(_ ctx: SkillContext) async throws {
        ctx.setTimeout(.seconds(15))
        ctx.services.emote(.happy, nil)
        ctx.link.emoteLED(r: 255, g: 96, b: 32, pattern: 2)
        let moves: [(Double, Double, Duration)] = [
            (0, 1.6, .milliseconds(350)), (0, -1.6, .milliseconds(700)), (0, 1.6, .milliseconds(350)),
            (0.12, 0, .milliseconds(400)), (-0.12, 0, .milliseconds(400)),
            (0, 2.4, .milliseconds(1300)), (0, 0, .milliseconds(300)),
            (0, -1.2, .milliseconds(300)), (0, 1.2, .milliseconds(300)),
        ]
        for (index, move) in moves.enumerated() {
            if index == 5 { ctx.services.emote(.love, .seconds(1.5)) }
            ctx.drive(v: move.0, w: move.1)
            try await ctx.wait(move.2)
        }
        ctx.halt()
        ctx.link.emoteLED(r: 255, g: 96, b: 32, pattern: 0)
        ctx.services.emote(.happy, .seconds(2))
    }

    // MARK: Building blocks

    /// Turn slowly on the spot until `find` sees someone (max one full turn). True when found.
    static func search(_ ctx: SkillContext, for find: (SkillContext) -> TrackedPerson?) async throws -> Bool {
        if find(ctx) != nil { return true }
        guard ctx.perception.isRunning else { throw MissionError.failed("My camera is off") }
        ctx.services.emote(.curious, nil)
        var turned = 0.0
        while turned < 2 * .pi {
            try await ctx.tick()
            if find(ctx) != nil { ctx.halt(); return true }
            ctx.drive(v: 0, w: 0.7)
            turned += abs(ctx.robot.yawRate) * ctx.dt + (ctx.robot.isFresh ? 0 : 0.7 * ctx.dt)
        }
        ctx.halt()
        return false
    }

    /// Rotate by an angle using the best available heading.
    static func rotate(_ ctx: SkillContext, by angle: Double) async throws {
        let start = ctx.localization.bestPose.yaw
        let target = AngleMath.wrap(start + angle)
        var settled = 0.0
        while settled < 0.3 {
            try await ctx.tick()
            let err = AngleMath.wrap(target - ctx.localization.bestPose.yaw)
            ctx.drive(v: 0, w: (2.5 * err).clamped(to: -1.5...1.5))
            settled = abs(err) < 0.08 ? settled + ctx.dt : 0
        }
        ctx.halt()
    }

    /// Keep a person centred at `standoff` metres (turning first if they are well off-axis).
    /// Bearing and the returned v are in whatever frame the caller drives in.
    static func approach(_ p: TrackedPerson, standoff: Double, maxV: Double, allowReverse: Bool = false) -> (Double, Double) {
        let w = (2.0 * p.bearing).clamped(to: -1.2...1.2)
        guard abs(p.bearing) < 0.6 else { return (0, w) }
        let lower = allowReverse ? -0.15 : 0
        let v = (0.5 * (p.distance - standoff)).clamped(to: lower...maxV) * cos(p.bearing)
        return (v, w)
    }
}
