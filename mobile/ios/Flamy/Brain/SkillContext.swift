import Foundation

/// Everything a running skill may touch. Skills run on the main actor in the mission's Task,
/// write their wish into `arbiter.skillCommand`, and call `tick()` every 50 ms; `tick()` is where
/// cancellation, timeouts, safety and manual-override pauses are enforced.
@MainActor
final class SkillContext {
    let robot: RobotState
    let link: RobotLink
    let perception: Perception
    let localization: Localization
    let places: Places
    let arbiter: Arbiter
    let services: Services

    struct Services {
        var speak: @MainActor (String) async -> Void
        var emote: @MainActor (Emote, Duration?) -> Void
        var claude: @MainActor () -> ClaudeClient?
        /// Face "peeks over its shoulder" while driving camera-first (nil = stop peeking).
        var peek: @MainActor (FaceModel.Peek?) -> Void
    }

    private var deadline: ContinuousClock.Instant = .now + .seconds(60)
    private var lastTick = ContinuousClock.now
    private(set) var dt: Double = 0.05

    init(robot: RobotState, link: RobotLink, perception: Perception, localization: Localization,
         places: Places, arbiter: Arbiter, services: Services) {
        self.robot = robot
        self.link = link
        self.perception = perception
        self.localization = localization
        self.places = places
        self.arbiter = arbiter
        self.services = services
    }

    func setTimeout(_ duration: Duration) { deadline = .now + duration }

    var mount: MountOrientation { perception.mount }
    /// True when camera-first driving means reversing (the face leads the robot).
    var drivesCameraFirstInReverse: Bool { mount == .screenForward }

    /// Body frame: +v toward the face's side when screen-forward (manual-style driving).
    func drive(v: Double, w: Double) {
        arbiter.skillCommand = DriveCommand(v: v, w: w)
        if peeking { peeking = false; services.peek(nil) }
    }

    /// Camera frame: +v along the rear camera's optical axis, so vision-guided skills always
    /// move with the camera leading. Screen-forward that's reversing; turning is unchanged
    /// (a CCW body turn also turns the camera CCW). The face peeks while it reverses.
    func driveCameraFirst(v: Double, w: Double) {
        arbiter.skillCommand = DriveCommand(v: v * mount.cameraSign, w: w)
        guard drivesCameraFirstInReverse else { return }
        let side: FaceModel.Peek = w > 0.2 ? .left : (w < -0.2 ? .right : (lastPeek ?? .right))
        if !peeking || side != lastPeek {
            peeking = true
            lastPeek = side
            services.peek(side)
        }
    }

    func halt() { arbiter.skillCommand = .zero }

    func release() {
        arbiter.skillCommand = nil
        if peeking { peeking = false; services.peek(nil) }
    }

    private var peeking = false
    private var lastPeek: FaceModel.Peek?

    /// Throws if the robot must not keep moving. Requires an armed, connected robot.
    func requireReady() throws {
        guard link.isConnected else { throw MissionError.linkLost }
        if robot.isFallen { throw MissionError.safety("I fell over") }
        if robot.isEstopped { throw MissionError.safety("Emergency stop") }
        guard robot.isArmed else { throw MissionError.notArmed }
    }

    /// One 50 ms control period.
    func tick() async throws {
        try await Task.sleep(for: .milliseconds(50))
        try Task.checkCancellation()
        var pausedFor: Duration = .zero
        // A hand on the joystick pauses the skill; the deadline moves with the pause.
        while arbiter.isManualActive {
            try await Task.sleep(for: .milliseconds(100))
            try Task.checkCancellation()
            pausedFor += .milliseconds(100)
        }
        deadline += pausedFor
        try requireReady()
        if ContinuousClock.now > deadline { throw MissionError.timeout }
        let now = ContinuousClock.now
        dt = min(0.2, (now - lastTick).seconds)
        lastTick = now
    }

    func wait(_ duration: Duration) async throws {
        let end = ContinuousClock.now + duration
        while ContinuousClock.now < end { try await tick() }
    }

    /// Pose in a place's frame (VIO world or odometry). Yaw is the body heading (+x, the face
    /// side when screen-forward).
    func pose(in frame: Localization.Frame) -> Pose2D? { localization.pose(in: frame) }

    /// Pose whose yaw is the rear camera's heading: body yaw, or yaw + π when screen-forward.
    func cameraPose(in frame: Localization.Frame) -> Pose2D? {
        guard var pose = localization.pose(in: frame) else { return nil }
        if mount == .screenForward { pose.yaw = AngleMath.wrap(pose.yaw + .pi) }
        return pose
    }
}
