import Foundation
import Observation

/// Decides, 20 times a second, who drives Flamy.
///
/// Priority: safety reflexes > user manual drive (joystick, then Studio) > active skill > idle.
/// Safety can only ever reduce motion; it never adds any.
@MainActor
@Observable
final class Arbiter {
    enum Source: String, Sendable { case none, safety, manual, studio, skill }

    private(set) var activeSource: Source = .none
    private(set) var safetyNote: String?

    @ObservationIgnored private var manual: (command: DriveCommand, at: ContinuousClock.Instant)?
    @ObservationIgnored private var studio: (command: DriveCommand, at: ContinuousClock.Instant)?
    @ObservationIgnored var skillCommand: DriveCommand?

    private let robot: RobotState
    private let perception: Perception

    /// Absolute caps regardless of who asks (robot.yaml drive limits).
    let maxSpeed = RobotLimits.maxSpeed
    let maxTurn = RobotLimits.maxTurn

    init(robot: RobotState, perception: Perception) {
        self.robot = robot
        self.perception = perception
    }

    /// The joystick holds this while touched and clears it on release / disappear. (If the app
    /// stalls, the link loop stalls too, and the robot's 300 ms DRIVE TTL stops it.)
    func setManual(_ command: DriveCommand?) {
        manual = command.map { ($0, .now) }
    }

    func setStudio(_ command: DriveCommand) {
        studio = (command, .now)
    }

    var isManualActive: Bool { manual != nil }

    func clearAll() {
        manual = nil
        studio = nil
        skillCommand = nil
    }

    /// Called by RobotLink's 20 Hz loop.
    func resolve() -> DriveCommand? {
        // 1. Reflexes that forbid motion entirely.
        if robot.isEstopped || robot.isFallen || !robot.isArmed {
            set(.safety, note: robot.isFallen ? "Fallen" : nil)
            return nil
        }
        if abs(robot.pitchDeg) > 20 {
            set(.safety, note: "Recovering balance")
            return .zero
        }

        // 2–4. Pick the highest-priority live request.
        var source = Source.none
        var command: DriveCommand?
        if let m = manual?.command {
            source = .manual; command = m
        } else if let s = fresh(studio) {
            source = .studio; command = s
        } else if let k = skillCommand {
            source = .skill; command = k
        }
        guard var cmd = command else {
            set(.none, note: nil)
            return nil
        }

        // Reflexes that limit motion.
        var note: String?
        // Obstacle stop works on the camera side only: forward when the camera leads,
        // reverse when the face leads (camera-first skills drive backward).
        if perception.cameraSideBlocked, cmd.v * perception.mount.cameraSign > 0 {
            cmd.v = 0
            note = "Something's in the way"
        }
        if robot.faults.contains(.lowBattery) {
            cmd.v *= 0.5
            cmd.w *= 0.6
        }
        set(note == nil ? source : .safety, note: note)
        return cmd.clamped(maxV: maxSpeed, maxW: maxTurn)
    }

    private func fresh(_ entry: (command: DriveCommand, at: ContinuousClock.Instant)?) -> DriveCommand? {
        guard let entry, ContinuousClock.now - entry.at < .milliseconds(300) else { return nil }
        return entry.command
    }

    private func set(_ source: Source, note: String?) {
        if activeSource != source { activeSource = source }
        if safetyNote != note { safetyNote = note }
    }
}
