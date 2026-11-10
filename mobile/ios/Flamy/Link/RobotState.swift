import Foundation
import Observation

/// Live robot telemetry decoded from STATE frames, plus derived values the UI and brain use.
@MainActor
@Observable
final class RobotState {
    private(set) var telemetry = FWP1.State()
    private(set) var lastUpdate: ContinuousClock.Instant?
    /// Measured STATE receive rate.
    private(set) var rxHz: Double = 0
    /// Forward acceleration (m/s²) from the ramped speed, low-pass filtered. Drives the eye squash.
    private(set) var acceleration: Double = 0

    @ObservationIgnored private var rxCount = 0
    @ObservationIgnored private var rxWindowStart = ContinuousClock.now
    @ObservationIgnored private var lastSpeed: Double = 0

    var status: FWP1.RobotStatus { telemetry.status ?? .boot }
    var faults: FWP1.Faults { telemetry.faultSet }
    var pitchDeg: Double { telemetry.pitchDeg }
    /// Mean wheel ground speed in m/s.
    var speed: Double { (telemetry.vLeft + telemetry.vRight) / 2000 }
    var yawRate: Double { telemetry.yawRateDps * .pi / 180 }
    var batteryVolts: Double { Double(telemetry.vbatMv) / 1000 }

    /// 3S Li-ion: 9.9 V empty … 12.6 V full, roughly linear in the usable band.
    var batteryFraction: Double? {
        guard telemetry.vbatMv > 0 else { return nil }
        return min(1, max(0, (batteryVolts - 9.9) / (12.6 - 9.9)))
    }

    var isFresh: Bool {
        guard let lastUpdate else { return false }
        return ContinuousClock.now - lastUpdate < .milliseconds(600)
    }

    var isArmed: Bool { [.armedWait, .balancing, .wheelsTest, .active, .gettingUp].contains(status) }
    var isFallen: Bool { status == .fallen }
    var isEstopped: Bool { status == .estop }
    var phoneOwnsRobot: Bool { telemetry.owner == FWP1.Source.phone.rawValue }

    /// Odometry pose in metres / radians (robot frame from boot).
    var odometry: Pose2D {
        Pose2D(x: telemetry.xMm / 1000, y: telemetry.yMm / 1000, yaw: telemetry.headingDeg * .pi / 180)
    }

    func apply(_ state: FWP1.State) {
        let now = ContinuousClock.now
        if let last = lastUpdate {
            let dt = (now - last).seconds
            if dt > 0.001 {
                let v = (state.vLeft + state.vRight) / 2000
                let a = (v - lastSpeed) / dt
                acceleration += (max(-4, min(4, a)) - acceleration) * 0.15
                lastSpeed = v
            }
        }
        telemetry = state
        lastUpdate = now
        rxCount += 1
        let window = now - rxWindowStart
        if window >= .seconds(1) {
            rxHz = Double(rxCount) / window.seconds
            rxCount = 0
            rxWindowStart = now
        }
    }

    func reset() {
        telemetry = FWP1.State()
        lastUpdate = nil
        rxHz = 0
        acceleration = 0
    }

    /// The STATE dict as `protocol.to_dict` names it (Studio relay).
    func studioDictionary() -> [String: Any] {
        let s = telemetry
        return [
            "type": "state", "t_ms": s.tMs, "pitch_deg": s.pitchDeg, "pitch_rate_dps": s.pitchRateDps,
            "yaw_rate_dps": s.yawRateDps, "v_left": s.vLeft, "v_right": s.vRight, "x_mm": s.xMm, "y_mm": s.yMm,
            "heading_deg": s.headingDeg, "vbat_mv": s.vbatMv, "state": s.state, "faults": s.faults,
            "owner": s.owner, "cmd_v": s.cmdV, "cmd_w": s.cmdW, "loop_us": s.loopUs,
            "state_name": status.wireName, "fault_names": faults.names, "rx_hz": rxHz,
        ]
    }
}

extension Duration {
    var seconds: Double {
        Double(components.seconds) + Double(components.attoseconds) / 1e18
    }
}
