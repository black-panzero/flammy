import Foundation
import simd

/// Planar pose: metres, radians, yaw CCW-positive seen from above (matches FWP1 heading).
struct Pose2D: Sendable, Equatable, Codable {
    var x: Double
    var y: Double
    var yaw: Double

    static let zero = Pose2D(x: 0, y: 0, yaw: 0)

    func distance(to other: Pose2D) -> Double { hypot(other.x - x, other.y - y) }

    /// Bearing from this pose to `other`, relative to this pose's heading (−π…π, + = left).
    func relativeBearing(to other: Pose2D) -> Double {
        AngleMath.wrap(atan2(other.y - y, other.x - x) - yaw)
    }

    /// `self ⊕ delta` — compose a relative motion expressed in this pose's frame.
    func composed(with delta: Pose2D) -> Pose2D {
        let c = cos(yaw), s = sin(yaw)
        return Pose2D(x: x + c * delta.x - s * delta.y, y: y + s * delta.x + c * delta.y, yaw: AngleMath.wrap(yaw + delta.yaw))
    }

    /// `self ⊖ origin` — this pose expressed in `origin`'s frame.
    func relative(to origin: Pose2D) -> Pose2D {
        let dx = x - origin.x, dy = y - origin.y
        let c = cos(-origin.yaw), s = sin(-origin.yaw)
        return Pose2D(x: c * dx - s * dy, y: s * dx + c * dy, yaw: AngleMath.wrap(yaw - origin.yaw))
    }
}

enum AngleMath {
    static func wrap(_ a: Double) -> Double {
        var r = a.truncatingRemainder(dividingBy: 2 * .pi)
        if r > .pi { r -= 2 * .pi }
        if r < -.pi { r += 2 * .pi }
        return r
    }
    static func degrees(_ r: Double) -> Double { r * 180 / .pi }
    static func radians(_ d: Double) -> Double { d * .pi / 180 }
}

/// A body-frame velocity request: m/s forward, rad/s CCW.
struct DriveCommand: Sendable, Equatable {
    var v: Double
    var w: Double

    static let zero = DriveCommand(v: 0, w: 0)
    var isZero: Bool { abs(v) < 0.005 && abs(w) < 0.01 }

    func clamped(maxV: Double, maxW: Double) -> DriveCommand {
        DriveCommand(v: v.clamped(to: -maxV...maxV), w: w.clamped(to: -maxW...maxW))
    }
}

extension Comparable {
    func clamped(to range: ClosedRange<Self>) -> Self { min(max(self, range.lowerBound), range.upperBound) }
}

extension simd_float4x4 {
    var translation: SIMD3<Float> { SIMD3(columns.3.x, columns.3.y, columns.3.z) }
}

/// Body-level limits from robots/flamy/robot.yaml (`drive.max_speed_m_s`, `drive.max_turn_rad_s`).
/// The firmware's `max_speed_mm_s` is wheel headroom for balancing, not a driving speed.
enum RobotLimits {
    static let maxSpeed = 0.6   // m/s
    static let maxTurn = 3.0    // rad/s
}
