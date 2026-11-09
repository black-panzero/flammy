import Foundation
import Observation

/// Pose estimate: ARKit VIO when tracking is normal, dead-reckoned through wheel odometry
/// while it is limited (light fusion: VIO is the anchor, odometry bridges the gaps).
@MainActor
@Observable
final class Localization {
    enum Frame: String, Codable, Sendable { case vio, odometry }

    private(set) var tracking: TrackingQuality = .none
    private(set) var trackingReason: String?
    /// Best pose in the VIO world frame (bridged by odometry), if VIO has ever been good.
    private(set) var vioPose: Pose2D?
    private(set) var odometryPose: Pose2D = .zero
    private(set) var cameraPosition: SIMD3<Float>?

    @ObservationIgnored private var lastGoodVIO: Pose2D?
    @ObservationIgnored private var odometryAtLastGoodVIO: Pose2D?
    @ObservationIgnored private var lastVIOTime: TimeInterval = 0

    /// Pose in the frame a place was recorded in.
    func pose(in frame: Frame) -> Pose2D? {
        switch frame {
        case .vio: vioPose
        case .odometry: odometryPose
        }
    }

    /// The frame new places should be saved in.
    var preferredFrame: Frame { tracking == .normal ? .vio : .odometry }

    var bestPose: Pose2D { vioPose ?? odometryPose }

    func update(vio sample: VIOSample) {
        tracking = sample.tracking
        trackingReason = sample.trackingReason
        lastVIOTime = sample.timestamp
        cameraPosition = sample.position
        if sample.tracking == .normal {
            // Light low-pass on yaw/position to tame VIO jitter from the balancing wobble.
            if let previous = vioPose {
                let a = 0.6
                let yaw = previous.yaw + AngleMath.wrap(sample.pose.yaw - previous.yaw) * a
                vioPose = Pose2D(x: previous.x + (sample.pose.x - previous.x) * a,
                                 y: previous.y + (sample.pose.y - previous.y) * a, yaw: AngleMath.wrap(yaw))
            } else {
                vioPose = sample.pose
            }
            lastGoodVIO = vioPose
            odometryAtLastGoodVIO = odometryPose
        }
    }

    func update(odometry: Pose2D) {
        odometryPose = odometry
        // Bridge limited / lost VIO with the wheel delta since the last good VIO pose.
        guard tracking != .normal, let anchor = lastGoodVIO, let odomAnchor = odometryAtLastGoodVIO else { return }
        let delta = odometry.relative(to: odomAnchor)
        vioPose = anchor.composed(with: delta)
    }

    func markVIOLost() {
        tracking = .none
    }
}
