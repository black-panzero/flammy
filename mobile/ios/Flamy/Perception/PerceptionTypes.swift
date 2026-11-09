import CoreGraphics
import Foundation
import ImageIO

struct Detection: Sendable, Equatable {
    enum Kind: String, Sendable { case person, face }
    let kind: Kind
    /// Normalised to the upright image, top-left origin.
    let box: CGRect
    let confidence: Float
}

/// One Vision pass (~10 Hz).
struct VisionResult: Sendable {
    var detections: [Detection]
    /// Field of view of the upright image, radians.
    var hfov: Double
    var vfov: Double
    var timestamp: TimeInterval
}

enum TrackingQuality: String, Sendable {
    case normal, limited, none
}

/// VIO pose sample from ARKit (~15 Hz).
struct VIOSample: Sendable {
    var pose: Pose2D
    var cameraHeight: Float
    var tracking: TrackingQuality
    var trackingReason: String?
    var position: SIMD3<Float>
    var timestamp: TimeInterval
}

/// The person looking at the screen, from ARKit user-face tracking (front TrueDepth camera).
struct UserFace: Sendable, Equatable {
    /// Angle of the face from the screen normal, radians: + = towards the screen's right / top.
    var horizontal: Double
    var vertical: Double
    var distance: Double
    var timestamp: TimeInterval
}

/// Something we can steer toward, in Flamy's body frame.
struct TrackedPerson: Sendable, Equatable {
    enum Source: String, Sendable { case camera, userFace }
    /// Radians, + = to Flamy's left.
    var bearing: Double
    /// Metres (estimated).
    var distance: Double
    var confidence: Double
    var source: Source
}

/// A named world anchor update (relocalisation moves anchors).
struct AnchorUpdate: Sendable {
    var id: UUID
    var pose: Pose2D
}

/// How the UI is oriented, so camera axes map onto screen axes correctly.
enum ScreenOrientation: Sendable {
    case portrait, portraitUpsideDown, landscapeLeft, landscapeRight

    /// Orientation for Vision on the rear camera's `capturedImage` (sensor is landscape, Home button right).
    var rearImageOrientation: CGImagePropertyOrientation {
        switch self {
        case .portrait: .right
        case .portraitUpsideDown: .left
        case .landscapeRight: .up      // UIInterfaceOrientation.landscapeRight: Home button on the right
        case .landscapeLeft: .down
        }
    }

    var isPortrait: Bool { self == .portrait || self == .portraitUpsideDown }

    /// Screen right / up expressed in ARKit camera space (x toward Home button, y up in landscape-right).
    var screenAxes: (right: SIMD3<Float>, up: SIMD3<Float>) {
        switch self {
        case .portrait: (SIMD3(0, 1, 0), SIMD3(-1, 0, 0))
        case .portraitUpsideDown: (SIMD3(0, -1, 0), SIMD3(1, 0, 0))
        case .landscapeRight: (SIMD3(1, 0, 0), SIMD3(0, 1, 0))
        case .landscapeLeft: (SIMD3(-1, 0, 0), SIMD3(0, -1, 0))
        }
    }
}
