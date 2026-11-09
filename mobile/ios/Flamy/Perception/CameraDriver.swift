import ARKit
import CoreImage
import Foundation
import ImageIO
import os
import Vision

/// Owns the single ARSession. ARKit owns the rear camera, so this is also the only camera feed:
/// `ARFrame.capturedImage` is fed to Vision (no second AVCaptureSession).
///
/// Runs on its own serial delegate queue, never the main thread. It never stores an ARFrame
/// (that starves ARKit's buffer pool); at most one pixel buffer is in flight for Vision at a time.
/// Results leave through `@Sendable` handlers that hop to the main actor.
final class CameraDriver: NSObject, ARSessionDelegate, @unchecked Sendable {
    struct Handlers: Sendable {
        var vio: @Sendable (VIOSample) -> Void
        var vision: @Sendable (VisionResult) -> Void
        var userFace: @Sendable (UserFace?) -> Void
        var obstacle: @Sendable (_ points: Int) -> Void
        var studioFrame: @Sendable (_ jpeg: Data, _ width: Int, _ height: Int) -> Void
        var anchors: @Sendable ([AnchorUpdate]) -> Void
    }

    private struct Shared {
        var orientation: ScreenOrientation = .portrait
        var cameraForward = false   // default mount: screen forward
        var visionBusy = false
        var lastVision: TimeInterval = 0
        var lastVIO: TimeInterval = 0
        var lastStudioFrame: TimeInterval = 0
        var lastFace: TimeInterval = 0
        var faceVisible = false
        var wantsStudioFrames = false
        var captures: [@Sendable (Data?) -> Void] = []
        var running = false
    }

    /// Camera height above the floor when docked (axle 45 mm + mount 260 mm + lens offset).
    static let cameraHeight: Float = 0.33

    static var isSupported: Bool { ARWorldTrackingConfiguration.isSupported }

    private let session = ARSession()
    private let delegateQueue = DispatchQueue(label: "ai.perceptx.flamy.ar", qos: .userInitiated)
    private let visionQueue = DispatchQueue(label: "ai.perceptx.flamy.vision", qos: .userInitiated)
    private let shared = OSAllocatedUnfairLock(initialState: Shared())
    private let ciContext = CIContext(options: [.cacheIntermediates: false])
    private let handlers: Handlers

    init(handlers: Handlers) {
        self.handlers = handlers
        super.init()
        session.delegate = self
        session.delegateQueue = delegateQueue
    }

    // MARK: Control (callable from any thread)

    func run(worldMap: ARWorldMap?) {
        guard Self.isSupported else { return }
        let config = ARWorldTrackingConfiguration()
        config.worldAlignment = .gravity
        config.planeDetection = [.horizontal]
        // Front TrueDepth face tracking alongside rear-camera world tracking (A12+ with TrueDepth).
        config.userFaceTrackingEnabled = ARWorldTrackingConfiguration.supportsUserFaceTracking
        config.initialWorldMap = worldMap
        // Smallest format at or above 1280 px wide keeps the A15 cool on long docked sessions.
        let formats = ARWorldTrackingConfiguration.supportedVideoFormats
            .sorted { $0.imageResolution.width < $1.imageResolution.width }
        if let format = formats.first(where: { $0.imageResolution.width >= 1280 }) ?? formats.first {
            config.videoFormat = format
        }
        shared.withLock { $0.running = true }
        session.run(config, options: worldMap == nil ? [] : [.resetTracking, .removeExistingAnchors])
    }

    func pause() {
        shared.withLock { $0.running = false }
        session.pause()
    }

    func setOrientation(_ orientation: ScreenOrientation) { shared.withLock { $0.orientation = orientation } }
    func setCameraForward(_ forward: Bool) { shared.withLock { $0.cameraForward = forward } }
    func setWantsStudioFrames(_ wants: Bool) { shared.withLock { $0.wantsStudioFrames = wants } }

    /// Next frame as a JPEG (long side ≤ 1280 px). Resolves `nil` when the camera isn't running.
    func capturePhoto(_ completion: @escaping @Sendable (Data?) -> Void) {
        let running = shared.withLock { state -> Bool in
            if state.running { state.captures.append(completion) }
            return state.running
        }
        if !running { completion(nil) }
    }

    func addAnchor(id: UUID, transform: simd_float4x4) {
        session.add(anchor: ARAnchor(name: "place:\(id.uuidString)", transform: transform))
    }

    func removeAnchor(id: UUID) {
        let name = "place:\(id.uuidString)"
        delegateQueue.async { [self] in
            for anchor in session.currentFrame?.anchors ?? [] where anchor.name == name {
                session.remove(anchor: anchor)
            }
        }
    }

    var currentCameraTransform: simd_float4x4? { session.currentFrame?.camera.transform }

    /// Archives the current world map (for Places). Calls back with `nil` if mapping is too sparse.
    func saveWorldMap(_ completion: @escaping @Sendable (Data?) -> Void) {
        session.getCurrentWorldMap { map, error in
            if let error { Log.perception.info("world map: \(error.localizedDescription, privacy: .public)") }
            let data = map.flatMap { try? NSKeyedArchiver.archivedData(withRootObject: $0, requiringSecureCoding: true) }
            completion(data)
        }
    }

    static func loadWorldMap(_ data: Data) -> ARWorldMap? {
        try? NSKeyedUnarchiver.unarchivedObject(ofClass: ARWorldMap.self, from: data)
    }

    // MARK: ARSessionDelegate (delegate queue)

    func session(_ session: ARSession, didUpdate frame: ARFrame) {
        let t = frame.timestamp
        let snapshot = shared.withLock { $0 }
        let camera = frame.camera.transform

        // VIO pose at ~15 Hz.
        if t - snapshot.lastVIO >= 1.0 / 15 {
            shared.withLock { $0.lastVIO = t }
            handlers.vio(Self.vioSample(frame: frame, cameraForward: snapshot.cameraForward))
        }

        // User face (front camera) at ~15 Hz; report disappearance once.
        if t - snapshot.lastFace >= 1.0 / 15 {
            let face = frame.anchors.lazy.compactMap { $0 as? ARFaceAnchor }.first { $0.isTracked }
            let user = face.map { Self.userFace($0, camera: camera, orientation: snapshot.orientation, t: t) }
            shared.withLock { $0.lastFace = t; $0.faceVisible = user != nil }
            if user != nil || snapshot.faceVisible { handlers.userFace(user) }
        }

        let wantsVision = !snapshot.visionBusy && t - snapshot.lastVision >= 0.1
        let wantsStudio = snapshot.wantsStudioFrames && t - snapshot.lastStudioFrame >= 0.25
        let wantsCapture = !snapshot.captures.isEmpty
        guard wantsVision || wantsStudio || wantsCapture else { return }

        // Obstacle check from the sparse feature cloud, alongside each Vision pass.
        if wantsVision, let points = frame.rawFeaturePoints?.points {
            handlers.obstacle(Self.obstaclePoints(points, camera: camera))
        }

        let captures: [@Sendable (Data?) -> Void] = shared.withLock { state in
            if wantsVision { state.visionBusy = true; state.lastVision = t }
            if wantsStudio { state.lastStudioFrame = t }
            defer { state.captures.removeAll() }
            return state.captures
        }
        nonisolated(unsafe) let buffer = frame.capturedImage
        let orientation = snapshot.orientation.rearImageOrientation
        let fov = Self.fieldOfView(frame.camera, orientation: snapshot.orientation)

        visionQueue.async { [self] in
            if wantsVision {
                let detections = Self.detect(in: buffer, orientation: orientation)
                handlers.vision(VisionResult(detections: detections, hfov: fov.h, vfov: fov.v, timestamp: t))
                shared.withLock { $0.visionBusy = false }
            }
            if wantsStudio || !captures.isEmpty {
                let image = CIImage(cvPixelBuffer: buffer).oriented(orientation)
                if wantsStudio, let small = encodeJPEG(image, maxSide: 640, quality: 0.6) {
                    handlers.studioFrame(small.data, small.width, small.height)
                }
                if !captures.isEmpty {
                    let photo = encodeJPEG(image, maxSide: 1280, quality: 0.75)?.data
                    for capture in captures { capture(photo) }
                }
            }
        }
    }

    func session(_ session: ARSession, didUpdate anchors: [ARAnchor]) {
        let cameraForward = shared.withLock { $0.cameraForward }
        let updates = anchors.compactMap { anchor -> AnchorUpdate? in
            guard let name = anchor.name, name.hasPrefix("place:"),
                  let id = UUID(uuidString: String(name.dropFirst(6))) else { return nil }
            return AnchorUpdate(id: id, pose: Self.planarPose(anchor.transform, cameraForward: cameraForward))
        }
        if !updates.isEmpty { handlers.anchors(updates) }
    }

    func session(_ session: ARSession, didFailWithError error: Error) {
        Log.perception.error("ARSession failed: \(error.localizedDescription, privacy: .public)")
    }

    // MARK: Pure helpers

    /// ARKit world (y up) → plane (x, −z), yaw CCW from above. Forward is the rear camera's
    /// optical axis (−Z) when the camera faces forward, else the screen normal (+Z).
    static func planarPose(_ m: simd_float4x4, cameraForward: Bool) -> Pose2D {
        let z = SIMD3(m.columns.2.x, m.columns.2.y, m.columns.2.z)
        let forward = cameraForward ? -z : z
        let yaw = atan2(Double(-forward.z), Double(forward.x))
        return Pose2D(x: Double(m.columns.3.x), y: Double(-m.columns.3.z), yaw: yaw)
    }

    private static func vioSample(frame: ARFrame, cameraForward: Bool) -> VIOSample {
        let quality: TrackingQuality
        var reason: String?
        switch frame.camera.trackingState {
        case .normal: quality = .normal
        case .notAvailable: quality = .none
        case .limited(let why):
            quality = .limited
            reason = switch why {
            case .initializing: "Getting my bearings"
            case .relocalizing: "Recognising the room"
            case .excessiveMotion: "Moving too fast to see"
            case .insufficientFeatures: "Too dark or plain to see"
            @unknown default: "Limited tracking"
            }
        }
        let m = frame.camera.transform
        return VIOSample(pose: planarPose(m, cameraForward: cameraForward), cameraHeight: m.columns.3.y,
                         tracking: quality, trackingReason: reason, position: m.translation, timestamp: frame.timestamp)
    }

    private static func userFace(_ anchor: ARFaceAnchor, camera: simd_float4x4,
                                 orientation: ScreenOrientation, t: TimeInterval) -> UserFace {
        let local = camera.inverse * anchor.transform
        let p = local.translation               // camera space: the viewer sits at +Z
        let axes = orientation.screenAxes
        let right = simd_dot(p, axes.right), up = simd_dot(p, axes.up)
        let depth = max(0.05, p.z)
        return UserFace(horizontal: Double(atan2(right, depth)), vertical: Double(atan2(up, depth)),
                        distance: Double(simd_length(p)), timestamp: t)
    }

    private static func fieldOfView(_ camera: ARCamera, orientation: ScreenOrientation) -> (h: Double, v: Double) {
        let fx = Double(camera.intrinsics.columns.0.x), fy = Double(camera.intrinsics.columns.1.y)
        let w = Double(camera.imageResolution.width), h = Double(camera.imageResolution.height)
        guard fx > 0, fy > 0 else { return (1.0, 1.25) }
        let sensorH = 2 * atan(w / (2 * fx)), sensorV = 2 * atan(h / (2 * fy))
        return orientation.isPortrait ? (sensorV, sensorH) : (sensorH, sensorV)
    }

    /// Feature points in a box 12–60 cm along the rear camera's axis (whichever way the mount points it), ±18 cm wide, 4–50 cm above the floor.
    private static func obstaclePoints(_ points: [SIMD3<Float>], camera: simd_float4x4) -> Int {
        let origin = camera.translation
        let z = SIMD3(camera.columns.2.x, 0, camera.columns.2.z)
        guard simd_length(z) > 0.1 else { return 0 }
        let forward = simd_normalize(-z)
        let left = SIMD3(forward.z, 0, -forward.x)
        let floorY = origin.y - cameraHeight
        var count = 0
        for p in points {
            let d = p - origin
            let along = simd_dot(d, forward), side = simd_dot(d, left), height = p.y - floorY
            if along > 0.12, along < 0.6, abs(side) < 0.18, height > 0.04, height < 0.5 { count += 1 }
        }
        return count
    }

    private static func detect(in buffer: CVPixelBuffer, orientation: CGImagePropertyOrientation) -> [Detection] {
        let humans = VNDetectHumanRectanglesRequest()
        humans.upperBodyOnly = true
        let faces = VNDetectFaceRectanglesRequest()
        let handler = VNImageRequestHandler(cvPixelBuffer: buffer, orientation: orientation, options: [:])
        do {
            try handler.perform([humans, faces])
        } catch {
            return []
        }
        func flip(_ r: CGRect) -> CGRect { CGRect(x: r.minX, y: 1 - r.maxY, width: r.width, height: r.height) }
        let people = (humans.results ?? []).map { Detection(kind: .person, box: flip($0.boundingBox), confidence: $0.confidence) }
        let found = (faces.results ?? []).map { Detection(kind: .face, box: flip($0.boundingBox), confidence: $0.confidence) }
        return people + found
    }

    private func encodeJPEG(_ image: CIImage, maxSide: CGFloat, quality: CGFloat) -> (data: Data, width: Int, height: Int)? {
        let extent = image.extent
        let scale = min(1, maxSide / max(extent.width, extent.height))
        let scaled = image.transformed(by: CGAffineTransform(scaleX: scale, y: scale))
        let space = CGColorSpace(name: CGColorSpace.sRGB) ?? CGColorSpaceCreateDeviceRGB()
        let options = [CIImageRepresentationOption(rawValue: kCGImageDestinationLossyCompressionQuality as String): quality]
        guard let data = ciContext.jpegRepresentation(of: scaled, colorSpace: space, options: options) else { return nil }
        return (data, Int(scaled.extent.width), Int(scaled.extent.height))
    }
}
