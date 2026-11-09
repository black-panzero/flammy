import ARKit
import Foundation
import Observation

/// Main-actor view of what Flamy sees: people (rear camera, Vision), the person at the screen
/// (front camera, ARKit face tracking), obstacles (ARKit feature points) and the VIO pose.
@MainActor
@Observable
final class Perception {
    private(set) var isRunning = false
    private(set) var vision = VisionResult(detections: [], hfov: 0.95, vfov: 1.2, timestamp: 0)
    private(set) var userFace: UserFace?
    private(set) var obstaclePoints = 0
    private(set) var lastVIO: VIOSample?
    private(set) var lastVisionAt: ContinuousClock.Instant?
    private(set) var lastFaceAt: ContinuousClock.Instant?

    @ObservationIgnored var onVIO: (@MainActor (VIOSample) -> Void)?
    @ObservationIgnored var onAnchors: (@MainActor ([AnchorUpdate]) -> Void)?
    @ObservationIgnored var onStudioFrame: (@MainActor (Data, Int, Int) -> Void)?

    @ObservationIgnored private var driver: CameraDriver?

    var isSupported: Bool { CameraDriver.isSupported }
    var mount: MountOrientation = .screenForward {
        didSet { driver?.setCameraForward(mount == .cameraForward) }
    }

    init() {
        driver = makeDriver()
    }

    // MARK: Lifecycle

    func start(worldMap: Data?) {
        guard isSupported, !isRunning else { return }
        let map = worldMap.flatMap(CameraDriver.loadWorldMap)
        driver?.setCameraForward(mount == .cameraForward)
        driver?.run(worldMap: map)
        isRunning = true
    }

    func stop() {
        guard isRunning else { return }
        driver?.pause()
        isRunning = false
        userFace = nil
        vision.detections = []
    }

    func setOrientation(_ orientation: ScreenOrientation) { driver?.setOrientation(orientation) }
    func setStreamsToStudio(_ on: Bool) { driver?.setWantsStudioFrames(on) }

    func addPlaceAnchor(id: UUID) -> Bool {
        guard isRunning, let driver, let transform = driver.currentCameraTransform else { return false }
        driver.addAnchor(id: id, transform: transform)
        return true
    }

    func removePlaceAnchor(id: UUID) { driver?.removeAnchor(id: id) }

    func saveWorldMap() async -> Data? {
        guard isRunning, let driver else { return nil }
        return await withCheckedContinuation { continuation in
            driver.saveWorldMap { continuation.resume(returning: $0) }
        }
    }

    func capturePhoto() async -> Data? {
        guard isRunning, let driver else { return nil }
        return await withCheckedContinuation { continuation in
            driver.capturePhoto { continuation.resume(returning: $0) }
        }
    }

    // MARK: Derived

    var isFresh: Bool {
        guard let lastVisionAt else { return false }
        return ContinuousClock.now - lastVisionAt < .milliseconds(600)
    }

    var people: [Detection] { isFresh ? vision.detections.filter { $0.kind == .person } : [] }
    var faces: [Detection] { isFresh ? vision.detections.filter { $0.kind == .face } : [] }

    var freshUserFace: UserFace? {
        guard let userFace, let lastFaceAt, ContinuousClock.now - lastFaceAt < .milliseconds(500) else { return nil }
        return userFace
    }

    /// Something in the rear camera's path: ARKit feature points in the corridor, or a person
    /// filling the lower frame. Applies to motion toward the camera side (see `cameraSign`).
    var cameraSideBlocked: Bool {
        guard isFresh else { return false }
        let personClose = people.contains { $0.box.maxY > 0.9 && $0.box.height > 0.6 }
        return obstaclePoints >= 10 || personClose
    }

    /// The person at the screen, from the FRONT camera (ARKit user-face tracking), in Flamy's
    /// body frame. A face toward the viewer's right of the screen is on Flamy's left, because
    /// Flamy faces the viewer, so the bearing is +horizontal when the screen faces forward.
    var screenPerson: TrackedPerson? {
        guard let face = freshUserFace else { return nil }
        let bearing = mount == .screenForward ? face.horizontal : AngleMath.wrap(.pi + face.horizontal)
        return TrackedPerson(bearing: bearing, distance: face.distance, confidence: 1, source: .userFace)
    }

    /// The nearest person seen by the REAR camera (Vision), with bearing relative to the
    /// camera's optical axis (+ = camera-left). Camera-first skills steer in this frame.
    var cameraPerson: TrackedPerson? {
        let candidates = people.isEmpty ? faces : people
        guard let best = candidates.max(by: { $0.box.height < $1.box.height }) else { return nil }
        let tanH = tan(vision.hfov / 2), tanV = tan(vision.vfov / 2)
        let bearing = atan((0.5 - best.box.midX) * 2 * tanH)
        // Upper body ≈ 0.75 m tall, a face ≈ 0.22 m.
        let realHeight = best.kind == .person ? 0.75 : 0.22
        let distance = realHeight / max(0.05, Double(best.box.height) * 2 * tanV)
        return TrackedPerson(bearing: bearing, distance: distance, confidence: Double(best.confidence), source: .camera)
    }

    /// Who to engage with face-forward ("look at me", "come here"), in the body frame.
    /// Screen forward: the front camera. Camera forward: the rear camera (same frame as the body).
    var primaryPerson: TrackedPerson? {
        switch mount {
        case .screenForward: screenPerson
        case .cameraForward: cameraPerson ?? screenPerson
        }
    }

    /// Where the eyes should look, −1…1 on each axis (+x right, +y up), or nil to wander.
    var gazeTarget: CGPoint? {
        if let face = freshUserFace {
            return CGPoint(x: (face.horizontal / 0.6).clamped(to: -1...1), y: (face.vertical / 0.5).clamped(to: -1...1))
        }
        // Screen forward, the rear camera sees what is behind the face, so its detections are
        // not someone the eyes can meet. Camera forward, mirror them so the eyes turn toward them.
        guard mount == .cameraForward,
              let d = faces.max(by: { $0.box.height < $1.box.height }) ?? people.max(by: { $0.box.height < $1.box.height })
        else { return nil }
        let x = (d.box.midX - 0.5) * 2, y = (0.5 - d.box.midY) * 2
        return CGPoint(x: (-x).clamped(to: -1...1), y: y.clamped(to: -1...1))
    }

    // MARK: Driver

    private func makeDriver() -> CameraDriver {
        let ref = WeakRef(self)
        let handlers = CameraDriver.Handlers(
            vio: { sample in Task { @MainActor in ref.object?.receive(vio: sample) } },
            vision: { result in Task { @MainActor in ref.object?.receive(vision: result) } },
            userFace: { face in Task { @MainActor in ref.object?.receive(face: face) } },
            obstacle: { points in Task { @MainActor in ref.object?.obstaclePoints = points } },
            studioFrame: { jpeg, w, h in Task { @MainActor in ref.object?.onStudioFrame?(jpeg, w, h) } },
            anchors: { updates in Task { @MainActor in ref.object?.onAnchors?(updates) } }
        )
        return CameraDriver(handlers: handlers)
    }

    private func receive(vio: VIOSample) {
        lastVIO = vio
        onVIO?(vio)
    }

    private func receive(vision result: VisionResult) {
        vision = result
        lastVisionAt = .now
    }

    private func receive(face: UserFace?) {
        userFace = face
        if face != nil { lastFaceAt = .now }
    }
}
