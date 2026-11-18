import ARKit
import CoreMotion
import Foundation
import simd

/// PerceptX Perception on iOS: the same C++ core as Android and Linux (SLAM, world model,
/// navigation). It tracks from the camera image + the phone's gravity and gyro; ARKit's own VIO
/// is optional (config `"odometry": {"source": "auto"}` lets it drive odometry when tracking).
///
/// Not thread-safe by contract: call from one serial queue (e.g. the ARSession delegate queue).
/// Status: written against the C API, not compiled yet (needs Xcode / the ios-ci workflow).
final class PerceptionEngine: @unchecked Sendable {
    private var handle: OpaquePointer?
    private var luma = [UInt8](repeating: 0, count: 320 * 240)
    private var chroma = [UInt8](repeating: 0, count: 320 * 120)
    private let motion = CMMotionManager()
    let width: Int32 = 320, height: Int32 = 240
    var useARKitPose = false

    init?(configJSON: String = "{}") {
        handle = px_engine_create(configJSON)
        if handle == nil { return nil }
        if motion.isDeviceMotionAvailable {
            motion.deviceMotionUpdateInterval = 1.0 / 60.0
            motion.startDeviceMotionUpdates()
        }
    }

    deinit {
        motion.stopDeviceMotionUpdates()
        px_engine_destroy(handle)
    }

    /// Device frame (portrait: x right, y up, z out of the screen) -> rear-camera optical frame of
    /// the captured image (sensor landscape: image x = -device y, image y = -device x, z = out the back).
    static func deviceToCamera(_ v: SIMD3<Double>) -> SIMD3<Double> { SIMD3(-v.y, -v.x, -v.z) }

    /// Feed one ARFrame (or any 420f bi-planar pixel buffer with matching intrinsics).
    @discardableResult
    func process(_ frame: ARFrame, cameraHeight: Double = 0) -> Int32 {
        let pb = frame.capturedImage
        guard CVPixelBufferGetPlaneCount(pb) >= 2 else { return -1 }
        CVPixelBufferLockBaseAddress(pb, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(pb, .readOnly) }
        let w = Int32(CVPixelBufferGetWidthOfPlane(pb, 0)), h = Int32(CVPixelBufferGetHeightOfPlane(pb, 0))
        guard let y = CVPixelBufferGetBaseAddressOfPlane(pb, 0)?.assumingMemoryBound(to: UInt8.self),
              let uv = CVPixelBufferGetBaseAddressOfPlane(pb, 1)?.assumingMemoryBound(to: UInt8.self) else { return -1 }
        let ys = Int32(CVPixelBufferGetBytesPerRowOfPlane(pb, 0)), uvs = Int32(CVPixelBufferGetBytesPerRowOfPlane(pb, 1))
        px_resize_plane(y, w, h, ys, 1, &luma, width, height)
        px_resize_plane(uv, w / 2, h / 2, uvs, 2, &chroma, width / 2, height / 2)

        let K = frame.camera.intrinsics            // column-major: [0][0]=fx, [1][1]=fy, [2][0]=cx, [2][1]=cy
        let s = Double(width) / Double(w)
        // Gravity from ARKit's gravity-aligned world (y up), in ARKit camera axes (x right, y up, z back),
        // converted to the optical frame (y down, z forward).
        let R = simd_double3x3(simd_make_double3(frame.camera.transform.columns.0.x, frame.camera.transform.columns.0.y, frame.camera.transform.columns.0.z),
                               simd_make_double3(frame.camera.transform.columns.1.x, frame.camera.transform.columns.1.y, frame.camera.transform.columns.1.z),
                               simd_make_double3(frame.camera.transform.columns.2.x, frame.camera.transform.columns.2.y, frame.camera.transform.columns.2.z))
        let downAR = simd_mul(R.transpose, SIMD3<Double>(0, -1, 0))
        let gravity = SIMD3<Double>(downAR.x, -downAR.y, -downAR.z)
        var gyro: SIMD3<Double>? = nil
        if let rr = motion.deviceMotion?.rotationRate {
            gyro = Self.deviceToCamera(SIMD3(rr.x, rr.y, rr.z))
        }
        let t = Int64(frame.timestamp * 1e9)
        if useARKitPose, case .normal = frame.camera.trackingState {
            // ARKit camera -> optical: flip y and z axes of the camera frame.
            var T = [Double](repeating: 0, count: 16)
            let m = frame.camera.transform
            let cols = [m.columns.0, m.columns.1, m.columns.2, m.columns.3]
            let flip: [Double] = [1, -1, -1, 1]
            for r in 0..<4 { for c in 0..<4 { T[r * 4 + c] = Double(cols[c][r]) * (r < 3 ? flip[c] : (c == 3 ? 1 : flip[c])) } }
            _ = px_engine_ingest_external_pose(handle, t, T, Int32(PX_TRACK_TRACKING), "arkit_vio")
        }
        return luma.withUnsafeBufferPointer { lp in
            chroma.withUnsafeBufferPointer { cp in
                var f = px_frame()
                f.timestamp_ns = t
                f.width = width; f.height = height
                f.luma = lp.baseAddress; f.luma_stride = width
                f.chroma_uv = cp.baseAddress; f.chroma_stride = width
                f.fx = Double(K[0][0]) * s; f.fy = Double(K[1][1]) * s
                f.cx = Double(K[2][0]) * s; f.cy = Double(K[2][1]) * s
                f.gravity_cam = (gravity.x, gravity.y, gravity.z); f.has_gravity = 1
                if let g = gyro { f.gyro_cam = (g.x, g.y, g.z); f.has_gyro = 1 }
                f.camera_height_m = cameraHeight
                return px_engine_process_frame(handle, &f)
            }
        }
    }

    struct NavCommand { var v: Double; var w: Double; var ttlMs: Int32; var active: Bool; var status: Int32 }

    func navCommand(now: Int64) -> NavCommand {
        var c = px_nav_command()
        px_engine_nav_command(handle, now, &c)
        return NavCommand(v: c.v, w: c.w, ttlMs: c.ttl_ms, active: c.active != 0, status: c.status)
    }

    func json(_ what: String) -> [String: Any] {
        guard let p = px_engine_get_json(handle, what), let d = String(cString: p).data(using: .utf8),
              let o = try? JSONSerialization.jsonObject(with: d) as? [String: Any] else { return [:] }
        return o
    }

    @discardableResult func setGoal(_ json: String) -> Int32 { px_engine_set_goal(handle, json) }
    @discardableResult func addPlace(_ name: String) -> Int32 { px_engine_add_place(handle, name) }
    @discardableResult func save(to dir: URL) -> Int32 { px_engine_save(handle, dir.path) }
    @discardableResult func load(from dir: URL) -> Int32 { px_engine_load(handle, dir.path) }
}
