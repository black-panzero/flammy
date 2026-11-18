# PerceptX Perception: plan and status

This maps the module onto the phases of `PerceptX_End_to_End_RnD_Build_Plan.md`. The test order
agreed on 2026-11-18 is this PC's camera, then Android, then iPhone.

## Done (2026-11-18)

| Item | Where | Evidence |
|---|---|---|
| Contracts: pose_estimate, map_delta, world_model, navigation_goal as engine views | `core/src/engine.cpp` | C++ contract-field tests |
| Frames: map ← odom ← level (camera on the floor) ← base_link, mount yaw / lens offset | `geometry.hpp`, `engine.cpp` | ground projection, rolled-camera round trips |
| Visual SLAM: features, floor odometry + gyro, keyframes, loop closure, pose graph, relocalisation, save/load | `core/src/slam.cpp` | synthetic loop 1.5 cm max error; save → load → relocalise test |
| World model: log-odds tiles, unknown ≠ free, provenance, revisions, deltas, dynamic layer, places | `grid.cpp`, `engine.cpp` | grid tests; delta/snapshot tests |
| Navigation: inflated costmap, A*, frontier exploration, look-around, pure pursuit, safe stops | `nav.cpp` | planner gap/blocked/unknown tests; explore and safety tests |
| Linux service + app (Robot, Room scan) | `python/pxperception/` | PC webcam 16.7 fps; scan upload and live API tested |
| Room scan with three reconstructions (A multi-view, B monocular depth, C temporal fusion) | `roomscan/` | synthetic 360°: 5 mm trajectory error, metric radius 0.346 / 0.35 m |
| MuJoCo room: rendered camera, noisy IMU, truth kept separate, kinematic robot with TTL | `sim.py` | tour experiment: 87 % tracking, ATE 11 cm, 0 collisions |
| Experiments: manifest runner, leakage guard, ATE/RPE/map metrics, report | `experiment.py`, `evaluate.py` | `experiments/manifests/*.yaml` |
| Android adapter (JNI + Kotlin) / iOS adapter (Swift) | `adapters/` | JNI compile-checked here; Kotlin and Swift not compiled |
| IMU integration for hosts without an MPU: phone sensor head (any phone browser streams camera + gravity + gyro over WSS) | `phone.py`, `viewer/sensor.html` | simulated phone: 11.8 fps, attitude from IMU; scans record `imu.jsonl` and take "up" from it |
| Visual attitude fallback (tilt and roll from vertical edges) | `core/src/attitude.cpp` | ~2° vs 0.4° with an IMU (unit test + wobble sim) |

## Next, in test order

**P1, PC camera (now).**
1. Room scans of real rooms with the laptop camera and with phone videos. Record failure cases
   (low parallax, blank walls, motion blur).
2. Ground-mode test on a box at a known height. Tune floor detector thresholds on real floors.
3. Chessboard calibration of the webcam, and a comparison of calibrated against assumed field of view.

**P1b, IMU.** Test the phone sensor head with a real Android phone (gravity sign, orientation
angle, gyro axes; the PC app's dashed horizon must sit on the real one). Then use the gyro inside
the room-scan tracker as well (rotation prior for registration), not only gravity for "up".
Optional: an ESP32 + MPU-6050 USB sensor fixed to the PC camera (same data path).

**P2, Android.**
1. Add a minimal Android app module (CameraX preview, `PerceptionEngine`, a WebSocket to the
   service so the same app can view it).
2. Profile frame time, thermal behaviour and memory on the device.
3. Phone-recorded scans with gravity: the scan `up` axis from the IMU instead of the circle axis.

**P3, iPhone.**
1. Add the core sources and `adapters/ios` to `mobile/ios/project.yml`
   (`SWIFT_OBJC_BRIDGING_HEADER`, `HEADER_SEARCH_PATHS` = `perception/core/include`, C++17).
2. Build once on the ios-ci workflow, then feed `CameraDriver`'s ARFrames to `PerceptionEngine`.
3. Compare the ground SLAM with ARKit VIO, and with both fused (`odometry.source: auto`).

**S3, room scan on the phones.**
1. Port the KLT tracker and LM bundle adjustment to the C++ core (the BA is ~150 lines of block math).
2. Run Depth Anything V2 through Core ML (Apple ships a build) or LiteRT/ONNX Runtime on Android.
3. Bounded TSDF (about 1–2 M voxels) on the phone.

**Robot (gate G0 first).** FWP1 robot adapter in the service (DRIVE + TTL + claim/lease). Then
supervised physical runs, overhead AprilTag reference (OpenCV aruco has the 36h11 dictionary
here), and the 20-route benchmark.

**Later.** Semantic layer (detector on keyframes → entities with evidence), topology/places from
scans, importing a room scan's floor plan into the robot's world (same frame via relocalisation),
map-to-MuJoCo scene export.

## Real iPhone video (2026-11-18): what it took

The first real scan (iPhone, 1080p HEVC .mov, 15 s, 0.5x ultra-wide, dim bedroom, turning while
stepping) registered 39/128 keyframes and showed nothing. Fixes, in order of impact:

1. The lens. The clip was ultra-wide (~93°); the default was 66° and the search stopped at 72°.
   A full turn now calibrates the field of view itself: the value that closes the loop
   (essential-matrix rotations over 6-frame spans; 3.2° residual). Candidate search reaches 104°.
2. Registration threw away good poses (a fragile "jump" rule; bad points behind the camera
   vetoed whole poses). Now a scale-aware jump check, bad points are deleted, and a recovery step
   re-anchors a keyframe on the previous one (rotation-only when there is no parallax).
3. Outliers thousands of metres away blacked out the 3D view and put fusion C's volume in the
   wrong place. Now filtered (distance, parallax), C's volume is built around the cameras, and
   the viewer frames the bulk of the points and opens on a non-empty layer.
4. A rotation-first mode for true turn-on-the-spot captures: rotations from image motion, depth
   from the model, metric scale from the floor in every keyframe. Chosen automatically when 6-DoF
   tracking needs recovery for more than 20 % of keyframes.

Result on that clip: field of view 93.5° found automatically, 126/128 keyframes, A 3.4k, B 502k,
C 32.6k surface points, 4 min on this PC, 1.1 GB peak.

## Known limitations

- Ground SLAM assumes a mostly flat floor with some texture. Floor appearance that changes
  (rugs) reads as an obstacle, the safe side. Obstacles that look like the floor are missed, the
  unsafe side. Depth or a learned floor mask covers part of this.
- Turning in place close to walls drops tracking to "limited" for a moment. Translation is then dead
  reckoned and the error is corrected only by later loop closures. In the room tour this costs
  most of the 11 cm ATE.
- In simulation the obstacle false-free rate is 9 %, mostly at boundaries shifted by pose error
  and the thin table legs. It must come down before navigation is trusted near obstacles.
- The room scan needs the camera to move on a circle (held out in front). Spinning about the
  lens gives no parallax and fails with a clear message. Uploaded videos need the field of view;
  the default is 66°.
- Without an IMU, a carried, wobbling camera breaks the floor-plane odometry. Tilt from vertical
  edges is about 2° accurate, and the floor maths needs about 1°. Use an IMU (phone sensor head).
- Uncorrected lens distortion (ultra-wide) leaves ~1.3 px reprojection error; a per-phone
  calibration (chessboard video) would remove it.
- Metric scale of a room scan depends on the camera height entered and on finding the floor;
  enter the real height of the phone while scanning.
- The room scan currently runs on the host (Linux), not on the phone. See S3.
- Measured only in simulation and on synthetic data so far. No physical accuracy claims yet.
