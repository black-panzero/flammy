# PerceptX Perception: architecture

Based on `PerceptX_End_to_End_RnD_Build_Plan.md`, `PerceptX_World_Model_Contracts_Example.yaml`,
`PerceptX_Experiment_Manifest_Example.yaml` and the R&D master plan (repository root).

## Where it runs

| Host | How the core runs | Sensors | Status |
|---|---|---|---|
| Linux PC / Raspberry Pi / Jetson | `libpx_perception.so` + Python service (`px serve`) | OpenCV camera, recordings, MuJoCo | built, tested here |
| Android | `px_perception` NDK library + Kotlin `PerceptionEngine` | CameraX YUV + TYPE_GRAVITY + gyroscope | written; JNI bridge compile-checked; not built in Android Studio |
| iPhone | core sources in the app target + Swift `PerceptionEngine` | ARFrame image + gravity, CoreMotion gyro; ARKit VIO optional | written; not compiled (needs the ios-ci build) |

The core has no ARKit, ARCore, OpenCV or OS dependency. Platform VIO is only an optional extra pose
source (`px_engine_ingest_external_pose`). Without it, the engine tracks from camera + IMU on any phone.

## Orientation sources (in order of preference)

| Source | Gives | When |
|---|---|---|
| Phone / MPU IMU: gravity + gyro per frame | tilt and roll (about 0.4°), yaw rate | native apps; `px serve --phone` (any phone browser streams camera + IMU) |
| Platform VIO (ARKit / ARCore), optional | full 6-DoF pose | `odometry.source: auto/external` |
| Vertical edges in the image (`attitude.cpp`) | tilt and roll (about 2°), needs vertical structure | cameras without an IMU (PC / USB / Pi) |
| Configured mount pitch | fixed tilt | last resort |

Yaw always comes from visual odometry, fused with the gyro when there is one. The room scan
solves rotation visually and takes "up" from recorded IMU gravity (`imu.jsonl` next to a live
scan), else from the circle the camera moved on.

## Pipeline (one engine = one robot's perception host)

```
camera luma (+ optional NV12 chroma)  gravity, gyro    optional: depth image, floor mask, external pose
        │                                 │
        ▼                                 ▼
 features (FAST + rotated BRIEF)    level camera frame (gravity + camera height)
        │                                 │
        ├────────── floor detector (appearance model / learned mask) ──► floor region + metric rays
        ▼
 frame-to-keyframe floor odometry: 2-point RANSAC on floor points, gyro yaw fusion
        │   restart on loss (weak edge), constant-velocity dead reckoning through gaps
        ▼
 keyframes ─► loop closure (descriptors, floor-verified) ─► 2D pose graph (GN + PCG)
        │                                                         │ corrected poses
        ▼                                                         ▼
 scans anchored to keyframes ──────────────────────► occupancy tiles (log-odds, re-rendered on loop closure)
 triangulated obstacle points (robot height band)      dynamic layer (1.5 s), provenance, revisions, deltas
        │
        ▼
 navigation: robot-specific costmap (footprint inflation, unknown never traversable)
             A* to pose / place · frontier exploration with look-around · pure pursuit
             stops on lost tracking, stale perception, obstacle ahead
        │
        ▼
 px_nav_command {v, w, ttl_ms} ─► robot adapter (FWP1 DRIVE with TTL) ─► ESP32 (balance and safety stay there)
```

Why the floor plane: a phone on a ground robot sits at a known height, and gravity comes from its
IMU. Projecting floor features onto the floor gives metric planar motion from one camera, with no
scale ambiguity and no LiDAR. It is cheap enough for a phone: 2.8 ms/frame here at 320×240.

## Room scan (`roomscan/`, Python + OpenCV + numpy)

```
360° video ─► KLT tracks ─► keyframes ─► best-pair essential-matrix init ─► PnP + triangulation
          ─► windowed LM bundle adjustment (Schur) ─► loop merge (ORB) ─► full BA
          ─► gravity (IMU or circle axis) + floor + metric scale from camera height
          ─► A points ─► B Depth Anything V2 per keyframe, fitted to A ─► C TSDF fusion ─► surface + floor plan
```

The room scan runs on the Linux host today. Porting it to the phones is phase S3 in [PLAN.md](PLAN.md).
Until then, a phone can record the video and upload it to the host.

## Contracts

The engine's JSON views implement the world-model contract fields:

- `pose`: pose_estimate, with covariance, tracking state, source and calibration.
- `delta` / `snapshot`: map_delta, with revisions, tiles, provenance and last observed time.
- `world`: world_model.
- Goals: navigation_goal types (`navigate_to_pose`, `navigate_to_place`, `explore_frontier`, `stop`).

Unknown is never reported as free. An unknown place is refused rather than guessed. Experiments
keep simulator and reference truth away from the engine; `check_leakage` makes a run fail if a
reference source is declared as an input.

## Safety boundaries

- The engine only produces velocity requests with a 300 ms TTL. Balance, motor control, arming and
  command expiry stay on the ESP32.
- `px serve` never drives a physical robot. Only the simulated robot drives (`--sim --drive`).
  Physical autonomous tests wait for gate G0 in the build plan (safe stop, independent e-stop,
  dropped-link tests).
- Viewers are observers. Their disconnection does not touch the engine loop.
