# PerceptX Perception

The perception "brain" of the platform, as its own module: camera SLAM, the world model, room
mapping, 3D room reconstruction and navigation. It runs on a phone (iOS, Android) or on a Linux
host (PC, Raspberry Pi, Jetson), and it is optimised for the phone.

It is separate from Studio and from the robot packages. Robots receive only velocity commands with
a time-to-live through their own adapter. Studio, or any viewer, observes and never sits on the
navigation path.

```
perception/
├── core/            portable C++17, no dependencies, C API   (SLAM, world model, navigation)
│   ├── include/px/px_perception.h
│   ├── src/         features · geometry · floor · grid · posegraph · slam · nav · engine
│   └── tests/       C++ unit + synthetic end-to-end tests
├── python/pxperception/
│   ├── core.py      ctypes binding (builds the library on first use)
│   ├── service.py   the app server: engine worker + HTTP/WebSocket + scan API
│   ├── viewer/      the PerceptX Perception app (Robot · Room scan), three.js vendored
│   ├── roomscan/    360° video -> trajectory + reconstructions A / B / C
│   ├── sources.py   camera (OpenCV), recording, replay
│   ├── sim.py       MuJoCo room: rendered phone camera, noisy IMU, truth kept separate
│   ├── experiment.py + evaluate.py   manifest runs, ATE / RPE / map metrics, leakage guard
│   └── calibrate.py chessboard calibration for PC / USB / Pi cameras
├── adapters/
│   ├── android/     JNI bridge + Kotlin (CameraX + gravity/gyro sensors), NDK CMake
│   └── ios/         Swift wrapper (ARFrame / CoreMotion) + bridging header
├── experiments/manifests/   reproducible runs (schema: PerceptX_Experiment_Manifest_Example.yaml)
├── tests/           Python tests
├── docs/            ARCHITECTURE · PLAN (phases + status) · CONFIG · PC_CAMERA_TEST
└── px               launcher: ./perception/px <command>
```

## Quick start (this PC)

```bash
./perception/px serve --phone                                     # a phone streams camera + IMU (https://<pc>:8771/sensor)
./perception/px serve --camera 0 --height 0.30 --pitch-deg 30   # PC camera, no IMU; open http://localhost:8770
./perception/px serve --sim --drive --goal explore                # MuJoCo room, robot explores by itself
./perception/px serve --no-camera                                 # room scans from uploaded videos only
./perception/px scan room.mp4 --camera-height 1.2                 # 3D reconstruction from a video, no UI
./perception/px experiment perception/experiments/manifests/sim_room01_tour.yaml
./perception/px fetch-models                                      # depth model for reconstructions B and C
./perception/px calibrate --camera 0 --board 9x6 --square 0.024
```

The app has two workspaces:

- **Robot:** the live camera with feature overlay, the occupancy map with pose, trail,
  keyframes, loop closures, frontiers and path, plus goals, places and save/load.
- **Room scan:** stand in the middle of a room and turn a full circle, using either the live
  camera or a video uploaded from any phone. The room is rebuilt in 3D three ways:
  - **A, multi-view geometry:** points triangulated from feature tracks and bundle adjusted.
  - **B, monocular depth:** Depth Anything V2 Small, scaled to metres with A.
  - **C, temporal fusion:** B fused over time in a TSDF volume, with disagreeing views rejected.

  The scan also produces a floor plan for the robot.

Requirements on a Linux host: python3 with numpy, opencv-python, pyyaml, aiohttp, plus a C++17
compiler (g++). MuJoCo is needed only for the simulator. The depth model is about 99 MB and lives
in `perception/data/models` (gitignored).

## Measured so far (simulation, this laptop; not physical claims)

| Test | Result |
|---|---|
| C++ synthetic floor loop (6.4 m) | 249/249 frames tracked, max error 1.5 cm, 2.8 ms/frame |
| MuJoCo room tour (10 m, camera + IMU) | 87 % tracking, 7 loop closures, ATE 11 cm, end drift 2.7 cm, 87 % free-floor coverage, 0 collisions |
| Room scan, synthetic 360° (5 × 4 m room) | 147/158 keyframes, trajectory error 5 mm median, circle radius 0.346 m (truth 0.35), walls within ~4–5 cm (median) for A, B and C |
| PC webcam smoke test | 16.7 fps live, 6 ms/frame engine time |
| Camera wobbling ±6° pitch, ±5° roll (sim) | IMU: tilt error 0.4°, 82 % tracking, ATE 12 cm · no IMU (vertical edges): tilt error ~2–4°, tracking poor |
| Phone sensor head (simulated phone over WSS) | 11.8 fps, attitude from the phone IMU, room scan "up" from IMU gravity |

The open problems are in [docs/PLAN.md](docs/PLAN.md#known-limitations).
