# Perceptx — Build Plan v2

Perceptx is the platform for our mobile robots: **Flamy** (two-wheeled self-balancer) first, then a
Mars rover and a robotic crab. It ships as **two platforms**:

| | **Flamy app (iPhone)** — the brain | **Perceptx Studio (laptop)** — the workshop |
|---|---|---|
| Role | End-to-end: perception, speech, face, decisions, control. Robot runs with **only** the phone. | Mission control/admin, builder, simulation, training, extra features, data. Optional at runtime. |
| Talks to robot | BLE (FWP1) | Wi-Fi UDP (FWP1) direct, or via the phone |
| Users | Everyone | Us (builders, operators) |

## 1. Hardware baseline (from the user's references)

- **MCU:** any ESP32. Primary targets **ESP32 DevKit V1 (WROOM-32)** and **ESP32-S3-DevKitC-1 N16R8**;
  C3/C6 experimental; S2 Wi-Fi only (no Bluetooth). One codebase, PlatformIO envs per board.
- **IMU:** MPU-6050 (GY-521) on I²C, mounted on the axle plane.
- **Drive:** two NEMA17 steppers + A4988/MP6500/DRV8825 STEP-DIR drivers (the user's Fritzing build,
  ported from the Arduino Due to ESP32). DC gearmotors + DRV8833/TB6612 (the reference deck's
  WiPy build) are supported by a compile-time backend switch.
- **Power:** 3S Li-ion, buck converter to 5 V, battery sense divider 30k/10k, physical kill switch.
- **Phone:** iPhone 13 (no LiDAR, A15). Mounted vertically above the axle as Flamy's face; rear
  camera looks forward. Consequences: ARKit world tracking (visual-inertial odometry) yes, LiDAR
  depth no; Apple Intelligence on-device LLM no (needs iPhone 15 Pro+), so language reasoning uses the
  Claude API with an on-device rule-based intent parser fallback; on-device speech recognition,
  Vision person/face detection, Core ML yes.

Source of truth: `robots/flamy/robot.yaml`.

## 2. Prior work we modify (tested, working) instead of reinventing

| Source | What we take | Where |
|---|---|---|
| User's reference deck (Eric Wang, ESP32 balancer) | Modified complementary filter (accel weight by ‖a‖≈1 g), PID tuning procedure, mass placement | firmware `imu`, Studio Tune guide |
| User's Fritzing schematic (Due + A4988 + MPU-6050 + BT) | Stepper drive topology, battery divider, sleep/enable wiring → remapped to ESP32 pins | firmware, `robots/flamy/docs/WIRING.md` |
| **FastAccelStepper** (gin66, MIT) | Hardware step generation on all ESP32s; `moveByAcceleration()` built for balancing robots | firmware stepper backend |
| **NimBLE-Arduino** (h2zero, Apache-2.0) | Lean BLE stack for ESP32/S3/C3/C6 | firmware BLE link |
| **Intel OpenBot** (MIT) | Phone-as-brain split, phone ⇄ MCU command/telemetry pattern, drive-to-collect-data idea; TFLite → Apple Vision/Core ML | iOS Brain, Studio datasets |
| **Conduit / MapEverything** | Streaming ARKit pose + camera off an iPhone | iOS → Studio `phone_pose`, `phone_frame` |
| **MBt2 / SimpleFOC balancer** | Dual-core layout (control on core 1, comms on core 0), cascaded loops | firmware structure; future BLDC backend |
| **gz_ros2_control / ros_gz** | Gazebo ⇄ ROS 2 wiring | `ros2/` |

## 3. Architecture

```
iPhone 13 — Flamy app (SwiftUI)                  Laptop — Perceptx Studio (Python + web)
┌───────────────────────────────────┐            ┌──────────────────────────────────────────┐
│ Face (hero UI) · Drive · Talk ·    │  Wi-Fi WS  │ Mission Control web UI (no build step)   │
│ Places · Robot                     │◀──────────▶│ Studio server: UDP link, sim robot,      │
│ Brain: arbiter → skills → missions │  optional  │ recorder, trainer (MuJoCo), places       │
│ ARKit VIO pose · Vision · Speech   │            │ ROS 2 Humble bridge + Gazebo (optional)  │
│ Claude API (vision+plan) fallback→ │            └──────────────▲───────────────────────────┘
│ on-device intent parser            │                           │ FWP1 over UDP 4210
└───────────────▲───────────────────┘                           │
                │ FWP1 over BLE                                  │
┌───────────────┴─────────────────────────────────────────────────┴───────────────────────┐
│ ESP32 firmware: core1 200 Hz IMU → speed PI → pitch PD → wheel accel → steppers/DC        │
│ core0 BLE + Wi-Fi UDP, owner arbitration, watchdog, NVS params, battery, status LED       │
│ Safety: ESTOP from anyone · DRIVE TTL · cmd timeout · fall cutoff · speed/accel/tilt caps │
└──────────────────────────────────────────────────────────────────────────────────────────┘
```

Contracts (written first, everything else conforms):
- `protocol/PROTOCOL.md` + `protocol/test_vectors.json` — FWP1 binary protocol, reference impl `studio/perceptx_studio/protocol.py`.
- `protocol/STUDIO_API.md` — JSON WebSocket API for the web UI and the phone.
- `robots/flamy/robot.yaml` — robot manifest (physical, components, pins).
- `docs/DESIGN.md` — shared design language.

## 4. Repo layout

```
Perceptx/
├── PLAN.md  README.md
├── protocol/                 PROTOCOL.md, STUDIO_API.md, test_vectors.json
├── robots/flamy/
│   ├── robot.yaml
│   ├── cad/                  FreeCAD parametric script, .FCStd, STEP, renders
│   ├── meshes/               STL per link (URDF/MJCF/Gazebo)
│   ├── urdf/                 flamy.urdf (+ .xacro) with CAD-derived inertias
│   ├── mjcf/                 flamy.xml + scene.xml (MuJoCo)
│   ├── sim/                  flamy_sim.py (virtual firmware, MuJoCo)
│   ├── training/             jobs.py, LQR synthesis, gain search, eval scripts, results
│   ├── docs/                 ASSEMBLY.md, WIRING.md, BRINGUP.md
│   └── firmware/             PlatformIO project, envs: esp32dev, esp32s3, esp32c3, esp32s2
├── studio/
│   ├── perceptx_studio/      server, protocol, link, sim_robot (MuJoCo), trainer, recorder
│   └── web/                  Mission Control (vanilla ES modules, zero dependencies)
├── robots/rover, crab/       same package layout (see docs/WORKSPACES.md)
├── ros2/                     flamy_description, flamy_bridge, flamy_gazebo (Humble + Gazebo Sim 6)
├── mobile/ios/Flamy/         SwiftUI app + XcodeGen project.yml
└── docs/                     DESIGN.md, WORKSPACES.md (per-robot docs moved into robots/<id>/docs/)
```

## 5. Milestones & acceptance

**M0 — Contracts** ✅ protocol + vectors, API, manifest, design.

**M1 — Digital twin.** FreeCAD parametric Flamy (physics-first: motors on the axle, battery mid-high
and phone on top so the CoM sits high for a slower, easier-to-catch fall — the reference deck's rule;
IMU on the axle plane; CoM and inertia computed from the solids) → STL meshes, URDF, MJCF, Gazebo world. MuJoCo closed loop
with the *exact* firmware control law balances, recovers from a 2 N·0.2 s push, tracks 0.3 m/s,
survives ±40 g phone-mass error. LQR + gain search produce defaults written back to the param table.

**M2 — Firmware.** Builds for esp32dev and esp32s3 (CI-ready PlatformIO). FWP1 passes all test
vectors (native unit test). Stand test (`WHEELS_TEST`) → balance → teleop over UDP and BLE.
Safety behaviours verified on the bench.

**M3 — Studio.** `python3 -m perceptx_studio` serves Mission Control; drives the MuJoCo sim robot
over the same UDP protocol as the real robot (swap with one toggle); live telemetry, tuning, record,
train jobs, builder, logs; phone link.

**M4 — Flamy app.** Pair over BLE, arm, drive, face with emotes, push-to-talk + "Hey Flamy",
on-device intents ("come here", "follow me", "turn around", "stop", "go to <place>", "check <place>"),
ARKit places, Claude-vision missions ("is the front door open?") with photo report, Studio link.

**M5 — Autonomy.** Go-to-place with ARKit pose + odometry fusion, obstacle stop from camera,
mission reports synced to Studio. Gazebo house world for automated mission tests.

**M6 — More robots.** Rover and crab manifests → same Studio/app via `robot.yaml` capabilities.

## 6. What can be verified on this laptop today

| Item | Verifiable here? |
|---|---|
| Protocol (Python/JS) vs vectors | yes |
| CAD, meshes, URDF (`check_urdf`), MJCF load + balance sim | yes (FreeCAD 1.x, MuJoCo 3.17, ROS 2 Humble) |
| Studio server + web UI in a browser against the sim robot | yes |
| Firmware compile | **no** — PlatformIO not installed and the disk is ~full; C++ protocol tested natively with g++ |
| iOS app compile | **no** — needs macOS + Xcode; sources + XcodeGen `project.yml` delivered |

**Disk constraint:** project drive ~250 MB free, root ~1.2 GB. No npm/pip/platformio installs, no
large repo clones during this build. Freeing `~/.npm` (2.4 GB cache) would unblock PlatformIO.

## 7. Build status (2026-11-09)

| Milestone | State | Evidence |
|---|---|---|
| M0 Contracts | ✅ | protocol + 20 vectors (incl. DRIVE3 0x15, JOINTS 0x85, state 8 ACTIVE); Python reference, C++ firmware lib (native tests) and the Swift codec (byte logic mirror-checked in Python, not compiled) all match them. No JS codec: the web UI speaks JSON only |
| M1 Digital twin | ✅ in sim | FreeCAD model (1272 g, CoM 67 mm above axle), URDF passes `check_urdf`, MJCF; 11/11 eval scenarios pass with shipped defaults, incl. ±40 g phone and 4 N push; 0 falls in 20 randomized episodes. Gazebo world spawns; ros2 packages not colcon-built yet |
| M2 Firmware | ✅ compiles | 29 tests pass (g++ and `pio test -e native`), incl. DRIVE3 accepted as DRIVE (vx→v, vy ignored); all 6 envs build: esp32dev, esp32dev_dc, esp32s3, esp32s3_dc, esp32c3, esp32s2 (RAM 15–20%). Not yet flashed to hardware |
| M3 Studio | ✅ | 34 tests pass (incl. 9 multi-robot API tests and 3 rover/crab MuJoCo end-to-end); UI verified live against the MuJoCo sim robot; Studio mission "forward 0.5 m → turn around → back" completes without falling |
| M4 Flamy app | written, not compiled (needs Xcode) | 56 Swift files; needs Xcode on a Mac |
| M5 Autonomy | partial | go-to-place / check-place in app + Studio planner; needs hardware testing |
| M6 More robots | sim ✅, hardware planned | Manifests + MuJoCo sims for Rover and Crab; see the rows below |
| M6a Rover platform integration | ✅ in sim | `--robot rover` / top-bar switcher; manifest params (ids 32–37) in Tune; JOINTS relayed at 20 Hz → live side-view bogie schematic; terrain selector (flat/rough/rocks/ramp). E2E: armed → ACTIVE, 0.25 m/s for 2 s moves ~0.48 m, 12 joints relayed. Firmware: planned (pin plan in manifest only). STATE has no roll, so Live shows roll "n/a" |
| M6b Crab platform integration | ✅ in sim | `--robot crab`; DRIVE3 strafe (stick x / A-D = vy, Q/E turn); gait selector (param 32); JOINTS → top-down leg FK diagram with stance/swing + support polygon. E2E: ACTIVE, vy 0.12 m/s for 2 s strafes ~0.17 m, 18 joints relayed. Firmware: planned |
| W1 Workspace core | ✅ backend | `workspace.py` (`Workspace`: WorkspaceCard / WorkspaceDescriptor from manifest + package files); `workspace` / `workspace_switch` / `setup` / `firmware` messages; switch flow (refuse while armed, confirm while a job runs, ordered teardown/restore, phone + places kept); `session.json` reopens the last workspace (`--robot` overrides); per-robot data dirs + one-time migration of old `studio/data`; `/robots/<id>/{ui,docs,cad/renders}/` whitelist. `test_workspaces` (11 tests). Web UI (Home picker, `#/<robot>/<page>`) by the frontend track |
| W2 Robot packages | ✅ | Sims moved to `robots/<id>/sim/<id>_sim.py` (manifest `sim: {file, class, mjcf}`, loaded by path; old import paths are shims); training moved to `robots/<id>/training/` with `jobs.py` (Flamy lqr/cem_gains/eval, Rover eval/terrain_sweep, Crab eval/gait_search); per-robot `docs/{ASSEMBLY,WIRING,BRINGUP}.md` (every setup doc resolves). A fake 4th package in a temp repo shows up as a workspace with no Studio change. Re-run evals match the committed results |
| W3 Rover dual wheels + 3D CAD view | ✅ in sim | Rover wheels changed from tandem pairs to lorry-style duals (4 positions per side, 16 tyres; `*_pair` joints = carrier roll, + = left tyre up). Per-side pre-tensioned bogie tie (cable + spring) passes every terrain incl. the 60 mm step at mu 0.7; rigid differential bars were tested and rejected (README note 7). Overview hero is a live three.js CAD view (URDF + STL, posed from JOINTS/STATE, orbit/zoom/presets) for every robot. 46 Studio tests pass |
| P0 Perception module | ✅ core + Linux app, adapters written | `perception/`: portable C++ SLAM/world model/navigation (178 C++ tests, 7 Python tests), app with Robot and Room scan workspaces, room scan reconstructions A/B/C (synthetic 360°: 5 mm trajectory error, metric scale), MuJoCo tour 87 % tracking / ATE 11 cm. Android JNI compile-checked, Kotlin and Swift not compiled. Plan: `perception/docs/PLAN.md` |

Tuned defaults (from `robots/flamy/training/results/tuned_params.json`, now in every param table): kp_pitch 1.4066,
kd_pitch 0.0558, kp_speed 0.0183, ki_speed 0.0014, comp_alpha 0.9938, kp_yaw 0.19 (range capped at 1:
above ~0.8 it limit-cycles), max_speed_mm_s 900 (wheel headroom for catching pushes; apps cap commanded speed at 0.6 m/s).

Mounting decision: iPhone docks **screen forward** (the face). Rear camera therefore looks backward, so
vision-guided skills drive **camera-first** (a balancer drives equally well both ways) and person
engagement uses ARKit front-camera face tracking.
