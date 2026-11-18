# PerceptX — End-to-End Robotics Perception, World Model and Navigation R&D Build Plan

**Version:** 1.0  
**Date:** 2026-11-16  
**Basis:** PerceptX Robotic Platform v0.9.0 (`github.com/black-panzero/flammy`) and technical research listed below.  
**Status:** Proposed implementation roadmap, not a statement that proposed components already exist.

## 0. Mission and engineering principles

Build a phone-first, robot-agnostic perception and navigation platform that can enter an unfamiliar room, localize, map known free/occupied/unknown space, plan safe routes, execute commands, and preserve a reusable spatial world model. The initial hardware is Flamy 3, an ESP32-controlled two-wheel self-balancing robot with iPhone-mounted sensing. Follow with Android; then Raspberry Pi and Jetson developer adapters; extend to rover, crab, drone, humanoid.

**Acceptance claim:** The consumer robot navigates without a laptop or cloud, using a supported phone and its sensors. The laptop is a development, replay and observability surface. Safety-critical balance, motor control, arming, fault handling and command expiry remain on the ESP32.

**Not assumed:** Flamy 3 motion is not yet fully navigation-ready; the v0.9.0 description says balance works and smooth driving/recovery/power-supply work is ongoing. Autonomous physical navigation must be gated on reliable low-level drive and safe stops. Rover and crab firmware is still planned.

**Design rules:** (1) shared messages and coordinate frames, (2) input providers and localization sources are interchangeable, (3) world model stores provenance and uncertainty, (4) never mark unobserved space free, (5) unknown or stale perception => fail safely, (6) raw camera/IMU are recorded for reproducible testing, (7) physics ground truth never enters the algorithm-under-test, (8) cloud is never on the critical navigation path, (9) all new algorithms benchmark against stable baselines, (10) new robot means a new robot package, not edits to common modules.

## 1. Existing foundation

PerceptX v0.9.0 has `robots/<name>/`, MuJoCo simulation and trained balancing skills; an iPhone app under `mobile/ios/`; `studio/` with setup, firmware, Live, Tune, Simulate & Train, Missions, Logs and recording; `protocol/` FWP1 and Studio API; and `ros2/` bridge plus Gazebo world. Flamy 3 physically balances using ESP32 DevKit, MPU-6050, L298N and TT motors. Treat all below as extensions, not a replacement of those foundations.

## 2. Target deployment profiles

| Profile | Sensor source | Perception host | Motor controller | Use |
|---|---|---|---|---|
| Consumer iOS | Rear RGB + iPhone IMU | iPhone (ARKit, Core ML + portable core) | ESP32 / FWP1 | Main user-facing deployment |
| Consumer Android | RGB + Android IMU | Android (ARCore, LiteRT + portable core) | ESP32 / FWP1 | Second user-facing deployment |
| Developer Pi | Pi CSI / USB camera, optional IMU / AI HAT | Raspberry Pi | ESP32 / FWP1 | Contributors, Linux prototyping |
| Developer Jetson | CSI / USB RGB/RGB-D / stereo / LiDAR | Jetson Orin | ESP32 / FWP1 | Multi-model compute and ROS 2 |
| Overhead lab | Stationary ceiling RGB camera, fixed calibration | Studio PC / Pi / Jetson | ESP32 / FWP1 | Fast navigation baseline and localization reference |
| Simulator | Synthesized RGB, IMU, depth, LiDAR | Test host | Simulated controller | CI, tests, benchmarking |

The robot's perception host is optional relative to the low-level safety controller, but a host failure must cause safe command expiration, not continued autonomous motion.

## 3. Software boundaries and dataflow

```
Camera/IMU/LiDAR/Overhead/Sim providers
  -> Time sync + calibration + sensor frame contracts
  -> Localization engine (ARKit VIO, RGB-only visual SLAM, AprilTag tracker, LiDAR, fusion)
  -> Geometry (features, depth, tracked point clouds, local occupancy)
  -> Semantic perception (objects, ground/traversability, dynamic hazards)
  -> World Model (versioned spatial database, confidence, map/odom corrections)
  -> Navigation (goal resolver, exploration, global path, short-horizon local planner)
  -> Robot capability adapter (kinematic feasibility, limits, footprint)
  -> FWP1 command (ownership + expiry + safety validation)
  -> ESP32 local motor/balance loop

Studio subscribes to throttled telemetry, map deltas, trajectories, events and optional
compressed video. It does not gate autonomous navigation. Logs and datasets are recorded
at the edge and uploaded/replicated when practical.
```

**Core bounded contexts:** Sensor Acquisition; Calibration & Time; Localization; Geometric Mapping; Semantic Perception; Spatial World Model; Navigation & Exploration; Robot Capability/Control; Experiment Orchestration; Data & Model Registry. Define typed interfaces and adapters; prefer portable C++ for performance-sensitive shared core, Swift/Obj-C for iOS integration, Kotlin for Android, Python for offline training/evaluation, thin ROS 2 bridge. Avoid embedding ROS 2 as a mandatory runtime dependency on phones.

**Coordinate convention:** `map` is globally corrected localization, `odom` is locally continuous odometry, `base_link` is robot chassis, `camera_link` plus optical convention, and `sensor_*` per attached device. Always version frame transforms, calibration, timestamps and map alignment. The phone pitches while Flamy balances; calibrate phone-to-base extrinsics and phone/ESP32 time offsets.

## 4. Foundational world model (implement before advanced navigation)

World model is not synonymous with a 3D visualizer. It is a **versioned, probabilistic, evidence-backed spatial database** with the following layers:

1. **Frame graph:** transforms, coordinate frames, synchronization, calibration versions and sources.
2. **Pose graph:** keyframes, relative constraints, loop-closure edges, tracking state and covariance.
3. **Geometry:** sparse landmarks, optional downsampled metric point cloud, tiled voxel/TSDF or surfel layers for advanced modes.
4. **Occupancy:** 2D floor grid for first Flamy implementation; probabilities or log odds; occupied/free/unknown are distinct; local dynamic obstacle layer with time-to-live.
5. **Semantic objects:** type, instance ID, footprint/3D bounding volume, pose, confidence, moving/static flag, observation evidence and time last seen.
6. **Topological scene graph:** rooms/areas, passages, doors, landmarks, connections and named user destinations; relations link to geometric entities.
7. **Traversability views:** **derived per robot**, not canonical geometry: footprint inflation, floor clearance, slope, steps, overhead clearance and robot capabilities.
8. **Map lifecycle:** revisions, re-localization, merges, confidence updates, partial invalidation, persistence, export/import and multi-session provenance.

**First implementation:** SQLite metadata + compressed, chunked map tiles and a fast in-memory rolling grid; store raw images separately in sessions. Keep portable, documented serialization (e.g., versioned protobuf/FlatBuffers/CBOR or explicit JSON for small messages). Avoid one giant serialized point cloud on every update.

**Example logical entities:** `World(id, frame_id, revision, created_at)`, `FrameTransform(parent, child, T, covariance, calibration_id)`, `PoseEstimate(T_map_base, covariance, tracking_state, timestamp_ns, source)`, `MapTile(tile_id, origin, resolution, occupancies, last_observed)`, `Landmark(id, position, covariance, source_frames)`, `ObjectTrack(id, label, pose, geometry, confidence, last_seen, evidence_ids)`, `Place(id, name, geometry, graph_neighbors)`, `RobotProfile(footprint, max_vel, max_accel, stopping_envelope, locomotion)`, `WorldObservation(id, sensor_frame_id, sensor_id, transform_version, uncertainty, provenance)`, `MapRevision(parent_revision, updates, reason)`.

**Update protocol:** map edits are incremental `MapDelta` batches tagged with world ID and revision; Studio is a subscriber and can reconstruct the latest state from snapshot + deltas. Dynamic obstacles have decay; static map clearing requires observed free-space evidence, not a detector's failure to report an object.

**Minimal world-model API:** `create_world`, `ingest_observation`, `ingest_pose`, `get_local_costmap(robot_id, pose, horizon)`, `get_global_costmap(robot_id)`, `resolve_place(name)`, `get_object_tracks`, `set_navigation_goal`, `snapshot`, `apply_map_delta`, `export_session`, `relocalize`, `validate_map`.

**Unit tests:** coordinate composition/inversion, map/odom continuity on loop closure, probability updates, unknown-not-free rule, dynamic obstacle expiry, pose covariance propagation, serialization round-trip, concurrent map revision, tiles crossing boundaries, failure on incompatible calibration, and replay determinism.

## 5. Workstreams (independently owned by contributors)

- **W0 Hardware safety/drive:** Flamy motor smoothness, command deadlines, stable balance, limit profiles, manual emergency stop.
- **W1 Phone sensors:** iOS capture, ARKit VIO, timestamps, raw RGB, IMU, intrinsics; later Android ARCore and LiteRT.
- **W2 Localization:** ARKit adapter; mono visual SLAM baseline, feature tracking, scale handling, place recognition/loop closure, external AprilTag, later fusion.
- **W3 Geometry:** sparse/dense point cloud, depth benchmark, ground plane, 2D occupancy, uncertainty, map persistence.
- **W4 World model:** typed API, topology/semantic entities, revisions, robot-specific traversability and Studio replication.
- **W5 Navigation:** A*/D* Lite reference, short-horizon planner, frontier exploration, recoveries, constraints, commands.
- **W6 Perception ML:** lightweight detectors/semantic floor segmentation, monocular depth, tracking, confidence and model adapters.
- **W7 Simulation & datasets:** MuJoCo sensor harness, Gazebo bridge, optional Isaac Sim data, trace recorder and replay.
- **W8 Studio/UX:** synchronized RGB, maps, trajectories, telemetry, profiles, missions, Benchmark Lab, one-click reproductions.
- **W9 Android/Pi/Jetson:** hardware adapters, inference converters, deployment and compatibility testing.

Set one module owner and reviewer for each workstream. New modules must have contract tests, a simulator fixture, a sample data session, and a small readme.

## 6. Day-by-day initial build and staged roadmap

Estimated phases are planning windows, not guarantees; promotion is conditioned on acceptance gates. Some streams proceed in parallel.

### Days 1–10: foundation and safety

| Day | Build activity | Test / deliverable |
|---|---|---|
| 1 | Audit repo, write module inventory, build existing MuJoCo and Flamy firmware, freeze baseline branch | All existing builds/simulator examples run and produce versioned CI report |
| 2 | Define pose, camera, IMU, calibration, map, goal, command contracts | JSON/protobuf schema validation + serialization round trips + frame semantics documented |
| 3 | Add single monotonic timestamp/clock-offset standard and device ID | Detect out-of-order timestamps and injected 25–100 ms offset |
| 4 | Define `map/odom/base_link/camera` frames and transform tests | Rig transforms and inverse composition pass known geometric fixture |
| 5 | Instrument FWP1 command age, controller lease, watchdog and logs | Delayed/dropped command stream expires safely; balance remains local |
| 6 | Validate Flamy drive/speed/stop under manual supervision | Short forward, reverse and rotation actions remain stable; no uncontrolled drift |
| 7 | Add sensor-recording session manifest and binary streams | 5-minute session can be recorded, indexed, replayed with aligned observations |
| 8 | Add simulated RGB camera and ground-truth side channel to MuJoCo | Rendered frames drive algorithm; ground truth isolated from estimator inputs |
| 9 | Implement minimal in-memory world + occupancy grid + simple A* | Unit tests for unknown/free/occupied and path blocking pass |
| 10 | Add Studio diagnostics panel and reproducible CI entrypoint | View live pose, stale tracking, commands and replay same session |

**Hard gate G0:** No autonomous physical tests until Flamy has documented safe motion/stop behavior, a working independent emergency stop, and dropped-connectivity tests.

### Days 11–20: overhead baseline and world model

| Day | Build activity | Test / deliverable |
|---|---|---|
| 11 | Mount overhead camera, survey floor landmarks and camera calibration | Reprojection error and spatial scale saved with calibration |
| 12 | Attach AprilTag to robot upper surface; implement pose tracker | Pose, heading, confidence and last-seen timestamp streamed |
| 13 | Transform tag pose to `base_link`, account for robot/tag height | Compare tape-measured 5–10 survey locations; quantify error |
| 14 | Map camera-visible floor and obstacles, preserve unknown/occluded regions | Obstacle masks align with surveyed geometry |
| 15 | Drive simulated Flamy from overhead-derived pose | Reaches waypoints in closed loop without truth pose input |
| 16 | Under safety supervision, drive physical Flamy short waypoints | E-stop, loss-of-tag timeout and no-overshoot trials |
| 17 | Implement point-to-point A* and local collision-checking | Detour test with moved box and non-holonomic constraints |
| 18 | Implement world snapshots, map revisions and Studio map replica | Reconnect Studio and recover last valid world revision |
| 19 | Add run recorder, video replay and metric report | Ground-truth-to-estimate trajectory comparison |
| 20 | Run first overhead navigation benchmark | 20 predefined routes with completion, error, intervention, latency logs |

**Gate G1:** Complete repeatable waypoint navigation using overhead tracking. This is not yet evidence of onboard SLAM.

### Weeks 4–6: onboard iPhone VIO and geometry

- **Week 4:** ARKit camera and VIO adapter; mount calibration; pose/IMU/frame recording; pose drift and relocalization benchmarks against the fixed ceiling system. Avoid relying on LiDAR-specific ARKit scene depth.
- **Week 5:** Independent sparse-visual-SLAM experiment on recorded sessions; point triangulation; loop-closure and pose-graph evaluation; benchmark ARKit vs ORB-SLAM3/stella_vslam desktop references. Do not embed GPL software in product without licensing review.
- **Week 6:** Temporal monocular depth estimates + map projection; floor segmentation, safe/unknown/blocked masks, near-obstacle confidence, local occupancy. Maintain ability to navigate with no ceiling camera.

**Gate G2:** The iPhone produces metric, time-aligned pose and a conservative local map during controlled low-speed motion; failure modes are documented.

### Weeks 7–9: autonomous exploration and real-time deployment

- **Week 7:** Local planner with robot-specific footprint/acceleration envelope, obstacle persistence/decay, failure recovery; repeated known-room navigation.
- **Week 8:** Frontier explorer and active perception viewpoints; unknown-room coverage; map persistence, loop closures and relocalization.
- **Week 9:** Profile iPhone 20–30 min sustained execution, heat, dropped frames, memory, command age, map update rate, CPU/ANE/GPU operation, compressed Studio video; add adaptive resolution/keyframe scheduling.

**Gate G3:** Controlled unfamiliar-room test from an empty map using phone RGB+IMU, with no overhead-camera localization supplied to the robot. Studio may observe but not supply navigation results.

### Weeks 10–12: semantics, mission execution, sensor comparison

- **Week 10:** On-device lightweight object detector and floor/hazard segmentation; semantic world entities with observations and uncertainty; name destinations from verified map entities.
- **Week 11:** Deterministic speech/intent pipeline first, optional LLM mapping user language to validated `NavigationGoal` messages; no raw LLM motor commands.
- **Week 12:** Independent external LiDAR mode, then fusion; benchmark overhead-only, onboard-only, LiDAR-only, and fusion under the same measured scenarios. Publish results, failures and model cards.

**Gate G4:** End-to-end autonomy with task request -> localization -> map -> safe route -> execution -> monitor -> saved world -> return/relocalization. Sensor ablations demonstrate what each source actually contributes.

### Months 4–6: portability, contribution scale and advanced research

- Android ARCore first, with feature capability detection and fallback modes.
- Raspberry Pi Linux camera/IMU and model runtime adapter; HAT-specific accelerated model support as a separate driver.
- Jetson Orin CUDA/TensorRT and ROS 2 adapter; optional stereo/RGB-D and LiDAR.
- Crab/rover robot capability and traversability plugins; replicate the same map and path tests with embodiment constraints.
- Optional Isaac Sim synthetic-data service and Isaac Lab learned-policy experiments. No requirement to replace reliable classical planning with ML.
- Multi-room topology and multi-session world matching; metadata and maps export to ROS tools.

**Gate G5:** One recorded dataset can be replayed through iPhone-reference, Linux and simulator backends; a new contributor can add a sensor/robot adapter without editing core navigation logic.

## 7. Camera variants: experimental design

**Overhead camera:** fixed calibrated room camera + AprilTag or ArUco on Flamy. Ceiling camera produces `PoseEstimate` and observed floor/obstacle masks; robot sends motion commands via standard navigation. Account for marker being above floor; either solve calibrated 3D PnP and known tag-to-base transform, or explicitly use a homography for the marker's calibrated plane. Hidden floor, furniture undercuts and out-of-view hazards remain unknown. Camera loss => stop. Good for early planner and controller development and an external localization reference.

**Onboard iPhone:** camera moving with robot + calibrated mount + phone IMU; ARKit VIO baseline, then custom visual SLAM; RGB-only benchmark held separately from VIO. Monocular metric scale needs an established source; VIO, known geometry or wheel odometry can provide constraints but change sensor configuration. ARKit `rawFeaturePoints` are sparse and not suitable as a dense safety map. Model-estimated depth is uncertain.

**Research comparisons:** A ceiling-only, B onboard RGB-only, C onboard RGB+phone IMU, D LiDAR-only, E phone RGB+IMU+LiDAR, F ceiling+phone fusion. Run identical physical courses or matched reset conditions; report localization errors, free/occupied map precision and recall, route success, collision/near-miss rate, interventions, latency and energy. Ceiling may provide reference data to evaluator without being an estimator input in B–E; strictly isolate signals.

**Accuracy objectives (engineering hypotheses, not guarantees):** survey the calibrated ceiling tracker at ≥10 positions and headings; seek <5 cm median planar position error and <10 cm P95 before treating it as a reference; benchmark onboard drift against independently surveyed trajectories. For mission promotion, prefer zero collisions in supervised trials and demonstrate emergency stop/timeouts before optimizing completion rates.

## 8. Simulation plan and sim-to-real controls

**MuJoCo:** mandatory fast physics/control baseline, RGB/depth/segmentation camera fixtures, robot-mounted and ceiling cameras, random boxes and walls, light material variation, jittered camera calibration and IMU noise, actuator friction/deadband/latency, motor bias, battery voltage sag, network delay, floor slip. Record engine truth in a hidden evaluation stream. No `qpos` as a localization input except oracle ablation.

**Gazebo Sim:** ROS 2 bridge integration, standard sensor plugin messages, Gazebo RGB/depth/IMU/LiDAR, Nav2 mapping and costmap comparator. Use the ROS 2 distro/Gazebo release matrix supported by the project; avoid assuming the newest Gazebo matches existing Humble bridges.

**Isaac Sim (optional):** RTX GPU machine only; realistic RGB/lighting/reflective surfaces, full sensor truth, object masks, dense depth, multiple rooms, systematic appearance randomization and hard negatives. It is not required for day-one navigation or consumer runtime.

**For every simulated scene:** save scene ID/hash, engine/version, seed, robot profile, sensor pose/calibration, textures, randomization distribution, action stream, ground truth path, contact/collision signals, RGB and IMU, perception output, navigation output, mission verdict.

**Simulator-to-real validation:** compare turning radii, acceleration and stopping distances, camera FOV/lens distortion, estimated camera noise, command delays, pose drift and collision-free clearance. Update simulation parameters from physical logs before interpreting policy improvements. Hold out entire rooms/lighting setups during model evaluation.

## 9. Physical data collection and labeling

**Session protocol:**
1. Generate `session_id`, site/room anonymized identifier, device/firmware/model versions, sensor permissions, coordinate frame, calibration files and operator info.
2. Place surveyed reference points and overhead tag; verify time alignment and hardware stop.
3. Capture 30–60 s static sensor calibration; then execute fixed trajectories (straight, turning, figure-eight, loops, occlusion, person crossing) at approved speeds.
4. Record phone RGB, IMU, ARKit poses/tracking state, ESP32 command/telemetry/tilt, overhead reference observations, and optional LiDAR; log all timestamps and clock offsets.
5. Capture intervention, collision/near-miss, tracking loss, model false-positive/false-negative events. Clip relevant image sequences using bounded ring buffers.
6. Store compressed video and numeric timeseries locally; retain a privacy-protecting dataset with metadata, annotations, license/consent and checksums. Sync to Studio for analysis when connected.

**Lab dataset milestones (proposed):** Start with 3–5 structurally different rooms and 10–20 full sessions before attempting any model fine-tuning. Expand to 20–30 rooms, deliberately varied lighting and camera mounting, then hold out entire rooms for final evaluation. These are sample goals, not statistical sufficiency claims.

**Labeling:** floor vs not floor, walls/doors, obstacles, movable objects, people/dynamic obstacles, drop-offs, reflective/transparent regions, occlusion/unknown; object instances and visible masks/boxes; reference geometry and localization trajectories; event labels such as tracking lost, unsafe proximity, false free-space marking. Label only as much as necessary for measured failure modes; prefer active selection to every video frame.

**Data integrity:** splits by **room and recording session** (and for robustness by device), not adjacent frames; protect a frozen test set; assign licenses to synthetic assets; avoid face/voice collection unless consented and needed; anonymize household scenes and offer on-device-only logging modes.

### Example session layout

```
datasets/sessions/<session-id>/
  manifest.yaml
  calibration/{iphone,overhead,robot}.yaml
  video/{onboard_rgb,overhead_rgb}.mp4
  sensor/{phone_imu,robot_telemetry,external_lidar}.mcap
  localization/{arkit,custom_slam,overhead_tag}.mcap
  truth/{survey_points,sim_pose}.jsonl
  labels/{floor_masks,objects,events}/
  results/{map_revisions,paths,metrics}.json
  report.md
```

For simulation, `truth/sim_pose` and perfect depth remain inaccessible to the algorithm input API. For physical tests, survey/overhead reference is used by evaluator unless the mode explicitly declares it as an active navigation sensor.

## 10. Model tuning and fine-tuning program

Different components require different kinds of improvement:

| Component | First baseline | Later improvement | Primary training compute |
|---|---|---|---|
| ARKit/ARCore pose | Vendor VIO | Calibrate extrinsics, tuning/filtering around outputs | Phone + offline evaluation |
| Custom SLAM | Feature-based ORB/optical flow + graph optimization | Feature/loop closure/BA thresholds; optional learned features | Mostly CPU offline and mobile |
| Monocular depth | Compact pretrained depth model | Fine-tune/calibrate with measured LiDAR/structured depth supervision | GPU workstation/cloud |
| Floor segmentation | Small pretrained segmentation model | Fine-tune on real rooms + carefully randomized synthetic data | GPU workstation/cloud |
| Object detector | Compact pretrained detector | Fine-tune targeted classes + active hard-negative mining | GPU workstation/cloud |
| Local navigation | Classical safe planner | Parameter calibration, optional learned policy only after baseline | CPU first, later GPU simulation |
| NLP mission mapping | Deterministic command grammar | Optional small LLM or cloud LLM generating typed intents | Local/cloud, no safety dependency |

**Training cycle:** record failures -> classify failure mode -> create train/validation/test room split -> build balanced annotations -> start pretrained baseline -> tune on validation -> freeze candidate -> convert to Core ML, Android LiteRT/ONNX, Linux ONNX Runtime/TensorRT as supported -> measure per-device latency, thermal, memory and map quality -> run sandbox simulation -> supervised physical tests -> release/rollback with model card.

**Do not fine-tune prematurely:** SLAM geometry, calibration, time sync and uncertainty integration are not fixed by larger neural models. Train small models only when measured failure modes justify them. Synthetic data augments but does not replace real-room validation. First optimize preprocessing, model input size, frame schedule and CPU/NPU placement.

**Promotion rule:** deploy only if a candidate improves the relevant safety/geometry/mission metric without violating latency/memory/thermal limits, rather than solely improving mAP on frames.

## 11. Compute constraints and measurement budget

**Important data-rate examples:** 1280×720 8-bit RGB uses ~2.76 MB/frame and ~83 MB/s at 30 fps before compression; 1920×1080 is ~6.22 MB/frame and ~187 MB/s at 30 fps. Do not stream raw frames over BLE or serialize full point clouds for every map update. Use camera buffers natively in the phone process, throttled compressed video for Studio, numerical/map deltas for telemetry and bounded local dataset writes.

**Initial rate budgets for measurement (not vendor performance guarantees):** controller 200 Hz on ESP32 (current source), camera acquisition 15–30 fps, localization 15–30 Hz where feasible, local planner 5–10 Hz, map integration 1–5 Hz, semantic detection 2–10 Hz subject to device and scene, GUI 2–10 Hz for maps with optional compressed video. Schedule semantic and depth processing on keyframes or reduced resolution rather than competing with every localization frame.

**Likely bottlenecks:** monocular low-parallax or texture-poor scenes; depth inference and metric-scale error; simultaneously running VIO+segmentation+detector; video texture copies/CPU-GPU transfers; global dense map growth; loop closure optimization; iPhone heat and battery; Wi-Fi jitter/packet loss; iOS foreground/background constraints; route planner staleness; poor phone-to-base calibration; rendering high-density point clouds in browser.

**Degradation levels:** (A) full semantic + 3D + visualization; (B) lower model frame rate and resolution; (C) VIO + local geometric map, no semantic updates; (D) freeze route and controlled stop on insufficient obstacle clearance or pose confidence; (E) ESP32 watchdog expires commands on loss of host. Safety must not depend on Studio rendering speed or internet connection.

**Cloud decision:** use only for optional offline model training, bulk experiment evaluation, synthetic dataset generation or language processing; never require cloud for physical collision avoidance, SLAM, local planning, command expiry or motor balance. The research PC may record and evaluate but should not provide hidden computation in a purported phone-only benchmark.

## 12. iPhone vs Pi vs Jetson; platform portability

| Host | Advantages | Bottlenecks | Recommendation |
|---|---|---|---|
| iPhone | Integrated calibrated camera/IMU, ARKit, Core ML CPU/GPU/Neural Engine, consumer-ready interface | Native framework boundaries, camera/screen orientation, thermals, limited model concurrency | **First and primary** |
| Android | Broad device/cost access, ARCore on supported phones, Android ML acceleration | Device fragmentation, variable Depth API and thermal/accelerator support | **Second** with capability checks |
| Pi 5 CPU-only | Standard Linux, GPIO, CSI cameras, C++/Python, inexpensive developer ergonomics | No iPhone-style integrated ARKit VIO, modest neural throughput without accelerator | Core portability and contributors |
| Pi 5 + AI HAT+ | Efficient compatible detector/vision model inference on Hailo | Accelerator compiler compatibility; does not accelerate all geometry/SLAM operations | Efficient specialized developer mode |
| Pi 5 + AI HAT+ 2 | Additional memory and compatible generative inference workloads | Accelerator-specific model stack; cannot assume all phone/ONNX models port directly | Optional feature experiments |
| Jetson Orin Nano Super | CUDA/TensorRT, multi-camera I/O, Linux/ROS 2, more concurrent AI options | 8 GB RAM, 7–25 W, heat/power, higher cost/weight; more setup | Advanced edge research and developer use |

Pi 5: quad Cortex-A76 CPU; models up to 16 GB published, check current regional pricing and power needs. Raspberry Pi AI HAT+ offers 13 or 26 INT8 TOPS depending on variant; AI HAT+ 2 uses Hailo-10H with advertised 40 INT4 TOPS and onboard 8 GB. Orin Nano Super advertises up to **67 sparse INT8 TOPS**, 8 GB memory and 7–25 W. These vendor TOPS figures are not directly comparable to Apple's Neural Engine, different numerical precisions, or end-to-end navigation throughput. Benchmark actual workloads with timing, accuracy and watts.

**Expected benefit of Jetson:** more flexibility for parallel depth/detection/segmentation and larger experiments, stereo/multicamera, supported CUDA optimizations and ROS development—not automatically better SLAM accuracy. **Expected benefit of Pi:** openness, standard tools, replaceable sensors and contributor onboarding—not necessarily faster inference than a phone.

**Porting principle:** portable world model and algorithm interfaces, device-specific acquisition/inference backends; model master files under a versioned registry with exports and numeric equivalence tests. Never put Swift/ARKit types into common map or navigation messages.

## 13. End-to-end benchmark and test matrix

**A. Code/unit:** transforms, quaternion/frame logic, camera projection, covariance, occupancy updates, map deltas, serialization, planner route validity, goal parsing, controller lease, timeout state machine.

**B. Simulation:** cold-start unknown room, 10 randomized unseen rooms, obstacle appearance/removal, low-light/texture-poor images, latency 20/50/150 ms, dropped frames, IMU bias, camera extrinsic error, slippage, motor saturation, blocked paths, goal impossible, loop closure discontinuity. Assert no leaked truth pose.

**C. Physical overhead:** 10 surveyed static poses, 20 short path trials, multi-heading pose, reflective floor, tag occlusion, user enters view, camera disconnected, Studio disconnected, live map update latency, robot stability.

**D. Physical onboard:** single-direction traversal, U-turn, figure-eight, corridor, return-to-origin, texture-free wall, low light, backlighting, glass and fine obstacles in supervised environment, sudden obstruction, recovery from lost SLAM and camera covered.

**E. Unknown-room:** no preloaded map, predefined explored area/target, frontier exploration, persistent map save/load, revisit after app restart and moved furniture.

**F. Multi-device:** replay identical session across ARKit reference, custom localization, Android, Pi, Jetson as available; compare output schemas, map quality, latency, physical power and memory; device features are explicitly marked unavailable rather than silently substituted.

**G. LLM:** natural language -> validated navigation goals, unknown destination response, conflicting instructions, restricted area, stop override, model offline; zero unchecked low-level motion commands.

**H. Fault injection:** camera/IMU absent, headset or camera mount altered, calibration stale, FWP1 packet drops and ownership conflict, Bluetooth disconnected, phone overheated, Studio crashes, cloud inaccessible, lost Wi-Fi, device storage full, map revision corruption and unrecognized model formats.

**Metrics:** ATE/RPE pose, tracking availability, relocalization time, 2D occupancy IoU/precision/recall using surveyed geometry, obstacle false-free rate, map coverage, route completion, path length ratio, minimum clearance, collisions/near misses, intervention rate, end-to-end sensor-to-action delay, command TTL compliance, thermal throttling, RAM, model fps, storage and energy per mission.

**Acceptance targets are to be set after G0/G1 pilots.** Suggested initial safety promotion criteria: all injected communication-loss tests enter the designed controlled-stop state within the documented timeout and braking envelope; zero observed collisions in a fixed supervised regression suite; no exploration into entirely unknown cells unless a tested local sensor confirms immediate free-space and the action is within bounded speed/stop distance; repeated successful goal navigation across multiple unseen scenes. Never state a percent success threshold without fixing suite size and test conditions.

## 14. CI, reproducibility and governance

**CI tiers:** Tier 0 build/lint/schema/unit (<minutes); Tier 1 deterministic MuJoCo replay and core planner tests; Tier 2 longer randomized simulation/nightly; Tier 3 Gazebo ROS 2 integration; Tier 4 hardware-in-loop lab and manual sign-off; Tier 5 optional Isaac Sim GPU synthetic tests.

**Pull-request contract:** design note and API schema update; deterministic test; recorded example/fixture; profiler output on target hardware if changing hot path; license check; migration notes for world schema; no real-robot deployment if tests fail. Maintain ADRs, contributor quickstart, issue labels (`good-first-issue`, `sensors`, `mapping`, `navigation`, `sim`, `ios`, `android`, `linux`, `benchmark`), public sample dataset with privacy review, hardware compatibility matrix and a failure-regression catalog.

**Studio research additions:** Live Perception (RGB + overlays), World Model (2D map/3D points/objects/topology/time), Navigation Lab (goals, paths, interventions), Experiment Lab (run configs, sensor ablations, metrics, playback, side-by-side output), Device Profiler (fps, queue sizes, thermal/memory), Calibration Wizard (phone mount and overhead camera), Dataset & Model Registry, Simulation Scenarios and Test Reports.

## 15. Most important architectural experiments

1. **Overhead as navigation source and independent estimator reference.** This validates planning early, but testing onboard mode must remove overhead input completely.
2. **Camera-only vs camera+IMU.** State the distinction honestly; ARKit VIO is not pure monocular RGB-only navigation.
3. **Metric depth without LiDAR.** Compare motion stereo/triangulation and compact learned depth; use measured-depth supervision to calibrate scale and quantify uncertainty.
4. **Active perception.** Optimize robot viewpoints for map completeness and safe clearance, not just shortest geometric path.
5. **Adaptive compute scheduler.** Run pose tracking continuously and expensive perception opportunistically; compare system accuracy and joules/mission to naïve every-frame inference.
6. **Robot-agnostic world but robot-specific traversability.** Ensure the same map can be interpreted by a balancer, rover, crab and later a drone without re-solving localization.

## 16. Decisions needed at implementation kickoff

- Exact iPhone model, OS and whether ARKit world tracking works with the planned rear-camera mount and face display arrangement.
- Camera orientation and rigid transform relative to Flamy's body; position of visible overhead tag.
- Flamy usable stable drive envelope, wheel feedback/encoder availability, motor power and emergency stop mechanism.
- Ceiling height, camera field of view, network, surveyed floor markers and safe test enclosure.
- Whether ROS 2 must be a development bridge only or a supported optional Linux runtime.
- Model licensing policy and repository license; review GPL restrictions before integrating ORB-SLAM3 into an end-user app.

## 17. Evidence and technical sources (accessed 2026-11-16)

- Apple ARKit VIO tracking: https://developer.apple.com/documentation/ARKit/managing-session-life-cycle-and-tracking-quality
- Apple ARKit sparse feature points: https://developer.apple.com/documentation/arkit/arframe/rawfeaturepoints
- Apple LiDAR sceneDepth requirements: https://developer.apple.com/documentation/arkit/arconfiguration/framesemantics-swift.struct/scenedepth
- Apple Core ML device compute: https://developer.apple.com/documentation/coreml
- Apple Xcode model profiling: https://developer.apple.com/documentation/coreml/analyzing-a-core-ml-model-s-performance-in-xcode
- OpenCV ArUco calibration and pose: https://docs.opencv.org/4.13.0/d5/dae/tutorial_aruco_detection.html
- AprilTag reference implementation: https://github.com/AprilRobotics/apriltag
- ORB-SLAM3 source and GPLv3: https://github.com/UZ-SLAMLab/ORB_SLAM3
- stella_vslam: https://github.com/stella-cv/stella_vslam
- MuJoCo rendering: https://mujoco.readthedocs.io/en/latest/programming/rendering.html
- Gazebo Harmonic sensor matrix: https://gazebosim.org/docs/harmonic/comparison/
- Nav2 costmap layers: https://ros-navigation.github.io/mkdocs.nav2.org/rolling/configuration_and_development/configuration_guide/core_servers/costmap_2d/
- Isaac Sim high-fidelity and synthetic data: https://developer.nvidia.com/isaac/sim
- Isaac Sim minimum hardware: https://docs.isaacsim.omniverse.nvidia.com/latest/installation/requirements.html
- Google ARCore depth: https://developers.google.com/ar/develop/depth
- Raspberry Pi 5 product brief: https://pip-assets.raspberrypi.com/categories/892-raspberry-pi-5/documents/RP-008348-DS-10-raspberry-pi-5-product-brief.pdf
- Raspberry Pi AI HAT family: https://www.raspberrypi.com/documentation/accessories/ai-hat-plus.html
- Jetson Orin Nano Super: https://www.nvidia.com/en-gb/autonomous-machines/embedded-systems/jetson-orin/nano-super-developer-kit/

## 18. First full end-to-end demo definition

**Start:** Factory-reset or fresh map; Flamy in a bounded room; no pre-supplied world geometry; phone and ESP32 connected; Studio optional.  
**Command:** "Explore this room, remember it, then go to the selected reachable point."  
**During run:** Phone tracks pose, observes surfaces and hazards, updates world model, selects safe local paths, executes through robot adapter/firmware; Studio shows live replica but cannot supply hidden localization or planning.  
**Finish:** Mission outcome, saved world and route, replayable sensor records, comparative benchmark metrics; successful re-localization on second start.  
**Failure condition:** If localization or obstacle clearance becomes unreliable, safe controlled stop and explanation rather than speculative movement.

**Separate demonstration:** Same path using ceiling-camera pose source, then compare against onboard-only with identical navigation core and an independent evaluator.
