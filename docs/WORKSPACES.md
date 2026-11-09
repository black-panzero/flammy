# Robot Workspaces — plan

Goal: picking a robot in Studio switches the **entire workspace**: live view, setup, firmware,
tuning, simulation, training, missions, logs and data are all that robot's. What all robots share is
**the phone brain** (camera pipeline, perception, voice, face, localization, places) plus the
platform plumbing (protocol, links, UI shell, design system).

## 1. The core idea: robots are self-contained packages

Adding a robot should mean adding one folder, with no edits to Studio. Each `robots/<id>/` becomes a
**robot package** that describes its own workspace:

```
robots/<id>/
├── robot.yaml          manifest + new `workspace:` section (below)
├── cad/ urdf/ mjcf/    design + models (already there)
├── sim/                virtual firmware (move from studio/perceptx_studio/sims/<id>.py)
├── training/           jobs.py exposing JOBS = {...}; evals (move from training/<id>_*.py)
├── firmware/           PlatformIO project, depends on firmware/common
├── docs/               BRINGUP.md, WIRING.md, ASSEMBLY.md (per robot)
└── ui/                 optional web plugin: instrument.js (Live view), icon.svg
```

`robot.yaml` gains a `workspace:` block that Studio renders generically:

```yaml
workspace:
  live:      {instrument: ui/instrument.js, controls: [drive, terrain]}     # crab: [drive, strafe, gait]
  setup:                                   # bring-up checklist; progress saved per robot
    - {id: print,  title: Print parts,        doc: docs/ASSEMBLY.md#print}
    - {id: wire,   title: Wire electronics,   doc: docs/WIRING.md}
    - {id: flash,  title: Flash firmware,     action: firmware.upload}
    - {id: imu,    title: Calibrate IMU,      action: mode.calibrate_imu}
    - {id: servo,  title: Zero servos,        action: crab.zero_servos}  # robot-specific
  firmware:  {project: firmware, envs: [crab_esp32s3], monitor_baud: 115200}
  training:  {module: training/jobs.py}    # JOBS: gait_search, eval, ...
  tune:      {groups: [...]}               # param grouping for the Tune page
  missions:  {skills: [go_to, check_place, follow, patrol]}   # gated by capabilities
```

## 2. What is per-robot vs shared

| Per robot (switches with the workspace) | Shared (one, for every robot) |
|---|---|
| Manifest, params schema, tuning groups | FWP1 protocol, UDP/BLE links, discovery |
| Live instrument (Flamy pitch, Rover bogies, Crab legs) | App shell: top bar, E-stop, palette, rail, design system |
| Setup / bring-up checklist + progress | **Phone brain**: camera capture → Vision → stream pipeline |
| Firmware project, build/flash/monitor, pin map | Perception (people, objects, obstacles), detections overlay |
| Sim + terrains/scenarios | Voice (speech in/out, wake word), Claude planner |
| Training jobs, eval results, tuned params | Face/emotes, phone status, Studio ⇄ phone link |
| Recordings, param snapshots, mission history | **Places & map** (same house, ARKit world frame) |
| Hardware link address (last IP / BLE id) | Camera datasets (tagged with robot id) |
| Logs view (filtered to this robot) | Log store, recorder format, mission engine |

**Phone brain is shared, robot-aware.** When the phone attaches, it gets the active robot's **mount
profile**: camera extrinsics (from the URDF `phone_camera_link`), mount orientation, drive interface
(balance / skid / holonomic), speed limits and the skills it supports. Skills are written against a
generic `move(vx, vy, w)` + `pose()` interface and each robot adapter maps it: Flamy drives camera-first,
Rover skid-steers, Crab can strafe toward a target without turning.

## 3. Studio architecture

### Backend
- **`Workspace`** class (new `workspace.py`), one per robot, lazily created: manifest, param schema,
  sim factory, training job registry, firmware tool, data dir, link settings, setup progress.
- **`Studio.active`** points to one workspace. **Switch flow:**
  1. Refuse while armed or a flash is running; otherwise ask the UI to confirm (job running).
  2. Disarm → stop sim → close the robot link → pause the recorder.
  3. Activate the new workspace → restore its link (sim or last hardware IP) → start its sim if it was running.
  4. Broadcast a `workspace` message with the full descriptor.
  Phone and places keep running across the switch.
- **Firmware tool** (`firmware.py`): wraps `pio run / -t upload / device monitor` for the workspace's
  project, streams output to the UI, lists serial ports, and remembers the board env.
- **Data layout:** `studio/data/workspaces/<id>/{recordings,train,params,missions,setup.json,link.json}` and
  `studio/data/shared/{places.json,datasets/,phone/}`.
- **Plugin loading:** the sim from `robots/<id>/sim`, training from `robots/<id>/training/jobs.py`, and the UI
  plugin served at `/robots/<id>/ui/*.js` (whitelisted to `ui/`, `cad/renders/`, `docs/`, plus `urdf/*.urdf` + `meshes/*.stl` for the Overview's live CAD view).

### Frontend
- **The URL carries the workspace:** `#/crab/live`, `#/rover/train`, `#/flamy/firmware`. Bookmarks,
  back/forward and separate tabs all work.
- **Home = workspace picker:** a card per robot (render, status sim/online/offline, last session, setup
  progress), plus "New robot", which explains the package format. The top-bar switcher and ⌘K also switch.
- **Workspace rail** (same for every robot; content comes from the descriptor):
  - **Overview:** the live CAD design (URDF + STL meshes, posed from telemetry, orbit/zoom), status, last runs,
    setup progress, quick actions.
  - **Live:** the robot instrument plugin plus shared camera/phone panels.
  - **Setup:** checklist with docs and one-click actions.
  - **Firmware:** board/env picker, build, flash, serial monitor, pin map.
  - **Tune:** params grouped per manifest.
  - **Simulate & Train:** robot-specific scenarios and jobs, results history.
  - **Missions:** skills gated by capability; places shared.
  - **Hardware:** BOM, CAD renders, wiring, joints (today's Builder).
  - **Logs.**
- **Switching feels like changing rooms, not a reload:** the shell stays, the content cross-fades, and the
  accent glyph and robot name change. State is kept per workspace (scroll, filters, chart buffers), so
  going back is instant.

## 4. Firmware: one shared core, one project per robot

Move the robot-independent firmware into `firmware/common/` (PlatformIO lib): `fwp1`, `params`
store, `safety` (owner/TTL/estop), `link_ble`, `link_udp`, `link_serial`, `battery`, `status_led`,
`imu_mpu6050`. Each robot's `firmware/` holds only its control and actuation:
- Flamy: balance controller + stepper/DC.
- Rover: 8-channel skid-steer with a gyro yaw loop.
- Crab: gait engine + IK + STS3215 bus driver (port the CrabSim gait 1:1, as Flamy's sim mirrors its firmware).

`lib_extra_dirs = ../../../firmware/common`. Native tests stay per package, plus a shared protocol test.

## 5. Phases

| Phase | Deliverable | Done when |
|---|---|---|
| **W1 Workspace core** | `Workspace` backend, switch flow, per-robot data dirs, `workspace` WS message, URL routing `#/<robot>/<page>`, Home picker | Switch crab ⇄ rover ⇄ flamy and every page reflects the active robot; data lands in its own folder |
| **W2 Robot packages** | Move sims, training and docs into `robots/<id>/`; `workspace:` blocks; `jobs.py` per robot (crab gait search + eval, rover eval, Flamy LQR/CEM/eval); UI instrument plugins | Studio has no robot names hard-coded; a dummy 4th robot folder shows up as a workspace |
| **W3 Firmware page + shared core** | `firmware/common` extraction; build/flash/monitor from Studio; Rover and Crab firmware projects that build | `pio run` green for all robots from the Firmware page; Flamy tests still pass |
| **W4 Setup + Tune** | Bring-up checklists with actions and persisted progress; per-robot tune groups | A new user can bring up each robot from the Setup page alone |
| **W5 Shared phone brain** | Mount-profile handshake; iOS app robot-aware (drive interface, skills, extrinsics); shared camera pipeline in Studio (stream, overlay, dataset capture tagged by robot) | The same phone drives all three robots; "check the front door" works on rover and crab in sim via phone-sim |
| **W6 (later) Fleet** | Several workspaces live at once (one sim per port), side-by-side view | Run rover + crab sims together |

W1 → W2 are the foundation and deliver the "everything switches" experience. W3–W5 can then run in parallel.
