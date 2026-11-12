# Flamy: kickstand, get-up, learned skills, training arena — plan + contracts

**Update 2026-11-13: every servo is an MG90S.** The kickstand servo of Flamy 1, 2 and 3 is now an MG90S (0.216 N m
stall), not the 20 kg.cm servo this plan sized in §2. It cannot lift the body (up to 0.8 N m lying flat) or stop a
fall. So of §1 items 1 and 4 only this is left: disarm leans the robot back onto a parking leg (one lean: 13 deg on
Flamy 2, 9 deg on Flamy 1, 10 deg on Flamy 3; the leg stands on a hard stop so the servo holds next to nothing) and
arm stands it up again on the wheels. There is **no get-up after a fall onto its back, no catch, and no choice of rest
angle**; armed on its back the robot tries, fails and logs "help me up". The skills below still exist in the shared
code (swing leg, front stand) and are tested on a fake model, but no robot uses them. What changed where:
`robots/flamy/docs/ASSEMBLY.md` "Rear kickstand", `protocol/PROTOCOL.md` "Parking leg", `robots/flamy/docs/SKILLS.md`.
The rest of this file is the plan as written on 2026-11-10.

Status: in progress (2026-11-10). Owner: main session; work split across agents A1, A2, C (phase 1) and B (phase 2).
Every agent reads this file first. **Contracts in §3 are fixed**; if one is impossible, report back instead of
changing it unilaterally.

## 1. What the user asked for

1. After a fall, disarm → arm must make Flamy **get up by itself**, then balance, then take manual control.
2. Live shows the **IMU readings** (accel + gyro + fused pitch), the **thrust** commanded to each wheel, the
   stand, and *how* it gets upright (phase timeline). The Live CAD view mirrors the robot (sim or physical).
3. Manual control with **WASD and the 4 arrow keys**.
4. A **servo-driven kickstand on the back**: instead of the upper body + phone crashing when it shuts down or
   falls, the stand catches it and holds it at a rest angle of **1–60° from the ground** (param).
5. Skills learned in a **real physics engine** (MuJoCo 3.17 — installed, fast, no GPU needed; Gazebo/ROS stay
   for ROS integration, not training): **balance, get up, rest down, turn right/left**, etc.
6. A separate **Training arena** in Studio: watch the robot move on different terrains while it trains/evaluates.
7. Trained models are **promoted to the robot as skills** (versioned files in the robot package, runnable by the
   sim virtual firmware and by the ESP32 firmware).

## 2. Design decisions

- **Physics/training engine: MuJoCo** (CPU, 4 cores, 7 GB RAM, no torch/jax). Learner: **numpy evolution
  strategies (CMA-ES / OpenAI-ES) over small MLP or structured policies**, parallel rollouts with
  multiprocessing. Small policies (≤ 2 hidden layers × 32) so they run on an ESP32 at 200 Hz.
- Skills are **hybrid where that is honest**: a learned policy may sit on top of the existing PD balance loop
  (residual) or replace it; get-up may be a learned open-loop/closed-loop stand + wheel sequence. Whatever is
  shipped must be verified in MuJoCo with randomized mass/friction/latency/sensor noise.
- **Stand geometry**: rear-mounted folding leg on a servo at the back of the chassis near the axle. Stowed flat
  against the back. Deployed, its foot touches the ground behind the wheels so the body rests leaning BACK at
  `stand_rest_deg` measured **between the body axis and the ground** (1–60°; 90° = upright). The phone faces
  forward (screen forward, PLAN.md), so leaning back keeps the phone off the ground. Forward falls: a front
  bumper/skid protects the phone; get-up from face-down uses wheel thrust (and the stand if geometry allows) —
  A1 must prove in MuJoCo which falls are recoverable and report honestly.
- Servo sizing comes from the CAD mass properties (A1): torque needed to lift the body from the rest angle to
  near upright via the stand, with margin (likely MG996R-class metal-gear, 5–6 V from a buck).
  (Superseded 2026-11-13: the stand servo is an MG90S and only parks the robot, see the update at the top.)

## 3. Contracts (fixed)

### 3.1 Model names (URDF/MJCF)
- New joint `stand_joint` (revolute, body → stand leg). Angle `q_stand` in rad: **0 = stowed**, positive =
  deploying (leg swings down/back). Range 0 … `stand_max_deg` (A1 picks, ≥ 120°).
- MJCF actuator `stand_servo` (position servo with realistic kp/force limit from the chosen servo), wheel
  actuators keep their existing names. Sensors: keep existing IMU site/sensors; add `stand_pos`.
- Manifest `joints: [stand_joint]` (Flamy now relays JOINTS, ≤ 20 Hz).
- **Front kickstand (added 2026-11-10)**: joint `front_stand_joint` (revolute, body → front leg, 0 = stowed flat
  against the front, + = leg swings forward/down), mesh `front_stand.stl`, MJCF actuator `front_stand_servo`, sensors
  `front_stand_pos`, `front_stand_vel`, `front_stand_torque`, `front_stand_touch` (site `front_stand_foot`).
  Manifest `joints: [stand_joint, front_stand_joint]`. Optional everywhere: the sim (`FlamySim.has_front_stand`) and
  the firmware (`PIN_FRONT_STAND` -1) behave exactly as before without it. Its geometry is fitted from the MJCF by
  forward kinematics (sim) / set from the CAD in `flamy_config.h` `FRONT_STAND_*` (firmware), per drive model.

### 3.2 Protocol (FWP1 additions — PROTOCOL.md, Python reference, C++ lib, Swift codec)
Client → robot:
- `0x16 STAND` — `u8 mode` (0 STOW, 1 DEPLOY to rest angle, 2 AUTO = firmware decides), `i16 angle_cdeg`
  (target stand rest angle from ground, 100–6000; 0 = use param). Owner-only like DRIVE.
- `0x17 SKILL` — `u8 skill_id`, `u8 action` (0 stop, 1 start), `i16 arg` (skill-specific, e.g. turn angle cdeg).
  ACK status 4 = unknown skill.
Robot → client:
- `0x86 IMU` — at telem_hz: `u32 t_ms`, `i16 ax, ay, az` (mg), `i16 gx, gy, gz` (0.1 °/s), `i16 pitch` (0.01°
  fused), `i16 roll` (0.01°), `u8 accel_trust` (0–255 = complementary-filter accel weight).
- `0x87 ACTUATORS` — at telem_hz: `u32 t_ms`, `i16 thrust_l, thrust_r` (wheel command, mm/s² accel command;
  DC robots also fill duty), `i16 duty_l, duty_r` (‰, −1000…1000), `i16 stand_cdeg` (measured/estimated stand
  angle, 0.01°), `i16 stand_cmd_cdeg`, `u8 phase`, `u8 skill_id` (0 none), `u16 skill_t_ms`.
- STATE `state` adds: **9 GETTING_UP, 10 RESTING (on the stand, motors off or holding), 11 LOWERING (rest-down
  in progress)**. FALLEN stays for "tipped and not on the stand".
- `phase` enum (ACTUATORS): 0 none, 1 detect, 2 stand_push, 3 swing_up, 4 catch, 5 balance, 6 lower, 7 settle.
- Skill ids: 1 balance, 2 get_up, 3 rest_down, 4 turn_left, 5 turn_right, 6 spin_in_place, 7 drive_straight,
  **8 catch** (internal: the supervisor starts it on a fall; SKILL start of 8 → ACK 4; it shows in ACTUATORS
  `skill_id` while the stand catches the body); ids ≥ 32 are robot-package custom. The robot advertises its installed skills via LOG/INFO extension or the
  Studio reads them from the robot package (`robots/<id>/skills/`).
- New params (ids 26–31, Flamy): 26 `stand_rest_deg` (default 45, 1–60), 27 `stand_auto` (1), 28
  `getup_enable` (1), 29 `stand_speed_dps` (servo slew), 30 `getup_max_tries` (3), 31 `stand_trim_deg` (0).
- **Front kickstand (backward compatible)**: STAND gains an optional trailing `u8 which` (0 rear = absent, 1 front,
  2 both; senders omit it for rear); ACTUATORS appends `i16 front_stand_cdeg, i16 front_stand_cmd_cdeg` (24 bytes;
  decoders accept 20 = no front stand); params 32 `front_stand_enable` (1), 33 `front_rest_deg` (50, 30–60),
  34 `front_stand_trim_deg` (0). Studio `stand` gains `which`; `actuators` gains `front_stand_deg`,
  `front_stand_cmd_deg` (null without a front stand).

### 3.3 Supervisor behaviour (sim virtual firmware == firmware)
- BALANCING and |pitch| > fall_angle → if `stand_auto`: deploy stand immediately (catch) → when the body is
  resting on it → RESTING (motors off). Else FALLEN.
- DISARM while BALANCING → LOWERING (rest_down skill: lean back under control onto the stand) → RESTING.
- ARM while RESTING or FALLEN (and `getup_enable`) → GETTING_UP (get_up skill) → BALANCING on success →
  stand stows. Failure after `getup_max_tries` → FALLEN + LOG warn. ESTOP from anywhere: motors off, stand
  goes to/stays at DEPLOY (it is the safe state), latched until ARM.
- ARM while upright and still (as today) → ARMED_WAIT → BALANCING.
- Front kickstand (when fitted and `front_stand_enable`): the same supervisor transitions; the skills choose the stand.
  catch on a forward fall deploys the front leg (rear stays stowed) → RESTING leaning forward at `front_rest_deg`
  (protection pose, phone clear); a fall too fast to catch ends FALLEN on nose + guard with the front leg propping.
  get_up from face down (`pitch − trim > fall_angle/2`) = detect → stand_push with the front leg (wheels free) →
  balance; a stalled push with the wheels on the floor finishes with the wheel throw (`FRONT_STALL_SWING`).
  ESTOP deploys each stand unless the body lies beyond `fall_angle` on the other side (upright: both).
  New TUNABLE / `skills::Tuning` names: `FRONT_STAND_MAX_DEG`, `FRONT_HANDOVER_DEG`, `FRONT_STALL_SWING`.

### 3.4 Skill package format
```
robots/<id>/skills/<name>/
  skill.yaml   # id, name, title, kind: mlp|linear|sequence|gains, version, obs: [...], act: [...],
               # rate_hz, trained: {job_id, algo, steps, wall_s, seed, date}, eval: {scenario: metrics},
               # requires: [stand], status: promoted|candidate
  policy.json  # weights + normalization (obs_mean/std, act_scale) or sequence keyframes / gains
  policy.h     # generated C header (float arrays) for firmware
```
`robots/<id>/skills/index.yaml` lists installed (promoted) skills. `kind: gains` on balance = PD/PI gains; on
any other skill = overrides of the built-in controller's tuning constants by name (`skill_runtime.TUNABLE` =
firmware `skills::Tuning`, e.g. GETUP_HANDOVER_DEG, SWING_ACCEL, REST_TOUCH_DEG). Act names include `cmd_v` (m/s,
the balance loop's speed setpoint) so drive-type skills can be packages. Training writes candidates under
`robots/<id>/training/runs/<job_id>/`; **promote** copies a candidate into `skills/<name>/`, bumps version,
regenerates `policy.h`.

### 3.5 Studio server ↔ web (JSON over the existing WebSocket; STUDIO_API.md)
- `imu` and `actuators` messages relayed like `robot`/`joints` (same field names as §3.2, scaled to SI-ish
  units: accel g, gyro °/s, pitch/roll °, thrust m/s², duty −1…1, stand °).
- Client → server: `{type:"stand", mode, angle_deg}`, `{type:"skill", skill, action, arg}`.
- Arena: `{type:"arena", action:"start"|"stop", job|scenario, terrain, speed}` → server streams
  `{type:"arena_frame", t, terrain, bodies:{base:{p:[x,y,z], q:[w,x,y,z]}}, joints:{name:angle}, reward, episode,
  phase}` at ≤ 30 Hz, plus `{type:"arena_scene", terrain:{kind, size, hfield? (downsampled), boxes:[...]}}` once.
- Skills: `{type:"skills"}` → list; `{type:"skill_promote", job, name}`.

## 4. Work split

| agent | scope | files |
|---|---|---|
| A1 CAD | stand leg + servo + bumper in FreeCAD; URDF/MJCF (stand_joint, stand_servo, collisions, sensors); mass props; renders; prove get-up/catch feasibility in raw MuJoCo; servo choice | robots/flamy/{cad,urdf,mjcf,meshes,README.md}, robot.yaml physical/mass/components/joints |
| A2 Firmware+protocol | §3.2/§3.3 in PROTOCOL.md, Python protocol (studio), sim virtual firmware (robots/flamy/sim), C++ firmware (lib/fwp1, safety, controller, new stand servo driver + skill runtime for MLP/sequence), Swift codec, server relay of imu/actuators/stand/skill | protocol/, studio/perceptx_studio/{protocol,server,link,…}.py, robots/flamy/{sim,firmware}, mobile/ios codec |
| C Studio UI | Live: IMU card (live sparklines), thrust L/R, stand angle + controls, phase timeline (how it got up), CAD stand joint + large pitch (lying down); WASD + arrows; Training arena page (3D terrain + robot from world poses, run/stop, reward chart, episode list); Skills panel (installed, candidates, promote); demo-mode producers so everything is visible without a server | studio/web/** |
| B Training (phase 2) | MuJoCo envs (balance, get_up, rest_down, turn) with domain randomization + terrains; ES trainer (multiprocessing); eval; export/promote to skills; jobs wired into Studio train jobs; arena streaming from server | robots/flamy/training/**, robots/flamy/skills/**, studio/perceptx_studio/ (arena/jobs) |

Rules for all agents: Studio pages must stay viewport-fit with no page scroll (except Setup) at 1400×900 and
2560×1440; no pip/npm installs (disk tight); no Artifact tool; don't commit; git identity if needed
`blackpanzero <darelladero@gmail.com>`.
