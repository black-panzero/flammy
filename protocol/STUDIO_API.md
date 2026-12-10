# Perceptx Studio API (laptop) — JSON over WebSocket

Studio = `python3 -m perceptx_studio [--sim] [--robot <id>]` (`--robot` overrides the last session) (stdlib + `websockets` + `numpy` + `pyyaml` + `mujoco`, nothing else).
- HTTP static UI: `http://<laptop>:8080/` (serves `studio/web/`)
- WebSocket: `ws://<laptop>:8765/ui` (Mission Control browser) and `ws://<laptop>:8765/phone` (iPhone app, optional)
- `GET /api/config` → `{ws_port, ws_ui, ws_phone, ws_face}` (the web UI uses it to find the WebSocket port)
- `GET /robots/<id>/ui/<file>` (`.js/.mjs/.css/.svg/.json`), `GET /robots/<id>/docs/<file>` (`.md` + images),
  `GET /robots/<id>/cad/renders/<img>` (`.png/.jpg/.jpeg/.webp/.svg`), `GET /robots/<id>/urdf/<file>` (`.urdf` only, as
  `application/xml; charset=utf-8`; never `.xacro`), `GET /robots/<id>/meshes/<file>` (`.stl` only, `model/stl`)
  → robot package files (the last two feed the Overview's live CAD view). Only these five folders
  and extensions, `<id>` must have a `robot.yaml`, no hidden or `..` segments (checked again after resolving);
  anything else → 404. Text types carry `; charset=utf-8` (`.js` = `text/javascript`, `.md` = `text/markdown`).
- `GET /assets/robots/<id>/cad/renders/<file>` → legacy alias of the renders folder

**Workspaces.** Studio works with one robot at a time, the **active workspace** (protocol/WORKSPACE_CONTRACT.md):
every `robots/<id>/robot.yaml` package is one. At start it opens `--robot`, else the workspace activated last
(`data/workspaces/<id>/session.json`), else the first. Switch with the `workspace` message (`robot` select is an
alias). The manifest supplies the param schema (manifest `params:`, ids 32+; without `params:` the FWP1 core table,
ids 1–25 = Flamy), the joint names, the drive interface, the sim (`sim: {file, class, mjcf}`, package-relative,
imported by path), and the `workspace:` block (setup, firmware, training jobs, tune groups, missions, sim scenarios).

Data: `data/workspaces/<id>/{recordings/, train/, params/, missions/, setup.json, link.json, session.json}` and
`data/shared/{places.json, datasets/, phone/}`. Recorder, trainer, missions and param snapshots (`param_save`, the Tune page's `tune`) write
into the active workspace; places are shared. An old `data/{recordings,train}` moves to `workspaces/flamy/`, and
`data/places.json` to `shared/`, on first start. A robot whose sim is not ready can still be selected: the sim stays
stopped, `sim.error` says why, and a `log` reports "<Name> sim unavailable: …".

Every message is one JSON object with a `"type"` string. Units in JSON are SI unless named otherwise
(robot-level FWP1 messages are passed through with the field names of `protocol.to_dict`).

## Server → UI

| type | fields |
|---|---|
| `hello` | `session`: this connection's session id (see "Sessions"), `workspaces`: [WorkspaceCard], `active_workspace`: id, `studio_version`, `robots`: [manifest summary from robots/*/robot.yaml, ordered flamy, rover, crab, …; each adds `path`, `assets`, `renders`: [URL], `sim_available`: bool, `sim_error`], `active_robot`: id, `params_schema`: [{id,name,default,min,max[,unit,note]}] of the active robot |
| `workspace` | the active **WorkspaceDescriptor** (WORKSPACE_CONTRACT.md), sent on connect and after every switch. Extras: `hardware.urdf_url` (flat URDF for the Overview CAD view, or null), `training.error` (jobs.py failed to import), `training.jobs[].options` (enum choices per config key, when jobs.py gives them), `training.history[]` = {job_id, kind, status, finished_at, metrics, summary, file}, `hardware.docs[]` also has `file` |
| `workspace_switch` | `status`: "ok" \| "refused" \| "confirm", `from`, `to`, `reason`. "ok" is broadcast; "refused" / "confirm" go to the requesting client only |
| `setup` | `robot`, `steps`: [{id, title, doc_url, action, done, done_at, `auto`, `skill`?, `check`?, `check_status`?, `check_error`?}], `progress` 0..1 — see "Setup" below. Re-sent whenever a check status changes or a check auto-passes a step |
| `setup_action` | `robot`, `step` (or null), `action` ("skill.<name>" \| "mode.<m>" \| "firmware.<a>"), `skill`?, `status`: "running" \| "done" \| "failed" \| "refused", `lines`: [str] (cumulative), `result`, `reason`? — see "Setup" |
| `tune_snapshots` | `robot`, `snapshots`: [{id, name, t, source, note, count}] newest first — see "Tune" |
| `tune_diff` | `robot`, `a`, `b` (the refs asked), `a_name`, `b_name`, `rows`: [{id, name, unit, group, a, b, delta, changed}], `changed`, `total` |
| `tune_result` | `robot`, `action`, `ok`, `error`? + per action (see "Tune") — to the requester only |
| `firmware` | `robot`, `project_exists`, `envs` (from platformio.ini `[env:*]`, else the manifest), `default_env`, `pio_available`, `status` ("ready" \| "planned"), `monitor_baud`, plus the Firmware tool state: `pio_path`, `has_native_tests`, `project_dir`, `lock`, `history` (last 20 jobs), `job` (current / last `firmware_job` or null), `monitor` {open, port, baud} — see "Firmware" below |
| `robot` | `active`: id, `name`, `drive`: manifest drive block, `holonomic`: bool, `joints`: [names, JOINTS order], `params_schema`, `sim_available`, `sim_error`. Sent on connect and after every switch |
| `link` | `target`: "real" \| "sim" \| "none", `transport`: "udp" \| "via_phone" \| "none", `addr`, `rtt_ms`, `connected`: bool, `robot`: active id |
| `state` | FWP1 STATE fields as in `protocol.to_dict` (+ `rx_hz`) — throttled to 30 Hz for UI. `state_name` adds "getting_up", "resting", "lowering" (Flamy kickstand, PROTOCOL.md); `pitch_deg` is valid over ±180° |
| `info` | FWP1 INFO fields |
| `param` | `id`, `name` (from the active robot's schema), `value` |
| `joints` | `robot`, `names`: [manifest joint names], `angles_rad`: [float] — relayed FWP1 JOINTS, ≤ 20 Hz (rover bogies: + = nose up; rover `*_pair` dual-wheel carriers roll: + = left tyre up; crab: coxa + CCW from above, femur + lifts, tibia + folds down) |
| `imu` | relayed FWP1 IMU at ≤ 30 Hz: `t_ms`, `ax`, `ay`, `az` (g, body frame x fwd / z up), `gx`, `gy`, `gz` (°/s), `pitch` (° fused, + = forward, ±180), `roll` (°), `accel_trust` (0…1, filter accel weight scale), `robot`, `rx_hz` |
| `actuators` | relayed FWP1 ACTUATORS at ≤ 30 Hz: `t_ms`, `thrust_l`, `thrust_r` (m/s² wheel accel command), `duty_l`, `duty_r` (−1…1; steppers: wheel speed cmd / max speed), `stand_deg`, `stand_cmd_deg` (rear stand joint °, 0 = stowed), `front_stand_deg`, `front_stand_cmd_deg` (front stand joint °; `null` on a robot without a front stand, i.e. a 20-byte ACTUATORS), `phase` (int) + `phase_name` ("none" \| "detect" \| "stand_push" \| "swing_up" \| "catch" \| "balance" \| "lower" \| "settle"), `skill_id` + `skill` (name, "none" when idle), `skill_t_ms`, `robot`, `rx_hz` |
| `log` | `level`, `text`, `source` ("robot" \| "studio" \| "phone") , `t` (unix s) |
| `phone` | `connected`, `name`, `battery`, `thermal`, `brain_state` ("idle" \| "listening" \| "thinking" \| "acting"): the native app only. `web`: [{`name`, `addr`, `role`: "phone" \| "face", `standalone`, `secure`, `showing`, `sensors`}]: phone web app connections and face displays (see "Phone app") |
| `sessions` | `sessions`: [Session], `brain`: session id or null (see "Sessions") |
| `phone_nav` | the phone app's autopilot status (see "Phone app") |
| `discovered` | reply to `discover`: `robots`: [{`addr`, `name`, `board`, `fw`, `robot`}] (see "Phone app") |
| `phone_frame` | `jpeg_b64`, `w`, `h`, `t`, `detections`: [{label, conf, box:[x,y,w,h] normalized}] |
| `phone_pose` | `x`,`y`,`z` (m, ARKit world), `yaw` (rad), `tracking`: "normal" \| "limited" \| "none" |
| `speech` | `role`: "user" \| "flamy", `text`, `final`: bool |
| `emote` | `name` |
| `mission` | `id`, `title`, `status` ("queued"\|"running"\|"done"\|"failed"\|"aborted"), `steps`: [{label,status}], `report`: {text, verdict, confidence, image_b64?} |
| `mission` (map path) | the same, plus `path`: {`cell`, `waypoints`, `blocked`, `route`, `marks`, `legs`, `totals`, `geometry`, `start`, `loop`, `rejoin`, `true_route`, `diversions`, `leg`, `reroutes`[, `waiting`]}: the plan being followed (see `path_plan`); `leg` = index of the leg being driven (-1 before the first, `legs.length` when done). When the blocked cells change under it (`path` obstacles, `obstacle`) and the route ahead is no longer clear (or a shorter one opened), the robot stops, the leg being driven is cut where it stands (`stopped`: true) and the legs after it are replaced by the new route (`reroutes` counts these). `waiting` = why there is no way through; it stands for up to 60 s for the obstacle to go, then fails |
| `path_plan` | reply to `path` plan, to the asking client: `req`, `robot`, `ok`, `error`, `cell`, `waypoints` [[x, y] m, snapped to the grid], `blocked` [[i, j] cells], `loop`, `start` [x, y, heading_deg], `route` [[x, y]...] (starts at the robot), `marks` (index in `route` of each waypoint), `legs`: [{`n`, `from`, `to`, `turn_deg` (+ = left), `heading_deg`, `distance_m`, `wheel_turns` (= distance / (pi x wheel diameter)), `spin_wheel_turns` (each wheel, opposite ways, for the turn), `waypoint`}], `totals`: {`legs`, `distance_m`, `turn_deg`, `wheel_turns`, `spin_wheel_turns`, `est_s`, `end`, `end_heading_deg`}, `geometry`: {`wheel_diameter_mm`, `circumference_mm`, `track_mm`, `source`: "robot" (live parameter) \| "manifest"}. Obstacles: `true_route` [[x, y]...] = the path as drawn (start, waypoints, straight lines); each leg has `divert` (true = part of a diversion round an obstacle); `diversions`: [{`from` (where the robot leaves the drawn path), `to` (where it is back on it), `points`, `skipped` (the stretch of the drawn path it replaces), `legs` [first, last `n`], `distance_m`, `direct_m`, `extra_m`}]; `totals` adds `diversions`, `extra_m`; `rejoin` echoes the request. A diversion's `rejoins` is false when it ends beside a blocked waypoint instead of back on the path. A block against a waypoint does not break the route: `adjusted`: [{`waypoint`, `at` [x, y], `off_m`}] = the nearest free grid intersection the robot goes to instead; `skipped_waypoints`: numbers of waypoints with no way to them (left out, the rest is still driven); `warnings`: the same in words. `error` is only set when the robot is boxed in or no waypoint at all can be reached |
| `obstacles` | `robot`, `items`: [{`id`, `x`, `y`, `w`, `h` (m, map frame), `source`, `t`}]: obstacles reported with `obstacle` (kept in memory, per robot); on connect and after every change |
| `paths` | `robot`, `paths`: [{`id`, `name`, `cell`, `waypoints`, `blocked`, `loop`, `saved_at`}]: this robot's saved map paths (`data/workspaces/<id>/paths.json`); on connect, on a workspace switch and after every change |
| `odom` | 10 Hz while STATE arrives: `robot`, `x`, `y` (m), `heading_deg`: the pose in the map frame; `trip_m`, `revs_left`, `revs_right` (wheel revolutions since the last trip reset; null without wheels), `scale` (distance calibration), `measured` (false: DC motors without encoders, the distance is the commanded one, counted only while a drive is commanded: standing balance and turns on the spot are ignored), `holding` (true while such a robot's reported motion is being ignored), `mm_per_rev`, `wheel_diameter_mm`, `circumference_mm`, `track_mm`, `accel_fwd` / `accel_peak` (m/s², IMU forward acceleration with gravity removed: a cross-check, never integrated into distance), `calibration`: {`commanded_m`, `measured_m`, `at`} \| null. With `scale` 1 and no `zero` the pose equals STATE's `x_mm`, `y_mm`, `heading_deg` |
| `pad_profile` | `robot`, `profile`: {`layout`, `bindings`, `invert`, `deadzone`, `speed`} \| null: the game controller's settings saved for that robot (`data/workspaces/<id>/controller.json`); on connect, on a workspace switch, and to the other clients after a save. null = nothing saved yet: the UI uploads its own |
| `places` | `places`: [{id, name, x, y, yaw}] |
| `recording` | `active`, `file`, `duration_s` |
| `train` | `job_id`, `kind` (a key of the active robot's JOBS), `robot`, `status` ("queued" \| "running" \| "done" \| "failed" \| "aborted" \| "unavailable"), `progress` 0..1, `metrics`: {...}, `result`: {...} (+ `file`: stored JSON). Welcome replays only the active robot's jobs |
| `pad_link` | the game controller on this laptop (`perceptx_studio/pad_link.py`): `supported` (false off Linux: the UI then uses the browser's own view), `state`: "waiting" (nothing connected since Studio started) \| "connecting" \| "connected" \| "lost" (went away by itself) \| "disconnected" (by the user), `transport`: "usb" \| "bluetooth", `name`, `vendor`, `product`, `mac`, `since` / `started` / `connected_at` (unix s), `lost_after_s`, `connections`, `reason`, `error`, `battery` {percent, charging}, `usb`: [{name, mac}], `bluetooth` {available, powered, paired: [{mac, name, connected, trusted}]}, `pairing` {stage, text, found} or null, `listen`, `busy`. Sent on connect and on every change. The UI only drives from the browser Gamepad matching `vendor`/`product` while `state` is "connected" |
| `motor_start` | motor start test progress: `step` 1..4 of `of`, `name` ("Left wheel forward", ...); at the end `step` 0, `start`: {name: duty or null}, `deadband`: the value set (null = no result), `was`: the value before |
| `sim` | `running`, `realtime_factor`, `scenario`, `phone_mass_g`, `robot`: active id, `terrain`: "flat" \| "rough" \| "rocks" \| "ramp", `error`: why the sim isn't running (or null) |

## UI → Server

| type | fields |
|---|---|
| `connect` | `target`: "real" \| "sim", `addr`? (ip, default broadcast discovery) |
| `drive` | `v` (m/s), `w` (rad/s), optional `vy` (m/s, + = left) — UI sends at 20 Hz while held; server forwards with ttl 300 ms as DRIVE, or as DRIVE3 (vx = v) when `vy` ≠ 0 or the active robot is holonomic (crab) |
| `workspace` | `action`: "select", `id`, `confirm`?: bool — switch flow: refused while armed (BALANCING/ACTIVE/ARMED_WAIT) or for an unknown id; "confirm" while a training job runs unless `confirm` is true; else stop drive → stop recorder → stop job → stop sim → close link → activate → restore link (sim if the previous robot was on sim, else this robot's `link.json` last_addr) → `workspace`, `robot`, `link`, `sim`, `setup`, `firmware` (params arrive from the robot) → `workspace_switch` ok. Phone link and places persist |
| `robot` | `action`: "select", `id` — alias of `workspace` select (same rules, also answered with `workspace_switch`); unknown ids are a logged error |
| `setup` | `action`: "set", `step`, `done`: bool → persisted to setup.json (clears `auto`), broadcast as `setup`; unknown step → logged error |
| `action` | `name`: "skill.<name>" \| "mode.<mode>" \| "firmware.<build\|upload\|clean\|test>", `step`?, `confirm`?: bool (answers `needs_confirm`), `arg`? (skill arg, default the manifest's), `stop`?: true (SKILL stop), `env`?, `port`? → `setup_action` — see "Setup" |
| `tune` | `action`: "snapshots" \| "save" \| "restore" \| "delete" \| "diff" \| "export" \| "import" \| "apply_result", … → `tune_snapshots` / `tune_diff` / `tune_result` — see "Tune" |
| `estop` | — |
| `arm` | `on`: bool |
| `mode` | `mode`: "idle" \| "balance" \| "wheels_test" \| "calibrate_imu" |
| `claim` | `force`: bool |
| `stand` | `mode`: "stow" \| "deploy" \| "auto" (or 0/1/2), `angle_deg`? (rest angle from the ground 1…60; omitted/0 = param `stand_rest_deg`, or `front_rest_deg` 30…60 for the front stand), `which`? "rear" (default) \| "front" \| "both" (or 0/1/2) → FWP1 STAND (+ trailing `which` byte unless rear) |
| `skill` | `skill`: name ("balance" \| "get_up" \| "rest_down" \| "turn_left" \| "turn_right" \| "spin_in_place" \| "drive_straight") or id, `action`: "start" \| "stop" (or 1/0, default start), `arg`? (turn angle in ° for turns, distance in m for drive_straight; omitted = skill default) → FWP1 SKILL (turn ° → cdeg, m → mm). Unknown names are a logged error |
| `param_set` | `id` or `name` (resolved against the active robot's schema; unknown → logged error), `value` |
| `param_save` | — |
| `record` | `on`: bool |
| `sim` | `action`: "start" \| "stop" \| "reset" \| "push" \| "terrain", `scenario`?, `force_n`?, `name` (terrain: "flat" \| "rough" \| "rocks" \| "ramp"; no-op for sims without terrains) |
| `train` | `kind`, `config`: {} — resolved against the active workspace's `training/jobs.py` JOBS; `config` is merged over the job's defaults; runs in a subprocess with the package as cwd |
| `mission` | `action`: "start" \| "abort", `text` (natural language) — forwarded to phone brain if connected, else Studio planner |
| `path` | Missions map. `action`: "plan" (`req`, `cell` 0.1 \| 0.25 \| 0.5 m, `waypoints` [[x, y]], `blocked` [[i, j]]: cell (i, j) spans [i, i+1] x [j, j+1] cells, `loop`) → `path_plan`; "run" (same fields + `name`) → a `mission` with `path`, one step per leg (turn to the next point, drive to it), stopped with `mission` abort; "save" (`name` + the path; same name replaces) / "delete" (`id`) → `paths`. "obstacles" (`blocked`): the map's blocked cells changed while the path is being driven → the mission re-routes if it has to. `rejoin` (default true): keep to the drawn line and leave it only round an obstacle, 0.2 m before its keep-out zone, back on the line 0.2 m after; false = the shortest way from waypoint to waypoint. The route starts at the robot's `odom` pose and takes the shortest way round blocked cells and reported obstacles (any-angle search over grid intersections, clearance = half the track + 3 cm) |
| `obstacle` | An obstacle in metres, from a sensor (camera, range) or a test. `action`: "add" (`x`, `y` centre, `w`, `h` size, default 0.2; `frame`: "robot" = x ahead / y left of the robot, else the map; `id` to update one; `source`; or `items`: [...]), "remove" (`id` \| `ids`), "clear" ([`source`]) → `obstacles`. Planned routes avoid them, and a path being driven re-routes |
| `odom` | `action`: "zero" (where the robot stands and faces becomes the map origin; refused while a mission runs) \| "trip_reset" \| "calibrate" (`commanded_m`, `measured_m`: after a test drive, scale = scale x measured / commanded) \| "scale" (`value`, 0.2 to 5; 1 = the wheel diameter alone). Saved per robot in `data/workspaces/<id>/odometry.json` |
| `pad_profile` | `action`: "save" (`robot`, `profile`) \| "get" (`robot`) → `pad_profile` |
| `place` | `action`: "add" \| "rename" \| "delete", `name`, … |
| `say` | `text` — phone speaks it |
| `firmware` | `action`: "build" \| "upload" \| "clean" \| "test" \| "cancel" \| "ports" \| "monitor" \| "send" \| "stop" \| "status", `env`?, `port`?, `baud`?, `line`?, `eol`? — see "Firmware" below |
| `connect` (USB) | `target`: "real", `addr`: "usb:/dev/ttyUSB0" \| "usb" (the first ESP32-looking port) — FWP1 over the USB cable (COBS, 115200). `link` then carries `via` ("usb" \| "wifi" \| "sim"), `error` (port / permission problems), `wifi` (the robot's last Wi-Fi status) and `saved` {last_addr, wifi_addr, wifi_ssid}. An upload borrows the port and the link reconnects after it; a successful upload connects over USB by itself |
| `pad_link` | `action`: "connect" (`transport`: "usb" \| "bluetooth", `mac`? = a paired controller, default the first) \| "disconnect" (Bluetooth: also disconnects it in BlueZ) \| "pair" (`mac`? ; scans 20 s for a controller in pairing mode, pairs, trusts, connects) \| "pair_cancel" \| "listen" (`on`: auto-connect controllers that appear) \| "refresh" \| "status" → `pad_link` (broadcast); failures set `error` |
| `motor_start` | `on`: true starts the motor start test, false stops it. DC robots, robot on the floor resting on its body: Studio enters the wheels test, gives one wheel at a time a small command and raises `deadband_dc` step by step until the gyro sees the robot move; that duty is the wheel's start duty. At the end `deadband_dc` is set to 0.93 x the lowest of the four (RAM; `param_save` keeps it), or put back if a wheel never moved |
| `usb_ports` | — → `usb_ports` {ports: [{port, chip, likely_esp32, …}]} (to the requester) |
| `wifi` | `action`: "set" (`ssid`, `password`) \| "forget" \| "status" \| "use" (`addr`?) → `wifi_result` {action, ok, text} to the requester. "set"/"forget" send WIFI_SET over the current link (the password is never stored by Studio); "use" checks the robot answers at its Wi-Fi address, then connects there (saved as the address for next time) |

## Firmware (the Firmware page, `perceptx_studio/firmware.py`)

Runs the active workspace's PlatformIO project (`robots/<id>/<workspace.firmware.project>`). **One job at a time per
Studio**; each runs in its own process group with the package's firmware dir as cwd. `build`, `upload`, `clean` and
`pio test` run under `flock /tmp/perceptx_pio.lock` (the lock other repo tools share): a job that has to wait reports
`waiting_lock: true` until pio prints its first line. pio = `$PERCEPTX_PIO`, else `~/.local/bin/pio`, else PATH.

UI → server, `{"type": "firmware", "action": …}`:

| action | fields | does |
|---|---|---|
| `build` | `env`? (default `default_env`) | `pio run -e ENV` |
| `upload` | `env`?, `port`? | `pio run -e ENV -t upload [--upload-port PORT]`. **Refused while the robot is armed** (same rule as switching). Closes the serial monitor first and reopens it when the upload ends |
| `clean` | `env`? | `pio run -e ENV -t clean` |
| `test` | — | `pio test -e native` (needs `[env:native]` + pio), else `test/native_run.sh` (env reported as "native") |
| `cancel` | — | SIGTERM then SIGKILL to the job's process group → `firmware_job` "cancelled" |
| `ports` | — | `pio device list --json-output` → `firmware_ports` (to the requester) |
| `monitor` | `port`, `baud`? (default `monitor_baud`) | opens the port raw 8N1 (termios, HUPCL off) → `firmware_monitor` |
| `send` | `line`, `eol`?: "lf" (default) \| "crlf" \| "cr" \| "none" | writes to the open monitor, echoed as `firmware_serial` dir "tx" |
| `stop` | — | closes the monitor |
| `status` | — | re-sends `firmware` + the current job and its log (to the requester) |

Server → UI:

| type | fields |
|---|---|
| `firmware_job` | `robot`, `job_id`, `action`, `env`, `port`, `status`: "running" \| "cancelling" \| "done" \| "failed" \| "cancelled" \| "refused" (requester only, with `reason`; job_id null), `started`, `finished` (iso), `duration_s`, `exit_code`, `command` (shown form), `waiting_lock`, `summary`: {`ram_pct`, `ram_bytes`, `ram_total`, `flash_pct`, `flash_bytes`, `flash_total`, `tests_passed`, `tests_failed`, `error` (first compiler / test failure line)} — values null when the output had none. A `test` job with failures is "failed" |
| `firmware_log` | `robot`, `job_id`, `line`, `stream`: "stdout" \| "stderr" \| "studio" (Studio's own notes: the command, lock wait, result). pio output keeps its ANSI colours (`PLATFORMIO_FORCE_ANSI`); `\r` progress keeps the last frame. On connect / `status`: one message with `replay: true` and `lines`: [{line, stream}] (last 1500) |
| `firmware_history` | `robot`, `history`: [job without the log] — newest first, last 20, stored in `data/workspaces/<id>/firmware/history.json` |
| `firmware_ports` | `robot`, `ports`: [{`port`, `description`, `hwid`, `vid`, `pid` (hex), `chip` ("CP210x" \| "CH340" \| "CH9102" \| "ESP32-S3 USB" \| "FTDI" \| null), `likely_esp32`, `usb`}] likely ESP32 first (VID:PID 10c4:ea60, 1a86:7523, 1a86:55d4, 303a:1001), `hidden` (built-in ttyS* without hardware), `error`, `t` |
| `firmware_monitor` | `robot`, `open`, `port`, `baud`, `error` (why it closed / failed to open, e.g. permission → dialout group) |
| `firmware_serial` | `robot`, `port`, `dir`: "rx" \| "tx", `lines`: [str] — rx batched every ~50 ms; a partial line shows after 250 ms of quiet |

A switch is refused while an upload runs; switching closes the monitor. Build / test jobs keep running across a
switch and stay tagged with their `robot`.

## Setup (the Setup page, `perceptx_studio/setup.py`)

**The Setup page is for physical hardware only.** Simulated runs of the same checks belong to Simulate & Train
(`context: "sim"` below) and never tick or evaluate Setup steps.

Steps come from the manifest `workspace.setup`: `{id, title, doc?, action?, check?}`. Robot setup
skills come from the manifest `skills:` (PROTOCOL.md "Setup skills", SKILL ids 64–127) and are listed in the
descriptor as `skills`: [{name, id, arg, title, description, needs, timeout_s, expect?, ranges?: {key: [min, max]}}].
A step whose action is `skill.<name>` also carries `skill`: {name, id, title, description, needs}.

**Actions** (`{type: "action", name, step?, confirm?, arg?, stop?, context?}`). `context`: `"setup"` (default, the
Setup page) needs a **real-robot link** for `mode.*` and `skill.*` (refused otherwise: "Setup is for the physical
robot…"); `"sim"` (Simulate & Train) runs the identical skill process against the **sim robot** (refused unless
the sim is linked), with `step` dropped. `firmware.*` runs in either. Every `setup_action` carries `context`.
- `mode.<idle|balance|wheels_test|calibrate_imu>` → MODE; `setup_action` "done" with the line `MODE <m> sent`.
- `firmware.<build|upload|clean|test>` → the Firmware tool job (progress as `firmware_job` / `firmware_log`).
- `skill.<name>` → checks the skill's `needs` first and answers `setup_action` "refused" (requester only) with
  `reason`, `needs`, `needs_confirm`:
  - `disarmed`: STATE is `idle` (not ESTOP — "arm and disarm once to clear it" — not CALIBRATING, not armed);
  - `armed`: balancing / active / armed_wait / …;
  - `lifted`: the operator confirms: refused with `needs_confirm: true` until resent with `confirm: true`;
  - no robot linked → refused. One setup skill at a time (refused while one runs).

  Then SKILL(id, 1, arg) goes to the robot (UDP, or via the phone as `skill` {skill: id}) and `setup_action`
  "running" is broadcast. Every robot LOG line while it runs is appended to `lines` and re-broadcast. It ends on
  the robot's finish line `skill <name> done PASS|FAIL <summary>` → "done" (PASS) / "failed" (FAIL); on a SKILL
  ACK ≠ 0 → "refused" 0.4 s later (with the robot's LOG reason as `result.summary`, e.g. the rover's manual
  suspension check); after `timeout_s` without a finish line → "failed" (+ SKILL stop); a workspace switch → "failed".
  `stop: true` sends SKILL stop (the robot then ends the run with FAIL "stopped").
- `result` while running: {total (= `expect`), passed, failed, items}; at the end: {pass, summary, items, passed,
  failed, total?, duration_s, link ("sim" \| "real"), t, t_unix, reason?}. `items` = the item lines parsed:
  `<label> key=value … ok|PASS|FAIL [- note]` → {label, kind, <key>: number|str, verdict, note?}.
- Finished runs (done / failed) are stored per robot in `setup.json` `skills.<name>` (last result).

**Checks.** `check:` is a small expression evaluated server-side (~1 Hz and after every skill run), parsed by hand
(no `eval`): literals (numbers, 'strings', true/false/none, [lists]), `and or not`, `== != < <= > >= in not in`,
`+ - * /`, parentheses, and whitelisted names only:
- STATE: `t_ms pitch_deg pitch_rate_dps yaw_rate_dps v_left v_right x_mm y_mm heading_deg vbat_mv owner cmd_v
  cmd_w loop_us rx_hz`, `state` (state name: 'boot', 'idle', 'active', …), `faults` (list: 'imu', 'low_batt', …);
- IMU: `roll accel_trust ax ay az gx gy gz`; link: `link` ('real' \| 'sim' \| 'none'), `connected`, `sim_running`;
- skill results: `<skill>.pass`, `<skill>.done`, `<skill>.age_s` (only results measured on the current link kind);
- params: `param.<name>`.
Calls, indexing, other attribute access and names starting with `_` are rejected. Checks are evaluated **only on a
real-robot link** (otherwise every step reports `check_status` "unknown", `check_error` "no hardware link"), and only
real-robot skill results count. Each step gets `check_status`: "pass" \| "fail" \| "unknown" (no telemetry yet / a bad
check, with `check_error`). A passing check marks the step done with `auto: true` (persisted). Done steps stay done.

## Tune (the Tune page, `perceptx_studio/tune.py`)

Snapshots are JSON files in `data/workspaces/<id>/params/`:
`{format: "perceptx-params", version: 1, robot, name, t, source: "save" | "param_save" | "import" | "training" |
"restore_backup", note?, params: {name: value}}` (`param_save` writes one automatically; older files without a name
read as source "param_save"). Param refs for diff / export: a snapshot id or name, `@robot` (live params from the
robot), `@saved` (the newest `param_save` snapshot), `@default` (manifest defaults); `live` / `defaults` are aliases.
Unknown param names are dropped (reported as `skipped`).

| action | fields | answer |
|---|---|---|
| `snapshots` | — | `tune_snapshots` |
| `save` | `name`, `params`? (default: live), `note`? | `tune_result` {snapshot} + `tune_snapshots` broadcast |
| `restore` | `id` or `name`, `save`?: bool | PARAM_SET of every param (+ PARAM_SAVE) → `tune_result` {id, name, applied, skipped, saved} |
| `delete` | `id` or `name` | `tune_result` {id, name} + `tune_snapshots` |
| `diff` | `a` / `name` / `id` (default `@robot`), `b` / `against` (default `@default`), `all`?: bool (also unchanged rows) | `tune_diff` |
| `export` | `id` / `name` (default `@robot`) | `tune_result` {data: the snapshot JSON, filename} (the browser saves it) |
| `import` | `data`: {name?, robot?, params} (or a JSON string / bare {name: value}), `name`?, `force`? (other robot) | `tune_result` {snapshot, skipped} + `tune_snapshots` |
| `apply_result` | `job_id` or `file` (in this workspace's train/), `save`?, `backup`? (default true), `snapshot`? (default true) | backs up live params as "before <job>", applies `result.params` → `tune_result` {job, applied, skipped, params, backup, snapshot, saved} |

Errors → `tune_result` {ok: false, error}. The descriptor's `training.history[]` entries carry `params` ({name: number}
from the job's `result.params`, or null) and `tune_charts`: [{title, unit, series: [STATE / IMU field names]}] from
the manifest `workspace.tune.charts`.

## Moves (expressive moves / emotes; robot.yaml `moves:`)

The WorkspaceDescriptor carries `moves: [{name, id, title, face, duration_s, description, arg?}]` (id order), and
`live.controls` contains `moves` for robots whose Live page shows the moves pad (the crab). An LLM brain uses the same
list as its tool catalogue: `name` to call, `description` to choose, `face` to pair with the phone face emote.

| direction | message | fields |
|---|---|---|
| UI → server | `move` | `{name, action?: "start" (default) \| "stop", arg?}`: `name` = a `moves:` name (or its id). The server sends FWP1 `SKILL(id, 1\|0, arg)` over the robot link, the same link and owner rules as `drive` (via the phone: `{type: "move", name, id, action, arg?}`). Unknown name → a warn `log`. |
| server → UI | `move` | `{robot, name, status: "running" \| "done" \| "stopped" \| "refused", reason?}` from the robot's LOG lines (PROTOCOL.md "Crab moves"); `reason` e.g. `drive command`, `next move`, `stand up first`. |

## Phone ⇄ Server (`/phone`)

Phone → server: `hello` {name, model, app_version}, `state` (relayed robot STATE dict, the phone is
the robot owner), `phone_frame`, `phone_pose`, `speech`, `emote`, `mission`, `places`, `log`, `phone` (status).
Server → phone: `drive` ({v, w[, vy]}: `vy` present when the command is holonomic), `estop`, `arm`, `mode`, `param_set`, `param_save`, `mission`, `say`, `place`.
Phone relays (when it owns the robot) also accept `stand` and `skill` with the UI fields above, and the phone may send
`imu` / `actuators` dicts (same fields) which Studio relays like `state`.
The recorder writes `imu` / `actuators` lines (`kind`: "imu" | "actuators", same fields, ≤ 30 Hz) next to `state`.

When the phone is connected and owns the robot, Studio drives **through** the phone (`transport: via_phone`)
unless the user explicitly connects UDP direct; ESTOP is always sent on both paths.

## Face (the shared face; the phone as a face display)

Studio holds one face: `{expr, theme}` (ids of `studio/web/js/face/face_model.js`), saved in `data/shared/face.json`.

- UI → Studio: `face {expr?, theme?}` (the Live page's Face tab). Studio → every UI and every face display:
  `face {expr, theme, from, robot, robot_name, orientation}`; `from` is `studio`, `phone screen`, `phone` (the
  iOS app's `emote`) or `move <name>` (a running move wears its `face`, then the face from before comes back).
- `ws://HOST:WSPORT/face` is a face display: the phone showing the face full screen (`studio/web/face.html`,
  installable from Safari with Add to Home Screen; `face.webmanifest`). It receives `face` messages only (no
  telemetry) and may send `hello {name, standalone, w, h}`, `face {expr?, theme?}` and `ping` (→ `pong`).
- Studio → UI: `face_displays {displays: [{name, addr, standalone, w, h}], urls}`; `urls` are the addresses to open
  on the phone (`http://<this PC on the LAN>:<http port>/face.html`).

## Phone app (the phone web app on `/ui`; `studio/web/phone.html`)

The phone app uses the same `/ui` socket as the desktop (over `wss` on the secure address) and says what it is.
A connection that never sends `client` is a desktop window and gets everything, as before.

- Phone → Studio, first message and again whenever something changes (only the fields sent are updated):
  `client {role: "phone", name, standalone, secure, w, h, showing, want: [types]}`.
  `showing` is what the app has on screen ("control" | "face" | "autopilot" | ...). From then on Studio sends
  this connection only the message types listed in `want` (`hello` always passes), and `state` at 10 Hz.
  Direct replies to its own requests (`discovered`, firmware and tune replies) are not filtered. The welcome burst
  is sent before `client` arrives and is complete. `client` with any other `role` makes it a desktop window again.
- Studio → UI: `phone.web` lists these connections (`role: "phone"`) and the `/face` displays (`role: "face"`,
  `showing: "face"`). `phone.connected` still means the native app; missions and `via_phone` routing depend on
  that only. A phone app connection with `showing: "face"` is also listed in `face_displays.displays`
  (with `role: "phone"`), and its `face` / `face_react` messages count as coming from the "phone screen".
- Phone → Studio, besides the normal UI commands:
  - `sensors {status, motion, att, mic, geo, ...}`: same handling as on `/face`, relayed as `phone_sensors`.
  - `frame {jpeg_b64, w, h, camera, detections}`: relayed as `phone_frame`. `detections` is
    `[{label, conf, box: [x, y, w, h]}]`, box normalized 0..1 from the top left; malformed entries are dropped,
    `label` is cut to 24 characters, `conf` clamped to 0..1, at most 20 are kept.
  - `nav {mode, status, reason, free: [l, c, r], blocked, target, v, w}`: the autopilot's status. Studio relays
    it to the other connections as `phone_nav {name, t, mode, status, reason, free, blocked, target, v, w}`
    (`free`: three numbers 0..100 or null; `target`: null, a short string or a small flat object; `reason` cut
    to 80 characters). The last one is kept and put in the welcome while it is under 3 s old.
  - `say` reaches a phone app connection when `"say"` is in its `want` (and no native app is connected).
- Safety: when a phone app connection closes within 1 s of a non-zero `drive`, or stays connected but sends no
  `drive` for 0.6 s after a non-zero one, Studio sends a zero drive setpoint on the active transport and logs
  `drive stopped: ...`. Nothing is done when a newer `drive` came from another connection. (For every client
  the link already stops re-sending DRIVE after 300 ms of silence and the robot's DRIVE ttl is 300 ms.)
- `discover` (any `/ui` connection): Studio broadcasts HELLO on the robot port for 1.5 s from a socket of its
  own (the current link is not touched) and replies to the asker with
  `discovered {robots: [{addr: "ip:port", name, board, fw, robot}]}`; `robot` is the workspace id the name
  belongs to ("Flamy-A1B2" → "flamy") or null. Pick one with `connect {target: "real", addr}`;
  `connect {target: "real"}` without `addr` takes the first robot that answers.

## Sessions (who is connected, and who is the brain)

Studio keeps one session per WebSocket connection on `/ui`, `/face` and `/phone` and sends
`sessions {sessions: [Session], brain}` in the welcome, on every connect and disconnect, and when a role
changes (at most once a second). `hello.session` tells a `/ui` connection its own id.

Session: `{id, kind, name, device, browser, addr, network, secure, since, last_activity, role, computing}`

- `kind`: "studio" (a desktop window) | "phone" (the phone web app) | "face" (a face display) | "app" (the native
  iOS app) | "host" (the first entry: this Studio process, `id: "studio"`, `name: "Studio on <hostname>"`).
- `device`, `browser`: parsed from the handshake User-Agent ("iPhone", "Windows PC", "Linux PC", "Mac", "iPad",
  "Android phone"; "Safari 17", "Chrome 141", "Edge 141", "Firefox 131", "Home Screen app (iOS 17)" for an
  installed web app, "Script" for a non-browser client). `name` is what the client reported (`client.name`,
  `hello.name`) or null.
- `network`: "this PC" (loopback, or the address the client reached Studio on), "tailnet" (100.64.0.0/10,
  fd7a:115c:a1e0::/48), otherwise "wifi". `secure`: the connection is `wss`.
- `since`, `last_activity`: unix seconds. `last_activity` is as of when the message was built; it does not
  cause a new `sessions` message by itself.
- `role` is derived by Studio, not declared: "brain" (it sent `nav` with an active mode in the last 2 s, or it is
  the native app owning the robot; `computing: ["perception", "navigation"]`), "controller" (a non-zero `drive`
  in the last 2 s), "face" (a face display, or the phone app showing the face), otherwise "viewer". `nav` modes
  "off", "stop", "idle", "manual" and "" are not active. The host has `role: "host"` and
  `computing: ["virtual robot"]` while the simulation runs (the simulated robot, its balance controller
  included, runs in this process), plus `"missions"` while a Studio-side mission runs.
- `brain`: the id of the session with role "brain", or null.
