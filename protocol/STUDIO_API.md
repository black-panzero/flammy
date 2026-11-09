# Perceptx Studio API (laptop) — JSON over WebSocket

Studio = `python3 -m perceptx_studio [--sim] [--robot flamy|rover|crab]` (stdlib + `websockets` + `numpy` + `pyyaml` + `mujoco`, nothing else).
- HTTP static UI: `http://<laptop>:8080/` (serves `studio/web/`)
- WebSocket: `ws://<laptop>:8765/ui` (Mission Control browser) and `ws://<laptop>:8765/phone` (iPhone app, optional)
- `GET /api/config` → `{ws_port, ws_ui, ws_phone}` (the web UI uses it to find the WebSocket port)
- `GET /assets/robots/<id>/cad/renders/<file>` → CAD renders (`.png/.jpg/.webp/.svg` only; nothing else under `robots/` is served)

**Active robot.** Studio works with one robot at a time (`--robot`, default `flamy`; switch with the `robot`
message). Its manifest (`robots/<id>/robot.yaml`) supplies the param schema (Flamy: FWP1 ids 1–25; others:
manifest `params:`, ids 32+), the joint names, the drive interface, and the sim (`sim:` block →
`perceptx_studio.sims.load_sim`). A robot whose sim is not ready can still be selected: the sim stays
stopped, `sim.error` says why, and a `log` reports "<Name> sim unavailable: …".

Every message is one JSON object with a `"type"` string. Units in JSON are SI unless named otherwise
(robot-level FWP1 messages are passed through with the field names of `protocol.to_dict`).

## Server → UI

| type | fields |
|---|---|
| `hello` | `studio_version`, `robots`: [manifest summary from robots/*/robot.yaml, ordered flamy, rover, crab, …; each adds `path`, `assets`, `renders`: [URL], `sim_available`: bool, `sim_error`], `active_robot`: id, `params_schema`: [{id,name,default,min,max[,unit,note]}] of the active robot |
| `robot` | `active`: id, `name`, `drive`: manifest drive block, `holonomic`: bool, `joints`: [names, JOINTS order], `params_schema`, `sim_available`, `sim_error`. Sent on connect and after every switch |
| `link` | `target`: "real" \| "sim" \| "none", `transport`: "udp" \| "via_phone" \| "none", `addr`, `rtt_ms`, `connected`: bool, `robot`: active id |
| `state` | FWP1 STATE fields as in `protocol.to_dict` (+ `rx_hz`) — throttled to 30 Hz for UI |
| `info` | FWP1 INFO fields |
| `param` | `id`, `name` (from the active robot's schema), `value` |
| `joints` | `robot`, `names`: [manifest joint names], `angles_rad`: [float] — relayed FWP1 JOINTS, ≤ 20 Hz (rover bogies/pairs: + = nose up; crab: coxa + CCW from above, femur + lifts, tibia + folds down) |
| `log` | `level`, `text`, `source` ("robot" \| "studio" \| "phone") , `t` (unix s) |
| `phone` | `connected`, `name`, `battery`, `thermal`, `brain_state` ("idle" \| "listening" \| "thinking" \| "acting") |
| `phone_frame` | `jpeg_b64`, `w`, `h`, `t`, `detections`: [{label, conf, box:[x,y,w,h] normalized}] |
| `phone_pose` | `x`,`y`,`z` (m, ARKit world), `yaw` (rad), `tracking`: "normal" \| "limited" \| "none" |
| `speech` | `role`: "user" \| "flamy", `text`, `final`: bool |
| `emote` | `name` |
| `mission` | `id`, `title`, `status` ("queued"\|"running"\|"done"\|"failed"\|"aborted"), `steps`: [{label,status}], `report`: {text, verdict, confidence, image_b64?} |
| `places` | `places`: [{id, name, x, y, yaw}] |
| `recording` | `active`, `file`, `duration_s` |
| `train` | `job_id`, `kind` ("lqr" \| "cem_gains" \| "eval"), `status`, `progress` 0..1, `metrics`: {...}, `result`: {...} |
| `sim` | `running`, `realtime_factor`, `scenario`, `phone_mass_g`, `robot`: active id, `terrain`: "flat" \| "rough" \| "rocks" \| "ramp", `error`: why the sim isn't running (or null) |

## UI → Server

| type | fields |
|---|---|
| `connect` | `target`: "real" \| "sim", `addr`? (ip, default broadcast discovery) |
| `drive` | `v` (m/s), `w` (rad/s), optional `vy` (m/s, + = left) — UI sends at 20 Hz while held; server forwards with ttl 300 ms as DRIVE, or as DRIVE3 (vx = v) when `vy` ≠ 0 or the active robot is holonomic (crab) |
| `robot` | `action`: "select", `id` — make another robot active: stop the sim → new factory → start it again (if the sim was in use) → reconnect. Answered with `robot`, `link`, `sim` (all carrying the new id); unknown ids are a logged error |
| `estop` | — |
| `arm` | `on`: bool |
| `mode` | `mode`: "idle" \| "balance" \| "wheels_test" \| "calibrate_imu" |
| `claim` | `force`: bool |
| `param_set` | `id` or `name` (resolved against the active robot's schema; unknown → logged error), `value` |
| `param_save` | — |
| `record` | `on`: bool |
| `sim` | `action`: "start" \| "stop" \| "reset" \| "push" \| "terrain", `scenario`?, `force_n`?, `name` (terrain: "flat" \| "rough" \| "rocks" \| "ramp"; no-op for sims without terrains) |
| `train` | `kind`, `config`: {} |
| `mission` | `action`: "start" \| "abort", `text` (natural language) — forwarded to phone brain if connected, else Studio planner |
| `place` | `action`: "add" \| "rename" \| "delete", `name`, … |
| `say` | `text` — phone speaks it |

## Phone ⇄ Server (`/phone`)

Phone → server: `hello` {name, model, app_version}, `state` (relayed robot STATE dict, the phone is
the robot owner), `phone_frame`, `phone_pose`, `speech`, `emote`, `mission`, `places`, `log`, `phone` (status).
Server → phone: `drive` ({v, w[, vy]}: `vy` present when the command is holonomic), `estop`, `arm`, `mode`, `param_set`, `param_save`, `mission`, `say`, `place`.
When the phone is connected and owns the robot, Studio drives **through** the phone (`transport: via_phone`)
unless the user explicitly connects UDP direct; ESTOP is always sent on both paths.
