# Perceptx Studio API (laptop) — JSON over WebSocket

Studio = `python3 -m perceptx_studio [--sim] [--robot <id>]` (`--robot` overrides the last session) (stdlib + `websockets` + `numpy` + `pyyaml` + `mujoco`, nothing else).
- HTTP static UI: `http://<laptop>:8080/` (serves `studio/web/`)
- WebSocket: `ws://<laptop>:8765/ui` (Mission Control browser) and `ws://<laptop>:8765/phone` (iPhone app, optional)
- `GET /api/config` → `{ws_port, ws_ui, ws_phone}` (the web UI uses it to find the WebSocket port)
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
`data/shared/{places.json, datasets/, phone/}`. Recorder, trainer, missions and param snapshots (`param_save`) write
into the active workspace; places are shared. An old `data/{recordings,train}` moves to `workspaces/flamy/`, and
`data/places.json` to `shared/`, on first start. A robot whose sim is not ready can still be selected: the sim stays
stopped, `sim.error` says why, and a `log` reports "<Name> sim unavailable: …".

Every message is one JSON object with a `"type"` string. Units in JSON are SI unless named otherwise
(robot-level FWP1 messages are passed through with the field names of `protocol.to_dict`).

## Server → UI

| type | fields |
|---|---|
| `hello` | `workspaces`: [WorkspaceCard], `active_workspace`: id, `studio_version`, `robots`: [manifest summary from robots/*/robot.yaml, ordered flamy, rover, crab, …; each adds `path`, `assets`, `renders`: [URL], `sim_available`: bool, `sim_error`], `active_robot`: id, `params_schema`: [{id,name,default,min,max[,unit,note]}] of the active robot |
| `workspace` | the active **WorkspaceDescriptor** (WORKSPACE_CONTRACT.md), sent on connect and after every switch. Extras: `hardware.urdf_url` (flat URDF for the Overview CAD view, or null), `training.error` (jobs.py failed to import), `training.jobs[].options` (enum choices per config key, when jobs.py gives them), `training.history[]` = {job_id, kind, status, finished_at, metrics, summary, file}, `hardware.docs[]` also has `file` |
| `workspace_switch` | `status`: "ok" \| "refused" \| "confirm", `from`, `to`, `reason`. "ok" is broadcast; "refused" / "confirm" go to the requesting client only |
| `setup` | `robot`, `steps`: [{id, title, doc_url, action, done, done_at}], `progress` 0..1 |
| `firmware` | `robot`, `project_exists`, `envs` (from platformio.ini `[env:*]`, else the manifest), `default_env`, `pio_available`, `status` ("ready" \| "planned"), `monitor_baud` |
| `robot` | `active`: id, `name`, `drive`: manifest drive block, `holonomic`: bool, `joints`: [names, JOINTS order], `params_schema`, `sim_available`, `sim_error`. Sent on connect and after every switch |
| `link` | `target`: "real" \| "sim" \| "none", `transport`: "udp" \| "via_phone" \| "none", `addr`, `rtt_ms`, `connected`: bool, `robot`: active id |
| `state` | FWP1 STATE fields as in `protocol.to_dict` (+ `rx_hz`) — throttled to 30 Hz for UI |
| `info` | FWP1 INFO fields |
| `param` | `id`, `name` (from the active robot's schema), `value` |
| `joints` | `robot`, `names`: [manifest joint names], `angles_rad`: [float] — relayed FWP1 JOINTS, ≤ 20 Hz (rover bogies: + = nose up; rover `*_pair` dual-wheel carriers roll: + = left tyre up; crab: coxa + CCW from above, femur + lifts, tibia + folds down) |
| `log` | `level`, `text`, `source` ("robot" \| "studio" \| "phone") , `t` (unix s) |
| `phone` | `connected`, `name`, `battery`, `thermal`, `brain_state` ("idle" \| "listening" \| "thinking" \| "acting") |
| `phone_frame` | `jpeg_b64`, `w`, `h`, `t`, `detections`: [{label, conf, box:[x,y,w,h] normalized}] |
| `phone_pose` | `x`,`y`,`z` (m, ARKit world), `yaw` (rad), `tracking`: "normal" \| "limited" \| "none" |
| `speech` | `role`: "user" \| "flamy", `text`, `final`: bool |
| `emote` | `name` |
| `mission` | `id`, `title`, `status` ("queued"\|"running"\|"done"\|"failed"\|"aborted"), `steps`: [{label,status}], `report`: {text, verdict, confidence, image_b64?} |
| `places` | `places`: [{id, name, x, y, yaw}] |
| `recording` | `active`, `file`, `duration_s` |
| `train` | `job_id`, `kind` (a key of the active robot's JOBS), `robot`, `status` ("queued" \| "running" \| "done" \| "failed" \| "aborted" \| "unavailable"), `progress` 0..1, `metrics`: {...}, `result`: {...} (+ `file`: stored JSON). Welcome replays only the active robot's jobs |
| `sim` | `running`, `realtime_factor`, `scenario`, `phone_mass_g`, `robot`: active id, `terrain`: "flat" \| "rough" \| "rocks" \| "ramp", `error`: why the sim isn't running (or null) |

## UI → Server

| type | fields |
|---|---|
| `connect` | `target`: "real" \| "sim", `addr`? (ip, default broadcast discovery) |
| `drive` | `v` (m/s), `w` (rad/s), optional `vy` (m/s, + = left) — UI sends at 20 Hz while held; server forwards with ttl 300 ms as DRIVE, or as DRIVE3 (vx = v) when `vy` ≠ 0 or the active robot is holonomic (crab) |
| `workspace` | `action`: "select", `id`, `confirm`?: bool — switch flow: refused while armed (BALANCING/ACTIVE/ARMED_WAIT) or for an unknown id; "confirm" while a training job runs unless `confirm` is true; else stop drive → stop recorder → stop job → stop sim → close link → activate → restore link (sim if the previous robot was on sim, else this robot's `link.json` last_addr) → `workspace`, `robot`, `link`, `sim`, `setup`, `firmware` (params arrive from the robot) → `workspace_switch` ok. Phone link and places persist |
| `robot` | `action`: "select", `id` — alias of `workspace` select (same rules, also answered with `workspace_switch`); unknown ids are a logged error |
| `setup` | `action`: "set", `step`, `done`: bool → persisted to setup.json, broadcast as `setup`; unknown step → logged error |
| `estop` | — |
| `arm` | `on`: bool |
| `mode` | `mode`: "idle" \| "balance" \| "wheels_test" \| "calibrate_imu" |
| `claim` | `force`: bool |
| `param_set` | `id` or `name` (resolved against the active robot's schema; unknown → logged error), `value` |
| `param_save` | — |
| `record` | `on`: bool |
| `sim` | `action`: "start" \| "stop" \| "reset" \| "push" \| "terrain", `scenario`?, `force_n`?, `name` (terrain: "flat" \| "rough" \| "rocks" \| "ramp"; no-op for sims without terrains) |
| `train` | `kind`, `config`: {} — resolved against the active workspace's `training/jobs.py` JOBS; `config` is merged over the job's defaults; runs in a subprocess with the package as cwd |
| `mission` | `action`: "start" \| "abort", `text` (natural language) — forwarded to phone brain if connected, else Studio planner |
| `place` | `action`: "add" \| "rename" \| "delete", `name`, … |
| `say` | `text` — phone speaks it |

## Phone ⇄ Server (`/phone`)

Phone → server: `hello` {name, model, app_version}, `state` (relayed robot STATE dict, the phone is
the robot owner), `phone_frame`, `phone_pose`, `speech`, `emote`, `mission`, `places`, `log`, `phone` (status).
Server → phone: `drive` ({v, w[, vy]}: `vy` present when the command is holonomic), `estop`, `arm`, `mode`, `param_set`, `param_save`, `mission`, `say`, `place`.
When the phone is connected and owns the robot, Studio drives **through** the phone (`transport: via_phone`)
unless the user explicitly connects UDP direct; ESTOP is always sent on both paths.
