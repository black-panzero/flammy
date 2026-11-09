# Perceptx Studio API (laptop) — JSON over WebSocket

Studio = `python3 -m perceptx_studio` (stdlib + `websockets` + `numpy` + `mujoco`, nothing else).
- HTTP static UI: `http://<laptop>:8080/` (serves `studio/web/`)
- WebSocket: `ws://<laptop>:8765/ui` (Mission Control browser) and `ws://<laptop>:8765/phone` (iPhone app, optional)

Every message is one JSON object with a `"type"` string. Units in JSON are SI unless named otherwise
(robot-level FWP1 messages are passed through with the field names of `protocol.to_dict`).

## Server → UI

| type | fields |
|---|---|
| `hello` | `studio_version`, `robots`: [manifest summary from robots/*/robot.yaml], `params_schema`: [{id,name,default,min,max}] |
| `link` | `target`: "real" \| "sim" \| "none", `transport`: "udp" \| "via_phone" \| "none", `addr`, `rtt_ms`, `connected`: bool |
| `state` | FWP1 STATE fields as in `protocol.to_dict` (+ `rx_hz`) — throttled to 30 Hz for UI |
| `info` | FWP1 INFO fields |
| `param` | `id`, `name`, `value` |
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
| `sim` | `running`, `realtime_factor`, `scenario` |

## UI → Server

| type | fields |
|---|---|
| `connect` | `target`: "real" \| "sim", `addr`? (ip, default broadcast discovery) |
| `drive` | `v` (m/s), `w` (rad/s) — UI sends at 20 Hz while held; server forwards with ttl 300 ms |
| `estop` | — |
| `arm` | `on`: bool |
| `mode` | `mode`: "idle" \| "balance" \| "wheels_test" \| "calibrate_imu" |
| `claim` | `force`: bool |
| `param_set` | `id` or `name`, `value` |
| `param_save` | — |
| `record` | `on`: bool |
| `sim` | `action`: "start" \| "stop" \| "reset" \| "push", `scenario`?, `force_n`? |
| `train` | `kind`, `config`: {} |
| `mission` | `action`: "start" \| "abort", `text` (natural language) — forwarded to phone brain if connected, else Studio planner |
| `place` | `action`: "add" \| "rename" \| "delete", `name`, … |
| `say` | `text` — phone speaks it |

## Phone ⇄ Server (`/phone`)

Phone → server: `hello` {name, model, app_version}, `state` (relayed robot STATE dict, the phone is
the robot owner), `phone_frame`, `phone_pose`, `speech`, `emote`, `mission`, `places`, `log`, `phone` (status).
Server → phone: `drive`, `estop`, `arm`, `mode`, `param_set`, `param_save`, `mission`, `say`, `place`.
When the phone is connected and owns the robot, Studio drives **through** the phone (`transport: via_phone`)
unless the user explicitly connects UDP direct; ESTOP is always sent on both paths.
