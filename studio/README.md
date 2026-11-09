# Perceptx Studio

The laptop half of Perceptx: mission control, builder, simulation, training and logs for Flamy.
Python 3.10 stdlib + `websockets` 16, `numpy`, `pyyaml`, `mujoco` 3.17. No build step.

```bash
cd studio
python3 -m perceptx_studio --sim          # MuJoCo sim robot, open http://localhost:8080
python3 -m perceptx_studio                # real robot, broadcast discovery on UDP 4210
python3 -m perceptx_studio --robot-addr 192.168.4.1
```

Options: `--http-port 8080 --ws-port 8765 --robot-addr <ip[:port]|auto|none> --sim --web-dir web
--data-dir data --sim-port 4211 --robot-port 4210 --host 0.0.0.0 -v`. Ctrl-C shuts down cleanly.

## Modules (`perceptx_studio/`)

| module | role |
|---|---|
| `__main__.py` | CLI, logging, signal handling |
| `server.py` | `Studio` hub: WebSocket `/ui` + `/phone` ([STUDIO_API.md](../protocol/STUDIO_API.md)), command routing (UDP direct or `via_phone`), STATE throttling to 30 Hz |
| `http_static.py` | static web UI server (no-cache, ES-module MIME types, placeholder page, `/api/config`) |
| `link.py` | `RobotLink`: FWP1 over UDP, discovery, 5 Hz heartbeat, DRIVE re-send with 300 ms TTL while the UI holds, RTT, param cache, ESTOP ×3 |
| `sim_robot.py` | `SimRobot`: runs `sim_core.FlamySim` in real time in a thread, served as an FWP1 endpoint on `127.0.0.1:4211` (src 4) |
| `phone.py` | `PhoneLink`: the connected iPhone app |
| `recorder.py` | STATE + commands → `data/recordings/<timestamp>.jsonl` |
| `trainer.py`, `train_worker.py` | `training/api.py:run_job` in a subprocess, progress streamed, results in `data/train/` |
| `missions.py` | places (`data/places.json`) + a small Studio-side planner used when no phone is connected |
| `registry.py` | `robots/*/robot.yaml` manifests + FWP1 params schema |
| `logs.py` | ring buffer of the last 2000 log lines (sent to every new UI client) |
| `protocol.py` | FWP1 reference implementation (source of truth) |

The Studio planner understands "drive forward 1 m", "back 50 cm", "turn left 45 deg", "turn around",
"spin", "go to <place>", "check <place>", "stop", chained with "then" / "and" / ",".

## Tests

```bash
cd studio && python3 -m unittest discover -s tests -t . -v
```

`test_protocol` (vectors), `test_link` (fake UDP robot: TTL, ESTOP ×3, discovery, RTT), `test_server`
(WS API against an in-process server with a kinematic fake sim), `test_e2e_sim` (real MuJoCo sim via
`--sim`; skipped when `sim_core.py` is absent).
