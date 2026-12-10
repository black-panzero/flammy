# Perceptx Studio

The laptop half of Perceptx: one **workspace** per robot (Flamy, Rover, Crab, or any `robots/<id>/` package):
live view, setup, firmware, tuning, simulation, training, missions and logs. See [docs/WORKSPACES.md](../docs/WORKSPACES.md).
Python 3.10 stdlib + `websockets` 16, `numpy`, `pyyaml`, `mujoco` 3.17. No build step.

```bash
cd studio
python3 -m perceptx_studio --sim          # MuJoCo sim of the last workspace, open http://localhost:8080
python3 -m perceptx_studio --sim --robot crab   # open the Crab workspace (overrides the last session)
python3 -m perceptx_studio                # real robot, broadcast discovery on UDP 4210
python3 -m perceptx_studio --robot-addr 192.168.4.1
```

Options: `--http-port 8080 --ws-port 8765 --robot-addr <ip[:port]|auto|none> --sim --web-dir web
--robot <id> --data-dir data --sim-port 4211 --robot-port 4210 --host 0.0.0.0 -v`. Ctrl-C shuts down cleanly.

## Modules (`perceptx_studio/`)

| module | role |
|---|---|
| `__main__.py` | CLI, logging, signal handling |
| `server.py` | `Studio` hub: WebSocket `/ui` + `/phone` ([STUDIO_API.md](../protocol/STUDIO_API.md)), command routing (UDP direct or `via_phone`), STATE throttling to 30 Hz |
| `http_static.py` | static web UI server (no-cache, ES-module MIME types, placeholder page, `/api/config`) |
| `link.py` | `RobotLink`: FWP1 over UDP, discovery, 5 Hz heartbeat, DRIVE re-send with 300 ms TTL while the UI holds, RTT, param cache, ESTOP ×3 |
| `workspace.py` | `Workspace`: one per robot package; WorkspaceCard / WorkspaceDescriptor, setup progress, firmware info, JOBS listing, per-robot data dir (`data/workspaces/<id>/`), legacy data migration |
| `sims/__init__.py` | loads a robot's sim by file path from its manifest `sim: {file, class, mjcf}` (`sim_core.py`, `sims/rover.py`, `sims/crab.py` are deprecated re-export shims) |
| `sim_robot.py` | `SimRobot`: runs the active robot's sim in real time in a thread, served as an FWP1 endpoint on `127.0.0.1:4211` (src 4) |
| `phone.py` | `PhoneLink`: the connected iPhone app |
| `sessions.py` | one record per connection: device and browser (User-Agent), network, derived role (STUDIO_API.md "Sessions") |
| `recorder.py` | STATE + commands → `data/workspaces/<id>/recordings/<timestamp>.jsonl` |
| `trainer.py`, `train_worker.py` | the active workspace's `robots/<id>/training/jobs.py` JOBS in a subprocess, progress streamed, results in `data/workspaces/<id>/train/` |
| `missions.py` | places (`data/shared/places.json`, shared by all robots) + a small Studio-side planner used when no phone is connected |
| `pathplan.py` | Missions map: grid route (the shortest way round blocked cells and reported obstacles; the path as drawn vs. diversions, with the points where they part and meet; re-planning part-way), legs with wheel revolutions (distance / (π × wheel diameter)), `Odometer` (calibrated pose, trip, revolutions; per-robot tape-measure scale), saved paths (`data/workspaces/<id>/paths.json`) |
| `registry.py` | `robots/*/robot.yaml` manifests + FWP1 params schema |
| `logs.py` | ring buffer of the last 2000 log lines (sent to every new UI client) |
| `protocol.py` | FWP1 reference implementation (source of truth) |

The Studio planner understands "drive forward 1 m", "back 50 cm", "turn left 45 deg", "turn around",
"spin", "go to <place>", "check <place>", "stop", chained with "then" / "and" / ",".

## The phone as the robot's face

Open `http://<this PC on the Wi-Fi>:8080/face.html` in Safari on the phone (the Live page's Face tab shows the
address), then Share, Add to Home Screen. The installed "Flamy" app shows the face full screen and follows the Face tab:
a face or style picked in Studio shows on the phone, and one picked on the phone (tap the face) shows in Studio.
It talks to `ws://…/face` ([STUDIO_API.md](../protocol/STUDIO_API.md) "Face"). The page is plain HTTP, so iOS will
not hold the screen awake for it: set Auto-Lock to Never while testing.

## Tests

```bash
cd studio && python3 -m unittest discover -s tests -t . -v
```

`test_protocol` (vectors), `test_link` (fake UDP robot: TTL, ESTOP ×3, discovery, RTT), `test_server`
(WS API against an in-process server with a kinematic fake sim), `test_multi_robot`, `test_workspaces`
(descriptors, switch flow, setup, data layout + migration, HTTP whitelist, session restore, a fake 4th robot),
`test_e2e_sim` / `test_e2e_multi` (real MuJoCo sims via `--sim`).
