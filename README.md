# Perceptx

Perceptx is the software platform for our home robots. The first robot is **Flamy**, a two-wheeled
self-balancer (ESP32 + MPU-6050 + two NEMA17 steppers) with an iPhone 13 mounted on top as its face
and brain. A 16-wheel rover and a six-legged crab run on the same contracts (in simulation today).

It has two platforms:

| | **Flamy app (iPhone)**: the brain | **Perceptx Studio (laptop)**: the workshop |
|---|---|---|
| Role | perception, speech, face, decisions, control; the robot runs with only the phone | mission control/admin, builder, simulation, training, logs |
| Talks to the robot | BLE (FWP1) | Wi-Fi UDP (FWP1) directly, or through the phone |

Everything speaks one binary protocol, **FWP1** ([protocol/PROTOCOL.md](protocol/PROTOCOL.md)).
Studio's web UI and the phone talk to the Studio server over JSON WebSocket
([protocol/STUDIO_API.md](protocol/STUDIO_API.md)).

## Quickstart (simulated Flamy)

```bash
cd studio && python3 -m perceptx_studio --sim
# open http://localhost:8080
```

Needs Python 3.10 with `websockets`, `numpy`, `pyyaml` and `mujoco`. For a real robot, leave out
`--sim` (broadcast discovery) or pass `--robot-addr <ip>`. More in [studio/README.md](studio/README.md).

## Multi-robot quickstart (Flamy, Rover, Crab)

Every robot is a manifest (`robots/<id>/robot.yaml`) with a `sim:` block; Studio loads its simulator,
param table (ids 32+ for new robots) and joint list from there.

```bash
cd studio
python3 -m perceptx_studio --sim --robot rover   # 16-wheel double-bogie rover, skid steer
python3 -m perceptx_studio --sim --robot crab    # radial hexapod, walks sideways
# open http://localhost:8080, Arm in the top bar, drive with W A S D (crab: A/D strafe, Q/E turn)
```

- Switch robots live from the top bar (Flamy / Rover / Crab): Studio stops the sim, loads the other
  robot and reconnects. A robot whose sim isn't written yet shows "sim unavailable" instead of failing.
- Live adapts: Flamy's pitch instrument, the rover's articulated bogie schematic with a terrain
  selector, the crab's top-down leg diagram with a gait selector. Tune lists the active robot's params.
- No server? Open `studio/web/index.html` through any static server with `?demo=1&robot=crab`
  (or `rover`, plus `&terrain=rocks`): in-browser toy models drive every screen.
- Tests: `cd studio && python3 -m unittest discover -s tests -t .` (the rover/crab end-to-end tests
  skip themselves until those sims exist).

## Repo map

```
PLAN.md                  build plan and milestones
protocol/                FWP1 spec + test vectors, Studio WebSocket API
robots/flamy/            robot.yaml manifest, CAD (FreeCAD), meshes, URDF/MJCF/Gazebo, ESP32 firmware
robots/rover, crab/      manifests, CAD, MJCF (firmware planned)
studio/perceptx_studio/  Studio server: UDP robot link, sim robot, phone link, recorder, trainer, missions
                         sims/ loads each robot's simulator from its manifest
studio/web/              Mission Control web UI (vanilla ES modules)
studio/tests/            unittest suite for the Studio server
training/                LQR synthesis, gain search, evaluation (MuJoCo)
mobile/ios/Flamy/        the iPhone app (SwiftUI)
ros2/                    ROS 2 Humble description, bridge, Gazebo
docs/                    design language, wiring, assembly, bring-up
```

Some of these folders are still being filled in; [PLAN.md](PLAN.md) shows what is done.
