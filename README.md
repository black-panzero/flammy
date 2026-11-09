# Perceptx

Perceptx is the software platform for our home robots. The first robot is **Flamy**, a two-wheeled
self-balancer (ESP32 + MPU-6050 + two NEMA17 steppers) with an iPhone 13 mounted on top as its face
and brain. A rover and a crab come later on the same contracts.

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

## Repo map

```
PLAN.md                  build plan and milestones
protocol/                FWP1 spec + test vectors, Studio WebSocket API
robots/flamy/            robot.yaml manifest, CAD (FreeCAD), meshes, URDF/MJCF/Gazebo, ESP32 firmware
studio/perceptx_studio/  Studio server: UDP robot link, sim robot, phone link, recorder, trainer, missions
studio/web/              Mission Control web UI (vanilla ES modules)
studio/tests/            unittest suite for the Studio server
training/                LQR synthesis, gain search, evaluation (MuJoCo)
mobile/ios/Flamy/        the iPhone app (SwiftUI)
ros2/                    ROS 2 Humble description, bridge, Gazebo
docs/                    design language, wiring, assembly, bring-up
```

Some of these folders are still being filled in; [PLAN.md](PLAN.md) shows what is done.
