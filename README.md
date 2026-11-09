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

## Workspaces quickstart (Flamy, Rover, Crab)

Picking a robot in Studio switches the whole **workspace**: live view, setup checklist, firmware, tuning,
simulation, training, missions, logs and data are that robot's. The phone brain and the places map are
shared. Each robot is a self-contained package; adding a folder adds a workspace, with no Studio edit
([docs/WORKSPACES.md](docs/WORKSPACES.md), contract in [protocol/WORKSPACE_CONTRACT.md](protocol/WORKSPACE_CONTRACT.md)).

```bash
cd studio
python3 -m perceptx_studio --sim                 # reopens the workspace you used last (flamy the first time)
python3 -m perceptx_studio --sim --robot rover   # 16-wheel double-bogie rover, skid steer
python3 -m perceptx_studio --sim --robot crab    # radial hexapod, walks sideways
# open http://localhost:8080 — Home lists a card per robot; #/crab/live, #/rover/train ... are bookmarkable
```

- **Switching** (Home, the top-bar switcher or a `#/<robot>/<page>` URL) is refused while the robot is
  armed, asks for confirmation while a training job runs, then stops the sim / link / recorder of the old
  robot and restores the new one (sim if you were on sim, else its last hardware address).
- **Per-robot data**: `studio/data/workspaces/<id>/{recordings,train,params,missions,setup.json,link.json,session.json}`;
  shared: `studio/data/shared/{places.json,datasets,phone}`. An old `studio/data/` is migrated on first start.
- **Train**: each robot's `training/jobs.py` lists its jobs: Flamy `lqr`, `cem_gains`, `eval`; Rover `eval`,
  `terrain_sweep`; Crab `eval`, `gait_search` (~1.5 min CEM over step height, stride and cycle time).
- **Robot package** (`robots/<id>/`): `robot.yaml` (manifest + `workspace:` block), `sim/<id>_sim.py`,
  `training/jobs.py`, `docs/{ASSEMBLY,WIRING,BRINGUP}.md`, `ui/instrument.js`, `firmware/`, `cad/`, `mjcf/`, `urdf/`.
  A package whose sim isn't written yet still opens; its sim shows "unavailable".
- No server? Open `studio/web/index.html` through any static server with `?demo=1&robot=crab`.
- Tests: `cd studio && python3 -m unittest discover -s tests -t .`

## Repo map

```
PLAN.md                  build plan and milestones
protocol/                FWP1 spec + test vectors, Studio WebSocket API
robots/<id>/              robot packages: robot.yaml, cad/, meshes/, urdf/, mjcf/, sim/, training/, docs/, ui/, firmware/
robots/flamy/            balancer; ESP32 firmware, Gazebo world, LQR/CEM training
robots/rover, crab/      rover and hexapod (firmware planned)
studio/perceptx_studio/  Studio server: workspaces, UDP robot link, sim robot, phone link, recorder, trainer, missions
                         sims/ loads each robot's simulator from its package
studio/web/              Mission Control web UI (vanilla ES modules)
studio/tests/            unittest suite for the Studio server
training/                moved into robots/<id>/training/ (README points there)
mobile/ios/Flamy/        the iPhone app (SwiftUI)
ros2/                    ROS 2 Humble description, bridge, Gazebo
docs/                    design language, workspaces plan (per-robot docs live in robots/<id>/docs/)
```

Some of these folders are still being filled in; [PLAN.md](PLAN.md) shows what is done.
