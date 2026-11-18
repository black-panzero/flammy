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

## PerceptX Perception (SLAM, mapping, 3D room scans, navigation)

A separate module in [`perception/`](perception/README.md). It is a portable C++ core (camera
SLAM, world model, navigation) that runs on iOS, Android, Raspberry Pi, Jetson or this PC, plus its
own app with a Robot workspace and a Room scan workspace. Room scans turn a 360° video, live or
uploaded, into three 3D reconstructions of the room. Start it with
`./perception/px serve --camera 0` and open http://localhost:8770.

## Install Perceptx Studio as an app (Linux or Windows)

Studio runs straight from this git checkout: the build script gives it its own Python environment
(`studio/.venv`) and adds an app shortcut. Every start pulls the latest `main` first, so a commit pushed to
`main` reaches the app the next time you open it. Pick the command for your platform.

### Linux (Ubuntu / Debian)

```bash
sudo apt install git                               # only if git is missing
git clone https://github.com/black-panzero/flammy.git ~/perceptx
cd ~/perceptx
bash packaging/linux/build.sh
```

The build script installs missing system packages itself (`python3`, `python3.X-venv`) through `apt`, so it may
ask for your password. Then it checks the app's packages for version clashes (`pip check`) and repairs them. The app's
Python ignores ROS 2 (`source /opt/ros/.../setup.bash` in `~/.bashrc`), conda and `pip --user` packages,
so they can't shadow or clash with its own.

Open **Perceptx Studio** from the app menu, or run `perceptx-studio` (it lives in `~/.local/bin`). Right-click
the menu entry for **Stop Studio server**, **Update from git** and **Start in simulation**. For USB uploads and
the serial monitor, run `sudo usermod -aG dialout $USER` once, then log in again.

```bash
perceptx-studio            # update from main, start the server, open the window
perceptx-studio stop       # stop the server
perceptx-studio update     # pull main now (a running server restarts itself on the new code)
perceptx-studio status
perceptx-studio start -- --sim                      # anything after -- goes to the server
bash packaging/linux/build.sh --remove              # remove the menu entry and the command
```

### Windows 10 / 11

Run these in PowerShell:

```powershell
winget install Git.Git                               # only if git is missing, then open a new terminal
git clone https://github.com/black-panzero/flammy.git $HOME\perceptx
cd $HOME\perceptx
packaging\windows\build.cmd
```

The build script installs Python 3.12 (and Git, if missing) through winget when they are not on the machine. Then it
checks the app's packages for version clashes and repairs them.

Open **Perceptx Studio** from the Start Menu or the Desktop. The Start Menu folder also has **Perceptx Studio
(simulation)**, **Stop Perceptx Studio** and **Update Perceptx Studio**. On the first start, allow Python
through Windows Firewall on private networks, so the robot and the phone can reach Studio. From a terminal, use
`studio\perceptx-studio.cmd start | stop | update | status`. To remove the shortcuts, run
`packaging\windows\build.cmd -Remove`.

On Windows the robot connects over Wi-Fi (UDP). The USB serial link and the built-in serial monitor are
Linux-only for now; firmware build and upload go through PlatformIO, which the build script installs.

### Updates

- **Automatic:** each start fast-forwards to `origin/main`, then reinstalls the Python packages if
  `studio/requirements.txt` changed. Studio skips the update and starts the version on disk if you are offline,
  on another branch or have local changes. It never overwrites your work. Set `PERCEPTX_NO_UPDATE=1` to turn it off.
- **Now:** run `perceptx-studio update` (Linux) or **Update Perceptx Studio** (Windows). Pages and the server
  reload on the new code.
- **Rebuild:** run the build script again after a Python version change, or if `studio/.venv` breaks. It is safe
  to run more than once.
- Your data (`studio/data/`: recordings, tuning, training runs, places) is not tracked by git and survives every update.
  The server log is `studio/data/studio.log`.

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
