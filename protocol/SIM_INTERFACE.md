# Robot simulation interface (all robots)

Studio loads a robot's simulator from its manifest `sim:` block (`file`, `class`, `mjcf`, paths relative to `robots/<id>/`) and wraps it
in the same FWP1 UDP endpoint (127.0.0.1:4211 or `--sim-host`). Every sim class implements:

```python
class XxxSim:
    def __init__(self, mjcf_path: str | None = None, params: dict | None = None, seed: int = 0, realtime_render: bool = False): ...
    time: float                                   # sim seconds
    robot_id: str                                 # "flamy" | "rover" | "crab"
    def reset(self, randomize: bool = False) -> None
    def handle(self, msg_type: int, payload: bytes, src: int, seq: int = 0) -> list[tuple[int, bytes]]
        # virtual firmware: HELLO→INFO(+PARAMs), HEARTBEAT, ARM, MODE, CLAIM, DRIVE, DRIVE3, ESTOP,
        # PARAM_SET/GET/SAVE (robot's own param table from robot.yaml), ownership + TTL + cmd timeout
    def step(self, dt: float) -> None
    def state(self) -> protocol.State             # shared STATE (see PROTOCOL.md "Multi-robot notes")
    def joints(self) -> list[float]               # radians, order = manifest `joints:` (Flamy: [stand_joint])
    def push(self, force_n: float, duration_s: float = 0.2) -> None
    def set_terrain(self, name: str) -> None      # "flat" | "rough" | "rocks" | "ramp" (no-op if unsupported)
```

Optional (SimRobot uses them when present): `imu() -> protocol.Imu` and `actuators() -> protocol.Actuators`
(sent with every STATE at telem_hz as FWP1 IMU / ACTUATORS), `drain_logs() -> [(level, text)]` (broadcast as LOG:
supervisor events such as "got up: balancing" or "get-up failed after 3 tries: help me up"). FlamySim also has
`skills()` (installed skills: built-in + robots/flamy/skills packages), `place_resting(rest_deg=None)` (put the robot
on its deployed stand, state RESTING) and runs the kickstand supervisor + skill runtime of PROTOCOL.md "Kickstand,
get-up and skills" (robots/flamy/sim/skill_runtime.py = firmware lib/skills).

Rules: ESTOP from any source latches until ARM; DRIVE/DRIVE3 only from the owner; TTL ≤ 1000 ms ramps to 0;
FALLEN when |roll| or |pitch| exceeds the robot's fall angle. INFO `motor`: rover 3 (dc_multi), crab 2 (servo_bus), board 255.
Sims live in their robot package, `robots/<id>/sim/<id>_sim.py`, imported by file path with `studio/` on sys.path
(`from perceptx_studio import protocol`). `perceptx_studio.sim_core` and `perceptx_studio.sims.rover|crab` are
one-release re-export shims.
