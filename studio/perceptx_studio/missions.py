"""Places store (data/places.json) and the tiny Studio-side mission planner.

The real brain lives on the phone. When no phone is connected, Studio runs simple missions itself
over the UDP link (sim or real) using STATE odometry (x, y, heading):
  "drive forward 1 m", "back 50 cm", "turn around", "turn left [N deg]", "spin",
  "go to <place>" / "check <place>", "stop" — clauses chained with "then" / "and" / ",".
"""
from __future__ import annotations

import asyncio
import json
import logging
import math
import re
import time
from pathlib import Path
from typing import Any, Awaitable, Callable, Dict, List, Optional, Protocol, Tuple

log = logging.getLogger("studio.missions")


# ---------------------------------------------------------------- places
class Places:
    def __init__(self, data_dir: Path) -> None:
        self.path = Path(data_dir) / "places.json"
        self.items: List[Dict[str, Any]] = []
        try:
            self.items = json.loads(self.path.read_text()).get("places", [])
        except (OSError, ValueError):
            self.items = []

    def save(self) -> None:
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            self.path.write_text(json.dumps({"places": self.items}, indent=2))
        except OSError as e:
            log.error("could not save places: %s", e)

    def message(self) -> Dict[str, Any]:
        return {"type": "places", "places": self.items}

    def find(self, key: Any) -> Optional[Dict[str, Any]]:
        if key is None:
            return None
        for p in self.items:
            if p["id"] == key:
                return p
        k = str(key).strip().lower()
        for p in self.items:
            if p["name"].lower() == k:
                return p
        for p in self.items:  # fuzzy: "the front door" → "Front door"
            if p["name"].lower() in k or k in p["name"].lower():
                return p
        return None

    def apply(self, msg: Dict[str, Any], pose: Optional[Tuple[float, float, float]]) -> Optional[str]:
        """Apply a UI `place` action. Returns an error string or None."""
        action = msg.get("action")
        if action == "add":
            name = str(msg.get("name") or f"Place {len(self.items) + 1}")
            px, py, pyaw = pose or (0.0, 0.0, 0.0)
            pid = msg.get("id") or f"p{int(time.time() * 1000):x}"
            self.items.append({"id": pid, "name": name, "x": float(msg.get("x", px)),
                               "y": float(msg.get("y", py)), "yaw": float(msg.get("yaw", pyaw))})
        elif action in ("rename", "delete"):
            p = self.find(msg.get("id")) or self.find(msg.get("name"))
            if p is None:
                return f"no such place: {msg.get('id') or msg.get('name')}"
            if action == "delete":
                self.items.remove(p)
            else:
                new = msg.get("new_name") or msg.get("to") or (msg.get("name") if msg.get("id") else None)
                if not new:
                    return "rename needs new_name"
                p["name"] = str(new)
        else:
            return f"unknown place action {action!r}"
        self.save()
        return None

    def replace(self, places: List[Dict[str, Any]]) -> None:
        self.items = [p for p in places if isinstance(p, dict) and "name" in p]
        for i, p in enumerate(self.items):
            p.setdefault("id", f"p{i}")
            for k in ("x", "y", "yaw"):
                p[k] = float(p.get(k, 0.0))
        self.save()


# ---------------------------------------------------------------- planner
class RobotIO(Protocol):
    def latest_state(self) -> Optional[Dict[str, Any]]: ...
    def mission_drive(self, v: float, w: float) -> None: ...
    def mission_arm_balance(self) -> None: ...


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def pose_of(st: Dict[str, Any]) -> Tuple[float, float, float]:
    return st.get("x_mm", 0.0) / 1000.0, st.get("y_mm", 0.0) / 1000.0, math.radians(st.get("heading_deg", 0.0))


Step = Tuple[str, Callable[[], Awaitable[None]]]

V_MAX, W_MAX, HZ = 0.2, 1.2, 20.0
A_MAX = 0.4  # m/s² ramp on the commanded speed, gentler than the firmware ramp
W_TURN, W_TURN_MIN = 0.8, 0.2     # rad/s on-the-spot turns: top rate, and the least that still turns the robot
TURN_GAIN, HOLD_GAIN = 1.6, 1.5   # rad/s per rad of heading error (turning / holding a heading)
TURN_TOL = math.radians(3)        # a turn is done once the heading stays inside this...
TURN_HOLD_S = 0.3                 # ...for this long
AIM_MIN_M = 0.25                  # closer than this to the target a leg keeps its heading (the bearing gets wild)
NUM = r"(\d+(?:\.\d+)?)"


class MissionFailed(Exception):
    pass


class Mission:
    def __init__(self, mid: str, text: str, io: RobotIO, places: Places,
                 emit: Callable[[Dict[str, Any]], None]) -> None:
        self.id, self.title, self.io, self.places, self.emit = mid, text, io, places, emit
        self.status = "queued"
        self.steps: List[Dict[str, str]] = []
        self.report: Dict[str, Any] = {}
        self._plan: List[Step] = []
        self.task: Optional[asyncio.Task] = None
        self.path: Optional[Dict[str, Any]] = None      # a map path being followed (pathplan.plan + "leg")

    def message(self) -> Dict[str, Any]:
        m = {"type": "mission", "id": self.id, "title": self.title, "status": self.status,
             "steps": self.steps, "report": self.report}
        if self.path is not None:
            m["path"] = self.path
        return m

    def _send(self) -> None:
        self.emit(self.message())

    # ----- parsing -----
    def plan(self) -> None:
        clauses = [c.strip() for c in re.split(r"\bthen\b|\band\b|[,;!?]|\.(?!\d)", self.title.lower()) if c.strip()]
        plan: List[Step] = [("Get balancing", self._ensure_balancing)]
        for c in clauses:
            plan += self._parse(c)
        if len(plan) == 1:
            raise MissionFailed(f"I don't know how to do “{self.title}” without the phone")
        self._plan = plan
        self.steps = [{"label": lbl, "status": "pending"} for lbl, _ in plan]

    def plan_path(self, plan: Dict[str, Any]) -> None:
        """Follow a path drawn on the Missions map (pathplan.plan): per leg, turn to the next point, drive to it."""
        if not plan.get("ok"):
            raise MissionFailed(plan.get("error") or "no route")
        self.path = {k: plan[k] for k in ("cell", "waypoints", "blocked", "route", "marks", "legs", "totals",
                                          "geometry", "start", "loop")}
        self.path["leg"] = -1
        steps: List[Step] = [("Get ready", self._ensure_balancing)]
        for i, leg in enumerate(plan["legs"]):
            turn, d, wt = leg["turn_deg"], leg["distance_m"], leg.get("wheel_turns")
            bits = []
            if abs(turn) >= 3:
                bits.append(f"turn {'left' if turn > 0 else 'right'} {abs(turn):.0f}°")
            bits.append(f"drive {d:.2f} m" + (f" ({wt:.2f} wheel turns)" if wt is not None else ""))
            steps.append((f"Leg {i + 1}: " + ", ".join(bits), lambda i=i, leg=leg: self._leg(i, leg)))
        self._plan = steps
        self.steps = [{"label": lbl, "status": "pending"} for lbl, _ in steps]

    async def _leg(self, i: int, leg: Dict[str, Any]) -> None:
        assert self.path is not None
        self.path["leg"] = i
        self._send()
        tx, ty = leg["to"]
        await self._face_point(tx, ty)
        await self._drive_to(tx, ty)

    def _parse(self, c: str) -> List[Step]:
        if re.fullmatch(r"(please )?(stop|halt|freeze)", c):
            return [("Stop", self._stop)]
        if "come here" in c or "follow" in c:
            raise MissionFailed("“come here” / “follow me” need the phone's camera")
        m = re.search(r"(?:go|drive|navigate|head|move) (?:back )?to (?:the )?(.+)|check (?:on )?(?:the )?(.+)", c)
        if m:
            name = (m.group(1) or m.group(2)).strip()
            p = self.places.find(name)
            if p is None:
                raise MissionFailed(f"no place called “{name}”")
            return [(f"Turn toward {p['name']}", lambda p=p: self._face_point(p["x"], p["y"])),
                    (f"Drive to {p['name']}", lambda p=p: self._drive_to(p["x"], p["y"])),
                    (f"Face {p['name']} heading", lambda p=p: self._turn_to(p["yaw"]))]
        if "turn around" in c or "u-turn" in c:
            return [("Turn around", lambda: self._turn_by(math.pi))]
        if "spin" in c:
            return [("Spin 360°", lambda: self._turn_by(2 * math.pi))]
        m = re.search(r"turn (left|right)(?: (?:by )?" + NUM + r" ?(?:deg|degrees|°)?)?", c)
        if m:
            ang = math.radians(float(m.group(2) or 90)) * (1 if m.group(1) == "left" else -1)
            return [(f"Turn {m.group(1)} {abs(math.degrees(ang)):.0f}°", lambda a=ang: self._turn_by(a))]
        m = re.search(r"(forward|ahead|straight|back(?:ward)?s?|reverse)(?: (?:for |by )?" + NUM
                      + r" ?(m|meters?|metres?|cm|centimeters?|centimetres?)?)?", c)
        if m:
            d = float(m.group(2) or 1.0)
            if m.group(3) and m.group(3).startswith("c"):
                d /= 100.0
            if m.group(1).startswith(("back", "rev")):
                d = -d
            return [(f"Drive {'forward' if d > 0 else 'back'} {abs(d):.2f} m", lambda d=d: self._drive_by(d))]
        raise MissionFailed(f"I don't understand “{c}”")

    # ----- execution -----
    async def run(self) -> None:
        self.status = "running"
        self._send()
        try:
            for i, (_, fn) in enumerate(self._plan):
                self.steps[i]["status"] = "running"
                self._send()
                await fn()
                self.steps[i]["status"] = "done"
                self._send()
            self.status = "done"
            if self.path is not None:
                self.path["leg"] = len(self.path["legs"])
            x, y, h = self._pose()
            self.report = {"text": f"Done. Now at x={x:.2f} m, y={y:.2f} m, heading {math.degrees(h):.0f}°.",
                           "verdict": "success", "confidence": 1.0}
        except asyncio.CancelledError:
            self.io.mission_drive(0.0, 0.0)
            self._mark("aborted")
            self.status = "aborted"
            self.report = {"text": "Mission aborted.", "verdict": "aborted", "confidence": 1.0}
            self._send()
            raise
        except MissionFailed as e:
            self.io.mission_drive(0.0, 0.0)
            self._mark("failed")
            self.status = "failed"
            self.report = {"text": str(e), "verdict": "failure", "confidence": 1.0}
        self._send()

    def _mark(self, status: str) -> None:
        for s in self.steps:
            if s["status"] == "running":
                s["status"] = status

    def _state(self) -> Dict[str, Any]:
        st = self.io.latest_state()
        if not st:
            raise MissionFailed("no telemetry from the robot")
        if st.get("state_name") in ("fallen", "estop"):
            raise MissionFailed(f"robot is {st['state_name']}")
        return st

    def _pose(self) -> Tuple[float, float, float]:
        f = getattr(self.io, "mission_pose", None)      # Studio's calibrated odometry (pathplan.Odometer)
        return f() if f else pose_of(self.io.latest_state() or {})

    def _cur(self) -> Tuple[float, float, float]:
        """Pose now; raises MissionFailed when the robot is down or silent."""
        self._state()
        return self._pose()

    async def _ensure_balancing(self) -> None:
        deadline = time.monotonic() + 8.0
        sent = 0.0
        while True:
            st = self.io.latest_state() or {}
            if st.get("state_name") in ("balancing", "active"):   # "active": armed robots that do not balance
                await self._settle(1.0)  # let the balance loop settle before moving
                return
            if time.monotonic() > deadline:
                raise MissionFailed(f"robot did not start balancing (state {st.get('state_name', 'unknown')})")
            if time.monotonic() - sent > 2.0:
                self.io.mission_arm_balance()
                sent = time.monotonic()
            await asyncio.sleep(0.1)

    async def _stop(self) -> None:
        self.io.mission_drive(0.0, 0.0)
        await asyncio.sleep(0.3)

    # ----- motion primitives -----
    # Everything here is closed on the gyro heading and runs over the link, so the robot is always a little ahead
    # of what Studio sees. On the real Flamy 3 over Wi-Fi (recording 20261206-002918) a turn at 1.2 rad/s with the
    # old loop (gain 2.5, done the moment the error dipped under 3 deg, then zero command) overshot by 23 deg and
    # swung back, and standing afterwards the body wandered several degrees with nothing holding it. So:
    #   - the heading is predicted `_lead()` seconds ahead with the measured yaw rate (link delay + command ramp);
    #   - turns are slower and slow down into the target; "done" = inside the window for TURN_HOLD_S;
    #   - the heading is held (not zero command) while settling and while standing between legs.
    def _lead(self) -> float:
        f = getattr(self.io, "mission_latency", None)
        try:
            lat = float(f()) if f else 0.0
        except (TypeError, ValueError):
            lat = 0.0
        return max(0.0, min(0.6, lat)) + 1.0 / HZ

    def _gain(self, g: float) -> float:
        """Heading gain the link delay allows (rad/s per rad): a loop with delay L swings beyond about 0.7 / L."""
        return min(g, 0.7 / max(self._lead(), 1e-3))

    def _yaw_rate(self) -> float:
        st = self.io.latest_state() or {}
        return math.radians(float(st.get("yaw_rate_dps", 0.0) or 0.0))

    async def _settle(self, seconds: float = 0.6, hold: Optional[float] = None) -> None:
        """Stand for `seconds`; with `hold` (a heading, rad) keep facing it instead of sending zero."""
        for _ in range(int(seconds * HZ)):
            w = 0.0
            if hold is not None:
                _, _, h = self._pose()
                err = wrap(hold - h - self._yaw_rate() * self._lead())
                w = max(-0.6, min(0.6, self._gain(HOLD_GAIN) * err)) if abs(err) > math.radians(1.5) else 0.0
            self.io.mission_drive(0.0, w)
            await asyncio.sleep(1 / HZ)

    async def _drive_by(self, d: float) -> None:
        x0, y0, h0 = self._cur()
        await self._drive_line(x0, y0, h0, d)

    async def _drive_line(self, x0: float, y0: float, h0: float, d: float,
                          target: Optional[Tuple[float, float]] = None) -> None:
        """Drive `d` metres along heading h0 from (x0, y0). With `target` it steers at that point while it is
        more than AIM_MIN_M away, so a sideways error made early in the leg is taken out instead of kept."""
        deadline = time.monotonic() + abs(d) / 0.08 + 6.0
        v_cmd = 0.0
        while True:
            x, y, h = self._cur()
            s = (x - x0) * math.cos(h0) + (y - y0) * math.sin(h0)
            err = d - s
            if abs(err) < 0.03:
                break
            if time.monotonic() > deadline:
                raise MissionFailed(f"timed out {abs(err):.2f} m short")
            v = max(-V_MAX, min(V_MAX, 0.8 * err))
            if abs(v) < 0.06:
                v = math.copysign(0.06, err)
            v_cmd += max(-A_MAX / HZ, min(A_MAX / HZ, v - v_cmd))
            h_want = h0
            if target is not None and d > 0 and math.hypot(target[0] - x, target[1] - y) > AIM_MIN_M:
                h_want = math.atan2(target[1] - y, target[0] - x)
            w = max(-W_MAX, min(W_MAX, self._gain(2.0) * wrap(h_want - h - self._yaw_rate() * self._lead())))
            self.io.mission_drive(v_cmd, w)
            await asyncio.sleep(1 / HZ)
        await self._settle(hold=h0 if target is not None else None)

    async def _turn_by(self, a: float) -> None:
        _, _, h_prev = self._cur()
        h_goal = wrap(h_prev + a)
        turned = 0.0
        deadline = time.monotonic() + abs(a) / 0.3 + 6.0
        inside = 0.0
        while True:
            _, _, h = self._cur()
            turned += wrap(h - h_prev)
            h_prev = h
            err = a - turned
            lead = err - self._yaw_rate() * self._lead()        # where it will be when this command lands
            if abs(err) < TURN_TOL:
                inside += 1 / HZ
                if inside >= TURN_HOLD_S:
                    break
            else:
                inside = 0.0
            if time.monotonic() > deadline:
                raise MissionFailed(f"turn timed out {math.degrees(abs(err)):.0f}° short")
            w = max(-W_TURN, min(W_TURN, self._gain(TURN_GAIN) * lead))
            # never crawl outside the window, but never kick further than the delay lets it stop either
            w_min = max(0.06, min(W_TURN_MIN, abs(err) / (1.5 * self._lead())))
            if abs(err) >= TURN_TOL and abs(w) < w_min and abs(self._yaw_rate()) < w_min:
                w = math.copysign(w_min, err)
            self.io.mission_drive(0.0, w)
            await asyncio.sleep(1 / HZ)
        await self._settle(0.4, hold=h_goal)

    async def _turn_to(self, yaw: float) -> None:
        _, _, h = self._cur()
        await self._turn_by(wrap(yaw - h))

    async def _face_point(self, tx: float, ty: float) -> None:
        x, y, h = self._cur()
        if math.hypot(tx - x, ty - y) < 0.05:
            return
        await self._turn_by(wrap(math.atan2(ty - y, tx - x) - h))

    async def _drive_to(self, tx: float, ty: float) -> None:
        x, y, _ = self._cur()
        dist = math.hypot(tx - x, ty - y)
        if dist < 0.05:
            return
        await self._drive_line(x, y, math.atan2(ty - y, tx - x), dist, target=(tx, ty))


class MissionRunner:
    """Owns the (single) Studio-side mission."""

    def __init__(self, io: RobotIO, places: Places, emit: Callable[[Dict[str, Any]], None]) -> None:
        self.io, self.places, self.emit = io, places, emit
        self.current: Optional[Mission] = None
        self.history: List[Dict[str, Any]] = []
        self._n = 0

    def new_id(self) -> str:
        self._n += 1
        return f"m{int(time.time())}-{self._n}"

    @property
    def busy(self) -> bool:
        return self.current is not None and self.current.task is not None and not self.current.task.done()

    def start(self, text: str) -> Mission:
        if self.busy:
            self.abort()
        m = Mission(self.new_id(), text, self.io, self.places, self._emit)
        try:
            m.plan()
        except MissionFailed as e:
            m.status, m.report = "failed", {"text": str(e), "verdict": "failure", "confidence": 1.0}
            self._emit(m.message())
            return m
        self.current = m
        m._send()
        m.task = asyncio.create_task(m.run())
        return m

    def start_path(self, title: str, plan: Dict[str, Any]) -> Mission:
        if self.busy:
            self.abort()
        m = Mission(self.new_id(), title, self.io, self.places, self._emit)
        try:
            m.plan_path(plan)
        except MissionFailed as e:
            m.status, m.report = "failed", {"text": str(e), "verdict": "failure", "confidence": 1.0}
            self._emit(m.message())
            return m
        self.current = m
        m._send()
        m.task = asyncio.create_task(m.run())
        return m

    def abort(self) -> bool:
        if self.busy:
            assert self.current and self.current.task
            self.current.task.cancel()
            return True
        return False

    def _emit(self, msg: Dict[str, Any]) -> None:
        if msg["status"] in ("done", "failed", "aborted"):
            self.history = [h for h in self.history if h["id"] != msg["id"]][-19:] + [msg]
        self.emit(msg)

    async def shutdown(self) -> None:
        if self.abort() and self.current and self.current.task:
            try:
                await self.current.task
            except (asyncio.CancelledError, Exception):
                pass
