"""Grid path planning and wheel odometry for the Missions map.

A path is drawn on a square grid in the robot's odometry frame (metres, +x forward at start, +y left):
waypoints sit on grid intersections, blocked cells are grid squares the robot must not enter.

  route()     waypoints (+ blocked cells) -> the polyline the robot drives (A* around blocked cells)
  legs()      polyline -> turn + straight per leg, with the wheel revolutions each one takes
  Odometer    the robot's reported odometry -> calibrated pose, trip distance and wheel revolutions
  Paths       saved paths of one workspace (data/workspaces/<id>/paths.json)

Distance and wheel revolutions are tied by the wheel:  distance = revolutions x pi x wheel diameter.
A stepper robot counts real steps and a robot with encoders counts real ticks. A DC robot without encoders
(the shell Flamys) only knows the speed it commanded, so its distance is an estimate: `Odometer.scale`
(tape-measure calibration, Missions map) corrects it, and the gyro gives the heading either way.
"""
from __future__ import annotations

import heapq
import json
import logging
import math
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Sequence, Set, Tuple

log = logging.getLogger("studio.pathplan")

Point = Tuple[float, float]
Cell = Tuple[int, int]

CELLS = (0.1, 0.25, 0.5)          # grid sizes offered by the map (m)
MIN_LEG_M = 0.02                  # shorter legs are dropped
MAX_WAYPOINTS = 200
MAX_BLOCKED = 5000
ASTAR_MAX_NODES = 60000
# rough timing of the Studio follower (missions.py: V_MAX 0.2 m/s, turns ~1 rad/s, a settle after every move)
EST_V, EST_W, EST_SETTLE_S = 0.16, 0.9, 0.9


class PathError(ValueError):
    pass


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


@dataclass
class Geometry:
    """What ties wheel turns to distance. None when the robot has no wheels (the crab)."""
    wheel_diameter_m: Optional[float] = None
    track_m: Optional[float] = None
    source: str = "manifest"        # "robot" = the live parameter, "manifest" = robot.yaml

    @property
    def circumference_m(self) -> Optional[float]:
        return math.pi * self.wheel_diameter_m if self.wheel_diameter_m else None

    def wheel_turns(self, distance_m: float) -> Optional[float]:
        c = self.circumference_m
        return distance_m / c if c else None

    def spin_turns(self, angle_rad: float) -> Optional[float]:
        """Turns of each wheel (in opposite directions) for a turn on the spot."""
        c = self.circumference_m
        if not c or not self.track_m:
            return None
        return abs(angle_rad) * self.track_m / 2 / c

    def clearance_m(self) -> float:
        return (self.track_m or 0.15) / 2 + 0.03

    def message(self) -> Dict[str, Any]:
        c = self.circumference_m
        return {"wheel_diameter_mm": round(self.wheel_diameter_m * 1000, 2) if self.wheel_diameter_m else None,
                "circumference_mm": round(c * 1000, 2) if c else None,
                "track_mm": round(self.track_m * 1000, 2) if self.track_m else None, "source": self.source}


# ---------------------------------------------------------------- grid
def snap(p: Sequence[float], cell: float) -> Point:
    return (round(float(p[0]) / cell) * cell, round(float(p[1]) / cell) * cell)


def vertex_of(p: Sequence[float], cell: float) -> Cell:
    return (int(round(float(p[0]) / cell)), int(round(float(p[1]) / cell)))


def _rings(cell: float, clearance: float) -> int:
    return max(1, int(math.ceil(clearance / cell - 1e-9)))


def vertex_free(v: Cell, blocked: Set[Cell], n: int = 1) -> bool:
    """A grid intersection is usable when no blocked cell lies within n cells of it. Cell (i, j) spans
    [i, i+1] x [j, j+1] cells."""
    i, j = v
    for a in range(i - n, i + n):
        for b in range(j - n, j + n):
            if (a, b) in blocked:
                return False
    return True


def segment_clear(a: Point, b: Point, blocked: Set[Cell], cell: float, clearance: float) -> bool:
    """True when the straight line a-b stays `clearance` away from every blocked cell."""
    if not blocked:
        return True
    d = math.hypot(b[0] - a[0], b[1] - a[1])
    steps = max(1, int(math.ceil(d / (cell / 4))))
    reach = int(math.ceil(clearance / cell)) + 1
    for k in range(steps + 1):
        t = k / steps
        x, y = a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t
        ci, cj = int(math.floor(x / cell)), int(math.floor(y / cell))
        for i in range(ci - reach, ci + reach + 1):
            for j in range(cj - reach, cj + reach + 1):
                if (i, j) not in blocked:
                    continue
                dx = max(i * cell - x, 0.0, x - (i + 1) * cell)
                dy = max(j * cell - y, 0.0, y - (j + 1) * cell)
                if math.hypot(dx, dy) < clearance - 1e-6:
                    return False
    return True


def astar(start: Cell, goal: Cell, blocked: Set[Cell], n: int, bounds: Tuple[int, int, int, int]) -> Optional[List[Cell]]:
    """8-connected A* over grid intersections; `n` = clearance in cells (vertex_free)."""
    if start == goal:
        return [start]
    i0, j0, i1, j1 = bounds
    free_cache: Dict[Cell, bool] = {}

    def free(v: Cell) -> bool:
        if v not in free_cache:
            free_cache[v] = i0 <= v[0] <= i1 and j0 <= v[1] <= j1 and vertex_free(v, blocked, n)
        return free_cache[v]

    def hcost(v: Cell) -> float:
        dx, dy = abs(v[0] - goal[0]), abs(v[1] - goal[1])
        return (dx + dy) + (math.sqrt(2) - 2) * min(dx, dy)

    openq: List[Tuple[float, float, Cell]] = [(hcost(start), 0.0, start)]
    g: Dict[Cell, float] = {start: 0.0}
    came: Dict[Cell, Cell] = {}
    done: Set[Cell] = set()
    while openq:
        _, gc, cur = heapq.heappop(openq)
        if cur in done:
            continue
        if cur == goal:
            out = [cur]
            while cur in came:
                cur = came[cur]
                out.append(cur)
            return out[::-1]
        done.add(cur)
        if len(done) > ASTAR_MAX_NODES:
            return None
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                if not di and not dj:
                    continue
                nb = (cur[0] + di, cur[1] + dj)
                if nb in done or not free(nb):
                    continue
                if di and dj and not (free((cur[0] + di, cur[1])) and free((cur[0], cur[1] + dj))):
                    continue        # never cut a corner
                ng = gc + (math.sqrt(2) if di and dj else 1.0)
                if ng < g.get(nb, float("inf")) - 1e-9:
                    g[nb] = ng
                    came[nb] = cur
                    heapq.heappush(openq, (ng + hcost(nb), ng, nb))
    return None


def _nearest_free(v: Cell, blocked: Set[Cell], n: int, reach: int = 4) -> Optional[Cell]:
    if vertex_free(v, blocked, n):
        return v
    best, bd = None, 1e9
    for di in range(-reach, reach + 1):
        for dj in range(-reach, reach + 1):
            c = (v[0] + di, v[1] + dj)
            d = math.hypot(di, dj)
            if d < bd and vertex_free(c, blocked, n):
                best, bd = c, d
    return best


def _pull(points: List[Point], blocked: Set[Cell], cell: float, clearance: float) -> List[Point]:
    """String-pull: drop the points a straight, clear line can skip."""
    if len(points) <= 2:
        return points
    out, i = [points[0]], 0
    while i < len(points) - 1:
        j = len(points) - 1
        while j > i + 1 and not segment_clear(points[i], points[j], blocked, cell, clearance):
            j -= 1
        out.append(points[j])
        i = j
    return out


def route(start: Point, waypoints: Sequence[Sequence[float]], blocked: Iterable[Sequence[int]] = (),
          cell: float = 0.25, clearance: float = 0.1) -> Tuple[List[Point], List[int]]:
    """The polyline from `start` through every waypoint, going around blocked cells.

    Returns (points, marks): points[0] is the start, marks[k] is the index in points of waypoint k.
    Raises PathError when a waypoint sits against a blocked cell or cannot be reached."""
    if cell <= 0:
        raise PathError("grid size must be positive")
    bl: Set[Cell] = {(int(c[0]), int(c[1])) for c in blocked}
    wps = [(float(w[0]), float(w[1])) for w in waypoints]
    if len(wps) > MAX_WAYPOINTS or len(bl) > MAX_BLOCKED:
        raise PathError("path too large")
    pts: List[Point] = [(float(start[0]), float(start[1]))]
    marks: List[int] = []
    if not bl:
        for w in wps:
            pts.append(w)
            marks.append(len(pts) - 1)
        return pts, marks
    n = _rings(cell, clearance)
    vs = [vertex_of(p, cell) for p in pts + wps]
    for c in bl:
        vs += [c, (c[0] + 1, c[1] + 1)]
    pad = 6 + n
    bounds = (min(v[0] for v in vs) - pad, min(v[1] for v in vs) - pad,
              max(v[0] for v in vs) + pad, max(v[1] for v in vs) + pad)
    for k, w in enumerate(wps):
        if not vertex_free(vertex_of(w, cell), bl, n):
            raise PathError(f"waypoint {k + 1} is too close to a blocked cell")
    for k, w in enumerate(wps):
        a = pts[-1]
        if segment_clear(a, w, bl, cell, clearance):
            pts.append(w)
            marks.append(len(pts) - 1)
            continue
        sv = _nearest_free(vertex_of(a, cell), bl, n)
        if sv is None:
            raise PathError("the robot is boxed in by blocked cells" if k == 0 else f"waypoint {k} is boxed in")
        cells = astar(sv, vertex_of(w, cell), bl, n, bounds)
        if cells is None:
            raise PathError(f"no way through to waypoint {k + 1}")
        seg = [a] + [(c[0] * cell, c[1] * cell) for c in cells]
        seg[-1] = w
        seg = _pull(seg, bl, cell, clearance)
        pts += seg[1:]
        marks.append(len(pts) - 1)
    return pts, marks


# ---------------------------------------------------------------- legs
def legs(pose: Tuple[float, float, float], points: Sequence[Point], geom: Geometry,
         marks: Sequence[int] = ()) -> Tuple[List[Dict[str, Any]], Dict[str, Any]]:
    """Turn-then-drive legs along points (points[0] = where the robot is), with the wheel turns of each."""
    x, y, h = pose
    out: List[Dict[str, Any]] = []
    dist = turns = spin = turn_sum = est = 0.0
    wp_at = {idx: k + 1 for k, idx in enumerate(marks)}
    for i in range(1, len(points)):
        tx, ty = points[i]
        d = math.hypot(tx - x, ty - y)
        if d < MIN_LEG_M:
            if i in wp_at and out:
                out[-1]["waypoint"] = wp_at[i]
            continue
        bearing = math.atan2(ty - y, tx - x)
        turn = wrap(bearing - h)
        wt, st = geom.wheel_turns(d), geom.spin_turns(turn)
        out.append({"n": len(out) + 1, "from": [round(x, 4), round(y, 4)], "to": [round(tx, 4), round(ty, 4)],
                    "turn_deg": round(math.degrees(turn), 1), "heading_deg": round(math.degrees(bearing), 1),
                    "distance_m": round(d, 4),
                    "wheel_turns": round(wt, 3) if wt is not None else None,
                    "spin_wheel_turns": round(st, 3) if st is not None else None,
                    "waypoint": wp_at.get(i)})
        dist += d
        turn_sum += abs(turn)
        turns += wt or 0.0
        spin += st or 0.0
        est += d / EST_V + EST_SETTLE_S + (abs(turn) / EST_W + EST_SETTLE_S if abs(turn) > math.radians(3) else 0.0)
        x, y, h = tx, ty, bearing
    has = geom.circumference_m is not None
    totals = {"legs": len(out), "distance_m": round(dist, 3), "turn_deg": round(math.degrees(turn_sum), 1),
              "wheel_turns": round(turns, 2) if has else None,
              "spin_wheel_turns": round(spin, 2) if has and geom.track_m else None,
              "est_s": round(est, 1), "end": [round(x, 4), round(y, 4)], "end_heading_deg": round(math.degrees(h), 1)}
    return out, totals


def plan(pose: Tuple[float, float, float], waypoints: Sequence[Sequence[float]],
         blocked: Iterable[Sequence[int]], cell: float, geom: Geometry, loop: bool = False) -> Dict[str, Any]:
    """Everything the map shows and the follower drives. Never raises: `error` says why there is no route."""
    cell = float(cell) if cell else 0.25
    wps = [list(snap(w, cell)) for w in (waypoints or [])][:MAX_WAYPOINTS]
    bl = [[int(c[0]), int(c[1])] for c in (blocked or [])][:MAX_BLOCKED]
    out: Dict[str, Any] = {"ok": False, "cell": cell, "waypoints": wps, "blocked": bl, "loop": bool(loop),
                           "start": [round(pose[0], 4), round(pose[1], 4), round(math.degrees(pose[2]), 1)],
                           "route": [], "marks": [], "legs": [], "totals": None, "geometry": geom.message(),
                           "error": None}
    if not wps:
        out["error"] = "no waypoints"
        return out
    target = wps + ([[pose[0], pose[1]]] if loop else [])
    try:
        pts, marks = route((pose[0], pose[1]), target, bl, cell, geom.clearance_m())
    except PathError as e:
        out["error"] = str(e)
        return out
    lg, totals = legs(pose, pts, geom, marks[:len(wps)])
    out.update(ok=bool(lg), route=[[round(p[0], 4), round(p[1], 4)] for p in pts], marks=marks, legs=lg, totals=totals)
    if not lg:
        out["error"] = "the robot is already there"
    return out


# ---------------------------------------------------------------- odometry
class Odometer:
    """Calibrated pose, trip distance and wheel revolutions from the robot's STATE odometry.

    The robot reports x, y (from its wheel steps, encoder ticks or, without either, the speed it commanded),
    the heading (gyro) and each wheel's speed. This keeps a pose in the map frame:
      scale   real distance / reported distance (tape-measure calibration; 1 = trust the robot)
      zero()  the spot and heading the robot has now become the map origin
    With scale 1 and no zero() the pose is exactly the robot's own.
    The IMU's forward acceleration (gravity removed with the pitch) is kept as a cross-check only: integrating
    it twice drifts by metres within seconds, so it never replaces the wheels."""
    JUMP_M = 0.5
    # A robot that cannot measure its wheels (DC motors, no encoders) reports the speed it commanded. Standing
    # still, a balancer's motors work all the time (Flamy 3 recordings, 2026-12-05: the reported speed swings
    # +-120 mm/s, 250 at the 99th percentile, and adds up to 5-8 m of "travel" a minute with the robot on one spot).
    # So for those robots travel is only counted:
    #   - while a drive is commanded, and only in the commanded direction (the balance corrections against it are not travel);
    #   - not while it turns on the spot;
    #   - with no command, only when the low-passed speed is far above the standing swing (a real lurch / a push).
    # A wheel that is commanded but stalled still counts: that takes encoders to see.
    CMD_V_MM_S = 5.0
    CMD_W_MRAD_S = 50.0
    LURCH_MM_S = 300.0
    V_LP_TAU_S = 0.4

    def __init__(self, scale: float = 1.0) -> None:
        self.scale = scale
        self.x = self.y = 0.0
        self.h0 = 0.0                 # raw heading that counts as 0 in the map
        self.heading = 0.0
        self.trip_m = 0.0
        self.revs_left = self.revs_right = 0.0
        self.accel_fwd: Optional[float] = None
        self.accel_peak = 0.0
        self._raw: Optional[Tuple[float, float, float]] = None
        self._t: Optional[float] = None
        self._sign_err = [0.0, 0.0]   # which sign of the gravity term fits this IMU's mounting (learned at rest)
        self._v_lp = 0.0              # low-passed reported wheel speed (mm/s), for the standing gate
        self.holding = False          # True: reported motion is being ignored (standing / turning on the spot)

    def pose(self) -> Tuple[float, float, float]:
        return self.x, self.y, self.heading

    def reset(self) -> None:
        """Robot changed or restarted: follow its raw pose again."""
        self._raw, self._t = None, None
        self.h0 = 0.0
        self.trip_reset()

    def trip_reset(self) -> None:
        self.trip_m = self.revs_left = self.revs_right = 0.0
        self.accel_peak = 0.0

    def zero(self) -> None:
        if self._raw is not None:
            self.h0 = self._raw[2]
        self.x = self.y = self.heading = 0.0

    def _gate(self, st: Dict[str, Any], ds: float, dt: float) -> Tuple[float, float]:
        """(travel factor, wheel-turn factor) for a robot without wheel sensing; ds = reported step along its heading."""
        v = 0.5 * (float(st.get("v_left", 0.0)) + float(st.get("v_right", 0.0)))
        self._v_lp += (v - self._v_lp) * min(1.0, dt / self.V_LP_TAU_S) if dt > 0 else 0.0
        cmd_v, cmd_w = float(st.get("cmd_v", 0.0)), float(st.get("cmd_w", 0.0))
        if abs(cmd_v) >= self.CMD_V_MM_S:
            ok = ds * cmd_v > 0
            return (1.0, 1.0) if ok else (0.0, 0.0)
        if abs(cmd_w) >= self.CMD_W_MRAD_S:
            return 0.0, 1.0             # turning on the spot: the wheels turn, the robot does not travel
        ok = abs(self._v_lp) > self.LURCH_MM_S and ds * self._v_lp > 0
        return (1.0, 1.0) if ok else (0.0, 0.0)

    def update(self, st: Dict[str, Any], circumference_m: Optional[float], now: Optional[float] = None,
               measured: bool = True) -> None:
        now = time.monotonic() if now is None else now
        rx, ry = float(st.get("x_mm", 0.0)) / 1000.0, float(st.get("y_mm", 0.0)) / 1000.0
        rh = math.radians(float(st.get("heading_deg", 0.0)))
        if self._raw is None or math.hypot(rx - self._raw[0], ry - self._raw[1]) > self.JUMP_M:
            self.x, self.y, self.h0 = rx, ry, 0.0          # first sight, a reboot or a sim reset: re-anchor
            self._raw, self._t = (rx, ry, rh), now
            self.heading = wrap(rh)
            return
        dx, dy = rx - self._raw[0], ry - self._raw[1]
        dt = max(0.0, min(0.5, now - (now if self._t is None else self._t)))
        go, turn = (1.0, 1.0) if measured else self._gate(st, dx * math.cos(rh) + dy * math.sin(rh), dt)
        self.holding = go == 0.0
        c, s = math.cos(-self.h0), math.sin(-self.h0)
        self.x += (dx * c - dy * s) * self.scale * go
        self.y += (dx * s + dy * c) * self.scale * go
        self.trip_m += math.hypot(dx, dy) * self.scale * go
        self.heading = wrap(rh - self.h0)
        if circumference_m:
            k = dt * self.scale / 1000.0 / circumference_m * turn
            self.revs_left += float(st.get("v_left", 0.0)) * k
            self.revs_right += float(st.get("v_right", 0.0)) * k
        self._raw, self._t = (rx, ry, rh), now

    def imu(self, ax_g: float, pitch_deg: float, wheels_still: bool) -> None:
        """Forward acceleration (m/s^2): accelerometer x minus gravity along x at this pitch."""
        gx = math.sin(math.radians(pitch_deg))
        cands = [(ax_g - gx) * 9.81, (ax_g + gx) * 9.81]
        if wheels_still:
            for i in (0, 1):
                self._sign_err[i] += 0.05 * (abs(cands[i]) - self._sign_err[i])
        a = cands[0] if self._sign_err[0] <= self._sign_err[1] else cands[1]
        self.accel_fwd = a if self.accel_fwd is None else self.accel_fwd + 0.3 * (a - self.accel_fwd)
        if not wheels_still:
            self.accel_peak = max(self.accel_peak, abs(self.accel_fwd))

    def message(self, geom: Geometry, measured: bool) -> Dict[str, Any]:
        c = geom.circumference_m
        return {"type": "odom", "x": round(self.x, 4), "y": round(self.y, 4),
                "heading_deg": round(math.degrees(self.heading), 2), "trip_m": round(self.trip_m, 4),
                "revs_left": round(self.revs_left, 3) if c else None,
                "revs_right": round(self.revs_right, 3) if c else None,
                "scale": round(self.scale, 4), "measured": measured, "holding": bool(self.holding and not measured),
                "mm_per_rev": round(c * 1000, 2) if c else None,
                "accel_fwd": round(self.accel_fwd, 3) if self.accel_fwd is not None else None,
                "accel_peak": round(self.accel_peak, 3), **geom.message()}


def calibrated_scale(scale: float, commanded_m: float, measured_m: float) -> float:
    """New scale after a test drive: the robot believed it drove `commanded_m`, the tape says `measured_m`."""
    if commanded_m <= 0 or measured_m <= 0:
        raise PathError("distances must be positive")
    return max(0.2, min(5.0, scale * measured_m / commanded_m))


# ---------------------------------------------------------------- saved paths
class Paths:
    def __init__(self, path: Path) -> None:
        self.path = Path(path)
        self.items: List[Dict[str, Any]] = []
        try:
            self.items = [p for p in json.loads(self.path.read_text()).get("paths", []) if isinstance(p, dict)]
        except (OSError, ValueError):
            self.items = []

    def _write(self) -> None:
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            self.path.write_text(json.dumps({"paths": self.items}, indent=2))
        except OSError as e:
            log.error("could not save paths: %s", e)

    def save(self, msg: Dict[str, Any]) -> Dict[str, Any]:
        cell = float(msg.get("cell") or 0.25)
        name = str(msg.get("name") or "").strip()[:40] or f"Path {len(self.items) + 1}"
        item = {"id": str(msg.get("id") or f"path{int(time.time() * 1000):x}"), "name": name, "cell": cell,
                "waypoints": [list(snap(w, cell)) for w in (msg.get("waypoints") or [])][:MAX_WAYPOINTS],
                "blocked": [[int(c[0]), int(c[1])] for c in (msg.get("blocked") or [])][:MAX_BLOCKED],
                "loop": bool(msg.get("loop")), "saved_at": time.time()}
        if not item["waypoints"]:
            raise PathError("nothing to save: the path has no waypoints")
        for i, p in enumerate(self.items):
            if p.get("id") == item["id"] or p.get("name", "").lower() == name.lower():
                item["id"] = p.get("id", item["id"])
                self.items[i] = item
                break
        else:
            self.items.append(item)
        self._write()
        return item

    def delete(self, pid: Any) -> bool:
        n = len(self.items)
        self.items = [p for p in self.items if p.get("id") != pid]
        if len(self.items) != n:
            self._write()
        return len(self.items) != n
