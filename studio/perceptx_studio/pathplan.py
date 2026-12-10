"""Grid path planning and wheel odometry for the Missions map.

A path is drawn on a square grid in the robot's odometry frame (metres, +x forward at start, +y left):
waypoints sit on grid intersections, blocked cells are grid squares the robot must not enter.

  route()     waypoints (+ blocked cells) -> the polyline the robot drives: the shortest way round the blocked
              cells (any-angle search over the grid intersections, theta())
  plan()      route + legs for the map; with `first` / `home` it re-plans a path that is already being driven
              (missions.py re-routes when the blocked cells change under a running mission)
  mark_diversions()  which legs follow the path as drawn and which are a diversion round an obstacle, with
              the points where the robot leaves the drawn path and where it is back on it
  box_cells() an obstacle given in metres (what a camera or a range sensor reports) -> the cells it covers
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
STANDOFF_M = 0.2                  # a diversion leaves the drawn line this far before the keep-out zone of an obstacle, and rejoins this far after
ON_PATH_M = 0.03                  # a leg within this of the drawn line is on the path, not a diversion
MAX_WAYPOINTS = 200
MAX_BLOCKED = 5000
ASTAR_MAX_NODES = 60000
VIS_MAX_NODES = 220               # obstacle-corner points the exact (visibility) search takes on; beyond it theta() alone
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


class _Clear:
    """segment_clear() for one set of blocked cells, fast enough to be asked thousands of times while routing:
    the blocked cells near each grid square are looked up once, and open floor costs one lookup per sample."""

    def __init__(self, blocked: Set[Cell], cell: float, clearance: float) -> None:
        self.bl, self.cell, self.clearance = blocked, cell, clearance
        self.reach = int(math.ceil(clearance / cell)) + 1
        self._near: Dict[Cell, Tuple[Cell, ...]] = {}
        self._seg: Dict[Tuple[Point, Point], bool] = {}

    def near(self, c: Cell) -> Tuple[Cell, ...]:
        got = self._near.get(c)
        if got is None:
            r, bl = self.reach, self.bl
            got = tuple((i, j) for i in range(c[0] - r, c[0] + r + 1) for j in range(c[1] - r, c[1] + r + 1) if (i, j) in bl)
            self._near[c] = got
        return got

    def __call__(self, a: Point, b: Point) -> bool:
        if not self.bl:
            return True
        key = (a, b) if a <= b else (b, a)
        got = self._seg.get(key)
        if got is None:
            got = self._seg[key] = self._check(a, b)
        return got

    def spans(self, a: Point, b: Point) -> List[List[float]]:
        """The stretches of the line a-b (as distances from a) that pass closer than the clearance to a blocked cell."""
        cell, lim = self.cell, self.clearance - 1e-6
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        steps = max(1, int(math.ceil(d / (cell / 8))))
        out: List[List[float]] = []
        for k in range(steps + 1):
            t = k / steps
            x, y = a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t
            hit = False
            for (i, j) in self.near((int(math.floor(x / cell)), int(math.floor(y / cell)))):
                if math.hypot(max(i * cell - x, 0.0, x - (i + 1) * cell), max(j * cell - y, 0.0, y - (j + 1) * cell)) < lim:
                    hit = True
                    break
            if hit:
                s0, s1 = max(0.0, (k - 1) / steps * d), min(d, (k + 1) / steps * d)
                if out and s0 <= out[-1][1] + 1e-9:
                    out[-1][1] = s1
                else:
                    out.append([s0, s1])
        return out

    def _check(self, a: Point, b: Point) -> bool:
        cell, lim = self.cell, self.clearance - 1e-6
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        steps = max(1, int(math.ceil(d / (cell / 4))))
        for k in range(steps + 1):
            t = k / steps
            x, y = a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t
            for (i, j) in self.near((int(math.floor(x / cell)), int(math.floor(y / cell)))):
                dx = max(i * cell - x, 0.0, x - (i + 1) * cell)
                dy = max(j * cell - y, 0.0, y - (j + 1) * cell)
                if math.hypot(dx, dy) < lim:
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


def theta(start: Cell, goal: Cell, blocked: Set[Cell], n: int, bounds: Tuple[int, int, int, int],
          cell: float, clear: "_Clear") -> Optional[List[Cell]]:
    """Shortest any-angle path over grid intersections (Lazy Theta*): like astar(), but a point's parent is the
    furthest point it can be reached from in a straight clear line, so the path bends only at obstacle corners
    instead of following the grid's 45 degree steps. Returns the bend points, start and goal included."""
    if start == goal:
        return [start]
    i0, j0, i1, j1 = bounds
    free_cache: Dict[Cell, bool] = {}

    def free(v: Cell) -> bool:
        if v not in free_cache:
            free_cache[v] = i0 <= v[0] <= i1 and j0 <= v[1] <= j1 and vertex_free(v, blocked, n)
        return free_cache[v]

    def los(a: Cell, b: Cell) -> bool:
        return clear((a[0] * cell, a[1] * cell), (b[0] * cell, b[1] * cell))

    def dist(a: Cell, b: Cell) -> float:
        return math.hypot(a[0] - b[0], a[1] - b[1])

    def steps(v: Cell) -> Iterable[Cell]:
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                if not di and not dj:
                    continue
                nb = (v[0] + di, v[1] + dj)
                if not free(nb):
                    continue
                if di and dj and not (free((v[0] + di, v[1])) and free((v[0], v[1] + dj))):
                    continue        # never cut a corner
                yield nb

    g: Dict[Cell, float] = {start: 0.0}
    parent: Dict[Cell, Cell] = {start: start}
    openq: List[Tuple[float, float, Cell]] = [(dist(start, goal), 0.0, start)]
    done: Set[Cell] = set()
    while openq:
        _, gc, cur = heapq.heappop(openq)
        if cur in done or gc > g.get(cur, float("inf")) + 1e-9:
            continue
        if cur != start and not los(parent[cur], cur):
            # the straight line that was assumed is not clear: come from the best grid neighbour already settled
            best, bg = None, float("inf")
            for nb in steps(cur):
                if nb in done and g[nb] + dist(nb, cur) < bg:
                    best, bg = nb, g[nb] + dist(nb, cur)
            if best is None:
                continue
            parent[cur], g[cur] = best, bg
        done.add(cur)
        if cur == goal:
            out = [cur]
            while parent[cur] != cur:
                cur = parent[cur]
                out.append(cur)
            return out[::-1]
        if len(done) > ASTAR_MAX_NODES:
            return None
        p = parent[cur]
        for nb in steps(cur):
            if nb in done:
                continue
            ng = g[p] + dist(p, nb)             # assumes parent -> nb is clear; checked when nb is settled
            if ng < g.get(nb, float("inf")) - 1e-9:
                g[nb], parent[nb] = ng, p
                heapq.heappush(openq, (ng + dist(nb, goal), ng, nb))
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


def _pull(points: List[Point], clear: "_Clear") -> List[Point]:
    """String-pull: drop the points a straight, clear line can skip."""
    if len(points) <= 2:
        return points
    out, i = [points[0]], 0
    while i < len(points) - 1:
        j = len(points) - 1
        while j > i + 1 and not clear(points[i], points[j]):
            j -= 1
        out.append(points[j])
        i = j
    return out


def _length(points: Sequence[Point]) -> float:
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))


def _around(a: Point, w: Point, bl: Set[Cell], n: int, cell: float, clear: "_Clear") -> Optional[List[Point]]:
    """The exact shortest path a -> w that bends only on free grid intersections next to a blocked cell: a search
    over straight clear lines between those points. It also takes a gap the grid search will not (a line passing
    between two obstacles with clearance on both sides but no free intersection in the gap). None when there
    are too many points for it, or no such path."""
    fc: Dict[Cell, bool] = {}

    def free(v: Cell) -> bool:
        if v not in fc:
            fc[v] = vertex_free(v, bl, n)
        return fc[v]

    # a shortest path only bends where the obstacles do: at the free intersections around a corner of the
    # region the robot must keep out of (the middle of a long wall is never a bend)
    ring: Set[Cell] = set()
    for (ci, cj) in bl:
        for i in range(ci - n + 1, ci + n + 1):
            for j in range(cj - n + 1, cj + n + 1):       # the intersections this cell makes unusable
                if not any(free((i + di, j)) and free((i, j + dj)) for di in (-1, 1) for dj in (-1, 1)):
                    continue
                for a_ in (i - 1, i, i + 1):
                    for b_ in (j - 1, j, j + 1):
                        if free((a_, b_)):
                            ring.add((a_, b_))
        if len(ring) > VIS_MAX_NODES:
            return None
    nodes: List[Point] = [a, w] + [(v[0] * cell, v[1] * cell) for v in sorted(ring)]

    def d(p: int, q: int) -> float:
        return math.hypot(nodes[p][0] - nodes[q][0], nodes[p][1] - nodes[q][1])

    # lazy: a line is only checked when it is about to be used, cheapest candidate first
    openq: List[Tuple[float, float, int, int]] = [(d(0, 1), 0.0, 0, -1)]
    parent: Dict[int, int] = {}
    checks = 0
    while openq:
        _, g, v, u = heapq.heappop(openq)
        if v in parent:
            continue
        if u >= 0:
            checks += 1
            if checks > 4000:
                return None
            if not clear(nodes[u], nodes[v]):
                continue
        parent[v] = u
        if v == 1:
            out = [nodes[1]]
            while parent[v] >= 0:
                v = parent[v]
                out.append(nodes[v])
            return out[::-1]
        for q in range(1, len(nodes)):
            if q not in parent:
                ng = g + d(v, q)
                heapq.heappush(openq, (ng + d(q, 1), ng, q, v))
    return None


def _shortest(a: Point, w: Point, sv: Cell, bl: Set[Cell], n: int, bounds: Tuple[int, int, int, int],
              cell: float, clear: "_Clear") -> Optional[List[Point]]:
    """The shortest way from a (not on the grid; sv = the free intersection next to it) to waypoint w."""
    gv = vertex_of(w, cell)
    best = _around(a, w, bl, n, cell, clear)
    if best is not None:
        return best
    for cells in (theta(sv, gv, bl, n, bounds, cell, clear), astar(sv, gv, bl, n, bounds)):
        if cells is None:
            continue
        seg = [a] + [(c[0] * cell, c[1] * cell) for c in cells]
        if math.hypot(seg[-1][0] - w[0], seg[-1][1] - w[1]) < 1e-6:
            seg[-1] = w
        else:
            seg.append(w)               # w is not on the grid (a point on the drawn line): the last step is its own
        for cand in (_pull(seg, clear), _pull(seg[::-1], clear)[::-1]):
            # every step must be clear, but for the first one out of a spot that is itself too close to a block
            if not all(clear(p, q) for p, q in zip(cand[1 if not clear(a, a) else 0:], cand[2 if not clear(a, a) else 1:])):
                continue
            if best is None or _length(cand) < _length(best) - 1e-9:
                best = cand
    return best


def _evade(cur: Point, a: Point, w: Point, end: Point, bl: Set[Cell], n: int, bounds: Tuple[int, int, int, int],
           cell: float, clear: "_Clear") -> Optional[List[Point]]:
    """cur -> end keeping to the drawn line a-w wherever it is clear: the robot leaves the line STANDOFF_M before
    each blocked stretch, takes the shortest way round, and is back on the line STANDOFF_M after it.
    Normally cur = a and end = w. `cur` off the line (the robot stands beside it, e.g. next to a blocked
    waypoint): it first comes onto the line. `end` off the line (the waypoint itself is blocked and `end` is the
    free spot beside it): it leaves the line before the block and goes to `end`."""
    d = math.hypot(w[0] - a[0], w[1] - a[1])
    if d < 1e-6:
        return None
    ux, uy = (w[0] - a[0]) / d, (w[1] - a[1]) / d
    spans = clear.spans(a, w)
    if math.hypot(cur[0] - a[0], cur[1] - a[1]) > ON_PATH_M:
        spans = [[0.0, 0.0]] + spans
    if math.hypot(end[0] - w[0], end[1] - w[1]) > ON_PATH_M:
        spans = spans + [[d, d]]
    merged: List[List[float]] = []
    for s0, s1 in spans:
        if merged and s0 - merged[-1][1] < 2 * STANDOFF_M + 0.1:
            merged[-1][1] = max(merged[-1][1], s1)   # too close together to get back on the line in between
        else:
            merged.append([s0, s1])
    out: List[Point] = [cur]
    for s0, s1 in merged:
        lo, hi = s0 - STANDOFF_M, s1 + STANDOFF_M
        leave = out[-1] if lo < 0.1 or math.hypot(a[0] + ux * lo - out[-1][0], a[1] + uy * lo - out[-1][1]) < 0.1 \
            else (a[0] + ux * lo, a[1] + uy * lo)
        back = end if hi > d - 0.1 else (a[0] + ux * hi, a[1] + uy * hi)
        if leave == back:
            continue
        if clear(leave, back):
            part: Optional[List[Point]] = [leave, back]
        else:
            sv = _nearest_free(vertex_of(leave, cell), bl, n)
            part = _shortest(leave, back, sv, bl, n, bounds, cell, clear) if sv is not None else None
        if part is None:
            return None
        if leave != out[-1]:
            out.append(leave)
        out += part[1:]
    if out[-1] != end:
        out.append(end)
    return out


def box_cells(boxes: Iterable[Dict[str, Any]], cell: float) -> Set[Cell]:
    """Grid cells covered by obstacles given in metres: {x, y} = centre, {w, h} = size along x and y
    (default: one grid square). This is how a sensed object (camera, range sensor) lands on the map."""
    out: Set[Cell] = set()
    e = 1e-6
    for b in boxes:
        try:
            x, y = float(b["x"]), float(b["y"])
            w, h = abs(float(b.get("w") or cell)), abs(float(b.get("h") or cell))
        except (KeyError, TypeError, ValueError):
            continue
        if not all(map(math.isfinite, (x, y, w, h))) or w > 20 or h > 20:
            continue
        for i in range(int(math.floor((x - w / 2 + e) / cell)), int(math.floor((x + w / 2 - e) / cell)) + 1):
            for j in range(int(math.floor((y - h / 2 + e) / cell)), int(math.floor((y + h / 2 - e) / cell)) + 1):
                out.add((i, j))
                if len(out) >= MAX_BLOCKED:
                    return out
    return out


def route(start: Point, waypoints: Sequence[Sequence[float]], blocked: Iterable[Sequence[int]] = (),
          cell: float = 0.25, clearance: float = 0.1, first: int = 0, rejoin: bool = False,
          notes: Optional[List[Dict[str, Any]]] = None,
          line_from: Optional[Sequence[float]] = None) -> Tuple[List[Point], List[int]]:
    """The polyline from `start` through every waypoint, the shortest way around blocked cells.

    Returns (points, marks): points[0] is the start, marks[k] is the index in points of waypoint k.
    `first` = how many waypoints came before these (a path being re-planned part-way), so messages name the
    right one. `rejoin`: False = the shortest way from waypoint to waypoint; True = keep to the straight line
    between them and only leave it to get round an obstacle, coming back onto the line behind it (_evade);
    `line_from` = where the drawn line to the first waypoint starts when that is not `start` (re-planning).

    A waypoint that sits against a blocked cell, or cannot be reached:
      notes is None   raises PathError
      notes = []      the route still goes through everything else. A blocked waypoint is passed at the nearest
                      free grid intersection (note {"waypoint", "at", "off_m"}); one with no way to it is left
                      out (note {"waypoint", "skipped": reason}, marks[k] = -1)."""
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
    clear = _Clear(bl, cell, clearance)
    vs = [vertex_of(p, cell) for p in pts + wps]
    for c in bl:
        vs += [c, (c[0] + 1, c[1] + 1)]
    pad = 6 + n
    bounds = (min(v[0] for v in vs) - pad, min(v[1] for v in vs) - pad,
              max(v[0] for v in vs) + pad, max(v[1] for v in vs) + pad)
    if notes is None:
        for k, w in enumerate(wps):
            if not vertex_free(vertex_of(w, cell), bl, n):
                raise PathError(f"waypoint {first + k + 1} is too close to a blocked cell")

    def way(cur: Point, anchor: Point, w: Point, end: Point) -> Optional[List[Point]]:
        """cur -> end, where anchor -> w is the line as drawn."""
        if cur == anchor and end == w and clear(cur, end):
            return [cur, end]
        seg = _evade(cur, anchor, w, end, bl, n, bounds, cell, clear) if rejoin else None
        if seg is None and clear(cur, end):
            seg = [cur, end]
        if seg is None:
            sv = _nearest_free(vertex_of(cur, cell), bl, n)
            seg = _shortest(cur, end, sv, bl, n, bounds, cell, clear) if sv is not None else None
        return seg

    cur = anchor = pts[0]
    if line_from is not None and wps:        # the robot stands part-way along (or beside) the line to wps[0]
        ax, ay = float(line_from[0]), float(line_from[1])
        dx, dy = wps[0][0] - ax, wps[0][1] - ay
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 < 1e-9 else max(0.0, min(1.0, ((cur[0] - ax) * dx + (cur[1] - ay) * dy) / L2))
        proj = (ax + dx * t, ay + dy * t)
        if math.hypot(proj[0] - cur[0], proj[1] - cur[1]) > ON_PATH_M:
            anchor = proj
    if _nearest_free(vertex_of(cur, cell), bl, n) is None and not all(clear(cur, w) for w in wps[:1]):
        raise PathError("the robot is boxed in by blocked cells")
    for k, w in enumerate(wps):
        num = first + k + 1
        seg: Optional[List[Point]] = None
        if vertex_free(vertex_of(w, cell), bl, n):
            seg = way(cur, anchor, w, w)
            if seg is None and notes is None:
                raise PathError(f"no way through to waypoint {num}")
            if seg is None:
                notes.append({"waypoint": num, "skipped": "no way through to it"})
        else:
            # the waypoint is against a block: the nearest free intersections, closest to the waypoint first
            gv = vertex_of(w, cell)
            cands = sorted(((gv[0] + di) * cell, (gv[1] + dj) * cell) for di in range(-4, 5) for dj in range(-4, 5)
                           if vertex_free((gv[0] + di, gv[1] + dj), bl, n))
            cands.sort(key=lambda c: (round(math.hypot(c[0] - w[0], c[1] - w[1]), 6),
                                      math.hypot(c[0] - cur[0], c[1] - cur[1])))
            for c in cands[:8]:
                seg = way(cur, anchor, w, c)
                if seg is not None:
                    notes.append({"waypoint": num, "at": [round(c[0], 4), round(c[1], 4)],
                                  "off_m": round(math.hypot(c[0] - w[0], c[1] - w[1]), 3)})
                    break
            if seg is None:
                notes.append({"waypoint": num, "skipped": "blocked, with no free spot beside it"})
        if seg is None:
            marks.append(-1)
        else:
            pts += seg[1:]
            marks.append(len(pts) - 1)
            cur = seg[-1]
        anchor = w
    return pts, marks


# ---------------------------------------------------------------- legs
def legs(pose: Tuple[float, float, float], points: Sequence[Point], geom: Geometry,
         marks: Sequence[int] = (), first: int = 0) -> Tuple[List[Dict[str, Any]], Dict[str, Any]]:
    """Turn-then-drive legs along points (points[0] = where the robot is), with the wheel turns of each.
    `first` = waypoints already reached (re-planning): the legs' `waypoint` numbers carry on from there."""
    x, y, h = pose
    out: List[Dict[str, Any]] = []
    dist = turns = spin = turn_sum = est = 0.0
    wp_at = {idx: first + k + 1 for k, idx in enumerate(marks)}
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


def _off_segment(p: Sequence[float], a: Sequence[float], b: Sequence[float]) -> float:
    dx, dy = b[0] - a[0], b[1] - a[1]
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2))
    return math.hypot(p[0] - (a[0] + dx * t), p[1] - (a[1] + dy * t))


def mark_diversions(legs_: List[Dict[str, Any]], true_route: Sequence[Sequence[float]]) -> List[Dict[str, Any]]:
    """Split the legs into the path as drawn and the diversions round obstacles.

    `true_route` = the drawn path: start, every waypoint (and the start again for a loop), joined by straight
    lines. A leg whose two ends lie on one of those lines is on the path; every other leg is a diversion and
    gets `divert` = True. Returns one entry per diversion (a run of such legs):
      from / to    where the robot leaves the drawn path, and where it is back on it
      points       the line it drives in between;  legs = [first, last] leg numbers (`n`)
      distance_m   the diversion;  direct_m = the same stretch along the drawn path;  extra_m = the difference
      skipped      that stretch of the drawn path (from, any waypoints passed, to)"""
    segs = [(true_route[i], true_route[i + 1]) for i in range(len(true_route) - 1)]

    def on_path(lg: Dict[str, Any]) -> bool:
        return any(_off_segment(lg["from"], a, b) <= ON_PATH_M and _off_segment(lg["to"], a, b) <= ON_PATH_M
                   for a, b in segs)

    def along(p: Sequence[float]) -> float:
        """Distance from the start of the drawn path to the point on it nearest p."""
        best, at, run = float("inf"), 0.0, 0.0
        for a, b in segs:
            dx, dy = b[0] - a[0], b[1] - a[1]
            L = math.hypot(dx, dy)
            t = 0.0 if L < 1e-9 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (L * L)))
            off = math.hypot(p[0] - (a[0] + dx * t), p[1] - (a[1] + dy * t))
            if off < best - 1e-6:
                best, at = off, run + L * t
            run += L
        return at

    out: List[Dict[str, Any]] = []
    cur: Optional[Dict[str, Any]] = None
    for lg in legs_:
        lg["divert"] = not on_path(lg)
        if not lg["divert"]:
            cur = None
            continue
        if cur is None:
            cur = {"from": list(lg["from"]), "points": [list(lg["from"])], "legs": [lg["n"], lg["n"]], "distance_m": 0.0}
            out.append(cur)
        cur["to"] = list(lg["to"])
        cur["points"].append(list(lg["to"]))
        cur["legs"][1] = lg["n"]
        cur["distance_m"] += lg["distance_m"]
    for d in out:
        direct = abs(along(d["to"]) - along(d["from"]))
        d["distance_m"] = round(d["distance_m"], 3)
        d["direct_m"] = round(direct, 3)
        d["extra_m"] = round(max(0.0, d["distance_m"] - direct), 3)
        d["rejoins"] = any(_off_segment(d["to"], a, b) <= ON_PATH_M for a, b in segs)   # False: it ends beside a blocked waypoint
        lo, hi = sorted((along(d["from"]), along(d["to"])))
        mid, run = [], 0.0                       # the drawn path between the two points: what the diversion skips
        for a, b in segs:
            if lo + 1e-6 < run < hi - 1e-6:
                mid.append(list(a))
            run += math.hypot(b[0] - a[0], b[1] - a[1])
        if along(d["from"]) > along(d["to"]):
            mid.reverse()
        d["skipped"] = [d["from"]] + mid + [d["to"]]
    return out


def plan(pose: Tuple[float, float, float], waypoints: Sequence[Sequence[float]],
         blocked: Iterable[Sequence[int]], cell: float, geom: Geometry, loop: bool = False,
         first: int = 0, home: Optional[Sequence[float]] = None, rejoin: bool = False,
         prev: Optional[Sequence[float]] = None) -> Dict[str, Any]:
    """Everything the map shows and the follower drives. Never raises: `error` says why there is no route.

    Re-planning a path part-way (the blocked cells changed while the robot drives it): `waypoints` = the ones
    not reached yet, `first` = how many were reached, `home` = where a looped path started (it still ends there).
    `prev` = the point of the drawn path before the first of these waypoints (so the robot rejoins that line).
    A waypoint against a block does not break the route: `adjusted` = [{waypoint, at, off_m}] says where the robot
    passes it instead, `skipped_waypoints` which ones it cannot get to at all, `warnings` the same in words.
    `rejoin`: see route(). `true_route` is the path as drawn, `diversions` where the route leaves it (mark_diversions)."""
    cell = float(cell) if cell else 0.25
    wps = [list(snap(w, cell)) for w in (waypoints or [])][:MAX_WAYPOINTS]
    bl = [[int(c[0]), int(c[1])] for c in (blocked or [])][:MAX_BLOCKED]
    out: Dict[str, Any] = {"ok": False, "cell": cell, "waypoints": wps, "blocked": bl, "loop": bool(loop), "rejoin": bool(rejoin),
                           "start": [round(pose[0], 4), round(pose[1], 4), round(math.degrees(pose[2]), 1)],
                           "route": [], "marks": [], "legs": [], "totals": None, "geometry": geom.message(),
                           "true_route": [], "diversions": [], "adjusted": [], "skipped_waypoints": [],
                           "warnings": [], "error": None}
    back = [[float(home[0]), float(home[1])] if home is not None else [pose[0], pose[1]]] if loop else []
    if not wps and not (back and home is not None):
        out["error"] = "no waypoints"
        return out
    notes: List[Dict[str, Any]] = []
    try:
        pts, marks = route((pose[0], pose[1]), wps + back, bl, cell, geom.clearance_m(), first, rejoin, notes, prev)
    except PathError as e:
        out["error"] = str(e)
        return out
    home_n = first + len(wps) + 1 if back else -1
    for nt in notes:
        what = "the start" if nt["waypoint"] == home_n else f"waypoint {nt['waypoint']}"
        if "skipped" in nt:
            out["skipped_waypoints"].append(nt["waypoint"])
            out["warnings"].append(f"{what} is left out: {nt['skipped']}")
        else:
            out["adjusted"].append(nt)
            out["warnings"].append(f"{what} is blocked: the robot goes to the free spot {nt['off_m'] * 100:.0f} cm beside it")
    if wps and all(m < 0 for m in marks[:len(wps)]):
        out["error"] = "no waypoint can be reached: " + "; ".join(out["warnings"])
        return out
    lg, totals = legs(pose, pts, geom, marks[:len(wps)], first)
    true = [[round(pose[0], 4), round(pose[1], 4)]] + [[round(w[0], 4), round(w[1], 4)] for w in wps + back]
    div = mark_diversions(lg, true)
    totals["diversions"] = len(div)
    totals["extra_m"] = round(sum(d["extra_m"] for d in div), 3)
    out.update(true_route=true, diversions=div)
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
                "loop": bool(msg.get("loop")), "rejoin": msg.get("rejoin") is not False, "saved_at": time.time()}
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
