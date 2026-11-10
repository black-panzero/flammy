"""Setup page backend (W4): robot setup skills, their `needs:` rules, live skill runs, and automatic step checks.

Manifest (robots/<id>/robot.yaml):

    skills:                                   # SKILL ids 64-127 = setup / maintenance (PROTOCOL.md "Setup skills")
      servo_scan: {id: 65, arg?: 0, title, description, needs: [disarmed|armed|lifted], timeout_s?: 30}
    workspace:
      setup:
        - {id: scan, title: ..., action: skill.servo_scan, check: "servo_scan.pass"}

A skill run sends SKILL(id, 1, arg) and collects the robot's LOG lines until the finish line
`skill <name> done PASS|FAIL <summary>` (or an ACK refusal, or the timeout). Checks are tiny safe expressions
over live telemetry, parsed here by hand (no eval): see `compile_check`.
"""
from __future__ import annotations

import re
import time
from typing import Any, Dict, Iterable, List, Optional, Set, Tuple

SETUP_SKILL_IDS = range(64, 128)
NEEDS = ("disarmed", "armed", "lifted")
DEFAULT_TIMEOUT_S = 30.0
MAX_LINES = 200
ARMED_STATES = ("balancing", "active", "armed_wait", "getting_up", "lowering", "wheels_test")
DONE_RE = re.compile(r"^skill (\w+) done (PASS|FAIL)\b\s*(.*)$")
KV_RE = re.compile(r"(\w+)=(\S+)")
ACK_REASONS = {1: "refused by the robot", 2: "bad payload", 3: "not the owner (another client controls the robot)",
               4: "the robot firmware does not know this skill (update the firmware)"}


# ====================================================================== skills table
def skill_specs(manifest: Dict[str, Any]) -> Dict[str, Dict[str, Any]]:
    """Manifest `skills:` -> {name: {name, id, arg, title, description, needs, timeout_s}} (bad rows skipped)."""
    out: Dict[str, Dict[str, Any]] = {}
    for name, s in (manifest.get("skills") or {}).items():
        if not isinstance(s, dict):
            continue
        try:
            sid = int(s["id"])
        except (KeyError, TypeError, ValueError):
            continue
        if not 0 < sid < 256:
            continue
        needs = [str(n) for n in s.get("needs") or [] if str(n) in NEEDS]
        spec = {"name": str(name), "id": sid, "arg": int(s.get("arg") or 0),
                "title": str(s.get("title", name)), "description": str(s.get("description", "")),
                "needs": needs, "timeout_s": float(s.get("timeout_s") or DEFAULT_TIMEOUT_S)}
        if s.get("expect") is not None:
            spec["expect"] = int(s["expect"])
        ranges = s.get("ranges")
        if isinstance(ranges, dict):
            spec["ranges"] = {str(k): [float(v[0]), float(v[1])] for k, v in ranges.items()
                              if isinstance(v, (list, tuple)) and len(v) == 2}
        out[str(name)] = spec
    return out


def check_needs(spec: Dict[str, Any], state: Optional[Dict[str, Any]], connected: bool,
                confirm: bool) -> Optional[Tuple[str, bool]]:
    """None when the skill may start, else (reason, needs_confirm). `lifted` is the operator's word for it:
    the UI asks and resends with confirm=true."""
    if not connected or not state:
        return "No robot connected: start the sim or connect to the robot first", False
    st = str(state.get("state_name") or "")
    needs = spec.get("needs") or []
    if "disarmed" in needs:
        if st == "estop":
            return "E-stop is latched: arm and disarm once to clear it", False
        if st == "calibrating":
            return "The IMU is calibrating: wait for it to finish", False
        if st != "idle":
            return f"Disarm first (robot is {st or 'unknown'})", False
    if "armed" in needs and st not in ARMED_STATES:
        return f"Arm the robot first (robot is {st or 'unknown'})", False
    if "lifted" in needs and not confirm:
        return "Lift the robot onto a stand so the wheels / legs are off the ground, then confirm", True
    return None


VERDICT_OK = ("ok", "PASS")
VERDICT_BAD = ("FAIL",)


def parse_kv(line: str) -> Dict[str, Any]:
    """One skill item line `<label> key=value ... <ok|PASS|FAIL> [- note]` ->
    {label, kind (first word), key: value (numbers converted), verdict, note}."""
    main, _, note = str(line).partition(" - ")
    words = main.split()
    out: Dict[str, Any] = {}
    label = []
    for w in words:
        if "=" in w:
            break
        label.append(w)
    verdict = words[-1] if words and words[-1] in VERDICT_OK + VERDICT_BAD else None
    if verdict and label and label[-1] == verdict:
        label = label[:-1]
    out["label"] = " ".join(label)
    out["kind"] = label[0] if label else ""
    for k, v in KV_RE.findall(main):
        try:
            out[k] = int(v) if re.fullmatch(r"[+-]?\d+", v) else float(v)
        except ValueError:
            out[k] = v
    if verdict:
        out["verdict"] = verdict
    if note.strip():
        out["note"] = note.strip()
    return out


class SkillRun:
    """One running setup skill: its LOG lines and how it ended (status running|done|failed|refused)."""

    def __init__(self, robot: str, spec: Dict[str, Any], step: Optional[str], link: str) -> None:
        self.robot, self.spec, self.step, self.link = robot, spec, step, link
        self.name = spec["name"]
        self.action = f"skill.{self.name}"
        self.started = time.monotonic()
        self.started_at = time.time()
        self.lines: List[str] = []
        self.items: List[Dict[str, Any]] = []
        self.status = "running"
        self.result: Optional[Dict[str, Any]] = None
        self.ack_failed_at: Optional[float] = None
        self.ack_status: Optional[int] = None
        self.context = "setup"  # "setup" (Setup page, real robot) | "sim" (Simulate & Train, same process on the sim)

    @property
    def finished(self) -> bool:
        return self.status != "running"

    def feed(self, text: str) -> bool:
        """A robot LOG line while running. True when it was the finish line."""
        if self.finished:
            return False
        text = str(text).strip()
        if text.startswith(f"skill {self.name} start"):
            return False
        if len(self.lines) < MAX_LINES:
            self.lines.append(text)
        m = DONE_RE.match(text)
        if m and m.group(1) == self.name:
            self._finish("done" if m.group(2) == "PASS" else "failed", m.group(2) == "PASS", m.group(3))
            return True
        if not text.startswith("skill "):
            kv = parse_kv(text)
            if "verdict" in kv and len(kv) > 3:   # an item row: label, kind, >= 1 key=value, verdict
                self.items.append(kv)
        return False

    def ack(self, status: int) -> None:
        if status != 0 and not self.finished:
            self.ack_status, self.ack_failed_at = status, time.monotonic()

    def settle(self, grace_s: float = 0.4) -> bool:
        """Finish a refused run once the refusal's LOG lines had time to arrive. True when it finished now."""
        if self.finished or self.ack_failed_at is None or time.monotonic() - self.ack_failed_at < grace_s:
            return False
        why = ACK_REASONS.get(self.ack_status or 1, f"ACK {self.ack_status}")
        detail = next((ln for ln in reversed(self.lines) if not ln.startswith("skill ")), None) or \
            next((ln for ln in reversed(self.lines)), None)
        self._finish("refused", False, detail or why, reason=why)
        return True

    def timeout(self) -> bool:
        if self.finished or time.monotonic() - self.started < self.spec.get("timeout_s", DEFAULT_TIMEOUT_S):
            return False
        self._finish("failed", False, f"no finish line from the robot in {self.spec['timeout_s']:.0f} s",
                     reason="timeout")
        return True

    def abort(self, reason: str) -> None:
        if not self.finished:
            self._finish("failed", False, reason, reason=reason)

    def _finish(self, status: str, ok: bool, summary: str, reason: Optional[str] = None) -> None:
        self.status = status
        passed = sum(1 for it in self.items if it.get("verdict") in VERDICT_OK)
        self.result = {"pass": bool(ok), "summary": summary.strip(), "items": self.items,
                       "passed": passed, "failed": len(self.items) - passed,
                       "duration_s": round(time.monotonic() - self.started, 2), "link": self.link,
                       "t": time.strftime("%Y-%m-%dT%H:%M:%S"), "t_unix": round(time.time(), 1)}
        if reason:
            self.result["reason"] = reason

    def message(self) -> Dict[str, Any]:
        m: Dict[str, Any] = {"type": "setup_action", "robot": self.robot, "step": self.step, "action": self.action,
                             "skill": self.name, "status": self.status, "lines": list(self.lines),
                             "context": self.context}
        if self.result is not None:
            m["result"] = {**self.result, **({"total": self.spec["expect"]} if "expect" in self.spec else {})}
            if self.result.get("reason"):
                m["reason"] = self.result["reason"]
        else:
            passed = sum(1 for it in self.items if it.get("verdict") in VERDICT_OK)
            m["result"] = {"total": self.spec.get("expect"), "passed": passed, "failed": len(self.items) - passed,
                           "items": self.items}
        return m


def action_message(robot: str, action: str, status: str, step: Optional[str] = None, lines: Iterable[str] = (),
                   reason: Optional[str] = None, **extra: Any) -> Dict[str, Any]:
    m = {"type": "setup_action", "robot": robot, "step": step, "action": action, "status": status,
         "lines": list(lines)}
    if reason:
        m["reason"] = reason
    m.update(extra)
    return m


# ====================================================================== check expressions
class CheckError(ValueError):
    """The expression is not valid (syntax, a name that is not whitelisted, attribute access, a call...)."""


class Unknown(Exception):
    """A name the expression needs has no live value yet."""


STATE_NAMES = {
    # STATE (protocol.to_dict) + renames: state = state_name, faults = fault_names
    "t_ms", "pitch_deg", "pitch_rate_dps", "yaw_rate_dps", "v_left", "v_right", "x_mm", "y_mm", "heading_deg",
    "vbat_mv", "state", "faults", "owner", "cmd_v", "cmd_w", "loop_us", "rx_hz",
    # IMU relay
    "roll", "accel_trust", "ax", "ay", "az", "gx", "gy", "gz",
    # link / studio
    "link", "connected", "sim_running",
}
SKILL_FIELDS = ("pass", "done", "age_s")
_KEYWORDS = {"and", "or", "not", "in", "true", "false", "none", "True", "False", "None"}
_TOKEN_RE = re.compile(r"""\s*(?:
    (?P<num>\d+\.\d*|\.\d+|\d+)(?P<numtail>[A-Za-z_]?) |
    (?P<str>'[^'\\]*'|"[^"\\]*") |
    (?P<name>[A-Za-z_][A-Za-z0-9_]*(?:\.[A-Za-z_][A-Za-z0-9_]*)*) |
    (?P<op>==|!=|<=|>=|<|>|\(|\)|\[|\]|,|\+|-|\*|/) |
    (?P<bad>\S)
)""", re.X)
MAX_EXPR_LEN = 300


def allowed_names(skills: Iterable[str] = (), params: Iterable[str] = ()) -> Set[str]:
    out = set(STATE_NAMES)
    out |= {f"{s}.{f}" for s in skills for f in SKILL_FIELDS}
    out |= {f"param.{p}" for p in params}
    return out


def _tokens(expr: str) -> List[Tuple[str, Any]]:
    if len(expr) > MAX_EXPR_LEN:
        raise CheckError(f"check longer than {MAX_EXPR_LEN} characters")
    out: List[Tuple[str, Any]] = []
    pos = 0
    expr = expr.rstrip()
    while pos < len(expr):
        m = _TOKEN_RE.match(expr, pos)
        if not m or m.end() == pos:
            raise CheckError(f"cannot read the check at {expr[pos:pos + 10]!r}")
        pos = m.end()
        if m.group("bad"):
            raise CheckError(f"character {m.group('bad')!r} is not allowed in a check")
        if m.group("num") is not None:
            if m.group("numtail"):
                raise CheckError(f"bad number near {m.group(0).strip()!r}")
            n = m.group("num")
            out.append(("lit", float(n) if "." in n else int(n)))
        elif m.group("str") is not None:
            out.append(("lit", m.group("str")[1:-1]))
        elif m.group("name") is not None:
            name = m.group("name")
            parts = name.split(".")
            if any(p.startswith("_") for p in parts):
                raise CheckError(f"names starting with '_' are not allowed ({name!r})")
            if len(parts) > 2:
                raise CheckError(f"attribute access is not allowed ({name!r})")
            low = name.lower()
            if low in ("true", "false", "none") and name in _KEYWORDS:
                out.append(("lit", {"true": True, "false": False, "none": None}[low]))
            elif name in ("and", "or", "not", "in"):
                out.append(("kw", name))
            else:
                out.append(("name", name))
        else:
            out.append(("op", m.group("op")))
    return out


class _Parser:
    def __init__(self, toks: List[Tuple[str, Any]], names: Optional[Set[str]]) -> None:
        self.t, self.i, self.names = toks, 0, names

    def peek(self, k: int = 0) -> Tuple[str, Any]:
        return self.t[self.i + k] if self.i + k < len(self.t) else ("end", None)

    def take(self) -> Tuple[str, Any]:
        tok = self.peek()
        self.i += 1
        return tok

    def expect(self, kind: str, val: Any) -> None:
        tok = self.take()
        if tok != (kind, val):
            raise CheckError(f"expected {val!r}, got {tok[1]!r}")

    def parse(self) -> tuple:
        if not self.t:
            raise CheckError("empty check")
        node = self.or_()
        if self.peek()[0] != "end":
            raise CheckError(f"unexpected {self.peek()[1]!r}")
        return node

    def or_(self) -> tuple:
        node = self.and_()
        while self.peek() == ("kw", "or"):
            self.take()
            node = ("or", node, self.and_())
        return node

    def and_(self) -> tuple:
        node = self.not_()
        while self.peek() == ("kw", "and"):
            self.take()
            node = ("and", node, self.not_())
        return node

    def not_(self) -> tuple:
        if self.peek() == ("kw", "not"):
            self.take()
            return ("not", self.not_())
        return self.cmp()

    def cmp(self) -> tuple:
        left = self.sum()
        ops: List[str] = []
        rights: List[tuple] = []
        while True:
            tok = self.peek()
            if tok[0] == "op" and tok[1] in ("==", "!=", "<", "<=", ">", ">="):
                self.take()
                ops.append(tok[1])
            elif tok == ("kw", "in"):
                self.take()
                ops.append("in")
            elif tok == ("kw", "not") and self.peek(1) == ("kw", "in"):
                self.take()
                self.take()
                ops.append("not in")
            else:
                break
            rights.append(self.sum())
        return ("cmp", left, ops, rights) if ops else left

    def sum(self) -> tuple:
        node = self.prod()
        while self.peek()[0] == "op" and self.peek()[1] in ("+", "-"):
            node = ("bin", self.take()[1], node, self.prod())
        return node

    def prod(self) -> tuple:
        node = self.unary()
        while self.peek()[0] == "op" and self.peek()[1] in ("*", "/"):
            node = ("bin", self.take()[1], node, self.unary())
        return node

    def unary(self) -> tuple:
        if self.peek() == ("op", "-"):
            self.take()
            return ("neg", self.unary())
        return self.atom()

    def atom(self) -> tuple:
        kind, val = self.take()
        if kind == "lit":
            return ("lit", val)
        if kind == "name":
            if self.peek() == ("op", "("):
                raise CheckError(f"calls are not allowed ({val}(...))")
            if self.peek() == ("op", "["):
                raise CheckError(f"indexing is not allowed ({val}[...])")
            if self.names is not None and val not in self.names:
                if "." in val and val.split(".", 1)[0] in STATE_NAMES:
                    raise CheckError(f"attribute access is not allowed ({val!r})")
                raise CheckError(f"unknown name {val!r}")
            return ("name", val)
        if (kind, val) == ("op", "("):
            node = self.or_()
            self.expect("op", ")")
            return node
        if (kind, val) == ("op", "["):
            items: List[tuple] = []
            while self.peek() != ("op", "]"):
                items.append(self.sum())
                if self.peek() == ("op", ","):
                    self.take()
                elif self.peek() != ("op", "]"):
                    raise CheckError("expected ',' or ']' in a list")
            self.take()
            return ("list", items)
        raise CheckError(f"unexpected {val!r}" if kind != "end" else "check ends too early")


def compile_check(expr: str, names: Optional[Set[str]] = None) -> tuple:
    """Parse a check into a small tuple tree. Allowed: literals (numbers, 'strings', true/false/none, [lists]),
    whitelisted names (`names`, None = any plain/dotted name), and / or / not, == != < <= > >= in, not in,
    + - * /, parentheses. Rejected: calls, indexing, attribute access beyond the whitelisted `skill.field` /
    `param.name` names, names starting with '_', anything else. Raises CheckError."""
    if not isinstance(expr, str):
        raise CheckError("check must be a string")
    return _Parser(_tokens(expr), names).parse()


_CMP = {"==": lambda a, b: a == b, "!=": lambda a, b: a != b, "<": lambda a, b: a < b, "<=": lambda a, b: a <= b,
        ">": lambda a, b: a > b, ">=": lambda a, b: a >= b, "in": lambda a, b: a in b,
        "not in": lambda a, b: a not in b}


def evaluate(node: tuple, ns: Dict[str, Any]) -> Any:
    op = node[0]
    if op == "lit":
        return node[1]
    if op == "name":
        if node[1] not in ns or ns[node[1]] is None:
            raise Unknown(node[1])
        return ns[node[1]]
    if op == "list":
        return [evaluate(n, ns) for n in node[1]]
    if op == "not":
        return not evaluate(node[1], ns)
    if op == "and":
        return evaluate(node[1], ns) and evaluate(node[2], ns)
    if op == "or":
        return evaluate(node[1], ns) or evaluate(node[2], ns)
    if op == "neg":
        return -evaluate(node[1], ns)
    if op == "bin":
        a, b = evaluate(node[2], ns), evaluate(node[3], ns)
        if node[1] == "/" and b == 0:
            raise Unknown("division by zero")
        return {"+": lambda: a + b, "-": lambda: a - b, "*": lambda: a * b, "/": lambda: a / b}[node[1]]()
    if op == "cmp":
        left = evaluate(node[1], ns)
        for o, rn in zip(node[2], node[3]):
            right = evaluate(rn, ns)
            if not _CMP[o](left, right):
                return False
            left = right
        return True
    raise CheckError(f"bad node {op!r}")


def run_check(expr: str, ns: Dict[str, Any], names: Optional[Set[str]] = None) -> Tuple[str, Optional[str]]:
    """-> (check_status "pass" | "fail" | "unknown", error or None)."""
    try:
        tree = compile_check(expr, names)
    except CheckError as e:
        return "unknown", str(e)
    try:
        return ("pass" if evaluate(tree, ns) else "fail"), None
    except Unknown:
        return "unknown", None
    except (TypeError, ValueError) as e:
        return "unknown", f"{type(e).__name__}: {e}"


def namespace(state: Optional[Dict[str, Any]], imu: Optional[Dict[str, Any]], link: str, connected: bool,
              sim_running: bool, skill_results: Dict[str, Dict[str, Any]], params: Dict[str, Any]) -> Dict[str, Any]:
    """Values for check expressions. Missing telemetry stays out (-> check_status unknown)."""
    ns: Dict[str, Any] = {"link": link if connected else "none", "connected": bool(connected),
                          "sim_running": bool(sim_running)}
    if state:
        for k, v in state.items():
            if k in STATE_NAMES and isinstance(v, (int, float, str, bool)):
                ns[k] = v
        ns["state"] = state.get("state_name")
        ns["faults"] = list(state.get("fault_names") or [])
    if imu:
        for k in ("roll", "accel_trust", "ax", "ay", "az", "gx", "gy", "gz"):
            if isinstance(imu.get(k), (int, float)):
                ns[k] = imu[k]
    now = time.time()
    for name, r in (skill_results or {}).items():
        if not isinstance(r, dict):
            continue
        ns[f"{name}.pass"] = bool(r.get("pass"))
        ns[f"{name}.done"] = True
        if isinstance(r.get("t_unix"), (int, float)):
            ns[f"{name}.age_s"] = round(now - r["t_unix"], 1)
    for k, v in (params or {}).items():
        ns[f"param.{k}"] = v
    return ns
