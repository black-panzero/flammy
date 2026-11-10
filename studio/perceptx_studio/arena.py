"""Training arena: stream a MuJoCo episode loop of a skill / training-job policy on a terrain to the Studio UI.

docs/FLAMY_SKILLS_PLAN.md §3.5, studio/web/js/components/arena_view.js + views/arena.js. Self-contained: the
server only forwards UI messages and supplies a thread-safe `emit(dict)` (Studio.broadcast).

    arena = Arena(emit)                       # emit(msg: dict), callable from any thread
    if arena.handles(msg): replies = arena.handle(msg)   # -> list of dicts to send/broadcast (may be empty)
    arena.stop(); arena.shutdown()

UI -> server
  {type:"arena", action:"start", job?|scenario?, terrain, speed}   job = training job kind ("train_get_up") or
       job id (its latest candidate, re-read every episode so a running search is watched live);
       scenario = skill name (the robot's installed skill, built-in where none) or an envs task name
  {type:"arena", action:"stop"}  {type:"arena", action:"speed", speed}   (speed 0.25-4 x real time)
  {type:"skills"}  {type:"skill_promote", job, name}
server -> UI
  {type:"arena", running, status, job, scenario, terrain, speed, error}
  {type:"arena_scene", terrain:{kind, size, hfield?, boxes}}       once per run / terrain
  {type:"arena_frame", t, terrain, bodies:{base:{p, q}}, joints:{left_wheel_joint, right_wheel_joint,
       stand_joint}, reward, episode, phase, state, task, success? (last frame of an episode)}   <= 30 Hz
  {type:"skills", robot, installed:[...], builtin:[...], candidates:[...]}

Only robots whose package has training/envs.py + training/skillpack.py (Flamy) have an arena; others get
an `arena` status with an error.
"""
from __future__ import annotations

import importlib.util
import logging
import os
import sys
import threading
import time
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional

log = logging.getLogger("studio.arena")
REPO_ROOT = Path(__file__).resolve().parents[2]
FRAME_HZ = 30.0
SPEEDS = (0.25, 4.0)
MSG_TYPES = ("arena", "skills", "skill_promote")


class _Stop(Exception):
    pass


def _load(robot_dir: Path, name: str):
    """robots/<id>/training/<name>.py imported by path (its folder goes on sys.path for sibling imports)."""
    tdir = robot_dir / "training"
    key = f"perceptx_robot_{robot_dir.name}_{name}"
    if key in sys.modules:
        return sys.modules[key]
    if str(tdir) not in sys.path:
        sys.path.insert(0, str(tdir))
    if name in sys.modules and getattr(sys.modules[name], "__file__", "") == str(tdir / f"{name}.py"):
        sys.modules[key] = sys.modules[name]
        return sys.modules[name]
    spec = importlib.util.spec_from_file_location(name, tdir / f"{name}.py")
    if spec is None or spec.loader is None:
        raise ImportError(f"no {tdir / (name + '.py')}")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod          # skillpack does `import envs`: share one module instance
    sys.modules[key] = mod
    spec.loader.exec_module(mod)
    return mod


class Arena:
    def __init__(self, emit: Callable[[Dict[str, Any]], None], robot_id: str = "flamy",
                 robots_dir: Optional[Path] = None, log: Optional[Callable[[str, str], None]] = None):
        """emit(msg) must be thread-safe (Studio.broadcast is). log(level, text), e.g.
        lambda lv, tx: studio.logbuf.add(lv, tx, "studio"); without it log lines are returned as messages."""
        self.emit = emit
        self.log = log
        self.robot_id = robot_id
        self.robots_dir = Path(robots_dir) if robots_dir else REPO_ROOT / "robots"
        self._thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self.speed = 1.0
        self.cfg: Dict[str, Any] = {}
        self.error: Optional[str] = None
        self.status_text = "idle"
        self.episode = 0
        self.max_episodes: Optional[int] = None     # tests: stop after this many
        self.realtime = True                         # tests: False = no wall-clock pacing

    # ------------------------------------------------------------------ public API
    @staticmethod
    def handles(msg: Dict[str, Any]) -> bool:
        return msg.get("type") in MSG_TYPES

    def set_robot(self, robot_id: str) -> None:
        """Workspace switch: stop the run, later requests resolve against the new robot."""
        if robot_id != self.robot_id:
            self.stop(quiet=True)
            self.robot_id = robot_id

    def handle(self, msg: Dict[str, Any]) -> List[Dict[str, Any]]:
        t = msg.get("type")
        if t == "skills":
            return [self.skills_message()]
        if t == "skill_promote":
            return self.promote(str(msg.get("job") or ""), str(msg.get("name") or ""))
        if t == "arena":
            a = msg.get("action", "start")
            if a == "start":
                self.start(job=msg.get("job"), scenario=msg.get("scenario"), terrain=msg.get("terrain") or "flat",
                           speed=msg.get("speed", 1.0))
            elif a == "stop":
                self.stop()
            elif a == "speed":
                self.set_speed(msg.get("speed", 1.0))
                self.emit(self.status())
            return []
        return []

    def status(self) -> Dict[str, Any]:
        return {"type": "arena", "running": self.running, "status": self.status_text, "job": self.cfg.get("job"),
                "scenario": self.cfg.get("scenario"), "terrain": self.cfg.get("terrain"), "speed": self.speed,
                "episode": self.episode, "error": self.error, "robot": self.robot_id}

    @property
    def running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def set_speed(self, v: Any) -> None:
        try:
            self.speed = float(min(max(float(v), SPEEDS[0]), SPEEDS[1]))
        except (TypeError, ValueError):
            pass

    def start(self, job: Optional[str] = None, scenario: Optional[str] = None, terrain: str = "flat",
              speed: Any = 1.0) -> None:
        self.stop(quiet=True)
        self.error = None
        self.set_speed(speed)
        self.cfg = {"job": job or None, "scenario": scenario or None, "terrain": str(terrain)}
        try:
            mods = self._modules()
            envs = mods["envs"]
            if self.cfg["terrain"] not in envs.TERRAINS:
                raise ValueError(f"unknown terrain {terrain!r} (have {', '.join(envs.TERRAINS)})")
            if not job and not scenario:
                raise ValueError("arena start needs a job or a scenario")
            plan = self._plan(mods)
        except Exception as e:
            self.error = f"{type(e).__name__}: {e}"
            self.status_text = "error"
            self.emit(self.status())
            return
        self._stop.clear()
        self.episode = 0
        self.status_text = "running"
        self._thread = threading.Thread(target=self._run, args=(mods, plan), name="arena", daemon=True)
        self._thread.start()
        self.emit(self.status())
        self.emit({"type": "arena_scene", "terrain": envs.terrain_scene(self.cfg["terrain"]), "robot": self.robot_id})

    def stop(self, quiet: bool = False) -> None:
        th = self._thread
        if th is not None and th.is_alive():
            self._stop.set()
            th.join(timeout=5.0)
            self.status_text = "stopped"
            if not quiet:
                self.emit(self.status())
        self._thread = None

    def shutdown(self) -> None:
        self.stop(quiet=True)

    # ------------------------------------------------------------------ skills
    def skills_message(self) -> Dict[str, Any]:
        try:
            sk = self._modules()["skillpack"].list_skills()
        except Exception as e:
            return {"type": "skills", "robot": self.robot_id, "installed": [], "builtin": [], "candidates": [],
                    "error": f"{type(e).__name__}: {e}"}
        return {"type": "skills", "robot": self.robot_id, **sk}

    def promote(self, job: str, name: str) -> List[Dict[str, Any]]:
        try:
            out = self._modules()["skillpack"].promote(job, name)
            level, text = "info", (f"skill {name} v{out['version']} promoted from {job} -> "
                                   f"robots/{self.robot_id}/skills/{name}/ (policy.h + firmware skills_generated.h)")
        except Exception as e:
            level, text = "error", f"skill_promote {name} from {job}: {e}"
        if self.log is not None:
            self.log(level, text)
            return [self.skills_message()]
        return [{"type": "log", "level": level, "text": text, "source": "studio"}, self.skills_message()]

    # ------------------------------------------------------------------ internals
    def _modules(self) -> Dict[str, Any]:
        rd = self.robots_dir / self.robot_id
        if not (rd / "training" / "envs.py").is_file() or not (rd / "training" / "skillpack.py").is_file():
            raise RuntimeError(f"{self.robot_id} has no training arena (training/envs.py + skillpack.py)")
        envs = _load(rd, "envs")
        return {"envs": envs, "skillpack": _load(rd, "skillpack")}

    def _plan(self, mods) -> tuple:
        """(skill name, list of tasks, policy getter)."""
        envs, sp = mods["envs"], mods["skillpack"]
        job, sc = self.cfg.get("job"), self.cfg.get("scenario")
        if job:
            name = job[6:] if job.startswith("train_") else None
            found = sp.find_candidate(job, name)
            if found:
                name = found[1]
            if not name or name not in sp.EVAL_SCENARIOS:
                if job == "eval_skills":
                    name = "get_up"
                else:
                    raise ValueError(f"no skill for job {job!r}")
            tasks = [t for t, _ in sp.EVAL_SCENARIOS[name]]

            def policy():
                f = sp.find_candidate(job, name)
                return (sp.policy_from_package(f[2], f[3]), f"candidate {f[0]}") if f else (None, "built-in")
            return name, list(dict.fromkeys(tasks)), policy
        if sc in envs.TASKS:
            name = next((n for n, ts in envs.SKILL_TASKS.items() if sc in ts), None)
            tasks = [sc]
        elif sc in sp.EVAL_SCENARIOS:
            name, tasks = sc, list(dict.fromkeys(t for t, _ in sp.EVAL_SCENARIOS[sc]))
        else:
            raise ValueError(f"unknown scenario {sc!r}")

        def policy():
            p = sp.installed_policy(name) if name else None
            return p, ("installed package" if p else "built-in")
        return name, tasks, policy

    def _run(self, mods, plan) -> None:
        envs = mods["envs"]
        terrain = self.cfg["terrain"]
        try:
            name, tasks, policy = plan
            env = envs.FlamyEnv(terrain)
            seed = int(time.time()) % 100000
            while not self._stop.is_set():
                if self.max_episodes is not None and self.episode >= self.max_episodes:
                    break
                task = tasks[self.episode % len(tasks)]
                pol, src = policy()
                ep = self.episode
                wall0 = time.monotonic()
                last = {"t": 0.0}

                def on_frame(e, info, ep=ep, task=task):
                    if self._stop.is_set():
                        raise _Stop()
                    if self.realtime:
                        lag = info["t"] / self.speed - (time.monotonic() - wall0)
                        if lag > 0:
                            time.sleep(min(lag, 0.5))
                    last.update(info)
                    self.emit({"type": "arena_frame", "t": info["t"], "terrain": terrain, **e.pose(),
                               "reward": info["reward"], "episode": ep, "phase": info["phase"], "state": info["state"],
                               "task": task, "skill": name, "policy": src})

                try:
                    res = env.run_episode(task, seed + ep, pol, True, on_frame=on_frame)
                except _Stop:
                    break
                self.emit({"type": "arena_frame", "t": round(last["t"] + 1.0 / FRAME_HZ, 3), "terrain": terrain,
                           **env.pose(), "reward": round(float(res.get("reward", 0.0)), 3), "episode": ep,
                           "phase": int(env.sim.phase), "state": int(env.sim.fsm), "task": task, "skill": name,
                           "policy": src, "success": bool(res.get("success")),
                           "metrics": {k: v for k, v in res.items() if isinstance(v, (int, float, str, bool))}})
                self.episode += 1
                if self.realtime:
                    self._stop.wait(0.6 / self.speed)        # let the UI show the outcome
            self.status_text = "stopped" if self._stop.is_set() else "done"
        except Exception as e:  # report, never kill the server
            log.exception("arena run failed")
            self.error = f"{type(e).__name__}: {e}"
            self.status_text = "error"
        finally:
            if not self._stop.is_set():
                self.emit(dict(self.status(), running=False))
