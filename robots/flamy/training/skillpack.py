"""Flamy skills: what is learned per skill, packaging (docs/FLAMY_SKILLS_PLAN.md §3.4), training, evaluation
against the hand-written baseline, and promotion into robots/flamy/skills/.

    python3 robots/flamy/training/skillpack.py train turn_left [--iters 10] [--eval 50]
    python3 robots/flamy/training/skillpack.py eval                 # installed skills vs built-ins, all scenarios
    python3 robots/flamy/training/skillpack.py promote <job_id> <name>
    python3 robots/flamy/training/skillpack.py list

Per skill (each search is CMA-ES over a handful of structured parameters; see docs/SKILLS.md for why):
  balance        kind gains: kp_pitch, kd_pitch, kp_speed, ki_speed of the firmware PD/PI balance loop
  turn_left/right kind mlp: a 2-hidden-layer (relu 8 -> tanh 5 -> 2) network compiled from a structured
                 controller (saturated P on the remaining angle with a yaw-rate lead, plus a learned "done"
                 window on angle and rate); CMA-ES searches its 5 parameters, the weights are exact
  get_up, rest_down, catch, drive_straight
                 kind gains with built-in tuning-constant overrides (GETUP_HANDOVER_DEG, SWING_ACCEL, ...).
                 These need the runtime to apply `gains` to a built-in skill; until skill_runtime does,
                 they stay candidates and the built-in (baseline) is what runs on the robot.
Candidates go to robots/flamy/training/runs/<job_id>/<name>/{skill.yaml, policy.json, policy.h, eval.json}.
"""
from __future__ import annotations

import copy
import datetime as _dt
import json
import math
import os
import shutil
import sys
import time
from typing import Any, Callable, Dict, List, Optional

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import envs  # noqa: E402
import es as ES  # noqa: E402

PKG = envs.PKG
SKILLS_DIR = os.path.join(PKG, "skills")
RUNS_DIR = os.path.join(HERE, "runs")
RESULTS = os.path.join(HERE, "results")
SR = envs.SR
SK = envs.SK
TITLES = {"balance": "Balance", "get_up": "Get up", "rest_down": "Rest down", "catch": "Catch on the stand",
          "turn_left": "Turn left", "turn_right": "Turn right", "drive_straight": "Drive straight"}

# --------------------------------------------------------------------------------------------- scenarios
EVAL_SCENARIOS: Dict[str, List[tuple]] = {
    "balance": [("balance_push", "flat"), ("balance_push", "rough"), ("balance_track", "flat"),
                ("balance_track", "ramp"), ("balance_track", "step")],
    "get_up": [("get_up_rest", "flat"), ("get_up_rest", "rough"), ("get_up_nose", "flat"), ("get_up_guard", "flat")],
    "rest_down": [("rest_down", "flat"), ("rest_down", "rough")],
    "catch": [("catch", "flat"), ("catch", "rough")],
    "turn_left": [("turn_left", "flat"), ("turn_left", "rough")],
    "turn_right": [("turn_right", "flat"), ("turn_right", "rough")],
    "drive_straight": [("drive_straight", "flat"), ("drive_straight", "rocks")],
}
SKILL_NAMES = list(EVAL_SCENARIOS)

# --------------------------------------------------------------------------------------------- spaces
RECOMMENDED = dict(envs._sim.RECOMMENDED)
SPACES: Dict[str, List[tuple]] = {
    "balance": [("kp_pitch", 0.6, 3.0, "log"), ("kd_pitch", 0.02, 0.2, "log"), ("kp_speed", 0.005, 0.05, "log"),
                ("ki_speed", 0.0002, 0.01, "log")],
    "turn_left": [("K", 1.0, 8.0, "log"), ("W", 0.6, 3.0), ("lead", 0.0, 0.3), ("tol_deg", 0.5, 4.0),
                  ("rtol", 0.05, 0.6)],
    "get_up": [("GETUP_HANDOVER_DEG", 3.0, 14.0), ("SWING_ACCEL", 10.0, 30.0), ("SWING_CATCH_DEG", 6.0, 25.0),
               ("GETUP_SETTLE_S", 0.1, 0.6)],
    "rest_down": [("REST_TOUCH_DEG", 4.0, 14.0), ("REST_LEAN_DEG", 1.5, 8.0), ("REST_LEAN_S", 0.2, 1.5)],
    "catch": [("CATCH_FAST_MAX_ALPHA", 25.0, 60.0), ("CATCH_SLOW_DPS", 15.0, 150.0), ("CATCH_HOLD_S", 0.05, 1.0)],
    "drive_straight": [("DRIVE_SPEED", 0.1, 0.5), ("DRIVE_GAIN", 0.5, 6.0, "log")],
}
SPACES["turn_right"] = SPACES["turn_left"]
TURN_BASELINE = dict(K=SR.TURN_GAIN, W=SR.TURN_RATE, lead=0.0, tol_deg=2.0, rtol=0.6)


def baseline_values(name: str) -> Dict[str, float]:
    """The hand-written controller's values in the search space (search starts here)."""
    if name == "balance":
        return {k: float(RECOMMENDED.get(k, 0.0)) for k, *_ in SPACES[name]}
    if name in ("turn_left", "turn_right"):
        return dict(TURN_BASELINE)
    return {k: float(getattr(SR, k)) for k, *_ in SPACES[name]}


# --------------------------------------------------------------------------------------------- policies
def turn_mlp(params: Dict[str, float], sign: float) -> dict:
    """policy.json (kind mlp) for an in-place turn, compiled exactly from the structured controller:
        goal = |arg| (cdeg -> rad), 90 deg when arg == 0 (like the built-in)
        e    = goal - sign*progress - lead*sign*yaw_rate
        yaw_rate_cmd = sign * W * tanh(K e / W);   done when |e| < tol and |yaw_rate| < rtol.
    Layer 1 (relu) builds |arg|, a hat(arg/100) for the default, and +/- parts of progress and yaw rate;
    layer 2 (tanh) is the saturated command and four window edges; the output layer is linear."""
    K, W, lead = float(params["K"]), float(params["W"]), float(params["lead"])
    tol, rtol = math.radians(float(params["tol_deg"])), float(params["rtol"])
    s = float(sign)
    c = math.pi / 18000.0
    # L1 inputs: [target, progress, yaw_rate]
    W1 = [[1, 0, 0], [-1, 0, 0], [0.01, 0, 0], [0.01, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]]
    b1 = [0, 0, 1, -1, 0, 0, 0, 0]
    # e as a linear function of L1 outputs [a+, a-, h1, h2, p+, p-, y+, y-]
    hp = math.pi / 2
    e = np.array([c - 2 * hp / 100.0, c, hp, hp, -s, s, -lead * s, lead * s])
    yr = np.array([0, 0, 0, 0, 0, 0, s, -s])           # turning-direction rate
    S, S2 = 200.0, 50.0
    W2 = [(K / W) * e, S * e, -S * e, S2 * yr, -S2 * yr]
    b2 = [-hp * 0.0, -S * tol, -S * tol, -S2 * rtol, -S2 * rtol]
    # constant hp*(h1-2h0+h2) already inside e; nothing else is constant
    W3 = [[s * W, 0, 0, 0, 0], [0, -0.5, -0.5, -0.5, -0.5]]
    b3 = [0.0, -1.25]
    return {"kind": "mlp", "obs": ["target", "progress", "yaw_rate"], "act": ["yaw_rate", "done"],
            "obs_mean": [0.0, 0.0, 0.0], "obs_std": [1.0, 1.0, 1.0], "act_scale": [1.0, 1.0], "act_offset": [0.0, 0.0],
            "layers": [{"W": W1, "b": b1, "act": "relu"},
                       {"W": [list(map(float, r)) for r in W2], "b": [float(v) for v in b2], "act": "tanh"},
                       {"W": W3, "b": b3, "act": "linear"}],
            "structured": {"controller": "turn_saturated_p_lead_window", "params": dict(params), "sign": s}}


def make_pj(name: str, params: Dict[str, float]) -> dict:
    if name == "balance":
        g = {k: float(v) for k, v in params.items()}
        g.setdefault("ki_pitch", 0.0)
        return {"kind": "gains", "obs": [], "act": [], "gains": g}
    if name in ("turn_left", "turn_right"):
        return turn_mlp(params, 1.0 if name == "turn_left" else -1.0)
    return {"kind": "gains", "obs": [], "act": [], "gains": {k: float(v) for k, v in params.items()},
            "applies_to": "builtin", "note": f"tuning-constant overrides for the built-in {name} controller"}


def make_meta(name: str, pj: dict, version: int = 0, status: str = "candidate", **kw) -> dict:
    meta = {"id": SK[name], "name": name, "title": TITLES[name], "kind": pj["kind"], "version": int(version),
            "obs": list(pj.get("obs", [])), "act": list(pj.get("act", [])), "rate_hz": 200,
            "requires": ["stand"] if name in ("get_up", "rest_down", "catch") else [], "status": status,
            "timeout_s": 8.0 if name.startswith("turn") else (12.0 if name == "drive_straight" else 9.0)}
    meta.update(kw)
    return meta


def as_policy(name: str, params: Optional[Dict[str, float]]) -> Optional[dict]:
    """envs policy dict for a parameter set (None = the built-in baseline)."""
    if params is None:
        return None
    pj = make_pj(name, params)
    if pj["kind"] == "gains" and name != "balance":
        return {"type": "overrides", "values": pj["gains"]}
    return {"type": "package", "meta": make_meta(name, pj), "pj": pj}


def policy_from_package(meta: dict, pj: dict) -> dict:
    if pj.get("kind") == "gains" and int(meta["id"]) != SK["balance"]:
        return {"type": "overrides", "values": pj["gains"]}
    return {"type": "package", "meta": meta, "pj": pj}


def runtime_can_run(meta: dict, pj: dict) -> tuple:
    """(ok, why): would robots/flamy/sim/skill_runtime.py execute this package as intended?"""
    try:
        sk = SR.PackageSkill(SR.StandGeometry(), meta, pj)
    except Exception as e:
        return False, f"runtime rejects it: {type(e).__name__}: {e}"
    if pj.get("kind") == "gains" and int(meta["id"]) != SK["balance"]:
        o = SR.Obs(pitch=-45.0, stand=50.0, stand_cmd=50.0)
        try:
            sk.start(o)
            a = sk.step(o)
        except Exception as e:
            return False, f"runtime crashes on it: {e}"
        if a.status == SR.DONE:
            return False, ("skill_runtime.PackageSkill treats kind 'gains' on a non-balance skill as an instant "
                           "DONE; it needs built-in constant overrides (see docs/SKILLS.md) before this can ship")
    return True, "ok"


# --------------------------------------------------------------------------------------------- yaml

def _text(path: str) -> str:
    with open(path) as f:
        return f.read()

def _yaml():
    import yaml  # type: ignore
    return yaml


def write_package(dirpath: str, meta: dict, pj: dict, eval_: Optional[dict] = None) -> None:
    os.makedirs(dirpath, exist_ok=True)
    if eval_ is not None:
        meta = dict(meta, eval=eval_)
    with open(os.path.join(dirpath, "skill.yaml"), "w") as f:
        f.write(f"# Flamy skill package (docs/FLAMY_SKILLS_PLAN.md §3.4), written by training/skillpack.py\n")
        _yaml().safe_dump(_plain(meta), f, sort_keys=False, default_flow_style=None, width=110)
    with open(os.path.join(dirpath, "policy.json"), "w") as f:
        json.dump(_plain(pj), f, indent=1)
    with open(os.path.join(dirpath, "policy.h"), "w") as f:
        f.write(SR.policy_header(meta, pj))


def read_package(dirpath: str) -> tuple:
    meta = _yaml().safe_load(_text(os.path.join(dirpath, "skill.yaml"))) or {}
    pj = json.loads(_text(os.path.join(dirpath, "policy.json")))
    return meta, pj


def _plain(x):
    if isinstance(x, dict):
        return {str(k): _plain(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_plain(v) for v in x]
    if isinstance(x, (np.floating, np.integer)):
        return x.item()
    if isinstance(x, float) and not math.isfinite(x):
        return None
    return x


def read_index() -> List[dict]:
    p = os.path.join(SKILLS_DIR, "index.yaml")
    if not os.path.isfile(p):
        return []
    data = _yaml().safe_load(_text(p)) or {}
    return [e if isinstance(e, dict) else {"name": str(e)} for e in data.get("skills") or []]


def write_index(entries: List[dict]) -> None:
    os.makedirs(SKILLS_DIR, exist_ok=True)
    with open(os.path.join(SKILLS_DIR, "index.yaml"), "w") as f:
        f.write("# Installed (promoted) Flamy skills, loaded by sim/skill_runtime.py and compiled into the firmware.\n"
                "# Skills not listed here run as the runtime's built-in hand-written controllers.\n"
                "# Managed by robots/flamy/training/skillpack.py promote (do not hand-edit versions).\n")
        names = [e["name"] for e in sorted(entries, key=lambda e: SK.get(e["name"], 99))]
        f.write("# versions / provenance live in each skills/<name>/skill.yaml\n")
        _yaml().safe_dump({"skills": names}, f, sort_keys=False, default_flow_style=True)


# --------------------------------------------------------------------------------------------- evaluation
def _seeds(n: int, base: int) -> List[int]:
    return [base + i for i in range(n)]


def summarize(rows: List[dict]) -> dict:
    """Aggregate episode metrics: success %, means of numeric metrics, worst phone clearance / servo torque."""
    out: Dict[str, Any] = {"n": len(rows), "success_pct": round(100.0 * float(np.mean([r["success"] for r in rows])), 1)
                           if rows else 0.0}
    keys = sorted({k for r in rows for k, v in r.items() if isinstance(v, (int, float)) and not isinstance(v, bool)
                   and k not in ("seed",)})
    for k in keys:
        v = [float(r[k]) for r in rows if isinstance(r.get(k), (int, float)) and not isinstance(r.get(k), bool)]
        if v:
            out[k] = round(float(np.mean(v)), 4)
    ph = [r["phone_clear_mm"] for r in rows if "phone_clear_mm" in r]
    sv = [r["peak_servo_nm"] for r in rows if "peak_servo_nm" in r]
    if ph:
        out["phone_clear_min_mm"] = round(float(np.min(ph)), 1)
    if sv:
        out["peak_servo_max_nm"] = round(float(np.max(sv)), 3)
    errs = [r["error"] for r in rows if r.get("error")]
    if errs:
        out["errors"] = errs[:3]
    return out


def evaluate_policy(name: str, policy: Optional[dict], n: int = 50, workers: int = 2, seed_base: int = 1_000_000,
                    progress: Optional[Callable[[float], None]] = None, pool=None, installed: bool = False) -> Dict[str, dict]:
    """{"<task>@<terrain>": summary} over n randomized episodes per scenario (same seeds for every policy)."""
    out = {}
    sc = EVAL_SCENARIOS[name]
    for i, (task, terr) in enumerate(sc):
        jobs = [dict(task=task, terrain=terr, seed=s, policy=policy, installed=installed)
                for s in _seeds(n, seed_base + 10_000 * i)]
        rows = ES.evaluate_many(jobs, workers, pool)
        out[f"{task}@{terr}"] = summarize(rows)
        if progress:
            progress((i + 1) / len(sc))
    return out


def pooled(ev: Dict[str, dict]) -> tuple:
    n = sum(v["n"] for v in ev.values())
    succ = sum(v["success_pct"] * v["n"] for v in ev.values()) / max(n, 1)
    rew = sum(v.get("reward", 0.0) * v["n"] for v in ev.values()) / max(n, 1)
    return round(succ, 2), round(rew, 3)


def verdict(cand: Dict[str, dict], base: Dict[str, dict]) -> dict:
    """Promote only when it beats or matches the baseline: pooled success >= baseline (1 episode slack per
    scenario) and no single scenario more than 4 points worse, and pooled mean reward >= baseline."""
    sc, rc = pooled(cand)
    sb, rb = pooled(base)
    n = min(v["n"] for v in base.values()) if base else 1
    slack = 100.0 / max(n, 1)
    worst = min(cand[k]["success_pct"] - base[k]["success_pct"] for k in base)
    ok = sc >= sb - slack and worst >= -4.0 - 1e-9 and rc >= rb - 1e-9
    better = ok and (sc > sb + 1e-9 or rc > rb + 1e-9)
    return dict(candidate_success=sc, baseline_success=sb, candidate_reward=rc, baseline_reward=rb,
                worst_scenario_delta_pct=round(worst, 1), beats_or_matches=bool(ok), beats=bool(better))


# --------------------------------------------------------------------------------------------- training
def train_episodes(name: str, per_gen: int, seed: int) -> Callable[[int], List[dict]]:
    sc = EVAL_SCENARIOS[name]

    def eps(gen: int) -> List[dict]:
        out = []
        for i in range(per_gen):
            task, terr = sc[i % len(sc)]
            out.append(dict(task=task, terrain=terr, seed=seed * 100_000 + gen * 1000 + i))
        return out
    return eps


def new_job_id(kind: str) -> str:
    return os.environ.get("PERCEPTX_JOB_ID") or time.strftime("%Y%m%d-%H%M%S") + f"-{kind}"


def train_skill(name: str, config: Optional[dict] = None, progress_cb: Optional[Callable] = None,
                job_id: Optional[str] = None) -> dict:
    """CMA-ES on the skill's structured parameters, then a >= n-episode-per-scenario evaluation against the
    built-in baseline. Writes the candidate package to runs/<job_id>/<name>/ and returns the summary."""
    cfg = dict(config or {})
    if name not in SPACES:
        raise ValueError(f"unknown skill {name!r} (have {', '.join(SPACES)})")
    job_id = str(cfg.get("job_id") or job_id or new_job_id(f"train_{name}"))
    run = os.path.join(RUNS_DIR, job_id)
    os.makedirs(run, exist_ok=True)
    iters, pop = int(cfg.get("iters", 10)), int(cfg.get("pop", 8))
    per_gen = int(cfg.get("episodes", 2 * len(EVAL_SCENARIOS[name])))
    n_eval = int(cfg.get("eval_episodes", 50))
    workers = min(int(cfg.get("workers", 2)), ES.MAX_WORKERS)
    seed = int(cfg.get("seed", 0))
    cb = progress_cb or (lambda f, m: None)
    space = SPACES[name]
    x0 = baseline_values(name)
    t0 = time.time()

    def pcb(f, m):
        cb(0.75 * f, dict(m, stage="search", skill=name, job=job_id))

    res = ES.run_search(space, lambda p: as_policy(name, p), train_episodes(name, per_gen, seed), x0=x0, iters=iters,
                        pop=pop, sigma=float(cfg.get("sigma", 0.2)), workers=workers, seed=seed,
                        ckpt=os.path.join(run, f"{name}_es.json"), progress_cb=pcb,
                        time_budget_s=float(cfg.get("time_budget_s", 900.0)))
    t_search = time.time() - t0
    best = res["best"]
    from concurrent.futures import ProcessPoolExecutor
    with ProcessPoolExecutor(max_workers=workers) as pool:
        cb(0.76, dict(stage="eval baseline", skill=name, job=job_id))
        ev_b = evaluate_policy(name, None, n_eval, workers, pool=pool,
                               progress=lambda f: cb(0.76 + 0.11 * f, dict(stage="eval baseline", skill=name, job=job_id)))
        ev_c = evaluate_policy(name, as_policy(name, best), n_eval, workers, pool=pool,
                               progress=lambda f: cb(0.87 + 0.12 * f, dict(stage="eval candidate", skill=name, job=job_id)))
    v = verdict(ev_c, ev_b)
    pj = make_pj(name, best)
    meta = make_meta(name, pj, 0, "candidate",
                     trained={"job_id": job_id, "algo": res["algo"], "steps": int(res["evals"]),
                              "episodes": int(res["evals"]), "iters": len(res["history"]), "pop": pop,
                              "wall_s": round(t_search, 1), "seed": seed, "date": _dt.date.today().isoformat()},
                     baseline={"algo": "hand-written built-in (skill_runtime)", "values": baseline_values(name),
                               "eval": ev_b},
                     verdict=v)
    can, why = runtime_can_run(meta, pj)
    meta["runtime_ready"] = bool(can)
    if not can:
        meta["runtime_note"] = why
    write_package(os.path.join(run, name), meta, pj, ev_c)
    out = dict(job_id=job_id, skill=name, run_dir=run, candidate=os.path.join(run, name), best=best,
               baseline_values=baseline_values(name), search=dict(algo=res["algo"], evals=res["evals"],
               wall_s=round(t_search, 1), iters=len(res["history"]), pop=pop,
               history=[{k: h[k] for k in ("gen", "mean_fitness", "mean_success", "pop_best", "sigma")} for h in res["history"]]),
               eval_candidate=ev_c, eval_baseline=ev_b, verdict=v, runtime_ready=can, runtime_note=why,
               wall_s=round(time.time() - t0, 1))
    with open(os.path.join(run, f"{name}_result.json"), "w") as f:
        json.dump(_plain(out), f, indent=1)
    if cfg.get("promote") and v["beats_or_matches"] and can:
        out["promoted"] = promote(job_id, name)
    cb(1.0, dict(stage="done", skill=name, job=job_id, **{k: v[k] for k in ("candidate_success", "baseline_success")}))
    return _plain(out)


# --------------------------------------------------------------------------------------------- promote / list
def regen_firmware_header() -> Optional[str]:
    """Run robots/flamy/firmware/scripts/gen_skills.py (A2's generator for lib/skills/src/skills_generated.h)."""
    gen = os.path.join(PKG, "firmware", "scripts", "gen_skills.py")
    if not os.path.isfile(gen):
        return None
    import subprocess
    r = subprocess.run([sys.executable, gen], capture_output=True, text=True, timeout=60)
    return (r.stdout + r.stderr).strip() or f"exit {r.returncode}"


def promote(job_id: str, name: str, force: bool = False, regen_firmware: bool = True) -> dict:
    """Copy runs/<job_id>/<name>/ into skills/<name>/, bump the version, status promoted, regenerate policy.h,
    update skills/index.yaml. Refuses packages the runtime cannot run (force skips the baseline check only)."""
    src = os.path.join(RUNS_DIR, str(job_id), name)
    if not os.path.isfile(os.path.join(src, "policy.json")):
        raise FileNotFoundError(f"no candidate {name} in runs/{job_id}")
    meta, pj = read_package(src)
    ok, why = runtime_can_run(meta, pj)
    if not ok:
        raise ValueError(f"cannot promote {name} from {job_id}: {why}")
    v = meta.get("verdict") or {}
    if not force and v and not v.get("beats_or_matches"):
        raise ValueError(f"{name} from {job_id} does not beat or match the hand-written baseline "
                         f"(success {v.get('candidate_success')} vs {v.get('baseline_success')} %); pass force to override")
    dst = os.path.join(SKILLS_DIR, name)
    old_v = 0
    if os.path.isfile(os.path.join(dst, "skill.yaml")):
        try:
            old_v = int((_yaml().safe_load(_text(os.path.join(dst, "skill.yaml"))) or {}).get("version", 0))
        except Exception:
            old_v = 0
    meta = dict(meta, version=old_v + 1, status="promoted", promoted={"job_id": job_id,
                                                                      "date": _dt.date.today().isoformat()})
    meta.pop("runtime_ready", None)
    tmp = dst + ".tmp"
    shutil.rmtree(tmp, ignore_errors=True)
    write_package(tmp, meta, pj)
    shutil.rmtree(dst, ignore_errors=True)
    os.replace(tmp, dst)
    idx = [e for e in read_index() if e.get("name") != name]
    idx.append({"name": name, "id": int(meta["id"]), "version": meta["version"], "kind": meta["kind"],
                "job": job_id})
    write_index(idx)
    out = dict(name=name, version=meta["version"], path=dst, job=job_id)
    if regen_firmware:
        out["firmware"] = regen_firmware_header()
    return out


def _entry(meta: dict, job: Optional[str] = None) -> dict:
    e = {k: meta.get(k) for k in ("name", "id", "title", "kind", "version", "status", "rate_hz", "requires",
                                  "trained", "eval", "verdict", "runtime_ready", "runtime_note")
         if meta.get(k) is not None}
    if job:
        e["job"] = job
    return e


def list_skills() -> dict:
    """Studio `skills` reply: installed (skills/index.yaml) + built-ins still in use + candidates (runs/)."""
    installed = []
    for e in read_index():
        d = os.path.join(SKILLS_DIR, e["name"])
        try:
            meta, _ = read_package(d)
            installed.append(_entry(meta))
        except Exception as ex:
            installed.append(dict(name=e["name"], status="broken", error=str(ex)))
    have = {e["name"] for e in installed}
    builtin = [dict(name=n, id=SK[n], title=TITLES[n], kind="builtin", version=0, status="builtin")
               for n in SKILL_NAMES if n not in have]
    cands = []
    if os.path.isdir(RUNS_DIR):
        for job in sorted(os.listdir(RUNS_DIR), reverse=True):
            jd = os.path.join(RUNS_DIR, job)
            if not os.path.isdir(jd):
                continue
            for n in sorted(os.listdir(jd)):
                if os.path.isfile(os.path.join(jd, n, "skill.yaml")):
                    try:
                        meta, _ = read_package(os.path.join(jd, n))
                        cands.append(_entry(meta, job))
                    except Exception:
                        continue
    return {"installed": installed, "builtin": builtin, "candidates": cands}


def find_candidate(job_or_kind: str, name: Optional[str] = None) -> Optional[tuple]:
    """Latest candidate for a job id or a job kind ("train_get_up"): (job_id, name, meta, pj)."""
    if not os.path.isdir(RUNS_DIR):
        return None
    jobs = sorted(os.listdir(RUNS_DIR), reverse=True)
    want = name or (job_or_kind[6:] if job_or_kind.startswith("train_") else None)
    for job in jobs:
        if job != job_or_kind and not job.endswith(job_or_kind) and not (want and job_or_kind.startswith("train_")):
            continue
        jd = os.path.join(RUNS_DIR, job)
        for n in ([want] if want else sorted(os.listdir(jd))):
            d = os.path.join(jd, n)
            if os.path.isfile(os.path.join(d, "policy.json")):
                meta, pj = read_package(d)
                return job, n, meta, pj
            ck = os.path.join(jd, f"{n}_es.json")
            if os.path.isfile(ck):                         # training still running: its current mean
                st = json.loads(_text(ck))
                pj = make_pj(n, st["best_params"])
                return job, n, make_meta(n, pj), pj
    return None


def installed_policy(name: str) -> Optional[dict]:
    """envs policy for the robot's installed skill `name` (None = built-in)."""
    if not any(e.get("name") == name for e in read_index()):
        return None
    meta, pj = read_package(os.path.join(SKILLS_DIR, name))
    return policy_from_package(meta, pj)


# --------------------------------------------------------------------------------------------- report
KEY_METRICS = {
    "balance_push": ["push_dev_deg", "settle_s", "drift_m"], "balance_track": ["v_err", "stop_v", "pitch_std_deg"],
    "get_up_rest": ["t_up_s", "peak_servo_max_nm", "drift_m", "phone_clear_min_mm"],
    "get_up_nose": ["t_up_s", "drift_m", "phone_clear_min_mm"], "get_up_guard": ["drift_m", "phone_clear_min_mm"],
    "rest_down": ["t_rest_s", "peak_servo_max_nm", "drift_m", "phone_clear_min_mm"],
    "catch": ["t_rest_s", "peak_servo_max_nm", "drift_m", "phone_clear_min_mm"],
    "turn_left": ["err_deg", "overshoot_deg", "t_done_s", "drift_m"], "turn_right": ["err_deg", "overshoot_deg", "t_done_s", "drift_m"],
    "drive_straight": ["err_m", "lateral_m", "t_done_s"],
}


def write_report(results: List[dict], path_md: Optional[str] = None, path_png: Optional[str] = None,
                 notes: Optional[List[str]] = None) -> tuple:
    os.makedirs(RESULTS, exist_ok=True)
    path_md = path_md or os.path.join(RESULTS, "skills.md")
    path_png = path_png or os.path.join(RESULTS, "skills.png")
    L = ["# Flamy skills: learned vs hand-written baseline", "",
         f"Generated {_dt.datetime.now().strftime('%Y-%m-%d %H:%M')} by `robots/flamy/training/skillpack.py` "
         f"(MuJoCo {envs.mujoco.__version__}, virtual firmware sim/flamy_sim.py, domain randomisation per episode; "
         "see robots/flamy/docs/SKILLS.md). Same seeds for baseline and candidate.", "",
         "| skill | algo | search | eval episodes | baseline success | learned success | baseline return | learned return | verdict | shipped |",
         "|---|---|---|---|---|---|---|---|---|---|"]
    for r in results:
        v = r["verdict"]
        n = sum(x["n"] for x in r["eval_baseline"].values())
        L.append(f"| {r['skill']} | {r['search']['algo']} {len(SPACES[r['skill']])}-D | {r['search']['iters']} gen x "
                 f"{r['search']['pop']} pop, {r['search']['evals']} episodes, {r['search']['wall_s']:.0f} s | {n} | "
                 f"{v['baseline_success']:.1f} % | {v['candidate_success']:.1f} % | {v['baseline_reward']:.2f} | "
                 f"{v['candidate_reward']:.2f} | {'beats' if v['beats'] else ('matches' if v['beats_or_matches'] else 'worse')} | "
                 f"{r.get('shipped', '?')} |")
    if notes:
        L += ["", "## Notes", ""] + notes
    L += ["", "## Per scenario", ""]
    for r in results:
        L += [f"### {r['skill']}", "", f"best parameters: `{json.dumps({k: round(v, 4) for k, v in r['best'].items()})}`  ",
              f"baseline: `{json.dumps({k: round(v, 4) for k, v in r['baseline_values'].items()})}`", ""]
        if not r.get("runtime_ready", True):
            L += [f"> not runnable by the current skill runtime: {r.get('runtime_note')}", ""]
        L += ["| scenario | policy | success | " + " | ".join(["metric 1", "metric 2", "metric 3", "metric 4"]) + " |",
              "|---|---|---|---|---|---|---|"]
        for sc in r["eval_baseline"]:
            task = sc.split("@")[0]
            keys = KEY_METRICS.get(task, [])
            for lbl, ev in (("baseline", r["eval_baseline"][sc]), ("learned", r["eval_candidate"][sc])):
                cells = [f"{k} {ev.get(k, '-')}" for k in keys] + [""] * (4 - len(keys))
                L.append(f"| {sc} (n={ev['n']}) | {lbl} | {ev['success_pct']:.0f} % | " + " | ".join(cells[:4]) + " |")
        L.append("")
    with open(path_md, "w") as f:
        f.write("\n".join(L) + "\n")
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        scs = [(r["skill"], sc, r["eval_baseline"][sc]["success_pct"], r["eval_candidate"][sc]["success_pct"])
               for r in results for sc in r["eval_baseline"]]
        fig, ax = plt.subplots(figsize=(max(8, 0.55 * len(scs) + 2), 5.0), dpi=120)
        x = np.arange(len(scs))
        ax.bar(x - 0.2, [s[2] for s in scs], 0.4, label="hand-written baseline", color="#9a948c")
        ax.bar(x + 0.2, [s[3] for s in scs], 0.4, label="learned (CMA-ES)", color="#ff5b1f")
        ax.set_xticks(x)
        ax.set_xticklabels([s[1].replace("@", " / ") for s in scs], fontsize=7, rotation=40, ha="right")
        ax.set_ylabel("success over randomized episodes (%)")
        ax.set_ylim(0, 105)
        ax.set_title("Flamy skills in MuJoCo (virtual firmware, domain randomization)")
        ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.38), ncol=2, fontsize=8, frameon=False)
        ax.grid(axis="y", alpha=0.3)
        fig.tight_layout()
        fig.savefig(path_png)
        plt.close(fig)
    except Exception as e:  # plotting is optional
        print("plot skipped:", e, file=sys.stderr)
    return path_md, path_png


def eval_installed(n: int = 50, workers: int = 2, progress_cb: Optional[Callable] = None,
                   skills: Optional[List[str]] = None) -> dict:
    """Installed skills (or the built-in where none) per scenario, n episodes each."""
    from concurrent.futures import ProcessPoolExecutor
    skills = skills or SKILL_NAMES
    out = {}
    with ProcessPoolExecutor(max_workers=min(workers, ES.MAX_WORKERS)) as pool:
        for i, name in enumerate(skills):
            src = "package" if any(e.get("name") == name for e in read_index()) else "builtin"
            # FlamySim with robots/flamy/skills/ loaded by the runtime itself (no injection)
            out[name] = dict(source=src, eval=evaluate_policy(name, None, n, workers, pool=pool, installed=True))
            if progress_cb:
                progress_cb((i + 1) / len(skills), dict(skill=name, success=pooled(out[name]["eval"])[0]))
    return out


def main(argv: List[str]) -> None:
    cmd = argv[1] if len(argv) > 1 else "list"
    opt = lambda k, d: type(d)(argv[argv.index(k) + 1]) if k in argv else d  # noqa: E731
    if cmd == "train":
        name = argv[2]
        cfg = dict(iters=opt("--iters", 10), pop=opt("--pop", 8), eval_episodes=opt("--eval", 50),
                   seed=opt("--seed", 0), job_id=opt("--job", ""))
        if "--episodes" in argv:
            cfg["episodes"] = opt("--episodes", 4)
        r = train_skill(name, cfg,
                        lambda f, m: print(f"[{f:4.0%}] {m}", file=sys.stderr, flush=True))
        print(json.dumps({k: r[k] for k in ("job_id", "best", "verdict", "runtime_ready", "wall_s")}, indent=1))
    elif cmd == "promote":
        print(promote(argv[2], argv[3], force="--force" in argv, regen_firmware="--no-firmware" not in argv))
    elif cmd == "eval":
        print(json.dumps(eval_installed(opt("--n", 50)), indent=1))
    elif cmd == "report":
        rs = [json.loads(_text(p)) for p in argv[2:]]
        print(write_report(rs))
    else:
        print(json.dumps(list_skills(), indent=1))


if __name__ == "__main__":
    main(sys.argv)
