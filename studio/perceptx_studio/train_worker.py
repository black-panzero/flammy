"""Subprocess entry point for training jobs:

    python3 -m perceptx_studio.train_worker <robots/<id>/training/jobs.py> <kind> [<robot id>]

Run with the robot package as cwd and studio/ on PYTHONPATH. Reads the JSON config on stdin, imports
jobs.py by path (its folder goes on sys.path so it can import its sibling scripts), calls
JOBS[kind]["run"](config, progress_cb), and prints JSON lines on stdout:
{"event":"progress","progress":p,"metrics":{...}} … then {"event":"result","result":{...}} or
{"event":"error","error":"..."}.
"""
from __future__ import annotations

import importlib.util
import json
import os
import sys
import traceback
from typing import Any, Dict

_out = sys.stdout


def _emit(d: Dict[str, Any]) -> None:
    _out.write(json.dumps(d, default=_default) + "\n")
    _out.flush()


def _default(o: Any) -> Any:
    try:
        import numpy as np  # type: ignore
        if isinstance(o, np.ndarray):
            return o.tolist()
        if isinstance(o, np.generic):
            return o.item()
    except ImportError:
        pass
    return str(o)


def progress_cb(*args: Any, **kwargs: Any) -> None:
    """Accepts cb(progress), cb(progress, metrics), cb({"progress":..,"metrics":..}) or kwargs."""
    progress: Any = kwargs.get("progress")
    metrics: Any = kwargs.get("metrics")
    if args and isinstance(args[0], dict):
        d = args[0]
        progress = d.get("progress", progress)
        metrics = d.get("metrics", {k: v for k, v in d.items() if k != "progress"})
    else:
        if args:
            progress = args[0]
        if len(args) > 1:
            metrics = args[1]
    try:
        progress = max(0.0, min(1.0, float(progress)))
    except (TypeError, ValueError):
        progress = None
    _emit({"event": "progress", "progress": progress, "metrics": metrics if isinstance(metrics, dict) else {}})


def load_jobs(path: str, robot_id: str) -> Dict[str, Any]:
    here = os.path.dirname(os.path.abspath(path))
    if here not in sys.path:
        sys.path.insert(0, here)
    spec = importlib.util.spec_from_file_location(f"perceptx_robot_{robot_id}_jobs", path)
    if spec is None or spec.loader is None:
        raise ImportError(f"cannot import {path}")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    jobs = getattr(mod, "JOBS", None)
    if not isinstance(jobs, dict):
        raise TypeError(f"{path} has no JOBS dict")
    return jobs


def main() -> int:
    path, kind = sys.argv[1], sys.argv[2]
    robot_id = sys.argv[3] if len(sys.argv) > 3 else os.path.basename(os.path.dirname(os.path.dirname(path)))
    config = json.loads(sys.stdin.read() or "{}")
    sys.stdout = sys.stderr  # keep library prints off the JSON channel
    try:
        jobs = load_jobs(path, robot_id)
        if kind not in jobs:
            raise KeyError(f"unknown job kind {kind!r} (have {', '.join(jobs)})")
        result = jobs[kind]["run"](config, progress_cb)
        _emit({"event": "result", "result": result if isinstance(result, dict) else {"value": result}})
        return 0
    except Exception as e:
        traceback.print_exc()
        _emit({"event": "error", "error": f"{type(e).__name__}: {e}"})
        return 1


if __name__ == "__main__":
    sys.exit(main())
