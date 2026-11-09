"""Subprocess entry point for training jobs: `python3 -m perceptx_studio.train_worker <repo_root> <kind>`
reads the JSON config on stdin, runs training/api.py:run_job, and prints JSON lines on stdout:
{"event":"progress","progress":p,"metrics":{...}} … then {"event":"result","result":{...}} or
{"event":"error","error":"..."}.
"""
from __future__ import annotations

import json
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


def main() -> int:
    root, kind = sys.argv[1], sys.argv[2]
    config = json.loads(sys.stdin.read() or "{}")
    sys.path.insert(0, root)
    sys.stdout = sys.stderr  # keep library prints off the JSON channel
    try:
        from training import api  # type: ignore
        result = api.run_job(kind, config, progress_cb)
        _emit({"event": "result", "result": result if isinstance(result, dict) else {"value": result}})
        return 0
    except Exception as e:
        traceback.print_exc()
        _emit({"event": "error", "error": f"{type(e).__name__}: {e}"})
        return 1


if __name__ == "__main__":
    sys.exit(main())
