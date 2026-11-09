"""Trainer: runs training/api.py jobs (lqr | cem_gains | eval) in a subprocess, streams progress,
stores results in data/train/<job_id>.json."""
from __future__ import annotations

import asyncio
import json
import logging
import sys
import time
from pathlib import Path
from typing import Any, Callable, Dict, Optional

log = logging.getLogger("studio.trainer")

KINDS = ("lqr", "cem_gains", "eval")
Emit = Callable[[Dict[str, Any]], None]


class Trainer:
    def __init__(self, repo_root: Path, data_dir: Path, emit: Emit) -> None:
        self.repo_root = Path(repo_root)
        self.dir = Path(data_dir) / "train"
        self.emit = emit
        self.jobs: Dict[str, Dict[str, Any]] = {}
        self._procs: Dict[str, asyncio.subprocess.Process] = {}
        self._tasks: Dict[str, asyncio.Task] = {}
        self._n = 0

    @property
    def available(self) -> bool:
        return (self.repo_root / "training" / "api.py").is_file()

    def _update(self, job: Dict[str, Any], **kw: Any) -> None:
        job.update(kw)
        self.emit({"type": "train", **job})

    def start(self, kind: str, config: Optional[Dict[str, Any]] = None) -> str:
        self._n += 1
        job_id = time.strftime("%Y%m%d-%H%M%S") + f"-{self._n}"
        job: Dict[str, Any] = {"job_id": job_id, "kind": kind, "status": "queued", "progress": 0.0,
                               "metrics": {}, "result": {}}
        self.jobs[job_id] = job
        if not self.available:
            self._update(job, status="unavailable", result={"error": "training/api.py not found"})
            return job_id
        if kind not in KINDS:
            self._update(job, status="failed", result={"error": f"unknown kind {kind!r}"})
            return job_id
        self._update(job)
        self._tasks[job_id] = asyncio.create_task(self._run(job, config or {}))
        return job_id

    async def _run(self, job: Dict[str, Any], config: Dict[str, Any]) -> None:
        job_id = job["job_id"]
        studio_dir = Path(__file__).resolve().parent.parent
        proc = await asyncio.create_subprocess_exec(
            sys.executable, "-m", "perceptx_studio.train_worker", str(self.repo_root), job["kind"],
            cwd=str(studio_dir), stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE,
            stderr=asyncio.subprocess.PIPE, limit=1 << 22)
        self._procs[job_id] = proc
        assert proc.stdin and proc.stdout and proc.stderr
        proc.stdin.write(json.dumps(config).encode())
        proc.stdin.close()
        err_task = asyncio.create_task(proc.stderr.read())
        self._update(job, status="running")
        log.info("train job %s (%s) started", job_id, job["kind"])
        result: Optional[Dict[str, Any]] = None
        error: Optional[str] = None
        last_emit = 0.0
        try:
            async for raw in proc.stdout:
                try:
                    ev = json.loads(raw)
                except ValueError:
                    continue
                if ev.get("event") == "progress":
                    if ev.get("progress") is not None:
                        job["progress"] = ev["progress"]
                    job["metrics"] = ev.get("metrics") or job["metrics"]
                    now = time.monotonic()
                    if now - last_emit >= 0.1:  # ≤10 Hz to the UI
                        last_emit = now
                        self._update(job)
                elif ev.get("event") == "result":
                    result = ev.get("result") or {}
                elif ev.get("event") == "error":
                    error = ev.get("error")
            rc = await proc.wait()
            stderr = (await err_task).decode("utf-8", "replace")
        except asyncio.CancelledError:
            proc.kill()
            await proc.wait()
            self._update(job, status="aborted")
            raise
        finally:
            self._procs.pop(job_id, None)
            self._tasks.pop(job_id, None)
        if result is not None and rc == 0:
            self._save(job, config, result)
            self._update(job, status="done", progress=1.0, result=result)
            log.info("train job %s done", job_id)
        else:
            msg = error or (stderr.strip().splitlines() or [f"exit code {rc}"])[-1]
            self._update(job, status="failed", result={"error": msg})
            log.error("train job %s failed: %s", job_id, msg)

    def _save(self, job: Dict[str, Any], config: Dict[str, Any], result: Dict[str, Any]) -> None:
        try:
            self.dir.mkdir(parents=True, exist_ok=True)
            path = self.dir / f"{job['job_id']}.json"
            path.write_text(json.dumps({"job_id": job["job_id"], "kind": job["kind"], "config": config,
                                        "metrics": job["metrics"], "result": result}, indent=2, default=str))
            result.setdefault("file", str(path))
        except OSError as e:
            log.error("could not store train result: %s", e)

    async def shutdown(self) -> None:
        for t in list(self._tasks.values()):
            t.cancel()
        for t in list(self._tasks.values()):
            try:
                await t
            except (asyncio.CancelledError, Exception):
                pass
