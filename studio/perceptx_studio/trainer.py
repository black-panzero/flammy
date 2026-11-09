"""Trainer: runs the active workspace's training jobs (robots/<id>/training/jobs.py JOBS) in a subprocess
(train_worker), streams progress, stores results in data/workspaces/<id>/train/<job_id>.json."""
from __future__ import annotations

import asyncio
import json
import logging
import os
import sys
import time
from pathlib import Path
from typing import Any, Callable, Dict, Optional

from .workspace import Workspace, iso

log = logging.getLogger("studio.trainer")

Emit = Callable[[Dict[str, Any]], None]
STUDIO_DIR = Path(__file__).resolve().parent.parent


class Trainer:
    def __init__(self, emit: Emit, workspace: Optional[Workspace] = None) -> None:
        self.emit = emit
        self.workspace = workspace
        self.jobs: Dict[str, Dict[str, Any]] = {}
        self._procs: Dict[str, asyncio.subprocess.Process] = {}
        self._tasks: Dict[str, asyncio.Task] = {}
        self._n = 0

    def bind(self, workspace: Workspace) -> None:
        """Make `workspace` the one new jobs resolve against (call after stop_all on a switch)."""
        self.workspace = workspace

    @property
    def available(self) -> bool:
        return self.workspace is not None and self.workspace.jobs_file() is not None

    @property
    def busy(self) -> bool:
        return any(not t.done() for t in self._tasks.values())

    def jobs_for(self, robot_id: str) -> list:
        return [j for j in self.jobs.values() if j.get("robot") == robot_id]

    def _update(self, job: Dict[str, Any], **kw: Any) -> None:
        job.update(kw)
        self.emit({"type": "train", **job})

    def start(self, kind: str, config: Optional[Dict[str, Any]] = None) -> str:
        self._n += 1
        ws = self.workspace
        job_id = time.strftime("%Y%m%d-%H%M%S") + f"-{self._n}"
        job: Dict[str, Any] = {"job_id": job_id, "kind": kind, "status": "queued", "progress": 0.0,
                               "metrics": {}, "result": {}, "robot": ws.id if ws else None}
        self.jobs[job_id] = job
        if ws is None or not self.available:
            name = ws.name if ws else "this robot"
            self._update(job, status="unavailable", result={"error": f"{name} has no training/jobs.py"})
            return job_id
        jobs = ws.jobs()
        if kind not in jobs:
            why = ws.training().get("error") or f"unknown kind {kind!r} (have {', '.join(jobs) or 'none'})"
            self._update(job, status="failed", result={"error": why})
            return job_id
        cfg = {**(jobs[kind].get("config") or {}), **(config or {})}
        self._update(job)
        self._tasks[job_id] = asyncio.create_task(self._run(job, ws, cfg))
        return job_id

    async def _run(self, job: Dict[str, Any], ws: Workspace, config: Dict[str, Any]) -> None:
        job_id = job["job_id"]
        jobs_file = ws.jobs_file()
        assert jobs_file is not None
        env = dict(os.environ)
        env["PYTHONPATH"] = os.pathsep.join([str(STUDIO_DIR)] + ([env["PYTHONPATH"]] if env.get("PYTHONPATH") else []))
        proc = await asyncio.create_subprocess_exec(
            sys.executable, "-m", "perceptx_studio.train_worker", str(jobs_file), job["kind"], ws.id,
            cwd=str(ws.pkg_dir), env=env, stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE,
            stderr=asyncio.subprocess.PIPE, limit=1 << 22)
        self._procs[job_id] = proc
        assert proc.stdin and proc.stdout and proc.stderr
        proc.stdin.write(json.dumps(config).encode())
        proc.stdin.close()
        err_task = asyncio.create_task(proc.stderr.read())
        self._update(job, status="running")
        log.info("train job %s (%s/%s) started", job_id, ws.id, job["kind"])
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
            if proc.returncode is None:
                proc.kill()
            await proc.wait()
            err_task.cancel()
            self._update(job, status="aborted")
            raise
        finally:
            self._procs.pop(job_id, None)
            self._tasks.pop(job_id, None)
        if result is not None and rc == 0:
            job.update(status="done", progress=1.0)
            self._save(ws, job, config, result)
            self._update(job, result=result)
            log.info("train job %s done", job_id)
        else:
            msg = error or (stderr.strip().splitlines() or [f"exit code {rc}"])[-1]
            job.update(status="failed")
            self._save(ws, job, config, {"error": msg})
            self._update(job, result={"error": msg})
            log.error("train job %s failed: %s", job_id, msg)

    def _save(self, ws: Workspace, job: Dict[str, Any], config: Dict[str, Any], result: Dict[str, Any]) -> None:
        try:
            d = ws.data_dir / "train"
            d.mkdir(parents=True, exist_ok=True)
            path = d / f"{job['job_id']}.json"
            path.write_text(json.dumps({"job_id": job["job_id"], "robot": ws.id, "kind": job["kind"],
                                        "status": job["status"], "finished_at": iso(), "config": config,
                                        "metrics": job["metrics"], "result": result}, indent=2, default=str))
            result.setdefault("file", str(path))
        except OSError as e:
            log.error("could not store train result: %s", e)

    async def stop_all(self) -> int:
        """Abort every running job (workspace switch / shutdown). Returns how many were stopped."""
        tasks = [t for t in self._tasks.values() if not t.done()]
        for t in tasks:
            t.cancel()
        for t in tasks:
            try:
                await t
            except (asyncio.CancelledError, Exception):
                pass
        return len(tasks)

    async def shutdown(self) -> None:
        await self.stop_all()
