"""Recorder: STATE + commands → data/recordings/<timestamp>.jsonl (one JSON object per line)."""
from __future__ import annotations

import json
import logging
import time
from pathlib import Path
from typing import Any, Dict, IO, Optional

log = logging.getLogger("studio.recorder")


class Recorder:
    def __init__(self, data_dir: Path) -> None:
        self.dir = Path(data_dir) / "recordings"
        self.file: Optional[Path] = None
        self._fh: Optional[IO[str]] = None
        self._t0 = 0.0
        self.lines = 0

    @property
    def active(self) -> bool:
        return self._fh is not None

    def status(self) -> Dict[str, Any]:
        return {"active": self.active, "file": str(self.file) if self.file else None,
                "duration_s": round(time.time() - self._t0, 1) if self.active else 0.0}

    def start(self, meta: Optional[Dict[str, Any]] = None) -> None:
        if self.active:
            return
        self.dir.mkdir(parents=True, exist_ok=True)
        self.file = self.dir / (time.strftime("%Y%m%d-%H%M%S") + ".jsonl")
        self._fh = open(self.file, "a", buffering=1 << 16)
        self._t0 = time.time()
        self.lines = 0
        self._write({"kind": "meta", **(meta or {})})
        log.info("recording → %s", self.file)

    def stop(self) -> None:
        if self._fh is None:
            return
        self._fh.close()
        self._fh = None
        log.info("recording stopped (%d lines, %s)", self.lines, self.file)

    def state(self, d: Dict[str, Any]) -> None:
        if self._fh is not None:
            self._write({"kind": "state", **{k: v for k, v in d.items() if k != "type"}})

    def command(self, d: Dict[str, Any]) -> None:
        if self._fh is not None:
            self._write({"kind": "cmd", **d})

    def event(self, kind: str, d: Dict[str, Any]) -> None:
        if self._fh is not None:
            self._write({"kind": kind, **d})

    def _write(self, d: Dict[str, Any]) -> None:
        assert self._fh is not None
        try:
            self._fh.write(json.dumps({"t": round(time.time(), 4), **d}, separators=(",", ":")) + "\n")
            self.lines += 1
        except OSError as e:  # disk full etc: stop rather than spam
            log.error("recording write failed (%s); stopping", e)
            try:
                self._fh.close()
            finally:
                self._fh = None
