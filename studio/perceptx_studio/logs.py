"""Ring buffer of log lines shared by every Studio component, broadcast to UI clients."""
from __future__ import annotations

import collections
import logging
import time
from typing import Any, Callable, Deque, Dict, List, Optional

LEVELS = ["debug", "info", "warn", "error"]


def level_name(level: Any) -> str:
    """Normalize an int (FWP1 LOG level / logging level) or string to debug|info|warn|error."""
    if isinstance(level, str):
        lv = level.lower()
        return "warn" if lv == "warning" else (lv if lv in LEVELS else "info")
    try:
        n = int(level)
    except (TypeError, ValueError):
        return "info"
    if n >= 10:  # python logging levels
        return "error" if n >= 40 else "warn" if n >= 30 else "info" if n >= 20 else "debug"
    return LEVELS[max(0, min(3, n))]


class LogBuffer:
    """Keeps the last `maxlen` log entries; calls `sink` for each new one."""

    def __init__(self, maxlen: int = 2000) -> None:
        self.lines: Deque[Dict[str, Any]] = collections.deque(maxlen=maxlen)
        self.sink: Optional[Callable[[Dict[str, Any]], None]] = None

    def add(self, level: Any, text: str, source: str = "studio", t: Optional[float] = None) -> Dict[str, Any]:
        entry = {"type": "log", "level": level_name(level), "text": str(text), "source": source,
                 "t": round(t if t is not None else time.time(), 3)}
        self.lines.append(entry)
        if self.sink is not None:
            try:
                self.sink(entry)
            except Exception:  # never let logging break the caller
                pass
        return entry

    def snapshot(self) -> List[Dict[str, Any]]:
        """History for a (re)connecting client, marked `replay`: shown in Logs, never popped up again."""
        return [{**e, "replay": True} for e in self.lines]


class BufferHandler(logging.Handler):
    """Routes Python `logging` records of the studio into the LogBuffer."""

    def __init__(self, buf: LogBuffer) -> None:
        super().__init__(logging.DEBUG)
        self.buf = buf

    def emit(self, record: logging.LogRecord) -> None:
        try:
            self.buf.add(record.levelno, record.getMessage(), "studio", record.created)
        except Exception:
            self.handleError(record)
