"""Hot reload for a Studio that is being worked on (docs/HOT_RELOAD.md).

A watcher thread polls the files Studio serves and runs, and tells every open browser page over
Server-Sent Events (GET /api/hot, served by http_static):

    css     a stylesheet under web/ changed            -> the page swaps that stylesheet in place
    page    any other web file or served robot file    -> the page reloads itself
    ports   a USB serial board was plugged or removed   -> the Firmware page rescans its ports
    notice  a note for the person at the screen (a server restart is waiting, or was refused)

Changes to what the server itself runs (its Python, a robot.yaml, a model, parameter defaults) are handed to
`on_server` so `__main__` can restart the process; pages notice the new `boot` id when they reconnect and reload.
Standard library only; nothing here runs unless `HUB.start()` is called (the tests never call it).
"""
from __future__ import annotations

import glob
import logging
import os
import queue
import threading
import time
from pathlib import Path
from typing import Callable, Dict, Iterator, List, Optional, Tuple

log = logging.getLogger("studio.hot")

POLL_S = 0.5          # how often the files are looked at
QUIET_S = 0.4         # a burst of saves (an editor, a model export) is reported once it has been quiet this long
SERVER_QUIET_S = 1.5  # ... and longer before a server restart, which costs more
SKIP_DIRS = {"__pycache__", "node_modules", ".git", ".pio", "build"}
SKIP_SUFFIX = ("~", ".swp", ".swx", ".tmp", ".pyc", ".part", ".lock")
# robot package folders: files the browser fetches (reload the page) and files the server reads (restart it)
ROBOT_PAGE = ("ui", "docs", "cad/renders", "meshes", "urdf")
ROBOT_SERVER = ("mjcf", "params", "sim", "training")
ROBOT_SERVER_FILES = ("robot.yaml",)
SERIAL_GLOBS = ("/dev/ttyUSB*", "/dev/ttyACM*", "/dev/cu.usb*")


def _walk(root: Path, suffixes: Optional[Tuple[str, ...]] = None) -> Iterator[Tuple[str, float, int]]:
    stack = [str(root)]
    while stack:
        d = stack.pop()
        try:
            with os.scandir(d) as it:
                for e in it:
                    if e.name.startswith(".") or e.name.endswith(SKIP_SUFFIX):
                        continue
                    try:
                        if e.is_dir(follow_symlinks=False):
                            if e.name not in SKIP_DIRS:
                                stack.append(e.path)
                        elif suffixes is None or e.name.endswith(suffixes):
                            st = e.stat()
                            yield e.path, st.st_mtime, st.st_size
                    except OSError:
                        continue
        except OSError:
            continue


class Hub:
    def __init__(self) -> None:
        self.boot = f"{os.getpid()}-{int(time.time() * 1000)}"
        self.enabled = False
        self.on_server: Optional[Callable[[List[str]], None]] = None
        self._subs: List["queue.Queue"] = []
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._web: Optional[Path] = None
        self._robots: Optional[Path] = None
        self._code: List[Path] = []
        self.notice: Optional[dict] = None      # the standing notice, repeated to pages that connect later

    # ------------------------------------------------------------------ subscribers (http threads)
    def subscribe(self) -> "queue.Queue":
        q: "queue.Queue" = queue.Queue(maxsize=64)
        with self._lock:
            self._subs.append(q)
        return q

    def unsubscribe(self, q: "queue.Queue") -> None:
        with self._lock:
            if q in self._subs:
                self._subs.remove(q)

    def publish(self, event: Optional[dict]) -> None:
        if event and event.get("kind") == "notice":
            self.notice = event if event.get("text") else None
        with self._lock:
            subs = list(self._subs)
        for q in subs:
            try:
                q.put_nowait(event)
            except queue.Full:      # a page that stopped reading: it reloads when it reconnects anyway
                pass

    # ------------------------------------------------------------------ watcher
    def start(self, web_dir: Path, robots_dir: Optional[Path] = None, code_dirs: Optional[List[Path]] = None,
              on_server: Optional[Callable[[List[str]], None]] = None) -> None:
        self._web, self._robots = Path(web_dir), Path(robots_dir) if robots_dir else None
        self._code, self.on_server = [Path(c) for c in (code_dirs or [])], on_server
        self.enabled = True
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="hot-reload", daemon=True)
        self._thread.start()
        log.info("hot reload on: pages reload when %s or a robot package changes", self._web)

    def stop(self) -> None:
        self.enabled = False
        self._stop.set()
        self.publish(None)          # ends every open /api/hot stream

    def _scan(self) -> Dict[str, Tuple[str, float, int]]:
        """path -> (class, mtime, size); class is css / page / server."""
        out: Dict[str, Tuple[str, float, int]] = {}
        if self._web is not None:
            for p, m, s in _walk(self._web):
                out[p] = ("css" if p.endswith(".css") else "page", m, s)
        if self._robots is not None and self._robots.is_dir():
            try:
                pkgs = [d for d in self._robots.iterdir() if d.is_dir() and not d.name.startswith(".")]
            except OSError:
                pkgs = []
            for pkg in pkgs:
                for sub in ROBOT_PAGE:
                    for p, m, s in _walk(pkg / sub):
                        out[p] = ("page", m, s)
                for sub in ROBOT_SERVER:
                    for p, m, s in _walk(pkg / sub, (".py", ".xml", ".json", ".yaml", ".yml")):
                        out[p] = ("server", m, s)
                for name in ROBOT_SERVER_FILES:
                    try:
                        st = (pkg / name).stat()
                        out[str(pkg / name)] = ("server", st.st_mtime, st.st_size)
                    except OSError:
                        pass
        for c in self._code:
            for p, m, s in _walk(c, (".py",)):
                out[p] = ("server", m, s)
        return out

    @staticmethod
    def _serial() -> Tuple[str, ...]:
        return tuple(sorted(p for g in SERIAL_GLOBS for p in glob.glob(g)))

    def _run(self) -> None:
        seen, serial = self._scan(), self._serial()
        pending: Dict[str, str] = {}        # changed path -> class, waiting for the burst to end
        last_change = 0.0
        while not self._stop.wait(POLL_S):
            try:
                now_serial = self._serial()
                if now_serial != serial:
                    serial = now_serial
                    self.publish({"kind": "ports", "ports": list(serial)})
                cur = self._scan()
                for p, v in cur.items():
                    if seen.get(p, (None, None, None))[1:] != v[1:]:
                        pending[p] = v[0]
                for p, v in seen.items():
                    if p not in cur:
                        pending[p] = v[0]
                if cur != seen:
                    last_change = time.monotonic()
                seen = cur
                if not pending:
                    continue
                quiet = time.monotonic() - last_change
                kinds = set(pending.values())
                if quiet < (SERVER_QUIET_S if "server" in kinds else QUIET_S):
                    continue
                paths, pending = pending, {}
                server = sorted(p for p, k in paths.items() if k == "server")
                if server and self.on_server is not None:
                    self.on_server(server)          # the restart reloads every page; nothing more to send
                    if kinds == {"server"}:
                        continue
                web = self._web
                rel = lambda p: os.path.relpath(p, web) if web and p.startswith(str(web)) else p  # noqa: E731
                if "page" in kinds:
                    files = sorted(rel(p) for p, k in paths.items() if k == "page")
                    log.info("hot reload: %s changed, reloading pages", ", ".join(files[:3]) + (" …" if len(files) > 3 else ""))
                    self.publish({"kind": "page", "files": files[:20]})
                elif "css" in kinds:
                    files = sorted(rel(p) for p, k in paths.items() if k == "css")
                    log.info("hot reload: %s changed, restyling pages", ", ".join(files[:3]))
                    self.publish({"kind": "css", "files": files})
            except Exception:  # noqa: BLE001  (never let the watcher die quietly)
                log.exception("hot reload watcher")


HUB = Hub()
