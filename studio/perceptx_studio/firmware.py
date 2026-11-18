"""Firmware tool (docs/WORKSPACES.md §3, protocol/STUDIO_API.md "Firmware"): build / flash / test / clean a
workspace's PlatformIO project from Studio, list serial ports and run a serial monitor.

- `FirmwareTool` (one per workspace): the project dir from the manifest's `workspace.firmware.project`, the envs in
  platformio.ini, the pio executable, the commands, and the job history (data/workspaces/<id>/firmware/history.json).
- `FirmwareRunner` (one per Studio): runs ONE job at a time in its own process group, streams every output line as
  `firmware_log`, reports `firmware_job` (running → done | failed | cancelled) with a parsed summary (RAM / Flash use,
  test counts), and owns the serial monitor (`SerialMonitor`, plain termios + os, no pyserial).

pio commands that touch .pio/ (build, upload, clean, pio test) run under `flock /tmp/perceptx_pio.lock`, the lock
the other repo tools share, so a Studio build waits for (and never collides with) another build.
The pio executable is $PERCEPTX_PIO, else ~/.local/bin/pio, else `pio` on PATH (tests inject a fake one).
"""
from __future__ import annotations

import asyncio
import errno
import json
import logging
import os
import re
import shutil
import signal
import sys
import tempfile
import time
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional

try:  # POSIX only; on Windows the USB serial features are off and the Wi-Fi (UDP) link still works
    import fcntl
    import termios
except ImportError:  # pragma: no cover (Windows)
    fcntl = termios = None  # type: ignore[assignment]

from .workspace import Workspace, iso, platformio_envs, read_json, write_json

log = logging.getLogger("studio.firmware")

Emit = Callable[[Dict[str, Any]], None]
HISTORY_N = 20
LOG_KEEP = 4000                   # lines of the current / last job kept for clients that connect late
LOCK_PATH = os.environ.get("PERCEPTX_PIO_LOCK", "/tmp/perceptx_pio.lock" if os.name == "posix"
                           else os.path.join(tempfile.gettempdir(), "perceptx_pio.lock"))
ACTIONS = ("build", "upload", "clean", "test")
LOCKED = ("build", "upload", "clean")       # + `test` when it runs through pio
# USB bridges ESP32 dev boards use (VID, PID) -> label
ESP32_USB = {(0x10C4, 0xEA60): "CP210x", (0x1A86, 0x7523): "CH340", (0x1A86, 0x55D4): "CH9102",
             (0x303A, 0x1001): "ESP32-S3 USB", (0x0403, 0x6001): "FTDI"}
LIKELY_ESP32 = {(0x10C4, 0xEA60), (0x1A86, 0x7523), (0x303A, 0x1001), (0x1A86, 0x55D4)}
_RATES = (9600, 19200, 38400, 57600, 115200, 230400, 460800, 500000, 576000, 921600, 1000000, 1500000, 2000000)
BAUDS = ({r: getattr(termios, f"B{r}") for r in _RATES if hasattr(termios, f"B{r}")} if termios is not None
         else {r: r for r in _RATES})
ANSI = re.compile(r"\x1b\[[0-9;?]*[ -/]*[@-~]")
RE_MEM = re.compile(r"^(RAM|Flash):\s*\[[^\]]*\]\s*([\d.]+)%\s*\(used (\d+) bytes from (\d+) bytes\)")
RE_PIO_TESTS = re.compile(r"(\d+) test cases?:\s*(.*?)\s+in\s+[\d:.]+")
RE_PIO_COUNT = re.compile(r"(\d+)\s+(succeeded|passed|failed|errored|ignored|skipped)")
RE_UNITY = re.compile(r"^(\d+) Tests (\d+) Failures (\d+) Ignored")
RE_ERROR = re.compile(r"(\berror:|\*\*\* \[|Error: |\bFAILED\b|:FAIL\b|undefined reference)", re.I)


OTA_PASSWORD = "flamy1234"      # the firmware's SOFTAP_PASSWORD (flamy_config.h)
OTA_HOST_PORT = 3233            # the robot connects back to this TCP port on this computer (allow it in the firewall)


def is_ip(s: str) -> bool:
    return bool(re.match(r"^\d{1,3}(\.\d{1,3}){3}(:\d+)?$", s.strip()))


def find_pio(override: Optional[str] = None) -> Optional[str]:
    for cand in (override, os.environ.get("PERCEPTX_PIO")):
        if cand:
            return str(cand)
    local = Path.home() / ".local" / "bin" / "pio"
    if local.is_file() and os.access(local, os.X_OK):
        return str(local)
    return shutil.which("pio") or shutil.which("platformio")


def strip_ansi(s: str) -> str:
    return ANSI.sub("", s)


# ====================================================================== output parsing
def new_summary() -> Dict[str, Any]:
    return {"ram_pct": None, "flash_pct": None, "ram_bytes": None, "flash_bytes": None,
            "ram_total": None, "flash_total": None, "tests_passed": None, "tests_failed": None, "error": None}


def parse_line(summary: Dict[str, Any], line: str) -> None:
    """Fold one output line into a job summary (RAM / Flash, test counts, first error)."""
    s = strip_ansi(line).strip()
    if not s:
        return
    m = RE_MEM.match(s)
    if m:
        k = m.group(1).lower()
        summary[f"{k}_pct"] = float(m.group(2))
        summary[f"{k}_bytes"] = int(m.group(3))
        summary[f"{k}_total"] = int(m.group(4))
        return
    m = RE_PIO_TESTS.search(s)
    if m:  # pio test: "==== 31 test cases: 2 failed, 27 succeeded in 00:00:02.360 ===="
        counts = {w: int(n) for n, w in RE_PIO_COUNT.findall(m.group(2))}
        summary["tests_passed"] = counts.get("succeeded", 0) + counts.get("passed", 0)
        summary["tests_failed"] = counts.get("failed", 0) + counts.get("errored", 0)
        return
    m = RE_UNITY.match(s)
    if m:  # Unity / native_run.sh, one per suite: "8 Tests 1 Failures 0 Ignored" (summed)
        n, f = int(m.group(1)), int(m.group(2))
        summary["tests_passed"] = (summary["tests_passed"] or 0) + n - f
        summary["tests_failed"] = (summary["tests_failed"] or 0) + f
        return
    if RE_ERROR.search(s) and "[SUCCESS]" not in s and not re.search(r"\b0 (failed|errors?)\b", s):
        cur = summary.get("error")
        # a compiler / linker message beats the generic "*** [x.o] Error 1" / "[FAILED]" lines around it
        if cur is None or (_specific(s) and not _specific(cur)):
            summary["error"] = s[:300]


def _specific(s: str) -> bool:
    return bool(re.search(r"\berror:|undefined reference|:FAIL\b", s, re.I))


# ====================================================================== per-workspace tool
class FirmwareTool:
    """A workspace's PlatformIO project: envs, commands, history. Cheap; no processes here."""

    def __init__(self, ws: Workspace, pio: Optional[str] = None) -> None:
        self.ws = ws
        self.pio_override = pio
        fw = ws.ws.get("firmware") or {}
        self.project = ws.pkg_dir / str(fw.get("project", "firmware"))
        self.ini = self.project / "platformio.ini"
        self.history_file = ws.data_dir / "firmware" / "history.json"

    @property
    def pio(self) -> Optional[str]:
        return find_pio(self.pio_override)

    @property
    def exists(self) -> bool:
        return self.ini.is_file()

    def envs(self) -> List[str]:
        return [e for e in self.ws.firmware()["envs"] if e != "native"]

    def has_native(self) -> bool:
        return "native" in platformio_envs(self.ini, include_native=True)

    def native_script(self) -> Optional[Path]:
        f = self.project / "test" / "native_run.sh"
        return f if f.is_file() else None

    def monitor_baud(self) -> int:
        return int(self.ws.firmware()["monitor_baud"])

    def command(self, action: str, env: Optional[str], port: Optional[str] = None) -> Dict[str, Any]:
        """{argv, env, locked, label} for an action, or raises ValueError with the reason."""
        if not self.exists:
            raise ValueError(f"{self.ws.name} has no firmware project yet (robots/{self.ws.id}/"
                             f"{self.project.relative_to(self.ws.pkg_dir)}/platformio.ini)")
        pio = self.pio
        if action == "test":
            if pio and self.has_native():
                return {"argv": [pio, "test", "-e", "native"], "env": "native", "locked": True,
                        "label": "pio test -e native"}
            script = self.native_script()
            if script:
                return {"argv": ["bash", str(script)], "env": "native", "locked": False,
                        "label": f"test/{script.name}"}
            raise ValueError("no native tests ([env:native] + PlatformIO, or test/native_run.sh)")
        if not pio:
            raise ValueError("PlatformIO not found (install it: pip install platformio, or set PERCEPTX_PIO)")
        envs = self.envs()
        env = env or self.ws.firmware()["default_env"]
        if env not in envs:
            raise ValueError(f"unknown env {env!r} (have {', '.join(envs) or 'none'})")
        argv = [pio, "run", "-e", env]
        extra_env: Dict[str, str] = {}
        if action == "upload":
            if port and is_ip(str(port)):       # over Wi-Fi: ArduinoOTA in the firmware (link_udp.cpp start_ota)
                port = str(port).split(":")[0]
                extra_env = {"PLATFORMIO_UPLOAD_PROTOCOL": "espota", "PLATFORMIO_UPLOAD_FLAGS": f"--auth={OTA_PASSWORD}\n--host_port={OTA_HOST_PORT}"}
            argv += ["-t", "upload"] + (["--upload-port", str(port)] if port else [])
        elif action == "clean":
            argv += ["-t", "clean"]
        elif action != "build":
            raise ValueError(f"unknown firmware action {action!r}")
        label = " ".join(["pio"] + argv[1:]) + (" (over Wi-Fi)" if extra_env else "")
        return {"argv": argv, "env": env, "locked": True, "label": label, "extra_env": extra_env}

    # ------------------------------------------------------------------ history
    def history(self) -> List[Dict[str, Any]]:
        d = read_json(self.history_file, [])
        return d if isinstance(d, list) else []

    def add_history(self, job: Dict[str, Any]) -> List[Dict[str, Any]]:
        keep = {k: job.get(k) for k in ("job_id", "action", "env", "port", "status", "started", "finished",
                                        "duration_s", "exit_code", "summary", "command")}
        h = [keep] + [j for j in self.history() if j.get("job_id") != job.get("job_id")]
        h = h[:HISTORY_N]
        write_json(self.history_file, h)
        return h


# ====================================================================== serial monitor
class SerialError(Exception):
    pass


class SerialMonitor:
    """Raw 8N1 serial port on the event loop. Lines are batched to `on_lines` every ~50 ms."""

    def __init__(self, on_lines: Callable[[List[str], str], None], on_closed: Callable[[Optional[str]], None]) -> None:
        self.on_lines = on_lines
        self.on_closed = on_closed
        self.fd: Optional[int] = None
        self.port: Optional[str] = None
        self.baud = 0
        self._buf = b""
        self._pending: List[str] = []
        self._flush_h: Optional[asyncio.TimerHandle] = None
        self._partial_h: Optional[asyncio.TimerHandle] = None
        self.loop: Optional[asyncio.AbstractEventLoop] = None
        self.rx_bytes = 0

    @property
    def open(self) -> bool:
        return self.fd is not None

    def start(self, port: str, baud: int) -> None:
        if baud not in BAUDS:
            raise SerialError(f"unsupported baud {baud} (use {', '.join(map(str, BAUDS))})")
        if termios is None:
            raise SerialError("the serial monitor needs Linux (on Windows use the PlatformIO monitor)")
        self.close(None, notify=False)
        try:
            fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        except OSError as e:
            if e.errno == errno.EACCES:
                raise SerialError(f"permission denied on {port}: add yourself to the dialout group "
                                  "(sudo usermod -aG dialout $USER, then log in again)") from None
            if e.errno == errno.EBUSY:
                raise SerialError(f"{port} is busy (another monitor or an upload has it)") from None
            raise SerialError(f"cannot open {port}: {e.strerror}") from None
        try:
            a = termios.tcgetattr(fd)
            a[0] = 0                                                    # iflag: raw
            a[1] = 0                                                    # oflag: raw
            a[2] = (a[2] & ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | getattr(termios, "CRTSCTS", 0))) \
                | termios.CS8 | termios.CREAD | termios.CLOCAL
            a[2] &= ~termios.HUPCL                                      # don't reset the board on close
            a[3] = 0                                                    # lflag: no echo / canon / signals
            a[4] = a[5] = BAUDS[baud]
            a[6][termios.VMIN] = 0
            a[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, a)
            termios.tcflush(fd, termios.TCIFLUSH)
        except termios.error as e:
            os.close(fd)
            raise SerialError(f"{port} is not a serial port ({e})") from None
        self.fd, self.port, self.baud, self._buf, self.rx_bytes = fd, port, baud, b"", 0
        self.loop = asyncio.get_running_loop()
        self.loop.add_reader(fd, self._readable)

    def _readable(self) -> None:
        if self.fd is None:
            return
        try:
            data = os.read(self.fd, 65536)
        except BlockingIOError:
            return
        except OSError as e:  # EIO: the USB device went away
            self.close(f"{self.port} disconnected ({e.strerror})")
            return
        if not data:
            return
        self.rx_bytes += len(data)
        self._buf += data
        *lines, self._buf = re.split(rb"\r?\n", self._buf)
        for ln in lines:
            self._queue(ln)
        if len(self._buf) > 4096:
            self._queue(self._buf)
            self._buf = b""
        if self._partial_h:
            self._partial_h.cancel()
        if self._buf:  # a prompt without a newline: show it after a short quiet time
            self._partial_h = self.loop.call_later(0.25, self._flush_partial)

    def _flush_partial(self) -> None:
        self._partial_h = None
        if self._buf:
            self._queue(self._buf)
            self._buf = b""

    def _queue(self, raw: bytes) -> None:
        self._pending.append(raw.decode("utf-8", "replace").rstrip("\r"))
        if self._flush_h is None and self.loop is not None:
            self._flush_h = self.loop.call_later(0.05, self._flush)

    def _flush(self) -> None:
        self._flush_h = None
        if self._pending:
            lines, self._pending = self._pending, []
            self.on_lines(lines, "rx")

    def write(self, text: str, eol: str = "\n") -> int:
        if self.fd is None:
            raise SerialError("the serial monitor is not open")
        data = (text + eol).encode()
        sent, end = 0, time.monotonic() + 1.0
        while sent < len(data):
            try:
                sent += os.write(self.fd, data[sent:])
            except BlockingIOError:
                if time.monotonic() > end:
                    raise SerialError("serial write timed out") from None
                time.sleep(0.002)
            except OSError as e:
                self.close(f"{self.port} disconnected ({e.strerror})")
                raise SerialError(f"write failed: {e.strerror}") from None
        return sent

    def close(self, error: Optional[str] = None, notify: bool = True) -> None:
        fd, self.fd = self.fd, None
        for h in (self._partial_h, self._flush_h):
            if h:
                h.cancel()
        self._partial_h = self._flush_h = None
        if fd is None:
            return
        if self._buf:
            self._pending.append(self._buf.decode("utf-8", "replace"))
            self._buf = b""
        if self._pending:
            lines, self._pending = self._pending, []
            self.on_lines(lines, "rx")
        try:
            if self.loop:
                self.loop.remove_reader(fd)
        except Exception:
            pass
        try:
            os.close(fd)
        except OSError:
            pass
        if notify:
            self.on_closed(error)


# ====================================================================== runner (one per Studio)
class FirmwareRunner:
    def __init__(self, emit: Emit, pio: Optional[str] = None, lock_path: Optional[str] = None) -> None:
        self.emit = emit
        self.pio_override = pio
        self.lock_path = lock_path or LOCK_PATH
        self.tools: Dict[str, FirmwareTool] = {}
        self.job: Optional[Dict[str, Any]] = None     # current or last job
        self.lines: List[Dict[str, Any]] = []         # its output (last LOG_KEEP lines)
        self._proc: Optional[asyncio.subprocess.Process] = None
        self._task: Optional[asyncio.Task] = None
        self._n = 0
        self.monitor = SerialMonitor(self._on_serial, self._on_monitor_closed)
        self.monitor_robot: Optional[str] = None
        self._resume_monitor: Optional[Dict[str, Any]] = None
        self.on_finish: Optional[Callable[[Dict[str, Any]], None]] = None   # Studio: reconnect after an upload

    def tool(self, ws: Workspace) -> FirmwareTool:
        t = self.tools.get(ws.id)
        if t is None or t.ws is not ws:
            t = self.tools[ws.id] = FirmwareTool(ws, self.pio_override)
        return t

    @property
    def busy(self) -> bool:
        return self._task is not None and not self._task.done()

    def flashing(self) -> bool:
        return self.busy and bool(self.job) and self.job.get("action") == "upload"

    # ------------------------------------------------------------------ status message
    def status(self, ws: Workspace) -> Dict[str, Any]:
        """The extra fields of the `firmware` message for workspace `ws`."""
        t = self.tool(ws)
        job = self.job if self.job and self.job.get("robot") == ws.id else None
        return {"pio_path": t.pio, "has_native_tests": t.exists and (t.has_native() or t.native_script() is not None),
                "project_dir": str(t.project), "lock": self.lock_path,
                "history": t.history(), "job": dict(job) if job else None, "monitor": self.monitor_status(ws.id)}

    def monitor_status(self, robot: Optional[str] = None) -> Dict[str, Any]:
        mine = self.monitor.open and (robot is None or robot == self.monitor_robot)
        return {"open": bool(mine), "port": self.monitor.port if mine else None,
                "baud": self.monitor.baud if mine else None}

    def replay(self, robot: str) -> List[Dict[str, Any]]:
        """Messages that bring a late client up to date on the current / last job."""
        if not self.job or self.job.get("robot") != robot:
            return []
        out: List[Dict[str, Any]] = [{"type": "firmware_job", **self.job}]
        if self.lines:
            out.append({"type": "firmware_log", "robot": robot, "job_id": self.job["job_id"], "replay": True,
                        "lines": self.lines[-1500:]})
        return out

    # ------------------------------------------------------------------ jobs
    def _refuse(self, reply: Emit, ws: Workspace, action: str, env: Optional[str], reason: str) -> None:
        reply({"type": "firmware_job", "robot": ws.id, "job_id": None, "action": action, "env": env,
               "status": "refused", "reason": reason})

    def start(self, ws: Workspace, action: str, env: Optional[str] = None, port: Optional[str] = None,
              armed: bool = False, reply: Optional[Emit] = None) -> Optional[str]:
        """Start a job. Refusals go to `reply` (the requesting client) as firmware_job status "refused"."""
        reply = reply or self.emit
        if action not in ACTIONS:
            raise ValueError(f"unknown firmware action {action!r} (use {', '.join(ACTIONS)}, cancel, ports, "
                             "monitor, send, stop)")
        if self.busy:
            cur = self.job or {}
            self._refuse(reply, ws, action, env, f"{cur.get('action', 'a job')} {cur.get('env') or ''} is running "
                                                 "(one firmware job at a time); cancel it first".replace("  ", " "))
            return None
        if action == "upload" and armed:
            self._refuse(reply, ws, action, env, "Disarm first: the robot is armed")
            return None
        tool = self.tool(ws)
        try:
            cmd = tool.command(action, env, port)
        except ValueError as e:
            self._refuse(reply, ws, action, env, str(e))
            return None
        self._n += 1
        job_id = time.strftime("%Y%m%d-%H%M%S") + f"-{self._n}"
        job = {"robot": ws.id, "job_id": job_id, "action": action, "env": cmd["env"], "port": port,
               "status": "running", "started": iso(), "started_t": time.time(), "finished": None,
               "duration_s": None, "exit_code": None, "summary": new_summary(), "command": cmd["label"],
               "waiting_lock": False}
        self.job, self.lines = job, []
        if action == "upload" and self.monitor.open:
            # the port is needed for the upload; reopen the monitor afterwards
            self._resume_monitor = {"robot": self.monitor_robot, "port": self.monitor.port,
                                    "baud": self.monitor.baud}
            self.monitor.close("closed for the upload")
        self._task = asyncio.create_task(self._run(tool, job, cmd))
        return job_id

    def _job_msg(self) -> None:
        if self.job:
            self.emit({"type": "firmware_job", **self.job})

    def _line(self, job: Dict[str, Any], text: str, stream: str) -> None:
        text = text.rstrip("\r\n")
        if "\r" in text:  # progress redraws ("Writing at 0x... (40 %)"): keep the last frame
            text = text.rsplit("\r", 1)[-1] or text.replace("\r", "")
        if job.get("waiting_lock") and stream != "studio":
            job["waiting_lock"] = False
            self._job_msg()
        parse_line(job["summary"], text)
        self.lines.append({"line": text, "stream": stream})
        if len(self.lines) > LOG_KEEP:
            del self.lines[: len(self.lines) - LOG_KEEP]
        self.emit({"type": "firmware_log", "robot": job["robot"], "job_id": job["job_id"], "line": text,
                   "stream": stream})

    def _lock_busy(self) -> bool:
        if fcntl is None:
            return False
        try:
            fd = os.open(self.lock_path, os.O_RDWR | os.O_CREAT, 0o666)
        except OSError:
            return False
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            fcntl.flock(fd, fcntl.LOCK_UN)
            return False
        except OSError:
            return True
        finally:
            os.close(fd)

    async def _run(self, tool: FirmwareTool, job: Dict[str, Any], cmd: Dict[str, Any]) -> None:
        argv = list(cmd["argv"])
        flock = shutil.which("flock")
        rel = tool.project.relative_to(tool.ws.repo_root) if _under(tool.project, tool.ws.repo_root) else tool.project
        self._job_msg()
        self._line(job, f"$ cd {rel} && {cmd['label']}", "studio")
        if cmd["locked"]:
            if flock:
                argv = [flock, self.lock_path] + argv
            if self._lock_busy():
                self._line(job, f"Waiting for the PlatformIO lock {self.lock_path} (another build is running)…",
                           "studio")
                job["waiting_lock"] = True
                self._job_msg()
        env = dict(os.environ)
        env.pop("PLATFORMIO_NO_ANSI", None)
        env.update({"PLATFORMIO_FORCE_ANSI": "true", "PYTHONUNBUFFERED": "1",
                    "PLATFORMIO_DISABLE_PROGRESSBAR": "true"})
        if cmd["argv"][0] == "bash":
            env["OUT_DIR"] = str(tool.ws.data_dir / "firmware" / "native_tests")
        env.update(cmd.get("extra_env") or {})
        rc: Optional[int] = None
        try:
            proc = await asyncio.create_subprocess_exec(
                *argv, cwd=str(tool.project), env=env, stdin=asyncio.subprocess.DEVNULL,
                stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.PIPE, start_new_session=True,
                limit=1 << 20)
        except OSError as e:
            self._line(job, f"could not start {argv[0]}: {e}", "stderr")
            job["summary"]["error"] = f"could not start {argv[0]}: {e.strerror or e}"
            self._finish(tool, job, "failed", None)
            return
        self._proc = proc
        log.info("firmware %s %s (%s) started: %s", tool.ws.id, job["action"], job["env"], " ".join(argv))
        try:
            await asyncio.gather(self._pump(proc.stdout, job, "stdout"), self._pump(proc.stderr, job, "stderr"))
            rc = await proc.wait()
        except asyncio.CancelledError:
            await self._kill(proc)
            self._finish(tool, job, "cancelled", proc.returncode)
            raise
        finally:
            self._proc = None
        if job["status"] == "cancelling":
            self._finish(tool, job, "cancelled", rc)
        else:
            s = job["summary"]
            ok = rc == 0 and not (job["action"] == "test" and (s.get("tests_failed") or 0) > 0)
            self._finish(tool, job, "done" if ok else "failed", rc)

    async def _pump(self, stream: Optional[asyncio.StreamReader], job: Dict[str, Any], name: str) -> None:
        if stream is None:
            return
        while True:
            try:
                raw = await stream.readline()
            except ValueError:  # a single line over the limit
                raw = await stream.read(1 << 16)
            if not raw:
                return
            self._line(job, raw.decode("utf-8", "replace"), name)

    async def _kill(self, proc: asyncio.subprocess.Process) -> None:
        if proc.returncode is not None:
            return
        if os.name != "posix":  # pragma: no cover (Windows: no process groups)
            proc.kill()
            await proc.wait()
            return
        for sig, wait in ((signal.SIGTERM, 3.0), (signal.SIGKILL, 3.0)):
            try:
                os.killpg(proc.pid, sig)
            except (ProcessLookupError, PermissionError):
                pass
            try:
                await asyncio.wait_for(proc.wait(), wait)
                return
            except asyncio.TimeoutError:
                continue

    def _finish(self, tool: FirmwareTool, job: Dict[str, Any], status: str, rc: Optional[int]) -> None:
        job.update(status=status, exit_code=rc, finished=iso(), waiting_lock=False,
                   duration_s=round(time.time() - job["started_t"], 1))
        if status == "failed" and not job["summary"].get("error"):
            s = job["summary"]
            if job["action"] == "test" and s.get("tests_failed"):
                job["summary"]["error"] = f"{s['tests_failed']} test(s) failed"
            else:
                job["summary"]["error"] = f"exit code {rc}"
        word = {"done": "finished", "failed": "failed", "cancelled": "cancelled"}[status]
        self._line(job, f"{job['action']} {job['env']} {word} in {job['duration_s']:.1f} s"
                   + (f" (exit code {rc})" if rc not in (0, None) else ""), "studio")
        tool.add_history(job)
        self._job_msg()
        self.emit({"type": "firmware_history", "robot": tool.ws.id, "history": tool.history()})
        log.info("firmware %s %s %s: %s", tool.ws.id, job["action"], job["env"], status)
        resume, self._resume_monitor = self._resume_monitor, None
        if resume and job["action"] == "upload":
            asyncio.get_running_loop().call_later(0.8, self._reopen, resume)
        if self.on_finish is not None:
            try:
                self.on_finish(job)
            except Exception:  # never let a hook break the job bookkeeping
                log.exception("firmware on_finish hook")

    def _reopen(self, r: Dict[str, Any]) -> None:
        if self.monitor.open:
            return
        try:
            self.monitor.start(r["port"], r["baud"])
            self.monitor_robot = r["robot"]
        except SerialError as e:
            self.emit({"type": "firmware_monitor", "robot": r["robot"], "open": False, "port": r["port"],
                       "baud": r["baud"], "error": str(e)})
            return
        self.emit({"type": "firmware_monitor", "robot": r["robot"], "open": True, "port": r["port"],
                   "baud": r["baud"], "error": None})

    async def cancel(self) -> bool:
        if not self.busy or not self.job:
            return False
        self.job["status"] = "cancelling"
        self._job_msg()
        proc = self._proc
        if proc is not None:
            await self._kill(proc)
        else:
            self._task.cancel()
        try:
            await asyncio.wait_for(asyncio.shield(self._task), 8.0)
        except (asyncio.CancelledError, asyncio.TimeoutError, Exception):
            pass
        return True

    # ------------------------------------------------------------------ ports
    async def ports(self, ws: Workspace) -> Dict[str, Any]:
        tool = self.tool(ws)
        pio, raw, err = tool.pio, None, None
        if pio:
            try:
                proc = await asyncio.create_subprocess_exec(pio, "device", "list", "--json-output",
                                                            stdout=asyncio.subprocess.PIPE,
                                                            stderr=asyncio.subprocess.PIPE,
                                                            stdin=asyncio.subprocess.DEVNULL)
                out, e = await asyncio.wait_for(proc.communicate(), 30.0)
                if proc.returncode == 0:
                    raw = out.decode("utf-8", "replace")
                else:
                    err = (e.decode("utf-8", "replace").strip().splitlines() or ["pio device list failed"])[-1]
            except (OSError, asyncio.TimeoutError) as e:
                err = f"pio device list: {e or 'timed out'}"
        ports, hidden = parse_ports(raw) if raw is not None else (glob_ports(), 0)
        return {"type": "firmware_ports", "robot": ws.id, "ports": ports, "hidden": hidden, "error": err,
                "t": iso()}

    # ------------------------------------------------------------------ monitor
    def _on_serial(self, lines: List[str], direction: str) -> None:
        self.emit({"type": "firmware_serial", "robot": self.monitor_robot, "port": self.monitor.port,
                   "dir": direction, "lines": lines})

    def _on_monitor_closed(self, error: Optional[str]) -> None:
        self.emit({"type": "firmware_monitor", "robot": self.monitor_robot, "open": False,
                   "port": self.monitor.port, "baud": self.monitor.baud, "error": error})

    def monitor_start(self, ws: Workspace, port: Optional[str], baud: Optional[int] = None) -> Dict[str, Any]:
        if not port:
            raise SerialError("pick a serial port first")
        if self.flashing():
            raise SerialError("an upload is using the port; open the monitor when it finishes")
        b = int(baud or self.tool(ws).monitor_baud())
        self.monitor.start(str(port), b)
        self.monitor_robot = ws.id
        msg = {"type": "firmware_monitor", "robot": ws.id, "open": True, "port": port, "baud": b, "error": None}
        self.emit(msg)
        return msg

    def monitor_send(self, text: str, eol: str = "\n") -> None:
        self.monitor.write(text, eol)
        self.emit({"type": "firmware_serial", "robot": self.monitor_robot, "port": self.monitor.port, "dir": "tx",
                   "lines": [text]})

    def monitor_stop(self) -> bool:
        was = self.monitor.open
        self.monitor.close(None)
        return was

    async def shutdown(self) -> None:
        self.monitor.close(None, notify=False)
        if self.busy:
            await self.cancel()


def _under(p: Path, root: Path) -> bool:
    try:
        p.relative_to(root)
        return True
    except ValueError:
        return False


# ====================================================================== ports
def _vid_pid(hwid: str) -> Optional[tuple]:
    m = re.search(r"VID:PID=([0-9A-Fa-f]{4}):([0-9A-Fa-f]{4})", hwid or "")
    return (int(m.group(1), 16), int(m.group(2), 16)) if m else None


def describe_port(port: str, description: str = "", hwid: str = "") -> Dict[str, Any]:
    vp = _vid_pid(hwid)
    chip = ESP32_USB.get(vp) if vp else None
    return {"port": port, "description": description if description not in ("n/a", None) else "",
            "hwid": hwid if hwid not in ("n/a", None) else "",
            "vid": f"{vp[0]:04x}" if vp else None, "pid": f"{vp[1]:04x}" if vp else None,
            "chip": chip, "likely_esp32": bool(vp and vp in LIKELY_ESP32), "usb": vp is not None}


def parse_ports(raw: str) -> tuple:
    """`pio device list --json-output` → (ports, hidden). Built-in ttyS* UARTs with no hardware id are hidden;
    likely ESP32 boards (CP210x / CH340 / CH9102 / ESP32-S3 native USB) first, then other USB, then the rest."""
    try:
        data = json.loads(raw or "[]")
    except ValueError:
        return [], 0
    out, hidden = [], 0
    for d in data if isinstance(data, list) else []:
        if not isinstance(d, dict) or not d.get("port"):
            continue
        p = describe_port(str(d["port"]), str(d.get("description") or ""), str(d.get("hwid") or ""))
        if not p["usb"] and re.match(r"^/dev/ttyS\d+$", p["port"]) and not p["hwid"]:
            hidden += 1
            continue
        out.append(p)
    out.sort(key=lambda p: (not p["likely_esp32"], not p["usb"], _natural(p["port"])))
    return out, hidden


def _natural(s: str) -> list:
    return [int(x) if x.isdigit() else x for x in re.split(r"(\d+)", s)]


def glob_ports() -> List[Dict[str, Any]]:
    """Without pio: /dev/ttyUSB* + /dev/ttyACM*, VID/PID from sysfs."""
    out = []
    for pat in ("ttyUSB*", "ttyACM*"):
        for dev in sorted(Path("/dev").glob(pat)):
            hwid = ""
            try:
                usb = Path("/sys/class/tty") / dev.name / "device"
                for up in [usb.resolve()] + list(usb.resolve().parents)[:4]:
                    v, p = up / "idVendor", up / "idProduct"
                    if v.is_file() and p.is_file():
                        hwid = f"USB VID:PID={v.read_text().strip()}:{p.read_text().strip()}"
                        break
            except OSError:
                pass
            out.append(describe_port(str(dev), "", hwid))
    out.sort(key=lambda p: (not p["likely_esp32"], _natural(p["port"])))
    return out


if __name__ == "__main__":  # pragma: no cover - quick manual check
    print(json.dumps(parse_ports(sys.stdin.read()), indent=2))
