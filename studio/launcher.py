#!/usr/bin/env python3
"""Perceptx Studio desktop launcher (Linux and Windows, stdlib only).

The desktop / Start Menu shortcuts made by packaging/linux/build.sh and packaging/windows/build.ps1 run this
with the app's own Python (studio/.venv). It runs the git checkout itself, so a `git pull` is the update.

    launcher.py [start]  update from main (when safe), start the server if it is not running, open the window
    launcher.py stop     stop the server started by the launcher
    launcher.py update   pull main now and refresh the Python packages
    launcher.py status   say whether the server is running
    launcher.py open     only open the window

Anything after `--` goes to the server, e.g. `launcher.py start -- --sim`.
PERCEPTX_NO_UPDATE=1 skips the update check at start. The server log is studio/data/studio.log.
"""
from __future__ import annotations

import hashlib
import os
import shutil
import signal
import socket
import subprocess
import sys
import time
import webbrowser
from pathlib import Path

STUDIO = Path(__file__).resolve().parent
REPO = STUDIO.parent
DATA = STUDIO / "data"
PIDFILE = DATA / "studio.pid"
LOGFILE = DATA / "studio.log"
REQS = STUDIO / "requirements.txt"
REQS_STAMP = STUDIO / ".venv" / "requirements.sha256"
PORT = int(os.environ.get("PERCEPTX_HTTP_PORT", "8080"))
URL = f"http://localhost:{PORT}/"
WINDOWS = os.name == "nt"
NO_WINDOW = 0x08000000 if WINDOWS else 0          # CREATE_NO_WINDOW

# The server and pip run on the app's own packages only: ROS 2 (sourced in ~/.bashrc), conda or `pip --user`
# packages on PYTHONPATH / user site would shadow or clash with them.
for _k in ("PYTHONPATH", "PYTHONHOME", "VIRTUAL_ENV"):
    os.environ.pop(_k, None)
os.environ["PYTHONNOUSERSITE"] = "1"
os.environ["PIP_DISABLE_PIP_VERSION_CHECK"] = "1"


def say(msg: str) -> None:
    print(f"perceptx-studio: {msg}", flush=True)


def git(*args: str, check: bool = False) -> subprocess.CompletedProcess:
    return subprocess.run(["git", "-C", str(REPO), *args], capture_output=True, text=True, check=check,
                          creationflags=NO_WINDOW)


# ---------------------------------------------------------------- updates
def update(force: bool = False) -> None:
    """Fast-forward to origin/main. Never touches local changes or another branch: those are left as they are."""
    if not shutil.which("git"):
        say("git not found, skipping the update")
        return
    branch = git("rev-parse", "--abbrev-ref", "HEAD").stdout.strip()
    if branch != "main":
        say(f"on branch '{branch}', not main: skipping the update")
        return
    if git("status", "--porcelain", "--untracked-files=no").stdout.strip():
        say("local changes in the checkout: skipping the update (commit or stash them, then run update)")
        return
    if git("fetch", "--quiet", "origin", "main").returncode != 0:
        say("could not reach the git remote (offline?): starting the version on disk")
        return
    before = git("rev-parse", "HEAD").stdout.strip()
    r = git("merge", "--ff-only", "origin/main")
    if r.returncode != 0:
        say("main has diverged from origin/main: not updating (resolve it with git, then run update)")
        return
    after = git("rev-parse", "HEAD").stdout.strip()
    if after != before:
        say(f"updated {before[:7]} -> {after[:7]}")
    else:
        say("already up to date")
    sync_packages(force=force)


def sync_packages(force: bool = False) -> None:
    """Reinstall the Python packages when requirements.txt changed since the last install."""
    want = hashlib.sha256(REQS.read_bytes()).hexdigest() if REQS.exists() else ""
    have = REQS_STAMP.read_text().strip() if REQS_STAMP.exists() else ""
    if want == have and not force:
        return
    say("requirements changed: updating Python packages")
    pip = [sys.executable, "-m", "pip"]
    r = subprocess.run(pip + ["install", "-q", "--upgrade", "--upgrade-strategy", "only-if-needed", "-r", str(REQS)],
                       creationflags=NO_WINDOW)
    if r.returncode == 0 and subprocess.run(pip + ["check"], creationflags=NO_WINDOW).returncode != 0:
        say("version clash: reinstalling the app's packages")
        r = subprocess.run(pip + ["install", "-q", "--force-reinstall", "-r", str(REQS)], creationflags=NO_WINDOW)
        if r.returncode == 0:
            r = subprocess.run(pip + ["check"], creationflags=NO_WINDOW)
    if r.returncode == 0:
        REQS_STAMP.write_text(want + "\n")
    else:
        say("installing the Python packages failed; see the output above, or run the build script again")


# ---------------------------------------------------------------- server
def running() -> bool:
    try:
        with socket.create_connection(("127.0.0.1", PORT), timeout=0.5):
            return True
    except OSError:
        return False


def start_server(extra: list[str]) -> bool:
    DATA.mkdir(parents=True, exist_ok=True)
    log = open(LOGFILE, "ab")
    log.write(f"\n==== {time.strftime('%Y-%m-%d %H:%M:%S')} launcher start ====\n".encode())
    log.flush()
    py = sys.executable
    if WINDOWS and py.lower().endswith("pythonw.exe"):
        py = py[:-len("pythonw.exe")] + "python.exe"
    env = dict(os.environ)          # the venv's pio and tools come first on PATH (firmware page, uploads)
    env["PATH"] = str(Path(py).parent) + os.pathsep + env.get("PATH", "")
    kw = dict(cwd=str(STUDIO), env=env, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT)
    if WINDOWS:
        kw["creationflags"] = NO_WINDOW | 0x00000200   # CREATE_NEW_PROCESS_GROUP
    else:
        kw["start_new_session"] = True
    proc = subprocess.Popen([py, "-m", "perceptx_studio", *extra], **kw)
    PIDFILE.write_text(str(proc.pid))
    for _ in range(120):
        if running():
            return True
        if proc.poll() is not None:
            say(f"the server exited (code {proc.returncode}); see {LOGFILE}")
            return False
        time.sleep(0.25)
    say(f"the server did not come up on port {PORT}; see {LOGFILE}")
    return False


def stop_server() -> None:
    if not PIDFILE.exists():
        say("no server started by the launcher" + (" (something else is on port %d)" % PORT if running() else ""))
        return
    pid = int(PIDFILE.read_text().strip() or 0)
    try:
        if WINDOWS:
            subprocess.run(["taskkill", "/PID", str(pid), "/T", "/F"], capture_output=True, creationflags=NO_WINDOW)
        else:
            os.killpg(pid, signal.SIGTERM)
    except (ProcessLookupError, PermissionError, OSError):
        pass
    for _ in range(40):
        if not running():
            break
        time.sleep(0.25)
    PIDFILE.unlink(missing_ok=True)
    say("stopped" if not running() else f"something is still on port {PORT}")


# ---------------------------------------------------------------- window
def open_window() -> None:
    """An app window (no tabs, no address bar) in Chromium / Chrome / Edge, else the default browser."""
    if WINDOWS:
        pf = [os.environ.get(k, "") for k in ("ProgramFiles(x86)", "ProgramFiles", "LocalAppData")]
        cands = [str(Path(p) / rel) for p in pf if p for rel in
                 (r"Microsoft\Edge\Application\msedge.exe", r"Google\Chrome\Application\chrome.exe")]
    else:
        cands = [shutil.which(n) or "" for n in ("chromium", "chromium-browser", "google-chrome",
                                                  "google-chrome-stable", "microsoft-edge", "brave-browser")]
    for exe in cands:
        if exe and Path(exe).exists():
            subprocess.Popen([exe, f"--app={URL}", "--class=perceptx-studio"], stdout=subprocess.DEVNULL,
                             stderr=subprocess.DEVNULL, creationflags=NO_WINDOW,
                             **({} if WINDOWS else {"start_new_session": True}))
            return
    webbrowser.open(URL)


def main(argv: list[str]) -> int:
    extra: list[str] = []
    if "--" in argv:
        i = argv.index("--")
        argv, extra = argv[:i], argv[i + 1:]
    cmd = argv[0] if argv else "start"
    if cmd == "start":
        if running():
            say(f"already running on {URL}")
        else:
            if not os.environ.get("PERCEPTX_NO_UPDATE"):
                update()
            if not start_server(extra):
                return 1
            say(f"running on {URL} (log: {LOGFILE})")
        open_window()
    elif cmd == "stop":
        stop_server()
    elif cmd == "update":
        update(force="--force" in argv)
        if running():
            say("the running server restarts itself on code changes (hot reload)")
    elif cmd == "status":
        say(f"running on {URL}" if running() else "not running")
    elif cmd == "open":
        open_window()
    else:
        print(__doc__)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
