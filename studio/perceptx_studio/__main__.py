"""`python3 -m perceptx_studio` — run Perceptx Studio (web UI + WebSocket API + robot/sim links)."""
from __future__ import annotations

import argparse
import asyncio
import logging
import os
import signal
import subprocess
import sys
import threading
from pathlib import Path

from .logs import BufferHandler, LogBuffer
from .server import STUDIO_DIR, Config, Studio


def parse_args(argv=None) -> argparse.Namespace:
    ap = argparse.ArgumentParser(prog="perceptx_studio", description="Perceptx Studio server")
    ap.add_argument("--http-port", type=int, default=8080)
    ap.add_argument("--ws-port", type=int, default=8765)
    ap.add_argument("--https-port", type=int, default=8443,
                    help="secure copy of the web UI for the phone (iOS needs https for its sensors); see --no-tls")
    ap.add_argument("--wss-port", type=int, default=8766, help="secure WebSocket port")
    ap.add_argument("--no-tls", action="store_true", help="do not start the https / wss ports")
    ap.add_argument("--host", default="0.0.0.0", help="bind address for HTTP and WebSocket")
    ap.add_argument("--robot-addr", default="auto",
                    help="real robot at startup: ip[:port] | auto (broadcast discovery) | none")
    ap.add_argument("--sim", action="store_true", help="start the MuJoCo sim robot and connect to it")
    ap.add_argument("--robot", default=None, metavar="ID",
                    help="workspace to open: any robots/<id>/robot.yaml (flamy | rover | crab ...); default: the "
                         "one open last (data/workspaces/*/session.json), else the first; switchable from the UI")
    ap.add_argument("--web-dir", type=Path, default=STUDIO_DIR / "web")
    ap.add_argument("--data-dir", type=Path, default=STUDIO_DIR / "data")
    ap.add_argument("--robot-port", type=int, default=4210)
    ap.add_argument("--sim-port", type=int, default=4211)
    ap.add_argument("--sim-host", default="127.0.0.1",
                    help="bind address for the sim robot UDP endpoint (0.0.0.0 lets the iPhone app reach it)")
    ap.add_argument("--no-hot", action="store_true",
                    help="turn hot reload off (pages reload and the server restarts itself when files change)")
    ap.add_argument("--no-restart", action="store_true",
                    help="keep hot reload for pages but never restart the server on a code or model change")
    ap.add_argument("-v", "--verbose", action="store_true")
    return ap.parse_args(argv)


async def amain(args: argparse.Namespace, logbuf: LogBuffer) -> None:
    cfg = Config(http_port=args.http_port, ws_port=args.ws_port, host=args.host, robot_addr=args.robot_addr,
                 sim=args.sim, robot=args.robot, web_dir=args.web_dir.resolve(), data_dir=args.data_dir.resolve(),
                 robot_port=args.robot_port, sim_port=args.sim_port, sim_host=args.sim_host,
                 https_port=None if args.no_tls else args.https_port, wss_port=args.wss_port)
    studio = Studio(cfg, logbuf)
    stop = asyncio.Event()
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM):
        try:
            loop.add_signal_handler(sig, stop.set)
        except NotImplementedError:  # pragma: no cover (Windows)
            pass
    await studio.start()
    hot = None if args.no_hot else _start_hot(args, cfg, studio, loop, stop)
    print(f"Perceptx Studio running — open http://localhost:{cfg.http_port}/  (Ctrl-C to quit)", flush=True)
    try:
        await stop.wait()
    finally:
        if hot is not None:
            hot.stop()
        await studio.stop()


RESTART = {"wanted": False}
log = logging.getLogger("studio.hot")


def _busy(studio: Studio) -> str:
    """Why the server must not restart right now ('' = it may)."""
    try:
        if studio.firmware.busy:
            return "a firmware build or upload is running"
        if studio.trainer.busy:
            return "a training run is going"
        if studio.armed() and not studio.sim.running:
            return "the robot is armed"
    except Exception:  # noqa: BLE001
        pass
    return ""


def _start_hot(args, cfg: Config, studio: Studio, loop, stop: asyncio.Event):
    """Watch the web UI, the robot packages and the server's own code (hotreload.py). A change the server has to
    be restarted for is checked first (the new code must import), waits for a build, a training run or an armed
    real robot to finish, then stops this process cleanly; main() starts it again with the same arguments."""
    from .hotreload import HUB
    state = {"worker": None}

    def note(text: str, level: str = "info") -> None:
        HUB.publish({"kind": "notice", "text": text, "level": level})

    def restart(paths) -> None:
        names = ", ".join(sorted({Path(p).name for p in paths})[:3])
        check = subprocess.run([sys.executable, "-c", "import perceptx_studio.__main__"], cwd=str(STUDIO_DIR),
                               capture_output=True, text=True, timeout=120)
        if check.returncode != 0:
            last = (check.stderr.strip().splitlines() or ["import failed"])[-1]
            log.warning("hot reload: %s changed but the server code does not load (%s); still running the old code",
                        names, last)
            return note(f"Studio kept running the old code: {last}", "error")
        waited = False
        while True:
            why = asyncio.run_coroutine_threadsafe(_async(_busy, studio), loop).result(10)
            if not why:
                break
            if not waited:
                log.info("hot reload: %s changed; restarting when %s", names, why.replace(" is ", " is no longer ")
                         .replace(" are ", " are no longer "))
                note(f"Studio will restart to load {names} once this is over: {why}.")
                waited = True
            if stop.is_set():
                return
            threading.Event().wait(2.0)
        log.info("hot reload: %s changed, restarting Studio", names)
        note("")
        RESTART["wanted"] = True
        loop.call_soon_threadsafe(stop.set)

    def on_server(paths) -> None:
        if args.no_restart:
            log.info("hot reload: %s changed; restart Studio to load it (--no-restart is set)", Path(paths[0]).name)
            return note(f"Restart Studio to load {Path(paths[0]).name}.")
        w = state["worker"]
        if w is not None and w.is_alive():
            return          # one is already checking or waiting; it loads whatever is on disk when it goes
        state["worker"] = threading.Thread(target=restart, args=(paths,), name="hot-restart", daemon=True)
        state["worker"].start()

    HUB.start(cfg.web_dir, cfg.repo_root / "robots", [STUDIO_DIR / "perceptx_studio"], on_server)
    return HUB


async def _async(fn, *a):
    return fn(*a)


def ensure_serial_group(argv) -> None:
    """Serial ports (/dev/ttyUSB*, the ESP32) belong to the `dialout` group. A user added to it with
    `usermod -aG dialout` only gets the group at the next login, and a `chmod` on the port is lost at every
    replug. If the account is in the group but this process is not, start again under `sg dialout`, so the USB
    link, the serial monitor and uploads work without logging out."""
    if os.environ.get("PERCEPTX_SG") or not sys.platform.startswith("linux"):
        return
    if "--sim" in (sys.argv[1:] if argv is None else argv):
        return      # sim only: no serial port needed (and `sg` in between would swallow a SIGTERM to this process)
    try:
        import grp
        import pwd
        import shlex
        import shutil
        g = grp.getgrnam("dialout")
        user = pwd.getpwuid(os.getuid()).pw_name
        if g.gr_gid in os.getgroups() or user not in g.gr_mem or not shutil.which("sg"):
            return
        cmd = shlex.join([sys.executable, "-m", "perceptx_studio", *(sys.argv[1:] if argv is None else argv)])
        os.environ["PERCEPTX_SG"] = "1"
        os.execvp("sg", ["sg", "dialout", "-c", cmd])
    except Exception:  # never block startup over this
        os.environ.pop("PERCEPTX_SG", None)


def main(argv=None) -> int:
    ensure_serial_group(argv)
    args = parse_args(argv)
    logbuf = LogBuffer(2000)
    root = logging.getLogger("studio")
    root.setLevel(logging.DEBUG if args.verbose else logging.INFO)
    console = logging.StreamHandler(sys.stderr)
    console.setFormatter(logging.Formatter("%(asctime)s %(levelname)-5s %(name)s: %(message)s", "%H:%M:%S"))
    root.addHandler(console)
    bh = BufferHandler(logbuf)
    bh.setLevel(logging.INFO)
    root.addHandler(bh)
    try:
        asyncio.run(amain(args, logbuf))
    except OSError as e:
        print(f"perceptx_studio: {e}", file=sys.stderr)
        return 1
    if RESTART["wanted"]:
        sys.stdout.flush()
        sys.stderr.flush()
        if os.name != "posix":  # Windows execv detaches from the console window: run the new server as a child
            import subprocess
            return subprocess.call([sys.executable, "-m", "perceptx_studio", *(sys.argv[1:] if argv is None else argv)])
        os.execv(sys.executable, [sys.executable, "-m", "perceptx_studio", *(sys.argv[1:] if argv is None else argv)])
    return 0


if __name__ == "__main__":
    sys.exit(main())
