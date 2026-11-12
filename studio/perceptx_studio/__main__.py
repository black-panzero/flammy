"""`python3 -m perceptx_studio` — run Perceptx Studio (web UI + WebSocket API + robot/sim links)."""
from __future__ import annotations

import argparse
import asyncio
import logging
import signal
import sys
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
    print(f"Perceptx Studio running — open http://localhost:{cfg.http_port}/  (Ctrl-C to quit)", flush=True)
    try:
        await stop.wait()
    finally:
        await studio.stop()


def main(argv=None) -> int:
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
    return 0


if __name__ == "__main__":
    sys.exit(main())
