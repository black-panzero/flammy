"""PerceptX Perception service: runs the engine on a Linux host (PC, Raspberry Pi, Jetson) and
publishes it read-only to viewers over one port (HTTP viewer + WebSocket).

    python3 -m pxperception serve --camera 0 --height 0.30 --pitch-deg 30
    python3 -m pxperception serve --sim                  # MuJoCo room, simulated robot drives
    python3 -m pxperception serve --replay <session>

Threads: one worker owns the engine (the core is single-threaded by contract); the asyncio loop
only moves JSON to viewers. Viewers are observers: they can set goals and save maps, but motion
commands reach a robot only through an explicitly enabled robot adapter (--drive), and the
viewer disconnecting never affects the worker.
"""
from __future__ import annotations

import asyncio
import base64
import json
import logging
import math
import queue
import threading
import time
from pathlib import Path
from typing import Any, Callable, Dict, Optional, Set

from .core import Engine, TRACK_STATES
from .sources import SessionWriter, SensorFrame, gravity_from_pitch

log = logging.getLogger("pxperception")
VIEWER_DIR = Path(__file__).resolve().parent / "viewer"
DATA_DIR = Path(__file__).resolve().parents[2] / "data"   # perception/data (gitignored)


class Worker(threading.Thread):
    def __init__(self, engine: Engine, source: Any, publish: Callable[[Dict[str, Any]], None], *,
                 pitch: float, robot: Any = None, record: Optional[str] = None, realtime: bool = True,
                 world_dir: Path = DATA_DIR / "worlds" / "default"):
        super().__init__(daemon=True, name="px-engine")
        self.engine, self.source, self.publish = engine, source, publish
        self.pitch = pitch
        self.robot = robot
        self.commands: "queue.Queue[Dict[str, Any]]" = queue.Queue()
        self.stop_flag = threading.Event()
        self.world_dir = world_dir
        self.recorder = SessionWriter(record, {"mode": "live", "source": getattr(source, "sensor_id", "?")}) if record else None
        self.realtime = realtime
        self.last: Dict[str, float] = {}
        self.fps = 0.0
        self.snapshot_requests = 0
        self.last_cmd: Dict[str, Any] = {}
        self.scans: Any = None   # ScanManager, set by serve()

    def every(self, key: str, period: float) -> bool:
        now = time.monotonic()
        if now - self.last.get(key, 0) >= period:
            self.last[key] = now
            return True
        return False

    def handle(self, c: Dict[str, Any]) -> None:
        e = self.engine
        kind = c.get("cmd")
        if kind == "goal":
            rc = e.set_goal(c.get("goal") or {})
            self.publish({"type": "event", "text": f"goal {c.get('goal')}: {'accepted' if rc == 0 else 'refused (' + str(rc) + ')'}"})
        elif kind == "place":
            rc = e.add_place(str(c.get("name") or "place"))
            self.publish({"type": "event", "text": "place saved" if rc == 0 else "place needs tracking"})
            self.publish(e.json("places"))
        elif kind == "save":
            rc = e.save(self.world_dir)
            self.publish({"type": "event", "text": f"world saved to {self.world_dir}" if rc == 0 else f"save failed ({rc})"})
        elif kind == "load":
            rc = e.load(self.world_dir)
            self.publish({"type": "event", "text": "world loaded: relocalising" if rc == 0 else f"load failed ({rc})"})
            self.snapshot_requests += 1
        elif kind == "reset":
            e.reset()
            self.publish({"type": "event", "text": "map reset"})
            self.snapshot_requests += 1
        elif kind == "snapshot":
            self.snapshot_requests += 1

    def run(self) -> None:
        e = self.engine
        n, t_fps = 0, time.monotonic()
        try:
            for f in self.source.frames():
                if self.stop_flag.is_set():
                    break
                while not self.commands.empty():
                    self.handle(self.commands.get_nowait())
                self.step(f)
                n += 1
                if time.monotonic() - t_fps > 1.0:
                    self.fps = n / (time.monotonic() - t_fps)
                    n, t_fps = 0, time.monotonic()
        except Exception:
            log.exception("worker stopped")
            self.publish({"type": "event", "text": "engine worker stopped: see the service log"})
        finally:
            if self.recorder:
                self.recorder.close()
            if self.robot:
                self.robot.stop()
            self.publish({"type": "event", "text": "source ended"})

    def step(self, f: SensorFrame) -> None:
        e = self.engine
        grav = f.gravity or gravity_from_pitch(self.pitch)
        if f.depth is not None:
            e.set_depth(f.depth, f.fx, f.fy, f.cx, f.cy, "sim_depth")
        state = e.process(f.gray, f.t_ns, f.fx, f.fy, f.cx, f.cy, gravity=grav, gyro=f.gyro,
                          camera_height=f.camera_height, chroma_uv=f.uv)
        if self.scans is not None and self.scans.live:
            self.scans.live_frame(f.bgr, f.meta.get("hfov_deg"), f.gravity)
        if self.recorder:
            self.recorder.write(f)
            if "truth" in f.meta:  # simulator truth: recorded for the evaluator only
                self.recorder.write_truth(f.t_ns, **f.meta["truth"])
        cmd = e.nav_command(f.t_ns)
        self.last_cmd = cmd
        if self.robot:
            self.robot.command(cmd)  # the adapter applies TTL and its own limits
        if self.every("pose", 0.1):
            st = e.json("status")
            st["fps"] = round(self.fps, 1)
            st["command"] = cmd
            st["driving"] = bool(self.robot and getattr(self.robot, "drives", False))
            self.publish(st)
            pose = e.json("pose")
            if "truth" in f.meta:
                pose["truth"] = f.meta["truth"]  # shown to viewers in sim only; never fed back
            self.publish(pose)
        if f.jpeg and self.every("frame", 0.2):
            ov = e.json("frame")
            ov.update({"type": "frame", "jpeg": base64.b64encode(f.jpeg).decode(), "w": int(f.gray.shape[1]),
                       "h": int(f.gray.shape[0])})
            self.publish(ov)
        if self.snapshot_requests:
            self.snapshot_requests = 0
            self.publish(e.json("snapshot"))
        elif self.every("delta", 0.5):
            d = e.json("delta")
            if d.get("tiles") or d.get("reset"):
                self.publish(d)
        if self.every("graph", 1.0):
            self.publish(e.json("keyframes"))
            self.publish(e.json("places"))
        if self.every("path", 0.3):
            self.publish(e.json("path"))
            self.publish(e.json("frontiers"))
        if not self.realtime:
            return


class Hub:
    """Fan-out to viewers. A slow viewer drops messages instead of slowing the engine."""

    def __init__(self) -> None:
        self.clients: Set[Any] = set()
        self.loop: Optional[asyncio.AbstractEventLoop] = None
        self.latest: Dict[str, str] = {}

    def publish(self, msg: Dict[str, Any]) -> None:
        if self.loop is None:
            return
        text = json.dumps(msg)
        if msg.get("type") in ("perception_status", "pose_estimate", "keyframes", "places", "path", "frontiers"):
            self.latest[msg["type"]] = text
        self.loop.call_soon_threadsafe(self._fan, text)

    def _fan(self, text: str) -> None:
        for ws in list(self.clients):
            if getattr(ws, "_px_backlog", 0) > 40:
                continue
            ws._px_backlog = getattr(ws, "_px_backlog", 0) + 1
            asyncio.ensure_future(self._send(ws, text))

    async def _send(self, ws: Any, text: str) -> None:
        try:
            await ws.send_str(text)
        except Exception:
            self.clients.discard(ws)
        finally:
            ws._px_backlog = max(0, getattr(ws, "_px_backlog", 1) - 1)


async def serve(worker: Worker, hub: Hub, host: str, port: int, https_port: Optional[int] = None) -> None:
    from aiohttp import web, WSMsgType
    from .scans import SCAN_DIR, ScanManager

    scans = ScanManager(hub.publish)
    worker.scans = scans
    hub.loop = asyncio.get_running_loop()

    async def index(request):
        return web.FileResponse(VIEWER_DIR / "index.html", headers={"Cache-Control": "no-store"})

    async def ws_handler(request):
        ws = web.WebSocketResponse(heartbeat=10, max_msg_size=2 ** 20)
        await ws.prepare(request)
        hub.clients.add(ws)
        try:
            await ws.send_str(json.dumps({"type": "hello", "service": "pxperception", "api_version": 1,
                                          "source": getattr(worker.source, "sensor_id", "?")}))
            for text in hub.latest.values():
                await ws.send_str(text)
            worker.commands.put({"cmd": "snapshot"})
            async for m in ws:
                if m.type != WSMsgType.TEXT:
                    continue
                try:
                    msg = json.loads(m.data)
                except ValueError:
                    continue
                if isinstance(msg, dict) and msg.get("cmd"):
                    worker.commands.put(msg)
        finally:
            hub.clients.discard(ws)
        return ws

    def scan_params(q) -> Dict[str, Any]:
        out: Dict[str, Any] = {}
        for k in ("camera_height", "hfov_deg", "max_fps"):
            if q.get(k):
                try:
                    out[k] = float(q.get(k))
                except ValueError:
                    pass
        out["depth_model"] = q.get("depth_model", "1") not in ("0", "false")
        return out

    async def list_scans(request):
        return web.json_response({"scans": scans.list(), "live": scans.live["id"] if scans.live else None, "busy": scans.busy})

    async def live_start(request):
        data = await request.json() if request.can_read_body else {}
        return web.json_response({"id": scans.start_live(scan_params(data))})

    async def live_stop(request):
        return web.json_response({"id": scans.stop_live()})

    async def upload(request):
        reader = await request.multipart()
        params: Dict[str, Any] = {}
        sid = path = None
        size = 0
        async for part in reader:
            if part.name == "video":
                sid, path = scans.upload_path(part.filename or "video.mp4")
                with open(path, "wb") as f:
                    while True:
                        chunk = await part.read_chunk(1 << 20)
                        if not chunk:
                            break
                        size += len(chunk)
                        if size > 1_500_000_000:
                            return web.json_response({"error": "video larger than 1.5 GB"}, status=413)
                        f.write(chunk)
            else:
                params[part.name] = (await part.text()).strip()
        if not path:
            return web.json_response({"error": "no video"}, status=400)
        scans.process(sid, str(path), scan_params(params))
        return web.json_response({"id": sid})

    phone = worker.source if getattr(worker.source, "sensor_id", "") == "phone" else None

    async def sensor_page(request):
        return web.FileResponse(VIEWER_DIR / "sensor.html", headers={"Cache-Control": "no-store"})

    async def sensor_ws(request):
        ws = web.WebSocketResponse(max_msg_size=4 * 2 ** 20)
        await ws.prepare(request)
        if phone is None:
            await ws.close(message=b"this service was not started with --phone")
            return ws
        phone.connected += 1
        hub.publish({"type": "event", "text": "phone sensors connected"})
        try:
            async for m in ws:
                if m.type == WSMsgType.BINARY:
                    phone.push(m.data)
        finally:
            phone.connected -= 1
            hub.publish({"type": "event", "text": "phone sensors disconnected"})
        return ws

    tls = None
    if https_port:
        from .phone import tls_files
        tls = tls_files(DATA_DIR)

    async def ca_cert(request):
        if not tls:
            raise web.HTTPNotFound()
        return web.FileResponse(tls["ca"], headers={"Content-Type": "application/x-x509-ca-cert",
                                                    "Content-Disposition": 'attachment; filename="perceptx-ca.crt"'})

    app = web.Application(client_max_size=1_600_000_000)
    app.router.add_get("/sensor", sensor_page)
    app.router.add_get("/sensor/ws", sensor_ws)
    app.router.add_get("/ca.crt", ca_cert)
    app.router.add_get("/", index)
    app.router.add_get("/ws", ws_handler)
    app.router.add_get("/api/scans", list_scans)
    app.router.add_post("/api/scans", upload)
    app.router.add_post("/api/scans/live/start", live_start)
    app.router.add_post("/api/scans/live/stop", live_stop)
    app.router.add_static("/scans/", SCAN_DIR, show_index=False)
    app.router.add_static("/", VIEWER_DIR, show_index=False)
    runner = web.AppRunner(app, access_log=None)
    await runner.setup()
    await web.TCPSite(runner, host, port).start()
    log.info("PerceptX Perception app: http://%s:%d/", "localhost" if host in ("0.0.0.0", "") else host, port)
    if tls:
        await web.TCPSite(runner, host, https_port, ssl_context=tls["context"]).start()
        for a in tls["addresses"] or ["<this-pc>"]:
            log.info("phone sensor page: https://%s:%d/sensor   (CA certificate: https://%s:%d/ca.crt)", a, https_port, a, https_port)
    try:
        while worker.is_alive():
            await asyncio.sleep(0.5)
        # the source ended (replay / video file): keep serving the app and scans
        while True:
            await asyncio.sleep(3600)
    finally:
        await runner.cleanup()
