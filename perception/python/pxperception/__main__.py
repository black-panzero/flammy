"""pxperception command line.

    python3 -m pxperception serve --camera 0 [--height 0.30 --pitch-deg 30] [--record DIR]
    python3 -m pxperception serve --sim [--drive] [--goal explore]
    python3 -m pxperception serve --replay DIR
    python3 -m pxperception calibrate --camera 0 --board 9x6 --square 0.024 [--out camera.yaml]
    python3 -m pxperception experiment perception/experiments/manifests/sim_room01_explore.yaml
    python3 -m pxperception build
"""
from __future__ import annotations

import argparse
import asyncio
import logging
import math
import sys
from pathlib import Path


def engine_config(a) -> dict:
    return {
        "camera": {"height_m": a.height, "pitch_down_rad": math.radians(a.pitch_deg)},
        "mount": {"yaw_rad": math.pi if a.camera_backward else 0.0},
        "robot": {"id": a.robot, "radius_m": a.radius, "max_v": a.max_v},
        "world_id": a.world,
        "calibration_id": Path(a.calibration).stem if getattr(a, "calibration", None) else "hfov_estimate",
    }


def cmd_serve(a) -> int:
    from .core import Engine
    from .service import DATA_DIR, Hub, Worker, serve

    robot = None
    if a.sim:
        from .sim import SimRoom
        sim = SimRoom(scene=a.scene, seed=a.seed, realtime=not a.fast)
        source = sim
        a.height, a.pitch_deg = sim.camera_height, math.degrees(sim.camera_pitch)
        robot = sim.robot_adapter(drive=a.drive)
    elif a.phone:
        from .phone import PhoneSource
        source = PhoneSource()
    elif a.no_camera:
        class _NoSource:
            sensor_id = "none"
            def frames(self):
                return iter(())
        source = _NoSource()
    elif a.replay:
        from .sources import ReplaySource
        source = ReplaySource(a.replay)
    else:
        from .sources import CameraSource
        source = CameraSource(a.camera, hfov_deg=a.hfov_deg, calibration=a.calibration)
    eng = Engine(engine_config(a))
    hub = Hub()
    worker = Worker(eng, source, hub.publish, pitch=math.radians(a.pitch_deg), robot=robot, record=a.record,
                    world_dir=DATA_DIR / "worlds" / a.world)
    if a.goal == "explore":
        worker.commands.put({"cmd": "goal", "goal": {"goal_type": "explore_frontier"}})
    worker.start()
    try:
        asyncio.run(serve(worker, hub, a.host, a.port, https_port=a.https_port))
    except KeyboardInterrupt:
        pass
    finally:
        worker.stop_flag.set()
        worker.join(timeout=2)
    return 0


def cmd_calibrate(a) -> int:
    from .calibrate import calibrate_camera
    return calibrate_camera(a.camera, a.board, a.square, a.out, a.views)


def cmd_experiment(a) -> int:
    from .experiment import run_manifest
    return run_manifest(a.manifest, out=a.out)


def cmd_scan(a) -> int:
    import json
    from .roomscan.pipeline import probe_video, run_scan, video_frames
    info = probe_video(a.video)
    print(f"video: {info}")
    if info.get("error"):
        return 1
    from .scans import SCAN_DIR
    out = Path(a.out) if a.out else SCAN_DIR / Path(a.video).stem
    s = run_scan(video_frames(a.video, max_fps=a.max_fps), out, camera_height=a.camera_height, hfov_deg=a.hfov_deg,
                 use_depth_model=not a.no_depth, progress=lambda st, f: print(f"  {st} {f:.0%}", flush=True))
    print(json.dumps({k: v for k, v in s.items() if k != "trajectory"}, indent=2, default=float))
    print(f"results: {out}")
    return 1 if s.get("error") else 0


def cmd_fetch_models(a) -> int:
    import urllib.request
    from .roomscan.depth import MODEL_PATH, MODEL_URL
    if MODEL_PATH.exists():
        print(f"present: {MODEL_PATH}")
        return 0
    MODEL_PATH.parent.mkdir(parents=True, exist_ok=True)
    print(f"downloading Depth Anything V2 Small (~99 MB, Apache-2.0) -> {MODEL_PATH}")
    tmp = MODEL_PATH.with_suffix(".part")
    urllib.request.urlretrieve(MODEL_URL, tmp)
    tmp.rename(MODEL_PATH)
    return 0


def cmd_build(a) -> int:
    from .core import build_library
    print(build_library(force=True))
    return 0


def main(argv=None) -> int:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(message)s")
    p = argparse.ArgumentParser(prog="pxperception")
    sub = p.add_subparsers(dest="cmd", required=True)

    s = sub.add_parser("serve", help="run perception and the live viewer")
    src = s.add_mutually_exclusive_group()
    src.add_argument("--camera", default="0", help="OpenCV camera index or video file (default 0: this PC's camera)")
    src.add_argument("--sim", action="store_true", help="MuJoCo room with a simulated robot")
    src.add_argument("--replay", help="recorded session directory")
    src.add_argument("--no-camera", action="store_true", help="no live source: room scans from uploaded videos only")
    src.add_argument("--phone", action="store_true", help="a phone streams camera + IMU (open https://<this-pc>:8771/sensor on it)")
    s.add_argument("--https-port", type=int, default=8771, help="secure port for the phone sensor page (0 = off)")
    s.add_argument("--hfov-deg", type=float, default=60.0, help="camera horizontal field of view if not calibrated")
    s.add_argument("--calibration", help="camera.yaml from `pxperception calibrate`")
    s.add_argument("--height", type=float, default=0.30, help="lens height above the floor, m")
    s.add_argument("--pitch-deg", type=float, default=30.0, help="camera tilt down from level, degrees")
    s.add_argument("--camera-backward", action="store_true", help="camera looks backward on the robot (screen-forward phone)")
    s.add_argument("--robot", default="flamy_shell")
    s.add_argument("--radius", type=float, default=0.12)
    s.add_argument("--max-v", type=float, default=0.15)
    s.add_argument("--world", default="default", help="world name (perception/data/worlds/<name>)")
    s.add_argument("--record", help="write a replayable session to this directory")
    s.add_argument("--host", default="0.0.0.0")
    s.add_argument("--port", type=int, default=8770)
    s.add_argument("--scene", default="room01")
    s.add_argument("--seed", type=int, default=1)
    s.add_argument("--drive", action="store_true", help="sim: let navigation drive the simulated robot")
    s.add_argument("--goal", choices=["none", "explore"], default="none")
    s.add_argument("--fast", action="store_true", help="sim: run faster than real time")
    s.set_defaults(fn=cmd_serve)

    c = sub.add_parser("calibrate", help="chessboard camera calibration")
    c.add_argument("--camera", default="0")
    c.add_argument("--board", default="9x6", help="inner corners, e.g. 9x6")
    c.add_argument("--square", type=float, default=0.024, help="square size, m")
    c.add_argument("--views", type=int, default=15)
    c.add_argument("--out", default="camera.yaml")
    c.set_defaults(fn=cmd_calibrate)

    x = sub.add_parser("experiment", help="run an experiment manifest (sim / replay) and write metrics")
    x.add_argument("manifest")
    x.add_argument("--out")
    x.set_defaults(fn=cmd_experiment)

    r = sub.add_parser("scan", help="3D room reconstruction from a 360-degree video (A, B, C)")
    r.add_argument("video")
    r.add_argument("--camera-height", type=float, default=1.2, help="camera height above the floor while scanning, m")
    r.add_argument("--hfov-deg", type=float, default=None, help="field of view across the long side (default: estimated)")
    r.add_argument("--max-fps", type=float, default=30.0, help="frames per second used (tracking needs small steps)")
    r.add_argument("--no-depth", action="store_true", help="skip B and C (no depth model)")
    r.add_argument("--out")
    r.set_defaults(fn=cmd_scan)

    m = sub.add_parser("fetch-models", help="download the depth model used by reconstructions B and C")
    m.set_defaults(fn=cmd_fetch_models)

    b = sub.add_parser("build", help="(re)build the C++ core library")
    b.set_defaults(fn=cmd_build)

    a = p.parse_args(argv)
    return a.fn(a)


if __name__ == "__main__":
    sys.exit(main())
