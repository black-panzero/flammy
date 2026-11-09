"""Static file server for the Mission Control web UI (stdlib http.server in a thread)."""
from __future__ import annotations

import functools
import http.server
import json
import logging
import threading
from pathlib import Path
from typing import Optional

log = logging.getLogger("studio.http")

PLACEHOLDER = """<!doctype html><html><head><meta charset="utf-8"><title>Perceptx Studio</title>
<meta name="viewport" content="width=device-width,initial-scale=1">
<style>body{font:15px -apple-system,system-ui,sans-serif;background:#0C0C0D;color:#F3F1EC;margin:0;
padding:48px 16px;max-width:640px;margin:auto}code{font-family:ui-monospace,monospace;color:#FF6A2B}
p{color:#9A968D}</style></head><body><h1>Perceptx Studio</h1>
<p>The server is running, but the web UI has not been built yet (<code>studio/web/index.html</code> is missing).</p>
<p>WebSocket API: <code>ws://HOST:WSPORT/ui</code> — see <code>protocol/STUDIO_API.md</code>.</p>
</body></html>"""

MIME = {
    ".js": "text/javascript", ".mjs": "text/javascript", ".css": "text/css", ".html": "text/html",
    ".json": "application/json", ".svg": "image/svg+xml", ".png": "image/png", ".jpg": "image/jpeg",
    ".jpeg": "image/jpeg", ".webp": "image/webp", ".ico": "image/x-icon", ".wasm": "application/wasm",
    ".woff": "font/woff", ".woff2": "font/woff2", ".ttf": "font/ttf", ".stl": "model/stl",
    ".glb": "model/gltf-binary", ".gltf": "model/gltf+json", ".xml": "application/xml",
    ".map": "application/json", ".txt": "text/plain",
}


ASSET_PREFIX = "/assets/robots/"
ASSET_EXT = (".png", ".jpg", ".jpeg", ".webp", ".svg")


class _Handler(http.server.SimpleHTTPRequestHandler):
    extensions_map = {**http.server.SimpleHTTPRequestHandler.extensions_map, **MIME}
    ws_port = 8765
    robots_dir: Optional[Path] = None

    def end_headers(self) -> None:
        self.send_header("Cache-Control", "no-store, must-revalidate")
        self.send_header("Pragma", "no-cache")
        super().end_headers()

    def _send_bytes(self, body: bytes, ctype: str) -> None:
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        if self.command != "HEAD":
            self.wfile.write(body)

    def do_GET(self) -> None:  # noqa: N802
        path = self.path.split("?", 1)[0]
        if path == "/api/config":
            body = json.dumps({"ws_port": self.ws_port, "ws_ui": f"/ui", "ws_phone": "/phone"}).encode()
            return self._send_bytes(body, "application/json")
        if path.startswith(ASSET_PREFIX):
            return self._robot_asset(path[len(ASSET_PREFIX):])
        if path in ("/", "/index.html") and not (Path(self.directory) / "index.html").exists():
            return self._send_bytes(PLACEHOLDER.replace("WSPORT", str(self.ws_port)).encode(),
                                    "text/html; charset=utf-8")
        return super().do_GET()

    do_HEAD = do_GET

    def _robot_asset(self, rel: str) -> None:
        """/assets/robots/<id>/cad/renders/<file>: CAD renders only, never anything else in robots/."""
        from urllib.parse import unquote
        parts = unquote(rel).split("/")
        ok = (self.robots_dir is not None and len(parts) == 4 and parts[1:3] == ["cad", "renders"]
              and all(p and not p.startswith(".") and "\\" not in p for p in parts)
              and Path(parts[3]).suffix.lower() in ASSET_EXT)
        f = (self.robots_dir / parts[0] / "cad" / "renders" / parts[3]).resolve() if ok else None
        if not ok or not f.is_file() or self.robots_dir.resolve() not in f.parents:
            self.send_error(404, "not found")
            return
        self._send_bytes(f.read_bytes(), MIME.get(f.suffix.lower(), "application/octet-stream"))

    def log_message(self, fmt: str, *args) -> None:
        log.debug("http %s", fmt % args)


class StaticServer:
    def __init__(self, web_dir: Path, host: str = "0.0.0.0", port: int = 8080, ws_port: int = 8765,
                 robots_dir: Optional[Path] = None) -> None:
        self.web_dir = Path(web_dir)
        handler = type("Handler", (_Handler,), {"ws_port": ws_port,
                                                "robots_dir": Path(robots_dir) if robots_dir else None})
        self.httpd = http.server.ThreadingHTTPServer(
            (host, port), functools.partial(handler, directory=str(self.web_dir)))
        self.httpd.daemon_threads = True
        self.port = self.httpd.server_address[1]
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        self._thread = threading.Thread(target=self.httpd.serve_forever, name="http", daemon=True)
        self._thread.start()
        log.info("web UI on http://localhost:%d/ (serving %s)", self.port, self.web_dir)

    def stop(self) -> None:
        self.httpd.shutdown()
        self.httpd.server_close()
        if self._thread:
            self._thread.join(timeout=2)
