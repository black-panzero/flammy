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
    ".glb": "model/gltf-binary", ".gltf": "model/gltf+json", ".xml": "application/xml", ".crt": "application/x-x509-ca-cert",
    ".map": "application/json", ".webmanifest": "application/manifest+json", ".txt": "text/plain", ".md": "text/markdown", ".urdf": "application/xml",
}
TEXT_TYPES = ("text/", "application/json", "application/manifest+json", "image/svg+xml", "application/xml")


def content_type(suffix: str) -> str:
    ctype = MIME.get(suffix.lower(), "application/octet-stream")
    return ctype + "; charset=utf-8" if ctype.startswith(TEXT_TYPES) else ctype


ASSET_PREFIX = "/assets/robots/"
ASSET_EXT = (".png", ".jpg", ".jpeg", ".webp", ".svg")
ROBOT_PREFIX = "/robots/"
# robot package folders served at /robots/<id>/<folder>/<file> and the file types allowed in each
# (WORKSPACE_CONTRACT.md "HTTP"); nothing else under robots/ is reachable.
ROBOT_SERVED = {
    ("ui",): (".js", ".mjs", ".css", ".svg", ".json"),
    ("docs",): (".md",) + ASSET_EXT,
    ("cad", "renders"): ASSET_EXT,
    ("urdf",): (".urdf",),          # the flat (xacro-expanded) URDF and the STL meshes it names: the
    ("meshes",): (".stl",),         # Overview's live CAD view (never .xacro)
    ("cad", "parts"): (".stl", ".step", ".stp"),   # Hardware page "CAD files": one file per part ...
    ("cad",): (".step", ".stp", ".fcstd"),         # ... and the whole robot (files directly in cad/ only)
}
ROBOT_FLAT = {("cad",)}             # folders whose subfolders are NOT served (cad/build, cad/body, scripts ...)
CAD_ZIP = "cad.zip"                 # /robots/<id>/cad.zip: every STEP and STL of the robot, packed on request


class _Handler(http.server.SimpleHTTPRequestHandler):
    extensions_map = {**http.server.SimpleHTTPRequestHandler.extensions_map, **MIME}
    ws_port = 8765
    robots_dir: Optional[Path] = None
    secure = False                      # this handler serves the https port (then ws_port is the wss port)
    ca_file: Optional[Path] = None      # our CA's public certificate, for the phone to install (/ca.crt)
    https_port: Optional[int] = None

    def guess_type(self, path) -> str:  # web UI files: same MIME table, utf-8 for text
        return content_type(Path(str(path)).suffix) if Path(str(path)).suffix.lower() in MIME \
            else super().guess_type(path)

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
            body = json.dumps({"ws_port": self.ws_port, "ws_ui": f"/ui", "ws_phone": "/phone", "ws_face": "/face",
                               "ws_scheme": "wss" if self.secure else "ws", "https_port": self.https_port}).encode()
            return self._send_bytes(body, "application/json")
        if path == "/api/hot":
            return self._hot_stream()
        if path == "/ca.crt":             # public certificate only; iOS offers to install it as a profile
            if self.ca_file is None or not Path(self.ca_file).is_file():
                return self.send_error(404, "not found")
            return self._send_bytes(Path(self.ca_file).read_bytes(), "application/x-x509-ca-cert")
        if path.startswith(ASSET_PREFIX):  # legacy alias: /assets/robots/<id>/cad/renders/<file>
            return self._robot_file(path[len(ASSET_PREFIX):], only=("cad", "renders"))
        if path.startswith(ROBOT_PREFIX) and path.endswith("/" + CAD_ZIP) and path.count("/") == 3:
            return self._cad_zip(path[len(ROBOT_PREFIX):-len(CAD_ZIP) - 1])
        if path.startswith(ROBOT_PREFIX):
            return self._robot_file(path[len(ROBOT_PREFIX):])
        if path in ("/", "/index.html") and not (Path(self.directory) / "index.html").exists():
            return self._send_bytes(PLACEHOLDER.replace("WSPORT", str(self.ws_port)).encode(),
                                    "text/html; charset=utf-8")
        return super().do_GET()

    do_HEAD = do_GET

    def _hot_stream(self) -> None:
        """Server-Sent Events for hot reload (hotreload.py): `hello` with this process's boot id, then one
        event per change. 404 when hot reload is off, which makes the browser's EventSource give up for good."""
        import queue
        from .hotreload import HUB
        if not HUB.enabled or self.command == "HEAD":
            return self.send_error(404, "not found")
        q = HUB.subscribe()
        try:
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream; charset=utf-8")
            self.send_header("X-Accel-Buffering", "no")
            self.end_headers()
            self.wfile.write(b"retry: 1000\n\n")
            first = [{"kind": "hello", "boot": HUB.boot}] + ([HUB.notice] if HUB.notice else [])
            for ev in first:
                self.wfile.write(b"data: " + json.dumps(ev).encode() + b"\n\n")
            self.wfile.flush()
            while True:
                try:
                    ev = q.get(timeout=15)
                except queue.Empty:
                    self.wfile.write(b": keep-alive\n\n")     # also how a closed page is noticed
                    self.wfile.flush()
                    continue
                if ev is None:
                    break
                self.wfile.write(b"data: " + json.dumps(ev).encode() + b"\n\n")
                self.wfile.flush()
        except OSError:
            pass
        finally:
            HUB.unsubscribe(q)

    def _robot_file(self, rel: str, only: Optional[tuple] = None) -> None:
        """<id>/<folder...>/<file> from a robot package: whitelisted folders and extensions only, no hidden
        segments, no traversal (checked on the decoded path and again after resolving symlinks)."""
        from urllib.parse import unquote
        parts = unquote(rel).split("/")
        f = None
        if (self.robots_dir is not None and len(parts) >= 3
                and all(p and p not in (".", "..") and not p.startswith(".") and "\\" not in p and "\0" not in p
                        for p in parts)
                and (self.robots_dir / parts[0] / "robot.yaml").is_file()):
            for folder, exts in ROBOT_SERVED.items():
                if only is not None and folder != only:
                    continue
                n = len(folder)
                sub = parts[1:]
                if tuple(sub[:n]) != folder or len(sub) < n + 1 or Path(sub[-1]).suffix.lower() not in exts:
                    continue
                if (only is not None or folder in ROBOT_FLAT) and len(sub) != n + 1:  # no subfolders
                    continue
                base = (self.robots_dir / parts[0]).joinpath(*folder).resolve()
                cand = base.joinpath(*sub[n:]).resolve()
                if base in cand.parents and cand.is_file():
                    f = cand
                break
        if f is None:
            self.send_error(404, "not found")
            return
        self._send_bytes(f.read_bytes(), content_type(f.suffix))

    def _cad_zip(self, rid: str) -> None:
        """Every STEP and STL of robot `rid` as one zip (the Hardware page's "Download all")."""
        import io
        import zipfile
        from .workspace import CAD_ZIP_EXT
        ok = (self.robots_dir is not None and rid and rid not in (".", "..") and not rid.startswith(".")
              and "/" not in rid and "\\" not in rid and "%" not in rid and (self.robots_dir / rid / "robot.yaml").is_file())
        files = []
        if ok:
            pkg = self.robots_dir / rid
            cad, parts = pkg / "cad", pkg / "cad" / "parts"
            groups = [("", cad)]
            groups.append(("parts/", parts) if parts.is_dir() and any(parts.iterdir()) else ("meshes/", pkg / "meshes"))
            for prefix, d in groups:
                if d.is_dir():
                    files += [(prefix + f.name, f) for f in sorted(d.iterdir())
                              if f.is_file() and not f.name.startswith(".") and f.suffix.lower() in CAD_ZIP_EXT]
        if not files:
            self.send_error(404, "not found")
            return
        buf = io.BytesIO()
        with zipfile.ZipFile(buf, "w", zipfile.ZIP_DEFLATED, compresslevel=6) as z:
            for name, f in files:
                z.write(f, f"{rid}_cad/{name}")
        body = buf.getvalue()
        self.send_response(200)
        self.send_header("Content-Type", "application/zip")
        self.send_header("Content-Disposition", f'attachment; filename="{rid}_cad.zip"')
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        if self.command != "HEAD":
            self.wfile.write(body)

    def log_message(self, fmt: str, *args) -> None:
        log.debug("http %s", fmt % args)


class StaticServer:
    def __init__(self, web_dir: Path, host: str = "0.0.0.0", port: int = 8080, ws_port: int = 8765,
                 robots_dir: Optional[Path] = None) -> None:
        self.web_dir = Path(web_dir)
        self.host, self._robots = host, Path(robots_dir) if robots_dir else None
        self._handler = handler = type("Handler", (_Handler,), {"ws_port": ws_port, "robots_dir": self._robots})
        self.httpd = http.server.ThreadingHTTPServer(
            (host, port), functools.partial(handler, directory=str(self.web_dir)))
        self.httpd.daemon_threads = True
        self.port = self.httpd.server_address[1]
        self._thread: Optional[threading.Thread] = None
        self.https: Optional[http.server.ThreadingHTTPServer] = None
        self._tls_thread: Optional[threading.Thread] = None

    def start_tls(self, port: int, wss_port: int, cert: Path, key: Path, ca: Path) -> int:
        """The same files on https (for the phone). The TLS handshake runs in the request's own thread, so a
        client that stalls it cannot hold up the others."""
        from .tls import server_context
        ctx = server_context(cert, key)
        handler = type("SecureHandler", (_Handler,), {"ws_port": wss_port, "robots_dir": self._robots, "secure": True,
                                                      "ca_file": Path(ca)})

        class _TLSServer(http.server.ThreadingHTTPServer):
            def get_request(self):
                sock, addr = self.socket.accept()
                sock.settimeout(20)
                return ctx.wrap_socket(sock, server_side=True, do_handshake_on_connect=False), addr

            def handle_error(self, request, client_address):   # refused certificates, scanners: not our errors
                log.debug("https request from %s failed", client_address)

        self.https = _TLSServer((self.host, port), functools.partial(handler, directory=str(self.web_dir)))
        self.https.daemon_threads = True
        self._handler.ca_file = Path(ca)
        self._handler.https_port = handler.https_port = self.https.server_address[1]
        self._tls_thread = threading.Thread(target=self.https.serve_forever, name="https", daemon=True)
        self._tls_thread.start()
        return self.https.server_address[1]

    def start(self) -> None:
        self._thread = threading.Thread(target=self.httpd.serve_forever, name="http", daemon=True)
        self._thread.start()
        log.info("web UI on http://localhost:%d/ (serving %s)", self.port, self.web_dir)

    def stop(self) -> None:
        if self.https is not None:
            self.https.shutdown()
            self.https.server_close()
        self.httpd.shutdown()
        self.httpd.server_close()
        if self._thread:
            self._thread.join(timeout=2)
