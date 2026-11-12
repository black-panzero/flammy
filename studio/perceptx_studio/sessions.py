"""Sessions: who is connected to Studio (STUDIO_API.md "Sessions").

One record per WebSocket connection on /ui, /face and /phone: what device and browser it is (from the
handshake User-Agent), over which network it reaches this PC, and what it is doing for the robot. The role
is derived by the server from what the connection actually does; a client cannot declare it.
"""
from __future__ import annotations

import ipaddress
import itertools
import re
import time
from typing import Any, Dict, Iterable, List, Optional, Tuple

ROLE_FRESH_S = 2.0       # a `nav` / non-zero `drive` this recent still counts
NAV_IDLE_MODES = ("", "off", "stop", "stopped", "idle", "none", "manual")

_TAILNET = (ipaddress.ip_network("100.64.0.0/10"), ipaddress.ip_network("fd7a:115c:a1e0::/48"))
_ids = itertools.count(1)


def _major(ua: str, token: str) -> str:
    m = re.search(re.escape(token) + r"/(\d+)", ua)
    return m.group(1) if m else ""


def parse_user_agent(ua: Any) -> Tuple[str, str]:
    """(device, browser) from a User-Agent string, e.g. ("iPhone", "Safari 17"), ("Windows PC", "Edge 141").
    The order matters: Edge and Chrome both say "Safari", Chrome on iOS says "CriOS", and an installed iOS
    web app has no "Safari/" token at all (only "Mobile/")."""
    ua = str(ua or "")[:400]
    if not ua:
        return "Unknown device", "Unknown"
    ios = "iPhone" in ua or "iPad" in ua or "iPod" in ua
    if "iPad" in ua:
        device = "iPad"
    elif "iPhone" in ua or "iPod" in ua:
        device = "iPhone"
    elif "Android" in ua:
        device = "Android phone" if "Mobile" in ua else "Android tablet"
    elif "Windows" in ua:
        device = "Windows PC"
    elif "CrOS" in ua:
        device = "Chromebook"
    elif "Macintosh" in ua or "Mac OS X" in ua:
        device = "Mac"
    elif "Linux" in ua or "X11" in ua:
        device = "Linux PC"
    elif "CFNetwork" in ua or "Darwin" in ua:
        device = "Apple device"
    else:
        device = "Unknown device"

    def named(label: str, *tokens: str) -> Optional[str]:
        for tok in tokens:
            if tok + "/" in ua:
                v = _major(ua, tok)
                return f"{label} {v}" if v else label
        return None

    browser = (named("Edge", "Edg", "EdgiOS", "EdgA", "Edge") or named("Opera", "OPR", "OPiOS")
               or named("Samsung Internet", "SamsungBrowser") or named("Firefox", "Firefox", "FxiOS")
               or named("Chrome", "CriOS", "Chrome", "Chromium"))
    if browser is None:
        if "Safari/" in ua and "AppleWebKit" in ua:
            v = _major(ua, "Version")
            browser = f"Safari {v}" if v else "Safari"
        elif ios and "AppleWebKit" in ua and "Mobile/" in ua:
            m = re.search(r"OS (\d+)[_\d]* like Mac OS X", ua)
            browser = f"Home Screen app (iOS {m.group(1)})" if m else "Home Screen app"
        elif "CFNetwork" in ua:
            browser = "App"
        else:
            m = re.match(r"\s*([A-Za-z][\w.-]{0,23})(?:/(\d+))?", ua)
            if "websockets" in ua or (m and m.group(1).lower() in ("python", "curl", "node", "okhttp", "go-http-client")):
                browser = "Script"
            else:
                browser = (m.group(1) + (f" {m.group(2)}" if m.group(2) else "")) if m else "Unknown"
    return device, browser


def network_of(addr: Any, own: Iterable[str] = ()) -> str:
    """How a remote address reaches this PC: "this PC" (loopback or one of this machine's own addresses),
    "tailnet" (Tailscale: 100.64.0.0/10, fd7a:115c:a1e0::/48), otherwise "wifi" (the local network)."""
    try:
        ip = ipaddress.ip_address(str(addr).split("%", 1)[0])
    except ValueError:
        return "wifi"
    if isinstance(ip, ipaddress.IPv6Address) and ip.ipv4_mapped is not None:
        ip = ipaddress.ip_address(ip.ipv4_mapped)
    if ip.is_loopback or str(ip) in {str(o) for o in own if o}:
        return "this PC"
    if any(ip in net for net in _TAILNET if net.version == ip.version):
        return "tailnet"
    return "wifi"


class Session:
    """One connection. `kind`: "studio" (a desktop window) | "phone" (the phone web app) | "face" (a face
    display) | "app" (the native iOS app)."""
    __slots__ = ("id", "kind", "name", "addr", "network", "secure", "since", "last", "device", "browser",
                 "nav_t", "drive_t", "showing")

    def __init__(self, kind: str, addr: Optional[str], own: Iterable[str], secure: bool, user_agent: Any) -> None:
        self.id = f"s{next(_ids)}"
        self.kind = kind
        self.name: Optional[str] = None
        self.addr = addr
        self.network = network_of(addr, own) if addr else "wifi"
        self.secure = secure
        self.since = self.last = time.time()
        self.device, self.browser = parse_user_agent(user_agent)
        self.nav_t = 0.0      # monotonic: last `nav` with an active mode
        self.drive_t = 0.0    # monotonic: last non-zero `drive`
        self.showing = ""

    def role(self, now: float, owns_robot: bool = False) -> Tuple[str, List[str]]:
        """("brain" | "controller" | "face" | "viewer", what it computes)."""
        if self.kind == "app" and owns_robot:
            return "brain", ["perception", "navigation"]
        if now - self.nav_t < ROLE_FRESH_S:
            return "brain", ["perception", "navigation"]
        if now - self.drive_t < ROLE_FRESH_S:
            return "controller", []
        if self.kind == "face" or self.showing == "face":
            return "face", []
        return "viewer", []

    def message(self, now: float, owns_robot: bool = False) -> Dict[str, Any]:
        role, computing = self.role(now, owns_robot)
        return {"id": self.id, "kind": self.kind, "name": self.name, "device": self.device, "browser": self.browser,
                "addr": self.addr, "network": self.network, "secure": self.secure, "since": round(self.since, 1),
                "last_activity": round(self.last, 1), "role": role, "computing": computing}
