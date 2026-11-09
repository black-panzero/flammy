"""PhoneLink: the (single) connected Flamy iPhone app on ws://…/phone.

The phone is the robot's brain and usually its BLE owner. Studio relays the phone's telemetry,
camera frames, ARKit pose, speech and missions to the UI, and routes UI commands through the
phone when it owns the robot (`transport: via_phone`).
"""
from __future__ import annotations

import json
import logging
import time
from typing import Any, Dict, Optional

from . import protocol as P

log = logging.getLogger("studio.phone")

OWNER_FRESH_S = 1.5


class PhoneLink:
    def __init__(self) -> None:
        self.ws: Any = None
        self.name: Optional[str] = None
        self.model: Optional[str] = None
        self.app_version: Optional[str] = None
        self.battery: Optional[float] = None
        self.thermal: Optional[str] = None
        self.brain_state: str = "idle"
        self.last_state: Optional[Dict[str, Any]] = None
        self.last_state_t = 0.0
        self.addr: Optional[str] = None

    @property
    def connected(self) -> bool:
        return self.ws is not None

    @property
    def owns_robot(self) -> bool:
        """True when the phone is relaying fresh robot STATE that reports the phone as owner."""
        if not self.connected or self.last_state is None:
            return False
        if time.monotonic() - self.last_state_t > OWNER_FRESH_S:
            return False
        return self.last_state.get("owner") in (P.SRC_PHONE, None)

    @property
    def rtt_ms(self) -> Optional[float]:
        lat = getattr(self.ws, "latency", None)
        return round(lat * 1000, 1) if lat else None

    def attach(self, ws: Any, hello: Dict[str, Any]) -> None:
        self.ws = ws
        self.name = hello.get("name") or "iPhone"
        self.model = hello.get("model")
        self.app_version = hello.get("app_version")
        ra = getattr(ws, "remote_address", None)
        self.addr = f"{ra[0]}" if ra else None
        log.info("phone connected: %s (%s, app %s)", self.name, self.model, self.app_version)

    def detach(self, ws: Any) -> bool:
        if ws is not self.ws:
            return False
        log.info("phone disconnected: %s", self.name)
        self.ws, self.last_state = None, None
        return True

    def update_status(self, msg: Dict[str, Any]) -> None:
        for k in ("battery", "thermal", "brain_state", "name"):
            if k in msg:
                setattr(self, k, msg[k])

    def on_state(self, d: Dict[str, Any]) -> None:
        self.last_state, self.last_state_t = d, time.monotonic()

    def status(self) -> Dict[str, Any]:
        return {"type": "phone", "connected": self.connected, "name": self.name, "battery": self.battery,
                "thermal": self.thermal, "brain_state": self.brain_state}

    async def send(self, msg: Dict[str, Any]) -> bool:
        if self.ws is None:
            return False
        try:
            await self.ws.send(json.dumps(msg))
            return True
        except Exception as e:  # connection closing
            log.debug("phone send failed: %s", e)
            return False
