"""Flamy Wire Protocol v1 — reference implementation (source of truth).

See protocol/PROTOCOL.md. Pure stdlib. Run with --vectors to emit test vectors JSON.
"""
from __future__ import annotations

import json
import struct
import sys
from dataclasses import dataclass, field, asdict
from typing import Any, Dict, Optional, Tuple

MAGIC = 0xF1
VERSION = 0x01
HEADER = 6
MAX_PAYLOAD = 232

# sources
SRC_PHONE, SRC_STUDIO, SRC_ROBOT, SRC_SIM, SRC_GAMEPAD = 1, 2, 3, 4, 5

# message types
HEARTBEAT, HELLO = 0x01, 0x02
DRIVE, ESTOP, ARM, MODE, CLAIM = 0x10, 0x11, 0x12, 0x13, 0x14
DRIVE3 = 0x15  # holonomic: vx, vy, w (crab walks sideways)
PARAM_SET, PARAM_GET, PARAM_SAVE, WIFI_SET, EMOTE_LED = 0x20, 0x21, 0x22, 0x23, 0x24
STATE, PARAM, INFO, LOG, ACK = 0x80, 0x81, 0x82, 0x83, 0x84
JOINTS = 0x85  # joint angles for visualisation (rover bogies, crab legs)

TYPE_NAMES = {
    HEARTBEAT: "heartbeat", HELLO: "hello", DRIVE: "drive", ESTOP: "estop", ARM: "arm",
    MODE: "mode", CLAIM: "claim", DRIVE3: "drive3", PARAM_SET: "param_set", PARAM_GET: "param_get",
    PARAM_SAVE: "param_save", WIFI_SET: "wifi_set", EMOTE_LED: "emote_led",
    STATE: "state", PARAM: "param", INFO: "info", LOG: "log", ACK: "ack", JOINTS: "joints",
}

STATES = ["boot", "idle", "armed_wait", "balancing", "fallen", "estop", "wheels_test", "calibrating", "active"]
# state 8 "active": armed and driving/walking, for robots that do not balance (rover, crab)
MODES = ["idle", "balance", "wheels_test", "calibrate_imu"]
FAULTS = {0x01: "imu", 0x02: "low_batt", 0x04: "cmd_timeout", 0x08: "tilt", 0x10: "motor", 0x20: "brownout"}
BOARDS = {0: "ESP32", 1: "ESP32-S2", 2: "ESP32-S3", 3: "ESP32-C3", 4: "ESP32-C6", 255: "sim"}
MOTORS = {0: "stepper", 1: "dc", 2: "servo_bus", 3: "dc_multi"}

# id: (name, default, min, max)
PARAMS: Dict[int, Tuple[str, float, float, float]] = {
    1: ("kp_pitch", 1.4066, 0, 5),
    2: ("ki_pitch", 0.0, 0, 5),
    3: ("kd_pitch", 0.0558, 0, 1),
    4: ("kp_speed", 0.0183, 0, 1),
    5: ("ki_speed", 0.0014, 0, 1),
    6: ("k_yaw", 1.0, 0, 5),
    7: ("kp_yaw", 0.19, 0, 1),
    8: ("pitch_trim_deg", 0.0, -10, 10),
    9: ("max_tilt_deg", 8.0, 1, 20),
    10: ("fall_angle_deg", 40.0, 15, 70),
    11: ("max_speed_mm_s", 900, 50, 2000),
    12: ("max_accel_mm_s2", 1500, 100, 10000),
    13: ("cmd_timeout_ms", 500, 100, 5000),
    14: ("comp_alpha", 0.9938, 0.5, 0.999),
    15: ("wheel_diameter_mm", 90, 30, 300),
    16: ("track_mm", 176, 50, 500),
    17: ("steps_per_rev", 3200, 200, 51200),
    18: ("vbat_scale", 4.03, 1, 20),
    19: ("vbat_low_mv", 10500, 3000, 30000),
    20: ("telem_hz", 50, 5, 100),
    21: ("invert_left", 0, 0, 1),
    22: ("invert_right", 1, 0, 1),
    23: ("max_turn_mrad_s", 3000, 100, 10000),
    24: ("kp_motor_dc", 0.8, 0, 10),
    25: ("deadband_dc", 0.06, 0, 0.5),
}
PARAM_IDS = {v[0]: k for k, v in PARAMS.items()}

STATE_FMT = "<IhhhhhiihHBBBhhH"  # 35 bytes
assert struct.calcsize(STATE_FMT) == 35


def crc16(data: bytes) -> int:
    """CRC-16/CCITT-FALSE."""
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def encode(msg_type: int, payload: bytes = b"", seq: int = 0, src: int = SRC_STUDIO) -> bytes:
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload too long")
    head = bytes([MAGIC, VERSION, msg_type & 0xFF, seq & 0xFF, src & 0xFF, len(payload)])
    body = head + payload
    return body + struct.pack("<H", crc16(body))


@dataclass
class Frame:
    type: int
    seq: int
    src: int
    payload: bytes


def decode(frame: bytes) -> Frame:
    if len(frame) < HEADER + 2:
        raise ValueError("short frame")
    if frame[0] != MAGIC or frame[1] != VERSION:
        raise ValueError("bad magic/version")
    n = frame[5]
    if len(frame) != HEADER + n + 2:
        raise ValueError("length mismatch")
    (crc,) = struct.unpack_from("<H", frame, HEADER + n)
    if crc != crc16(frame[: HEADER + n]):
        raise ValueError("crc mismatch")
    return Frame(frame[2], frame[3], frame[4], bytes(frame[HEADER: HEADER + n]))


def _name16(s: str) -> bytes:
    return s.encode("utf-8")[:16].ljust(16, b"\0")


def _unname16(b: bytes) -> str:
    return b.split(b"\0", 1)[0].decode("utf-8", "replace")


def _clamp_i16(x: float) -> int:
    return max(-32768, min(32767, int(round(x))))


# ---------- payload builders (client -> robot) ----------
def heartbeat(t_ms: int) -> bytes: return struct.pack("<I", t_ms & 0xFFFFFFFF)
def hello(role: int, name: str) -> bytes: return bytes([role]) + _name16(name)
def drive(v_mm_s: float, w_mrad_s: float, ttl_ms: int = 300) -> bytes:
    return struct.pack("<hhH", _clamp_i16(v_mm_s), _clamp_i16(w_mrad_s), max(0, min(1000, int(ttl_ms))))
def drive3(vx_mm_s: float, vy_mm_s: float, w_mrad_s: float, ttl_ms: int = 300) -> bytes:
    return struct.pack("<hhhH", _clamp_i16(vx_mm_s), _clamp_i16(vy_mm_s), _clamp_i16(w_mrad_s),
                       max(0, min(1000, int(ttl_ms))))
def arm(on: bool) -> bytes: return bytes([1 if on else 0])
def mode(m: int) -> bytes: return bytes([m])
def claim(force: bool = False) -> bytes: return bytes([1 if force else 0])
def param_set(pid: int, value: float) -> bytes: return struct.pack("<Bf", pid, value)
def param_get(pid: int = 0xFF) -> bytes: return bytes([pid])
def wifi_set(ssid: str, password: str) -> bytes:
    s, p = ssid.encode(), password.encode()
    return bytes([len(s)]) + s + bytes([len(p)]) + p
def emote_led(r: int, g: int, b: int, pattern: int) -> bytes: return bytes([r, g, b, pattern])


# ---------- payload builders (robot -> client) ----------
@dataclass
class State:
    t_ms: int = 0
    pitch_deg: float = 0.0
    pitch_rate_dps: float = 0.0
    yaw_rate_dps: float = 0.0
    v_left: float = 0.0
    v_right: float = 0.0
    x_mm: float = 0.0
    y_mm: float = 0.0
    heading_deg: float = 0.0
    vbat_mv: int = 0
    state: int = 0
    faults: int = 0
    owner: int = 0
    cmd_v: float = 0.0
    cmd_w: float = 0.0
    loop_us: int = 0

    def pack(self) -> bytes:
        h = ((self.heading_deg + 180.0) % 360.0) - 180.0
        return struct.pack(
            STATE_FMT, self.t_ms & 0xFFFFFFFF,
            _clamp_i16(self.pitch_deg * 100), _clamp_i16(self.pitch_rate_dps * 10),
            _clamp_i16(self.yaw_rate_dps * 10), _clamp_i16(self.v_left), _clamp_i16(self.v_right),
            int(round(self.x_mm)), int(round(self.y_mm)), _clamp_i16(h * 100),
            max(0, min(65535, int(self.vbat_mv))), self.state, self.faults, self.owner,
            _clamp_i16(self.cmd_v), _clamp_i16(self.cmd_w), max(0, min(65535, int(self.loop_us))))

    @staticmethod
    def unpack(p: bytes) -> "State":
        f = struct.unpack(STATE_FMT, p)
        return State(f[0], f[1] / 100, f[2] / 10, f[3] / 10, f[4], f[5], f[6], f[7], f[8] / 100,
                     f[9], f[10], f[11], f[12], f[13], f[14], f[15])


def info(board: int, motor: int, caps: int, fw: str, name: str) -> bytes:
    return bytes([VERSION, board, motor, caps]) + _name16(fw) + _name16(name)
def param(pid: int, value: float) -> bytes: return struct.pack("<Bf", pid, value)
def log(level: int, text: str) -> bytes: return bytes([level]) + text.encode()[: MAX_PAYLOAD - 1]
def ack(acked_type: int, acked_seq: int, status: int) -> bytes: return bytes([acked_type, acked_seq, status])
def joints(angles_rad) -> bytes:
    """JOINTS payload: u8 count, then count x i16 angle in mrad (max 64 joints)."""
    a = list(angles_rad)[:64]
    return bytes([len(a)]) + b"".join(struct.pack("<h", _clamp_i16(x * 1000)) for x in a)


def to_dict(fr: Frame) -> Dict[str, Any]:
    """Decode a frame into a JSON-friendly dict (used by Studio WS API)."""
    t, p = fr.type, fr.payload
    d: Dict[str, Any] = {"type": TYPE_NAMES.get(t, f"0x{t:02x}"), "seq": fr.seq, "src": fr.src}
    if t == STATE:
        s = State.unpack(p)
        d.update(asdict(s))
        d["state_name"] = STATES[s.state] if s.state < len(STATES) else "unknown"
        d["fault_names"] = [n for b, n in FAULTS.items() if s.faults & b]
    elif t in (PARAM, PARAM_SET):
        pid, val = struct.unpack("<Bf", p)
        d.update(id=pid, name=PARAMS.get(pid, (f"p{pid}",))[0], value=round(val, 6))
    elif t == INFO:
        d.update(proto=p[0], board=BOARDS.get(p[1], str(p[1])), motor=MOTORS.get(p[2], str(p[2])),
                 caps=p[3], fw=_unname16(p[4:20]), name=_unname16(p[20:36]))
    elif t == LOG:
        d.update(level=p[0], text=p[1:].decode("utf-8", "replace"))
    elif t == ACK:
        d.update(acked_type=p[0], acked_seq=p[1], status=p[2])
    elif t == DRIVE3:
        vx, vy, w, ttl = struct.unpack("<hhhH", p)
        d.update(vx_mm_s=vx, vy_mm_s=vy, w_mrad_s=w, ttl_ms=ttl)
    elif t == JOINTS:
        n = p[0]
        d.update(count=n, angles_rad=[round(v / 1000, 3) for v in struct.unpack_from("<%dh" % n, p, 1)])
    elif t == DRIVE:
        v, w, ttl = struct.unpack("<hhH", p)
        d.update(v_mm_s=v, w_mrad_s=w, ttl_ms=ttl)
    elif t == HEARTBEAT:
        d.update(t_ms=struct.unpack("<I", p)[0])
    elif t == HELLO:
        d.update(role=p[0], name=_unname16(p[1:17]))
    elif t in (ARM, MODE, CLAIM, PARAM_GET):
        d.update(value=p[0])
    return d


def cobs_encode(data: bytes) -> bytes:
    out, idx, code = bytearray([0]), 0, 1
    for b in data:
        if b == 0:
            out[idx] = code; idx = len(out); out.append(0); code = 1
        else:
            out.append(b); code += 1
            if code == 0xFF:
                out[idx] = code; idx = len(out); out.append(0); code = 1
    out[idx] = code
    return bytes(out) + b"\0"


def _vectors() -> Dict[str, Any]:
    st = State(t_ms=123456, pitch_deg=-3.21, pitch_rate_dps=45.6, yaw_rate_dps=-12.3, v_left=250,
               v_right=-120, x_mm=1500, y_mm=-42, heading_deg=-179.5, vbat_mv=11870, state=3,
               faults=0x04, owner=1, cmd_v=200, cmd_w=-500, loop_us=5003)
    cases = [
        ("heartbeat", HEARTBEAT, heartbeat(987654), 7, SRC_PHONE),
        ("hello_phone", HELLO, hello(1, "Darell iPhone"), 0, SRC_PHONE),
        ("drive", DRIVE, drive(150, -800, 300), 42, SRC_PHONE),
        ("drive_neg", DRIVE, drive(-600, 3000, 1000), 255, SRC_STUDIO),
        ("estop", ESTOP, b"", 3, SRC_STUDIO),
        ("arm", ARM, arm(True), 4, SRC_PHONE),
        ("mode_balance", MODE, mode(1), 5, SRC_PHONE),
        ("claim_force", CLAIM, claim(True), 6, SRC_STUDIO),
        ("param_set_kp", PARAM_SET, param_set(1, 0.32), 9, SRC_STUDIO),
        ("param_get_all", PARAM_GET, param_get(), 10, SRC_STUDIO),
        ("param_save", PARAM_SAVE, b"", 11, SRC_STUDIO),
        ("wifi_set", WIFI_SET, wifi_set("HomeNet", "s3cret!"), 12, SRC_PHONE),
        ("emote_led", EMOTE_LED, emote_led(255, 96, 32, 1), 13, SRC_PHONE),
        ("state", STATE, st.pack(), 200, SRC_ROBOT),
        ("param", PARAM, param(14, 0.98), 201, SRC_ROBOT),
        ("info", INFO, info(2, 0, 0x1B, "0.1.0", "Flamy-A1B2"), 202, SRC_ROBOT),
        ("log", LOG, log(2, "low battery"), 203, SRC_ROBOT),
        ("ack", ACK, ack(PARAM_SAVE, 11, 0), 204, SRC_ROBOT),
        ("drive3_crab_walk", DRIVE3, drive3(0, 120, -250, 300), 14, SRC_PHONE),
        ("joints_rover", JOINTS, joints([0.12, -0.08, 0.031, -0.5]), 205, SRC_SIM),
    ]
    out = []
    for name, t, p, seq, src in cases:
        fr = encode(t, p, seq, src)
        dec = to_dict(decode(fr))
        out.append({"name": name, "type": t, "seq": seq, "src": src, "payload_hex": p.hex(),
                    "frame_hex": fr.hex(), "decoded": dec})
    return {"protocol": "FWP1", "crc": "CRC-16/CCITT-FALSE", "crc_check_123456789": f"0x{crc16(b'123456789'):04X}",
            "cobs_example": {"in_hex": "11220033", "out_hex": cobs_encode(bytes.fromhex("11220033")).hex()},
            "vectors": out}


if __name__ == "__main__":
    if "--vectors" in sys.argv:
        print(json.dumps(_vectors(), indent=2))
    else:
        v = _vectors()
        assert v["crc_check_123456789"] == "0x29B1", v["crc_check_123456789"]
        for c in v["vectors"]:
            assert decode(bytes.fromhex(c["frame_hex"])).payload.hex() == c["payload_hex"]
        print(f"ok: {len(v['vectors'])} vectors, crc check {v['crc_check_123456789']}")
