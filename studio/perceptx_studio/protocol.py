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
STAND, SKILL = 0x16, 0x17  # kickstand servo command, skill start/stop (Flamy)
PARAM_SET, PARAM_GET, PARAM_SAVE, WIFI_SET, EMOTE_LED = 0x20, 0x21, 0x22, 0x23, 0x24
STATE, PARAM, INFO, LOG, ACK = 0x80, 0x81, 0x82, 0x83, 0x84
JOINTS = 0x85  # joint angles for visualisation (rover bogies, crab legs, Flamy stand)
IMU, ACTUATORS = 0x86, 0x87  # raw IMU + fused attitude; wheel thrust/duty, stand, skill phase (at telem_hz)

TYPE_NAMES = {
    HEARTBEAT: "heartbeat", HELLO: "hello", DRIVE: "drive", ESTOP: "estop", ARM: "arm",
    MODE: "mode", CLAIM: "claim", DRIVE3: "drive3", PARAM_SET: "param_set", PARAM_GET: "param_get",
    PARAM_SAVE: "param_save", WIFI_SET: "wifi_set", EMOTE_LED: "emote_led",
    STATE: "state", PARAM: "param", INFO: "info", LOG: "log", ACK: "ack", JOINTS: "joints",
    STAND: "stand", SKILL: "skill", IMU: "imu", ACTUATORS: "actuators",
}

STATES = ["boot", "idle", "armed_wait", "balancing", "fallen", "estop", "wheels_test", "calibrating", "active",
          "getting_up", "resting", "lowering"]
# state 8 "active": armed and driving/walking, for robots that do not balance (rover, crab)
# 9 getting_up (get_up skill running), 10 resting (on the kickstand), 11 lowering (rest_down / catch in progress)
STAND_MODES = ["stow", "deploy", "auto"]
# STAND optional trailing `which` (absent = 0 rear): which kickstand the command is for
STAND_WHICH = ["rear", "front", "both"]
# ACTUATORS.phase: how the robot is getting up / lying down
PHASES = ["none", "detect", "stand_push", "swing_up", "catch", "balance", "lower", "settle"]
# skill ids (SKILL, ACTUATORS.skill_id); ids >= 32 are robot-package custom skills (robots/<id>/skills/)
SKILLS = {0: "none", 1: "balance", 2: "get_up", 3: "rest_down", 4: "turn_left", 5: "turn_right",
          6: "spin_in_place", 7: "drive_straight", 8: "catch"}
SKILL_IDS = {v: k for k, v in SKILLS.items()}
ACK_UNKNOWN_SKILL = 4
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
    10: ("fall_angle_deg", 40.0, 15, 180),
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
    25: ("deadband_dc", 0.06, 0, 0.9),
    26: ("stand_rest_deg", 45, 1, 60),
    27: ("stand_auto", 1, 0, 1),
    28: ("getup_enable", 1, 0, 1),
    29: ("stand_speed_dps", 120, 10, 600),
    30: ("getup_max_tries", 3, 1, 10),
    31: ("stand_trim_deg", 0, -20, 20),
    # front kickstand (Flamy; a robot without the second servo ignores them)
    32: ("front_stand_enable", 1, 0, 1),
    33: ("front_rest_deg", 50, 30, 60),
    34: ("front_stand_trim_deg", 0, -20, 20),
    # neck (phone head): pan / tilt targets and their slew rate. Commands as params: PARAM_SET moves the head.
    35: ("neck_pan_deg", 0, -90, 90),
    36: ("neck_tilt_deg", 0, -30, 60),
    37: ("neck_speed_dps", 180, 10, 600),
    38: ("bal_mode", 0, 0, 1),          # 1 = direct law (PID on tilt -> duty); firmware default 1 on the TT DC robots
    39: ("bal_kp", 0.08, 0, 1),
    40: ("bal_ki", 0.5, 0, 5),
    41: ("bal_kd", 0.0025, 0, 0.1),
    42: ("imu_cal", 0, 0, 2),           # command: 1 = this pose is upright, 2 = it now leans forward (IMU mounting)
    43: ("dc_pulse_band", 0, 0, 0.5),   # DC: commands under this fraction of full speed as pulses (0 = off; shell 0.25)
    44: ("k_accel_lean", 0, 0, 0.1),    # direct law: deg of lean per mm/s2 of commanded acceleration (0 = off; shell 0.02)
}
PARAM_IDS = {v[0]: k for k, v in PARAMS.items()}

STATE_FMT = "<IhhhhhiihHBBBhhH"  # 35 bytes
assert struct.calcsize(STATE_FMT) == 35
IMU_FMT = "<IhhhhhhhhB"  # 21 bytes
assert struct.calcsize(IMU_FMT) == 21
ACTUATORS_FMT = "<IhhhhhhBBH"  # 20 bytes (every robot)
assert struct.calcsize(ACTUATORS_FMT) == 20
ACTUATORS_FRONT_FMT = "<hh"     # + 4 bytes: front stand angle / command (robots with a front kickstand)
ACTUATORS_LEN, ACTUATORS_FRONT_LEN = 20, 24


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
def stand(mode_: int, angle_cdeg: float = 0, which: int = 0) -> bytes:
    """STAND: mode 0 stow, 1 deploy, 2 auto; angle_cdeg = rest angle from the ground (100-6000, 0 = param);
    which 0 rear (default: the byte is omitted, so robots without a front stand still accept it), 1 front, 2 both."""
    p = struct.pack("<Bh", mode_ & 0xFF, _clamp_i16(angle_cdeg))
    return p + bytes([which & 0xFF]) if which else p
def skill(skill_id: int, action: int, arg: float = 0) -> bytes:
    """SKILL: action 0 stop, 1 start; arg is skill-specific (turn angle in cdeg, ...)."""
    return struct.pack("<BBh", skill_id & 0xFF, action & 0xFF, _clamp_i16(arg))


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


@dataclass
class Imu:
    """IMU payload in engineering units: accel g, gyro deg/s, pitch/roll deg, accel_trust 0..1."""
    t_ms: int = 0
    ax: float = 0.0
    ay: float = 0.0
    az: float = 0.0
    gx: float = 0.0
    gy: float = 0.0
    gz: float = 0.0
    pitch: float = 0.0
    roll: float = 0.0
    accel_trust: float = 0.0

    def pack(self) -> bytes:
        return struct.pack(IMU_FMT, self.t_ms & 0xFFFFFFFF, _clamp_i16(self.ax * 1000), _clamp_i16(self.ay * 1000),
                           _clamp_i16(self.az * 1000), _clamp_i16(self.gx * 10), _clamp_i16(self.gy * 10),
                           _clamp_i16(self.gz * 10), _clamp_i16(self.pitch * 100), _clamp_i16(self.roll * 100),
                           max(0, min(255, int(round(self.accel_trust * 255)))))

    @staticmethod
    def unpack(p: bytes) -> "Imu":
        f = struct.unpack(IMU_FMT, p)
        return Imu(f[0], f[1] / 1000, f[2] / 1000, f[3] / 1000, f[4] / 10, f[5] / 10, f[6] / 10, f[7] / 100,
                   f[8] / 100, f[9] / 255)


@dataclass
class Actuators:
    """ACTUATORS payload in engineering units: thrust m/s², duty -1..1, stand deg, skill time ms.
    front_stand_deg / front_stand_cmd_deg: None on a robot without a front kickstand (20-byte payload),
    else the 4 trailing bytes are sent (24 bytes). unpack accepts both lengths."""
    t_ms: int = 0
    thrust_l: float = 0.0
    thrust_r: float = 0.0
    duty_l: float = 0.0
    duty_r: float = 0.0
    stand_deg: float = 0.0
    stand_cmd_deg: float = 0.0
    phase: int = 0
    skill_id: int = 0
    skill_t_ms: int = 0
    front_stand_deg: Optional[float] = None
    front_stand_cmd_deg: Optional[float] = None

    def pack(self) -> bytes:
        p = struct.pack(ACTUATORS_FMT, self.t_ms & 0xFFFFFFFF, _clamp_i16(self.thrust_l * 1000),
                        _clamp_i16(self.thrust_r * 1000), _clamp_i16(max(-1.0, min(1.0, self.duty_l)) * 1000),
                        _clamp_i16(max(-1.0, min(1.0, self.duty_r)) * 1000), _clamp_i16(self.stand_deg * 100),
                        _clamp_i16(self.stand_cmd_deg * 100), self.phase & 0xFF, self.skill_id & 0xFF,
                        max(0, min(65535, int(self.skill_t_ms))))
        if self.front_stand_deg is None and self.front_stand_cmd_deg is None:
            return p
        return p + struct.pack(ACTUATORS_FRONT_FMT, _clamp_i16((self.front_stand_deg or 0.0) * 100),
                               _clamp_i16((self.front_stand_cmd_deg or 0.0) * 100))

    @staticmethod
    def unpack(p: bytes) -> "Actuators":
        if len(p) not in (ACTUATORS_LEN, ACTUATORS_FRONT_LEN):
            raise ValueError(f"ACTUATORS payload is {len(p)} bytes (20 or 24)")
        f = struct.unpack(ACTUATORS_FMT, p[:ACTUATORS_LEN])
        a = Actuators(f[0], f[1] / 1000, f[2] / 1000, f[3] / 1000, f[4] / 1000, f[5] / 100, f[6] / 100,
                      f[7], f[8], f[9])
        if len(p) == ACTUATORS_FRONT_LEN:
            fs, fc = struct.unpack(ACTUATORS_FRONT_FMT, p[ACTUATORS_LEN:])
            a.front_stand_deg, a.front_stand_cmd_deg = fs / 100, fc / 100
        return a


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
    elif t == IMU:
        d.update(asdict(Imu.unpack(p)))
    elif t == ACTUATORS:
        a = Actuators.unpack(p)
        d.update(asdict(a))
        d["phase_name"] = PHASES[a.phase] if a.phase < len(PHASES) else "unknown"
        d["skill"] = SKILLS.get(a.skill_id, f"skill{a.skill_id}")
    elif t == STAND:
        m, ang = struct.unpack("<Bh", p[:3])
        w = p[3] if len(p) > 3 else 0
        d.update(mode=m, mode_name=STAND_MODES[m] if m < len(STAND_MODES) else "unknown", angle_cdeg=ang,
                 which=w, which_name=STAND_WHICH[w] if w < len(STAND_WHICH) else "unknown")
    elif t == SKILL:
        sid, act, arg = struct.unpack("<BBh", p)
        d.update(skill_id=sid, skill=SKILLS.get(sid, f"skill{sid}"), action=act, arg=arg)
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
        ("stand_deploy", STAND, stand(1, 4500), 15, SRC_STUDIO),
        ("stand_front_deploy", STAND, stand(1, 5000, which=1), 17, SRC_STUDIO),
        ("stand_both_auto", STAND, stand(2, 0, which=2), 18, SRC_PHONE),
        ("skill_turn_left", SKILL, skill(4, 1, -9000), 16, SRC_PHONE),
        ("imu", IMU, Imu(t_ms=123460, ax=-0.712, ay=0.015, az=0.705, gx=-1.2, gy=-35.7, gz=0.4, pitch=-45.25,
                         roll=1.5, accel_trust=200 / 255).pack(), 206, SRC_ROBOT),
        ("actuators", ACTUATORS, Actuators(t_ms=123465, thrust_l=-2.5, thrust_r=1.25, duty_l=-0.333, duty_r=0.5,
                                           stand_deg=62.5, stand_cmd_deg=-0.75, phase=2, skill_id=2,
                                           skill_t_ms=1350).pack(), 207, SRC_ROBOT),
        ("actuators_front", ACTUATORS, Actuators(t_ms=123470, thrust_l=3.75, thrust_r=3.75, duty_l=0.25, duty_r=0.25,
                                                 stand_deg=0.0, stand_cmd_deg=0.0, phase=2, skill_id=2, skill_t_ms=820,
                                                 front_stand_deg=71.25, front_stand_cmd_deg=-3.5).pack(), 209,
         SRC_ROBOT),
        ("state_resting", STATE, State(t_ms=99, pitch_deg=-135.5, state=10, vbat_mv=12000, loop_us=5000).pack(),
         208, SRC_SIM),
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
