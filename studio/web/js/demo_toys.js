// Demo-mode toy models for the rover and the crab: kinematic, but with the real joint conventions,
// so the Live diagrams, Tune and drive paths behave as they will against the MuJoCo sims.
//   Rover: skid steer over a height field; every wheel stays on the ground, bogie and pair angles
//          follow from the wheel contact heights (bogies + = nose up; the `*_pair` joints are the roll of
//          the dual wheel carriers, + = left tyre up).
//   Crab:  holonomic body velocity, tripod / ripple / wave gait, foot trajectories through the leg IK
//          (coxa yaw, femur + lifts, tibia + folds down).
import { ROVER, ROVER_GEOM } from './data/rover.js';
import { CRAB, CRAB_GEOM, crabLegIK } from './data/crab.js';

const D2R = Math.PI / 180, R2D = 180 / Math.PI;
const STATE_IDX = { idle: 1, fallen: 4, estop: 5, active: 8 };
const clamp = (x, a, b) => Math.max(a, Math.min(b, x));
const approach = (x, t, step) => x + clamp(t - x, -step, step);
const wrapDeg = (d) => ((d + 180) % 360 + 360) % 360 - 180;

function base(manifest) {
  const P = Object.fromEntries(manifest.params.map(p => [p.name, p.default]));
  return {
    P, x: 0, y: 0, psi: 0, th: 0, state: 'idle', armed: false, owner: 0, faults: 0, tms: 0,
    tgt: { v: 0, vy: 0, w: 0 }, cmd: { v: 0, vy: 0, w: 0 }, ttl: 0, vbat: 0,
    setParam(id, name, value) {
      const p = manifest.params.find(q => q.id === id || q.name === name);
      if (!p) return null;
      this.P[p.name] = clamp(Number(value), p.min, p.max);
      return { id: p.id, name: p.name, value: +this.P[p.name].toFixed(6) };
    },
    handle(m) {
      if (m.type === 'drive') {
        if (this.state !== 'active') return;
        this.tgt = { v: (m.v || 0) * 1000, vy: (m.vy || 0) * 1000, w: m.w || 0 }; this.ttl = 300; this.owner = 2;
      } else if (m.type === 'arm') {
        this.armed = !!m.on; this.faults = 0; this.owner = 2;
        this.state = m.on ? 'active' : 'idle';
      } else if (m.type === 'estop') {
        this.state = 'estop'; this.armed = false; this.tgt = { v: 0, vy: 0, w: 0 };
      }
    },
    ramp(dt, accel) {
      if (this.ttl > 0) this.ttl -= dt * 1000; else this.tgt = { v: 0, vy: 0, w: 0 };
      const on = this.state === 'active';
      for (const k of ['v', 'vy']) this.cmd[k] = approach(this.cmd[k], on ? this.tgt[k] : 0, accel * dt);
      this.cmd.w = approach(this.cmd.w, on ? this.tgt.w : 0, 3 * dt);
    },
    common(extra) {
      return {
        type: 'state', t_ms: this.tms, x_mm: Math.round(this.x * 1000), y_mm: Math.round(this.y * 1000),
        heading_deg: +wrapDeg(this.psi * R2D).toFixed(2), vbat_mv: Math.round(this.vbat), state: STATE_IDX[this.state],
        state_name: this.state, faults: this.faults, fault_names: [], owner: this.owner,
        cmd_v: Math.round(this.cmd.v), cmd_w: Math.round(this.cmd.w * 1000), loop_us: 5000 + Math.round((Math.random() - 0.5) * 30), rx_hz: 50,
        ...extra,
      };
    },
  };
}

// ================================================================ rover
const TERRAIN = {
  flat: () => 0,
  rough: (x, y) => 18 * Math.sin(x * 9.1 + 0.6) * Math.sin(y * 7.3) + 11 * Math.sin(x * 23 + y * 5),
  rocks: (x, y) => {   // a rock every ~0.3 m cell, placed and sized by a hash of the cell
    const C = 0.3, ci = Math.floor(x / C), cj = Math.floor(y / C);
    let z = 0;
    for (let i = ci - 1; i <= ci + 1; i++) for (let j = cj - 1; j <= cj + 1; j++) {
      const hsh = (n) => { const v = Math.sin(i * 127.1 + j * 311.7 + n * 74.7) * 43758.5453; return v - Math.floor(v); };
      if (hsh(0) < 0.35) continue;
      const rx = (i + hsh(1)) * C, ry = (j + hsh(2)) * C, r = 0.04 + 0.05 * hsh(3), hgt = 25 + 45 * hsh(4);
      z += hgt * Math.exp(-((x - rx) ** 2 + (y - ry) ** 2) / (r * r));
    }
    return z;
  },
  ramp: (x) => clamp((x - 0.35) * 1000 * Math.tan(14 * D2R), 0, 260),
};

export function createRover() {
  const r = base(ROVER), G = ROVER_GEOM;
  Object.assign(r, { id: 'rover', terrain: 'flat', vbat: 8020, joints: new Array(12).fill(0), roll: 0, pitchRate: 0, vl: 0, vr: 0 });
  r.step = function (dt) {
    this.tms += dt * 1000;
    this.ramp(dt, this.P.max_accel_mm_s2);
    const vmax = this.P.max_speed_mm_s, v = clamp(this.cmd.v, -vmax, vmax) / 1000;
    const wmax = this.P.max_turn_mrad_s / 1000, w = clamp(this.cmd.w, -wmax, wmax);
    this.psi += w * dt;
    this.x += v * Math.cos(this.psi) * dt; this.y += v * Math.sin(this.psi) * dt;
    const half = (G.track / 2) / 1000;
    this.vl = (v - w * half) * 1000; this.vr = (v + w * half) * 1000;
    this.vbat -= 0.0006 + Math.abs(v) * 0.002;
    if (this.vbat < 7000) this.vbat = 8300;
    this.solveSuspension();
  };
  // every wheel on the ground: wheel heights -> pair angles -> bogie angles -> body attitude
  r.solveSuspension = function () {
    const zf = TERRAIN[this.terrain] || TERRAIN.flat;
    const c = Math.cos(this.psi), s = Math.sin(this.psi);
    const at = (bx, by) => zf(this.x + (bx * c - by * s) / 1000, this.y + (bx * s + by * c) / 1000);
    const sides = [];
    for (const side of [1, -1]) {
      const y = side * G.track / 2, bog = [];
      for (const f of [1, -1]) {
        const bx = f * G.bogie_spacing / 2, pairs = [];
        for (const p of [1, -1]) {
          // dual carrier: two tyres side by side (lorry style) at y ± o; it rolls about x to keep both down
          const px = bx + p * G.leg_span / 2, o = (G.wheel_w + G.dual_gap) / 2;
          const zl = at(px, y + o), zr = at(px, y - o);
          pairs.push({ z: (zl + zr) / 2, roll: Math.atan2(zl - zr, 2 * o) });   // + = left tyre up
        }
        bog.push({ z: (pairs[0].z + pairs[1].z) / 2, pitch: Math.atan2(pairs[0].z - pairs[1].z, G.leg_span), pairs });
      }
      sides.push(bog);
    }
    // body rests on the four bogie apexes (no differential): plane fit
    const zFront = (sides[0][0].z + sides[1][0].z) / 2, zRear = (sides[0][1].z + sides[1][1].z) / 2;
    const zLeft = (sides[0][0].z + sides[0][1].z) / 2, zRight = (sides[1][0].z + sides[1][1].z) / 2;
    const pitch = Math.atan2(zFront - zRear, G.bogie_spacing), roll = Math.atan2(zLeft - zRight, G.track); // + = left side up
    const j = [];
    for (const side of sides) for (const b of side) j.push(b.pitch - pitch);
    for (const side of sides) for (const b of side) for (const p of b.pairs) j.push(p.roll - roll);   // pair = roll pivot, relative to the bogie (which only pitches)
    const prev = this.th;
    this.th = pitch; this.roll = roll; this.joints = j.map(a => +a.toFixed(3));
    this.pitchRate = -(pitch - prev) * R2D * 200;
    if (this.state === 'active' && (Math.abs(pitch) > this.P.fall_angle_deg * D2R || Math.abs(roll) > this.P.fall_angle_deg * D2R)) {
      this.state = 'fallen'; this.faults = 0x08;
    }
  };
  r.stateMsg = function () {
    return this.common({ // STATE pitch: + = nose down (PROTOCOL.md)
      pitch_deg: +(-this.th * R2D + (Math.random() - 0.5) * 0.06).toFixed(2), pitch_rate_dps: +this.pitchRate.toFixed(1),
      yaw_rate_dps: +(this.cmd.w * R2D).toFixed(1), v_left: Math.round(this.vl), v_right: Math.round(this.vr),
      roll_deg: +(this.roll * R2D).toFixed(2), // extra field: the toy knows its true roll
    });
  };
  r.jointsMsg = function () { return { type: 'joints', robot: 'rover', names: ROVER.joints, angles_rad: this.joints }; };
  r.setTerrain = function (name) { if (TERRAIN[name]) { this.terrain = name; this.solveSuspension(); } };
  r.reset = function () { Object.assign(this, { x: 0, y: 0, psi: 0, faults: 0, state: this.armed ? 'active' : 'idle' }); this.solveSuspension(); };
  r.solveSuspension();
  return r;
}

// ================================================================ crab
const GAIT = {
  tripod: { duty: 0.5, offset: [0, 0.5, 0, 0.5, 0, 0.5] },
  ripple: { duty: 2 / 3, offset: [0, 2 / 3, 1 / 3, 0, 2 / 3, 1 / 3].map((o, i) => (o + (i % 2) * 0.5) % 1) },
  wave: { duty: 5 / 6, offset: [0, 1, 2, 3, 4, 5].map(i => i / 6) },
};
const GAIT_NAMES = ['tripod', 'ripple', 'wave'];

export function createCrab() {
  const c = base(CRAB), phys = { ...CRAB.physical, ...CRAB_GEOM }, A = CRAB.layout.leg_angles_deg;
  const reach = 205; // neutral foot radius from the body centre (mm)
  Object.assign(c, { id: 'crab', vbat: 11900, phase: 0, lift: 0, feet: A.map(() => ({ dx: 0, dy: 0, z: 0 })), joints: new Array(18).fill(0) });
  c.step = function (dt) {
    this.tms += dt * 1000;
    this.ramp(dt, 400);
    const vmax = this.P.max_speed_mm_s, wmax = this.P.max_turn_mrad_s / 1000;
    const vx = clamp(this.cmd.v, -vmax, vmax), vy = clamp(this.cmd.vy, -vmax, vmax), w = clamp(this.cmd.w, -wmax, wmax);
    const moving = Math.hypot(vx, vy) > 3 || Math.abs(w) > 0.02;
    this.lift = approach(this.lift, moving && this.state === 'active' ? 1 : 0, dt * 4);
    const gait = GAIT[GAIT_NAMES[Math.round(this.P.gait)] || 'tripod'];
    const cyc = this.P.cycle_s;
    if (this.lift > 0) this.phase = (this.phase + dt / cyc) % 1;
    // body motion (world)
    this.psi += w * dt;
    const cp = Math.cos(this.psi), sp = Math.sin(this.psi);
    this.x += (vx * cp - vy * sp) / 1000 * dt; this.y += (vx * sp + vy * cp) / 1000 * dt;
    // feet: stance sweeps backwards under the body, swing arcs forwards
    const zGround = -(this.P.body_height_mm - 18);
    const T = cyc * gait.duty;
    this.joints = [];
    A.forEach((deg, i) => {
      const a = deg * D2R, nx = reach * Math.cos(a), ny = reach * Math.sin(a);
      const sx = (vx - w * ny) * T, sy = (vy + w * nx) * T; // one stance stroke (mm)
      const u = (this.phase + gait.offset[i]) % 1;
      let k, z = zGround;
      if (u < gait.duty) k = 0.5 - u / gait.duty;
      else { const s = (u - gait.duty) / (1 - gait.duty); k = -0.5 + s; z += this.P.step_height_mm * Math.sin(Math.PI * s) * this.lift; }
      this.joints.push(...crabLegIK(phys, deg, nx + k * sx * this.lift, ny + k * sy * this.lift, z).map(v => +v.toFixed(3)));
    });
    this.th = 0.4 * D2R * Math.sin(this.phase * Math.PI * 4) * this.lift;
    this.vl = vx - w * 85; this.vr = vx + w * 85;
    this.vbat -= 0.0015 + this.lift * 0.003;
    if (this.vbat < 10600) this.vbat = 12300;
  };
  c.stateMsg = function () {
    return this.common({
      pitch_deg: +(this.th * R2D).toFixed(2), pitch_rate_dps: 0, yaw_rate_dps: +(this.cmd.w * R2D).toFixed(1),
      v_left: Math.round(this.vl), v_right: Math.round(this.vr), cmd_vy: Math.round(this.cmd.vy),
    });
  };
  c.jointsMsg = function () { return { type: 'joints', robot: 'crab', names: CRAB.joints, angles_rad: this.joints }; };
  c.setTerrain = () => {};
  c.reset = function () { Object.assign(this, { x: 0, y: 0, psi: 0, phase: 0, faults: 0, state: this.armed ? 'active' : 'idle' }); };
  c.step(0.005);
  return c;
}

export const TOYS = { rover: ROVER, crab: CRAB };

// ================================================================ Flamy: IMU, actuators, stand (docs/FLAMY_SKILLS_PLAN.md §3)
// Kinematic stand geometry for the demo: stand angle q (0 = stowed) holds the body at rest angle
// r = 120° − q above the ground (60° → 60°, 119° → 1°); below ~55° the leg doesn't reach the floor.
export const STAND_MAX_DEG = 135;
export const standFor = (restDeg) => clamp(120 - restDeg, 60, 119);
export function restPitchFor(standDeg) { return standDeg >= 55 ? -(90 - clamp(120 - standDeg, 1, 65)) : -86; }

const gauss = () => (Math.random() + Math.random() + Math.random() - 1.5);
/** IMU message (§3.5 units: g, °/s, °) from the body pitch / rate / forward acceleration / yaw rate. */
export function flamyImu({ tms, th, thd, aFwd, yr }) {
  const G = 9.81, c = Math.cos(th), s = Math.sin(th);
  const ax = (aFwd * c - G * s) / G + gauss() * 0.012, az = (aFwd * s + G * c) / G + gauss() * 0.012, ay = gauss() * 0.01;
  const n = Math.hypot(ax, ay, az);
  return {
    type: 'imu', t_ms: Math.round(tms), ax: +ax.toFixed(3), ay: +ay.toFixed(3), az: +az.toFixed(3),
    gx: +(gauss() * 0.4).toFixed(1), gy: +(thd * R2D + gauss() * 0.5).toFixed(1), gz: +(yr * R2D + gauss() * 0.3).toFixed(1),
    pitch: +(th * R2D + gauss() * 0.05).toFixed(2), roll: +(gauss() * 0.08).toFixed(2),
    accel_trust: Math.round(255 * clamp(1 - Math.abs(n - 1) / 0.5, 0, 1)),
  };
}
/** ACTUATORS message (§3.5: thrust m/s², duty −1…1, stand °; front stand ° when the robot has one). */
export function flamyAct({ tms, aL, aR, vL, vR, vmax, stand, standCmd, front, frontCmd, phase, skillId, skillT }) {
  return {
    type: 'actuators', t_ms: Math.round(tms), thrust_l: +aL.toFixed(2), thrust_r: +aR.toFixed(2),
    duty_l: +clamp(vL / vmax, -1, 1).toFixed(3), duty_r: +clamp(vR / vmax, -1, 1).toFixed(3),
    stand_deg: +stand.toFixed(1), stand_cmd_deg: +standCmd.toFixed(1), phase, skill_id: skillId, skill_t_ms: Math.round(skillT),
    ...(front == null ? {} : { front_stand_deg: +front.toFixed(1), front_stand_cmd_deg: +(frontCmd ?? front).toFixed(1) }),
  };
}
/** JOINTS for the Live CAD: manifest order [stand_joint, front_stand_joint] (rad, 0 = stowed). */
export function flamyJoints({ stand, front }) {
  return { type: 'joints', robot: 'flamy', names: ['stand_joint', 'front_stand_joint'],
    angles_rad: [+(stand * D2R).toFixed(3), +((front || 0) * D2R).toFixed(3)] };
}

// ================================================================ skills (robots/<id>/skills, §3.4)
export function demoSkills(robot) {
  if (robot !== 'flamy') return { installed: [], candidates: [] };
  return {
    installed: [
      { name: 'balance', id: 1, title: 'Balance', kind: 'gains', version: 3, status: 'promoted', rate_hz: 200, eval: { flat_floor: { falls: 0, settle_s: 0.62 } }, trained: { algo: 'cem', steps: 48000 } },
      { name: 'get_up', id: 2, title: 'Get up', kind: 'sequence', version: 2, status: 'promoted', rate_hz: 100, eval: { back_rest: { success_pct: 96, time_s: 2.4 }, face_down: { success_pct: 71, time_s: 3.1 } }, requires: ['stand'] },
      { name: 'rest_down', id: 3, title: 'Rest down', kind: 'sequence', version: 1, status: 'promoted', rate_hz: 100, eval: { flat_floor: { success_pct: 100, time_s: 1.9 } }, requires: ['stand'] },
    ],
    candidates: [
      { name: 'get_up', id: 2, title: 'Get up', kind: 'mlp', version: 3, status: 'candidate', job: 'a-0042', eval: { back_rest: { success_pct: 99, time_s: 1.9 } }, trained: { algo: 'cma-es', steps: 1.2e6 } },
      { name: 'turn_left', id: 4, title: 'Turn left', kind: 'mlp', version: 1, status: 'candidate', job: 'a-0039', eval: { flat_floor: { err_deg: 3.1, time_s: 1.2 } }, trained: { algo: 'openai-es', steps: 6.4e5 } },
    ],
  };
}

// ================================================================ training arena (§3.5 arena_scene / arena_frame)
const ARENA_HALF = [3, 1.5];
function hash(i, n) { const v = Math.sin(i * 127.1 + n * 311.7) * 43758.5453; return v - Math.floor(v); }
/** Terrain for a run: the scene message plus the height function the toy drives on. */
export function arenaTerrain(kind) {
  const [hx, hy] = ARENA_HALF;
  const hfield = (nrow, ncol, zmax, f) => {
    const data = [];
    for (let i = 0; i < nrow; i++) for (let j = 0; j < ncol; j++) {
      const x = -hx + (2 * hx * j) / (ncol - 1), y = -hy + (2 * hy * i) / (nrow - 1);
      data.push(+clamp(f(x, y) / zmax, 0, 1).toFixed(4));
    }
    const at = (x, y) => {
      const u = (x + hx) / (2 * hx) * (ncol - 1), w = (y + hy) / (2 * hy) * (nrow - 1);
      if (u < 0 || w < 0 || u > ncol - 1 || w > nrow - 1) return 0;
      const j = Math.min(ncol - 2, Math.floor(u)), i = Math.min(nrow - 2, Math.floor(w)), fu = u - j, fw = w - i, d = (r, c) => data[r * ncol + c] * zmax;
      return (d(i, j) * (1 - fu) + d(i, j + 1) * fu) * (1 - fw) + (d(i + 1, j) * (1 - fu) + d(i + 1, j + 1) * fu) * fw;
    };
    return { hf: { nrow, ncol, size: [hx, hy, zmax, 0.02], data }, at };
  };
  if (kind === 'rough') {
    const { hf, at } = hfield(61, 121, 0.08, (x, y) => 0.04 + 0.02 * Math.sin(x * 4.1 + 0.6) * Math.sin(y * 3.3) + 0.012 * Math.sin(x * 9.7 + y * 2.3) + 0.006 * Math.sin(x * 17 - y * 11));
    return { scene: { kind, size: ARENA_HALF, hfield: hf, boxes: [] }, height: at };
  }
  if (kind === 'ramp') {
    const { hf, at } = hfield(9, 121, 0.2, (x) => clamp((x + 0.6) * Math.tan(8 * D2R), 0, 0.2));
    return { scene: { kind, size: ARENA_HALF, hfield: hf, boxes: [] }, height: at };
  }
  const boxes = [];
  if (kind === 'step') boxes.push({ pos: [1.9, 0, 0.0125], size: [1.1, hy, 0.0125] }, { pos: [0.55, 0, 0.0125], size: [0.25, hy, 0.0125], quat: [0.9998, 0, 0.0175, 0], rgba: [0.78, 0.74, 0.68, 1] });
  if (kind === 'rocks') {
    for (let i = 0; i < 46; i++) {
      const x = -2.6 + 5.4 * hash(i, 1), y = -1.3 + 2.6 * hash(i, 2);
      if (Math.abs(y) < 0.12 && x < -1.7) continue;   // keep the start clear
      const s = 0.02 + 0.045 * hash(i, 3), hz = 0.008 + 0.018 * hash(i, 4), yaw = hash(i, 5) * Math.PI;
      boxes.push({ pos: [+x.toFixed(3), +y.toFixed(3), +hz.toFixed(4)], size: [+s.toFixed(3), +(s * (0.6 + 0.6 * hash(i, 6))).toFixed(3), +hz.toFixed(4)], quat: [+Math.cos(yaw / 2).toFixed(4), 0, 0, +Math.sin(yaw / 2).toFixed(4)] });
    }
  }
  const height = (x, y) => {
    let z = 0;
    for (const b of boxes) {
      const q = b.quat || [1, 0, 0, 0], yaw = 2 * Math.atan2(q[3], q[0]), c = Math.cos(-yaw), s = Math.sin(-yaw);
      const dx = x - b.pos[0], dy = y - b.pos[1], lx = dx * c - dy * s, ly = dx * s + dy * c;
      if (Math.abs(lx) <= b.size[0] && Math.abs(ly) <= b.size[1]) z = Math.max(z, b.pos[2] + b.size[2]);
    }
    return z;
  };
  return { scene: { kind: kind === 'step' || kind === 'rocks' ? kind : 'flat', size: ARENA_HALF, boxes }, height };
}

const ARENA_Z = { flamy: 0.045, rover: 0.13, crab: 0.11 };   // base link above the ground at rest (demo only)

/** The arena runner: scripted episodes of the robot on terrain, streamed like the server would. */
export function createArena(robot, emit, log) {
  let timer = null, cfg = null, terr = null, simT = 0, ep = 0, agents = [], frameN = 0;
  const train = () => !!cfg?.job;
  const skill = () => cfg?.scenario || (cfg?.job?.includes('get_up') ? 'get_up' : cfg?.job?.includes('turn') ? 'turn_left' : 'drive');
  const R = 0.045;
  const doneT = () => (skill() === 'get_up' ? 7 : skill() === 'rest_down' ? 4.5 : 8);
  function newEpisode() {
    ep++;
    const n = train() ? 3 : 1;
    // learning curve: early training episodes fail more often
    const skillP = train() ? clamp(0.35 + ep * 0.06, 0, 0.97) : 0.95;
    agents = Array.from({ length: n }, (_, i) => ({
      x: -2.2, y: (i - (n - 1) / 2) * 0.55, psi: (hash(ep * 7 + i, 9) - 0.5) * 0.25, th: 0, v: 0, ang: 0, stand: 0, ret: 0,
      fail: hash(ep * 13 + i, 4) > skillP, failAt: 1.2 + 2.5 * hash(ep + i, 8), gain: 0.8 + 0.4 * hash(ep * 3 + i, 2),
    }));
    if (skill() === 'get_up') agents.forEach(a => { a.stand = standFor(45); a.th = restPitchFor(a.stand) * D2R; });
    simT = 0;
  }
  function stepAgent(a, t, dt) {
    const k = skill();
    let phase = 5, thT = 0, vT = 0.32 * a.gain, wT = 0.15 * Math.sin(t * 0.9 + a.y * 3);
    if (k === 'get_up') {
      if (t < 0.35) { phase = 1; thT = restPitchFor(a.stand) * D2R; vT = 0; }
      else if (t < 1.45) { phase = 2; a.stand = approach(a.stand, STAND_MAX_DEG, 120 * dt); thT = -32 * D2R; vT = 0; }
      else if (t < 2.0) { phase = 3; thT = -6 * D2R; vT = -0.25; }
      else if (t < 2.4) { phase = 4; thT = 1.5 * D2R; vT = 0; }
      else { phase = 5; a.stand = approach(a.stand, 0, 180 * dt); }
      if (t < 2.4) wT = 0;
      if (a.fail && t > 1.5 && t < 4) { phase = 3; thT = restPitchFor(standFor(45)) * D2R; vT = 0; a.stand = standFor(45); }
    } else if (k === 'rest_down') {
      if (t > 1.5) { phase = t < 3.1 ? 6 : 7; a.stand = approach(a.stand, standFor(45), 150 * dt); thT = t < 3.1 ? restPitchFor(a.stand) * D2R * clamp((t - 1.5) / 1.6, 0, 1) : restPitchFor(a.stand) * D2R; vT = 0; wT = 0; }
    } else if (k === 'turn_left' || k === 'turn_right' || k === 'spin_in_place') {
      vT = 0; wT = (k === 'turn_right' ? -1 : 1) * 1.6 * a.gain;
    }
    if (k !== 'get_up' && k !== 'rest_down' && a.fail && t > a.failAt) { phase = 0; a.stand = approach(a.stand, standFor(45), 300 * dt); thT = restPitchFor(a.stand) * D2R; vT = 0; wT = 0; }
    const upright = Math.abs(a.th) < 0.3;
    const lean = upright ? 0.05 * Math.sin(t * 7 + a.y) + (vT - a.v) * 0.25 : 0;
    a.th += (thT + lean - a.th) * clamp(dt * (phase === 3 ? 7 : 4), 0, 1);
    a.v += (vT - a.v) * clamp(dt * 3, 0, 1);
    a.psi += wT * dt;
    a.x += a.v * Math.cos(a.psi) * dt; a.y += a.v * Math.sin(a.psi) * dt;
    a.y = clamp(a.y, -1.35, 1.35);
    a.ang += a.v / R * dt;
    a.ret += dt * (Math.cos(a.th) * 1.0 + (phase === 5 ? a.v * 2 : 0) - (phase === 0 ? 1.5 : 0));
    return phase;
  }
  function pose(a) {
    const z = terr.height(a.x, a.y) + (ARENA_Z[robot] ?? 0.05);
    // q = yaw(psi) * pitch(th), as [w, x, y, z]
    const cy = Math.cos(a.psi / 2), sy = Math.sin(a.psi / 2), cp = Math.cos(a.th / 2), sp = Math.sin(a.th / 2);
    return { p: [+a.x.toFixed(4), +a.y.toFixed(4), +z.toFixed(4)], q: [+(cy * cp).toFixed(5), +(-sy * sp).toFixed(5), +(cy * sp).toFixed(5), +(sy * cp).toFixed(5)] };
  }
  let lastWall = 0;
  function tick() {
    // advance by wall-clock time (a throttled background tab still keeps up), in ≤ 1/30 s steps
    const nowW = performance.now(), wall = lastWall ? Math.min(0.25, (nowW - lastWall) / 1000) : 1 / 30;
    lastWall = nowW;
    let left = wall * (cfg.speed || 1), phase = 0;
    while (left > 1e-6) {
      const dt = Math.min(1 / 30, left); left -= dt; simT += dt;
      agents.forEach((a, i) => { const p = stepAgent(a, simT, dt); if (!i) phase = p; });
      if (simT >= doneT() || agents.every(a => a.x > 2.7)) break;
    }
    const dt = 1 / 30;
    const out = agents.map((a, i) => ({ name: `#${i + 1}`, bodies: { base: pose(a) }, reward: +a.ret.toFixed(2),
      joints: robot === 'flamy' ? { left_wheel_joint: +a.ang.toFixed(3), right_wheel_joint: +a.ang.toFixed(3), stand_joint: +(a.stand * D2R).toFixed(3) } : {} }));
    const a0 = agents[0];
    emit({ type: 'arena_frame', t: +simT.toFixed(3), terrain: terr.scene.kind, bodies: out[0].bodies, joints: out[0].joints, reward: out[0].reward,
      episode: ep, phase, success: simT + dt >= doneT() ? !a0.fail : undefined, agents: out.length > 1 ? out : undefined });
    frameN++;
    if (simT >= doneT() || agents.every(a => a.x > 2.7)) {
      if (train() && ep % 8 === 0) log(1, 'studio', `arena ${cfg.job}: episode ${ep} · mean return ${(agents.reduce((s, a) => s + a.ret, 0) / agents.length).toFixed(1)}`);
      newEpisode();
    }
  }
  return {
    get running() { return !!timer; },
    start(c) {
      this.stop(true);
      cfg = { speed: 1, terrain: 'rough', ...c };
      terr = arenaTerrain(cfg.terrain);
      ep = 0; newEpisode();
      emit({ type: 'arena', running: true, status: 'running', job: cfg.job || null, scenario: cfg.scenario || null, terrain: terr.scene.kind === 'flat' ? cfg.terrain : terr.scene.kind, speed: cfg.speed, error: null });
      emit({ type: 'arena_scene', terrain: terr.scene });
      log(1, 'studio', `arena: ${cfg.job ? `training ${cfg.job}` : `evaluating ${cfg.scenario}`} on ${cfg.terrain} at ${cfg.speed}×`);
      lastWall = 0;
      timer = setInterval(tick, 1000 / 30);
    },
    setSpeed(v) { if (cfg) { cfg.speed = v; emit({ type: 'arena', running: !!timer, speed: v }); } },
    stop(quiet) {
      if (timer) { clearInterval(timer); timer = null; if (!quiet) { emit({ type: 'arena', running: false, status: 'stopped' }); log(1, 'studio', 'arena stopped'); } }
    },
  };
}
