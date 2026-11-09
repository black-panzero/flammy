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
