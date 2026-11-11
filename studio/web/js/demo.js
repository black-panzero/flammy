// Built-in simulator for demo mode. Speaks the same messages as the Studio server
// (protocol/STUDIO_API.md) so every screen works without hardware or backend.
// Physics: planar inverted pendulum on wheels, driven by the exact firmware control law.
import { PARAMS, FLAMY } from './data/flamy.js';
import { createRover, createCrab, TOYS, flamyImu, flamyAct, flamyJoints, standFor, restPitchFor, STAND_MAX_DEG, demoSkills, createArena } from './demo_toys.js';
import { buildDescriptor, cardFrom, DEMO, JOBS, demoJobResult } from './data/workspaces.js';
import { createW4 } from './demo_w4.js';

const G = 9.81, DT = 0.005, D2R = Math.PI / 180, R2D = 180 / Math.PI;
// The toy plant is stiffer than the real robot, so the speed-loop gains are scaled to keep
// firmware defaults stable here; raising kp_speed ~4x still produces the classic wobble.
const SPEED_MODEL = 1.0; // tuned defaults are stable; kept as a knob for experiments

const PLACES0 = [
  { id: 'p1', name: 'Front door', x: 2.6, y: 0.4, yaw: 0 },
  { id: 'p2', name: 'Kitchen', x: -1.3, y: 1.9, yaw: 2.2 },
  { id: 'p3', name: 'Charging dock', x: 0, y: 0, yaw: 0 },
  { id: 'p4', name: 'Living room window', x: 1.1, y: -1.7, yaw: -1.4 },
];

const LOG_LINES = {
  robot: [
    [1, 'IMU ok · MPU-6050 @0x68 · gyro bias calibrated'], [1, 'telemetry subscriber added 192.168.1.20:52114'],
    [0, 'loop jitter p99 61 µs'], [0, 'speed loop integrator 3.2'], [1, 'owner → studio (src 2)'],
    [2, 'drive ttl expired, ramping setpoint to 0'], [0, 'heartbeat rx from studio'], [1, 'state balancing'],
    [2, 'vbat 11.42 V under load'], [0, 'param kp_pitch = 0.320'], [3, 'tilt fault: |pitch| 41.2° > fall_angle 40.0°'],
  ],
  studio: [
    [1, 'ui client connected'], [0, 'udp tx DRIVE v=0.18 w=0.00 ttl=300'], [1, 'recorder flushed 4,812 frames'],
    [0, 'rtt sample 0.8 ms'], [1, 'sim realtime factor 1.00'], [2, 'ui drive stream gap 340 ms'],
    [1, 'trainer worker idle'], [0, 'state relay 30 Hz (robot 50 Hz)'],
  ],
  phone: [
    [1, 'ARKit tracking normal'], [1, 'speech recognizer ready (on-device)'], [0, 'vision: person 0.84'],
    [2, 'ARKit tracking limited: insufficient features'], [1, 'brain → thinking'], [1, 'Claude plan: 4 steps'],
    [0, 'frame 640×360 q0.6 22 KB'], [1, 'face emote: curious'],
  ],
};

const TOY_LINES = {
  rover: [[1, 'IMU ok · MPU-6050 @0x68'], [0, 'ch lff 412 mm/s · lfr 405 mm/s'], [0, 'yaw loop err 0.02 rad/s'], [1, 'owner → studio (src 2)'], [2, 'ch rrf current high 1.4 A'], [0, 'bogie lf +6.1° rf +4.8°']],
  crab: [[1, 'servo bus ok · 18/18 answered'], [0, 'gait tripod phase 0.42'], [0, 'leg3 femur load 0.61 N·m'], [1, 'owner → studio (src 2)'], [2, 'servo 11 temp 52 °C'], [0, 'IK solve 0.21 ms']],
};

export function createDemo(emit, { phone: withPhone = true, robot: initialRobot = 'flamy', autoArm = true, terrain = null } = {}) {
  const P = Object.fromEntries(PARAMS.map(p => [p.name, p.default]));
  const saved = { ...P };
  const s = {
    th: 1.5 * D2R, thd: 0, v: 0, x: 0, y: 0, psi: 0.15, yr: 0,
    cmdV: 0, cmdW: 0, tgtV: 0, tgtW: 0, ttl: 0, integ: 0, integP: 0, target: 0, aCmd: 0,
    armed: true, state: 'balancing', mode: 'balance', faults: 0, owner: 2,
    vbat: 11840, tick: 0, tms: 0, fallenAt: 0, waitAt: 0, calibAt: 0, lastLoop: 5000,
    simRunning: true, phoneMass: 174, scenario: 'flat_floor',
    // kickstand + get-up (docs/FLAMY_SKILLS_PLAN.md §3.3)
    stand: 0, standCmd: 0, phase: 0, phaseAt: 0, gu: null, low: null, skill: 0, skillAt: 0, skillEnd: 0, kin: null, vbody: 0,
    // front kickstand: front leg angle / command (same toy kinematics as the rear, mirrored), lie = face-down pose
    front: 0, frontCmd: 0, lie: 78 * D2R,
  };
  P.stand_rest_deg = P.stand_rest_deg ?? 45; P.stand_auto = P.stand_auto ?? 1; P.getup_enable = P.getup_enable ?? 1; P.stand_speed_dps = P.stand_speed_dps ?? 180;
  P.front_stand_enable = P.front_stand_enable ?? 1; P.front_rest_deg = P.front_rest_deg ?? 50;
  const hasFront = () => !!P.front_stand_enable;
  const frontRestPitch = () => (90 - Math.max(30, Math.min(60, P.front_rest_deg))) * D2R;   // + = leaning forward
  const VIOLENT_DPS = 130;   // forward fall faster than this (or a shove > 8 N): the front leg is too late (nose + guard)
  let timers = [], places = PLACES0.map(p => ({ ...p })), recording = null, jobSeq = 3;
  let mission = null, missionSeq = 3, person = { x: 2.0, y: -0.6, vis: true }, userDriveT = 0;
  const cam = document.createElement('canvas'); cam.width = 640; cam.height = 360;
  const cx = cam.getContext('2d');
  let lastFrame = null;

  const nowS = () => Date.now() / 1000;
  const log = (level, source, text, t = nowS(), robot = active) => emit({ type: 'log', level, source, text, t, robot });

  // ---------- physics ----------
  function L() { return 0.25 + (s.phoneMass - 174) * 0.0006; }

  function step() {
    s.tick++; s.tms += 5;
    // DRIVE ttl
    if (s.ttl > 0) s.ttl -= DT * 1000; else { s.tgtV = 0; s.tgtW = 0; }
    // setpoint ramp
    const maxV = P.max_speed_mm_s, acc = P.max_accel_mm_s2 * DT;
    const tv = Math.max(-maxV, Math.min(maxV, s.tgtV));
    s.cmdV += Math.max(-acc, Math.min(acc, tv - s.cmdV));
    s.cmdW += Math.max(-0.05, Math.min(0.05, s.tgtW - s.cmdW));
    const vmm = s.v * 1000;
    const motorsOn = s.state === 'balancing';
    s.stand += Math.max(-P.stand_speed_dps * DT, Math.min(P.stand_speed_dps * DT, s.standCmd - s.stand));
    s.front += Math.max(-P.stand_speed_dps * DT, Math.min(P.stand_speed_dps * DT, s.frontCmd - s.front));
    if (recoveryStep()) return;

    if (s.state === 'wheels_test') {
      s.th += (0 - s.th) * 0.05; s.thd = 0;
      s.v = s.cmdV / 1000;
    } else if (motorsOn) {
      if (s.tick % 4 === 0) { // 50 Hz speed loop
        const err = s.cmdV - vmm;
        s.integ = Math.max(-2000, Math.min(2000, s.integ + err * 0.02));
        const tilt = P.max_tilt_deg;
        s.target = Math.max(-tilt, Math.min(tilt, SPEED_MODEL * (P.kp_speed * err + P.ki_speed * s.integ))) + P.pitch_trim_deg;
      }
      const pitch = s.th * R2D + noise(0.02), prate = s.thd * R2D + noise(0.4);
      const e = pitch - s.target;
      s.integP = Math.max(-50, Math.min(50, s.integP + e * DT));
      s.aCmd = P.kp_pitch * e + P.kd_pitch * prate + P.ki_pitch * s.integP;
      s.v += s.aCmd * DT;
      s.v = Math.max(-maxV / 1000, Math.min(maxV / 1000, s.v));
    } else {
      s.aCmd = 0; s.v *= 0.96; // coasting / braked
    }
    if (s.state !== 'wheels_test') {
      const a = motorsOn ? s.aCmd : 0;
      let thdd = (G * Math.sin(s.th) - a * Math.cos(s.th)) / L() - 0.08 * s.thd;
      if (s.state === 'idle' || s.state === 'estop' || s.state === 'armed_wait' || s.state === 'calibrating') {
        // resting on the kickstand (or being held upright for armed_wait)
        const rest = s.state === 'armed_wait' ? 0 : -11 * D2R;
        thdd = (rest - s.th) * 60 - 12 * s.thd;
      }
      s.thd += thdd * DT; s.th += s.thd * DT;
      if (Math.abs(s.th) > 82 * D2R) { s.th = Math.sign(s.th) * 82 * D2R; s.thd = 0; }
    }
    if (s.skillEnd && s.tms > s.skillEnd) { s.skillEnd = 0; s.skill = 0; s.tgtW = 0; log(1, 'robot', 'turn done'); }
    if (s.skillEnd) { s.ttl = 300; }
    // yaw
    const track = P.track_mm / 1000;
    let dv = 0;
    if (motorsOn || s.state === 'wheels_test') dv = (P.k_yaw * s.cmdW + P.kp_yaw * (s.cmdW - s.yr)) * track / 2;
    s.yr = (2 * dv) / track;
    s.psi += s.yr * DT;
    s.x += s.v * Math.cos(s.psi) * DT; s.y += s.v * Math.sin(s.psi) * DT;
    s.vl = (s.v - dv) * 1000; s.vr = (s.v + dv) * 1000;

    // safety
    const pd = s.th * R2D;
    if (motorsOn && Math.abs(pd) > P.fall_angle_deg) {
      s.state = 'fallen'; s.faults |= 0x08; s.fallenAt = s.tms; s.integ = 0; s.integP = 0;
      log(3, 'robot', `tilt fault: |pitch| ${Math.abs(pd).toFixed(1)}° > fall_angle ${P.fall_angle_deg.toFixed(1)}°`);
      if (P.stand_auto) {
        const fwd = s.th > 0, violent = fwd && (Math.abs(s.thd * R2D) > VIOLENT_DPS || (s.shove || 0) > 8);
        s.shove = 0;
        s.kin = { kind: 'catch', from: s.th, t0: s.tms, violent };
        if (!fwd) { s.standCmd = STAND_MAX_DEG * 0.9; log(1, 'robot', 'stand: catch'); }
        else if (hasFront()) { s.frontCmd = standFor(P.front_rest_deg); log(1, 'robot', violent ? 'front stand: catch (falling fast)' : 'front stand: catch'); }
      }
    }
    if (s.state === 'fallen' && !P.stand_auto && s.tms - s.fallenAt > 2600) {
      // someone picks Flamy up
      s.th = 2 * D2R; s.thd = 0; s.v = 0; s.faults &= ~0x08;
      if (s.armed) { s.state = 'armed_wait'; s.waitAt = s.tms; log(1, 'robot', 'held upright, re-arming'); }
      else s.state = 'idle';
    }
    if (s.state === 'armed_wait' && s.tms - s.waitAt > 1000) { s.state = 'balancing'; s.th = 0.5 * D2R; s.thd = 0; log(1, 'robot', 'state balancing'); }
    if (s.state === 'calibrating' && s.tms - s.calibAt > 3000) { s.state = 'idle'; log(1, 'robot', 'IMU calibration done · bias gx -0.42 gy 0.11 gz 0.07 °/s'); }

    // battery: slow drain + sag under accel
    s.vbat -= 0.0009 + Math.abs(s.aCmd) * 0.0004;
    if (s.vbat < 10200) s.vbat = 12550; // demo: swap the pack
    s.lastLoop = 5000 + Math.round(noise(14)) + (Math.random() < 0.004 ? 180 : 0);
  }

  // ---------- kickstand supervisor (kinematic, scripted like the firmware's phases) ----------
  const PH_GETUP_BACK = [[1, 350], [2, 1100], [3, 550], [4, 400]];
  const PH_GETUP_FRONT = [[1, 350], [3, 900], [4, 400]];          // face down, no front stand: wheel swing
  const PH_GETUP_FRONT_STAND = [[1, 350], [2, 1300], [4, 400]];   // face down: the front leg levers it up
  const ease = (k) => k * k * (3 - 2 * k);
  function setTh(th) { const prev = s.th; s.th = th; s.thd = (th - prev) / DT; }
  function startGetup() {
    if (!P.getup_enable) { log(2, 'robot', 'get-up disabled (getup_enable = 0)'); return; }
    const front = s.th > 0.3, fs = front && hasFront();
    s.gu = { seq: fs ? PH_GETUP_FRONT_STAND : front ? PH_GETUP_FRONT : PH_GETUP_BACK, i: 0, t0: s.tms, from: s.th, front, fs };
    s.state = 'getting_up'; s.faults = 0; s.armed = true; s.owner = 2; s.kin = null; s.low = null;
    s.phase = 1; s.phaseAt = s.tms; s.skill = 2; s.skillAt = s.tms;
    log(1, 'robot', `get-up (${fs ? 'face down: front stand push' : front ? 'face down: wheel swing' : 'from the stand'})`);
  }
  function startLowering(armedAfter = false) {
    s.state = 'lowering'; s.low = { t0: s.tms, from: s.th }; s.phase = 6; s.phaseAt = s.tms; s.skill = 3; s.skillAt = s.tms;
    s.standCmd = standFor(P.stand_rest_deg); s.tgtV = s.tgtW = 0; s.armed = armedAfter;
    log(1, 'robot', `rest down onto the stand (${P.stand_rest_deg.toFixed(0)}° from the ground)`);
  }
  // returns true when it moved the body itself this tick
  function recoveryStep() {
    const rest = restPitchFor(s.kin || s.state === 'lowering' ? Math.max(s.stand, s.standCmd) : s.stand) * D2R;
    s.aCmd = 0;
    if (s.state === 'getting_up') {
      const g = s.gu, ph = g.seq[g.i], el = s.tms - s.phaseAt;
      const k = Math.min(1, el / (ph ? ph[1] : 1));
      if (ph) {
        const p = ph[0];
        if (p === 1) { s.standCmd = g.front ? 0 : s.stand; if (g.fs) s.frontCmd = Math.max(s.front, standFor(90 - g.from * R2D)); setTh(g.from); }
        else if (p === 2 && g.fs) { s.standCmd = 0; s.frontCmd = STAND_MAX_DEG; setTh(g.from + (8 * D2R - g.from) * ease(k)); }
        else if (p === 2) { s.standCmd = STAND_MAX_DEG; setTh(g.from + (-32 * D2R - g.from) * ease(k)); }
        else if (p === 3) { const a = g.front ? 78 * D2R : -32 * D2R; setTh(a + ((g.front ? 8 : -6) * D2R - a) * ease(k)); s.aCmd = g.front ? 5.5 : -6.5; s.v = Math.max(-0.25, Math.min(0.25, s.v + s.aCmd * DT * 0.25)); }
        else if (p === 4) { const a = (g.front ? 8 : -6) * D2R; setTh(a + (1.5 * D2R - a) * ease(k)); s.aCmd = g.front ? -3 : 4; s.v *= 0.97; if (g.fs) s.frontCmd = 0; }
        if (el >= ph[1]) {
          g.i++; s.phaseAt = s.tms;
          if (g.i >= g.seq.length) { s.state = 'balancing'; s.phase = 5; s.th = 1.5 * D2R; s.thd = 0; s.integ = s.integP = 0; s.standCmd = 0; s.frontCmd = 0; s.skill = 0; log(1, 'robot', `upright in ${((s.tms - g.t0) / 1000).toFixed(1)} s · balancing · stand stowing`); }
          else s.phase = g.seq[g.i][0];
        }
      }
      move(); return true;
    }
    if (s.state === 'balancing' && s.phase === 5 && s.tms - s.phaseAt > 1200) s.phase = 0;
    if (s.state === 'lowering') {
      const el = s.tms - s.low.t0;
      if (s.phase === 6) { setTh(s.low.from + (rest - s.low.from) * ease(Math.min(1, el / 1600))); s.aCmd = el < 1600 ? -0.6 : 0; if (el >= 1600) { s.phase = 7; s.phaseAt = s.tms; } }
      else { setTh(rest); if (s.tms - s.phaseAt > 400) { s.state = 'resting'; s.phase = 0; s.skill = 0; s.armed = false; log(1, 'robot', 'resting on the stand · motors off'); } }
      s.v *= 0.95; move(); return true;
    }
    const onFront = s.th > 0.2 && s.front > 30;
    if (s.kin?.kind === 'catch' || s.state === 'resting' || (s.state === 'estop' && (s.stand > 1 || s.front > 1))) {
      // falling onto a stand (or settling on it): ease to its rest pitch. Forward: the front stand catches it, unless
      // it fell too fast (nose + phone guard) or there is none (bumper)
      const fwd = s.kin ? s.kin.from > 0 : s.th > 0.2;
      const caughtFront = fwd && hasFront() && !(s.kin?.violent);
      const tgt = !fwd ? rest : caughtFront && (s.kin || onFront) ? frontRestPitch() : s.kin?.violent ? 100 * D2R : s.lie;
      setTh(s.th + (tgt - s.th) * Math.min(1, DT * 6));
      if (s.kin && Math.abs(s.th - tgt) < 0.02) {
        const violent = s.kin.violent;
        s.kin = null;
        if (tgt < 0) { s.state = s.state === 'estop' ? 'estop' : 'resting'; s.faults &= ~0x08; s.armed = false; log(1, 'robot', 'caught by the stand · resting'); }
        else if (caughtFront) { s.state = s.state === 'estop' ? 'estop' : 'resting'; s.faults &= ~0x08; s.armed = false; log(1, 'robot', `caught by the front stand · resting ${P.front_rest_deg.toFixed(0)}° from the ground, phone clear`); }
        else {
          s.standCmd = 0; s.lie = violent ? 100 * D2R : 78 * D2R;
          if (s.state !== 'estop') s.state = 'fallen';
          log(2, 'robot', violent ? 'fell forward onto the nose and phone guard (too fast to catch) · arm to get up' : 'fell forward onto the bumper · arm to get up');
        }
      }
      s.v *= 0.9; move(); return true;
    }
    if (s.state === 'fallen' && P.stand_auto) { setTh(s.th + ((s.th > 0 ? s.lie * R2D : -86) * D2R - s.th) * Math.min(1, DT * 6)); s.v *= 0.9; move(); return true; }
    return false;
  }
  function move() {
    if (s.skillEnd && s.tms > s.skillEnd) { s.skillEnd = 0; s.skill = 0; s.tgtW = 0; }
    const track = P.track_mm / 1000;
    s.yr = 0; s.x += s.v * Math.cos(s.psi) * DT; s.y += s.v * Math.sin(s.psi) * DT;
    s.vl = s.v * 1000; s.vr = s.v * 1000; void track;
    s.vbat -= 0.0009;
  }
  function imuMsg() { return flamyImu({ tms: s.tms, th: s.th, thd: s.thd, aFwd: s.aCmd || 0, yr: s.yr || 0 }); }
  function actMsg() {
    const track = P.track_mm / 1000, dA = (P.kp_yaw * (s.cmdW - (s.yr || 0))) * track * 4;
    return flamyAct({ tms: s.tms, aL: (s.aCmd || 0) - dA, aR: (s.aCmd || 0) + dA, vL: s.vl || 0, vR: s.vr || 0, vmax: P.max_speed_mm_s,
      stand: s.stand, standCmd: s.standCmd, front: hasFront() ? s.front : null, frontCmd: s.frontCmd,
      phase: s.phase, skillId: s.skill, skillT: s.skill ? s.tms - s.skillAt : 0 });
  }

  function noise(a) { return (Math.random() + Math.random() + Math.random() - 1.5) * a; }

  // ---------- autopilot (missions) ----------
  function autopilot() {
    if (!mission || mission.phase !== 'go' || s.state !== 'balancing') return;
    if (Date.now() - userDriveT < 1500) return; // operator override
    const goal = mission.goal;
    const dx = goal.x - s.x, dy = goal.y - s.y, d = Math.hypot(dx, dy);
    if (d < 0.15) { advanceMission(); s.tgtV = 0; s.tgtW = 0; return; }
    let he = Math.atan2(dy, dx) - s.psi; he = Math.atan2(Math.sin(he), Math.cos(he));
    s.tgtW = Math.max(-1.6, Math.min(1.6, 2.2 * he));
    s.tgtV = Math.max(0, Math.min(320, 420 * d)) * Math.max(0, Math.cos(he)) ** 2;
    s.ttl = 300;
  }

  // ---------- emit state ----------
  function stateMsg() {
    return {
      type: 'state', t_ms: s.tms, pitch_deg: +(s.th * R2D + noise(0.03)).toFixed(2), pitch_rate_dps: +(s.thd * R2D).toFixed(1),
      yaw_rate_dps: +(s.yr * R2D).toFixed(1), v_left: Math.round(s.vl || 0), v_right: Math.round(s.vr || 0),
      x_mm: Math.round(s.x * 1000), y_mm: Math.round(s.y * 1000), heading_deg: +(((s.psi * R2D + 180) % 360 + 360) % 360 - 180).toFixed(2),
      vbat_mv: Math.round(s.vbat), state: ['boot', 'idle', 'armed_wait', 'balancing', 'fallen', 'estop', 'wheels_test', 'calibrating', 'active', 'getting_up', 'resting', 'lowering'].indexOf(s.state),
      state_name: s.state, faults: s.faults, fault_names: s.faults & 0x08 ? ['tilt'] : [], owner: s.owner,
      cmd_v: Math.round(s.cmdV), cmd_w: Math.round(s.cmdW * 1000), loop_us: s.lastLoop, rx_hz: 50,
      target_pitch_deg: +s.target.toFixed(2), // extra field: the sim knows its true speed-loop output
    };
  }

  // ---------- fake phone camera ----------
  function project(wx, wy) {
    const b = body();
    const dx = wx - b.x, dy = wy - b.y;
    const fwd = dx * Math.cos(b.psi) + dy * Math.sin(b.psi);
    const left = -dx * Math.sin(b.psi) + dy * Math.cos(b.psi);
    if (fwd < 0.25) return null;
    return { sx: 320 - (left / fwd) * 420, dist: fwd };
  }

  function drawCamera() {
    const W = 640, H = 360;
    const b = body();
    const horizon = H * 0.5 + b.th * R2D * 7; // the phone tilts with the body
    const g = cx.createLinearGradient(0, 0, 0, H);
    g.addColorStop(0, '#3a332c'); g.addColorStop(Math.max(0.01, Math.min(0.99, horizon / H)), '#6b5f52');
    g.addColorStop(Math.max(0.02, Math.min(1, horizon / H + 0.01)), '#5a4634'); g.addColorStop(1, '#2b2119');
    cx.fillStyle = g; cx.fillRect(0, 0, W, H);
    // floor boards
    cx.strokeStyle = 'rgba(0,0,0,.18)'; cx.lineWidth = 1;
    for (let i = -8; i <= 8; i++) {
      const off = ((i * 0.5 - (b.psi * 2) % 0.5) * 380);
      cx.beginPath(); cx.moveTo(320 + off * 0.08, horizon); cx.lineTo(320 + off * 2.2, H); cx.stroke();
    }
    // baseboard
    cx.fillStyle = 'rgba(255,240,220,.08)'; cx.fillRect(0, horizon - 6, W, 6);
    const dets = [];
    // objects in world
    const objs = [
      { kind: 'door', x: 3.4, y: 0.4, w: 0.9, hgt: 2.0 },
      { kind: 'window', x: 1.1, y: -2.6, w: 1.4, hgt: 1.0, z: 0.9 },
      { kind: 'plant', x: -0.4, y: 2.6, w: 0.4, hgt: 0.8 },
      { kind: 'person', x: person.x, y: person.y, w: 0.45, hgt: 1.7 },
    ];
    const projected = objs.map(o => ({ o, p: project(o.x, o.y) })).filter(e => e.p).sort((a, b) => b.p.dist - a.p.dist);
    for (const { o, p } of projected) {
      const sc = 300 / p.dist;
      const w = o.w * sc, hh = o.hgt * sc, base = horizon + 0.35 * sc - (o.z || 0) * sc;
      const x0 = p.sx - w / 2, y0 = base - hh;
      if (x0 > W || x0 + w < 0) continue;
      if (o.kind === 'door') {
        cx.fillStyle = '#d9cbb6'; cx.fillRect(x0 - w * 0.08, y0 - hh * 0.04, w * 1.16, hh * 1.04);
        cx.fillStyle = '#1b1612'; cx.fillRect(x0, y0, w, hh); // open gap
        cx.fillStyle = '#8a6a4b'; cx.beginPath(); cx.moveTo(x0, y0); cx.lineTo(x0 + w * 0.42, y0 + hh * 0.05); cx.lineTo(x0 + w * 0.42, y0 + hh * 0.97); cx.lineTo(x0, y0 + hh); cx.fill();
        cx.fillStyle = 'rgba(255,220,170,.25)'; cx.fillRect(x0 + w * 0.45, y0 + hh * 0.1, w * 0.5, hh * 0.85);
        dets.push({ label: 'door · open', conf: 0.92, box: [x0 / W, y0 / H, w / W, hh / H] });
      } else if (o.kind === 'window') {
        cx.fillStyle = '#c9d2cf'; cx.fillRect(x0, y0, w, hh);
        cx.fillStyle = '#a9b6b3'; cx.fillRect(x0 + w / 2 - 1, y0, 2, hh); cx.fillRect(x0, y0 + hh / 2 - 1, w, 2);
        dets.push({ label: 'window', conf: 0.77, box: [x0 / W, y0 / H, w / W, hh / H] });
      } else if (o.kind === 'plant') {
        cx.fillStyle = '#3f4f36'; cx.beginPath(); cx.ellipse(p.sx, y0 + hh * 0.35, w * 0.6, hh * 0.4, 0, 0, 7); cx.fill();
        cx.fillStyle = '#7a5a3f'; cx.fillRect(p.sx - w * 0.3, y0 + hh * 0.65, w * 0.6, hh * 0.35);
        dets.push({ label: 'potted plant', conf: 0.68, box: [(p.sx - w * 0.6) / W, y0 / H, (w * 1.2) / W, hh / H] });
      } else if (o.kind === 'person' && person.vis) {
        cx.fillStyle = '#26303a'; cx.beginPath(); cx.roundRect(x0 + w * 0.1, y0 + hh * 0.18, w * 0.8, hh * 0.45, w * 0.2); cx.fill();
        cx.fillStyle = '#1d232b'; cx.fillRect(x0 + w * 0.2, y0 + hh * 0.6, w * 0.25, hh * 0.4); cx.fillRect(x0 + w * 0.55, y0 + hh * 0.6, w * 0.25, hh * 0.4);
        cx.fillStyle = '#c69c7c'; cx.beginPath(); cx.arc(p.sx, y0 + hh * 0.09, w * 0.22, 0, 7); cx.fill();
        dets.push({ label: 'person', conf: 0.86, box: [x0 / W, y0 / H, w / W, hh / H] });
      }
    }
    // vignette + sensor noise
    const v = cx.createRadialGradient(W / 2, H / 2, H * 0.3, W / 2, H / 2, W * 0.7);
    v.addColorStop(0, 'rgba(0,0,0,0)'); v.addColorStop(1, 'rgba(0,0,0,.45)');
    cx.fillStyle = v; cx.fillRect(0, 0, W, H);
    return dets.filter(d => d.box[0] + d.box[2] > 0 && d.box[0] < 1)
      .map(d => ({ ...d, box: d.box.map(n => +n.toFixed(4)) }));
  }

  function sendFrame() {
    if (!withPhone) return;
    const detections = drawCamera();
    const url = cam.toDataURL('image/jpeg', 0.62);
    lastFrame = url.slice(url.indexOf(',') + 1);
    emit({ type: 'phone_frame', jpeg_b64: lastFrame, w: 640, h: 360, t: nowS(), detections });
    const b = body();
    emit({ type: 'phone_pose', x: +b.x.toFixed(3), y: 0.26, z: +(-b.y).toFixed(3), yaw: +b.psi.toFixed(3), tracking: 'normal' });
  }

  // ---------- missions ----------
  function planFor(text) {
    const t = text.toLowerCase();
    const place = places.find(p => t.includes(p.name.toLowerCase())) ||
      (t.includes('door') ? places.find(p => /door/i.test(p.name)) : null) ||
      (t.includes('kitchen') ? places.find(p => /kitchen/i.test(p.name)) : null) ||
      (t.includes('window') ? places.find(p => /window/i.test(p.name)) : null) ||
      (/(dock|charge|home)/.test(t) ? places.find(p => /dock/i.test(p.name)) : null);
    const isCheck = /(check|is |are |look|see|open|closed)/.test(t);
    return { place, isCheck };
  }

  function startMission(text) {
    if (mission && mission.status === 'running') abortMission('replaced');
    const { place, isCheck } = planFor(text);
    const goal = place || places[0];
    const steps = [
      { label: 'Understand request', status: 'done' },
      { label: `Go to ${goal.name}`, status: 'running' },
      ...(isCheck ? [{ label: 'Look and take a photo', status: 'queued' }, { label: 'Analyze photo', status: 'queued' }] : [{ label: 'Arrive and settle', status: 'queued' }]),
      { label: 'Report', status: 'queued' },
    ];
    mission = { id: 'm' + (++missionSeq), title: text, status: 'running', steps, report: null, goal, phase: 'go', isCheck, idx: 1 };
    emitMission();
    emit({ type: 'phone', ...phoneStatus('acting') });
    emit({ type: 'speech', role: 'user', text, final: true });
    later(600, () => emit({ type: 'speech', role: 'flamy', text: `On it. Heading to the ${goal.name.toLowerCase()}.`, final: true }));
    later(500, () => emit({ type: 'emote', name: 'focused' }));
    log(1, 'phone', `mission ${mission.id}: "${text}" → ${steps.length} steps`);
  }

  function advanceMission() {
    if (!mission || mission.status !== 'running') return;
    mission.steps[mission.idx].status = 'done';
    mission.idx++;
    if (mission.idx >= mission.steps.length) return;
    mission.steps[mission.idx].status = 'running';
    mission.phase = 'step';
    emitMission();
    const label = mission.steps[mission.idx].label;
    const dur = label === 'Report' ? 900 : label.startsWith('Analyze') ? 2200 : 1600;
    if (label.startsWith('Analyze')) emit({ type: 'phone', ...phoneStatus('thinking') });
    later(dur, () => {
      if (!mission || mission.status !== 'running') return;
      if (label === 'Report') finishMission();
      else advanceMission();
    });
  }

  function finishMission() {
    const m = mission;
    m.steps.forEach(st => { st.status = 'done'; });
    m.status = 'done'; m.phase = 'done';
    const door = /door/i.test(m.goal.name);
    m.report = m.isCheck
      ? { text: door ? 'The front door is open about 40 cm. Nobody is in the doorway.' : `${m.goal.name} looks clear. Nothing unusual in view.`, verdict: door ? 'Open' : 'Clear', confidence: door ? 0.92 : 0.81, image_b64: lastFrame || undefined }
      : { text: `Arrived at ${m.goal.name}.`, verdict: 'Arrived', confidence: 0.97 };
    emitMission();
    emit({ type: 'phone', ...phoneStatus('idle') });
    emit({ type: 'speech', role: 'flamy', text: m.report.text, final: true });
    emit({ type: 'emote', name: 'happy' });
    log(1, 'phone', `mission ${m.id} done · ${m.report.verdict} ${(m.report.confidence * 100).toFixed(0)}%`);
  }

  function abortMission(why = 'aborted') {
    if (!mission || mission.status !== 'running') return;
    mission.status = 'aborted';
    mission.steps.forEach(st => { if (st.status !== 'done') st.status = st.status === 'running' ? 'failed' : 'queued'; });
    mission.phase = 'done'; s.tgtV = 0; s.tgtW = 0;
    emitMission();
    emit({ type: 'phone', ...phoneStatus('idle') });
    log(2, 'studio', `mission ${mission.id} ${why}`);
  }

  function emitMission() {
    const m = mission;
    emit({ type: 'mission', id: m.id, title: m.title, status: m.status, steps: m.steps.map(x => ({ ...x })), report: m.report, robot: 'flamy' });
  }

  function phoneStatus(brain) {
    return { connected: withPhone, name: 'iPhone 13 · Flamy', battery: 0.78, thermal: 'nominal', brain_state: brain };
  }

  // historical missions with photos
  function seedMissions() {
    drawCamera();
    const img = cam.toDataURL('image/jpeg', 0.6).split(',')[1];
    const t = nowS();
    emit({ type: 'mission', robot: 'flamy', id: 'm1', t: t - 5400, title: 'Is the kitchen light on?', status: 'done',
      steps: [{ label: 'Understand request', status: 'done' }, { label: 'Go to Kitchen', status: 'done' }, { label: 'Look and take a photo', status: 'done' }, { label: 'Analyze photo', status: 'done' }, { label: 'Report', status: 'done' }],
      report: { text: 'The kitchen light is off. The room is dim and empty.', verdict: 'Off', confidence: 0.88, image_b64: img } });
    emit({ type: 'mission', robot: 'flamy', id: 'm2', t: t - 1900, title: 'Go to the charging dock', status: 'failed',
      steps: [{ label: 'Understand request', status: 'done' }, { label: 'Go to Charging dock', status: 'failed' }, { label: 'Report', status: 'queued' }],
      report: { text: 'Lost ARKit tracking near the hallway rug. Stopped and waited for help.', verdict: 'Stopped', confidence: 0.64 } });
    emit({ type: 'mission', robot: 'flamy', id: 'm3', t: t - 600, title: 'Check the living room window', status: 'done',
      steps: [{ label: 'Understand request', status: 'done' }, { label: 'Go to Living room window', status: 'done' }, { label: 'Look and take a photo', status: 'done' }, { label: 'Analyze photo', status: 'done' }, { label: 'Report', status: 'done' }],
      report: { text: 'The window is closed and latched.', verdict: 'Closed', confidence: 0.94, image_b64: img } });
  }

  // ---------- training jobs ----------
  const history = { flamy: DEMO.flamy.trainHistory.map(j => ({ ...j })), rover: DEMO.rover.trainHistory.map(j => ({ ...j })), crab: DEMO.crab.trainHistory.map(j => ({ ...j })) };
  const running = {};   // robot -> job id
  function runJob(kind, config = {}) {
    const robot = active;
    if (!(JOBS[robot] || []).some(j => j.kind === kind)) { log(3, 'studio', `train: ${manifest(robot).name} has no job "${kind}"`); return; }
    const id = 'j' + (++jobSeq);
    const total = kind === 'cem_gains' || kind === 'gait_search' ? 40 : kind === 'eval' ? 20 : kind === 'terrain_sweep' ? 30 : 12;
    let i = 0;
    const base = { type: 'train', job_id: id, kind, config, t: nowS(), robot };
    running[robot] = id;
    emit({ ...base, status: 'running', progress: 0, metrics: {} });
    log(1, 'studio', `train ${kind} started (${id})`);
    const iv = setInterval(() => {
      i++;
      const p = i / total;
      const metrics = kind === 'cem_gains' || kind === 'gait_search'
        ? { generation: Math.ceil(i / 5), best_score: +(0.25 + 0.45 * (1 - Math.exp(-p * 2.6)) + Math.random() * 0.02).toFixed(3) }
        : kind === 'eval' ? { episode: Math.ceil(p * (config.episodes || 20)) }
        : kind === 'terrain_sweep' ? { terrain: ['flat', 'rough', 'rocks', 'step', 'ramp'][Math.min(4, Math.floor(p * 5))] }
        : { iteration: i, riccati_residual: +(Math.exp(-i) * 10).toExponential(2) };
      if (i < total) { emit({ ...base, status: 'running', progress: +p.toFixed(3), metrics }); return; }
      clearInterval(iv);
      if (running[robot] !== id) return;
      delete running[robot];
      const result = robot === 'flamy' ? jobResult(kind) : demoJobResult(robot, kind, config);
      history[robot].push({ job_id: id, kind, status: 'done', t: base.t, config, result });
      emit({ ...base, status: 'done', progress: 1, metrics, result });
      log(1, 'studio', `train ${kind} done (${id})`);
    }, kind === 'lqr' ? 220 : 250);
    jobTimers[id] = iv;
    timers.push(iv);
  }
  const jobTimers = {};
  function stopJob(robot) {
    const id = running[robot]; if (!id) return;
    clearInterval(jobTimers[id]); delete running[robot];
    emit({ type: 'train', job_id: id, status: 'aborted', robot });
    log(2, 'studio', `train ${id} stopped (workspace switched)`);
  }

  function jobResult(kind) {
    const m = s.phoneMass;
    if (kind === 'lqr') return {
      K: [-41.8, -6.12, -1.94, -3.37].map(k => +(k * (1 + (m - 174) * 0.001)).toFixed(3)),
      gains: { kp_pitch: +(0.341 + (m - 174) * 0.0004).toFixed(4), kd_pitch: 0.0302, kp_speed: 0.0381, ki_speed: 0.0041 },
      poles: ['−7.9 ± 3.1i', '−2.4', '−0.86'], Q: 'diag(80, 1, 4, 2)', R: '1',
    };
    if (kind === 'cem_gains') return {
      gains: { kp_pitch: 0.352, kd_pitch: 0.0316, kp_speed: 0.0412, ki_speed: 0.0052 },
      score: 0.412, push_recovery_n: 3.4, settle_s: 0.62,
    };
    return { settle_s: +(0.7 + Math.random() * 0.1).toFixed(2), max_tilt_deg: +(9 + Math.random()).toFixed(1), push_recovery_n: 2.8, track_rmse_mm_s: 21.4, falls: 1, episodes: 20 };
  }

  // ---------- conversation loop ----------
  const chatter = [
    ['user', 'Flamy, what can you see?'], ['flamy', 'A door, a window and a plant. And you.'],
    ['user', 'Stay here for a moment.'], ['flamy', 'Okay, holding still.'],
  ];
  let chatI = 0;

  // ---------- message handling ----------
  // ---------- robots ----------
  let active = 'flamy', toy = null;
  const toys = {};
  const body = () => toy || s;
  const manifest = (id) => id === 'flamy' ? FLAMY : TOYS[id];
  const schemaOf = (id) => id === 'flamy'
    ? PARAMS.map(p => ({ id: p.id, name: p.name, default: p.default, min: p.min, max: p.max }))
    : TOYS[id].params.map(p => ({ ...p }));
  function emitRobot() {
    const m = manifest(active);
    emit({ type: 'robot', active, name: m.name, drive: m.drive, holonomic: m.drive.interface === 'holonomic',
      joints: m.joints || [], params_schema: schemaOf(active), sim_available: true, sim_error: null });
  }
  function emitParams() {
    if (toy) for (const p of TOYS[active].params) emit({ type: 'param', id: p.id, name: p.name, value: toy.P[p.name] });
    else for (const p of PARAMS) emit({ type: 'param', id: p.id, name: p.name, value: P[p.name] });
    emit({ type: 'param_saved' });
  }
  function selectRobot(id) {
    if (!manifest(id) || id === active) { emitRobot(); return; }
    if (mission?.status === 'running') abortMission('robot switched');
    active = id;
    toy = id === 'flamy' ? null : (toys[id] ||= id === 'rover' ? createRover() : createCrab());
    emitRobot(); emitParams(); emitLink(); emitSim();
    log(1, 'studio', `active robot: ${manifest(id).name} · sim restarted`);
    if (toy) emit(toy.jointsMsg());
  }

  function toyHandle(m) {
    switch (m.type) {
      case 'drive': case 'arm': case 'estop':
        if (m.type === 'drive' && (m.v || m.w || m.vy)) userDriveT = Date.now();
        if (m.type === 'estop' && toy.state !== 'estop') log(2, 'robot', 'ESTOP from studio · motors disabled');
        if (m.type === 'arm') log(1, 'robot', m.on ? 'armed by studio' : 'disarmed');
        toy.handle(m); return true;
      case 'mode': return true;
      case 'param_set': { const r = toy.setParam(m.id, m.name, m.value); if (r) emit({ type: 'param', ...r }); return true; }
      case 'param_save': emit({ type: 'param_saved' }); log(1, 'robot', `params saved to NVS (${TOYS[active].params.length})`); return true;
      case 'sim':
        if (m.action === 'terrain') { toy.setTerrain(m.name); s.terrain = m.name; log(1, 'studio', `terrain → ${m.name}`); emitSim(); return true; }
        if (m.action === 'reset') { toy.reset(); log(1, 'studio', 'sim reset'); emitSim(); return true; }
        if (m.action === 'push') { log(1, 'studio', `push ${Number(m.force_n ?? 2).toFixed(1)} N · 0.2 s`); return true; }
        return false;
      case 'mission':
        if (m.action === 'start' && m.text) toyMission(m.text);
        return true;
      default: return false;
    }
  }

  // a scripted mission for the toys: the same step / report messages, no camera photo
  function toyMission(text) {
    const robot = active, id = 'm' + (++missionSeq);
    const place = places.find(p => text.toLowerCase().includes(p.name.toLowerCase())) || places[0];
    const verb = robot === 'crab' && /side|strafe/.test(text.toLowerCase()) ? 'Sidestep to' : 'Go to';
    const steps = [{ label: 'Understand request', status: 'done' }, { label: `${verb} ${place.name}`, status: 'running' }, { label: 'Report', status: 'queued' }];
    const out = (status, report) => emit({ type: 'mission', id, title: text, status, steps: steps.map(x => ({ ...x })), report, robot });
    out('running', null);
    later(2600, () => { steps[1].status = 'done'; steps[2].status = 'running'; out('running', null); });
    later(3600, () => { steps[2].status = 'done'; out('done', { text: `${manifest(robot).name} reached ${place.name}.`, verdict: 'Arrived', confidence: 0.9 }); });
  }

  // ---------- skills + arena ----------
  const skillsBy = {};
  const skillsOf = (id) => (skillsBy[id] ||= demoSkills(id));
  function emitSkills() { const k = skillsOf(active); emit({ type: 'skills', robot: active, installed: k.installed, candidates: k.candidates }); }
  function promote(job, name) {
    const k = skillsOf(active), i = k.candidates.findIndex(c => c.job === job && c.name === name);
    if (i < 0) { log(3, 'studio', `skill_promote: no candidate ${name} from ${job}`); emitSkills(); return; }
    const c = k.candidates.splice(i, 1)[0], old = k.installed.find(x => x.name === name);
    const v = (old?.version || 0) + 1;
    const next = { ...c, version: v, status: 'promoted', trained: { ...(c.trained || {}), job_id: job } };
    k.installed = old ? k.installed.map(x => (x.name === name ? next : x)) : [...k.installed, next];
    log(1, 'studio', `skill ${name} v${v} promoted from ${job} → robots/${active}/skills/${name}/ (policy.h regenerated)`);
    emitSkills();
  }
  let arena = null, arenaRobot = null;
  function arenaFor() {
    if (!arena || arenaRobot !== active) { arena?.stop(true); arenaRobot = active; arena = createArena(active, emit, (lv, src, text) => log(lv, src, text)); }
    return arena;
  }

  // ---------- workspaces ----------
  const setup = Object.fromEntries(['flamy', 'rover', 'crab'].map(id => [id, { ...DEMO[id].setupDone }]));
  const lastSession = Object.fromEntries(['flamy', 'rover', 'crab'].map(id => [id, DEMO[id].lastSession]));
  // Setup actions + checks, Tune snapshots (W4): demo_w4.js
  const w4 = createW4({ emit, active: () => active, params: () => (toy ? toy.P : P), schema: (id) => schemaOf(id), apply: (msg) => handle(msg),
    isArmed: () => isArmed(), history: (id) => history[id] || [], setupDone: (id) => setup[id], markDone: (id, step) => { setup[id][step] = new Date().toISOString(); },
    emitSetup: () => emitSetup(), later, phone: () => withPhone, stateName: () => (toy ? toy.state : s.state) });
  function descriptorFor(id) {
    const m = { ...manifest(id), params_schema: schemaOf(id), sim_available: true, sim_error: null };
    return buildDescriptor(m, { status: id === active ? (s.simRunning ? 'sim' : 'offline') : 'offline', setupDone: setup[id], trainHistory: history[id], missionHistory: DEMO[id].missionHistory, lastAddr: DEMO[id].lastAddr, checks: w4.checks(id) });
  }
  const cardsMsg = () => ['flamy', 'rover', 'crab'].map(id => cardFrom(descriptorFor(id), { status: id === active ? 'sim' : 'offline', lastSession: lastSession[id] }));
  function emitWorkspace() { emit({ type: 'workspace', ...descriptorFor(active) }); }
  function emitSetup(id = active) {
    const d = descriptorFor(id);
    emit({ type: 'setup', robot: id, steps: d.setup.steps, progress: d.setup.progress });
  }
  function isArmed() {
    if (toy) return toy.state === 'active';
    return ['balancing', 'armed_wait', 'wheels_test'].includes(s.state);
  }
  function selectWorkspace(id, confirm) {
    const from = active;
    if (!manifest(id)) { log(3, 'studio', `unknown workspace "${id}"`); return; }
    if (id === active) { emitWorkspace(); emit({ type: 'workspace_switch', status: 'ok', from, to: id }); return; }
    if (isArmed()) { emit({ type: 'workspace_switch', status: 'refused', from, to: id, reason: `Disarm ${manifest(active).name} first` }); return; }
    if (running[active] && !confirm) { emit({ type: 'workspace_switch', status: 'confirm', from, to: id, reason: 'Training job running; switching stops it' }); return; }
    stopJob(active);
    if (arena?.running) arena.stop();
    lastSession[from] = new Date().toISOString();
    selectRobot(id);
    lastSession[id] = new Date().toISOString();
    emitWorkspace(); emitSetup();
    emit({ type: 'workspace_switch', status: 'ok', from, to: id });
  }

  function handle(m) {
    if (w4.handle(m)) return;
    if (m.type === 'robot') { selectRobot(m.id); emitWorkspace(); return; }
    if (m.type === 'workspace') { if (m.action === 'select') selectWorkspace(m.id, !!m.confirm); return; }
    if (m.type === 'setup') {
      if (m.action === 'set' && m.step) { if (m.done) setup[active][m.step] = new Date().toISOString(); else delete setup[active][m.step]; emitSetup(); }
      return;
    }
    if (m.type === 'train') { runJob(m.kind, m.config); return; }
    if (m.type === 'skills') { emitSkills(); return; }
    if (m.type === 'skill_promote') { promote(m.job, m.name); return; }
    if (m.type === 'arena') {
      const ar = arenaFor();
      if (m.action === 'start') ar.start({ job: m.job, scenario: m.scenario, terrain: m.terrain || 'flat', speed: Number(m.speed) || 1 });
      else if (m.action === 'stop') ar.stop();
      else if (m.action === 'speed') ar.setSpeed(Number(m.speed) || 1);
      return;
    }
    if (toy && toyHandle(m)) return;
    switch (m.type) {
      case 'drive':
        if (s.state !== 'balancing' && s.state !== 'wheels_test') return;
        s.tgtV = (m.v || 0) * 1000; s.tgtW = m.w || 0; s.ttl = 300; s.owner = 2;
        if (m.v || m.w) userDriveT = Date.now();
        break;
      case 'estop':
        if (s.state !== 'estop') log(2, 'robot', 'ESTOP from studio · motors disabled · stand deployed');
        if (s.state === 'balancing' || s.state === 'getting_up' || s.state === 'lowering') s.kin = { kind: 'catch', from: s.th < 0.2 ? -0.01 : s.th, t0: s.tms };
        s.state = 'estop'; s.armed = false; s.tgtV = s.tgtW = s.cmdV = s.cmdW = 0; s.integ = 0; s.phase = 0; s.skill = 0; s.skillEnd = 0;
        // ESTOP: the stand on the falling side deploys; upright (side unknown) both do
        if (!(hasFront() && s.th > 0.7)) s.standCmd = standFor(P.stand_rest_deg);
        if (hasFront() && s.th > -0.7) s.frontCmd = standFor(P.front_rest_deg);
        if (mission?.status === 'running') abortMission('aborted by e-stop');
        break;
      case 'arm':
        if (m.on && ['resting', 'fallen', 'estop'].includes(s.state) && Math.abs(s.th) > 0.35) { startGetup(); break; }
        if (!m.on && s.state === 'balancing') { startLowering(); log(1, 'robot', 'disarmed'); break; }
        if (m.on) {
          s.armed = true; s.faults = 0; s.owner = 2;
          if (s.state !== 'balancing') { s.state = 'armed_wait'; s.waitAt = s.tms; }
          log(1, 'robot', 'armed by studio');
        } else {
          s.armed = false; if (s.state !== 'estop') s.state = 'idle'; log(1, 'robot', 'disarmed');
        }
        break;
      case 'mode':
        if (m.mode === 'wheels_test') { s.state = 'wheels_test'; log(1, 'robot', 'mode WHEELS_TEST (robot on stand)'); }
        else if (m.mode === 'calibrate_imu') { s.state = 'calibrating'; s.calibAt = s.tms; log(1, 'robot', 'calibrating IMU, keep still'); }
        else if (m.mode === 'idle') { s.state = 'idle'; s.armed = false; }
        else if (m.mode === 'balance') { if (s.armed) { s.state = 'armed_wait'; s.waitAt = s.tms; } else s.state = 'idle'; }
        break;
      case 'stand': {
        const mode = typeof m.mode === 'number' ? ['stow', 'deploy', 'auto'][m.mode] : m.mode;
        const which = typeof m.which === 'number' ? ['rear', 'front', 'both'][m.which] : (m.which || 'rear');
        if (which !== 'rear' && !hasFront()) { if (which === 'front') { log(2, 'robot', 'stand refused: no front stand'); break; } }
        if (mode === 'stow' && s.state === 'resting') { log(2, 'robot', 'stand stow refused: resting on it (get up first)'); break; }
        if (which !== 'front') {
          const ang = Number(m.angle_deg) || P.stand_rest_deg;
          if (mode === 'deploy') { s.standCmd = standFor(Math.max(1, Math.min(60, ang))); P.stand_rest_deg = Math.max(1, Math.min(60, ang)); }
          else if (mode === 'stow') s.standCmd = 0;
          else if (mode === 'auto') s.standCmd = ['resting', 'estop', 'fallen'].includes(s.state) && s.th < 0 ? standFor(P.stand_rest_deg) : 0;
        }
        if (which !== 'rear' && hasFront()) {
          const ang = Number(m.angle_deg) || P.front_rest_deg;
          if (mode === 'deploy') { P.front_rest_deg = Math.max(30, Math.min(60, ang)); s.frontCmd = standFor(P.front_rest_deg); }
          else if (mode === 'stow') s.frontCmd = 0;
          else if (mode === 'auto') s.frontCmd = ['resting', 'estop', 'fallen'].includes(s.state) && s.th > 0 ? standFor(P.front_rest_deg) : 0;
        }
        const rd = which === 'front' ? P.front_rest_deg : P.stand_rest_deg;
        log(1, 'robot', `${which === 'rear' ? 'stand' : which === 'front' ? 'front stand' : 'both stands'} ${mode}${mode === 'deploy' ? ` · rest ${rd.toFixed(0)}°` : ''}`);
        break;
      }
      case 'skill': {
        const name = typeof m.skill === 'string' ? m.skill : ({ 1: 'balance', 2: 'get_up', 3: 'rest_down', 4: 'turn_left', 5: 'turn_right', 6: 'spin_in_place' })[m.skill];
        if (m.action === 'stop' || m.action === 0) { s.skillEnd = 0; s.tgtW = 0; if (s.skill >= 4) s.skill = 0; log(1, 'robot', 'skill stopped'); break; }
        if (name === 'get_up') { if (['resting', 'fallen', 'estop', 'idle'].includes(s.state) && Math.abs(s.th) > 0.35) startGetup(); else log(2, 'robot', 'get_up: already upright'); }
        else if (name === 'rest_down') { if (s.state === 'balancing') startLowering(); else log(2, 'robot', 'rest_down: not balancing'); }
        else if (['turn_left', 'turn_right', 'spin_in_place'].includes(name)) {
          if (s.state !== 'balancing') { log(2, 'robot', `${name}: not balancing`); break; }
          const deg = Number(m.arg) || (name === 'spin_in_place' ? 360 : 90), w = 1.8 * (name === 'turn_right' ? -1 : 1);
          s.tgtW = w; s.tgtV = 0; s.ttl = 300; s.skill = { turn_left: 4, turn_right: 5, spin_in_place: 6 }[name]; s.skillAt = s.tms;
          s.skillEnd = s.tms + (deg * D2R / Math.abs(w)) * 1000 * 1.25; log(1, 'robot', `skill ${name} ${deg}°`);
        } else log(3, 'robot', `unknown skill "${m.skill}"`);
        break;
      }
      case 'claim': s.owner = 2; log(1, 'robot', `owner → studio${m.force ? ' (forced)' : ''}`); break;
      case 'param_set': {
        const p = PARAMS.find(x => x.id === m.id || x.name === m.name);
        if (!p) return;
        const v = Math.max(p.min, Math.min(p.max, Number(m.value)));
        P[p.name] = v;
        emit({ type: 'param', id: p.id, name: p.name, value: +v.toFixed(6) });
        break;
      }
      case 'param_save':
        Object.assign(saved, P);
        emit({ type: 'param_saved' });
        log(1, 'robot', 'params saved to NVS (25)');
        break;
      case 'record':
        if (m.on && !recording) {
          const d = new Date();
          recording = { file: `${active}_${d.toISOString().slice(0, 10)}_${String(d.getHours()).padStart(2, '0')}${String(d.getMinutes()).padStart(2, '0')}.jsonl`, start: Date.now() };
          emit({ type: 'recording', active: true, file: recording.file, duration_s: 0 });
          log(1, 'studio', `recording → recordings/${recording.file}`);
        } else if (!m.on && recording) {
          const dur = (Date.now() - recording.start) / 1000;
          emit({ type: 'recording', active: false, file: recording.file, duration_s: dur });
          log(1, 'studio', `recording stopped (${dur.toFixed(0)} s)`);
          recording = null;
        }
        break;
      case 'sim':
        if (m.action === 'start') { s.simRunning = true; emitLink(); log(1, 'studio', `sim started · ${m.scenario || s.scenario}`); }
        if (m.action === 'stop') { s.simRunning = false; emitLink(); log(1, 'studio', 'sim stopped'); }
        if (m.action === 'reset') {
          Object.assign(s, { th: 0.5 * D2R, thd: 0, v: 0, x: 0, y: 0, psi: 0, integ: 0, integP: 0, faults: 0, state: s.armed ? 'balancing' : 'idle' });
          log(1, 'studio', 'sim reset');
        }
        if (m.action === 'push') {
          const f = Number(m.force_n ?? 2);
          s.thd += (f * 0.2) / (1.25 * L());
          // a hard shove (>= 5 N) topples it: past the fall angle at a rate that grows with the force
          // (front stand: <= ~8 N it catches the fall, harder lands on the nose + phone guard)
          if (Math.abs(f) >= 5 && s.state === 'balancing') { s.th = Math.sign(f) * (P.fall_angle_deg + 1) * D2R; s.thd = f * 0.28; s.shove = Math.abs(f); }
          log(1, 'studio', `push ${f.toFixed(1)} N · 0.2 s`);
        }
        if (m.scenario) s.scenario = m.scenario;
        if (m.phone_mass_g) s.phoneMass = Number(m.phone_mass_g);
        emitSim();
        break;
      case 'train': runJob(m.kind, m.config); break;
      case 'mission':
        if (m.action === 'start' && m.text) startMission(m.text);
        if (m.action === 'abort') abortMission();
        break;
      case 'place':
        if (m.action === 'add') places.push({ id: 'p' + Date.now(), name: m.name || 'New place', x: +(m.x ?? s.x).toFixed(2), y: +(m.y ?? s.y).toFixed(2), yaw: +s.psi.toFixed(2) });
        if (m.action === 'rename') { const p = places.find(p => p.id === m.id); if (p) p.name = m.name; }
        if (m.action === 'delete') places = places.filter(p => p.id !== m.id);
        emit({ type: 'places', places: places.map(p => ({ ...p })) });
        break;
      case 'say':
        emit({ type: 'speech', role: 'flamy', text: m.text, final: true });
        break;
      case 'connect':
        if (m.target === 'real') {
          log(1, 'studio', `HELLO broadcast to ${m.addr || '255.255.255.255'}:4210`);
          later(1200, () => { log(2, 'studio', 'no robot answered discovery (demo mode has no hardware)'); emitLink(); });
        } else { s.simRunning = true; emitLink(); }
        break;
    }
  }

  function emitLink() {
    emit({ type: 'link', target: s.simRunning ? 'sim' : 'none', transport: s.simRunning ? 'udp' : 'none', addr: '127.0.0.1:4211', rtt_ms: +(0.5 + Math.random() * 0.6).toFixed(2), connected: s.simRunning, robot: active });
  }
  function emitSim() { emit({ type: 'sim', running: s.simRunning, realtime_factor: s.simRunning ? +(0.98 + Math.random() * 0.03).toFixed(2) : 0, scenario: s.scenario, phone_mass_g: s.phoneMass, robot: active, terrain: toy?.terrain || 'flat', error: null }); }

  function later(ms, fn) { const t = setTimeout(fn, ms); timers.push(t); return t; }
  function every(ms, fn) { const t = setInterval(fn, ms); timers.push(t); return t; }

  function seedLogs() {
    const t0 = nowS() - 2400;
    const srcs = withPhone ? ['robot', 'robot', 'studio', 'phone'] : ['robot', 'robot', 'studio'];
    for (let i = 0; i < 2600; i++) {
      const src = srcs[i % srcs.length === 0 ? 0 : Math.floor(Math.random() * srcs.length)];
      const [lv, text] = LOG_LINES[src][Math.floor(Math.random() * LOG_LINES[src].length)];
      const level = lv === 3 && Math.random() < 0.7 ? 2 : lv;
      log(level, src, text, t0 + i * 0.92, 'flamy');
    }
  }

  function start() {
    if (initialRobot && initialRobot !== 'flamy' && manifest(initialRobot)) {
      active = initialRobot; toy = toys[active] ||= active === 'rover' ? createRover() : createCrab();
    }
    emit({ type: 'hello', studio_version: '0.1.0-demo', robots: [FLAMY, TOYS.rover, TOYS.crab].map(r => ({ ...r, sim_available: true, sim_error: null })),
      active_robot: active, active_workspace: active, workspaces: cardsMsg(), params_schema: schemaOf(active) });
    emitRobot();
    emitWorkspace(); emitSetup();
    emit({ type: 'info', proto: 1, board: 'sim', motor: 'stepper', caps: 0x1F, fw: 'sim-0.1.0', name: 'Flamy' });
    emitParams();
    emitLink(); emitSim();
    emit({ type: 'phone', ...phoneStatus('idle'), connected: withPhone });
    emit({ type: 'places', places: places.map(p => ({ ...p })) });
    emit({ type: 'recordings', recordings: [
      { file: 'flamy_2026-11-08_1912.jsonl', duration_s: 184, t: nowS() - 9800, size_kb: 2210 },
      { file: 'flamy_2026-11-08_1847.jsonl', duration_s: 62, t: nowS() - 11200, size_kb: 760 },
      { file: 'flamy_2026-11-07_2230.jsonl', duration_s: 421, t: nowS() - 86400, size_kb: 5034 },
    ] });
    emit({ type: 'recording', active: false, file: null, duration_s: 0 });
    seedLogs(); seedMissions();

    // physics: integrate in real time, 200 Hz
    let last = performance.now(), acc = 0;
    every(1000 / 60, () => {
      const t = performance.now(); acc += Math.min(0.1, (t - last) / 1000); last = t;
      if (!s.simRunning) { acc = 0; return; }
      while (acc >= DT) { if (toy) toy.step(DT); else step(); acc -= DT; }
      if (!toy) autopilot();
    });
    every(1000 / 30, () => {
      if (!s.simRunning) return;
      emit(toy ? toy.stateMsg() : stateMsg());
      if (!toy) { emit(imuMsg()); emit(actMsg()); }
    });
    every(50, () => { if (s.simRunning && !toy && active === 'flamy') emit(flamyJoints(s)); });   // Live CAD: both legs
    every(50, () => { if (s.simRunning && toy) emit(toy.jointsMsg()); });
    every(125, () => { if (s.simRunning) sendFrame(); });
    every(1000, () => {
      emitLink();
      if (recording) emit({ type: 'recording', active: true, file: recording.file, duration_s: (Date.now() - recording.start) / 1000 });
      // the person wanders
      person.x = 2.0 + Math.sin(Date.now() / 7000) * 0.6; person.y = -0.6 + Math.cos(Date.now() / 9000) * 0.5;
    });
    every(5000, emitSim);
    every(700, () => {
      const srcs = withPhone ? ['robot', 'studio', 'phone'] : ['robot', 'studio'];
      const src = srcs[Math.floor(Math.random() * srcs.length)];
      const lines = toy && src === 'robot' ? TOY_LINES[active] : LOG_LINES[src];
      const [lv, text] = lines[Math.floor(Math.random() * lines.length)];
      if (lv < 3) log(lv, src, text);
    });
    if (withPhone) {
      every(11000, () => {
        if (mission?.status === 'running') return;
        const [role, text] = chatter[chatI++ % chatter.length];
        emit({ type: 'phone', ...phoneStatus(role === 'user' ? 'listening' : 'idle') });
        emit({ type: 'speech', role, text, final: true });
        if (role === 'flamy') emit({ type: 'emote', name: ['curious', 'happy', 'calm'][chatI % 3] });
      });
      later(900, () => { if (active === 'flamy') startMission('Check if the front door is open'); });
    }
    startWith();
  }

  function startWith() {
    if (toy) {
      emit(toy.jointsMsg());
      if (terrain && toy.terrain) { toy.setTerrain(terrain); emitSim(); }
      if (autoArm) { toy.handle({ type: 'arm', on: true }); demoDrive(); }
    }
  }
  // a gentle scripted drive so the toy diagrams move in screenshots / first look (operator input wins)
  function demoDrive() {
    const t0 = Date.now();
    every(100, () => {
      if (!toy || toy.state !== 'active' || Date.now() - userDriveT < 2000) return;
      const t = (Date.now() - t0) / 1000;
      if (active === 'rover') toy.handle({ type: 'drive', v: 0.18, w: 0.25 * Math.sin(t / 4) });
      else toy.handle({ type: 'drive', v: 0.04, vy: 0.10, w: 0.15 * Math.sin(t / 5) });
      toy.owner = 2;
    });
  }

  function stop() { timers.forEach(t => { clearTimeout(t); clearInterval(t); }); timers = []; }

  return { start, stop, handle };
}
