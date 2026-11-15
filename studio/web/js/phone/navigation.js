// Navigation for the phone app: turns what perception.js sees into `drive v, w` for a small robot.
// Pure logic, no DOM. Units: v in m/s (+ = forward), w in rad/s (+ = turn left), times in ms, dt in s.
//
//   const nav = createNavigator({ maxV: 0.15, maxW: 1.2 });
//   nav.setMode('explore' | 'follow' | 'stop');
//   const out = nav.step({ perception, imu, robotState, dt, now });   // -> { v, w, status, reason, mode, halt }
//
// Every command goes through safetyFilter(), which always wins: it stops when the camera is dark or stale, when
// the robot is not standing, when it fell, when the phone tilts or is bumped, and it never lets the robot roll
// forward into a closed way. `halt` means "do not carry on by yourself": the caller should leave the mode.
//
// Limits: this is reactive wandering, not mapping. It has no memory of where it has been, sees nothing behind or
// beside the camera, and backs up blind (so only a few centimetres, slowly).

export const NAV_DEFAULTS = {
  maxV: 0.15,            // m/s in autopilot: well under the robot's own limit (Flamy: 0.35 to 0.5 m/s)
  maxW: 1.2,             // rad/s
  accel: 0.3,            // m/s^2 a balancing robot follows without lunging
  wAccel: 4.0,           // rad/s^2
  staleMs: 300,          // perception older than this is not believed
  stateStaleMs: 1500,    // no word from the robot for this long: stop
  tiltLimitDeg: 25,      // phone leaning this far from where it was when autopilot started
  bumpLimitG: 1.0,       // sudden knock, in g
  pitchLimitDeg: 20,     // the robot's own lean
  backV: 0.05, backMs: 1000, backRoom: 0.15,   // blind reverse when something is right at the wheels: slow, short, and never further back than it came
  // free 0..1 is how far up the picture the floor goes. With the camera 15 cm up: 0.66 is about 0.85 m of floor,
  // 0.44 about 0.5 m, 0.30 (perception's "blocked") about 0.4 m
  slowFrom: 0.66, turnAt: 0.44, clearAt: 0.6, clearMs: 300, arcSide: 0.72,
  followSize: 0.16,      // how wide the target should look (fraction of the picture width)
  searchMs: 25000, stuckMs: 60000, stuckDeg: 450,
};

export const UP_STATES = ['balancing', 'active'];     // protocol/STUDIO_API.md `state.state_name`: armed and moving on its own feet
const clamp = (v, a, b) => (v < a ? a : v > b ? b : v);
const toward = (cur, goal, step) => (goal > cur ? Math.min(goal, cur + step) : Math.max(goal, cur - step));
const wrapDeg = (d) => ((d + 540) % 360) - 180;

// The rules that always win. `ctx`:
//   perception   last result of perception.js (or null)
//   needPerception  false only for manual driving with the camera off
//   now          ms; with perception.t it gives the age of the picture
//   robotState   last Studio `state` message, stateAge its age in ms (optional)
//   imu          { tiltDeg, bumpG } from createImuMonitor().read() (optional)
//   phoneInHand  true when the phone is not riding on the robot it drives (the virtual robot, driven by what the
//                camera of a hand-held phone sees). A knock on the phone then says nothing about the robot, so bumps
//                are ignored; tipping the phone far from where it was takes the floor out of the picture, so the
//                drive pauses ('phone_tilt', no halt) until it is held as before.
//   maxBack      cap on reverse speed in m/s (autopilot backs up blind, so slowly; manual driving leaves it out)
//   limits       overrides of NAV_DEFAULTS (maxV, maxW, ...)
// Returns { v, w, stop, halt, reason }. reason: '' | 'dark' | 'stale' | 'no_camera' | 'no_robot' | 'not_ready' |
// 'fallen' | 'estop' | 'tilt' | 'bump' | 'phone_tilt' | 'blocked' | 'learning'. Only the first group up to 'phone_tilt' sets stop;
// 'blocked' and 'learning' take the forward speed away and leave turning.
export function safetyFilter(v, w, ctx = {}) {
  const L = { ...NAV_DEFAULTS, ...(ctx.limits || {}) };
  const stop = (reason, halt) => ({ v: 0, w: 0, stop: true, halt: !!halt, reason });
  if (!Number.isFinite(v) || !Number.isFinite(w)) return stop('stale', false);

  const st = ctx.robotState;
  if (!st || !st.state_name) return stop('no_robot', true);
  if (ctx.stateAge != null && ctx.stateAge > L.stateStaleMs) return stop('no_robot', true);
  if (st.state_name === 'fallen') return stop('fallen', true);
  if (st.state_name === 'estop') return stop('estop', true);
  if (!UP_STATES.includes(st.state_name)) return stop('not_ready', true);
  if (st.state_name === 'balancing' && Number.isFinite(st.pitch_deg) && Math.abs(st.pitch_deg) > L.pitchLimitDeg) return stop('tilt', true);

  const imu = ctx.imu;
  if (imu && ctx.phoneInHand) {
    if (Number.isFinite(imu.tiltDeg) && imu.tiltDeg > L.tiltLimitDeg) return stop('phone_tilt', false);
  } else if (imu) {
    if (Number.isFinite(imu.tiltDeg) && imu.tiltDeg > L.tiltLimitDeg) return stop('tilt', true);
    if (Number.isFinite(imu.bumpG) && imu.bumpG > L.bumpLimitG) return stop('bump', true);
  }

  let reason = '';
  const p = ctx.perception;
  if (ctx.needPerception !== false) {
    if (!p || p.noSource) return stop('no_camera', false);
    if (p.stale || (ctx.now != null && p.t != null && ctx.now - p.t > L.staleMs)) return stop('stale', false);
    if (p.dark) return stop('dark', false);
  }
  if (ctx.needPerception !== false && p.learning) { v = 0; reason = 'learning'; }      // floor not known yet: turning on the spot only
  if (p && !p.stale && !p.dark) {
    if (p.learning) { /* handled above */ }
    else if (p.blocked || p.close) {
      if (v > 0) { v = 0; reason = 'blocked'; }
    } else if (p.approaching && v > 0) v *= 0.5;        // something is growing in the middle of the picture
  }
  v = clamp(v, -L.maxV, L.maxV); w = clamp(w, -L.maxW, L.maxW);
  if (ctx.maxBack != null && v < -ctx.maxBack) v = -ctx.maxBack;    // autopilot: the camera does not see backwards
  return { v, w, stop: false, halt: false, reason };
}

// Tilt and bumps from the phone's motion sensor. Feed it `devicemotion` values; no DOM in here.
//   mon.feed({ gx, gy, gz, ux, uy, uz }, t)   g*: acceleration including gravity, u*: without gravity, both m/s^2
//   mon.rebase()                               "this is upright" (call when autopilot starts)
//   mon.read(now) -> { tiltDeg, bumpG, fresh }
export function createImuMonitor({ holdMs = 400 } = {}) {
  const G = 9.80665;
  let g = null, base = null, bump = 0, bumpT = -1e9, lastT = -1e9;
  return {
    feed(m, t) {
      if (!m || !Number.isFinite(m.gx) || !Number.isFinite(m.gy) || !Number.isFinite(m.gz)) return;
      g = g ? [g[0] + (m.gx - g[0]) * 0.2, g[1] + (m.gy - g[1]) * 0.2, g[2] + (m.gz - g[2]) * 0.2] : [m.gx, m.gy, m.gz];
      if (!base && Math.hypot(...g) > 5) base = g.slice();
      const u = Number.isFinite(m.ux) ? Math.hypot(m.ux, m.uy, m.uz) / G : Math.abs(Math.hypot(m.gx, m.gy, m.gz) / G - 1);
      if (t - bumpT > holdMs) bump = 0;
      if (u > bump) { bump = u; bumpT = t; }
      lastT = t;
    },
    rebase() { base = null; bump = 0; },
    read(now) {
      if (!g || !base || now - lastT > 1000) return { tiltDeg: 0, bumpG: 0, fresh: false };
      const dot = (g[0] * base[0] + g[1] * base[1] + g[2] * base[2]) / (Math.hypot(...g) * Math.hypot(...base) || 1);
      return { tiltDeg: +(Math.acos(clamp(dot, -1, 1)) * 180 / Math.PI).toFixed(1), bumpG: now - bumpT > holdMs ? 0 : +bump.toFixed(2), fresh: true };
    },
  };
}

export function createNavigator(options = {}) {
  const cfg = { ...NAV_DEFAULTS, ...options };
  let mode = 'stop', clock = 0;
  let v = 0, w = 0;
  // explore
  let learnT = 0, relearns = 0, backRoom = 0.06;
  let phase = 'cruise', steerDir = 0, turnDir = 1, phaseT = 0, clearT = 0, turnedDeg = 0, lastTurnEnd = -1e9, lastHeading = null;
  // follow
  let lastSeen = -1e9, searchDir = 1, searchFrom = 0, arrived = false, everSeen = false;

  function setMode(m) {
    mode = m === 'explore' || m === 'follow' ? m : 'stop';
    phase = 'cruise'; steerDir = 0; phaseT = clock; clearT = 0; turnedDeg = 0; lastHeading = null;
    learnT = 0; relearns = 0; backRoom = 0.06;
    lastSeen = -1e9; arrived = false; everSeen = false; searchFrom = clock;
    if (mode === 'stop') { v = 0; w = 0; }
    return mode;
  }

  function explore(p, headingStep, stepMs) {
    const [l, c, r] = p.free, diff = Number.isFinite(p.bias) && p.bias !== 0 ? p.bias : l - r;
    const sure = Math.abs(diff) > 0.05;
    const pick = () => (steerDir || (clock - lastTurnEnd < 4000 ? turnDir : sure ? Math.sign(diff) : turnDir));
    if (p.learning) {                              // no floor to learn here (a wall fills the view): turn until there is
      learnT += stepMs;
      if (learnT < 1500) return { v: 0, w: 0, status: 'looking' };
      turnedDeg += Math.abs(headingStep);
      if (turnedDeg > cfg.stuckDeg || learnT > cfg.stuckMs) return { v: 0, w: 0, status: 'stuck' };
      return { v: 0, w: turnDir * cfg.maxW * 0.5, status: 'looking' };
    }
    if (learnT) { learnT = 0; turnedDeg = 0; phase = 'cruise'; }
    if (phase === 'cruise') {
      if (p.blocked || c < cfg.turnAt) {
        turnDir = pick(); steerDir = turnDir; turnedDeg = 0; clearT = 0; phaseT = clock;
        phase = p.close ? 'back' : 'turn';
      } else {
        const speed = cfg.maxV * clamp((c - 0.36) / (cfg.slowFrom - 0.36), 0.2, 1);
        let turn = 0;
        if (c < cfg.slowFrom) {                                   // something ahead: choose a side once and keep it
          if (!steerDir && (sure || c < 0.62 || clock - lastTurnEnd < 4000)) steerDir = pick();     // far and even: wait and see
          // curve toward that side only while the picture shows it open: what is beside the robot is out of view,
          // so a curve can clip a corner that straight driving would have seen. Otherwise slow down and turn on the spot.
          const side = steerDir > 0 ? l : r;
          if (steerDir && side > cfg.arcSide && side > c) turn = steerDir * cfg.maxW * 0.8 * clamp((cfg.slowFrom - c) / 0.3, 0.15, 1);
        } else {
          if (c > cfg.slowFrom + 0.05) steerDir = 0;
          if (Math.min(l, r) < 0.45 && Math.abs(l - r) > 0.1) turn = Math.sign(l - r) * cfg.maxW * 0.35 * clamp(Math.abs(l - r) * 2, 0, 1);   // ease away from a wall alongside
        }
        return { v: speed, w: turn, status: c < cfg.slowFrom ? (turn > 0 ? 'steer_left' : turn < 0 ? 'steer_right' : 'slowing') : 'clear' };
      }
    }
    if (phase === 'back') {
      if (!p.close || clock - phaseT > cfg.backMs) { phase = 'turn'; phaseT = clock; }
      else return { v: -cfg.backV, w: 0, status: 'backing' };
    }
    // turn on the spot, one way, until the way is open and stays open
    turnedDeg += Math.abs(headingStep);
    if (turnedDeg > cfg.stuckDeg || clock - phaseT > cfg.stuckMs) {
      // a full turn with nothing open. Once, suppose the floor was learnt wrong (it started facing a thing) and look again.
      if (relearns++ === 0) { turnedDeg = 0; phaseT = clock; return { v: 0, w: 0, status: 'looking', relearn: true }; }
      return { v: 0, w: 0, status: 'stuck' };
    }
    const open = !p.blocked && c > (turnedDeg > 200 ? cfg.turnAt + 0.04 : cfg.clearAt);
    clearT = open ? clearT + stepMs : 0;
    if (open && clearT >= cfg.clearMs) { phase = 'cruise'; lastTurnEnd = clock; return { v: 0, w: 0, status: 'clear' }; }
    return { v: 0, w: turnDir * cfg.maxW * 0.8, status: turnDir > 0 ? 'turning_left' : 'turning_right' };
  }

  function follow(p) {
    const t = p.target;
    if (!t) return { v: 0, w: 0, status: 'need_target' };
    if (p.learning) return { v: 0, w: 0, status: 'looking' };
    if (t.seen) {
      lastSeen = clock; everSeen = true; searchFrom = clock;
      if (Math.abs(t.x) > 0.05) searchDir = t.x < 0 ? 1 : -1;      // where to look if it gets away
      const turn = Math.abs(t.x) < 0.06 ? 0 : clamp(-1.2 * t.x, -0.8, 0.8) * cfg.maxW;
      arrived = arrived ? t.size > cfg.followSize * 0.85 : t.size >= cfg.followSize * 0.95;
      if (t.size > cfg.followSize * 1.35) return { v: -cfg.backV, w: turn, status: 'backing' };   // it came to me: make room
      if (arrived) return { v: 0, w: turn, status: 'arrived' };
      const speed = cfg.maxV * clamp(1.5 * (cfg.followSize - t.size) / cfg.followSize, 0, 1) * clamp(1 - Math.abs(t.x) * 1.2, 0.2, 1);
      return { v: speed, w: turn, status: 'following' };
    }
    arrived = false;
    if (clock - lastSeen < 400) return { v: 0, w: 0, status: 'following' };
    if (clock - searchFrom > cfg.searchMs) return { v: 0, w: 0, status: 'lost' };
    return { v: 0, w: searchDir * cfg.maxW * 0.4, status: 'searching' };
  }

  function step(input = {}) {
    const dt = clamp(Number.isFinite(input.dt) ? input.dt : 0.1, 0.001, 0.5);
    clock = input.now != null ? input.now : clock + dt * 1000;
    const p = input.perception, st = input.robotState;
    let headingStep = 0;
    if (st && Number.isFinite(st.heading_deg)) { if (lastHeading != null) headingStep = wrapDeg(st.heading_deg - lastHeading); lastHeading = st.heading_deg; }
    if (mode === 'stop') { v = 0; w = 0; return { v: 0, w: 0, status: 'stopped', reason: '', mode, halt: false }; }

    const ctx = { perception: p, now: input.now, robotState: st, stateAge: input.stateAge, imu: input.imu, phoneInHand: !!input.phoneInHand, limits: cfg, maxBack: cfg.backV };
    const pre = safetyFilter(0, 0, ctx);
    if (pre.stop) {
      v = 0; w = 0;
      if (phase !== 'cruise') phaseT = clock;                      // a pause does not count as being stuck
      return { v: 0, w: 0, status: 'safety', reason: pre.reason, mode, halt: pre.halt };
    }
    const want = mode === 'explore' ? explore(p, headingStep, dt * 1000) : follow(p);
    const safe = safetyFilter(want.v, want.w, ctx);
    // gentle changes: a balancing robot answers a jump in speed with a lurch. Stopping is always allowed at once.
    v = safe.v === 0 && want.v <= 0 ? 0 : toward(v, safe.v, (safe.v < v ? 2 : 1) * cfg.accel * dt);
    if (safe.reason === 'blocked' && v > 0) v = 0;
    // backing up is blind, so only over ground it has just rolled forward over (plus a hand's width at the start)
    if (v < 0) { if (backRoom <= 0) v = 0; else backRoom += v * dt; } else backRoom = Math.min(cfg.backRoom, backRoom + v * dt);
    w = toward(w, safe.w, cfg.wAccel * dt);
    let status = want.status, reason = '';
    if (mode === 'follow' && safe.reason === 'blocked' && want.v > 0) { status = 'safety'; reason = 'blocked'; }
    const out = { v: +v.toFixed(3), w: +w.toFixed(3), status, reason, mode, halt: status === 'stuck' };
    if (want.relearn) out.relearn = true;          // the caller should call perception.relearnFloor()
    return out;
  }

  return { step, setMode, get mode() { return mode; }, config: cfg, reset() { setMode(mode); v = 0; w = 0; } };
}

// Plain words for the status line. No jargon.
const WORDS = {
  stopped: 'Stopped',
  clear: 'Path is clear',
  slowing: 'Something ahead, slowing down',
  steer_left: 'Something ahead, going around on the left',
  steer_right: 'Something ahead, going around on the right',
  turning_left: 'Something in the way, turning left',
  turning_right: 'Something in the way, turning right',
  backing: 'Too close, backing up a little',
  looking: 'Looking for clear floor',
  stuck: 'I am stuck. Please move me.',
  need_target: 'Tap the picture to choose what to follow',
  following: 'Following',
  arrived: 'Close enough, waiting here',
  searching: 'I lost it, looking around',
  lost: 'I cannot find it. Tap the picture to choose again.',
};
const WHY = {
  dark: "I can't see: too dark",
  stale: "I can't see: the picture stopped",
  no_camera: "I can't see: the camera is off",
  learning: 'Looking at the floor',
  blocked: 'Something in the way, waiting',
  no_robot: 'No word from the robot',
  not_ready: 'The robot is not standing up',
  fallen: 'The robot fell over',
  estop: 'The robot was stopped',
  tilt: 'Leaning too far, stopped',
  bump: 'Bumped into something, stopped',
  phone_tilt: 'The phone tipped too far, waiting',
};
export function explain(status, reason) {
  if (status === 'safety') return WHY[reason] || 'Stopped to be safe';
  return WORDS[status] || 'Stopped';
}
