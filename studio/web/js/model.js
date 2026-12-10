// Reduces server messages into the store and telemetry ring buffers.
import { store, bus } from './store.js';
import { PARAM_BY_NAME, STATES } from './data/flamy.js';
import { paramsFor, paramById, paramByName, activeId } from './robots.js';
import { setDescriptor, patchDescriptor, onSwitchMessage, descriptor } from './workspace.js';

export class Ring {
  constructor(n) { this.n = n; this.a = new Float32Array(n); this.i = 0; this.len = 0; }
  push(v) { this.a[this.i] = v; this.i = (this.i + 1) % this.n; if (this.len < this.n) this.len++; }
  // k = 0 oldest .. len-1 newest
  at(k) { return this.a[(this.i - this.len + k + this.n) % this.n]; }
  last() { return this.len ? this.at(this.len - 1) : NaN; }
  clear() { this.i = 0; this.len = 0; }
}

const N = 30 * 30; // 30 s at 30 Hz
export const tele = {
  t: new Ring(N), pitch: new Ring(N), target: new Ring(N), v: new Ring(N), cmd_v: new Ring(N),
  loop_us: new Ring(N), yaw: new Ring(N), cmd_w: new Ring(N),
  trailX: [], trailY: [],
  latest: null, version: 0, rxTimes: [], targetEstimated: true,
  joints: null, jointsVersion: 0,   // {names, angles_rad, t} from `joints` messages (rover, crab)
  t0: performance.now(),
};
export function now() { return (performance.now() - tele.t0) / 1000; }

// IMU / ACTUATORS (docs/FLAMY_SKILLS_PLAN.md §3.2, §3.5): own time base, 20 s at up to 50 Hz.
const NI = 1000;
export const imu = {
  t: new Ring(NI), ax: new Ring(NI), ay: new Ring(NI), az: new Ring(NI), gx: new Ring(NI), gy: new Ring(NI), gz: new Ring(NI),
  pitch: new Ring(NI), roll: new Ring(NI), trust: new Ring(NI),
  thrustL: new Ring(NI), thrustR: new Ring(NI), actT: new Ring(NI),
  latest: null, act: null, version: 0, actVersion: 0,
};
const IMU_RINGS = ['t', 'ax', 'ay', 'az', 'gx', 'gy', 'gz', 'pitch', 'roll', 'trust', 'thrustL', 'thrustR', 'actT'];
const num = (...vs) => { for (const v of vs) if (v != null && Number.isFinite(Number(v))) return Number(v); return null; };
// The server relays these scaled to SI-ish units (§3.5); raw FWP1 integers are tolerated too.
const unscale = (v, lim, k) => (v == null ? null : Math.abs(v) > lim ? v / k : v);
export function normImu(m) {
  const g = (k) => unscale(num(m[k], m[k + '_g']), 16, 1000);              // mg -> g
  const r = (k) => unscale(num(m[k], m[k + '_dps']), 2500, 10);             // 0.1 °/s -> °/s
  const a = (k) => unscale(num(m[k], m[k + '_deg']), 400, 100);             // 0.01° -> °
  const tr = num(m.accel_trust);
  return { t_ms: num(m.t_ms), ax: g('ax'), ay: g('ay'), az: g('az'), gx: r('gx'), gy: r('gy'), gz: r('gz'),
    pitch: a('pitch'), roll: a('roll'), trust: tr == null ? null : tr > 1 ? tr / 255 : tr };
}
export const PHASES = ['none', 'detect', 'stand_push', 'swing_up', 'catch', 'balance', 'lower', 'settle'];
export const SKILL_IDS = { balance: 1, get_up: 2, rest_down: 3, turn_left: 4, turn_right: 5, spin_in_place: 6, drive_straight: 7 };
const SKILL_NAMES = Object.fromEntries(Object.entries(SKILL_IDS).map(([k, v]) => [v, k]));
export function normAct(m) {
  const th = (k) => unscale(num(m[k], m[k + '_m_s2']), 200, 1000);          // mm/s² -> m/s²
  const du = (k) => unscale(num(m[k]), 1.5, 1000);                          // ‰ -> −1…1
  const st = (deg, cdeg) => num(m[deg]) ?? unscale(num(m[cdeg]), 360, 100); // stand_deg, else stand_cdeg (° per §3.5, or cdeg)
  let phase = m.phase;
  if (typeof phase === 'string') phase = Math.max(0, PHASES.indexOf(phase));
  const sid = num(m.skill_id) ?? (typeof m.skill === 'string' ? SKILL_IDS[m.skill] ?? null : num(m.skill));
  return { t_ms: num(m.t_ms), thrust_l: th('thrust_l'), thrust_r: th('thrust_r'), duty_l: du('duty_l'), duty_r: du('duty_r'),
    stand: st('stand_deg', 'stand_cdeg'), stand_cmd: st('stand_cmd_deg', 'stand_cmd_cdeg'), phase: Number(phase) || 0,
    // front kickstand: null on robots without one (20-byte ACTUATORS)
    front: st('front_stand_deg', 'front_stand_cdeg'), front_cmd: st('front_stand_cmd_deg', 'front_stand_cmd_cdeg'),
    skill_id: sid || 0, skill: (typeof m.skill === 'string' ? m.skill : SKILL_NAMES[sid]) || null, skill_t_ms: num(m.skill_t_ms) };
}

// How the robot got upright (or lay down): phase marks of the current / last get-up and rest-down.
//   {kind: 'getup'|'rest', start (s, model clock), wall (unix s), marks: {phase: s}, end, ok, tries}
const recovery = { cur: null, lastGetup: null, lastRest: null };
store.set('recovery', { cur: null, lastGetup: null, lastRest: null });
function recBegin(kind) {
  const t = now();
  recovery.cur = { kind, start: t, wall: Date.now() / 1000, marks: {}, end: null, ok: null };
  if (kind === 'getup') recovery.lastGetup = recovery.cur; else recovery.lastRest = recovery.cur;
}
function recEnd(ok) {
  if (!recovery.cur) return;
  recovery.cur.end = now(); recovery.cur.ok = ok;
  recovery.cur = null;
}
function recPublish() { store.set('recovery', { cur: recovery.cur, lastGetup: recovery.lastGetup && { ...recovery.lastGetup, marks: { ...recovery.lastGetup.marks } }, lastRest: recovery.lastRest && { ...recovery.lastRest, marks: { ...recovery.lastRest.marks } } }); }
let recState = null, recPhase = 0;
function recOnState(name) {
  if (name === recState) return;
  const prev = recState; recState = name;
  if (name === 'getting_up' && recovery.cur?.kind !== 'getup') recBegin('getup');
  else if (name === 'lowering' && recovery.cur?.kind !== 'rest') recBegin('rest');
  else if (recovery.cur?.kind === 'getup' && prev === 'getting_up') recEnd(name === 'balancing' || name === 'armed_wait');
  else if (recovery.cur?.kind === 'rest' && prev === 'lowering') recEnd(name === 'resting');
  recPublish();
}
function recOnPhase(p) {
  if (p === recPhase) return;
  recPhase = p;
  if (p >= 1 && p <= 5 && recovery.cur?.kind !== 'getup' && p !== 5) recBegin('getup');
  if ((p === 6 || p === 7) && recovery.cur?.kind !== 'rest') recBegin('rest');
  if (recovery.cur && p) { recovery.cur.marks[p] ??= now(); }
  if (recovery.cur?.kind === 'getup' && p === 5) recovery.cur.marks[5] ??= now();
  recPublish();
}

// Training arena (§3.5): the scene once per run, frames at ≤ 30 Hz, episodes folded from the frames.
export const arena = { scene: null, latest: null, version: 0, episodes: [], cur: null, trace: [], sceneVersion: 0 };
function onArenaFrame(m) {
  const ep = Number(m.episode ?? 0), r = Number(m.reward ?? 0), t = Number(m.t ?? 0);
  if (!arena.cur || arena.cur.episode !== ep) {
    if (arena.cur) { arena.cur.done = true; arena.episodes.push(arena.cur); if (arena.episodes.length > 400) arena.episodes.splice(0, 100); }
    arena.cur = { episode: ep, ret: r, t0: t, t1: t, steps: 0, phase: m.phase ?? null, wall: Date.now() / 1000, terrain: m.terrain, success: null };
    arena.trace = [];
  }
  const c = arena.cur;
  c.ret = r; c.t1 = t; c.steps++; c.phase = m.phase ?? c.phase;
  if (m.success != null) c.success = !!m.success;
  if (Array.isArray(m.agents) && m.agents.length) c.agents = m.agents.length;
  arena.trace.push([t - c.t0, r]); if (arena.trace.length > 2000) arena.trace.splice(0, 500);
  arena.latest = m; arena.version++;
}
export function resetArena() { arena.latest = null; arena.episodes = []; arena.cur = null; arena.trace = []; arena.version++; }

export const logs = { items: [], version: 0, max: 20000 };
const LEVELS = ['debug', 'info', 'warn', 'error'];
export function normLevel(l) {
  if (typeof l === 'number') return LEVELS[Math.max(0, Math.min(3, l))];
  l = String(l || 'info').toLowerCase();
  if (l === 'warning') return 'warn';
  if (l === 'err' || l === 'critical' || l === 'fatal') return 'error';
  return LEVELS.includes(l) ? l : 'info';
}
export function pushLog(entry) {
  logs.items.push(entry);
  if (logs.items.length > logs.max + 2000) logs.items.splice(0, 2000); // trim in chunks so views rebuild rarely
  logs.version++;
}

function param(name) {
  const p = store.get('params') || {};
  return name in p ? p[name] : PARAM_BY_NAME[name]?.default;
}

function resetParams() {
  const defaults = Object.fromEntries(paramsFor().map(p => [p.name, p.default]));
  store.set('params', { ...defaults });
  store.set('saved', { ...defaults });
}
resetParams();

// Each workspace keeps its own telemetry buffers, trail and params in memory, so switching back is
// instant and its charts pick up where they were. Rings are swapped in place (views hold references).
const RINGS = ['t', 'pitch', 'target', 'v', 'cmd_v', 'loop_us', 'yaw', 'cmd_w'];
const stash = {};
let stashedFor = store.get('robotId');
store.on('robotId', (id) => {
  if (id === stashedFor) return;
  stash[stashedFor] = {
    rings: Object.fromEntries(RINGS.map(k => [k, { a: tele[k].a.slice(), i: tele[k].i, len: tele[k].len }])),
    trailX: tele.trailX.slice(), trailY: tele.trailY.slice(), latest: tele.latest, joints: tele.joints,
    params: store.get('params'), saved: store.get('saved'), robot: store.get('robot'),
  };
  stashedFor = id;
  const st = stash[id];
  for (const k of RINGS) { if (st) { tele[k].a.set(st.rings[k].a); tele[k].i = st.rings[k].i; tele[k].len = st.rings[k].len; } else tele[k].clear(); }
  tele.trailX.length = 0; tele.trailY.length = 0;
  if (st) { tele.trailX.push(...st.trailX); tele.trailY.push(...st.trailY); }
  odo.track.length = 0; odo.latest = null; odo.version++; store.set('odom', null); store.set('paths', []); store.set('pathPlan', null); store.set('obstacles', []);
  tele.latest = st?.latest || null; tele.joints = st?.joints || null;
  for (const k of IMU_RINGS) imu[k].clear();
  imu.latest = null; imu.act = null; imu.version++; imu.actVersion++;
  recovery.cur = recovery.lastGetup = recovery.lastRest = null; recState = null; recPhase = 0; recPublish();
  arena.scene = null; arena.sceneVersion++; resetArena();
  store.set('skills', null); store.set('arena', null); store.set('hasImu', false); store.set('hasAct', false);
  tele.version++; tele.jointsVersion++;
  lastRobotKey = '';
  if (st?.params) { store.set('params', st.params); store.set('saved', st.saved); } else resetParams();
  if (st?.robot) store.set('robot', st.robot);
});
store.set('missions', []);
store.set('places', []);
store.set('paths', []);
store.set('pathPlan', null);
store.set('obstacles', []);
store.set('odom', null);
store.set('speech', []);
store.set('train', {});
store.set('recordings', []);
store.set('phone', { connected: false });
store.set('link', { target: 'none', transport: 'none', connected: false });
store.set('sim', { running: false });

let lastRobotKey = '';

export function handle(msg) {
  const type = String(msg.type).toLowerCase();
  switch (type) {
    case 'hello': {
      if (msg.active_workspace || msg.active_robot) store.set('robotId', msg.active_workspace || msg.active_robot);
      store.set('hello', msg);
      if (Array.isArray(msg.params_schema) && (msg.active_robot || 'flamy') === 'flamy') {
        // server defaults win over our mirror
        for (const s of msg.params_schema) {
          const p = PARAM_BY_NAME[s.name];
          if (p) Object.assign(p, { default: s.default ?? p.default, min: s.min ?? p.min, max: s.max ?? p.max });
        }
      }
      break;
    }
    case 'robot':
      store.set('robotInfo', msg);
      store.set('robotId', msg.active);
      if (Array.isArray(msg.params_schema)) {  // a changed manifest schema (ids 32+) re-derives the rows
        const p = store.get('params'), have = new Set(Object.keys(p));
        const missing = paramsFor().filter(r => !have.has(r.name));
        if (missing.length) store.set('params', { ...p, ...Object.fromEntries(missing.map(r => [r.name, r.default])) });
      }
      break;
    case 'workspace':
      if (msg.id) {
        const d = { ...msg }; delete d.type;
        setDescriptor(d);
        mergeHistory(d);
        store.set('robotId', d.id);
      }
      break;
    case 'workspace_switch': onSwitchMessage(msg); break;
    case 'setup': {
      const id = msg.robot || activeId();
      patchDescriptor(id, { setup: { steps: msg.steps || [], progress: msg.progress ?? 0 } });
      break;
    }
    case 'firmware': {
      const id = msg.robot || activeId(), cur = descriptor(id)?.firmware || {};
      const f = { ...msg }; delete f.type; delete f.robot;
      patchDescriptor(id, { firmware: { ...cur, ...f } });
      break;
    }
    case 'joints':
      if (msg.robot && msg.robot !== activeId()) break;
      tele.joints = { names: msg.names || [], angles_rad: msg.angles_rad || [], t: now() };
      tele.jointsVersion++;
      break;
    case 'state': onState(msg); break;
    case 'imu': {
      if (msg.robot && msg.robot !== activeId()) break;
      const v = normImu(msg), t = now();
      imu.t.push(t);
      for (const k of ['ax', 'ay', 'az', 'gx', 'gy', 'gz', 'pitch', 'roll', 'trust']) imu[k].push(v[k] ?? NaN);
      imu.latest = v; imu.version++;
      if (!store.get('hasImu')) store.set('hasImu', true);
      break;
    }
    case 'actuators': {
      if (msg.robot && msg.robot !== activeId()) break;
      const v = normAct(msg);
      imu.actT.push(now()); imu.thrustL.push(v.thrust_l ?? NaN); imu.thrustR.push(v.thrust_r ?? NaN);
      imu.act = v; imu.actVersion++;
      recOnPhase(v.phase);
      // which stand pushed during this get-up (the strip labels the push "Front push" for a face-down get-up)
      if (recovery.cur?.kind === 'getup' && v.phase === 2 && !recovery.cur.side)
        recovery.cur.side = (v.front_cmd ?? 0) > (v.stand_cmd ?? 0) + 1 ? 'front' : 'rear';
      if (!store.get('hasAct')) store.set('hasAct', true);
      break;
    }
    case 'skills': {
      const list = Array.isArray(msg.skills) ? msg.skills : [];
      store.set('skills', {
        robot: msg.robot || activeId(),
        installed: msg.installed || list.filter(k => (k.status || 'promoted') === 'promoted'),
        candidates: msg.candidates || list.filter(k => k.status === 'candidate'),
        t: Date.now() / 1000,
      });
      break;
    }
    case 'arena': store.set('arena', { ...(store.get('arena') || {}), ...msg }); break;
    case 'arena_scene': arena.scene = msg; arena.sceneVersion++; store.set('arenaScene', arena.sceneVersion); break;
    case 'arena_frame': onArenaFrame(msg); break;
    case 'link': store.set('link', msg); break;
    case 'pad_link': store.set('padLink', msg); break;   // the game controller's USB / Bluetooth link (gamepad.js)
    case 'info': store.set('info', msg); break;
    case 'param': {
      const p = paramById(msg.id) || paramByName(msg.name);
      const name = p ? p.name : msg.name;
      const params = { ...store.get('params'), [name]: Number(msg.value) };
      store.set('params', params);
      if (msg.saved) store.set('saved', { ...store.get('saved'), [name]: Number(msg.value) });
      break;
    }
    case 'param_saved': store.set('saved', { ...store.get('params') }); break;
    case 'log':
      pushLog({ t: msg.t || Date.now() / 1000, level: normLevel(msg.level), source: msg.source || 'studio', text: String(msg.text ?? ''), robot: msg.robot || activeId(), replay: !!msg.replay });
      break;
    case 'phone': store.set('phone', msg); break;
    case 'phone_frame': store.set('frame', msg); break;
    case 'phone_pose': store.set('pose', msg); break;
    case 'speech': {
      const list = store.get('speech').slice();
      const last = list[list.length - 1];
      if (last && !last.final && last.role === msg.role) list[list.length - 1] = msg; else list.push(msg);
      store.set('speech', list.slice(-30));
      break;
    }
    case 'emote': store.set('emote', { name: msg.name, t: Date.now() }); break;
    case 'face': store.set('face', { ...msg, t: Date.now() }); break;                  // the shared face (STUDIO_API.md "Face")
    case 'face_displays': store.set('faceDisplays', { displays: msg.displays || [], urls: msg.urls || [], secureUrls: msg.secure_urls || [] }); break;
    case 'face_look': store.set('faceLook', { x: +msg.x || 0, y: +msg.y || 0 }); break;   // glances and blinks are decided by Studio,
    case 'face_blink': store.set('faceBlink', Date.now()); break;                           // so every screen moves together
    case 'face_react': store.set('faceReact', { ...msg, t: Date.now() }); break;
    case 'phone_sensors': store.set('phoneSensors', { ...msg, rx: Date.now() }); break;
    case 'sessions': store.set('sessions', msg); break;                                   // connected devices and who is the brain (STUDIO_API.md "Sessions")
    case 'phone_nav': store.set('phoneNav', { ...msg, rx: Date.now() }); break;       // the phone app's autopilot (STUDIO_API.md "Phone app")
    case 'move': store.set('move', { ...msg, t: Date.now() }); break;   // expressive move status (STUDIO_API.md "Moves")
    case 'mission': {
      const list = store.get('missions').slice();
      const i = list.findIndex(m => m.id === msg.id);
      const m = { ...(i >= 0 ? list[i] : { t: Date.now() / 1000, robot: msg.robot || activeId() }), ...msg };
      if (i >= 0) list[i] = m; else list.unshift(m);
      store.set('missions', list);
      break;
    }
    case 'places': store.set('places', msg.places || []); break;
    case 'paths': if (!msg.robot || msg.robot === activeId()) store.set('paths', msg.paths || []); break;   // Missions map
    case 'path_plan': store.set('pathPlan', msg); break;
    case 'obstacles': if (!msg.robot || msg.robot === activeId()) store.set('obstacles', msg.items || []); break;   // obstacles reported in metres (a sensor)
    case 'odom': if (!msg.robot || msg.robot === activeId()) onOdom(msg); break;
    case 'pad_profile': store.set('padProfile', msg); break;   // the controller's settings for one robot (gamepad.js)
    case 'recording': {
      const prev = store.get('recording');
      store.set('recording', msg);
      if (prev?.active && !msg.active && prev.file) {
        store.set('recordings', [{ file: prev.file, duration_s: msg.duration_s ?? prev.duration_s, t: Date.now() / 1000 }, ...store.get('recordings')]);
      }
      if (Array.isArray(msg.recordings)) store.set('recordings', msg.recordings);
      break;
    }
    case 'recordings': store.set('recordings', msg.recordings || []); break;
    case 'train': {
      const prev = store.get('train')[msg.job_id];
      store.set('train', { ...store.get('train'), [msg.job_id]: { robot: msg.robot || prev?.robot || activeId(), t: Date.now() / 1000, ...(prev || {}), ...msg } });
      break;
    }
    case 'sim': store.set('sim', msg); break;
    default: break;
  }
  bus.emit(type, msg);
}

function onState(s) {
  if (typeof s.state === 'number' && !s.state_name) s.state_name = STATES[s.state] || 'unknown';
  if (!s.state_name && typeof s.state === 'string') s.state_name = s.state;
  const t = now();
  const v = ((s.v_left || 0) + (s.v_right || 0)) / 2;
  let target = s.target_pitch_deg;
  if (activeId() !== 'flamy') { target = 0; tele.targetEstimated = false; }  // no balance loop: level is the reference
  else if (target == null) {
    const tilt = param('max_tilt_deg');
    target = Math.max(-tilt, Math.min(tilt, param('kp_speed') * ((s.cmd_v || 0) - v))) + param('pitch_trim_deg');
    tele.targetEstimated = true;
  } else tele.targetEstimated = false;
  tele.t.push(t); tele.pitch.push(s.pitch_deg || 0); tele.target.push(target);
  tele.v.push(v); tele.cmd_v.push(s.cmd_v || 0); tele.loop_us.push(s.loop_us || 0);
  tele.yaw.push(s.yaw_rate_dps || 0); tele.cmd_w.push((s.cmd_w || 0) * 0.0573); // mrad/s → deg/s
  const x = s.x_mm || 0, y = s.y_mm || 0;
  const L = tele.trailX.length;
  s.speed_est = !speedMeasured();
  if (s.speed_est) { /* no measured position: no trail */ } else if (!L || Math.hypot(x - tele.trailX[L - 1], y - tele.trailY[L - 1]) > 8) {
    tele.trailX.push(x); tele.trailY.push(y);
    if (tele.trailX.length > 3000) { tele.trailX.splice(0, 500); tele.trailY.splice(0, 500); }
  }
  recOnState(s.state_name);
  tele.rxTimes.push(t); while (tele.rxTimes.length && tele.rxTimes[0] < t - 1) tele.rxTimes.shift();
  s._target = target;
  tele.latest = s; tele.version++;
  const key = `${s.state_name}|${s.faults}|${s.owner}|${Math.round((s.vbat_mv || 0) / 50)}`;
  if (key !== lastRobotKey) { lastRobotKey = key; store.set('robot', s); }
}

// A descriptor carries the robot's recent training runs and missions: fold them into the live lists.
function mergeHistory(d) {
  const jobs = d.training?.history || [];
  if (jobs.length) {
    const cur = { ...store.get('train') };
    for (const j of jobs) { const id = j.job_id || j.id; if (id && !cur[id]) cur[id] = { ...j, job_id: id, robot: d.id, status: j.status || 'done', progress: 1 }; }
    store.set('train', cur);
  }
  const ms = d.missions?.history || [];
  if (ms.length) {
    const list = store.get('missions').slice(), have = new Set(list.map(m => m.id));
    for (const m of ms) if (m.id && !have.has(m.id)) list.push({ ...m, robot: m.robot || d.id });
    list.sort((a, b) => (b.t || 0) - (a.t || 0));
    store.set('missions', list);
  }
}

// Wheel speed / position are measured only with encoders (INFO caps bit 0x04) or steppers. A DC robot without
// encoders (the shell Flamys) reports speeds worked out from the motor command: they say "moving" when the wheels
// have no power, are held or slip. Views use this to show only what was measured (pitch, heading: IMU).
const CAP_ENCODERS = 0x04;
export function speedMeasured() {
  const i = store.get('info');
  if (!i || i.motor !== 'dc' || typeof i.caps !== 'number') return true;
  return (i.caps & CAP_ENCODERS) !== 0;
}

// Calibrated wheel odometry from Studio (`odom`, 10 Hz): pose in the map frame, trip distance, wheel revolutions.
// `odo.track` is the line the robot has driven (metres), drawn on the Missions map, the Live odometry and the CAD view.
// On a robot without encoders the distance is the commanded one (odo.latest.measured === false); the heading is the gyro.
export const odo = { latest: null, track: [], version: 0 };
function onOdom(m) {
  const T = odo.track, L = T.length;
  if (L && Math.hypot(m.x - T[L - 1][0], m.y - T[L - 1][1]) > 0.5) T.length = 0;      // origin moved / robot restarted
  if (!T.length || Math.hypot(m.x - T[T.length - 1][0], m.y - T[T.length - 1][1]) > 0.01) {
    T.push([m.x, m.y]);
    if (T.length > 4000) T.splice(0, 500);
  }
  odo.latest = m; odo.version++;
  const p = store.get('odom');
  if (!p || p.scale !== m.scale || p.measured !== m.measured || p.holding !== m.holding || p.mm_per_rev !== m.mm_per_rev || p.track_mm !== m.track_mm
    || JSON.stringify(p.calibration) !== JSON.stringify(m.calibration)) store.set('odom', m);
}
export function resetTrack() { odo.track.length = 0; odo.version++; }

export function resetTrail() { tele.trailX.length = 0; tele.trailY.length = 0; resetTrack(); }
export function rxHz() { return tele.latest?.rx_hz ?? tele.rxTimes.length; }
