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
  tele.latest = st?.latest || null; tele.joints = st?.joints || null;
  tele.version++; tele.jointsVersion++;
  lastRobotKey = '';
  if (st?.params) { store.set('params', st.params); store.set('saved', st.saved); } else resetParams();
  if (st?.robot) store.set('robot', st.robot);
});
store.set('missions', []);
store.set('places', []);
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
    case 'link': store.set('link', msg); break;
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
      pushLog({ t: msg.t || Date.now() / 1000, level: normLevel(msg.level), source: msg.source || 'studio', text: String(msg.text ?? ''), robot: msg.robot || activeId() });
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
    case 'mission': {
      const list = store.get('missions').slice();
      const i = list.findIndex(m => m.id === msg.id);
      const m = { ...(i >= 0 ? list[i] : { t: Date.now() / 1000, robot: msg.robot || activeId() }), ...msg };
      if (i >= 0) list[i] = m; else list.unshift(m);
      store.set('missions', list);
      break;
    }
    case 'places': store.set('places', msg.places || []); break;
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
  if (!L || Math.hypot(x - tele.trailX[L - 1], y - tele.trailY[L - 1]) > 8) {
    tele.trailX.push(x); tele.trailY.push(y);
    if (tele.trailX.length > 3000) { tele.trailX.splice(0, 500); tele.trailY.splice(0, 500); }
  }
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

export function resetTrail() { tele.trailX.length = 0; tele.trailY.length = 0; }
export function rxHz() { return tele.latest?.rx_hz ?? tele.rxTimes.length; }
