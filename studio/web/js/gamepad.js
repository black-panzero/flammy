// Studio's bridge to the pad module (js/padkit): the robot actions a PS4 controller can be bound to, and what each
// one sends. drive.js polls it at 20 Hz; the Controller page (views/controller.js) changes the bindings.
// Each robot keeps its own controller settings (buttons, inverts, dead zone, speed): they are saved with the robot's
// workspace on the Studio host (`pad_profile`, data/workspaces/<id>/controller.json), so Flamy's settings stay
// Flamy's and the rover gets its own. Defaults: both sticks drive in every direction (up / down = forward / back,
// left / right = turn), Circle is the E-stop.
import { createPad, DS4 } from './padkit/index.js';
import { store } from './store.js';
import { send, sendEstop } from './ws.js';
import { storage, toast } from './ui.js';
import { PRESETS } from './drive.js';
import { resetTrail } from './model.js';
import { descriptor } from './workspace.js';

const controls = () => new Set(descriptor()?.live?.controls || ['drive']);
const hasStand = () => !!store.get('hasAct') || (descriptor()?.joints || []).includes('stand_joint');
const armed = () => !['idle', 'estop', 'boot', 'resting', 'lowering', undefined].includes(store.get('robot')?.state_name);

// "Send to robot" switch on the Controller page: off = test the bindings without moving anything
let live = storage.get('pad.live', true);
export const padLive = () => live;
export function setPadLive(on) { live = !!on; storage.set('pad.live', live); store.set('padLive', live); }
store.set('padLive', live);

let hold = null;                     // 'boost' | 'creep' while held
// The controller's own speed: full stick = the robot's top speed (Lively = robot.yaml max_speed_m_s) unless R1 / L1
// stepped it down. The keyboard and on-screen joystick keep the page's preset.
// Kept per robot. The speed set before settings were per robot was set while driving Flamy, so it stays Flamy's.
const speedOf = (id) => storage.get(`pad.speed.${id}`, String(id || '').startsWith('flamy') ? storage.get('pad.speed', 'lively') : 'lively');
let padSpeed = speedOf(store.get('robotId'));
/** Speed preset for controller driving: a held boost / creep button wins, else the controller's own speed. */
export const padPreset = () => (hold === 'boost' ? 'lively' : hold === 'creep' ? 'gentle' : padSpeed);

const act = (fn, say) => () => { if (!live) return; fn(); if (say) toast(`Controller: ${typeof say === 'function' ? say() : say}`); };
function stepPreset(d) {
  const order = ['gentle', 'normal', 'lively'];
  const i = Math.max(0, Math.min(order.length - 1, order.indexOf(padSpeed) + d));
  padSpeed = order[i];
  storage.set(`pad.speed.${store.get('robotId')}`, padSpeed);
  pushProfile();
  return PRESETS[order[i]].label + (order[i] === 'lively' ? ' (top speed)' : '');
}

export const ACTIONS = [
  { id: 'drive', kind: 'axis', group: 'Drive', label: 'Forward / back', hint: 'Left stick', default: 'ly', invert: true, positive: 'forward' },
  { id: 'steer', kind: 'axis', group: 'Drive', label: 'Steer', hint: 'Turns; strafes on legged robots', default: 'lx', positive: 'right' },
  { id: 'drive2', kind: 'axis', group: 'Drive', label: 'Forward / back 2', hint: 'Second stick', default: 'ry', invert: true, positive: 'forward' },
  { id: 'turn', kind: 'axis', group: 'Drive', label: 'Turn', hint: 'Turns on every robot', default: 'rx', positive: 'right' },

  { id: 'estop', kind: 'button', group: 'Safety', label: 'E-stop', critical: true, default: 'circle', down: () => { sendEstop(); toast('Controller: E-stop', { tone: 'warn' }); } },
  { id: 'arm', kind: 'button', group: 'Safety', label: 'Arm / disarm', default: 'options', down: act(() => send({ type: 'arm', on: !armed() }), () => (armed() ? 'Disarm' : 'Arm')) },
  { id: 'claim', kind: 'button', group: 'Safety', label: 'Claim control', hint: 'Take driving over from the phone', default: 'share', down: act(() => send({ type: 'claim', force: true }), 'Claim control') },

  { id: 'boost', kind: 'button', group: 'Speed', label: 'Boost (hold)', hint: 'Lively speed while held', default: 'r2', down: () => { hold = 'boost'; }, up: () => { if (hold === 'boost') hold = null; } },
  { id: 'creep', kind: 'button', group: 'Speed', label: 'Creep (hold)', hint: 'Gentle speed while held', default: 'l2', down: () => { hold = 'creep'; }, up: () => { if (hold === 'creep') hold = null; } },
  { id: 'speed_up', kind: 'button', group: 'Speed', label: 'Speed up', default: 'r1', down: () => toast(`Speed: ${stepPreset(1)}`) },
  { id: 'speed_down', kind: 'button', group: 'Speed', label: 'Speed down', default: 'l1', down: () => toast(`Speed: ${stepPreset(-1)}`) },

  { id: 'get_up', kind: 'button', group: 'Robot', label: 'Get up', default: 'cross', available: hasStand,
    down: act(() => send({ type: 'skill', skill: 'get_up', skill_id: 2, action: 'start', arg: 0 }), 'Get up') },
  { id: 'rest_down', kind: 'button', group: 'Robot', label: 'Rest down', default: 'triangle', available: hasStand,
    down: act(() => send({ type: 'skill', skill: 'rest_down', skill_id: 3, action: 'start', arg: 0 }), 'Rest down') },
  { id: 'stand_deploy', kind: 'button', group: 'Robot', label: 'Kickstand down', default: 'down', available: hasStand,
    down: act(() => send({ type: 'stand', mode: 'deploy', angle_deg: 0 }), 'Kickstand down') },
  { id: 'stand_stow', kind: 'button', group: 'Robot', label: 'Kickstand up', default: 'up', available: hasStand,
    down: act(() => send({ type: 'stand', mode: 'stow', angle_deg: 0 }), 'Kickstand up') },
  { id: 'mode_balance', kind: 'button', group: 'Robot', label: 'Mode: balance', default: 'left', available: () => controls().has('mode'),
    down: act(() => send({ type: 'mode', mode: 'balance' }), 'Balance mode') },
  { id: 'mode_wheels', kind: 'button', group: 'Robot', label: 'Mode: wheels test', hint: 'Robot on a stand', default: null, available: () => controls().has('mode'),
    down: act(() => send({ type: 'mode', mode: 'wheels_test' }), 'Wheels test mode') },
  { id: 'calibrate', kind: 'button', group: 'Robot', label: 'Calibrate IMU', hint: 'Robot still', default: null, available: () => controls().has('mode'),
    down: act(() => send({ type: 'mode', mode: 'calibrate_imu' }), 'Calibrate IMU') },
  { id: 'gait_next', kind: 'button', group: 'Robot', label: 'Next gait', default: 'right', available: () => controls().has('gait'),
    down: act(() => { const g = (Math.round(store.get('params')?.gait ?? 0) + 1) % 3; send({ type: 'param_set', id: 32, name: 'gait', value: g }); }, 'Next gait') },

  { id: 'record', kind: 'button', group: 'Studio', label: 'Record on / off', default: 'square',
    down: act(() => send({ type: 'record', on: !store.get('recording')?.active }), () => (store.get('recording')?.active ? 'Stop recording' : 'Record')) },
  { id: 'clear_trail', kind: 'button', group: 'Studio', label: 'Clear odometry trail', default: 'touchpad', down: () => resetTrail() },
];

// ---------------------------------------------------------------- is the controller really connected?
// The browser lists a pad as soon as the OS has it (a cable in for charging counts), so Studio decides instead
// (perceptx_studio/pad_link.py, message `pad_link`): USB or Bluetooth, and connected / lost / disconnected over
// time. The pad's input is only used while Studio says "connected", and only from that controller. Without a
// Studio that can tell (demo, Windows) the browser's own view is tracked the same way, over time.
const nowS = () => Date.now() / 1000;
const browserLink = { supported: false, state: 'waiting', started: nowS(), since: nowS(), transport: null, name: null,
  connections: 0, connected_at: null, lost_after_s: null, reason: null, error: null, listen: true };
const serverLink = () => { const l = store.get('padLink'); return l && l.supported ? l : null; };
const rawPads = () => (navigator.getGamepads ? [...navigator.getGamepads()] : []).filter(Boolean);

/** Does this browser Gamepad belong to the controller Studio connected? (Chrome: "... Vendor: 054c Product: 09cc)",
 *  Firefox: "054c-09cc-..."; other browsers give no ids, so any pad counts.) */
export function padMatches(gp, l) {
  if (!l?.vendor || !l?.product) return true;
  const id = String(gp.id || '').toLowerCase();
  const chrome = id.match(/vendor:\s*([0-9a-f]{4}).*product:\s*([0-9a-f]{4})/), ff = id.match(/^([0-9a-f]{1,4})-([0-9a-f]{1,4})-/);
  const m = chrome || ff;
  if (!m) return true;
  return m[1].padStart(4, '0') === l.vendor && m[2].padStart(4, '0') === l.product;
}

function gatedPads() {
  const l = serverLink(), all = rawPads();
  if (!l) return all;
  return l.state === 'connected' ? all.filter((gp) => padMatches(gp, l)) : [];
}

/** What the Controller page shows: Studio's link, or the browser-only one. `browserSees`: this window gets input. */
function publishStatus() {
  const l = serverLink() || browserLink;
  const browserSees = l.state === 'connected' && rawPads().some((gp) => padMatches(gp, l));
  const prev = store.get('padStatus');
  const next = { ...l, browserSees };
  if (!prev || prev.state !== next.state || prev.since !== next.since || prev.browserSees !== browserSees || prev.error !== next.error
    || prev.transport !== next.transport || JSON.stringify(prev.battery) !== JSON.stringify(next.battery) || prev.busy !== next.busy
    || JSON.stringify(prev.pairing) !== JSON.stringify(next.pairing) || JSON.stringify(prev.bluetooth) !== JSON.stringify(next.bluetooth)
    || JSON.stringify(prev.usb) !== JSON.stringify(next.usb) || prev.listen !== next.listen) {
    store.set('padStatus', next);
    const same = prev && prev.supported === next.supported;   // not on the switch from the browser's view to Studio's
    if (same && prev.state === 'connected' && next.state === 'lost') toast(`Controller connection lost: ${next.reason || 'it went away'}`, { tone: 'warn' });
    else if (same && prev.state !== 'connected' && next.state === 'connected')
      toast(`Controller connected${next.transport ? ` over ${next.transport === 'usb' ? 'USB' : 'Bluetooth'}` : ''}`);
  }
}
store.on('padLink', publishStatus);

/** Browser-only tracking (no Studio link): the pad appearing / going away, with times. */
function browserSaw(gp) {
  if (serverLink()) return;
  const t = nowS();
  if (gp) {
    if (browserLink.state === 'connected') return;
    Object.assign(browserLink, { state: 'connected', since: t, connected_at: t, name: String(gp.id || 'Gamepad').split('(')[0].trim(),
      connections: browserLink.connections + 1, reason: null, transport: null });
  } else if (browserLink.state === 'connected') {
    Object.assign(browserLink, { state: 'lost', since: t, lost_after_s: Math.round(t - (browserLink.connected_at || t)),
      reason: 'The browser no longer sees the controller' });
  }
  publishStatus();
}

/** Controller page buttons: connect / disconnect / pair / listen (Studio's pad_link). */
export function padLinkRequest(action, extra = {}) {
  if (!serverLink()) {
    toast(action === 'connect' ? 'Press any button on the controller: this browser connects it by itself' : 'Needs Studio running on Linux', { tone: 'warn' });
    return;
  }
  send({ type: 'pad_link', action, ...extra });
}

export const pad = createPad({ layout: DS4, actions: ACTIONS, storage: { get: (k, d) => storage.get(`pad.${k}`, d), set: (k, v) => storage.set(`pad.${k}`, v) },
  profile: store.get('robotId') || 'default', getGamepads: gatedPads });

// one set of controller settings per robot workspace
store.on('robotId', (id) => { if (!id) return; padSpeed = speedOf(id); pad.useProfile(id); }, { now: true });

// ---------------------------------------------------------------- settings saved with the robot (Studio host)
// Studio sends `pad_profile` {robot, profile} for the active robot. No profile there yet: this browser's settings
// for that robot are uploaded (that is how the settings made before this existed become the robot's). A profile
// there: it wins over this browser's copy, so every screen and the desktop app drive the robot the same way.
const onHost = new Map();            // robot id -> JSON of what the host holds
const bundle = () => { const p = pad.profile; return { layout: DS4.id, bindings: p.bindings, invert: p.invert, deadzone: p.deadzone, speed: padSpeed }; };
function pushProfile() {
  const id = pad.profileKey;
  if (!onHost.has(id) || id !== store.get('robotId')) return;
  const j = JSON.stringify(bundle());
  if (j === onHost.get(id)) return;
  onHost.set(id, j);
  send({ type: 'pad_profile', action: 'save', robot: id, profile: JSON.parse(j) });
}
store.on('padProfile', (m) => {
  if (!m?.robot) return;
  const p = m.profile;
  if (!p) { onHost.set(m.robot, ''); pushProfile(); return; }
  const mine = { layout: DS4.id, bindings: p.bindings || {}, invert: p.invert || {}, deadzone: p.deadzone, speed: p.speed || 'lively' };
  onHost.set(m.robot, JSON.stringify(mine));
  storage.set(`pad.speed.${m.robot}`, mine.speed);
  if (m.robot !== pad.profileKey) { storage.set(`pad.profile.${DS4.id}.${m.robot}`, { bindings: mine.bindings, invert: mine.invert, deadzone: mine.deadzone }); return; }
  padSpeed = mine.speed;
  if (JSON.stringify(bundle()) !== onHost.get(m.robot)) pad.importProfile({ bindings: mine.bindings, invert: mine.invert, deadzone: mine.deadzone });
});
pad.on('change', pushProfile);

pad.on('connect', (g) => { store.set('gamepad', g ? { connected: true, id: g.id, mapping: g.mapping } : { connected: false }); });
addEventListener('gamepaddisconnected', () => { pad.poll(); browserSaw(rawPads()[0] || null); });
addEventListener('gamepadconnected', (e) => browserSaw(e.gamepad));
publishStatus();

/** Polled by drive.js at 20 Hz: fires button actions and returns the drive axes (null: no pad / not live). */
export function pollGamepad() {
  const s = pad.poll();
  if (!serverLink()) browserSaw(rawPads()[0] || null); else publishStatus();
  if (!s.connected || !live) { hold = live ? hold : null; return null; }
  // both sticks drive: whichever is pushed further forward / back wins
  const y1 = pad.axis('drive'), y2 = pad.axis('drive2');
  return { x: pad.axis('steer'), y: Math.abs(y2) > Math.abs(y1) ? y2 : y1, turn: pad.axis('turn') };
}
