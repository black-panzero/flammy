// Combines joystick, keyboard and gamepad into one 20 Hz DRIVE stream (server forwards with ttl 300 ms).
// Holonomic robots (the crab) strafe: stick x / A-D become vy, and Q / E turn. The server sends DRIVE3.
import { send } from './ws.js';
import { store } from './store.js';
import { pollGamepad, padPreset } from './gamepad.js';
import { storage } from './ui.js';
import { robot, isHolonomic } from './robots.js';

export const PRESETS = {
  gentle: { label: 'Gentle', v: 0.20, w: 1.2 },
  normal: { label: 'Normal', v: 0.35, w: 2.0 },
  lively: { label: 'Lively', v: 0.60, w: 3.0 },
};

const input = { joy: { x: 0, y: 0 }, keys: new Set(), pad: null };
let wasMoving = false;
store.set('preset', storage.get('preset', 'normal'));
store.set('drive', { v: 0, w: 0, vy: 0, source: null });

export function setPreset(id) { store.set('preset', id); storage.set('preset', id); }
export function setJoy(x, y) { input.joy.x = x; input.joy.y = y; }
export function keyDown(k) { input.keys.add(k); }
export function keyUp(k) { input.keys.delete(k); }
export function releaseAll() { input.keys.clear(); input.joy.x = input.joy.y = 0; }

function axis() {
  const k = input.keys;
  const ky = (k.has('up') ? 1 : 0) - (k.has('down') ? 1 : 0);
  const kx = (k.has('right') ? 1 : 0) - (k.has('left') ? 1 : 0);
  if (kx || ky) return { x: kx * 0.8, y: ky, source: 'keys' };
  if (turnAxis()) return { x: 0, y: 0, source: 'keys' };
  if (Math.abs(input.joy.x) > 0.02 || Math.abs(input.joy.y) > 0.02) return { ...input.joy, source: 'joystick' };
  if (input.pad && (input.pad.x || input.pad.y || input.pad.turn)) return { ...input.pad, source: 'gamepad' };
  return { x: 0, y: 0, source: null };
}

const turnAxis = () => (input.keys.has('turnLeft') ? 1 : 0) - (input.keys.has('turnRight') ? 1 : 0);

/** Preset scaled into the active robot's envelope (a crab walks at 0.15 m/s, not 0.6). */
export function presetFor(id = store.get('preset')) {
  const p = PRESETS[id] || PRESETS.normal, r = robot(), lively = PRESETS.lively;
  const vmax = r?.drive?.max_speed_m_s, wmax = r?.drive?.max_turn_rad_s;
  if (!vmax || r.id === 'flamy') return p;
  return { ...p, v: +(vmax * p.v / lively.v).toFixed(3), w: +((wmax || lively.w) * p.w / lively.w).toFixed(2) };
}

setInterval(() => {
  input.pad = pollGamepad();   // fires the controller's button actions too (E-stop, arm, ...: gamepad.js)
  const a = axis();
  const p = presetFor(a.source === 'gamepad' ? padPreset() : store.get('preset'));   // controller: top speed by default
  const holo = isHolonomic();
  // gentle curve on the stick for fine control near centre
  const curve = (u) => Math.sign(u) * Math.abs(u) ** 1.5;
  const v = +(curve(a.y) * p.v).toFixed(3);
  const turn = turnAxis();
  // + w = CCW = left; + vy = left. Holonomic: x strafes, Q/E turn. Others: x turns (Q/E too).
  // the controller's turn stick turns every robot; on wheeled robots the steer stick turns too
  const padTurn = a.source === 'gamepad' ? (a.turn || 0) : 0;
  const steer = holo ? padTurn : (a.x || padTurn);
  const w = +(turn ? turn * p.w * 0.7 : -curve(steer) * p.w).toFixed(3) || 0;
  const vy = holo ? +(-curve(a.x) * p.v).toFixed(3) : 0;
  const moving = v !== 0 || w !== 0 || vy !== 0;
  if (moving || wasMoving) send(holo ? { type: 'drive', v, w, vy } : { type: 'drive', v, w });
  wasMoving = moving;
  const d = store.get('drive');
  if (d.v !== v || d.w !== w || d.vy !== vy || d.source !== a.source) store.set('drive', { v, w, vy, source: a.source, x: a.x, y: a.y });
}, 50);

addEventListener('blur', releaseAll);
