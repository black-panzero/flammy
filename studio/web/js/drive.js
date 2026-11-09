// Combines joystick, keyboard and gamepad into one 20 Hz DRIVE stream (server forwards with ttl 300 ms).
import { send, sendEstop } from './ws.js';
import { store } from './store.js';
import { pollGamepad } from './gamepad.js';
import { storage } from './ui.js';

export const PRESETS = {
  gentle: { label: 'Gentle', v: 0.20, w: 1.2 },
  normal: { label: 'Normal', v: 0.35, w: 2.0 },
  lively: { label: 'Lively', v: 0.60, w: 3.0 },
};

const input = { joy: { x: 0, y: 0 }, keys: new Set(), pad: null };
let wasMoving = false;
store.set('preset', storage.get('preset', 'normal'));
store.set('drive', { v: 0, w: 0, source: null });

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
  if (Math.abs(input.joy.x) > 0.02 || Math.abs(input.joy.y) > 0.02) return { ...input.joy, source: 'joystick' };
  if (input.pad && (input.pad.x || input.pad.y)) return { ...input.pad, source: 'gamepad' };
  return { x: 0, y: 0, source: null };
}

setInterval(() => {
  input.pad = pollGamepad(() => sendEstop());
  const a = axis();
  const p = PRESETS[store.get('preset')] || PRESETS.normal;
  // gentle curve on the stick for fine control near centre
  const curve = (u) => Math.sign(u) * Math.abs(u) ** 1.5;
  const v = +(curve(a.y) * p.v).toFixed(3);
  const w = +(-curve(a.x) * p.w).toFixed(3); // + w = CCW = left
  const moving = v !== 0 || w !== 0;
  if (moving || wasMoving) send({ type: 'drive', v, w });
  wasMoving = moving;
  const d = store.get('drive');
  if (d.v !== v || d.w !== w || d.source !== a.source) store.set('drive', { v, w, source: a.source, x: a.x, y: a.y });
}, 50);

addEventListener('blur', releaseAll);
