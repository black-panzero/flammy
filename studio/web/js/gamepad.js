// Gamepad API: left stick drives (Y forward, X turn), right stick X also turns.
// B / Circle (button 1) is an E-stop. Polled from the drive loop (20 Hz), no rAF needed.
import { store } from './store.js';

const DEAD = 0.12;
let prevB = false;
const dz = (v) => (Math.abs(v) < DEAD ? 0 : (v - Math.sign(v) * DEAD) / (1 - DEAD));

addEventListener('gamepadconnected', (e) => store.set('gamepad', { connected: true, id: e.gamepad.id }));
addEventListener('gamepaddisconnected', () => store.set('gamepad', { connected: false }));

export function pollGamepad(onEstop) {
  const pads = navigator.getGamepads ? navigator.getGamepads() : [];
  const gp = [...pads].find(Boolean);
  if (!gp) return null;
  const b = !!gp.buttons[1]?.pressed;
  if (b && !prevB) onEstop();
  prevB = b;
  const fwd = -dz(gp.axes[1] || 0);
  const turn = -(dz(gp.axes[0] || 0) || dz(gp.axes[2] || 0));
  return { x: -turn, y: fwd };
}
