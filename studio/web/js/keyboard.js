// Global keyboard map.
//   Space            E-stop (everywhere except while typing in a text field)
//   ⌘K / Ctrl+K      command palette
//   W A S D / arrows drive (Live and Tune); A/D strafe on holonomic robots
//   Q / E            turn left / right (all robots; the crab's only turn keys)
//   0 / 1–9          All robots / workspace pages
import { keyDown, keyUp } from './drive.js';

const DRIVE_KEYS = { KeyW: 'up', ArrowUp: 'up', KeyS: 'down', ArrowDown: 'down', KeyA: 'left', ArrowLeft: 'left', KeyD: 'right', ArrowRight: 'right', KeyQ: 'turnLeft', KeyE: 'turnRight' };

export function isTyping(el) {
  if (!el) return false;
  if (el.isContentEditable) return true;
  if (el.tagName === 'TEXTAREA' || el.tagName === 'SELECT') return true;
  if (el.tagName === 'INPUT') return !['range', 'checkbox', 'radio', 'button', 'submit'].includes(el.type);
  return false;
}

export function installKeyboard({ estop, palette, go, canDrive, views }) {
  addEventListener('keydown', (e) => {
    if ((e.metaKey || e.ctrlKey) && e.key.toLowerCase() === 'k') { e.preventDefault(); palette(); return; }
    const typing = isTyping(e.target);
    if (e.code === 'Space' && !typing && !e.metaKey && !e.ctrlKey) {
      e.preventDefault(); estop(); return;
    }
    if (typing || e.metaKey || e.ctrlKey || e.altKey) return;
    if (e.target?.type === 'range' && e.code.startsWith('Arrow')) return; // sliders own arrows
    const dk = DRIVE_KEYS[e.code];
    if (dk && canDrive()) { e.preventDefault(); keyDown(dk); return; }
    if (/^Digit[0-9]$/.test(e.code) && !document.querySelector('.palette-backdrop:not([hidden])')) {
      const v = views[Number(e.code.slice(5))];
      if (v) go(v);
    }
  });
  addEventListener('keyup', (e) => {
    // a focused button would otherwise "click" on Space keyup
    if (e.code === 'Space' && !isTyping(e.target)) e.preventDefault();
    const dk = DRIVE_KEYS[e.code]; if (dk) keyUp(dk);
  });
}
