// Thumb joystick for the phone. One finger, pointer-captured; the knob returns to the centre on release.
// `onInput(x, y, held)`: x right +, y forward +, each -1..1. Called on every change; `held` false = released.
import { el, reducedMotion } from './util.js';

export function joystick({ onInput }) {
  const knob = el('div.joy-knob');
  const root = el('div.joy', { role: 'application', 'aria-label': 'Joystick. Drag to drive, let go to stop.' },
    el('div.joy-tick.t'), el('div.joy-tick.b'), el('div.joy-tick.l'), el('div.joy-tick.r'), knob);
  let x = 0, y = 0, pid = null, R = 60, raf = 0, enabled = true;

  const paint = () => { knob.style.transform = `translate(${x.toFixed(1)}px, ${y.toFixed(1)}px)`; };
  function from(e) {
    const r = root.getBoundingClientRect();
    R = Math.max(20, r.width / 2 - knob.offsetWidth / 2 - 4);
    let dx = e.clientX - (r.left + r.width / 2), dy = e.clientY - (r.top + r.height / 2);
    const d = Math.hypot(dx, dy);
    if (d > R) { dx *= R / d; dy *= R / d; }
    x = dx; y = dy; paint();
    // small dead zone in the middle so a resting thumb does not creep
    const nx = x / R, ny = -y / R, m = Math.hypot(nx, ny);
    if (m < 0.08) onInput(0, 0, true); else onInput(nx, ny, true);
  }
  function home() {
    cancelAnimationFrame(raf);
    if (reducedMotion()) { x = y = 0; paint(); return; }
    const step = () => { x *= 0.72; y *= 0.72; if (Math.hypot(x, y) < 0.5) { x = y = 0; paint(); return; } paint(); raf = requestAnimationFrame(step); };
    raf = requestAnimationFrame(step);
  }
  function release() {
    if (pid == null) return;
    try { root.releasePointerCapture(pid); } catch { /* already released */ }
    pid = null; root.classList.remove('is-held');
    onInput(0, 0, false); home();
  }
  root.addEventListener('pointerdown', (e) => {
    if (pid != null || !enabled) return;       // one finger drives
    e.preventDefault();
    pid = e.pointerId; cancelAnimationFrame(raf);
    try { root.setPointerCapture(pid); } catch { /* not capturable */ }
    root.classList.add('is-held'); from(e);
  });
  root.addEventListener('pointermove', (e) => { if (e.pointerId === pid) { e.preventDefault(); from(e); } });
  for (const t of ['pointerup', 'pointercancel', 'lostpointercapture']) root.addEventListener(t, (e) => { if (e.pointerId === pid) release(); });
  root.addEventListener('contextmenu', (e) => e.preventDefault());
  root.addEventListener('touchstart', (e) => e.preventDefault(), { passive: false });   // no scroll, no text loupe

  return { el: root, release, get held() { return pid != null; },
    setEnabled(on) { enabled = !!on; root.classList.toggle('is-off', !enabled); if (!enabled) release(); } };
}
