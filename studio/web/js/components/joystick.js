// On-screen joystick. Pointer-captured drag, springs back on release (critically-damped-ish
// spring, interruptible: grabbing it mid-return continues from where it is).
import { h } from '../ui.js';
import { onFrame, reducedMotion } from '../frame.js';

export function joystick({ size = 184, onChange }) {
  const knob = h('div.joy-knob');
  const el = h('div.joy', { role: 'application', 'aria-label': 'Drive joystick. Drag to drive, release to stop. Keyboard: W A S D or arrow keys.', tabindex: '-1', style: { width: size + 'px', height: size + 'px' } },
    h('div.joy-ring'), h('div.joy-cross'), knob);
  const R = size / 2 - 30;
  let x = 0, y = 0, vx = 0, vy = 0, dragging = false, pid = null, springing = false, offFrame = null;

  function render() {
    knob.style.transform = `translate(${x.toFixed(2)}px, ${y.toFixed(2)}px)`;
    onChange?.(x / R, -y / R, dragging || springing);
  }
  function setFromEvent(e) {
    const r = el.getBoundingClientRect();
    let dx = e.clientX - (r.left + r.width / 2), dy = e.clientY - (r.top + r.height / 2);
    const d = Math.hypot(dx, dy);
    if (d > R) {
      // soft boundary: past the rim it moves with increasing resistance
      const over = d - R, eased = R + over * 0.15 / (1 + over / 60);
      dx *= Math.min(eased, R + 8) / d; dy *= Math.min(eased, R + 8) / d;
    }
    x = Math.max(-R, Math.min(R, dx)); y = Math.max(-R, Math.min(R, dy));
    render();
  }
  el.addEventListener('pointerdown', (e) => {
    if (dragging) return; // ignore extra touches
    dragging = true; pid = e.pointerId; springing = false;
    el.setPointerCapture(pid); el.classList.add('is-active');
    setFromEvent(e);
  });
  el.addEventListener('pointermove', (e) => { if (dragging && e.pointerId === pid) setFromEvent(e); });
  const release = (e) => {
    if (!dragging || e.pointerId !== pid) return;
    dragging = false; el.classList.remove('is-active');
    if (reducedMotion()) { x = y = 0; render(); return; }
    springing = true; vx = vy = 0;
    if (!offFrame) {
      let last = performance.now();
      offFrame = onFrame((t) => {
        const dt = Math.min(0.032, (t - last) / 1000); last = t;
        if (dragging || !springing) return;
        // response ~0.3 s, damping ratio ~0.85
        const k = 420, c = 2 * 0.85 * Math.sqrt(k);
        vx += (-k * x - c * vx) * dt; vy += (-k * y - c * vy) * dt;
        x += vx * dt; y += vy * dt;
        if (Math.hypot(x, y) < 0.3 && Math.hypot(vx, vy) < 2) { x = y = 0; springing = false; }
        render();
      });
    }
  };
  el.addEventListener('pointerup', release);
  el.addEventListener('pointercancel', release);
  el.addEventListener('lostpointercapture', release);
  // drive the knob visually from keyboard / gamepad input
  el.showInput = (nx, ny) => {
    if (dragging) return;
    springing = false;
    x = nx * R; y = -ny * R;
    knob.style.transform = `translate(${x.toFixed(2)}px, ${y.toFixed(2)}px)`;
  };
  return el;
}
