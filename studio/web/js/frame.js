// One requestAnimationFrame loop for every canvas and live readout.
const tasks = new Set();
let running = false;

function tick(t) {
  for (const fn of tasks) {
    try { fn(t); } catch (e) { console.error(e); }
  }
  if (tasks.size) requestAnimationFrame(tick); else running = false;
}

export function onFrame(fn) {
  tasks.add(fn);
  if (!running) { running = true; requestAnimationFrame(tick); }
  return () => tasks.delete(fn);
}

export const reducedMotion = () => matchMedia('(prefers-reduced-motion: reduce)').matches;

// Size a canvas to its CSS box at devicePixelRatio. Returns {w, h, dpr, ctx} or null if hidden.
export function fitCanvas(canvas) {
  const r = canvas.getBoundingClientRect();
  if (r.width < 2 || r.height < 2) return null;
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const W = Math.round(r.width * dpr), H = Math.round(r.height * dpr);
  if (canvas.width !== W || canvas.height !== H) { canvas.width = W; canvas.height = H; }
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { w: r.width, h: r.height, dpr, ctx };
}

// Read a CSS custom property (cached per frame-ish; theme changes call refreshTheme()).
let cache = {};
export function token(name) {
  if (!(name in cache)) cache[name] = getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  return cache[name];
}
export function refreshTheme() { cache = {}; }
