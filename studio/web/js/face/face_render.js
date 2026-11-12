// Draws the face on a phone screen. Pure drawing: give it a flat pose (face_model.flatPose, animated or not),
// the style, the time and the screen rectangle; portrait or landscape follows from the rectangle's shape.
import { eyeOf } from './face_model.js';

const TAU = Math.PI * 2;
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
const FONT = '-apple-system, "SF Pro Display", "Inter", system-ui, sans-serif';
const scratch = new Map();   // reusable offscreen canvases by role

function canvasFor(role, w, h) {
  let c = scratch.get(role);
  if (!c) { c = document.createElement('canvas'); scratch.set(role, c); }
  w = Math.max(1, Math.ceil(w)); h = Math.max(1, Math.ceil(h));
  if (c.width !== w || c.height !== h) { c.width = w; c.height = h; }
  const x = c.getContext('2d'); x.setTransform(1, 0, 0, 1, 0, 0); x.globalAlpha = 1; x.globalCompositeOperation = 'source-over'; x.clearRect(0, 0, w, h);
  return c;
}

// ---- phone body (iPhone 13: 146.7 x 71.5 mm, notch on the top edge in portrait). Returns the screen rectangle.
export function drawPhone(ctx, x, y, w, h, { dark = true } = {}) {
  const land = w >= h, s = Math.min(w, h);
  const R = s * 0.15, inset = s * 0.04;
  ctx.save();
  ctx.fillStyle = dark ? '#1C1C1F' : '#2A2A2E';
  rr(ctx, x, y, w, h, R); ctx.fill();
  ctx.strokeStyle = 'rgba(255,255,255,.10)'; ctx.lineWidth = 1; rr(ctx, x + 0.5, y + 0.5, w - 1, h - 1, R); ctx.stroke();
  ctx.restore();
  const sx = x + inset, sy = y + inset, sw = w - 2 * inset, sh = h - 2 * inset;
  return { x: sx, y: sy, w: sw, h: sh, r: R - inset, land };
}

function drawNotch(ctx, scr) {
  ctx.save(); ctx.fillStyle = '#1C1C1F';
  if (scr.land) { const nh = scr.h * 0.36, nw = scr.w * 0.035; rr(ctx, scr.x - 2, scr.y + (scr.h - nh) / 2, nw + 2, nh, nw * 0.6); }
  else { const nw = scr.w * 0.36, nh = scr.h * 0.035; rr(ctx, scr.x + (scr.w - nw) / 2, scr.y - 2, nw, nh + 2, nh * 0.6); }
  ctx.fill(); ctx.restore();
}

// ---- the screen. f = flat pose; opts: {t, blink, look:{x,y}, theme}
export function drawScreen(ctx, scr, f, theme, { t = 0, blink = 0, look = null, notch = true } = {}) {
  ctx.save();
  rr(ctx, scr.x, scr.y, scr.w, scr.h, scr.r); ctx.clip();
  if (theme.pixel) {
    // draw at 1x into a scratch canvas, then rebuild it from LED dots
    const full = canvasFor('full', scr.w, scr.h), fc = full.getContext('2d');
    fc.fillStyle = theme.bg; fc.fillRect(0, 0, full.width, full.height);
    const L = layout({ x: 0, y: 0, w: scr.w, h: scr.h }, theme);
    scene(fc, L, f, theme, t, blink, look, 1);
    pixelize(ctx, scr, full, theme, L.base);
  } else {
    ctx.fillStyle = theme.bg; ctx.fillRect(scr.x, scr.y, scr.w, scr.h);
    const L = layout(scr, theme);
    scene(ctx, L, f, theme, t, blink, look, ctx.getTransform().a || 1);
    if (theme.scan) scanlines(ctx, scr, theme, L.base);
  }
  ctx.restore();
  if (notch) drawNotch(ctx, scr);
}

function layout(scr, theme) {
  const land = scr.w >= scr.h;
  const base = (land ? Math.min(scr.h * 0.3, scr.w * 0.135) : scr.w * 0.19) * (theme.size || 1);
  const half = (land ? base * 1.22 : scr.w * 0.2) * (theme.spacing || 1);
  const cx = scr.x + scr.w / 2, cy = scr.y + scr.h * (land ? 0.48 : 0.42) + (theme.lift || 0) * base;
  return { scr, land, base, half, cx, cy };
}

// time-driven motion from the pose's motion amplitudes
function motion(f, t, base) {
  const m = { x: 0, y: 0, rot: f.tilt, scale: 1, sy: 1 };
  m.y += -Math.abs(Math.sin(t * 7.5)) * base * 0.13 * f.bounce;
  m.x += Math.sin(t * 30) * base * 0.045 * f.shake; m.y += -Math.abs(Math.sin(t * 15)) * base * 0.05 * f.shake;
  m.scale *= 1 + 0.07 * Math.max(0, Math.sin(t * 7)) * f.pulse;
  m.x += (Math.sin(t * 53) + Math.sin(t * 31.7)) * base * 0.012 * f.tremble;
  m.y += (Math.sin(t * 47.3) + Math.sin(t * 27.1)) * base * 0.009 * f.tremble;
  m.rot += Math.sin(t * 2.2) * 0.13 * f.wobble; m.x += Math.sin(t * 1.6) * base * 0.07 * f.wobble;
  m.sy *= 1 + 0.035 * Math.sin(t * 1.7) * f.breathe; m.y += Math.sin(t * 1.7) * base * 0.025 * f.breathe;
  m.rot += Math.sin(t * 1.3) * 0.05 * f.sway;
  return m;
}

function scene(ctx, L, f, theme, t, blink, look, dpr) {
  const { base, half, cx, cy } = L;
  const m = motion(f, t, base);
  const gx = clamp(f.gx + (look ? look.x : 0), -1, 1), gy = clamp(f.gy + (look ? look.y : 0), -1, 1);
  const ox = gx * base * 0.62, oy = -gy * base * 0.44;
  ctx.save();
  ctx.translate(cx + m.x, cy + m.y); ctx.rotate(m.rot);
  const eyes = [];
  for (const [s, side] of [['L', -1], ['R', 1]]) {
    const e = eyeOf(f, s);
    const persp = 1 + 0.07 * gx * side;
    const w = base * e.w * persp * m.scale;
    const hRaw = base * 1.3 * e.h * persp * m.scale * m.sy;
    const h = Math.max(base * 0.05, hRaw * (1 - 0.94 * blink));
    const x = side * half + ox + e.dx * base, y = oy + e.dy * base;
    eyes.push({ e, side, w, h, hRaw, x, y });
  }
  drawEyes(ctx, eyes, theme, base, t, blink, dpr);
  extras(ctx, eyes, f, theme, base, t);
  ctx.restore();
}

// eyes go through a layer so the lids can cut them and the glow follows the cut shape
function drawEyes(ctx, eyes, theme, base, t, blink, dpr) {
  const span = (Math.abs(eyes[0].x) + Math.abs(eyes[1].x)) / 2 + base * 2.2, vh = base * 2.6;
  const layer = canvasFor('eyes', span * 2 * dpr, vh * 2 * dpr), lc = layer.getContext('2d');
  lc.setTransform(dpr, 0, 0, dpr, span * dpr, vh * dpr);
  for (const E of eyes) eyeShape(lc, E, theme, base, t, blink);
  ctx.save();
  if (theme.glow) { ctx.shadowColor = theme.glowColor || theme.eye; ctx.shadowBlur = base * 0.55 * theme.glow * (ctx.getTransform().a || 1); }
  ctx.drawImage(layer, -span, -vh, span * 2, vh * 2);
  ctx.restore();
}

function eyeFill(c, E, theme, x, y) {
  if (!theme.grad) return theme.eye;
  const r = Math.max(E.w, E.hRaw) * 0.62;
  const g = c.createRadialGradient(x - E.w * 0.08, y - E.hRaw * 0.1, r * 0.05, x, y, r);
  g.addColorStop(0, theme.grad[0]); g.addColorStop(0.55, theme.grad[1]); g.addColorStop(1, theme.grad[2]);
  return g;
}

function eyeShape(c, E, theme, base, t, blink) {
  const { e, side, w, h, x, y } = E;
  const inner = -side;   // +1 when the inner corner is toward +x
  const sp = Math.max(e.heart, e.star, e.spiral, e.arc, e.chev);
  const plain = clamp(1 - sp, 0, 1);
  const x0 = x - w / 2, y0 = y - h / 2;
  if (plain > 0.01) {
    c.save();
    c.globalAlpha = plain;
    const corner = theme.round ? 1 : clamp(e.r * (theme.cornerMul || 1), 0.05, 1);
    c.fillStyle = eyeFill(c, E, theme, x, y);
    rr(c, x0, y0, w, h, Math.min(w, h) / 2 * corner); c.fill();
    if (theme.catch && h > base * 0.3) {
      c.fillStyle = theme.catchColor || 'rgba(255,255,255,.85)';
      const cr = Math.min(w, h) * 0.13;
      c.beginPath(); c.arc(x - w * 0.2, y - h * 0.24, cr, 0, TAU); c.fill();
    }
    c.globalCompositeOperation = 'destination-out'; c.globalAlpha = 1; c.fillStyle = '#000';
    if (e.lid > 0.005) {
      const ly = y0 + h * clamp(e.lid, 0, 1), sl = Math.tan(clamp(e.slope, -0.8, 0.8)) * inner;
      const a = x0 - 4, b = x0 + w + 4;
      c.beginPath(); c.moveTo(a, y0 - h); c.lineTo(b, y0 - h); c.lineTo(b, ly + sl * (b - x)); c.lineTo(a, ly + sl * (a - x)); c.closePath(); c.fill();
    }
    if (e.low > 0.005) {
      const lift = h * clamp(e.low, 0, 1) * 0.95;
      c.beginPath(); c.ellipse(x, y0 + h - lift + h * 0.6, w * 0.85, h * 0.6, 0, 0, TAU); c.fill();
    }
    c.restore();
  }
  const col = theme.grad ? theme.grad[1] : theme.eye;
  const sq = 1 - 0.85 * blink;   // specials squash on a blink too
  if (e.heart > 0.01) {
    c.save(); c.globalAlpha = e.heart; c.fillStyle = eyeFill(c, E, theme, x, y);
    const s = Math.min(w, E.hRaw * 0.9) * (0.75 + 0.25 * e.heart);
    c.translate(x, y); c.scale(1, sq); heart(c, s); c.fill(); c.restore();
  }
  if (e.star > 0.01) {
    c.save(); c.globalAlpha = e.star; c.fillStyle = eyeFill(c, E, theme, x, y);
    const r = Math.min(w, E.hRaw) * 0.62 * (0.8 + 0.2 * e.star);
    c.translate(x, y); c.scale(1, sq); c.rotate(Math.sin(t * 3) * 0.12 * side); star(c, r, r * 0.46); c.fill(); c.restore();
  }
  if (e.spiral > 0.01) {
    c.save(); c.globalAlpha = e.spiral; c.strokeStyle = col; c.lineWidth = Math.max(2, base * 0.09); c.lineCap = 'round';
    const r = Math.min(w, E.hRaw) * 0.5, rot = t * 4 * inner;
    c.beginPath();
    for (let i = 0; i <= 90; i++) { const k = i / 90, a = rot + k * 2.6 * TAU, rr_ = r * k; const px = x + rr_ * Math.cos(a), py = y + rr_ * Math.sin(a) * sq; i ? c.lineTo(px, py) : c.moveTo(px, py); }
    c.stroke(); c.restore();
  }
  if (e.arc > 0.01) {   // closed happy eye: an upside-down U
    c.save(); c.globalAlpha = e.arc; c.strokeStyle = col; c.lineWidth = base * 0.17; c.lineCap = 'round';
    const aw = w * 0.46, ah = base * 0.32;
    c.beginPath(); c.moveTo(x - aw, y + ah * 0.45); c.quadraticCurveTo(x, y - ah * 1.35, x + aw, y + ah * 0.45); c.stroke(); c.restore();
  }
  if (e.chev > 0.01) {  // squeezed shut: > on the left eye, < on the right
    c.save(); c.globalAlpha = e.chev; c.strokeStyle = col; c.lineWidth = base * 0.16; c.lineCap = 'round'; c.lineJoin = 'round';
    const cw = w * 0.34, ch = base * 0.36;
    c.beginPath(); c.moveTo(x - inner * cw, y - ch); c.lineTo(x + inner * cw, y); c.lineTo(x - inner * cw, y + ch); c.stroke(); c.restore();
  }
}

function extras(c, eyes, f, theme, base, t) {
  const [Lft, Rgt] = eyes;
  const ink = theme.grad ? theme.grad[1] : theme.eye;
  const font = (px, w = 700) => `${w} ${Math.round(px)}px ${FONT}`;
  if (f.blush > 0.01) {
    c.save(); c.fillStyle = `rgba(255,105,140,${0.42 * f.blush})`;
    for (const E of eyes) { c.beginPath(); c.ellipse(E.x + E.side * E.w * 0.18, E.y + E.hRaw * 0.58 + base * 0.12, E.w * 0.42, base * 0.12, 0, 0, TAU); c.fill(); }
    c.restore();
  }
  if (f.tear > 0.01) {
    c.save(); c.fillStyle = '#6EC8FF';
    for (const E of eyes) {
      const ph = (t * 0.7 + (E.side > 0 ? 0.45 : 0)) % 1;
      c.globalAlpha = f.tear * (1 - ph * 0.85);
      drop(c, E.x - E.side * E.w * 0.3, E.y + E.h / 2 + base * 0.12 + ph * base * 1.1, base * 0.13);
    }
    c.restore();
  }
  if (f.sweat > 0.01) {
    c.save(); c.fillStyle = '#8ED6FF'; c.globalAlpha = f.sweat;
    drop(c, Rgt.x + Rgt.w * 0.72, Rgt.y - Rgt.hRaw * 0.45 + ((t * 0.35) % 1) * base * 0.35, base * 0.15); c.restore();
  }
  if (f.zzz > 0.01) {
    c.save(); c.fillStyle = ink; c.textAlign = 'center'; c.textBaseline = 'middle';
    for (let i = 0; i < 3; i++) {
      const ph = (t * 0.33 + i / 3) % 1;
      c.globalAlpha = f.zzz * Math.sin(ph * Math.PI);
      c.font = font(base * (0.22 + 0.22 * ph));
      c.fillText('z', Rgt.x + Rgt.w * 0.7 + ph * base * 0.7, Rgt.y - Rgt.hRaw * 0.35 - ph * base * 1.0);
    }
    c.restore();
  }
  if (f.q > 0.01) {
    c.save(); c.fillStyle = ink; c.globalAlpha = f.q; c.textAlign = 'center'; c.textBaseline = 'middle'; c.font = font(base * 0.8, 800);
    c.translate(Rgt.x + Rgt.w * 0.95, Rgt.y - Rgt.hRaw * 0.55 + Math.sin(t * 3) * base * 0.05); c.rotate(0.18); c.fillText('?', 0, 0); c.restore();
  }
  if (f.anger > 0.01) {
    c.save(); c.strokeStyle = '#FF4D3D'; c.lineWidth = base * 0.07; c.lineCap = 'round'; c.globalAlpha = f.anger;
    const s = base * 0.2 * (1 + 0.12 * Math.max(0, Math.sin(t * 9)));
    c.translate(Rgt.x + Rgt.w * 0.85, Rgt.y - Rgt.hRaw * 0.62);
    for (let k = 0; k < 4; k++) { c.rotate(Math.PI / 2); c.beginPath(); c.moveTo(s * 0.35, -s); c.quadraticCurveTo(s * 0.35, -s * 0.35, s, -s * 0.35); c.stroke(); }
    c.restore();
  }
  if (f.sparkle > 0.01) {
    c.save(); c.fillStyle = ink;
    const pts = [[Lft.x - Lft.w * 0.85, Lft.y - Lft.hRaw * 0.55, 0], [Rgt.x + Rgt.w * 0.9, Rgt.y - Rgt.hRaw * 0.5, 1.7], [Rgt.x + Rgt.w * 0.75, Rgt.y + Rgt.hRaw * 0.45, 3.1]];
    for (const [px, py, ph] of pts) {
      const k = 0.5 + 0.5 * Math.sin(t * 5 + ph);
      c.globalAlpha = f.sparkle * (0.35 + 0.65 * k);
      c.save(); c.translate(px, py); star(c, base * 0.13 * (0.6 + 0.4 * k), base * 0.035, 4); c.fill(); c.restore();
    }
    c.restore();
  }
  if (f.dots > 0.01) {
    c.save(); c.fillStyle = ink;
    for (let i = 0; i < 3; i++) {
      const k = 0.5 + 0.5 * Math.sin(t * 4 - i * 0.9);
      c.globalAlpha = f.dots * (0.25 + 0.75 * k);
      c.beginPath(); c.arc(Rgt.x + Rgt.w * 0.55 + i * base * 0.26, Rgt.y - Rgt.hRaw * 0.62 - i * base * 0.16, base * 0.06 * (0.8 + 0.3 * k), 0, TAU); c.fill();
    }
    c.restore();
  }
  if (f.ring > 0.01) {
    c.save(); c.strokeStyle = '#FF6A2B'; c.globalAlpha = f.ring; c.lineWidth = Math.max(2, base * 0.045);
    const r = base * 0.15 * (1 + 0.3 * (0.5 + 0.5 * Math.sin(t * 6)));
    c.beginPath(); c.arc((Lft.x + Rgt.x) / 2, Math.max(Lft.y + Lft.hRaw / 2, Rgt.y + Rgt.hRaw / 2) + base * 0.42, r, 0, TAU); c.stroke(); c.restore();
  }
}

// ---- post effects
function pixelize(ctx, scr, full, theme, base) {
  const cell = Math.max(4, Math.round(base / 6.5));
  const cols = Math.ceil(scr.w / cell), rows = Math.ceil(scr.h / cell);
  const small = canvasFor('small', cols, rows), sc = small.getContext('2d', { willReadFrequently: true });
  sc.imageSmoothingEnabled = true; sc.imageSmoothingQuality = 'high';
  sc.drawImage(full, 0, 0, cols, rows);
  const d = sc.getImageData(0, 0, cols, rows).data;
  ctx.fillStyle = theme.bg; ctx.fillRect(scr.x, scr.y, scr.w, scr.h);
  const dot = cell * 0.8, off = (cell - dot) / 2, rad = dot * 0.22;
  ctx.fillStyle = theme.unlit || '#111';
  ctx.beginPath();
  for (let j = 0; j < rows; j++) for (let i = 0; i < cols; i++) ctx.rect(scr.x + i * cell + off, scr.y + j * cell + off, dot, dot);
  ctx.fill();
  for (let j = 0; j < rows; j++) for (let i = 0; i < cols; i++) {
    const k = (j * cols + i) * 4, r = d[k], g = d[k + 1], b = d[k + 2];
    const lum = Math.max(r, g, b);
    if (lum < 70) continue;
    const s = 255 / lum;   // full-brightness LEDs: keep the hue, drop the anti-aliasing
    ctx.fillStyle = `rgb(${Math.min(255, r * s) | 0},${Math.min(255, g * s) | 0},${Math.min(255, b * s) | 0})`;
    ctx.beginPath(); rr(ctx, scr.x + i * cell + off, scr.y + j * cell + off, dot, dot, rad); ctx.fill();
  }
}

function scanlines(ctx, scr, theme, base) {
  const step = Math.max(3, base / 14), th = step * 0.42;
  ctx.save(); ctx.fillStyle = theme.bg; ctx.globalAlpha = 0.9;
  ctx.beginPath();
  for (let y = scr.y; y < scr.y + scr.h; y += step) ctx.rect(scr.x, y, scr.w, th);
  ctx.fill(); ctx.restore();
}

// ---- shapes
export function rr(c, x, y, w, h, r) {
  r = Math.max(0, Math.min(r, w / 2, h / 2));
  c.beginPath(); c.moveTo(x + r, y); c.arcTo(x + w, y, x + w, y + h, r); c.arcTo(x + w, y + h, x, y + h, r);
  c.arcTo(x, y + h, x, y, r); c.arcTo(x, y, x + w, y, r); c.closePath();
}
function heart(c, s) {
  const x = -s / 2, y = -s / 2;
  c.beginPath();
  c.moveTo(0, y + s * 0.95);
  c.bezierCurveTo(-s * 0.1, y + s * 0.82, x, y + s * 0.6, x, y + s * 0.32);
  c.arc(x + s * 0.25, y + s * 0.3, s * 0.25, Math.PI * 175 / 180, Math.PI * 355 / 180);
  c.arc(x + s * 0.75, y + s * 0.3, s * 0.25, Math.PI * 185 / 180, Math.PI * 5 / 180);
  c.bezierCurveTo(x + s, y + s * 0.6, s * 0.1, y + s * 0.82, 0, y + s * 0.95);
  c.closePath();
}
function star(c, R, r, n = 5) {
  c.beginPath();
  for (let i = 0; i < n * 2; i++) { const a = -Math.PI / 2 + i * Math.PI / n, k = i % 2 ? r : R; i ? c.lineTo(k * Math.cos(a), k * Math.sin(a)) : c.moveTo(k * Math.cos(a), k * Math.sin(a)); }
  c.closePath();
}
function drop(c, x, y, s) {
  c.beginPath(); c.moveTo(x, y - s * 1.3);
  c.bezierCurveTo(x + s * 0.2, y - s * 0.6, x + s, y - s * 0.1, x + s, y + s * 0.35);
  c.arc(x, y + s * 0.35, s, 0, Math.PI);
  c.bezierCurveTo(x - s, y - s * 0.1, x - s * 0.2, y - s * 0.6, x, y - s * 1.3);
  c.closePath(); c.fill();
}
