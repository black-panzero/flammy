// Live instruments: side-view pitch instrument (Flamy's silhouette), top-down odometry, wheel bars.
import { onFrame, fitCanvas, token } from '../frame.js';
import { tele } from '../model.js';
import { store } from '../store.js';
import { FLAMY } from '../data/flamy.js';

const D2R = Math.PI / 180;
const param = (n, d) => { const p = store.get('params'); return p && n in p ? p[n] : d; };

function themeKey() { return document.documentElement.dataset.themeResolved || ''; }

// ---------------------------------------------------------------- pitch instrument
export function pitchInstrument(canvas, { compact = false } = {}) {
  let shown = 0, lastT = performance.now(), wheelAngle = 0, lastV = -1, lastW = 0, lastTheme = '';
  const off = onFrame((t) => {
    if (!canvas.isConnected || canvas.offsetParent === null) return;
    const s = tele.latest;
    const dt = Math.min(0.05, (t - lastT) / 1000); lastT = t;
    const r = canvas.getBoundingClientRect();
    if (s && tele.version === lastV && r.width === lastW && themeKey() === lastTheme && Math.abs(shown - s.pitch_deg) < 0.01) return;
    lastV = tele.version; lastW = r.width; lastTheme = themeKey();
    const f = fitCanvas(canvas); if (!f) return;
    const { ctx, w, h } = f;
    ctx.clearRect(0, 0, w, h);
    const pitch = s ? s.pitch_deg : 0;
    // display smoothing at the frame rate: telemetry is 30 Hz, the screen 60–120 Hz
    shown += (pitch - shown) * Math.min(1, dt * 22);
    const v = s ? ((s.v_left + s.v_right) / 2) / 1000 : 0;
    const wheelR = (FLAMY.physical.wheel_diameter / 2) / 1000;
    wheelAngle += (v / wheelR) * dt;

    let groundY = h - (compact ? 22 : 34);
    // px per metre: fit the protractor (r = 0.38 m around the axle) plus its labels in both axes
    const scale = Math.max(40, Math.min((groundY - 30) / 0.425, (w / 2 - 44) / 0.33));
    // centre the composition vertically when the tile is tall
    groundY = Math.min(groundY, h / 2 + (0.425 * scale + 22) / 2 + 12);
    const ax = w / 2, ay = groundY - FLAMY.physical.axle_height / 1000 * scale;
    const ink = token('--text'), line = token('--line-2'), faint = token('--text-3');

    // ground
    ctx.strokeStyle = line; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(16, groundY + 0.5); ctx.lineTo(w - 16, groundY + 0.5); ctx.stroke();
    // ground hatches move with the wheel so travel reads at a glance
    ctx.strokeStyle = token('--line');
    const hatch = 18, phase = ((wheelAngle * wheelR * scale) % hatch + hatch) % hatch;
    for (let x = 16 - phase; x < w - 16; x += hatch) {
      if (x < 16) continue;
      ctx.beginPath(); ctx.moveTo(x, groundY + 4); ctx.lineTo(x - 5, groundY + 10); ctx.stroke();
    }

    // protractor arc around the axle
    const R = 0.38 * scale;
    const fall = param('fall_angle_deg', 40), tilt = param('max_tilt_deg', 8);
    ctx.lineWidth = 1;
    // max-lean band
    ctx.strokeStyle = token('--surface-3'); ctx.lineWidth = 6;
    ctx.beginPath(); ctx.arc(ax, ay, R, -Math.PI / 2 - tilt * D2R, -Math.PI / 2 + tilt * D2R); ctx.stroke();
    ctx.lineWidth = 1; ctx.strokeStyle = line;
    ctx.beginPath(); ctx.arc(ax, ay, R, -Math.PI / 2 - 60 * D2R, -Math.PI / 2 + 60 * D2R); ctx.stroke();
    ctx.font = `10px ${token('--mono')}`; ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
    for (let a = -60; a <= 60; a += 5) {
      const ang = -Math.PI / 2 + a * D2R, major = a % 10 === 0;
      const r0 = R - (major ? 7 : 4);
      ctx.strokeStyle = major ? token('--text-3') : line;
      ctx.beginPath(); ctx.moveTo(ax + Math.cos(ang) * r0, ay + Math.sin(ang) * r0); ctx.lineTo(ax + Math.cos(ang) * R, ay + Math.sin(ang) * R); ctx.stroke();
      if (major && a % 20 === 0 && !compact) {
        ctx.fillStyle = faint;
        if (a !== 0) ctx.fillText(Math.abs(a) + '°', ax + Math.cos(ang) * (R + 14), ay + Math.sin(ang) * (R + 14));
      }
    }
    // fall limits
    ctx.strokeStyle = token('--danger'); ctx.lineWidth = 1.5;
    for (const sg of [-1, 1]) {
      const ang = -Math.PI / 2 + sg * fall * D2R;
      ctx.beginPath(); ctx.moveTo(ax + Math.cos(ang) * (R - 10), ay + Math.sin(ang) * (R - 10)); ctx.lineTo(ax + Math.cos(ang) * (R + 4), ay + Math.sin(ang) * (R + 4)); ctx.stroke();
    }
    // target marker
    if (s) {
      const ang = -Math.PI / 2 + (s._target || 0) * D2R;
      ctx.fillStyle = token('--ember');
      ctx.save(); ctx.translate(ax + Math.cos(ang) * (R + 3), ay + Math.sin(ang) * (R + 3)); ctx.rotate(ang + Math.PI / 2);
      ctx.beginPath(); ctx.moveTo(0, 0); ctx.lineTo(-4.5, -7); ctx.lineTo(4.5, -7); ctx.closePath(); ctx.fill(); ctx.restore();
    }

    // Flamy, side view, facing right. + pitch = top forward = clockwise on screen.
    const mm = scale / 1000;
    ctx.save();
    ctx.translate(ax, ay); ctx.rotate(shown * D2R);
    const P = FLAMY.physical;
    // body (electronics + battery tower)
    const bodyW = P.body_depth * mm, bodyTop = 182 * mm;
    ctx.fillStyle = ink;
    ctx.beginPath(); ctx.roundRect(-bodyW / 2, -bodyTop, bodyW, bodyTop + 14 * mm, 9 * mm); ctx.fill();
    // battery seam
    ctx.strokeStyle = token('--bg'); ctx.globalAlpha = 0.18; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(-bodyW / 2 + 6 * mm, -110 * mm); ctx.lineTo(bodyW / 2 - 6 * mm, -110 * mm); ctx.stroke();
    ctx.globalAlpha = 1;
    // phone mount + phone (portrait, seen edge-on)
    ctx.fillStyle = ink;
    ctx.fillRect(-14 * mm, -196 * mm, 28 * mm, 16 * mm);
    const phH = 146.7 * mm, phT = 9 * mm;
    ctx.beginPath(); ctx.roundRect(-phT / 2, -P.phone_mount_height * mm - phH / 2, phT, phH, 3 * mm); ctx.fill();
    // the face side (front, +x): a warm sliver, Flamy's eyes are on this side
    ctx.fillStyle = token('--ember');
    ctx.fillRect(phT / 2 - 1.2, -P.phone_mount_height * mm - 22 * mm, 1.6, 30 * mm);
    ctx.restore();
    // wheel (drawn unrotated by pitch: it stays on the ground)
    const wr = P.wheel_diameter / 2 * mm;
    ctx.fillStyle = token('--surface'); ctx.strokeStyle = ink; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(ax, ay, wr - 1, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
    ctx.lineWidth = 1.5;
    for (let i = 0; i < 3; i++) {
      const a = wheelAngle + i * (Math.PI * 2 / 3);
      ctx.beginPath(); ctx.moveTo(ax + Math.cos(a) * wr * 0.28, ay + Math.sin(a) * wr * 0.28); ctx.lineTo(ax + Math.cos(a) * wr * 0.78, ay + Math.sin(a) * wr * 0.78); ctx.stroke();
    }
    ctx.fillStyle = ink; ctx.beginPath(); ctx.arc(ax, ay, wr * 0.18, 0, Math.PI * 2); ctx.fill();

    if (!compact) {
      ctx.fillStyle = faint; ctx.font = `11px ${token('--font')}`; ctx.textAlign = 'right';
      ctx.fillText('front →', w - 16, groundY + 18);
      ctx.textAlign = 'left'; ctx.fillText('fall ' + fall.toFixed(0) + '°', 16, groundY + 18);
    }
  });
  return off;
}

// ---------------------------------------------------------------- odometry (top down)
export function odometryView(canvas) {
  let cx = 0, cy = 0, span = 3, lastV = -1, lastW = 0, lastTheme = '', lastT = 0;
  return onFrame((t) => {
    // time-based easing so the camera converges regardless of frame rate
    const ease = 1 - Math.exp(-Math.min(1, (t - (lastT || t)) / 1000) * 5); lastT = t;
    if (!canvas.isConnected || canvas.offsetParent === null) return;
    const r = canvas.getBoundingClientRect();
    if (tele.version === lastV && r.width === lastW && themeKey() === lastTheme) return;
    lastV = tele.version; lastW = r.width; lastTheme = themeKey();
    const f = fitCanvas(canvas); if (!f) return;
    const { ctx, w, h } = f;
    ctx.clearRect(0, 0, w, h);
    const s = tele.latest;
    const X = tele.trailX, Y = tele.trailY;
    const rx = s ? s.x_mm / 1000 : 0, ry = s ? s.y_mm / 1000 : 0;
    // fit: keep the robot and recent trail in view; ease the camera
    let minx = rx, maxx = rx, miny = ry, maxy = ry;
    const from = Math.max(0, X.length - 600);
    for (let i = from; i < X.length; i++) { const x = X[i] / 1000, y = Y[i] / 1000; if (x < minx) minx = x; if (x > maxx) maxx = x; if (y < miny) miny = y; if (y > maxy) maxy = y; }
    const places = store.get('places') || [];
    const want = Math.max(2.4, (maxx - minx) * 1.35, (maxy - miny) * 1.35 * (w / h));
    const tx = (minx + maxx) / 2, ty = (miny + maxy) / 2;
    span += (want - span) * ease; cx += (tx - cx) * ease; cy += (ty - cy) * ease;
    // never let the robot leave the view, whatever the frame rate
    const halfW = span * 0.42, halfH = span * (h / w) * 0.42;
    if (Math.abs(rx - cx) > halfW || Math.abs(ry - cy) > halfH) { span = Math.max(span, want); cx = tx; cy = ty; }
    const k = w / span; // px per metre
    // world: +x forward/east to the right, +y left/north up
    const SX = x => w / 2 + (x - cx) * k, SY = y => h / 2 - (y - cy) * k;
    // grid every 0.5 m
    ctx.strokeStyle = token('--plot-grid'); ctx.lineWidth = 1;
    const g = span > 6 ? 1 : 0.5;
    for (let gx = Math.floor((cx - span) / g) * g; gx < cx + span; gx += g) { const x = Math.round(SX(gx)) + 0.5; ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, h); ctx.stroke(); }
    for (let gy = Math.floor((cy - span) / g) * g; gy < cy + span; gy += g) { const y = Math.round(SY(gy)) + 0.5; ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(w, y); ctx.stroke(); }
    // origin
    ctx.strokeStyle = token('--line-2');
    ctx.beginPath(); ctx.moveTo(SX(0) - 5, SY(0)); ctx.lineTo(SX(0) + 5, SY(0)); ctx.moveTo(SX(0), SY(0) - 5); ctx.lineTo(SX(0), SY(0) + 5); ctx.stroke();
    // places
    ctx.font = `11px ${token('--font')}`; ctx.textBaseline = 'middle';
    for (const p of places) {
      const px = SX(p.x), py = SY(p.y);
      if (px < -40 || px > w + 40 || py < -20 || py > h + 20) continue;
      ctx.strokeStyle = token('--text-2'); ctx.lineWidth = 1.25;
      ctx.beginPath(); ctx.arc(px, py, 4, 0, Math.PI * 2); ctx.stroke();
      ctx.fillStyle = token('--text-2'); ctx.textAlign = px > w - 90 ? 'right' : 'left';
      ctx.fillText(p.name, px + (px > w - 90 ? -9 : 9), py);
    }
    // trail, fading with age
    if (X.length > 1) {
      ctx.lineWidth = 1.5; ctx.lineJoin = 'round'; ctx.lineCap = 'round';
      const segs = 6, per = Math.ceil(X.length / segs);
      for (let sgi = 0; sgi < segs; sgi++) {
        const a = sgi * per, b = Math.min(X.length - 1, (sgi + 1) * per);
        if (b <= a) continue;
        ctx.globalAlpha = 0.2 + 0.8 * ((sgi + 1) / segs);
        ctx.strokeStyle = token('--text-2');
        ctx.beginPath(); ctx.moveTo(SX(X[a] / 1000), SY(Y[a] / 1000));
        for (let i = a + 1; i <= b; i++) ctx.lineTo(SX(X[i] / 1000), SY(Y[i] / 1000));
        if (sgi === segs - 1) ctx.lineTo(SX(rx), SY(ry));
        ctx.stroke();
      }
      ctx.globalAlpha = 1;
    }
    // robot: track-width capsule with heading tick
    if (s) {
      const hd = s.heading_deg * D2R, px = SX(rx), py = SY(ry);
      ctx.save(); ctx.translate(px, py); ctx.rotate(-hd);
      const tw = Math.max(10, 0.176 * k), bd = Math.max(6, 0.07 * k);
      ctx.fillStyle = token('--text');
      ctx.beginPath(); ctx.roundRect(-bd / 2, -tw / 2, bd, tw, 3); ctx.fill();
      ctx.strokeStyle = token('--ember'); ctx.lineWidth = 2;
      ctx.beginPath(); ctx.moveTo(bd / 2 + 2, 0); ctx.lineTo(bd / 2 + 12, 0); ctx.stroke();
      ctx.restore();
    }
    // scale bar
    const barM = span > 6 ? 1 : 0.5;
    ctx.strokeStyle = token('--text-3'); ctx.lineWidth = 1;
    const bx = 14, bx2 = 14 + barM * k, by = h - 14;
    ctx.beginPath(); ctx.moveTo(bx, by - 3); ctx.lineTo(bx, by); ctx.lineTo(bx2, by); ctx.lineTo(bx2, by - 3); ctx.stroke();
    ctx.fillStyle = token('--text-3'); ctx.textAlign = 'left'; ctx.font = `10px ${token('--mono')}`;
    ctx.fillText(barM === 1 ? '1 m' : '50 cm', bx, by - 10);
  });
}

// ---------------------------------------------------------------- wheel bars
export function wheelBars(canvas) {
  let lastV = -1, lastW = 0, lastTheme = '';
  const shown = { l: 0, r: 0 };
  return onFrame(() => {
    if (!canvas.isConnected || canvas.offsetParent === null) return;
    const r = canvas.getBoundingClientRect();
    const s = tele.latest;
    const settled = s && Math.abs(shown.l - s.v_left) < 0.5 && Math.abs(shown.r - s.v_right) < 0.5;
    if (tele.version === lastV && r.width === lastW && themeKey() === lastTheme && settled) return;
    lastV = tele.version; lastW = r.width; lastTheme = themeKey();
    const f = fitCanvas(canvas); if (!f) return;
    const { ctx, w, h } = f;
    ctx.clearRect(0, 0, w, h);
    const max = param('max_speed_mm_s', 600);
    if (s) { shown.l += (s.v_left - shown.l) * 0.35; shown.r += (s.v_right - shown.r) * 0.35; }
    const track = param('track_mm', 176);
    const cmdV = s ? s.cmd_v : 0, dv = s ? (s.cmd_w / 1000) * track / 2 : 0;
    const cmds = { l: cmdV - dv, r: cmdV + dv };
    const mid = h / 2, half = h / 2 - 6, bw = Math.min(28, w * 0.18);
    const cols = { l: w * 0.3, r: w * 0.7 };
    for (const side of ['l', 'r']) {
      const x = cols[side] - bw / 2;
      ctx.fillStyle = token('--surface-2');
      ctx.beginPath(); ctx.roundRect(x, 6, bw, h - 12, 6); ctx.fill();
      const val = Math.max(-max, Math.min(max, shown[side]));
      const len = (val / max) * half;
      ctx.fillStyle = token('--text');
      ctx.beginPath();
      if (len >= 0) ctx.roundRect(x + 3, mid - len, bw - 6, Math.max(1, len), 3);
      else ctx.roundRect(x + 3, mid, bw - 6, Math.max(1, -len), 3);
      ctx.fill();
      // command tick
      const cy = mid - (Math.max(-max, Math.min(max, cmds[side])) / max) * half;
      ctx.strokeStyle = token('--ember'); ctx.lineWidth = 2;
      ctx.beginPath(); ctx.moveTo(x - 4, cy); ctx.lineTo(x + bw + 4, cy); ctx.stroke();
    }
    ctx.strokeStyle = token('--line-2'); ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(8, Math.round(mid) + 0.5); ctx.lineTo(w - 8, Math.round(mid) + 0.5); ctx.stroke();
  });
}
