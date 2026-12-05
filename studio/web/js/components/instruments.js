// Shared live instruments: top-down odometry and wheel bars. Robot-specific drawings are plugins
// (robots/<id>/ui/instrument.js).
import { onFrame, fitCanvas, token } from '../frame.js';
import { tele, odo } from '../model.js';
import { store } from '../store.js';
import { descriptor } from '../workspace.js';

const D2R = Math.PI / 180;
/** A parking tail / kickstand at the back (the Flamys): drawn so the back of the robot is unmistakable. */
export const hasTail = () => (descriptor()?.physical?.stand_pivot?.[0] ?? 0) < 0;   // stand pivot behind the axle
const param = (n, d) => { const p = store.get('params'); return p && n in p ? p[n] : d; };

function themeKey() { return document.documentElement.dataset.themeResolved || ''; }

// ---------------------------------------------------------------- the robot seen from above
/** Draws the robot at the origin of `ctx`, facing +x (call after translate + rotate(-heading)).
 *  The FRONT carries the arrowhead; the parking tail trails behind at the BACK; the wheels sit on the sides.
 *  k = px per metre, trackM = wheel centre to centre, tail = the robot has a tail / kickstand at the back. */
export function drawRobotTop(ctx, k, trackM = 0.15, { tail = true } = {}) {
  const tw = Math.max(18, trackM * k), body = Math.max(11, 0.085 * k), wl = Math.max(9, 0.1 * k), wt = Math.max(3.5, 0.022 * k);
  const ink = token('--text'), ember = token('--ember'), halo = token('--surface');
  ctx.lineJoin = 'round'; ctx.lineCap = 'round';
  if (tail) {                                  // behind the body, thin and grey: it cannot be read as the nose
    const tl = Math.max(9, 0.075 * k);
    ctx.strokeStyle = halo; ctx.lineWidth = 5; ctx.beginPath(); ctx.moveTo(-body / 2, 0); ctx.lineTo(-body / 2 - tl, 0); ctx.stroke();
    ctx.strokeStyle = token('--text-3'); ctx.lineWidth = 2.5; ctx.beginPath(); ctx.moveTo(-body / 2, 0); ctx.lineTo(-body / 2 - tl, 0); ctx.stroke();
    ctx.fillStyle = token('--text-3'); ctx.beginPath(); ctx.arc(-body / 2 - tl, 0, 2.5, 0, Math.PI * 2); ctx.fill();
  }
  ctx.fillStyle = ink; ctx.strokeStyle = halo; ctx.lineWidth = 2;
  ctx.beginPath(); ctx.roundRect(-body / 2, -tw / 2 + wt / 2, body, tw - wt, 4); ctx.fill(); ctx.stroke();
  for (const sy of [-1, 1]) { ctx.beginPath(); ctx.roundRect(-wl / 2, sy * tw / 2 - wt / 2, wl, wt, wt / 2); ctx.fill(); ctx.stroke(); }
  // nose: a solid arrowhead on the front face, pointing the way it drives forward
  const a = Math.max(8, body * 0.75);
  ctx.fillStyle = ember; ctx.strokeStyle = halo; ctx.lineWidth = 1.5;
  ctx.beginPath(); ctx.moveTo(body / 2 + a, 0); ctx.lineTo(body / 2 - 1, -a * 0.62); ctx.lineTo(body / 2 - 1, a * 0.62); ctx.closePath(); ctx.fill(); ctx.stroke();
}

// ---------------------------------------------------------------- odometry (top down)
export function odometryView(canvas) {
  let cx = 0, cy = 0, span = 3, lastV = -1, lastW = 0, lastTheme = '', lastT = 0, lastO = -1, lastR = '';
  return onFrame((t) => {
    // time-based easing so the camera converges regardless of frame rate
    const ease = 1 - Math.exp(-Math.min(1, (t - (lastT || t)) / 1000) * 5); lastT = t;
    if (!canvas.isConnected || canvas.offsetParent === null) return;
    const r = canvas.getBoundingClientRect();
    // the path being followed (a mission from the Missions map), else the path drawn there
    const rid = store.get('robotId');
    const run = (store.get('missions') || []).find(m => (m.robot || rid) === rid && m.path && (m.status === 'running' || m.status === 'queued'));
    const draft = store.get('pathPlan');
    const route = run ? run.path : draft?.ok && (!draft.robot || draft.robot === rid) ? draft : null;
    const rk = route ? `${run ? run.id : draft.req}|${route.leg ?? ''}` : '';
    if (tele.version === lastV && odo.version === lastO && rk === lastR && r.width === lastW && themeKey() === lastTheme) return;
    lastV = tele.version; lastO = odo.version; lastR = rk; lastW = r.width; lastTheme = themeKey();
    const f = fitCanvas(canvas); if (!f) return;
    const { ctx, w, h } = f;
    ctx.clearRect(0, 0, w, h);
    const s = tele.latest;
    // Studio's calibrated odometry (`odom`: pose + the line driven, metres) when it is there, else the raw trail.
    // No encoders (s.speed_est): the distance is the commanded one, so that line is drawn dashed (an estimate).
    const o = odo.latest, est = !!(s && s.speed_est);
    const X = o ? odo.track.map(p => p[0] * 1000) : tele.trailX, Y = o ? odo.track.map(p => p[1] * 1000) : tele.trailY;
    const rx = o ? o.x : s && !est ? s.x_mm / 1000 : 0, ry = o ? o.y : s && !est ? s.y_mm / 1000 : 0;
    // fit: keep the robot and recent trail in view; ease the camera
    let minx = rx, maxx = rx, miny = ry, maxy = ry;
    const from = Math.max(0, X.length - 600);
    for (let i = from; i < X.length; i++) { const x = X[i] / 1000, y = Y[i] / 1000; if (x < minx) minx = x; if (x > maxx) maxx = x; if (y < miny) miny = y; if (y > maxy) maxy = y; }
    for (const q of route?.route || []) { if (q[0] < minx) minx = q[0]; if (q[0] > maxx) maxx = q[0]; if (q[1] < miny) miny = q[1]; if (q[1] > maxy) maxy = q[1]; }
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
    // the path: legs still to drive dashed, legs done faint, waypoints as dots
    if (route?.legs?.length) {
      ctx.lineWidth = 2; ctx.lineCap = 'round'; ctx.strokeStyle = token('--ember');
      route.legs.forEach((lg, i) => {
        const done = run && i < run.path.leg, now = run && i === run.path.leg;
        ctx.globalAlpha = done ? 0.3 : 1; ctx.setLineDash(done || now ? [] : [6, 5]);
        ctx.beginPath(); ctx.moveTo(SX(lg.from[0]), SY(lg.from[1])); ctx.lineTo(SX(lg.to[0]), SY(lg.to[1])); ctx.stroke();
      });
      ctx.setLineDash([]); ctx.globalAlpha = 1; ctx.fillStyle = token('--ember');
      for (const wp of route.waypoints || []) { ctx.beginPath(); ctx.arc(SX(wp[0]), SY(wp[1]), 3.5, 0, Math.PI * 2); ctx.fill(); }
    }
    // trail, fading with age
    if (X.length > 1) {
      ctx.lineWidth = 1.5; ctx.lineJoin = 'round'; ctx.lineCap = 'round';
      ctx.setLineDash(est ? [4, 4] : []);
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
      ctx.globalAlpha = 1; ctx.setLineDash([]);
    }
    // robot: track-width capsule with heading tick
    if (s) {
      const hd = (o ? o.heading_deg : s.heading_deg) * D2R, px = SX(rx), py = SY(ry);
      ctx.save(); ctx.translate(px, py); ctx.rotate(-hd);
      drawRobotTop(ctx, k, (o?.track_mm || 150) / 1000, { tail: hasTail() });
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
