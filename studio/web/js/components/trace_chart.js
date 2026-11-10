// Live strip chart of any STATE fields (Tune page, W4). Series are field names from the descriptor's
// `tune.charts` ([{title, series: [field]}]); a few derived names are understood:
//   v                 mean of v_left / v_right
//   target_pitch_deg  falls back to the balance target Studio estimates (model.js `_target`)
// Each chart keeps its own ring buffers, fed from `state` messages while its workspace is active.
import { onFrame, fitCanvas, token } from '../frame.js';

const N = 900; // 30 s at 30 Hz

class Ring {
  constructor() { this.a = new Float32Array(N); this.i = 0; this.len = 0; }
  push(v) { this.a[this.i] = v; this.i = (this.i + 1) % N; if (this.len < N) this.len++; }
  at(k) { return this.a[(this.i - this.len + k + N) % N]; }
}

export function fieldValue(s, key) {
  if (key === 'v') return s.v_left != null && s.v_right != null ? (s.v_left + s.v_right) / 2 : s.v ?? NaN;
  if (key === 'target_pitch_deg') return s.target_pitch_deg ?? s._target ?? NaN;
  const v = s[key];
  return typeof v === 'number' ? v : NaN;
}

const LABEL = { pitch_deg: 'pitch', roll_deg: 'roll', roll: 'roll', vbat_mv: 'battery', accel_trust: 'accel trust', target_pitch_deg: 'target', v_left: 'left', v_right: 'right', cmd_v: 'command', v: 'measured', cmd_w: 'turn cmd', yaw_rate_dps: 'yaw rate', loop_us: 'loop', cmd_vy: 'strafe cmd', pitch_rate_dps: 'pitch rate' };
export const seriesLabel = (k) => LABEL[k] || k.replace(/_(deg|dps|mm_s|mm|us|ms)$/, '').replace(/_/g, ' ');
export function unitOf(keys) {
  const k = keys.find(x => !/^cmd_|^target_/.test(x)) || keys[0] || '';
  if (/_deg$/.test(k)) return '°';
  if (/_dps$/.test(k)) return '°/s';
  if (/^v(_left|_right)?$|_mm_s$|^cmd_v/.test(k)) return 'mm/s';
  if (/_us$/.test(k)) return 'µs';
  return '';
}
/** Manifest chart units ("deg", "deg/s", "mm/s", "mV") as shown. */
export const normUnit = (u) => ({ deg: '°', 'deg/s': '°/s', dps: '°/s', us: 'µs' })[u] ?? u;
const isRef = (k) => /^cmd_|^target_/.test(k);

/** Colours: measured series ink, then green, then quiet grey; command/target series ember, dashed. */
export function styleSeries(keys) {
  const meas = ['--plot-1', '--plot-3', '--text-3'];
  let mi = 0;
  return keys.map(k => isRef(k) ? { key: k, color: '--plot-2', dash: [4, 3], label: seriesLabel(k) } : { key: k, color: meas[Math.min(mi++, meas.length - 1)], label: seriesLabel(k) });
}

function niceStep(range, target = 4) {
  const raw = range / target, p = 10 ** Math.floor(Math.log10(raw || 1)), n = raw / p;
  return (n < 1.5 ? 1 : n < 3 ? 2 : n < 7 ? 5 : 10) * p;
}

export class TraceChart {
  constructor(canvas, keys, { window = 10, unit = null } = {}) {
    this.c = canvas; this.keys = keys; this.series = styleSeries(keys);
    this.unit = unit != null && unit !== '' ? normUnit(unit) : unitOf(keys);
    const base = this.unit === '°' ? 3 : this.unit === 'mm/s' ? 100 : this.unit === '°/s' ? 30 : 0;
    this.sym = !!base;
    this.lo = base ? -base : 0; this.hi = base || 1; this.base = base;
    this.window = window;
    this.t = new Ring(); this.rings = keys.map(() => new Ring());
    this.dirty = true; this.lastW = 0; this.lastTheme = '';
    this.seen = keys.map(() => false);
    this.off = onFrame(() => this.draw());
  }
  destroy() { this.off(); }
  push(t, s) {
    this.t.push(t);
    this.keys.forEach((k, i) => { const v = fieldValue(s, k); if (Number.isFinite(v)) this.seen[i] = true; this.rings[i].push(v); });
    this.dirty = true;
  }
  clear() { this.t = new Ring(); this.rings = this.keys.map(() => new Ring()); this.dirty = true; }
  latest(i = 0) { const r = this.rings[i]; return r.len ? r.at(r.len - 1) : NaN; }
  draw() {
    if (!this.c.isConnected || this.c.offsetParent === null) return;
    const theme = document.documentElement.dataset.themeResolved || '';
    const r = this.c.getBoundingClientRect();
    if (!this.dirty && r.width === this.lastW && theme === this.lastTheme) return;
    this.dirty = false; this.lastW = r.width; this.lastTheme = theme;
    const f = fitCanvas(this.c); if (!f) return;
    const { ctx, w, h } = f;
    const T = this.t, n = T.len;
    ctx.clearRect(0, 0, w, h);
    const padR = 8, padT = 8, padB = 8;
    let padL = 36, pw = 0;
    const ph = h - padT - padB;
    const tNow = n ? T.at(n - 1) : 0, t0 = tNow - this.window;
    let k0 = n - 1;
    while (k0 > 0 && T.at(k0 - 1) >= t0) k0--;
    if (n) {
      let lo = Infinity, hi = -Infinity;
      for (const rg of this.rings) for (let k = k0; k < n; k++) { const v = rg.at(k); if (Number.isFinite(v)) { if (v < lo) lo = v; if (v > hi) hi = v; } }
      if (!Number.isFinite(lo)) { lo = this.base ? -this.base : 0; hi = this.base || 1; }
      if (this.base) { lo = Math.min(lo, -this.base); hi = Math.max(hi, this.base); }
      if (this.sym) { const m = Math.max(Math.abs(lo), Math.abs(hi)); lo = -m; hi = m; }
      // a minimum span, so a steady signal (battery mV) doesn't magnify noise into a staircase
      const minSpan = Math.max(this.unit === 'mV' ? 400 : 0, Math.abs((hi + lo) / 2) * 0.02, 1e-6);
      if (hi - lo < minSpan) { const mid = (hi + lo) / 2; lo = mid - minSpan / 2; hi = mid + minSpan / 2; }
      const pad = (hi - lo) * 0.08;
      this.lo += (lo - pad - this.lo) * 0.15; this.hi += (hi + pad - this.hi) * 0.15;
    }
    const lo = this.lo, hi = this.hi;
    const step = niceStep(hi - lo);
    const digits = step < 1 ? (step < 0.1 ? 2 : 1) : 0;
    ctx.font = `10px ${token('--mono')}`;
    // room for the widest axis label (battery in mV needs more than degrees)
    padL = Math.max(36, Math.ceil(Math.max(ctx.measureText(Math.abs(lo).toFixed(digits)).width, ctx.measureText(Math.abs(hi).toFixed(digits)).width)) + 16);
    pw = w - padL - padR;
    const Y = v => padT + ph - ((v - lo) / (hi - lo || 1)) * ph;
    const X = t => padL + ((t - t0) / this.window) * pw;
    ctx.textAlign = 'right'; ctx.textBaseline = 'middle';
    for (let g = Math.ceil(lo / step) * step; g <= hi; g += step) {
      const y = Math.round(Y(g)) + 0.5;
      const zero = Math.abs(g) < step / 1000;
      ctx.strokeStyle = zero ? token('--line-2') : token('--plot-grid');
      ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(w - padR, y); ctx.stroke();
      ctx.fillStyle = token('--text-3');
      ctx.fillText(zero ? '0' : (g < 0 ? '−' : '') + Math.abs(g).toFixed(digits), padL - 6, y);
    }
    ctx.strokeStyle = token('--plot-grid');
    for (let s = Math.ceil(t0); s <= tNow; s += 2) {
      const x = Math.round(X(s)) + 0.5;
      ctx.beginPath(); ctx.moveTo(x, padT); ctx.lineTo(x, h - padB); ctx.stroke();
    }
    if (n < 2) return;
    ctx.save();
    ctx.beginPath(); ctx.rect(padL, 0, pw, h); ctx.clip();
    // reference (dashed) series first, so the measured trace sits on top
    const order = this.series.map((s, i) => i).sort((a, b) => (this.series[b].dash ? 1 : 0) - (this.series[a].dash ? 1 : 0));
    for (const i of order) {
      const s = this.series[i], rg = this.rings[i];
      ctx.strokeStyle = token(s.color); ctx.lineWidth = s.dash ? 1.25 : 1.5;
      ctx.setLineDash(s.dash || []); ctx.lineJoin = 'round'; ctx.lineCap = 'round';
      ctx.beginPath();
      let pen = false;
      for (let k = k0; k < n; k++) {
        const v = rg.at(k);
        if (!Number.isFinite(v)) { pen = false; continue; }
        const x = X(T.at(k)), y = Y(v);
        if (!pen) { ctx.moveTo(x, y); pen = true; } else ctx.lineTo(x, y);
      }
      ctx.stroke();
    }
    ctx.restore();
    ctx.setLineDash([]);
    const v0 = this.latest(0);
    if (Number.isFinite(v0)) { ctx.fillStyle = token(this.series[0].color); ctx.beginPath(); ctx.arc(X(tNow), Y(v0), 2.5, 0, Math.PI * 2); ctx.fill(); }
  }
}
