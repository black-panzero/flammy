// Canvas strip charts. All series share tele.t (pushed in lockstep), drawn from ring buffers
// inside the single rAF loop, only when new data arrived or the canvas resized.
import { onFrame, fitCanvas, token } from './frame.js';
import { tele } from './model.js';

function niceStep(range, target = 4) {
  const raw = range / target, p = 10 ** Math.floor(Math.log10(raw)), n = raw / p;
  return (n < 1.5 ? 1 : n < 3 ? 2 : n < 7 ? 5 : 10) * p;
}

export class StripChart {
  constructor(canvas, opts) {
    this.c = canvas;
    this.o = { window: 10, min: -1, max: 1, auto: true, symmetric: false, digits: 0, ...opts };
    this.lo = this.o.min; this.hi = this.o.max;
    this.lastV = -1; this.lastW = 0; this.lastTheme = '';
    this.off = onFrame(() => this.draw());
  }
  destroy() { this.off(); }
  draw() {
    if (!this.c.isConnected || this.c.offsetParent === null) return;
    const theme = document.documentElement.dataset.themeResolved || '';
    const r = this.c.getBoundingClientRect();
    if (tele.version === this.lastV && r.width === this.lastW && theme === this.lastTheme) return;
    this.lastV = tele.version; this.lastW = r.width; this.lastTheme = theme;
    const f = fitCanvas(this.c); if (!f) return;
    const { ctx, w, h } = f;
    const o = this.o, T = tele.t, n = T.len;
    ctx.clearRect(0, 0, w, h);
    const padL = 34, padR = 8, padT = 8, padB = 8;
    const pw = w - padL - padR, ph = h - padT - padB;
    const tNow = n ? T.at(n - 1) : 0, t0 = tNow - o.window;
    // first index in window
    let k0 = n - 1;
    while (k0 > 0 && T.at(k0 - 1) >= t0) k0--;
    // range
    if (o.auto && n) {
      let lo = Infinity, hi = -Infinity;
      for (const s of o.series) for (let k = k0; k < n; k++) { const v = s.ring.at(k); if (v < lo) lo = v; if (v > hi) hi = v; }
      lo = Math.min(lo, o.min); hi = Math.max(hi, o.max);
      if (o.symmetric) { const m = Math.max(Math.abs(lo), Math.abs(hi)); lo = -m; hi = m; }
      const pad = (hi - lo) * 0.08;
      // ease the range so axes don't jump
      this.lo += (lo - pad - this.lo) * 0.15; this.hi += (hi + pad - this.hi) * 0.15;
    }
    const lo = this.lo, hi = this.hi;
    const Y = v => padT + ph - ((v - lo) / (hi - lo || 1)) * ph;
    const X = t => padL + ((t - t0) / o.window) * pw;
    // grid
    const step = niceStep(hi - lo);
    ctx.font = `10px ${token('--mono')}`;
    ctx.textAlign = 'right'; ctx.textBaseline = 'middle';
    for (let g = Math.ceil(lo / step) * step; g <= hi; g += step) {
      const y = Math.round(Y(g)) + 0.5;
      ctx.strokeStyle = Math.abs(g) < step / 1000 ? token('--line-2') : token('--plot-grid');
      ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(w - padR, y); ctx.stroke();
      ctx.fillStyle = token('--text-3');
      const label = Math.abs(g) < step / 1000 ? '0' : (g < 0 ? '−' : '') + Math.abs(g).toFixed(step < 1 ? (step < 0.1 ? 2 : 1) : 0);
      ctx.fillText(label, padL - 6, y);
    }
    // vertical second ticks
    ctx.strokeStyle = token('--plot-grid');
    for (let s = Math.ceil(t0); s <= tNow; s += 2) {
      const x = Math.round(X(s)) + 0.5;
      ctx.beginPath(); ctx.moveTo(x, padT); ctx.lineTo(x, h - padB); ctx.stroke();
    }
    if (n < 2) return;
    ctx.save();
    ctx.beginPath(); ctx.rect(padL, 0, pw, h); ctx.clip();
    for (const s of o.series) {
      ctx.strokeStyle = token(s.color); ctx.lineWidth = s.width || 1.5;
      ctx.setLineDash(s.dash || []); ctx.lineJoin = 'round'; ctx.lineCap = 'round';
      ctx.globalAlpha = s.alpha ?? 1;
      ctx.beginPath();
      for (let k = k0; k < n; k++) {
        const x = X(T.at(k)), y = Y(s.ring.at(k));
        if (k === k0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
      }
      ctx.stroke();
    }
    ctx.restore();
    ctx.setLineDash([]); ctx.globalAlpha = 1;
    // end caps on the primary series
    const s0 = o.series[0];
    ctx.fillStyle = token(s0.color);
    ctx.beginPath(); ctx.arc(X(tNow), Y(s0.ring.at(n - 1)), 2.5, 0, Math.PI * 2); ctx.fill();
  }
}
