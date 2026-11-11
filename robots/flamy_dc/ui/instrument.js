// Flamy Live instrument (Studio plugin, protocol/WORKSPACE_CONTRACT.md).
// Side view of the balancer tilting with the measured pitch, on a protractor with the max-lean band,
// the fall limits and the speed loop's target pitch. Self-contained: draws with the Studio CSS tokens.
//   mount(el, ctx) -> { update(state, joints), resize(w, h), destroy() }

const D2R = Math.PI / 180;
const sfmt = (v, d = 2) => (v == null || Number.isNaN(v)) ? '—' : (v < 0 && Number(Math.abs(v).toFixed(d)) !== 0 ? '−' : '+') + Math.abs(v).toFixed(d);
const el = (tag, cls, text) => { const e = document.createElement(tag); if (cls) e.className = cls; if (text != null) e.textContent = text; return e; };

export function mount(root, ctx) {
  const P = { wheel_diameter: 90, body_depth: 76, phone_mount_height: 260, axle_height: 45, ...(ctx.robot?.physical || {}) };
  const tok = (n) => ctx.tokens(n);
  const param = (n, d) => { const p = ctx.params?.() || {}; return n in p ? p[n] : d; };

  const head = el('div', 'inst-head');
  const titles = el('div');
  const sub = el('span', 'inst-sub num');
  titles.append(el('h2', null, 'Pitch'), sub);
  const big = el('span', 'big-num num', '+0.00°');
  head.append(titles, big);
  const body = el('div', 'inst-body');
  const canvas = el('canvas', 'inst-canvas');
  canvas.setAttribute('role', 'img');
  canvas.setAttribute('aria-label', 'Side view: Flamy tilting with the measured pitch, target pitch and fall limits');
  body.append(canvas);
  root.append(head, body);

  let state = null, shown = 0, wheelAngle = 0, lastT = performance.now(), W = 0, H = 0, dirty = true, lastV = null;

  function draw(t) {
    const dt = Math.min(0.05, (t - lastT) / 1000); lastT = t;
    const pitch = state ? state.pitch_deg || 0 : 0;
    shown += (pitch - shown) * Math.min(1, dt * 22);    // telemetry is 30 Hz, the screen 60-120 Hz
    const v = state ? ((state.v_left || 0) + (state.v_right || 0)) / 2 / 1000 : 0;
    const wheelR = P.wheel_diameter / 2 / 1000;
    wheelAngle += (v / wheelR) * dt;
    if (!dirty && Math.abs(shown - pitch) < 0.01 && Math.abs(v) < 0.001) return;
    dirty = false;
    const r = canvas.getBoundingClientRect();
    if (r.width < 2 || r.height < 2) return;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    if (canvas.width !== Math.round(r.width * dpr) || canvas.height !== Math.round(r.height * dpr)) { canvas.width = Math.round(r.width * dpr); canvas.height = Math.round(r.height * dpr); }
    const c = canvas.getContext('2d'); c.setTransform(dpr, 0, 0, dpr, 0, 0);
    const w = r.width, h = r.height;
    c.clearRect(0, 0, w, h);

    let groundY = h - 34;
    const scale = Math.max(40, Math.min((groundY - 30) / 0.425, (w / 2 - 44) / 0.33));
    groundY = Math.min(groundY, h / 2 + (0.425 * scale + 22) / 2 + 12);
    const ax = w / 2, ay = groundY - P.axle_height / 1000 * scale;
    const ink = tok('--text'), line = tok('--line-2'), faint = tok('--text-3');

    c.strokeStyle = line; c.lineWidth = 1;
    c.beginPath(); c.moveTo(16, groundY + 0.5); c.lineTo(w - 16, groundY + 0.5); c.stroke();
    c.strokeStyle = tok('--line');
    const hatch = 18, phase = ((wheelAngle * wheelR * scale) % hatch + hatch) % hatch;
    for (let x = 16 - phase; x < w - 16; x += hatch) { if (x < 16) continue; c.beginPath(); c.moveTo(x, groundY + 4); c.lineTo(x - 5, groundY + 10); c.stroke(); }

    const R = 0.38 * scale, fall = param('fall_angle_deg', 40), tilt = param('max_tilt_deg', 8);
    c.strokeStyle = tok('--surface-3'); c.lineWidth = 6;
    c.beginPath(); c.arc(ax, ay, R, -Math.PI / 2 - tilt * D2R, -Math.PI / 2 + tilt * D2R); c.stroke();
    c.lineWidth = 1; c.strokeStyle = line;
    c.beginPath(); c.arc(ax, ay, R, -Math.PI / 2 - 60 * D2R, -Math.PI / 2 + 60 * D2R); c.stroke();
    c.font = `10px ${tok('--mono')}`; c.textAlign = 'center'; c.textBaseline = 'middle';
    for (let a = -60; a <= 60; a += 5) {
      const ang = -Math.PI / 2 + a * D2R, major = a % 10 === 0, r0 = R - (major ? 7 : 4);
      c.strokeStyle = major ? faint : line;
      c.beginPath(); c.moveTo(ax + Math.cos(ang) * r0, ay + Math.sin(ang) * r0); c.lineTo(ax + Math.cos(ang) * R, ay + Math.sin(ang) * R); c.stroke();
      if (major && a % 20 === 0 && a !== 0) { c.fillStyle = faint; c.fillText(Math.abs(a) + '°', ax + Math.cos(ang) * (R + 14), ay + Math.sin(ang) * (R + 14)); }
    }
    c.strokeStyle = tok('--danger'); c.lineWidth = 1.5;
    for (const sg of [-1, 1]) {
      const ang = -Math.PI / 2 + sg * fall * D2R;
      c.beginPath(); c.moveTo(ax + Math.cos(ang) * (R - 10), ay + Math.sin(ang) * (R - 10)); c.lineTo(ax + Math.cos(ang) * (R + 4), ay + Math.sin(ang) * (R + 4)); c.stroke();
    }
    if (state) {
      const ang = -Math.PI / 2 + (state._target || 0) * D2R;
      c.fillStyle = tok('--ember');
      c.save(); c.translate(ax + Math.cos(ang) * (R + 3), ay + Math.sin(ang) * (R + 3)); c.rotate(ang + Math.PI / 2);
      c.beginPath(); c.moveTo(0, 0); c.lineTo(-4.5, -7); c.lineTo(4.5, -7); c.closePath(); c.fill(); c.restore();
    }

    // Flamy, facing right; + pitch = top forward = clockwise on screen
    const mm = scale / 1000;
    c.save(); c.translate(ax, ay); c.rotate(shown * D2R);
    const bodyW = P.body_depth * mm, bodyTop = 182 * mm;
    c.fillStyle = ink;
    c.beginPath(); c.roundRect(-bodyW / 2, -bodyTop, bodyW, bodyTop + 14 * mm, 9 * mm); c.fill();
    c.strokeStyle = tok('--bg'); c.globalAlpha = 0.18; c.lineWidth = 1;
    c.beginPath(); c.moveTo(-bodyW / 2 + 6 * mm, -110 * mm); c.lineTo(bodyW / 2 - 6 * mm, -110 * mm); c.stroke();
    c.globalAlpha = 1; c.fillStyle = ink;
    c.fillRect(-14 * mm, -196 * mm, 28 * mm, 16 * mm);
    const phH = 146.7 * mm, phT = 9 * mm;
    c.beginPath(); c.roundRect(-phT / 2, -P.phone_mount_height * mm - phH / 2, phT, phH, 3 * mm); c.fill();
    c.fillStyle = tok('--ember');
    c.fillRect(phT / 2 - 1.2, -P.phone_mount_height * mm - 22 * mm, 1.6, 30 * mm);
    c.restore();
    const wr = P.wheel_diameter / 2 * mm;
    c.fillStyle = tok('--surface'); c.strokeStyle = ink; c.lineWidth = 2;
    c.beginPath(); c.arc(ax, ay, wr - 1, 0, Math.PI * 2); c.fill(); c.stroke();
    c.lineWidth = 1.5;
    for (let i = 0; i < 3; i++) {
      const a = wheelAngle + i * (Math.PI * 2 / 3);
      c.beginPath(); c.moveTo(ax + Math.cos(a) * wr * 0.28, ay + Math.sin(a) * wr * 0.28); c.lineTo(ax + Math.cos(a) * wr * 0.78, ay + Math.sin(a) * wr * 0.78); c.stroke();
    }
    c.fillStyle = ink; c.beginPath(); c.arc(ax, ay, wr * 0.18, 0, Math.PI * 2); c.fill();
    c.fillStyle = faint; c.font = `11px ${tok('--font')}`; c.textBaseline = 'alphabetic';
    c.textAlign = 'right'; c.fillText('front →', w - 16, groundY + 18);
    c.textAlign = 'left'; c.fillText('fall ' + Number(fall).toFixed(0) + '°', 16, groundY + 18);
  }

  return {
    update(s) {
      if (s !== lastV) {
        lastV = s; state = s; dirty = true;
        if (s) {
          big.textContent = sfmt(s.pitch_deg, 2) + '°';
          const ap = Math.abs(s.pitch_deg || 0), fall = param('fall_angle_deg', 40), tilt = param('max_tilt_deg', 8);
          big.dataset.tone = ap > fall * 0.75 ? 'danger' : ap > tilt ? 'warn' : '';
          sub.textContent = `target ${sfmt(s._target, 2)}°${s._target_est ? ' est.' : ''}`;
        }
      }
      draw(performance.now());
    },
    resize() { dirty = true; },
    theme() { dirty = true; },
    destroy() { root.replaceChildren(); },
  };
}
