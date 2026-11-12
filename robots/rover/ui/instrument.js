// Rover Live instrument (Studio plugin, protocol/WORKSPACE_CONTRACT.md).
// Side view: body at the IMU pitch, both inverted-V bogies and their dual-wheel carriers (two tyres side
// by side, drawn as a tyre with a ghosted second rim) articulated from the joint angles (left side solid, right side ghosted), the ground traced through the wheel
// contacts, a small from-behind glyph per left carrier tilted by its roll joint (+ = left tyre up),
// the bogie-tie cable (front post -> sheave -> rear post) when robot.physical.bogie_tie is set,
// and a rear-view body-roll inset when the telemetry carries roll.
//   mount(el, ctx) -> { update(state, joints), resize(w, h), destroy() }

const D2R = Math.PI / 180;
// side-view geometry (mm), from robots/rover/cad/rover_geometry.py; x forward, z up, origin at the bogie pivots
const GEOM = { pair_layout: 'dual', wheel_d: 56, wheel_w: 22, dual_gap: 36, pair_pitch: 62, pair_pivot_h: 0, leg_span: 130, apex_h: 56, bogie_spacing: 260, body_l: 380, body_h: 70, body_z0: -14, mast_x: 150, mast_h: 62 };
const rot = (x, z, a) => [x * Math.cos(a) - z * Math.sin(a), x * Math.sin(a) + z * Math.cos(a)];
const sfmt = (v, d = 1) => (v == null || Number.isNaN(v)) ? '—' : (v < 0 && Number(Math.abs(v).toFixed(d)) !== 0 ? '−' : '+') + Math.abs(v).toFixed(d);
const el = (tag, cls, text) => { const e = document.createElement(tag); if (cls) e.className = cls; if (text != null) e.textContent = text; return e; };

/** Wheel centres and pivots for one side in the body frame (mm). Tandem pairs pitch on their beam;
 *  dual carriers (two tyres side by side) roll about x, which a side view shows as one wheel. */
export function roverSide(J, side, G = GEOM) {
  const out = { bogies: [], wheels: [] };
  for (const [f, fname] of [[1, 'front'], [-1, 'rear']]) {
    const b = J[`${side}_${fname}_bogie`] || 0;
    const apex = [f * G.bogie_spacing / 2, 0];
    const pairs = [];
    for (const [p, pname] of [[1, 'front'], [-1, 'rear']]) {
      const a = G.dual ? 0 : J[`${side}_${fname}_bogie_${pname}_pair`] || 0;
      const [lx, lz] = rot(p * G.leg_span / 2, -G.apex_h, b);
      const pivot = [apex[0] + lx, apex[1] + lz];
      const wheels = (G.dual ? [0] : [1, -1]).map(q => { const [wx, wz] = rot(q * G.pair_pitch / 2, -G.pair_pivot_h, b + a); return [pivot[0] + wx, pivot[1] + wz]; });
      pairs.push({ pivot, wheels, roll: G.dual ? (J[`${side}_${fname}_bogie_${pname}_pair`] || 0) : 0 });
      out.wheels.push(...wheels);
    }
    out.bogies.push({ apex, pairs });
  }
  return out;
}

export function mount(root, ctx) {
  const tok = (n) => ctx.tokens(n);
  const P = ctx.robot?.physical || {};
  const G = {
    ...GEOM,
    ...(P.wheel_diameter ? { wheel_d: P.wheel_diameter } : {}), ...(P.wheel_width ? { wheel_w: P.wheel_width } : {}),
    ...(Number.isFinite(P.dual_gap) ? { dual_gap: P.dual_gap } : {}), ...(P.leg_span ? { leg_span: P.leg_span } : {}),
    ...(P.bogie_spacing ? { bogie_spacing: P.bogie_spacing } : {}), ...(P.pair_pitch ? { pair_pitch: P.pair_pitch } : {}),
    ...(P.body_length ? { body_l: P.body_length } : {}), ...(P.body_height ? { body_h: P.body_height } : {}),
    ...(Number.isFinite(P.apex_h) ? { apex_h: P.apex_h } : {}), ...(Number.isFinite(P.pair_pivot_h) ? { pair_pivot_h: P.pair_pivot_h } : {}),
    dual: (ctx.robot?.suspension?.pair_layout || GEOM.pair_layout) === 'dual',
    tie: P.bogie_tie || null,           // {arm_front, arm_rear, sheave_x, ...}: pre-tensioned bogie tie cable
  };
  const head = el('div', 'inst-head');
  const titles = el('div');
  titles.append(el('h2', null, 'Suspension'), el('span', 'inst-sub', G.dual ? 'Bogies and dual-wheel carriers, live from joints' : 'Bogies and wheel pairs, live from joints'));
  const att = el('div', 'attitude'); att.setAttribute('aria-label', 'Attitude');
  const pitchV = el('span', 'num', '+0.0°'), rollV = el('span', 'num', '—');
  const pBox = el('div'); pBox.append(el('span', 'faint', 'Pitch'), pitchV);
  const rBox = el('div'); rBox.title = 'Roll appears when the telemetry includes it.'; rBox.append(el('span', 'faint', 'Roll'), rollV);
  att.append(pBox, rBox);
  head.append(titles, att);
  const body = el('div', 'inst-body');
  const canvas = el('canvas', 'inst-canvas');
  canvas.setAttribute('role', 'img');
  canvas.setAttribute('aria-label', 'Side view: rover body, both inverted-V bogies and the dual-wheel carriers, articulated from the joint angles');
  body.append(canvas); root.append(head, body);

  let state = null, joints = null, spin = 0, lastT = performance.now(), dirty = true;

  function draw(t) {
    const dt = Math.min(0.05, (t - lastT) / 1000); lastT = t;
    const s = state;
    const v = s ? ((s.v_left || 0) + (s.v_right || 0)) / 2 : 0;
    spin += (v / (G.wheel_d / 2)) * dt;
    if (!dirty && Math.abs(v) < 1) return;
    dirty = false;
    const r = canvas.getBoundingClientRect();
    if (r.width < 2 || r.height < 2) return;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    if (canvas.width !== Math.round(r.width * dpr) || canvas.height !== Math.round(r.height * dpr)) { canvas.width = Math.round(r.width * dpr); canvas.height = Math.round(r.height * dpr); }
    const ctx2 = canvas.getContext('2d'); ctx2.setTransform(dpr, 0, 0, dpr, 0, 0);
    const c = ctx2, w = r.width, h = r.height;
    c.clearRect(0, 0, w, h);
    const J = {};
    if (joints) joints.names.forEach((n, i) => { const a = joints.angles_rad[i]; J[n] = Number.isFinite(a) ? a : 0; });
    const pitch = -(s?.pitch_deg || 0) * D2R;        // STATE pitch + = nose down; drawn + = nose up
    const ink = tok('--text'), faint = tok('--text-3'), line = tok('--line-2'), surface = tok('--surface');
    const spanX = Math.max(G.body_l, G.bogie_spacing + G.leg_span + (G.dual ? 0 : G.pair_pitch) + G.wheel_d) + 40;
    const spanZ = G.apex_h + G.pair_pivot_h + G.wheel_d / 2 + G.body_h + G.mast_h + 70;
    const k = Math.min((w - 48) / spanX, (h - 64) / spanZ);
    const above = G.body_z0 + G.body_h + G.mast_h + 70, below = G.apex_h + G.pair_pivot_h + G.wheel_d / 2;
    const ox = w / 2, oz = Math.max(20 + above * k, (h - 24 - (above + below) * k) / 2 + above * k);
    const S = (x, z) => { const [rx, rz] = rot(x, z, pitch); return [ox + rx * k, oz - rz * k]; };
    const sides = { left: roverSide(J, 'left', G), right: roverSide(J, 'right', G) };
    const R = G.wheel_d / 2;

    const contacts = sides.left.wheels.map(([x, z]) => { const [sx, sy] = S(x, z); return [sx, sy + R * k]; }).sort((a, b) => a[0] - b[0]);
    const n = contacts.length, span = Math.max(1, contacts[n - 1][0] - contacts[0][0]);
    const gy0 = contacts[0][1] + (contacts[0][1] - contacts[n - 1][1]) * ((contacts[0][0] - 16) / span);
    const gy1 = contacts[n - 1][1] + (contacts[n - 1][1] - contacts[0][1]) * ((w - 16 - contacts[n - 1][0]) / span);
    c.strokeStyle = line; c.lineWidth = 1.25; c.lineJoin = 'round';
    c.beginPath(); c.moveTo(16, Number.isFinite(gy0) ? gy0 : contacts[0][1]);
    for (const [x, y] of contacts) c.lineTo(x, y);
    c.lineTo(w - 16, Number.isFinite(gy1) ? gy1 : contacts[n - 1][1]); c.stroke();
    c.strokeStyle = tok('--line'); c.lineWidth = 1;
    const hatch = 16, phase = ((spin * R * k) % hatch + hatch) % hatch;
    for (let x = 16 + hatch - phase; x < w - 16; x += hatch) {
      let y = contacts[0][1];
      for (let i = 1; i < n; i++) if (x >= contacts[i - 1][0]) y = contacts[i - 1][1] + (contacts[i][1] - contacts[i - 1][1]) * Math.min(1, (x - contacts[i - 1][0]) / Math.max(1, contacts[i][0] - contacts[i - 1][0]));
      c.beginPath(); c.moveTo(x, y + 5); c.lineTo(x - 5, y + 11); c.stroke();
    }

    function drawSide(sd, ghost) {
      c.globalAlpha = ghost ? 0.32 : 1;
      c.strokeStyle = ink; c.lineCap = 'round'; c.lineJoin = 'round';
      for (const b of sd.bogies) {
        c.lineWidth = ghost ? 2 : 3;
        const [ax, ay] = S(...b.apex), [p0x, p0y] = S(...b.pairs[0].pivot), [p1x, p1y] = S(...b.pairs[1].pivot);
        c.beginPath(); c.moveTo(p0x, p0y); c.lineTo(ax, ay); c.lineTo(p1x, p1y); c.stroke();
        for (const p of b.pairs) {
          c.lineWidth = ghost ? 1.5 : 2;
          const ws = p.wheels.map(q => S(...q)), [px, py] = S(...p.pivot);
          c.beginPath();
          if (ws.length === 2) { c.moveTo(ws[0][0], ws[0][1]); c.lineTo(px, py); c.lineTo(ws[1][0], ws[1][1]); }
          else { c.moveTo(px, py); c.lineTo(ws[0][0], ws[0][1]); }   // dual carrier: one axle below the pivot
          c.stroke();
          for (const [wx, wy] of ws) {
            if (G.dual && !ghost) {          // inner tyre of the dual, peeking out behind the outer one
              const d = Math.max(3, (G.wheel_w + G.dual_gap) * k * 0.12);
              c.save(); c.globalAlpha = 0.35; c.lineWidth = 1.25; c.fillStyle = surface;
              c.beginPath(); c.arc(wx + d, wy - d * 0.6, R * k - 0.75, 0, Math.PI * 2); c.fill(); c.stroke(); c.restore();
            }
            c.lineWidth = ghost ? 1.25 : 1.75; c.fillStyle = surface;
            c.beginPath(); c.arc(wx, wy, R * k - 0.75, 0, Math.PI * 2); c.fill(); c.stroke();
            if (!ghost) {
              c.lineWidth = 1.25;
              for (let i = 0; i < 3; i++) {
                const a = -spin + i * (Math.PI * 2 / 3);
                c.beginPath(); c.moveTo(wx + Math.cos(a) * R * k * 0.3, wy + Math.sin(a) * R * k * 0.3); c.lineTo(wx + Math.cos(a) * R * k * 0.78, wy + Math.sin(a) * R * k * 0.78); c.stroke();
              }
            }
            c.fillStyle = ink; c.beginPath(); c.arc(wx, wy, Math.max(1.5, R * k * 0.14), 0, Math.PI * 2); c.fill();
          }
          c.fillStyle = surface; c.lineWidth = 1.5;
          c.beginPath(); c.arc(px, py, 2.6, 0, Math.PI * 2); c.fill(); c.stroke();
        }
        c.fillStyle = surface; c.lineWidth = 1.75;
        c.beginPath(); c.arc(ax, ay, 4, 0, Math.PI * 2); c.fill(); c.stroke();
      }
      c.globalAlpha = 1;
    }
    drawSide(sides.right, true);
    const corners = [[-G.body_l / 2, G.body_z0], [G.body_l / 2, G.body_z0], [G.body_l / 2, G.body_z0 + G.body_h], [-G.body_l / 2, G.body_z0 + G.body_h]].map(p => S(...p));
    c.fillStyle = tok('--surface-3'); c.strokeStyle = ink; c.lineWidth = 1.5; c.beginPath();
    corners.forEach(([x, y], i) => (i ? c.lineTo(x, y) : c.moveTo(x, y))); c.closePath(); c.fill(); c.stroke();
    c.strokeStyle = line; c.lineWidth = 1;
    const [s0x, s0y] = S(-G.body_l / 2, G.body_z0 + G.body_h - 16), [s1x, s1y] = S(G.body_l / 2, G.body_z0 + G.body_h - 16);
    c.beginPath(); c.moveTo(s0x, s0y); c.lineTo(s1x, s1y); c.stroke();
    const top = G.body_z0 + G.body_h;
    c.strokeStyle = ink; c.lineWidth = 2.5; c.lineCap = 'round';
    const [m0x, m0y] = S(G.mast_x, top), [m1x, m1y] = S(G.mast_x, top + G.mast_h);
    c.beginPath(); c.moveTo(m0x, m0y); c.lineTo(m1x, m1y); c.stroke();
    // iPhone in its cradle, edge-on, tilted back 12°: the camera side (front) in ember
    const ph = 72, tilt = 12 * D2R, bz = top + G.mast_h;
    const [q0x, q0y] = S(G.mast_x + 4, bz), [q1x, q1y] = S(G.mast_x + 4 - Math.sin(tilt) * ph, bz + Math.cos(tilt) * ph);
    c.lineWidth = Math.max(4, 8 * k); c.lineCap = 'butt';
    c.beginPath(); c.moveTo(q0x, q0y); c.lineTo(q1x, q1y); c.stroke();
    const nx = (q1y - q0y), ny = -(q1x - q0x), nl = Math.hypot(nx, ny) || 1, o = Math.max(2.5, 4.5 * k);
    c.strokeStyle = tok('--ember'); c.lineWidth = 1.6;
    c.beginPath(); c.moveTo(q0x + (q1x - q0x) * 0.62 - nx / nl * o, q0y + (q1y - q0y) * 0.62 - ny / nl * o);
    c.lineTo(q0x + (q1x - q0x) * 0.92 - nx / nl * o, q0y + (q1y - q0y) * 0.92 - ny / nl * o); c.stroke();
    c.lineCap = 'round';
    if (G.tie) {                            // bogie tie (left side): front post -> sheave on the body -> rear post
      const bf = J.left_front_bogie || 0, br = J.left_rear_bogie || 0, T = G.tie;
      const zc = (T.arm_front + T.arm_rear) / 2, rr = (T.arm_front - T.arm_rear) / 2;
      const [fx, fz] = rot(0, T.arm_front, bf), [bx2, bz2] = rot(0, T.arm_rear, br);
      const A = S(G.bogie_spacing / 2 + fx, fz), B = S(-G.bogie_spacing / 2 + bx2, bz2);
      const P1 = S(T.sheave_x, zc + rr), P2 = S(T.sheave_x, zc - rr), PC = S(T.sheave_x, zc);
      c.strokeStyle = faint; c.lineWidth = 1.25;
      c.beginPath(); c.moveTo(A[0], A[1]); c.lineTo(P1[0], P1[1]); c.moveTo(P2[0], P2[1]); c.lineTo(B[0], B[1]); c.stroke();
      c.beginPath(); c.arc(PC[0], PC[1], Math.max(2, rr * k), 0, Math.PI * 2); c.stroke();
    }
    drawSide(sides.left, false);
    if (G.dual && joints) {                 // from-behind glyph per left carrier: axle + two tyres, tilted by its roll
      c.strokeStyle = faint; c.fillStyle = faint; c.lineWidth = 1.25; c.lineCap = 'round';
      const gw = 11, gt = 4;
      for (const b of sides.left.bogies) for (const p of b.pairs) {
        const [wx, wy] = S(...p.wheels[0]), y0 = wy + R * k + 12, a = p.roll;
        c.save(); c.translate(wx, y0); c.rotate(-a);          // + roll = left tyre (drawn on the left) up
        c.beginPath(); c.moveTo(-gw, 0); c.lineTo(gw, 0); c.stroke();
        for (const sx of [-gw, gw]) { c.beginPath(); c.roundRect(sx - gt / 2, -6, gt, 12, 1.5); c.fill(); }
        c.restore();
      }
    }

    c.font = `11px ${tok('--font')}`; c.fillStyle = faint; c.textBaseline = 'alphabetic';
    c.textAlign = 'right'; c.fillText('front →', w - 16, h - 10);
    c.textAlign = 'left'; c.fillText('left side · right side ghosted', 16, h - 10);
    if (!joints) { c.textAlign = 'center'; c.fillText('Waiting for joint angles…', w / 2, 16); }

    if (!s || !Number.isFinite(s.roll_deg)) return;
    const roll = s.roll_deg * D2R, ix = w - 50, iy = 26, iw = 46;
    c.save(); c.translate(ix, iy); c.rotate(roll);   // from behind, left on the left; STATE roll + = right side down = clockwise on screen
    c.fillStyle = ink; c.beginPath(); c.roundRect(-iw / 2, -8, iw, 14, 3); c.fill();
    c.fillStyle = surface; c.strokeStyle = ink; c.lineWidth = 1.5;
    for (const sx of [-iw / 2 - 2, iw / 2 + 2]) { c.beginPath(); c.roundRect(sx - 4, 6, 8, 14, 3); c.fill(); c.stroke(); }
    c.restore();
    c.strokeStyle = line; c.lineWidth = 1;
    c.beginPath(); c.moveTo(ix - 40, iy + 25.5); c.lineTo(ix + 40, iy + 25.5); c.stroke();
    c.fillStyle = faint; c.textAlign = 'center'; c.font = `10px ${tok('--font')}`;
    c.fillText('from behind', ix, iy + 40);
  }

  return {
    update(s, j) {
      if (s !== state || j !== joints) {
        state = s; joints = j; dirty = true;
        if (s) { pitchV.textContent = sfmt(s.pitch_deg, 1) + '°'; rollV.textContent = Number.isFinite(s.roll_deg) ? sfmt(s.roll_deg, 1) + '°' : 'n/a'; }
      }
      draw(performance.now());
    },
    resize() { dirty = true; },
    theme() { dirty = true; },
    destroy() { root.replaceChildren(); },
  };
}
