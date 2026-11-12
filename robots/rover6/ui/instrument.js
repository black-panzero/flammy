// Rover 6 Live instrument (Studio plugin, protocol/WORKSPACE_CONTRACT.md).
// Left: side view. The body at the IMU pitch, each rocker turned by its hip servo, the bogie on the rocker's end,
// the three wheels per side (left solid, right ghosted), the ground traced through the wheel contacts, the mast.
// Right: top view. The six wheels with the four corners steered from the joints (+ = wheel points left), the
// turning centre on the middle axle when the corners agree, and the hip angles as small dials.
//   mount(el, ctx) -> { update(state, joints), resize(w, h), destroy() }

const D2R = Math.PI / 180;
// geometry (mm), from robots/rover6/cad/rover6_geometry.py; x forward, z up, origin at the hip axis
const GEOM = { wheel_d: 80, wheel_w: 46, wheel_x: 150, wheel_y: 177, hip_h: 125, bogie_x: 75, bogie_z: -35,
  body_l: 260, body_h: 80, body_z0: -55, mast_x: 92, mast_h: 150, phone_w: 146.7, phone_h: 71.5, tilt: 8 };
const rot = (x, z, a) => [x * Math.cos(a) - z * Math.sin(a), x * Math.sin(a) + z * Math.cos(a)];
const sfmt = (v, d = 1) => (v == null || Number.isNaN(v)) ? '—' : (v < 0 && Number(Math.abs(v).toFixed(d)) !== 0 ? '−' : '+') + Math.abs(v).toFixed(d);
const el = (tag, cls, text) => { const e = document.createElement(tag); if (cls) e.className = cls; if (text != null) e.textContent = text; return e; };

/** One side in the body frame (mm): hip, the rocker's corner wheel, the bogie pivot and its two wheels. */
export function rover6Side(J, side, G = GEOM) {
  const r = J[`${side}_rocker`] || 0, b = J[`${side}_bogie`] || 0;
  const az = G.wheel_d / 2 - G.hip_h, f = G.bogie_x >= 0 ? 1 : -1;
  const rc = rot(-f * G.wheel_x, az, r);                       // the rocker's own corner wheel
  const piv = rot(G.bogie_x, G.bogie_z, r);
  const mid = rot(0 - G.bogie_x, az - G.bogie_z, r + b), bc = rot(f * G.wheel_x - G.bogie_x, az - G.bogie_z, r + b);
  return {
    hip: [0, 0], pivot: piv, rockerWheel: rc,
    middle: [piv[0] + mid[0], piv[1] + mid[1]], bogieWheel: [piv[0] + bc[0], piv[1] + bc[1]],
    wheels() { return [this.rockerWheel, this.middle, this.bogieWheel]; },
  };
}

export function mount(root, ctx) {
  const tok = (n) => ctx.tokens(n);
  const P = ctx.robot?.physical || {};
  const num = (v, d) => (Number.isFinite(+v) && v !== null && v !== '' ? +v : d);
  const G = {
    ...GEOM,
    wheel_d: num(P.wheel_diameter, GEOM.wheel_d), wheel_w: num(P.wheel_width, GEOM.wheel_w),
    wheel_x: num(P.wheel_x, GEOM.wheel_x), wheel_y: num(P.wheel_y, GEOM.wheel_y), hip_h: num(P.hip_height, GEOM.hip_h),
    bogie_x: num(P.bogie_x, GEOM.bogie_x), bogie_z: num(P.bogie_z, GEOM.bogie_z), body_l: num(P.body_length, GEOM.body_l),
    body_h: num(P.body_height, GEOM.body_h), body_z0: num(P.ground_clearance, 70) - num(P.hip_height, GEOM.hip_h),
    mast_x: num(P.mast_x, GEOM.mast_x), mast_h: num(P.mast_h, GEOM.mast_h), tilt: num(P.phone_mount?.tilt_deg, GEOM.tilt),
  };
  const head = el('div', 'inst-head');
  const titles = el('div');
  titles.append(el('h2', null, 'Suspension'), el('span', 'inst-sub', 'Hips, bogies and steering, live'));
  const att = el('div', 'attitude'); att.setAttribute('aria-label', 'Attitude');
  const pitchV = el('span', 'num', '+0.0°'), rollV = el('span', 'num', '—');
  const pBox = el('div'); pBox.append(el('span', 'faint', 'Pitch'), pitchV);
  const rBox = el('div'); rBox.title = 'Roll appears when the telemetry includes it.'; rBox.append(el('span', 'faint', 'Roll'), rollV);
  att.append(pBox, rBox);
  head.append(titles, att);
  const body = el('div', 'inst-body');
  const canvas = el('canvas', 'inst-canvas');
  canvas.setAttribute('role', 'img');
  canvas.setAttribute('aria-label', 'Side view of the rockers, bogies and wheels, and a top view of the steered wheels, from the joint angles');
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
    const c = canvas.getContext('2d'); c.setTransform(dpr, 0, 0, dpr, 0, 0);
    const w = r.width, h = r.height;
    c.clearRect(0, 0, w, h);
    const J = {};
    if (joints) joints.names.forEach((n, i) => { const a = joints.angles_rad[i]; J[n] = Number.isFinite(a) ? a : 0; });
    const ink = tok('--text'), faint = tok('--text-3'), line = tok('--line-2'), surface = tok('--surface'), ember = tok('--ember');
    const R = G.wheel_d / 2;

    // ---------------- layout: side view on the left (or on top when narrow), top view beside it
    const wide = w > h * 1.25;
    const sideW = wide ? w * 0.62 : w, sideH = wide ? h : h * 0.6;
    const topX0 = wide ? sideW : 0, topY0 = wide ? 0 : sideH, topW = wide ? w - sideW : w, topH = wide ? h : h - sideH;

    // ---------------- side view
    const pitch = -(s?.pitch_deg || 0) * D2R;            // STATE pitch + = nose down; drawn + = nose up
    const spanX = 2 * G.wheel_x + G.wheel_d + 60;
    const above = G.body_z0 + G.body_h + G.mast_h + G.phone_h + 30, below = G.hip_h + 10;
    const k = Math.min((sideW - 40) / spanX, (sideH - 56) / (above + below));
    const ox = sideW / 2, oz = Math.max(18 + above * k, (sideH - 22 - (above + below) * k) / 2 + above * k);
    const S = (x, z) => { const [rx, rz] = rot(x, z, pitch); return [ox + rx * k, oz - rz * k]; };
    const sides = { left: rover6Side(J, 'left', G), right: rover6Side(J, 'right', G) };

    const contacts = sides.left.wheels().map(([x, z]) => { const [sx, sy] = S(x, z); return [sx, sy + R * k]; }).sort((a, b) => a[0] - b[0]);
    const n = contacts.length, span = Math.max(1, contacts[n - 1][0] - contacts[0][0]);
    const gy0 = contacts[0][1] + (contacts[0][1] - contacts[n - 1][1]) * ((contacts[0][0] - 14) / span);
    const gy1 = contacts[n - 1][1] + (contacts[n - 1][1] - contacts[0][1]) * ((sideW - 14 - contacts[n - 1][0]) / span);
    c.strokeStyle = line; c.lineWidth = 1.25; c.lineJoin = 'round';
    c.beginPath(); c.moveTo(14, Number.isFinite(gy0) ? gy0 : contacts[0][1]);
    for (const [x, y] of contacts) c.lineTo(x, y);
    c.lineTo(sideW - 14, Number.isFinite(gy1) ? gy1 : contacts[n - 1][1]); c.stroke();
    c.strokeStyle = tok('--line'); c.lineWidth = 1;
    const hatch = 16, phase = ((spin * R * k) % hatch + hatch) % hatch;
    for (let x = 14 + hatch - phase; x < sideW - 14; x += hatch) {
      let y = contacts[0][1];
      for (let i = 1; i < n; i++) if (x >= contacts[i - 1][0]) y = contacts[i - 1][1] + (contacts[i][1] - contacts[i - 1][1]) * Math.min(1, (x - contacts[i - 1][0]) / Math.max(1, contacts[i][0] - contacts[i - 1][0]));
      c.beginPath(); c.moveTo(x, y + 5); c.lineTo(x - 5, y + 11); c.stroke();
    }

    function wheel(wx, wy, ghost) {
      c.lineWidth = ghost ? 1.25 : 1.75; c.fillStyle = surface; c.strokeStyle = ink;
      c.beginPath(); c.arc(wx, wy, R * k - 0.75, 0, Math.PI * 2); c.fill(); c.stroke();
      if (!ghost) {
        c.lineWidth = 1.25;
        for (let i = 0; i < 3; i++) {
          const a = -spin + i * (Math.PI * 2 / 3);
          c.beginPath(); c.moveTo(wx + Math.cos(a) * R * k * 0.3, wy + Math.sin(a) * R * k * 0.3); c.lineTo(wx + Math.cos(a) * R * k * 0.78, wy + Math.sin(a) * R * k * 0.78); c.stroke();
        }
      }
      c.fillStyle = ink; c.beginPath(); c.arc(wx, wy, Math.max(1.5, R * k * 0.13), 0, Math.PI * 2); c.fill();
    }
    function drawSide(sd, ghost) {
      c.globalAlpha = ghost ? 0.32 : 1;
      c.strokeStyle = ink; c.lineCap = 'round'; c.lineJoin = 'round';
      const H0 = S(...sd.hip), PV = S(...sd.pivot), RW = S(...sd.rockerWheel), MW = S(...sd.middle), BW = S(...sd.bogieWheel);
      // rocker: hip -> corner box above its wheel -> down to the wheel; hip -> bogie pivot
      const rTop = S(sd.rockerWheel[0], sd.rockerWheel[1] + R + 22);
      c.lineWidth = ghost ? 2 : 3;
      c.beginPath(); c.moveTo(RW[0], RW[1]); c.lineTo(rTop[0], rTop[1]); c.lineTo(H0[0], H0[1]); c.lineTo(PV[0], PV[1]); c.stroke();
      // bogie: middle leg + arm up to the corner box over its wheel
      const bTop = S(sd.bogieWheel[0], sd.bogieWheel[1] + R + 22);
      c.lineWidth = ghost ? 1.5 : 2.25;
      c.beginPath(); c.moveTo(MW[0], MW[1]); c.lineTo(PV[0], PV[1]); c.lineTo(bTop[0], bTop[1]); c.lineTo(BW[0], BW[1]); c.stroke();
      if (!ghost) {                                       // steering servos (ember) on both corner boxes
        c.fillStyle = ember;
        for (const [x, y] of [rTop, bTop]) { c.beginPath(); c.roundRect(x - 6, y - 5, 12, 10, 2); c.fill(); }
      }
      for (const [x, y] of [RW, MW, BW]) wheel(x, y, ghost);
      c.fillStyle = surface; c.strokeStyle = ink; c.lineWidth = 1.5;
      c.beginPath(); c.arc(PV[0], PV[1], 3, 0, Math.PI * 2); c.fill(); c.stroke();
      c.globalAlpha = 1;
    }
    drawSide(sides.right, true);
    const corners = [[-G.body_l / 2, G.body_z0], [G.body_l / 2, G.body_z0], [G.body_l / 2, G.body_z0 + G.body_h], [-G.body_l / 2, G.body_z0 + G.body_h]].map(p => S(...p));
    c.fillStyle = tok('--surface-3'); c.strokeStyle = ink; c.lineWidth = 1.5; c.beginPath();
    corners.forEach(([x, y], i) => (i ? c.lineTo(x, y) : c.moveTo(x, y))); c.closePath(); c.fill(); c.stroke();
    const top = G.body_z0 + G.body_h;
    c.strokeStyle = ink; c.lineWidth = 2.5; c.lineCap = 'round';
    const [m0x, m0y] = S(G.mast_x, top), [m1x, m1y] = S(G.mast_x, top + G.mast_h);
    c.beginPath(); c.moveTo(m0x, m0y); c.lineTo(m1x, m1y); c.stroke();
    // landscape phone head, edge-on, tilted nose-down: the camera side (front) in ember
    const tilt = G.tilt * D2R, bz = top + G.mast_h + 10;
    const [q0x, q0y] = S(G.mast_x, bz), [q1x, q1y] = S(G.mast_x + Math.sin(tilt) * G.phone_h, bz + Math.cos(tilt) * G.phone_h);
    c.lineWidth = Math.max(4, 9 * k); c.lineCap = 'butt';
    c.beginPath(); c.moveTo(q0x, q0y); c.lineTo(q1x, q1y); c.stroke();
    const nx = (q1y - q0y), ny = -(q1x - q0x), nl = Math.hypot(nx, ny) || 1, o = Math.max(2.5, 5 * k);
    c.strokeStyle = ember; c.lineWidth = 1.6;
    c.beginPath(); c.moveTo(q0x + (q1x - q0x) * 0.55 - nx / nl * o, q0y + (q1y - q0y) * 0.55 - ny / nl * o);
    c.lineTo(q0x + (q1x - q0x) * 0.9 - nx / nl * o, q0y + (q1y - q0y) * 0.9 - ny / nl * o); c.stroke();
    c.lineCap = 'round';
    drawSide(sides.left, false);
    const [hx, hy] = S(0, 0);                              // hip: a servo dial on the body side
    c.fillStyle = surface; c.strokeStyle = ink; c.lineWidth = 1.75;
    c.beginPath(); c.arc(hx, hy, 6, 0, Math.PI * 2); c.fill(); c.stroke();
    c.font = `11px ${tok('--font')}`; c.fillStyle = faint; c.textBaseline = 'alphabetic';
    c.textAlign = 'right'; c.fillText('front →', sideW - 14, h - 8 - (wide ? 0 : topH));
    c.textAlign = 'left'; c.fillText('left side · right ghosted', 14, h - 8 - (wide ? 0 : topH));
    if (!joints) { c.textAlign = 'center'; c.fillText('Waiting for joint angles…', sideW / 2, 14); }

    // ---------------- top view: wheels and steering, front up
    const tk = Math.min((topW - 84) / (2 * G.wheel_y + G.wheel_w + 20), (topH - 60) / (2 * G.wheel_x + G.wheel_d + 20));   // room for the angle labels
    const tcx = topX0 + topW / 2, tcy = topY0 + (topH - 24) / 2 + 6;
    const T = (x, y) => [tcx - y * tk, tcy - x * tk];        // body x -> up, body y (left) -> left
    if (wide) { c.strokeStyle = tok('--line'); c.lineWidth = 1; c.beginPath(); c.moveTo(topX0 + 0.5, 14); c.lineTo(topX0 + 0.5, h - 14); c.stroke(); }
    const [b0x, b0y] = T(G.body_l / 2, 90), [b1x, b1y] = T(-G.body_l / 2, -90);
    c.fillStyle = tok('--surface-3'); c.strokeStyle = ink; c.lineWidth = 1.25;
    c.beginPath(); c.roundRect(b0x, b0y, b1x - b0x, b1y - b0y, 6); c.fill(); c.stroke();
    const steerOf = { left_wheel_1: 'left_front_steer', left_wheel_3: 'left_rear_steer', right_wheel_1: 'right_front_steer', right_wheel_3: 'right_rear_steer' };
    const wpos = { left_wheel_1: [G.wheel_x, G.wheel_y], left_wheel_2: [0, G.wheel_y], left_wheel_3: [-G.wheel_x, G.wheel_y],
      right_wheel_1: [G.wheel_x, -G.wheel_y], right_wheel_2: [0, -G.wheel_y], right_wheel_3: [-G.wheel_x, -G.wheel_y] };
    // turning centre: where the steered front-left wheel's axle line meets the middle axle (y axis)
    const dlf = J.left_front_steer || 0, drf = J.right_front_steer || 0;
    if (joints && Math.abs(dlf) > 2 * D2R && Math.sign(dlf) === Math.sign(drf || dlf)) {
      const yc = G.wheel_y + G.wheel_x / Math.tan(dlf);       // ICR on the y axis (body frame)
      if (Math.abs(yc) < 4 * G.wheel_y) {
        const [ix, iy] = T(0, yc);
        c.strokeStyle = faint; c.setLineDash([3, 4]); c.lineWidth = 1;
        for (const wn of Object.keys(wpos)) { const [px, py] = T(...wpos[wn]); c.beginPath(); c.moveTo(px, py); c.lineTo(ix, iy); c.stroke(); }
        c.setLineDash([]); c.fillStyle = ember; c.beginPath(); c.arc(ix, iy, 3.5, 0, Math.PI * 2); c.fill();
      }
    }
    for (const [wn, [x, y]] of Object.entries(wpos)) {
      const d = steerOf[wn] ? (J[steerOf[wn]] || 0) : 0;
      const [px, py] = T(x, y);
      c.save(); c.translate(px, py); c.rotate(-d);
      c.fillStyle = surface; c.strokeStyle = ink; c.lineWidth = steerOf[wn] ? 1.75 : 1.25;
      c.beginPath(); c.roundRect(-G.wheel_w / 2 * tk, -R * tk, G.wheel_w * tk, 2 * R * tk, 3); c.fill(); c.stroke();
      c.strokeStyle = line; c.lineWidth = 1;
      for (let i = 1; i < 4; i++) { const yy = -R * tk + (2 * R * tk) * i / 4; c.beginPath(); c.moveTo(-G.wheel_w / 2 * tk + 2, yy); c.lineTo(G.wheel_w / 2 * tk - 2, yy); c.stroke(); }
      c.restore();
      if (steerOf[wn]) {
        c.fillStyle = faint; c.font = `10px ${tok('--font')}`; c.textAlign = y > 0 ? 'right' : 'left';
        c.fillText(`${sfmt(d / D2R, 0)}°`, px + (y > 0 ? -1 : 1) * (G.wheel_w / 2 * tk + 6), py + 3);
      }
    }
    // hip dials: the rocker angle relative to the body (+ = nose up)
    for (const [side, y] of [['left', G.wheel_y], ['right', -G.wheel_y]]) {
      const a = J[`${side}_rocker`] || 0, [px, py] = T(0, y * 0.56);
      c.strokeStyle = ink; c.lineWidth = 1.25; c.fillStyle = surface;
      c.beginPath(); c.arc(px, py, 7, 0, Math.PI * 2); c.fill(); c.stroke();
      c.strokeStyle = ember; c.lineWidth = 1.75;
      c.save(); c.translate(px, py); c.rotate(-a); c.beginPath(); c.moveTo(0, 0); c.lineTo(0, -7); c.stroke(); c.restore();
    }
    c.fillStyle = faint; c.font = `11px ${tok('--font')}`; c.textAlign = 'center';
    const hl = J.left_rocker || 0, hr = J.right_rocker || 0;
    c.fillText(`hips ${sfmt(hl / D2R, 0)}° / ${sfmt(hr / D2R, 0)}° · top view`, tcx, topY0 + topH - 8);

    if (!s || !Number.isFinite(s.roll_deg)) return;
    const roll = s.roll_deg * D2R, ix = (wide ? sideW : w) - 44, iy = 24, iw = 42;
    c.save(); c.translate(ix, iy); c.rotate(roll);
    c.fillStyle = ink; c.beginPath(); c.roundRect(-iw / 2, -8, iw, 13, 3); c.fill();
    c.fillStyle = surface; c.strokeStyle = ink; c.lineWidth = 1.5;
    for (const sx of [-iw / 2 - 3, iw / 2 + 3]) { c.beginPath(); c.roundRect(sx - 5, 5, 10, 13, 3); c.fill(); c.stroke(); }
    c.restore();
    c.fillStyle = faint; c.textAlign = 'center'; c.font = `10px ${tok('--font')}`;
    c.fillText('from behind', ix, iy + 36);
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
