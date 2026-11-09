// Live instruments for the articulated robots, driven by `joints` messages.
//   roverSchematic: side view, body at the IMU pitch (STATE + = nose down), both inverted-V bogies and their tandem wheel
//                   pairs articulated from the joint angles (left side solid, right side ghosted),
//                   the ground traced through the wheel contacts, a small rear view for roll when the
//                   telemetry carries it (FWP1 STATE has pitch only; the suspension can't show roll
//                   because the body hangs rigidly from the bogie apexes).
//   crabDiagram:    top-down, round body, six legs by forward kinematics (coxa/femur/tibia), stance
//                   feet planted with their support polygon, swing legs in ember.
import { onFrame, fitCanvas, token } from '../frame.js';
import { tele } from '../model.js';
import { store } from '../store.js';
import { robot } from '../robots.js';
import { ROVER_GEOM } from '../data/rover.js';
import { CRAB, CRAB_GEOM, crabLegFK } from '../data/crab.js';

const D2R = Math.PI / 180;
const themeKey = () => document.documentElement.dataset.themeResolved || '';
const rot = (x, z, a) => [x * Math.cos(a) - z * Math.sin(a), x * Math.sin(a) + z * Math.cos(a)];

function jointMap() {
  const j = tele.joints;
  if (!j) return null;
  const m = {};
  j.names.forEach((n, i) => { m[n] = j.angles_rad[i] ?? 0; });
  return m;
}

// ================================================================ rover
/** Rover kinematics, per side: wheel centres and contacts in the body frame (mm, x fwd, z up). */
export function roverSide(J, side, G = ROVER_GEOM) {
  const out = { bogies: [], wheels: [] };
  for (const [f, fname] of [[1, 'front'], [-1, 'rear']]) {
    const b = J[`${side}_${fname}_bogie`] || 0;
    const apex = [f * G.bogie_spacing / 2, 0];
    const pairs = [];
    for (const [p, pname] of [[1, 'front'], [-1, 'rear']]) {
      const a = J[`${side}_${fname}_bogie_${pname}_pair`] || 0;
      const [lx, lz] = rot(p * G.leg_span / 2, -G.apex_h, b);
      const pivot = [apex[0] + lx, apex[1] + lz];
      const wheels = [1, -1].map(q => {
        const [wx, wz] = rot(q * G.pair_pitch / 2, -G.pair_pivot_h, b + a);
        return [pivot[0] + wx, pivot[1] + wz];
      });
      pairs.push({ pivot, wheels, angle: b + a });
      out.wheels.push(...wheels);
    }
    out.bogies.push({ apex, pairs, angle: b });
  }
  return out;
}

export function roverSchematic(canvas) {
  let lastV = -1, lastJ = -1, lastW = 0, lastTheme = '', spin = 0, lastT = performance.now();
  return onFrame((t) => {
    if (!canvas.isConnected || canvas.offsetParent === null) return;
    const dt = Math.min(0.05, (t - lastT) / 1000); lastT = t;
    const s = tele.latest, r = canvas.getBoundingClientRect();
    const v = s ? (s.v_left + s.v_right) / 2 : 0;
    spin += (v / (ROVER_GEOM.wheel_d / 2)) * dt;
    if (tele.version === lastV && tele.jointsVersion === lastJ && r.width === lastW && themeKey() === lastTheme && Math.abs(v) < 1) return;
    lastV = tele.version; lastJ = tele.jointsVersion; lastW = r.width; lastTheme = themeKey();
    const f = fitCanvas(canvas); if (!f) return;
    const { ctx, w, h } = f;
    ctx.clearRect(0, 0, w, h);
    const G = { ...ROVER_GEOM };
    const J = jointMap() || {};
    const pitch = -(s?.pitch_deg || 0) * D2R;                // STATE pitch: + = nose down (PROTOCOL.md); drawn + = nose up
    const ink = token('--text'), faint = token('--text-3'), line = token('--line-2');
    // fit: body length + wheels, apex to ground + mast
    const spanX = G.bogie_spacing + G.leg_span + G.pair_pitch + G.wheel_d + 40;
    const spanZ = G.apex_h + G.pair_pivot_h + G.wheel_d / 2 + G.body_h + G.mast_h + 70;
    const k = Math.min((w - 48) / spanX, (h - 64) / spanZ);
    const above = G.body_z0 + G.body_h + G.mast_h + 70, below = G.apex_h + G.pair_pivot_h + G.wheel_d / 2;
    const ox = w / 2, oz = Math.max(20 + above * k, (h - 24 - (above + below) * k) / 2 + above * k);
    // body frame (mm) -> screen, rotated by the body pitch
    const S = (x, z) => { const [rx, rz] = rot(x, z, pitch); return [ox + rx * k, oz - rz * k]; };

    const sides = { left: roverSide(J, 'left', G), right: roverSide(J, 'right', G) };
    const R = G.wheel_d / 2;

    // ground through the left wheel contacts (lowest point of each wheel, in world vertical)
    const contacts = sides.left.wheels.map(([x, z]) => { const [sx, sy] = S(x, z); return [sx, sy + R * k]; }).sort((a, b) => a[0] - b[0]);
    const gy0 = contacts[0][1] + (contacts[0][1] - contacts[contacts.length - 1][1]) * ((contacts[0][0] - 16) / Math.max(1, contacts[contacts.length - 1][0] - contacts[0][0]));
    const gy1 = contacts[contacts.length - 1][1] + (contacts[contacts.length - 1][1] - contacts[0][1]) * ((w - 16 - contacts[contacts.length - 1][0]) / Math.max(1, contacts[contacts.length - 1][0] - contacts[0][0]));
    ctx.strokeStyle = line; ctx.lineWidth = 1.25; ctx.lineJoin = 'round';
    ctx.beginPath(); ctx.moveTo(16, Number.isFinite(gy0) ? gy0 : contacts[0][1]);
    for (const [x, y] of contacts) ctx.lineTo(x, y);
    ctx.lineTo(w - 16, Number.isFinite(gy1) ? gy1 : contacts[contacts.length - 1][1]); ctx.stroke();
    // hatch below the contact trace, moving with travel
    ctx.strokeStyle = token('--line'); ctx.lineWidth = 1;
    const hatch = 16, phase = ((spin * R * k) % hatch + hatch) % hatch;
    for (let x = 16 + hatch - phase; x < w - 16; x += hatch) {
      let y = contacts[0][1];
      for (let i = 1; i < contacts.length; i++) if (x >= contacts[i - 1][0]) y = contacts[i - 1][1] + (contacts[i][1] - contacts[i - 1][1]) * Math.min(1, (x - contacts[i - 1][0]) / Math.max(1, contacts[i][0] - contacts[i - 1][0]));
      ctx.beginPath(); ctx.moveTo(x, y + 5); ctx.lineTo(x - 5, y + 11); ctx.stroke();
    }

    function drawSide(sd, ghost) {
      ctx.globalAlpha = ghost ? 0.32 : 1;
      ctx.strokeStyle = ink; ctx.lineCap = 'round'; ctx.lineJoin = 'round';
      for (const b of sd.bogies) {
        // inverted V
        ctx.lineWidth = ghost ? 2 : 3;
        const [ax, ay] = S(...b.apex);
        ctx.beginPath();
        const [p0x, p0y] = S(...b.pairs[0].pivot), [p1x, p1y] = S(...b.pairs[1].pivot);
        ctx.moveTo(p0x, p0y); ctx.lineTo(ax, ay); ctx.lineTo(p1x, p1y); ctx.stroke();
        for (const p of b.pairs) {
          ctx.lineWidth = ghost ? 1.5 : 2;
          const [wa, wb] = p.wheels.map(q => S(...q));
          const [px, py] = S(...p.pivot);
          ctx.beginPath(); ctx.moveTo(wa[0], wa[1]); ctx.lineTo(px, py); ctx.lineTo(wb[0], wb[1]); ctx.stroke();
          for (const [wx, wy] of [wa, wb]) {
            ctx.lineWidth = ghost ? 1.25 : 1.75;
            ctx.fillStyle = token('--surface');
            ctx.beginPath(); ctx.arc(wx, wy, R * k - 0.75, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
            if (!ghost) {
              ctx.lineWidth = 1.25;
              for (let i = 0; i < 3; i++) {
                const a = -spin + i * (Math.PI * 2 / 3);
                ctx.beginPath(); ctx.moveTo(wx + Math.cos(a) * R * k * 0.3, wy + Math.sin(a) * R * k * 0.3);
                ctx.lineTo(wx + Math.cos(a) * R * k * 0.78, wy + Math.sin(a) * R * k * 0.78); ctx.stroke();
              }
            }
            ctx.fillStyle = ink; ctx.beginPath(); ctx.arc(wx, wy, Math.max(1.5, R * k * 0.14), 0, Math.PI * 2); ctx.fill();
          }
          ctx.fillStyle = token('--surface'); ctx.lineWidth = 1.5;
          ctx.beginPath(); ctx.arc(px, py, 2.6, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
        }
        ctx.fillStyle = token('--surface'); ctx.lineWidth = 1.75;
        ctx.beginPath(); ctx.arc(ax, ay, 4, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
      }
      ctx.globalAlpha = 1;
    }
    drawSide(sides.right, true);

    // body, mast and phone (facing right = forward)
    const corners = [[-G.body_l / 2, G.body_z0], [G.body_l / 2, G.body_z0], [G.body_l / 2, G.body_z0 + G.body_h], [-G.body_l / 2, G.body_z0 + G.body_h]].map(p => S(...p));
    ctx.fillStyle = token('--surface-3'); ctx.strokeStyle = ink; ctx.lineWidth = 1.5; ctx.beginPath();
    corners.forEach(([x, y], i) => (i ? ctx.lineTo(x, y) : ctx.moveTo(x, y))); ctx.closePath(); ctx.fill(); ctx.stroke();
    // the lid seam
    ctx.strokeStyle = line; ctx.lineWidth = 1;
    const [s0x, s0y] = S(-G.body_l / 2, G.body_z0 + G.body_h - 16), [s1x, s1y] = S(G.body_l / 2, G.body_z0 + G.body_h - 16);
    ctx.beginPath(); ctx.moveTo(s0x, s0y); ctx.lineTo(s1x, s1y); ctx.stroke();
    const top = G.body_z0 + G.body_h;
    ctx.strokeStyle = ink; ctx.lineWidth = 2.5; ctx.lineCap = 'round';
    const [m0x, m0y] = S(G.mast_x, top), [m1x, m1y] = S(G.mast_x, top + G.mast_h);
    ctx.beginPath(); ctx.moveTo(m0x, m0y); ctx.lineTo(m1x, m1y); ctx.stroke();
    // iPhone in its cradle, edge-on, tilted back 12°: screen faces back/up, the camera side (front) in ember
    const ph = 72, tilt = 12 * D2R, bz = top + G.mast_h;
    const [q0x, q0y] = S(G.mast_x + 4, bz), [q1x, q1y] = S(G.mast_x + 4 - Math.sin(tilt) * ph, bz + Math.cos(tilt) * ph);
    ctx.lineWidth = Math.max(4, 8 * k); ctx.lineCap = 'butt';
    ctx.beginPath(); ctx.moveTo(q0x, q0y); ctx.lineTo(q1x, q1y); ctx.stroke();
    const nx = (q1y - q0y), ny = -(q1x - q0x), nl = Math.hypot(nx, ny) || 1, o = Math.max(2.5, 4.5 * k);
    ctx.strokeStyle = token('--ember'); ctx.lineWidth = 1.6;
    ctx.beginPath(); ctx.moveTo(q0x + (q1x - q0x) * 0.62 - nx / nl * o, q0y + (q1y - q0y) * 0.62 - ny / nl * o);
    ctx.lineTo(q0x + (q1x - q0x) * 0.92 - nx / nl * o, q0y + (q1y - q0y) * 0.92 - ny / nl * o); ctx.stroke();
    ctx.lineCap = 'round';

    drawSide(sides.left, false);

    // labels
    ctx.font = `11px ${token('--font')}`; ctx.fillStyle = faint; ctx.textBaseline = 'alphabetic';
    ctx.textAlign = 'right'; ctx.fillText('front →', w - 16, h - 10);
    ctx.textAlign = 'left'; ctx.fillText('left side · right side ghosted', 16, h - 10);
    if (!tele.joints) { ctx.textAlign = 'center'; ctx.fillText('Waiting for joint angles…', w / 2, 16); }

    // rear view inset: roll (+ = left side up), only when the telemetry has it
    if (!s || !Number.isFinite(s.roll_deg)) return;
    const roll = s.roll_deg * D2R;
    const ix = w - 56, iy = h - 82, iw = 54;
    ctx.save(); ctx.translate(ix, iy); ctx.rotate(-roll);
    ctx.fillStyle = ink; ctx.beginPath(); ctx.roundRect(-iw / 2, -8, iw, 14, 3); ctx.fill();
    ctx.fillStyle = token('--surface'); ctx.strokeStyle = ink; ctx.lineWidth = 1.5;
    for (const sx of [-iw / 2 - 2, iw / 2 + 2]) { ctx.beginPath(); ctx.roundRect(sx - 4, 6, 8, 14, 3); ctx.fill(); ctx.stroke(); }
    ctx.restore();
    ctx.strokeStyle = line; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(ix - 40, iy + 25.5); ctx.lineTo(ix + 40, iy + 25.5); ctx.stroke();
    ctx.fillStyle = faint; ctx.textAlign = 'center'; ctx.font = `10px ${token('--font')}`;
    ctx.fillText('from behind', ix, iy + 40);
  });
}

// ================================================================ crab
/** Leg states from joints: [{fk, stance}] (stance = foot within 6 mm of the lowest foot). */
export function crabLegs(J, r = robot('crab')) {
  const phys = { ...CRAB.physical, ...CRAB_GEOM, ...(r?.physical || {}) };
  const angles = r?.layout?.leg_angles_deg || CRAB.layout.leg_angles_deg;
  const legs = angles.map((deg, i) => ({ i, deg, fk: crabLegFK(phys, deg, J[`leg${i}_coxa`] || 0, J[`leg${i}_femur`] || 0, J[`leg${i}_tibia`] || 0) }));
  const ground = Math.min(...legs.map(l => l.fk.zFoot));
  for (const l of legs) l.stance = l.fk.zFoot - ground < 6;
  return { legs, phys };
}

export function crabDiagram(canvas, { onLegs } = {}) {
  let lastJ = -1, lastW = 0, lastTheme = '', lastDrive = '';
  return onFrame(() => {
    if (!canvas.isConnected || canvas.offsetParent === null) return;
    const r = canvas.getBoundingClientRect(), d = store.get('drive') || {};
    const dk = `${d.v}|${d.vy}|${d.w}`;
    if (tele.jointsVersion === lastJ && r.width === lastW && themeKey() === lastTheme && dk === lastDrive) return;
    lastJ = tele.jointsVersion; lastW = r.width; lastTheme = themeKey(); lastDrive = dk;
    const f = fitCanvas(canvas); if (!f) return;
    const { ctx, w, h } = f;
    ctx.clearRect(0, 0, w, h);
    const J = jointMap() || {};
    const { legs, phys } = crabLegs(J);
    onLegs?.(legs);
    const ink = token('--text'), faint = token('--text-3'), ember = token('--ember');
    const far = Math.max(150, ...legs.map(l => Math.hypot(...l.fk.foot)));
    const k = Math.min(w - 32, h - 40) / (2 * far * 1.18);
    const cx = w / 2, cy = (h - 14) / 2 + 4;
    // body frame (x forward = up, y left = left) -> screen
    const S = ([x, y]) => [cx - y * k, cy - x * k];

    // stance support polygon (the body is statically stable while its centre is inside)
    const stance = legs.filter(l => l.stance).sort((a, b) => Math.atan2(a.fk.foot[1], a.fk.foot[0]) - Math.atan2(b.fk.foot[1], b.fk.foot[0]));
    if (stance.length >= 3) {
      ctx.fillStyle = token('--surface-2'); ctx.strokeStyle = token('--line-2'); ctx.lineWidth = 1;
      ctx.beginPath(); stance.forEach((l, i) => { const [x, y] = S(l.fk.foot); i ? ctx.lineTo(x, y) : ctx.moveTo(x, y); });
      ctx.closePath(); ctx.fill(); ctx.stroke();
    }
    // legs: stance in ink, feet planted; swing in ember, feet hollow (in the air)
    ctx.lineCap = 'round'; ctx.lineJoin = 'round';
    for (const l of legs) {
      const pts = [l.fk.hip, l.fk.femurJoint, l.fk.knee, l.fk.foot].map(S);
      ctx.strokeStyle = l.stance ? ink : ember;
      ctx.lineWidth = 2.5;
      ctx.beginPath(); pts.forEach(([x, y], i) => (i ? ctx.lineTo(x, y) : ctx.moveTo(x, y))); ctx.stroke();
      ctx.fillStyle = token('--surface'); ctx.lineWidth = 1.5;
      for (const [x, y] of pts.slice(1, 3)) { ctx.beginPath(); ctx.arc(x, y, 2.5, 0, Math.PI * 2); ctx.fill(); ctx.stroke(); }
      const [fx, fy] = pts[3];
      if (l.stance) { ctx.fillStyle = ink; ctx.beginPath(); ctx.arc(fx, fy, 5, 0, Math.PI * 2); ctx.fill(); }
      else { ctx.lineWidth = 2; ctx.fillStyle = token('--surface'); ctx.beginPath(); ctx.arc(fx, fy, 5, 0, Math.PI * 2); ctx.fill(); ctx.stroke(); }
    }
    // body
    const br = (phys.body_diameter / 2) * k;
    ctx.fillStyle = token('--surface-3'); ctx.strokeStyle = ink; ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.arc(cx, cy, br, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
    ctx.fillStyle = token('--text-2'); ctx.font = `600 10px ${token('--mono')}`; ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
    for (const l of legs) { const [x, y] = S(l.fk.hip); ctx.fillText(String(l.i), cx + (x - cx) * 0.8, cy + (y - cy) * 0.8); }
    // phone on top, landscape, seen from above
    ctx.fillStyle = ink;
    ctx.beginPath(); ctx.roundRect(cx - 36 * k, cy - 14 * k, 72 * k, 34 * k, 5 * k); ctx.fill();
    ctx.strokeStyle = ember; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(cx, cy, br + 3, -Math.PI / 2 - 0.32, -Math.PI / 2 + 0.32); ctx.stroke();

    // commanded body velocity (operator), from the body centre
    const st = tele.latest || {};
    const op = Math.abs(d.v || 0) + Math.abs(d.vy || 0) + Math.abs(d.w || 0) > 0;
    const vx = op ? d.v || 0 : (st.cmd_v || 0) / 1000, vy = op ? d.vy || 0 : (st.cmd_vy || 0) / 1000;
    const vmax = robot('crab')?.drive?.max_speed_m_s || 0.15;
    const L = Math.hypot(vx, vy) / vmax * (reach * 0.55) * k;
    if (L > 2) {
      const ang = Math.atan2(vx, -vy);       // screen: up = +x, left = +y
      const r0 = br + 8, ex = cx + Math.cos(ang) * (r0 + L), ey = cy - Math.sin(ang) * (r0 + L);
      ctx.strokeStyle = ember; ctx.fillStyle = ember; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.moveTo(cx + Math.cos(ang) * r0, cy - Math.sin(ang) * r0); ctx.lineTo(ex, ey); ctx.stroke();
      ctx.save(); ctx.translate(ex, ey); ctx.rotate(-ang);
      ctx.beginPath(); ctx.moveTo(4, 0); ctx.lineTo(-6, -5); ctx.lineTo(-6, 5); ctx.closePath(); ctx.fill(); ctx.restore();
    }
    ctx.font = `11px ${token('--font')}`; ctx.fillStyle = faint; ctx.textBaseline = 'alphabetic';
    ctx.textAlign = 'left'; ctx.fillText('↑ front', 16, h - 10);
    ctx.textAlign = 'right'; ctx.fillText('top view', w - 16, h - 10);
    if (!tele.joints) { ctx.textAlign = 'center'; ctx.fillText('Waiting for joint angles…', w / 2, 16); }
  });
}
