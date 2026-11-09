// Crab Live instrument (Studio plugin, protocol/WORKSPACE_CONTRACT.md).
// Top view: round body, six legs by forward kinematics (coxa / femur / tibia), planted feet with
// their support polygon, swinging legs in ember, and the commanded body velocity as an arrow.
//   mount(el, ctx) -> { update(state, joints), resize(w, h), destroy() }

const GAITS = ['Tripod', 'Ripple', 'Wave'];
const el = (tag, cls, text) => { const e = document.createElement(tag); if (cls) e.className = cls; if (text != null) e.textContent = text; return e; };

// leg conventions (robots/crab/cad/build_crab.py): coxa yaw about +z, 0 = radially out, + = CCW from
// above; femur + lifts the thigh; tibia + folds the shank down relative to the femur
export function legFK(P, legDeg, coxa, femur, tibia) {
  const a = legDeg * Math.PI / 180, yaw = a + coxa;
  const hip = [P.coxa_radius * Math.cos(a), P.coxa_radius * Math.sin(a)];
  const rKnee = P.coxa_length + P.femur_length * Math.cos(femur), zKnee = P.femur_dz + P.femur_length * Math.sin(femur);
  const rFoot = rKnee + P.tibia_length * Math.cos(femur - tibia), zFoot = zKnee + P.tibia_length * Math.sin(femur - tibia);
  const at = (r) => [hip[0] + r * Math.cos(yaw), hip[1] + r * Math.sin(yaw)];
  return { hip, femurJoint: at(P.coxa_length), knee: at(rKnee), foot: at(rFoot), zFoot };
}

export function mount(root, ctx) {
  const robot = ctx.robot || {};
  const P = { body_diameter: 170, coxa_radius: 70, coxa_length: 45, femur_length: 80, tibia_length: 120, femur_dz: -16.5, ...(robot.physical || {}) };
  const angles = robot.layout?.leg_angles_deg || [30, 90, 150, 210, 270, 330];
  const vmax = robot.drive?.max_speed_m_s || 0.15;
  const tok = (n) => ctx.tokens(n);

  const head = el('div', 'inst-head');
  const titles = el('div');
  const sub = el('span', 'inst-sub', 'Six legs, top view');
  titles.append(el('h2', null, 'Legs'), sub);
  const feet = el('div', 'feet-down');
  const down = el('span', 'big-num num', '6');
  feet.append(el('span', 'faint', 'feet down'), down);
  head.append(titles, feet);
  const body = el('div', 'inst-body');
  const canvas = el('canvas', 'inst-canvas');
  canvas.setAttribute('role', 'img');
  canvas.setAttribute('aria-label', 'Top view: crab body and six legs from the joint angles; planted feet filled, lifted legs in orange');
  body.append(canvas);
  const legend = el('div', 'leg-legend');
  for (const [cls, label] of [['lg-stance', 'planted'], ['lg-swing', 'swinging'], ['lg-poly', 'support polygon']]) {
    const s = el('span'); s.append(el('i', cls), document.createTextNode(label)); legend.append(s);
  }
  root.append(head, body, legend);

  let joints = null, state = null, dirty = true, lastDrive = '', lastGait = -1;

  function draw() {
    const d = ctx.drive?.() || {};
    const dk = `${d.v}|${d.vy}|${d.w}`;
    const g = Math.round(ctx.params?.()?.gait ?? 0);
    if (g !== lastGait) { lastGait = g; sub.textContent = `${GAITS[g] || 'Tripod'} gait · top view`; }
    if (!dirty && dk === lastDrive) return;
    dirty = false; lastDrive = dk;
    const r = canvas.getBoundingClientRect();
    if (r.width < 2 || r.height < 2) return;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    if (canvas.width !== Math.round(r.width * dpr) || canvas.height !== Math.round(r.height * dpr)) { canvas.width = Math.round(r.width * dpr); canvas.height = Math.round(r.height * dpr); }
    const c = canvas.getContext('2d'); c.setTransform(dpr, 0, 0, dpr, 0, 0);
    const w = r.width, h = r.height;
    c.clearRect(0, 0, w, h);
    const J = {};
    if (joints) joints.names.forEach((n, i) => { J[n] = joints.angles_rad[i] ?? 0; });
    const legs = angles.map((deg, i) => ({ i, fk: legFK(P, deg, J[`leg${i}_coxa`] || 0, J[`leg${i}_femur`] || 0, J[`leg${i}_tibia`] || 0) }));
    const ground = Math.min(...legs.map(l => l.fk.zFoot));
    for (const l of legs) l.stance = l.fk.zFoot - ground < 6;
    down.textContent = String(legs.filter(l => l.stance).length);

    const ink = tok('--text'), faint = tok('--text-3'), ember = tok('--ember'), surface = tok('--surface');
    const far = Math.max(150, ...legs.map(l => Math.hypot(...l.fk.foot)));
    const k = Math.min(w - 32, h - 40) / (2 * far * 1.18);
    const cx = w / 2, cy = (h - 14) / 2 + 4;
    const S = ([x, y]) => [cx - y * k, cy - x * k];   // body x forward = up, y left = left

    const stance = legs.filter(l => l.stance).sort((a, b) => Math.atan2(a.fk.foot[1], a.fk.foot[0]) - Math.atan2(b.fk.foot[1], b.fk.foot[0]));
    if (stance.length >= 3) {
      c.fillStyle = tok('--surface-2'); c.strokeStyle = tok('--line-2'); c.lineWidth = 1;
      c.beginPath(); stance.forEach((l, i) => { const [x, y] = S(l.fk.foot); i ? c.lineTo(x, y) : c.moveTo(x, y); });
      c.closePath(); c.fill(); c.stroke();
    }
    c.lineCap = 'round'; c.lineJoin = 'round';
    for (const l of legs) {
      const pts = [l.fk.hip, l.fk.femurJoint, l.fk.knee, l.fk.foot].map(S);
      c.strokeStyle = l.stance ? ink : ember; c.lineWidth = 2.5;
      c.beginPath(); pts.forEach(([x, y], i) => (i ? c.lineTo(x, y) : c.moveTo(x, y))); c.stroke();
      c.fillStyle = surface; c.lineWidth = 1.5;
      for (const [x, y] of pts.slice(1, 3)) { c.beginPath(); c.arc(x, y, 2.5, 0, Math.PI * 2); c.fill(); c.stroke(); }
      const [fx, fy] = pts[3];
      if (l.stance) { c.fillStyle = ink; c.beginPath(); c.arc(fx, fy, 5, 0, Math.PI * 2); c.fill(); }
      else { c.lineWidth = 2; c.fillStyle = surface; c.beginPath(); c.arc(fx, fy, 5, 0, Math.PI * 2); c.fill(); c.stroke(); }
    }
    const br = (P.body_diameter / 2) * k;
    c.fillStyle = tok('--surface-3'); c.strokeStyle = ink; c.lineWidth = 1.5;
    c.beginPath(); c.arc(cx, cy, br, 0, Math.PI * 2); c.fill(); c.stroke();
    c.fillStyle = tok('--text-2'); c.font = `600 10px ${tok('--mono')}`; c.textAlign = 'center'; c.textBaseline = 'middle';
    for (const l of legs) { const [x, y] = S(l.fk.hip); c.fillText(String(l.i), cx + (x - cx) * 0.8, cy + (y - cy) * 0.8); }
    c.fillStyle = ink;
    c.beginPath(); c.roundRect(cx - 36 * k, cy - 14 * k, 72 * k, 34 * k, 5 * k); c.fill();
    c.strokeStyle = ember; c.lineWidth = 2;
    c.beginPath(); c.arc(cx, cy, br + 3, -Math.PI / 2 - 0.32, -Math.PI / 2 + 0.32); c.stroke();

    // commanded body velocity: the operator's when driving, else the robot's own command
    const st = state || {};
    const op = Math.abs(d.v || 0) + Math.abs(d.vy || 0) + Math.abs(d.w || 0) > 0;
    const vx = op ? d.v || 0 : (st.cmd_v || 0) / 1000, vy = op ? d.vy || 0 : (st.cmd_vy || 0) / 1000;
    const L = Math.hypot(vx, vy) / vmax * (far * 0.55) * k;
    if (L > 2) {
      const ang = Math.atan2(vx, -vy), r0 = br + 8, ex = cx + Math.cos(ang) * (r0 + L), ey = cy - Math.sin(ang) * (r0 + L);
      c.strokeStyle = ember; c.fillStyle = ember; c.lineWidth = 2;
      c.beginPath(); c.moveTo(cx + Math.cos(ang) * r0, cy - Math.sin(ang) * r0); c.lineTo(ex, ey); c.stroke();
      c.save(); c.translate(ex, ey); c.rotate(-ang);
      c.beginPath(); c.moveTo(4, 0); c.lineTo(-6, -5); c.lineTo(-6, 5); c.closePath(); c.fill(); c.restore();
    }
    c.font = `11px ${tok('--font')}`; c.fillStyle = faint; c.textBaseline = 'alphabetic';
    c.textAlign = 'left'; c.fillText('↑ front', 16, h - 10);
    c.textAlign = 'right'; c.fillText('top view', w - 16, h - 10);
    if (!joints) { c.textAlign = 'center'; c.fillText('Waiting for joint angles…', w / 2, 16); }
  }

  return {
    update(s, j) { if (j !== joints || s !== state) { joints = j; state = s; dirty = true; } draw(); },
    resize() { dirty = true; },
    theme() { dirty = true; },
    destroy() { root.replaceChildren(); },
  };
}
