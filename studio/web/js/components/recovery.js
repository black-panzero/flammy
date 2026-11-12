// Live instruments for robots that send IMU / ACTUATORS (docs/FLAMY_SKILLS_PLAN.md §3.2, §3.5) — Flamy now:
//   imuTile()        accel (g) and gyro (°/s) sparklines with x/y/z readouts, fused pitch / roll, accel trust
//   driveBars(canvas) per wheel: measured speed (ink) and commanded thrust (ember); duty in the legend
//   recoveryPanel()  state badge, the get-up phase strip (detect → stand push → swing up → catch → balance, with
//                    the times of the last get-up; the push reads "Front push" when the front leg did it), one row per
//                    kickstand (rear, and front when ACTUATORS carries it) with its angle + Stow / Deploy / Auto, the
//                    rest angle of either stand, skill buttons
// UI -> server: {type:'stand', mode:'stow'|'deploy'|'auto', angle_deg, which:'rear'|'front'|'both'},
//               {type:'skill', skill, skill_id, action:'start'|'stop', arg}
import { h, setText, sfmt, timeAgo } from '../ui.js';
import { icon } from '../icons.js';
import { store } from '../store.js';
import { onFrame, fitCanvas, token } from '../frame.js';
import { tele, imu, SKILL_IDS, now } from '../model.js';
import { send } from '../ws.js';
import { STATE_UI } from '../data/flamy.js';
import { descriptor } from '../workspace.js';

const theme = () => document.documentElement.dataset.themeResolved || '';
const AXES = [['x', '--plot-1'], ['y', '--plot-2'], ['z', '--plot-3']];

// ---------------------------------------------------------------- sparkline over imu.t
function sparkline(canvas, rings, { window = 6, minRange = 1 } = {}) {
  let lastV = -1, lastW = 0, lastTheme = '', lo = -minRange, hi = minRange;
  return () => {
    if (!canvas.isConnected || canvas.offsetParent === null) return;
    const r = canvas.getBoundingClientRect();
    if (imu.version === lastV && r.width === lastW && theme() === lastTheme) return;
    lastV = imu.version; lastW = r.width; lastTheme = theme();
    const f = fitCanvas(canvas); if (!f) return;
    const { ctx, w, h: H } = f;
    ctx.clearRect(0, 0, w, H);
    const T = imu.t, n = T.len;
    const tNow = n ? T.at(n - 1) : 0, t0 = tNow - window;
    let k0 = n - 1; while (k0 > 0 && T.at(k0 - 1) >= t0) k0--;
    let a = -minRange, b = minRange;
    for (const [ring] of rings) for (let k = k0; k < n; k++) { const v = ring.at(k); if (Number.isFinite(v)) { if (v < a) a = v; if (v > b) b = v; } }
    const m = Math.max(Math.abs(a), Math.abs(b)) * 1.1;
    lo += (-m - lo) * 0.2; hi += (m - hi) * 0.2;
    const Y = (v) => 2 + (H - 4) * (1 - (v - lo) / (hi - lo || 1));
    const X = (t) => ((t - t0) / window) * w;
    ctx.strokeStyle = token('--line-2'); ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(0, Math.round(Y(0)) + 0.5); ctx.lineTo(w, Math.round(Y(0)) + 0.5); ctx.stroke();
    if (n < 2) return;
    for (const [ring, color] of rings) {
      ctx.strokeStyle = token(color); ctx.lineWidth = 1.25; ctx.lineJoin = 'round'; ctx.beginPath();
      let pen = false;
      for (let k = k0; k < n; k++) {
        const v = ring.at(k); if (!Number.isFinite(v)) { pen = false; continue; }
        const x = X(T.at(k)), y = Y(v);
        if (pen) ctx.lineTo(x, y); else { ctx.moveTo(x, y); pen = true; }
      }
      ctx.stroke();
    }
  };
}

export function imuTile({ tabs } = {}) {
  const V = {};
  const vals = (key, unit) => h('div.imu-vals', AXES.map(([ax, c]) => {
    V[key + ax] = h('span.num');
    return h('span.imu-val', h('i.imu-sw', { style: { background: `var(${c})` } }), h('span.faint', ax), V[key + ax]);
  }), h('span.unit.imu-unit', unit));
  const accC = h('canvas.imu-spark', { role: 'img', 'aria-label': 'Accelerometer x, y, z over the last 6 seconds' });
  const gyrC = h('canvas.imu-spark', { role: 'img', 'aria-label': 'Gyro x, y, z over the last 6 seconds' });
  V.pitch = h('span.num.imu-big'); V.roll = h('span.num.imu-big'); V.trust = h('span.num');
  const trustBar = h('i');
  const sub = h('span.inst-sub.num', 'g · °/s');
  const el = h('section.card.inst.inst-imu',
    h('div.inst-head', h('div', h('h2', 'IMU'), sub), tabs || null),
    h('div.imu-body',
      h('div.imu-row', h('span.imu-k', 'Accel'), h('div.imu-spark-wrap', accC), vals('a', 'g')),
      h('div.imu-row', h('span.imu-k', 'Gyro'), h('div.imu-spark-wrap', gyrC), vals('g', '°/s')),
      h('div.imu-foot',
        h('div.imu-fused', h('span.faint', 'Pitch'), V.pitch),
        h('div.imu-fused', h('span.faint', 'Roll'), V.roll),
        h('div.imu-trust', h('span.faint', 'Accel trust'), h('div.imu-trust-row', h('div.progress.imu-trust-bar', trustBar), V.trust)))));
  const drawA = sparkline(accC, [[imu.ax, '--plot-1'], [imu.ay, '--plot-2'], [imu.az, '--plot-3']], { minRange: 1.1 });
  const drawG = sparkline(gyrC, [[imu.gx, '--plot-1'], [imu.gy, '--plot-2'], [imu.gz, '--plot-3']], { minRange: 20 });
  let lastV = -1, rxT = [];
  const off = onFrame(() => {
    if (!el.isConnected || el.offsetParent === null) return;
    drawA(); drawG();
    if (imu.version === lastV) return;
    lastV = imu.version;
    const m = imu.latest; if (!m) return;
    const t = performance.now(); rxT.push(t); while (rxT.length && rxT[0] < t - 1000) rxT.shift();
    for (const [ax] of AXES) { setText(V['a' + ax], sfmt(m['a' + ax] ?? NaN, 2)); setText(V['g' + ax], sfmt(m['g' + ax] ?? NaN, 1)); }
    setText(V.pitch, m.pitch == null ? '—' : `${sfmt(m.pitch, 1)}°`);
    setText(V.roll, m.roll == null ? '—' : `${sfmt(m.roll, 1)}°`);
    const tr = m.trust ?? NaN;
    setText(V.trust, Number.isFinite(tr) ? `${Math.round(tr * 100)}%` : '—');
    trustBar.style.setProperty('--v', Number.isFinite(tr) ? tr : 0);
    setText(sub, `g · °/s · ${rxT.length} Hz`);
  });
  return { el, destroy: off };
}

// ---------------------------------------------------------------- wheels: speed + thrust
export function driveBars(canvas) {
  let lastV = -1, lastA = -1, lastW = 0, lastTheme = '', aMax = 3;
  return onFrame(() => {
    if (!canvas.isConnected || canvas.offsetParent === null) return;
    const r = canvas.getBoundingClientRect();
    if (tele.version === lastV && imu.actVersion === lastA && r.width === lastW && theme() === lastTheme) return;
    lastV = tele.version; lastA = imu.actVersion; lastW = r.width; lastTheme = theme();
    const f = fitCanvas(canvas); if (!f) return;
    const { ctx, w, h: H } = f;
    ctx.clearRect(0, 0, w, H);
    const s = tele.latest, a = imu.act;
    const vmax = Number(store.get('params')?.max_speed_mm_s) || 900;
    const th = [a?.thrust_l ?? 0, a?.thrust_r ?? 0];
    aMax += (Math.max(3, Math.abs(th[0]) * 1.2, Math.abs(th[1]) * 1.2) - aMax) * 0.1;
    const groups = [[s?.v_left ?? 0, th[0], 'L'], [s?.v_right ?? 0, th[1], 'R']];
    const top = 6, bot = H - 18, mid = (top + bot) / 2, half = (bot - top) / 2;
    const gw = w / 2, bw = Math.min(22, gw * 0.26), gap = Math.max(4, bw * 0.35);
    ctx.font = `10px ${token('--font')}`; ctx.textAlign = 'center'; ctx.textBaseline = 'alphabetic';
    groups.forEach(([v, t, lab], g) => {
      const cx = gw * g + gw / 2;
      const bars = [[cx - gap / 2 - bw, v / vmax, '--plot-1', 'v'], [cx + gap / 2, t / aMax, '--ember', 'a']];
      for (const [x, k, col, l] of bars) {
        ctx.fillStyle = token('--surface-2');
        ctx.beginPath(); ctx.roundRect(x, top, bw, bot - top, 6); ctx.fill();
        const kk = Math.max(-1, Math.min(1, k || 0)), hh = Math.abs(kk) * half;
        ctx.fillStyle = token(col);
        if (hh > 0.5) { ctx.beginPath(); ctx.roundRect(x + 3, kk > 0 ? mid - hh : mid, bw - 6, hh, 3); ctx.fill(); }
        ctx.fillStyle = token('--text-3'); ctx.fillText(l, x + bw / 2, H - 5);
      }
      ctx.strokeStyle = token('--line-2'); ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(cx - gap / 2 - bw - 3, Math.round(mid) + 0.5); ctx.lineTo(cx + gap / 2 + bw + 3, Math.round(mid) + 0.5); ctx.stroke();
      // commanded speed tick
      if (s) {
        const kc = Math.max(-1, Math.min(1, (s.cmd_v || 0) / vmax)), y = Math.round(mid - kc * half) + 0.5;
        ctx.strokeStyle = token('--ember'); ctx.lineWidth = 2;
        ctx.beginPath(); ctx.moveTo(cx - gap / 2 - bw - 3, y); ctx.lineTo(cx - gap / 2 + 3, y); ctx.stroke();
      }
    });
  });
}

// ---------------------------------------------------------------- stand, skills, how it got up
const STEPS = [[1, 'Detect'], [2, 'Push'], [3, 'Swing up'], [4, 'Catch'], [5, 'Balance']];
const SKILLS = [
  ['get_up', 'Get up', 0], ['rest_down', 'Rest down', 0], ['spin_in_place', 'Spin 360°', 360],
  ['turn_left', 'Turn left 90°', 90], ['turn_right', 'Turn right 90°', 90],
];

export function recoveryPanel() {
  const badge = h('span.chip', h('span.dot'), h('span.lbl', '—'));
  const lastLine = h('span.faint.rec-last');
  const PH_TITLE = ['', 'Detect the fall and which side is down', 'A stand pushes the body up (rear lying back, front face down)',
    'Wheels swing it upright', 'Balance loop catches it', 'Balancing'];
  const stepEls = STEPS.map(([p, label]) => {
    const t = h('span.num.ph-t', ''), lab = h('span.ph-label', label);
    const li = h('li.ph', { 'data-p': String(p), title: PH_TITLE[p] }, h('i.ph-bar'), lab, t);
    li._t = t; li._lab = lab; li._base = label; return li;
  });
  const strip = h('ol.phase-strip', { 'aria-label': 'Get-up phases' }, stepEls);
  // one row per kickstand: rear (stand_*), front (front_stand_*, only when the robot reports it)
  const REST = {   // the rest angle each stand holds, from the ground (param id, name, slider range)
    rear: { id: 26, name: 'stand_rest_deg', min: 1, max: 60, def: 45 },
    front: { id: 33, name: 'front_rest_deg', min: 30, max: 60, def: 50 },
  };
  const standRow = (which, label) => {
    const now_ = h('span.num.stand-big', '—'), cmd = h('span.faint.num.stand-cmd', '');
    const seg = h('div.seg.stand-seg', { role: 'group', 'aria-label': `${label} stand` },
      [['stow', 'Stow'], ['deploy', 'Deploy'], ['auto', 'Auto']].map(([m, l]) => h('button', { 'data-m': m, 'aria-pressed': 'false', onclick: () => standMode(which, m) }, l)));
    const el = h('div.stand-row', { 'data-which': which }, h('div.stand-read', h('span.faint', label), h('div', now_, cmd)), seg);
    return { el, now: now_, cmd, seg };
  };
  const rearRow = standRow('rear', 'Stand'), frontRow = standRow('front', 'Front stand');
  frontRow.el.hidden = true;
  let restWhich = 'rear';
  const rest = h('input.range', { type: 'range', min: 1, max: 60, step: 1, value: 45, 'aria-label': 'Rest angle from the ground' });
  const restOut = h('span.num.slider-out', '45°');
  const restSeg = h('div.seg.rest-which', { role: 'group', 'aria-label': 'Rest angle of' },
    [['rear', 'Rear'], ['front', 'Front']].map(([k, l]) => h('button', { 'data-k': k, 'aria-pressed': String(k === 'rear'), onclick: () => setRestWhich(k) }, l)));
  restSeg.hidden = true;
  const restRow = h('div.slider-row.rest-row', h('span.faint', 'Rest angle'), restSeg, rest, restOut);
  const updRest = () => {
    const R = REST[restWhich];
    setText(restOut, `${rest.value}°`); rest.style.setProperty('--p', `${((rest.value - R.min) / (R.max - R.min)) * 100}%`);
  };
  function setRestWhich(k) {
    restWhich = k;
    const R = REST[k];
    rest.min = R.min; rest.max = R.max;
    rest.value = store.get('params')?.[R.name] ?? R.def;
    rest.setAttribute('aria-label', `${k === 'front' ? 'Front' : 'Rear'} stand rest angle from the ground`);
    restSeg.querySelectorAll('button').forEach(b => b.setAttribute('aria-pressed', String(b.dataset.k === k)));
    updRest();
  }
  // A parking leg (an MG90S stand: Flamy 1, 2, 3) has one lean, set by its hard stop: no rest angle to choose.
  const parksOnly = () => { const p = descriptor()?.physical || {}; return p.stand_park_deg != null || p.park_lean_deg != null; };
  const syncRest = () => { restRow.hidden = parksOnly(); };
  store.on('robotId', syncRest, { now: true }); store.on('descRev', syncRest);
  rest.addEventListener('input', updRest); updRest();
  rest.addEventListener('change', () => {
    const v = Number(rest.value), R = REST[restWhich];
    send({ type: 'param_set', id: R.id, name: R.name, value: v });
    const dep = restWhich === 'front' ? imu.act?.front_cmd : imu.act?.stand_cmd;
    if ((dep ?? 0) > 1) send({ type: 'stand', mode: 'deploy', angle_deg: v, which: restWhich });
  });
  store.on('params', (p) => { const v = p?.[REST[restWhich].name]; if (v != null && document.activeElement !== rest) { rest.value = v; updRest(); } }, { now: true });
  function standMode(which, m) {
    send({ type: 'stand', mode: m, angle_deg: m === 'deploy' && which === restWhich && !restRow.hidden ? Number(rest.value) : 0, which });
  }

  const skillBtns = SKILLS.map(([k, l, arg]) => h('button.btn.btn-sm.skill-btn', { 'data-k': k, 'aria-pressed': 'false', onclick: () => send({ type: 'skill', skill: k, skill_id: SKILL_IDS[k], action: 'start', arg }) }, l));
  const stopBtn = h('button.btn.btn-sm.skill-btn.skill-stop', { onclick: () => send({ type: 'skill', skill: imu.act?.skill || 'balance', skill_id: imu.act?.skill_id || 0, action: 'stop', arg: 0 }) }, icon('stop'), 'Stop');

  const el = h('div.recovery',
    h('div.rec-top', badge, lastLine),
    strip,
    rearRow.el, frontRow.el,
    restRow,
    h('div.skill-grid', skillBtns, stopBtn));

  let lastA = -1, lastRec = null, lastState = '';
  const renderStrip = () => {
    const rec = store.get('recovery') || {};
    const g = rec.cur?.kind === 'getup' ? rec.cur : rec.lastGetup;
    const live = rec.cur?.kind === 'getup';
    const phase = imu.act?.phase || 0;
    for (const li of stepEls) {
      const p = Number(li.dataset.p), t = g?.marks?.[p];
      if (p === 2) {   // the face-down get-up pushes with the front leg
        setText(li._lab, g?.side === 'front' ? 'Front' : li._base);
        li.title = g?.side === 'front' ? 'The front stand levers the body up from face down' : PH_TITLE[2];
      }
      const st = live && phase === p ? 'active' : t != null ? 'done' : 'todo';
      li.dataset.st = st;
      setText(li._t, t != null && g ? `+${(t - g.start).toFixed(1)} s` : '');
    }
    strip.dataset.fail = g && g.ok === false ? '1' : '';
    if (live) setText(lastLine, `Getting up · ${(now() - g.start).toFixed(1)} s`);
    else if (g) setText(lastLine, `Last get-up ${g.ok === false ? 'failed' : `took ${((g.end ?? g.start) - g.start).toFixed(1)} s`} · ${timeAgo(g.wall)}`);
    else setText(lastLine, 'No get-up yet. Disarm to rest, arm to get up.');
  };
  store.on('recovery', renderStrip, { now: true });
  setInterval(() => { if (el.offsetParent !== null && !store.get('recovery')?.cur) renderStrip(); }, 5000);

  const off = onFrame(() => {
    if (!el.isConnected || el.offsetParent === null) return;
    const s = store.get('robot');
    if (s && s.state_name !== lastState) {
      lastState = s.state_name;
      const ui = STATE_UI[s.state_name] || { label: s.state_name || '—', tone: '' };
      badge.className = 'chip' + (s.state_name === 'getting_up' ? ' tone-ember' : ui.tone ? ' tone-' + ui.tone : '');
      setText(badge.querySelector('.lbl'), ui.label);
    }
    const rc = store.get('recovery')?.cur;
    if (rc?.kind === 'getup') setText(lastLine, `Getting up · ${(now() - rc.start).toFixed(1)} s`);
    else if (rc?.kind === 'rest') setText(lastLine, `Lowering onto the stand · ${(now() - rc.start).toFixed(1)} s`);
    if (imu.actVersion === lastA) return;
    lastA = imu.actVersion;
    const a = imu.act; if (!a) return;
    const showRow = (row, v, c) => {
      setText(row.now, v == null ? '—' : `${v.toFixed(1)}°`);
      setText(row.cmd, c == null ? '' : ` → ${c.toFixed(0)}°`);
      const dep = (c ?? v ?? 0) > 1;
      row.seg.querySelectorAll('button').forEach(b => b.setAttribute('aria-pressed', String(b.dataset.m === (dep ? 'deploy' : 'stow'))));
    };
    showRow(rearRow, a.stand, a.stand_cmd);
    const hasFront = a.front != null;
    if (frontRow.el.hidden === hasFront) {
      frontRow.el.hidden = !hasFront; restSeg.hidden = !hasFront; restRow.classList.toggle('has-which', hasFront);
      setText(rearRow.el.querySelector('.stand-read .faint'), hasFront ? 'Rear stand' : 'Stand');
      if (!hasFront && restWhich === 'front') setRestWhich('rear');
    }
    if (hasFront) showRow(frontRow, a.front, a.front_cmd);
    skillBtns.forEach(b => b.setAttribute('aria-pressed', String(!!a.skill_id && b.dataset.k === a.skill)));
    if (a.phase !== lastRec) { lastRec = a.phase; renderStrip(); }
  });
  return { el, destroy: off };
}
