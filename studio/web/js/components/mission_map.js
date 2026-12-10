// Missions map: draw a path on a grid, see what it takes in wheel turns, and send the robot along it.
//
//   map        top-down grid in the robot's odometry frame (+x to the right, +y up, like the Live odometry).
//              Waypoints sit on grid intersections; blocked cells are squares to go around. Either can come first.
//   obstacles  the route takes the shortest way round blocked squares. The path as drawn is one colour (ember), a
//              diversion round an obstacle another (--divert), with a marker where the robot leaves the drawn path
//              and where it is back on it. Blocks can be added and removed while the robot drives: it re-routes
//              (`path` obstacles). Obstacles a sensor reports in metres (`obstacles`) are drawn and avoided too.
//   route      Studio plans it (perceptx_studio/pathplan.py, message `path` / `path_plan`): per leg a turn, a
//              distance and the wheel revolutions = distance / (pi x wheel diameter).
//   follow     `path` run -> a mission with one step per leg; the map shows the leg being driven and the line the
//              robot has driven (model.js `odo.track`, Studio's calibrated odometry).
//   distance   one wheel revolution = pi x diameter. Trip distance and revolutions count live; a tape-measure
//              test drive corrects the distance on robots that cannot measure their wheels (no encoders).
import { h, setText, replace, toast, storage, sfmt } from '../ui.js';
import { icon } from '../icons.js';
import { store } from '../store.js';
import { send } from '../ws.js';
import { onFrame, fitCanvas, token } from '../frame.js';
import { odo, resetTrack } from '../model.js';
import { drawRobotTop, hasTail } from './instruments.js';

const D2R = Math.PI / 180;
const CELLS = [[0.1, '10 cm'], [0.25, '25 cm'], [0.5, '50 cm']];
const TOOLS = [['path', 'Path', 'route', 'Click the grid to add waypoints; drag one to move it (1)'],
  ['block', 'Block', 'block', 'Paint squares the robot must go around (2)'],
  ['erase', 'Erase', 'eraser', 'Remove waypoints and blocked squares (3)'],
  ['pan', 'Move', 'hand', 'Drag the map; the mouse wheel zooms (4)']];
const key = (i, j) => `${i},${j}`;
const m2 = (v) => `${v.toFixed(2)} m`;
const turnsText = (v) => (v == null ? '' : `${v.toFixed(2)} rev`);
const themeKey = () => document.documentElement.dataset.themeResolved || '';
let reqN = 0;

export function missionMap(ws) {
  const id = ws.id, name = () => ws.desc()?.name || 'the robot';
  // ---------------------------------------------------------------- state
  const saved = storage.get(`path.draft.${id}`, null) || {};
  const S = {
    cell: CELLS.some(([c]) => c === saved.cell) ? saved.cell : 0.25,
    waypoints: Array.isArray(saved.waypoints) ? saved.waypoints.filter(w => Array.isArray(w) && w.length === 2) : [],
    blocked: new Set(Array.isArray(saved.blocked) ? saved.blocked : []),
    loop: !!saved.loop, rejoin: saved.rejoin !== false, name: saved.name || '',
    tool: 'path', view: { cx: 0, cy: 0, k: 0 }, plan: null, hover: null, drag: null, undo: [], dirty: true, userView: false,
  };
  const persist = () => storage.set(`path.draft.${id}`, { cell: S.cell, waypoints: S.waypoints, blocked: [...S.blocked], loop: S.loop, rejoin: S.rejoin, name: S.name });
  const snapshot = () => ({ waypoints: S.waypoints.map(w => w.slice()), blocked: new Set(S.blocked) });
  function commit(before) {
    if (before) { S.undo.push(before); if (S.undo.length > 60) S.undo.shift(); }
    S.dirty = true; S.showLast = null; persist(); renderTools();
    if (running()) send({ type: 'path', action: 'obstacles', blocked: blockedList() });   // the robot is on its way: it re-routes
    else requestPlan();
  }
  const pose = () => { const o = odo.latest; return o ? { x: o.x, y: o.y, h: o.heading_deg * D2R } : { x: 0, y: 0, h: 0 }; };
  const running = () => (store.get('missions') || []).find(m => (m.robot || id) === id && m.path && (m.status === 'running' || m.status === 'queued')) || null;
  // the run that just ended stays on the map (drawn path, diversions, where they part and meet) until the path is edited
  const shownRun = () => { if (!S.showLast) return null; const m = lastPathMission(); return m && m.id === S.showLast ? m : null; };
  const lastPathMission = () => (store.get('missions') || []).find(m => (m.robot || id) === id && m.path) || null;

  // ---------------------------------------------------------------- planning (on the Studio host)
  let planTimer = 0, planReq = 0, plannedAt = null;
  function requestPlan(delay = 90) {
    clearTimeout(planTimer);
    planTimer = setTimeout(() => {
      if (!S.waypoints.length) { S.plan = null; S.dirty = true; renderRoute(); return; }
      planReq = ++reqN; plannedAt = pose();
      send({ type: 'path', action: 'plan', req: planReq, cell: S.cell, waypoints: S.waypoints, blocked: blockedList(), loop: S.loop, rejoin: S.rejoin });
    }, delay);
  }
  const blockedList = () => [...S.blocked].map(k => k.split(',').map(Number));
  const offPlan = store.on('pathPlan', (p) => {
    if (!p || p.req !== planReq || (p.robot && p.robot !== id)) return;
    S.plan = p; S.dirty = true; renderRoute();
  });
  // the route starts at the robot: plan again when it has moved (not while a mission drives it)
  const rePlan = setInterval(() => {
    if (!S.waypoints.length || running() || !plannedAt || root.offsetParent === null) return;
    const p = pose();
    if (Math.hypot(p.x - plannedAt.x, p.y - plannedAt.y) > 0.04 || Math.abs(p.h - plannedAt.h) > 0.06) requestPlan(0);
  }, 700);

  // ---------------------------------------------------------------- canvas
  const canvas = h('canvas.mm-canvas', { tabindex: '0', role: 'application', 'aria-label': 'Path map. Click to add waypoints.' });
  const readout = h('span.mm-readout.num');
  const hint = h('span.mm-hint');
  const SX = (x) => S.w / 2 + (x - S.view.cx) * S.view.k, SY = (y) => S.h / 2 - (y - S.view.cy) * S.view.k;
  const WX = (px) => S.view.cx + (px - S.w / 2) / S.view.k, WY = (py) => S.view.cy - (py - S.h / 2) / S.view.k;
  const snap = (v) => Math.round(v / S.cell) * S.cell;
  const fix = (v) => +v.toFixed(4);

  function extent() {
    const p = pose();
    let x0 = p.x, x1 = p.x, y0 = p.y, y1 = p.y;
    const add = (x, y) => { if (x < x0) x0 = x; if (x > x1) x1 = x; if (y < y0) y0 = y; if (y > y1) y1 = y; };
    for (const w of S.waypoints) add(w[0], w[1]);
    for (const k of S.blocked) { const [i, j] = k.split(',').map(Number); add(i * S.cell, j * S.cell); add((i + 1) * S.cell, (j + 1) * S.cell); }
    for (const r of S.plan?.route || []) add(r[0], r[1]);
    const T = odo.track;
    for (let i = Math.max(0, T.length - 800); i < T.length; i++) add(T[i][0], T[i][1]);
    return { x0, x1, y0, y1 };
  }
  function fit() {
    if (!S.w) return;
    const e = extent();
    const min = Math.max(2.5, S.w / 350);     // a big screen shows more floor, not bigger squares
    const spanX = Math.max(min, (e.x1 - e.x0) + 1.2), spanY = Math.max(min * S.h / S.w, (e.y1 - e.y0) + 1.2);
    S.view.k = Math.min(S.w / spanX, S.h / spanY);
    S.view.cx = (e.x0 + e.x1) / 2; S.view.cy = (e.y0 + e.y1) / 2;
    S.userView = false; S.dirty = true;
  }
  function centreOnRobot() { const p = pose(); S.view.cx = p.x; S.view.cy = p.y; S.userView = true; S.dirty = true; }

  let lastOdo = -1, lastTheme = '', lastMission = '';
  const stop = onFrame(() => {
    if (!canvas.isConnected || canvas.offsetParent === null) return;
    const r = canvas.getBoundingClientRect();
    const run = running(), mk = run ? `${run.id}|${run.path.leg}|${run.status}` : '';
    if (!S.dirty && odo.version === lastOdo && r.width === S.w && r.height === S.h && themeKey() === lastTheme && mk === lastMission) return;
    const f = fitCanvas(canvas); if (!f) return;
    const first = !S.w || !S.view.k;
    S.w = f.w; S.h = f.h;
    if (first) fit();
    lastOdo = odo.version; lastTheme = themeKey(); lastMission = mk; S.dirty = false;
    // keep the robot on screen while a mission drives it
    const p = pose();
    if (run && !S.drag && (SX(p.x) < 40 || SX(p.x) > S.w - 40 || SY(p.y) < 40 || SY(p.y) > S.h - 40)) { S.view.cx = p.x; S.view.cy = p.y; }
    draw(f.ctx, p, run);
  });

  function draw(ctx, p, run) {
    const { w, h: H } = S, k = S.view.k, c = S.cell;
    ctx.clearRect(0, 0, w, H);
    const xa = WX(0), xb = WX(w), ya = WY(H), yb = WY(0);
    // ---- grid: cells, then metres
    const line = (x1, y1, x2, y2) => { ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x2, y2); ctx.stroke(); };
    ctx.lineWidth = 1;
    if (c * k >= 7) {
      ctx.strokeStyle = token('--plot-grid');
      for (let i = Math.ceil(xa / c); i * c <= xb; i++) { const x = Math.round(SX(i * c)) + 0.5; line(x, 0, x, H); }
      for (let j = Math.ceil(ya / c); j * c <= yb; j++) { const y = Math.round(SY(j * c)) + 0.5; line(0, y, w, y); }
    }
    const major = k >= 46 ? 1 : k >= 18 ? 2 : 5;
    ctx.strokeStyle = token('--line-2'); ctx.globalAlpha = 0.7;
    for (let i = Math.ceil(xa / major); i * major <= xb; i++) { const x = Math.round(SX(i * major)) + 0.5; line(x, 0, x, H); }
    for (let j = Math.ceil(ya / major); j * major <= yb; j++) { const y = Math.round(SY(j * major)) + 0.5; line(0, y, w, y); }
    ctx.globalAlpha = 1;
    // metre labels along the top and the left
    ctx.fillStyle = token('--text-3'); ctx.font = `10px ${token('--mono')}`; ctx.textBaseline = 'top'; ctx.textAlign = 'left';
    for (let i = Math.ceil(xa / major); i * major <= xb; i++) ctx.fillText(`${i * major} m`, SX(i * major) + 4, 4);
    ctx.textBaseline = 'bottom';
    for (let j = Math.ceil(ya / major); j * major <= yb; j++) if (SY(j * major) > 22 && SY(j * major) < H - 44) ctx.fillText(`${j * major} m`, 4, SY(j * major) - 3);
    // ---- origin
    ctx.strokeStyle = token('--text-2'); ctx.lineWidth = 1.25;
    line(SX(0) - 7, SY(0), SX(0) + 7, SY(0)); line(SX(0), SY(0) - 7, SX(0), SY(0) + 7);
    // ---- blocked cells
    if (S.blocked.size) {
      ctx.fillStyle = token('--text'); ctx.globalAlpha = 0.26;
      for (const kk of S.blocked) {
        const [i, j] = kk.split(',').map(Number);
        const x = SX(i * c), y = SY((j + 1) * c);
        if (x > w || y > H || x + c * k < 0 || y + c * k < 0) continue;
        ctx.beginPath(); ctx.roundRect(x + 1, y + 1, c * k - 2, c * k - 2, Math.min(4, c * k / 5)); ctx.fill();
      }
      ctx.globalAlpha = 1;
    }
    // ---- obstacles reported in metres (a sensor): dashed outline, to tell them from the squares drawn by hand
    for (const ob of store.get('obstacles') || []) {
      const x = SX(ob.x - ob.w / 2), y = SY(ob.y + ob.h / 2), bw = ob.w * k, bh = ob.h * k;
      if (x > w || y > H || x + bw < 0 || y + bh < 0) continue;
      ctx.fillStyle = token('--text'); ctx.globalAlpha = 0.2; ctx.fillRect(x, y, bw, bh); ctx.globalAlpha = 1;
      ctx.strokeStyle = token('--text-2'); ctx.lineWidth = 1.25; ctx.setLineDash([4, 3]); ctx.strokeRect(x + 0.5, y + 0.5, bw - 1, bh - 1); ctx.setLineDash([]);
    }
    // ---- hover: the intersection (path) or the square (block / erase) under the pointer
    if (S.hover && !S.drag) {
      if (S.tool === 'path') {
        ctx.strokeStyle = token('--ember'); ctx.lineWidth = 1.5; ctx.globalAlpha = 0.7;
        ctx.beginPath(); ctx.arc(SX(snap(S.hover.x)), SY(snap(S.hover.y)), 7, 0, Math.PI * 2); ctx.stroke(); ctx.globalAlpha = 1;
      } else if (S.tool !== 'pan') {
        const i = Math.floor(S.hover.x / c), j = Math.floor(S.hover.y / c);
        ctx.strokeStyle = token(S.tool === 'erase' ? '--danger' : '--text-2'); ctx.lineWidth = 1.5;
        ctx.strokeRect(SX(i * c) + 1, SY((j + 1) * c) + 1, c * k - 2, c * k - 2);
      }
    }
    // ---- places
    ctx.font = `11px ${token('--font')}`; ctx.textBaseline = 'middle';
    for (const pl of store.get('places') || []) {
      const px = SX(pl.x), py = SY(pl.y);
      if (px < -40 || px > w + 40 || py < -20 || py > H + 20) continue;
      ctx.strokeStyle = token('--text-2'); ctx.lineWidth = 1.25;
      ctx.beginPath(); ctx.arc(px, py, 4, 0, Math.PI * 2); ctx.stroke();
      ctx.fillStyle = token('--text-2'); ctx.textAlign = 'left'; ctx.fillText(pl.name, px + 9, py);
    }
    // ---- the line the robot has driven
    const T = odo.track;
    if (T.length > 1) {
      ctx.strokeStyle = token('--text'); ctx.lineWidth = 2; ctx.lineJoin = 'round'; ctx.lineCap = 'round'; ctx.globalAlpha = 0.75;
      ctx.beginPath(); ctx.moveTo(SX(T[0][0]), SY(T[0][1]));
      for (let i = 1; i < T.length; i++) ctx.lineTo(SX(T[i][0]), SY(T[i][1]));
      ctx.lineTo(SX(p.x), SY(p.y)); ctx.stroke(); ctx.globalAlpha = 1;
    }
    // ---- planned route (dashed) / the route being followed (legs done solid)
    const live = run || shownRun();
    const P = live ? live.path : S.plan?.ok ? S.plan : null;
    const ember = token('--ember'), divert = token('--divert'), wpsNow = live ? live.path.waypoints : S.waypoints;
    // labels never sit on a waypoint's number or on each other: one that would is left out (zoom in to see it)
    const taken = wpsNow.map(wp => [SX(wp[0]) - 13, SY(wp[1]) - 13, 26, 26]);
    const room = (x, y, bw, bh) => {
      if (taken.some(r => x < r[0] + r[2] && x + bw > r[0] && y < r[1] + r[3] && y + bh > r[1])) return false;
      taken.push([x, y, bw, bh]); return true;
    };
    if (P?.legs?.length) {
      const doneTo = live ? live.path.leg : -1;
      // the stretch of the drawn path each diversion skips: thin dots in the path's colour
      ctx.lineCap = 'round'; ctx.lineJoin = 'round';
      for (const dv of P.diversions || []) {
        const sk = dv.skipped || [dv.from, dv.to];
        ctx.strokeStyle = ember; ctx.lineWidth = 1.75; ctx.globalAlpha = 0.75; ctx.setLineDash([1, 6]);
        ctx.beginPath(); ctx.moveTo(SX(sk[0][0]), SY(sk[0][1]));
        for (let q = 1; q < sk.length; q++) ctx.lineTo(SX(sk[q][0]), SY(sk[q][1]));
        ctx.stroke(); ctx.setLineDash([]); ctx.globalAlpha = 1;
      }
      ctx.lineWidth = 2.5;
      P.legs.forEach((lg, i) => {
        const a = lg.from, b = lg.to;
        ctx.strokeStyle = lg.divert ? divert : ember;
        ctx.setLineDash(live && i <= doneTo ? [] : [7, 6]);
        ctx.globalAlpha = live && i < doneTo ? (lg.divert ? 0.85 : 0.4) : 1;     // a diversion stays readable once driven
        line(SX(a[0]), SY(a[1]), SX(b[0]), SY(b[1]));
        ctx.setLineDash([]); ctx.globalAlpha = 1;
        // direction arrow + distance on legs long enough to carry them
        const len = Math.hypot(b[0] - a[0], b[1] - a[1]) * k;
        if (len > 44) {
          const mx = (SX(a[0]) + SX(b[0])) / 2, my = (SY(a[1]) + SY(b[1])) / 2, ang = Math.atan2(-(b[1] - a[1]), b[0] - a[0]);
          ctx.save(); ctx.translate(mx, my); ctx.rotate(ang);
          ctx.fillStyle = lg.divert ? divert : ember; ctx.beginPath(); ctx.moveTo(6, 0); ctx.lineTo(-4, -4.5); ctx.lineTo(-4, 4.5); ctx.closePath(); ctx.fill();
          ctx.restore();
          if (len > 80) {
            const txt = lg.wheel_turns != null ? `${lg.distance_m.toFixed(2)} m · ${lg.wheel_turns.toFixed(2)} rev` : `${lg.distance_m.toFixed(2)} m`;
            ctx.font = `10px ${token('--mono')}`; ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
            const tw = ctx.measureText(txt).width + 10, ox = -Math.sin(ang) * 13, oy = Math.cos(ang) * 13;
            if (!room(mx + ox - tw / 2, my + oy - 8, tw, 16)) return;
            ctx.fillStyle = token('--surface'); ctx.globalAlpha = 0.92;
            ctx.beginPath(); ctx.roundRect(mx + ox - tw / 2, my + oy - 8, tw, 16, 5); ctx.fill(); ctx.globalAlpha = 1;
            ctx.fillStyle = token('--text-2'); ctx.fillText(txt, mx + ox, my + oy + 0.5);
          }
        }
      });
      // where the robot leaves the drawn path (ring) and where it is back on it (dot)
      for (const dv of P.diversions || []) {
        const ax = SX(dv.from[0]), ay = SY(dv.from[1]), bx = SX(dv.to[0]), by = SY(dv.to[1]);
        ctx.lineWidth = 2; ctx.strokeStyle = divert;
        ctx.fillStyle = token('--surface'); ctx.beginPath(); ctx.arc(ax, ay, 5.5, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
        if (dv.rejoins !== false) {      // false: the diversion ends beside a blocked waypoint, not back on the path
          ctx.fillStyle = divert; ctx.beginPath(); ctx.arc(bx, by, 5.5, 0, Math.PI * 2); ctx.fill();
          ctx.strokeStyle = token('--surface'); ctx.lineWidth = 1.5; ctx.stroke();
        }
        if (Math.hypot(bx - ax, by - ay) > 90) {
          ctx.font = `10px ${token('--mono')}`; ctx.textBaseline = 'middle';
          const tag = (txt, x, y) => {
            const tw = ctx.measureText(txt).width + 10;
            if (!room(x - tw / 2, y - 8, tw, 16)) return;
            ctx.fillStyle = token('--surface'); ctx.globalAlpha = 0.92; ctx.beginPath(); ctx.roundRect(x - tw / 2, y - 8, tw, 16, 5); ctx.fill(); ctx.globalAlpha = 1;
            ctx.fillStyle = divert; ctx.textAlign = 'center'; ctx.fillText(txt, x, y + 0.5);
          };
          // labels on the side away from the diversion, and not on top of a waypoint's number
          const mid = dv.points[Math.floor(dv.points.length / 2)];
          let nx = (ax + bx) / 2 - SX(mid[0]), ny = (ay + by) / 2 - SY(mid[1]);
          const nl = Math.hypot(nx, ny) || 1; nx = nx / nl * 19; ny = ny / nl * 15;
          const nearWp = (x, y) => wpsNow.some(wp => Math.hypot(SX(wp[0]) - x, SY(wp[1]) - y) < 30);
          if (!nearWp(ax, ay)) tag('leave', ax + nx, ay + ny);
          if (dv.rejoins !== false && !nearWp(bx, by)) tag('rejoin', bx + nx, by + ny);
        }
      }
      // a waypoint against a block: the free spot beside it where the robot goes instead
      for (const ad of P.adjusted || []) {
        const wp = wpsNow[ad.waypoint - 1] || (P.true_route || [])[ad.waypoint]; if (!wp) continue;
        ctx.strokeStyle = divert; ctx.lineWidth = 1.25; ctx.setLineDash([2, 3]);
        line(SX(wp[0]), SY(wp[1]), SX(ad.at[0]), SY(ad.at[1])); ctx.setLineDash([]);
        ctx.lineWidth = 2; ctx.fillStyle = token('--surface');
        ctx.beginPath(); ctx.rect(SX(ad.at[0]) - 5, SY(ad.at[1]) - 5, 10, 10); ctx.fill(); ctx.stroke();
      }
    } else if (S.waypoints.length && !live) {
      // no route (blocked / unreachable): still show the order
      ctx.strokeStyle = token('--danger'); ctx.lineWidth = 1.5; ctx.setLineDash([3, 5]);
      ctx.beginPath(); ctx.moveTo(SX(p.x), SY(p.y));
      for (const wp of S.waypoints) ctx.lineTo(SX(wp[0]), SY(wp[1]));
      ctx.stroke(); ctx.setLineDash([]);
    }
    // ---- waypoints, numbered
    const wps = live ? live.path.waypoints : S.waypoints;
    ctx.font = `600 11px ${token('--font')}`; ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
    wps.forEach((wp, i) => {
      const px = SX(wp[0]), py = SY(wp[1]), last = i === wps.length - 1;
      const at = live ? live.path.legs.findIndex(l => l.waypoint === i + 1) : -1;
      const reached = live ? at >= 0 && at < live.path.leg : false;
      ctx.beginPath(); ctx.arc(px, py, 10, 0, Math.PI * 2);
      const moved = (P?.adjusted || []).some(a => a.waypoint === i + 1), out = (P?.skipped_waypoints || []).includes(i + 1);
      ctx.fillStyle = out ? token('--surface') : last || reached ? ember : token('--surface'); ctx.fill();
      ctx.strokeStyle = out ? token('--danger') : ember; ctx.lineWidth = 2; ctx.setLineDash(moved || out ? [3, 3] : []); ctx.stroke(); ctx.setLineDash([]);
      ctx.fillStyle = out ? token('--danger') : last || reached ? '#fff' : token('--text'); ctx.fillText(String(i + 1), px, py + 0.5);
    });
    // ---- robot: its real footprint (track wide); arrowhead = front, tail = back
    const o = odo.latest;
    const track = (o?.track_mm || 150) / 1000;
    ctx.save(); ctx.translate(SX(p.x), SY(p.y)); ctx.rotate(-p.h);
    drawRobotTop(ctx, k, track, { tail: hasTail() });
    if (o && o.measured === false && o.holding) {      // no wheel sensing and standing: the map is holding still on purpose
      ctx.strokeStyle = token('--text-3'); ctx.lineWidth = 1; ctx.setLineDash([3, 4]);
      ctx.beginPath(); ctx.arc(0, 0, Math.max(20, track * k * 0.95), 0, Math.PI * 2); ctx.stroke(); ctx.setLineDash([]);
    }
    ctx.restore();
    // ---- scale bar
    const barM = [0.1, 0.25, 0.5, 1, 2, 5].find(v => v * k >= 60) || 5;
    const bx = 14, by = H - 14;
    ctx.strokeStyle = token('--text-3'); ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(bx, by - 4); ctx.lineTo(bx, by); ctx.lineTo(bx + barM * k, by); ctx.lineTo(bx + barM * k, by - 4); ctx.stroke();
    ctx.fillStyle = token('--text-3'); ctx.textAlign = 'left'; ctx.textBaseline = 'bottom'; ctx.font = `10px ${token('--mono')}`;
    ctx.fillText(barM < 1 ? `${barM * 100} cm` : `${barM} m`, bx, by - 6);
  }

  // ---------------------------------------------------------------- pointer
  const at = (e) => { const r = canvas.getBoundingClientRect(); return { px: e.clientX - r.left, py: e.clientY - r.top }; };
  const hitWaypoint = (px, py) => S.waypoints.findIndex(w => Math.hypot(SX(w[0]) - px, SY(w[1]) - py) < 13);
  const cellAt = (px, py) => key(Math.floor(WX(px) / S.cell), Math.floor(WY(py) / S.cell));
  const locked = () => { if (running()) { toast('Stop the mission to change the waypoints. Blocks can be added and removed while it drives.', { tone: 'warn' }); return true; } return false; };
  const sensedAt = (px, py) => { const x = WX(px), y = WY(py); return (store.get('obstacles') || []).find(o => Math.abs(x - o.x) <= o.w / 2 && Math.abs(y - o.y) <= o.h / 2) || null; };

  canvas.addEventListener('contextmenu', (e) => {
    e.preventDefault();
    const { px, py } = at(e), i = hitWaypoint(px, py);
    if (i >= 0 && !locked()) { const b = snapshot(); S.waypoints.splice(i, 1); commit(b); }
  });
  canvas.addEventListener('pointerdown', (e) => {
    canvas.focus({ preventScroll: true });
    const { px, py } = at(e);
    const pan = e.button === 1 || S.tool === 'pan' || e.shiftKey;
    if (e.button === 2) return;
    canvas.setPointerCapture(e.pointerId);
    if (pan) { S.drag = { kind: 'pan', px, py, cx: S.view.cx, cy: S.view.cy }; canvas.classList.add('is-panning'); return; }
    if (S.tool === 'path') {
      if (locked()) return;
      const i = hitWaypoint(px, py);
      S.drag = i >= 0 ? { kind: 'move', i, before: snapshot(), moved: false } : { kind: 'add', px, py };
    } else {
      const k0 = cellAt(px, py), before = snapshot();
      const on = S.tool === 'block' ? !S.blocked.has(k0) : false;
      S.drag = { kind: 'paint', on, before, changed: false };
      paint(px, py);
    }
  });
  function paint(px, py) {
    const d = S.drag, kk = cellAt(px, py);
    if (S.tool === 'erase') {
      const i = running() ? -1 : hitWaypoint(px, py);      // waypoints stay while the robot follows them
      if (i >= 0) { S.waypoints.splice(i, 1); d.changed = true; }
      if (S.blocked.delete(kk)) d.changed = true;
      const ob = sensedAt(px, py);
      if (ob && !d.gone?.has(ob.id)) { (d.gone ||= new Set()).add(ob.id); send({ type: 'obstacle', action: 'remove', id: ob.id }); }
    } else if (d.on && !S.blocked.has(kk)) { S.blocked.add(kk); d.changed = true; } else if (!d.on && S.blocked.delete(kk)) d.changed = true;
    S.dirty = true;
  }
  canvas.addEventListener('pointermove', (e) => {
    const { px, py } = at(e), d = S.drag;
    S.hover = { x: WX(px), y: WY(py) }; S.dirty = true;
    setText(readout, `x ${sfmt(S.tool === 'path' ? snap(S.hover.x) : S.hover.x, 2)}  y ${sfmt(S.tool === 'path' ? snap(S.hover.y) : S.hover.y, 2)} m`);
    if (!d) { canvas.style.cursor = S.tool === 'pan' ? 'grab' : S.tool === 'path' && hitWaypoint(px, py) >= 0 ? 'move' : 'crosshair'; return; }
    if (d.kind === 'pan') { S.view.cx = d.cx - (px - d.px) / S.view.k; S.view.cy = d.cy + (py - d.py) / S.view.k; S.userView = true; }
    else if (d.kind === 'move') {
      const nx = fix(snap(WX(px))), ny = fix(snap(WY(py)));
      const w = S.waypoints[d.i];
      if (w[0] !== nx || w[1] !== ny) { w[0] = nx; w[1] = ny; d.moved = true; requestPlan(40); }
    } else if (d.kind === 'paint') paint(px, py);
  });
  const endDrag = (e) => {
    const d = S.drag; S.drag = null; canvas.classList.remove('is-panning');
    if (!d) return;
    const { px, py } = at(e);
    if (d.kind === 'add' && Math.hypot(px - d.px, py - d.py) < 6) {
      const x = fix(snap(WX(px))), y = fix(snap(WY(py)));
      const lastW = S.waypoints[S.waypoints.length - 1];
      if (lastW && lastW[0] === x && lastW[1] === y) return;
      const b = snapshot(); S.waypoints.push([x, y]); commit(b);
    } else if (d.kind === 'move' && d.moved) commit(d.before);
    else if (d.kind === 'paint' && d.changed) commit(d.before);
  };
  canvas.addEventListener('pointerup', endDrag);
  canvas.addEventListener('pointercancel', () => { S.drag = null; canvas.classList.remove('is-panning'); });
  canvas.addEventListener('pointerleave', () => { S.hover = null; S.dirty = true; setText(readout, ''); });
  canvas.addEventListener('wheel', (e) => {
    e.preventDefault();
    const { px, py } = at(e), wx = WX(px), wy = WY(py);
    S.view.k = Math.max(12, Math.min(900, S.view.k * Math.exp(-e.deltaY * 0.0015)));
    S.view.cx = wx - (px - S.w / 2) / S.view.k; S.view.cy = wy + (py - S.h / 2) / S.view.k;
    S.userView = true; S.dirty = true;
  }, { passive: false });
  canvas.addEventListener('keydown', (e) => {
    if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 'z') { e.preventDefault(); undo(); return; }
    const t = { 1: 'path', 2: 'block', 3: 'erase', 4: 'pan' }[e.key];
    if (t) { setTool(t); return; }
    if (e.key === 'f') fit();
    if ((e.key === 'Backspace' || e.key === 'Delete') && S.waypoints.length && !locked()) { const b = snapshot(); S.waypoints.pop(); commit(b); }
  });

  function undo() {
    if (locked()) return;
    const u = S.undo.pop(); if (!u) return;
    S.waypoints = u.waypoints; S.blocked = u.blocked; commit(null);
  }
  function clearAll() {
    if (locked() || (!S.waypoints.length && !S.blocked.size)) return;
    const b = snapshot(); S.waypoints = []; S.blocked = new Set(); S.name = ''; nameIn.value = ''; commit(b);
  }
  function setCell(c) {
    if (c === S.cell || locked()) return;
    const b = snapshot(), old = S.cell, nb = new Set();
    for (const kk of S.blocked) {           // re-draw the blocked squares on the new grid
      const [i, j] = kk.split(',').map(Number), e = 1e-6;
      for (let a = Math.floor((i * old + e) / c); a <= Math.floor(((i + 1) * old - e) / c); a++)
        for (let q = Math.floor((j * old + e) / c); q <= Math.floor(((j + 1) * old - e) / c); q++) nb.add(key(a, q));
    }
    S.cell = c; S.blocked = nb;
    S.waypoints = S.waypoints.map(w => [fix(snap(w[0])), fix(snap(w[1]))]).filter((w, i, a) => !i || w[0] !== a[i - 1][0] || w[1] !== a[i - 1][1]);
    commit(b); renderTools();
  }
  function setTool(t) { S.tool = t; S.dirty = true; renderTools(); }

  // ---------------------------------------------------------------- toolbar
  const toolSeg = h('div.seg.mm-tools', { role: 'radiogroup', 'aria-label': 'Map tool' },
    TOOLS.map(([k, label, ic, tip]) => h('button', { type: 'button', 'data-k': k, title: tip, onclick: () => setTool(k) }, icon(ic), h('span', label))));
  const cellSeg = h('div.seg', { role: 'radiogroup', 'aria-label': 'Grid size' },
    CELLS.map(([c, label]) => h('button', { type: 'button', 'data-c': String(c), title: `Grid squares of ${label}`, onclick: () => setCell(c) }, label)));
  const ib = (ic, label, fn) => h('button.btn.btn-sm.btn-quiet.btn-icon', { type: 'button', title: label, 'aria-label': label, onclick: fn }, icon(ic));
  const undoBtn = ib('undo', 'Undo (Ctrl+Z)', undo), clearBtn = ib('trash', 'Clear the path and the blocked squares', clearAll);
  function renderTools() {
    toolSeg.querySelectorAll('button').forEach(b => b.setAttribute('aria-pressed', String(b.dataset.k === S.tool)));
    cellSeg.querySelectorAll('button').forEach(b => b.setAttribute('aria-pressed', String(Number(b.dataset.c) === S.cell)));
    undoBtn.disabled = !S.undo.length; clearBtn.disabled = !S.waypoints.length && !S.blocked.size;
    setText(hint, { path: 'Click to add a waypoint · drag to move · right-click to remove', block: 'Click or drag to block squares, before or after the path, even while the robot drives; the route goes round them',
      erase: 'Click or drag over waypoints, blocked squares and sensed obstacles', pan: 'Drag to move the map · wheel to zoom' }[S.tool]);
  }
  const mapCard = h('section.card.mm-map',
    h('div.card-head.mm-bar', toolSeg, h('span.mm-gap'), h('span.faint.mm-lbl', 'Grid'), cellSeg, undoBtn, clearBtn,
      ib('fit', 'Fit the path in view (F)', fit), ib('target', `Centre on ${name()}`, centreOnRobot),
      ib('reset', 'Clear the driven line', () => { resetTrack(); S.dirty = true; })),
    h('div.mm-stage', canvas, h('div.mm-foot', hint, readout)));

  // ---------------------------------------------------------------- route card
  const geomLine = h('p.mm-geom'), noteLine = h('p.mm-note'), legList = h('ol.mm-legs.scroll-y'), totals = h('div.mm-totals');
  const statusTag = h('span.tag'), runBtn = h('button.btn.btn-primary', { type: 'button' }), loopSw = h('button.switch', { type: 'button', role: 'switch',
    title: 'After the last waypoint, drive back to where it started', onclick: () => { if (locked()) return; S.loop = !S.loop; S.showLast = null; persist(); requestPlan(0); renderRoute(); } }, h('span.track'), h('span', 'Return to start'));
  const rejoinSw = h('button.switch', { type: 'button', role: 'switch',
    title: 'On: keep to the drawn line and leave it only to get round an obstacle, coming back onto it behind the obstacle. Off: the shortest way from waypoint to waypoint.',
    onclick: () => { if (locked()) return; S.rejoin = !S.rejoin; S.showLast = null; persist(); requestPlan(0); renderRoute(); } }, h('span.track'), h('span', 'Rejoin the line'));
  const divLine = h('p.mm-divs'), warnLine = h('p.mm-warn');
  runBtn.addEventListener('click', () => {
    const run = running();
    if (run) { send({ type: 'mission', action: 'abort', id: run.id }); return; }
    S.showLast = null;
    if (!S.plan?.ok) { toast(S.waypoints.length ? (S.plan?.error || 'No route yet') : 'Click the map to add waypoints first', { tone: 'warn' }); return; }
    send({ type: 'path', action: 'run', name: S.name, cell: S.cell, waypoints: S.waypoints, blocked: blockedList(), loop: S.loop, rejoin: S.rejoin });
  });

  function legRow(lg, state) {
    const t = Math.abs(lg.turn_deg);
    const turn = t < 3 ? 'Straight on' : `${lg.turn_deg > 0 ? 'Left' : 'Right'} ${t.toFixed(0)}°`;
    return h('li.mm-leg' + (state ? '.is-' + state : '') + (lg.divert ? '.is-divert' : ''), { title: lg.divert ? 'Diversion round an obstacle' : '' },
      h('span.mm-leg-n.num', String(lg.n)),
      h('span.mm-leg-turn', { title: lg.spin_wheel_turns != null && t >= 3 ? `Turning on the spot: each wheel ${lg.spin_wheel_turns.toFixed(2)} revolutions, in opposite directions` : '' }, turn),
      h('span.num.mm-leg-d', m2(lg.distance_m)),
      h('span.num.mm-leg-r', turnsText(lg.wheel_turns)));
  }
  function renderRoute() {
    const run = running(), was = run ? null : shownRun(), o = store.get('odom'), P = run ? run.path : was ? was.path : S.plan, g = P?.geometry || o;
    loopSw.setAttribute('aria-checked', String(S.loop)); loopSw.disabled = !!run;
    rejoinSw.setAttribute('aria-checked', String(run ? !!run.path.rejoin : S.rejoin)); rejoinSw.disabled = !!run;
    setText(geomLine, g?.wheel_diameter_mm ? `Wheel ${+g.wheel_diameter_mm.toFixed(1)} mm · one revolution = ${Math.round(g.circumference_mm)} mm · track ${Math.round(g.track_mm || 0)} mm`
      : `${name()} has no wheels: distances only.`);
    if (run) {
      const n = run.path.legs.length, i = Math.max(0, run.path.leg);
      const wait = run.path.waiting;
      statusTag.className = 'tag ' + (wait ? 'danger' : 'ember'); setText(statusTag, wait ? 'Blocked, waiting' : i < n ? `Leg ${i + 1} of ${n}` : 'Finishing');
      setText(noteLine, wait ? `No way through (${wait}). Remove a block, or stop the mission.` : run.path.reroutes ? `Re-routed ${run.path.reroutes === 1 ? 'once' : run.path.reroutes + ' times'} for obstacles on the way.` : '');
      replace(runBtn, icon('stop'), h('span', 'Stop')); runBtn.className = 'btn btn-danger';
      replace(legList, run.path.legs.map((lg, q) => legRow(lg, q < run.path.leg ? 'done' : q === run.path.leg ? 'now' : '')));
      legList.querySelector('.is-now')?.scrollIntoView({ block: 'nearest' });
    } else if (was) {
      const [txt, tone] = { done: ['Done', 'ok'], failed: ['Failed', 'danger'], aborted: ['Stopped', ''] }[was.status] || [was.status, ''];
      statusTag.className = 'tag' + (tone ? ' ' + tone : ''); setText(statusTag, txt);
      replace(runBtn, icon('play'), h('span', 'Follow path')); runBtn.className = 'btn btn-primary'; runBtn.disabled = !S.plan?.ok;
      replace(legList, was.path.legs.map((lg, q) => legRow(lg, q < was.path.leg ? 'done' : '')));
      const rr = was.path.reroutes;
      setText(noteLine, `${was.status !== 'done' && was.report?.text ? was.report.text + ' ' : ''}The last run is shown${rr ? `, re-routed ${rr === 1 ? 'once' : rr + ' times'} for obstacles` : ''}. Follow path starts again from where ${name()} stands.`);
    } else {
      const last = lastPathMission();
      const [txt, tone] = !S.waypoints.length ? ['No path', ''] : S.plan?.ok ? ['Ready', 'ok'] : S.plan ? ['No route', 'danger'] : ['Planning…', ''];
      statusTag.className = 'tag' + (tone ? ' ' + tone : ''); setText(statusTag, txt);
      replace(runBtn, icon('play'), h('span', 'Follow path')); runBtn.className = 'btn btn-primary'; runBtn.disabled = !S.plan?.ok;
      if (!S.waypoints.length) replace(legList, h('li.mm-empty', icon('route'), h('strong', 'Draw a path'), h('p', `Click the grid to place waypoints, and use Block for obstacles, in either order. ${name()} drives the path and takes the shortest way round anything blocking it.`)));
      else if (S.plan?.ok) replace(legList, S.plan.legs.map(lg => legRow(lg, '')));
      else replace(legList, h('li.mm-empty', icon('octagon'), h('strong', 'No route'), h('p', S.plan?.error ? S.plan.error[0].toUpperCase() + S.plan.error.slice(1) + '.' : 'Working it out…')));
      if (last && last.status !== 'done' && last.report?.text && Date.now() / 1000 - (last.t || 0) < 600) setText(noteLine, `Last run ${last.status}: ${last.report.text}`); else setText(noteLine, '');
    }
    const t = P?.totals;
    const warns = (run || was || S.plan?.ok) ? (P?.warnings || []) : [];
    setText(warnLine, warns.map(w => w[0].toUpperCase() + w.slice(1) + '.').join(' '));
    const shown = t && (run || was || S.plan?.ok), nd = shown ? (P.diversions || []).length : 0;
    replace(divLine, shown ? [h('span.mm-key', h('i.mm-sw'), 'Path as drawn'),
      h('span.mm-key', h('i.mm-sw.is-divert'), nd ? `${nd} diversion${nd > 1 ? 's' : ''} · +${(t.extra_m || 0).toFixed(2)} m` : 'Diversion: none')] : []);
    replace(totals, shown ? [
      h('div.stat', h('span.faint', 'Distance'), h('span.num.stat-v', m2(t.distance_m))),
      h('div.stat', h('span.faint', 'Wheel rev'), h('span.num.stat-v', t.wheel_turns != null ? t.wheel_turns.toFixed(1) : '–')),
      h('div.stat', h('span.faint', 'Turning'), h('span.num.stat-v', `${Math.round(t.turn_deg)}°`)),
      h('div.stat', h('span.faint', 'About'), h('span.num.stat-v', t.est_s < 90 ? `${Math.round(t.est_s)} s` : `${(t.est_s / 60).toFixed(1)} min`)),
    ] : []);
  }
  const routeCard = h('section.card.mm-route',
    h('div.card-head', h('h2', 'Route'), statusTag),
    h('div.mm-route-body', geomLine,
      h('div.mm-leg-head', h('span', '#'), h('span', 'Turn'), h('span', 'Drive'), h('span', 'Wheel')), legList, divLine, warnLine, totals, noteLine,
      h('div.mm-run', h('div.mm-opts', loopSw, rejoinSw), runBtn)));

  // ---------------------------------------------------------------- distance (odometry) card
  const tripV = h('span.num.stat-v', '0.00 m'), revL = h('span.num.stat-v', '0.00'), revR = h('span.num.stat-v', '0.00'), accV = h('span.num.stat-v', '–');
  const srcLine = h('p.mm-note'), calLine = h('p.mm-geom');
  const calCmd = h('input.field.num', { type: 'number', min: '0.2', max: '5', step: '0.1', value: '1', 'aria-label': 'Test drive distance in metres', title: 'How far the test drive goes (m)' });
  const calMeas = h('input.field.num', { type: 'number', min: '0.05', max: '10', step: '0.01', placeholder: 'tape m', 'aria-label': 'Distance measured with a tape in metres', title: 'What the tape measure says it really drove (m)' });
  const calGo = h('button.btn.btn-sm', { type: 'button', title: 'Drives straight ahead by this distance, as the robot counts it', onclick: () => {
    const d = Math.max(0.2, Math.min(5, Number(calCmd.value) || 1));
    send({ type: 'mission', action: 'start', text: `drive forward ${d} m` });
    toast(`Test drive ${d} m: mark the start, then measure where ${name()} stops`);
  } }, icon('play'), h('span', 'Test drive'));
  const calApply = h('button.btn.btn-sm', { type: 'button', onclick: () => {
    const c = Number(calCmd.value), m = Number(calMeas.value);
    if (!(c > 0) || !(m > 0)) { toast('Enter the distance the tape measure shows', { tone: 'warn' }); calMeas.focus(); return; }
    send({ type: 'odom', action: 'calibrate', commanded_m: c, measured_m: m });
    calMeas.value = ''; toast('Distance calibration saved for ' + name());
  } }, icon('check'), h('span', 'Apply'));
  const calReset = h('button.btn.btn-sm.btn-quiet', { type: 'button', title: 'Back to the wheel diameter alone (x1.000)', onclick: () => send({ type: 'odom', action: 'scale', value: 1 }) }, 'Reset');
  // one strip under the map: what the wheels have done, and the tape-measure calibration
  const odoCard = h('section.card.mm-odo',
    h('div.mm-odo-row',
      h('div.mm-odo-title', h('h2', 'Distance'), calLine),
      h('div.mm-odo-btns',
        h('button.btn.btn-sm.btn-quiet', { type: 'button', title: 'Trip distance and wheel revolutions back to zero', onclick: () => send({ type: 'odom', action: 'trip_reset' }) }, 'Zero trip'),
        h('button.btn.btn-sm.btn-quiet', { type: 'button', title: `Make where ${name()} stands and faces now the map origin`, onclick: () => { if (locked()) return; send({ type: 'odom', action: 'zero' }); resetTrack(); requestPlan(150); } }, 'Origin here')),
      h('span.mm-odo-break'),
      h('div.mm-odo-stats',
        h('div.stat', h('span.faint', 'Trip'), tripV), h('div.stat', h('span.faint', 'Left wheel'), revL),
        h('div.stat', h('span.faint', 'Right wheel'), revR), h('div.stat', { title: 'Forward acceleration from the IMU, gravity removed with the pitch. A cross-check: it shows whether the body really sped up or slowed down.' }, h('span.faint', 'IMU accel'), accV)),
      h('div.mm-cal', { title: 'Calibrate: drive a set distance, measure it with a tape, enter what the tape says' },
        h('span.faint', 'Calibrate'), calCmd, h('span.unit', 'm'), calGo, calMeas, calApply, calReset)),
    srcLine);
  const offOdom = store.on('odom', (o) => {
    if (!o) return;
    const cal = o.scale !== 1 ? ` · calibrated ×${o.scale.toFixed(3)}` : '';
    setText(calLine, o.mm_per_rev ? `One wheel revolution = ${Math.round(o.mm_per_rev)} mm (π × ${+o.wheel_diameter_mm.toFixed(1)} mm)${cal}` : `Distance from the robot's own odometry${cal}`);
    setText(srcLine, o.measured ? 'Wheel turns are counted by the robot (motor steps or encoders). Heading comes from the gyro.'
      : 'No wheel encoders: distance is counted only while a drive is commanded (balancing on the spot and turning are ignored), from what the motors were told to do. A wheel that stalls while driving is not seen. Heading is the gyro.');
    calReset.hidden = o.scale === 1;
    renderRoute();
  }, { now: true });
  let lastOdoTxt = -1;
  const stopOdo = onFrame(() => {
    if (odo.version === lastOdoTxt || root.offsetParent === null) return;
    lastOdoTxt = odo.version;
    const o = odo.latest; if (!o) return;
    setText(tripV, m2(o.trip_m));
    setText(revL, o.revs_left != null ? `${sfmt(o.revs_left, 2)} rev` : '–'); setText(revR, o.revs_right != null ? `${sfmt(o.revs_right, 2)} rev` : '–');
    setText(accV, o.accel_fwd != null ? `${sfmt(o.accel_fwd, 2)} m/s²` : '–');
  });

  // ---------------------------------------------------------------- saved paths
  const nameIn = h('input.field', { type: 'text', placeholder: 'Name this path', 'aria-label': 'Path name', maxlength: 40, value: S.name, oninput: () => { S.name = nameIn.value.trim(); persist(); } });
  const saveForm = h('form.place-add', { onsubmit: (e) => {
    e.preventDefault();
    if (!S.waypoints.length) { toast('Draw a path first', { tone: 'warn' }); return; }
    if (!S.name) { nameIn.focus(); return; }
    send({ type: 'path', action: 'save', name: S.name, cell: S.cell, waypoints: S.waypoints, blocked: blockedList(), loop: S.loop, rejoin: S.rejoin });
    toast(`Saved “${S.name}” for ${name()}`);
  } }, nameIn, h('button.btn', { type: 'submit' }, icon('save'), 'Save'));
  const pathList = h('ul.places');
  function load(p) {
    if (locked()) return;
    const b = snapshot();
    S.cell = CELLS.some(([c]) => c === p.cell) ? p.cell : 0.25;
    S.waypoints = (p.waypoints || []).map(w => [w[0], w[1]]); S.blocked = new Set((p.blocked || []).map(c => key(c[0], c[1])));
    S.loop = !!p.loop; S.rejoin = p.rejoin !== false; S.name = p.name; nameIn.value = p.name;
    commit(b); renderRoute(); setTimeout(fit, 0);
  }
  const offPaths = ws.on('paths', (list) => {
    if (!list?.length) { replace(pathList, h('li.empty', icon('route'), h('strong', 'No saved paths'), h('p', `Paths are kept with ${name()}.`))); return; }
    replace(pathList, list.map(p => h('li.place', icon('route'),
      h('div.place-main', h('span.place-name', p.name), h('span.faint.num', `${p.waypoints.length} waypoints · ${Math.round(p.cell * 100)} cm grid`)),
      h('div.place-actions',
        h('button.btn.btn-sm.btn-quiet', { type: 'button', onclick: () => load(p), title: `Show ${p.name} on the map` }, 'Open'),
        h('button.btn.btn-icon.btn-sm.btn-danger-quiet', { type: 'button', 'aria-label': `Delete ${p.name}`, onclick: () => send({ type: 'path', action: 'delete', id: p.id }) }, icon('trash'))))));
  }, { now: true });
  const savedCard = h('section.card.mm-saved',
    h('div.card-head', h('h2', 'Saved paths'), h('span.sub', 'Per robot')),
    h('div.card-body.places-body', saveForm, h('div.places-scroll.scroll-y', pathList)));

  let ranId = running()?.id || null;
  const offMissions = ws.on('missions', () => {
    const r = running();
    if (r) { ranId = r.id; S.showLast = null; } else if (ranId) { S.showLast = ranId; ranId = null; }
    S.dirty = true; renderRoute();
  });
  const offPlaces = store.on('places', () => { S.dirty = true; });
  const offObstacles = store.on('obstacles', () => { S.dirty = true; if (!running()) requestPlan(0); });

  const root = h('div.mm-grid', h('div.mm-main', mapCard, odoCard), h('div.mm-side', routeCard, savedCard));
  renderTools(); renderRoute(); requestPlan(0);
  return {
    el: root,
    show() { S.dirty = true; requestPlan(0); },
    destroy() { stop(); stopOdo(); offPlan(); offOdom(); offPaths?.(); offMissions?.(); offPlaces(); offObstacles(); clearInterval(rePlan); clearTimeout(planTimer); },
  };
}
