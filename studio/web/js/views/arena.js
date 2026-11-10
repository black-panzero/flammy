// Training arena: a separate facility next to Simulate & Train. A large 3D view of the robot on terrain
// in MuJoCo while a skill trains or is evaluated, the reward per episode, the episode list, and the robot's
// skills (installed, and candidates from training runs that can be promoted onto the robot).
//
// UI -> server (docs/FLAMY_SKILLS_PLAN.md §3.5):
//   {type:'arena', action:'start', job | scenario, terrain, speed}   job = a training job kind, scenario = a skill to evaluate
//   {type:'arena', action:'stop'}
//   {type:'arena', action:'speed', speed}                           playback speed while running (extension)
//   {type:'skills'}                                                  ask for the skill list
//   {type:'skill_promote', job, name}
// server -> UI: arena_scene, arena_frame (model.js folds frames into episodes), arena (status), skills
import { h, setText, replace, toast, timeAgo } from '../ui.js';
import { icon } from '../icons.js';
import { store } from '../store.js';
import { onFrame, fitCanvas, token } from '../frame.js';
import { arena, resetArena, PHASES } from '../model.js';
import { send } from '../ws.js';
import { arenaView } from '../components/arena_view.js';
import { human, pageHead, metricLabel, metricText } from './common.js';

const TERRAINS = ['flat', 'rough', 'rocks', 'step', 'ramp'];
const SPEEDS = [[0.25, '¼×'], [0.5, '½×'], [1, '1×'], [2, '2×'], [4, '4×']];
const DEFAULT_SKILLS = ['balance', 'get_up', 'rest_down', 'turn_left', 'turn_right'];

export function arenaPage(ws) {
  const id = ws.id, D0 = ws.desc() || {};
  const head = pageHead('Training arena', `${D0.name || id} in MuJoCo. Watch skills train and get evaluated on different terrain.`);
  const runChip = h('span.chip', h('span.dot'), h('span.lbl', 'Idle'));
  head.el.append(runChip);

  // ---------- 3D stage ----------
  const view = arenaView(ws);
  const hud = {};
  const hudItem = (k, label) => { hud[k] = h('span.num'); return h('div.arena-hud-item', h('span.faint', label), hud[k]); };
  const hudEl = h('div.arena-hud', hudItem('terrain', 'Terrain'), hudItem('episode', 'Episode'), hudItem('reward', 'Return'), hudItem('phase', 'Phase'), hudItem('t', 'Time'));
  const followBtn = h('button.btn.btn-sm.cad-tool', { 'aria-pressed': 'true', title: 'Follow the robot (F)', onclick: () => { view.setFollow(!view.follow); followBtn.setAttribute('aria-pressed', String(view.follow)); } }, icon('target'), 'Follow');
  const resetBtn = h('button.btn.btn-sm.btn-icon.btn-quiet.cad-tool', { title: 'Reset view (R, double-click)', 'aria-label': 'Reset view', onclick: () => view.resetView() }, icon('reset'));
  const idleNote = h('div.arena-idle', h('strong', 'The arena is empty'), h('p', 'Pick a skill or a training job and a terrain, then press Start.'));
  const stage = h('section.card.arena-stage-card', { 'aria-label': 'Arena 3D view' },
    h('div.arena-stage', view.el, hudEl, h('div.arena-tools', followBtn, resetBtn), idleNote,
      h('span.cad-hint.arena-hint', 'Drag to orbit · scroll to zoom · F follow · R reset')));

  // ---------- reward chart ----------
  const chartC = h('canvas.arena-chart-canvas', { role: 'img', 'aria-label': 'Return per episode, running mean, and the current episode' });
  const chartSub = h('span.inst-sub.num');
  const chartCard = h('section.card.arena-chart',
    h('div.inst-head', h('div', h('h2', 'Reward'), chartSub),
      h('div.legend', h('span', h('i.sw.s1'), 'episode return'), h('span', h('i.sw.s2'), 'mean of 10'), h('span', h('i.sw.s3.dash'), 'this episode'))),
    h('div.inst-body', chartC));

  // ---------- episodes ----------
  const epBody = h('tbody');
  const epCount = h('span.sub.num');
  const epCard = h('section.card.arena-episodes',
    h('div.card-head', h('h2', 'Episodes'), epCount),
    h('div.card-body.scroll-y', h('table.table.arena-ep-table', h('thead', h('tr', h('th', '#'), h('th.r', 'Return'), h('th.r', 'Length'), h('th', 'Outcome'))), epBody)));

  // ---------- run controls ----------
  const what = h('select.field', { 'aria-label': 'Skill or training job' });
  function fillWhat() {
    const cur = what.value;
    const sk = store.get('skills');
    const skills = sk?.installed?.length ? sk.installed.map(s => s.name) : DEFAULT_SKILLS;
    const jobs = ws.desc()?.training?.jobs || [];
    replace(what,
      h('optgroup', { label: 'Evaluate a skill' }, skills.map(n => h('option', { value: `scenario:${n}` }, human(n)))),
      jobs.length ? h('optgroup', { label: 'Train' }, jobs.map(j => h('option', { value: `job:${j.kind}` }, j.title || human(j.kind)))) : null);
    if (cur && [...what.options].some(o => o.value === cur)) what.value = cur;
  }
  let terrain = 'rough', speed = 1;
  const terrainSeg = h('div.seg.seg-fill', { role: 'group', 'aria-label': 'Terrain' },
    TERRAINS.map(t => h('button', { 'data-t': t, 'aria-pressed': String(t === terrain), onclick: () => setTerrain(t) }, human(t))));
  const speedSeg = h('div.seg.seg-fill', { role: 'group', 'aria-label': 'Playback speed' },
    SPEEDS.map(([v, l]) => h('button', { 'data-v': String(v), 'aria-pressed': String(v === speed), onclick: () => setSpeed(v) }, l)));
  function setTerrain(t) {
    terrain = t;
    terrainSeg.querySelectorAll('button').forEach(b => b.setAttribute('aria-pressed', String(b.dataset.t === t)));
    if (store.get('arena')?.running) start();   // a new terrain is a new run
  }
  function setSpeed(v) {
    speed = v;
    speedSeg.querySelectorAll('button').forEach(b => b.setAttribute('aria-pressed', String(Number(b.dataset.v) === v)));
    if (store.get('arena')?.running) send({ type: 'arena', action: 'speed', speed: v });
  }
  const startBtn = h('button.btn.btn-primary', { onclick: () => start() }, icon('play'), 'Start');
  const stopBtn = h('button.btn', { disabled: true, onclick: () => send({ type: 'arena', action: 'stop' }) }, icon('stop'), 'Stop');
  const runNote = h('p.faint.arena-note');
  function start() {
    const [kind, name] = what.value.split(':');
    resetArena();
    send({ type: 'arena', action: 'start', ...(kind === 'job' ? { job: name } : { scenario: name }), terrain, speed });
    setText(runNote, `${kind === 'job' ? 'Training' : 'Evaluating'} ${human(name).toLowerCase()} on ${terrain} terrain…`);
  }
  const runCard = h('section.card.arena-run',
    h('div.card-head', h('h2', 'Run')),
    h('div.card-body',
      h('div.field-row', h('div.row-label', h('span', 'Skill or job')), what),
      h('div.field-row', h('div.row-label', h('span', 'Terrain')), terrainSeg),
      h('div.field-row', h('div.row-label', h('span', 'Playback')), speedSeg),
      h('div.btn-row', startBtn, stopBtn),
      runNote));

  // ---------- skills ----------
  const skillsBody = h('div.card-body.scroll-y.skills-body');
  const refreshBtn = h('button.btn.btn-sm.btn-icon.btn-quiet', { title: 'Refresh', 'aria-label': 'Refresh skills', onclick: () => send({ type: 'skills' }) }, icon('reset'));
  const skillsCard = h('section.card.arena-skills', h('div.card-head', h('h2', 'Skills'), h('span.sub', `robots/${id}/skills`), refreshBtn), skillsBody);
  const evalText = (ev) => {
    if (!ev || typeof ev !== 'object') return '';
    const [scn, m] = Object.entries(ev)[0] || [];
    if (!m || typeof m !== 'object') return '';
    const parts = Object.entries(m).filter(([, v]) => typeof v === 'number').slice(0, 2).map(([k, v]) => `${metricLabel(k).toLowerCase()} ${metricText(k, v)}`);
    return `${human(scn)}: ${parts.join(' · ')}`;
  };
  function renderSkills(sk) {
    fillWhat();
    if (!sk) { replace(skillsBody, h('p.faint', 'Asking Studio for this robot\'s skills…')); return; }
    const inst = sk.installed || [], cand = sk.candidates || [];
    const row = (s, extra) => h('li.skill-row',
      h('div.skill-main', h('div.skill-title', h('span', s.title || human(s.name)), s.version != null ? h('span.tag', `v${s.version}`) : null, s.kind ? h('span.faint.skill-kind', s.kind) : null),
        h('span.faint.mono.skill-eval', evalText(s.eval) || (s.trained?.algo ? `${s.trained.algo} · ${s.trained.steps ?? '?'} steps` : ''))),
      extra);
    replace(skillsBody,
      h('h3.skills-sub', 'Installed', h('span.faint.num', ` ${inst.length}`)),
      inst.length ? h('ul.skill-list', inst.map(s => row(s, h('span.tag.ok', 'On robot')))) : h('p.faint', 'No skills promoted yet.'),
      h('h3.skills-sub', 'Candidates', h('span.faint.num', ` ${cand.length}`)),
      cand.length ? h('ul.skill-list', cand.map(c => row(c, h('button.btn.btn-sm', {
        title: `Copy ${c.job || ''} into robots/${id}/skills/${c.name}/ and bump its version`,
        onclick: (e) => { e.currentTarget.disabled = true; send({ type: 'skill_promote', job: c.job, name: c.name }); toast(`Promoting ${human(c.name).toLowerCase()} from ${c.job}…`, { icon: icon('sparkle') }); },
      }, 'Promote')))) : h('p.faint', 'Training runs leave candidates here.'));
  }
  ws.on('skills', renderSkills, { now: true });
  ws.on('descRev', fillWhat);
  fillWhat();

  ws.on('arena', (a) => {
    const on = !!a?.running;
    startBtn.disabled = on; stopBtn.disabled = !on;
    runChip.className = 'chip' + (on ? ' tone-ok' : a?.error ? ' tone-danger' : '');
    setText(runChip.querySelector('.lbl'), on ? `Running · ${a.speed ?? speed}×` : a?.error ? 'Error' : 'Idle');
    if (a?.error) setText(runNote, a.error);
    else if (!on && a?.status === 'stopped') setText(runNote, 'Stopped. The last episodes stay in the list.');
    if (a?.terrain && TERRAINS.includes(a.terrain)) { terrain = a.terrain; terrainSeg.querySelectorAll('button').forEach(b => b.setAttribute('aria-pressed', String(b.dataset.t === terrain))); }
  }, { now: true });

  // ---------- per frame: HUD, chart, episode list ----------
  let lastV = -1, lastEpN = -1, lastW = 0, lastTheme = '';
  onFrame(() => {
    if (!ws.active() || root.offsetParent === null) return;
    const f = arena.latest;
    idleNote.hidden = !!f;
    const theme = document.documentElement.dataset.themeResolved || '';
    const r = chartC.getBoundingClientRect();
    if (arena.version === lastV && r.width === lastW && theme === lastTheme) return;
    lastV = arena.version; lastW = r.width; lastTheme = theme;
    if (f) {
      setText(hud.terrain, human(f.terrain || terrain));
      setText(hud.episode, String(f.episode ?? '—'));
      setText(hud.reward, Number(f.reward ?? 0).toFixed(1));
      const ph = typeof f.phase === 'number' ? PHASES[f.phase] : f.phase;
      setText(hud.phase, ph && ph !== 'none' ? human(ph) : '—');
      setText(hud.t, `${Number(arena.cur ? f.t - arena.cur.t0 : f.t || 0).toFixed(1)} s`);
    } else for (const k of Object.keys(hud)) setText(hud[k], '—');
    drawChart();
    const n = arena.episodes.length;
    if (n !== lastEpN) { lastEpN = n; renderEpisodes(); }
  });

  function renderEpisodes() {
    const eps = arena.episodes.slice(-200).reverse();
    setText(epCount, eps.length ? `${arena.episodes.length} done` : '');
    replace(epBody, eps.length ? eps.map(e => h('tr',
      h('td.mono', String(e.episode)), h('td.r.mono', e.ret.toFixed(1)), h('td.r.mono', `${(e.t1 - e.t0).toFixed(1)} s`),
      h('td', e.success === true ? h('span.tag.ok', 'Success') : e.success === false ? h('span.tag.danger', 'Failed') : h('span.faint', human(typeof e.phase === 'number' ? PHASES[e.phase] : e.phase || '—')))))
      : h('tr', h('td', { colspan: 4 }, h('span.faint', 'No finished episodes yet.'))));
  }

  function drawChart() {
    const fc = fitCanvas(chartC); if (!fc) return;
    const { ctx, w, h: H } = fc;
    ctx.clearRect(0, 0, w, H);
    const eps = arena.episodes.slice(-80);
    const trace = arena.trace;
    const padL = 40, padR = 10, padT = 8, padB = 18;
    const pw = w - padL - padR, ph = H - padT - padB;
    let lo = 0, hi = 1;
    for (const e of eps) { lo = Math.min(lo, e.ret); hi = Math.max(hi, e.ret); }
    for (const [, v] of trace) { lo = Math.min(lo, v); hi = Math.max(hi, v); }
    const pad = (hi - lo) * 0.08 || 1; lo -= pad; hi += pad;
    const Y = (v) => padT + ph - ((v - lo) / (hi - lo)) * ph;
    ctx.font = `10px ${token('--mono')}`; ctx.textAlign = 'right'; ctx.textBaseline = 'middle';
    const step = niceStep(hi - lo);
    for (let g = Math.ceil(lo / step) * step; g <= hi; g += step) {
      const y = Math.round(Y(g)) + 0.5;
      ctx.strokeStyle = Math.abs(g) < step / 1000 ? token('--line-2') : token('--plot-grid'); ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(w - padR, y); ctx.stroke();
      ctx.fillStyle = token('--text-3'); ctx.fillText(fmtN(g, step), padL - 6, y);
    }
    // episodes: x = episode slot (the current one is the last slot)
    const slots = Math.max(10, eps.length + 1);
    const X = (i) => padL + (i + 0.5) / slots * pw;
    ctx.textAlign = 'center'; ctx.textBaseline = 'top'; ctx.fillStyle = token('--text-3');
    if (eps.length) { ctx.fillText(String(eps[0].episode), X(0), H - padB + 4); ctx.fillText(String(eps[eps.length - 1].episode), X(eps.length - 1), H - padB + 4); }
    const bw = Math.max(2, Math.min(10, pw / slots * 0.45));
    ctx.fillStyle = token('--plot-1'); ctx.globalAlpha = 0.55;
    eps.forEach((e, i) => { const y0 = Y(Math.max(lo, 0)), y1 = Y(e.ret); ctx.fillRect(X(i) - bw / 2, Math.min(y0, y1), bw, Math.max(1, Math.abs(y1 - y0))); });
    ctx.globalAlpha = 1;
    // running mean
    if (eps.length > 1) {
      ctx.strokeStyle = token('--plot-2'); ctx.lineWidth = 2; ctx.lineJoin = 'round'; ctx.beginPath();
      eps.forEach((e, i) => { const a = eps.slice(Math.max(0, i - 9), i + 1); const m = a.reduce((s, x) => s + x.ret, 0) / a.length; if (i) ctx.lineTo(X(i), Y(m)); else ctx.moveTo(X(i), Y(m)); });
      ctx.stroke();
    }
    // the running episode, drawn inside its own slot area at the right: time across the last slot band
    if (trace.length > 1) {
      const x0 = X(eps.length) - pw / slots * 0.5, span = Math.max(pw / slots, Math.min(pw * 0.3, 120));
      const tMax = Math.max(1, trace[trace.length - 1][0]);
      const xs = (t) => Math.min(w - padR, x0 + (t / tMax) * span);
      ctx.strokeStyle = token('--plot-3'); ctx.lineWidth = 1.5; ctx.setLineDash([4, 3]); ctx.beginPath();
      trace.forEach(([t, v], i) => { if (i) ctx.lineTo(xs(t), Y(v)); else ctx.moveTo(xs(t), Y(v)); });
      ctx.stroke(); ctx.setLineDash([]);
    }
    const last = eps[eps.length - 1];
    const mean = eps.length ? eps.slice(-10).reduce((s, x) => s + x.ret, 0) / Math.min(10, eps.length) : null;
    setText(chartSub, last ? `last ${last.ret.toFixed(1)} · mean ${mean.toFixed(1)}` : arena.cur ? `episode ${arena.cur.episode}` : 'per episode');
  }

  const side = h('div.arena-side', runCard, skillsCard);
  const main = h('div.arena-main', stage, h('div.arena-lower', chartCard, epCard));
  const root = h('div.view-inner.arena', head.el, h('div.arena-grid', main, side));
  return {
    el: root, title: 'Training arena',
    show() { if (!store.get('skills')) send({ type: 'skills' }); },
    destroy: () => view.destroy(),
  };
}

function niceStep(range, target = 4) {
  const raw = range / target, p = 10 ** Math.floor(Math.log10(raw || 1)), n = raw / p;
  return (n < 1.5 ? 1 : n < 3 ? 2 : n < 7 ? 5 : 10) * p;
}
const fmtN = (g, step) => (Math.abs(g) < step / 1000 ? '0' : (g < 0 ? '−' : '') + Math.abs(g).toFixed(step < 1 ? (step < 0.1 ? 2 : 1) : 0));
