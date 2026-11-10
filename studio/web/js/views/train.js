// Simulate & Train: the robot's simulator (scenarios, terrains, push) and its training jobs.
// Job forms are generated from each job's default config: numbers, booleans, enums (string lists).
import { h, setText, replace, toast, timeAgo, sfmt } from '../ui.js';
import { icon } from '../icons.js';
import { store } from '../store.js';
import { tele } from '../model.js';
import { send } from '../ws.js';
import { StripChart } from '../charts.js';
import { paramsFor } from '../robots.js';
import { isEnum } from '../data/workspaces.js';
import { human, pageHead, statusTag, jobSummary, metricLabel, metricText, stat, panelSwitch, navigate } from './common.js';
import { simChecks } from '../components/sim_checks.js';

function slider(label, { min, max, step, value, unit, digits = 1 }) {
  const r = h('input.range', { type: 'range', min, max, step, value, 'aria-label': label });
  const out = h('span.num.slider-out');
  const upd = () => { setText(out, `${Number(r.value).toFixed(digits)} ${unit}`); r.style.setProperty('--p', `${((r.value - min) / (max - min)) * 100}%`); };
  r.addEventListener('input', upd); upd();
  return { el: h('div.slider-row', h('span.faint', label), r, out), input: r };
}

const UNIT = [[/_m_s$/, 'm/s'], [/_mm_s$/, 'mm/s'], [/_g$/, 'g'], [/_n$/, 'N'], [/_s$/, 's'], [/_mm$/, 'mm']];
const unitOf = (k) => (UNIT.find(([re]) => re.test(k)) || [])[1] || '';
const labelOf = (k) => human(k.replace(/_(g|n|s|m_s|mm)$/, '')).replace(/^Q /, 'Q ').replace(/^R$/, 'R');

/** Choice lists the descriptor already knows, for string defaults that are really enums. */
function enumHints(D) {
  const hints = {};
  if (D.layout?.gaits?.length || D.holonomic) hints.gait = D.layout?.gaits || ['tripod', 'ripple', 'wave'];
  if (D.sim?.terrains?.length) hints.terrain = D.sim.terrains;
  if (D.sim?.scenarios?.length) hints.scenario = D.sim.scenarios;
  return hints;
}

/** Form for a job's config: returns {el, value()}. A value may be a number, a boolean, a string,
 *  a list of strings (enum, first is the default) or {default, enum|options}. */
function configForm(cfg = {}, hints = {}) {
  const getters = [];
  const fields = Object.entries(cfg).map(([k, v0]) => {
    let v = v0;
    if (v && typeof v === 'object' && !Array.isArray(v)) {
      const opts = v.enum || v.options;
      v = Array.isArray(opts) ? [String(v.default ?? opts[0]), ...opts.map(String).filter(o => o !== String(v.default ?? opts[0]))] : v.default;
    } else if (typeof v === 'string' && hints[k]?.includes(v)) v = [v, ...hints[k].filter(o => o !== v)];
    const label = h('label.cfg-label', labelOf(k));
    let ctl, get;
    if (typeof v === 'boolean') {
      ctl = h('button.switch', { type: 'button', role: 'switch', 'aria-checked': String(v), 'aria-label': labelOf(k), onclick: () => ctl.setAttribute('aria-checked', String(ctl.getAttribute('aria-checked') !== 'true')) }, h('span.track'));
      get = () => ctl.getAttribute('aria-checked') === 'true';
    } else if (isEnum(v)) {
      ctl = h('select.field', { 'aria-label': labelOf(k) }, v.map(o => h('option', { value: o }, human(o))));
      get = () => ctl.value;
    } else if (typeof v === 'number') {
      const step = Number.isInteger(v) ? 1 : Math.abs(v) < 1 ? 0.01 : 0.1;
      ctl = h('input.field.num', { type: 'number', value: String(v), step: String(step), 'aria-label': labelOf(k), inputmode: 'decimal' });
      get = () => { const n = Number(ctl.value); return Number.isFinite(n) ? n : v; };
    } else if (Array.isArray(v)) {
      ctl = h('span.mono.cfg-ro', `[${v.join(', ')}]`); get = () => v;
    } else {
      ctl = h('input.field', { type: 'text', value: String(v ?? ''), 'aria-label': labelOf(k) });
      get = () => ctl.value;
    }
    getters.push([k, get]);
    const u = unitOf(k);
    return h('div.cfg-field', label, h('div.cfg-ctl', ctl, u && typeof v === 'number' ? h('span.unit', u) : null));
  });
  return { el: fields.length ? h('div.job-cfg-form', fields) : h('p.faint.job-desc', 'No settings.'), value: () => Object.fromEntries(getters.map(([k, g]) => [k, g()])) };
}

export function trainView(ws) {
  const id = ws.id, D0 = ws.desc() || {};
  const balances = (D0.capabilities || []).includes('balance');
  const head = pageHead('Simulate & Train', `The ${D0.name} sim speaks the same protocol as the real robot. Train here, then apply the results.`);

  // ---------- simulator ----------
  const status = h('span.chip', h('span.dot'), h('span.lbl', '—'));
  const rtf = h('span.num.faint');
  const scenarios = D0.sim?.scenarios || [];
  const scenario = h('select.field', { 'aria-label': 'Scenario', hidden: scenarios.length < 2, onchange: () => send({ type: 'sim', action: 'reset', scenario: scenario.value }) },
    scenarios.map(v => h('option', { value: v }, human(v))));
  const startBtn = h('button.btn', { onclick: () => send({ type: 'sim', action: 'start', scenario: scenario.value || undefined }) }, icon('play'), 'Start');
  const stopBtn = h('button.btn', { onclick: () => send({ type: 'sim', action: 'stop' }) }, icon('stop'), 'Stop');
  const resetBtn = h('button.btn', { onclick: () => send({ type: 'sim', action: 'reset', ...(balances ? { phone_mass_g: Number(mass.input.value) } : {}) }) }, icon('reset'), 'Reset');
  const force = slider('Push force', { min: 0.5, max: 8, step: 0.1, value: 2, unit: 'N' });
  const pushBtn = h('button.btn', { onclick: () => send({ type: 'sim', action: 'push', force_n: Number(force.input.value) }) }, icon('push'), 'Push');
  const mass = slider('Phone mass', { min: 120, max: 260, step: 1, value: 174, unit: 'g', digits: 0 });
  mass.input.addEventListener('change', () => send({ type: 'sim', action: 'reset', phone_mass_g: Number(mass.input.value) }));
  const terrains = D0.sim?.terrains || [];
  const terrainSeg = h('div.seg', { role: 'group', 'aria-label': 'Terrain' },
    terrains.map(t => h('button', { 'data-t': t, 'aria-pressed': String(t === 'flat'), onclick: () => send({ type: 'sim', action: 'terrain', name: t }) }, human(t))));
  const simErr = h('p.sim-error', { hidden: true });

  ws.on('sim', (s) => {
    status.className = 'chip' + (s.running ? ' tone-ok' : '');
    setText(status.querySelector('.lbl'), s.running ? 'Running' : 'Stopped');
    setText(rtf, s.running ? `${Number(s.realtime_factor || 0).toFixed(2)}× realtime` : '');
    startBtn.disabled = !!s.running; stopBtn.disabled = !s.running; pushBtn.disabled = !s.running;
    if (s.scenario && scenarios.includes(s.scenario)) scenario.value = s.scenario;
    terrainSeg.querySelectorAll('button').forEach(b => b.setAttribute('aria-pressed', String(b.dataset.t === (s.terrain || 'flat'))));
    simErr.hidden = !s.error; setText(simErr, s.error ? `Sim unavailable: ${s.error}` : '');
    if (balances && s.phone_mass_g && document.activeElement !== mass.input) { mass.input.value = s.phone_mass_g; mass.input.dispatchEvent(new Event('input')); }
  }, { now: true });

  const chartC = h('canvas.chart');
  new StripChart(chartC, { series: [{ ring: tele.pitch, color: '--plot-1' }, ...(balances ? [{ ring: tele.target, color: '--plot-2', dash: [4, 3] }] : [])], min: -3, max: 3, symmetric: true, window: 12 });
  const simCard = h('section.card.sim-card',
    h('div.card-head', h('h2', `Simulated ${D0.name}`), h('span.sub', 'MuJoCo · FWP1 over UDP, like the real robot'), rtf, status),
    h('div.card-body.sim-body',
      h('div.sim-controls',
        h('div.btn-row', startBtn, stopBtn, resetBtn, scenario),
        terrains.length ? h('div.field-row', h('div.row-label', h('span', 'Terrain')), terrainSeg) : null,
        h('div.slider-group', h('div.slider-line', force.el, pushBtn), balances ? h('div.slider-line', mass.el) : null,
          balances ? h('span.faint', 'iPhone 13 is 174 g. Applies on reset.') : null),
        simErr),
      h('div.sim-chart', h('div.chart-head', h('h3', balances ? 'Pitch' : 'Body pitch'), h('div.legend', h('span', h('i.sw.s1'), 'measured'), balances ? h('span', h('i.sw.s2.dash'), 'target') : null)), h('div.chart-body', chartC))));

  // ---------- jobs ----------
  const jobsGrid = h('div.jobs-grid');
  const jobCards = {};
  function buildJobs() {
    const jobs = ws.desc()?.training?.jobs || [];
    for (const k of Object.keys(jobCards)) delete jobCards[k];
    replace(jobsGrid, jobs.length ? jobs.map(j => {
      const form = configForm(j.config, { ...enumHints(ws.desc() || {}), ...(j.options || {}) });  // job-declared choices win
      const body = h('div.job-state');
      const run = h('button.btn.btn-primary.btn-sm', { onclick: () => send({ type: 'train', kind: j.kind, config: form.value() }) }, icon('play'), 'Run');
      jobCards[j.kind] = { body, run, title: j.title };
      return h('section.card.job',
        h('div.card-head', h('h2', j.title), run),
        h('div.card-body.scroll-y', h('p.faint.job-desc', { title: j.description || '' }, j.description || ''), form.el, body));
    }) : h('section.card.empty-card', h('div.empty', icon('simulate'), h('strong', 'No training jobs'), h('p', `Add robots/${id}/training/jobs.py with a JOBS registry to train ${D0.name} here.`))));
    jobsGrid.style.setProperty('--n', Math.min(3, Math.max(1, jobs.length)));
    renderJobs(store.get('train') || {});
  }

  // Jobs and run history share the lower half; on a big screen they sit side by side.
  const runsBody = h('tbody');
  const runsCard = h('section.card.runs',
    h('div.card-head', h('h2', 'History'), h('span.sub.mono', `studio/data/workspaces/${id}/train`)),
    h('div.card-body.scroll-y', h('table.table', h('thead', h('tr', h('th', 'Run'), h('th', 'Job'), h('th', 'Status'), h('th', 'Started'), h('th', 'Summary'), h('th.r', ''))), runsBody)));
  // the Setup skills, rehearsed on the sim robot (W4): same processes as the Setup page, never tick it
  const checks = simChecks(ws, { onSetup: () => navigate(id, 'setup') });
  const sw = panelSwitch([['jobs', 'Training jobs', jobsGrid], ['checks', 'Hardware checks in sim', checks.el], ['history', 'History', runsCard]], 'Training');
  sw.el.addEventListener('click', () => trainBody.classList.toggle('is-checks', sw.el.querySelector('[data-k="checks"]').getAttribute('aria-selected') === 'true'));
  const histBtn = () => sw.el.querySelector('[data-k="history"]');
  function renderJobs(all) {
    const list = Object.values(all).filter(j => j.robot === id).sort((a, b) => (b.t || 0) - (a.t || 0));
    for (const [kind, c] of Object.entries(jobCards)) renderJob(c, list.find(j => j.kind === kind));
    const titles = Object.fromEntries(Object.entries(jobCards).map(([k, c]) => [k, c.title]));
    setText(histBtn(), list.length ? `History · ${list.length}` : 'History');
    if (!list.length) replace(runsBody, h('tr', h('td', { colspan: 6 }, h('span.faint', 'No runs yet.'))));
    else replace(runsBody, list.map(j => h('tr',
      h('td.mono', j.job_id), h('td', titles[j.kind] || human(j.kind)),
      h('td', statusTag(j)), h('td.faint', j.t ? timeAgo(j.t) : '—'), h('td.mono', jobSummary(j)),
      h('td.r', j.result?.gains ? h('button.btn.btn-sm', { onclick: () => apply(j) }, 'Apply') : null))));
  }
  ws.on('train', renderJobs);

  function renderJob(c, j) {
    c.run.disabled = j?.status === 'running';
    if (!j) { replace(c.body, h('p.faint.job-empty', 'Not run yet.')); return; }
    const kids = [];
    if (j.status === 'running') {
      kids.push(h('div.job-progress', h('div.progress.ember', h('i', { style: { '--v': j.progress || 0 } })), h('span.num', `${Math.round((j.progress || 0) * 100)}%`)));
      kids.push(h('p.faint.mono.job-metrics', jobSummary({ metrics: j.metrics })));
    } else if (j.result) {
      kids.push(h('div.job-meta', statusTag(j), h('span.faint', `Last run ${j.t ? timeAgo(j.t) : ''}`)));
      if (j.result.gains) {
        const params = store.get('params') || {}, rows = new Map(paramsFor(id).map(p => [p.name, p]));
        kids.push(h('table.table',
          h('thead', h('tr', h('th', 'Gain'), h('th.r', 'Current'), h('th.r', 'Result'), h('th.r', 'Δ'))),
          h('tbody', Object.entries(j.result.gains).map(([n, v]) => {
            const cur = params[n] ?? rows.get(n)?.default ?? 0;
            const d = cur ? ((v - cur) / cur) * 100 : 0;
            return h('tr', h('td', rows.get(n)?.label || n), h('td.r.mono', Number(cur).toFixed(4)), h('td.r.mono', Number(v).toFixed(4)), h('td.r.mono' + (Math.abs(d) > 0.5 ? '' : '.faint'), `${sfmt(d, 0)}%`));
          }))));
        kids.push(h('div.job-apply', h('button.btn.btn-sm', { onclick: () => apply(j) }, 'Apply to robot'), h('span.faint', 'Applies live; save on Tune to keep.')));
      } else {
        const nums = Object.entries(j.result).filter(([, v]) => typeof v === 'number' || typeof v === 'string').slice(0, 4);
        kids.push(h('div.stat-row', nums.map(([k, v]) => stat(metricLabel(k), metricText(k, v)))));
      }
    } else kids.push(h('div.job-meta', statusTag(j)));
    replace(c.body, kids);
  }

  function apply(j) {
    const gains = j.result?.gains || {}, rows = new Map(paramsFor(id).map(p => [p.name, p]));
    for (const [name, value] of Object.entries(gains)) send({ type: 'param_set', id: rows.get(name)?.id, name, value });
    toast(`Applied ${Object.keys(gains).length} gains from ${j.job_id}. Save on Tune to keep them.`, { icon: icon('check'), ms: 3600 });
  }

  let jobsKey = '';
  ws.on('descRev', () => { const k = JSON.stringify(ws.desc()?.training?.jobs || []); if (k !== jobsKey) { jobsKey = k; buildJobs(); } });
  jobsKey = JSON.stringify(D0.training?.jobs || []);
  buildJobs();

  const trainBody = h('div.train-body', jobsGrid, checks.el, runsCard);
  const root = h('div.view-inner.simulate',
    head.el,
    simCard,
    h('div.train-bar', h('h2.section-title', 'Training jobs'), sw.el),
    trainBody);
  return { el: root, title: 'Simulate & Train' };
}
