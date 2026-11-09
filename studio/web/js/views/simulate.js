import { h, setText, replace, toast, timeAgo, sfmt } from '../ui.js';
import { icon } from '../icons.js';
import { store } from '../store.js';
import { tele } from '../model.js';
import { send } from '../ws.js';
import { StripChart } from '../charts.js';
import { PARAM_BY_NAME } from '../data/flamy.js';

const KINDS = {
  lqr: { name: 'LQR synthesis', desc: 'Linearise the MuJoCo model at upright and solve the Riccati equation for state feedback, mapped to the cascaded PID gains.', icon: 'target' },
  cem_gains: { name: 'Gain search', desc: 'Cross-entropy search over Kp, Kd and the speed loop, scored on push recovery, tracking and effort.', icon: 'sparkle' },
  eval: { name: 'Evaluation', desc: 'Run the current gains through randomised pushes and phone-mass error. Reports falls and settle time.', icon: 'wave' },
};

function slider(label, { min, max, step, value, unit, digits = 1 }) {
  const r = h('input.range', { type: 'range', min, max, step, value, 'aria-label': label });
  const out = h('span.num.slider-out');
  const upd = () => { setText(out, `${Number(r.value).toFixed(digits)} ${unit}`); r.style.setProperty('--p', `${((r.value - min) / (max - min)) * 100}%`); };
  r.addEventListener('input', upd); upd();
  return { el: h('div.slider-row', h('span.faint', label), r, out), input: r };
}

export function simulateView() {
  // ---------- simulator ----------
  const status = h('span.chip', h('span.dot'), h('span.lbl', '—'));
  const rtf = h('span.num.faint');
  const scenario = h('select.field', { 'aria-label': 'Scenario', onchange: () => send({ type: 'sim', action: 'reset', scenario: scenario.value }) },
    [['flat_floor', 'Flat floor'], ['carpet', 'Carpet (rolling drag)'], ['ramp_5deg', 'Ramp 5°'], ['house', 'House (Gazebo)']].map(([v, l]) => h('option', { value: v }, l)));
  const startBtn = h('button.btn', { onclick: () => send({ type: 'sim', action: 'start', scenario: scenario.value }) }, icon('play'), 'Start');
  const stopBtn = h('button.btn', { onclick: () => send({ type: 'sim', action: 'stop' }) }, icon('stop'), 'Stop');
  const resetBtn = h('button.btn', { onclick: () => { send({ type: 'sim', action: 'reset', phone_mass_g: Number(mass.input.value) }); } }, icon('reset'), 'Reset');
  const force = slider('Push force', { min: 0.5, max: 8, step: 0.1, value: 2, unit: 'N' });
  const pushBtn = h('button.btn', { onclick: () => send({ type: 'sim', action: 'push', force_n: Number(force.input.value) }) }, icon('push'), 'Push');
  const mass = slider('Phone mass', { min: 120, max: 260, step: 1, value: 174, unit: 'g', digits: 0 });
  const massNote = h('span.faint', 'iPhone 13 is 174 g. Applies on reset.');
  mass.input.addEventListener('change', () => send({ type: 'sim', action: 'reset', phone_mass_g: Number(mass.input.value) }));

  store.on('sim', (s) => {
    status.className = 'chip' + (s.running ? ' tone-ok' : '');
    setText(status.querySelector('.lbl'), s.running ? 'Running' : 'Stopped');
    setText(rtf, s.running ? `${Number(s.realtime_factor || 0).toFixed(2)}× realtime` : '');
    startBtn.disabled = !!s.running; stopBtn.disabled = !s.running; pushBtn.disabled = !s.running;
    if (s.scenario) scenario.value = s.scenario;
    if (s.phone_mass_g && document.activeElement !== mass.input) { mass.input.value = s.phone_mass_g; mass.input.dispatchEvent(new Event('input')); }
  }, { now: true });

  const chartC = h('canvas.chart');
  new StripChart(chartC, { series: [{ ring: tele.pitch, color: '--plot-1' }, { ring: tele.target, color: '--plot-2', dash: [4, 3] }], min: -3, max: 3, symmetric: true, window: 12 });
  const simCard = h('section.card.sim-card',
    h('div.card-head', h('h2', 'Simulated Flamy'), h('span.sub', 'MuJoCo · same FWP1 over UDP as the real robot'), rtf, status),
    h('div.card-body.sim-body',
      h('div.sim-controls',
        h('div.btn-row', startBtn, stopBtn, resetBtn, scenario),
        h('div.slider-group', h('div.slider-line', force.el, pushBtn), h('div.slider-line', mass.el), massNote)),
      h('div.sim-chart', h('div.chart-head', h('h3', 'Pitch'), h('div.legend', h('span', h('i.sw.s1'), 'measured'), h('span', h('i.sw.s2.dash'), 'target'))), h('div.chart-body', chartC))));

  // ---------- jobs ----------
  const jobCards = {};
  const configs = {
    lqr: () => ({ phone_mass_g: Number(mass.input.value), Q: [80, 1, 4, 2], R: 1 }),
    cem_gains: () => ({ generations: Number(gens.value), population: 32, phone_mass_g: Number(mass.input.value) }),
    eval: () => ({ episodes: Number(eps.value), push_n: Number(force.input.value), mass_error_g: 40 }),
  };
  const gens = h('input.field.num.short', { type: 'number', value: '10', min: '1', max: '100', 'aria-label': 'Generations' });
  const eps = h('input.field.num.short', { type: 'number', value: '20', min: '1', max: '500', 'aria-label': 'Episodes' });
  const extra = {
    lqr: h('div.job-cfg', h('span.faint', 'Q'), h('span.mono', 'diag(80, 1, 4, 2)'), h('span.faint', 'R'), h('span.mono', '1')),
    cem_gains: h('div.job-cfg', h('label.faint', 'Generations'), gens, h('span.faint', 'Population'), h('span.mono', '32')),
    eval: h('div.job-cfg', h('label.faint', 'Episodes'), eps, h('span.faint', 'Mass error'), h('span.mono', '±40 g')),
  };

  for (const [kind, k] of Object.entries(KINDS)) {
    const body = h('div.job-state');
    const run = h('button.btn', { onclick: () => send({ type: 'train', kind, config: configs[kind]() }) }, icon('play'), 'Run');
    jobCards[kind] = { body, run, el: h('section.card.job',
      h('div.card-head', icon(k.icon, 'job-icon'), h('h2', k.name), run),
      h('div.card-body', h('p.faint.job-desc', k.desc), extra[kind], body)) };
  }

  const runsBody = h('tbody');
  store.on('train', (jobs) => {
    const list = Object.values(jobs).sort((a, b) => (b.t || 0) - (a.t || 0));
    for (const kind of Object.keys(KINDS)) renderJob(kind, list.find(j => j.kind === kind));
    if (!list.length) replace(runsBody, h('tr', h('td', { colspan: 5 }, h('span.faint', 'No runs yet.'))));
    else replace(runsBody, list.map(j => h('tr',
      h('td.mono', j.job_id), h('td', KINDS[j.kind]?.name || j.kind),
      h('td', statusTag(j)), h('td.faint', j.t ? timeAgo(j.t) : '—'), h('td.mono', summary(j)),
      h('td.r', j.result?.gains ? h('button.btn.btn-sm', { onclick: () => apply(j) }, 'Apply') : null))));
  }, { now: true });

  function statusTag(j) {
    const t = j.status === 'done' ? 'ok' : j.status === 'failed' ? 'danger' : j.status === 'running' ? 'ember' : '';
    return h('span.tag' + (t ? '.' + t : ''), j.status === 'running' ? `${Math.round((j.progress || 0) * 100)}%` : j.status);
  }
  function summary(j) {
    const r = j.result, m = j.metrics || {};
    if (!r) return Object.entries(m).map(([k, v]) => `${k} ${v}`).join(' · ');
    if (j.kind === 'lqr') return `K [${r.K?.join(', ')}]`;
    if (j.kind === 'cem_gains') return `cost ${r.score} · push ${r.push_recovery_n} N`;
    return `falls ${r.falls}/${r.episodes} · settle ${r.settle_s} s`;
  }

  function renderJob(kind, j) {
    const c = jobCards[kind];
    c.run.disabled = j?.status === 'running';
    if (!j) { replace(c.body, h('p.faint.job-empty', 'Not run yet.')); return; }
    const kids = [];
    if (j.status === 'running') {
      kids.push(h('div.job-progress', h('div.progress.ember', h('i', { style: { '--v': j.progress || 0 } })), h('span.num', `${Math.round((j.progress || 0) * 100)}%`)));
      kids.push(h('p.faint.mono.job-metrics', Object.entries(j.metrics || {}).map(([k, v]) => `${k} ${v}`).join('  ·  ')));
    } else if (j.result) {
      kids.push(h('div.job-meta', statusTag(j), h('span.faint', `${j.job_id} · ${j.t ? timeAgo(j.t) : ''}`)));
      if (j.result.gains) {
        const params = store.get('params');
        kids.push(h('table.table',
          h('thead', h('tr', h('th', 'Gain'), h('th.r', 'Current'), h('th.r', 'Result'), h('th.r', 'Δ'))),
          h('tbody', Object.entries(j.result.gains).map(([n, v]) => {
            const cur = params[n] ?? PARAM_BY_NAME[n]?.default ?? 0;
            const d = cur ? ((v - cur) / cur) * 100 : 0;
            return h('tr', h('td', PARAM_BY_NAME[n]?.label || n), h('td.r.mono', Number(cur).toFixed(4)), h('td.r.mono', Number(v).toFixed(4)), h('td.r.mono' + (Math.abs(d) > 0.5 ? '' : '.faint'), `${sfmt(d, 0)}%`));
          }))));
        kids.push(h('div.job-apply', h('button.btn.btn-primary.btn-sm', { onclick: () => apply(j) }, 'Apply result to robot'), h('span.faint', 'Applies live; save on Tune to keep.')));
      } else {
        const r = j.result;
        kids.push(h('div.stat-row',
          stat('Falls', `${r.falls}/${r.episodes}`), stat('Settle', `${r.settle_s} s`), stat('Peak tilt', `${r.max_tilt_deg}°`), stat('Push survived', `${r.push_recovery_n} N`)));
      }
    } else kids.push(h('div.job-meta', statusTag(j)));
    replace(c.body, kids);
  }
  function stat(k, v) { return h('div.stat', h('span.faint', k), h('span.num.stat-v', v)); }

  function apply(j) {
    const gains = j.result?.gains || {};
    for (const [name, value] of Object.entries(gains)) send({ type: 'param_set', id: PARAM_BY_NAME[name]?.id, name, value });
    toast(`Applied ${Object.keys(gains).length} gains from ${j.job_id}. Save on Tune to keep them.`, { icon: icon('check'), ms: 3600 });
  }

  const root = h('div.view-inner.simulate',
    h('div.view-head', h('div.titles', h('h1', 'Simulate & Train'), h('p.muted', 'The sim robot speaks the same protocol as Flamy. Synthesize and search gains here, then apply them to the real thing.'))),
    simCard,
    h('div.jobs-grid', Object.values(jobCards).map(c => c.el)),
    h('section.card.runs',
      h('div.card-head', h('h2', 'Runs'), h('span.sub', 'training/results')),
      h('div.card-body', h('table.table', h('thead', h('tr', h('th', 'Job'), h('th', 'Kind'), h('th', 'Status'), h('th', 'Started'), h('th', 'Summary'), h('th.r', ''))), runsBody))));
  return { el: root, title: 'Simulate & Train' };
}
