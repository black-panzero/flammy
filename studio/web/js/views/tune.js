import { h, setText, replace, sfmt, toast } from '../ui.js';
import { icon } from '../icons.js';
import { store } from '../store.js';
import { tele } from '../model.js';
import { onFrame } from '../frame.js';
import { send } from '../ws.js';
import { StripChart } from '../charts.js';
import { paramsFor } from '../robots.js';
import { panelSwitch } from './common.js';

function decimals(step) { const s = String(step); return s.includes('.') ? s.split('.')[1].length : 0; }
const eq = (a, b, p) => Math.abs(a - b) <= p.step / 2;

/** Param rows grouped by the descriptor's tune_groups (labels / steps from the robot's param table). */
function tuneModel(ws) {
  const D = ws.desc() || {};
  const known = new Map(paramsFor(ws.id).map(p => [p.name, p]));
  const humanize = (n) => n.replace(/_(mm_s2|mm_s|mrad_s|mm|ms|deg|s)$/, '').replace(/_/g, ' ').replace(/^./, c => c.toUpperCase());
  const rowOf = (s) => {
    const k = known.get(s.name);
    if (k) return { ...k, default: Number(s.default ?? k.default), min: Number(s.min ?? k.min), max: Number(s.max ?? k.max) };
    const span = s.max - s.min;
    return { id: s.id, name: s.name, default: Number(s.default), min: Number(s.min), max: Number(s.max), unit: s.unit === 'deg' ? '°' : s.unit || '', note: s.note, label: humanize(s.name), step: span >= 1000 ? 10 : span >= 100 ? 1 : span >= 10 ? 0.5 : 0.05 };
  };
  const schema = D.params_schema?.length ? D.params_schema : [...known.values()];
  const byName = new Map(schema.map(s => [s.name, rowOf(s)]));
  const groups = [], used = new Set();
  (D.tune_groups || []).forEach((g, i) => {
    const ps = g.params.map(n => byName.get(n)).filter(Boolean);
    ps.forEach(p => used.add(p.name));
    if (ps.length) groups.push({ id: 'g' + i, name: g.title, params: ps });
  });
  const rest = [...byName.values()].filter(p => !used.has(p.name));
  if (rest.length) groups.push({ id: 'other', name: groups.length ? 'Other' : 'Parameters', params: rest });
  return { groups, params: [...byName.values()] };
}

const NOTES = {
  Balance: 'Pitch PD loop, 200 Hz. Leans the wheels under the body.', 'Speed loop': 'PI on wheel speed, 50 Hz. Sets the lean that produces motion.',
  Turning: 'Differential wheel speed for turning.', Limits: 'Safety envelope enforced by firmware.', Safety: 'Safety envelope enforced by firmware.',
  Filters: 'IMU fusion and telemetry.', Hardware: 'Geometry and drive configuration.', Driving: 'Inner wheels slip when turning; the slip gain makes up the lost yaw rate.',
  Gait: 'Tripod is fastest; ripple and wave keep more feet down.',
};

export function tuneView(ws) {
  const rows = new Map(); // name -> {sync}
  let model = tuneModel(ws);
  let PARAMS = model.params;
  const balances = (ws.desc()?.capabilities || []).includes('balance');
  let sendTimer = null, pendingSend = null;

  function sendParam(p, value, now = false) {
    pendingSend = { type: 'param_set', id: p.id, name: p.name, value };
    if (now) { clearTimeout(sendTimer); sendTimer = null; send(pendingSend); pendingSend = null; return; }
    if (sendTimer) return;
    sendTimer = setTimeout(() => { sendTimer = null; if (pendingSend) { send(pendingSend); pendingSend = null; } }, 66);
  }

  function paramRow(p) {
    const dec = decimals(p.step);
    const isBool = p.min === 0 && p.max === 1 && p.step === 1;
    const dot = h('span.chg-dot', { title: 'Changed, not saved to robot' });
    const resetBtn = h('button.btn.btn-quiet.btn-icon.btn-sm', { title: `Reset to default (${p.default})`, 'aria-label': `Reset ${p.label} to default`, onclick: () => commit(p.default) }, icon('reset'));
    const num = h('input.field.num', { type: 'number', step: String(p.step), min: String(p.min), max: String(p.max), 'aria-label': `${p.label} value`, inputmode: 'decimal' });
    let control, setControl;
    if (isBool) {
      control = h('button.switch', { role: 'switch', 'aria-label': p.label, onclick: () => commit(control.getAttribute('aria-checked') === 'true' ? 0 : 1) }, h('span.track'));
      setControl = (v) => control.setAttribute('aria-checked', String(v >= 0.5));
    } else {
      control = h('input.range', { type: 'range', min: String(p.min), max: String(p.max), step: String(p.step), 'aria-label': p.label });
      setControl = (v) => { control.value = String(v); control.style.setProperty('--p', `${((v - p.min) / (p.max - p.min)) * 100}%`); };
      control.addEventListener('input', () => {
        const v = Number(control.value);
        num.value = v.toFixed(dec);
        control.style.setProperty('--p', `${((v - p.min) / (p.max - p.min)) * 100}%`);
        local = v; mark();
        sendParam(p, v);
      });
      control.addEventListener('change', () => sendParam(p, Number(control.value), true));
    }
    num.addEventListener('change', () => {
      let v = Number(num.value);
      if (!Number.isFinite(v)) { sync(); return; }
      v = Math.max(p.min, Math.min(p.max, v));
      commit(v);
    });
    num.addEventListener('keydown', (e) => { if (e.key === 'Enter') num.blur(); if (e.key === 'Escape') { sync(); num.blur(); } });

    let local = null;
    function commit(v) { local = v; setControl(v); num.value = Number(v).toFixed(dec); mark(); sendParam(p, v, true); }
    function current() { return local ?? store.get('params')[p.name] ?? p.default; }
    function mark() {
      const v = current(), saved = store.get('saved')[p.name] ?? p.default;
      const changed = !eq(v, saved, p);
      el.classList.toggle('is-changed', changed);
      resetBtn.hidden = eq(v, p.default, p);
      if (!isBool) control.classList.toggle('changed', changed);
    }
    function sync() {
      const v = store.get('params')[p.name] ?? p.default;
      const editing = document.activeElement === control || document.activeElement === num;
      if (!editing || local == null || eq(local, v, p)) local = null;
      if (local != null) return;
      setControl(v); num.value = Number(v).toFixed(dec); mark();
    }
    const el = h('div.param', { 'data-name': p.name },
      h('div.param-top',
        h('label.param-label', { title: p.note ? `${p.name}: ${p.note}` : p.name }, dot, h('span.param-name', p.label), h('span.param-id.mono', p.name)),
        h('div.param-val', resetBtn, num, h('span.unit', { title: p.unit || '' }, p.unit || ''))),
      isBool ? h('div.param-bool', control, h('span.faint', 'Reverse motor direction')) : control,
    p.note && !isBool ? h('p.param-note.faint', p.note) : null);
    rows.set(p.name, { sync, mark, el });
    sync();
    return el;
  }

  const paramsCol = h('div.tune-params');
  function buildGroups() {
    rows.clear();
    model = tuneModel(ws); PARAMS = model.params;
    const groups = model.groups.map(g => h('section.card.pgroup', { id: `pg-${ws.id}-${g.id}` },
      h('div.card-head', h('h2', g.name), NOTES[g.name] ? h('span.sub', NOTES[g.name]) : null),
      h('div.card-body', g.params.map(paramRow))));
    replace(paramsCol, groups.length ? groups : h('section.card.empty-card', h('p.faint', `${ws.desc()?.name || 'This robot'} has no parameters in its manifest yet.`)));
  }
  buildGroups();

  ws.on('params', () => rows.forEach(r => r.sync()));
  ws.on('saved', () => { rows.forEach(r => r.mark()); updateDirty(); });
  ws.on('params', updateDirty);

  // ---------- header ----------
  const dirtyTag = h('span.tag.ember', { hidden: true });
  const revertBtn = h('button.btn', { disabled: true, onclick: () => {
    const saved = store.get('saved');
    for (const p of PARAMS) if (!eq(store.get('params')[p.name], saved[p.name], p)) send({ type: 'param_set', id: p.id, name: p.name, value: saved[p.name] });
  } }, 'Revert');
  const saveBtn = h('button.btn.btn-primary', { disabled: true, onclick: () => {
    send({ type: 'param_save' });
    store.set('saved', { ...store.get('params') }); // optimistic; robot ACKs via log
    toast('Saved to robot (NVS)', { icon: icon('check') });
  } }, icon('flash'), 'Save to robot');
  function updateDirty() {
    const params = store.get('params'), saved = store.get('saved');
    const n = PARAMS.filter(p => p.name in params && !eq(params[p.name], saved[p.name] ?? p.default, p)).length;
    dirtyTag.hidden = !n; setText(dirtyTag, `${n} unsaved`);
    saveBtn.disabled = !n; revertBtn.disabled = !n;
  }
  updateDirty();

  const subtitle = h('p.muted');
  const head = h('div.view-head',
    h('div.titles', h('h1', 'Tune'), subtitle),
    dirtyTag, revertBtn, saveBtn);

  // ---------- charts ----------
  const charts = [];
  function chartCard(title, legend, opts, valueFn) {
    const c = h('canvas.chart');
    const val = h('span.chart-val.num');
    const card = h('section.card.chart-card',
      h('div.chart-head', h('h3', title),
        h('div.legend', legend.map(([cls, label]) => h('span', h('i.sw.' + cls), label))), val),
      h('div.chart-body', c));
    charts.push({ chart: new StripChart(c, opts), val, valueFn });
    return card;
  }
  const pitchChart = chartCard('Pitch', [['s1', 'measured'], ['s2.dash', 'target']],
    { series: [{ ring: tele.pitch, color: '--plot-1' }, { ring: tele.target, color: '--plot-2', dash: [4, 3] }], min: -3, max: 3, symmetric: true },
    s => `${sfmt(s.pitch_deg, 2)}°`);
  const speedChart = chartCard('Wheel speed', [['s1', 'measured'], ['s2.dash', 'command']],
    { series: [{ ring: tele.v, color: '--plot-1' }, { ring: tele.cmd_v, color: '--plot-2', dash: [4, 3] }], min: -100, max: 100, symmetric: true },
    s => `${sfmt((s.v_left + s.v_right) / 2, 0)} mm/s`);
  const loopChart = chartCard('Loop period', [['s3', 'loop_us']],
    { series: [{ ring: tele.loop_us, color: '--plot-3', width: 1.25 }], min: 4950, max: 5050 },
    s => `${s.loop_us} µs`);
  let lastV = -1;
  onFrame(() => {
    if (!ws.active() || root.offsetParent === null || tele.version === lastV || !tele.latest) return;
    lastV = tele.version;
    for (const c of charts) setText(c.val, c.valueFn(tele.latest));
    trackPush(tele.latest);
  });

  // ---------- push test ----------
  const force = h('input.range', { type: 'range', min: '0.5', max: '8', step: '0.1', value: '2', 'aria-label': 'Push force' });
  const forceOut = h('span.num', '2.0 N');
  const setF = () => { setText(forceOut, `${Number(force.value).toFixed(1)} N`); force.style.setProperty('--p', `${((force.value - 0.5) / 7.5) * 100}%`); };
  force.addEventListener('input', setF); setF();
  const pushBtn = h('button.btn', { onclick: () => { send({ type: 'sim', action: 'push', force_n: Number(force.value) }); armPush(); } }, icon('push'), 'Push');
  const pushResult = h('p.push-result.faint', 'Push the simulated robot and watch it recover.');
  const pushNote = h('span.sub');
  ws.on('link', (l) => { const sim = l.target === 'sim'; pushBtn.disabled = !sim; setText(pushNote, sim ? 'Simulated robot · 0.2 s impulse' : 'Available on the simulated robot'); }, { now: true });

  let push = null;
  function armPush() { push = { t0: performance.now(), peak: 0, calm: null, f: Number(force.value) }; setText(pushResult, 'Measuring…'); pushResult.className = 'push-result faint'; }
  function trackPush(s) {
    if (!push) return;
    const t = (performance.now() - push.t0) / 1000, ap = Math.abs(s.pitch_deg);
    push.peak = Math.max(push.peak, ap);
    if (s.state_name === 'fallen') { setText(pushResult, `Fell after a ${push.f.toFixed(1)} N push (peak ${push.peak.toFixed(1)}°). Try more Kd, or less force.`); pushResult.className = 'push-result bad'; push = null; return; }
    if (t > 0.25 && ap < 1) { push.calm ??= t; if (t - push.calm > 0.4) { replace(pushResult, h('span', 'Recovered in '), h('strong.num', `${push.calm.toFixed(2)} s`), h('span', ' · peak '), h('strong.num', `${push.peak.toFixed(1)}°`), h('span', ` · ${push.f.toFixed(1)} N`)); pushResult.className = 'push-result'; push = null; } }
    else push.calm = null;
    if (push && t > 6) { setText(pushResult, `Still oscillating after 6 s (peak ${push.peak.toFixed(1)}°). Reduce Kp or add Kd.`); pushResult.className = 'push-result bad'; push = null; }
  }
  const pushCard = h('section.card.push-card',
    h('div.card-head', h('h2', 'Push test'), pushNote),
    h('div.card-body.push-body',
      h('div.push-row', h('span.faint', 'Force'), force, forceOut, pushBtn),
      pushResult));

  // ---------- guide ----------
  const steps = [
    ['kp_pitch', 'Raise Kp until it oscillates slightly', 'Start low with Ki and Kd at 0. Increase Pitch Kp until Flamy holds itself up and just starts a fast wobble.'],
    ['kd_pitch', 'Add Kd to damp the wobble', 'Increase Pitch Kd until the oscillation dies out. Too much makes it buzz and feel nervous.'],
    ['ki_pitch', 'Then a little Ki', 'Add Pitch Ki only to remove a slow lean or drift. Small steps; it winds up quickly.'],
  ];
  const guideVals = [];
  const guide = h('section.card.guide', { 'data-robot': 'flamy' },
    h('div.card-head', h('h2', 'Tuning procedure'), h('span.sub', 'from the reference build')),
    h('ol.card-body.guide-steps', steps.map(([name, title, body], i) => {
      const v = h('span.num'); guideVals.push([name, v]);
      return h('li', h('span.step-n', String(i + 1)),
        h('div', h('div.step-title', h('span', title), h('button.btn.btn-sm.btn-quiet', { onclick: () => focusParam(name) }, v)), h('p.faint', body)));
    })),
    h('p.guide-foot.faint', 'Balance first with the speed loop at defaults. If Flamy creeps, set Pitch trim; if it surges when driven, lower Speed Kp.'));
  ws.on('params', (ps) => { if (balances) guideVals.forEach(([n, el]) => setText(el, `${n} ${Number(ps[n] ?? 0).toFixed(3)}`)); }, { now: true });

  function focusParam(name) {
    const r = rows.get(name); if (!r) return;
    r.el.scrollIntoView({ block: 'center', behavior: matchMedia('(prefers-reduced-motion: reduce)').matches ? 'auto' : 'smooth' });
    (r.el.querySelector('input.range') || r.el.querySelector('input'))?.focus({ preventScroll: true });
  }

  // ---------- per robot ----------
  function applyRobot() {
    buildGroups();
    const r = ws.desc();
    setText(subtitle, balances ? 'Changes apply to the robot as you move them. Save writes them to flash.'
      : `${r?.name || 'Robot'} parameters from robots/${ws.id}/robot.yaml. Changes apply live; Save writes them to flash.`);
    bench.el.hidden = !balances; benchTitle.hidden = balances; if (!balances) bench.set('push');
    pitchChart.querySelector('.legend span:nth-child(2)').hidden = !balances;
    setText(pitchChart.querySelector('h3'), balances ? 'Pitch' : 'Body pitch');
    setText(speedChart.querySelector('h3'), r?.holonomic ? 'Body speed' : 'Wheel speed');
    setText(pushResult, balances ? 'Push the simulated robot and watch it recover.' : `Push the simulated ${r?.name || 'robot'} and watch the body settle.`);
    updateDirty();
  }
  let schemaKey = '';
  ws.on('descRev', () => {
    const D = ws.desc(), k = JSON.stringify([D?.tune_groups, (D?.params_schema || []).map(p => [p.name, p.min, p.max])]);
    if (k !== schemaKey) { schemaKey = k; applyRobot(); }
  });

  // Push test and the tuning procedure share one card; the procedure only exists for balancing robots.
  const pushPane = h('div.bench-pane', pushResult.parentElement);
  const guidePane = h('div.bench-pane', guide.querySelector('.guide-steps'), guide.querySelector('.guide-foot'));
  const bench = panelSwitch([['push', 'Push test', pushPane], ['guide', 'Procedure', guidePane]], 'Bench');
  const benchTitle = h('h2', 'Push test');
  const benchCard = h('section.card.bench-card',
    h('div.card-head', benchTitle, bench.el, pushNote),
    pushPane, guidePane);
  const root = h('div.view-inner.tune', head,
    h('div.tune-grid',
      h('div.tune-params-wrap.scroll-y', paramsCol),
      h('div.tune-side', pitchChart, speedChart, loopChart, benchCard)));
  schemaKey = JSON.stringify([ws.desc()?.tune_groups, (ws.desc()?.params_schema || []).map(p => [p.name, p.min, p.max])]);
  applyRobot();
  return { el: root, title: 'Tune' };
}
