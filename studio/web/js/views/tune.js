// Tune (W4): parameters by the robot's tune_groups (slider + exact value, markers for what differs from
// the robot's flash and from the default, reset per param and per group), live charts of the fields the
// descriptor names in `tune.charts`, snapshots, training results, and a save bar. One screen, no page scroll.
import { h, setText, replace, sfmt, toast } from '../ui.js';
import { icon } from '../icons.js';
import { store, bus } from '../store.js';
import { send } from '../ws.js';
import { paramsFor } from '../robots.js';
import { panelSwitch } from './common.js';
import { TraceChart, unitOf } from '../components/trace_chart.js';
import { tuneTools } from '../components/tune_tools.js';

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
  Gait: 'Tripod is fastest; ripple and wave keep more feet down.', 'Stand & get-up': 'Kickstand rest angle and the self get-up sequence.',
};

/** Charts when the descriptor names none. */
function defaultCharts(D) {
  const caps = D?.capabilities || [];
  if (caps.includes('balance')) return [{ title: 'Pitch', series: ['pitch_deg', 'target_pitch_deg'] }, { title: 'Wheel speed', series: ['v_left', 'v_right', 'cmd_v'] }];
  if (D?.holonomic) return [{ title: 'Body pitch', series: ['pitch_deg'] }, { title: 'Speed', series: ['v', 'cmd_v'] }];
  return [{ title: 'Side speeds', series: ['v_left', 'v_right', 'cmd_v'] }, { title: 'Body attitude', series: ['pitch_deg', 'roll_deg'] }];
}

export function tuneView(ws) {
  const rows = new Map(); // name -> {sync, mark, el}
  let model = tuneModel(ws);
  let PARAMS = model.params;
  const balances = () => (ws.desc()?.capabilities || []).includes('balance');
  let sendTimer = null, pendingSend = null;

  function sendParam(p, value, now = false) {
    pendingSend = { type: 'param_set', id: p.id, name: p.name, value };
    if (now) { clearTimeout(sendTimer); sendTimer = null; send(pendingSend); pendingSend = null; return; }
    if (sendTimer) return;
    sendTimer = setTimeout(() => { sendTimer = null; if (pendingSend) { send(pendingSend); pendingSend = null; } }, 66);
  }
  const savedOf = (p) => store.get('saved')?.[p.name] ?? p.default;
  const valueOf = (p) => store.get('params')?.[p.name] ?? p.default;

  // ---------------------------------------------------------------- one parameter
  function paramRow(p, onMark) {
    const dec = decimals(p.step);
    const isBool = p.min === 0 && p.max === 1 && p.step === 1;
    const frac = (v) => Math.max(0, Math.min(1, (v - p.min) / (p.max - p.min || 1)));
    const dot = h('span.chg-dot', { title: 'Changed, not saved to the robot' });
    const resetBtn = h('button.btn.btn-quiet.btn-icon.btn-sm.param-reset', { title: `Reset to default (${Number(p.default).toFixed(dec)})`, 'aria-label': `Reset ${p.label} to default`, onclick: () => commit(p.default) }, icon('reset'));
    const num = h('input.field.num', { type: 'number', step: String(p.step), min: String(p.min), max: String(p.max), 'aria-label': `${p.label} value`, inputmode: 'decimal' });
    const was = h('span.param-was.num');
    let control, setControl, ctl;
    if (isBool) {
      control = h('button.switch', { role: 'switch', 'aria-label': p.label, onclick: () => commit(control.getAttribute('aria-checked') === 'true' ? 0 : 1) }, h('span.track'));
      setControl = (v) => control.setAttribute('aria-checked', String(v >= 0.5));
      ctl = h('div.param-ctl.is-bool', control);
    } else {
      control = h('input.range', { type: 'range', min: String(p.min), max: String(p.max), step: String(p.step), 'aria-label': p.label });
      setControl = (v) => { control.value = String(v); control.style.setProperty('--p', `${frac(v) * 100}%`); };
      control.addEventListener('input', () => {
        const v = Number(control.value);
        num.value = v.toFixed(dec);
        control.style.setProperty('--p', `${frac(v) * 100}%`);
        local = v; mark();
        sendParam(p, v);
      });
      control.addEventListener('change', () => sendParam(p, Number(control.value), true));
      // notches on the track: the default (quiet) and, while unsaved, the value in the robot's flash (ember)
      const nDef = h('i.notch.notch-def', { style: { '--f': frac(p.default) }, title: `Default ${Number(p.default).toFixed(dec)}` });
      const nSaved = h('i.notch.notch-saved');
      ctl = h('div.param-ctl', control, nDef, nSaved);
      ctl._saved = nSaved;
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
    function current() { return local ?? valueOf(p); }
    function mark() {
      const v = current(), saved = savedOf(p);
      const changed = !eq(v, saved, p), offDefault = !eq(v, p.default, p);
      el.classList.toggle('is-changed', changed);
      el.classList.toggle('is-off-default', offDefault);
      resetBtn.hidden = !offDefault;
      setText(was, changed ? `robot ${Number(saved).toFixed(dec)}` : '');
      was.title = changed ? 'Value saved in the robot\'s flash' : '';
      if (!isBool) {
        control.classList.toggle('changed', changed);
        ctl._saved.hidden = !changed;
        ctl._saved.style.setProperty('--f', frac(saved));
      }
      onMark?.();
    }
    function sync() {
      const v = valueOf(p);
      const editing = document.activeElement === control || document.activeElement === num;
      if (!editing || local == null || eq(local, v, p)) local = null;
      if (local != null) return;
      setControl(v); num.value = Number(v).toFixed(dec); mark();
    }
    const el = h('div.param', { 'data-name': p.name },
      h('div.param-top',
        h('label.param-label', { title: p.note ? `${p.name}: ${p.note}` : p.name }, dot, h('span.param-name', p.label), h('span.param-id.mono', p.name)),
        h('div.param-val', resetBtn, num, h('span.unit', { title: p.unit || '' }, p.unit || ''))),
      ctl,
      h('div.param-note', was, p.note && !isBool ? h('span.faint', p.note) : null));
    rows.set(p.name, { sync, mark, el, p });
    return el;
  }

  // ---------------------------------------------------------------- groups
  const paramsCol = h('div.tune-params');
  const groupMarks = [];
  function buildGroups() {
    rows.clear(); groupMarks.length = 0;
    model = tuneModel(ws); PARAMS = model.params;
    const groups = model.groups.map(g => {
      const unsaved = h('span.tag.ember.pg-unsaved', { hidden: true });
      const resetG = h('button.btn.btn-quiet.btn-sm.pg-reset', { hidden: true, title: `Set every ${g.name} parameter to its default`, onclick: () => {
        let n = 0;
        for (const p of g.params) if (!eq(valueOf(p), p.default, p)) { rows.get(p.name)?.el && commitDefault(p); n++; }
        if (n) toast(`${g.name}: ${n} reset to default. Not saved yet.`);
      } }, icon('reset'), 'Defaults');
      const update = () => {
        const n = g.params.filter(p => !eq(valueOf(p), savedOf(p), p)).length;
        unsaved.hidden = !n; setText(unsaved, `${n} unsaved`);
        resetG.hidden = !g.params.some(p => !eq(valueOf(p), p.default, p));
      };
      groupMarks.push(update);
      const body = h('div.card-body', g.params.map(p => paramRow(p)));
      const card = h('section.card.pgroup', { id: `pg-${ws.id}-${g.id}` },
        h('div.card-head', h('h2', g.name), NOTES[g.name] ? h('span.sub', NOTES[g.name]) : h('span.sub'), unsaved, resetG),
        body);
      return card;
    });
    replace(paramsCol, groups.length ? groups : h('section.card.empty-card', h('p.faint', `${ws.desc()?.name || 'This robot'} has no parameters in its manifest yet.`)));
    rows.forEach(r => r.sync());
    groupMarks.forEach(f => f());
  }
  function commitDefault(p) { send({ type: 'param_set', id: p.id, name: p.name, value: p.default }); }

  // ---------------------------------------------------------------- save bar
  const barCount = h('strong.num');
  const barText = h('span.sb-text');
  const barNames = h('span.sb-names');
  const revertBtn = h('button.btn', { disabled: true, onclick: () => {
    for (const p of PARAMS) if (!eq(valueOf(p), savedOf(p), p)) send({ type: 'param_set', id: p.id, name: p.name, value: savedOf(p) });
  } }, 'Revert');
  const saveBtn = h('button.btn.btn-primary', { disabled: true, onclick: () => {
    send({ type: 'param_save' });
    store.set('saved', { ...store.get('params') }); // optimistic; robot ACKs via log
    toast(`Saved to ${ws.desc()?.name || 'the robot'} (flash)`, { icon: icon('check') });
  } }, icon('flash'), 'Save to robot');
  const bar = h('div.tune-savebar', { role: 'status' },
    h('span.sb-mark', { 'aria-hidden': 'true' }), h('div.sb-copy', h('div.sb-line', barCount, barText), barNames), revertBtn, saveBtn);
  function updateDirty() {
    const changed = PARAMS.filter(p => !eq(valueOf(p), savedOf(p), p));
    const n = changed.length;
    bar.classList.toggle('is-dirty', !!n);
    setText(barCount, n ? String(n) : '');
    setText(barText, n ? ` unsaved change${n === 1 ? '' : 's'}` : `Everything matches ${ws.desc()?.name || 'the robot'}'s flash`);
    setText(barNames, n ? changed.slice(0, 4).map(p => p.label).join(', ') + (n > 4 ? ` and ${n - 4} more` : '') : 'Changes apply live as you move them; saving writes them to flash.');
    saveBtn.disabled = !n; revertBtn.disabled = !n;
    groupMarks.forEach(f => f());
  }

  ws.on('params', () => { rows.forEach(r => r.sync()); updateDirty(); });
  ws.on('saved', () => { rows.forEach(r => r.mark()); updateDirty(); });

  const subtitle = h('p.muted');
  const head = h('div.view-head', h('div.titles', h('h1', 'Tune'), subtitle));

  // ---------------------------------------------------------------- charts
  const chartsCol = h('div.tune-charts');
  let charts = [];
  function buildCharts() {
    charts.forEach(c => c.chart.destroy());
    const D = ws.desc();
    const given = D?.tune_charts?.length ? D.tune_charts : D?.tune?.charts;
    const spec = (given?.length ? given : defaultCharts(D)).slice(0, 4);
    charts = spec.map(cs => {
      const c = h('canvas.chart', { role: 'img', 'aria-label': `${cs.title} chart` });
      const chart = new TraceChart(c, cs.series, { unit: cs.unit });
      const val = h('span.chart-val.num');
      const legend = h('div.legend', chart.series.map(s => h('span', h('i.sw' + (s.dash ? '.dash' : ''), { style: { borderColor: `var(${s.color})` } }), s.label)));
      const card = h('section.card.chart-card', h('div.chart-head', h('h3', cs.title), legend, val), h('div.chart-body', c));
      return { chart, val, card, unit: chart.unit, signed: chart.sym };
    });
    replace(chartsCol, charts.map(c => c.card));
  }
  const t0 = performance.now();
  let lastImu = {};   // chart series may name IMU fields (roll, accel_trust, …): the newest IMU sample rides along
  bus.on('imu', (m) => { if (ws.active()) lastImu = m; });
  bus.on('state', (s) => {
    if (!ws.active()) return;
    const t = (performance.now() - t0) / 1000;
    const row = { ...lastImu, ...s };
    for (const c of charts) c.chart.push(t, row);
    trackPush(s);
  });
  let lastVal = 0;
  setInterval(() => {
    if (!ws.active() || !root.isConnected || performance.now() - lastVal < 200) return;
    lastVal = performance.now();
    for (const c of charts) {
      const v = c.chart.latest(0);
      const d = c.unit === '°' ? 2 : c.unit === 'mV' || Math.abs(v) >= 100 ? 0 : 1;
      setText(c.val, Number.isFinite(v) ? `${c.signed ? sfmt(v, d) : v.toFixed(d)}${c.unit === '°' ? '°' : c.unit ? ` ${c.unit}` : ''}` : 'no data');
    }
  }, 250);

  // ---------------------------------------------------------------- bench: push test + procedure
  const force = h('input.range', { type: 'range', min: '0.5', max: '8', step: '0.1', value: '2', 'aria-label': 'Push force' });
  const forceOut = h('span.num', '2.0 N');
  const setF = () => { setText(forceOut, `${Number(force.value).toFixed(1)} N`); force.style.setProperty('--p', `${((force.value - 0.5) / 7.5) * 100}%`); };
  force.addEventListener('input', setF); setF();
  const pushBtn = h('button.btn', { onclick: () => { send({ type: 'sim', action: 'push', force_n: Number(force.value) }); armPush(); } }, icon('push'), 'Push');
  const pushResult = h('p.push-result.faint', 'Push the simulated robot and watch it recover.');
  const pushNote = h('p.faint.push-note');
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
  const steps = [
    ['kp_pitch', 'Raise Kp until it oscillates slightly', 'Start low with Ki and Kd at 0. Increase Pitch Kp until Flamy holds itself up and just starts a fast wobble.'],
    ['kd_pitch', 'Add Kd to damp the wobble', 'Increase Pitch Kd until the oscillation dies out. Too much makes it buzz and feel nervous.'],
    ['ki_pitch', 'Then a little Ki', 'Add Pitch Ki only to remove a slow lean or drift. Small steps; it winds up quickly.'],
  ];
  const guideVals = [];
  const guide = h('div.bench-guide',
    h('ol.guide-steps', steps.map(([name, title, body], i) => {
      const v = h('span.num'); guideVals.push([name, v]);
      return h('li', h('span.step-n', String(i + 1)),
        h('div', h('div.step-title', h('span', title), h('button.btn.btn-sm.btn-quiet', { onclick: () => focusParam(name) }, v)), h('p.faint', body)));
    })),
    h('p.guide-foot.faint', 'Balance first with the speed loop at defaults. If Flamy creeps, set Pitch trim; if it surges when driven, lower Speed Kp.'));
  ws.on('params', (ps) => { if (balances()) guideVals.forEach(([n, el]) => setText(el, `${n} ${Number(ps[n] ?? 0).toFixed(3)}`)); }, { now: true });
  function focusParam(name) {
    const r = rows.get(name); if (!r) return;
    r.el.scrollIntoView({ block: 'center', behavior: matchMedia('(prefers-reduced-motion: reduce)').matches ? 'auto' : 'smooth' });
    (r.el.querySelector('input.range') || r.el.querySelector('input'))?.focus({ preventScroll: true });
  }
  const benchEl = h('div.tt-pane.tt-bench.scroll-y',
    h('div.push-body', h('div.push-row', h('span.faint', 'Force'), force, forceOut, pushBtn), pushNote, pushResult),
    guide);

  // ---------------------------------------------------------------- tools card
  const tools = tuneTools(ws, { rows: () => PARAMS, onCompare: (on) => { root.classList.toggle('is-comparing', on); if (on) tabs.set('snaps'); } });
  const tabs = panelSwitch([['snaps', 'Snapshots', tools.snapEl], ['train', 'From training', tools.trainEl], ['bench', 'Bench', benchEl]], 'Tune tools');
  const toolsCard = h('section.card.tune-tools', h('div.card-head', tabs.el), tools.snapEl, tools.trainEl, benchEl);

  // ---------------------------------------------------------------- per robot
  function applyRobot() {
    buildGroups(); buildCharts();
    const r = ws.desc();
    // few parameters: params + tools share the left column and the charts get the full height
    root.classList.toggle('is-compact', PARAMS.length <= 14);
    setText(subtitle, `${r?.name || 'Robot'} parameters, grouped as in robots/${ws.id}/robot.yaml. Changes apply live; saving writes them to flash.`);
    guide.hidden = !balances();
    tabs.el.querySelector('[data-k="bench"]').textContent = balances() ? 'Bench' : 'Push test';
    setText(pushResult, balances() ? 'Push the simulated robot and watch it recover.' : `Push the simulated ${r?.name || 'robot'} and watch the body settle.`);
    updateDirty();
  }
  let schemaKey = '';
  const keyOf = (D) => JSON.stringify([D?.tune_groups, D?.tune_charts, D?.tune?.charts, (D?.params_schema || []).map(p => [p.name, p.min, p.max, p.default])]);
  ws.on('descRev', () => { const k = keyOf(ws.desc()); if (k !== schemaKey) { schemaKey = k; applyRobot(); } });

  const root = h('div.view-inner.tune', head,
    h('div.tune-grid',
      h('div.tune-left', h('div.tune-params-wrap.scroll-y', paramsCol), bar),
      chartsCol,
      toolsCard));
  schemaKey = keyOf(ws.desc());
  applyRobot();
  return { el: root, title: 'Tune' };
}
