// Setup skills (W4): the primary "Run" control with its preconditions, and the live result panel. Used by
// the Setup page (context "setup": the physical robot only) and by Simulate & Train's "Hardware checks in sim"
// (context "sim": the same skill processes, run against the sim robot; they never tick Setup steps).
// Contract: protocol/STUDIO_API.md "Setup".
//   UI → `action {name: "skill.<n>" | "mode.<m>", step?, confirm?, stop?, context}`
//   server → `setup_action {robot, step, action, skill?, context, status: running|done|failed|refused,
//             lines[] (cumulative), result?, reason?, needs?, needs_confirm?}`
// Item lines are `<label> key=value … ok|PASS|FAIL [- note]`; the finish line `skill <name> done PASS|FAIL <summary>`
// is not an item (its summary arrives as result.summary).
import { h, replace, setText } from '../ui.js';
import { icon } from '../icons.js';
import { store, bus } from '../store.js';
import { send, isDemo } from '../ws.js';
import { activeId } from '../robots.js';

// ---------------------------------------------------------------- run state (survives re-renders)
const runs = new Map();          // `${robot}:${context}:${step || action}` -> run
let runsRev = 0;
store.set('setupRuns', 0);
const runKey = (robot, context, step, action) => `${robot}:${context}:${context === 'sim' ? action : step || action}`;
export const runFor = (robot, step, action, context = 'setup') => runs.get(runKey(robot, context, step, action)) || null;
const bumpRuns = () => store.set('setupRuns', ++runsRev);

bus.on('setup_action', (m) => {
  const robot = m.robot || activeId(), context = m.context || 'setup';
  const key = runKey(robot, context, m.step, m.action);
  let r = runs.get(key);
  const finished = r && r.status !== 'running' && r.status !== 'pending';
  if (!r || (m.status === 'running' && finished)) {
    r = { robot, context, step: m.step, action: m.action, status: 'running', lines: [], result: null, t0: Date.now(), t1: null };
    runs.set(key, r);
  }
  const incoming = Array.isArray(m.lines) ? m.lines.map(String) : [];
  // Studio sends the whole transcript of a skill run each time (`skill` present); other answers carry new lines
  const cur = r.lines;
  const cumulative = m.skill != null || (cur.length && incoming.length >= cur.length && incoming[0] === cur[0]);
  r.lines = cumulative ? incoming : cur.concat(incoming);
  r.status = m.status || r.status;
  if (m.result) r.result = { ...(r.result || {}), ...m.result };
  r.reason = m.reason || r.result?.reason || null;
  r.needs = m.needs || null;
  r.needsConfirm = !!m.needs_confirm;
  if (r.status !== 'running') r.t1 = Date.now();
  bumpRuns();
});

// ---------------------------------------------------------------- links
const qs = new URLSearchParams(location.search);
/** Linked to the physical robot (demo: `?demo=1&hw=1` previews the hardware flow with simulated output). */
export const hardwareLinked = () => {
  const l = store.get('link') || {};
  if (isDemo()) return qs.get('hw') === '1' && !!l.connected;
  return !!l.connected && l.target === 'real';
};
export const simLinked = () => { const l = store.get('link') || {}; return !!l.connected && l.target === 'sim'; };

// ---------------------------------------------------------------- what a step's action is
const MODE = {
  calibrate_imu: { title: 'Calibrate the IMU', description: 'Measures gyro bias and the level attitude while the robot sits still, then stores them.', needs: ['disarmed'] },
  wheels_test: { title: 'Wheels test', description: 'Turns the wheels without balancing. Watch that both spin forward first.', needs: ['lifted'] },
  balance: { title: 'Balance mode', description: 'Arms the balance loop. Keep a hand ready.', needs: ['armed'] },
  idle: { title: 'Idle', description: '', needs: [] },
};
const human = (s) => String(s || '').replace(/_/g, ' ').replace(/^./, c => c.toUpperCase());

/** The descriptor's skills by name (the server sends an array; older builds a map). */
export function skillsOf(D) {
  const s = D?.skills;
  if (Array.isArray(s)) return Object.fromEntries(s.filter(k => k?.name).map(k => [k.name, k]));
  return s && typeof s === 'object' ? s : {};
}

/** {kind: 'firmware'|'run', name, title, description, needs[], ranges, expect} for a step (or {action}). */
export function actionInfo(step, D) {
  const a = step?.action || '';
  if (!a) return null;
  if (a.startsWith('firmware.')) return { kind: 'firmware', name: a, title: 'Flash firmware', needs: [] };
  let m = /^skill\.(\w+)$/.exec(a);
  if (m) {
    const sk = { ...(step.skill || {}), ...(skillsOf(D)[m[1]] || {}) };
    return { kind: 'run', skill: true, name: a, title: sk.title || human(m[1]), description: sk.description || '', needs: sk.needs || [], ranges: sk.ranges || null, expect: sk.expect || null };
  }
  m = /^mode\.(\w+)$/.exec(a);
  if (m) { const md = MODE[m[1]] || { title: human(m[1]), description: '', needs: [] }; return { kind: 'run', name: a, ...md, ranges: null }; }
  return { kind: 'run', name: a, title: human(a.split('.').pop()), description: 'A robot-specific action. Studio runs it on the active robot.', needs: [] };
}

const ARMED = new Set(['balancing', 'armed_wait', 'wheels_test', 'active', 'getting_up', 'lowering', 'resting']);
const stateName = () => store.get('robot')?.state_name || null;
export const isArmed = () => ARMED.has(stateName());
/** Studio's `disarmed`: the state is idle (ESTOP, calibrating and armed states all refuse). */
export const isDisarmed = () => { const s = stateName(); return !s || s === 'idle'; };

// "lifted" can't be sensed: the operator confirms it (sent as `confirm: true`), per robot, context and step
const lifted = new Set();

/** The action block of a step (Setup) or a skill (sim checks): copy, preconditions, the Run button, the live result.
 *  opts: {context: 'setup'|'sim', onMarkDone?, onFirmware?, onLive?, onSim?, onStartSim?} */
export function actionPanel(step, D, opts = {}) {
  const { onMarkDone, onFirmware, onLive, onSim, onStartSim } = opts;
  const context = opts.context || 'setup';
  const info = actionInfo(step, D);
  if (!info) return null;
  const robot = D.id;
  if (info.kind === 'firmware') {
    return { el: h('div.sa',
      h('div.sa-top',
        h('div.sa-copy', h('strong', 'Flash from the Firmware page'), h('p', D.firmware?.status === 'ready'
          ? `Build and upload ${D.firmware.default_env || 'the default env'} over USB. The check passes once the robot answers on its own link.`
          : `${D.name}'s firmware project is planned. The Firmware page has the pin plan it will use.`)),
        h('button.btn.btn-primary.btn-lg', { onclick: onFirmware }, icon('chip'), 'Open Firmware'))), update() {}, destroy() {} };
  }

  const stepId = context === 'sim' ? null : step.id;
  const liftKey = `${robot}:${context}:${step.id || info.name}`;
  const needsLift = info.needs.includes('lifted');
  const runBtn = h('button.btn.btn-primary.btn-lg.sa-run', { onclick: () => run() }, icon('play'), h('span', `Run ${info.title.toLowerCase()}`));
  const needs = h('div.sa-needs');
  const result = h('div.sa-result');
  let view = null;
  const base = () => ({ type: 'action', name: info.name, context, ...(stepId ? { step: stepId } : {}) });

  function run(confirm = needsLift && lifted.has(liftKey)) {
    // optimistic: show the panel at once (set before sending: a local / demo server can answer synchronously)
    runs.set(runKey(robot, context, stepId, info.name), { robot, context, step: stepId, action: info.name, status: 'pending', lines: [], result: null, t0: Date.now(), t1: null });
    send({ ...base(), ...(confirm ? { confirm: true } : {}) });
    bumpRuns();
  }
  function confirmLifted() { lifted.add(liftKey); run(true); }
  function stop() { send({ ...base(), stop: true }); }

  function needRow(ok, text, extra) {
    return h('div.sa-need' + (ok ? '.is-met' : ''),
      h('span.sa-need-mark', { 'aria-hidden': 'true' }, ok ? icon('check') : h('i')), h('span', text), extra || null);
  }

  function update() {
    const st = stateName();
    const rows = [];
    let blocked = null;
    if (context === 'setup' && !hardwareLinked()) {
      rows.push(needRow(false, `Needs the physical ${D.name}`, onSim ? h('button.btn.btn-sm', { onclick: onSim }, 'Rehearse in sim') : null));
      blocked ||= `Connect the physical ${D.name} first`;
    } else if (context === 'sim' && !simLinked()) {
      rows.push(needRow(false, 'The sim is not running', onStartSim ? h('button.btn.btn-sm', { onclick: onStartSim }, 'Start sim') : null));
      blocked ||= 'Start the sim first';
    }
    for (const n of info.needs) {
      if (n === 'disarmed') {
        const ok = isDisarmed();
        const text = ok ? 'Disarmed' : st === 'estop' ? 'E-stop latched: arm and disarm once to clear it' : st === 'calibrating' ? 'Wait for the calibration to finish' : 'Disarm first';
        rows.push(needRow(ok, text, !ok && st !== 'calibrating' ? h('button.btn.btn-sm', { onclick: () => send({ type: 'arm', on: false }) }, 'Disarm') : null));
        if (!ok) blocked ||= text;
      } else if (n === 'armed') {
        const ok = isArmed();
        rows.push(needRow(ok, ok ? 'Armed' : 'Arm first, on the Live page', ok ? null : h('button.btn.btn-sm', { onclick: onLive }, 'Open Live')));
        if (!ok) blocked ||= 'Arm first';
      } else if (n === 'lifted') {
        const on = lifted.has(liftKey);
        const sw = h('button.switch.sa-lift', { role: 'switch', 'aria-checked': String(on), onclick: () => { if (lifted.has(liftKey)) lifted.delete(liftKey); else lifted.add(liftKey); update(); } },
          h('span.track'), h('span', on ? (context === 'sim' ? 'Lifted (simulated)' : 'On a stand') : 'Lift the robot first'));
        rows.push(h('div.sa-need' + (on ? '.is-met' : ''), h('span.sa-need-mark', { 'aria-hidden': 'true' }, on ? icon('check') : h('i')), sw,
          h('span.faint', context === 'sim' ? 'Confirms the same step as on the real robot' : robot === 'crab' ? 'Legs clear of the table' : 'Wheels clear of the table')));
        if (!on) blocked ||= 'Lift the robot first';
      } else rows.push(needRow(true, human(n)));
    }
    replace(needs, rows);
    needs.hidden = !rows.length;

    const r = runFor(robot, stepId, info.name, context);
    const busy = r && (r.status === 'running' || r.status === 'pending');
    runBtn.disabled = !!blocked || !!busy;
    runBtn.title = blocked || '';
    setText(runBtn.lastChild, busy ? 'Running…' : r && r.status !== 'refused' ? 'Run again' : `Run ${info.title.toLowerCase()}`);
    if (r) {
      view ||= resultView(info, step, D, { onMarkDone: context === 'setup' ? onMarkDone : null, onConfirm: confirmLifted, onStop: stop, context });
      if (!result.firstChild) result.append(view.el);
      view.sync(r);
    } else if (view) { view = null; replace(result); }
  }

  const el = h('div.sa' + (context === 'sim' ? '.sa-sim' : ''),
    h('div.sa-top',
      h('div.sa-copy', h('strong', info.title), info.description ? h('p', info.description) : null),
      runBtn),
    needs, result);
  const offs = [store.on('setupRuns', update), store.on('robot', update), store.on('link', update)];
  update();
  return { el, update, destroy: () => offs.forEach(f => f()) };
}

// ---------------------------------------------------------------- item lines
const COLS = {
  id: ['ID', ''], joint: ['Joint', ''], pos: ['Position', ''], volt: ['Voltage', 'V'], v: ['Voltage', 'V'], temp: ['Temp', '°C'],
  name: ['Name', ''], side: ['Side', ''], dir: ['Direction', ''], expected: ['Expected', ''], deg: ['Angle', '°'],
  duty_pct: ['Duty', '%'], fwd_mm_s: ['Forward', 'mm/s'], back_mm_s: ['Back', 'mm/s'], swing_deg: ['Swing', '°'],
  min_deg: ['Min', '°'], max_deg: ['Max', '°'], noise_dps: ['Noise', '°/s'], accel_g: ['|a|', 'g'],
  gyro_bias_x: ['Bias x', '°/s'], gyro_bias_y: ['Bias y', '°/s'], gyro_bias_z: ['Bias z', '°/s'], pitch_deg: ['Pitch', '°'], roll_deg: ['Roll', '°'],
  height_mm: ['Height', 'mm'], target_mm: ['Target', 'mm'], max_tilt_deg: ['Max tilt', '°'], max_err_deg: ['Max error', '°'], hold_s: ['Hold', 's'],
};
const SUFFIX = [[/_mm_s$/, 'mm/s'], [/_deg$/, '°'], [/_dps$/, '°/s'], [/_pct$/, '%'], [/_mm$/, 'mm'], [/_ms$/, 'ms'], [/_s$/, 's'], [/_g$/, 'g'], [/_mv$/, 'mV'], [/_ma$/, 'mA']];
function colLabel(k) {
  if (COLS[k]) return COLS[k];
  const u = SUFFIX.find(([re]) => re.test(k));
  return [human(u ? k.replace(u[0], '') : k), u ? u[1] : ''];
}
const DIRS = { fwd_back: 'forward, back', fwd: 'forward', rev: 'reversed', back: 'back', stalled: 'stalled', cw: 'clockwise', ccw: 'counter-cw' };
const OK_WORDS = new Set(['ok', 'OK', 'PASS', 'pass']);
const BAD_WORDS = new Set(['FAIL', 'fail', 'FAILED']);
const EYE_RE = /no encoder|by eye|watch the wheel|look at/i;

/** `<label> key=value … ok|PASS|FAIL [- note]` (the same rules as Studio's setup.parse_kv). */
export function parseLine(raw) {
  const s = String(raw).replace(/\x1b\[[0-9;]*m/g, '').trim();
  if (/^skill \w+ (start|done)\b/.test(s)) return { raw: s, hidden: true };
  const dash = s.indexOf(' - ');
  const main = dash >= 0 ? s.slice(0, dash) : s;
  const note = dash >= 0 ? s.slice(dash + 3).trim() : '';
  const words = main.split(/\s+/).filter(Boolean);
  const label = [];
  for (const w of words) { if (w.includes('=')) break; label.push(w); }
  const last = words[words.length - 1];
  let verdict = OK_WORDS.has(last) ? 'pass' : BAD_WORDS.has(last) ? 'fail' : null;
  if (verdict && label[label.length - 1] === last) label.pop();
  if (verdict === 'pass' && EYE_RE.test(note)) verdict = 'eye';
  const kv = {};
  for (const m of main.matchAll(/(\w+)=(\S+)/g)) kv[m[1]] = m[2];
  return { raw: s, kv, verdict, note, label: label.join(' '), kind: label[0] || '', isRow: !!verdict && Object.keys(kv).length >= 1 };
}

const num = (v) => { const n = parseFloat(String(v).replace(/^\+/, '')); return Number.isFinite(n) ? n : null; };

/** Live result panel for one action run. sync(run) appends only the new lines. */
function resultView(info, step, D, { onMarkDone, onConfirm, onStop, context = 'setup' }) {
  const statusTag = h('span.tag');
  const count = h('span.num.sa-count');
  const clock = h('span.num.faint.sa-clock');
  const stopBtn = h('button.btn.btn-sm.btn-quiet', { onclick: onStop, hidden: true, title: 'Send SKILL stop' }, icon('stop'), 'Stop');
  const bar = h('div.progress.sa-bar', h('i'));
  const summary = h('div.sa-summary', { 'aria-live': 'polite' });
  const thead = h('thead'), tbody = h('tbody');
  const table = h('table.table.sa-table', thead, tbody);
  const wrap = h('div.sa-table-wrap', table);
  const el = h('section.sa-panel', { 'aria-label': `${info.title} result` },
    h('div.sa-panel-head', h('strong', info.title), statusTag, h('span.sa-spacer'), count, clock, stopBtn), bar, wrap, summary);

  let cols = [], rendered = 0, parsed = [], shown = [], hasNote = false;
  const ranges = info.ranges || {};
  const outOfRange = (k, v) => { const n = num(v), rg = ranges[k]; return !!(rg && n != null && (n < rg[0] || n > rg[1])); };
  const dirBad = (k, p) => k === 'dir' && p.kv.expected != null && p.kv.dir !== p.kv.expected;

  function header() {
    const numeric = (k) => shown.some(p => p.isRow && p.kv[k] != null && num(p.kv[k]) != null && !/^[a-z]/i.test(String(p.kv[k])));
    replace(thead, h('tr', h('th', 'Item'), cols.map(k => {
      const [label, unit] = colLabel(k);
      return h('th' + (numeric(k) ? '.r' : ''), unit ? `${label} (${unit})` : label);
    }), h('th', 'Result'), hasNote ? h('th.sa-note-h', 'Note') : null));
  }
  function cell(k, p) {
    const v = p.kv[k];
    const bad = outOfRange(k, v) || dirBad(k, p);
    const txt = (k === 'dir' || k === 'expected') && v ? DIRS[v] || v : v ?? '';
    const isNum = num(v) != null && !/^[a-z]/i.test(String(v));
    const rg = ranges[k];
    return h('td' + (isNum ? '.r.num' : '') + (bad ? '.is-bad' : ''), { title: bad && rg ? `Expected ${rg[0]} to ${rg[1]}` : null }, txt);
  }
  function verdictCell(p) {
    if (p.verdict === 'pass') return h('td', h('span.tag.ok', 'Pass'));
    if (p.verdict === 'fail') return h('td', h('span.tag.danger', 'Fail'));
    if (p.verdict === 'eye') return h('td', h('span.tag.warn', 'Check by eye'));
    return h('td.faint', '');
  }
  function row(p) {
    if (!p.isRow) return h('tr.sa-msg', h('td.mono', { colspan: String(cols.length + (hasNote ? 3 : 2)) }, p.raw));
    const bad = p.verdict === 'fail' || cols.some(k => outOfRange(k, p.kv[k]) || dirBad(k, p));
    return h('tr' + (bad ? '.is-fail' : p.verdict === 'eye' ? '.is-eye' : ''), h('td.sa-item.num', p.label || p.kind), cols.map(k => cell(k, p)), verdictCell(p), hasNote ? h('td.sa-note', p.note) : null);
  }

  let tick = null;
  function sync(r) {
    if (r.lines.length < parsed.length) { parsed = []; shown = []; }
    const next = r.lines.slice(parsed.length).map(parseLine);
    parsed = parsed.concat(next);
    shown = parsed.filter(p => !p.hidden);
    const keys = [];
    for (const p of shown) if (p.isRow) for (const [k, v] of Object.entries(p.kv)) {
      if (keys.includes(k)) continue;
      if (k === 'name' && p.label.split(' ').includes(String(v))) continue;   // "joint lf name=lf"
      keys.push(k);
    }
    const noteNow = shown.some(p => p.isRow && p.note);
    if (keys.join() !== cols.join() || noteNow !== hasNote || rendered > shown.length) { cols = keys; hasNote = noteNow; rendered = 0; replace(tbody); header(); }
    table.classList.toggle('no-cols', !cols.length);
    for (; rendered < shown.length; rendered++) tbody.append(row(shown[rendered]));
    if (next.length && r.status === 'running') wrap.scrollTop = wrap.scrollHeight;

    const rowsP = shown.filter(p => p.isRow);
    const failed = r.result?.failed ?? rowsP.filter(p => p.verdict === 'fail').length;
    const passed = r.result?.passed ?? rowsP.filter(p => p.verdict !== 'fail').length;
    const eyes = rowsP.filter(p => p.verdict === 'eye').length;
    const total = r.result?.total ?? info.expect ?? null;
    const st = r.status;
    const manual = st === 'refused' && !r.needs && !!r.result?.summary;   // the robot said: do this one by hand
    statusTag.className = 'tag ' + (st === 'done' ? 'ok' : st === 'failed' ? 'danger' : st === 'refused' ? 'warn' : 'ember');
    setText(statusTag, manual ? 'By hand' : { pending: 'Starting', running: 'Running', done: 'Passed', failed: 'Failed', refused: 'Not run' }[st] || human(st));
    setText(count, total && rowsP.length ? `${Math.min(rowsP.length, total)} of ${total}` : rowsP.length ? `${rowsP.length} read` : '');
    stopBtn.hidden = !(st === 'running' && info.skill);
    bar.className = 'progress sa-bar' + (st === 'done' ? ' ok' : st === 'failed' ? ' is-failed' : ' ember') + (total || st !== 'running' ? '' : ' is-indet');
    bar.firstChild.style.setProperty('--v', st === 'running' || st === 'pending' ? (total ? Math.min(1, rowsP.length / total) : 0.3) : 1);
    bar.hidden = st === 'refused';
    wrap.hidden = !shown.length;

    clearInterval(tick);
    const secs = st !== 'running' && st !== 'pending' && r.result?.duration_s != null ? r.result.duration_s : ((r.t1 || Date.now()) - r.t0) / 1000;
    setText(clock, st === 'refused' ? '' : `${Number(secs).toFixed(1)} s`);
    if (st === 'running' || st === 'pending') tick = setInterval(() => { if (!el.isConnected) { clearInterval(tick); return; } setText(clock, `${((Date.now() - r.t0) / 1000).toFixed(1)} s`); }, 100);

    const done = context === 'setup' && (D.setup?.steps || []).find(s => s.id === step.id)?.done;
    const markBtn = () => !onMarkDone ? (context === 'sim' && st === 'done' ? h('span.sa-done.is-sim', icon('check'), 'Rehearsal passed') : null)
      : !done ? h('button.btn.btn-primary', { onclick: onMarkDone }, icon('check'), 'Mark step done') : h('span.sa-done', icon('check'), 'Step done');
    if (st === 'refused' && r.needsConfirm) {
      replace(summary, h('div.sa-sum-line',
        h('p.sa-refused', icon('info'), h('span', context === 'sim' ? `${r.reason || 'Confirm the robot is lifted'}. The sim asks the same question as the real robot.` : `${r.reason || 'Confirm the robot is lifted'}. Studio needs your word that ${D.name} is on a stand.`)),
        h('span.sa-spacer'),
        h('button.btn.btn-primary', { onclick: onConfirm }, icon('check'), 'It\'s on a stand, run it')));
    } else if (manual) {
      replace(summary,
        h('div.sa-manual', h('strong', 'Do this one by hand'), h('p', r.result.summary)),
        h('div.sa-sum-line', h('span.faint', `${D.name} can't run it on its own${r.reason ? ` (${r.reason})` : ''}.`), h('span.sa-spacer'), markBtn()));
    } else if (st === 'refused') {
      replace(summary, h('p.sa-refused', icon('info'), h('span', r.reason || r.result?.summary || r.lines[0] || `${D.name} did not run it.`)));
    } else if (st === 'done' || st === 'failed') {
      const fails = rowsP.filter(p => p.verdict === 'fail' || cols.some(k => outOfRange(k, p.kv[k]) || dirBad(k, p)));
      const sum = r.result?.summary;
      replace(summary,
        h('div.sa-sum-line',
          rowsP.length ? h('span.sa-sum-n', h('strong.num', String(passed)), ' passed') : null,
          failed ? h('span.sa-sum-n.is-bad', h('strong.num', String(failed)), ' failed') : null,
          eyes ? h('span.sa-sum-n.is-eye', h('strong.num', String(eyes)), ' to check by eye') : null,
          sum ? h('span.sa-sum-text', sum) : null,
          h('span.sa-spacer'),
          st === 'done' ? markBtn() : null),
        st === 'failed' && fails.length ? h('ul.sa-fixes', fails.slice(0, 4).map(p => h('li', h('span.num', p.label || p.kind), h('span', p.note || p.raw)))) : null,
        st === 'failed' && r.reason ? h('p.faint.sa-again', `Stopped: ${r.reason}.`) : null,
        st === 'failed' ? h('p.faint.sa-again', 'Fix what is marked, then run it again.') : null);
    } else replace(summary);
  }
  return { el, sync };
}
