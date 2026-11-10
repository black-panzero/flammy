// Setup step actions (W4): the primary "Run" control with its preconditions, and the live result panel.
//   UI → `action {name: "skill.<n>" | "mode.<m>", step}`
//   server → `setup_action {robot, step, action, status: running|done|failed|refused, lines[], result?}`
// Lines are robot LOG output. A line made of `key=value` tokens becomes a table row (servo scan, channel
// test, ...); a trailing ok / PASS / FAIL becomes the row's verdict and text after " - " its note.
import { h, replace, setText } from '../ui.js';
import { icon } from '../icons.js';
import { store, bus } from '../store.js';
import { send } from '../ws.js';
import { activeId } from '../robots.js';

// ---------------------------------------------------------------- run state (survives re-renders)
const runs = new Map();          // `${robot}:${step || action}` -> run
let runsRev = 0;
store.set('setupRuns', 0);
const runKey = (robot, step, action) => `${robot}:${step || action}`;
export const runFor = (robot, step, action) => runs.get(runKey(robot, step, action)) || null;

bus.on('setup_action', (m) => {
  const robot = m.robot || activeId();
  const key = runKey(robot, m.step, m.action);
  let r = runs.get(key);
  const finished = r && r.status !== 'running' && r.status !== 'pending';
  if (!r || (m.status === 'running' && finished)) {
    r = { robot, step: m.step, action: m.action, status: 'running', lines: [], result: null, t0: Date.now(), t1: null };
    runs.set(key, r);
  }
  const incoming = Array.isArray(m.lines) ? m.lines.map(String) : [];
  // servers may send the whole transcript each time or only the new lines; accept both
  const cur = r.lines;
  const cumulative = cur.length && incoming.length >= cur.length && incoming[0] === cur[0] && incoming[cur.length - 1] === cur[cur.length - 1];
  r.lines = cumulative ? incoming : cur.concat(incoming);
  r.status = m.status || r.status;
  if (m.result) r.result = { ...(r.result || {}), ...m.result };
  if (r.status !== 'running') r.t1 = Date.now();
  store.set('setupRuns', ++runsRev);
});

// ---------------------------------------------------------------- what a step's action is
const MODE = {
  calibrate_imu: { title: 'Calibrate the IMU', description: 'Measures gyro bias and the level attitude while the robot sits still for three seconds, then saves them.', needs: ['disarmed'] },
  wheels_test: { title: 'Wheels test', description: 'Turns each wheel one revolution each way without balancing. Watch that both spin forward first.', needs: ['lifted'] },
  balance: { title: 'Balance mode', description: 'Arms the balance loop. Keep a hand ready.', needs: ['armed'] },
  idle: { title: 'Idle', description: '', needs: [] },
};
const human = (s) => String(s || '').replace(/_/g, ' ').replace(/^./, c => c.toUpperCase());

/** {kind: 'firmware'|'run'|null, name, title, description, needs[], ranges} for a step. */
export function actionInfo(step, D) {
  const a = step?.action || '';
  if (!a) return null;
  if (a === 'firmware.upload') return { kind: 'firmware', name: a, title: 'Flash firmware', needs: [] };
  let m = /^skill\.(\w+)$/.exec(a);
  if (m) {
    const sk = D.skills?.[m[1]] || {};
    return { kind: 'run', name: a, title: sk.title || human(m[1]), description: sk.description || '', needs: sk.needs || [], ranges: sk.ranges || null, expect: sk.expect || null };
  }
  m = /^mode\.(\w+)$/.exec(a);
  if (m) { const md = MODE[m[1]] || { title: human(m[1]), description: '', needs: [] }; return { kind: 'run', name: a, ...md, ranges: null }; }
  return { kind: 'run', name: a, title: human(a.split('.').pop()), description: 'A robot-specific action. Studio runs it on the active robot.', needs: [] };
}

const ARMED = new Set(['balancing', 'armed_wait', 'wheels_test', 'active', 'getting_up', 'lowering']);
export const isArmed = () => ARMED.has(store.get('robot')?.state_name);

// "lifted" can't be sensed: the user confirms it, per robot and step, for this session
const lifted = new Set();

/** The action block of a step: copy, preconditions, the primary button, and the live result. */
export function actionPanel(step, D, { onMarkDone, onFirmware, onLive }) {
  const info = actionInfo(step, D);
  if (!info) return null;
  const robot = D.id;
  if (info.kind === 'firmware') {
    return { el: h('div.sa',
      h('div.sa-top',
        h('div.sa-copy', h('strong', 'Flash from the Firmware page'), h('p', D.firmware?.status === 'ready'
          ? `Build and upload ${D.firmware.default_env || 'the default env'} over USB. Studio checks the version the robot reports afterwards.`
          : `${D.name}'s firmware project is planned. The Firmware page has the pin plan it will use.`)),
        h('button.btn.btn-primary.btn-lg', { onclick: onFirmware }, icon('chip'), 'Open Firmware'))), update() {}, destroy() {} };
  }

  const liftKey = `${robot}:${step.id}`;
  const runBtn = h('button.btn.btn-primary.btn-lg.sa-run', { onclick: run }, icon('play'), h('span', `Run ${info.title.toLowerCase()}`));
  const needs = h('div.sa-needs');
  const result = h('div.sa-result');
  let view = null;

  function run() {
    // optimistic: show the panel at once; the server's `setup_action` messages fill it (set before
    // sending, since a local / demo server can answer synchronously)
    const k = runKey(robot, step.id, info.name);
    runs.set(k, { robot, step: step.id, action: info.name, status: 'pending', lines: [], result: null, t0: Date.now(), t1: null });
    send({ type: 'action', name: info.name, step: step.id });
    store.set('setupRuns', ++runsRev);
  }

  function needRow(n, ok, text, extra) {
    return h('div.sa-need' + (ok ? '.is-met' : ''),
      h('span.sa-need-mark', { 'aria-hidden': 'true' }, ok ? icon('check') : h('i')), h('span', text), extra || null);
  }

  function update() {
    const link = store.get('link') || {};
    const armed = isArmed();
    const rows = [];
    let blocked = null;
    if (!link.connected) { rows.push(needRow('link', false, `Connect to ${D.name} first`)); blocked ||= `Connect to ${D.name} first`; }
    for (const n of info.needs) {
      if (n === 'disarmed') {
        rows.push(needRow(n, !armed, armed ? 'Disarm first' : 'Disarmed',
          armed ? h('button.btn.btn-sm', { onclick: () => send({ type: 'arm', on: false }) }, 'Disarm') : null));
        if (armed) blocked ||= 'Disarm first';
      } else if (n === 'armed') {
        rows.push(needRow(n, armed, armed ? 'Armed' : 'Arm first, on the Live page', armed ? null : h('button.btn.btn-sm', { onclick: onLive }, 'Open Live')));
        if (!armed) blocked ||= 'Arm first';
      } else if (n === 'lifted') {
        const on = lifted.has(liftKey);
        const sw = h('button.switch.sa-lift', { role: 'switch', 'aria-checked': String(on), onclick: () => { if (lifted.has(liftKey)) lifted.delete(liftKey); else lifted.add(liftKey); update(); } },
          h('span.track'), h('span', on ? 'On a stand' : 'Lift the robot first'));
        rows.push(h('div.sa-need' + (on ? '.is-met' : ''), h('span.sa-need-mark', { 'aria-hidden': 'true' }, on ? icon('check') : h('i')), sw,
          h('span.faint', robot === 'crab' ? 'Legs clear of the table' : 'Wheels clear of the table')));
        if (!on) blocked ||= 'Lift the robot first';
      } else rows.push(needRow(n, true, human(n)));
    }
    replace(needs, rows);
    needs.hidden = !rows.length;

    const r = runFor(robot, step.id, info.name);
    const busy = r && (r.status === 'running' || r.status === 'pending');
    runBtn.disabled = !!blocked || !!busy;
    runBtn.title = blocked || '';
    setText(runBtn.lastChild, busy ? 'Running…' : r && r.status !== 'refused' ? 'Run again' : `Run ${info.title.toLowerCase()}`);
    if (r) {
      view ||= resultView(info, step, D, { onMarkDone });
      if (!result.firstChild) result.append(view.el);
      view.sync(r);
    } else if (view) { view = null; replace(result); }
  }

  const el = h('div.sa',
    h('div.sa-top',
      h('div.sa-copy', h('strong', info.title), info.description ? h('p', info.description) : null),
      runBtn),
    needs, result);
  const offs = [store.on('setupRuns', update), store.on('robot', update), store.on('link', update)];
  update();
  return { el, update, destroy: () => offs.forEach(f => f()) };
}

// ---------------------------------------------------------------- line parsing
const COLS = {
  id: ['ID', ''], leg: ['Leg', ''], joint: ['Joint', ''], pos: ['Position', ''], v: ['Voltage', 'V'], volt: ['Voltage', 'V'],
  temp: ['Temp', '°C'], ma: ['Current', 'mA'], ch: ['Ch', ''], motor: ['Motor', ''], dir: ['Direction', ''], expected: ['Expected', ''],
  mm_s: ['Speed', 'mm/s'], wheel: ['Wheel', ''], steps: ['Steps', ''], rps: ['Rev/s', ''], bogie: ['Bogie', ''], angle: ['Angle', '°'],
  min: ['Min', '°'], max: ['Max', '°'], cmd: ['Command', '°'], deg: ['Angle', '°'], offset: ['Offset', ''], pitch: ['Pitch', '°'], roll: ['Roll', '°'],
  x: ['x', ''], y: ['y', ''], z: ['z', ''],
};
const DIRS = { fwd: 'forward', rev: 'reverse', cw: 'clockwise', ccw: 'counter-cw' };
const FAIL_RE = /\b(FAIL(?:ED)?|ERROR|ERR|TIMEOUT|MISSING|NO[ _]ANSWER|NOT FOUND)\b/i;
const PASS_RE = /\b(PASS(?:ED)?|OK)\b/i;

export function parseLine(raw) {
  const s = String(raw).replace(/\x1b\[[0-9;]*m/g, '');
  const dash = s.indexOf(' - ');
  const head = dash >= 0 ? s.slice(0, dash) : s;
  const note = dash >= 0 ? s.slice(dash + 3).trim() : '';
  const kv = {};
  for (const m of head.matchAll(/(?:^|\s)([a-z_][\w]*)[=:](\S+)/gi)) kv[m[1].toLowerCase()] = m[2];
  const verdict = FAIL_RE.test(head) ? 'fail' : /\bWARN(?:ING)?\b/i.test(head) ? 'warn' : PASS_RE.test(head) ? 'pass' : null;
  const label = (/^\s*([a-z][\w-]*)\s+(?=[a-z_]+[=:])/i.exec(s) || [])[1] || '';
  return { raw: s, kv, verdict, note, label, isRow: Object.keys(kv).length >= 2 };
}

const num = (v) => { const n = parseFloat(String(v).replace(/^\+/, '')); return Number.isFinite(n) ? n : null; };

/** Live result panel for one action run. sync(run) appends only the new lines. */
function resultView(info, step, D, { onMarkDone }) {
  const statusTag = h('span.tag');
  const count = h('span.num.sa-count');
  const clock = h('span.num.faint.sa-clock');
  const bar = h('div.progress.sa-bar', h('i'));
  const summary = h('div.sa-summary', { 'aria-live': 'polite' });
  const thead = h('thead'), tbody = h('tbody');
  const table = h('table.table.sa-table', thead, tbody);
  const wrap = h('div.sa-table-wrap', table);
  const el = h('section.sa-panel', { 'aria-label': `${info.title} result` },
    h('div.sa-panel-head', h('strong', info.title), statusTag, h('span.sa-spacer'), count, clock), bar, wrap, summary);

  let cols = [], rendered = 0, parsed = [];
  const ranges = info.ranges || {};

  function header() {
    replace(thead, h('tr', cols.map(k => {
      const [label, unit] = COLS[k] || [human(k), ''];
      return h('th' + (k === 'id' || k === 'ch' ? '' : '.r'), unit ? `${label} (${unit})` : label);
    }), h('th', 'Result'), h('th.sa-note-h', 'Note')));
  }
  function cell(k, v, p) {
    let txt = v ?? '', bad = false;
    if (k === 'dir' && v) txt = DIRS[v] || v;
    if (k === 'expected' && v) txt = DIRS[v] || v;
    if (k === 'dir' && p.kv.expected && v !== p.kv.expected) bad = true;
    const n = num(v);
    const rg = ranges[k];
    if (rg && n != null && (n < rg[0] || n > rg[1])) bad = true;
    const isNum = n != null && !/^[a-z]/i.test(String(v)) && k !== 'id' && k !== 'ch';
    return h('td' + (isNum ? '.r.num' : k === 'id' || k === 'ch' ? '.num' : '') + (bad ? '.is-bad' : ''), { title: bad && rg ? `Expected ${rg[0]} to ${rg[1]}` : null }, txt);
  }
  function verdictCell(p) {
    if (p.verdict === 'pass') return h('td', h('span.tag.ok', 'Pass'));
    if (p.verdict === 'fail') return h('td', h('span.tag.danger', 'Fail'));
    if (p.verdict === 'warn') return h('td', h('span.tag.warn', 'Check'));
    return h('td.faint', '');
  }
  function row(p) {
    if (!p.isRow) return h('tr.sa-msg', h('td.mono', { colspan: String(cols.length + 2) }, p.raw));
    const anyBad = cols.some(k => {
      const n = num(p.kv[k]), rg = ranges[k];
      return (rg && n != null && (n < rg[0] || n > rg[1])) || (k === 'dir' && p.kv.expected && p.kv[k] !== p.kv.expected);
    });
    return h('tr' + (p.verdict === 'fail' || anyBad ? '.is-fail' : ''), cols.map(k => cell(k, p.kv[k], p)), verdictCell(p), h('td.sa-note', p.note));
  }

  let tick = null;
  function sync(r) {
    const next = r.lines.slice(parsed.length).map(parseLine);
    parsed = parsed.concat(next);
    const keys = [];
    for (const p of parsed) if (p.isRow) for (const k of Object.keys(p.kv)) if (!keys.includes(k)) keys.push(k);
    if (keys.join() !== cols.join() || rendered > parsed.length) {
      cols = keys; rendered = 0; replace(tbody); header();
    }
    table.classList.toggle('no-cols', !cols.length);
    for (; rendered < parsed.length; rendered++) tbody.append(row(parsed[rendered]));
    if (next.length && r.status === 'running') wrap.scrollTop = wrap.scrollHeight;

    const rowsP = parsed.filter(p => p.isRow);
    const failed = r.result?.failed ?? rowsP.filter(p => p.verdict === 'fail').length;
    const passed = r.result?.passed ?? rowsP.filter(p => p.verdict === 'pass').length;
    const total = r.result?.total ?? info.expect ?? null;
    const st = r.status;
    statusTag.className = 'tag ' + (st === 'done' ? 'ok' : st === 'failed' ? 'danger' : st === 'refused' ? 'warn' : 'ember');
    setText(statusTag, { pending: 'Starting', running: 'Running', done: 'Passed', failed: 'Failed', refused: 'Not run' }[st] || human(st));
    setText(count, total ? `${Math.min(rowsP.length, total)} of ${total}` : rowsP.length ? `${rowsP.length} read` : '');
    bar.className = 'progress sa-bar' + (st === 'done' ? ' ok' : st === 'failed' ? ' is-failed' : ' ember') + (total || st !== 'running' ? '' : ' is-indet');
    bar.firstChild.style.setProperty('--v', st === 'running' || st === 'pending' ? (total ? Math.min(1, rowsP.length / total) : 0.3) : 1);
    bar.hidden = st === 'refused';
    wrap.hidden = !parsed.length;

    clearInterval(tick);
    const showClock = () => setText(clock, `${(((r.t1 || Date.now()) - r.t0) / 1000).toFixed(1)} s`);
    showClock();
    if (st === 'running' || st === 'pending') tick = setInterval(() => { if (!el.isConnected) { clearInterval(tick); return; } showClock(); }, 100);

    if (st === 'refused') {
      replace(summary, h('p.sa-refused', icon('info'), h('span', r.result?.reason || r.lines[0] || `${D.name} did not run it.`)));
    } else if (st === 'done' || st === 'failed') {
      const fails = rowsP.filter(p => p.verdict === 'fail' || p.note && p.verdict !== 'pass');
      const done = (D.setup?.steps || []).find(s => s.id === step.id)?.done;
      replace(summary,
        h('div.sa-sum-line',
          h('span.sa-sum-n', h('strong.num', String(passed)), ' passed'),
          failed ? h('span.sa-sum-n.is-bad', h('strong.num', String(failed)), ' failed') : null,
          r.result?.summary && !/passed|failed/.test(r.result.summary) ? h('span.faint', r.result.summary) : null,
          h('span.sa-spacer'),
          st === 'done' && !done ? h('button.btn.btn-primary', { onclick: onMarkDone }, icon('check'), 'Mark step done') : null,
          st === 'done' && done ? h('span.sa-done', icon('check'), 'Step done') : null),
        st === 'failed' && fails.length ? h('ul.sa-fixes', fails.slice(0, 4).map(p => h('li',
          h('span.num', p.label ? `${human(p.label)} ${p.kv.id || p.kv.ch || ''}`.trim() : p.kv.ch ? `Channel ${p.kv.ch}` : p.kv.id ? `ID ${p.kv.id}` : ''), h('span', p.note || p.raw)))) : null,
        st === 'failed' ? h('p.faint.sa-again', 'Fix the rows marked Fail, then run it again.') : null);
    } else replace(summary);
  }
  return { el, sync };
}
