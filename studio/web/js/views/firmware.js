// Firmware: build, flash, test and monitor the robot's PlatformIO project from Studio (STUDIO_API.md "Firmware").
//   top bar   env · port (ESP32-looking first) · Test · Clean · Build · Flash
//   main      Output (live pio console) | Serial monitor | Pins & commands (its own column on wide screens)
//   side      the job: status, elapsed, Cancel → result (RAM / Flash bars, test counts) · history
// Offline (demo) the page simulates builds, tests and a serial monitor so it can be reviewed without a board.
import { h, replace, setText, copyText, toast, timeAgo, storage } from '../ui.js';
import { icon } from '../icons.js';
import { bus, store } from '../store.js';
import { send, isDemo } from '../ws.js';
import { BOARD_LABELS, PIN_LABELS } from '../data/flamy.js';
import { human, pageHead, navigate } from './common.js';

// ------------------------------------------------------------------ pin map (from the manifest)
const EXTRA_PINS = {
  servo_uart_tx: ['Servo bus TX', 'Bus adapter RX'], servo_uart_rx: ['Servo bus RX', 'Bus adapter TX'], servo_baud: ['Servo bus speed', ''],
  stby: ['Driver standby', 'All TB6612 STBY'],
  lff: ['Left front bogie · front pair', 'TB6612 IN1 / IN2'], lfr: ['Left front bogie · rear pair', 'TB6612 IN1 / IN2'],
  lrf: ['Left rear bogie · front pair', 'TB6612 IN1 / IN2'], lrr: ['Left rear bogie · rear pair', 'TB6612 IN1 / IN2'],
  rff: ['Right front bogie · front pair', 'TB6612 IN1 / IN2'], rfr: ['Right front bogie · rear pair', 'TB6612 IN1 / IN2'],
  rrf: ['Right rear bogie · front pair', 'TB6612 IN1 / IN2'], rrr: ['Right rear bogie · rear pair', 'TB6612 IN1 / IN2'],
};
const pinLabel = (k) => {
  const base = k.replace(/^dc\./, '');
  const [fn, to] = PIN_LABELS[base] || EXTRA_PINS[base] || [human(base), ''];
  return [k.startsWith('dc.') ? `${fn} (DC build)` : fn, to];
};
const pinValue = (k, v) => {
  if (Array.isArray(v)) return v.map(x => `GPIO ${x}`).join(' · ');
  if (typeof v !== 'number') return String(v);
  if (/baud/.test(k)) return `${v.toLocaleString()} baud`;
  return v < 0 ? 'none' : `GPIO ${v}`;
};
/** Board for an env: the board whose pio_env matches, or whose name the env starts with. */
function boardFor(pins, env) {
  const entries = Object.entries(pins || {});
  const base = String(env || '').replace(/_dc$/, '');
  return entries.find(([, b]) => b.pio_env === env || b.pio_env === base) || entries.find(([id]) => base.includes(id)) || entries[0] || null;
}

// ------------------------------------------------------------------ small pieces
const SVG = (d) => { const s = icon('chip'); s.innerHTML = d; return s; };
const sendIcon = () => SVG('<path d="M4 10h11"/><path d="m11 5.5 4.5 4.5-4.5 4.5"/>');
const downIcon = () => SVG('<path d="M10 4v11"/><path d="m5.5 10.5 4.5 4.5 4.5-4.5"/>');
const testIcon = () => SVG('<path d="M7.5 3.5h5"/><path d="M8.5 3.5v4.2L4.6 14.3a1.5 1.5 0 0 0 1.3 2.2h8.2a1.5 1.5 0 0 0 1.3-2.2l-3.9-6.6V3.5"/><path d="M6.4 12h7.2"/>');
const cleanIcon = () => SVG('<path d="M4 16.5h12"/><path d="m6.5 13.5 6.8-9.2a1.4 1.4 0 0 1 2.2 1.7l-6.4 8.6"/><path d="M5 16.5c0-1.7.6-3 1.5-3h3c.9 0 1.5 1.3 1.5 3"/>');
const ARMED = new Set(['balancing', 'active', 'armed_wait']);
const BAUDS = [9600, 57600, 115200, 230400, 460800, 921600];
const VERB = { build: ['Building', 'Built', 'Build failed'], upload: ['Flashing', 'Flashed', 'Flash failed'], test: ['Testing', 'Tests passed', 'Tests failed'], clean: ['Cleaning', 'Cleaned', 'Clean failed'] };
const ACTION_LABEL = { build: 'Build', upload: 'Flash', test: 'Test', clean: 'Clean' };
const MAX_LINES = 6000;
const isoT = (s) => (s ? new Date(s).getTime() / 1000 : null);
const elapsed = (s) => { s = Math.max(0, Math.floor(s)); const m = Math.floor(s / 60); return m >= 60 ? `${Math.floor(m / 60)}:${String(m % 60).padStart(2, '0')}:${String(s % 60).padStart(2, '0')}` : `${m}:${String(s % 60).padStart(2, '0')}`; };
const kb = (b) => (b == null ? '—' : b >= 1048576 ? `${(b / 1048576).toFixed(2)} MB` : `${Math.round(b / 1024).toLocaleString()} KB`);
const toneOf = (st) => (st === 'done' ? 'ok' : st === 'failed' ? 'danger' : st === 'running' || st === 'cancelling' ? 'ember' : '');

// ------------------------------------------------------------------ ANSI (SGR subset) → spans
const FG = { 30: 'k', 31: 'r', 32: 'g', 33: 'y', 34: 'b', 35: 'm', 36: 'c', 37: 'w', 90: 'k', 91: 'r', 92: 'g', 93: 'y', 94: 'b', 95: 'm', 96: 'c', 97: 'w' };
// eslint-disable-next-line no-control-regex
const ESC = /\x1b\[([0-9;?]*)([A-Za-z])/g;
function ansiLine(text) {
  const out = []; let fg = null, bold = false, dim = false, last = 0, m;
  const push = (s) => { if (!s) return; if (!fg && !bold && !dim) { out.push(s); return; } const sp = document.createElement('span'); sp.className = [fg && 'a-' + fg, bold && 'a-bold', dim && 'a-dim'].filter(Boolean).join(' '); sp.textContent = s; out.push(sp); };
  ESC.lastIndex = 0;
  while ((m = ESC.exec(text))) {
    push(text.slice(last, m.index)); last = ESC.lastIndex;
    if (m[2] !== 'm') continue;
    for (const c of (m[1] || '0').split(';').map(Number)) {
      if (c === 0) { fg = null; bold = dim = false; } else if (c === 1) bold = true; else if (c === 2) dim = true;
      else if (c === 22) bold = dim = false; else if (c === 39) fg = null; else if (FG[c]) fg = FG[c];
    }
  }
  push(text.slice(last));
  return { parts: out, plain: !text.includes('\x1b') };
}
const stripAnsi = (s) => String(s).replace(ESC, '');

/** A console well: ANSI lines, follows the tail until you scroll up, then offers "Jump to latest". */
function makeConsole({ label, empty }) {
  const body = h('div.fw-log', { role: 'log', 'aria-label': label, tabindex: '0' });
  const emptyEl = h('div.fw-log-empty', empty);
  const jump = h('button.fw-jump', { type: 'button', onclick: () => { follow = true; body.scrollTop = body.scrollHeight; sync(); } }, downIcon(), 'Jump to latest');
  const el = h('div.fw-well', body, emptyEl, jump);
  let follow = true, queue = [], raf = 0, n = 0, unseen = 0;
  const lines = [];  // plain text for copy
  // a resize (window, theme, tab) is not the user scrolling away: keep the tail pinned
  let lastH = 0;
  new ResizeObserver(() => { lastH = body.clientHeight; if (follow) body.scrollTop = body.scrollHeight; }).observe(body);
  body.addEventListener('scroll', () => {
    if (body.clientHeight !== lastH) { lastH = body.clientHeight; if (follow) body.scrollTop = body.scrollHeight; return; }
    const atEnd = body.scrollHeight - body.scrollTop - body.clientHeight < 28;
    if (atEnd !== follow) { follow = atEnd; if (follow) unseen = 0; sync(); }
  }, { passive: true });
  function sync() {
    el.classList.toggle('is-paused', !follow);
    jump.lastChild.textContent = unseen ? `${unseen.toLocaleString()} new line${unseen === 1 ? '' : 's'}` : 'Jump to latest';
  }
  function classify(text, stream, plain) {
    const s = stripAnsi(text);
    if (stream === 'studio') return /^\$ /.test(s) ? 'is-cmd' : 'is-note';
    if (stream === 'tx') return 'is-tx';
    if (!plain) return stream === 'stderr' ? 'is-stderr' : '';
    if (/\berror\b|\bFAILED\b|:FAIL\b|\[FAILED\]|undefined reference/i.test(s)) return 'is-err';
    if (/\bwarning:/i.test(s)) return 'is-warn';
    if (/\[SUCCESS\]|\[PASSED\]|:PASS\b|\bOK\b/.test(s)) return 'is-ok';
    if (/^(RAM|Flash):/.test(s)) return 'is-mem';
    return stream === 'stderr' ? 'is-stderr' : '';
  }
  function flush() {
    raf = 0;
    if (!queue.length) return;
    const frag = document.createDocumentFragment();
    for (const [text, stream] of queue) {
      const { parts, plain } = ansiLine(text);
      const d = document.createElement('div');
      d.className = 'ln ' + classify(text, stream, plain);
      if (parts.length) d.append(...parts); else d.append('​');
      frag.append(d);
    }
    n += queue.length;
    if (!follow) unseen += queue.length;
    queue = [];
    body.append(frag);
    while (n > MAX_LINES) { body.firstChild?.remove(); n--; }
    emptyEl.hidden = n > 0;
    if (follow) body.scrollTop = body.scrollHeight;
    sync();
  }
  return {
    el,
    push(text, stream = 'stdout') {
      lines.push(stripAnsi(text)); if (lines.length > MAX_LINES) lines.splice(0, lines.length - MAX_LINES);
      queue.push([text, stream]);
      if (!raf) raf = requestAnimationFrame(flush);
    },
    clear() { queue = []; lines.length = 0; n = 0; unseen = 0; body.textContent = ''; emptyEl.hidden = false; follow = true; sync(); },
    text: () => lines.join('\n'),
    get count() { return lines.length; },
    setEmpty(node) { replace(emptyEl, node); },
    kick() { if (follow) body.scrollTop = body.scrollHeight; },
  };
}

// ------------------------------------------------------------------ the page
export function firmwareView(ws) {
  const id = ws.id;
  const head = pageHead('Firmware', '');
  const statusTag = h('span.tag');
  head.el.querySelector('h1').append(statusTag);

  // ---- state
  let env = storage.get(`fw.env.${id}`, null);
  let port = storage.get(`fw.port.${id}`, '');
  let baud = null;
  let job = null;               // current / last job (firmware_job)
  let history = [];
  let shown = null;             // a history entry picked for the result card (null = the live job)
  let ports = [], portsHidden = 0, portsErr = null, portsLoading = false, portsAsked = false;
  let monitor = { open: false, port: null, baud: null, error: null };
  let tab = 'out';
  let envKey = '';
  const seen = { history: null, job: null, monitor: null };
  const sentHist = []; let sentIdx = -1;

  // ---- top bar
  const envSel = h('select.field.fw-env', { 'aria-label': 'Board env', onchange: () => { env = envSel.value; storage.set(`fw.env.${id}`, env); render(); } });
  const portSel = h('select.field.fw-port', { 'aria-label': 'Serial port', onchange: () => { port = portSel.value; storage.set(`fw.port.${id}`, port); renderPorts(); } });
  const portRefresh = h('button.btn.btn-icon.btn-quiet.fw-refresh', { type: 'button', 'aria-label': 'Refresh serial ports', title: 'Refresh ports', onclick: () => askPorts() }, icon('reset'));
  const portNote = h('span.fw-port-note');
  const bTest = h('button.btn', { type: 'button', onclick: () => run('test') }, testIcon(), 'Test');
  const bClean = h('button.btn.btn-quiet', { type: 'button', onclick: () => run('clean') }, cleanIcon(), 'Clean');
  const bBuild = h('button.btn.btn-primary', { type: 'button', onclick: () => run('build') }, icon('play'), 'Build');
  const bFlash = h('button.btn.fw-flash', { type: 'button', onclick: () => run('upload') }, icon('flash'), 'Flash');
  const bar = h('section.card.fw-bar',
    h('label.fw-field', h('span.fw-k', 'Env'), envSel),
    h('label.fw-field.fw-field-port', h('span.fw-k', 'Port'), h('span.fw-port-wrap', portSel, portRefresh)),
    portNote,
    h('div.fw-actions', bTest, bClean, h('span.fw-sep'), bBuild, bFlash));

  // ---- consoles
  const out = makeConsole({ label: 'Build output', empty: '' });
  const ser = makeConsole({ label: 'Serial monitor', empty: '' });
  const tabs = h('div.seg.fw-tabs', { role: 'tablist', 'aria-label': 'Firmware panels' },
    [['out', 'Output'], ['serial', 'Serial monitor'], ['pins', 'Pins & commands']].map(([k, l]) =>
      h('button', { type: 'button', role: 'tab', 'data-k': k, onclick: () => setTab(k) }, l, k === 'serial' ? h('span.fw-live-dot') : null)));
  const outCmd = h('span.fw-cmd.mono');
  const copyBtn = h('button.btn.btn-sm.btn-quiet', { type: 'button', onclick: () => { const c = tab === 'serial' ? ser : out; if (!c.count) { toast('Nothing to copy yet'); return; } copyText(c.text()); } }, icon('copy'), 'Copy');
  const clearBtn = h('button.btn.btn-sm.btn-quiet', { type: 'button', onclick: () => (tab === 'serial' ? ser : out).clear() }, icon('trash'), 'Clear');

  // serial controls
  const baudSel = h('select.field.fw-baud', { 'aria-label': 'Baud rate', title: 'Baud rate', onchange: () => { baud = Number(baudSel.value); } });
  const monBtn = h('button.btn.btn-sm', { type: 'button', onclick: () => toggleMonitor() });
  const lineIn = h('input.field.mono.fw-send-in', { type: 'text', placeholder: 'Send a line to the board', 'aria-label': 'Line to send', autocomplete: 'off', spellcheck: false,
    onkeydown: (e) => {
      if (e.key === 'Enter') { e.preventDefault(); sendLine(); } else if (e.key === 'ArrowUp' && sentHist.length) { e.preventDefault(); sentIdx = Math.max(0, (sentIdx < 0 ? sentHist.length : sentIdx) - 1); lineIn.value = sentHist[sentIdx]; } else if (e.key === 'ArrowDown' && sentIdx >= 0) { e.preventDefault(); sentIdx++; lineIn.value = sentHist[sentIdx] ?? ''; if (sentIdx >= sentHist.length) sentIdx = -1; }
    } });
  const eolSel = h('select.field.fw-eol', { 'aria-label': 'Line ending' }, [['lf', 'LF'], ['crlf', 'CR LF'], ['cr', 'CR'], ['none', 'None']].map(([v, l]) => h('option', { value: v }, l)));
  const sendBtn = h('button.btn.btn-sm', { type: 'button', onclick: () => sendLine() }, sendIcon(), 'Send');
  const monState = h('span.fw-mon-state');
  const serialFoot = h('div.fw-serial-foot', h('div.fw-send', lineIn, eolSel, sendBtn));

  // ---- pins & commands
  const pinsBody = h('div.fw-pins');
  const pinsTitle = h('span.sub');
  const pinsSub = h('span.fw-pins-sub');
  const cmdsBody = h('div.fw-cmds');
  const pinsPanel = h('div.fw-panel.fw-pins-panel', { 'data-k': 'pins' }, h('div.fw-pins-split.scroll-y', pinsBody, cmdsBody));
  const pinsCard = h('section.card.fw-pins-card', h('div.card-head', h('h2', 'Pins & commands'), pinsTitle));

  const outPanel = h('div.fw-panel', { 'data-k': 'out' }, out.el);
  const serPanel = h('div.fw-panel', { 'data-k': 'serial' }, ser.el, serialFoot);
  const consoleCard = h('section.card.fw-console',
    h('div.card-head.fw-console-head', tabs, h('div.fw-head-mid', outCmd, monState, pinsSub), h('div.fw-head-tools', h('span.fw-ser-ctl', baudSel, monBtn), copyBtn, clearBtn)),
    h('div.fw-console-body', outPanel, serPanel, pinsPanel));
  const consoleBody = consoleCard.lastChild;

  // ---- job + history
  const resultBody = h('div.fw-result-body');
  const resultHead = h('h2', 'Job');
  const resultTool = h('div.fw-result-tool');
  const resultCard = h('section.card.fw-result', { 'aria-live': 'polite' }, h('div.card-head', resultHead, resultTool), resultBody);
  const histList = h('ol.fw-hist.scroll-y');
  const histCount = h('span.sub');
  const histCard = h('section.card.fw-hist-card', h('div.card-head', h('h2', 'History'), histCount), histList);

  const main = h('div.fw-main', { 'data-tab': tab }, consoleCard, h('div.fw-side', resultCard, histCard), pinsCard);
  const el = h('div.view-inner.firmware.fw-page', head.el, bar, main);

  // ------------------------------------------------------------------ actions
  const D = () => ws.desc() || {};
  const F = () => D().firmware || {};
  const ready = () => F().status === 'ready' || F().project_exists;
  const busy = () => job && (job.status === 'running' || job.status === 'cancelling');
  const armed = () => ws.active() && ARMED.has(store.get('robot')?.state_name);

  function run(action) {
    if (busy()) { toast('A firmware job is already running'); return; }
    if (action === 'upload' && armed()) { toast('Disarm first: Flamy is armed', { tone: 'warn' }); return; }
    const msg = { type: 'firmware', action, ...(action !== 'test' ? { env } : {}), ...(action === 'upload' && port ? { port } : {}) };
    shown = null;
    out.clear();
    setTab('out');
    if (isDemo()) demo.run(msg); else if (!send(msg)) toast('Not connected to Studio');
  }
  function askPorts() {
    portsLoading = true; portsAsked = true; renderPorts();
    if (isDemo()) demo.ports(); else if (!send({ type: 'firmware', action: 'ports' })) { portsLoading = false; renderPorts(); }
  }
  function toggleMonitor() {
    if (monitor.open) { if (isDemo()) demo.monitorStop(); else send({ type: 'firmware', action: 'stop' }); return; }
    if (!port) { toast('Pick a serial port first'); portSel.focus(); return; }
    const msg = { type: 'firmware', action: 'monitor', port, baud: baud || F().monitor_baud || 115200 };
    if (isDemo()) demo.monitor(msg); else send(msg);
  }
  function sendLine() {
    const line = lineIn.value;
    if (!monitor.open) { toast('Open the monitor first'); return; }
    const msg = { type: 'firmware', action: 'send', line, eol: eolSel.value };
    if (isDemo()) demo.send(msg); else send(msg);
    if (line && sentHist[sentHist.length - 1] !== line) sentHist.push(line);
    sentIdx = -1; lineIn.value = '';
  }
  function setTab(k) {
    if (k === 'pins' && wide.matches) k = 'out';
    tab = k; main.dataset.tab = k;
    tabs.querySelectorAll('button').forEach(b => { const on = b.dataset.k === k; b.setAttribute('aria-selected', String(on)); b.setAttribute('aria-pressed', String(on)); });
    outPanel.classList.toggle('is-off', k !== 'out'); serPanel.classList.toggle('is-off', k !== 'serial');
    pinsPanel.classList.toggle('is-off', k !== 'pins' && !wide.matches);
    renderHeadTools();
    requestAnimationFrame(() => (k === 'serial' ? ser : out).kick());
  }
  // wide screens: pins & commands get their own column instead of a tab
  const wide = matchMedia('(min-width: 2000px)');
  function placePins() {
    (wide.matches ? pinsCard : consoleBody).append(pinsPanel);
    pinsCard.hidden = !wide.matches;
    setTab(wide.matches && tab === 'pins' ? 'out' : tab);
  }
  wide.addEventListener('change', placePins);

  // ------------------------------------------------------------------ messages
  function ingest(m) {
    if (m.robot && m.robot !== id) return;
    switch (m.type) {
      case 'firmware_log':
        if (m.replay && Array.isArray(m.lines)) { out.clear(); for (const l of m.lines) out.push(l.line, l.stream); }
        else if (m.line != null) { if (!job || m.job_id === job.job_id || !job.job_id) out.push(m.line, m.stream); }
        break;
      case 'firmware_job':
        if (m.status === 'refused') { toast(m.reason || 'Refused', { tone: 'warn' }); if (!out.count) out.push(`${ACTION_LABEL[m.action] || human(m.action)} refused: ${m.reason}`, 'studio'); break; }
        if (job && m.job_id !== job.job_id && m.status === 'running' && !m.replay) shown = null;
        job = { ...m };
        if (m.status === 'done' || m.status === 'failed' || m.status === 'cancelled') {
          const v = VERB[m.action] || ['', 'Done', 'Failed'];
          toast(m.status === 'done' ? `${v[1]}${m.env && m.action !== 'test' ? ' ' + m.env : ''}` : m.status === 'cancelled' ? `${ACTION_LABEL[m.action]} cancelled` : v[2], { tone: m.status === 'done' ? 'ok' : m.status === 'failed' ? 'danger' : undefined });
        }
        renderJob(); renderBar();
        break;
      case 'firmware_history': history = m.history || []; renderHistory(); break;
      case 'firmware_ports':
        ports = m.ports || []; portsHidden = m.hidden || 0; portsErr = m.error || null; portsLoading = false;
        if (!port && ports[0]?.likely_esp32) { port = ports[0].port; }
        renderPorts();
        break;
      case 'firmware_monitor': {
        const was = monitor.open;
        monitor = { open: !!m.open, port: m.port, baud: m.baud, error: m.error || null };
        if (m.open && !was) { ser.push(`Connected to ${m.port} at ${Number(m.baud).toLocaleString()} baud`, 'studio'); if (tab !== 'serial' && !busy()) setTab('serial'); }
        if (!m.open && was) ser.push(m.error ? `Closed: ${m.error}` : `Closed ${m.port || ''}`, 'studio');
        if (!m.open && !was && m.error) { toast(m.error, { tone: 'warn', ms: 5000 }); ser.push(m.error, 'studio'); }
        renderMonitor();
        break;
      }
      case 'firmware_serial':
        for (const l of m.lines || []) ser.push(m.dir === 'tx' ? `› ${l}` : l, m.dir === 'tx' ? 'tx' : 'stdout');
        break;
      default: break;
    }
  }
  for (const t of ['firmware_log', 'firmware_job', 'firmware_history', 'firmware_ports', 'firmware_monitor', 'firmware_serial']) bus.on(t, ingest);
  store.on('link', () => { if (ws.active() && (job?.action === 'upload')) renderJob(); });
  // a USB board was plugged in or pulled out (js/hot.js): rescan, no Refresh click needed
  window.addEventListener('perceptx:ports', () => { if (ws.active() && ready() && !portsLoading) askPorts(); });

  // ------------------------------------------------------------------ rendering
  function render() {
    const d = D(); if (!d.id) return;
    const f = F();
    const isReady = ready();
    statusTag.className = isReady ? 'tag ok' : 'tag';
    setText(statusTag, isReady ? 'Ready' : 'Planned');
    const pio = f.pio_path ? f.pio_path.replace(/^\/home\/[^/]+/, '~') : null;
    setText(head.sub, isReady
      ? `robots/${id}/firmware · PlatformIO ${f.pio_available === false && !pio ? 'not found on this computer' : pio ? `at ${pio}` : 'project'} · builds share ${f.lock || '/tmp/perceptx_pio.lock'} with other tools`
      : `${d.name}'s firmware project is planned. The pin plan below is what it will use.`);
    // envs
    const envs = (f.envs?.length ? f.envs : [f.default_env || 'default']).filter(e => e !== 'native');
    if (!env || !envs.includes(env)) env = f.default_env && envs.includes(f.default_env) ? f.default_env : envs[0];
    const key = envs.join('|');
    if (key !== envKey) { envKey = key; replace(envSel, envs.map(e => h('option', { value: e }, e))); }
    envSel.value = env;
    // baud
    const mb = f.monitor_baud || 115200;
    if (!baudSel.options.length) { replace(baudSel, [...new Set([...BAUDS, mb])].sort((a, b) => a - b).map(b => h('option', { value: String(b) }, b.toLocaleString()))); baud = mb; baudSel.value = String(mb); }
    // server state that rides on the `firmware` message
    // (only when a new `firmware` message arrived: the descriptor is re-sent on unrelated changes too)
    if (Array.isArray(f.history) && f.history !== seen.history && !isDemo()) { seen.history = f.history; history = f.history; }
    if (f.job && f.job !== seen.job) { seen.job = f.job; if (!job || (f.job.job_id !== job.job_id && (isoT(f.job.started) || 0) >= (isoT(job.started) || 0))) job = { ...f.job }; }
    if (f.monitor && f.monitor !== seen.monitor && !isDemo()) { seen.monitor = f.monitor; monitor = { ...monitor, open: !!f.monitor.open, port: f.monitor.port, baud: f.monitor.baud }; }
    if (!isReady && tab === 'out' && !wide.matches && !job) setTab('pins');
    renderPins(); renderBar(); renderJob(); renderHistory(); renderMonitor(); renderPorts();
    if (isReady && !portsAsked && ws.active() && (f.pio_available !== false || isDemo())) askPorts();
  }

  function renderBar() {
    const f = F(), isReady = ready(), b = busy(), noPio = f.pio_available === false && !f.pio_path;
    envSel.disabled = !isReady || b;
    bBuild.disabled = bClean.disabled = !isReady || b || noPio;
    bTest.disabled = !isReady || b || f.has_native_tests === false;
    const isArmed = armed();
    bFlash.disabled = !isReady || b || noPio || isArmed;
    bFlash.title = isArmed ? 'Disarm first: flashing an armed robot is refused' : port ? `Upload ${env} to ${port}` : `Upload ${env}; PlatformIO picks the port`;
    bBuild.title = `pio run -e ${env}`;
    bTest.title = f.has_native_tests === false ? 'This project has no native tests' : 'Run the native unit tests on this computer';
    bClean.title = `pio run -e ${env} -t clean`;
    setText(outCmd, job?.command ? (job.action === 'test' ? job.command : job.command) : '');
  }

  function renderPorts() {
    const f = F(), isReady = ready();
    const opts = [h('option', { value: '' }, portsLoading && !ports.length ? 'Looking for boards…' : 'Auto-detect')];
    const have = new Set();
    for (const p of ports) {
      have.add(p.port);
      const tag = p.chip || (p.likely_esp32 ? 'ESP32' : p.description || '');
      opts.push(h('option', { value: p.port }, `${p.port}${tag ? ` · ${tag}` : ''}`));
    }
    // over Wi-Fi: the address the robot reported (Setup > Robot Wi-Fi), once it has the two-slot firmware
    const lk = store.get('link') || {};
    const wip = (lk.wifi?.mode === 'sta' && lk.wifi.ip) || lk.saved?.wifi_addr || (lk.via === 'wifi' ? String(lk.addr || '').split(':')[0] : '');
    if (wip && !have.has(wip)) { have.add(wip); opts.push(h('option', { value: wip }, `${wip} · Wi-Fi`)); }
    if (port && !have.has(port)) opts.push(h('option', { value: port }, `${port} · not seen`));
    replace(portSel, opts);
    portSel.value = port || '';
    portSel.disabled = !isReady;
    portRefresh.disabled = !isReady || portsLoading;
    portRefresh.classList.toggle('is-spinning', portsLoading);
    const sel = ports.find(p => p.port === port);
    const n = ports.length;
    portNote.className = 'fw-port-note' + (portsErr ? ' is-warn' : sel?.likely_esp32 ? ' is-ok' : '');
    setText(portNote, !isReady ? '' : portsErr ? portsErr
      : portsLoading ? 'Scanning USB…'
      : !portsAsked ? '' : !n ? 'No boards found. Plug one in, then refresh.'
      : sel ? (sel.description || (sel.likely_esp32 ? 'ESP32 board' : 'Serial port'))
      : `${n} port${n === 1 ? '' : 's'} found${ports.filter(p => p.likely_esp32).length ? ', ESP32 first' : ''}`);
    portNote.title = sel?.hwid || '';
    renderBar(); renderMonitor(); renderPins();
    void f;
  }

  function renderMonitor() {
    const f = F();
    const open = monitor.open;
    serPanel.classList.toggle('is-open', open);
    tabs.querySelector('[data-k="serial"]').classList.toggle('is-live', open);
    replace(monBtn, open ? icon('stop') : icon('play'), open ? 'Close' : 'Open');
    monBtn.disabled = !ready() || (!open && job?.action === 'upload' && busy());
    baudSel.disabled = open;
    lineIn.disabled = sendBtn.disabled = eolSel.disabled = !open;
    lineIn.placeholder = open ? 'Send a line to the board (Enter)' : 'Open the monitor to send';
    if (monitor.baud && open) baudSel.value = String(monitor.baud);
    setText(monState, open ? `${monitor.port} · ${Number(monitor.baud).toLocaleString()} baud` : '');
    ser.setEmpty(h('div.fw-empty-msg', h('strong', open ? 'Listening…' : 'Serial monitor'),
      h('p', open ? `Nothing from ${monitor.port} yet. Reset the board to see its boot log.`
        : port ? `Open ${port} at ${(baud || f.monitor_baud || 115200).toLocaleString()} baud to read the board's log and send it commands. Flashing closes the monitor and reopens it afterwards.`
          : 'Pick the board\'s port above, then open the monitor. Flashing closes it and reopens it afterwards.')));
    renderHeadTools();
  }

  function renderHeadTools() {
    const s = tab === 'serial', p = tab === 'pins';
    main.querySelector('.fw-ser-ctl').hidden = !s;
    outCmd.hidden = tab !== 'out'; monState.hidden = !s; pinsSub.hidden = !p;
    copyBtn.hidden = clearBtn.hidden = p;
  }

  function jobLine(j) {
    const v = VERB[j.action] || [human(j.action), 'Done', 'Failed'];
    if (j.status === 'running' || j.status === 'cancelling') return `${v[0]}${j.action !== 'test' ? ' ' + (j.env || '') : ''}`;
    if (j.status === 'cancelled') return `${ACTION_LABEL[j.action] || human(j.action)} cancelled`;
    if (j.action === 'upload' && j.status === 'done') return `Flashed ${j.env}`;
    if (j.action === 'test') return j.status === 'done' ? 'Tests passed' : 'Tests failed';
    return j.status === 'done' ? `${v[1]} ${j.env || ''}` : v[2];
  }

  function meter(label, pct, used, total) {
    if (pct == null) return null;
    const tone = pct >= 95 ? 'danger' : pct >= 80 ? 'warn' : 'ok';
    return h('div.fw-meter', { 'data-tone': tone },
      h('div.fw-meter-top', h('span.fw-meter-k', label), h('span.num.fw-meter-pct', `${pct.toFixed(1)}%`)),
      h('div.fw-meter-track', h('div.fw-meter-fill', { style: { transform: `scaleX(${Math.min(1, pct / 100)})` } })),
      h('div.fw-meter-sub.num', `${kb(used)} of ${kb(total)}`));
  }

  let tick = 0;
  function renderJob() {
    const j = shown || job;
    clearInterval(tick);
    if (!j) {
      resultHead.textContent = 'Job';
      replace(resultTool);
      replace(resultBody, h('div.fw-idle',
        h('p', ready() ? h('span', h('strong', 'Build'), ` compiles ${env} here. `, h('strong', 'Flash'), ' uploads it over USB. ', h('strong', 'Test'), ' runs the native unit tests.') : `${D().name || 'This robot'} has no firmware project to build yet.`),
        ready() ? h('p.faint', 'Output streams on the left; RAM and flash use land here when the build finishes.') : null));
      out.setEmpty(emptyOut());
      return;
    }
    const live = !shown && (j.status === 'running' || j.status === 'cancelling');
    resultHead.textContent = shown ? 'From history' : live ? 'Running' : 'Last job';
    const st = j.status;
    const t0 = j.started_t || isoT(j.started);
    const elapsedEl = h('span.num.fw-elapsed');
    const updElapsed = () => setText(elapsedEl, elapsed(Date.now() / 1000 - (t0 || Date.now() / 1000)));
    replace(resultTool,
      live ? h('button.btn.btn-sm', { type: 'button', disabled: st === 'cancelling', onclick: cancel }, icon('stop'), st === 'cancelling' ? 'Cancelling…' : 'Cancel')
        : shown ? h('button.btn.btn-sm.btn-quiet', { type: 'button', onclick: () => { shown = null; renderJob(); renderHistory(); } }, 'Latest') : null);
    const s = j.summary || {};
    const headline = h('div.fw-headline', { 'data-tone': toneOf(st) },
      live ? h('span.fw-spinner', { 'aria-hidden': 'true' }) : h('span.dot.tone-' + (toneOf(st) || 'idle')),
      h('span.fw-hl-text', jobLine(j)),
      live ? elapsedEl : h('span.num.fw-dur', j.duration_s != null ? elapsed(j.duration_s) : ''));
    const sub = live
      ? (j.waiting_lock ? 'Waiting for the shared PlatformIO lock: another build is running.' : st === 'cancelling' ? 'Stopping the process group…' : j.action === 'upload' ? `Uploading to ${j.port || 'the auto-detected port'}` : j.command || '')
      : [j.finished ? timeAgo(isoT(j.finished)) : null, j.action === 'upload' && j.port ? j.port : null, j.exit_code != null && j.exit_code !== 0 ? `exit code ${j.exit_code}` : null].filter(Boolean).join(' · ');
    const tests = s.tests_passed != null || s.tests_failed != null
      ? h('div.fw-tests',
        h('div.fw-count', { 'data-tone': 'ok' }, h('span.num', String(s.tests_passed ?? 0)), h('span', 'passed')),
        h('div.fw-count', { 'data-tone': s.tests_failed ? 'danger' : '' }, h('span.num', String(s.tests_failed ?? 0)), h('span', 'failed')))
      : null;
    const meters = (s.ram_pct != null || s.flash_pct != null) ? h('div.fw-meters', meter('RAM', s.ram_pct, s.ram_bytes, s.ram_total), meter('Flash', s.flash_pct, s.flash_bytes, s.flash_total)) : null;
    const err = !live && st === 'failed' && s.error ? h('p.fw-error.mono', { title: s.error }, s.error) : null;
    // after a flash: Studio connects to the robot over USB by itself; say where that stands and go on
    const lk = store.get('link') || {};
    const next = !live && !shown && j.action === 'upload' && st === 'done'
      ? h('div.fw-next',
        h('span.dot.tone-' + (lk.connected && lk.target === 'real' ? 'ok' : 'idle')),
        h('span', lk.connected && lk.target === 'real' ? `Connected to ${D().name || 'the robot'} over ${lk.via === 'usb' ? 'USB' : 'Wi-Fi'}` : `Connecting to ${D().name || 'the robot'} over USB…`),
        h('button.btn.btn-sm.btn-primary', { type: 'button', onclick: () => navigate(D().id, 'setup') }, 'Continue in Setup', icon('chevron')))
      : null;
    const pending = live && !meters && !tests ? h('div.fw-pending', h('div.fw-meter-track.is-indeterminate', h('div.fw-meter-fill'))) : null;
    replace(resultBody, headline, sub ? h('p.fw-sub' + (live && sub === j.command ? '.is-cmd' : ''), sub) : null, pending, meters, tests, err, next);
    resultCard.dataset.state = live ? 'running' : st;
    if (live) { updElapsed(); tick = setInterval(() => { if (!el.isConnected) return; updElapsed(); }, 1000); }
    out.setEmpty(emptyOut());
  }
  function emptyOut() {
    if (!ready()) return h('div.fw-empty-msg', h('strong', 'No project yet'), h('p', `${D().name || 'This robot'}'s firmware will live in robots/${id}/firmware and reuse the shared core (FWP1, safety, links) from firmware/common. The Pins tab has the plan.`));
    return h('div.fw-empty-msg', h('strong', 'Build output'), h('p', `Build, Flash, Test or Clean, and PlatformIO's output streams here live. Builds wait their turn when another tool holds the shared PlatformIO lock.`));
  }
  async function cancel() {
    if (isDemo()) demo.cancel(); else send({ type: 'firmware', action: 'cancel' });
  }

  function histSummary(j) {
    const s = j.summary || {};
    if (j.status === 'cancelled') return 'Cancelled';
    if (s.tests_passed != null || s.tests_failed != null) return `${s.tests_passed ?? 0} passed${s.tests_failed ? ` · ${s.tests_failed} failed` : ''}`;
    if (j.status === 'failed') return s.error ? stripAnsi(s.error).replace(/^.*?error:\s*/i, '') : `Exit code ${j.exit_code}`;
    if (s.flash_pct != null) return `Flash ${s.flash_pct.toFixed(1)}% · RAM ${s.ram_pct?.toFixed(1) ?? '—'}%`;
    return j.action === 'clean' ? 'Build files removed' : 'Done';
  }
  function renderHistory() {
    setText(histCount, history.length ? `${history.length} recent` : '');
    if (!history.length) { replace(histList, h('li.fw-hist-empty', 'Builds, flashes and test runs land here, newest first.')); return; }
    replace(histList, history.map(j => {
      const sel = shown?.job_id === j.job_id;
      return h('li', h('button.fw-h', { type: 'button', 'aria-pressed': String(sel), onclick: () => { shown = sel ? null : j; renderJob(); renderHistory(); } },
        h('span.dot.tone-' + (toneOf(j.status) || 'idle')),
        h('span.fw-h-main', h('span.fw-h-title', ACTION_LABEL[j.action] || human(j.action), j.action !== 'test' && j.env ? h('span.mono', j.env) : null), h('span.fw-h-sum', histSummary(j))),
        h('span.fw-h-meta', h('span.num', j.duration_s != null ? elapsed(j.duration_s) : ''), h('span', j.finished ? timeAgo(isoT(j.finished)) : ''))));
    }));
  }

  function renderPins() {
    const d = D(), f = F();
    const b = boardFor(f.pins, env);
    if (!b) replace(pinsBody, h('p.faint', 'No pin map in the manifest.'));
    else {
      const [boardId, pins] = b;
      setText(pinsTitle, `${BOARD_LABELS[boardId] || boardId}${pins.pio_env ? ` · ${pins.pio_env}` : ''}`);
      setText(pinsSub, pinsTitle.textContent);
      const isDc = /_dc$/.test(env);
      const rows = Object.entries(pins).filter(([k, v]) => k !== 'pio_env' && (typeof v === 'number' || Array.isArray(v)) && (isDc ? true : !k.startsWith('dc.')));
      const notes = [pins.experimental ? h('span.tag.warn', 'Experimental board') : null, pins.note ? h('span.tag', pins.note) : null].filter(Boolean);
      replace(pinsBody,
        h('h3.fw-cmds-title', 'Pin map'),
        notes.length ? h('div.pin-meta', notes) : null,
        h('table.table', h('thead', h('tr', h('th', 'Function'), h('th', 'Pin'), h('th', 'Connects to'))),
          h('tbody', rows.map(([k, v]) => { const [fn, to] = pinLabel(k); return h('tr', h('td', fn), h('td.mono', pinValue(k, v)), h('td.faint', to)); }))),
        f.servo_ids ? h('p.faint.pin-foot', 'Servo ids: ', h('span.mono', f.servo_ids)) : null,
        h('p.faint.pin-foot', `From robots/${id}/robot.yaml. Firmware and manifest share these pins; change both together.`));
    }
    const dir = `robots/${id}/firmware`;
    const cmds = [
      ['Build', `cd ${dir} && pio run -e ${env}`],
      ['Flash over USB', `pio run -e ${env} -t upload${port ? ` --upload-port ${port}` : ''}`],
      ['Serial monitor', `pio device monitor -b ${baud || f.monitor_baud || 115200}${port ? ` -p ${port}` : ''}`],
      ...(f.has_native_tests || id === 'flamy' ? [['Native tests', 'pio test -e native']] : []),
    ];
    replace(cmdsBody,
      h('h3.fw-cmds-title', 'In a terminal'),
      h('ol.cmds', cmds.map(([label, cmd], i) => h('li',
        h('span.step-n', String(i + 1)),
        h('div.cmd-main', h('span.cmd-label', label), h('code.cmd', cmd)),
        h('button.btn.btn-icon.btn-sm.btn-quiet', { type: 'button', 'aria-label': `Copy: ${cmd}`, title: 'Copy', onclick: () => copyText(cmd) }, icon('copy'))))),
      h('p.faint.pin-foot', 'The same commands the buttons run. Studio wraps build, flash and clean in flock /tmp/perceptx_pio.lock so parallel builds queue instead of colliding.'),
      ready() ? null : h('p.fw-empty', `There is no ${d.name} project to build yet. It will reuse the shared core (FWP1, safety, links) from firmware/common.`));
  }

  // ------------------------------------------------------------------ demo (offline review)
  const demo = makeDemo(id, ingest, () => env, () => port);

  placePins();
  ws.on('descRev', render, { now: true });
  ws.on('robot', renderBar);
  ws.on('robotId', () => { if (ws.active()) { render(); if (!portsAsked && ready()) askPorts(); } });
  const seed = () => { if (isDemo() && !history.length && ready()) { history = demo.seedHistory(); renderHistory(); } };
  setTimeout(seed, 0);
  store.on('conn', seed);
  return { el, resume: () => render() };
}

// ------------------------------------------------------------------ demo simulator
function makeDemo(robot, emit, getEnv, getPort) {
  let timer = 0, monTimer = 0, job = null, n = 0;
  const hist = [];
  const now = () => new Date().toISOString().slice(0, 19);
  const isoAgo = (s) => { const d = new Date(Date.now() - s * 1000); return new Date(d.getTime() - d.getTimezoneOffset() * 60000).toISOString().slice(0, 19); };
  const localNow = () => isoAgo(0);
  void now;
  const E = (o) => emit({ robot, ...o });
  function finish(status, rc) {
    clearInterval(timer);
    job.status = status; job.exit_code = rc; job.finished = localNow();
    job.duration_s = Math.round((Date.now() / 1000 - job.started_t) * 10) / 10;
    E({ type: 'firmware_log', job_id: job.job_id, line: `${job.action} ${job.env} ${status === 'done' ? 'finished' : status} in ${job.duration_s.toFixed(1)} s${rc ? ` (exit code ${rc})` : ''}`, stream: 'studio' });
    E({ type: 'firmware_job', ...job });
    hist.unshift({ ...job }); E({ type: 'firmware_history', history: hist.slice(0, 20) });
    job = null;
  }
  function script(action, env, port) {
    const g = (s) => `\x1b[32m${s}\x1b[0m`, y = (s) => `\x1b[33m${s}\x1b[0m`, c = (s) => `\x1b[36m${s}\x1b[0m`, b = (s) => `\x1b[1m${s}\x1b[0m`;
    if (action === 'test') return [
      'Verbosity level can be increased via `-v, -vv, or -vvv` option', 'Collected 2 tests', '',
      `Processing ${c('test_fwp1')} in ${c('native')} environment`, '-'.repeat(64), 'Building...', 'Testing...',
      ...['crc_check_value', 'cobs_example', 'cobs_roundtrip_all_vectors', 'every_vector_encodes', 'every_vector_decodes', 'decode_rejects_corruption', 'python_rounding_semantics'].map((t, i) => `test/test_fwp1/test_fwp1.cpp:${360 + i}: test_${t}\t[${g('PASSED')}]`),
      `${'-'.repeat(14)} native:test_fwp1 [${g('PASSED')}] Took 1.31 seconds ${'-'.repeat(14)}`, '',
      `Processing ${c('test_controller')} in ${c('native')} environment`, '-'.repeat(64), 'Building...', 'Testing...',
      ...['speed_loop_sign_and_tilt_clamp', 'speed_integral_anti_windup', 'yaw_ccw_makes_right_wheel_faster', 'boot_to_idle_and_arm_wait', 'drive_ttl_expiry_ramps_to_zero', 'estop_latches_until_arm', 'fall_cutoff_and_auto_recover', 'complementary_filter', 'param_store_clamps'].map((t, i) => `test/test_controller/test_controller.cpp:${552 + i}: test_${t}\t[${g('PASSED')}]`),
      `${'-'.repeat(14)} native:test_controller [${g('PASSED')}] Took 1.06 seconds ${'-'.repeat(14)}`, '',
      b('=================================== SUMMARY ==================================='),
      'Environment    Test             Status    Duration', '-------------  ---------------  --------  ------------',
      `native         test_fwp1        ${g('PASSED')}    00:00:01.301`, `native         test_controller  ${g('PASSED')}    00:00:01.058`,
      b(`================ 16 test cases: ${g('16 succeeded')} in 00:00:02.360 ================`)];
    const files = ['main.cpp', 'app.cpp', 'board.cpp', 'link_udp.cpp', 'link_ble.cpp', 'motors_stepper.cpp', 'imu_mpu6050.cpp', 'status_led.cpp', 'battery.cpp'];
    const libs = ['fwp1', 'params', 'controller', 'safety', 'imu_math', 'motor_math', 'FastAccelStepper', 'NimBLE-Arduino'];
    const lines = [
      `Processing ${b(env)} (platform: espressif32 @ 8.0.0; board: esp32-s3-devkitc-1; framework: arduino)`, '-'.repeat(64),
      'Verbose mode can be enabled via `-v, --verbose` option', `CONFIGURATION: https://docs.platformio.org/page/boards/espressif32/esp32-s3-devkitc-1.html`,
      'PLATFORM: Espressif 32 (8.0.0) > Espressif ESP32-S3-DevKitC-1-N8 (8 MB QD, No PSRAM)', 'HARDWARE: ESP32S3 240MHz, 320KB RAM, 16MB Flash',
      'PACKAGES:', ' - framework-arduinoespressif32 @ 3.3.12', ' - toolchain-xtensa-esp-elf @ 14.2.0+20241119',
      'LDF: Library Dependency Finder -> https://bit.ly/configure-pio-ldf', 'LDF Modes: Finder ~ chain, Compatibility ~ soft', `Found ${libs.length + 31} compatible libraries`, 'Scanning dependencies...',
      'Dependency Graph', ...libs.map(l => `|-- ${l}`), 'Building in release mode',
      ...files.map(f => `Compiling .pio/build/${env}/src/${f}.o`),
      y(`src/link_ble.cpp:212:14: warning: unused variable 'rssi' [-Wunused-variable]`),
      ...libs.map(l => `Compiling .pio/build/${env}/lib${l.length}a/${l}/${l}.cpp.o`),
      ...['Archiving', 'Indexing'].flatMap(w => libs.slice(0, 4).map(l => `${w} .pio/build/${env}/lib${l.length}a/lib${l}.a`)),
      `Linking .pio/build/${env}/firmware.elf`, 'Retrieving maximum program size .pio/build/' + env + '/firmware.elf', 'Checking size .pio/build/' + env + '/firmware.elf',
      'Advanced Memory Usage is available via "PlatformIO Home > Project Inspect"',
      'RAM:   [=         ]  14.6% (used 47812 bytes from 327680 bytes)', 'Flash: [=         ]  8.3% (used 1395281 bytes from 16777216 bytes)',
      `Building .pio/build/${env}/firmware.bin`, 'esptool.py v4.8.1', 'Creating esp32s3 image...', 'Successfully created esp32s3 image.'];
    if (action === 'clean') return [`Processing ${b(env)}`, '-'.repeat(64), ...files.map(f => `Removed .pio/build/${env}/src/${f}.o`), `Done cleaning`, `========================= [${g('SUCCESS')}] Took 0.41 seconds =========================`];
    if (action === 'upload') lines.push(`Configuring upload protocol...`, 'AVAILABLE: cmsis-dap, esp-bridge, esp-builtin, esp-prog, espota, esptool, iot-bus-jtag, jlink, minimodule, olimex-arm-usb-ocd, olimex-arm-usb-ocd-h, olimex-arm-usb-tiny-h, olimex-jtag-tiny, tumpa', 'CURRENT: upload_protocol = esptool',
      `Looking for upload port...`, `Using manually specified: ${port || '/dev/ttyUSB0'}`, `Uploading .pio/build/${env}/firmware.bin`, 'esptool.py v4.8.1', `Serial port ${port || '/dev/ttyUSB0'}`, 'Connecting....', 'Chip is ESP32-S3 (QFN56) (revision v0.2)', 'Features: WiFi, BLE, Embedded PSRAM 8MB (AP_3v3)', 'Uploading stub...', 'Running stub...', 'Changing baud rate to 460800', 'Changed.',
      ...[10, 25, 40, 55, 70, 85, 100].map(p => `Writing at 0x000${(0x10000 + p * 0x1400).toString(16)}... (${p} %)`), 'Wrote 1395440 bytes (873211 compressed) at 0x00010000 in 19.8 seconds (effective 563.9 kbit/s)...', 'Hash of data verified.', '', 'Leaving...', 'Hard resetting via RTS pin...');
    lines.push(`========================= [${g('SUCCESS')}] Took ${action === 'upload' ? '31.07' : '24.62'} seconds =========================`);
    return lines;
  }
  const api = {
    run(msg) {
      if (job) return;
      const action = msg.action, env = action === 'test' ? 'native' : msg.env || getEnv(), port = msg.port || null;
      const label = action === 'test' ? 'pio test -e native' : `pio run -e ${env}${action === 'upload' ? ` -t upload${port ? ` --upload-port ${port}` : ''}` : action === 'clean' ? ' -t clean' : ''}`;
      job = { job_id: `demo-${++n}`, action, env, port, status: 'running', started: localNow(), started_t: Date.now() / 1000, finished: null, duration_s: null, exit_code: null, command: label, waiting_lock: false,
        summary: { ram_pct: null, flash_pct: null, ram_bytes: null, flash_bytes: null, ram_total: null, flash_total: null, tests_passed: null, tests_failed: null, error: null } };
      const mon = action === 'upload' && monOpen;
      if (mon) api.monitorStop('closed for the upload');
      E({ type: 'firmware_job', ...job });
      E({ type: 'firmware_log', job_id: job.job_id, line: `$ cd robots/${robot}/firmware && ${label}`, stream: 'studio' });
      const lines = script(action, env, port);
      let i = 0;
      const step = action === 'test' ? 140 : action === 'clean' ? 60 : 210;
      timer = setInterval(() => {
        if (!job) return;
        const l = lines[i++];
        if (l == null) {
          if (action === 'test') Object.assign(job.summary, { tests_passed: 16, tests_failed: 0 });
          if (action === 'build' || action === 'upload') Object.assign(job.summary, { ram_pct: 14.6, ram_bytes: 47812, ram_total: 327680, flash_pct: 8.3, flash_bytes: 1395281, flash_total: 16777216 });
          finish('done', 0);
          if (mon) setTimeout(() => api.monitor({ port: monPort, baud: monBaud }), 800);
          return;
        }
        E({ type: 'firmware_log', job_id: job.job_id, line: l, stream: 'stdout' });
      }, step);
    },
    cancel() {
      if (!job) return;
      job.status = 'cancelling'; E({ type: 'firmware_job', ...job });
      setTimeout(() => finish('cancelled', -15), 350);
    },
    ports() {
      setTimeout(() => E({ type: 'firmware_ports', hidden: 32, error: null, ports: [
        { port: '/dev/ttyUSB0', description: 'CP2102N USB to UART Bridge Controller', hwid: 'USB VID:PID=10C4:EA60 SER=0001 LOCATION=1-2:1.0', vid: '10c4', pid: 'ea60', chip: 'CP210x', likely_esp32: true, usb: true },
        { port: '/dev/ttyACM0', description: 'USB JTAG/serial debug unit', hwid: 'USB VID:PID=303A:1001 SER=F4:12:FA:00:11:22', vid: '303a', pid: '1001', chip: 'ESP32-S3 USB', likely_esp32: true, usb: true },
      ] }), 500);
    },
    monitor(msg) {
      monOpen = true; monPort = msg.port; monBaud = msg.baud;
      E({ type: 'firmware_monitor', open: true, port: msg.port, baud: msg.baud, error: null });
      const boot = ['ESP-ROM:esp32s3-20210327', 'Build:Mar 27 2021', 'rst:0x1 (POWERON),boot:0x8 (SPI_FAST_FLASH_BOOT)', 'SPIWP:0xee', 'mode:DIO, clock div:1', 'load:0x3fce2820,len:0x1188', 'entry 0x403c8930',
        '\x1b[0;32mI (312) flamy: Flamy firmware 0.4.0 (esp32s3, stepper)\x1b[0m', '\x1b[0;32mI (318) imu: MPU-6050 at 0x68, gyro bias -0.41 0.12 0.07 dps\x1b[0m', '\x1b[0;32mI (331) link: Wi-Fi connected, 192.168.1.47, UDP :4210\x1b[0m', '\x1b[0;33mW (335) ble: advertising as Flamy-3C2A\x1b[0m', 'I (340) safety: state IDLE, owner none'];
      let k = 0, t = 0;
      clearInterval(monTimer);
      monTimer = setInterval(() => {
        if (k < boot.length) { E({ type: 'firmware_serial', port: msg.port, dir: 'rx', lines: boot.slice(k, k += 3) }); return; }
        t += 1;
        const p = (Math.sin(t / 3) * 0.6).toFixed(2), v = (12.31 - t * 0.0004).toFixed(2);
        E({ type: 'firmware_serial', port: msg.port, dir: 'rx', lines: [`t=${(t * 0.5).toFixed(1)}s state=idle pitch=${p >= 0 ? '+' : ''}${p} vbat=${v}V loop=${208 + (t % 7)}us rx=${t % 4 ? 30 : 29}Hz`] });
      }, 500);
    },
    monitorStop(error = null) {
      clearInterval(monTimer); monOpen = false;
      E({ type: 'firmware_monitor', open: false, port: monPort, baud: monBaud, error });
    },
    send(msg) {
      E({ type: 'firmware_serial', port: monPort, dir: 'tx', lines: [msg.line] });
      const reply = { status: ['state IDLE · owner none · faults 0', 'vbat 12.31 V · loop 211 us · imu ok'], help: ['commands: status, params, reboot, help'], params: ['kp_pitch 32.0 · kd_pitch 0.85 · kp_speed 0.0045'] }[msg.line.trim()] || [`unknown command: ${msg.line}`];
      setTimeout(() => E({ type: 'firmware_serial', port: monPort, dir: 'rx', lines: reply }), 120);
    },
    seedHistory() {
      if (hist.length) return hist;
      const mk = (o, ago) => ({ job_id: `seed-${ago}`, port: null, exit_code: 0, status: 'done', started: isoAgo(ago + (o.duration_s || 20)), finished: isoAgo(ago), command: '', summary: { ram_pct: null, flash_pct: null, tests_passed: null, tests_failed: null, error: null, ...o.summary }, ...o });
      hist.push(
        mk({ action: 'upload', env: 'esp32s3', port: '/dev/ttyUSB0', duration_s: 31.1, summary: { ram_pct: 14.6, ram_bytes: 47812, ram_total: 327680, flash_pct: 8.3, flash_bytes: 1395281, flash_total: 16777216 } }, 3600 * 3),
        mk({ action: 'test', env: 'native', duration_s: 4.2, status: 'failed', exit_code: 1, summary: { tests_passed: 29, tests_failed: 2, error: 'test_param_table_matches_protocol_py [FAILED]' } }, 3600 * 5),
        mk({ action: 'build', env: 'esp32dev', duration_s: 41.7, summary: { ram_pct: 16.2, ram_bytes: 53140, ram_total: 327680, flash_pct: 71.4, flash_bytes: 2246301, flash_total: 3145728 } }, 86400 + 600),
      );
      return hist;
    },
  };
  let monOpen = false, monPort = null, monBaud = null;
  void getPort;
  return api;
}
