// Setup: the robot's bring-up checklist (W4). A progress header says what to do next; each step shows
// its action (with preconditions and a live result), its automatic check, and its guide inline.
// Done toggles are saved per robot by Studio (`setup` message); actions run via `action` (setup_action.js).
import { h, replace, setText, timeAgo } from '../ui.js';
import { icon } from '../icons.js';
import { bus, store } from '../store.js';
import { send } from '../ws.js';
import { renderMarkdown, section } from '../md.js';
import { patchDescriptor } from '../workspace.js';
import { navigate, pageHead } from './common.js';
import { actionInfo, actionPanel, isArmed, isDisarmed, runFor, skillsOf, hardwareLinked } from '../components/setup_action.js';

const docCache = new Map();
/** Fetch a doc. Tries the served URL, then the repo layout (UI served from the repo root). */
function fetchDoc(url) {
  const [path] = url.split('#');
  if (docCache.has(path)) return docCache.get(path);
  const tries = [path];
  if (path.startsWith('/robots/')) {
    tries.push(new URL('../..' + path, document.baseURI).href);
    // Flamy's guides lived in docs/ before the robot packages; keep them reachable
    const m = /^\/robots\/flamy\/docs\/(.+)$/.exec(path);
    if (m) tries.push(new URL('../../docs/' + m[1], document.baseURI).href);
  }
  const p = (async () => {
    for (const u of tries) {
      try {
        const r = await fetch(u, { cache: 'no-cache' });
        if (r.ok && !/text\/html/.test(r.headers.get('content-type') || '')) return { text: await r.text(), base: new URL(u, location.href).href };
      } catch { /* next */ }
    }
    throw new Error('not found');
  })();
  docCache.set(path, p);
  p.catch(() => docCache.delete(path));
  return p;
}

const CHECK = '<circle cx="10" cy="10" r="8.25" class="c-ring"/><path d="m6.4 10.3 2.4 2.4 4.8-5.3" class="c-tick"/>';

// What each automatic check watches, in the user's words
// Checks are small expressions Studio evaluates (STUDIO_API.md "Setup"); say the common ones in words
let skillTitles = {};
function checkLabel(c) {
  const e = String(c || '').trim();
  let m = /^(\w+)\.pass$/.exec(e);
  if (m) return `${skillTitles[m[1]] || m[1].replace(/_/g, ' ')} passes`;
  m = /vbat_mv\s*>\s*(\d+)/.exec(e);
  if (m) return `Battery above ${(Number(m[1]) / 1000).toFixed(1)} V${/low_batt/.test(e) ? ', no low-battery fault' : ''}`;
  if (/link\s*==\s*'real'/.test(e)) return 'The robot answers on its own link (not the sim)';
  return e;
}
const CHECK_WORD = { pass: 'Passing', fail: 'Failing', unknown: 'Waiting for the robot' };

/** The check status to show: a real-robot-only check on the sim reads as unknown, not failing. */
const shownStatus = (s) => (!hardwareLinked() ? 'unknown' : s.check_status || 'unknown');

function checkMark(status) {
  return h('span.su-chk.is-' + (status || 'unknown'), { 'aria-hidden': 'true' });
}

/** One line of guidance for a step that is not done yet. */
function hintFor(step, D) {
  const info = actionInfo(step, D);
  if (shownStatus(step) === 'fail') return `${checkLabel(step.check)}: failing`;
  if (info?.kind === 'firmware') return 'Flash from the Firmware page';
  if (info?.kind === 'run') {
    if (!hardwareLinked()) return `Connect the physical ${D.name} to run it`;
    const r = runFor(D.id, step.id, info.name);
    if (r && (r.status === 'running' || r.status === 'pending')) return `Running ${info.title.toLowerCase()}…`;
    if (r?.status === 'failed') return `${info.title} failed: fix the marked rows and run it again`;
    if (info.needs.includes('disarmed') && !isDisarmed()) return 'Disarm first';
    if (info.needs.includes('armed') && !isArmed()) return 'Arm first';
    if (info.needs.includes('lifted')) return 'Lift the robot first, then run it';
    return `Run ${info.title.toLowerCase()}`;
  }
  return step.doc_url ? 'Follow the guide, then mark it done' : 'Mark it done when finished';
}

export function setupView(ws) {
  const id = ws.id;
  const head = pageHead('Setup', '');
  // progress header
  const heroCount = h('span.num.su-hero-n');
  const heroOf = h('span.su-hero-of');
  const segs = h('div.su-segs', { role: 'list' });
  const nextTitle = h('strong.su-next-title');
  const nextHint = h('span.su-next-hint');
  const nextBtn = h('button.btn.btn-primary', { onclick: () => { const n = nextStep(); if (n) focus(n.id); } }, h('span', 'Go to step'), icon('chevron'));
  const nextBox = h('div.su-next', h('span.su-next-k', 'Next'), h('div.su-next-text', nextTitle, nextHint), nextBtn);
  const hero = h('section.su-hero', h('div.su-hero-count', heroCount, heroOf), segs, nextBox);

  const list = h('ol.su-list', { role: 'list' });
  const detail = h('section.card.su-detail', { 'aria-live': 'polite' });
  let selected = store.get(`setupFocus:${id}`) || null, picked = !!selected, steps = [], docToken = 0, detailKey = '', panel = null;

  const nextStep = () => steps.find(s => !s.done);

  function focus(stepId) {
    selected = stepId; picked = true; store.set(`setupFocus:${id}`, stepId); render();
    detail.scrollIntoView?.({ block: 'nearest' });
  }

  function toggle(step, done = !step.done) {
    send({ type: 'setup', action: 'set', step: step.id, done });
    // optimistic: Studio answers with the authoritative `setup` message
    const D = ws.desc();
    const next = (D.setup?.steps || []).map(s => s.id === step.id ? { ...s, done, done_at: done ? new Date().toISOString() : null, auto: done ? s.auto : false } : s);
    patchDescriptor(id, { setup: { steps: next, progress: next.filter(s => s.done).length / (next.length || 1) } });
  }
  function markDoneAndAdvance(step) {
    toggle(step, true);
    const n = steps.find(s => !s.done && s.id !== step.id);
    if (n) { selected = n.id; picked = true; store.set(`setupFocus:${id}`, n.id); render(); }
  }

  function render() {
    const D = ws.desc(); if (!D) return;
    steps = D.setup?.steps || [];
    skillTitles = Object.fromEntries(Object.entries(skillsOf(D)).map(([k, v]) => [k, v.title || k]));
    const done = steps.filter(s => s.done).length;
    const goal = D.capabilities?.includes('balance') ? 'balance' : D.capabilities?.includes('walk') ? 'steps' : 'drive';
    setText(head.sub, `Bring ${D.name} up from parts to first ${goal}. Each step checks itself where it can; progress is saved for this robot.`);
    setText(heroCount, String(done));
    setText(heroOf, ` of ${steps.length} done`);
    const nx = nextStep();
    replace(segs, steps.map((s, i) => h('button.su-seg' + (s.done ? '.is-done' : '') + (s === nx ? '.is-next' : '') + (shownStatus(s) === 'fail' ? '.is-fail' : '') + (s.id === selected ? '.is-sel' : ''),
      { role: 'listitem', title: `${i + 1}. ${s.title}${s.done ? ' (done)' : ''}`, 'aria-label': `Step ${i + 1}: ${s.title}${s.done ? ', done' : ''}`, onclick: () => focus(s.id) })));
    if (nx) {
      setText(nextTitle, nx.title); setText(nextHint, hintFor(nx, D));
      nextBox.classList.remove('is-complete'); nextBtn.hidden = nx.id === selected;
    } else {
      setText(nextTitle, `${D.name} is set up`); setText(nextHint, 'Every step is done. Tune it next, or drive it from Live.');
      nextBox.classList.add('is-complete'); nextBtn.hidden = true;
    }

    const asked = store.get(`setupFocus:${id}`);
    if (asked && asked !== selected && steps.some(s => s.id === asked)) { selected = asked; picked = true; }
    if (!picked || !steps.some(s => s.id === selected)) selected = (nx || steps[0])?.id || null;
    replace(list, steps.map((s, i) => {
      const box = h('button.su-check', { role: 'checkbox', 'aria-checked': String(!!s.done), 'aria-label': `${s.title}: ${s.done ? 'done' : 'not done'}`, onclick: (e) => { e.stopPropagation(); toggle(s); } });
      box.innerHTML = `<svg viewBox="0 0 20 20" aria-hidden="true">${CHECK}</svg>`;
      const r = s.action ? runFor(id, s.id, s.action) : null;
      const running = r && (r.status === 'running' || r.status === 'pending');
      return h('li.su-step' + (s.done ? '.is-done' : '') + (s.id === selected ? '.is-selected' : ''),
        box,
        h('button.su-row', { 'aria-current': s.id === selected ? 'step' : null, onclick: () => focus(s.id) },
          h('span.su-n.num', String(i + 1)),
          h('span.su-title', s.title),
          running ? h('span.su-running', 'Running') : null,
          s.check ? h('span.su-chk-wrap', { title: `${checkLabel(s.check)}: ${CHECK_WORD[s.check_status] || 'waiting'}${s.auto ? ' · verified automatically' : ''}` }, checkMark(shownStatus(s))) : null,
          h('span.su-kind', s.action ? icon(s.action.startsWith('firmware') ? 'chip' : 'play') : icon('doc'))));
    }));
    renderDetail(steps.find(s => s.id === selected), D);
  }

  function checkLine(step) {
    if (!step.check) return null;
    const hw = hardwareLinked();
    const st = shownStatus(step);
    const auto = step.auto && st === 'pass';
    const quietErr = !hw || /no hardware link/i.test(step.check_error || '');
    return h('div.su-checkline.is-' + st,
      checkMark(st),
      h('span.su-check-what', { title: `check: ${step.check}` }, checkLabel(step.check)),
      step.check_error && !quietErr ? h('span.su-check-err', step.check_error) : null,
      h('span.su-check-state', auto ? 'Verified automatically' : !hw ? 'Checked on the physical robot' : CHECK_WORD[st] || st));
  }

  function renderDetail(step, D) {
    const key = JSON.stringify([D.id, step, D.skills?.[step?.action?.split('.')[1]], D.firmware?.status]);
    if (key === detailKey) return;
    const sameStep = detailKey && JSON.parse(detailKey)[1]?.id === step?.id;
    detailKey = key;
    panel?.destroy(); panel = null;
    if (!step) { replace(detail, h('div.empty', icon('setup'), h('strong', 'No checklist'), h('p', `${D.name}'s manifest has no workspace.setup steps.`))); return; }
    const info = actionInfo(step, D);
    const doneBtn = h('button.btn' + (step.done || info ? '' : '.btn-primary'), { onclick: () => {
      if (step.done) toggle(step, false); else markDoneAndAdvance(step);
    } }, icon('check'), step.done ? 'Mark as not done' : 'Mark as done');
    const sub = step.done
      ? (step.auto ? `Done automatically ${step.done_at ? timeAgo(Date.parse(step.done_at) / 1000) : ''}` : `Done ${step.done_at ? timeAgo(Date.parse(step.done_at) / 1000) : ''}`)
      : info?.kind === 'run' ? 'Run it here. Studio reads the result back from the robot.' : step.doc_url ? 'Read the guide, then mark it done.' : 'One step, then mark it done.';
    panel = actionPanel(step, D, {
      onMarkDone: () => markDoneAndAdvance(step),
      onFirmware: () => navigate(id, 'firmware'),
      onLive: () => navigate(id, 'live'),
      onSim: () => navigate(id, 'train'),
    });
    const n = steps.indexOf(step) + 1;
    const doc = h('div.md');
    const docPath = step.doc_url ? step.doc_url.replace(/^\//, '') : null;
    const keepDoc = sameStep && detail.querySelector('.md');
    replace(detail,
      h('div.su-detail-head',
        h('div', h('h2', step.title), h('p.faint', h('span.num', `Step ${n} of ${steps.length}`), ` · ${sub.trim()}`)),
        doneBtn),
      checkLine(step),
      panel?.el || null,
      docPath ? h('div.su-doc-head', icon('doc'), h('span.mono', docPath)) : null,
      docPath ? (keepDoc || doc) : null);
    if (!step.doc_url || keepDoc) return;
    const token = ++docToken;
    replace(doc, h('p.faint.md-loading', 'Loading the guide…'));
    fetchDoc(step.doc_url).then(({ text, base }) => {
      if (token !== docToken) return;
      const anchor = step.doc_url.split('#')[1];
      replace(doc, renderMarkdown(section(text, anchor), { base }));
    }).catch(() => {
      if (token !== docToken) return;
      replace(doc, h('div.md-missing', h('strong', 'This guide isn\'t written yet'),
        h('p.faint', `Studio looked for ${docPath}. Add it to the robot package and it shows up here.`)));
    });
  }

  ws.on('descRev', render, { now: true });
  // list badges and the next-step hint follow runs and arm state
  let rt = 0;
  const soon = () => { cancelAnimationFrame(rt); rt = requestAnimationFrame(() => { if (ws.active()) render(); }); };
  ws.on('setupRuns', soon);
  ws.on('robot', soon);
  ws.on('link', () => { renderConnect(); soon(); detailKey = ''; });

  // ---------------------------------------------------------------- not linked to the physical robot
  // Two ways in: the USB cable it was flashed over (works right after flashing, no network needed), or Wi-Fi.
  let method = store.get(`connectVia:${id}`) || 'usb';
  let ports = [];
  const portSel = h('select.field.su-port', { 'aria-label': 'USB serial port' });
  const portRefresh = h('button.btn.btn-icon.btn-quiet', { type: 'button', title: 'Refresh ports', 'aria-label': 'Refresh USB ports', onclick: () => askPorts() }, icon('reset'));
  const usbBtn = h('button.btn.btn-primary', { onclick: () => connectUsb() }, icon('usb'), 'Connect over USB');
  const usbRow = h('div.su-connect-row', portSel, portRefresh, usbBtn);
  const addrIn = h('input.field.su-addr', { type: 'text', placeholder: 'Robot IP, e.g. 192.168.1.42', 'aria-label': 'Robot IP address', inputmode: 'decimal', spellcheck: 'false' });
  const connectBtn = h('button.btn.btn-primary', { onclick: () => connectReal(addrIn.value.trim()) }, icon('link'), 'Connect');
  const findBtn = h('button.btn', { onclick: () => connectReal('') }, icon('search'), 'Find on the network');
  addrIn.addEventListener('keydown', (e) => { if (e.key === 'Enter') connectReal(addrIn.value.trim()); });
  const wifiRow = h('div.su-connect-row', addrIn, connectBtn, findBtn);
  const viaUsb = h('button', { type: 'button', onclick: () => setMethod('usb') }, 'USB cable');
  const viaWifi = h('button', { type: 'button', onclick: () => setMethod('wifi') }, 'Wi-Fi');
  const methodSeg = h('div.seg', { role: 'group', 'aria-label': 'Connect over' }, viaUsb, viaWifi);
  const connectNote = h('p.su-connect-note.faint');
  const powerText = h('p.faint');
  function setMethod(m) { method = m; store.set(`connectVia:${id}`, m); renderConnect(); if (m === 'usb') askPorts(); }
  function askPorts() { send({ type: 'usb_ports' }); }
  function connectUsb() {
    const port = portSel.value;
    if (!port) { setText(connectNote, 'No USB port: plug the board in with a data cable, then refresh.'); return; }
    send({ type: 'connect', target: 'real', addr: 'usb:' + port });
    setText(connectNote, `Opening ${port}…`);
  }
  function connectReal(addr) {
    send({ type: 'connect', target: 'real', ...(addr ? { addr } : {}) });
    setText(connectNote, addr ? `Calling ${addr}…` : 'Looking for the robot on this network…');
  }
  function renderPorts() {
    const keep = portSel.value;
    replace(portSel, ports.length
      ? ports.map(p => h('option', { value: p.port }, p.port + (p.chip ? ` · ${p.chip}` : '') + (p.likely_esp32 ? ' · ESP32' : '')))
      : [h('option', { value: '' }, 'No USB port found')]);
    if (keep && ports.some(p => p.port === keep)) portSel.value = keep;
    usbBtn.disabled = !ports.length;
  }
  bus.on('usb_ports', (m) => { ports = Array.isArray(m.ports) ? m.ports : []; renderPorts(); });
  const connectCard = h('section.su-connect', { 'aria-label': 'Connect the physical robot' },
    h('div.su-connect-copy',
      h('h2', ''),
      h('p', 'Setup is for the physical robot: every check here reads its real sensors and motors, so its answers are the source of truth. The checklist and guides work offline; the buttons wait for the robot.')),
    h('ol.su-connect-steps',
      h('li', h('span.su-cs-n.num', '1'), h('div', h('strong', 'Flash it'), h('p.faint', 'Upload the firmware over USB. Studio connects to it by itself when the flash finishes.'), h('button.btn.btn-sm', { onclick: () => navigate(id, 'firmware') }, icon('chip'), 'Open Firmware'))),
      h('li', h('span.su-cs-n.num', '2'), h('div', h('strong', 'Power it on'), powerText)),
      h('li', h('span.su-cs-n.num', '3'), h('div.su-cs-connect', h('div.su-cs-head', h('strong', 'Connect'), methodSeg), usbRow, wifiRow, connectNote))),
    h('p.su-connect-sim', 'Want to try the checks first? ', h('button.btn.btn-sm.btn-quiet', { onclick: () => navigate(id, 'train') }, 'Rehearse them in Simulate & Train', icon('chevron')), h('span.faint', ' Rehearsals never tick these steps.')));

  // ---------------------------------------------------------------- linked: the robot's Wi-Fi
  // Set it up over USB once; Studio then remembers the address and connects over Wi-Fi next time.
  const wfState = h('p.su-wifi-state');
  const wfList = h('datalist', { id: `wifi-nets-${id}` });
  const wfSsid = h('input.field', { type: 'text', placeholder: 'Network name (SSID)', 'aria-label': 'Wi-Fi network name', autocomplete: 'off', spellcheck: 'false', maxlength: '32', list: `wifi-nets-${id}` });
  let nets = [], scanned = false;
  // the names must match exactly (case, dots vs underscores): offer the networks this computer sees
  bus.on('wifi_networks', (m) => {
    nets = (Array.isArray(m.networks) ? m.networks : []).filter(n => !/^Flamy-[0-9A-F]{4}$/i.test(n.ssid));
    replace(wfList, nets.map(n => h('option', { value: n.ssid }, `${n.band || ''}${n.ok ? '' : ' (5 GHz only: the ESP32 cannot join)'} · ${n.signal}%`)));
    if (!wfSsid.value && m.current && !/^Flamy-/i.test(m.current) && document.activeElement !== wfSsid) wfSsid.value = m.current;
  });
  const wfScan = h('button.btn.btn-icon.btn-quiet', { type: 'button', title: 'Nearby networks', 'aria-label': 'Refresh nearby networks', onclick: () => send({ type: 'wifi', action: 'scan' }) }, icon('reset'));
  const wfPass = h('input.field', { type: 'password', placeholder: 'Password', 'aria-label': 'Wi-Fi password', autocomplete: 'new-password', maxlength: '63' });
  const wfShow = h('button.btn.btn-sm.btn-quiet', { type: 'button', onclick: () => { wfPass.type = wfPass.type === 'password' ? 'text' : 'password'; setText(wfShow, wfPass.type === 'password' ? 'Show' : 'Hide'); } }, 'Show');
  const wfSave = h('button.btn.btn-primary', { type: 'button', onclick: () => saveWifi() }, icon('wifi'), 'Save to robot');
  const wfUse = h('button.btn', { type: 'button', onclick: () => { send({ type: 'wifi', action: 'use' }); setText(wfNote, 'Checking that this computer can reach the robot over Wi-Fi…'); } }, icon('link'), 'Switch to Wi-Fi');
  const wfUsb = h('button.btn', { type: 'button', onclick: () => { setMethod('usb'); askPorts(); send({ type: 'connect', target: 'real', addr: 'usb' }); } }, icon('usb'), 'Use USB instead');
  const wfForget = h('button.btn.btn-quiet', { type: 'button', onclick: () => { if (confirm('Forget the saved network? The robot opens its own hotspot instead.')) send({ type: 'wifi', action: 'forget' }); } }, 'Forget network');
  const wfNote = h('p.su-connect-note.faint', { 'aria-live': 'polite' });
  // reboot over the cable: clears faults the firmware latches until a restart (e.g. the motor watchdog)
  const wfRestart = h('button.btn.btn-quiet', { type: 'button', title: 'Reboot the ESP32 over the USB cable', onclick: () => { send({ type: 'robot_reset' }); setText(wfNote, 'Restarting the robot…'); } }, icon('reset'), 'Restart robot');
  [wfSsid, wfPass].forEach(i => i.addEventListener('keydown', (e) => { if (e.key === 'Enter') saveWifi(); }));
  function saveWifi() {
    const ssid = wfSsid.value.trim(), pw = wfPass.value;
    if (!ssid) { setText(wfNote, 'Type the network name first.'); wfSsid.focus(); return; }
    if (pw && pw.length < 8) { setText(wfNote, 'Wi-Fi passwords are at least 8 characters (leave it empty for an open network).'); wfPass.focus(); return; }
    if (nets.length && !nets.some(n => n.ssid === ssid)) {
      const near = nets.find(n => n.ssid.toLowerCase().replace(/[^a-z0-9]/g, '') === ssid.toLowerCase().replace(/[^a-z0-9]/g, ''));
      if (near && !confirm(`This computer sees '${near.ssid}', not '${ssid}'. Names must match exactly. Send '${ssid}' anyway?`)) { wfSsid.value = near.ssid; wfSsid.focus(); return; }
    }
    send({ type: 'wifi', action: 'set', ssid, password: pw });
    wfPass.value = '';
    setText(wfNote, `Sent. ${ws.desc()?.name || 'The robot'} is joining '${ssid}'; this takes up to 20 s.`);
  }
  bus.on('wifi_result', (m) => setText(wfNote, m.text || ''));
  const wifiCard = h('section.su-wifi', { 'aria-label': 'Robot Wi-Fi' },
    h('div.su-wifi-copy', h('h2', icon('wifi'), 'Robot Wi-Fi'), wfState),
    h('div.su-wifi-form',
      h('div.su-connect-row', wfSsid, wfList, wfScan, h('span.su-pass', wfPass, wfShow), wfSave),
      h('div.su-connect-row', wfUse, wfUsb, h('span.grow'), wfRestart, wfForget),
      wfNote));

  function wifiText(l, D) {
    const name = D?.name || 'The robot';
    const w = l.wifi, saved = l.saved || D?.link || {}, fail = l.wifi_failed;
    const failText = fail && w?.mode !== 'sta' ? ` It could not join '${fail.ssid}': ${fail.why}.` : '';
    const on = l.via === 'usb' ? `Connected over USB (${(l.addr || '').replace(/^usb:/, '')}).` : l.via === 'wifi' ? `Connected over Wi-Fi at ${l.addr}.` : '';
    if (!w) return `${on} ${saved.wifi_ssid ? `Last seen on '${saved.wifi_ssid}' at ${saved.wifi_addr}.` : 'Waiting for its Wi-Fi status…'}`;
    if (w.mode === 'sta') return `${on} ${name} is on '${w.ssid}' at ${w.ip}.` + (l.via === 'usb' ? ' Put this computer on the same network, then switch to Wi-Fi: Studio remembers it for next time.' : ' Studio connects here next time.');
    if (w.mode === 'joining') return `${on} ${name} is joining '${w.ssid}'… If it can't within 20 s it opens its own hotspot again.`;
    return `${on}${failText} ${name} runs its own hotspot '${w.ssid}' (password flamy1234) at ${w.ip}. Save your network below so it joins it from now on.`;
  }

  function renderConnect() {
    const D = ws.desc();
    const l = store.get('link') || {};
    const hw = hardwareLinked();
    connectCard.hidden = hw;
    wifiCard.hidden = !hw;
    setText(connectCard.querySelector('h2'), `Connect the physical ${D?.name || 'robot'}`);
    viaUsb.setAttribute('aria-pressed', String(method === 'usb'));
    viaWifi.setAttribute('aria-pressed', String(method === 'wifi'));
    usbRow.hidden = method !== 'usb';
    wifiRow.hidden = method !== 'wifi';
    setText(powerText, method === 'usb'
      ? 'The USB cable powers the ESP32. Plug the battery in too before testing the motors.'
      : 'Charged pack in, power switch on. It joins the Wi-Fi it was given (Robot Wi-Fi, once connected over USB).');
    const saved = D?.link || {};
    if (!addrIn.value) addrIn.value = saved.wifi_addr || (saved.last_addr && !/^usb:/.test(saved.last_addr) ? saved.last_addr : '');
    if (l.error && l.target === 'real' && !l.connected) setText(connectNote, l.error);
    else if (hw) setText(connectNote, '');
    // wifi card
    if (hw) {
      if (!scanned) { scanned = true; send({ type: 'wifi', action: 'scan' }); }
      setText(wfState, wifiText(l, D).trim());
      const w = l.wifi;
      if (w?.ssid && w.mode !== 'ap' && !wfSsid.value && document.activeElement !== wfSsid) wfSsid.value = w.ssid;
      wfUse.hidden = !(l.via === 'usb' && (w?.mode === 'sta' || saved.wifi_addr));
      wfUsb.hidden = l.via !== 'wifi';
      wfRestart.hidden = l.via !== 'usb';
      wfForget.hidden = !(w?.mode === 'sta' || w?.mode === 'joining' || saved.wifi_ssid);
    }
  }
  renderConnect();
  askPorts();
  // a USB board was plugged in or pulled out (js/hot.js): rescan
  window.addEventListener('perceptx:ports', () => { if (ws.active()) askPorts(); });

  const el = h('div.view-inner.setup',
    head.el,
    connectCard,
    wifiCard,
    hero,
    h('div.su-grid',
      h('div.su-side', list),
      detail));
  return { el };
}
