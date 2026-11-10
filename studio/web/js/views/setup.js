// Setup: the robot's bring-up checklist (W4). A progress header says what to do next; each step shows
// its action (with preconditions and a live result), its automatic check, and its guide inline.
// Done toggles are saved per robot by Studio (`setup` message); actions run via `action` (setup_action.js).
import { h, replace, setText, timeAgo } from '../ui.js';
import { icon } from '../icons.js';
import { store } from '../store.js';
import { send } from '../ws.js';
import { renderMarkdown, section } from '../md.js';
import { patchDescriptor } from '../workspace.js';
import { navigate, pageHead } from './common.js';
import { actionInfo, actionPanel, isArmed, runFor } from '../components/setup_action.js';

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
const CHECK_LABEL = {
  imu_present: 'IMU answering on I²C', firmware_version: 'Robot reports its firmware version', imu_level: 'IMU calibration stored on the robot',
  balancing: 'Balancing on its own', phone_link: 'iPhone connected to Studio', channels: 'Every drive channel turns forward',
  servo_bus: 'All 18 servos answer on the bus', standing: 'Body at standing height', bus_voltage: 'Servo bus voltage in range',
};
const checkLabel = (c) => CHECK_LABEL[c] || String(c || '').replace(/_/g, ' ').replace(/^./, x => x.toUpperCase());
const CHECK_WORD = { pass: 'Passing', fail: 'Failing', unknown: 'Waiting for the robot' };

function checkMark(status) {
  return h('span.su-chk.is-' + (status || 'unknown'), { 'aria-hidden': 'true' });
}

/** One line of guidance for a step that is not done yet. */
function hintFor(step, D) {
  const info = actionInfo(step, D);
  if (step.check_status === 'fail') return `${checkLabel(step.check)}: failing`;
  if (info?.kind === 'firmware') return 'Flash from the Firmware page';
  if (info?.kind === 'run') {
    const r = runFor(D.id, step.id, info.name);
    if (r && (r.status === 'running' || r.status === 'pending')) return `Running ${info.title.toLowerCase()}…`;
    if (r?.status === 'failed') return `${info.title} failed: fix the marked rows and run it again`;
    const armed = isArmed();
    if (info.needs.includes('disarmed') && armed) return 'Disarm first';
    if (info.needs.includes('armed') && !armed) return 'Arm first';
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
    const done = steps.filter(s => s.done).length;
    const goal = D.capabilities?.includes('balance') ? 'balance' : D.capabilities?.includes('walk') ? 'steps' : 'drive';
    setText(head.sub, `Bring ${D.name} up from parts to first ${goal}. Each step checks itself where it can; progress is saved for this robot.`);
    setText(heroCount, String(done));
    setText(heroOf, ` of ${steps.length} done`);
    const nx = nextStep();
    replace(segs, steps.map((s, i) => h('button.su-seg' + (s.done ? '.is-done' : '') + (s === nx ? '.is-next' : '') + (s.check_status === 'fail' ? '.is-fail' : '') + (s.id === selected ? '.is-sel' : ''),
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
          s.check ? h('span.su-chk-wrap', { title: `${checkLabel(s.check)}: ${CHECK_WORD[s.check_status] || 'waiting'}${s.auto ? ' · verified automatically' : ''}` }, checkMark(s.check_status)) : null,
          h('span.su-kind', s.action ? icon(s.action.startsWith('firmware') ? 'chip' : 'play') : icon('doc'))));
    }));
    renderDetail(steps.find(s => s.id === selected), D);
  }

  function checkLine(step) {
    if (!step.check) return null;
    const st = step.check_status || 'unknown';
    const auto = step.auto && st === 'pass';
    return h('div.su-checkline.is-' + st,
      checkMark(st),
      h('span.su-check-what', checkLabel(step.check)),
      h('span.su-check-state', auto ? 'Verified automatically' : CHECK_WORD[st] || st));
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

  const el = h('div.view-inner.setup',
    head.el,
    hero,
    h('div.su-grid',
      h('div.su-side', list),
      detail));
  return { el };
}
