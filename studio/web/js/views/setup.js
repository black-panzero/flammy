// Setup: the robot's bring-up checklist. Each step shows its guide inline (fetched Markdown) or a
// one-click action; done toggles are saved per robot by Studio (`setup` message).
import { h, replace, setText, timeAgo, toast } from '../ui.js';
import { icon } from '../icons.js';
import { store } from '../store.js';
import { send } from '../ws.js';
import { renderMarkdown, section } from '../md.js';
import { patchDescriptor } from '../workspace.js';
import { navigate, pageHead } from './common.js';

const MODE_LABEL = { calibrate_imu: ['Calibrate IMU', 'Keep the robot still on a flat surface for three seconds.'], wheels_test: ['Start wheels test', 'Lift the robot onto a stand first: the wheels spin without balancing.'], balance: ['Balance mode', ''], idle: ['Idle', ''] };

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

export function setupView(ws) {
  const id = ws.id;
  const head = pageHead('Setup', '');
  const progressNum = h('span.num.su-count');
  const progressBar = h('div.progress', h('i'));
  const list = h('ol.su-list', { role: 'list' });
  const detail = h('section.card.su-detail', { 'aria-live': 'polite' });
  let selected = store.get(`setupFocus:${id}`) || null, picked = !!selected, steps = [], docToken = 0;

  function toggle(step) {
    const done = !step.done;
    send({ type: 'setup', action: 'set', step: step.id, done });
    // optimistic: Studio answers with the authoritative `setup` message
    const D = ws.desc();
    const next = (D.setup?.steps || []).map(s => s.id === step.id ? { ...s, done, done_at: done ? new Date().toISOString() : null } : s);
    patchDescriptor(id, { setup: { steps: next, progress: next.filter(s => s.done).length / (next.length || 1) } });
  }

  function render() {
    const D = ws.desc(); if (!D) return;
    steps = D.setup?.steps || [];
    const done = steps.filter(s => s.done).length;
    setText(head.sub, `Bring ${D.name} up from parts to first ${D.capabilities?.includes('balance') ? 'balance' : D.capabilities?.includes('walk') ? 'steps' : 'drive'}. Progress is saved for this robot.`);
    setText(progressNum, `${done} of ${steps.length}`);
    progressBar.className = 'progress' + (steps.length && done === steps.length ? ' ok' : '');
    progressBar.firstChild.style.setProperty('--v', steps.length ? done / steps.length : 0);
    const asked = store.get(`setupFocus:${id}`);
    if (asked && asked !== selected && steps.some(s => s.id === asked)) { selected = asked; picked = true; }
    if (!picked || !steps.some(s => s.id === selected)) selected = (steps.find(s => !s.done) || steps[0])?.id || null;
    replace(list, steps.map((s, i) => {
      const box = h('button.su-check', { role: 'checkbox', 'aria-checked': String(!!s.done), 'aria-label': `${s.title}: ${s.done ? 'done' : 'not done'}`, onclick: (e) => { e.stopPropagation(); toggle(s); } });
      box.innerHTML = `<svg viewBox="0 0 20 20" aria-hidden="true">${CHECK}</svg>`;
      return h('li.su-step' + (s.done ? '.is-done' : '') + (s.id === selected ? '.is-selected' : ''),
        box,
        h('button.su-row', { 'aria-current': s.id === selected ? 'step' : null, onclick: () => { selected = s.id; picked = true; store.set(`setupFocus:${id}`, s.id); render(); } },
          h('span.su-n.num', String(i + 1)),
          h('span.su-title', s.title),
          h('span.su-kind', s.action ? icon(s.action.startsWith('firmware') ? 'chip' : 'play') : icon('doc'))));
    }));
    renderDetail(steps.find(s => s.id === selected), D);
  }

  function actionBlock(step, D) {
    const a = step.action || '';
    if (a === 'firmware.upload') {
      return h('div.su-action',
        h('div.su-action-copy', h('strong', 'Flash from the Firmware page'), h('p.faint', D.firmware?.status === 'ready'
          ? `Build and upload ${D.firmware.default_env || 'the default env'} over USB. The commands are there, ready to copy.`
          : `${D.name}'s firmware project is planned. The Firmware page has the pin plan it will use.`)),
        h('button.btn.btn-primary', { onclick: () => navigate(id, 'firmware') }, icon('chip'), 'Open Firmware'));
    }
    const m = /^mode\.(\w+)$/.exec(a);
    if (m) {
      const [label, note] = MODE_LABEL[m[1]] || [m[1].replace(/_/g, ' '), ''];
      return h('div.su-action',
        h('div.su-action-copy', h('strong', label), note ? h('p.faint', note) : null),
        h('button.btn.btn-primary', { onclick: () => { send({ type: 'mode', mode: m[1] }); toast(`${label}: sent to ${D.name}`); } }, icon('play'), label));
    }
    if (a) {
      return h('div.su-action',
        h('div.su-action-copy', h('strong', a), h('p.faint', 'A robot-specific action. Studio runs it on the active robot.')),
        h('button.btn.btn-primary', { onclick: () => send({ type: 'action', name: a }) }, icon('play'), 'Run'));
    }
    return null;
  }

  function renderDetail(step, D) {
    if (!step) { replace(detail, h('div.empty', icon('setup'), h('strong', 'No checklist'), h('p', `${D.name}'s manifest has no workspace.setup steps.`))); return; }
    const doneBtn = h('button.btn' + (step.done || step.action ? '' : '.btn-primary'), { onclick: () => {
      const wasDone = step.done; toggle(step);
      if (!wasDone) { const next = steps.find(s => !s.done && s.id !== step.id); if (next) { selected = next.id; picked = true; store.set(`setupFocus:${id}`, next.id); } }
    } }, icon('check'), step.done ? 'Mark as not done' : 'Mark as done');
    const doc = h('div.md');
    const docPath = step.doc_url ? step.doc_url.replace(/^\//, '') : null;
    replace(detail,
      h('div.su-detail-head',
        h('div', h('h2', step.title),
          h('p.faint', step.done ? `Done ${step.done_at ? timeAgo(Date.parse(step.done_at) / 1000) : ''}` : step.doc_url ? 'Read the guide, then mark it done.' : 'One step, then mark it done.')),
        doneBtn),
      actionBlock(step, D),
      docPath ? h('div.su-doc-head', icon('doc'), h('span.mono', docPath)) : null,
      docPath ? doc : null);
    if (!step.doc_url) return;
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

  const el = h('div.view-inner.setup',
    head.el,
    h('div.su-grid',
      h('div.su-side',
        h('div.su-progress', h('div.su-progress-top', h('span', 'Progress'), progressNum), progressBar),
        list),
      detail));
  return { el };
}
