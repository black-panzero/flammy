import { h, setText, replace, timeAgo } from '../ui.js';
import { icon } from '../icons.js';
import { store } from '../store.js';
import { send } from '../ws.js';

const SUGGESTIONS = ['Check if the front door is open', 'Go to the kitchen', 'Is the living room window closed?', 'Come back to the charging dock', 'Look around and tell me what you see'];
const STATUS = { queued: ['Queued', ''], running: ['Running', 'ember'], done: ['Done', 'ok'], failed: ['Failed', 'danger'], aborted: ['Aborted', ''] };

function stepGlyph(status) {
  const NS = 'http://www.w3.org/2000/svg';
  const s = document.createElementNS(NS, 'svg');
  s.setAttribute('viewBox', '0 0 16 16'); s.setAttribute('width', '16'); s.setAttribute('height', '16'); s.setAttribute('aria-hidden', 'true');
  s.innerHTML = status === 'done'
    ? '<circle cx="8" cy="8" r="7" fill="var(--text)"/><path d="m5 8.2 2 2 4-4.4" fill="none" stroke="var(--bg)" stroke-width="1.6" stroke-linecap="round" stroke-linejoin="round"/>'
    : status === 'running'
      ? '<circle cx="8" cy="8" r="6.25" fill="none" stroke="var(--ember)" stroke-width="1.5"/><circle cx="8" cy="8" r="3" fill="var(--ember)"/>'
      : status === 'failed'
        ? '<circle cx="8" cy="8" r="7" fill="var(--danger)"/><path d="m5.6 5.6 4.8 4.8M10.4 5.6l-4.8 4.8" stroke="#fff" stroke-width="1.6" stroke-linecap="round"/>'
        : '<circle cx="8" cy="8" r="6.25" fill="none" stroke="var(--line-2)" stroke-width="1.5"/>';
  return s;
}

export function missionsView() {
  // ---------- composer ----------
  const input = h('input.field.ask-input', { type: 'text', placeholder: 'Ask Flamy to do something, like “Check if the front door is open”', 'aria-label': 'Mission', maxlength: 200 });
  const go = h('button.btn.btn-primary.btn-lg', { type: 'submit' }, 'Send');
  const route = h('span.faint');
  store.on('phone', (p) => setText(route, p?.connected ? 'Runs on the phone brain (vision + plan)' : 'No phone: Studio planner, no camera'), { now: true });
  const form = h('form.ask', { onsubmit: (e) => { e.preventDefault(); start(input.value); } },
    h('div.ask-row', icon('missions'), input, go),
    h('div.ask-foot',
      h('div.chips', SUGGESTIONS.map(s => h('button.suggest', { type: 'button', onclick: () => { input.value = s; start(s); } }, s))),
      route));
  function start(text) {
    text = text.trim(); if (!text) { input.focus(); return; }
    send({ type: 'mission', action: 'start', text });
    input.value = '';
  }

  // ---------- active mission ----------
  const active = h('section.card.active-mission');
  // ---------- history ----------
  const history = h('div.history');
  store.on('missions', render, { now: true });

  function render(list) {
    const cur = list.find(m => m.status === 'running' || m.status === 'queued') || list[0];
    if (!cur) {
      replace(active, h('div.empty', icon('missions'), h('strong', 'No missions yet'), h('p', 'Type a task above. Flamy plans the steps, drives there, looks, and reports back with a photo.')));
    } else {
      const [label, tone] = STATUS[cur.status] || [cur.status, ''];
      const isLive = cur.status === 'running';
      replace(active,
        h('div.card-head', h('div.am-title', h('span.faint', isLive ? 'Now' : 'Latest'), h('h2', cur.title)), h('span.tag' + (tone ? '.' + tone : ''), label),
          isLive ? h('button.btn.btn-sm', { onclick: () => send({ type: 'mission', action: 'abort', id: cur.id }) }, icon('stop'), 'Abort') : null),
        h('div.card-body.am-body',
          h('ol.timeline', (cur.steps || []).map(st => h('li.tl-step.st-' + st.status, stepGlyph(st.status), h('span', st.label), st.status === 'running' ? h('span.faint', 'in progress') : null))),
          cur.report ? reportCard(cur, true) : h('div.report-wait', h('span.faint', isLive ? 'The report appears here when Flamy is done.' : 'No report.'))));
    }
    const past = list.filter(m => m !== cur);
    if (!past.length) replace(history, h('p.faint.history-empty', 'Finished missions and their photo evidence collect here.'));
    else replace(history, past.map(m => reportCard(m, false)));
  }

  function reportCard(m, inline) {
    const r = m.report || {};
    const [label, tone] = STATUS[m.status] || [m.status, ''];
    const conf = r.confidence != null ? Math.round(r.confidence * 100) : null;
    return h('article' + (inline ? '.report.inline' : '.card.report'),
      r.image_b64 ? h('img.report-img', { src: 'data:image/jpeg;base64,' + r.image_b64, alt: `Photo from mission: ${m.title}` }) : h('div.report-img.no-img', icon('camera'), h('span', 'No photo')),
      h('div.report-text',
        inline ? null : h('div.report-meta', h('span.tag' + (tone ? '.' + tone : ''), label), h('span.faint', m.t ? timeAgo(m.t) : '')),
        inline ? null : h('h3', m.title),
        r.verdict ? h('div.verdict', h('span.verdict-word', r.verdict), conf != null ? h('span.conf', h('span.conf-bar', h('i', { style: { transform: `scaleX(${conf / 100})` } })), h('span.num', `${conf}%`)) : null) : null,
        r.text ? h('p', r.text) : null));
  }

  // ---------- places ----------
  const placeList = h('ul.places');
  const newName = h('input.field', { type: 'text', placeholder: 'Name this spot', 'aria-label': 'New place name', maxlength: 40 });
  const addForm = h('form.place-add', { onsubmit: (e) => {
    e.preventDefault();
    const name = newName.value.trim(); if (!name) { newName.focus(); return; }
    const s = store.get('robot');
    send({ type: 'place', action: 'add', name, x: s ? s.x_mm / 1000 : 0, y: s ? s.y_mm / 1000 : 0 });
    newName.value = '';
  } }, newName, h('button.btn', { type: 'submit' }, icon('plus'), 'Save here'));

  store.on('places', (places) => {
    if (!places.length) { replace(placeList, h('li.empty', icon('pin'), h('strong', 'No places'), h('p', 'Drive Flamy somewhere and save the spot to send it there later.'))); return; }
    replace(placeList, places.map(p => placeRow(p)));
  }, { now: true });

  function placeRow(p) {
    const name = h('span.place-name', p.name);
    const li = h('li.place',
      icon('pin'),
      h('div.place-main', name, h('span.faint.num', `${p.x.toFixed(2)}, ${p.y.toFixed(2)} m`)),
      h('div.place-actions',
        h('button.btn.btn-sm.btn-quiet', { onclick: () => start(`Go to ${p.name}`), title: `Send Flamy to ${p.name}` }, 'Go'),
        h('button.btn.btn-icon.btn-sm.btn-quiet', { 'aria-label': `Rename ${p.name}`, onclick: rename }, icon('pencil')),
        h('button.btn.btn-icon.btn-sm.btn-danger-quiet', { 'aria-label': `Delete ${p.name}`, onclick: () => send({ type: 'place', action: 'delete', id: p.id, name: p.name }) }, icon('trash'))));
    function rename() {
      const f = h('input.field', { type: 'text', value: p.name, 'aria-label': 'Place name', maxlength: 40 });
      const done = (ok) => {
        const v = f.value.trim();
        if (ok && v && v !== p.name) send({ type: 'place', action: 'rename', id: p.id, name: v });
        f.replaceWith(name);
      };
      f.addEventListener('keydown', (e) => { if (e.key === 'Enter') done(true); if (e.key === 'Escape') done(false); });
      f.addEventListener('blur', () => done(true));
      name.replaceWith(f); f.focus(); f.select();
    }
    return li;
  }

  const placesCard = h('section.card.places-card',
    h('div.card-head', h('h2', 'Places'), h('span.sub', 'ARKit + odometry')),
    h('div.card-body', addForm, placeList));

  const root = h('div.view-inner.missions',
    h('div.view-head', h('div.titles', h('h1', 'Missions'), h('p.muted', 'Tell Flamy what to do in plain words.'))),
    form,
    h('div.missions-grid',
      h('div.missions-main', active, h('h2.section-title', 'History'), history),
      h('div.missions-side', placesCard)));
  return { el: root, title: 'Missions', focus: () => input.focus() };
}
