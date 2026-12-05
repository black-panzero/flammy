import { h, setText, replace, timeAgo } from '../ui.js';
import { icon } from '../icons.js';
import { store } from '../store.js';
import { send } from '../ws.js';
import { human } from './common.js';
import { missionMap } from '../components/mission_map.js';
import { odo } from '../model.js';
import { storage } from '../ui.js';

const SKILLS = {
  go_to: ['Go to', 'Go to the kitchen'], check_place: ['Check a place', 'Check if the front door is open'], come_here: ['Come here', 'Come back to me'],
  follow: ['Follow', 'Follow me'], turn_around: ['Turn around', 'Turn around and look behind you'], patrol: ['Patrol', 'Patrol the hallway and come back'],
  explore: ['Explore', 'Explore the living room'], sidestep: ['Sidestep', 'Sidestep along the sofa to the window'],
};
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

export function missionsView(ws) {
  const id = ws.id, D = ws.desc() || {};
  const skills = D.missions?.skills || [];
  // ---------- composer ----------
  const input = h('input.field.ask-input', { type: 'text', placeholder: `Ask ${D.name || 'the robot'} to do something, like “${(SKILLS[skills[1]] || SKILLS.check_place)[1]}”`, 'aria-label': 'Mission', maxlength: 200 });
  const go = h('button.btn.btn-primary.btn-lg', { type: 'submit' }, 'Send');
  const route = h('span.faint');
  store.on('phone', (p) => setText(route, p?.connected ? 'Runs on the phone brain' : 'No phone: Studio planner, no camera'), { now: true });
  const form = h('form.ask', { onsubmit: (e) => { e.preventDefault(); start(input.value); } },
    h('div.ask-row', icon('missions'), input, go),
    h('div.ask-foot',
      h('div.chips', { role: 'group', 'aria-label': `${D.name} skills` }, skills.map(k => {
        const [label, example] = SKILLS[k] || [human(k), human(k)];
        return h('button.suggest', { type: 'button', title: `Try: “${example}”`, onclick: () => { input.value = example; input.focus(); } }, label);
      })),
      route));
  function start(text) {
    text = text.trim(); if (!text) { input.focus(); return; }
    send({ type: 'mission', action: 'start', text });
    input.value = '';
  }

  // ---------- active mission ----------
  const active = h('section.card.active-mission');
  // ---------- history ----------
  const history = h('div.history.scroll-y');
  const histCount = h('span.sub.num');
  ws.on('missions', (all) => render(all.filter(m => (m.robot || id) === id)), { now: true });

  function render(list) {
    const cur = list.find(m => m.status === 'running' || m.status === 'queued') || list[0];
    if (!cur) {
      replace(active, h('div.empty', icon('missions'), h('strong', 'No missions yet'), h('p', `Type a task above. ${D.name} plans the steps, goes there, looks, and reports back.`)));
    } else {
      const [label, tone] = STATUS[cur.status] || [cur.status, ''];
      const isLive = cur.status === 'running';
      replace(active,
        h('div.card-head', h('div.am-title', h('span.faint', isLive ? 'Now' : 'Latest'), h('h2', cur.title)), h('span.tag' + (tone ? '.' + tone : ''), label),
          isLive ? h('button.btn.btn-sm', { onclick: () => send({ type: 'mission', action: 'abort', id: cur.id }) }, icon('stop'), 'Abort') : null),
        h('div.card-body.am-body',
          h('ol.timeline', (cur.steps || []).map(st => h('li.tl-step.st-' + st.status, stepGlyph(st.status), h('span', st.label), st.status === 'running' ? h('span.faint', 'in progress') : null))),
          cur.report ? reportCard(cur, true) : h('div.report-wait', h('span.faint', isLive ? `The report appears here when ${D.name} is done.` : 'No report.'))));
    }
    const past = list.filter(m => m !== cur);
    setText(histCount, past.length ? `${past.length} finished` : '');
    if (!past.length) replace(history, h('p.faint.history-empty', 'Finished missions and their photo evidence collect here.'));
    else replace(history, past.map(m => reportCard(m, false)));
  }

  function reportCard(m, inline) {
    const r = m.report || {};
    const [label, tone] = STATUS[m.status] || [m.status, ''];
    const conf = r.confidence != null ? Math.round(r.confidence * 100) : null;
    return h('article' + (inline ? '.report.inline' : '.report.hist-item'),
      r.image_b64 ? h('img.report-img', { src: 'data:image/jpeg;base64,' + r.image_b64, alt: `Photo from mission: ${m.title}` }) : inline ? null : h('div.report-img.no-img', icon('camera'), h('span', 'No photo')),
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
    const o = odo.latest, s = store.get('robot');     // the map's pose (Studio's calibrated odometry) when there is one
    send({ type: 'place', action: 'add', name, x: o ? o.x : s ? s.x_mm / 1000 : 0, y: o ? o.y : s ? s.y_mm / 1000 : 0 });
    newName.value = '';
  } }, newName, h('button.btn', { type: 'submit' }, icon('plus'), 'Save here'));

  store.on('places', (places) => {
    if (!places.length) { replace(placeList, h('li.empty', icon('pin'), h('strong', 'No places'), h('p', 'Drive somewhere and save the spot to send any robot there later.'))); return; }
    replace(placeList, places.map(p => placeRow(p)));
  }, { now: true });

  function placeRow(p) {
    const name = h('span.place-name', p.name);
    const li = h('li.place',
      icon('pin'),
      h('div.place-main', name, h('span.faint.num', `${p.x.toFixed(2)}, ${p.y.toFixed(2)} m`)),
      h('div.place-actions',
        h('button.btn.btn-sm.btn-quiet', { onclick: () => start(`Go to ${p.name}`), title: `Send ${D.name} to ${p.name}` }, 'Go'),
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
    h('div.card-head', h('h2', 'Places'), h('span.sub', 'Shared by all robots')),
    h('div.card-body.places-body', addForm, h('div.places-scroll.scroll-y', placeList)));

  const historyCard = h('section.card.history-card',
    h('div.card-head', h('h2', 'History'), histCount), history);
  // ---------- two ways to give a mission: draw the path on the map, or ask in words
  const map = missionMap(ws);
  const askPanel = h('div.missions-panel', form, h('div.missions-grid', active, historyCard, placesCard));
  const mapPanel = h('div.missions-panel', map.el);
  const sub = h('p.muted');
  const SUBS = { map: `Draw a path on the grid. ${D.name} follows it, counting wheel revolutions for distance and using the gyro for heading.`,
    ask: `Tell ${D.name} what to do in plain words. It can use the skills below.` };
  const seg = h('div.seg.seg-lg', { role: 'tablist', 'aria-label': 'Mission type' },
    [['map', 'Path map'], ['ask', 'Ask']].map(([k, l]) => h('button', { type: 'button', role: 'tab', 'data-k': k, onclick: () => setTab(k) }, l)));
  let tab = storage.get('missions.tab', 'map') === 'ask' ? 'ask' : 'map';
  function setTab(k) {
    tab = k; storage.set('missions.tab', k);
    askPanel.hidden = k !== 'ask'; mapPanel.hidden = k !== 'map';
    seg.querySelectorAll('button').forEach(b => b.setAttribute('aria-selected', String(b.dataset.k === k)));
    setText(sub, SUBS[k]);
    if (k === 'map') map.show();
  }
  const root = h('div.view-inner.missions',
    h('div.view-head', h('div.titles', h('h1', 'Missions'), sub), seg),
    mapPanel, askPanel);
  setTab(tab);
  return { el: root, title: 'Missions', show: () => { if (tab === 'map') map.show(); }, focus: () => { setTab('ask'); input.focus(); }, destroy: () => map.destroy() };
}
