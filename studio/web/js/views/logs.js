import { h, setText, replace, clock, duration, timeAgo } from '../ui.js';
import { icon } from '../icons.js';
import { store } from '../store.js';
import { logs } from '../model.js';
import { onFrame } from '../frame.js';
import { send } from '../ws.js';

const ROW = 26;
const LV = { debug: 0, info: 1, warn: 2, error: 3 };

export function logsView(ws) {
  const id = ws.id, name = ws.desc()?.name || id;
  const f = { min: 'debug', sources: new Set(['robot', 'studio', 'phone']), q: '', mine: true };
  let view = [], scanned = 0, builtFor = '', paused = false, pausedLen = 0, follow = true, dirty = true;

  // ---------- toolbar ----------
  const levelSeg = h('div.seg', { role: 'group', 'aria-label': 'Minimum level' },
    ['debug', 'info', 'warn', 'error'].map(l => h('button', { 'data-l': l, 'aria-pressed': String(l === f.min), onclick: () => { f.min = l; levelSeg.querySelectorAll('button').forEach(b => b.setAttribute('aria-pressed', String(b.dataset.l === l))); rebuild(); } },
      l === 'debug' ? 'All' : l[0].toUpperCase() + l.slice(1) + '+')));
  levelSeg.lastChild.textContent = 'Errors';
  const srcSeg = h('div.seg', { role: 'group', 'aria-label': 'Sources' },
    ['robot', 'studio', 'phone'].map(s => h('button', { 'aria-pressed': 'true', onclick: (e) => {
      if (f.sources.has(s) && f.sources.size > 1) f.sources.delete(s); else f.sources.add(s);
      e.currentTarget.setAttribute('aria-pressed', String(f.sources.has(s))); rebuild();
    } }, s[0].toUpperCase() + s.slice(1))));
  const scopeSeg = h('div.seg', { role: 'radiogroup', 'aria-label': 'Robots' },
    [[true, name], [false, 'All robots']].map(([mine, label]) => h('button', { role: 'radio', 'aria-checked': String(mine), 'aria-pressed': String(mine), onclick: () => {
      f.mine = mine;
      scopeSeg.querySelectorAll('button').forEach((b, i) => { const on = (i === 0) === mine; b.setAttribute('aria-pressed', String(on)); b.setAttribute('aria-checked', String(on)); });
      rebuild();
    } }, label)));
  const search = h('input.field', { type: 'search', placeholder: 'Filter text', 'aria-label': 'Filter logs' });
  let qt; search.addEventListener('input', () => { clearTimeout(qt); qt = setTimeout(() => { f.q = search.value.trim().toLowerCase(); rebuild(); }, 120); });
  const pauseBtn = h('button.btn', { 'aria-pressed': 'false', onclick: () => setPaused(!paused) }, icon('pause'), h('span', 'Pause'));
  const recBtn = h('button.btn', { onclick: () => send({ type: 'record', on: !store.get('recording')?.active }) });
  ws.on('recording', (r) => {
    replace(recBtn, icon(r?.active ? 'stop' : 'record'), h('span', r?.active ? `Stop · ${duration(r.duration_s || 0)}` : 'Record'));
    recBtn.className = 'btn' + (r?.active ? ' btn-ember' : '');
  }, { now: true });
  const countEl = h('span.faint.num.log-count');

  function setPaused(p) {
    paused = p; pausedLen = view.length;
    pauseBtn.setAttribute('aria-pressed', String(p));
    replace(pauseBtn, icon(p ? 'play' : 'pause'), h('span', p ? 'Resume' : 'Pause'));
    if (!p) { follow = true; dirty = true; }
  }

  // ---------- virtual list ----------
  const spacer = h('div.log-spacer');
  const rowsEl = h('div.log-rows');
  const scroller = h('div.log-scroll', { tabindex: '0', role: 'log', 'aria-label': 'Log stream' }, spacer, rowsEl);
  const jump = h('button.btn.btn-sm.log-jump', { hidden: true, onclick: () => { follow = true; if (paused) setPaused(false); dirty = true; } }, icon('chevronDown'), h('span', 'Latest'));
  scroller.addEventListener('scroll', () => {
    const atBottom = scroller.scrollTop + scroller.clientHeight >= scroller.scrollHeight - ROW;
    follow = atBottom && !paused;
    dirty = true;
  }, { passive: true });

  const pass = (e) => (!f.mine || !e.robot || e.robot === id) && LV[e.level] >= LV[f.min] && f.sources.has(e.source) && (!f.q || e.text.toLowerCase().includes(f.q) || e.source.includes(f.q));
  function rebuild() { view = []; scanned = 0; builtFor = ''; dirty = true; if (paused) pausedLen = Infinity; }
  function ingest() {
    // logs.items is trimmed from the front when full; detect and rebuild
    const key = logs.items[0];
    if (builtFor !== key) { view = []; scanned = 0; builtFor = key; }
    for (; scanned < logs.items.length; scanned++) { const e = logs.items[scanned]; if (pass(e)) view.push(e); }
    if (paused && pausedLen === Infinity) pausedLen = view.length;
  }

  function hl(text) {
    if (!f.q) return text;
    const i = text.toLowerCase().indexOf(f.q);
    if (i < 0) return text;
    return [text.slice(0, i), h('mark', text.slice(i, i + f.q.length)), text.slice(i + f.q.length)];
  }

  const pool = [];
  let lastVersion = -1, lastTop = -1, lastH = 0;
  onFrame(() => {
    if (!root.isConnected || root.offsetParent === null) return;
    if (logs.version !== lastVersion) { lastVersion = logs.version; ingest(); dirty = true; }
    if (!dirty && scroller.scrollTop === lastTop && scroller.clientHeight === lastH) return;
    dirty = false;
    const len = paused ? Math.min(pausedLen, view.length) : view.length;
    spacer.style.height = (len * ROW) + 'px';
    if (follow) scroller.scrollTop = len * ROW;
    lastTop = scroller.scrollTop; lastH = scroller.clientHeight;
    const first = Math.max(0, Math.floor(lastTop / ROW) - 6);
    const last = Math.min(len, Math.ceil((lastTop + lastH) / ROW) + 6);
    rowsEl.style.transform = `translateY(${first * ROW}px)`;
    const need = last - first;
    while (pool.length < need) { const r = h('div.log-row', h('span.lt.num'), h('span.ll'), h('span.ls'), h('span.lx')); pool.push(r); rowsEl.append(r); }
    for (let i = 0; i < pool.length; i++) {
      const r = pool[i];
      if (i >= need) { r.hidden = true; continue; }
      const e = view[first + i]; r.hidden = false;
      if (r._e === e && r._q === f.q) continue;
      r._e = e; r._q = f.q;
      const [t, l, s, x] = r.children;
      setText(t, clock(e.t)); setText(l, e.level); l.className = 'll lv-' + e.level; setText(s, e.source);
      if (f.q) replace(x, hl(e.text)); else setText(x, e.text);
    }
    const newer = view.length - len;
    jump.hidden = follow && !paused;
    setText(jump.querySelector('span'), newer > 0 ? `${newer.toLocaleString()} new` : 'Latest');
    setText(countEl, `${len.toLocaleString()} of ${logs.items.length.toLocaleString()} lines`);
    emptyEl.hidden = len > 0;
  });
  const emptyEl = h('div.empty.log-empty', icon('logs'), h('strong', 'No lines match'), h('p', 'Loosen the level or source filters, or clear the search.'));

  // ---------- recordings ----------
  const recList = h('ul.rec-list');
  ws.on('recordings', (all) => {
    const list = all.filter(r => (r.robot || String(r.file || '').split('_')[0]) === id);
    if (!list.length) { replace(recList, h('li.empty', icon('record'), h('strong', 'No recordings'), h('p', 'Record captures telemetry, commands and logs to a .jsonl file for replay and training.'))); return; }
    replace(recList, list.map(r => h('li.rec',
      h('div.rec-main', h('span.mono.rec-file', r.file), h('span.faint', [r.t ? timeAgo(r.t) : '', r.size_kb ? `${(r.size_kb / 1024).toFixed(1)} MB` : ''].filter(Boolean).join(' · '))),
      h('span.num.rec-dur', duration(r.duration_s || 0)))));
  }, { now: true });

  const root = h('div.view-inner.logs',
    h('div.view-head', h('div.titles', h('h1', 'Logs'), h('p.muted', `${name}, Studio and phone in one stream. Switch to All robots for every workspace.`)), countEl),
    h('div.logs-grid',
      h('section.card.log-card',
        h('div.log-toolbar', scopeSeg, levelSeg, srcSeg, h('div.search.log-search', icon('search'), search), h('span.grow'), pauseBtn, recBtn),
        h('div.log-head', h('span', 'Time'), h('span', 'Level'), h('span', 'Source'), h('span', 'Message')),
        h('div.log-wrap', scroller, emptyEl, jump)),
      h('section.card.rec-card', h('div.card-head', h('h2', 'Recordings'), h('span.sub', 'This robot')), h('div.card-body.scroll-y', recList))));
  return { el: root, title: 'Logs' };
}
