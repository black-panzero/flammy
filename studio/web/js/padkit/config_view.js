// padkit configuration screen: the controller's front view with a labelled leader line to every control, and
// the list of actions. Three ways to change a binding, as in a game's controls menu:
//   1. drag a label (on the picture or in the list) onto another control: the two swap
//   2. pick an action, then press the button on the real controller (sticks: push the way that means "+")
//   3. pick an action, then click a control on the picture (or the other way round)
// Esc cancels, Delete / Backspace unbinds the picked action. Everything else is the engine's (engine.js).
import { dragDrop } from './drag.js';

const NS = 'http://www.w3.org/2000/svg';

function h(sel, attrs, ...kids) {
  if (attrs == null || typeof attrs !== 'object' || attrs instanceof Node || Array.isArray(attrs)) { if (attrs != null) kids.unshift(attrs); attrs = {}; }
  const [tag, ...cls] = sel.split('.');
  const el = document.createElement(tag || 'div');
  if (cls.length) el.className = cls.join(' ');
  for (const [k, v] of Object.entries(attrs)) {
    if (v == null || v === false) continue;
    if (k.startsWith('on') && typeof v === 'function') el.addEventListener(k.slice(2), v);
    else el.setAttribute(k, v === true ? '' : v);
  }
  for (const k of kids.flat(Infinity)) if (k != null && k !== false) el.append(k instanceof Node ? k : document.createTextNode(String(k)));
  return el;
}
const setText = (el, s) => { if (el.textContent !== s) el.textContent = s; };

let cssLoaded = false;
function ensureCss() {
  if (cssLoaded || typeof document === 'undefined') return;
  cssLoaded = true;
  if (document.querySelector('link[data-padkit]')) return;
  document.head.append(h('link', { rel: 'stylesheet', href: new URL('./padkit.css', import.meta.url).href, 'data-padkit': '' }));
}

/**
 * @param pad   an engine from createPad()
 * @param opts  { headExtra?: Node[]   (right side of the picture card's head)
 *               listTitle?, listSub?: string
 *               selfPoll?: bool       (poll the pad from the view's animation loop; leave off when the host polls)
 *               describeConnection?(state) -> string }
 * @returns { el, show(), hide(), refresh(), destroy() }
 */
export function padConfig(pad, opts = {}) {
  ensureCss();
  const L = pad.layout, [X0, Y0, VW, VH] = L.viewBox.length === 4 ? L.viewBox : [0, 0, ...L.viewBox];
  let sel = null;   // { type: 'action' | 'control', id }
  let note = '', noteTimer = 0;

  // ---------------------------------------------------------------- picture
  const svg = document.createElementNS(NS, 'svg');
  svg.setAttribute('viewBox', `${X0} ${Y0} ${VW} ${VH}`);
  svg.setAttribute('class', 'pk-svg');
  svg.setAttribute('aria-hidden', 'true');
  const leaders = L.controls.map(c => {
    const [ax, ay] = c.anchor, [cx, cy] = c.callout;
    const d = c.side === 'left' ? `M ${cx + 10} ${cy} H ${L.knee.left} L ${ax} ${ay}`
      : c.side === 'right' ? `M ${cx - 10} ${cy} H ${L.knee.right} L ${ax} ${ay}`
      : c.side === 'top' ? `M ${cx} ${cy + 16} L ${cx} ${cy + 40} L ${ax} ${ay}`
      : `M ${cx} ${cy - 16} L ${ax} ${ay}`;
    return `<g class="pk-leader" data-ctl="${c.id}"><path d="${d}"/><circle cx="${ax}" cy="${ay}" r="4"/></g>`;
  }).join('');
  svg.innerHTML = `<g class="pk-drawing">${L.svg()}</g><g class="pk-leaders">${leaders}</g>`;
  const keyEls = new Map();
  svg.querySelectorAll('[data-ctl]').forEach(el => { const k = el.dataset.ctl; if (!keyEls.has(k)) keyEls.set(k, []); keyEls.get(k).push(el); });
  const caps = new Map([...svg.querySelectorAll('.pk-cap')].map(el => [el.dataset.cap, el]));

  const callouts = new Map();
  const calloutLayer = h('div.pk-callouts');
  for (const c of L.controls) {
    const name = h('span.pk-callout-action');
    const b = h('button.pk-callout', { type: 'button', 'data-ctl': c.id, 'data-side': c.side, 'data-drop': '', title: c.label,
      style: `left:${((c.callout[0] - X0) / VW) * 100}%;top:${((c.callout[1] - Y0) / VH) * 100}%`,
      onclick: () => pickControl(c.id) },
      h('span.pk-glyph-badge', c.glyph), name);
    const hover = (on) => (keyEls.get(c.id) || []).forEach(el => el.classList.toggle('pk-hover', on));
    b.addEventListener('pointerenter', () => hover(true));
    b.addEventListener('pointerleave', () => hover(false));
    callouts.set(c.id, { el: b, name });
    calloutLayer.append(b);
  }
  const listen = h('div.pk-listen', { hidden: true, role: 'status', 'aria-live': 'polite' });
  const stage = h('div.pk-stage', { style: `aspect-ratio:${VW}/${VH};--ar:${VW / VH}` }, svg, calloutLayer);
  const stageWrap = h('div.pk-stage-wrap', stage);

  const connDot = h('span.pk-dot'), connText = h('span');
  const conn = h('span.pk-chip', connDot, connText);
  const mapWarn = h('span.pk-tag.pk-warn', { hidden: true, title: 'This browser does not report the standard layout for this controller, so the picture may not match the buttons. Binding by pressing still works. Chrome or Edge report the standard layout.' }, 'Non-standard mapping');

  const lastFired = h('span.pk-last');
  const dzOut = h('span.pk-num');
  const dz = h('input.pk-range', { type: 'range', min: '0', max: '0.4', step: '0.01', 'aria-label': 'Stick dead zone',
    oninput: () => { pad.setDeadzone(Number(dz.value)); } });
  const hints = h('p.pk-hints',
    h('span', h('b', 'Drag'), ' a label onto a button to swap'),
    h('span', h('b', 'Pick'), ' an action, then press its button'),
    h('span', h('kbd', 'Esc'), ' cancel  ', h('kbd', 'Del'), ' unbind'));
  const stageCard = h('section.pk-card.pk-stage-card', { 'aria-label': `${L.name} button map` },
    h('div.pk-head', h('h2', L.name), conn, mapWarn, h('span.pk-grow'), ...(opts.headExtra || [])),
    stageWrap,
    h('div.pk-foot', hints, listen, h('span.pk-grow'), lastFired,
      h('label.pk-dz', h('span', 'Dead zone'), dz, dzOut)));

  // ---------------------------------------------------------------- action list
  const rows = new Map();
  const list = h('div.pk-list', { role: 'list' });
  const listSub = h('span.pk-sub', opts.listSub || '');
  const listCard = h('section.pk-card.pk-list-card', { 'aria-label': 'Actions' },
    h('div.pk-head', h('h2', opts.listTitle || 'Actions'), listSub), list);

  function buildList() {
    list.replaceChildren();
    rows.clear();
    let group = null;
    for (const a of pad.actions) {
      if ((a.group || '') !== group) { group = a.group || ''; if (group) list.append(h('div.pk-group', group)); }
      const glyph = h('span.pk-glyph-badge'), bindName = h('span.pk-bind-name');
      const bind = h('button.pk-bind', { type: 'button', 'data-drag': '', 'aria-label': `${a.label}: change button`, onclick: (e) => { e.stopPropagation(); pickAction(a.id); } }, glyph, bindName);
      const meter = a.kind === 'axis' ? h('span.pk-meter', h('i')) : null;
      const inv = a.kind === 'axis' ? h('button.pk-icon-btn', { type: 'button', title: 'Invert this axis', 'aria-label': `Invert ${a.label}`,
        onclick: (e) => { e.stopPropagation(); pad.setInvert(a.id, !pad.inverted(a.id)); } }, '⇅') : null;
      const clr = h('button.pk-icon-btn', { type: 'button', title: 'Unbind', 'aria-label': `Unbind ${a.label}`, onclick: (e) => { e.stopPropagation(); pad.clear(a.id); flash(a.id); } }, '×');
      const sub = h('span.pk-row-hint', a.hint || '');
      const row = h('div.pk-row', { role: 'listitem', 'data-action': a.id, 'data-drop': '', tabindex: '0', onclick: () => pickAction(a.id),
        onkeydown: (e) => { if (e.key === 'Enter') { e.preventDefault(); pickAction(a.id); } } },   // Space stays the host's (E-stop in Studio)
        h('span.pk-row-main', h('span.pk-row-label', a.label, a.critical ? h('span.pk-tag.pk-danger', 'Safety') : null), sub),
        meter || h('span'), bind, inv || h('span.pk-icon-spacer'), clr);
      rows.set(a.id, { row, glyph, bindName, meter, inv, sub, bind });
      list.append(row);
    }
  }

  // ---------------------------------------------------------------- render
  function render() {
    for (const c of L.controls) {
      const { el, name } = callouts.get(c.id);
      const aid = pad.actionOf(c.id), a = aid && pad.action(aid);
      const off = a && a.available && a.available() === false;
      setText(name, a ? a.label : '—');
      el.classList.toggle('pk-empty', !a);
      el.classList.toggle('pk-unavail', !!off);
      el.toggleAttribute('data-drag', !!a);
      el.setAttribute('aria-label', `${c.label}: ${a ? a.label : 'unassigned'}`);
      el.classList.toggle('pk-sel', sel?.type === 'control' && sel.id === c.id);
      el.classList.toggle('pk-target', !!(sel?.type === 'action' && pad.compatible(sel.id, c.id)));
      el.classList.toggle('pk-bound-sel', !!(sel?.type === 'action' && pad.controlOf(sel.id) === c.id));
      const hl = (sel?.type === 'control' && sel.id === c.id) || (sel?.type === 'action' && pad.controlOf(sel.id) === c.id);
      for (const k of keyEls.get(c.id) || []) k.classList.toggle('pk-hl', hl);
    }
    for (const a of pad.actions) {
      const r = rows.get(a.id); if (!r) continue;
      const cid = pad.controlOf(a.id), c = cid && pad.control(cid);
      const off = a.available && a.available() === false;
      setText(r.glyph, c ? c.glyph : '');
      r.glyph.hidden = !c;
      setText(r.bindName, pad.capturing === a.id ? 'Press a button…' : c ? c.label : 'Unassigned');
      r.bind.classList.toggle('pk-empty', !c);
      r.row.classList.toggle('pk-unavail', !!off);
      setText(r.sub, off ? 'Not on this robot' : a.hint || '');
      r.row.classList.toggle('pk-sel', sel?.type === 'action' && sel.id === a.id);
      r.row.classList.toggle('pk-listening', pad.capturing === a.id);
      r.row.classList.toggle('pk-target', !!(sel?.type === 'control' && pad.compatible(a.id, sel.id)));
      if (r.inv) r.inv.setAttribute('aria-pressed', String(pad.inverted(a.id)));
    }
    stage.classList.toggle('pk-picking', !!sel);
    const dzv = pad.deadzone;
    if (document.activeElement !== dz) dz.value = String(dzv);
    setText(dzOut, `${Math.round(dzv * 100)}%`);
    const capA = pad.capturing && pad.action(pad.capturing);
    if (capA) {
      listen.replaceChildren(h('span.pk-pulse'), h('span', capA.kind === 'axis'
        ? `Push a stick${capA.positive ? ` towards “${capA.positive}”` : ''} or squeeze a trigger for “${capA.label}”`
        : `Press a button on the controller for “${capA.label}”`), h('span.pk-faint', ' · or click one on the picture · Esc cancels'));
    } else if (sel?.type === 'control') {
      listen.replaceChildren(h('span', `${pad.control(sel.id).label}: pick an action on the right`), h('span.pk-faint', ' · Esc cancels'));
    } else if (note) listen.replaceChildren(h('span', note));
    listen.hidden = !capA && sel?.type !== 'control' && !note;
    hints.hidden = !listen.hidden;
  }

  function say(text) {
    note = text; clearTimeout(noteTimer);
    noteTimer = setTimeout(() => { note = ''; render(); }, 3200);
  }
  function flash(...ids) {
    for (const id of ids) {
      const el = rows.get(id)?.row || callouts.get(id)?.el;
      if (!el) continue;
      el.classList.remove('pk-flash'); void el.offsetWidth; el.classList.add('pk-flash');
    }
  }
  function applied(r) {
    if (!r) return;
    const a = pad.action(r.action), c = pad.control(r.control);
    let t = `${c.label} → ${a.label}`;
    if (r.swapped) { const o = pad.action(r.swapped); t += r.swappedTo ? ` · ${o.label} moved to ${pad.control(r.swappedTo).label}` : ` · ${o.label} is now unassigned`; }
    say(t);
    flash(r.action, r.control, r.swapped, r.swappedTo);
  }

  // ---------------------------------------------------------------- picking
  function setSel(next) {
    sel = next;
    if (sel?.type === 'action') pad.capture(sel.id, (r) => { sel = null; applied(r); render(); });
    else pad.cancelCapture();
    render();
  }
  function pickAction(id) {
    if (sel?.type === 'control' && pad.compatible(id, sel.id)) { const r = pad.assign(id, sel.id); setSel(null); applied(r); return; }
    if (sel?.type === 'action' && sel.id === id) { setSel(null); return; }
    setSel({ type: 'action', id });
  }
  function pickControl(id) {
    if (sel?.type === 'action') {
      if (pad.compatible(sel.id, id)) { const r = pad.assign(sel.id, id); setSel(null); applied(r); }
      else say(`${pad.control(id).label} cannot drive “${pad.action(sel.id).label}”`);
      return;
    }
    if (sel?.type === 'control' && sel.id === id) { setSel(null); return; }
    setSel({ type: 'control', id });
  }

  const onKey = (e) => {
    if (root.offsetParent === null) return;
    if (e.key === 'Escape' && sel) { e.preventDefault(); setSel(null); }
    else if ((e.key === 'Delete' || e.key === 'Backspace') && sel?.type === 'action' && !/INPUT|TEXTAREA/.test(e.target?.tagName)) {
      e.preventDefault(); const id = sel.id; setSel(null); pad.clear(id); flash(id); say(`${pad.action(id).label} unassigned`);
    }
  };
  addEventListener('keydown', onKey);
  const onDocClick = (e) => { if (sel && !root.contains(e.target)) setSel(null); };
  addEventListener('pointerdown', onDocClick);

  // ---------------------------------------------------------------- drag and drop
  const root = h('div.pk', stageCard, listCard);
  const dd = dragDrop(root, {
    source: (el) => {
      if (el.classList.contains('pk-callout')) { const a = pad.actionOf(el.dataset.ctl); return a ? { action: a, from: el.dataset.ctl } : null; }
      const row = el.closest('[data-action]');
      return row ? { action: row.dataset.action, from: pad.controlOf(row.dataset.action) } : null;
    },
    target: (el) => el.dataset.ctl ? { control: el.dataset.ctl } : el.dataset.action ? { action: el.dataset.action } : null,
    accept: (s, d) => {
      if (!d) return false;
      if (d.control) return d.control !== s.from && pad.compatible(s.action, d.control);
      if (d.action === s.action) return false;
      // onto another action: they trade places
      const other = pad.controlOf(d.action);
      return other ? pad.compatible(s.action, other) && (!s.from || pad.compatible(d.action, s.from)) : !!s.from && pad.compatible(d.action, s.from);
    },
    drop: (s, d) => {
      if (sel) setSel(null);
      applied(d.control ? pad.assign(s.action, d.control) : pad.swapActions(s.action, d.action));
      render();
    },
    ghost: (s) => {
      const a = pad.action(s.action), c = s.from && pad.control(s.from);
      return h('div', c ? h('span.pk-glyph-badge', c.glyph) : null, h('span', a.label));
    },
  });

  // ---------------------------------------------------------------- live
  let raf = 0, shown = false;
  const offs = [
    pad.on('change', () => render()),
    pad.on('capture', () => render()),
    pad.on('action', ({ action, control }) => {
      setText(lastFired, `${pad.control(control).label} → ${pad.action(action).label}`);
      lastFired.classList.remove('pk-fire'); void lastFired.offsetWidth; lastFired.classList.add('pk-fire');
    }),
    pad.on('connect', () => renderConn()),
  ];
  function renderConn() {
    const s = pad.state;
    conn.classList.toggle('pk-ok', !!s.connected);
    setText(connText, opts.describeConnection ? opts.describeConnection(s) : s.connected ? `Connected · ${(s.id || '').split('(')[0].trim() || 'Gamepad'}` : 'Not connected · press any button on the controller');
    mapWarn.hidden = !s.connected || s.mapping === 'standard';
  }

  function tick() {
    raf = requestAnimationFrame(tick);
    if (opts.selfPoll) pad.poll();
    const s = pad.state;
    renderConn();
    for (const c of L.controls) {
      const v = s.connected ? s.value[c.id] : 0, on = s.connected && s.pressed[c.id];
      for (const el of keyEls.get(c.id) || []) {
        el.classList.toggle('pk-on', !!on);
        if (c.type === 'trigger') el.style.setProperty('--v', String(Math.max(0, Math.min(1, v || 0))));
      }
      const live = c.type === 'axis' ? Math.abs(v || 0) > 0.25 : !!on;
      callouts.get(c.id).el.classList.toggle('pk-live', live);
    }
    for (const st of L.sticks || []) {
      const cap = caps.get(st.cap); if (!cap) continue;
      const x = s.connected ? s.value[st.x] || 0 : 0, y = s.connected ? s.value[st.y] || 0 : 0;
      cap.setAttribute('transform', `translate(${(x * L.travel).toFixed(1)} ${(y * L.travel).toFixed(1)})`);
    }
    for (const a of pad.actions) {
      const r = rows.get(a.id); if (!r) continue;
      if (r.meter) {
        const v = pad.axis(a.id);
        r.meter.firstChild.style.transform = `scaleX(${Math.abs(v).toFixed(3)})`;
        r.meter.classList.toggle('pk-neg', v < 0);
        r.row.classList.toggle('pk-live', Math.abs(v) > 0.05);
      } else r.row.classList.toggle('pk-live', pad.held(a.id));
    }
  }

  buildList();
  render();
  renderConn();
  return {
    el: root,
    show() { if (shown) return; shown = true; render(); raf = requestAnimationFrame(tick); },
    hide() { shown = false; cancelAnimationFrame(raf); if (sel) setSel(null); },
    refresh() { if (rows.size !== pad.actions.length || pad.actions.some(a => !rows.has(a.id))) buildList(); render(); },
    setListSub(t) { setText(listSub, t); },
    destroy() { this.hide(); dd.destroy(); offs.forEach(f => f()); removeEventListener('keydown', onKey); removeEventListener('pointerdown', onDocClick); clearTimeout(noteTimer); },
  };
}
