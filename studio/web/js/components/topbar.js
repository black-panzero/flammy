import { h, setText, replace, duration, storage } from '../ui.js';
import { icon, faceMark } from '../icons.js';
import { store } from '../store.js';
import { STATE_UI, PARAM_BY_NAME } from '../data/flamy.js';
import { send, sendEstop } from '../ws.js';
import { menu } from './menu.js';
import { robot, robotList, robotGlyph, cells, setActive } from '../robots.js';
import { isDemo } from '../ws.js';

export function batteryPct(mv, n = 3) {
  // Li-ion, n cells in series, rough open-circuit curve
  const v = mv / n / 1000;
  const pts = [[3.3, 0], [3.5, 5], [3.6, 12], [3.7, 35], [3.8, 55], [3.9, 70], [4.0, 82], [4.1, 92], [4.2, 100]];
  if (v <= pts[0][0]) return 0;
  for (let i = 1; i < pts.length; i++) if (v <= pts[i][0]) {
    const [a, pa] = pts[i - 1], [b, pb] = pts[i];
    return Math.round(pa + (pb - pa) * (v - a) / (b - a));
  }
  return 100;
}

function batteryGlyph(pct, tone) {
  const NS = 'http://www.w3.org/2000/svg';
  const s = document.createElementNS(NS, 'svg');
  s.setAttribute('viewBox', '0 0 24 14'); s.setAttribute('width', '24'); s.setAttribute('height', '14'); s.setAttribute('aria-hidden', 'true');
  const w = Math.max(1.5, 15 * pct / 100);
  const fill = tone === 'danger' ? 'var(--danger)' : tone === 'warn' ? 'var(--warn)' : 'currentColor';
  s.innerHTML = `<rect x="1" y="1.5" width="19" height="11" rx="3" fill="none" stroke="currentColor" stroke-opacity=".45" stroke-width="1.25"/><rect x="3" y="3.5" width="${w.toFixed(1)}" height="7" rx="1.5" fill="${fill}"/><path d="M22 5.5v3" stroke="currentColor" stroke-opacity=".45" stroke-width="1.5" stroke-linecap="round"/>`;
  return s;
}

export function topbar({ openPalette, cycleTheme }) {
  const idMeta = h('span.id-meta');
  const idName = h('span.id-name', 'Flamy');
  const idBtn = h('button.identity', { 'aria-haspopup': 'menu', 'aria-label': 'Robot and connection' },
    h('span.face-mark', faceMark()), h('span.id-text', idName, idMeta));

  // robot switcher: one segment per manifest, the sim swaps behind it
  const switcher = h('div.seg.robot-switch', { role: 'radiogroup', 'aria-label': 'Active robot' });
  function renderSwitcher() {
    const active = store.get('robotId');
    replace(switcher, robotList().map(r => {
      const off = r.sim_available === false;
      return h('button', {
        role: 'radio', 'aria-checked': String(r.id === active), 'aria-pressed': String(r.id === active), 'data-id': r.id,
        title: r.id === active ? `${r.name} is active` : off ? `Switch to ${r.name} (sim not ready: ${r.sim_error || 'unavailable'})` : `Switch to ${r.name}`,
        class: off ? 'is-unready' : null,
        onclick: () => { if (r.id !== store.get('robotId')) selectRobot(r.id); },
      }, robotGlyph(r.id), h('span', r.name));
    }));
  }
  function selectRobot(id) {
    storage.set('robot', id);
    if (!send({ type: 'robot', action: 'select', id }) || isDemo()) { setActive(id); return; }
    // live: the server stops the sim, swaps the robot and answers with a `robot` message
    switcher.querySelectorAll('button').forEach(b => b.classList.toggle('is-pending', b.dataset.id === id));
  }
  store.on('hello', renderSwitcher);
  store.on('robotId', (id) => { renderSwitcher(); setText(idName, robot(id)?.name || id); }, { now: true });

  const stateChip = h('span.chip', { role: 'status', 'aria-live': 'polite' }, h('span.dot'), h('span.label', '—'));
  const faultTag = h('span.tag.danger', { hidden: true });
  const batt = h('span.metric-inline', { title: 'Battery' });
  const phone = h('span.metric-inline', { title: 'Phone' });
  const rec = h('button.chip.tone-ember', { hidden: true, title: 'Stop recording', onclick: () => send({ type: 'record', on: false }) }, h('span.dot'), h('span.num', 'Rec 0:00'));

  const paletteBtn = h('button.btn.palette-btn', { onclick: openPalette, 'aria-label': 'Command palette' },
    icon('search'), h('span.grow', 'Search or run a command'), h('span.kbd', navigator.platform.includes('Mac') ? '⌘K' : 'Ctrl K'));
  const themeBtn = h('button.btn.btn-quiet.btn-icon', { onclick: cycleTheme, 'aria-label': 'Theme' });

  const armSw = h('button.switch', { role: 'switch', 'aria-checked': 'false', onclick: () => {
    const armed = armSw.getAttribute('aria-checked') === 'true';
    send({ type: 'arm', on: !armed });
  } }, h('span.track'), h('span.lbl', 'Arm'));

  const estop = h('button.estop', { 'aria-label': 'Emergency stop (Space)', onclick: () => fireEstop() },
    icon('octagon'), h('span.lbl', 'E-stop'), h('span.kbd', 'Space'));

  function fireEstop() {
    sendEstop();
    estop.classList.add('is-hit');
    setTimeout(() => estop.classList.remove('is-hit'), 140);
  }

  const el = h('header.topbar',
    idBtn,
    switcher,
    h('span.top-sep'),
    h('div.top-group', stateChip, faultTag),
    h('span.top-sep'),
    h('div.top-group', batt, phone),
    h('div.top-spacer'),
    rec,
    paletteBtn, themeBtn,
    h('span.top-sep'),
    armSw,
    estop,
  );

  // connection menu
  idBtn.addEventListener('click', () => {
    const link = store.get('link') || {};
    menu(idBtn, [
      { label: 'Connect to' },
      { icon: 'simulate', text: 'Simulated robot', desc: 'MuJoCo, UDP 127.0.0.1:4211', checked: link.target === 'sim', run: () => send({ type: 'connect', target: 'sim' }) },
      { icon: 'link', text: 'Real robot', desc: 'Wi-Fi UDP, broadcast discovery on :4210', checked: link.target === 'real' && link.transport === 'udp', run: () => send({ type: 'connect', target: 'real' }) },
      { icon: 'phone', text: 'Via phone', desc: store.get('phone')?.connected ? 'Phone owns the robot; Studio drives through it' : 'No phone connected', checked: link.transport === 'via_phone', disabled: true },
      '-',
      { icon: 'drive', text: 'Claim control', desc: 'Take drive ownership from the phone', run: () => send({ type: 'claim', force: true }) },
    ], { origin: 'top left' });
  });

  // ------- live bindings
  function renderLink() {
    const l = store.get('link') || {}, c = store.get('conn') || {};
    let target = l.target === 'sim' ? 'Sim' : l.target === 'real' ? 'Real' : 'Offline';
    const via = l.transport === 'via_phone' ? 'via phone' : l.transport === 'udp' ? 'UDP' : '';
    const kids = [h('span', [target, via].filter(Boolean).join(' · '))];
    if (l.connected && l.rtt_ms != null) kids.push(h('span', '·'), h('span.num', `${Number(l.rtt_ms).toFixed(1)} ms`));
    if (c.mode === 'reconnecting') replace(idMeta, h('span', 'Reconnecting to Studio…'));
    else if (c.mode === 'connecting') replace(idMeta, h('span', 'Connecting…'));
    else replace(idMeta, kids);
  }
  store.on('link', renderLink, { now: true });
  store.on('conn', renderLink, { now: true });

  store.on('robot', (s) => {
    const ui = STATE_UI[s.state_name] || { label: s.state_name, tone: '' };
    stateChip.className = 'chip' + (ui.tone ? ' tone-' + ui.tone : '');
    if (s.state_name === 'estop' || s.state_name === 'fallen') stateChip.className = 'chip tone-danger';
    setText(stateChip.querySelector('.label'), ui.label);
    const faults = (s.fault_names || []).filter(f => f !== 'tilt' || s.state_name !== 'fallen');
    faultTag.hidden = !faults.length;
    setText(faultTag, faults.map(f => f.replace('_', ' ')).join(', '));
    // battery
    const mv = s.vbat_mv || 0, pct = batteryPct(mv, cells());
    const low = store.get('params')?.vbat_low_mv ?? (PARAM_BY_NAME.vbat_low_mv.default * cells() / 3);
    const tone = mv && mv < low ? 'danger' : pct < 25 ? 'warn' : '';
    batt.className = 'metric-inline' + (tone ? ' tone-' + tone : '');
    replace(batt, batteryGlyph(pct, tone), h('span.num', `${(mv / 1000).toFixed(2)} V`), h('span.faint.num', `${pct}%`));
    // arm + estop
    const armed = !['idle', 'estop', 'boot', 'calibrating'].includes(s.state_name);
    armSw.setAttribute('aria-checked', String(armed));
    setText(armSw.querySelector('.lbl'), armed ? 'Armed' : 'Arm');
    estop.classList.toggle('is-latched', s.state_name === 'estop');
    setText(estop.querySelector('.lbl'), s.state_name === 'estop' ? 'Stopped' : 'E-stop');
  });

  store.on('phone', (p) => {
    phone.className = 'metric-inline' + (p?.connected ? '' : ' is-off');
    const brain = p?.brain_state && p.brain_state !== 'idle' ? p.brain_state[0].toUpperCase() + p.brain_state.slice(1) : 'Phone';
    replace(phone, icon(p?.connected ? 'phone' : 'phoneOff'), h('span', p?.connected ? brain : 'No phone'),
      p?.connected && p.battery != null ? h('span.faint.num', `${Math.round(p.battery * 100)}%`) : null);
  }, { now: true });

  store.on('recording', (r) => {
    rec.hidden = !r?.active;
    if (r?.active) setText(rec.querySelector('.num'), `Rec ${duration(r.duration_s || 0)}`);
  });

  store.on('theme', (t) => replace(themeBtn, icon(t === 'dark' ? 'moon' : t === 'light' ? 'sun' : 'auto')), { now: true });
  store.on('theme', (t) => themeBtn.setAttribute('title', `Theme: ${t === 'system' ? 'match system' : t}`), { now: true });

  return { el, fireEstop };
}
