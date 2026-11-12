// Robots: the robots Studio knows, which one is in use, the virtual robot, and "Add a robot" for real hardware.
import { el, icon, setText, isArmed, kindWords } from '../util.js';

export function robotsScreen(app) {
  const list = el('div.rb-list');
  const addRow = el('button.row.is-action', { type: 'button', onclick: () => addRobot() }, icon('plus', 22),
    el('div.row-text', el('b', 'Add a robot'), el('small', 'Connect a real robot on your Wi-Fi')), icon('chevron', 18));
  const root = el('section', { 'aria-label': 'Robots' },
    el('div.scroll', el('h1.title', 'Robots'), list, el('h2.label', 'Real hardware'), addRow,
      el('p.note', 'The laptop running Studio is the bridge: the phone talks to Studio, and Studio talks to the robot.')));

  let key = '', pending = null;      // pending: what to do once Studio switched robot
  app.on('workspace_switch', (m) => {
    if (m.status === 'ok' && pending && pending.id === m.to) { const p = pending; pending = null; p.then(); }
    else if (m.status !== 'ok') pending = null;
  });
  function select(id, then) {
    if (app.desc?.id === id) { then?.(); return true; }
    if (isArmed(app.robot)) { app.toast('Stop the robot first, then switch'); return false; }
    pending = then ? { id, then } : null;
    app.send({ type: 'workspace', action: 'select', id });
    return true;
  }
  function useVirtual(id) {
    if (!select(id, () => app.send({ type: 'connect', target: 'sim' }))) return false;
    app.toast('Starting the virtual robot on the laptop'); return true;
  }

  function linkWords() {
    const l = app.link;
    if (!l || l.target === 'none') return { text: 'Not connected to a robot', tone: 'idle' };
    if (l.target === 'sim') return l.connected ? { text: 'Virtual, runs on the laptop', tone: 'ok' } : { text: app.sim?.error ? 'The virtual robot could not start' : 'Starting the virtual robot', tone: 'warn' };
    return l.connected ? { text: `Real robot on Wi-Fi${l.addr ? ` (${String(l.addr).split(':')[0]})` : ''}`, tone: 'ok' } : { text: 'Looking for the real robot', tone: 'warn' };
  }

  function build() {
    const ws = app.hello?.workspaces || [], active = app.desc?.id || app.hello?.active_workspace;
    const cards = [];
    const cur = ws.find(w => w.id === active);
    if (cur) {
      const st = el('span.rb-state'), dot = el('i.dot');
      const virt = el('button.btn', { type: 'button', 'data-act': 'virtual', onclick: () => useVirtual(cur.id) }, 'Use the virtual robot');
      const real = el('button.btn', { type: 'button', 'data-act': 'real', onclick: () => addRobot() }, 'Find the real robot');
      const drive = el('button.btn.primary', { type: 'button', 'data-act': 'drive', onclick: () => app.go('control') }, 'Drive it');
      const card = el('div.rb-card.is-active', { 'data-id': cur.id },
        el('div.rb-top', img(cur), el('div.rb-id', el('span.badge.on', 'In use'), el('b', cur.name), el('small', kindWords(cur.kind)), el('div.rb-link', dot, st))),
        el('div.rb-actions', drive, virt, real));
      card._paint = () => {
        const w = linkWords(); setText(st, w.text); dot.className = 'dot ' + w.tone;
        const onSim = app.link?.target === 'sim', linked = !!app.link?.connected;
        drive.hidden = !linked;
        virt.hidden = onSim || !cur.sim_available;
        setText(real, app.link?.target === 'real' ? 'Change connection' : 'Find the real robot');
      };
      cards.push(card);
    }
    const others = ws.filter(w => w.id !== active);
    if (others.length) cards.push(el('h2.label', 'Other robots'));
    for (const w of others) {
      cards.push(el('button.row.rb-row', { type: 'button', 'data-id': w.id, onclick: () => pick(w) }, img(w, true),
        el('div.row-text', el('b', w.name), el('small', kindWords(w.kind))), icon('chevron', 18)));
    }
    if (!ws.length) cards.push(el('p.note', app.connected ? 'Studio has no robots yet.' : 'Robots show here once Studio is found.'));
    list.replaceChildren(...cards);
  }
  function img(w, small) {
    const box = el('div.rb-img' + (small ? '.sm' : ''));
    if (w.render_url) { const i = el('img', { src: w.render_url, alt: '', loading: 'lazy', decoding: 'async' }); i.onerror = () => { i.remove(); box.append(icon('robots', small ? 24 : 40)); }; box.append(i); }
    else box.append(icon('robots', small ? 24 : 40));
    return box;
  }

  // ---- pick another robot: say what will happen, then switch
  function pick(w) {
    let close = null;
    const body = el('div.stack',
      el('p.lead', `Switch to ${w.name}? ${kindWords(w.kind)}.`),
      w.sim_available ? el('button.btn.primary', { type: 'button', 'data-act': 'pick-virtual', onclick: () => { if (useVirtual(w.id)) close(); } }, 'Use its virtual robot') : null,
      el('button.btn', { type: 'button', 'data-act': 'pick-real', onclick: () => { if (select(w.id, () => addRobot())) close(); } }, 'Connect the real one'),
      el('p.note', w.sim_available ? 'The virtual robot runs on the laptop. Good for trying things out with no hardware.' : 'This robot has no virtual version yet.'));
    close = app.sheet(w.name, body);
  }

  // ---- add a real robot: power, Wi-Fi, look for it
  function addRobot() {
    const name = app.desc?.name || 'your robot';
    let step = 0, found = null, scanning = false, askedReal = false, off = [], scanTimer = 0;
    const body = el('div.stack');
    const close = app.sheet('Add a robot', body, { onClose: () => { off.forEach(f => f()); clearTimeout(scanTimer); } });
    const dots = () => el('div.steps', [0, 1, 2].map(i => el('i' + (i === step ? '.on' : i < step ? '.done' : ''))));
    const addr = el('input.field', { type: 'text', inputmode: 'decimal', autocomplete: 'off', autocapitalize: 'off', spellcheck: 'false', placeholder: '192.168.1.42', 'aria-label': 'Robot address' });

    function scan() {
      scanning = true; found = null; render();
      app.send({ type: 'discover' });
      clearTimeout(scanTimer); scanTimer = setTimeout(() => { if (scanning) { scanning = false; found = found || []; render(); } }, 6000);
    }
    off.push(app.on('discovered', (m) => { scanning = false; clearTimeout(scanTimer); found = Array.isArray(m.robots) ? m.robots : []; render(); }));
    off.push(app.on('link', () => { if (step === 2) render(); }));
    function connectTo(r) {
      const go = () => { askedReal = true; app.send({ type: 'connect', target: 'real', ...(r?.addr ? { addr: r.addr } : {}) }); render(); };
      if (r?.robot && r.robot !== app.desc?.id) { if (!select(r.robot, go)) return; } else go();
    }
    function render() {
      const kids = [dots()];
      if (step === 0) kids.push(el('h3', '1. Switch it on'), el('p.lead', `Put ${name} on the floor and switch it on. Wait a few seconds until it has started.`),
        el('button.btn.primary', { type: 'button', 'data-act': 'next', onclick: () => { step = 1; render(); } }, 'It is on'));
      else if (step === 1) kids.push(el('h3', '2. Wi-Fi'),
        el('p.lead', 'A robot that has been set up joins your Wi-Fi by itself.'),
        el('p.lead', 'A new robot makes its own network, named like Flamy-A1B2. Connect the laptop to that network, and this phone too.'),
        el('div.btn-row', el('button.btn', { type: 'button', onclick: () => { step = 0; render(); } }, 'Back'),
          el('button.btn.primary', { type: 'button', 'data-act': 'next', onclick: () => { step = 2; render(); scan(); } }, 'Look for it')));
      else {
        const l = app.link, real = l?.target === 'real';
        kids.push(el('h3', '3. Find it'));
        if (real && l.connected) {
          kids.push(el('div.result.ok', icon('check', 22), el('div', el('b', `Connected to ${app.desc?.name || 'the robot'}`), el('small', l.addr ? `At ${String(l.addr).split(':')[0]}` : 'On Wi-Fi'))),
            el('button.btn.primary', { type: 'button', 'data-act': 'done', onclick: () => { close(); app.go('control'); } }, 'Drive it'));
        } else {
          if (scanning) kids.push(el('div.result', el('i.spin'), el('div', el('b', 'Studio is looking for robots'), el('small', 'This takes a few seconds.'))));
          else if (found && found.length) {
            kids.push(el('p.lead', found.length === 1 ? 'Found one robot.' : `Found ${found.length} robots.`));
            for (const r of found) {
              const ws = (app.hello?.workspaces || []).find(w => w.id === r.robot);
              kids.push(el('button.row.is-action', { type: 'button', 'data-act': 'found', onclick: () => connectTo(r) }, icon('wifi', 22),
                el('div.row-text', el('b', r.name || 'Robot'), el('small', `${ws ? ws.name + ', ' : ''}${String(r.addr || '').split(':')[0]}`)), icon('chevron', 18)));
            }
          } else if (found) kids.push(el('div.result.warn', el('div', el('b', 'No robot answered'),
            el('small', 'Check that it is switched on, and that the laptop is on the same Wi-Fi as the robot.'))));
          if (askedReal && real && !l.connected) kids.push(el('div.result', el('i.spin'), el('div', el('b', 'Waiting for the robot to answer'), el('small', 'Studio keeps trying. Nothing has answered yet.'))));
          kids.push(el('div.btn-row', el('button.btn', { type: 'button', onclick: () => { step = 1; render(); } }, 'Back'),
            el('button.btn' + (found && !found.length ? '.primary' : ''), { type: 'button', 'data-act': 'scan', disabled: scanning, onclick: scan }, 'Look again')),
            el('details.adv', el('summary', 'Advanced'),
              el('p.note', 'If you know the robot\'s address, type it here.'),
              el('div.btn-row', addr, el('button.btn', { type: 'button', 'data-act': 'addr', onclick: () => { const a = addr.value.trim(); if (!/^[\w.:-]{3,60}$/.test(a)) { app.toast('Type an address like 192.168.1.42'); return; } connectTo({ addr: a }); } }, 'Connect'))));
        }
      }
      const adv = body.querySelector('details.adv')?.open;
      body.replaceChildren(...kids);
      if (adv) { const d = body.querySelector('details.adv'); if (d) d.open = true; }
    }
    render();
  }

  function paint() {
    const ws = app.hello?.workspaces || [];
    const k = `${app.connected}|${app.desc?.id}|${ws.map(w => w.id + w.sim_available).join(',')}`;
    if (k !== key) { key = k; build(); }
    for (const c of list.children) c._paint?.();
  }
  return { el: root, paint };
}
