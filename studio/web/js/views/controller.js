// Controller page: the PS4 controller's button map for this robot (one mapping per workspace).
// The screen itself is the portable padkit module (js/padkit); this page adds Studio's header, the "Send to robot"
// switch, a live readout of what the robot is being sent, and the reset.
import { h, setText, toast, sfmt, replace, clock } from '../ui.js';
import { icon } from '../icons.js';
import { store } from '../store.js';
import { padConfig } from '../padkit/index.js';
import { pad, padLive, setPadLive, padLinkRequest } from '../gamepad.js';
import { pageHead, human } from './common.js';

export function controllerView(ws) {
  const name = () => ws.desc()?.name || human(ws.id);
  const head = pageHead('Controller', '');

  // "Send to robot": off lets you try the buttons without the robot moving (the E-stop always works)
  const liveSw = h('button.switch', { type: 'button', role: 'switch', 'aria-checked': String(padLive()), 'aria-label': 'Send controller input to the robot',
    onclick: () => { setPadLive(!padLive()); toast(padLive() ? `Controller drives ${name()}` : 'Controller test mode: nothing is sent (E-stop still works)'); } },
  h('span.track'), h('span', 'Send to robot'));
  const offLive = store.on('padLive', (v) => liveSw.setAttribute('aria-checked', String(!!v)), { now: true });

  const reset = h('button.btn', { type: 'button', onclick: () => { pad.reset(); toast(`Default buttons for ${name()}`); } }, icon('reset'), h('span', 'Reset to defaults'));
  head.el.append(liveSw, reset);

  // what the drive loop is sending right now
  const vOut = h('span.num', '+0.00'), wOut = h('span.num', '+0.00'), src = h('span.tag', 'Idle');
  const readout = h('span.pk-readout', { title: 'What the drive loop is sending to the robot now' },
    h('span.faint', 'Sending'), vOut, h('span.unit', 'm/s'), wOut, h('span.unit', 'rad/s'), src);
  const offDrive = store.on('drive', (d) => {
    setText(vOut, sfmt(d.v, 2)); setText(wOut, sfmt(d.vy ? d.vy : d.w, 2));
    setText(src, d.source ? human(d.source) : 'Idle');
    src.className = 'tag' + (d.source === 'gamepad' ? ' ember' : '');
  }, { now: true });

  const conn = connectionBar();
  const screen = padConfig(pad, { headExtra: [readout], listTitle: 'Actions', describeConnection: chipText });
  const renderSub = () => {
    setText(head.sub, `PS4 controller for ${name()}. These settings belong to this robot and are saved with it; every other robot keeps its own.`);
    screen.setListSub(name());
  };
  ws.on('descRev', () => { renderSub(); screen.refresh(); });
  ws.on('hasAct', () => screen.refresh());
  const offRobot = store.on('robotId', () => screen.refresh());
  renderSub();

  const root = h('div.view-inner.controller', head.el, conn.el, screen.el);
  // pages are hidden, not destroyed, when another one shows: stop the screen's animation loop then
  let timer = 0;
  return {
    el: root,
    title: 'Controller',
    show() {
      renderSub(); screen.refresh(); screen.show();
      clearInterval(timer);
      timer = setInterval(() => { if (root.offsetParent === null) { screen.hide(); clearInterval(timer); } else conn.tick(); }, 500);
    },
    destroy() { screen.destroy(); conn.destroy(); offLive(); offDrive(); offRobot(); clearInterval(timer); },
  };
}

// ---------------------------------------------------------------- the controller's link (USB / Bluetooth)
// Studio decides whether the controller is really connected (perceptx_studio/pad_link.py), and when: since Studio
// started nothing connected ("Not connected yet"), connected (USB / Bluetooth, for how long), connection lost (when,
// why, after how long) or disconnected by you. Same idea as the robot's USB / Wi-Fi link.
const VIA = { usb: 'USB', bluetooth: 'Bluetooth' };
const ago = (t) => { const s = Math.max(0, Date.now() / 1000 - t); return s < 60 ? `${Math.round(s)} s` : s < 3600 ? `${Math.floor(s / 60)} min` : `${Math.floor(s / 3600)} h ${Math.floor((s % 3600) / 60)} min`; };
const lasted = (s) => (s == null ? '' : s < 60 ? `${Math.round(s)} s` : s < 3600 ? `${Math.round(s / 60)} min` : `${(s / 3600).toFixed(1)} h`);
const at = (t) => (t ? clock(t).slice(0, 5) : '');

function chipText(s) {
  const l = store.get('padStatus') || {};
  if (l.state === 'connected') return s.connected ? `Connected${l.transport ? ` · ${VIA[l.transport]}` : ''} · ${l.name || 'Controller'}` : `Connected${l.transport ? ` · ${VIA[l.transport]}` : ''} · press a button`;
  return { waiting: 'Not connected yet', connecting: 'Connecting…', lost: 'Connection lost', disconnected: 'Disconnected' }[l.state] || 'Not connected';
}

function describe(l) {
  const listen = l.listen !== false;
  const how = l.supported ? 'Plug the controller in with a USB cable, or press the PS button on a paired controller.'
    : 'Press any button on the controller.';
  switch (l.state) {
    case 'connected': {
      const bits = [`Since ${at(l.connected_at || l.since)} (${ago(l.connected_at || l.since)})`];
      if (l.battery) bits.push(`battery ${l.battery.percent} %${l.battery.charging ? ', charging' : ''}`);
      if (l.connections > 1) bits.push(`connection ${l.connections} since Studio started`);
      if (!l.browserSees) bits.push('press any button on it so this window can read it');
      return { tone: 'ok', title: `Connected over ${VIA[l.transport] || 'the browser'}${l.name ? ` · ${l.name}` : ''}`, sub: bits.join(' · ') + '.' };
    }
    case 'connecting':
      return { tone: 'busy', title: 'Connecting over Bluetooth…', sub: `${l.reason || ''}. If nothing happens, press the controller's PS button.` };
    case 'lost':
      return { tone: 'bad', title: 'Connection lost',
        sub: `${l.reason || 'It went away'} at ${at(l.since)} (${ago(l.since)} ago), after ${lasted(l.lost_after_s)} connected. `
          + (listen ? 'It reconnects by itself when it comes back.' : 'Press Connect to use it again.') };
    case 'disconnected':
      return { tone: 'off', title: 'Disconnected', sub: `You disconnected it at ${at(l.since)} (${ago(l.since)} ago). Press Connect to use it again.` };
    default:
      return { tone: 'off', title: 'Not connected yet',
        sub: `No controller has connected since Studio started at ${at(l.started)}. ${listen ? how : 'Press Connect.'}` };
  }
}

function connectionBar() {
  const dot = h('span.pad-link-dot'), title = h('strong'), sub = h('span.faint'), err = h('div.pad-link-err', { hidden: true });
  const btns = h('div.pad-link-btns');
  const listenSw = h('button.switch', { type: 'button', role: 'switch', 'aria-checked': 'true', title: 'Use a controller as soon as it is plugged in or wakes up',
    onclick: () => padLinkRequest('listen', { on: listenSw.getAttribute('aria-checked') !== 'true' }) }, h('span.track'), h('span', 'Auto-connect'));
  const el = h('div.card.pad-link', { role: 'status' }, dot, h('div.pad-link-text', title, sub, err), btns, listenSw);
  const btn = (label, ic, fn, cls = '') => h(`button.btn.btn-sm${cls}`, { type: 'button', onclick: fn }, icon(ic), h('span', label));

  let sig = '';
  function render() {
    const l = store.get('padStatus') || { state: 'waiting', started: Date.now() / 1000 };
    const d = describe(l);
    el.dataset.tone = d.tone;
    setText(title, d.title); setText(sub, d.sub);
    err.hidden = !l.error; setText(err, l.error || '');
    listenSw.hidden = !l.supported;
    listenSw.setAttribute('aria-checked', String(l.listen !== false));
    const bt = l.bluetooth || {}, paired = bt.paired || [], busy = !!l.busy || l.state === 'connecting';
    const s2 = JSON.stringify([l.supported, l.state, l.transport, busy, l.usb, bt, l.pairing]);
    if (s2 === sig) return;
    sig = s2;
    const kids = [];
    if (!l.supported) { replace(btns); return; }
    if (l.pairing) {
      kids.push(h('span.faint', l.pairing.text), btn('Cancel', 'x', () => padLinkRequest('pair_cancel'), '.btn-quiet'));
    } else {
      const onUsb = l.state === 'connected' && l.transport === 'usb', onBt = l.state === 'connected' && l.transport === 'bluetooth';
      if (!onUsb) {
        const b = btn(l.usb?.length ? `Connect USB · ${l.usb[0].name}` : 'Connect USB', 'usb', () => padLinkRequest('connect', { transport: 'usb' }));
        b.disabled = busy; if (!l.usb?.length) b.title = 'No controller on a USB cable right now';
        kids.push(b);
      }
      if (bt.available && !onBt) {
        for (const p of paired.slice(0, 3)) {
          const b = btn(`Connect ${p.name}`, 'bluetooth', () => padLinkRequest('connect', { transport: 'bluetooth', mac: p.mac }));
          b.disabled = busy; b.title = `Paired over Bluetooth (${p.mac})`;
          kids.push(b);
        }
        const pb = btn(paired.length ? 'Pair another' : 'Pair over Bluetooth', 'plus', () => {
          toast('Hold Share and PS together until the light bar flashes fast');
          padLinkRequest('pair');
        }, '.btn-quiet');
        pb.disabled = busy || bt.powered === false;
        if (bt.powered === false) pb.title = 'Bluetooth is off on this laptop';
        kids.push(pb);
      }
      if (l.state === 'connected' || l.state === 'connecting') kids.push(btn('Disconnect', 'x', () => padLinkRequest('disconnect'), '.btn-danger-quiet'));
    }
    replace(btns, ...kids);
  }
  const off = store.on('padStatus', render, { now: true });
  return { el, tick: render, destroy: off };
}
