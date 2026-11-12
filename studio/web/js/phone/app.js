// Flamy, the phone app (phone.html). Installed from Safari with Add to Home Screen. It talks to Studio on the
// laptop over the `/ui` WebSocket: pick a robot, drive it, give it a face, let it move on its own.
// Screens live in ./screens/; this file is the shell: connection, shared state, tabs, STOP, face mode.
import { createLink } from './link.js';
import { createFace } from './face_engine.js';
import { createSensors } from '../face_sensors.js';
import { THEME } from '../face/face_model.js';
import { el, icon, setText, read, write, robotStatus, battery, isArmed } from './util.js';
import { connectScreen } from './screens/connect.js';
import { robotsScreen } from './screens/robots.js';
import { controlScreen } from './screens/control.js';
import { faceScreen } from './screens/face.js';
import { autopilotScreen } from './screens/autopilot.js';
import { settingsScreen } from './screens/settings.js';

const TABS = [
  { id: 'robots', label: 'Robots', icon: 'robots', make: robotsScreen },
  { id: 'control', label: 'Control', icon: 'control', make: controlScreen },
  { id: 'face', label: 'Face', icon: 'face', make: faceScreen },
  { id: 'autopilot', label: 'Autopilot', icon: 'autopilot', make: autopilotScreen },
  { id: 'settings', label: 'Settings', icon: 'settings', make: settingsScreen },
];

const net = createLink();
const app = {
  net, send: net.send, on: net.on,
  hello: null, desc: null, link: null, sim: null, robot: null, robotAt: 0,
  tab: null, faceMode: false, wakeLock: null,
};
// `app.on` is the subscribe function; screens read `app.connected` for the link to Studio
Object.defineProperty(app, 'connected', { get: () => net.state.on });

// ---------------------------------------------------------------- shared pieces
const face = app.face = createFace({ send: net.send });
const sensors = app.sensors = createSensors({
  send: net.send,
  onChange: () => schedule(),
  onReact: (expr, ms) => { face.react(expr, ms); net.send({ type: 'face_react', expr, ms }); },
});

// keep the screen on (secure pages only)
app.keepAwake = async function keepAwake() {
  if (!('wakeLock' in navigator) || document.visibilityState !== 'visible' || app.wakeLock) return;
  try { const wl = await navigator.wakeLock.request('screen'); app.wakeLock = wl; wl.addEventListener('release', () => { if (app.wakeLock === wl) app.wakeLock = null; schedule(); }); schedule(); }
  catch { app.wakeLock = null; }
};
document.addEventListener('visibilitychange', () => { if (document.visibilityState === 'visible') app.keepAwake(); });

// sensors were on last time: iOS wants a tap before it hands them out again, so the first tap anywhere does that
function firstTap() {
  if (sensors.secure && sensors.wanted() && !sensors.state.on) sensors.enable();
  app.keepAwake();
}
document.addEventListener('pointerup', firstTap, { once: true, capture: true });

// ---------------------------------------------------------------- shell
const root = document.getElementById('app');
const nameEl = el('b.top-name', 'Flamy'), dot = el('i.dot'), statusEl = el('span.top-status-text'), battEl = el('span.top-batt');
const stopBtn = el('button.stop', { type: 'button', 'aria-label': 'Stop the robot now', onclick: () => app.stop() }, 'STOP');
const header = el('header.top', el('div.top-id', nameEl, el('div.top-status', dot, statusEl, battEl)), stopBtn);
const main = el('main.screens');
const nav = el('nav.tabs', { 'aria-label': 'Sections' });
const toastEl = el('div.toast', { role: 'status', hidden: true });
const sheetWrap = el('div.sheet-wrap', { hidden: true });
root.append(nav, header, main, toastEl, sheetWrap);

const screens = new Map(), tabBtns = new Map();
for (const t of TABS) {
  const b = el('button.tab', { type: 'button', 'data-tab': t.id, onclick: () => app.go(t.id) }, icon(t.icon, 26), el('span', t.label));
  tabBtns.set(t.id, b); nav.append(b);
}

app.go = function go(id, { keep = false } = {}) {
  if (!TABS.some(t => t.id === id)) id = 'control';
  if (app.tab === id && !keep) { screens.get(id)?.paint?.(); return; }
  screens.get(app.tab)?.hide?.();
  if (app.tab) screens.get(app.tab).el.hidden = true;
  app.tab = id; write('phone.tab', id);
  let s = screens.get(id);
  if (!s) {
    s = TABS.find(t => t.id === id).make(app);
    s.el.classList.add('screen'); s.el.dataset.screen = id;
    screens.set(id, s); main.append(s.el);
  }
  s.el.hidden = false;
  for (const [k, b] of tabBtns) { b.classList.toggle('is-on', k === id); if (k === id) b.setAttribute('aria-current', 'page'); else b.removeAttribute('aria-current'); }
  root.dataset.tab = id;
  if (location.hash !== '#' + id && !app.faceMode) history.replaceState(null, '', '#' + id);
  s.show?.(); s.paint?.();
  showing();
};
function showing() { net.setShowing(app.faceMode ? 'face' : connect.visible() ? 'connect' : app.tab || 'connect'); }

// ---- toast: one short line, replaces the one before
let toastTimer = 0;
app.toast = function toast(text, ms = 2600) {
  toastEl.textContent = text; toastEl.hidden = false; toastEl.classList.remove('is-in'); void toastEl.offsetWidth; toastEl.classList.add('is-in');
  clearTimeout(toastTimer); toastTimer = setTimeout(() => { toastEl.hidden = true; }, ms);
};

// ---- bottom sheet (one at a time). Returns close().
let sheetClose = null;
app.sheet = function sheet(title, body, { onClose } = {}) {
  sheetClose?.();
  const close = () => { if (sheetClose !== close) return; sheetClose = null; sheetWrap.hidden = true; sheetWrap.replaceChildren(); onClose?.(); };
  const panel = el('div.sheet', { role: 'dialog', 'aria-modal': 'true', 'aria-label': title },
    el('div.sheet-head', el('h2', title), el('button.icon-btn', { type: 'button', 'aria-label': 'Close', onclick: close }, icon('close', 22))),
    el('div.sheet-body', body));
  sheetWrap.replaceChildren(el('div.sheet-dim', { onclick: close }), panel);
  sheetWrap.hidden = false; sheetClose = close;
  return close;
};
document.addEventListener('keydown', (e) => { if (e.key === 'Escape') { if (app.faceMode) app.setFaceMode(false); else sheetClose?.(); } });

// ---- STOP: always there, always works
app.stop = function stop() {
  for (const fn of stopHooks) fn();
  net.send({ type: 'estop' }); net.send({ type: 'drive', v: 0, w: 0 });
  stopBtn.classList.remove('is-hit'); void stopBtn.offsetWidth; stopBtn.classList.add('is-hit');
  app.toast(app.connected ? 'Stopped' : 'Not connected to Studio');
};
const stopHooks = new Set();
app.onStop = (fn) => { stopHooks.add(fn); return () => stopHooks.delete(fn); };

// ---- face mode: the face full screen, for when the phone rides on the robot. Tap to come back.
const fmCanvas = el('canvas', { role: 'img', 'aria-label': 'Robot face. Tap to go back.' });
const fmHint = el('div.fm-hint', 'Tap to go back');
const fmLost = el('div.fm-lost', { hidden: true }, el('i.dot.warn'), el('span', 'Looking for Studio'));
const faceModeEl = el('div.facemode', { hidden: true, onclick: () => app.setFaceMode(false) }, fmCanvas, fmHint, fmLost);
document.body.append(faceModeEl);
let fmView = null, fmHintTimer = 0;
app.setFaceMode = function setFaceMode(on) {
  on = !!on; if (on === app.faceMode) return;
  app.faceMode = on; faceModeEl.hidden = !on; root.inert = on;
  document.documentElement.classList.toggle('in-facemode', on);
  if (on) {
    faceModeEl.style.background = THEME[face.st.theme].bg;
    fmView = fmView || face.attach(fmCanvas, { turn: true }); fmView.layout();
    fmHint.classList.remove('is-gone'); clearTimeout(fmHintTimer); fmHintTimer = setTimeout(() => fmHint.classList.add('is-gone'), 2600);
    history.replaceState(null, '', '#facemode');
    app.keepAwake();
  } else history.replaceState(null, '', '#' + (app.tab || 'face'));
  showing(); schedule();
};
face.onChange(() => { if (app.faceMode) faceModeEl.style.background = THEME[face.st.theme].bg; schedule(); });
addEventListener('resize', () => fmView?.layout());

// ---------------------------------------------------------------- Studio messages
net.on('conn', (on) => {
  if (!on) { app.robot = null; }
  connect.onConn(on); schedule(); if (on) showing();
});
net.on('hello', (m) => { app.hello = m; schedule(); });
net.on('workspace', (m) => { app.desc = m; app.robot = null; schedule(); });
net.on('link', (m) => { app.link = m; if (!m.connected) app.robot = null; schedule(); });
net.on('sim', (m) => { app.sim = m; schedule(); });
net.on('state', (m) => { app.robot = m; app.robotAt = performance.now(); schedule(); });
net.on('face', (m) => face.onFace(m));
net.on('face_look', (m) => face.onLook(m));
net.on('face_blink', () => face.onBlink());
net.on('face_react', (m) => face.react(m.expr, m.ms));
net.on('say', (m) => sensors.say(m.text));
net.on('workspace_switch', (m) => {
  if (m.status === 'refused') app.toast(/arm|disarm/i.test(m.reason || '') ? 'Stop the robot first, then switch' : (m.reason || 'Could not switch robot'), 3600);
  else if (m.status === 'confirm') app.toast('The laptop is busy training this robot. Switch from Studio.', 3600);
});
// a robot that stops answering: the last reading is old news
setInterval(() => { if (app.robot && performance.now() - app.robotAt > 2500) { app.robot = null; schedule(); } }, 1000);

// ---------------------------------------------------------------- painting (coalesced)
let pending = false;
function schedule() { if (pending) return; pending = true; requestAnimationFrame(paint); }
app.repaint = schedule;
function paint() {
  pending = false;
  const s = robotStatus(app), b = battery(app.robot);
  setText(nameEl, app.desc?.name || 'Flamy');
  setText(statusEl, s.text);
  dot.className = 'dot ' + s.tone;
  setText(battEl, b ? `${b.pct}%` : '');
  battEl.classList.toggle('is-low', !!b?.low);
  battEl.title = b ? `Battery ${b.volts.toFixed(1)} V` : '';
  stopBtn.classList.toggle('is-live', isArmed(app.robot));
  fmLost.hidden = app.connected;
  connect.paint();
  if (!app.faceMode) screens.get(app.tab)?.paint?.();
}

// ---------------------------------------------------------------- start
const connect = connectScreen(app, { onVisible: () => showing() });
root.append(connect.el);
app.showConnect = () => connect.open();

function route() {
  const h = location.hash.replace('#', '');
  if (h === 'facemode') { app.go(app.tab || 'face'); app.setFaceMode(true); return; }
  if (app.faceMode) app.setFaceMode(false);
  app.go(TABS.some(t => t.id === h) ? h : (read('phone.tab') || 'control'));
}
addEventListener('hashchange', route);
document.addEventListener('gesturestart', (e) => e.preventDefault());   // no pinch zoom: this is an app
route(); paint(); net.connect(); app.keepAwake();
window.__phone = app;     // for tests and the console
