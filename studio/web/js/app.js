import { h, replace, storage, toast } from './ui.js';
import { icon } from './icons.js';
import { store } from './store.js';
import { handle, resetTrail } from './model.js';
import { start, send, sendEstop, retryLive, WS_URL, isDemo } from './ws.js';
import { refreshTheme } from './frame.js';
import { installKeyboard } from './keyboard.js';
import { setPreset, PRESETS, releaseAll } from './drive.js';
import { topbar } from './components/topbar.js';
import { createPalette } from './components/palette.js';
import { liveView } from './views/live.js';
import { tuneView } from './views/tune.js';
import { missionsView } from './views/missions.js';
import { simulateView } from './views/simulate.js';
import { builderView } from './views/builder.js';
import { robot, robotList, balances, isHolonomic } from './robots.js';
import { GAITS } from './data/crab.js';
import { TERRAINS } from './data/rover.js';
import { logsView } from './views/logs.js';

const qs = new URLSearchParams(location.search);

// ---------------------------------------------------------------- errors (visible in demo / ?debug=1)
const errors = [];
function showError(msg) {
  console.error(msg);
  if (!(qs.get('demo') === '1' || qs.get('debug') === '1' || store.get('conn')?.mode === 'demo')) return;
  errors.push(String(msg).slice(0, 300));
  let el = document.querySelector('.err-overlay');
  if (!el) { el = h('div.err-overlay', { role: 'alert' }); document.body.append(el); }
  el.textContent = errors.slice(-4).join('\n');
}
addEventListener('error', (e) => showError(`${e.message} @ ${(e.filename || '').split('/').pop()}:${e.lineno}`));
addEventListener('unhandledrejection', (e) => showError(`unhandled: ${e.reason?.stack || e.reason}`));

// ---------------------------------------------------------------- theme
const mq = matchMedia('(prefers-color-scheme: dark)');
function applyTheme(t) {
  const root = document.documentElement;
  if (t === 'light' || t === 'dark') root.dataset.theme = t; else delete root.dataset.theme;
  root.dataset.themeResolved = t === 'system' ? (mq.matches ? 'dark' : 'light') : t;
  refreshTheme();
  store.set('theme', t);
}
applyTheme(qs.get('theme') || storage.get('theme', 'system'));
mq.addEventListener('change', () => applyTheme(store.get('theme')));
function cycleTheme() {
  const order = ['system', 'light', 'dark'];
  const t = order[(order.indexOf(store.get('theme')) + 1) % 3];
  storage.set('theme', t); applyTheme(t);
  toast(t === 'system' ? 'Theme matches the system' : `${t[0].toUpperCase() + t.slice(1)} theme`);
}

// ---------------------------------------------------------------- views
const VIEWS = [
  { id: 'live', name: 'Live', icon: 'live', make: liveView },
  { id: 'tune', name: 'Tune', icon: 'tune', make: tuneView },
  { id: 'missions', name: 'Missions', icon: 'missions', make: missionsView },
  { id: 'simulate', name: 'Simulate & Train', icon: 'simulate', make: simulateView },
  { id: 'builder', name: 'Builder', icon: 'builder', make: builderView },
  { id: 'logs', name: 'Logs', icon: 'logs', make: logsView },
];

const main = h('main.main#main', { tabindex: '-1' });
const built = {};
const railLinks = VIEWS.map((v, i) => h('a', { href: '#/' + v.id, 'data-id': v.id }, icon(v.icon), h('span.rail-label', v.name), h('span.rail-key', String(i + 1))));
const railFoot = h('div.rail-foot');
const rail = h('nav.rail', { 'aria-label': 'Sections' }, railLinks, railFoot);

let current = null;
function go(id) {
  if (!VIEWS.find(v => v.id === id)) id = 'live';
  if (location.hash !== '#/' + id) { location.hash = '#/' + id; return; }
  show(id);
}
function show(id) {
  if (current === id) return;
  for (const v of VIEWS) {
    if (v.id === id && !built[id]) {
      const view = v.make();
      built[id] = h('section.view', { 'data-view': id, 'aria-label': v.name }, view.el);
      built[id]._view = view;
      main.append(built[id]);
    }
    if (built[v.id]) built[v.id].hidden = v.id !== id;
  }
  railLinks.forEach(a => { if (a.dataset.id === id) a.setAttribute('aria-current', 'page'); else a.removeAttribute('aria-current'); });
  if (current) releaseAll();
  current = id;
  setTitle();
  main.scrollTop = 0;
}
function setTitle() {
  if (current) document.title = `${VIEWS.find(v => v.id === current).name} · ${robot()?.name || 'Flamy'} · Perceptx Studio`;
}
store.on('robotId', setTitle);
addEventListener('hashchange', () => show((location.hash.match(/^#\/([\w-]+)/) || [])[1] || 'live'));

// ---------------------------------------------------------------- shell
const palette = createPalette(commands);
const top = topbar({ openPalette: () => palette.open(), cycleTheme });
const bannerSlot = h('div.banner-slot');
document.body.append(h('div.app', top.el, bannerSlot, rail, main));

store.on('conn', (c) => {
  if (c.mode === 'demo') {
    replace(bannerSlot, h('div.banner', { role: 'status' }, icon('info'),
      h('span', h('strong', 'Demo mode. '), c.demoReason === 'forced' ? 'Showing simulated robots in the browser.' : `No Studio server at ${WS_URL}. Showing simulated robots in the browser.`),
      h('span.grow'), h('button.btn.btn-sm', { onclick: retryLive }, 'Connect to Studio')));
  } else if (c.mode === 'reconnecting') {
    replace(bannerSlot, h('div.banner', { role: 'status' }, icon('link'), h('span', h('strong', 'Connection lost. '), `Reconnecting to ${WS_URL}…`)));
  } else replace(bannerSlot);
  replace(railFoot, h('span.rail-foot-text', c.mode === 'demo' ? 'Demo · in-browser sim' : c.mode === 'live' ? 'Studio connected' : 'Connecting…'));
}, { now: true });
store.on('hello', (m) => replace(railFoot, h('span.rail-foot-text', `Studio ${m.studio_version || ''}`)));

// ---------------------------------------------------------------- commands
function commands() {
  const armed = !['idle', 'estop', 'boot'].includes(store.get('robot')?.state_name);
  const rec = store.get('recording')?.active;
  let o = 0;
  const c = (group, title, ic, run, extra = {}) => ({ group, title, icon: ic, run, order: o++, ...extra });
  return [
    c('Robot', 'E-stop', 'octagon', () => sendEstop(), { hint: 'Space' }),
    c('Robot', armed ? 'Disarm' : 'Arm', 'arm', () => send({ type: 'arm', on: !armed })),
    c('Robot', rec ? 'Stop recording' : 'Record', 'record', () => send({ type: 'record', on: !rec })),
    c('Robot', 'Connect sim', 'simulate', () => send({ type: 'connect', target: 'sim' }), { keywords: 'simulated robot mujoco' }),
    c('Robot', 'Connect real robot', 'link', () => send({ type: 'connect', target: 'real' }), { keywords: 'udp discovery hardware' }),
    c('Robot', 'Claim control', 'drive', () => send({ type: 'claim', force: true }), { keywords: 'owner' }),
    ...robotList().filter(r => r.id !== store.get('robotId')).map(r => c('Robot', `Switch to ${r.name}`, 'link', () => {
      document.querySelector(`.robot-switch button[data-id="${r.id}"]`)?.click();
    }, { keywords: `robot select ${r.kind || ''}` })),
    ...(balances() ? [
      c('Robot', 'Mode: Balance', 'target', () => send({ type: 'mode', mode: 'balance' })),
      c('Robot', 'Mode: Wheels test (on a stand)', 'drive', () => send({ type: 'mode', mode: 'wheels_test' })),
      c('Robot', 'Calibrate IMU', 'target', () => send({ type: 'mode', mode: 'calibrate_imu' })),
    ] : []),
    ...(store.get('robotId') === 'rover' ? TERRAINS.map(([t, l]) => c('Simulate', `Terrain: ${l}`, 'wave', () => send({ type: 'sim', action: 'terrain', name: t }), { keywords: 'ground sim' })) : []),
    ...(isHolonomic() ? GAITS.map(([g, l], i) => c('Robot', `Gait: ${l}`, 'wave', () => send({ type: 'param_set', id: 32, name: 'gait', value: i }), { keywords: 'walk legs' })) : []),
    c('Robot', 'Save params to robot', 'flash', () => { send({ type: 'param_save' }); store.set('saved', { ...store.get('params') }); toast('Saved to robot (NVS)'); }),
    ...VIEWS.map((v, i) => c('Go to', `Go to ${v.name}`, v.icon, () => go(v.id), { hint: String(i + 1) })),
    ...Object.entries(PRESETS).map(([id, p]) => c('Drive', `Speed: ${p.label}`, 'drive', () => setPreset(id), { keywords: 'preset' })),
    c('Drive', 'Clear odometry trail', 'reset', resetTrail),
    c('Simulate', 'Start sim', 'play', () => send({ type: 'sim', action: 'start' })),
    c('Simulate', 'Reset sim', 'reset', () => send({ type: 'sim', action: 'reset' })),
    c('Simulate', 'Push sim robot (2 N)', 'push', () => send({ type: 'sim', action: 'push', force_n: 2 })),
    c('Simulate', 'Run LQR synthesis', 'target', () => { send({ type: 'train', kind: 'lqr', config: {} }); go('simulate'); }),
    c('Simulate', 'Run gain search', 'sparkle', () => { send({ type: 'train', kind: 'cem_gains', config: { generations: 10 } }); go('simulate'); }),
    c('Simulate', 'Run evaluation', 'wave', () => { send({ type: 'train', kind: 'eval', config: { episodes: 20 } }); go('simulate'); }),
    c('Missions', 'New mission…', 'missions', () => { go('missions'); setTimeout(() => built.missions?._view.focus?.(), 0); }),
    c('Missions', 'Abort mission', 'stop', () => send({ type: 'mission', action: 'abort' })),
    c('Studio', 'Toggle theme', 'sun', cycleTheme, { keywords: 'dark light appearance' }),
  ];
}

installKeyboard({
  estop: () => top.fireEstop(),
  palette: () => palette.open(),
  go,
  canDrive: () => current === 'live' || current === 'tune',
  views: VIEWS.map(v => v.id),
});

show((location.hash.match(/^#\/([\w-]+)/) || [])[1] || 'live');
// ?robot=rover against a live server: ask for that robot once, after the server says who is active
const wantRobot = qs.get('robot');
if (wantRobot) {
  const off = store.on('hello', (m) => { off(); if (m.active_robot && m.active_robot !== wantRobot && !isDemo()) send({ type: 'robot', action: 'select', id: wantRobot }); });
}
start(handle);
