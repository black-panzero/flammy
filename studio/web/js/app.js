import { h, replace, storage, toast } from './ui.js';
import { icon } from './icons.js';
import { store } from './store.js';
import { handle, resetTrail, imu } from './model.js';
import { start, send, sendEstop, retryLive, WS_URL } from './ws.js';
import { refreshTheme, reducedMotion } from './frame.js';
import { installKeyboard } from './keyboard.js';
import { setPreset, PRESETS, releaseAll } from './drive.js';
import { topbar } from './components/topbar.js';
import { createPalette } from './components/palette.js';
import { switchDialog } from './components/switch_dialog.js';
import { robot } from './robots.js';
import { PAGES, PAGE_ORDER, descriptor, workspaceIds, selectWorkspace, scope, activeId } from './workspace.js';
import { defaultsOf } from './data/workspaces.js';
import { homeView } from './views/home.js';
import { overviewView } from './views/overview.js';
import { liveView } from './views/live.js';
import { setupView } from './views/setup.js';
import { firmwareView } from './views/firmware.js';
import { tuneView } from './views/tune.js';
import { trainView } from './views/train.js';
import { arenaPage } from './views/arena.js';
import { missionsView } from './views/missions.js';
import { hardwareView } from './views/hardware.js';
import { logsView } from './views/logs.js';
import { controllerView } from './views/controller.js';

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

// ---------------------------------------------------------------- pages
const MAKERS = { overview: overviewView, live: liveView, controller: controllerView, setup: setupView, firmware: firmwareView, tune: tuneView, train: trainView, arena: arenaPage, missions: missionsView, hardware: hardwareView, logs: logsView };
const LEGACY = { simulate: 'train', builder: 'hardware' };   // old #/simulate, #/builder links

const main = h('main.main#main', { tabindex: '-1' });
const stage = h('div.stage');
main.append(stage);

// Each workspace keeps its own page instances (DOM, scroll, filters) for instant switching back.
const spaces = new Map();   // id -> {el, scope, pages: {page: {el, view}}, scroll: {}}
function space(id) {
  if (!spaces.has(id)) {
    const el = h('div.ws', { 'data-ws': id, hidden: true });
    stage.append(el);
    spaces.set(id, { el, scope: scope(id), pages: {}, scroll: {} });
  }
  return spaces.get(id);
}
let home = null;

// ---------------------------------------------------------------- rail
const homeLink = h('a.rail-home', { href: '#/', 'data-id': 'home' }, icon('robots'), h('span.rail-label', 'All robots'));
// the Controller page sits under Live in the rail; it is not in PAGE_ORDER so the 1-9 page shortcuts stay as they were
const RAIL_ORDER = PAGE_ORDER.flatMap(p => (p === 'live' ? [p, 'controller'] : [p]));
const railLinks = RAIL_ORDER.map((p) => h('a', { href: '#/', 'data-id': p }, icon(PAGES[p].icon), h('span.rail-label', PAGES[p].name)));
const railFoot = h('div.rail-foot');
const rail = h('nav.rail', { 'aria-label': 'Sections' }, homeLink, h('hr.rail-sep'), railLinks, railFoot);
function renderRail() {
  const id = activeId(), pages = new Set(descriptor(id)?.pages || PAGE_ORDER);
  if (pages.has('train')) pages.add('arena');   // the arena comes with the simulator (older descriptors don't list it)
  if (pages.has('live')) pages.add('controller');   // every drivable robot takes the PS4 controller
  railLinks.forEach(a => { a.hidden = !pages.has(a.dataset.id); a.href = `#/${id}/${a.dataset.id}`; });
}
store.on('robotId', renderRail);
store.on('descRev', renderRail);

// ---------------------------------------------------------------- routing
const parse = () => {
  const m = location.hash.match(/^#\/([\w-]+)(?:\/([\w-]+))?/);
  if (!m) return { home: true };
  if (!m[2]) {
    if (PAGES[m[1]] || LEGACY[m[1]]) return { robot: activeId(), page: LEGACY[m[1]] || m[1] };
    return { robot: m[1], page: 'overview' };
  }
  return { robot: m[1], page: LEGACY[m[2]] || m[2] };
};
let current = null;   // {home} | {robot, page}
let ready = false;    // wait for the first hello before honouring workspace URLs

export function go(page, robotId = activeId()) {
  const hash = page === 'home' ? '#/' : `#/${robotId}/${page}`;
  if (location.hash !== hash) location.hash = hash; else route();
}

function setHashSilently(hash) { if (location.hash !== hash) history.replaceState(null, '', hash); }

function route() {
  if (!ready) return;
  const r = parse();
  if (r.home) { show({ home: true }); return; }
  if (!workspaceIds().includes(r.robot)) { setHashSilently('#/'); show({ home: true }); return; }
  const page = PAGES[r.page] ? r.page : 'overview';
  if (r.robot !== activeId()) {
    // keep showing what we have until the server says yes; the switcher shows the pending state
    selectWorkspace(r.robot, { page });
    if (current?.home || !current) { /* stay */ }
    else setHashSilently(`#/${current.robot}/${current.page}`);
    return;
  }
  show({ robot: r.robot, page });
}

function show(next) {
  const prev = current;
  const same = prev && !!prev.home === !!next.home && prev.robot === next.robot && prev.page === next.page;
  if (same) return;
  const crossSpace = !prev || !!prev.home !== !!next.home || prev.robot !== next.robot;
  // remember scroll per workspace page
  if (prev && !prev.home) space(prev.robot).scroll[prev.page] = main.scrollTop;
  const apply = () => {
    if (next.home) {
      if (!home) { const v = homeView(); home = { ...v, el: h('section.view', { 'data-view': 'home', 'aria-label': 'Robots' }, v.el) }; stage.append(home.el); }
      home.el.hidden = false; home.show?.();
      for (const s of spaces.values()) s.el.hidden = true;
      main.scrollTop = 0;
    } else {
      if (home) home.el.hidden = true;
      const s = space(next.robot);
      for (const [id, o] of spaces) o.el.hidden = id !== next.robot;
      if (!s.pages[next.page]) {
        const view = MAKERS[next.page](s.scope);
        const el = h('section.view', { 'data-view': next.page, 'aria-label': PAGES[next.page].name }, view.el);
        s.pages[next.page] = { el, view };
        s.el.append(el);
      }
      for (const [p, o] of Object.entries(s.pages)) o.el.hidden = p !== next.page;
      s.pages[next.page].view.show?.();
      main.scrollTop = s.scroll[next.page] || 0;
    }
    homeLink.toggleAttribute('aria-current', !!next.home);
    if (next.home) homeLink.setAttribute('aria-current', 'page');
    railLinks.forEach(a => { if (!next.home && a.dataset.id === next.page) a.setAttribute('aria-current', 'page'); else a.removeAttribute('aria-current'); });
    document.body.dataset.route = next.home ? 'home' : next.page;
    setTitle(next);
  };
  if (prev && !prev.home) releaseAll();
  current = next;
  if (crossSpace && prev) crossFade(apply); else apply();
}

// A workspace switch changes rooms: the content fades through, the shell stays put.
let fading = null;
function crossFade(apply) {
  fading?.cancel();
  if (!stage.animate) { apply(); return; }
  const rm = reducedMotion();
  const out = stage.animate([{ opacity: 1 }, { opacity: 0 }], { duration: 90, easing: 'ease-out', fill: 'forwards' });
  fading = out;
  out.onfinish = () => {
    apply();
    out.cancel();
    fading = stage.animate(rm
      ? [{ opacity: 0 }, { opacity: 1 }]
      : [{ opacity: 0, transform: 'translateY(6px)', filter: 'blur(2px)' }, { opacity: 1, transform: 'none', filter: 'blur(0)' }],
    { duration: 240, easing: 'cubic-bezier(0.23, 1, 0.32, 1)' });
  };
}

function setTitle(r = current) {
  if (!r) return;
  document.title = r.home ? 'Robots · Perceptx Studio' : `${PAGES[r.page].name} · ${descriptor(r.robot)?.name || robot(r.robot)?.name || r.robot} · Perceptx Studio`;
}
store.on('descRev', () => setTitle());

addEventListener('hashchange', route);

// The active workspace changed (our switch, another tab, or a Studio restart): follow it.
store.on('robotId', (id) => {
  space(id).scope.resume();
  if (!ready || !current) return;
  if (current.home) return;
  if (current.robot === id) return;
  const sw = store.get('switched');
  const page = sw?.id === id && sw.page ? sw.page : current.page;
  setHashSilently(`#/${id}/${page}`);
  show({ robot: id, page });
});
// A refused switch on first load leaves nothing on screen: show the active workspace instead.
store.on('switching', (s) => {
  if (!ready || current || s?.status === 'pending') return;
  const r = parse();
  if (!r.home && r.robot === activeId()) { route(); return; }
  setHashSilently(`#/${activeId()}/overview`);
  show({ robot: activeId(), page: 'overview' });
});
store.on('switched', (s) => {
  if (!ready || !s?.page) return;
  if (current?.robot === s.id && current.page !== s.page) go(s.page, s.id);
  else if (current?.home && s.id === activeId()) go(s.page, s.id);
});

// ---------------------------------------------------------------- shell
const palette = createPalette(commands);
const top = topbar({ openPalette: () => palette.open(), cycleTheme, go });
const bannerSlot = h('div.banner-slot');
document.body.append(h('div.app', top.el, bannerSlot, rail, main));
switchDialog(top.anchor);

store.on('conn', (c) => {
  if (c.mode === 'demo') {
    replace(bannerSlot, h('div.banner', { role: 'status' }, icon('info'),
      h('span', h('strong', 'Demo mode. '), c.demoReason === 'forced' ? 'Simulated robots, running in the browser.' : `No Studio server at ${WS_URL}. Simulated robots, running in the browser.`),
      h('span.grow'), h('button.btn.btn-sm', { onclick: retryLive }, 'Connect to Studio')));
  } else if (c.mode === 'reconnecting') {
    replace(bannerSlot, h('div.banner', { role: 'status' }, icon('link'), h('span', h('strong', 'Connection lost. '), `Reconnecting to ${WS_URL}…`)));
  } else replace(bannerSlot);
  replace(railFoot, h('span.rail-foot-text', c.mode === 'demo' ? 'Demo · in-browser sim' : c.mode === 'live' ? 'Studio connected' : 'Connecting…'));
}, { now: true });
store.on('hello', (m) => {
  replace(railFoot, h('span.rail-foot-text', `Studio ${m.studio_version || ''}`));
  if (!ready) { ready = true; renderRail(); route(); }
});
// No server and no demo yet: still show Home after a moment rather than an empty window.
setTimeout(() => { if (!ready) { ready = true; renderRail(); route(); } }, 3500);

// ---------------------------------------------------------------- commands
function commands() {
  const id = activeId(), d = descriptor(id) || {};
  const armed = !['idle', 'estop', 'boot', 'resting', 'lowering', undefined].includes(store.get('robot')?.state_name);
  const rec = store.get('recording')?.active;
  const controls = d.live?.controls || [];
  const stand = !!store.get('hasAct') || (d.joints || []).includes('stand_joint');
  const front = imu.act?.front != null || (d.joints || []).includes('front_stand_joint');
  let o = 0;
  const c = (group, title, ic, run, extra = {}) => ({ group, title, icon: ic, run, order: o++, ...extra });
  const page = current?.home ? 'overview' : current?.page || 'overview';
  return [
    c(d.name || 'Robot', 'E-stop', 'octagon', () => sendEstop(), { hint: 'Space' }),
    c(d.name || 'Robot', armed ? 'Disarm' : 'Arm', 'arm', () => send({ type: 'arm', on: !armed })),
    c(d.name || 'Robot', rec ? 'Stop recording' : 'Record', 'record', () => send({ type: 'record', on: !rec })),
    c(d.name || 'Robot', 'Connect sim', 'simulate', () => send({ type: 'connect', target: 'sim' }), { keywords: 'simulated robot mujoco' }),
    c(d.name || 'Robot', 'Connect real robot', 'link', () => send({ type: 'connect', target: 'real' }), { keywords: 'udp discovery hardware' }),
    c(d.name || 'Robot', 'Claim control', 'drive', () => send({ type: 'claim', force: true }), { keywords: 'owner' }),
    ...(controls.includes('mode') ? [
      c(d.name || 'Robot', 'Mode: Balance', 'target', () => send({ type: 'mode', mode: 'balance' })),
      c(d.name || 'Robot', 'Mode: Wheels test (on a stand)', 'drive', () => send({ type: 'mode', mode: 'wheels_test' })),
    ] : []),
    c(d.name || 'Robot', 'Calibrate IMU', 'target', () => send({ type: 'mode', mode: 'calibrate_imu' })),
    ...(controls.includes('gait') ? ['Tripod', 'Ripple', 'Wave'].map((l, i) => c(d.name || 'Robot', `Gait: ${l}`, 'wave', () => send({ type: 'param_set', name: 'gait', value: i }), { keywords: 'walk legs' })) : []),
    c(d.name || 'Robot', 'Save params to robot', 'flash', () => { send({ type: 'param_save' }); store.set('saved', { ...store.get('params') }); toast('Saved to robot (NVS)'); }),
    ...workspaceIds().filter(w => w !== id).map(w => c('Workspaces', `Switch to ${descriptor(w)?.name || w}`, 'robots', () => go(page, w), { keywords: `robot workspace select ${descriptor(w)?.kind || ''}` })),
    c('Workspaces', 'All robots', 'robots', () => go('home'), { keywords: 'home picker workspaces', hint: '0' }),
    ...PAGE_ORDER.map((p, i) => c('Go to', `Go to ${PAGES[p].name}`, PAGES[p].icon, () => go(p), { hint: i < 9 ? String(i + 1) : undefined, keywords: p })),
    c('Simulate', 'Open the training arena', 'arena', () => go('arena'), { keywords: 'arena terrain skills evaluate' }),
    c('Go to', 'Go to Controller', 'gamepad', () => go('controller'), { keywords: 'gamepad ps4 dualshock playstation buttons bindings remap controls' }),
    ...(stand ? [
    c(d.name || 'Robot', 'Skill: Get up', 'sparkle', () => send({ type: 'skill', skill: 'get_up', skill_id: 2, action: 'start', arg: 0 }), { keywords: 'stand recover' }),
    c(d.name || 'Robot', 'Skill: Rest down', 'sparkle', () => send({ type: 'skill', skill: 'rest_down', skill_id: 3, action: 'start', arg: 0 }), { keywords: 'stand lie' }),
    c(d.name || 'Robot', 'Stand: deploy', 'arm', () => send({ type: 'stand', mode: 'deploy', angle_deg: 0 }), { keywords: 'kickstand' }),
    c(d.name || 'Robot', 'Stand: stow', 'arm', () => send({ type: 'stand', mode: 'stow', angle_deg: 0 }), { keywords: 'kickstand' }),
    ] : []),
    ...(front ? [
    c(d.name || 'Robot', 'Front stand: deploy', 'arm', () => send({ type: 'stand', mode: 'deploy', angle_deg: 0, which: 'front' }), { keywords: 'kickstand nose' }),
    c(d.name || 'Robot', 'Front stand: stow', 'arm', () => send({ type: 'stand', mode: 'stow', angle_deg: 0, which: 'front' }), { keywords: 'kickstand nose' }),
    c('Simulate', 'Shove sim robot forward (10 N)', 'push', () => send({ type: 'sim', action: 'push', force_n: 10 }), { keywords: 'fall face down violent' }),
    ] : []),
    ...Object.entries(PRESETS).map(([pid, p]) => c('Drive', `Speed: ${p.label}`, 'drive', () => setPreset(pid), { keywords: 'preset' })),
    c('Drive', 'Clear odometry trail', 'reset', resetTrail),
    c('Simulate', 'Start sim', 'play', () => send({ type: 'sim', action: 'start' })),
    c('Simulate', 'Reset sim', 'reset', () => send({ type: 'sim', action: 'reset' })),
    c('Simulate', 'Push sim robot (2 N)', 'push', () => send({ type: 'sim', action: 'push', force_n: 2 })),
    ...(d.sim?.terrains || []).map(t => c('Simulate', `Terrain: ${t[0].toUpperCase() + t.slice(1)}`, 'wave', () => send({ type: 'sim', action: 'terrain', name: t }), { keywords: 'ground sim' })),
    ...(d.training?.jobs || []).map(j => c('Simulate', `Run ${j.title}`, 'sparkle', () => { send({ type: 'train', kind: j.kind, config: defaultsOf(j.config) }); go('train'); }, { keywords: `train ${j.kind}` })),
    c('Missions', 'New mission…', 'missions', () => { go('missions'); setTimeout(() => space(id).pages.missions?.view.focus?.(), 0); }),
    c('Missions', 'Abort mission', 'stop', () => send({ type: 'mission', action: 'abort' })),
    c('Studio', 'Toggle theme', 'sun', cycleTheme, { keywords: 'dark light appearance' }),
  ];
}

installKeyboard({
  estop: () => top.fireEstop(),
  palette: () => palette.open(),
  go: (p) => go(p),
  canDrive: () => !current?.home && (current?.page === 'live' || current?.page === 'tune'),
  views: ['home', ...PAGE_ORDER],
});

start(handle);
