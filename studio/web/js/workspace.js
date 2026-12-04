// Robot workspaces on the client (protocol/WORKSPACE_CONTRACT.md).
//   - descriptors: the server's `workspace` messages, with a manifest-built fallback per robot
//   - cards for Home and the switcher: hello.workspaces, else built from the descriptors
//   - the switch flow: `workspace` select → `workspace_switch` ok / refused / confirm
//   - scope(id): per-workspace store subscriptions that sleep while another robot is active and
//     catch up when their workspace comes back, so each robot's views stay alive and current.
import { store } from './store.js';
import { send, isDemo } from './ws.js';
import { robot, robotList, setActive } from './robots.js';
import { buildDescriptor, cardFrom, PAGE_IDS, kindLabel } from './data/workspaces.js';

export { kindLabel };

export const PAGES = {
  overview: { name: 'Overview', icon: 'overview' },
  live: { name: 'Live', icon: 'live' },
  controller: { name: 'Controller', icon: 'gamepad' },
  setup: { name: 'Setup', icon: 'setup' },
  firmware: { name: 'Firmware', icon: 'chip' },
  tune: { name: 'Tune', icon: 'tune' },
  train: { name: 'Simulate & Train', icon: 'simulate' },
  arena: { name: 'Arena', icon: 'arena' },
  missions: { name: 'Missions', icon: 'missions' },
  hardware: { name: 'Hardware', icon: 'builder' },
  logs: { name: 'Logs', icon: 'logs' },
};
export const PAGE_ORDER = PAGE_IDS;

const server = new Map();     // id -> descriptor from the server
const fallback = new Map();   // id -> {key, desc} built from the manifest
let rev = 0;
const bump = () => store.set('descRev', ++rev);
store.set('descRev', 0);

export const activeId = () => store.get('robotId');

/** The workspace descriptor for a robot: the server's, else built from its manifest. */
export function descriptor(id = activeId()) {
  if (server.has(id)) return server.get(id);
  const m = robot(id);
  if (!m) return null;
  const info = store.get('robotInfo');
  const schema = info?.active === id ? info.params_schema : null;
  const key = JSON.stringify([m.version, m.sim_available, schema?.length, m.renders?.length]);
  const f = fallback.get(id);
  if (f && f.key === key) return f.desc;
  const desc = buildDescriptor(schema ? { ...m, params_schema: schema } : m);
  fallback.set(id, { key, desc });
  return desc;
}
export const hasServerDescriptor = (id) => server.has(id);

export function setDescriptor(d) {
  if (!d?.id) return;
  server.set(d.id, d);
  bump();
}
export function patchDescriptor(id, patch) {
  const cur = descriptor(id);
  if (!cur) return;
  server.set(id, { ...cur, ...patch });
  bump();
}

export function workspaceIds() {
  const w = store.get('hello')?.workspaces;
  if (Array.isArray(w) && w.length) return w.map(c => c.id);
  return robotList().map(r => r.id);
}

/** WorkspaceCards for Home / the switcher. */
export function cards() {
  const w = store.get('hello')?.workspaces;
  const live = store.get('cards') || {};
  if (Array.isArray(w) && w.length) return w.map(c => ({ ...c, ...(live[c.id] || {}) }));
  return robotList().map(r => ({ ...cardFrom(descriptor(r.id), { status: r.id === activeId() ? 'sim' : 'offline' }), ...(live[r.id] || {}) }));
}
export const card = (id) => cards().find(c => c.id === id);

/** Keep the active card's status and setup progress honest between `hello`s. */
export function refreshActiveCard() {
  const id = activeId(); if (!id) return;
  const l = store.get('link') || {}, d = descriptor(id);
  const status = l.connected ? (l.target === 'sim' ? 'sim' : 'online') : 'offline';
  const prev = store.get('cards') || {};
  const next = { status, setup_progress: d?.setup?.progress ?? prev[id]?.setup_progress };
  if (prev[id]?.status === next.status && prev[id]?.setup_progress === next.setup_progress) return;
  store.set('cards', { ...prev, [id]: { ...(prev[id] || {}), ...next } });
}
store.on('link', refreshActiveCard);
store.on('descRev', refreshActiveCard);

// ---------------------------------------------------------------- switch flow
let pending = null;
store.set('switching', null);

/** Ask to make `id` the active workspace. `page` is where to land once it is. */
export function selectWorkspace(id, { confirm = false, page = null } = {}) {
  if (!id) return;
  if (id === activeId()) { finish(id); return; }
  clearTimeout(pending?.timer);
  pending = { to: id, page, from: activeId() };
  store.set('switching', { to: id, from: activeId(), status: 'pending', page });
  const sent = send({ type: 'workspace', action: 'select', id, ...(confirm ? { confirm: true } : {}) });
  if (!sent && !isDemo()) {
    // no server yet: switch locally so the UI is usable while connecting
    setActive(id); return;
  }
  // a Studio without workspaces support answers only the legacy `robot` select
  const knows = Array.isArray(store.get('hello')?.workspaces);
  if (!knows) pending.timer = setTimeout(() => { if (pending?.to === id) send({ type: 'robot', action: 'select', id }); }, 900);
}

export function cancelSwitch() {
  clearTimeout(pending?.timer); pending = null;
  store.set('switching', null);
}

function finish(id) {
  if (pending && pending.to !== id) return;
  clearTimeout(pending?.timer);
  const page = pending?.page;
  pending = null;
  store.set('switching', null);
  store.set('switched', { id, page, t: Date.now() });
}

/** `workspace_switch` from the server. */
export function onSwitchMessage(m) {
  if (m.status === 'ok') { if (m.to === activeId()) finish(m.to); return; }
  if (m.status === 'refused' || m.status === 'confirm') {
    clearTimeout(pending?.timer);
    store.set('switching', { to: m.to, from: m.from, status: m.status, reason: m.reason || '', page: pending?.page || null });
    pending = null;
  }
}
// the server confirms a switch by sending the new descriptor / robot; land on the page then
store.on('robotId', (id) => { if (pending?.to === id) finish(id); });

// ---------------------------------------------------------------- per-workspace scopes
/** Subscriptions that only fire while workspace `id` is active, and replay when it becomes active again. */
export function scope(id) {
  const subs = [];
  const s = {
    id,
    active: () => activeId() === id,
    desc: () => descriptor(id),
    on(key, fn, { now = false } = {}) {
      subs.push([key, fn]);
      return store.on(key, (v, k) => { if (s.active()) fn(v, k); }, { now: now && s.active() });
    },
    resume() {
      for (const [k, fn] of subs) { const v = store.get(k); if (v !== undefined) fn(v, k); }
    },
  };
  return s;
}
