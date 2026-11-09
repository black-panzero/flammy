// Active robot + per-robot data (manifest, param table, glyph). The server's `hello` / `robot`
// messages win over the built-in mirrors in data/*.js, which keep demo mode and first paint honest.
import { store } from './store.js';
import { storage } from './ui.js';
import { FLAMY, PARAMS as FLAMY_PARAMS, GROUPS as FLAMY_GROUPS } from './data/flamy.js';
import { ROVER, ROVER_PARAM_UI, ROVER_GROUPS } from './data/rover.js';
import { CRAB, CRAB_PARAM_UI, CRAB_GROUPS } from './data/crab.js';

export const BUILTIN = { flamy: FLAMY, rover: ROVER, crab: CRAB };
export const ORDER = ['flamy', 'rover', 'crab'];
const UI = { rover: [ROVER_PARAM_UI, ROVER_GROUPS], crab: [CRAB_PARAM_UI, CRAB_GROUPS] };

store.set('robotId', 'flamy');

/** Every robot we know about, server manifests merged over the built-in mirrors, in switcher order. */
export function robotList() {
  const server = store.get('hello')?.robots || [];
  const ids = [...new Set([...ORDER, ...server.map(r => r.id)])];
  return ids.map(id => robot(id)).filter(Boolean);
}

export function robot(id = store.get('robotId')) {
  const s = (store.get('hello')?.robots || []).find(r => r.id === id);
  const b = BUILTIN[id];
  if (!s && !b) return null;
  return { ...(b || {}), ...(s || {}), id, name: s?.name || b?.name || id };
}

export const activeId = () => store.get('robotId');
export const isHolonomic = (r = robot()) => r?.drive?.interface === 'holonomic';
export const balances = (r = robot()) => (r?.capabilities || []).includes('balance');

// ---------------------------------------------------------------- param tables
const humanize = (n) => n.replace(/_(mm_s2|mm_s|mrad_s|mm|ms|deg|s)$/, '').replace(/_/g, ' ').replace(/^./, c => c.toUpperCase());
const UNIT = { deg: '°', mm_s2: 'mm/s²' };
const stepFor = (p) => {
  const span = p.max - p.min;
  if (Number.isInteger(p.min) && Number.isInteger(p.max) && span <= 10 && Number.isInteger(p.default)) return 1;
  return span >= 1000 ? 10 : span >= 100 ? 1 : span >= 10 ? 0.5 : 0.05;
};

const cache = new Map();
/** Param rows ({id,name,default,min,max,unit,group,label,step}) for a robot. */
export function paramsFor(id = activeId()) {
  if (id === 'flamy') return FLAMY_PARAMS;
  const schema = (store.get('robotInfo')?.active === id && store.get('robotInfo').params_schema) || robot(id)?.params || [];
  const key = id + JSON.stringify(schema);
  if (cache.has(key)) return cache.get(key);
  const [ui] = UI[id] || [{}];
  const rows = schema.map(p => {
    const [group, label, step] = ui[p.name] || ['limits', humanize(p.name), undefined];
    const row = { id: p.id, name: p.name, default: Number(p.default), min: Number(p.min), max: Number(p.max), unit: UNIT[p.unit] ?? p.unit ?? '', note: p.note };
    return { ...row, group, label, step: step ?? stepFor(row) };
  });
  cache.set(key, rows);
  return rows;
}

export function groupsFor(id = activeId()) {
  if (id === 'flamy') return FLAMY_GROUPS;
  const [, groups] = UI[id] || [null, [{ id: 'limits', name: 'Parameters', note: 'From the robot manifest.' }]];
  return groups;
}

export const paramById = (pid, id = activeId()) => paramsFor(id).find(p => p.id === pid);
export const paramByName = (name, id = activeId()) => paramsFor(id).find(p => p.name === name);

/** Battery cell count from the manifest ("3S Li-ion …"), for the top bar gauge. */
export function cells(r = robot()) {
  const m = /(\d)S\b/.exec(r?.components?.battery?.type || '');
  return m ? Number(m[1]) : 3;
}

// ---------------------------------------------------------------- selection
export function setActive(id) {
  if (!id || id === store.get('robotId')) return;
  storage.set('robot', id);
  store.set('robotId', id);
}
export const preferredRobot = () => storage.get('robot', 'flamy');

// ---------------------------------------------------------------- glyphs (20px grid, 1.5px stroke)
const GLYPH = {
  // two-wheeled balancer: tall body on one wheel, seen from the side
  flamy: '<rect x="8" y="2.75" width="4" height="9" rx="1.5"/><circle cx="10" cy="14.5" r="3"/><path d="M3 17.75h14"/>',
  // body over two inverted-V bogies, a dual wheel (two tyres side by side, one axle) at each leg end
  rover: '<rect x="3.5" y="4.5" width="13" height="4" rx="1.5"/><path d="M6.5 8.5 4 13.5M6.5 8.5 9 13.5M13.5 8.5 11 13.5M13.5 8.5 16 13.5"/><circle cx="4" cy="15" r="1.5"/><circle cx="9" cy="15" r="1.5"/><circle cx="11" cy="15" r="1.5"/><circle cx="16" cy="15" r="1.5"/>',
  // round body, six radial legs, seen from above
  crab: '<circle cx="10" cy="10" r="3.25"/><path d="M12.8 8.4 16 6.2l1.2 1.4M12.8 11.6 16 13.8l1.2-1.4M7.2 8.4 4 6.2 2.8 7.6M7.2 11.6 4 13.8l-1.2-1.4M10 6.75V3.5l1.6-.9M10 13.25v3.25l-1.6.9"/>',
};

GLYPH.balancer = GLYPH.flamy; GLYPH.hexapod = GLYPH.crab; GLYPH.bogie = GLYPH.rover;

export function robotGlyph(id, cls = '') {
  const NS = 'http://www.w3.org/2000/svg';
  const s = document.createElementNS(NS, 'svg');
  s.setAttribute('viewBox', '0 0 20 20');
  for (const [k, v] of Object.entries({ fill: 'none', stroke: 'currentColor', 'stroke-width': '1.5', 'stroke-linecap': 'round', 'stroke-linejoin': 'round', 'aria-hidden': 'true' })) s.setAttribute(k, v);
  if (cls) s.setAttribute('class', cls);
  s.innerHTML = GLYPH[id] || '<circle cx="10" cy="10" r="6"/>';
  return s;
}
