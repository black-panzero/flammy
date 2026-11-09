// Tiny reactive store. Keys are top-level slices; subscribers get (value, key).
// High-rate telemetry does NOT go through DOM subscribers each tick: views read
// `store.get('state')` inside the shared rAF loop (see frame.js).

const data = Object.create(null);
const subs = new Map();

export const store = {
  get(key) { return data[key]; },
  set(key, value) {
    data[key] = value;
    const s = subs.get(key);
    if (s) for (const fn of [...s]) fn(value, key);
  },
  patch(key, partial) { this.set(key, { ...(data[key] || {}), ...partial }); },
  on(key, fn, { now = false } = {}) {
    if (!subs.has(key)) subs.set(key, new Set());
    subs.get(key).add(fn);
    if (now && key in data) fn(data[key], key);
    return () => subs.get(key)?.delete(fn);
  },
};

// Message bus for server → UI messages ("state", "log", ...).
const handlers = new Map();
export const bus = {
  on(type, fn) {
    if (!handlers.has(type)) handlers.set(type, new Set());
    handlers.get(type).add(fn);
    return () => handlers.get(type)?.delete(fn);
  },
  emit(type, msg) {
    const h = handlers.get(type);
    if (h) for (const fn of [...h]) fn(msg);
    const any = handlers.get('*');
    if (any) for (const fn of [...any]) fn(msg);
  },
};
