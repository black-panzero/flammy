// padkit engine: reads a gamepad, maps physical controls to host-defined actions, keeps the profile.
// No DOM and no host imports: the host passes its actions (and optionally storage and getGamepads).
//
//   const pad = createPad({ layout: DS4, actions, storage });
//   pad.poll();                 // call from your control loop (20-60 Hz): dispatches button actions
//   pad.axis('drive');          // -1..1 for axis actions (0..1 when bound to a trigger)
//   pad.assign('estop', 'circle');   // swaps with whatever held that control
//   pad.capture('estop', cb);   // the next physical press / stick push becomes the binding
//
// Action: { id, label, kind: 'button' | 'axis', group?, hint?, default?: controlId, invert?: bool,
//           positive?: 'forward' (axis: the direction that reads +1), available?(): bool,
//           down?(), up?() (button actions) }
// Control (from the layout): { id, index, type: 'button' | 'trigger' | 'axis', label, glyph }

const DEFAULT_DEADZONE = 0.12;
const PRESS_AXIS = 0.6;      // a stick counts as "pushed" for capture
const REST_AXIS = 0.3;       // ...and as back at rest below this
const PRESS_TRIGGER = 0.35;

export function localStore(prefix = 'padkit.') {
  return {
    get(k, d) { try { const v = localStorage.getItem(prefix + k); return v == null ? d : JSON.parse(v); } catch { return d; } },
    set(k, v) { try { localStorage.setItem(prefix + k, JSON.stringify(v)); } catch { /* private mode */ } },
  };
}

export function compatible(action, control) {
  if (!action || !control) return false;
  return action.kind === 'axis' ? control.type === 'axis' || control.type === 'trigger' : control.type === 'button' || control.type === 'trigger';
}

export function createPad({ layout, actions, storage = localStore(), profile = 'default',
  getGamepads = () => (typeof navigator !== 'undefined' && navigator.getGamepads ? [...navigator.getGamepads()] : []) } = {}) {
  const C = new Map(layout.controls.map(c => [c.id, c]));
  let A = new Map(actions.map(a => [a.id, a]));
  let key = profile;
  let prof = load();
  const subs = new Map();
  const down = new Set();            // button actions currently held
  const consumed = new Set();        // controls ignored until released (used by a capture)
  let capturing = null;              // { action, cb, base }
  let state = { connected: false };
  let values = {};                   // action id -> axis value
  let connectedId = null;

  const emit = (ev, x) => { for (const fn of [...(subs.get(ev) || [])]) fn(x); };

  function defaults() {
    const b = {}, inv = {}, used = new Set();
    for (const a of A.values()) {
      const c = a.default && C.get(a.default);
      b[a.id] = c && compatible(a, c) && !used.has(c.id) ? c.id : null;
      if (b[a.id]) used.add(b[a.id]);
      if (a.invert) inv[a.id] = true;
    }
    return { bindings: b, invert: inv, deadzone: DEFAULT_DEADZONE };
  }

  // stored profile merged over the defaults: unknown actions / controls are dropped, new actions get their default
  // control if it is still free
  function load() {
    const d = defaults(), s = storage.get(`profile.${layout.id}.${key}`, null);
    if (!s || typeof s !== 'object') return d;
    const b = {}, used = new Set();
    for (const a of A.values()) {
      if (s.bindings && a.id in s.bindings) {
        const c = C.get(s.bindings[a.id]);
        b[a.id] = c && compatible(a, c) && !used.has(c.id) ? c.id : null;
        if (b[a.id]) used.add(b[a.id]);
      }
    }
    for (const a of A.values()) {
      if (a.id in b) continue;
      const c = d.bindings[a.id];
      b[a.id] = c && !used.has(c) ? c : null;
      if (b[a.id]) used.add(b[a.id]);
    }
    const dz = Number(s.deadzone);
    return { bindings: b, invert: { ...d.invert, ...(s.invert || {}) }, deadzone: Number.isFinite(dz) ? Math.min(0.5, Math.max(0, dz)) : d.deadzone };
  }
  function save() { storage.set(`profile.${layout.id}.${key}`, prof); emit('change', api); }

  const actionOf = (controlId) => Object.keys(prof.bindings).find(a => prof.bindings[a] === controlId) || null;

  function assign(actionId, controlId) {
    const a = A.get(actionId), c = C.get(controlId);
    if (!compatible(a, c)) return null;
    const from = prof.bindings[actionId] || null;
    const other = actionOf(controlId);
    if (other === actionId) return { action: actionId, control: controlId, swapped: null };
    prof.bindings[actionId] = controlId;
    let to = null;
    if (other) {
      to = from && compatible(A.get(other), C.get(from)) ? from : null;
      prof.bindings[other] = to;
      release(other);
    }
    release(actionId);
    save();
    return { action: actionId, control: controlId, swapped: other, swappedTo: to };
  }

  function release(actionId) {
    if (down.has(actionId)) { down.delete(actionId); A.get(actionId)?.up?.(); }
    values[actionId] = 0;
  }

  // ---------------------------------------------------------------- reading the hardware
  function pick() {
    const pads = getGamepads().filter(Boolean);
    return pads.find(p => p.connected !== false && p.mapping === 'standard') || pads.find(p => p.connected !== false) || null;
  }
  const dz = (v) => { const d = prof.deadzone; return Math.abs(v) < d ? 0 : (v - Math.sign(v) * d) / (1 - d); };

  function raw(gp, c) {
    if (c.type === 'axis') return gp.axes[c.index] || 0;
    const b = gp.buttons[c.index];
    return b ? (typeof b === 'object' ? (c.type === 'trigger' ? b.value : (b.pressed ? 1 : b.value)) : Number(b)) : 0;
  }
  function pressed(gp, c) {
    if (c.type === 'axis') return Math.abs(gp.axes[c.index] || 0) > PRESS_AXIS;
    const b = gp.buttons[c.index];
    if (!b) return false;
    return c.type === 'trigger' ? (b.value ?? 0) > PRESS_TRIGGER : !!b.pressed;
  }

  function poll() {
    const gp = pick();
    if (!gp) {
      if (state.connected) { for (const a of [...down]) release(a); values = {}; emit('connect', null); }
      connectedId = null;
      state = { connected: false };
      emit('state', state);
      return state;
    }
    if (connectedId !== gp.id) { connectedId = gp.id; emit('connect', { id: gp.id, mapping: gp.mapping, index: gp.index }); }
    const press = {}, val = {};
    for (const c of C.values()) { press[c.id] = pressed(gp, c); val[c.id] = raw(gp, c); }
    state = { connected: true, id: gp.id, mapping: gp.mapping, index: gp.index, pressed: press, value: val };

    // consumed controls come back once released (a stick back near centre)
    for (const id of [...consumed]) {
      const c = C.get(id);
      const rest = c.type === 'axis' ? Math.abs(val[id]) < REST_AXIS : !press[id];
      if (rest) consumed.delete(id);
    }

    if (capturing) {
      const a = A.get(capturing.action);
      for (const c of C.values()) {
        if (!compatible(a, c) || consumed.has(c.id) || capturing.base.has(c.id) || !press[c.id]) continue;
        // an axis action learns its direction from the push: pushed this way = +1
        const invert = a.kind === 'axis' && c.type === 'axis' ? val[c.id] < 0 : false;
        const cb = capturing.cb;
        capturing = null;
        consumed.add(c.id);
        const r = assign(a.id, c.id);
        if (a.kind === 'axis') setInvert(a.id, invert);
        emit('capture', null);
        cb?.(r);
        break;
      }
      if (capturing) for (const id of [...capturing.base]) if (!press[id]) capturing.base.delete(id);
    }

    for (const a of A.values()) {
      const cid = prof.bindings[a.id], c = cid && C.get(cid);
      const ok = !!c && !consumed.has(cid) && (a.available ? a.available() !== false : true);
      if (a.kind === 'axis') {
        let v = ok ? (c.type === 'trigger' ? val[cid] : dz(val[cid])) : 0;
        if (prof.invert[a.id]) v = -v;
        values[a.id] = v;
      } else {
        const p = ok && press[cid];
        if (p && !down.has(a.id)) { down.add(a.id); emit('action', { action: a.id, control: cid }); a.down?.(); }
        else if (!p && down.has(a.id)) { down.delete(a.id); a.up?.(); }
      }
    }
    emit('state', state);
    return state;
  }

  function setInvert(actionId, on) { prof.invert = { ...prof.invert, [actionId]: !!on }; save(); }

  const api = {
    layout,
    get actions() { return [...A.values()]; },
    action: (id) => A.get(id),
    control: (id) => C.get(id),
    controlOf: (actionId) => prof.bindings[actionId] || null,
    actionOf,
    compatible: (actionId, controlId) => compatible(A.get(actionId), C.get(controlId)),
    get profile() { return JSON.parse(JSON.stringify(prof)); },
    get profileKey() { return key; },
    get state() { return state; },
    get capturing() { return capturing?.action || null; },
    inverted: (actionId) => !!prof.invert[actionId],
    get deadzone() { return prof.deadzone; },

    poll,
    axis: (actionId) => values[actionId] || 0,
    held: (actionId) => down.has(actionId),
    assign,
    /** Swap the controls of two actions (either may be unbound). */
    swapActions(a, b) {
      const cb = prof.bindings[b];
      if (cb) return assign(a, cb);
      const ca = prof.bindings[a];
      if (ca && compatible(A.get(b), C.get(ca))) return assign(b, ca);
      return null;
    },
    clear(actionId) { release(actionId); prof.bindings[actionId] = null; save(); },
    setInvert,
    setDeadzone(v) { prof.deadzone = Math.min(0.5, Math.max(0, Number(v) || 0)); save(); },
    reset() { for (const a of [...down]) release(a); prof = defaults(); save(); },
    /** Switch to another stored profile (e.g. one per robot). */
    useProfile(k) { if (k === key) return; for (const a of [...down]) release(a); key = k; prof = load(); emit('change', api); },
    /** Replace the action list (host capabilities changed); bindings are kept where still valid. */
    setActions(list) { for (const a of [...down]) release(a); A = new Map(list.map(a => [a.id, a])); prof = load(); emit('change', api); },
    capture(actionId, cb) {
      if (!A.has(actionId)) return;
      // controls already held when listening starts do not count (the click that started it, a resting trigger)
      const base = new Set(state.connected ? Object.keys(state.pressed).filter(k => state.pressed[k]) : []);
      capturing = { action: actionId, cb, base };
      emit('capture', actionId);
    },
    cancelCapture() { if (capturing) { capturing = null; emit('capture', null); } },
    exportProfile: () => JSON.stringify({ layout: layout.id, ...prof }, null, 2),
    importProfile(json) {
      const s = typeof json === 'string' ? JSON.parse(json) : json;
      storage.set(`profile.${layout.id}.${key}`, s); prof = load(); save();
    },
    on(ev, fn) { if (!subs.has(ev)) subs.set(ev, new Set()); subs.get(ev).add(fn); return () => subs.get(ev)?.delete(fn); },
  };
  return api;
}
