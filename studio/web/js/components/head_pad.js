// Head control: a pan / tilt pad for robots with a neck (params neck_pan_deg / neck_tilt_deg / neck_speed_dps).
// The dot is the target, not a joystick: it stays where you leave it. Left on the pad = the head looks left.
// Drag with the pointer, or focus the pad and use I J K L (arrow keys stay with driving), 0 or Home to centre.
import { h, setText } from '../ui.js';
import { send } from '../ws.js';

const SEND_MS = 70;   // at most ~14 PARAM_SET pairs per second while dragging

export function headPad(ws) {
  const D = ws.desc() || {};
  const spec = Object.fromEntries((D.params_schema || []).map(p => [p.name, p]));
  const P = spec.neck_pan_deg, T = spec.neck_tilt_deg, S = spec.neck_speed_dps;
  if (!P || !T) return null;

  const dot = h('div.head-dot'), cross = h('div.head-cross');
  const pad = h('div.head-pad', { tabindex: '0', role: 'application',
    'aria-label': 'Head direction. Drag to aim: left looks left, up looks up. Keys: J and L pan, I and K tilt, 0 centres.' },
    h('span.head-edge.e-l', 'left'), h('span.head-edge.e-r', 'right'), h('span.head-edge.e-u', 'up'), cross, dot);
  const panOut = h('span.num'), tiltOut = h('span.num');
  const hint = h('p.head-hint.faint');
  const centre = h('button.btn.btn-sm', { type: 'button', onclick: () => aim(0, 0, true) }, 'Centre');
  const speeds = S ? [['Slow', 60], ['Normal', 180], ['Fast', 400]].filter(([, v]) => v >= S.min && v <= S.max) : [];
  const speedSeg = h('div.seg.seg-fill', { role: 'group', 'aria-label': 'Head speed' },
    speeds.map(([l, v]) => h('button', { type: 'button', 'data-v': String(v), 'aria-pressed': 'false',
      onclick: () => send({ type: 'param_set', id: S.id, name: S.name, value: v }) }, l)));
  const el = h('div.head-panel',
    pad,
    h('div.head-read',
      h('div', h('span.faint', 'Pan'), h('div', panOut, h('span.unit', '°'))),
      h('div', h('span.faint', 'Tilt'), h('div', tiltOut, h('span.unit', '°'))),
      centre),
    speeds.length ? h('div.field-row', h('div.row-label', h('span', 'Speed')), speedSeg) : null,
    hint);

  const clamp = (v, s) => Math.max(s.min, Math.min(s.max, v));
  let pan = 0, tilt = 0, dragging = false, pid = null, lastSend = 0, timer = null, dirty = false;

  function place() {
    // + pan = look left -> dot left of centre; + tilt = look up -> dot above the level line
    dot.style.left = `${((P.max - pan) / (P.max - P.min)) * 100}%`;
    dot.style.top = `${((T.max - tilt) / (T.max - T.min)) * 100}%`;
    setText(panOut, pan.toFixed(0)); setText(tiltOut, tilt.toFixed(0));
  }
  cross.style.left = `${(P.max / (P.max - P.min)) * 100}%`;
  cross.style.top = `${(T.max / (T.max - T.min)) * 100}%`;

  function flush() {
    timer = null;
    if (!dirty) return;
    dirty = false; lastSend = performance.now();
    send({ type: 'param_set', id: P.id, name: P.name, value: Math.round(pan * 10) / 10 });
    send({ type: 'param_set', id: T.id, name: T.name, value: Math.round(tilt * 10) / 10 });
  }
  function aim(p, t, now) {
    pan = clamp(p, P); tilt = clamp(t, T); dirty = true; place();
    const wait = SEND_MS - (performance.now() - lastSend);
    if (now || wait <= 0) { clearTimeout(timer); flush(); } else if (!timer) timer = setTimeout(flush, wait);
  }
  function fromEvent(e) {
    const r = pad.getBoundingClientRect();
    const fx = Math.max(0, Math.min(1, (e.clientX - r.left) / r.width)), fy = Math.max(0, Math.min(1, (e.clientY - r.top) / r.height));
    aim(P.max - fx * (P.max - P.min), T.max - fy * (T.max - T.min));
  }
  pad.addEventListener('pointerdown', (e) => { if (dragging) return; dragging = true; pid = e.pointerId; pad.setPointerCapture(pid); pad.classList.add('is-active'); fromEvent(e); });
  pad.addEventListener('pointermove', (e) => { if (dragging && e.pointerId === pid) fromEvent(e); });
  const release = (e) => { if (!dragging || e.pointerId !== pid) return; dragging = false; pad.classList.remove('is-active'); clearTimeout(timer); flush(); };
  pad.addEventListener('pointerup', release); pad.addEventListener('pointercancel', release); pad.addEventListener('lostpointercapture', release);
  pad.addEventListener('keydown', (e) => {
    const step = e.shiftKey ? 15 : 5, k = e.key.toLowerCase();
    const d = { j: [step, 0], l: [-step, 0], i: [0, step], k: [0, -step] }[k];
    if (d) aim(pan + d[0], tilt + d[1], true);
    else if (k === '0' || k === 'home') aim(0, 0, true);
    else return;
    e.preventDefault(); e.stopPropagation();
  });

  const offParams = ws.on('params', (ps) => {
    if (!ps) return;
    if (!dragging && !dirty) {
      if (Number.isFinite(ps.neck_pan_deg)) pan = clamp(ps.neck_pan_deg, P);
      if (Number.isFinite(ps.neck_tilt_deg)) tilt = clamp(ps.neck_tilt_deg, T);
      place();
    }
    const v = Math.round(ps.neck_speed_dps ?? 0);
    speedSeg.querySelectorAll('button').forEach(b => b.setAttribute('aria-pressed', String(Number(b.dataset.v) === v)));
  }, { now: true });
  const DOWN = { fallen: 'fallen', estop: 'e-stopped', getting_up: 'getting up', lowering: 'lowering itself' };
  const offRobot = ws.on('robot', (s) => {
    const why = DOWN[s?.state_name];
    el.classList.toggle('is-held', !!why);
    setText(hint, why ? `Held straight while the robot is ${why}. It returns to this aim afterwards.`
      : 'Drag to aim. Keys with the pad focused: J L pan, I K tilt, 0 centres.');
  }, { now: true });
  place();
  return { el, destroy: () => { clearTimeout(timer); offParams?.(); offRobot?.(); } };
}
