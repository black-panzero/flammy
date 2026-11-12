// Control: the phone as a remote. A thumb joystick, Stand up / Sit down, speed, the robot's moves.
// Drive commands go out at 20 Hz while the stick is held; letting go, leaving the app or losing Studio sends zero.
import { el, setText, read, write, isArmed, canBalance } from '../util.js';
import { joystick } from '../joystick.js';

// share of the robot's top speed and turn rate (the desktop's Gentle / Normal / Lively ratios)
const SPEEDS = [
  { id: 'gentle', label: 'Gentle', v: 0.34, w: 0.4 },
  { id: 'normal', label: 'Normal', v: 0.6, w: 0.67 },
  { id: 'lively', label: 'Lively', v: 1, w: 1 },
];
const curve = (u) => Math.sign(u) * Math.abs(u) ** 1.5;      // finer control near the centre

export function controlScreen(app) {
  let speed = SPEEDS.find(s => s.id === read('phone.speed')) || SPEEDS[1];
  let ax = 0, ay = 0, timer = 0, zeros = 0, movesKey = '', running = null, lastCmd = { v: 0, w: 0 };

  const hint = el('p.ct-hint');
  const primary = el('button.btn.primary.big', { type: 'button', 'data-act': 'start', onclick: () => onPrimary() });
  const secondary = el('button.btn.big', { type: 'button', 'data-act': 'sit', onclick: () => onSecondary() });
  const seg = el('div.seg', { role: 'group', 'aria-label': 'Speed' }, SPEEDS.map(s => el('button', { type: 'button', 'data-speed': s.id,
    onclick: () => { speed = s; write('phone.speed', s.id); paint(); } }, s.label)));
  const movesGrid = el('div.mv-grid', { role: 'group', 'aria-label': 'Moves' });
  const movesBox = el('div.ct-moves', { hidden: true }, el('h2.label', 'Moves'), movesGrid);
  const stick = joystick({ onInput });
  const readout = el('span.ct-read');
  const root = el('section.control', { 'aria-label': 'Control' },
    el('div.ct-panel', hint, el('div.btn-row', primary, secondary), seg, movesBox),
    el('div.ct-stick', stick.el, readout));

  // ---- driving
  const limits = () => ({ v: app.desc?.drive?.max_speed_m_s || 0.3, w: app.desc?.drive?.max_turn_rad_s || 2 });
  function command() {
    const m = limits();
    return { v: +(curve(ay) * m.v * speed.v).toFixed(3), w: +(-curve(ax) * m.w * speed.w).toFixed(3) };   // + w turns left
  }
  function tick() {
    if (stick.held) { lastCmd = command(); app.send({ type: 'drive', ...lastCmd }); zeros = 0; }
    else if (zeros < 3) { zeros++; lastCmd = { v: 0, w: 0 }; app.send({ type: 'drive', v: 0, w: 0 }); }
    else { clearInterval(timer); timer = 0; }
    paintRead();
  }
  function onInput(x, y, held) {
    ax = x; ay = y;
    if (held) { if (!timer) { timer = setInterval(tick, 50); tick(); } }
    else { zeros = 0; lastCmd = { v: 0, w: 0 }; app.send({ type: 'drive', v: 0, w: 0 }); if (!timer) timer = setInterval(tick, 50); paintRead(); }
  }
  const letGo = () => stick.release();
  addEventListener('blur', letGo); addEventListener('pagehide', letGo);
  document.addEventListener('visibilitychange', () => { if (document.visibilityState !== 'visible') letGo(); });
  app.on('conn', (on) => { if (!on) letGo(); });
  app.onStop(letGo);

  // ---- stand up / sit down
  const hasStand = () => (app.desc?.joints || []).some(j => /stand/.test(j));
  const onSim = () => app.link?.target === 'sim';
  function mode() {
    const s = app.robot, n = s?.state_name, bal = canBalance(app.desc);
    if (!app.connected) return { hint: 'Looking for Studio on this Wi-Fi.', a: null, b: null };
    if (!app.link?.connected || !s) return { hint: 'No robot is connected. Pick one on the Robots page.', a: ['Robots', () => app.go('robots')], b: null };
    const lying = bal && Math.abs(s.pitch_deg ?? 0) > 50 && n !== 'resting';
    const up = bal ? 'Stand up' : 'Start';
    const arm = () => { app.send({ type: 'arm', on: true }); if (bal && (n === 'idle' || n === 'armed_wait' || n === 'estop')) app.send({ type: 'mode', mode: 'balance' }); };
    const off = () => app.send({ type: 'arm', on: false });
    if (lying && (n === 'fallen' || n === 'idle' || n === 'estop')) {
      return onSim() ? { hint: 'It is lying on the floor. Put it back on its wheels.', a: ['Pick it up', pickUp], b: null }
        : { hint: 'It is lying on the floor. Stand it up by hand, then tap Stand up.', a: [up, arm], b: n === 'fallen' ? ['Switch off', off] : null };
    }
    switch (n) {
      case 'balancing': return { hint: 'Drag the joystick to drive. Let go to stop.', a: null, b: [hasStand() ? 'Sit down' : 'Switch off', hasStand() ? () => app.send({ type: 'skill', skill: 'rest_down', action: 'start' }) : off] };
      case 'active': return { hint: 'Drag the joystick to drive. Let go to stop.', a: null, b: ['Switch off', off] };
      case 'armed_wait': return { hint: bal ? 'Hold it upright and it will take over.' : 'Getting ready.', a: null, b: ['Switch off', off] };
      case 'getting_up': return { hint: 'Standing up. Keep clear.', a: null, b: ['Switch off', off] };
      case 'lowering': return { hint: 'Sitting down.', a: null, b: null };
      case 'resting': return { hint: 'Sitting on its stand.', a: [up, arm], b: null };
      case 'fallen': return { hint: 'It fell over.', a: [up, arm], b: ['Switch off', off] };
      case 'estop': return { hint: `Stopped. Tap ${up} when it is safe.`, a: [up, arm], b: null };
      case 'calibrating': return { hint: 'Calibrating. Keep it still for a moment.', a: null, b: null };
      case 'wheels_test': return { hint: 'Wheel test is running.', a: null, b: ['Switch off', off] };
      case 'boot': return { hint: 'Starting up.', a: null, b: null };
      default: return { hint: `Tap ${up} to begin.`, a: [up, arm], b: null };
    }
  }
  // the virtual robot cannot be lifted by hand: start it again, upright. (A plain `sim reset` after a stop leaves
  // Studio without readings from it, so the virtual robot is stopped and started.)
  let picking = 0;
  function pickUp() {
    if (performance.now() - picking < 4000) return;
    picking = performance.now();
    app.send({ type: 'arm', on: false }); app.send({ type: 'sim', action: 'stop' });
    setTimeout(() => app.send({ type: 'connect', target: 'sim' }), 1500);
    app.toast('Putting it back on its wheels');
  }
  let cur = { a: null, b: null };
  const onPrimary = () => cur.a?.[1]();
  const onSecondary = () => cur.b?.[1]();

  // ---- moves
  app.on('move', (m) => {
    if (!m || (m.robot && m.robot !== app.desc?.id)) return;
    if (m.status === 'running') running = m.name;
    else { if (running === m.name) running = null; if (m.status === 'refused') app.toast(m.reason === 'stand up first' ? 'Stand up first' : `Could not play that move${m.reason ? ': ' + m.reason : ''}`); }
    paint();
  });
  function buildMoves() {
    const moves = app.desc?.moves || [];
    movesBox.hidden = !moves.length;
    movesGrid.replaceChildren(...moves.map(m => el('button.chip-btn', { type: 'button', 'data-move': m.name, 'aria-pressed': 'false', title: m.description || '',
      onclick: () => app.send({ type: 'move', name: m.name, action: running === m.name ? 'stop' : 'start' }) }, m.title || m.name)));
  }

  function paintRead() {
    const moving = lastCmd.v !== 0 || lastCmd.w !== 0;
    setText(readout, moving ? `${Math.abs(lastCmd.v) < 0.005 ? 'Turning' : lastCmd.v > 0 ? 'Forward' : 'Back'} ${Math.abs(lastCmd.v).toFixed(2)} m/s` : '');
  }
  function paint() {
    const k = `${app.desc?.id}|${(app.desc?.moves || []).length}`;
    if (k !== movesKey) { movesKey = k; running = null; buildMoves(); }
    cur = mode();
    setText(hint, cur.hint);
    primary.hidden = !cur.a; if (cur.a) setText(primary, cur.a[0]);
    secondary.hidden = !cur.b; if (cur.b) setText(secondary, cur.b[0]);
    root.classList.toggle('no-actions', !cur.a && !cur.b);
    for (const b of seg.children) b.setAttribute('aria-pressed', String(b.dataset.speed === speed.id));
    const armed = isArmed(app.robot) && !['armed_wait', 'getting_up', 'lowering'].includes(app.robot?.state_name);
    stick.setEnabled(armed);
    for (const b of movesGrid.children) { b.disabled = !armed; b.setAttribute('aria-pressed', String(b.dataset.move === running)); }
  }
  return { el: root, paint, hide: letGo, __stick: stick };
}
