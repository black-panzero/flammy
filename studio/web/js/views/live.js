import { h, setText, replace, sfmt, fmt } from '../ui.js';
import { icon, faceMark } from '../icons.js';
import { store } from '../store.js';
import { tele, rxHz, resetTrail } from '../model.js';
import { onFrame } from '../frame.js';
import { send } from '../ws.js';
import { pitchInstrument, odometryView, wheelBars } from '../components/instruments.js';
import { cameraView } from '../components/camera.js';
import { joystick } from '../components/joystick.js';
import { PRESETS, setPreset, setJoy } from '../drive.js';

const OWNERS = { 0: 'none', 1: 'phone', 2: 'studio', 3: 'robot', 4: 'sim', 5: 'gamepad' };

export function liveView() {
  // ---------- camera ----------
  const camCanvas = h('canvas.cam-canvas', { 'aria-label': 'Phone rear camera with detections', role: 'img' });
  const camMeta = h('span.sub.num', '');
  const camEmpty = h('div.cam-wait', h('span', 'Waiting for the first frame…'));
  const camCard = h('section.card.cam-card',
    h('div.card-head', h('h2', 'Camera'), camMeta),
    h('div.card-body.cam-body', h('div.cam-well', camCanvas, camEmpty)));
  cameraView(camCanvas, { onStats: ({ w, h: hh, fps }) => { camEmpty.hidden = true; setText(camMeta, `Rear camera · ${w}×${hh} · ${fps} fps`); } });

  // ---------- speech line ----------
  const speechUser = h('p.say-user'), speechFlamy = h('p.say-flamy'), emote = h('span.tag', 'calm');
  const speech = h('section.card.speech',
    h('div.say-col', h('span.say-who', icon('mic')), speechUser),
    h('div.say-col', h('span.say-who.face', faceMark()), speechFlamy),
    h('div.say-emote', h('span.faint', 'Emote'), emote));
  store.on('speech', (list) => {
    const u = [...list].reverse().find(x => x.role === 'user'), f = [...list].reverse().find(x => x.role === 'flamy');
    setText(speechUser, u ? u.text : 'Nothing heard yet');
    speechUser.classList.toggle('faint', !u);
    setText(speechFlamy, f ? f.text : '—');
    speechFlamy.classList.toggle('faint', !f);
  }, { now: true });
  store.on('emote', (e) => setText(emote, e.name));

  // ---------- instruments ----------
  const pitchNum = h('span.big-num.num', '+0.00°');
  const pitchSub = h('span.inst-sub.num');
  const pitchCanvas = h('canvas.inst-canvas', { role: 'img', 'aria-label': 'Side view: Flamy tilting with measured pitch' });
  const pitchTile = h('section.card.inst.inst-pitch',
    h('div.inst-head', h('div', h('h2', 'Pitch'), pitchSub), pitchNum),
    h('div.inst-body', pitchCanvas));
  pitchInstrument(pitchCanvas);

  const odoSub = h('span.inst-sub.num');
  const odoCanvas = h('canvas.inst-canvas', { role: 'img', 'aria-label': 'Top-down odometry trail' });
  const odoTile = h('section.card.inst.inst-odo',
    h('div.inst-head', h('div', h('h2', 'Odometry'), odoSub),
      h('button.btn.btn-sm.btn-quiet', { onclick: resetTrail, title: 'Clear the trail' }, icon('reset'), 'Clear')),
    h('div.inst-body', odoCanvas));
  odometryView(odoCanvas);

  const wl = h('span.num'), wr = h('span.num');
  const wheelCanvas = h('canvas.inst-canvas', { role: 'img', 'aria-label': 'Wheel speeds, left and right, with commanded speed' });
  const wheelTile = h('section.card.inst.inst-wheels',
    h('div.inst-head', h('div', h('h2', 'Wheels'), h('span.inst-sub', 'mm/s'))),
    h('div.inst-body', wheelCanvas),
    h('div.wheel-legend', h('span', h('span.faint', 'L '), wl), h('span', h('span.faint', 'R '), wr)));
  wheelBars(wheelCanvas);

  const instruments = h('div.live-instr', pitchTile, odoTile, wheelTile);

  // ---------- drive ----------
  const srcTag = h('span.tag', 'Idle');
  const vOut = h('span.num', '0.00'), wOut = h('span.num', '0.00');
  const joy = joystick({ size: 184, onChange: (x, y) => setJoy(x, y) });
  const presetSeg = h('div.seg.seg-fill', { role: 'group', 'aria-label': 'Speed preset' },
    Object.entries(PRESETS).map(([id, p]) => h('button', { 'data-id': id, 'aria-pressed': 'false', onclick: () => setPreset(id) }, p.label)));
  store.on('preset', (id) => presetSeg.querySelectorAll('button').forEach(b => b.setAttribute('aria-pressed', String(b.dataset.id === id))), { now: true });
  const presetNote = h('span.faint.num');
  store.on('preset', (id) => { const p = PRESETS[id]; setText(presetNote, `${p.v.toFixed(2)} m/s · ${p.w.toFixed(1)} rad/s`); }, { now: true });
  const armHint = h('div.drive-hint', icon('info'), h('span', 'Not armed. Arm in the top bar to drive.'));
  const gpTag = h('span.tag', { hidden: true }, 'Gamepad');
  store.on('gamepad', (g) => { gpTag.hidden = !g?.connected; });

  const modeSeg = h('div.seg.seg-fill', { role: 'group', 'aria-label': 'Mode' },
    [['balance', 'Balance'], ['wheels_test', 'Wheels test'], ['calibrate_imu', 'Calibrate']].map(([m, l]) =>
      h('button', { 'data-mode': m, 'aria-pressed': 'false', onclick: () => send({ type: 'mode', mode: m }) }, l)));

  const driveCard = h('section.card.drive-card',
    h('div.card-head', h('h2', 'Drive'), gpTag, srcTag),
    h('div.card-body',
      h('div.joy-wrap', joy, armHint),
      h('div.drive-readout',
        h('div', h('span.faint', 'Linear'), h('div', vOut, h('span.unit', 'm/s'))),
        h('div', h('span.faint', 'Turn'), h('div', wOut, h('span.unit', 'rad/s')))),
      h('div.field-row', h('div.row-label', h('span', 'Speed'), presetNote), presetSeg),
      h('div.field-row', h('div.row-label', h('span', 'Mode')), modeSeg),
      h('p.drive-keys', h('span.kbd', 'W'), h('span.kbd', 'A'), h('span.kbd', 'S'), h('span.kbd', 'D'), h('span', 'or arrows, gamepad left stick, B to stop'))));

  store.on('drive', (d) => {
    setText(vOut, sfmt(d.v, 2)); setText(wOut, sfmt(d.w, 2));
    setText(srcTag, d.source ? d.source[0].toUpperCase() + d.source.slice(1) : 'Idle');
    srcTag.className = 'tag' + (d.source ? ' ember' : '');
    if (d.source && d.source !== 'joystick') joy.showInput(d.x || 0, d.y || 0);
    else if (!d.source) joy.showInput(0, 0);
  });
  store.on('robot', (s) => {
    const canDrive = s.state_name === 'balancing' || s.state_name === 'wheels_test';
    armHint.hidden = canDrive;
    if (!canDrive) setText(armHint.querySelector('span'), s.state_name === 'estop' ? 'E-stopped. Arm to resume.' : s.state_name === 'fallen' ? 'Fallen. Stand Flamy upright; it re-arms itself.' : s.state_name === 'armed_wait' ? 'Hold Flamy upright to start balancing.' : 'Not armed. Arm in the top bar to drive.');
    joy.classList.toggle('is-off', !canDrive);
    const mode = s.state_name === 'wheels_test' ? 'wheels_test' : s.state_name === 'calibrating' ? 'calibrate_imu' : (s.state_name === 'balancing' || s.state_name === 'armed_wait') ? 'balance' : '';
    modeSeg.querySelectorAll('button').forEach(b => b.setAttribute('aria-pressed', String(b.dataset.mode === mode)));
  });

  // ---------- telemetry ----------
  const T = {};
  const row = (k, label, unit) => { T[k] = h('span.num'); return h('div.tl-row', h('span.tl-label', label), h('span.tl-val', T[k], unit ? h('span.unit', unit) : null)); };
  const teleCard = h('section.card.tele-card',
    h('div.card-head', h('h2', 'Telemetry'), h('span.sub.num', { 'data-k': 'rx' })),
    h('div.card-body.tl-grid',
      row('rate', 'Pitch rate', '°/s'), row('yaw', 'Yaw rate', '°/s'),
      row('speed', 'Speed', 'mm/s'), row('cmd', 'Command', 'mm/s'),
      row('heading', 'Heading', '°'), row('loop', 'Loop', 'µs'),
      row('owner', 'Owner'), row('faults', 'Faults')));
  const rxEl = teleCard.querySelector('[data-k="rx"]');

  let lastV = -1;
  onFrame(() => {
    if (tele.version === lastV || !root.isConnected || root.hidden) return;
    lastV = tele.version;
    const s = tele.latest; if (!s) return;
    setText(pitchNum, sfmt(s.pitch_deg, 2) + '°');
    const tilt = store.get('params')?.max_tilt_deg ?? 8, fall = store.get('params')?.fall_angle_deg ?? 40;
    const ap = Math.abs(s.pitch_deg);
    pitchNum.dataset.tone = ap > fall * 0.75 ? 'danger' : ap > tilt ? 'warn' : '';
    setText(pitchSub, `target ${sfmt(s._target, 2)}°${tele.targetEstimated ? ' est.' : ''}`);
    setText(odoSub, `x ${sfmt(s.x_mm / 1000, 2)}  y ${sfmt(s.y_mm / 1000, 2)} m`);
    setText(wl, sfmt(s.v_left, 0).padStart(5, ' ')); setText(wr, sfmt(s.v_right, 0).padStart(5, ' '));
    setText(T.rate, sfmt(s.pitch_rate_dps, 1)); setText(T.yaw, sfmt(s.yaw_rate_dps, 1));
    setText(T.speed, sfmt((s.v_left + s.v_right) / 2, 0)); setText(T.cmd, sfmt(s.cmd_v, 0));
    setText(T.heading, sfmt(s.heading_deg, 1)); setText(T.loop, String(s.loop_us));
    setText(T.owner, OWNERS[s.owner] || String(s.owner));
    setText(T.faults, (s.fault_names || []).join(', ') || 'none');
    T.faults.classList.toggle('is-bad', !!(s.fault_names || []).length);
    setText(rxEl, `${Math.round(rxHz())} Hz`);
  });

  const left = h('div.live-main', camCard, speech, instruments);
  const right = h('div.live-side', driveCard, teleCard);
  const root = h('div.view-inner.live', left, right);

  store.on('phone', (p) => {
    const has = !!p?.connected;
    root.classList.toggle('no-phone', !has);
    camCard.hidden = !has; speech.hidden = !has;
  }, { now: true });

  return { el: root, title: 'Live' };
}
