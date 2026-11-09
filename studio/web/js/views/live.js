import { h, setText, replace, sfmt, fmt } from '../ui.js';
import { icon, faceMark } from '../icons.js';
import { store } from '../store.js';
import { tele, rxHz, resetTrail } from '../model.js';
import { onFrame } from '../frame.js';
import { send } from '../ws.js';
import { pitchInstrument, odometryView, wheelBars } from '../components/instruments.js';
import { cameraView } from '../components/camera.js';
import { joystick } from '../components/joystick.js';
import { PRESETS, setPreset, setJoy, presetFor } from '../drive.js';
import { roverSchematic, crabDiagram } from '../components/robot_instruments.js';
import { robot, isHolonomic } from '../robots.js';
import { TERRAINS } from '../data/rover.js';
import { GAITS } from '../data/crab.js';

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

  pitchTile.classList.add('inst-primary');
  pitchTile.dataset.robot = 'flamy';

  // rover: suspension side view + attitude
  const rvPitch = h('span.num', '+0.0°'), rvRoll = h('span.num', '—');
  const rvCanvas = h('canvas.inst-canvas', { role: 'img', 'aria-label': 'Side view: rover body, both inverted-V bogies and the wheel pairs, articulated from the joint angles' });
  const rvSub = h('span.inst-sub', 'Bogies and wheel pairs, live from joints');
  const roverTile = h('section.card.inst.inst-primary', { 'data-robot': 'rover' },
    h('div.inst-head', h('div', h('h2', 'Suspension'), rvSub),
      h('div.attitude', { 'aria-label': 'Attitude' },
        h('div', h('span.faint', 'Pitch'), rvPitch),
        h('div', { title: 'FWP1 STATE carries pitch only. Roll appears when the telemetry includes it.' }, h('span.faint', 'Roll'), rvRoll))),
    h('div.inst-body', rvCanvas));
  roverSchematic(rvCanvas);

  // crab: top-down legs
  const cbGait = h('span.inst-sub', 'Six legs, top view');
  const cbDown = h('span.big-num.num', '6');
  const cbCanvas = h('canvas.inst-canvas', { role: 'img', 'aria-label': 'Top view: crab body and six legs from the joint angles; planted feet filled, lifted legs in orange' });
  const crabTile = h('section.card.inst.inst-primary', { 'data-robot': 'crab' },
    h('div.inst-head', h('div', h('h2', 'Legs'), cbGait),
      h('div.feet-down', h('span.faint', 'feet down'), cbDown)),
    h('div.inst-body', cbCanvas),
    h('div.leg-legend', h('span', h('i.lg-stance'), 'planted'), h('span', h('i.lg-swing'), 'swinging'), h('span', h('i.lg-poly'), 'support polygon')));
  crabDiagram(cbCanvas, { onLegs: (legs) => setText(cbDown, String(legs.filter(l => l.stance).length)) });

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

  const wheelTitle = wheelTile.querySelector('h2');
  const instruments = h('div.live-instr', pitchTile, roverTile, crabTile, odoTile, wheelTile);

  // ---------- drive ----------
  const srcTag = h('span.tag', 'Idle');
  const vOut = h('span.num', '0.00'), wOut = h('span.num', '0.00');
  const joy = joystick({ size: 184, onChange: (x, y) => setJoy(x, y) });
  const presetSeg = h('div.seg.seg-fill', { role: 'group', 'aria-label': 'Speed preset' },
    Object.entries(PRESETS).map(([id, p]) => h('button', { 'data-id': id, 'aria-pressed': 'false', onclick: () => setPreset(id) }, p.label)));
  store.on('preset', (id) => presetSeg.querySelectorAll('button').forEach(b => b.setAttribute('aria-pressed', String(b.dataset.id === id))), { now: true });
  const presetNote = h('span.faint.num');
  const renderPresetNote = () => { const p = presetFor(); setText(presetNote, `${p.v.toFixed(2)} m/s · ${p.w.toFixed(1)} rad/s`); };
  store.on('preset', renderPresetNote, { now: true });
  store.on('robotId', renderPresetNote);
  const armHint = h('div.drive-hint', icon('info'), h('span', 'Not armed. Arm in the top bar to drive.'));
  const gpTag = h('span.tag', { hidden: true }, 'Gamepad');
  store.on('gamepad', (g) => { gpTag.hidden = !g?.connected; });

  const modeSeg = h('div.seg.seg-fill', { role: 'group', 'aria-label': 'Mode' },
    [['balance', 'Balance'], ['wheels_test', 'Wheels test'], ['calibrate_imu', 'Calibrate']].map(([m, l]) =>
      h('button', { 'data-mode': m, 'aria-pressed': 'false', onclick: () => send({ type: 'mode', mode: m }) }, l)));
  const terrainSeg = h('div.seg.seg-fill', { role: 'group', 'aria-label': 'Terrain (simulation)' },
    TERRAINS.map(([t, l]) => h('button', { 'data-terrain': t, 'aria-pressed': String(t === 'flat'), onclick: () => send({ type: 'sim', action: 'terrain', name: t }) }, l)));
  store.on('sim', (m) => terrainSeg.querySelectorAll('button').forEach(b => b.setAttribute('aria-pressed', String(b.dataset.terrain === (m?.terrain || 'flat')))), { now: true });
  const gaitSeg = h('div.seg.seg-fill', { role: 'group', 'aria-label': 'Gait' },
    GAITS.map(([g, l], i) => h('button', { 'data-gait': String(i), 'aria-pressed': String(i === 0), onclick: () => send({ type: 'param_set', id: 32, name: 'gait', value: i }) }, l)));
  store.on('params', (ps) => {
    const g = Math.round(ps?.gait ?? 0);
    gaitSeg.querySelectorAll('button').forEach(b => b.setAttribute('aria-pressed', String(Number(b.dataset.gait) === g)));
    if (store.get('robotId') === 'crab') setText(cbGait, `${GAITS[g]?.[1] || 'Tripod'} gait · top view`);
  }, { now: true });
  const modeLabel = h('span', 'Mode');
  const modeRow = h('div.field-row', h('div.row-label', modeLabel), modeSeg, terrainSeg, gaitSeg);
  const keysHint = h('p.drive-keys');
  const linearLabel = h('span.faint', 'Linear'), turnLabel = h('span.faint', 'Turn'), turnUnit = h('span.unit', 'rad/s');

  const driveCard = h('section.card.drive-card',
    h('div.card-head', h('h2', 'Drive'), gpTag, srcTag),
    h('div.card-body',
      h('div.joy-wrap', joy, armHint),
      h('div.drive-readout',
        h('div', linearLabel, h('div', vOut, h('span.unit', 'm/s'))),
        h('div', turnLabel, h('div', wOut, turnUnit))),
      h('div.field-row', h('div.row-label', h('span', 'Speed'), presetNote), presetSeg),
      modeRow,
      keysHint));

  store.on('drive', (d) => {
    setText(vOut, sfmt(d.v, 2));
    setText(wOut, isHolonomic() ? sfmt(d.vy || 0, 2) : sfmt(d.w, 2));
    setText(srcTag, d.source ? d.source[0].toUpperCase() + d.source.slice(1) : 'Idle');
    srcTag.className = 'tag' + (d.source ? ' ember' : '');
    if (d.source && d.source !== 'joystick') joy.showInput(d.x || 0, d.y || 0);
    else if (!d.source) joy.showInput(0, 0);
  });
  store.on('robot', (s) => {
    const canDrive = s.state_name === 'balancing' || s.state_name === 'wheels_test' || s.state_name === 'active';
    const name = robot()?.name || 'the robot';
    armHint.hidden = canDrive;
    if (!canDrive) setText(armHint.querySelector('span'), s.state_name === 'estop' ? 'E-stopped. Arm to resume.'
      : s.state_name === 'fallen' ? (store.get('robotId') === 'flamy' ? 'Fallen. Stand Flamy upright; it re-arms itself.' : `${name} tipped over. Reset the sim or set it upright.`)
      : s.state_name === 'armed_wait' ? 'Hold Flamy upright to start balancing.' : 'Not armed. Arm in the top bar to drive.');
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
    setText(rvPitch, sfmt(s.pitch_deg, 1) + '°');
    setText(rvRoll, Number.isFinite(s.roll_deg) ? sfmt(s.roll_deg, 1) + '°' : 'n/a');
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

  // ---------- per robot ----------
  function applyRobot(id) {
    const holo = isHolonomic();
    root.dataset.robot = id;
    for (const t of [pitchTile, roverTile, crabTile]) t.hidden = t.dataset.robot !== (['rover', 'crab'].includes(id) ? id : 'flamy');
    modeSeg.hidden = id !== 'flamy'; terrainSeg.hidden = id !== 'rover'; gaitSeg.hidden = id !== 'crab';
    modeRow.hidden = !['flamy', 'rover', 'crab'].includes(id);
    setText(modeLabel, id === 'rover' ? 'Terrain' : id === 'crab' ? 'Gait' : 'Mode');
    setText(wheelTitle, id === 'crab' ? 'Sides' : 'Wheels');
    setText(linearLabel, holo ? 'Forward' : 'Linear'); setText(turnLabel, holo ? 'Strafe' : 'Turn'); setText(turnUnit, holo ? 'm/s' : 'rad/s');
    replace(keysHint, holo
      ? [h('span.kbd', 'W'), h('span.kbd', 'S'), h('span', 'walk'), h('span.kbd', 'A'), h('span.kbd', 'D'), h('span', 'strafe'), h('span.kbd', 'Q'), h('span.kbd', 'E'), h('span', 'turn')]
      : [h('span.kbd', 'W'), h('span.kbd', 'A'), h('span.kbd', 'S'), h('span.kbd', 'D'), h('span', 'or arrows, gamepad left stick, B to stop')]);
    joy.setAttribute('aria-label', holo ? 'Joystick: up walks forward, sideways strafes' : 'Joystick: up drives forward, sideways turns');
  }
  store.on('robotId', applyRobot);

  store.on('phone', (p) => {
    const has = !!p?.connected;
    root.classList.toggle('no-phone', !has);
    camCard.hidden = !has; speech.hidden = !has;
  }, { now: true });

  applyRobot(store.get('robotId'));
  return { el: root, title: 'Live' };
}
