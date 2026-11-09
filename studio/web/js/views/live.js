import { h, setText, replace, sfmt, fmt } from '../ui.js';
import { icon, faceMark } from '../icons.js';
import { store } from '../store.js';
import { tele, rxHz, resetTrail } from '../model.js';
import { onFrame } from '../frame.js';
import { send } from '../ws.js';
import { odometryView, wheelBars } from '../components/instruments.js';
import { instrumentHost } from '../plugins.js';
import { cameraView } from '../components/camera.js';
import { cadView } from '../components/cad_view.js';
import { joystick } from '../components/joystick.js';
import { PRESETS, setPreset, setJoy, presetFor } from '../drive.js';
import { human } from './common.js';

const GAITS = [['tripod', 'Tripod'], ['ripple', 'Ripple'], ['wave', 'Wave']];

const OWNERS = { 0: 'none', 1: 'phone', 2: 'studio', 3: 'robot', 4: 'sim', 5: 'gamepad' };

export function liveView(ws) {
  const id = ws.id, D = ws.desc();
  const holo = !!D.holonomic || (D.live?.controls || []).includes('strafe');
  const controls = new Set(D.live?.controls || ['drive']);
  // ---------- view stage: camera and the live CAD share one slot ----------
  // Narrow: one is the hero, the other a picture-in-picture you can swap. Wide (or by choice): side by side.
  // No phone: the CAD takes the whole slot.
  const camCanvas = h('canvas.cam-canvas', { 'aria-label': 'Phone rear camera with detections', role: 'img' });
  const camMeta = h('span.sub.num', '');
  const camEmpty = h('div.cam-wait', h('span', 'Waiting for the first frame…'));
  const cad = cadView(ws);
  const swap = (to, label) => h('button.btn.btn-icon.btn-sm.pane-swap', { title: `Show the ${label} large`, 'aria-label': `Show the ${label} large`, onclick: () => setMode(to) }, icon('arrowRight'));
  const camPane = h('div.stage-pane.pane-cam', h('div.cam-well', camCanvas, camEmpty), h('span.pane-tag', 'Camera'), swap('cam', 'camera'));
  const cadPane = h('div.stage-pane.pane-cad', h('div.ov-stage.live-cad-stage', cad.el), h('span.pane-tag', 'CAD'), swap('cad', 'CAD'));
  const stage = h('div.live-stage', camPane, cadPane);
  const MODES = [['cam', 'Camera'], ['cad', 'CAD'], ['split', 'Side by side']];
  const modeKey = `live.stage.${id}`;
  let mode = (() => { try { return localStorage.getItem(modeKey); } catch { return null; } })();
  if (!MODES.some(([m]) => m === mode)) mode = matchMedia('(min-width: 1800px) and (min-height: 1000px)').matches ? 'split' : 'cam';
  const stageSeg = h('div.seg.stage-seg', { role: 'group', 'aria-label': 'Camera and CAD layout' },
    MODES.map(([m, l]) => h('button', { 'data-m': m, 'aria-pressed': 'false', onclick: () => setMode(m) }, l)));
  const stageTitle = h('h2', 'CAD');
  function setMode(m) {
    mode = m; try { localStorage.setItem(modeKey, m); } catch { /* private window */ }
    renderMode();
  }
  function renderMode() {
    const phone = !root.classList.contains('no-phone');
    stage.dataset.mode = phone ? mode : 'cad-only';
    stageSeg.querySelectorAll('button').forEach(b => b.setAttribute('aria-pressed', String(b.dataset.m === mode)));
  }
  const camCard = h('section.card.cam-card', { 'aria-label': 'Camera and CAD' },
    h('div.card-head', stageTitle, stageSeg, camMeta),
    h('div.card-body.cam-body', stage));
  let camStats = '';
  cameraView(camCanvas, { onStats: ({ w, h: hh, fps }) => { camEmpty.hidden = true; camStats = `Rear camera · ${w}×${hh} · ${fps} fps`; if (!root.classList.contains('no-phone')) setText(camMeta, camStats); } });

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

  // ---------- instrument plugin (robots/<id>/ui/instrument.js) ----------
  const instEl = h('div.inst-plugin');
  const instTile = h('section.card.inst.inst-primary', instEl);
  let host = null;
  const mountInstrument = () => { host?.destroy(); host = instrumentHost(instEl, ws.desc()); };
  mountInstrument();
  let instUrl = D.live?.instrument_url;
  ws.on('descRev', () => { const u = ws.desc()?.live?.instrument_url; if (u !== instUrl) { instUrl = u; mountInstrument(); } });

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
  const instruments = h('div.live-instr', instTile, odoTile, wheelTile);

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

  const armHint = h('div.drive-hint', icon('info'), h('span', 'Not armed. Arm in the top bar to drive.'));
  const gpTag = h('span.tag', { hidden: true }, 'Gamepad');
  store.on('gamepad', (g) => { gpTag.hidden = !g?.connected; });

  const modeSeg = h('div.seg.seg-fill', { role: 'group', 'aria-label': 'Mode' },
    [['balance', 'Balance'], ['wheels_test', 'Wheels test'], ['calibrate_imu', 'Calibrate']].map(([m, l]) =>
      h('button', { 'data-mode': m, 'aria-pressed': 'false', onclick: () => send({ type: 'mode', mode: m }) }, l)));
  const terrains = D.sim?.terrains || [];
  const terrainSeg = h('div.seg.seg-fill', { role: 'group', 'aria-label': 'Terrain (simulation)' },
    terrains.map(t => h('button', { 'data-terrain': t, 'aria-pressed': String(t === 'flat'), onclick: () => send({ type: 'sim', action: 'terrain', name: t }) }, human(t))));
  ws.on('sim', (m) => terrainSeg.querySelectorAll('button').forEach(b => b.setAttribute('aria-pressed', String(b.dataset.terrain === (m?.terrain || 'flat')))), { now: true });
  const gaitSeg = h('div.seg.seg-fill', { role: 'group', 'aria-label': 'Gait' },
    GAITS.map(([g, l], i) => h('button', { 'data-gait': String(i), 'aria-pressed': String(i === 0), onclick: () => send({ type: 'param_set', id: 32, name: 'gait', value: i }) }, l)));
  ws.on('params', (ps) => {
    const g = Math.round(ps?.gait ?? 0);
    gaitSeg.querySelectorAll('button').forEach(b => b.setAttribute('aria-pressed', String(Number(b.dataset.gait) === g)));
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

  ws.on('drive', (d) => {
    setText(vOut, sfmt(d.v, 2));
    setText(wOut, holo ? sfmt(d.vy || 0, 2) : sfmt(d.w, 2));
    setText(srcTag, d.source ? d.source[0].toUpperCase() + d.source.slice(1) : 'Idle');
    srcTag.className = 'tag' + (d.source ? ' ember' : '');
    if (d.source && d.source !== 'joystick') joy.showInput(d.x || 0, d.y || 0);
    else if (!d.source) joy.showInput(0, 0);
  });
  ws.on('robot', (s) => {
    const canDrive = s.state_name === 'balancing' || s.state_name === 'wheels_test' || s.state_name === 'active';
    const name = ws.desc()?.name || 'the robot';
    armHint.hidden = canDrive;
    if (!canDrive) setText(armHint.querySelector('span'), s.state_name === 'estop' ? 'E-stopped. Arm to resume.'
      : s.state_name === 'fallen' ? (controls.has('mode') ? `Fallen. Stand ${name} upright; it re-arms itself.` : `${name} tipped over. Reset the sim or set it upright.`)
      : s.state_name === 'armed_wait' ? `Hold ${name} upright to start balancing.` : 'Not armed. Arm in the top bar to drive.');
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
    if (tele.version === lastV || !ws.active() || root.offsetParent === null) return;
    lastV = tele.version;
    const s = tele.latest; if (!s) return;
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

  // ---------- per robot (from the descriptor's live.controls) ----------
  root.dataset.robot = id;
  modeSeg.hidden = !controls.has('mode');
  terrainSeg.hidden = !controls.has('terrain') || !terrains.length;
  gaitSeg.hidden = !controls.has('gait');
  modeRow.hidden = modeSeg.hidden && terrainSeg.hidden && gaitSeg.hidden;
  setText(modeLabel, !terrainSeg.hidden ? 'Terrain' : !gaitSeg.hidden ? 'Gait' : 'Mode');
  setText(wheelTitle, holo ? 'Sides' : 'Wheels');
  setText(linearLabel, holo ? 'Forward' : 'Linear'); setText(turnLabel, holo ? 'Strafe' : 'Turn'); setText(turnUnit, holo ? 'm/s' : 'rad/s');
  replace(keysHint, holo
    ? [h('span.kbd', 'W'), h('span.kbd', 'S'), h('span', 'walk'), h('span.kbd', 'A'), h('span.kbd', 'D'), h('span', 'strafe'), h('span.kbd', 'Q'), h('span.kbd', 'E'), h('span', 'turn')]
    : [h('span.kbd', 'W'), h('span.kbd', 'A'), h('span.kbd', 'S'), h('span.kbd', 'D'), h('span', 'or arrows, gamepad left stick, B to stop')]);
  joy.setAttribute('aria-label', holo ? 'Joystick: up walks forward, sideways strafes' : 'Joystick: up drives forward, sideways turns');

  store.on('phone', (p) => {
    const has = !!p?.connected;
    root.classList.toggle('no-phone', !has);
    speech.hidden = !has; stageSeg.hidden = !has; stageTitle.hidden = has;
    setText(camMeta, has ? camStats : 'Design, moving with the robot');
    renderMode();
  }, { now: true });

  return { el: root, title: 'Live', destroy: () => { host?.destroy(); cad.destroy(); } };
}
