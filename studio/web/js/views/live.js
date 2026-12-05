import { h, setText, replace, sfmt, fmt, toast } from '../ui.js';
import { icon, faceMark } from '../icons.js';
import { bus, store } from '../store.js';
import { tele, rxHz, resetTrail, odo } from '../model.js';
import { onFrame } from '../frame.js';
import { send } from '../ws.js';
import { odometryView, wheelBars } from '../components/instruments.js';
import { instrumentHost } from '../plugins.js';
import { cameraView } from '../components/camera.js';
import { cadView } from '../components/cad_view.js';
import { joystick } from '../components/joystick.js';
import { PRESETS, setPreset, setJoy, presetFor } from '../drive.js';
import { human } from './common.js';
import { imuTile, driveBars, recoveryPanel } from '../components/recovery.js';
import { headPad } from '../components/head_pad.js';
import { movesPad } from '../components/moves_pad.js';
import { facePanel } from '../components/face_panel.js';
import { imu } from '../model.js';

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
  // the phone app's autopilot, while it reports (`phone_nav`): mode, blocked, free space left / centre / right
  const camNav = h('div.cam-nav', { hidden: true, role: 'status' });
  const camPane = h('div.stage-pane.pane-cam', h('div.cam-well', camCanvas, camEmpty, camNav), h('span.pane-tag', 'Camera'), swap('cam', 'camera'));
  const cadPane = h('div.stage-pane.pane-cad', h('div.ov-stage.live-cad-stage', cad.el), h('span.pane-tag', 'CAD'), swap('cad', 'CAD'));
  // the face (every robot wears the phone as its face): a third pane, shown by the Face tab or the stage control
  const face = facePanel(ws);
  const stage = h('div.live-stage', camPane, cadPane, face.pane);
  const MODES = [['cam', 'Camera'], ['cad', 'CAD'], ['face', 'Face'], ['split', 'Side by side']];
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
    stage.dataset.mode = mode === 'face' ? 'face' : phone ? mode : 'cad-only';
    const shown = mode === 'face' ? 'face' : phone ? mode : 'cad';
    stageSeg.querySelectorAll('button').forEach(b => {
      b.setAttribute('aria-pressed', String(b.dataset.m === shown));
      b.hidden = !phone && (b.dataset.m === 'cam' || b.dataset.m === 'split');
    });
  }
  const camCard = h('section.card.cam-card', { 'aria-label': 'Camera and CAD' },
    h('div.card-head', stageTitle, stageSeg, camMeta),
    h('div.card-body.cam-body', stage));
  let camStats = '';
  cameraView(camCanvas, { onStats: ({ w, h: hh, fps }) => { camEmpty.hidden = true; camStats = `${store.get('frame')?.camera === 'front' ? 'Front camera' : 'Rear camera'} · ${w}×${hh} · ${fps} fps`; if (!root.classList.contains('no-phone')) setText(camMeta, camStats); } });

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

  // IMU and odometry share the middle slot on robots that send IMU (one segmented control in each head)
  let midTab = 'imu';
  const midSegs = [];
  const midSeg = () => { const sg = h('div.seg.inst-seg', { role: 'tablist', 'aria-label': 'Instrument' },
    [['imu', 'IMU'], ['odo', 'Odometry']].map(([k, l]) => h('button', { type: 'button', role: 'tab', 'data-k': k, onclick: () => setMid(k) }, l))); midSegs.push(sg); return sg; };
  const imuT = imuTile({ tabs: midSeg() });
  const odoSub = h('span.inst-sub.num');
  const odoCanvas = h('canvas.inst-canvas', { role: 'img', 'aria-label': 'Top-down odometry trail' });
  const odoTile = h('section.card.inst.inst-odo',
    h('div.inst-head', h('div', h('h2', 'Odometry'), odoSub),
      h('div.inst-head-r', h('button.btn.btn-sm.btn-quiet.btn-icon', { onclick: resetTrail, title: 'Clear the trail', 'aria-label': 'Clear the trail' }, icon('reset')), midSeg())),
    h('div.inst-body', odoCanvas));
  function setMid(k) {
    midTab = k;
    for (const sg of midSegs) sg.querySelectorAll('button').forEach(b => { const on = b.dataset.k === k; b.setAttribute('aria-pressed', String(on)); b.setAttribute('aria-selected', String(on)); });
    imuT.el.classList.toggle('is-off', k !== 'imu');
    odoTile.classList.toggle('is-off', k !== 'odo');
  }
  odometryView(odoCanvas);

  const wl = h('span.num'), wr = h('span.num');
  const wheelCanvas = h('canvas.inst-canvas', { role: 'img', 'aria-label': 'Wheel speeds, left and right, with commanded speed' });
  const thrustCanvas = h('canvas.inst-canvas.thrust-canvas', { role: 'img', 'aria-label': 'Per wheel: measured speed and commanded thrust' });
  const wheelSub = h('span.inst-sub', 'mm/s');
  // robots that send ACTUATORS: speed (v) and thrust (a) per wheel, duty in the legend
  const A = {};
  for (const k of ['vl', 'vr', 'al', 'ar', 'dl', 'dr']) A[k] = h('span.num');
  const thrustLegend = h('div.thrust-legend',
    h('span.faint', ''), h('span.faint.tl-h', 'L'), h('span.faint.tl-h', 'R'),
    h('span.faint', 'v'), A.vl, A.vr, h('span.faint', 'a'), A.al, A.ar, h('span.faint', 'duty'), A.dl, A.dr);
  const wheelTile = h('section.card.inst.inst-wheels',
    h('div.inst-head', h('div', h('h2', 'Wheels'), wheelSub)),
    h('div.inst-body', wheelCanvas, thrustCanvas),
    h('div.wheel-legend', h('span', h('span.faint', 'L '), wl), h('span', h('span.faint', 'R '), wr)),
    thrustLegend);
  wheelBars(wheelCanvas);
  driveBars(thrustCanvas);

  const wheelTitle = wheelTile.querySelector('h2');
  const instruments = h('div.live-instr', instTile, imuT.el, odoTile, wheelTile);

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
  // the balance point: hold the robot upright where it balances, then store that pitch as pitch_trim_deg
  const uprightOut = h('span.faint.num');
  const uprightBtn = h('button.btn.btn-sm', { type: 'button', title: 'Disarmed: hold the robot still at its balance point, then press. The IMU can be mounted any way round: this pose becomes 0°.', onclick: () => send({ type: 'trim_here' }) }, icon('target'), 'Set upright here');
  // step 2 of the IMU mounting: which way is forward (lean it forward 10-30°, hold still, press)
  const forwardBtn = h('button.btn.btn-sm', { type: 'button', title: 'After Set upright: lean the robot forward 10-30°, hold it still, then press. Tells the robot which way is forward.', onclick: () => send({ type: 'trim_here', forward: true }) }, icon('chevron'), 'Set forward');
  // bench check: the wheels follow the lean (no balancing) — lean forward, both wheels must turn forward
  const tiltBtn = h('button.btn.btn-sm', { type: 'button', 'aria-pressed': 'false', title: 'Wheels in the air: lean the robot and the wheels follow the lean. Checks motor and IMU directions before balancing.',
    onclick: () => send({ type: 'tilt_test', on: tiltBtn.getAttribute('aria-pressed') !== 'true' }) }, icon('scale'), 'Tilt test');
  bus.on('tilt_test', (m) => { tiltBtn.setAttribute('aria-pressed', String(!!m.on)); setText(tiltBtn.lastChild, m.on ? 'Stop tilt test' : 'Tilt test'); });
  // bench check: each wheel alone, forward then back (a motor, wire or loose wheel that does not drive shows at once)
  const wheelBtn = h('button.btn.btn-sm', { type: 'button', title: 'Wheels in the air: runs the left wheel forward and back, then the right wheel. All four moves should be equally strong.',
    onclick: () => send({ type: 'wheel_check' }) }, icon('orbit'), 'Wheel check');
  bus.on('wheel_check', (m) => toast(m.step ? `Wheel check ${m.step}/${m.of}: ${m.name}` : 'Wheel check done', { tone: 'ok', ms: 2600 }));
  // DC motors: the duty at which each wheel starts to turn; sets the robot's deadband_dc from what it measures
  const startBtn = h('button.btn.btn-sm', { type: 'button', hidden: !/flamy_dc|flamy_shell/.test(id),
    title: 'Robot on the floor, resting on its body, hands off. Nudges each wheel until it just moves and sets the motor start duty (deadband_dc) from that. Run it after any change to the motors, driver or battery.',
    onclick: () => send({ type: 'motor_start', on: true }) }, icon('wave'), 'Motor start test');
  bus.on('motor_start', (m) => {
    if (m.step) return toast(`Motor start test ${m.step}/${m.of}: ${m.name}`, { tone: 'ok', ms: 2600 });
    toast(m.deadband != null ? `Motor start duty measured: deadband_dc set to ${m.deadband.toFixed(2)} (was ${m.was.toFixed(2)}). Save it on the Tune page.`
      : 'Motor start test ended without a result: see the log', { tone: m.deadband != null ? 'ok' : 'warn', ms: 8000 });
  });
  const uprightRow = h('div.field-row.upright-row', { hidden: !controls.has('mode') },
    h('div.row-label', h('span', 'Upright'), uprightOut), h('span.upright-btns', tiltBtn, wheelBtn, startBtn, uprightBtn, forwardBtn));
  // every armed run is recorded; its report lands here when the run ends
  bus.on('run_report', (m) => toast(`Run recorded: ${m.summary_line}`, { tone: (m.findings || []).some(f => /^(RUNAWAY|DIRECTION|SATURATION)/.test(f)) ? 'warn' : 'ok', ms: 6000 }));
  let trim = null;
  const renderUpright = (s) => {
    const p = s?.pitch_deg;
    setText(uprightOut, `${p == null ? '—' : `${p >= 0 ? '+' : ''}${Number(p).toFixed(1)}°`} now · ${trim == null ? '—' : `${trim >= 0 ? '+' : ''}${Number(trim).toFixed(1)}°`} set`);
  };
  ws.on('params', (ps) => { trim = ps?.pitch_trim_deg ?? trim; renderUpright(store.get('robot')); }, { now: true });
  bus.on('trim_result', (m) => toast(m.text, { tone: m.ok ? 'ok' : 'warn', ms: 4500 }));
  const keysHint = h('p.drive-keys');
  const keysMini = h('span.keys-mini', { title: 'Drive with W A S D or the arrow keys (also while the CAD view has focus; Shift + arrows orbit it)' },
    ['W', 'A', 'S', 'D'].map(k => h('span.kbd', k)), h('span.faint', '/'), ['←', '↑', '↓', '→'].map(k => h('span.kbd', k)));
  const linearLabel = h('span.faint', 'Linear'), turnLabel = h('span.faint', 'Turn'), turnUnit = h('span.unit', 'rad/s');

  const driveCard = h('section.card.drive-card',
    h('div.card-head', h('h2', 'Drive'), keysMini, gpTag, srcTag),
    h('div.card-body',
      h('div.joy-wrap', joy, armHint),
      h('div.drive-readout',
        h('div', linearLabel, h('div', vOut, h('span.unit', 'm/s'))),
        h('div', turnLabel, h('div', wOut, turnUnit))),
      h('div.field-row', h('div.row-label', h('span', 'Speed'), presetNote), presetSeg),
      modeRow,
      uprightRow,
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
    renderUpright(s);
    const canDrive = s.state_name === 'balancing' || s.state_name === 'wheels_test' || s.state_name === 'active';
    const name = ws.desc()?.name || 'the robot';
    armHint.hidden = canDrive;
    if (!canDrive) setText(armHint.querySelector('span'), s.state_name === 'estop' ? 'E-stopped. Arm to resume.'
      : s.state_name === 'getting_up' ? `${name} is getting up. Drive once it balances.`
      : s.state_name === 'resting' ? `Resting on the stand. Arm to get ${name} up.`
      : s.state_name === 'lowering' ? 'Lowering onto the stand.'
      : s.state_name === 'fallen' ? (controls.has('mode') ? `Fallen. Stand ${name} upright; it re-arms itself.` : `${name} tipped over. Reset the sim or set it upright.`)
      : s.state_name === 'armed_wait' ? `Hold ${name} upright on the floor to start balancing.` : 'Not armed. Arm in the top bar to drive.');
    joy.classList.toggle('is-off', !canDrive);
    const mode = s.state_name === 'wheels_test' ? 'wheels_test' : s.state_name === 'calibrating' ? 'calibrate_imu' : (s.state_name === 'balancing' || s.state_name === 'armed_wait') ? 'balance' : '';
    modeSeg.querySelectorAll('button').forEach(b => b.setAttribute('aria-pressed', String(b.dataset.mode === mode)));
  });

  // ---------- face tab: one panel, shown in whichever side card this robot has ----------
  let modeBeforeFace = null;
  function faceTab(on) {
    if (on && mode !== 'face') { modeBeforeFace = mode; setMode('face'); }
    else if (!on && mode === 'face' && modeBeforeFace) { setMode(modeBeforeFace); modeBeforeFace = null; }
  }
  const tabSeg = (label, tabs, pick) => h('div.seg.inst-seg', { role: 'tablist', 'aria-label': label },
    tabs.map(([k, l]) => h('button', { type: 'button', role: 'tab', 'data-k': k, onclick: () => pick(k) }, l)));
  const press = (sg, k) => sg.querySelectorAll('button').forEach(b => { const on = b.dataset.k === k; b.setAttribute('aria-pressed', String(on)); b.setAttribute('aria-selected', String(on)); });

  // ---------- telemetry ----------
  const T = {};
  const row = (k, label, unit) => { T[k] = h('span.num'); return h('div.tl-row', h('span.tl-label', label), h('span.tl-val', T[k], unit ? h('span.unit', unit) : null)); };
  const teleFace = h('div.card-body.rec-face', { hidden: true });
  const teleSeg = tabSeg('Telemetry and face', [['tele', 'Telemetry'], ['face', 'Face']], (k) => setTele(k, true));
  const teleCard = h('section.card.tele-card',
    h('div.card-head', teleSeg, h('span.sub.num', { 'data-k': 'rx' })), teleFace,
    h('div.card-body.tl-grid',
      row('rate', 'Pitch rate', '°/s'), row('yaw', 'Yaw rate', '°/s'),
      row('speed', 'Speed', 'mm/s'), row('cmd', 'Command', 'mm/s'),
      row('heading', 'Heading', '°'), row('loop', 'Loop', 'µs'),
      row('owner', 'Owner'), row('faults', 'Faults')));
  const rxEl = teleCard.querySelector('[data-k="rx"]');
  function setTele(k, user) { press(teleSeg, k); teleCard.classList.toggle('is-face', k === 'face'); teleFace.hidden = k !== 'face'; if (user) faceTab(k === 'face'); }
  setTele('tele');
  const teleGrid = teleCard.querySelector('.tl-grid');

  // ---------- stand & skills (robots that send ACTUATORS), sharing a card with the telemetry ----------
  const rec = recoveryPanel();
  const recPanel = h('div.card-body.rec-body.scroll-y', rec.el);
  const telePanel = h('div.card-body.rec-tele');
  // head (robots whose parameter table has the neck: Flamy 1 and 2) is a third tab of the same card. The server's
  // schema can arrive after this view is built, so the tab is created hidden and filled when the neck shows up.
  let head = null;
  const headPanel = h('div.card-body.rec-head', { hidden: true });
  const recFace = h('div.card-body.rec-face', { hidden: true });
  const recSeg = tabSeg('Side panel', [['rec', 'Stand & skills'], ['head', 'Head'], ['face', 'Face'], ['tele', 'Telemetry']], (k) => setSide(k, true));
  const headTab = recSeg.querySelector('[data-k="head"]');
  headTab.hidden = true;
  const ensureHead = () => {
    if (head) return;
    head = headPad(ws);
    if (!head) return;
    headPanel.append(head.el);
    headTab.hidden = false;
  };
  ws.on('descRev', ensureHead); ws.on('robotInfo', ensureHead);
  const recRx = h('span.sub.num');
  const recCard = h('section.card.recovery-card', { 'aria-label': 'Stand, skills, head and telemetry' }, h('div.card-head', recSeg, recRx), recPanel, headPanel, recFace, telePanel);
  function setSide(k, user) {
    press(recSeg, k);
    recPanel.hidden = k !== 'rec'; headPanel.hidden = k !== 'head'; recFace.hidden = k !== 'face'; telePanel.hidden = k !== 'tele';
    if (user) faceTab(k === 'face');
  }
  setSide('rec');
  ensureHead();

  // ---------- moves (robot.yaml `moves:`, e.g. the crab's emotes): a card with Moves / Telemetry tabs ----------
  // Like the head tab, it appears once the server's descriptor (which carries `moves`) has arrived: the view may be
  // built from the client-side fallback descriptor first.
  let mv = null;
  const mvTele = h('div.card-body.rec-tele', { hidden: true });
  const mvBody = h('div.card-body.mv-body');
  const mvFace = h('div.card-body.rec-face', { hidden: true });
  const mvSeg = tabSeg('Moves, face and telemetry', [['moves', 'Moves'], ['face', 'Face'], ['tele', 'Telemetry']], (k) => setMv(k, true));
  const mvRx = h('span.sub.num');
  const movesCard = h('section.card.moves-card', { 'aria-label': 'Moves and telemetry', hidden: true }, h('div.card-head', mvSeg, mvRx), mvBody, mvFace, mvTele);
  function setMv(k, user) {
    press(mvSeg, k);
    mvBody.hidden = k !== 'moves'; mvFace.hidden = k !== 'face'; mvTele.hidden = k !== 'tele';
    if (user) faceTab(k === 'face');
  }
  setMv('moves');
  const ensureMoves = () => {
    if (mv) return;
    const d = ws.desc();
    if (!(d?.live?.controls || []).includes('moves') || !(d.moves || []).length) return;
    mv = movesPad(ws);
    if (!mv) return;
    mvBody.append(mv.el);
    movesCard.hidden = false;
    applyCaps();
  };
  onFrame(() => { if (mv && ws.active() && movesCard.offsetParent !== null) setText(mvRx, `${Math.round(rxHz())} Hz`); });

  let lastV = -1;
  onFrame(() => {
    if (tele.version === lastV || !ws.active() || root.offsetParent === null) return;
    lastV = tele.version;
    const s = tele.latest; if (!s) return;
    { const o = odo.latest;     // Studio's calibrated odometry; without encoders the distance is the commanded one
      setText(odoSub, o ? `${s.speed_est ? 'est. ' : ''}x ${sfmt(o.x, 2)}  y ${sfmt(o.y, 2)} m · ${o.trip_m.toFixed(2)} m${o.revs_left != null ? ` · ${((Math.abs(o.revs_left) + Math.abs(o.revs_right)) / 2).toFixed(1)} rev` : ''}`
        : s.speed_est ? 'no wheel encoders: position not measured' : `x ${sfmt(s.x_mm / 1000, 2)}  y ${sfmt(s.y_mm / 1000, 2)} m`); }
    setText(wl, sfmt(s.v_left, 0).padStart(5, ' ')); setText(wr, sfmt(s.v_right, 0).padStart(5, ' '));
    setText(T.rate, sfmt(s.pitch_rate_dps, 1)); setText(T.yaw, sfmt(s.yaw_rate_dps, 1));
    setText(T.speed, s.speed_est ? `${sfmt((s.v_left + s.v_right) / 2, 0)} (cmd)` : sfmt((s.v_left + s.v_right) / 2, 0)); setText(T.cmd, sfmt(s.cmd_v, 0));
    setText(T.heading, sfmt(s.heading_deg, 1)); setText(T.loop, String(s.loop_us));
    setText(T.owner, OWNERS[s.owner] || String(s.owner));
    setText(T.faults, (s.fault_names || []).join(', ') || 'none');
    T.faults.classList.toggle('is-bad', !!(s.fault_names || []).length);
    setText(rxEl, `${Math.round(rxHz())} Hz`); setText(recRx, `${Math.round(rxHz())} Hz`);
    if (imu.act) {
      const a = imu.act, f1 = (v) => (v == null ? '—' : sfmt(v, 1)), pc = (v) => (v == null ? '—' : `${Math.round(v * 100)}%`);
      setText(A.vl, sfmt(s.v_left, 0)); setText(A.vr, sfmt(s.v_right, 0));
      setText(A.al, f1(a.thrust_l)); setText(A.ar, f1(a.thrust_r)); setText(A.dl, pc(a.duty_l)); setText(A.dr, pc(a.duty_r));
    }
  });

  const left = h('div.live-main', camCard, speech, instruments);
  const right = h('div.live-side', driveCard, recCard, movesCard, teleCard);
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
    : [h('span.kbd', 'W'), h('span.kbd', 'A'), h('span.kbd', 'S'), h('span.kbd', 'D'), h('span', 'or arrows, or a PS4 controller (buttons on the Controller page)')]);
  joy.setAttribute('aria-label', holo ? 'Joystick: up walks forward, sideways strafes' : 'Joystick: up drives forward, sideways turns');

  // IMU / ACTUATORS appear when the robot sends them (Flamy); other robots keep the classic layout
  const applyCaps = () => {
    const hasImu = !!store.get('hasImu'), hasAct = !!store.get('hasAct');
    root.classList.toggle('has-imu', hasImu); root.classList.toggle('has-act', hasAct);
    imuT.el.hidden = !hasImu;
    if (!hasImu) { odoTile.classList.remove('is-off'); for (const sg of midSegs) sg.hidden = true; }
    else { for (const sg of midSegs) sg.hidden = false; setMid(midTab); }
    recCard.hidden = !hasAct; teleCard.hidden = hasAct || !!mv;
    const home = hasAct ? telePanel : mv ? mvTele : teleCard;
    if (teleGrid.parentElement !== home) home.append(teleGrid);
    const faceHome = hasAct ? recFace : mv ? mvFace : teleFace;
    if (face.el.parentElement !== faceHome) faceHome.append(face.el);
    setText(wheelSub, hasAct ? 'speed v · thrust a' : 'mm/s');
  };
  ws.on('hasImu', applyCaps); ws.on('hasAct', applyCaps);
  applyCaps();
  ws.on('descRev', ensureMoves);
  ensureMoves();

  let navTimer = 0;
  const cap = (s) => { s = String(s || ''); return s ? s[0].toUpperCase() + s.slice(1) : ''; };
  const offNav = store.on('phoneNav', (n) => {
    clearTimeout(navTimer);
    if (!n || !n.mode || n.mode === 'off') { camNav.hidden = true; return; }
    const fr = Array.isArray(n.free) && n.free.length === 3 ? n.free : null;
    replace(camNav,
      h('span.faint', 'Autopilot'), h('span', cap(n.mode)),
      n.blocked ? h('span.tag.danger', 'Blocked') : n.status ? h('span.faint', cap(String(n.status).replace(/_/g, ' '))) : null,
      fr ? h('span.num', { title: 'How open the floor ahead looks to the phone: left, centre, right (100% = clear as far as it can see)' }, `Open L ${Math.round(fr[0] * 100)}% · C ${Math.round(fr[1] * 100)}% · R ${Math.round(fr[2] * 100)}%`) : null);
    camNav.title = n.reason || '';
    camNav.hidden = false;
    navTimer = setTimeout(() => { camNav.hidden = true; }, 2500);   // stale: the phone stopped reporting
  });

  // a camera to show: the phone app (native or web), or the phone's face page with its camera on (web/face.html)
  function applyPhone() {
    const app = !!store.get('phone')?.connected;
    const has = app || (store.get('faceDisplays')?.displays || []).some(d => d.sensors?.camera === 'on')
      || (store.get('phone')?.web || []).some(d => d.sensors?.camera === 'on');
    root.classList.toggle('no-phone', !has);
    speech.hidden = !app; stageTitle.hidden = true;
    setText(camMeta, has ? camStats : 'Design, moving with the robot');
    renderMode();
  }
  store.on('phone', applyPhone, { now: true });
  store.on('faceDisplays', applyPhone, { now: true });

  return { el: root, title: 'Live', destroy: () => { offNav?.(); clearTimeout(navTimer); host?.destroy(); cad.destroy(); imuT.destroy(); rec.destroy(); head?.destroy(); mv?.destroy(); face.destroy(); } };
}
