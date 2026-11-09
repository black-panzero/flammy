import { h, setText, replace, copyText } from '../ui.js';
import { icon } from '../icons.js';
import { store } from '../store.js';
import { FLAMY, BOARD_LABELS, PIN_LABELS, DOCS } from '../data/flamy.js';
import { robotList, robot, robotGlyph, paramsFor } from '../robots.js';
import { send, isDemo } from '../ws.js';
import { setActive } from '../robots.js';

const NS = 'http://www.w3.org/2000/svg';
function svg(vb, inner, label) {
  const s = document.createElementNS(NS, 'svg');
  s.setAttribute('viewBox', vb); s.setAttribute('role', 'img'); s.setAttribute('aria-label', label);
  s.innerHTML = inner; return s;
}
// Line drawings of each robot, side view. Same stroke language as the icons.
const ART = {
  flamy: () => svg('0 0 120 120', `<g fill="none" stroke="currentColor" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round">
    <rect x="55.5" y="12" width="5" height="46" rx="2"/><path d="M53 58h10v5H53z"/><rect x="45" y="62" width="26" height="36" rx="5"/>
    <circle cx="58" cy="100" r="13"/><circle cx="58" cy="100" r="2.5"/><path d="M20 113.5h80"/></g>
    <rect x="60" y="20" width="1.5" height="9" fill="var(--ember)"/>`, 'Flamy, side view'),
  rover: () => svg('0 0 120 120', `<g fill="none" stroke="currentColor" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round">
    <rect x="22" y="46" width="76" height="18" rx="4"/><path d="M88 46V32M84 22l4 10"/>
    <path d="M38 60 27 78M38 60l11 18M82 60 71 78M82 60l11 18M21 82l12-4M43 82l12-4M65 82l12-4M87 82l12-4"/>
    <circle cx="21" cy="88" r="5.5"/><circle cx="33" cy="88" r="5.5"/><circle cx="44" cy="88" r="5.5"/><circle cx="56" cy="88" r="5.5"/>
    <circle cx="65" cy="88" r="5.5"/><circle cx="77" cy="88" r="5.5"/><circle cx="88" cy="88" r="5.5"/><circle cx="100" cy="88" r="5.5"/><path d="M10 94.5h100"/></g>`, 'Rover, side view'),
  crab: () => svg('0 0 120 120', `<g fill="none" stroke="currentColor" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round">
    <circle cx="60" cy="60" r="17"/><rect x="51" y="54" width="18" height="10" rx="2"/>
    ${[30, 90, 150, 210, 270, 330].map(a => { const r = Math.PI / 180 * (a - 90), c = Math.cos(r), sn = Math.sin(r), p = (d) => `${(60 + c * d).toFixed(1)} ${(60 + sn * d).toFixed(1)}`; return `<path d="M${p(17)}L${p(30)}L${p(41)}"/><circle cx="${(60 + c * 46).toFixed(1)}" cy="${(60 + sn * 46).toFixed(1)}" r="2.5"/>`; }).join('')}</g>`, 'Crab, top view'),
};

const PART_NAMES = { drive_motors: 'Drive motors', servos: 'Servos', bus: 'Servo bus adapter', motors: 'Motors', drivers: 'Stepper drivers', alt_motors: 'DC gearmotors', imu: 'IMU', mcu: 'MCU', battery: 'Battery', regulator: 'Regulator', phone: 'Phone', wheels: 'Wheels' };

function pickRender(list = []) {
  return list.find(u => /front34/.test(u)) || list.find(u => !/exploded/.test(u)) || list[0];
}
function artFor(r) {
  const url = pickRender(r.renders);
  if (!url) return (ART[r.id] || ART.flamy)();
  const img = h('img', { src: url, alt: `${r.name} CAD render`, loading: 'lazy', decoding: 'async' });
  img.addEventListener('error', () => img.replaceWith((ART[r.id] || ART.flamy)()), { once: true });
  return img;
}
const HUMAN = (k) => k.replace(/_/g, ' ').replace(/^./, c => c.toUpperCase());

export function builderView() {
  let robot = FLAMY, detailId = null; // null = follow the active robot until a card is chosen
  let board = 'esp32', driveKind = 'stepper';

  const cardsEl = h('div.robot-cards');
  const detail = h('div.robot-detail');

  const shownId = () => detailId || store.get('robotId') || 'flamy';
  function robotCard(r) {
    const active = r.id === store.get('robotId'), shown = r.id === shownId();
    const fw = r.firmware?.status || (r.id === 'flamy' ? 'compiles' : 'planned');
    const simTag = r.sim_available === false ? h('span.tag', { title: r.sim_error || '' }, 'Sim pending') : null;
    return h('button.card.robot-card' + (shown ? '.is-shown' : ''), { type: 'button', 'aria-pressed': String(shown), onclick: () => { detailId = r.id; render(); } },
      h('div.robot-art', artFor(r)),
      h('div.robot-info',
        h('div.robot-title', h('span.robot-glyph', robotGlyph(r.id)), h('h2', r.name), active ? h('span.tag.ember', 'Active') : null, simTag),
        h('p.faint', r.tagline || HUMAN(r.kind || '')),
        h('div.caps', (r.capabilities || []).slice(0, 5).map(c => h('span.cap', c.replace(/_/g, ' ')))),
        h('p.planned-note', h('span.mono', `robots/${r.id}/robot.yaml · v${r.version || '0.1.0'}`), h('span', ` · firmware ${fw}`))));
  }

  function render() {
    const fromServer = robotList().find(r => r.id === 'flamy');
    robot = { ...FLAMY, ...(fromServer || {}), components: fromServer?.components || FLAMY.components, firmware: fromServer?.firmware || FLAMY.firmware, physical: fromServer?.physical || FLAMY.physical };
    replace(cardsEl, robotList().map(robotCard));
    const id = shownId();
    if (id === 'flamy') renderDetail(); else renderOther(robotList().find(r => r.id === id) || robot);
  }

  // ---------------------------------------------------------------- rover / crab / any manifest robot
  function renderOther(r) {
    const comps = Object.entries(r.components || {});
    let total = 0;
    const bomRows = comps.map(([key, c]) => {
      const qty = c.count || 1, line = c.mass != null ? c.mass * qty : null;
      if (line != null) total += line;
      return h('tr', h('td', h('div.bom-name', key === 'drivers' ? 'Motor drivers' : PART_NAMES[key] || HUMAN(key)), h('div.faint.bom-type', c.type), c.note ? h('div.faint.bom-type', c.note) : null),
        h('td.r.mono', String(qty)), h('td.r.mono', c.mass != null ? String(c.mass) : '—'), h('td.r.mono', line == null ? '—' : String(line)));
    });
    const bom = h('section.card.bom',
      h('div.card-head', h('h2', 'Components'), h('span.sub', 'masses in grams; blanks are not weighed yet')),
      h('div.card-body', h('table.table',
        h('thead', h('tr', h('th', 'Part'), h('th.r', 'Qty'), h('th.r', 'Each'), h('th.r', 'Total'))), h('tbody', bomRows),
        h('tfoot', h('tr', h('td', h('strong', 'Known mass')), h('td'), h('td'), h('td.r.mono', h('strong', `${total} g`)))))));

    const phys = Object.entries(r.physical || {}).filter(([, v]) => typeof v === 'number');
    const dims = h('section.card.dims',
      h('div.card-head', h('h2', 'Geometry'), h('span.sub', 'nominal, refined by CAD')),
      h('div.card-body.dim-grid', [...phys.map(([k, v]) => [HUMAN(k), `${v} mm`]),
        ['Max speed', `${r.drive?.max_speed_m_s} m/s`], ['Max turn', `${r.drive?.max_turn_rad_s} rad/s`], ['Drive', HUMAN(r.drive?.interface || '—')]]
        .map(([k, v]) => h('div.dim', h('span.faint', k), h('span.num', v)))));

    // joints, in JOINTS message order
    const joints = r.joints || [];
    let jointBody;
    if (r.id === 'crab' && joints.length === 18) {
      const angles = r.layout?.leg_angles_deg || [];
      jointBody = h('table.table', h('thead', h('tr', h('th', 'Leg'), h('th.r', 'Angle'), h('th', 'Coxa'), h('th', 'Femur'), h('th', 'Tibia'))),
        h('tbody', [0, 1, 2, 3, 4, 5].map(i => h('tr', h('td', `Leg ${i}`), h('td.r.mono', `${angles[i] ?? '—'}°`),
          ...[0, 1, 2].map(k => h('td.mono.faint', `#${i * 3 + k}`))))));
    } else {
      jointBody = h('ol.joint-list', joints.map((j, i) => h('li', h('span.mono.faint', String(i)), h('span.mono', j))));
    }
    const jointsCard = h('section.card.joints-card',
      h('div.card-head', h('h2', 'Joints'), h('span.sub', `${joints.length} · JOINTS order, radians`)),
      h('div.card-body', joints.length ? jointBody : h('p.faint', 'No articulated joints.'),
        h('p.faint.pin-foot', r.id === 'rover' ? 'Passive suspension: + = nose up. Bogies pivot on the body, pairs on the bogie legs.'
          : r.id === 'crab' ? 'Coxa yaw (+ CCW from above), femur (+ lifts), tibia (+ folds down). All zero = leg flat and straight.' : '')));

    const params = paramsFor(r.id);
    const paramsCard = h('section.card.params-card',
      h('div.card-head', h('h2', 'Parameters'), h('span.sub', 'ids 32+, edited live in Tune')),
      h('div.card-body', h('table.table',
        h('thead', h('tr', h('th', 'Id'), h('th', 'Name'), h('th.r', 'Default'), h('th.r', 'Range'), h('th', 'Unit'))),
        h('tbody', params.map(p => h('tr', h('td.mono.faint', String(p.id)), h('td', h('div', p.label), h('div.faint.mono.bom-type', p.name)),
          h('td.r.mono', String(p.default)), h('td.r.mono', `${p.min} – ${p.max}`), h('td.faint', p.unit || '')))))));

    // firmware: planned, said plainly, with the pin plan the manifest already commits to
    const boards = r.firmware?.boards || {};
    const pinTables = Object.entries(boards).map(([id, b]) => h('div.fw-board',
      h('div.pin-meta', h('span.faint', BOARD_LABELS[id] || id), h('span.faint', 'PlatformIO env'), h('span.mono', b.pio_env || '—')),
      h('table.table', h('thead', h('tr', h('th', 'Function'), h('th', 'Pin'))),
        h('tbody', Object.entries(b).filter(([k, v]) => k !== 'pio_env' && typeof v === 'number').map(([k, v]) =>
          h('tr', h('td', (PIN_LABELS[k] || [HUMAN(k)])[0]), h('td.mono', /baud/.test(k) ? `${v} baud` : `GPIO ${v}`)))))));
    const fwCard = h('section.card.fw-card',
      h('div.card-head', h('h2', 'Firmware'), h('span.tag', HUMAN(r.firmware?.status || 'planned'))),
      h('div.card-body',
        h('p.fw-empty', `No ${r.name} firmware yet. It will reuse Flamy's FWP1, safety and link code; the pin plan below is from the manifest and nothing has been flashed.`),
        r.firmware?.servo_ids ? h('p.faint.pin-foot', h('span', 'Servo ids: '), h('span.mono', r.firmware.servo_ids)) : null,
        pinTables));

    const sim = r.sim || {};
    const simCard = h('section.card.sim-card',
      h('div.card-head', h('h2', 'Simulation'), r.sim_available === false ? h('span.tag', 'Pending') : h('span.tag.ok', 'Ready')),
      h('div.card-body',
        h('div.dim-grid.sim-grid', [['Class', `${sim.module || '—'}.${sim.class || ''}`], ['Model', sim.mjcf || '—']].map(([k, v]) => h('div.dim', h('span.faint', k), h('span.mono', v)))),
        r.sim_available === false ? h('p.faint.pin-foot', `Not ready: ${r.sim_error || 'unavailable'}.`) : null));

    const isActive = r.id === store.get('robotId');
    const makeActive = isActive ? h('span.tag.ember', 'Active in Studio') : h('button.btn.btn-sm', { onclick: () => selectActive(r.id) }, robotGlyph(r.id), `Make ${r.name} active`);
    replace(detail,
      h('div.detail-head', h('h2', r.name), h('span.faint', `${r.kind} · v${r.version || '0.1.0'}`), h('span.grow'), makeActive),
      h('div.builder-grid', h('div.builder-col', bom, dims, simCard), h('div.builder-col', jointsCard, paramsCard, fwCard)));
  }

  function selectActive(id) {
    if (!send({ type: 'robot', action: 'select', id }) || isDemo()) setActive(id);
  }

  function renderDetail() {
    // ---- BOM
    const comps = Object.entries(robot.components || {});
    let total = 0;
    const bomRows = comps.map(([key, c]) => {
      const qty = c.count || (key === 'wheels' ? 2 : 1), alt = key === 'alt_motors';
      const line = c.mass != null ? c.mass * qty : null;
      if (!alt && line != null) total += line;
      return h('tr' + (alt ? '.is-alt' : ''),
        h('td', h('div.bom-name', PART_NAMES[key] || key.replace(/_/g, ' '), alt ? h('span.tag', 'alternative') : null), h('div.faint.bom-type', c.type)),
        h('td.r.mono', String(qty)),
        h('td.r.mono', c.mass != null ? String(c.mass) : '—'),
        h('td.r.mono', line == null ? '—' : alt ? h('span.faint', String(line)) : String(line)));
    });
    const bom = h('section.card.bom',
      h('div.card-head', h('h2', 'Components'), h('span.sub', 'masses in grams, used for inertia')),
      h('div.card-body', h('table.table',
        h('thead', h('tr', h('th', 'Part'), h('th.r', 'Qty'), h('th.r', 'Each'), h('th.r', 'Total'))),
        h('tbody', bomRows),
        h('tfoot', h('tr', h('td', h('strong', 'Total mass')), h('td'), h('td'), h('td.r.mono', h('strong', `${total} g`)))))));

    const P = robot.physical || {};
    const dims = h('section.card.dims',
      h('div.card-head', h('h2', 'Geometry'), h('span.sub', 'nominal, refined by CAD')),
      h('div.card-body.dim-grid', [
        ['Wheel', `${P.wheel_diameter} × ${P.wheel_width} mm`], ['Track', `${P.track} mm`], ['Body', `${P.body_width} × ${P.body_depth} mm`],
        ['Axle height', `${P.axle_height} mm`], ['Phone centre', `${P.phone_mount_height} mm`], ['Overall height', `${P.height_to_phone_top} mm`],
        ['Control loop', `${robot.firmware?.control_hz || 200} Hz`], ['Max speed', `${robot.drive?.max_speed_m_s} m/s`], ['Max turn', `${robot.drive?.max_turn_rad_s} rad/s`],
      ].map(([k, v]) => h('div.dim', h('span.faint', k), h('span.num', v)))));

    // ---- board + pins
    const boards = robot.firmware?.boards || {};
    const b = boards[board] || {};
    const hasDc = !!b.dc;
    if (!hasDc) driveKind = 'stepper';
    const seg = h('div.seg', { role: 'tablist', 'aria-label': 'Board' }, Object.keys(boards).map(id =>
      h('button', { role: 'tab', 'aria-selected': String(id === board), onclick: () => { board = id; renderDetail(); } }, BOARD_LABELS[id] || id)));
    const driveSeg = h('div.seg', { role: 'group', 'aria-label': 'Motor driver' },
      [['stepper', 'Stepper'], ['dc', 'DC + encoder']].map(([k, l]) => h('button', { 'aria-pressed': String(k === driveKind), disabled: k === 'dc' && !hasDc, onclick: () => { driveKind = k; renderDetail(); } }, l)));
    const common = ['i2c_sda', 'i2c_scl', 'en', 'vbat_adc', 'led'];
    const pinsKeys = driveKind === 'dc' ? ['i2c_sda', 'i2c_scl', ...Object.keys(b.dc || {}), 'vbat_adc', 'led'] : ['i2c_sda', 'i2c_scl', 'step_l', 'dir_l', 'step_r', 'dir_r', 'en', 'vbat_adc', 'led'];
    const pinVal = (k) => (driveKind === 'dc' && b.dc && k in b.dc) ? b.dc[k] : b[k];
    const pinRows = pinsKeys.filter(k => pinVal(k) !== undefined).map(k => {
      const v = pinVal(k), [fn, to] = PIN_LABELS[k] || [k, ''];
      return h('tr', h('td', fn), h('td.mono', v < 0 ? h('span.faint', 'none') : `GPIO ${v}`), h('td.faint', to));
    });
    const notes = [];
    if (b.experimental) notes.push(h('span.tag.warn', 'Experimental'));
    if (b.note) notes.push(h('span.tag', b.note));
    const pins = h('section.card.pins',
      h('div.card-head', h('h2', 'Pin map'), seg),
      h('div.card-body',
        h('div.pin-meta', h('span.faint', 'PlatformIO env'), h('span.mono', b.pio_env || '—'), notes, h('span.grow'), driveSeg),
        h('table.table', h('thead', h('tr', h('th', 'Function'), h('th', 'Pin'), h('th', 'Connects to'))), h('tbody', pinRows)),
        h('p.faint.pin-foot', `Battery divider ${robot.firmware?.vbat_divider?.r_top_k}k / ${robot.firmware?.vbat_divider?.r_bottom_k}k: 12.6 V reads as 3.15 V. Same pins in firmware and robot.yaml.`)));

    // ---- flash
    const baseEnv = b.pio_env || 'esp32dev';
    // DC variants exist as separate envs (esp32dev_dc, esp32s3_dc) in platformio.ini
    const env = driveKind === 'dc' && (baseEnv === 'esp32dev' || baseEnv === 'esp32s3') ? `${baseEnv}_dc` : baseEnv;
    const cmds = [
      ['Build', `cd robots/flamy/firmware && pio run -e ${env}`],
      ['Flash over USB', `pio run -e ${env} -t upload`],
      ['Serial monitor', 'pio device monitor -b 115200'],
      ['Protocol self-test', 'pio test -e native'],
    ];
    const flash = h('section.card.flash',
      h('div.card-head', h('h2', 'Flash firmware'), h('span.sub', BOARD_LABELS[board] || board)),
      h('div.card-body', h('ol.cmds', cmds.map(([label, cmd], i) => h('li',
        h('span.step-n', String(i + 1)),
        h('div.cmd-main', h('span.cmd-label', label), h('code.cmd', cmd)),
        h('button.btn.btn-icon.btn-sm.btn-quiet', { 'aria-label': `Copy: ${cmd}`, onclick: () => copyText(cmd) }, icon('copy'))))),
        h('p.faint.pin-foot', 'Then power-cycle, open Live and choose Real robot. Flamy advertises as Flamy-XXXX over BLE and joins Wi-Fi from the phone.')));

    const docs = h('section.card.docs',
      h('div.card-head', h('h2', 'Docs')),
      h('div.card-body', h('ul.doc-list', DOCS.map(d => h('li',
        icon('doc'), h('span.doc-title', d.title), h('span.mono.faint.doc-path', d.path),
        h('button.btn.btn-icon.btn-sm.btn-quiet', { 'aria-label': `Copy path ${d.path}`, onclick: () => copyText(d.path) }, icon('copy')))))));

    replace(detail,
      h('div.detail-head', h('h2', 'Flamy'), h('span.faint', `${robot.kind} · v${robot.version}`), h('span.grow'),
        store.get('robotId') === 'flamy' ? h('span.tag.ember', 'Active in Studio') : h('button.btn.btn-sm', { onclick: () => selectActive('flamy') }, robotGlyph('flamy'), 'Make Flamy active')),
      h('div.builder-grid', h('div.builder-col', bom, dims), h('div.builder-col', pins, flash, docs)));
  }

  store.on('hello', render);
  store.on('robotId', render);
  render();

  const root = h('div.view-inner.builder',
    h('div.view-head', h('div.titles', h('h1', 'Builder'), h('p.muted', 'Robot manifests, hardware, pins and firmware. Source of truth: robots/<id>/robot.yaml.'))),
    cardsEl, detail);
  return { el: root, title: 'Builder' };
}
