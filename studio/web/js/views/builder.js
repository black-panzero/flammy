import { h, setText, replace, copyText } from '../ui.js';
import { icon } from '../icons.js';
import { store } from '../store.js';
import { FLAMY, PLANNED, BOARD_LABELS, PIN_LABELS, DOCS } from '../data/flamy.js';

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
    <rect x="34" y="50" width="52" height="16" rx="4"/><path d="M60 50V38M54 38h12"/><path d="M40 66 28 84M40 66l14 18M80 66l12 18M80 66 70 84"/>
    <circle cx="28" cy="92" r="8"/><circle cx="54" cy="92" r="8"/><circle cx="92" cy="92" r="8"/><path d="M14 100.5h92"/></g>`, 'Mars Rover, side view'),
  crab: () => svg('0 0 120 120', `<g fill="none" stroke="currentColor" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round">
    <ellipse cx="60" cy="62" rx="24" ry="12"/><path d="M38 66 26 74l-6 22M44 72l-8 10-2 14M82 66l12 8 6 22M76 72l8 10 2 14"/>
    <path d="M42 54 30 44l-8 4M78 54l12-10 8 4"/><circle cx="54" cy="52" r="1.5" fill="currentColor"/><circle cx="66" cy="52" r="1.5" fill="currentColor"/><path d="M14 100.5h92"/></g>`, 'Robotic Crab, side view'),
};

const PART_NAMES = { motors: 'Motors', drivers: 'Stepper drivers', alt_motors: 'DC gearmotors', imu: 'IMU', mcu: 'MCU', battery: 'Battery', regulator: 'Regulator', phone: 'Phone', wheels: 'Wheels' };

export function builderView() {
  let robot = FLAMY;
  let board = 'esp32', driveKind = 'stepper';

  const cardsEl = h('div.robot-cards');
  const detail = h('div.robot-detail');

  function robotCard(r, active) {
    const planned = r.status === 'planned';
    return h('article.card.robot-card' + (planned ? '.is-planned' : '.is-active'), { 'aria-current': active ? 'true' : null },
      h('div.robot-art', (ART[r.id] || ART.flamy)()),
      h('div.robot-info',
        h('div.robot-title', h('h2', r.name), planned ? h('span.tag', 'Planned') : h('span.tag.ember', 'Active')),
        h('p.faint', r.tagline || r.kind),
        h('div.caps', (r.capabilities || []).slice(0, 5).map(c => h('span.cap', c.replace(/_/g, ' ')))),
        planned ? h('p.planned-note', h('span', 'No manifest yet. '), h('span.mono', `robots/${r.id}/robot.yaml`))
          : h('p.planned-note.mono', `robots/${r.id}/robot.yaml · v${r.version}`)));
  }

  function render() {
    const hello = store.get('hello');
    const fromServer = (hello?.robots || []).find(r => r.id === 'flamy');
    robot = { ...FLAMY, ...(fromServer || {}), components: fromServer?.components || FLAMY.components, firmware: fromServer?.firmware || FLAMY.firmware, physical: fromServer?.physical || FLAMY.physical };
    const others = (hello?.robots || []).filter(r => r.id !== 'flamy');
    const planned = PLANNED.map(p => ({ ...p, ...(others.find(o => o.id === p.id) || {}) }));
    replace(cardsEl, robotCard(robot, true), planned.map(p => robotCard(p, false)));
    renderDetail();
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
      h('div.detail-head', h('h2', 'Flamy'), h('span.faint', `${robot.kind} · v${robot.version}`)),
      h('div.builder-grid', h('div.builder-col', bom, dims), h('div.builder-col', pins, flash, docs)));
  }

  store.on('hello', render);
  render();

  const root = h('div.view-inner.builder',
    h('div.view-head', h('div.titles', h('h1', 'Builder'), h('p.muted', 'Robot manifests, hardware, pins and firmware. Source of truth: robots/<id>/robot.yaml.'))),
    cardsEl, detail);
  return { el: root, title: 'Builder' };
}
