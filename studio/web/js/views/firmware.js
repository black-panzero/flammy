// Firmware: the robot's PlatformIO project, board env, pin map and build / flash / monitor commands.
// Studio-driven build and flash arrive with W3; until then the commands are ready to copy.
import { h, replace, setText, copyText } from '../ui.js';
import { icon } from '../icons.js';
import { BOARD_LABELS, PIN_LABELS } from '../data/flamy.js';
import { human, pageHead } from './common.js';

const EXTRA_PINS = {
  servo_uart_tx: ['Servo bus TX', 'Bus adapter RX'], servo_uart_rx: ['Servo bus RX', 'Bus adapter TX'], servo_baud: ['Servo bus speed', ''],
  stby: ['Driver standby', 'All TB6612 STBY'],
  lff: ['Left front bogie · front pair', 'TB6612 IN1 / IN2'], lfr: ['Left front bogie · rear pair', 'TB6612 IN1 / IN2'],
  lrf: ['Left rear bogie · front pair', 'TB6612 IN1 / IN2'], lrr: ['Left rear bogie · rear pair', 'TB6612 IN1 / IN2'],
  rff: ['Right front bogie · front pair', 'TB6612 IN1 / IN2'], rfr: ['Right front bogie · rear pair', 'TB6612 IN1 / IN2'],
  rrf: ['Right rear bogie · front pair', 'TB6612 IN1 / IN2'], rrr: ['Right rear bogie · rear pair', 'TB6612 IN1 / IN2'],
};
const pinLabel = (k) => {
  const base = k.replace(/^dc\./, '');
  const [fn, to] = PIN_LABELS[base] || EXTRA_PINS[base] || [human(base), ''];
  return [k.startsWith('dc.') ? `${fn} (DC build)` : fn, to];
};
const pinValue = (k, v) => {
  if (Array.isArray(v)) return v.map(x => `GPIO ${x}`).join(' · ');
  if (typeof v !== 'number') return String(v);
  if (/baud/.test(k)) return `${v.toLocaleString()} baud`;
  return v < 0 ? 'none' : `GPIO ${v}`;
};

/** Board for an env: the board whose pio_env matches, or whose name the env starts with. */
function boardFor(pins, env) {
  const entries = Object.entries(pins || {});
  const base = env.replace(/_dc$/, '');
  return entries.find(([, b]) => b.pio_env === env || b.pio_env === base) || entries.find(([id]) => base.includes(id)) || entries[0] || null;
}

export function firmwareView(ws) {
  const id = ws.id;
  const head = pageHead('Firmware', '');
  const statusTag = h('span.tag');
  head.el.querySelector('h1').append(statusTag);
  const envSeg = h('div.seg', { role: 'radiogroup', 'aria-label': 'Board env' });
  const statusGrid = h('div.fw-status');
  const pinsBody = h('div.card-body.scroll-y');
  const cmdsBody = h('div.card-body.scroll-y');
  const pinsTitle = h('span.sub');
  let env = null;

  function render() {
    const D = ws.desc(); if (!D) return;
    const F = D.firmware || {};
    const ready = F.status === 'ready';
    setText(head.sub, ready ? `robots/${id}/firmware: a PlatformIO project on the shared FWP1 core.` : `${D.name}'s firmware project is planned. The pin plan below is what it will use.`);
    statusTag.className = ready ? 'tag ok' : 'tag';
    setText(statusTag, ready ? 'Ready' : 'Planned');
    const envs = F.envs?.length ? F.envs : [F.default_env || 'default'];
    if (!env || !envs.includes(env)) env = F.default_env && envs.includes(F.default_env) ? F.default_env : envs[0];
    replace(envSeg, envs.map(e => h('button', { role: 'radio', 'aria-checked': String(e === env), 'aria-pressed': String(e === env), onclick: () => { env = e; render(); } }, e)));

    replace(statusGrid,
      fact('Project', F.project_exists ? h('span.mono', `robots/${id}/firmware`) : h('span.faint', 'Not created yet'), F.project_exists ? 'ok' : ''),
      fact('Board env', h('span.mono', env), ''),
      fact('Serial monitor', h('span.num', `${(F.monitor_baud || 115200).toLocaleString()} baud`), ''),
      fact('PlatformIO', F.pio_available === false ? h('span', 'Not found on this computer') : h('span', 'Installed'), F.pio_available === false ? 'warn' : 'ok'));

    // pins
    const b = boardFor(F.pins, env);
    if (!b) replace(pinsBody, h('p.faint', 'No pin map in the manifest.'));
    else {
      const [boardId, pins] = b;
      setText(pinsTitle, `${BOARD_LABELS[boardId] || boardId}${pins.pio_env ? ` · ${pins.pio_env}` : ''}`);
      const isDc = /_dc$/.test(env);
      const rows = Object.entries(pins).filter(([k, v]) => k !== 'pio_env' && (typeof v === 'number' || Array.isArray(v)) && (isDc ? true : !k.startsWith('dc.')));
      const notes = [pins.experimental ? h('span.tag.warn', 'Experimental board') : null, pins.note ? h('span.tag', pins.note) : null].filter(Boolean);
      replace(pinsBody,
        notes.length ? h('div.pin-meta', notes) : null,
        h('table.table', h('thead', h('tr', h('th', 'Function'), h('th', 'Pin'), h('th', 'Connects to'))),
          h('tbody', rows.map(([k, v]) => { const [fn, to] = pinLabel(k); return h('tr', h('td', fn), h('td.mono', pinValue(k, v)), h('td.faint', to)); }))),
        F.servo_ids ? h('p.faint.pin-foot', 'Servo ids: ', h('span.mono', F.servo_ids)) : null,
        h('p.faint.pin-foot', `From robots/${id}/robot.yaml. Firmware and manifest share these pins; change both together.`));
    }

    // commands
    const dir = `robots/${id}/firmware`;
    const cmds = [
      ['Build', `cd ${dir} && pio run -e ${env}`],
      ['Flash over USB', `pio run -e ${env} -t upload`],
      ['Serial monitor', `pio device monitor -b ${F.monitor_baud || 115200}`],
      ...(id === 'flamy' ? [['Protocol self-test', 'pio test -e native']] : []),
    ];
    replace(cmdsBody,
      h('ol.cmds', cmds.map(([label, cmd], i) => h('li',
        h('span.step-n', String(i + 1)),
        h('div.cmd-main', h('span.cmd-label', label), h('code.cmd', cmd)),
        h('button.btn.btn-icon.btn-sm.btn-quiet', { 'aria-label': `Copy: ${cmd}`, title: 'Copy', onclick: () => copyText(cmd) }, icon('copy'))))),
      h('div.fw-studio',
        h('div.fw-studio-btns',
          h('button.btn', { disabled: true }, icon('play'), 'Build'),
          h('button.btn', { disabled: true }, icon('flash'), 'Flash'),
          h('button.btn', { disabled: true }, icon('logs'), 'Monitor')),
        h('p.faint', 'Building and flashing from Studio is part of the next milestone (W3), with live output here. For now, run the commands above in a terminal.')),
      ready ? null : h('p.fw-empty', `There is no ${D.name} project to build yet. It will reuse the shared core (FWP1, safety, links) from firmware/common.`));
  }
  function fact(k, v, tone) { return h('div.fw-fact', h('span.faint', k), h('span.fw-fact-v', tone ? h('span.dot.tone-' + tone) : null, v)); }

  ws.on('descRev', render, { now: true });

  const el = h('div.view-inner.firmware',
    head.el,
    h('section.card.fw-top', h('div.card-head', h('h2', 'Board'), envSeg), h('div.card-body', statusGrid)),
    h('div.fw-grid',
      h('section.card.pins', h('div.card-head', h('h2', 'Pin map'), pinsTitle), pinsBody),
      h('section.card.flash', h('div.card-head', h('h2', 'Build and flash'), h('span.sub', 'PlatformIO')), cmdsBody)));
  return { el };
}
