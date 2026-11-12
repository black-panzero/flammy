// Moves pad: the robot's expressive moves (robot.yaml `moves:`, "emotes") as a grid of buttons.
// A press sends `move {name}` to Studio, which forwards SKILL(id) over the same link (and owner rules) as the
// joystick's DRIVE. The running move is highlighted from the robot's LOG (`move` status messages); pressing it
// again stops it. Moving the joystick also stops it (the robot cancels a move on a DRIVE that moves).
import { h, setText } from '../ui.js';
import { send } from '../ws.js';

const FACE = { happy: 'happy', love: 'loved', curious: 'curious', focused: 'focused', surprised: 'surprised',
  sleepy: 'sleepy', sad: 'sad', dizzy: 'dizzy', thinking: 'thinking', neutral: 'calm', listening: 'listening' };

export function movesPad(ws) {
  const D = ws.desc();
  const moves = D.moves || [];
  if (!moves.length) return null;
  let running = null, canPlay = false;
  // walkers (a gait control) stand up first; wheeled robots only need to be armed
  const IDLE = (D.live?.controls || []).includes('gait') ? 'Stand up to play a move' : 'Arm to play a move';
  const status = h('span.mv-status.faint', IDLE);
  const btns = moves.map((m) => h('button.mv-btn', {
    type: 'button', 'data-name': m.name, 'aria-pressed': 'false',
    title: `${m.description}${m.arg ? ` (arg: ${m.arg})` : ''} · face: ${FACE[m.face] || m.face} · ${m.duration_s.toFixed(1)} s`,
    onclick: () => {
      if (!canPlay) return;
      send({ type: 'move', name: m.name, action: running === m.name ? 'stop' : 'start' });
    },
  }, m.title));
  const grid = h('div.mv-grid', { role: 'group', 'aria-label': 'Moves' }, btns);
  const el = h('div.mv-pad', grid, h('div.mv-foot', status));

  const paint = () => {
    for (const b of btns) {
      b.setAttribute('aria-pressed', String(b.dataset.name === running));
      b.disabled = !canPlay;
    }
  };
  const offRobot = ws.on('robot', (s) => {
    const was = canPlay;
    canPlay = s.state_name === 'active';
    if (!canPlay) running = null;
    if (was !== canPlay && !running) setText(status, canPlay ? 'Press a move. Press it again or drive to stop.' : IDLE);
    paint();
  }, { now: true });
  const offMove = ws.on('move', (m) => {
    if (!m || (m.robot && m.robot !== D.id)) return;
    const row = moves.find(x => x.name === m.name);
    const title = row ? row.title : m.name;
    if (m.status === 'running') {
      running = m.name;
      setText(status, `Playing ${title} · face ${FACE[row?.face] || row?.face || 'calm'}`);
    } else {
      if (running === m.name) running = null;
      setText(status, m.status === 'done' ? `${title} done` : `${title} ${m.status}${m.reason ? `: ${m.reason}` : ''}`);
    }
    paint();
  });
  paint();
  return { el, destroy: () => { offRobot?.(); offMove?.(); } };
}
