// Inline dialog under the workspace switcher when the server refuses a switch ("Disarm Flamy first")
// or asks to confirm one ("A training job is running"). Non-modal: the E-stop and the rest of the
// shell stay usable. Escape or "Stay" dismisses; the URL already points back at the active robot.
import { h, replace } from '../ui.js';
import { icon } from '../icons.js';
import { store } from '../store.js';
import { send } from '../ws.js';
import { selectWorkspace, cancelSwitch, descriptor, activeId } from '../workspace.js';

const ARMED = ['balancing', 'armed_wait', 'wheels_test', 'active', 'calibrating'];

export function switchDialog(anchor) {
  const box = h('div.switch-dialog', { role: 'alertdialog', 'aria-live': 'assertive', hidden: true });
  document.body.append(box);
  let req = null, offRobot = null;

  function place() {
    const r = anchor.getBoundingClientRect();
    box.style.left = Math.max(12, r.left + 12) + 'px';
    box.style.top = (r.bottom + 8) + 'px';
  }
  function close() {
    box.hidden = true; req = null; offRobot?.(); offRobot = null;
    removeEventListener('keydown', onKey, true);
  }
  function onKey(e) { if (e.key === 'Escape') { e.preventDefault(); cancelSwitch(); close(); anchor.focus(); } }

  store.on('switching', (sw) => {
    if (!sw || sw.status === 'pending') { if (!sw && !box.hidden && !offRobot) close(); return; }
    req = sw;
    const from = descriptor(sw.from || activeId())?.name || 'this robot';
    const to = descriptor(sw.to)?.name || sw.to;
    const stay = h('button.btn', { onclick: () => { cancelSwitch(); close(); } }, `Stay on ${from}`);
    let title, body, primary;
    if (sw.status === 'refused') {
      const armed = /disarm/i.test(sw.reason) || ARMED.includes(store.get('robot')?.state_name);
      title = sw.reason ? sw.reason.replace(/\.$/, '') : `${to} can't take over yet`;
      body = armed
        ? `${from} is armed. Studio only switches robots with the motors off, so ${to} never inherits a moving robot.`
        : `Studio couldn't switch to ${to} right now.`;
      primary = armed ? h('button.btn.btn-primary', { onclick: disarmThenSwitch }, `Disarm and switch`) : null;
    } else {
      title = 'A training job is running';
      body = `Switching to ${to} stops it. Finished runs stay in ${from}'s history.`;
      primary = h('button.btn.btn-primary', { onclick: () => { const to = req.to, page = req.page; close(); selectWorkspace(to, { confirm: true, page }); } }, 'Switch and stop it');
    }
    replace(box,
      h('div.sd-icon', icon(sw.status === 'refused' ? 'arm' : 'sparkle')),
      h('div.sd-main',
        h('strong.sd-title', title),
        h('p.sd-body', body),
        h('div.sd-actions', stay, primary)));
    place();
    box.hidden = false;
    (primary || stay).focus({ preventScroll: true });
    addEventListener('keydown', onKey, true);
  });

  function disarmThenSwitch(e) {
    const to = req.to, page = req.page;
    e.currentTarget.disabled = true;
    replace(e.currentTarget, 'Disarming…');
    send({ type: 'arm', on: false });
    // switch once the robot reports it is disarmed (or give up quietly after 3 s)
    const t0 = Date.now();
    offRobot = store.on('robot', (s) => {
      if (!ARMED.includes(s.state_name)) { close(); selectWorkspace(to, { page }); }
      else if (Date.now() - t0 > 3000) close();
    });
    setTimeout(() => { if (offRobot) { const s = store.get('robot'); if (s && !ARMED.includes(s.state_name)) { close(); selectWorkspace(to, { page }); } } }, 600);
  }
  addEventListener('resize', () => { if (!box.hidden) place(); });
}
