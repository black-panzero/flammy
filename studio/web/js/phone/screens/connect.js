// Connect: find Studio on this Wi-Fi. Shown on first run, and whenever Studio cannot be reached.
import { el, icon, setText, read, write } from '../util.js';

export function connectScreen(app, { onVisible }) {
  let shown = true, manual = false, lostTimer = 0, since = performance.now(), helpTimer = 0, showHelp = false;
  const welcomed = () => read('phone.welcomed') === '1';

  const mark = el('div.cn-mark', icon('laptop', 44), el('i.cn-pulse'));
  const title = el('h1.cn-title', 'Looking for Studio on this Wi-Fi');
  const sub = el('p.cn-sub');
  const help = el('div.cn-help', { hidden: true },
    el('p.cn-help-title', 'Check these'),
    el('ol',
      el('li', 'Studio is open on the laptop.'),
      el('li', 'The phone and the laptop are on the same Wi-Fi.'),
      el('li', 'The phone is not on mobile data only, and no VPN is on.')),
    el('p.cn-help-foot', 'Still nothing? Close this app and open the address shown in Studio again.'));
  const again = el('button.btn', { type: 'button', hidden: true, onclick: () => { app.net.reconnectNow(); app.toast('Trying again'); } }, 'Try again');
  const go = el('button.btn.primary', { type: 'button', hidden: true, onclick: () => { write('phone.welcomed', '1'); manual = false; setShown(false); if (app.link?.target === 'none') app.go('robots'); } }, 'Continue');
  const signin = el('div.row.is-later', { 'aria-disabled': 'true' }, icon('person', 22),
    el('div.row-text', el('b', 'Sign in to reach your robot from anywhere'), el('small', 'For now the phone and the laptop share one Wi-Fi.')),
    el('span.badge', 'Later'));
  const root = el('section.connect', { 'aria-label': 'Connect to Studio' },
    el('div.cn-main', mark, title, sub, help),
    el('div.cn-foot', go, again, signin));

  function setShown(on) {
    if (shown === on) return;
    shown = on; root.hidden = !on; onVisible(on); app.repaint();
  }
  let lastOn = null;
  function onConn(on) {
    if (on === lastOn) return;             // every failed retry reports "not connected" again: the timers keep running
    lastOn = on;
    clearTimeout(lostTimer); clearTimeout(helpTimer);
    since = performance.now(); showHelp = false;
    if (on) { if (welcomed() && !manual) setShown(false); }
    else {
      helpTimer = setTimeout(() => { showHelp = true; paint(); }, 6000);
      if (!shown) lostTimer = setTimeout(() => { if (!app.connected) setShown(true); }, 2500);   // no flash on a quick reconnect
    }
    paint();
  }
  helpTimer = setTimeout(() => { showHelp = true; paint(); }, 6000);

  function paint() {
    if (!shown) return;
    const on = app.connected, host = location.hostname || 'this laptop';
    root.classList.toggle('is-on', on);
    setText(title, on ? 'Connected to Studio' : 'Looking for Studio on this Wi-Fi');
    setText(sub, on ? `Laptop at ${host}${app.desc?.name ? `. Robot: ${app.desc.name}.` : '.'}${window.isSecureContext ? '' : ' Sensors need the secure address, see Settings.'}`
      : `Trying ${host}`);
    help.hidden = on || !showHelp;
    again.hidden = on || !showHelp;
    root.classList.toggle('has-help', !on && showHelp);
    go.hidden = !on;
    setText(go, manual ? 'Done' : 'Continue');
  }
  return { el: root, paint, onConn, visible: () => shown, open() { manual = true; setShown(true); paint(); } };
}
