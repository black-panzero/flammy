// Settings: the phone's sensors and their permissions, the secure-address setup, screen turn, the link to Studio.
import { el, icon, setText, standalone, isIOS } from '../util.js';

const SENSORS = [
  ['motion', 'Motion and compass', 'Feels tilt, bumps, shakes and which way it faces.'],
  ['camera', 'Camera', 'Lets the robot see. Studio shows the picture on the laptop.'],
  ['mic', 'Microphone', 'Hears how loud it is. Sound is not recorded.'],
  ['location', 'Location', 'Where the phone is, for outdoors.'],
  ['speech', 'Voice', 'Lets the robot talk through the phone speaker.'],
];
function words(v) {
  switch (v) {
    case 'on': return ['On', 'ok'];
    case 'waiting': return ['Waiting', 'warn'];
    case 'denied': return ['Blocked', 'bad'];
    case 'needs https': return ['Needs the secure address', 'warn'];
    case 'unavailable': return ['Not on this device', 'idle'];
    default: return ['Off', 'idle'];
  }
}
function toggle(label, onChange) {
  const b = el('button.switch', { type: 'button', role: 'switch', 'aria-checked': 'false', 'aria-label': label, onclick: () => onChange(b.getAttribute('aria-checked') !== 'true') }, el('i'));
  b.set = (on) => b.setAttribute('aria-checked', String(!!on));
  return b;
}

export function settingsScreen(app) {
  const sensors = app.sensors, face = app.face;

  // ---- Studio
  const stDot = el('i.dot'), stTitle = el('b'), stSub = el('small');
  const studioRow = el('button.row.is-action', { type: 'button', 'data-act': 'connection', onclick: () => app.showConnect() }, icon('laptop', 22), el('div.row-text', stTitle, stSub), stDot, icon('chevron', 18));

  // ---- sensors
  const master = toggle('Phone sensors', (on) => {
    if (on) { if (!sensors.secure) { app.toast('Sensors need the secure address. See the steps below.'); return; } sensors.enable(); app.keepAwake(); }
    else sensors.disable();
    paint();
  });
  const masterSub = el('small');
  const rows = SENSORS.map(([k, label, why]) => {
    const st = el('span.s-state'), d = el('i.dot');
    return { k, st, d, el: el('div.row.s-row', el('div.row-text', el('b', label), el('small', why)), el('span.s-right', d, st)) };
  });
  const awake = { st: el('span.s-state'), d: el('i.dot') };
  const awakeRow = el('div.row.s-row', el('div.row-text', el('b', 'Screen stays on'), el('small', 'So the face does not go dark.')), el('span.s-right', awake.d, awake.st));
  const blocked = el('p.note.warn', { hidden: true });
  const camSeg = el('div.seg', { role: 'group', 'aria-label': 'Camera' },
    el('button', { type: 'button', 'data-cam': 'user', onclick: () => sensors.setFacing('user') }, 'Front camera'),
    el('button', { type: 'button', 'data-cam': 'environment', onclick: () => sensors.setFacing('environment') }, 'Rear camera'));
  const react = toggle('Reacts to motion', (on) => { sensors.setReact(on); paint(); });

  // ---- secure address (iOS only gives sensors to https pages)
  const host = location.hostname;
  const secureBox = el('div.card.steps-card', { hidden: true });
  let builtPort = 0;
  function buildSecure() {
    const port = app.net.state.cfg?.https_port || 8443, sec = `https://${host}:${port}/phone.html`;
    if (port === builtPort) return;        // the port is known once Studio answered
    builtPort = port;
    secureBox.replaceChildren(el('b', 'Set up the secure address'),
      el('p.note', 'The iPhone only lets an app use its sensors on a secure address. Do this once on this phone:'),
      el('ol',
        el('li', el('a', { href: '/ca.crt' }, 'Install Studio\'s certificate'), ' and tap Allow.'),
        el('li', 'Open Settings, General, VPN & Device Management. Tap the Perceptx Studio profile, then Install.'),
        el('li', 'Open Settings, General, About, Certificate Trust Settings. Switch Perceptx Studio on.'),
        el('li', 'Open ', el('a', { href: sec }, sec), ' in Safari, then tap Share and Add to Home Screen.')),
      el('p.note', 'Until then you can still drive the robot and change its face.'));
  }

  // ---- screen
  const rotSeg = el('div.seg', { role: 'group', 'aria-label': 'Screen turn' },
    [[0, 'Normal'], [90, 'Turn right'], [270, 'Turn left']].map(([r, l]) => el('button', { type: 'button', 'data-rot': r, onclick: () => { face.setRot(r); paint(); } }, l)));
  const install = el('p.note', 'To install: tap Share in Safari, then Add to Home Screen. Opened from the home screen it runs full screen.');
  const autolock = el('p.note', 'To keep the screen on: Settings, Display & Brightness, Auto-Lock, Never.');

  const version = el('small.ver');
  const root = el('section', { 'aria-label': 'Settings' }, el('div.scroll',
    el('h1.title', 'Settings'),
    el('h2.label', 'Studio'), el('div.group', studioRow,
      el('div.row.is-later', { 'aria-disabled': 'true' }, icon('person', 22), el('div.row-text', el('b', 'Sign in to reach your robot from anywhere'), el('small', 'Not available yet.')), el('span.badge', 'Later'))),
    el('h2.label', 'Phone sensors'),
    el('div.group', el('div.row', el('div.row-text', el('b', 'Use this phone\'s sensors'), masterSub), master), rows.map(r => r.el), awakeRow),
    blocked, secureBox,
    el('h2.label', 'Camera'), camSeg,
    el('h2.label', 'Reactions'),
    el('div.group', el('div.row', el('div.row-text', el('b', 'Reacts to motion'), el('small', 'Dizzy when shaken, scared when dropped, surprised by a loud sound.')), react)),
    el('h2.label', 'Screen turn'), rotSeg, el('p.note', 'For face mode, when the phone sits sideways on the robot and rotation is locked.'), install, autolock,
    el('h2.label', 'For builders'),
    el('div.group', el('a.row.is-action', { href: './', 'data-act': 'studio' }, icon('laptop', 22), el('div.row-text', el('b', 'Open desktop Studio'), el('small', 'Tuning, simulation and firmware. Made for a big screen.')), icon('chevron', 18))),
    version));

  function paint() {
    const on = app.connected;
    setText(stTitle, on ? 'Connected to Studio' : 'Looking for Studio');
    setText(stSub, `${location.host}${window.isSecureContext ? ', secure address' : ''}`);
    stDot.className = 'dot ' + (on ? 'ok' : 'warn');
    const ss = sensors.state, sx = sensors.status;
    master.set(ss.on); master.classList.toggle('is-locked', !sensors.secure);
    setText(masterSub, !sensors.secure ? 'Needs the secure address. Steps below.' : ss.on ? 'Studio and the autopilot can use them.' : 'The phone asks for permission when you switch this on.');
    let anyDenied = false;
    for (const r of rows) {
      const [t, tone] = ss.on ? words(sx[r.k]) : ['Off', 'idle'];
      setText(r.st, t); r.d.className = 'dot ' + tone; if (ss.on && sx[r.k] === 'denied') anyDenied = true;
    }
    setText(awake.st, app.wakeLock ? 'On' : 'Off'); awake.d.className = 'dot ' + (app.wakeLock ? 'ok' : 'idle');
    blocked.hidden = !anyDenied;
    if (anyDenied) setText(blocked, isIOS() ? 'Something is blocked. Close the app fully and open it again, then tap Allow. For camera, microphone and location you can also check Settings, Apps, Safari.'
      : 'Something is blocked. Allow it in the browser\'s site settings, then switch the sensors off and on.');
    for (const b of camSeg.children) b.setAttribute('aria-pressed', String(b.dataset.cam === ss.facing));
    react.set(ss.react);
    secureBox.hidden = sensors.secure; if (!sensors.secure) buildSecure();
    for (const b of rotSeg.children) b.setAttribute('aria-pressed', String(+b.dataset.rot === face.st.rot));
    install.hidden = standalone();
    autolock.hidden = !!app.wakeLock;
    setText(version, app.hello?.studio_version ? `Studio ${app.hello.studio_version}` : '');
  }
  return { el: root, paint };
}
