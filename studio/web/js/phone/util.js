// Small helpers shared by the phone app (phone.html). No framework: plain DOM.

/** el('button.btn.primary', { type: 'button', onclick }, 'Text', child, ...) */
export function el(spec, props, ...kids) {
  const [tag, ...cls] = spec.split('.');
  const e = document.createElement(tag || 'div');
  if (cls.length) e.className = cls.join(' ');
  if (props != null && (typeof props !== 'object' || props instanceof Node || Array.isArray(props))) { kids.unshift(props); props = null; }
  if (props) for (const k in props) {
    const v = props[k];
    if (v == null || v === false) continue;
    if (k.startsWith('on') && typeof v === 'function') e.addEventListener(k.slice(2), v);
    else if (k === 'html') e.innerHTML = v;
    else if (k === 'hidden' || k === 'disabled' || k === 'value' || k === 'checked') e[k] = v;
    else e.setAttribute(k, v === true ? '' : String(v));
  }
  add(e, kids);
  return e;
}
function add(e, kids) { for (const k of kids) { if (k == null || k === false) continue; if (Array.isArray(k)) add(e, k); else e.append(k); } }
export const setText = (node, text) => { if (node.textContent !== text) node.textContent = text; };

export const read = (k, d = null) => { try { return localStorage.getItem(k) ?? d; } catch { return d; } };
export const write = (k, v) => { try { localStorage.setItem(k, v); } catch { /* private window */ } };

export const standalone = () => navigator.standalone === true || matchMedia('(display-mode: standalone), (display-mode: fullscreen)').matches;
export const reducedMotion = () => matchMedia('(prefers-reduced-motion: reduce)').matches;
export const isIOS = () => /iPhone|iPad|iPod/.test(navigator.userAgent) || (/Macintosh/.test(navigator.userAgent) && navigator.maxTouchPoints > 1);
export const deviceName = () => {
  const ua = navigator.userAgent;
  return /iPhone/.test(ua) ? 'iPhone' : /iPad/.test(ua) || (/Macintosh/.test(ua) && navigator.maxTouchPoints > 1) ? 'iPad'
    : /Android/.test(ua) ? 'Android phone' : 'Browser';
};

// ---- icons: 24 px grid, 1.7 stroke, round caps (drawn for this app)
const I = {
  robots: '<rect x="5" y="8" width="14" height="10" rx="3"/><path d="M12 8V5"/><circle cx="12" cy="4" r="1"/><path d="M9.5 12.5v1.5M14.5 12.5v1.5M3 12v3M21 12v3"/>',
  control: '<circle cx="12" cy="12" r="8.5"/><circle cx="12" cy="12" r="3"/>',
  face: '<rect x="3.5" y="5.5" width="17" height="13" rx="3.5"/><path d="M9 10.5v3M15 10.5v3"/>',
  autopilot: '<path d="M12 3.5l6.5 16-6.5-3.6-6.5 3.6z"/>',
  settings: '<path d="M4 7h9M17 7h3M4 12h3M11 12h9M4 17h11M19 17h1"/><circle cx="15" cy="7" r="2"/><circle cx="9" cy="12" r="2"/><circle cx="17" cy="17" r="2"/>',
  chevron: '<path d="M9 5l7 7-7 7"/>',
  check: '<path d="M5 12.5l4.5 4.5L19 7.5"/>',
  plus: '<path d="M12 5v14M5 12h14"/>',
  laptop: '<rect x="5" y="5.5" width="14" height="9.5" rx="1.8"/><path d="M2.5 18.5h19"/>',
  wifi: '<path d="M3.5 9.5a12.5 12.5 0 0 1 17 0M6.5 13a8 8 0 0 1 11 0M9.5 16.2a3.6 3.6 0 0 1 5 0"/><circle cx="12" cy="19" r=".6"/>',
  person: '<circle cx="12" cy="8.5" r="3.5"/><path d="M5 20a7 7 0 0 1 14 0"/>',
  close: '<path d="M6 6l12 12M18 6L6 18"/>',
  expand: '<path d="M4 9V4h5M20 9V4h-5M4 15v5h5M20 15v5h-5"/>',
};
export function icon(name, size = 24) {
  const s = document.createElementNS('http://www.w3.org/2000/svg', 'svg');
  s.setAttribute('viewBox', '0 0 24 24'); s.setAttribute('width', size); s.setAttribute('height', size);
  s.setAttribute('fill', 'none'); s.setAttribute('stroke', 'currentColor'); s.setAttribute('stroke-width', '1.7');
  s.setAttribute('stroke-linecap', 'round'); s.setAttribute('stroke-linejoin', 'round'); s.setAttribute('aria-hidden', 'true');
  s.classList.add('ico');
  s.innerHTML = I[name] || '';
  return s;
}

// ---- the robot in human words
const ARMED = new Set(['armed_wait', 'balancing', 'active', 'wheels_test', 'getting_up', 'lowering']);
export const isArmed = (s) => !!s && (s.armed === true || ARMED.has(s.state_name));
export const canBalance = (desc) => (desc?.capabilities || []).includes('balance');

/** One line a person understands. `tone`: ok | warn | bad | idle. */
export function robotStatus(app) {
  const { link, robot, desc } = app;
  if (!app.connected) return { text: 'Looking for Studio', tone: 'warn' };
  if (!link || link.target === 'none') return { text: 'Not connected', tone: 'idle' };
  if (!link.connected || !robot) return { text: link.target === 'sim' ? 'Starting the virtual robot' : 'Looking for the robot', tone: 'warn' };
  const bal = canBalance(desc);
  switch (robot.state_name) {
    case 'boot': return { text: 'Starting up', tone: 'warn' };
    case 'idle': return { text: bal && Math.abs(robot.pitch_deg ?? 0) > 50 ? 'Lying down' : 'Ready', tone: 'idle' };
    case 'armed_wait': return { text: bal ? 'Hold it upright' : 'Getting ready', tone: 'warn' };
    case 'balancing': return { text: 'Standing', tone: 'ok' };
    case 'active': return { text: 'Ready to drive', tone: 'ok' };
    case 'fallen': return { text: 'Fell over', tone: 'bad' };
    case 'estop': return { text: 'Stopped', tone: 'bad' };
    case 'wheels_test': return { text: 'Wheel test', tone: 'warn' };
    case 'calibrating': return { text: 'Calibrating, keep it still', tone: 'warn' };
    case 'getting_up': return { text: 'Standing up', tone: 'warn' };
    case 'lowering': return { text: 'Sitting down', tone: 'warn' };
    case 'resting': return { text: 'Sitting', tone: 'idle' };
    default: return { text: 'Connected', tone: 'idle' };
  }
}

/** Battery from the pack voltage. The cell count is guessed from the voltage (2 to 4 Li-ion cells). */
export function battery(robot) {
  const mv = robot?.vbat_mv;
  if (!mv || mv < 3000) return null;
  const v = mv / 1000, cells = v > 13 ? 4 : v > 9.2 ? 3 : 2;
  const per = v / cells;
  const pct = Math.round(Math.max(0, Math.min(1, (per - 3.3) / (4.15 - 3.3))) * 100);
  return { pct, volts: v, low: pct <= 15 };
}

const KIND = { two_wheel_balancer: 'Balances on two wheels', double_bogie_rover: 'Six-wheel rover', rocker_bogie_rover: 'Six-wheel rover', radial_hexapod: 'Walks on six legs' };
export const kindWords = (kind) => KIND[kind] || 'Robot';
