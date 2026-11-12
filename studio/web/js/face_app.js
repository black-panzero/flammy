// Flamy Face (face.html): the phone as the robot's face. Installed from Safari with "Add to Home Screen".
// It connects to Studio's /face WebSocket and shows the shared face: whatever is picked in Studio's Face tab
// (or set by a running move) appears here, and a pick made here appears in Studio. Tap the face for controls.
import { EXPRESSIONS, THEMES, THEME, EXPR, flatPose, resolveExpr } from './face/face_model.js';
import { drawScreen } from './face/face_render.js';

const $ = (id) => document.getElementById(id);
const canvas = $('face'), lost = $('lost'), sheet = $('sheet');
const ctx = canvas.getContext('2d');
const read = (k, d) => { try { return localStorage.getItem(k) ?? d; } catch { return d; } };
const write = (k, v) => { try { localStorage.setItem(k, v); } catch { /* private window */ } };
const standalone = () => navigator.standalone === true || matchMedia('(display-mode: standalone), (display-mode: fullscreen)').matches;
const reduced = () => matchMedia('(prefers-reduced-motion: reduce)').matches;
const el = (tag, cls, text) => { const e = document.createElement(tag); if (cls) e.className = cls; if (text != null) e.textContent = text; return e; };

const st = {
  expr: EXPR[read('face.expr')] ? read('face.expr') : 'neutral',
  theme: THEME[read('face.theme')] ? read('face.theme') : 'classic',
  rot: [0, 90, 270].includes(+read('face.rot', 0)) ? +read('face.rot', 0) : 0,   // extra turn for a rotation-locked phone
  robot: null, orientation: null, from: null, on: false,
};

// ---------------------------------------------------------------- link to Studio
const qs = new URLSearchParams(location.search);
let sock = null, opening = false, backoff = 400, wsUrl = qs.get('ws') || null, lastRx = 0;
const deviceName = () => {
  const ua = navigator.userAgent;
  return /iPhone/.test(ua) ? 'iPhone' : /iPad/.test(ua) || (/Macintosh/.test(ua) && navigator.maxTouchPoints > 1) ? 'iPad'
    : /Android/.test(ua) ? 'Android phone' : 'Browser';
};
async function findUrl() {
  if (wsUrl) return wsUrl;
  let port = 8765, path = '/face';
  try {
    const ctl = new AbortController(); setTimeout(() => ctl.abort(), 4000);
    const cfg = await (await fetch('/api/config', { signal: ctl.signal, cache: 'no-store' })).json();
    if (cfg?.ws_port) port = cfg.ws_port;
    if (cfg?.ws_face) path = cfg.ws_face;
    wsUrl = `ws://${location.hostname || 'localhost'}:${port}${path}`;   // only remembered once Studio answered
    return wsUrl;
  } catch { return `ws://${location.hostname || 'localhost'}:${port}${path}`; }
}
const hello = () => send({ type: 'hello', name: deviceName(), standalone: standalone(), w: innerWidth, h: innerHeight });
function send(msg) { if (sock && sock.readyState === 1) { sock.send(JSON.stringify(msg)); return true; } return false; }
async function connect() {
  if (opening || (sock && sock.readyState <= 1)) return;   // one socket at a time (pageshow, online and the timer all ask)
  opening = true;
  const url = await findUrl();
  opening = false;
  let ws;
  try { ws = new WebSocket(url); } catch { return retry(); }
  sock = ws;
  ws.onopen = () => { backoff = 400; lastRx = Date.now(); setOn(true); hello(); };
  ws.onmessage = (ev) => {
    lastRx = Date.now();
    let m; try { m = JSON.parse(ev.data); } catch { return; }
    if (m?.type === 'face') onFace(m);
  };
  ws.onclose = () => { if (sock === ws) { sock = null; setOn(false); retry(); } };
  ws.onerror = () => { /* onclose follows */ };
}
let retryTimer = 0;
function retry() { clearTimeout(retryTimer); retryTimer = setTimeout(connect, backoff); backoff = Math.min(backoff * 1.6, 4000); }
function reconnectNow() { if (!sock || sock.readyState > 1) { backoff = 400; clearTimeout(retryTimer); connect(); } }
// a phone that slept or changed network can hold a dead socket: ping, and reopen when nothing comes back
setInterval(() => {
  if (!sock || sock.readyState !== 1) return;
  if (Date.now() - lastRx > 12000) { try { sock.close(); } catch { /* already closed */ } return; }
  send({ type: 'ping' });
}, 4000);
let lostTimer = 0;
function setOn(on) {
  st.on = on;
  clearTimeout(lostTimer);
  if (on) lost.hidden = true; else lostTimer = setTimeout(() => { lost.hidden = st.on; }, 1500);   // no flash on a quick reconnect
  paintSheet();
}
function onFace(m) {
  const k = resolveExpr(m.expr);
  if (k && k !== st.expr) setExpr(k, false);
  if (THEME[m.theme] && m.theme !== st.theme) setTheme(m.theme, false);
  st.robot = m.robot_name || m.robot || null; st.orientation = m.orientation || null; st.from = m.from || null;
  paintSheet();
}

// ---------------------------------------------------------------- face state
let pose = flatPose(st.expr), target = pose;
function setExpr(k, mine) { st.expr = k; target = flatPose(k); write('face.expr', k); if (mine) send({ type: 'face', expr: k }); paintSheet(); }
function setTheme(k, mine) { st.theme = k; write('face.theme', k); document.body.style.background = THEME[k].bg; if (mine) send({ type: 'face', theme: k }); paintSheet(); }
function setRot(r) { st.rot = r; write('face.rot', String(r)); layout(); paintSheet(); }

// ---------------------------------------------------------------- drawing
let W = 0, H = 0, dpr = 1;
function layout() {
  const vw = innerWidth, vh = innerHeight, turned = st.rot !== 0;
  W = turned ? vh : vw; H = turned ? vw : vh;
  dpr = Math.min(window.devicePixelRatio || 1, 3);
  canvas.width = Math.round(W * dpr); canvas.height = Math.round(H * dpr);
  canvas.style.width = W + 'px'; canvas.style.height = H + 'px';
  canvas.style.transform = `translate(-50%, -50%) rotate(${st.rot}deg)`;
}
const now = () => performance.now() / 1000;
let last = now(), blinkAt = -10, nextBlink = now() + 2, look = { x: 0, y: 0 }, lookT = { x: 0, y: 0 }, nextLook = now() + 1.5;
const blinkAmt = (t, at) => { const p = (t - at) / 0.17; return p < 0 || p > 1 ? 0 : Math.sin(p * Math.PI); };
function frame() {
  const t = now(), dt = Math.min(0.1, t - last); last = t;
  const k = 1 - Math.exp(-dt * 11);
  for (const n in target) pose[n] += (target[n] - pose[n]) * k;
  if (t >= nextBlink) { blinkAt = t; nextBlink = t + 2.5 + Math.random() * 3.5; if (Math.random() < 0.2) nextBlink = t + 0.32; }
  if (!reduced()) {
    if (t >= nextLook) { nextLook = t + 1.2 + Math.random() * 2.6; lookT = Math.random() < 0.3 ? { x: 0, y: 0 } : { x: (Math.random() * 2 - 1) * 0.5, y: (Math.random() * 2 - 1) * 0.32 }; }
  } else lookT = { x: 0, y: 0 };
  const kl = 1 - Math.exp(-dt * 16);
  look = { x: look.x + (lookT.x - look.x) * kl, y: look.y + (lookT.y - look.y) * kl };
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  drawScreen(ctx, { x: 0, y: 0, w: W, h: H, r: 0, land: W >= H }, pose, THEME[st.theme], { t: reduced() ? 0 : t, blink: blinkAmt(t, blinkAt), look, notch: false });
  requestAnimationFrame(frame);
}

// ---------------------------------------------------------------- controls sheet (tap the face)
const exprBtns = new Map(), themeBtns = new Map();
let statusEl, statusTitle, statusSub, rotBtn, noteInstall, noteAwake, noteTurn;
function buildSheet() {
  const inner = el('div', 'sh-inner');
  const top = el('div', 'sh-top');
  statusEl = el('div', 'sh-status'); statusEl.append(el('i'));
  const txt = el('div'); txt.style.minWidth = '0'; statusTitle = el('b'); statusSub = el('small'); txt.append(statusTitle, statusSub); statusEl.append(txt);
  const done = el('button', 'sh-done', 'Done'); done.type = 'button'; done.onclick = () => showSheet(false);
  top.append(statusEl, done);
  const grid = el('div', 'sh-grid'); grid.setAttribute('role', 'group'); grid.setAttribute('aria-label', 'Expression');
  for (const e of EXPRESSIONS) { const b = el('button', 'sh-b', e.label); b.type = 'button'; b.onclick = () => setExpr(e.id, true); exprBtns.set(e.id, b); grid.append(b); }
  const styles = el('div', 'sh-styles'); styles.setAttribute('role', 'group'); styles.setAttribute('aria-label', 'Face style');
  for (const th of THEMES) { const b = el('button', 'sh-b', th.label); b.type = 'button'; b.onclick = () => setTheme(th.id, true); themeBtns.set(th.id, b); styles.append(b); }
  const row = el('div', 'sh-row');
  rotBtn = el('button', 'sh-b'); rotBtn.type = 'button'; rotBtn.onclick = () => setRot(st.rot === 0 ? 90 : st.rot === 90 ? 270 : 0);
  const studio = el('a', 'sh-link', 'Open Studio'); studio.href = './';
  row.append(rotBtn, studio);
  noteTurn = el('p', 'sh-note'); noteInstall = el('p', 'sh-note', 'To install: tap Share in Safari, then Add to Home Screen. Opened from the home screen it runs full screen.');
  noteAwake = el('p', 'sh-note', 'To keep the screen on: Settings, Display & Brightness, Auto-Lock, Never.');
  inner.append(top, el('div', 'sh-label', 'Expression'), grid, el('div', 'sh-label', 'Style'), styles, row, noteTurn, noteInstall, noteAwake);
  sheet.append(inner);
}
function paintSheet() {
  if (!statusEl) return;
  statusEl.classList.toggle('is-on', st.on);
  statusTitle.textContent = st.on ? `Connected to Studio${st.robot ? ' · ' + st.robot : ''}` : 'Looking for Studio';
  statusSub.textContent = st.on ? (st.from && st.from !== 'studio' && st.from !== 'phone screen' ? `Face set by ${st.from}` : 'Faces picked in Studio show here')
    : `${location.host}: is Studio running, and is the phone on the same Wi-Fi?`;
  for (const [k, b] of exprBtns) b.setAttribute('aria-pressed', String(k === st.expr));
  for (const [k, b] of themeBtns) b.setAttribute('aria-pressed', String(k === st.theme));
  rotBtn.textContent = st.rot === 0 ? 'Turn face' : st.rot === 90 ? 'Turned right' : 'Turned left';
  const viewLand = (st.rot === 0) === (innerWidth >= innerHeight);
  const want = st.orientation;
  noteTurn.hidden = !want || (want === 'landscape') === viewLand;
  noteTurn.textContent = `${st.robot || 'This robot'} carries the phone in ${want}. Turn the phone, or use Turn face if rotation is locked.`;
  noteInstall.hidden = standalone();
  noteAwake.hidden = !!wakeLock;
}
function showSheet(on) { sheet.hidden = !on; if (on) paintSheet(); }
canvas.addEventListener('click', () => showSheet(sheet.hidden));
document.addEventListener('keydown', (e) => { if (e.key === 'Escape') showSheet(false); });
document.addEventListener('gesturestart', (e) => e.preventDefault());   // no pinch zoom on the face

// ---------------------------------------------------------------- keep the screen on (secure contexts only)
let wakeLock = null;
async function keepAwake() {
  if (!('wakeLock' in navigator) || document.visibilityState !== 'visible') return;
  try { wakeLock = await navigator.wakeLock.request('screen'); wakeLock.addEventListener('release', () => { wakeLock = null; paintSheet(); }); paintSheet(); }
  catch { wakeLock = null; }
}
document.addEventListener('visibilitychange', () => { if (document.visibilityState === 'visible') { keepAwake(); reconnectNow(); } });
addEventListener('online', reconnectNow);
addEventListener('pageshow', reconnectNow);
let resizeTimer = 0;
addEventListener('resize', () => { layout(); paintSheet(); clearTimeout(resizeTimer); resizeTimer = setTimeout(hello, 300); });

buildSheet();
document.body.style.background = THEME[st.theme].bg;
layout(); paintSheet(); keepAwake(); connect();
requestAnimationFrame(frame);
window.__face = st;   // for tests and the console
