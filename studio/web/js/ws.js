// Auto-reconnecting WebSocket client with automatic demo fallback.
// Everything the UI sends goes through `send()`; everything received goes to `onMessage`.
import { store } from './store.js';

const qs = new URLSearchParams(location.search);
// ?ws= wins; otherwise the serving Studio tells us its WebSocket port (/api/config), else 8765.
const SCHEME = location.protocol === 'https:' ? 'wss' : 'ws';
export let WS_URL = qs.get('ws') || `${SCHEME}://${location.hostname || 'localhost'}:8765/ui`;
const FORCE_DEMO = qs.get('demo') === '1';
const FALLBACK_MS = 3000;

let sock = null;
let demo = null;
let onMessage = () => {};
let everOpen = false;
let backoff = 500;
let fallbackTimer = null;
let reconnectTimer = null;
let sentCount = 0;

function setConn(patch) { store.patch('conn', patch); }

async function resolveUrl() {
  if (qs.get('ws') || FORCE_DEMO || !/^https?:$/.test(location.protocol)) return;
  try {
    const ctl = new AbortController(); setTimeout(() => ctl.abort(), 5000);  // generous: under load a short timeout fell back to the default port (another Studio)
    const cfg = await (await fetch('/api/config', { signal: ctl.signal, cache: 'no-store' })).json();
    if (cfg?.ws_port) WS_URL = `${cfg.ws_scheme || SCHEME}://${location.hostname || 'localhost'}:${cfg.ws_port}${cfg.ws_ui || '/ui'}`;
  } catch { /* plain static server (no Studio): keep the default */ }
}

export async function start(handler) {
  onMessage = handler;
  setConn({ mode: 'connecting', url: WS_URL, demoReason: null });
  if (FORCE_DEMO) { startDemo('forced'); return; }
  await resolveUrl();
  setConn({ url: WS_URL });
  open();
  fallbackTimer = setTimeout(() => { if (!everOpen) startDemo('no-server'); }, FALLBACK_MS);
}

function open() {
  let ws;
  try { ws = new WebSocket(WS_URL); } catch (e) { scheduleReconnect(); return; }
  sock = ws;
  ws.onopen = () => {
    everOpen = true; backoff = 500;
    clearTimeout(fallbackTimer);
    if (demo) { demo.stop(); demo = null; }
    setConn({ mode: 'live', demoReason: null, since: Date.now() });
  };
  ws.onmessage = (ev) => {
    let msg; try { msg = JSON.parse(ev.data); } catch { return; }
    if (msg && msg.type) onMessage(msg);
  };
  ws.onclose = () => {
    if (sock === ws) sock = null;
    if (demo) return;
    if (everOpen) setConn({ mode: 'reconnecting' });
    scheduleReconnect();
  };
  ws.onerror = () => { /* onclose follows */ };
}

function scheduleReconnect() {
  clearTimeout(reconnectTimer);
  if (demo) return;
  reconnectTimer = setTimeout(open, backoff);
  backoff = Math.min(backoff * 1.7, 5000);
}

async function startDemo(reason) {
  if (demo) return;
  clearTimeout(reconnectTimer);
  if (sock) { try { sock.onclose = null; sock.close(); } catch {} sock = null; }
  const mod = await import('./demo.js');
  const { preferredRobot } = await import('./robots.js');
  demo = mod.createDemo((msg) => onMessage(msg), { phone: qs.get('phone') !== '0', robot: qs.get('robot') || (location.hash.match(/^#\/(\w+)\/\w/) || [])[1] || preferredRobot(), terrain: qs.get('terrain') });
  setConn({ mode: 'demo', demoReason: reason });
  demo.start();
}

export function retryLive() {
  const u = new URL(location.href);
  u.searchParams.delete('demo');
  location.href = u.toString();
}

export function send(msg) {
  sentCount++;
  if (demo) { demo.handle(msg); return true; }
  if (sock && sock.readyState === 1) { sock.send(JSON.stringify(msg)); return true; }
  return false;
}

// E-stop is sent through every path we have, and repeated, never queued behind anything.
export function sendEstop() {
  send({ type: 'estop' });
  setTimeout(() => send({ type: 'estop' }), 40);
}

export const isDemo = () => !!demo;
export const stats = () => ({ sent: sentCount });
