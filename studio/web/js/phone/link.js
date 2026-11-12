// The phone app's link to Studio: one `/ui` WebSocket (wss on the secure address), reconnecting.
// First message: `client {role: "phone", ..., showing, want: [types]}` so Studio sends only what the app uses.
// `on(type, fn)` subscribes to a message type (and adds it to `want`); the local event `conn` fires on connect / loss.
import { deviceName, standalone } from './util.js';

const BASE_WANT = ['hello', 'workspace', 'workspace_switch', 'link', 'sim', 'state', 'face', 'face_look', 'face_blink',
  'face_react', 'say', 'move', 'discovered'];
const LOCAL = new Set(['conn']);

export function createLink() {
  const qs = new URLSearchParams(location.search);
  const subs = new Map();
  const want = new Set(BASE_WANT);
  const L = { on: false, everOn: false, url: null, cfg: null, tries: 0, lastError: null, showing: 'connect' };
  let sock = null, opening = false, backoff = 400, lastRx = 0, retryTimer = 0, clientTimer = 0;

  function emit(type, m) { const s = subs.get(type); if (s) for (const fn of [...s]) { try { fn(m); } catch (e) { console.error(e); } } }
  function on(type, fn) {
    let s = subs.get(type); if (!s) subs.set(type, s = new Set());
    s.add(fn);
    if (!LOCAL.has(type) && !want.has(type)) { want.add(type); sayClient(); }
    return () => s.delete(fn);
  }

  async function findUrl() {
    if (qs.get('ws')) return qs.get('ws');
    if (L.url) return L.url;
    const host = location.hostname || 'localhost', scheme = location.protocol === 'https:' ? 'wss' : 'ws';
    try {
      const ctl = new AbortController(); const to = setTimeout(() => ctl.abort(), 4000);
      const cfg = await (await fetch('/api/config', { signal: ctl.signal, cache: 'no-store' })).json(); clearTimeout(to);
      L.cfg = cfg;
      L.url = `${cfg?.ws_scheme || scheme}://${host}:${cfg?.ws_port || 8765}${cfg?.ws_ui || '/ui'}`;   // only remembered once Studio answered
      return L.url;
    } catch { return `${scheme}://${host}:8765/ui`; }
  }

  // `droppable`: skip it when the socket is backed up (camera frames on weak Wi-Fi), never queue stale ones
  function send(msg, droppable) {
    if (sock && sock.readyState === 1 && !(droppable && sock.bufferedAmount > 120000)) { sock.send(JSON.stringify(msg)); return true; }
    return false;
  }
  function clientNow() {
    send({ type: 'client', role: 'phone', name: deviceName(), standalone: standalone(), secure: window.isSecureContext === true,
      w: innerWidth, h: innerHeight, showing: L.showing, want: [...want] });
  }
  function sayClient() { clearTimeout(clientTimer); clientTimer = setTimeout(clientNow, 60); }
  function setShowing(s) { if (s !== L.showing) { L.showing = s; sayClient(); } }

  async function connect() {
    if (opening || (sock && sock.readyState <= 1)) return;   // one socket at a time (pageshow, online and the timer all ask)
    opening = true;
    const url = await findUrl();
    opening = false;
    let ws;
    try { ws = new WebSocket(url); } catch { return retry(); }
    sock = ws;
    ws.onopen = () => { backoff = 400; L.tries = 0; lastRx = Date.now(); L.on = true; L.everOn = true; clientNow(); emit('conn', true); };
    ws.onmessage = (ev) => {
      lastRx = Date.now();
      let m; try { m = JSON.parse(ev.data); } catch { return; }
      const s = m && subs.get(m.type);
      if (s) for (const fn of [...s]) { try { fn(m); } catch (e) { console.error(e); } }
    };
    ws.onclose = () => { if (sock === ws) { sock = null; L.on = false; L.tries++; emit('conn', false); retry(); } };
    ws.onerror = () => { /* onclose follows */ };
  }
  function retry() { clearTimeout(retryTimer); retryTimer = setTimeout(connect, backoff); backoff = Math.min(backoff * 1.6, 4000); }
  function reconnectNow() { if (!sock || sock.readyState > 1) { backoff = 400; clearTimeout(retryTimer); connect(); } }
  // a phone that slept or changed network can hold a dead socket. Studio sends the face's blinks and glances every
  // few seconds to every screen, so a long silence means the socket is dead: reopen it.
  setInterval(() => {
    if (sock && sock.readyState === 1 && Date.now() - lastRx > 15000) { try { sock.close(); } catch { /* already closed */ } }
  }, 4000);
  document.addEventListener('visibilitychange', () => { if (document.visibilityState === 'visible') reconnectNow(); });
  addEventListener('online', reconnectNow);
  addEventListener('pageshow', reconnectNow);
  let resizeTimer = 0;
  addEventListener('resize', () => { clearTimeout(resizeTimer); resizeTimer = setTimeout(sayClient, 300); });

  return { state: L, on, send, connect, reconnectNow, setShowing, get want() { return [...want]; } };
}
