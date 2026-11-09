// Live-view instrument plugins: robots/<id>/ui/instrument.js (protocol/WORKSPACE_CONTRACT.md).
// Loaded with import(), mounted into a card, fed from the shared rAF loop while visible,
// resized by a ResizeObserver, redrawn on theme changes, destroyed when its workspace goes away.
import { h, replace } from './ui.js';
import { icon } from './icons.js';
import { store } from './store.js';
import { onFrame, token } from './frame.js';
import { tele } from './model.js';
import { send } from './ws.js';

const cache = new Map();

/** Import the plugin module. Tries the served URL, then the repo layout (Studio UI served from the repo root). */
export function loadInstrument(desc) {
  const url = desc?.live?.instrument_url;
  if (!url) return Promise.resolve(null);
  if (cache.has(url)) return cache.get(url);
  const tries = [url];
  if (url.startsWith('/robots/')) tries.push(new URL('../..' + url, document.baseURI).href);
  const p = (async () => {
    let err;
    for (const u of tries) {
      try { const m = await import(u); if (typeof m.mount === 'function') return m; err = new Error('no mount() export'); }
      catch (e) { err = e; }
    }
    throw err;
  })();
  cache.set(url, p);
  p.catch(() => cache.delete(url));
  return p;
}

/** Mount the descriptor's instrument into `el`. Returns {destroy}. */
export function instrumentHost(el, desc) {
  let inst = null, offFrame = null, ro = null, dead = false;
  const ctx = {
    robot: desc,
    get theme() { return document.documentElement.dataset.themeResolved || 'light'; },
    send,
    tokens: (name) => token(name),
    params: () => store.get('params') || {},
    drive: () => store.get('drive') || {},
  };
  replace(el, h('div.inst-loading', h('span.faint', 'Loading instrument…')));
  loadInstrument(desc).then((mod) => {
    if (dead) return;
    if (!mod) { replace(el, fallback(desc, null)); return; }
    replace(el);
    try { inst = mod.mount(el, ctx); }
    catch (e) { console.error(e); replace(el, fallback(desc, e)); return; }
    let lastV = -1, cur = null;
    offFrame = onFrame(() => {
      if (!el.isConnected || el.offsetParent === null) return;
      // a new object only when telemetry changed, so plugins can compare identity
      if (tele.version !== lastV) { lastV = tele.version; cur = tele.latest ? { ...tele.latest, _target_est: tele.targetEstimated } : null; }
      try { inst.update(cur, tele.joints); } catch (e) { console.error(e); offFrame?.(); }
    });
    ro = new ResizeObserver(([e]) => inst?.resize?.(e.contentRect.width, e.contentRect.height));
    ro.observe(el);
  }).catch((e) => { if (!dead) replace(el, fallback(desc, e)); });
  const offTheme = store.on('theme', () => setTimeout(() => inst?.resize?.(el.clientWidth, el.clientHeight), 0));
  return {
    destroy() {
      dead = true; offFrame?.(); ro?.disconnect(); offTheme();
      try { inst?.destroy?.(); } catch (e) { console.error(e); }
      inst = null;
    },
  };
}

function fallback(desc, err) {
  return h('div.empty.inst-empty', icon('live'),
    h('strong', err ? `${desc.name}'s instrument didn't load` : `${desc.name} has no live instrument`),
    h('p', err ? `robots/${desc.id}/ui/instrument.js: ${String(err.message || err).slice(0, 120)}` : `Add robots/${desc.id}/ui/instrument.js to draw one here. Telemetry and odometry still work.`));
}
