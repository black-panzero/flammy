// Hot reload (studio/docs/HOT_RELOAD.md). The Studio server watches its files and says what changed on
// /api/hot (Server-Sent Events): stylesheets are swapped in place, anything else reloads the page on the same
// route, and a restarted server (a new boot id) reloads it too. A USB board plugged in or pulled out arrives
// as the window event `perceptx:ports`. Off with ?hot=0, in demo mode, and when the server has it off (404).
const qs = new URLSearchParams(location.search);
let boot = null, timer = null, badge = null;

function reload() {
  clearTimeout(timer);
  timer = setTimeout(() => location.reload(), 120);   // one reload for a burst of saves
}

function restyle(files) {
  const stamp = Date.now();
  for (const link of document.querySelectorAll('link[rel="stylesheet"]')) {
    const url = new URL(link.href, location.href);
    if (url.origin !== location.origin) continue;
    if (files && files.length && !files.some(f => url.pathname.endsWith('/' + f.replace(/\\/g, '/')))) continue;
    url.searchParams.set('hot', stamp);
    const next = link.cloneNode();
    next.href = url.toString();
    next.onload = () => link.remove();                // the old sheet stays until the new one is in: no flash
    next.onerror = () => next.remove();
    link.after(next);
  }
}

function notice(text, level) {
  if (!text) { badge?.remove(); badge = null; return; }
  if (!badge) {
    badge = document.createElement('div');
    badge.setAttribute('role', 'status');
    badge.style.cssText = 'position:fixed;left:50%;bottom:16px;transform:translateX(-50%);z-index:9999;max-width:min(720px,90vw);'
      + 'padding:8px 14px;border-radius:10px;font:13px/1.4 system-ui,sans-serif;background:#1B1B1D;color:#F3F1EC;'
      + 'box-shadow:0 6px 24px rgba(0,0,0,.35);cursor:pointer';
    badge.title = 'Click to hide';
    badge.onclick = () => notice('');
    document.body.appendChild(badge);
  }
  badge.style.border = `1px solid ${level === 'error' ? '#E5484D' : '#3A3A3D'}`;
  badge.textContent = text;
}

function start() {
  if (qs.get('hot') === '0' || qs.get('demo') === '1' || !/^https?:$/.test(location.protocol) || !window.EventSource) return;
  const es = new EventSource('/api/hot');
  es.onmessage = (ev) => {
    let m; try { m = JSON.parse(ev.data); } catch { return; }
    switch (m.kind) {
      case 'hello':
        if (boot && boot !== m.boot) reload();        // the server restarted with new code or models
        boot = m.boot; notice('');
        break;
      case 'css': restyle(m.files); break;
      case 'page': reload(); break;
      case 'ports': window.dispatchEvent(new CustomEvent('perceptx:ports', { detail: m.ports || [] })); break;
      case 'notice': notice(m.text, m.level); break;
    }
  };
  // The browser reconnects by itself after a dropped connection; after a 404 (hot reload off) it stops.
}

start();
