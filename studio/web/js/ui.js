// Minimal DOM helpers. h('div.card#id', {attrs}, ...children)
export function h(sel, attrs, ...kids) {
  if (attrs == null || typeof attrs !== 'object' || attrs instanceof Node || Array.isArray(attrs)) {
    if (attrs != null) kids.unshift(attrs);
    attrs = {};
  }
  const m = sel.match(/^([a-z0-9-]+)?((?:[.#][\w-]+)*)$/i);
  const el = document.createElement((m && m[1]) || 'div');
  if (m && m[2]) for (const part of m[2].match(/[.#][\w-]+/g)) {
    if (part[0] === '.') el.classList.add(part.slice(1)); else el.id = part.slice(1);
  }
  for (const [k, v] of Object.entries(attrs)) {
    if (v == null || v === false) continue;
    if (k.startsWith('on') && typeof v === 'function') el.addEventListener(k.slice(2).toLowerCase(), v);
    else if (k === 'class') el.className += (el.className ? ' ' : '') + v;
    else if (k === 'style' && typeof v === 'object') for (const [sk, sv] of Object.entries(v)) { if (sk.startsWith('--')) el.style.setProperty(sk, sv); else el.style[sk] = sv; }
    else if (k === 'html') el.innerHTML = v;
    else if (k in el && typeof v !== 'string' && k !== 'list') el[k] = v;
    else el.setAttribute(k, v === true ? '' : v);
  }
  append(el, kids);
  return el;
}

function append(el, kids) {
  for (const k of kids.flat(Infinity)) {
    if (k == null || k === false) continue;
    el.append(k instanceof Node ? k : document.createTextNode(String(k)));
  }
}

export function clear(el) { while (el.firstChild) el.removeChild(el.firstChild); return el; }
export function replace(el, ...kids) { clear(el); append(el, kids); return el; }

// Set text only when it changed (avoids layout work at 30 Hz).
export function setText(el, s) { if (el && el.textContent !== s) el.textContent = s; }

export function fmt(v, digits = 2) {
  if (v == null || Number.isNaN(v)) return '—';
  return Number(v).toFixed(digits);
}
// Signed, fixed width: "+0.42" / "−0.42" (true minus sign keeps numerals aligned)
export function sfmt(v, digits = 2) {
  if (v == null || Number.isNaN(v)) return '—';
  const s = Math.abs(v).toFixed(digits);
  return (v < 0 && Number(s) !== 0 ? '−' : '+') + s;
}

export function timeAgo(t) {
  const s = Math.max(0, Date.now() / 1000 - t);
  if (s < 60) return 'just now';
  if (s < 3600) return `${Math.floor(s / 60)} min ago`;
  if (s < 86400) return `${Math.floor(s / 3600)} h ago`;
  return `${Math.floor(s / 86400)} d ago`;
}

export function clock(t) {
  const d = new Date(t * 1000);
  return d.toTimeString().slice(0, 8);
}

export function duration(s) {
  s = Math.max(0, Math.round(s));
  const m = Math.floor(s / 60), r = s % 60;
  return `${m}:${String(r).padStart(2, '0')}`;
}

// Toasts stack as a deck in the bottom-right corner: the newest in front, up to two older ones peeking out above
// it, the rest hidden. The same text again does not add a card: the one showing counts it (x2, x3) and stays up.
let toastHost;
const TOAST_DECK = 3;
function restackToasts() {
  const live = [...toastHost.children].filter(el => !el.classList.contains('out')).reverse();
  live.forEach((el, i) => { el.style.setProperty('--depth', i); el.toggleAttribute('data-hidden', i >= TOAST_DECK); el.inert = i > 0; });
}
export function toast(text, { tone, icon, ms = 2600 } = {}) {
  if (!toastHost) { toastHost = h('div.toasts', { role: 'status', 'aria-live': 'polite' }); document.body.append(toastHost); }
  const same = [...toastHost.children].find(el => !el.classList.contains('out') && el._text === text);
  if (same) {
    same._n = (same._n || 1) + 1;
    setText(same._count, `×${same._n}`); same._count.hidden = false;
    toastHost.append(same);   // back to the front
    clearTimeout(same._timer); same._timer = setTimeout(() => dismiss(same), ms);
    restackToasts();
    return;
  }
  const count = h('span.toast-count', { hidden: true });
  const el = h('div.toast' + (tone ? '.' + tone : ''), icon || null, h('span', text), count);
  el._text = text; el._count = count;
  toastHost.append(el);
  restackToasts();
  el._timer = setTimeout(() => dismiss(el), ms);
  function dismiss(t) { t.classList.add('out'); restackToasts(); setTimeout(() => { t.remove(); }, 180); }
}

export function copyText(text) {
  const done = () => toast('Copied to clipboard');
  if (navigator.clipboard?.writeText) navigator.clipboard.writeText(text).then(done, () => fallback());
  else fallback();
  function fallback() {
    const ta = h('textarea', { style: { position: 'fixed', opacity: '0' } }); ta.value = text;
    document.body.append(ta); ta.select();
    try { document.execCommand('copy'); done(); } catch { toast('Copy failed'); }
    ta.remove();
  }
}

export const storage = {
  get(k, d) { try { const v = localStorage.getItem('px.' + k); return v == null ? d : JSON.parse(v); } catch { return d; } },
  set(k, v) { try { localStorage.setItem('px.' + k, JSON.stringify(v)); } catch { /* private mode */ } },
};
