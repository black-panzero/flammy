// Anchored menu with keyboard support (arrows, Home/End, Escape, click-outside, focus return).
import { h } from '../ui.js';
import { icon } from '../icons.js';

let open = null;

export function closeMenu() { if (open) { open.close(); } }

export function menu(anchor, items, opts = {}) {
  const { origin = 'top left', align = 'left' } = opts;
  if (open) { const same = open.anchor === anchor; open.close(); if (same) return; }
  const el = h('div.menu', { role: 'menu' });
  for (const it of items) {
    if (it === '-') { el.append(h('hr')); continue; }
    if (!it.text) { el.append(h('div.menu-label', it.label)); continue; }
    const b = h('button.item' + (it.cls ? '.' + it.cls : ''), { role: it.checked != null ? 'menuitemradio' : 'menuitem', 'aria-checked': it.checked != null ? String(!!it.checked) : null, disabled: it.disabled, onclick: () => { close(); it.run?.(); } },
      it.iconEl || (it.icon ? icon(it.icon) : null),
      h('span.item-text', it.text, it.desc ? h('span.desc', it.desc) : null),
      it.meta || null,
      it.checked ? h('span.check', icon('check')) : null);
    el.append(b);
  }
  document.body.append(el);
  const r = anchor.getBoundingClientRect();
  el.style.top = (r.bottom + 6) + 'px';
  if (align === 'right') { el.style.right = (innerWidth - r.right) + 'px'; el.style.setProperty('--origin', 'top right'); }
  else { el.style.left = Math.max(8, r.left + (anchor.classList.contains('identity') ? 10 : 0)) + 'px'; el.style.setProperty('--origin', origin); }
  if (opts.cls) el.classList.add(opts.cls);
  anchor.setAttribute('aria-expanded', 'true');
  const btns = () => [...el.querySelectorAll('button.item:not(:disabled)')];
  btns()[0]?.focus();
  function onKey(e) {
    const list = btns(), i = list.indexOf(document.activeElement);
    if (e.key === 'Escape') { e.preventDefault(); close(); anchor.focus(); }
    else if (e.key === 'ArrowDown') { e.preventDefault(); list[(i + 1) % list.length]?.focus(); }
    else if (e.key === 'ArrowUp') { e.preventDefault(); list[(i - 1 + list.length) % list.length]?.focus(); }
    else if (e.key === 'Home') { e.preventDefault(); list[0]?.focus(); }
    else if (e.key === 'End') { e.preventDefault(); list[list.length - 1]?.focus(); }
    else if (e.key === 'Tab') close();
  }
  function onDown(e) { if (!el.contains(e.target) && !anchor.contains(e.target)) close(); }
  function close() {
    el.remove(); anchor.setAttribute('aria-expanded', 'false');
    document.removeEventListener('keydown', onKey, true);
    document.removeEventListener('pointerdown', onDown, true);
    if (open?.el === el) open = null;
  }
  document.addEventListener('keydown', onKey, true);
  document.addEventListener('pointerdown', onDown, true);
  open = { el, anchor, close };
}
