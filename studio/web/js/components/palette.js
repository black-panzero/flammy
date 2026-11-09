// Command palette (⌘K). No open/close animation: it is used constantly.
import { h, replace } from '../ui.js';
import { icon } from '../icons.js';

export function createPalette(getCommands) {
  const input = h('input', { type: 'text', placeholder: 'Type a command or a view…', 'aria-label': 'Command', role: 'combobox', 'aria-expanded': 'true', 'aria-controls': 'palette-list', autocomplete: 'off', spellcheck: false });
  const list = h('div.palette-list#palette-list', { role: 'listbox' });
  const box = h('div.palette', { role: 'dialog', 'aria-modal': 'true', 'aria-label': 'Command palette' },
    h('div.palette-input', icon('search'), input, h('span.kbd', 'esc')),
    list,
    h('div.palette-foot', h('span', h('span.kbd', '↑'), h('span.kbd', '↓'), 'navigate'), h('span', h('span.kbd', '↵'), 'run'), h('span', h('span.kbd', 'Space'), 'E-stop works outside text fields')));
  const back = h('div.palette-backdrop', { hidden: true, onpointerdown: (e) => { if (e.target === back) close(); } }, box);
  document.body.append(back);
  let items = [], sel = 0, lastFocus = null;

  function score(cmd, q) {
    if (!q) return 1;
    const t = (cmd.title + ' ' + (cmd.keywords || '') + ' ' + cmd.group).toLowerCase();
    if (t.startsWith(q)) return 3;
    if (t.includes(' ' + q) || cmd.title.toLowerCase().includes(q)) return 2;
    // subsequence
    let i = 0; for (const ch of t) if (ch === q[i]) i++;
    return i === q.length ? 0.5 : 0;
  }
  function render() {
    const q = input.value.trim().toLowerCase();
    items = getCommands().filter(c => !c.hidden).map(c => ({ c, s: score(c, q) })).filter(x => x.s > 0)
      .sort((a, b) => b.s - a.s).map(x => x.c);
    if (!q) items.sort((a, b) => a.order - b.order);
    sel = Math.min(sel, Math.max(0, items.length - 1));
    if (!items.length) { replace(list, h('div.palette-empty', 'No matching command')); return; }
    const out = []; let g = null;
    items.forEach((c, i) => {
      if (!q && c.group !== g) { g = c.group; out.push(h('div.palette-group', g)); }
      out.push(h('div.palette-item', { role: 'option', id: 'pi-' + i, 'aria-selected': String(i === sel), onpointermove: () => { if (sel !== i) { sel = i; mark(); } }, onclick: () => run(i) },
        icon(c.icon || 'chevron'), h('span', c.title), c.hint ? h('span.hint', c.hint.split(' ').map(k => h('span.kbd', k))) : null));
    });
    replace(list, out);
    mark();
  }
  function mark() {
    list.querySelectorAll('.palette-item').forEach((el) => {
      const on = el.id === 'pi-' + sel; el.setAttribute('aria-selected', String(on));
      if (on) el.scrollIntoView({ block: 'nearest' });
    });
    input.setAttribute('aria-activedescendant', 'pi-' + sel);
  }
  function run(i) { const c = items[i]; if (!c) return; close(); c.run(); }
  input.addEventListener('input', () => { sel = 0; render(); });
  input.addEventListener('keydown', (e) => {
    if (e.key === 'ArrowDown') { e.preventDefault(); sel = (sel + 1) % items.length; mark(); }
    else if (e.key === 'ArrowUp') { e.preventDefault(); sel = (sel - 1 + items.length) % items.length; mark(); }
    else if (e.key === 'Enter') { e.preventDefault(); run(sel); }
    else if (e.key === 'Escape') { e.preventDefault(); close(); }
  });
  function openP() {
    if (!back.hidden) { close(); return; }
    lastFocus = document.activeElement;
    back.hidden = false; input.value = ''; sel = 0; render(); input.focus();
  }
  function close() { back.hidden = true; lastFocus?.focus?.(); }
  return { open: openP, close };
}
