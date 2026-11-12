// Home: the workspace picker. One card per robot package, plus how to add one.
import { h, replace, timeAgo } from '../ui.js';
import { icon } from '../icons.js';
import { store } from '../store.js';
import { reducedMotion } from '../frame.js';
import { robotGlyph } from '../robots.js';
import { cards, descriptor, activeId, kindLabel } from '../workspace.js';

const STATUS = { sim: ['Simulated', 'tone-ok'], online: ['Online', 'tone-ok'], offline: ['Offline', ''] };

const NS = 'http://www.w3.org/2000/svg';
function ring(frac) {
  const s = document.createElementNS(NS, 'svg');
  s.setAttribute('viewBox', '0 0 20 20'); s.setAttribute('aria-hidden', 'true'); s.setAttribute('class', 'ring' + (frac >= 1 ? ' is-done' : ''));
  const C = 2 * Math.PI * 7.25;
  s.innerHTML = `<circle cx="10" cy="10" r="7.25" class="ring-track"/><circle cx="10" cy="10" r="7.25" class="ring-fill" stroke-dasharray="${(C * Math.max(0, Math.min(1, frac))).toFixed(2)} ${C.toFixed(2)}" transform="rotate(-90 10 10)"/>`;
  return s;
}

function lastSessionText(c, active) {
  if (active) return 'Open now';
  if (!c.last_session) return 'Not opened yet';
  const t = Date.parse(c.last_session);
  return Number.isFinite(t) ? `Opened ${timeAgo(t / 1000)}` : 'Not opened yet';
}

function card(c, i) {
  const active = c.id === activeId();
  const d = descriptor(c.id);
  const n = d?.setup?.steps?.length || 0, done = Math.round((c.setup_progress || 0) * n);
  const [st, tone] = STATUS[c.status] || STATUS.offline;
  const img = c.render_url ? h('img', { src: c.render_url, alt: '', loading: 'eager', decoding: 'async', draggable: 'false' }) : null;
  const stageEl = h('div.ws-stage', img || h('div.ws-glyph-art', robotGlyph(c.glyph || c.id)));
  if (img) img.addEventListener('error', () => replace(stageEl, h('div.ws-glyph-art', robotGlyph(c.glyph || c.id))), { once: true });
  const fw = c.firmware_status === 'ready' ? 'Firmware ready' : 'Firmware planned';
  return h('a.ws-card' + (active ? '.is-active' : ''), { href: `#/${c.id}/overview`, style: { '--i': i }, 'aria-label': `${c.name}, ${kindLabel(c.kind)}. ${st}. ${n ? `Setup ${done} of ${n}.` : ''} ${fw}.` },
    stageEl,
    h('div.ws-info',
      h('div.ws-title',
        h('h2', c.name),
        active ? h('span.ws-current', 'Current') : null),
      h('p.ws-kind', kindLabel(c.kind)),
      h('div.ws-facts',
        h('span.ws-fact', h('span.dot' + (tone ? '.' + tone : '')), st),
        n ? h('span.ws-fact', { title: `Bring-up checklist: ${done} of ${n} steps done` }, ring(c.setup_progress || 0), h('span.num', `${done}/${n}`), h('span', 'setup')) : null,
        h('span.ws-fact' + (c.firmware_status === 'ready' ? '' : '.is-quiet'), icon('chip'), c.firmware_status === 'ready' ? 'Firmware' : 'Firmware planned')),
      h('p.ws-session', lastSessionText(c, active), h('span.ws-open', 'Open', icon('arrowRight')))));
}

const TREE = [
  ['robot.yaml', 'manifest, with a workspace: block'],
  ['cad/  urdf/  mjcf/', 'design and models'],
  ['sim/', 'the virtual firmware'],
  ['training/jobs.py', 'jobs for Simulate & Train'],
  ['firmware/', 'PlatformIO project'],
  ['docs/', 'assembly, wiring, bring-up'],
  ['ui/instrument.js', 'Live view drawing (optional)'],
];

export function homeView() {
  const grid = h('div.ws-grid');
  let first = true;

  function render() {
    const list = cards();
    replace(grid, list.map(card));
    grid.classList.toggle('is-many', list.length > 3);
    fit();
    if (first && list.length && grid.animate && !reducedMotion()) {
      first = false;
      [...grid.children].forEach((el, i) => el.animate(
        [{ opacity: 0, transform: 'translateY(8px)' }, { opacity: 1, transform: 'none' }],
        { duration: 420, delay: 40 + i * 60, easing: 'cubic-bezier(0.23, 1, 0.32, 1)', fill: 'backwards' }));
    } else if (list.length) first = false;
  }
  // More than three robots: as many columns as fit (>= 210 px each), rows share the height, and the render
  // shrinks so the name and the Open row of every card stay on screen (no page scroll).
  function fit() {
    const n = grid.children.length;
    if (!grid.classList.contains('is-many') || !grid.clientWidth) { grid.style.removeProperty('--ws-cols'); grid.style.removeProperty('--ws-stage-h'); return; }
    const gap = parseFloat(getComputedStyle(grid).columnGap) || 16;
    const cols = Math.max(2, Math.min(n, Math.floor((grid.clientWidth + gap) / (210 + gap))));
    const rows = Math.ceil(n / cols);
    grid.style.setProperty('--ws-cols', cols);
    const colW = (grid.clientWidth - gap * (cols - 1)) / cols;
    const info = Math.max(...[...grid.querySelectorAll('.ws-info')].map(e => e.offsetHeight), 0);
    const room = (grid.clientHeight - 4 - gap * (rows - 1)) / rows - info;
    grid.style.setProperty('--ws-stage-h', Math.round(Math.max(64, Math.min(room, colW * 0.95))) + 'px');
  }
  if (window.ResizeObserver) new ResizeObserver(() => fit()).observe(grid);
  store.on('hello', render);
  store.on('robotId', render);
  store.on('cards', render);
  store.on('descRev', () => { if (!el.hidden) render(); });

  const add = h('section.add-robot',
    h('div.add-copy',
      h('span.add-icon', icon('folder')),
      h('h2', 'Add a robot'),
      h('p', 'A robot is one folder. Put it in ', h('code', 'robots/'), ', restart Studio, and it appears here with its own workspace: live view, setup, firmware, training and logs.'),
      h('p.faint', 'Copy an existing robot to start. The phone brain, places and camera pipeline are shared and need nothing.')),
    h('div.add-tree', { role: 'img', 'aria-label': 'Robot package layout' },
      h('div.tree-root', h('span.mono', 'robots/<id>/')),
      TREE.map(([path, what]) => h('div.tree-row', h('span.mono', path), h('span.faint', what)))));

  const el = h('div.view-inner.home',
    h('header.home-head',
      h('h1', 'Robots'),
      h('p.muted', 'Pick a robot to work on. Everything in Studio follows it; the phone brain and your places are shared by all of them.')),
    grid, add);
  render();
  return { el, show: render };
}
