// Pointer drag and drop (mouse, pen and touch alike; HTML5 DnD does not work on touch screens).
//   [data-drag] elements inside `root` can be dragged; [data-drop] elements are targets.
//   source(el) -> payload | null      what is being dragged
//   target(el) -> payload | null      what it is over
//   accept(src, dst) -> bool          whether dropping there does something
//   drop(src, dst)                    do it
//   ghost(src, el) -> Node            what follows the pointer
// A press that does not move past THRESHOLD px stays a click. Escape cancels a drag.

const THRESHOLD = 5;

export function dragDrop(root, { source, target, accept, drop, ghost }) {
  let s = null;   // { el, payload, x0, y0, id, active, ghostEl, over }

  function overAt(x, y) {
    const el = document.elementFromPoint(x, y)?.closest('[data-drop]');
    return el && root.contains(el) ? el : null;
  }
  function mark(over) {
    if (s.over === over) return;
    s.over?.classList.remove('pk-over', 'pk-over-no');
    s.over = over;
    if (over) over.classList.add(accept(s.payload, target(over)) ? 'pk-over' : 'pk-over-no');
  }
  function start() {
    s.active = true;
    s.ghostEl = ghost(s.payload, s.el);
    s.ghostEl.classList.add('pk-ghost');
    document.body.append(s.ghostEl);
    s.el.classList.add('pk-dragging-src');
    root.classList.add('pk-dragging');
    root.querySelectorAll('[data-drop]').forEach(el => el.classList.toggle('pk-can', accept(s.payload, target(el))));
  }
  function end(commit) {
    if (!s) return;
    const st = s; s = null;
    try { st.el.releasePointerCapture?.(st.id); } catch { /* already released */ }
    if (!st.active) return;
    st.ghostEl.remove();
    st.el.classList.remove('pk-dragging-src');
    root.classList.remove('pk-dragging');
    root.querySelectorAll('.pk-can, .pk-over, .pk-over-no').forEach(el => el.classList.remove('pk-can', 'pk-over', 'pk-over-no'));
    // the click that follows a drag must not also select
    const eat = (e) => { e.stopPropagation(); e.preventDefault(); };
    addEventListener('click', eat, { capture: true, once: true });
    setTimeout(() => removeEventListener('click', eat, { capture: true }), 0);
    if (commit && st.over) {
      const dst = target(st.over);
      if (accept(st.payload, dst)) drop(st.payload, dst);
    }
  }

  const onDown = (e) => {
    if (e.button !== 0) return;
    const el = e.target.closest('[data-drag]');
    if (!el || !root.contains(el)) return;
    const payload = source(el);
    if (!payload) return;
    s = { el, payload, x0: e.clientX, y0: e.clientY, id: e.pointerId, active: false, ghostEl: null, over: null };
  };
  const onMove = (e) => {
    if (!s || e.pointerId !== s.id) return;
    if (!s.active) {
      if (Math.hypot(e.clientX - s.x0, e.clientY - s.y0) < THRESHOLD) return;
      try { s.el.setPointerCapture?.(s.id); } catch { /* fine */ }
      start();
    }
    e.preventDefault();
    s.ghostEl.style.transform = `translate(${e.clientX + 12}px, ${e.clientY + 10}px)`;
    mark(overAt(e.clientX, e.clientY));
  };
  const onUp = (e) => { if (s && e.pointerId === s.id) end(true); };
  const onCancel = (e) => { if (s && e.pointerId === s.id) end(false); };
  const onKey = (e) => { if (s?.active && e.key === 'Escape') { e.stopPropagation(); end(false); } };

  root.addEventListener('pointerdown', onDown);
  addEventListener('pointermove', onMove, { passive: false });
  addEventListener('pointerup', onUp);
  addEventListener('pointercancel', onCancel);
  addEventListener('keydown', onKey, true);
  return {
    get dragging() { return !!s?.active; },
    destroy() {
      end(false);
      root.removeEventListener('pointerdown', onDown);
      removeEventListener('pointermove', onMove);
      removeEventListener('pointerup', onUp);
      removeEventListener('pointercancel', onCancel);
      removeEventListener('keydown', onKey, true);
    },
  };
}
