// Face: pick the robot's expression and style, how the eyes move, and open face mode (the face full screen, for
// when the phone rides on the robot). The face is shared: Studio on the laptop and this phone show the same one.
import { EXPRESSIONS, THEMES, EXPR } from '../../face/face_model.js';
import { el, icon, setText } from '../util.js';

const LOOKS = [['wander', 'Look around'], ['follow', 'Follow finger'], ['still', 'Stay still']];

export function faceScreen(app) {
  const face = app.face;
  const canvas = el('canvas', { role: 'img', 'aria-label': 'Robot face preview' });
  const tag = el('span.fc-tag');
  const preview = el('div.fc-preview', canvas, tag);
  const modeBtn = el('button.btn.primary.big', { type: 'button', 'data-act': 'facemode', onclick: () => app.setFaceMode(true) }, icon('expand', 20), el('span', 'Face mode'));
  const exprBtns = new Map(), themeBtns = new Map(), lookBtns = new Map();
  const grid = el('div.fc-grid', { role: 'group', 'aria-label': 'Expression' }, EXPRESSIONS.map(e => {
    const b = el('button.chip-btn', { type: 'button', 'data-expr': e.id, onclick: () => face.setExpr(e.id, true) }, e.label); exprBtns.set(e.id, b); return b; }));
  const styles = el('div.fc-styles', { role: 'group', 'aria-label': 'Style' }, THEMES.map(t => {
    const b = el('button.swatch', { type: 'button', 'data-theme': t.id, onclick: () => face.setTheme(t.id, true) },
      el('i', { style: `background:${t.bg};color:${t.eye}` }, el('u'), el('u')), el('span', t.label)); themeBtns.set(t.id, b); return b; }));
  const looks = el('div.seg.tight', { role: 'group', 'aria-label': 'Eye movement' }, LOOKS.map(([k, l]) => {
    const b = el('button', { type: 'button', 'data-look': k, onclick: () => face.setLook(k, true) }, l); lookBtns.set(k, b); return b; }));
  const note = el('p.note');
  const root = el('section.facepage', { 'aria-label': 'Face' },
    el('div.fc-side', preview, modeBtn, note),
    el('div.scroll.fc-controls', el('h2.label', 'Expression'), grid, el('h2.label', 'Style'), styles, el('h2.label', 'Eyes'), looks));

  const view = face.attach(canvas);
  // "Follows finger": drag on the preview and every screen's eyes follow
  const point = (e) => {
    if (face.st.look !== 'follow') return;
    const r = preview.getBoundingClientRect();
    face.pointAt({ x: Math.max(-1, Math.min(1, ((e.clientX - r.left) / r.width) * 2 - 1)), y: Math.max(-1, Math.min(1, 1 - ((e.clientY - r.top) / r.height) * 2)) });
  };
  preview.addEventListener('pointerdown', (e) => { if (face.st.look === 'follow') { try { preview.setPointerCapture(e.pointerId); } catch { /* fine */ } point(e); } });
  preview.addEventListener('pointermove', (e) => { if (e.buttons || e.pointerType === 'touch') point(e); });
  for (const t of ['pointerup', 'pointercancel']) preview.addEventListener(t, () => { if (face.st.look === 'follow') face.pointAt(null); });

  function paint() {
    const st = face.st;
    for (const [k, b] of exprBtns) b.setAttribute('aria-pressed', String(k === st.expr));
    for (const [k, b] of themeBtns) b.setAttribute('aria-pressed', String(k === st.theme));
    for (const [k, b] of lookBtns) b.setAttribute('aria-pressed', String(k === st.look));
    preview.classList.toggle('is-follow', st.look === 'follow');
    setText(tag, st.reacting ? `${EXPR[st.reacting]?.label || st.reacting} for a moment` : st.from && /^move /.test(st.from) ? 'Set by a move' : '');
    tag.hidden = !tag.textContent;
    const want = st.orientation, land = innerWidth >= innerHeight;
    setText(note, !app.connected ? 'Not connected. Changes show on this phone only.'
      : want && (want === 'landscape') !== ((st.rot === 0) === land) ? `${st.robotName || 'This robot'} carries the phone in ${want}. Turn the phone, or use Screen turn in Settings.`
        : 'The laptop and this phone show the same face.');
  }
  face.onChange(() => { if (!root.hidden) paint(); });
  return { el: root, paint, show: () => view.layout() };
}
