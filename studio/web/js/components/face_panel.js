// Face tab: preview the robot's face in every style and expression, portrait or landscape.
// Two parts: `el` (the side-card controls) and `pane` (the big view in the Live stage, a phone with the face on it,
// or "All": every expression of the chosen style at once). Every robot gets it: they all wear the phone as a face.
// The face is shared through Studio (`face` messages): a style or expression picked here shows on every face display
// (the phone running web/face.html) and on every other Studio window, and a pick on the phone shows here.
// It also follows the phone app's live emote and the face of a running move.
import { h, setText } from '../ui.js';
import { send } from '../ws.js';
import { onFrame, fitCanvas, reducedMotion } from '../frame.js';
import { EXPRESSIONS, THEMES, THEME, EXPR, flatPose, resolveExpr } from '../face/face_model.js';
import { drawPhone, drawScreen } from '../face/face_render.js';

const PHONE_AR = 146.7 / 71.5;   // iPhone 13 outline

export function facePanel(ws) {
  const D = ws.desc() || {};
  const id = ws.id || D.id;
  let robotOrient = D.face?.orientation === 'portrait' ? 'portrait' : 'landscape';
  const key = `face.${id}`;
  const saved = (() => { try { return JSON.parse(localStorage.getItem(key) || '{}'); } catch { return {}; } })();
  const st = {
    theme: THEME[saved.theme] ? saved.theme : 'classic',
    expr: EXPR[saved.expr] ? saved.expr : 'neutral',
    orient: saved.orient === 'portrait' || saved.orient === 'landscape' ? saved.orient : robotOrient,
    look: ['wander', 'follow', 'still'].includes(saved.look) ? saved.look : 'wander',
    view: saved.view === 'all' ? 'all' : 'one',
  };
  const save = () => { try { localStorage.setItem(key, JSON.stringify(st)); } catch { /* private window */ } };

  // ---------- side controls ----------
  const styleNote = h('span.fp-note.faint'), styleName = h('span.fp-name');
  const styleBtns = THEMES.map(th => {
    const cv = h('canvas.fp-thumb', { 'aria-hidden': 'true' });
    return h('button.fp-style', { type: 'button', 'data-k': th.id, 'aria-pressed': 'false', title: `${th.label}: ${th.note}`,
      'aria-label': th.label, onclick: () => setTheme(th.id) }, cv);
  });
  const exprBtns = EXPRESSIONS.map(e => h('button.fp-expr', { type: 'button', 'data-k': e.id, 'aria-pressed': 'false',
    title: e.app ? `${e.label} (also an emote of the phone app)` : e.label, onclick: () => setExpr(e.id, 'you') }, e.label));
  const orientSeg = h('div.seg', { role: 'group', 'aria-label': 'Screen orientation' },
    [['landscape', 'Landscape'], ['portrait', 'Portrait']].map(([k, l]) => h('button', { type: 'button', 'data-k': k, 'aria-pressed': 'false',
      title: k === robotOrient ? `${l}: how ${D.name || 'this robot'} carries the phone` : l, onclick: () => setOrient(k) }, l)));
  const lookSeg = h('div.seg', { role: 'group', 'aria-label': 'Eye movement' },
    [['wander', 'Wander'], ['follow', 'Follow'], ['still', 'Still']].map(([k, l]) => h('button', { type: 'button', 'data-k': k, 'aria-pressed': 'false',
      title: { wander: 'Look around on their own', follow: 'Follow the pointer over the face', still: 'Look straight ahead' }[k], onclick: () => setLook(k) }, l)));
  const blinkBtn = h('button.btn.btn-sm', { type: 'button', onclick: () => { blinkAt = now(); } }, 'Blink');
  const source = h('span.fp-src.faint');
  const hint = h('p.fp-hint.faint');
  const el = h('div.face-panel',
    h('div.fp-label', h('span', 'Style'), styleName, styleNote),
    h('div.fp-styles', { role: 'group', 'aria-label': 'Face style' }, styleBtns),
    h('div.fp-label', h('span', 'Expression'), source),
    h('div.fp-exprs', { role: 'group', 'aria-label': 'Expression' }, exprBtns),
    hint);

  // ---------- stage pane ----------
  const canvas = h('canvas.face-canvas', { role: 'img', 'aria-label': 'Face preview' });
  const tag = h('span.face-tag');
  const linkDot = h('i.face-link-dot'), linkText = h('span');
  const link = h('span.face-link', { role: 'status' }, linkDot, linkText);
  const viewSeg = h('div.seg.face-view-seg', { role: 'group', 'aria-label': 'One face or all expressions' },
    [['one', 'One'], ['all', 'All']].map(([k, l]) => h('button', { type: 'button', 'data-k': k, 'aria-pressed': 'false', onclick: () => setView(k) }, l)));
  const pane = h('div.stage-pane.pane-face', canvas, tag, link, viewSeg, h('div.face-bar', orientSeg, lookSeg, blinkBtn));

  // ---------- state changes ----------
  function paint() {
    for (const b of styleBtns) b.setAttribute('aria-pressed', String(b.dataset.k === st.theme));
    for (const b of exprBtns) b.setAttribute('aria-pressed', String(b.dataset.k === st.expr));
    for (const b of orientSeg.children) b.setAttribute('aria-pressed', String(b.dataset.k === st.orient));
    for (const b of lookSeg.children) b.setAttribute('aria-pressed', String(b.dataset.k === st.look));
    for (const b of viewSeg.children) b.setAttribute('aria-pressed', String(b.dataset.k === st.view));
    setText(styleName, THEME[st.theme].label); setText(styleNote, THEME[st.theme].note);
    setText(hint, `${D.name || 'The robot'} carries the phone in ${robotOrient}. The face follows the phone's live emote and the face of a running move.`);
    setText(tag, st.view === 'all' ? `${THEME[st.theme].label} · all expressions · ${st.orient}` : `${EXPR[st.expr].label} · ${THEME[st.theme].label} · ${st.orient}`);
    canvas.setAttribute('aria-label', `Face preview: ${EXPR[st.expr].label}, ${THEME[st.theme].label} style, ${st.orient}`);
  }
  // user picks go to Studio, which tells the phone screen and every other window
  function setTheme(k, remote) { st.theme = k; save(); paint(); if (!remote) send({ type: 'face', theme: k }); }
  function setExpr(k, from) { st.expr = k; target = flatPose(k); setText(source, from && from !== 'you' && from !== 'studio' ? `from ${from.startsWith('move ') ? from : 'the ' + from}` : ''); if (from === 'you') { save(); send({ type: 'face', expr: k }); } paint(); }
  function setOrient(k) { st.orient = k; save(); paint(); }
  function setLook(k) { st.look = k; save(); paint(); }
  function setView(k) { st.view = k; save(); paint(); }

  // ---------- animation ----------
  const now = () => performance.now() / 1000;
  let pose = flatPose(st.expr), target = pose, last = now();
  let blinkAt = -10, nextBlink = now() + 2, look = { x: 0, y: 0 }, lookT = { x: 0, y: 0 }, nextLook = now() + 1.5, pointer = null;
  let screenRect = null, cells = [];

  function step(t) {
    const dt = Math.min(0.1, t - last); last = t;
    const k = 1 - Math.exp(-dt * 11);
    for (const n in target) pose[n] += (target[n] - pose[n]) * k;
    // blinks every 2.5-6 s, sometimes twice
    if (t >= nextBlink) { blinkAt = t; nextBlink = t + 2.5 + Math.random() * 3.5; if (Math.random() < 0.2) nextBlink = t + 0.32; }
    // where the eyes look
    if (st.look === 'follow' && pointer) lookT = pointer;
    else if (st.look === 'wander' && !reducedMotion()) {
      if (t >= nextLook) { nextLook = t + 1.2 + Math.random() * 2.6; lookT = Math.random() < 0.3 ? { x: 0, y: 0 } : { x: (Math.random() * 2 - 1) * 0.5, y: (Math.random() * 2 - 1) * 0.32 }; }
    } else lookT = { x: 0, y: 0 };
    const kl = 1 - Math.exp(-dt * 16);
    look = { x: look.x + (lookT.x - look.x) * kl, y: look.y + (lookT.y - look.y) * kl };
  }
  const blinkAmt = (t, at) => { const p = (t - at) / 0.17; return p < 0 || p > 1 ? 0 : Math.sin(p * Math.PI); };

  function phoneBox(cx, cy, maxW, maxH, orient) {
    let w, hh;
    if (orient === 'landscape') { w = Math.min(maxW, maxH * PHONE_AR); hh = w / PHONE_AR; } else { hh = Math.min(maxH, maxW * PHONE_AR); w = hh / PHONE_AR; }
    return [cx - w / 2, cy - hh / 2, w, hh];
  }

  function draw() {
    if (pane.offsetParent === null) return;
    const fc = fitCanvas(canvas); if (!fc) return;
    const { ctx, w, h: H } = fc;
    const t = reducedMotion() ? 0 : now();
    step(now());
    ctx.clearRect(0, 0, w, H);
    const theme = THEME[st.theme];
    const dark = matchMedia('(prefers-color-scheme: dark)').matches;
    if (st.view === 'one') {
      const top = 44, bot = 52, pad = 18;
      const [x, y, pw, ph] = phoneBox(w / 2, top + (H - top - bot) / 2, w - 2 * pad, H - top - bot, st.orient);
      const scr = drawPhone(ctx, x, y, pw, ph, { dark });
      screenRect = scr; cells = [];
      drawScreen(ctx, scr, pose, theme, { t, blink: blinkAmt(now(), blinkAt), look });
    } else {
      screenRect = null; cells = [];
      const n = EXPRESSIONS.length, top = 42, lab = 18, pad = 10, bot = 46;
      let best = null;
      for (let cols = 2; cols <= 8; cols++) {
        const rows = Math.ceil(n / cols), cw = (w - pad) / cols, ch = (H - top - bot) / rows - lab;
        const [, , pw] = phoneBox(0, 0, cw - pad, ch - 4, st.orient);
        if (!best || pw > best.pw) best = { cols, rows, cw, ch, pw };
      }
      const { cols, cw, ch } = best;
      ctx.font = `500 12px -apple-system, "Inter", system-ui, sans-serif`; ctx.textAlign = 'center'; ctx.textBaseline = 'top';
      const textCol = getComputedStyle(pane).getPropertyValue('--face-label').trim() || '#9A968D';
      EXPRESSIONS.forEach((e, i) => {
        const cx = pad / 2 + (i % cols) * cw + cw / 2, cy = top + Math.floor(i / cols) * (ch + lab) + ch / 2;
        const [x, y, pw, ph] = phoneBox(cx, cy, cw - pad, ch - 4, st.orient);
        const scr = drawPhone(ctx, x, y, pw, ph, { dark });
        const bt = (t + i * 0.77) % 4.6;
        drawScreen(ctx, scr, flatPose(e.id), theme, { t: t + i * 0.37, blink: blinkAmt(bt, 0.2), notch: false });
        if (e.id === st.expr) { ctx.save(); ctx.strokeStyle = '#FF6A2B'; ctx.lineWidth = 2; ctx.beginPath(); ctx.roundRect(x - 3, y - 3, pw + 6, ph + 6, Math.min(pw, ph) * 0.17); ctx.stroke(); ctx.restore(); }
        ctx.fillStyle = e.id === st.expr ? '#FF6A2B' : textCol;
        ctx.fillText(e.label, cx, y + ph + 4);
        cells.push({ id: e.id, x, y, w: pw, h: ph + lab });
      });
    }
  }
  const offFrame = onFrame(draw);

  canvas.addEventListener('pointermove', (ev) => {
    const r = canvas.getBoundingClientRect(), px = ev.clientX - r.left, py = ev.clientY - r.top;
    if (screenRect) {
      const cx = screenRect.x + screenRect.w / 2, cy = screenRect.y + screenRect.h / 2;
      pointer = { x: Math.max(-1, Math.min(1, (px - cx) / (screenRect.w * 0.5))), y: Math.max(-1, Math.min(1, -(py - cy) / (screenRect.h * 0.5))) };
    }
    canvas.style.cursor = cells.some(c => px >= c.x && px <= c.x + c.w && py >= c.y && py <= c.y + c.h) ? 'pointer' : '';
  });
  canvas.addEventListener('pointerleave', () => { pointer = null; });
  canvas.addEventListener('click', (ev) => {
    const r = canvas.getBoundingClientRect(), px = ev.clientX - r.left, py = ev.clientY - r.top;
    const c = cells.find(c => px >= c.x && px <= c.x + c.w && py >= c.y && py <= c.y + c.h);
    if (c) { setExpr(c.id, 'you'); setView('one'); }
  });

  // style thumbnails: a calm face in each style
  function thumbs() {
    for (const b of styleBtns) {
      const cv = b.querySelector('canvas'); const fc = fitCanvas(cv); if (!fc) continue;
      fc.ctx.clearRect(0, 0, fc.w, fc.h);
      drawScreen(fc.ctx, { x: 0, y: 0, w: fc.w, h: fc.h, r: 5, land: true }, flatPose('neutral'), THEME[b.dataset.k], { notch: false });
    }
  }
  let thumbsDone = false;
  const offThumb = onFrame(() => { if (!thumbsDone && el.offsetParent !== null) { thumbs(); thumbsDone = true; } });

  // mirror the robot: the phone's live emote, and the face of a running move (robot.yaml `moves:`)
  const offEmote = ws.on('emote', (e) => { const k = resolveExpr(e?.name); if (k) setExpr(k, 'phone'); });
  const offMove = ws.on('move', (m) => {
    if (!m || (m.robot && m.robot !== D.id) || m.status !== 'running') return;
    const row = (D.moves || []).find(x => x.name === m.name);
    const k = resolveExpr(row?.face); if (k) setExpr(k, `move ${m.name}`);
  });

  // the shared face from Studio: someone picked a face in another window or on the phone screen, or a move set it
  const offFace = ws.on('face', (f) => {
    if (!f) return;
    if (THEME[f.theme] && f.theme !== st.theme) setTheme(f.theme, true);
    const k = resolveExpr(f.expr);
    const from = f.from && f.from !== 'studio' ? f.from : '';
    if (k && (k !== st.expr || from)) setExpr(k, from || 'studio');
    else if (k) setText(source, '');
  }, { now: true });
  // is the phone showing this face right now?
  const offDisplays = ws.on('faceDisplays', (d) => {
    const list = d?.displays || [], url = (d?.urls || [])[0];
    link.classList.toggle('is-on', list.length > 0);
    if (list.length) setText(linkText, `Showing on ${list[0].name}${list.length > 1 ? ` and ${list.length - 1} more` : ''}`);
    else setText(linkText, url ? `No phone screen. On the phone open ${url.replace(/^http:\/\//, '')}` : 'No phone screen connected');
    link.title = list.length ? list.map(x => `${x.name}${x.standalone ? ' (installed app)' : ''} · ${x.addr || ''}`).join('\n')
      : 'Open the address in Safari on the phone, then Share, Add to Home Screen';
  }, { now: true });

  // the server's descriptor can arrive after this panel was built from the client-side fallback
  const offDesc = ws.on('descRev', () => {
    const o = ws.desc()?.face?.orientation;
    if ((o === 'portrait' || o === 'landscape') && o !== robotOrient) { robotOrient = o; if (!saved.orient) { st.orient = o; paint(); } }
  });

  paint();
  return {
    el, pane,
    destroy: () => { offFrame(); offThumb(); offEmote?.(); offMove?.(); offDesc?.(); offFace?.(); offDisplays?.(); },
  };
}
