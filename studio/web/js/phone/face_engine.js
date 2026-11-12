// The shared face on the phone: one face state (expression, style, where the eyes look, blinks) drawn into any
// number of canvases (the preview on the Face screen, the full-screen face mode). Studio holds the face, so the PC
// and every phone show the same one: `face`, `face_look`, `face_blink`, `face_react` (see protocol/STUDIO_API.md).
import { THEME, EXPR, flatPose, resolveExpr } from '../face/face_model.js';
import { drawScreen } from '../face/face_render.js';
import { read, write, reducedMotion } from './util.js';

const LOOKS = ['wander', 'follow', 'still'];

export function createFace({ send }) {
  const st = {
    expr: EXPR[read('face.expr')] ? read('face.expr') : 'neutral',
    theme: THEME[read('face.theme')] ? read('face.theme') : 'classic',
    look: 'wander',
    rot: [0, 90, 270].includes(+read('face.rot', 0)) ? +read('face.rot', 0) : 0,   // extra turn for a rotation-locked phone
    robotName: null, orientation: null, from: null, reacting: null,
  };
  const subs = new Set();
  const changed = () => { for (const fn of subs) fn(st); };
  const now = () => performance.now() / 1000;

  let pose = flatPose(st.expr), target = pose, reactTimer = 0;
  let last = now(), blinkAt = -10, nextBlink = now() + 2, look = { x: 0, y: 0 }, lookT = { x: 0, y: 0 }, nextLook = now() + 1.5;
  let sharedAt = -100;      // Studio decides glances and blinks so every screen moves together; alone, the app does its own
  let finger = null, fingerSent = 0;

  function setExpr(k, mine) { if (!EXPR[k]) return; st.expr = k; clearTimeout(reactTimer); st.reacting = null; target = flatPose(k); write('face.expr', k); if (mine) send({ type: 'face', expr: k }); changed(); }
  function setTheme(k, mine) { if (!THEME[k]) return; st.theme = k; write('face.theme', k); if (mine) send({ type: 'face', theme: k }); changed(); }
  function setLook(k, mine) { if (!LOOKS.includes(k)) return; st.look = k; if (k !== 'follow') finger = null; if (k === 'still') lookT = { x: 0, y: 0 }; if (mine) send({ type: 'face', look: k }); changed(); }
  function setRot(r) { st.rot = [0, 90, 270].includes(r) ? r : 0; write('face.rot', String(st.rot)); for (const v of views) v.layout(); changed(); }
  // a short reaction (shaken -> dizzy ...), then back to the shared face
  function react(expr, ms) {
    const k = resolveExpr(expr); if (!k) return;
    target = flatPose(k); st.reacting = k; clearTimeout(reactTimer); changed();
    reactTimer = setTimeout(() => { target = flatPose(st.expr); st.reacting = null; changed(); }, Math.max(300, Math.min(10000, +ms || 2500)));
  }
  function onFace(m) {
    const k = resolveExpr(m.expr);
    if (k && k !== st.expr) setExpr(k, false);
    if (THEME[m.theme] && m.theme !== st.theme) setTheme(m.theme, false);
    if (LOOKS.includes(m.look) && m.look !== st.look) setLook(m.look, false);
    st.robotName = m.robot_name || m.robot || null; st.orientation = m.orientation || null; st.from = m.from || null;
    changed();
  }
  function onLook(m) { if (finger) return; lookT = { x: +m.x || 0, y: +m.y || 0 }; sharedAt = now(); }
  function onBlink() { blinkAt = now(); sharedAt = now(); }
  // look mode "follow": the eyes follow a finger on the preview, on every screen
  function pointAt(p) {
    if (st.look !== 'follow') return;
    finger = p; const t = now();
    if (p) { lookT = p; if (t - fingerSent > 0.05) { fingerSent = t; send({ type: 'face_look', x: +p.x.toFixed(3), y: +p.y.toFixed(3) }); } }
    else { lookT = { x: 0, y: 0 }; send({ type: 'face_look', x: 0, y: 0 }); }
  }

  // ---- drawing
  const views = new Set();
  const blinkAmt = (t, at) => { const p = (t - at) / 0.17; return p < 0 || p > 1 ? 0 : Math.sin(p * Math.PI); };
  /** Draw the face into `canvas`, sized to its parent box. `turn`: honour the screen-turn setting (full-screen only). */
  function attach(canvas, { turn = false } = {}) {
    const ctx = canvas.getContext('2d');
    const v = { canvas, ctx, W: 0, H: 0, dpr: 1, turn,
      layout() {
        const box = canvas.parentElement; if (!box) return;
        const vw = box.clientWidth, vh = box.clientHeight; if (!vw || !vh) return;
        const rot = turn ? st.rot : 0, turned = rot !== 0;
        v.W = turned ? vh : vw; v.H = turned ? vw : vh;
        v.dpr = Math.min(window.devicePixelRatio || 1, 3);
        const pw = Math.round(v.W * v.dpr), ph = Math.round(v.H * v.dpr);
        if (canvas.width !== pw || canvas.height !== ph) { canvas.width = pw; canvas.height = ph; }
        canvas.style.width = v.W + 'px'; canvas.style.height = v.H + 'px';
        canvas.style.transform = `translate(-50%, -50%) rotate(${rot}deg)`;
      } };
    const ro = typeof ResizeObserver !== 'undefined' ? new ResizeObserver(() => v.layout()) : null;
    if (ro && canvas.parentElement) ro.observe(canvas.parentElement);
    views.add(v); v.layout();
    return { layout: v.layout, detach() { views.delete(v); ro?.disconnect(); } };
  }
  function frame() {
    requestAnimationFrame(frame);
    const t = now(), dt = Math.min(0.1, t - last); last = t;
    const k = 1 - Math.exp(-dt * 11);
    for (const n in target) pose[n] += (target[n] - pose[n]) * k;
    const alone = t - sharedAt > 8;
    if (alone && t >= nextBlink) { blinkAt = t; nextBlink = t + 2.5 + Math.random() * 3.5; if (Math.random() < 0.2) nextBlink = t + 0.32; }
    if (finger) lookT = finger;
    else if (reducedMotion() || st.look === 'still') lookT = { x: 0, y: 0 };
    else if (alone && st.look === 'wander' && t >= nextLook) {
      nextLook = t + 1.2 + Math.random() * 2.6;
      lookT = Math.random() < 0.3 ? { x: 0, y: 0 } : { x: (Math.random() * 2 - 1) * 0.5, y: (Math.random() * 2 - 1) * 0.32 };
    }
    const kl = 1 - Math.exp(-dt * 16);
    look = { x: look.x + (lookT.x - look.x) * kl, y: look.y + (lookT.y - look.y) * kl };
    for (const v of views) {
      if (!v.canvas.isConnected || !v.canvas.offsetParent) continue;       // hidden screens cost nothing
      if (!v.W) { v.layout(); if (!v.W) continue; }
      v.ctx.setTransform(v.dpr, 0, 0, v.dpr, 0, 0);
      drawScreen(v.ctx, { x: 0, y: 0, w: v.W, h: v.H, r: 0, land: v.W >= v.H }, pose, THEME[st.theme], { t: reducedMotion() ? 0 : t, blink: blinkAmt(t, blinkAt), look, notch: false });
    }
  }
  requestAnimationFrame(frame);

  return { st, onChange: (fn) => { subs.add(fn); return () => subs.delete(fn); }, setExpr, setTheme, setLook, setRot, react, onFace, onLook, onBlink, pointAt, attach,
    eyes: () => ({ x: lookT.x, y: lookT.y, blinkAt, shared: now() - sharedAt < 8 }) };
}
