// The robot face: expressions and styles. Shared by every robot (they all wear the phone as their face);
// the renderer adapts the layout to portrait or landscape.
//
// An expression is a target pose: two eye shapes plus face-level extras. The eye vocabulary follows the
// Cozmo / Vector school (pupil-less rounded rectangles where the lids carry the emotion), extended with the
// special shapes the phone app already uses (heart, spiral) and a few more (star, closed arc, squeeze chevron).
// Names that exist in the iOS app's `Emote` enum (mobile/ios/Flamy/Brain/Intent.swift) keep the same id.

// ---- one eye. Units: 1 = the neutral eye. Height is relative to the style's eye height.
//  w, h   size              r      corner (0 = square, 1 = fully round)
//  lid    upper lid cover 0..1    slope  lid slope (rad): + inner corner low (stern), - inner corner high (worried)
//  low    lower-lid "smile" cut 0..1      dx, dy  offset (fraction of eye width; + right, + down)
//  heart, star, spiral, arc (closed ^), chev (squeezed > <): morph weights 0..1
export const EYE0 = { w: 1, h: 1, r: 0.44, lid: 0, slope: 0, low: 0, dx: 0, dy: 0, heart: 0, star: 0, spiral: 0, arc: 0, chev: 0 };

// ---- face level. gx, gy: resting gaze -1..1 (+ right, + up); tilt: whole face roll (rad)
//  extras 0..1: ring (listening), tear, sweat, blush, zzz, q (?), anger, sparkle, dots (thinking)
//  motion amplitudes 0..1: bounce, shake, pulse, tremble, wobble, breathe, sway
export const FACE0 = { gx: 0, gy: 0, tilt: 0, ring: 0, tear: 0, sweat: 0, blush: 0, zzz: 0, q: 0, anger: 0, sparkle: 0, dots: 0,
  bounce: 0, shake: 0, pulse: 0, tremble: 0, wobble: 0, breathe: 0, sway: 0 };

const both = (e, f = {}) => ({ L: { ...e }, R: { ...e }, ...f });
const two = (l, r, f = {}) => ({ L: { ...l }, R: { ...r }, ...f });

// group: used to order the buttons; app: also an emote of the phone app
export const EXPRESSIONS = [
  { id: 'neutral',   label: 'Calm',      group: 'base', app: true, pose: both({}, { breathe: 0.3 }) },
  { id: 'happy',     label: 'Happy',     group: 'joy', app: true, pose: both({ w: 1.06, h: 0.96, low: 0.52, dy: -0.03 }, { bounce: 0.15 }) },
  { id: 'content',   label: 'Content',   group: 'joy', pose: both({ arc: 1 }, { sway: 0.4 }) },
  { id: 'excited',   label: 'Excited',   group: 'joy', pose: both({ w: 1.1, h: 1.1, star: 1 }, { bounce: 1, sparkle: 1 }) },
  { id: 'laugh',     label: 'Laugh',     group: 'joy', pose: both({ chev: 1 }, { shake: 1 }) },
  { id: 'love',      label: 'Love',      group: 'joy', app: true, pose: both({ w: 1.1, h: 1.1, heart: 1 }, { pulse: 1, blush: 0.8 }) },
  { id: 'wink',      label: 'Wink',      group: 'joy', pose: two({ w: 1.06, h: 0.98, low: 0.45, dy: -0.02 }, { arc: 1 }, { gx: 0.1, tilt: 0.06, sparkle: 0.5 }) },
  { id: 'shy',       label: 'Shy',       group: 'soft', pose: both({ w: 0.94, h: 0.78, low: 0.42 }, { gx: 0.5, gy: -0.4, blush: 1, tilt: -0.05, sway: 0.3 }) },
  { id: 'sad',       label: 'Sad',       group: 'blue', app: true, pose: both({ h: 0.92, lid: 0.3, slope: -0.36, dy: 0.08 }, { gy: -0.35, breathe: 0.4 }) },
  { id: 'cry',       label: 'Cry',       group: 'blue', pose: both({ h: 0.9, lid: 0.36, slope: -0.42, low: 0.12, dy: 0.08 }, { gy: -0.2, tear: 1, tremble: 0.25 }) },
  { id: 'angry',     label: 'Angry',     group: 'hot', pose: both({ w: 1.06, h: 0.86, r: 0.32, lid: 0.36, slope: 0.46 }, { anger: 1, tremble: 0.35 }) },
  { id: 'surprised', label: 'Surprised', group: 'wow', app: true, pose: both({ w: 1.14, h: 1.28, r: 0.5, dy: -0.05 }) },
  { id: 'scared',    label: 'Scared',    group: 'wow', pose: both({ w: 0.84, h: 1.16, r: 0.5, lid: 0.08, slope: -0.24 }, { sweat: 1, tremble: 1, gy: -0.1 }) },
  { id: 'sleepy',    label: 'Sleepy',    group: 'base', app: true, pose: both({ h: 0.86, lid: 0.62, slope: -0.05, dy: 0.07 }, { gy: -0.3, zzz: 1, breathe: 1 }) },
  { id: 'bored',     label: 'Bored',     group: 'base', pose: both({ w: 1.08, h: 0.72, r: 0.36, lid: 0.46 }, { gx: 0.55, gy: -0.08 }) },
  { id: 'curious',   label: 'Curious',   group: 'mind', app: true, pose: two({ w: 1.06, h: 1.14, dy: -0.03 }, { w: 0.94, h: 0.82, lid: 0.18, slope: -0.12 }, { gx: 0.28, gy: 0.12, tilt: 0.08 }) },
  { id: 'thinking',  label: 'Thinking',  group: 'mind', app: true, pose: two({ h: 0.9, lid: 0.12, slope: 0.06 }, { w: 0.94, h: 0.8, lid: 0.2, slope: 0.06 }, { gx: -0.45, gy: 0.45, dots: 1 }) },
  { id: 'confused',  label: 'Confused',  group: 'mind', pose: two({ w: 1.06, h: 1.1 }, { w: 0.86, h: 0.6, lid: 0.16, slope: 0.26 }, { q: 1, tilt: -0.1, sway: 0.5 }) },
  { id: 'focused',   label: 'Focused',   group: 'mind', app: true, pose: both({ w: 1.05, h: 0.62, r: 0.36, lid: 0.14, slope: 0.24 }) },
  { id: 'listening', label: 'Listening', group: 'mind', app: true, pose: both({ w: 1.03, h: 1.06 }, { ring: 1 }) },
  { id: 'dizzy',     label: 'Dizzy',     group: 'wow', app: true, pose: both({ w: 1.05, h: 1.05, spiral: 1 }, { wobble: 1 }) },
];
export const EXPR = Object.fromEntries(EXPRESSIONS.map(e => [e.id, e]));

// names the phone or a move may send that are not ids here
export const ALIASES = { calm: 'neutral', loved: 'love', glee: 'content', joy: 'happy', angry: 'angry' };
export const resolveExpr = (name) => EXPR[name] ? name : (ALIASES[name] && EXPR[ALIASES[name]] ? ALIASES[name] : null);

// ---- styles. Every style draws every expression; they differ in colour, finish and proportions.
//  eye: fill colour; grad: [core, mid, rim] radial fill; glow: bloom strength; glowColor
//  round: forces round corners; cornerMul: scales corners; size, spacing: proportions; lift: moves the eyes up (-) / down (+)
//  catch: catchlight dot; pixel: LED dot matrix; scan: scanlines; bg: screen colour
export const THEMES = [
  { id: 'classic', label: 'Classic', note: 'Plain white on black, the Flamy app face', bg: '#000000', eye: '#FFF4E8' },
  { id: 'pixel', label: 'Pixel', note: 'LED dot matrix, every expression in square pixels', bg: '#000000', eye: '#F4F8FF', pixel: true, unlit: '#121316' },
  { id: 'neon', label: 'Neon', note: 'Cyan glow, squarer eyes (Cozmo / EMO school)', bg: '#02070A', eye: '#3CEBFF', glow: 0.7, cornerMul: 0.62, size: 1.04 },
  { id: 'ember', label: 'Ember', note: 'Warm amber lit from inside (Loona DeskMate school)', bg: '#000000', eye: '#FFB43A',
    grad: ['#FFF3CF', '#FFB63D', '#C2560C'], glow: 0.5, glowColor: '#FF7A1A', catch: true, cornerMul: 0.8, size: 1.08 },
  { id: 'soft', label: 'Soft', note: 'Round, close-set, gentle (Eilik school)', bg: '#000000', eye: '#A6F5FF', glow: 0.55, round: true,
    size: 0.86, spacing: 0.78, lift: 0.08, catch: true },
  { id: 'scan', label: 'Scanline', note: 'Retro OLED with scanlines (Vector school)', bg: '#000000', eye: '#5BFFBE', glow: 0.35, scan: true, cornerMul: 0.55 },
  { id: 'paper', label: 'Paper', note: 'Ink eyes on a white screen', bg: '#F3F0EA', eye: '#16140F', catch: true, catchColor: '#F3F0EA' },
];
export const THEME = Object.fromEntries(THEMES.map(t => [t.id, t]));

// ---- flat poses so one smoothing loop can animate every number
const EK = Object.keys(EYE0), FK = Object.keys(FACE0);
export function flatPose(id) {
  const p = (EXPR[id] || EXPR.neutral).pose;
  const out = {};
  for (const k of EK) { out['L' + k] = p.L[k] ?? EYE0[k]; out['R' + k] = p.R[k] ?? EYE0[k]; }
  for (const k of FK) out[k] = p[k] ?? FACE0[k];
  return out;
}
export const eyeOf = (f, s) => { const e = {}; for (const k of EK) e[k] = f[s + k]; return e; };
