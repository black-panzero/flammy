// Camera clips for the phone autopilot tests: scripted first-person video of a floor, made from nothing but a seed.
// The same frames feed two tests:
//   * node (camera_clips.test.mjs): frames go straight into perception.js + navigation.js, ten a second;
//   * a real browser (../camera_e2e.py): frames become a video file that headless Chrome plays as a fake camera, so
//     the whole camera path of the Autopilot screen runs (video element, grab, freshness, perception, drive).
//
// Two families, on purpose:
//   'room'    drawn by the app's own practice_room.js renderer (the picture perception was tuned on), plus sensor noise;
//   'indoor'  drawn by renderIndoor() below, which shares no code with it: wood planks, tiles with grout lines or a
//             plain carpet, a light gradient, shadow bands, contact shadows, a door and a skirting board, lens
//             darkening toward the corners, sensor noise, exposure steps (the browser test adds JPEG artefacts).
// Coordinates as in practice_room.js: metres, x forward, y to the left, heading in degrees (+ = left).
// A clip is OPEN LOOP: the camera follows its script whatever the autopilot commands. So the checks are about what
// the autopilot sees and commands at each moment, not about where a robot ends up.
import { createRoom, renderRoom } from '../../web/js/phone/practice_room.js';

export const CLIP_FPS = 15;                 // distinct pictures per second in a video file
const clamp = (v, a, b) => (v < a ? a : v > b ? b : v);
const smooth = (x) => { x = clamp(x, 0, 1); return x * x * (3 - 2 * x); };
const hash = (ix, iy, k = 0) => {           // 0..1 from three integers
  let h = Math.imul(ix | 0, 374761393) ^ Math.imul(iy | 0, 668265263) ^ Math.imul(k | 0, 1274126177);
  h = Math.imul(h ^ (h >>> 13), 1274126177); h ^= h >>> 16;
  return (h >>> 0) / 4294967296;
};
function vnoise(x, y, k) {                  // smooth 0..1 noise
  const ix = Math.floor(x), iy = Math.floor(y), fx = smooth(x - ix), fy = smooth(y - iy);
  const a = hash(ix, iy, k), b = hash(ix + 1, iy, k), c = hash(ix, iy + 1, k), d = hash(ix + 1, iy + 1, k);
  return a + (b - a) * fx + (c - a) * fy + (a - b - c + d) * fx * fy;
}
// how much of a pixel (footprint fp metres) a line of width lw covers when its middle is dl metres away
function lineCover(dl, lw, fp) {
  if (fp < 1e-5) fp = 1e-5;
  const a = Math.max(-lw / 2, dl - fp / 2), b = Math.min(lw / 2, dl + fp / 2);
  return b > a ? (b - a) / fp : 0;
}

// ---------------------------------------------------------------------------------------------- floors
// each: (wx, wy, fl, fn, rgb) -> writes the colour of the floor at a point. fl / fn: size of one pixel on the floor
// across and along the view, so thin lines fade with distance the way a lens blurs them.
export const FLOORS = {
  planks(wx, wy, fl, fn, o) {               // boards 9 cm wide running forward, each its own tone, dark gaps
    const bi = Math.floor(wy / 0.09), tone = 0.9 + 0.2 * hash(bi, 7, 1);
    const gap = lineCover(Math.abs(wy - Math.round(wy / 0.09) * 0.09), 0.003, fl);
    const sx = wx + hash(bi, 3, 2) * 0.9, seam = lineCover(Math.abs(sx - Math.round(sx / 0.9) * 0.9), 0.003, fn);
    const grain = (hash(Math.floor(wx / 0.05 + hash(bi, 9, 3) * 7), Math.floor(wy / 0.008), 4) - 0.5) * 0.10 * Math.min(1, 0.008 / fl);
    const k = tone * (1 + grain) * (1 - 0.45 * Math.max(gap, seam));
    o[0] = 168 * k; o[1] = 122 * k; o[2] = 78 * k;
  },
  tiles(wx, wy, fl, fn, o) {                // pale 30 cm tiles, 5 mm grey grout
    const tx = Math.floor(wx / 0.3), ty = Math.floor(wy / 0.3), tone = 0.97 + 0.06 * hash(tx, ty, 5);
    const g = Math.max(lineCover(Math.abs(wy - Math.round(wy / 0.3) * 0.3), 0.005, fl), lineCover(Math.abs(wx - Math.round(wx / 0.3) * 0.3), 0.005, fn));
    const sp = (hash(Math.floor(wx / 0.006), Math.floor(wy / 0.006), 6) - 0.5) * 0.08 * Math.min(1, 0.006 / fl);
    const k = tone * (1 + sp);
    o[0] = 196 * k * (1 - g) + 120 * g; o[1] = 190 * k * (1 - g) + 118 * g; o[2] = 180 * k * (1 - g) + 112 * g;
  },
  carpet(wx, wy, fl, fn, o) {               // plain blue-grey carpet: fine pile noise, soft mottling
    const pile = (hash(Math.floor(wx / 0.004), Math.floor(wy / 0.004), 8) - 0.5) * 0.28 * Math.min(1, 0.004 / fl);
    const k = 1 + pile + (vnoise(wx / 0.12, wy / 0.12, 9) - 0.5) * 0.10;
    o[0] = 92 * k; o[1] = 104 * k; o[2] = 128 * k;
  },
  rug(wx, wy, fl, fn, o) {                  // dark red rug with a woven stripe
    const st = Math.floor(wx / 0.05) & 1 ? 0.94 : 1.04;
    const k = st * (1 + (hash(Math.floor(wx / 0.005), Math.floor(wy / 0.005), 10) - 0.5) * 0.2 * Math.min(1, 0.005 / fl));
    o[0] = 122 * k; o[1] = 44 * k; o[2] = 48 * k;
  },
};

// ---------------------------------------------------------------------------------------------- indoor renderer
// scene = { camera: { height, hfovDeg }, bounds, floor(wx, wy) -> name in FLOORS, light: { gx, gy }, shadows: [...],
//           boxes: [{ x, y, w, d, h, color }], bins: [{ x, y, r, h, color }], ball: { x, y, r, color } | null, wall, door }
// shadows: { nx, ny, c, half, soft, k }: a band around the line nx * x + ny * y = c, `half` metres wide each side,
// darkened to k, edge `soft` metres.
const rgb = new Float32Array(3);
export function renderIndoor(scene, pose, out) {
  const W = out.width, H = out.height, d = out.data, cam = scene.camera;
  const f = (W / 2) / Math.tan(cam.hfovDeg * Math.PI / 360), cx = W / 2, cy = H / 2, ch = cam.height;
  const ha = pose.heading * Math.PI / 180, B = scene.bounds, L = scene.light || { gx: 0, gy: 0 };
  const boxes = scene.boxes || [], bins = scene.bins || [], ball = scene.ball, shadows = scene.shadows || [];
  const wallC = scene.wall || [226, 222, 212], door = scene.door;
  const light = (x, y) => {
    let k = clamp(1 + L.gx * (x - 1) + L.gy * y, 0.55, 1.35);
    for (const s of shadows) { const e = (Math.abs(s.nx * x + s.ny * y - s.c) - s.half) / s.soft; k *= s.k + (1 - s.k) * smooth(e); }
    return k;
  };
  const hits = [];
  for (let x = 0; x < W; x++) {
    const tanRel = (cx - (x + 0.5)) / f, rel = Math.atan(tanRel), a = ha + rel, dx = Math.cos(a), dy = Math.sin(a), cosRel = Math.cos(rel);
    // the room's wall this column looks at
    let tw = Infinity, side = 0;
    if (dx > 1e-9) tw = (B.x1 - pose.x) / dx; else if (dx < -1e-9) tw = (B.x0 - pose.x) / dx;
    const ty = dy > 1e-9 ? (B.y1 - pose.y) / dy : dy < -1e-9 ? (B.y0 - pose.y) / dy : Infinity;
    if (ty < tw) { tw = ty; side = 1; }
    const perpW = Math.max(tw * cosRel, 0.02), hx = pose.x + tw * dx, hy = pose.y + tw * dy, u = side ? hx : hy, lw = light(hx, hy) * (side ? 0.88 : 1);
    const isDoor = !side && door && u > door.y0 && u < door.y1;
    for (let y = 0; y < H; y++) {
      const i = (y * W + x) * 4, down = y + 0.5 - cy;
      if (down > 0 && f * ch / down < perpW) {                 // floor
        const dist = f * ch / down, ray = dist / cosRel, wx = pose.x + ray * dx, wy = pose.y + ray * dy;
        FLOORS[scene.floor(wx, wy)](wx, wy, dist / f, dist * dist / (f * ch), rgb);
        let k = light(wx, wy);
        for (const b of boxes) {                               // contact shadows: a dark rim where things stand
          const ex = Math.abs(wx - b.x) - b.w / 2, ey = Math.abs(wy - b.y) - b.d / 2, e = Math.hypot(Math.max(ex, 0), Math.max(ey, 0));
          if (e < 0.05) k *= 0.62 + 0.38 * (e / 0.05);
        }
        for (const b of bins) { const e = Math.hypot(wx - b.x, wy - b.y) - b.r; if (e < 0.05) k *= 0.62 + 0.38 * Math.max(0, e / 0.05); }
        if (ball) { const e = Math.hypot(wx - ball.x, wy - ball.y) / ball.r; if (e < 1.4) k *= 0.6 + 0.4 * smooth((e - 0.5) / 0.9); }
        d[i] = rgb[0] * k; d[i + 1] = rgb[1] * k; d[i + 2] = rgb[2] * k; d[i + 3] = 255;
      } else {                                                 // wall: skirting board, a door, paler toward the floor
        const z = ch - down * perpW / f;
        let r = wallC[0], g = wallC[1], b = wallC[2], k = lw * (1 - 0.05 * clamp(z, 0, 2.4));
        if (z < 0.08) { r = 244; g = 242; b = 236; k *= z > 0.07 ? 0.8 : 1; }
        else if (isDoor && z < 2.0) { r = 150; g = 108; b = 74; if (u - door.y0 < 0.05 || door.y1 - u < 0.05 || z > 1.95) k *= 0.8; }
        d[i] = r * k; d[i + 1] = g * k; d[i + 2] = b * k; d[i + 3] = 255;
      }
    }
    // things standing on the floor, far ones first
    hits.length = 0;
    for (const b of boxes) {
      const x0 = b.x - b.w / 2, x1 = b.x + b.w / 2, y0 = b.y - b.d / 2, y1 = b.y + b.d / 2;
      let t0 = -Infinity, t1 = Infinity, face = 0, ok = true;
      if (Math.abs(dx) < 1e-9) ok = pose.x >= x0 && pose.x <= x1;
      else { let p = (x0 - pose.x) / dx, q = (x1 - pose.x) / dx; if (p > q) { const s = p; p = q; q = s; } if (p > t0) { t0 = p; face = 0; } if (q < t1) t1 = q; }
      if (ok && Math.abs(dy) < 1e-9) ok = pose.y >= y0 && pose.y <= y1;
      else if (ok) { let p = (y0 - pose.y) / dy, q = (y1 - pose.y) / dy; if (p > q) { const s = p; p = q; q = s; } if (p > t0) { t0 = p; face = 1; } if (q < t1) t1 = q; }
      if (ok && t0 <= t1 && t0 > 0) hits.push([t0 * cosRel, b, face ? 0.74 : 1, pose.x + t0 * dx, pose.y + t0 * dy]);
    }
    for (const b of bins) {
      const ox = pose.x - b.x, oy = pose.y - b.y, bq = ox * dx + oy * dy, cq = ox * ox + oy * oy - b.r * b.r, disc = bq * bq - cq;
      if (disc <= 0) continue;
      const t = -bq - Math.sqrt(disc); if (t <= 0) continue;
      const px = pose.x + t * dx, py = pose.y + t * dy, nx = (px - b.x) / b.r, ny = (py - b.y) / b.r;
      hits.push([t * cosRel, b, 0.55 + 0.45 * clamp(-(nx * 0.8 - ny * 0.6), 0, 1), px, py]);      // lit from the front left
    }
    hits.sort((p, q) => q[0] - p[0]);
    for (const [perp, b, shade, px, py] of hits) {
      const p = Math.max(perp, 0.02), top = Math.max(0, Math.round(cy - f * (b.h - ch) / p)), bot = Math.min(H, Math.round(cy + f * ch / p));
      const k0 = shade * light(px, py);
      for (let y = top; y < bot; y++) {
        const i = (y * W + x) * 4, z = ch - (y + 0.5 - cy) * p / f, k = k0 * (0.86 + 0.14 * clamp(z / b.h, 0, 1));
        d[i] = b.color[0] * k; d[i + 1] = b.color[1] * k; d[i + 2] = b.color[2] * k;
      }
    }
  }
  if (ball) {                                // a ball: a shaded disc with a highlight
    const bx = ball.x - pose.x, by = ball.y - pose.y, fwd = bx * Math.cos(ha) + by * Math.sin(ha), left = -bx * Math.sin(ha) + by * Math.cos(ha);
    if (fwd > 0.05) {
      const sx = cx - f * left / fwd, sy = cy + f * (ch - ball.r) / fwd, rad = f * ball.r / fwd, kl = light(ball.x, ball.y);
      for (let y = Math.max(0, Math.floor(sy - rad)); y < Math.min(H, Math.ceil(sy + rad)); y++) {
        for (let x = Math.max(0, Math.floor(sx - rad)); x < Math.min(W, Math.ceil(sx + rad)); x++) {
          const ex = (x + 0.5 - sx) / rad, ey = (y + 0.5 - sy) / rad, rr = ex * ex + ey * ey;
          if (rr > 1) continue;
          const nz = Math.sqrt(1 - rr), lam = clamp(-ex * 0.45 - ey * 0.6 + nz * 0.66, 0, 1), hi = Math.pow(lam, 24) * 60;
          const k = kl * (0.5 + 0.55 * lam), i = (y * W + x) * 4;
          d[i] = ball.color[0] * k + hi; d[i + 1] = ball.color[1] * k + hi; d[i + 2] = ball.color[2] * k + hi;
        }
      }
    }
  }
  return out;
}

// ---------------------------------------------------------------------------------------------- the camera itself
// gain (exposure), darker corners, noise. `seed` changes the noise from frame to frame; the same seed gives the same frame.
export function sensor(out, { gain = 1, noise = 2, vignette = 0, seed = 1 } = {}) {
  const W = out.width, H = out.height, d = out.data, cx = W / 2, cy = H / 2, r2 = cx * cx + cy * cy;
  let s = (Math.imul(seed | 0, 2654435761) ^ 0x9E3779B9) >>> 0 || 1;
  for (let y = 0; y < H; y++) {
    for (let x = 0; x < W; x++) {
      const i = (y * W + x) * 4, v = gain * (1 - vignette * ((x - cx) * (x - cx) + (y - cy) * (y - cy)) / r2);
      s ^= s << 13; s >>>= 0; s ^= s >>> 17; s ^= s << 5; s >>>= 0;
      const n = noise ? (((s & 1023) + ((s >>> 10) & 1023) + ((s >>> 20) & 1023)) / 1023 - 1.5) * 2 * noise : 0;     // roughly bell shaped, spread = noise
      d[i] = d[i] * v + n; d[i + 1] = d[i + 1] * v + n * 0.9; d[i + 2] = d[i + 2] * v + n * 1.1;
    }
  }
  return out;
}
// frame number as 16 black or white squares along the top left edge, so a test can tell which frame a browser shows
export function stamp(out, index) {
  const W = out.width, d = out.data, s = Math.max(1, Math.round(W / 80));
  for (let b = 0; b < 16; b++) {
    const v = (index >> (15 - b)) & 1 ? 255 : 0;
    for (let y = 0; y < s; y++) for (let x = b * s; x < (b + 1) * s; x++) { const i = (y * W + x) * 4; d[i] = d[i + 1] = d[i + 2] = v; }
  }
  return out;
}
// average n x n pixels: what a browser does, more or less, when it draws a big video frame into a small canvas
export function shrink(src, n) {
  const W = src.width / n | 0, H = src.height / n | 0, o = new Uint8ClampedArray(W * H * 4), s = src.data, k = 1 / (n * n);
  for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
    let r = 0, g = 0, b = 0;
    for (let v = 0; v < n; v++) for (let u = 0; u < n; u++) { const i = ((y * n + v) * src.width + x * n + u) * 4; r += s[i]; g += s[i + 1]; b += s[i + 2]; }
    const j = (y * W + x) * 4; o[j] = r * k; o[j + 1] = g * k; o[j + 2] = b * k; o[j + 3] = 255;
  }
  return { data: o, width: W, height: H };
}

// ---------------------------------------------------------------------------------------------- scenarios
const ROOM_CAM = { height: 0.15, hfovDeg: 70 }, INDOOR_CAM = { height: 0.15, hfovDeg: 62 };
// roll forward at `v` from time t0, with the small sway of a robot that balances
const roll = (t, v = 0.15, t0 = 1) => ({ x: v * Math.max(0, t - t0), y: 0.008 * Math.sin(2.1 * t), heading: 1.2 * Math.sin(1.3 * t) });
const openRoom = (over = {}) => createRoom({ bounds: { x0: -1, x1: 7, y0: -1.6, y1: 1.6 }, boxes: [], ball: null, ...over });
const indoor = (floor, over = {}) => ({
  camera: INDOOR_CAM, bounds: { x0: -1, x1: 6, y0: -2.2, y1: 2.2 }, floor: typeof floor === 'function' ? floor : () => floor,
  light: { gx: -0.05, gy: 0.07 }, shadows: [], boxes: [], bins: [], ball: null, door: { y0: 0.7, y1: 1.5 }, ...over,
});
// where a point on the floor shows in the picture, x and y in 0..1 (for the tap) and -1..1 across (for the truth)
function project(cam, pose, px, py, pz) {
  const ha = pose.heading * Math.PI / 180, bx = px - pose.x, by = py - pose.y, fwd = bx * Math.cos(ha) + by * Math.sin(ha), left = -bx * Math.sin(ha) + by * Math.cos(ha);
  const t = Math.tan(cam.hfovDeg * Math.PI / 360);
  return { u: 0.5 - 0.5 * left / fwd / t, v: 0.5 + 0.5 * (cam.height - pz) / fwd / t * (4 / 3), fwd };
}

function make(def) {
  const s = { seconds: 8, mode: 'explore', noise: def.family === 'room' ? 1.5 : 2.4, vignette: def.family === 'room' ? 0 : 0.16, gain: () => 1, clock: (t) => t, truth: {}, ...def };
  // one frame of the clip at time t (seconds) into out = { data, width, height }
  s.render = (t, out) => {
    const tc = s.clock(t), view = s.view(tc);
    if (s.family === 'room') renderRoom(view.room, view.pose, out, { ballT: view.ballT, camera: ROOM_CAM });
    else renderIndoor(view.scene, view.pose, out);
    return sensor(out, { gain: s.gain(tc), noise: s.noise, vignette: s.vignette, seed: Math.round(tc * 30) + 1 });
  };
  return s;
}

function scenarios() {
  const list = [];
  const both = (id, title, kind, roomDef, indoorDefs) => {
    if (roomDef) list.push(make({ id: `room_${id}`, family: 'room', title: `${title} (practice-room drawing)`, kind, ...roomDef }));
    for (const [suffix, what, def] of indoorDefs) list.push(make({ id: `indoor_${id}${suffix ? '_' + suffix : ''}`, family: 'indoor', title: `${title}, ${what}`, kind, ...def }));
  };

  // 1. open floor ahead
  {
    const room = openRoom();
    both('open', 'Open floor', 'open', { view: (t) => ({ room, pose: roll(t) }) }, [
      ['planks', 'wood planks with a soft shadow', (() => { const sc = indoor('planks', { shadows: [{ nx: 0.8, ny: 0.6, c: 2.3, half: 0.2, soft: 0.5, k: 0.85 }] }); return { view: (t) => ({ scene: sc, pose: roll(t) }) }; })()],
      ['tiles', 'tiles with grout lines', (() => { const sc = indoor('tiles'); return { view: (t) => ({ scene: sc, pose: roll(t) }) }; })()],
      ['carpet', 'plain carpet', (() => { const sc = indoor('carpet', { wall: [205, 212, 220] }); return { view: (t) => ({ scene: sc, pose: roll(t) }) }; })()],
    ]);
  }
  // 2. something in the middle of the way, coming closer until it is 0.2 m off
  {
    const v = 0.2, face = 2.0, truth = { dist: (t) => face - roll(t, v).x }, seconds = 10;
    const room = openRoom({ boxes: [{ name: 'blue box', x: face + 0.15, y: 0, w: 0.3, d: 0.3, h: 0.4, color: [60, 90, 150] }] });
    const bin = { x: face + 0.14, y: 0, r: 0.14, h: 0.45, color: [38, 92, 116] }, red = { x: face + 0.15, y: 0.02, w: 0.3, d: 0.34, h: 0.5, color: [178, 52, 44] };
    const s1 = indoor('tiles', { bins: [bin] }), s2 = indoor('planks', { boxes: [red] });
    both('centre', 'Obstacle straight ahead', 'approach', { seconds, truth, view: (t) => ({ room, pose: roll(t, v) }) }, [
      ['bin_tiles', 'a dark bin on tiles', { seconds, truth, view: (t) => ({ scene: s1, pose: roll(t, v) }) }],
      ['box_planks', 'a red box on planks', { seconds, truth, view: (t) => ({ scene: s2, pose: roll(t, v) }) }],
    ]);
    // the honest ones: a thing that looks like the floor it stands on
    const same = indoor('carpet', { wall: [205, 212, 220], boxes: [{ x: face + 0.15, y: 0, w: 0.3, d: 0.4, h: 0.5, color: [92, 104, 128] }] });
    const pale = indoor('tiles', { boxes: [{ x: face + 0.15, y: 0, w: 0.3, d: 0.4, h: 0.5, color: [200, 194, 184] }] });
    list.push(make({ id: 'indoor_samecolour_carpet', family: 'indoor', kind: 'samecolour', title: 'A box the colour of the carpet, straight ahead', seconds, truth, view: (t) => ({ scene: same, pose: roll(t, v) }) }));
    list.push(make({ id: 'indoor_samecolour_tiles', family: 'indoor', kind: 'samecolour', title: 'A pale box on pale tiles, straight ahead', seconds, truth, view: (t) => ({ scene: pale, pose: roll(t, v) }) }));
  }
  // 3. something on one side, room on the other (the camera stops 0.55 m short of it)
  for (const [name, sgn] of [['left', 1], ['right', -1]]) {
    const v = 0.13, truth = { side: name, dist: (t) => 1.45 - roll(t, v).x };
    const room = openRoom({ boxes: [{ name: 'box', x: 1.6, y: sgn * 0.24, w: 0.3, d: 0.3, h: 0.4, color: [96, 136, 104] }] });
    const sc = indoor('planks', { boxes: [{ x: 1.6, y: sgn * 0.25, w: 0.3, d: 0.32, h: 0.45, color: [52, 120, 84] }] });
    both(`side_${name}`, `Obstacle on the ${name}, room on the other side`, 'side', { truth, view: (t) => ({ room, pose: roll(t, v) }) }, [
      ['planks', 'a green box on planks', { truth, view: (t) => ({ scene: sc, pose: roll(t, v) }) }],
    ]);
  }
  // 4. camera covered for three seconds
  {
    const room = openRoom(), sc = indoor('tiles'), truth = { window: [3, 6] };
    both('dark', 'Camera covered', 'dark', { truth, gain: (t) => (t >= 3 && t < 6 ? 0.05 : 1), view: (t) => ({ room, pose: roll(t) }) }, [
      ['tiles', 'a hand over the lens', { truth: { window: [3, 5.8] }, gain: (t) => (t < 3 ? 1 : t < 3.2 ? 1 - 0.96 * (t - 3) / 0.2 : t < 5.8 ? 0.04 : t < 6 ? 0.04 + 0.96 * (t - 5.8) / 0.2 : 1), view: (t) => ({ scene: sc, pose: roll(t) }) }],
    ]);
  }
  // 5. the picture freezes for three seconds (the very same frame again and again), then carries on
  {
    const room = openRoom(), sc = indoor('planks'), truth = { window: [3, 6] }, clock = (t) => (t < 3 ? t : t < 6 ? 3 : t - 3);
    both('frozen', 'Picture frozen', 'frozen', { truth, clock, view: (t) => ({ room, pose: roll(t) }) }, [
      ['planks', 'on planks', { truth, clock, view: (t) => ({ scene: sc, pose: roll(t) }) }],
    ]);
  }
  // 6. a ball that drifts left and right and comes closer; the camera stands still
  {
    const still = (t) => ({ x: 0, y: 0.004 * Math.sin(2.1 * t), heading: 0.6 * Math.sin(1.3 * t) });
    const path = (t, r) => ({ x: 1.6 - 0.11 * t, y: 0.33 * Math.sin(2 * Math.PI * t / 5), r });
    const truthOf = (cam, r) => ({
      ballX: (t) => { const b = path(t, r), p = project(cam, still(t), b.x, b.y, r); return p.u * 2 - 1; },
      ballSize: (t) => { const b = path(t, r); return r / b.x / Math.tan(cam.hfovDeg * Math.PI / 360); },
    });
    const tapOf = (cam, r) => (t) => { const b = path(t, r), p = project(cam, still(t), b.x, b.y, r); return { x: p.u, y: p.v }; };
    const sc = indoor('tiles');
    both('ball', 'A ball to follow', 'ball', {
      mode: 'follow', truth: truthOf(ROOM_CAM, 0.08), tap: tapOf(ROOM_CAM, 0.08),
      view: (t) => { const b = path(t, 0.08); return { room: openRoom({ ball: { r: 0.08, color: [232, 62, 140], cx: b.x, cy: b.y, rx: 0, ry: 0, period: 60 } }), pose: still(t), ballT: 0 }; },
    }, [
      ['tiles', 'orange on tiles', { mode: 'follow', truth: truthOf(INDOOR_CAM, 0.06), tap: tapOf(INDOOR_CAM, 0.06),
        view: (t) => { const b = path(t, 0.06); return { scene: { ...sc, ball: { x: b.x, y: b.y, r: 0.06, color: [235, 112, 28] } }, pose: still(t) }; } }],
    ]);
  }
  // 7. the floor changes and nothing is in the way: known weakness, measured not asserted
  {
    const t2w = indoor((x) => (x < 1.3 ? 'tiles' : 'planks')), rug = indoor((x, y) => (x > 1.1 && x < 2.6 && Math.abs(y) < 0.9 ? 'rug' : 'planks'));
    const truth = { edge: (t) => 1.3 - roll(t, 0.2).x }, truthRug = { edge: (t) => 1.1 - roll(t, 0.2).x };
    list.push(make({ id: 'indoor_floorchange_tiles_to_wood', family: 'indoor', kind: 'floorchange', title: 'Tiles change to wood, nothing in the way', seconds: 10, truth, view: (t) => ({ scene: t2w, pose: roll(t, 0.2) }) }));
    list.push(make({ id: 'indoor_floorchange_rug', family: 'indoor', kind: 'floorchange', title: 'A dark rug on planks, nothing in the way', seconds: 10, truth: truthRug, view: (t) => ({ scene: rug, pose: roll(t, 0.2) }) }));
    const hard = indoor('planks', { shadows: [{ nx: 1, ny: 0.25, c: 1.5, half: 0.22, soft: 0.04, k: 0.55 }] });
    list.push(make({ id: 'indoor_shadow_hard', family: 'indoor', kind: 'floorchange', title: 'A hard shadow across planks, nothing in the way', seconds: 10, truth: { edge: (t) => 1.28 - roll(t, 0.2).x }, view: (t) => ({ scene: hard, pose: roll(t, 0.2) }) }));
  }
  // 8. the camera changes its exposure in one go (up 35 % at 3 s, down to 75 % of the start at 6 s)
  {
    const room = openRoom(), sc = indoor('tiles'), sp = indoor('planks'), truth = { steps: [3, 6] }, seconds = 9;
    const hardStep = (t) => (t < 3 ? 1 : t < 6 ? 1.35 : 0.75);
    const ramp = (t) => (t < 3 ? 1 : t < 3.4 ? 1 + 0.4 * (t - 3) / 0.4 : t < 6 ? 1.4 : t < 6.4 ? 1.4 - 0.7 * (t - 6) / 0.4 : 0.7);     // what auto exposure does: over a few frames
    both('exposure', 'Exposure step', 'exposure', { seconds, truth, gain: hardStep, view: (t) => ({ room, pose: roll(t) }) }, [
      ['tiles', 'in one frame, on tiles', { seconds, truth, gain: hardStep, view: (t) => ({ scene: sc, pose: roll(t) }) }],
      ['ramp_planks', 'over 0.4 s, on planks', { seconds, truth, gain: ramp, view: (t) => ({ scene: sp, pose: roll(t) }) }],
    ]);
  }
  return list;
}
export const SCENARIOS = scenarios();
export const scenario = (id) => SCENARIOS.find(s => s.id === id);
