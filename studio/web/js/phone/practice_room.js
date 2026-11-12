// Practice room: a small pretend room for the virtual robot, so "see, decide, drive" can run with no hardware.
// The simulated robot has no camera, so the app draws what a camera on it would see (first person, flat colours)
// from the robot's position, and feeds that picture to perception.js exactly like a camera frame.
//
// Room coordinates: metres, x forward from where autopilot started, y to the left, heading in degrees (+ = left).
// The room is a 2D floor plan: four walls, a few boxes, one ball. Everything here is pure (typed arrays in, typed
// arrays out); only drawMiniMap() touches a canvas context.
//
// The default layout puts its boxes where the Flamy simulator scene has real ones (robots/*/mjcf/scene.xml: boxes at
// 1.2, 0.6 and 1.6, -0.7, a post at -0.9, 0.8, a wall with a door at x = 2.5), so a virtual robot started at the
// simulator's origin does not knock into things it was never shown. That match is by design only: the room is
// placed relative to where autopilot started, and the simulator knows nothing about it.

export const CAMERA = { height: 0.15, hfovDeg: 70 };     // camera 15 cm above the floor, level, 70 degrees wide

export function createRoom(over = {}) {
  return {
    bounds: { x0: -1.1, x1: 2.2, y0: -1.4, y1: 1.4 },
    wallHeight: 2.0,
    robotRadius: 0.11,
    floor: [150, 128, 100], wall: [214, 210, 200], ceiling: [46, 46, 50],
    boxes: [
      { name: 'red box', x: 1.2, y: 0.6, w: 0.26, d: 0.26, h: 0.3, color: [176, 84, 58] },
      { name: 'green box', x: 1.6, y: -0.7, w: 0.36, d: 0.22, h: 0.4, color: [96, 136, 104] },
      { name: 'purple box', x: -0.8, y: 0.85, w: 0.3, d: 0.3, h: 0.5, color: [120, 82, 128] },
      { name: 'yellow box', x: 0.35, y: -1.0, w: 0.26, d: 0.26, h: 0.25, color: [201, 160, 52] },
    ],
    // the thing to follow: rolls slowly round a flat oval while its clock runs, mostly left and right across the
    // start view, so a robot that keeps its distance is not run over by it
    ball: { r: 0.08, color: [232, 62, 140], cx: 0.95, cy: 0, rx: 0.12, ry: 0.38, period: 60 },
    ...over,
  };
}

export function ballAt(room, t = 0) {
  const b = room.ball; if (!b) return null;
  const a = (2 * Math.PI * t) / b.period;
  return { x: b.cx + b.rx * Math.cos(a), y: b.cy + b.ry * Math.sin(a), r: b.r };
}

// ---- floor plan queries
// Signed distance in metres from a point to the nearest wall or box face: negative inside a box or outside the room.
export function distanceToNearest(room, x, y) {
  const B = room.bounds;
  let d = Math.min(x - B.x0, B.x1 - x, y - B.y0, B.y1 - y);
  for (const b of room.boxes) {
    const dx = Math.abs(x - b.x) - b.w / 2, dy = Math.abs(y - b.y) - b.d / 2;
    const out = Math.hypot(Math.max(dx, 0), Math.max(dy, 0)) + Math.min(Math.max(dx, dy), 0);
    if (out < d) d = out;
  }
  return d;
}
// Is this point in a box or outside the walls? `margin` grows every obstacle (pass the robot's radius).
export const insideObstacle = (room, x, y, margin = 0) => distanceToNearest(room, x, y) < margin;

function hitBox(px, py, dx, dy, x0, x1, y0, y1) {       // first face a ray from outside meets: [distance, face] or null
  let t0 = -Infinity, t1 = Infinity, face = 0;
  if (Math.abs(dx) < 1e-9) { if (px < x0 || px > x1) return null; }
  else { let a = (x0 - px) / dx, b = (x1 - px) / dx; if (a > b) { const s = a; a = b; b = s; } if (a > t0) { t0 = a; face = 0; } if (b < t1) t1 = b; }
  if (Math.abs(dy) < 1e-9) { if (py < y0 || py > y1) return null; }
  else { let a = (y0 - py) / dy, b = (y1 - py) / dy; if (a > b) { const s = a; a = b; b = s; } if (a > t0) { t0 = a; face = 1; } if (b < t1) t1 = b; }
  return t0 <= t1 && t1 > 0 && t0 > 0 ? [t0, face] : null;
}
function hitWalls(px, py, dx, dy, B) {                  // from inside the room: where the ray leaves it
  let t = Infinity, face = 0;
  if (dx > 1e-9) t = (B.x1 - px) / dx; else if (dx < -1e-9) t = (B.x0 - px) / dx;
  const ty = dy > 1e-9 ? (B.y1 - py) / dy : dy < -1e-9 ? (B.y0 - py) / dy : Infinity;
  if (ty < t) { t = ty; face = 1; }
  return [Math.max(t, 0), face];
}
// Distance along a ray (angle in degrees, room frame) to the first wall or box. For tests and the mini map.
export function castRay(room, x, y, angleDeg) {
  const a = angleDeg * Math.PI / 180, dx = Math.cos(a), dy = Math.sin(a);
  let d = hitWalls(x, y, dx, dy, room.bounds)[0];
  for (const b of room.boxes) {
    const h = hitBox(x, y, dx, dy, b.x - b.w / 2, b.x + b.w / 2, b.y - b.d / 2, b.y + b.d / 2);
    if (h && h[0] < d) d = h[0];
  }
  return d;
}

// ---- first-person picture
// out = { data: Uint8ClampedArray(width * height * 4), width, height }; pose = { x, y, heading (deg) }.
// opts.ballT: the ball's clock in seconds (leave out to hide the ball). Returns `out`.
const depthBuf = new Map();
export function renderRoom(room, pose, out, opts = {}) {
  const W = out.width, H = out.height, d = out.data, cam = opts.camera || CAMERA;
  const f = (W / 2) / Math.tan((cam.hfovDeg * Math.PI / 180) / 2), cx = W / 2, cy = H / 2, ch = cam.height;
  let z = depthBuf.get(W * H); if (!z) { z = new Float32Array(W * H); depthBuf.set(W * H, z); }
  z.fill(1e9);
  const ha = pose.heading * Math.PI / 180, B = room.bounds;
  const [fr, fg, fb] = room.floor, [cr, cg, cb] = room.ceiling;
  const hits = [];
  const put = (i, r, g, b) => { d[i] = r; d[i + 1] = g; d[i + 2] = b; d[i + 3] = 255; };
  const slab = (x, dist, height, col, shade) => {            // one column of a wall or a box
    const top = Math.max(0, Math.round(cy - f * (height - ch) / dist)), bot = Math.min(H, Math.round(cy + f * ch / dist));
    const r = col[0] * shade, g = col[1] * shade, b = col[2] * shade;
    for (let y = top; y < bot; y++) { const p = y * W + x; if (dist < z[p]) { z[p] = dist; put(p * 4, r, g, b); } }
  };
  for (let x = 0; x < W; x++) {
    const tanRel = (cx - (x + 0.5)) / f, rel = Math.atan(tanRel), a = ha + rel, dx = Math.cos(a), dy = Math.sin(a), cosRel = Math.cos(rel);
    // ceiling, then the floor with a grain that follows the ground (so it moves right when the robot moves)
    for (let y = 0; y < cy; y++) put((y * W + x) * 4, cr, cg, cb);
    for (let y = Math.ceil(cy); y < H; y++) {
      const dist = f * ch / (y + 0.5 - cy), ray = dist / cosRel, wx = pose.x + ray * dx, wy = pose.y + ray * dy;
      const ix = Math.floor(wx / 0.03), iy = Math.floor(wy / 0.03);
      let n = (((ix * 73856093) ^ (iy * 19349663)) >>> 0) % 255 / 127 - 1;          // -1..1 speckle
      const near = 1 / (1 + dist * 1.2);
      const seam = Math.abs(wy / 0.3 - Math.round(wy / 0.3)) * 0.3 < 0.006 ? -9 : 0;  // floorboards every 30 cm
      n = (n * 8 + seam) * near;
      put((y * W + x) * 4, fr + n, fg + n, fb + n * 0.8);
    }
    const wallHit = hitWalls(pose.x, pose.y, dx, dy, B);
    slab(x, Math.max(wallHit[0] * cosRel, 0.02), room.wallHeight, room.wall, wallHit[1] ? 0.86 : 1);
    hits.length = 0;
    for (const b of room.boxes) {
      const h = hitBox(pose.x, pose.y, dx, dy, b.x - b.w / 2, b.x + b.w / 2, b.y - b.d / 2, b.y + b.d / 2);
      if (h) hits.push([h[0] * cosRel, h[1], b]);
    }
    for (const h of hits) slab(x, Math.max(h[0], 0.02), h[2].h, h[2].color, h[1] ? 0.8 : 1);
  }
  const ball = opts.ballT != null ? ballAt(room, opts.ballT) : null;
  if (ball) {
    const bx = ball.x - pose.x, by = ball.y - pose.y, fwd = bx * Math.cos(ha) + by * Math.sin(ha), left = -bx * Math.sin(ha) + by * Math.cos(ha);
    if (fwd > 0.05) {
      const sx = cx - f * left / fwd, sy = cy + f * (ch - ball.r) / fwd, rad = f * ball.r / fwd;
      const [r, g, b] = room.ball.color;
      for (let y = Math.max(0, Math.floor(sy - rad)); y < Math.min(H, Math.ceil(sy + rad)); y++) {
        for (let x = Math.max(0, Math.floor(sx - rad)); x < Math.min(W, Math.ceil(sx + rad)); x++) {
          const ex = x + 0.5 - sx, ey = y + 0.5 - sy, p = y * W + x;
          if (ex * ex + ey * ey <= rad * rad && fwd < z[p]) { z[p] = fwd; const k = ey > rad * 0.45 ? 0.82 : 1; put(p * 4, r * k, g * k, b * k); }
        }
      }
    }
  }
  return out;
}

// ---- where the robot is in the room, from Studio `state` messages (x_mm, y_mm, heading_deg: the robot's own
// dead reckoning). The first message after reset() is the room's start point. A jump (simulator reset) is absorbed.
export function createRoomPose(start = { x: 0, y: 0, heading: 0 }) {
  const home = { ...start };
  let origin = null, last = null, pose = { ...start };
  const rel = (st) => {
    const a = -origin.h * Math.PI / 180, dx = (st.x_mm - origin.x) / 1000, dy = (st.y_mm - origin.y) / 1000, s = start.heading * Math.PI / 180;
    const rx = dx * Math.cos(a) - dy * Math.sin(a), ry = dx * Math.sin(a) + dy * Math.cos(a);
    return { x: start.x + rx * Math.cos(s) - ry * Math.sin(s), y: start.y + rx * Math.sin(s) + ry * Math.cos(s), heading: ((start.heading + st.heading_deg - origin.h + 540) % 360) - 180 };
  };
  return {
    reset(at) { origin = null; last = null; start = { ...(at || home) }; pose = { ...start }; },
    update(st) {
      if (!st || !Number.isFinite(st.x_mm) || !Number.isFinite(st.y_mm) || !Number.isFinite(st.heading_deg)) return pose;
      if (origin && last && Math.hypot(st.x_mm - last.x_mm, st.y_mm - last.y_mm) > 400) { start = { ...pose }; origin = null; }   // odometry jumped: carry on from here
      if (!origin) origin = { x: st.x_mm, y: st.y_mm, h: st.heading_deg };
      last = { x_mm: st.x_mm, y_mm: st.y_mm };
      pose = rel(st);
      return pose;
    },
    get pose() { return pose; },
  };
}

// ---- small top-down map. `g` is a canvas 2D context, drawn into w x h CSS pixels.
export function drawMiniMap(g, room, pose, w, h, opts = {}) {
  const B = room.bounds, pad = 4, k = Math.min((w - 2 * pad) / (B.y1 - B.y0), (h - 2 * pad) / (B.x1 - B.x0));
  // forward (x) is up, left (y) is left
  const X = (y) => w / 2 - (y - (B.y0 + B.y1) / 2) * k, Y = (x) => h / 2 - (x - (B.x0 + B.x1) / 2) * k;
  const rgb = (c, a = 1) => `rgba(${c[0]},${c[1]},${c[2]},${a})`;
  g.clearRect(0, 0, w, h);
  g.fillStyle = opts.floor || '#1F1F22'; g.strokeStyle = opts.line || 'rgba(255,255,255,.28)'; g.lineWidth = 1;
  g.fillRect(X(B.y1), Y(B.x1), (B.y1 - B.y0) * k, (B.x1 - B.x0) * k); g.strokeRect(X(B.y1) + 0.5, Y(B.x1) + 0.5, (B.y1 - B.y0) * k - 1, (B.x1 - B.x0) * k - 1);
  for (const b of room.boxes) { g.fillStyle = rgb(b.color); g.fillRect(X(b.y + b.d / 2), Y(b.x + b.w / 2), b.d * k, b.w * k); }
  if (opts.trail && opts.trail.length > 1) {
    g.strokeStyle = opts.trailColor || 'rgba(243,241,236,.35)'; g.beginPath();
    opts.trail.forEach((p, i) => (i ? g.lineTo(X(p.y), Y(p.x)) : g.moveTo(X(p.y), Y(p.x)))); g.stroke();
  }
  const ball = opts.ballT != null ? ballAt(room, opts.ballT) : null;
  if (ball) { g.fillStyle = rgb(room.ball.color); g.beginPath(); g.arc(X(ball.y), Y(ball.x), Math.max(2.5, ball.r * k), 0, 2 * Math.PI); g.fill(); }
  const a = pose.heading * Math.PI / 180, px = X(pose.y), py = Y(pose.x), s = Math.max(5, room.robotRadius * k * 1.6);
  const dir = (da, len) => [px - Math.sin(a + da) * len, py - Math.cos(a + da) * len];
  g.fillStyle = opts.robot || '#FF6A2B'; g.beginPath();
  g.moveTo(...dir(0, s)); g.lineTo(...dir(2.5, s * 0.8)); g.lineTo(...dir(-2.5, s * 0.8)); g.closePath(); g.fill();
}
