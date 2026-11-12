// Synthetic pictures and a toy robot for the phone autopilot tests (node --test, no packages).
export const W = 160, H = 120;

let seed = 12345;
export const rnd = () => { seed = (seed * 1664525 + 1013904223) >>> 0; return seed / 4294967296; };
export const reseed = (s = 12345) => { seed = s; };

// A level camera over a speckled floor: floor below the horizon, a pale wall above it.
export function scene({ floor = [150, 128, 100], wall = [214, 210, 200], noise = 8, boxes = [], gain = 1 } = {}) {
  const d = new Uint8ClampedArray(W * H * 4);
  for (let y = 0; y < H; y++) {
    for (let x = 0; x < W; x++) {
      const i = (y * W + x) * 4, c = y < H / 2 ? wall : floor, n = y < H / 2 ? 0 : (rnd() - 0.5) * 2 * noise;
      d[i] = (c[0] + n) * gain; d[i + 1] = (c[1] + n) * gain; d[i + 2] = (c[2] + n) * gain; d[i + 3] = 255;
    }
  }
  for (const b of boxes) rect(d, b);
  return d;
}
// box: { x, y, w, h, color } in pixels, (x, y) = top left
export function rect(d, { x, y, w, h, color }) {
  for (let yy = Math.max(0, Math.round(y)); yy < Math.min(H, Math.round(y + h)); yy++) {
    for (let xx = Math.max(0, Math.round(x)); xx < Math.min(W, Math.round(x + w)); xx++) {
      const i = (yy * W + xx) * 4; d[i] = color[0]; d[i + 1] = color[1]; d[i + 2] = color[2];
    }
  }
  return d;
}
// A box standing on the floor in the middle of the way, `dist` 0..1: 0 = far (foot at the horizon), 1 = at the wheels.
export function boxAhead(dist, { cx = W / 2, color = [60, 90, 150] } = {}) {
  const foot = H / 2 + dist * (H / 2), half = 8 + dist * 40;
  return { x: cx - half, y: foot - half * 1.6, w: 2 * half, h: half * 1.6, color };
}
export const UP = { state_name: 'balancing', pitch_deg: 1, heading_deg: 0, x_mm: 0, y_mm: 0 };

// Toy robot: a unicycle that answers commands with a short lag. `yawGain` < 1 = a robot that turns badly.
export function unicycle({ x = 0, y = 0, heading = 0, lag = 0.2, yawGain = 1 } = {}) {
  const r = { x, y, heading, v: 0, w: 0, path: 0 };
  r.step = (cv, cw, dt) => {
    for (let i = 0; i < 10; i++) {
      const h = dt / 10, k = Math.min(1, h / lag);
      r.v += (cv - r.v) * k; r.w += (cw * yawGain - r.w) * k;
      r.heading += r.w * h * 180 / Math.PI;
      r.x += r.v * Math.cos(r.heading * Math.PI / 180) * h; r.y += r.v * Math.sin(r.heading * Math.PI / 180) * h;
      r.path += Math.abs(r.v) * h;
    }
  };
  r.state = () => ({ state_name: 'balancing', pitch_deg: 0, heading_deg: ((r.heading + 540) % 360) - 180, x_mm: r.x * 1000, y_mm: r.y * 1000 });
  return r;
}
