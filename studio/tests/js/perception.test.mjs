import test from 'node:test';
import assert from 'node:assert/strict';
import { createPerception } from '../../web/js/phone/perception.js';
import { W, H, scene, rect, boxAhead, reseed } from './helpers.mjs';

const run = (p, frames, make, t0 = 0) => { let r; for (let i = 0; i < frames; i++) r = p.process(make(i), W, H, { t: t0 + i * 100 }); return r; };

test('open floor: free is high everywhere and the way is not blocked', () => {
  reseed();
  const p = createPerception({ width: W, height: H });
  const first = p.process(scene(), W, H, { t: 0 });
  assert.equal(first.learning, true, 'the first frame only learns the floor');
  const r = run(p, 10, () => scene(), 100);
  assert.equal(r.ready, true); assert.equal(r.blocked, false); assert.equal(r.dark, false);
  for (const f of r.free) assert.ok(f > 0.85, `free ${r.free}`);
});

test('a box coming closer in the middle: centre free drops, then blocked; sides stay open', () => {
  reseed();
  const p = createPerception({ width: W, height: H });
  run(p, 6, () => scene());
  const seen = [];
  for (let i = 0; i <= 20; i++) {
    const r = p.process(scene({ boxes: [boxAhead(i / 20)] }), W, H, { t: 600 + i * 100 });
    seen.push(r);
  }
  const c = seen.map(r => r.free[1]);
  assert.ok(c[2] > 0.7 && c[20] < 0.1, `centre ${c.map(v => v.toFixed(2))}`);
  for (let i = 3; i < c.length; i++) assert.ok(c[i] <= c[i - 1] + 0.03, 'centre free falls as the box comes closer');
  assert.equal(seen[4].blocked, false); assert.equal(seen[20].blocked, true); assert.equal(seen[20].close, true);
  assert.ok(seen[12].free[0] > 0.6 && seen[12].free[2] > 0.6, `sides ${seen[12].free}`);
  assert.ok(seen.slice(6, 20).some(r => r.approaching), 'a growing box reads as approaching');
});

test('a box on the left closes the left, not the centre', () => {
  reseed();
  const p = createPerception({ width: W, height: H });
  run(p, 6, () => scene());
  const r = run(p, 6, () => scene({ boxes: [{ x: 0, y: 40, w: 34, h: 50, color: [70, 120, 80] }] }), 600);
  assert.ok(r.free[0] < 0.75 && r.free[2] > 0.85 && r.free[1] > 0.8 && !r.blocked, `free ${r.free}`);
});

test('blocked does not flicker around the threshold', () => {
  reseed();
  const p = createPerception({ width: W, height: H });
  run(p, 6, () => scene());
  // foot of the box wobbles a few pixels around the place where centre free is about 0.33
  let flips = 0, prev = null;
  for (let i = 0; i < 60; i++) {
    const foot = H / 2 + (1 - 0.33) * (H / 2) + (i % 2 ? 3 : -3);
    const r = p.process(scene({ boxes: [{ x: 50, y: foot - 50, w: 60, h: 50, color: [60, 90, 150] }] }), W, H, { t: 600 + i * 100 });
    if (prev != null && r.blocked !== prev) flips++;
    prev = r.blocked;
  }
  assert.ok(flips <= 1, `blocked changed ${flips} times`);
});

test('dark frame: dark, blocked, and the floor model is not spoiled', () => {
  reseed();
  const p = createPerception({ width: W, height: H });
  run(p, 6, () => scene());
  const before = p.floorModel().mean.slice();
  const r = run(p, 10, () => scene({ gain: 0.08 }), 600);
  assert.equal(r.dark, true); assert.equal(r.blocked, true); assert.deepEqual(r.free, [0, 0, 0]);
  assert.deepEqual(p.floorModel().mean, before);
  const back = run(p, 5, () => scene(), 1600);
  assert.equal(back.dark, false); assert.equal(back.blocked, false);
});

test('stale: an old result is marked stale by read()', () => {
  reseed();
  const p = createPerception({ width: W, height: H });
  run(p, 6, () => scene());                       // last frame at t = 500
  assert.equal(p.read(600).stale, false);
  assert.equal(p.read(900).stale, true);
  assert.equal(p.process(null, 0, 0, { t: 1000 }).stale, true, 'no picture at all is stale too');
});

test('the floor is not relearnt from an obstacle that fills the strip', () => {
  reseed();
  const p = createPerception({ width: W, height: H });
  run(p, 6, () => scene());
  const wall = () => scene({ boxes: [{ x: 0, y: 30, w: W, h: 90, color: [60, 90, 150] }] });
  const r = run(p, 100, wall, 600);              // 10 s staring at a blue wall
  assert.equal(r.blocked, true); assert.equal(r.floorChanged, true); assert.ok(r.free[1] < 0.05);
  const back = run(p, 5, () => scene(), 10600);
  assert.equal(back.blocked, false);
});

test('slow change of light is followed, a brightness step within reason is tolerated', () => {
  reseed();
  const p = createPerception({ width: W, height: H });
  run(p, 6, () => scene());
  let r;
  for (let i = 0; i < 150; i++) r = p.process(scene({ gain: 1 - 0.3 * i / 150 }), W, H, { t: 600 + i * 100 });   // 30 % dimmer over 15 s
  assert.equal(r.blocked, false); assert.ok(r.free[1] > 0.85, `free ${r.free}`);
});

test('colour target: tapped blob is found, x follows it, size grows as it comes closer', () => {
  reseed();
  const p = createPerception({ width: W, height: H });
  const pink = [232, 62, 140];
  const frame = (cx, half) => scene({ boxes: [{ x: cx - half, y: 70 - half, w: 2 * half, h: 2 * half, color: pink }, { x: 10, y: 20, w: 20, h: 30, color: [70, 120, 80] }] });
  run(p, 6, () => frame(80, 8));
  assert.equal(p.process(frame(80, 8), W, H, { t: 600 }).target, null);
  p.setTarget(80 / W, 70 / H);
  p.process(frame(80, 8), W, H, { t: 700 });
  let r = p.process(frame(80, 8), W, H, { t: 800 });
  assert.equal(r.target.seen, true); assert.ok(Math.abs(r.target.x) < 0.06, `x ${r.target.x}`);
  assert.deepEqual(p.targetColor(), pink);
  r = p.process(frame(130, 8), W, H, { t: 900 });
  assert.ok(r.target.seen && r.target.x > 0.5, `right: ${r.target.x}`);
  r = p.process(frame(30, 8), W, H, { t: 1000 });
  assert.ok(r.target.seen && r.target.x < -0.5, `left: ${r.target.x}`);
  const small = p.process(frame(80, 6), W, H, { t: 1100 }).target.size, big = p.process(frame(80, 20), W, H, { t: 1200 }).target.size;
  assert.ok(big > small * 2, `size ${small} -> ${big}`);
  r = p.process(scene(), W, H, { t: 1300 });
  assert.equal(r.target.seen, false);
  p.clearTarget();
  assert.equal(p.process(frame(80, 8), W, H, { t: 1400 }).target, null);
});

test('motion: a still picture is still, a sideways slide is motion but not approaching', () => {
  reseed();
  const p = createPerception({ width: W, height: H });
  const still = scene({ noise: 0, boxes: [{ x: 60, y: 30, w: 30, h: 40, color: [60, 90, 150] }] });
  run(p, 5, () => still);
  assert.equal(p.process(still, W, H, { t: 500 }).motion, 0);
  let r, any = false;
  for (let i = 0; i < 12; i++) {
    r = p.process(scene({ noise: 0, boxes: [{ x: 30 + i * 4, y: 30, w: 30, h: 40, color: [60, 90, 150] }] }), W, H, { t: 600 + i * 100 });
    any = any || r.approaching;
  }
  assert.ok(r.motion > 0.005, `motion ${r.motion}`); assert.equal(any, false, 'a pan is not something approaching');
});

test('any frame size works and one frame is cheap', () => {
  reseed();
  const p = createPerception({ width: W, height: H });
  const big = new Uint8ClampedArray(320 * 240 * 4);
  const small = scene();
  for (let y = 0; y < 240; y++) for (let x = 0; x < 320; x++) { const i = (y * 320 + x) * 4, j = ((y >> 1) * W + (x >> 1)) * 4; big[i] = small[j]; big[i + 1] = small[j + 1]; big[i + 2] = small[j + 2]; big[i + 3] = 255; }
  const r = run(p, 6, () => big);
  // helper `run` passes W, H; do it properly at 320 x 240
  const p2 = createPerception({ width: W, height: H });
  let r2; for (let i = 0; i < 6; i++) r2 = p2.process(big, 320, 240, { t: i * 100 });
  assert.equal(r2.blocked, false); assert.ok(r2.free[1] > 0.85);
  p2.setTarget(0.5, 0.8);
  const frames = Array.from({ length: 20 }, (_, i) => scene({ boxes: [boxAhead(i / 20)] }));
  const t0 = performance.now();
  for (let i = 0; i < 200; i++) p2.process(frames[i % 20], W, H, { t: 1000 + i * 100 });
  const ms = (performance.now() - t0) / 200;
  assert.ok(ms < 5, `${ms.toFixed(2)} ms per frame`);
  console.log(`perception: ${ms.toFixed(3)} ms per 160x120 frame in node`);
  void r;
});
