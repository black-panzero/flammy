// The camera clips of clips.mjs, played straight into perception + navigation (no browser), and the pieces of the
// camera path that are pure enough to test here. The same clips run in a real browser with a fake camera in
// ../camera_e2e.py. Run: node --test
import { test } from 'node:test';
import assert from 'node:assert/strict';
import { clipTests } from './clip_tests.mjs';
import { createPerception, createFrameWatch } from '../../web/js/phone/perception.js';
import { safetyFilter, createNavigator, explain } from '../../web/js/phone/navigation.js';
import { scene, rect, reseed, W, H, UP } from './helpers.mjs';

// ---- the clips drawn by the app's own practice-room renderer (the independent ones: camera_clips_indoor_*.test.mjs)
clipTests(s => s.family === 'room');

// ---- thin lines on the floor against thin things that stand
const run = (p, n, frame) => { let r; for (let i = 0; i < n; i++) r = p.process(frame(i), W, H, { t: i * 100 }); return r; };
const line = (x, y0, y1, w = 2, color = [70, 60, 50]) => ({ x, y: y0, w, h: y1 - y0, color });

test('a dark seam running forward under the camera does not close the way; a wide dark thing does', () => {
  reseed();
  const seam = run(createPerception(), 8, (i) => (i < 4 ? scene() : scene({ boxes: [line(80, 62, 96, 1), line(79, 96, 120, 2)] })));     // thinner with distance, as a line on the floor is
  assert.equal(seam.blocked, false, `free ${seam.free}`); assert.ok(seam.free[1] > 0.8, `centre ${seam.free[1]}`);
  const across = run(createPerception(), 8, (i) => (i < 4 ? scene() : scene({ boxes: [{ x: 0, y: 100, w: 160, h: 2, color: [70, 60, 50] }, { x: 0, y: 117, w: 160, h: 3, color: [70, 60, 50] }] })));
  assert.equal(across.blocked, false, `seams across the way: free ${across.free}`); assert.ok(across.free[1] > 0.8);
  const wide = run(createPerception(), 8, (i) => (i < 4 ? scene() : scene({ boxes: [line(70, 62, 120, 20)] })));
  assert.equal(wide.blocked, true, `a 20 px wide dark band is a thing, not a seam: free ${wide.free}`);
});

test('a thin leg that stands up through the horizon is still an obstacle', () => {
  reseed();
  const leg = run(createPerception(), 8, (i) => (i < 4 ? scene() : scene({ boxes: [line(78, 20, 100, 4, [40, 40, 44])] })));     // foot at row 100, top well above the horizon
  assert.ok(leg.free[1] < 0.5, `centre free ${leg.free[1]} with a leg ahead`);
  const near = run(createPerception(), 8, (i) => (i < 4 ? scene() : scene({ boxes: [line(77, 10, 114, 7, [40, 40, 44])] })));
  assert.equal(near.blocked, true, `a leg near the wheels: free ${near.free}`);
});

// ---- exposure
test('the floor model follows an exposure step, and is not dragged along by a hand closing over the lens', () => {
  reseed();
  const p = createPerception(); let r;
  const gains = [...Array(6).fill(1), ...Array(6).fill(1.3), ...Array(6).fill(0.8)];
  gains.forEach((g, i) => { r = p.process(scene({ gain: g }), W, H, { t: i * 100 }); if (i > 2) assert.equal(r.blocked, false, `step ${i}, gain ${g}: free ${r.free}`); });
  // without the follower the same step closes the way: that is what the follower is for
  const model = p.floorModel().mean[0];
  assert.ok(Math.abs(model - 126 * 0.8) < 12, `model luma ${model.toFixed(0)} after the steps`);
  // covering: bright, half covered, dark for a while, half covered, bright
  reseed(); const q = createPerception();
  const cover = [...Array(6).fill(1), 0.55, ...Array(8).fill(0.03), 0.3, 0.7, ...Array(5).fill(1)];
  cover.forEach((g, i) => { r = q.process(scene({ gain: g }), W, H, { t: i * 100 }); });
  assert.equal(r.dark, false); assert.equal(r.blocked, false, `after uncovering: free ${r.free}, model ${q.floorModel().mean[0].toFixed(0)}`);
  // one thing getting bigger in the picture is not an exposure change
  reseed(); const o = createPerception();
  for (let i = 0; i < 14; i++) r = o.process(i < 5 ? scene() : scene({ boxes: [{ x: 80 - (i - 4) * 9, y: 20, w: (i - 4) * 18, h: 60 + (i - 4) * 6, color: [30, 30, 34] }] }), W, H, { t: i * 100 });
  assert.equal(r.blocked, true, `a dark thing filling the view: free ${r.free}`);
});

// ---- is the camera alive?
test('frame watch: the very same pixels for 200 to 300 ms mean stale; new pixels mean fresh again', () => {
  const w = createFrameWatch(), a = new Uint8ClampedArray(W * H * 4), b = new Uint8ClampedArray(W * H * 4); b[4000] = 1;
  assert.equal(w.stale(0), true, 'nothing seen yet');
  assert.equal(w.pixels(a, 0), true); assert.equal(w.stale(0), false);
  assert.equal(w.pixels(a, 100), false); assert.equal(w.stale(100), false, 'one repeat is a slow camera, not a frozen one');
  assert.equal(w.pixels(a, 200), false); assert.equal(w.stale(200), true, 'frozen 200 ms after the last new picture was seen');
  assert.equal(w.pixels(b, 300), true, 'one pixel changed'); assert.equal(w.stale(300), false);
  // a camera at 7.5 pictures a second looked at ten times a second is never stale
  const s = createFrameWatch(); let stale = 0;
  for (let t = 0; t < 5000; t += 100) { const f = new Uint8ClampedArray(64); f[0] = Math.floor(t / 133.3); s.pixels(f, t); if (t > 0 && s.stale(t)) stale++; }
  assert.equal(stale, 0);
});

test('frame watch: a quiet frame callback is never taken for a frozen camera', () => {
  const w = createFrameWatch(), f = (n) => { const a = new Uint8ClampedArray(64); a[0] = n; return a; };
  w.presented(10); w.pixels(f(1), 20); w.presented(70); w.pixels(f(2), 100);
  // the callback goes quiet (the browser stopped painting) while the camera keeps sending
  for (let t = 200, n = 3; t < 1500; t += 100, n++) { assert.equal(w.pixels(f(n), t), true); assert.equal(w.stale(t), false, `fresh at ${t} ms`); }
  // and the other way round: callbacks keep coming, the pixels do not change
  const z = createFrameWatch(); z.pixels(f(1), 0);
  for (let t = 50; t <= 300; t += 50) z.presented(t);
  z.pixels(f(1), 100); z.pixels(f(1), 200);
  assert.equal(z.stale(200), true);
});

// ---- the phone in a hand (virtual robot driven by a real camera)
test('phone in hand: a knock is ignored, tipping pauses without ending the mode; on a real robot both halt', () => {
  const see = { t: 0, free: [1, 1, 1], blocked: false, close: false, dark: false, stale: false, learning: false };
  const base = { perception: see, robotState: UP, now: 0 };
  assert.equal(safetyFilter(0.1, 0, { ...base, imu: { tiltDeg: 3, bumpG: 2.5 }, phoneInHand: true }).v, 0.1);
  const tip = safetyFilter(0.1, 0.2, { ...base, imu: { tiltDeg: 40, bumpG: 0 }, phoneInHand: true });
  assert.deepEqual([tip.v, tip.w, tip.stop, tip.halt, tip.reason], [0, 0, true, false, 'phone_tilt']);
  assert.equal(safetyFilter(0.1, 0, { ...base, imu: { tiltDeg: 40, bumpG: 0 } }).halt, true);
  assert.equal(safetyFilter(0.1, 0, { ...base, imu: { tiltDeg: 0, bumpG: 2.5 } }).reason, 'bump');
  const nav = createNavigator(); nav.setMode('explore');
  const o = nav.step({ ...base, imu: { tiltDeg: 40, bumpG: 0 }, phoneInHand: true, dt: 0.1 });
  assert.equal(o.halt, false); assert.equal(o.reason, 'phone_tilt'); assert.equal(nav.mode, 'explore');
  assert.match(explain(o.status, o.reason), /phone/i); assert.ok(!explain(o.status, o.reason).includes('—'));
});
