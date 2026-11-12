import test from 'node:test';
import assert from 'node:assert/strict';
import { createPerception } from '../../web/js/phone/perception.js';
import { createRoom, renderRoom, insideObstacle, distanceToNearest, castRay, createRoomPose, ballAt, CAMERA } from '../../web/js/phone/practice_room.js';
import { runLoop } from './closed_loop.mjs';
import { W, H } from './helpers.mjs';

const room = createRoom();
const img = () => ({ data: new Uint8ClampedArray(W * H * 4), width: W, height: H });
const px = (o, x, y) => Array.from(o.data.subarray((y * W + x) * 4, (y * W + x) * 4 + 3));
const near = (a, b, tol = 14) => a.every((v, i) => Math.abs(v - b[i]) <= tol);

test('floor plan: inside boxes and outside the walls is "obstacle", distances are right', () => {
  assert.equal(insideObstacle(room, 0, 0), false);
  assert.equal(insideObstacle(room, 1.2, 0.6), true);                     // middle of the red box
  assert.equal(insideObstacle(room, 2.5, 0), true); assert.equal(insideObstacle(room, 0, -1.6), true);   // beyond the walls
  assert.ok(Math.abs(distanceToNearest(room, 0, 0) - 0.901) < 0.02, `${distanceToNearest(room, 0, 0)}`);  // nearest: the yellow box corner
  assert.ok(Math.abs(distanceToNearest(room, 2.0, 0) - 0.2) < 1e-9);       // front wall
  assert.ok(distanceToNearest(room, 1.2, 0.6) < -0.1);
  assert.equal(insideObstacle(room, 1.0, 0.6, 0), false); assert.equal(insideObstacle(room, 1.0, 0.6, 0.11), true);   // 7 cm from the red box
  assert.ok(Math.abs(castRay(room, 0, 0, 0) - 2.2) < 1e-9); assert.ok(Math.abs(castRay(room, 0, 0, 90) - 1.4) < 1e-9);
  assert.ok(Math.abs(castRay(room, 0, 0.6, 0) - 1.07) < 1e-9, 'a ray at the red box stops at its face');
  for (let t = 0; t < 60; t += 2) { const b = ballAt(room, t); assert.ok(distanceToNearest(room, b.x, b.y) > b.r + 0.05, 'the ball keeps clear of boxes'); }
});

test('picture: floor below, wall ahead above, a box where a box is, the ball when it is shown', () => {
  const o = renderRoom(room, { x: 0, y: 0, heading: 0 }, img());
  assert.ok(near(px(o, 80, 115), room.floor), `floor ${px(o, 80, 115)}`);
  assert.ok(near(px(o, 80, 40), room.wall, 2), `wall ${px(o, 80, 40)}`);
  renderRoom(room, { x: 0.4, y: 0.6, heading: 0 }, o);                     // 0.67 m in front of the red box
  assert.ok(near(px(o, 80, 62), room.boxes[0].color, 2), `red box ${px(o, 80, 62)}`);
  const f = (W / 2) / Math.tan(CAMERA.hfovDeg * Math.PI / 360), foot = Math.round(H / 2 + f * CAMERA.height / 0.67);
  assert.ok(near(px(o, 80, foot - 2), room.boxes[0].color, 2) && near(px(o, 80, foot + 2), room.floor), 'its foot is where the geometry says');
  renderRoom(room, { x: 0, y: 0, heading: 0 }, o, { ballT: 0 });           // ball 1.07 m straight ahead
  assert.ok(near(px(o, 80, 68), room.ball.color, 2), `ball ${px(o, 80, 68)}`);
  renderRoom(room, { x: 0, y: 0, heading: 90 }, o, { ballT: 0 });
  assert.ok(!near(px(o, 80, 68), room.ball.color, 40), 'no ball when looking left');
});

test('perception on the picture agrees with the floor plan', () => {
  const p = createPerception({ width: W, height: H }), o = img();
  let r;
  for (let i = 0; i < 6; i++) r = p.process(renderRoom(room, { x: 0, y: 0, heading: 0 }, o).data, W, H, { t: i * 100 });
  assert.equal(r.blocked, false); assert.ok(r.free[1] > 0.8, `open: ${r.free}`);
  // drive at the front wall: free centre follows 1 - 0.285 / distance
  for (const d of [1.2, 0.8, 0.6, 0.45]) {
    for (let i = 0; i < 6; i++) r = p.process(renderRoom(room, { x: 2.2 - d, y: 0, heading: 0 }, o).data, W, H, { t: 1000 + i * 100 });
    const expect = 1 - (CAMERA.height * 114.25 / 60) / d;
    assert.ok(Math.abs(r.free[1] - expect) < 0.08, `wall at ${d} m: free ${r.free[1]} expected ${expect.toFixed(2)}`);
  }
  for (let i = 0; i < 6; i++) r = p.process(renderRoom(room, { x: 1.85, y: 0, heading: 0 }, o).data, W, H, { t: 3000 + i * 100 });
  assert.equal(r.blocked, true, 'wall 0.35 m ahead is blocked');
  // red box ahead on the left: more room on the right
  for (let i = 0; i < 6; i++) r = p.process(renderRoom(room, { x: 0.45, y: 0.45, heading: 0 }, o).data, W, H, { t: 4000 + i * 100 });
  assert.ok(r.bias < -0.05 && r.free[0] < r.free[2], `bias ${r.bias} free ${r.free}`);
});

test('room pose: follows the robot from where autopilot started, and survives an odometry reset', () => {
  const rp = createRoomPose();
  let p = rp.update({ x_mm: 2000, y_mm: -500, heading_deg: 90 });
  assert.deepEqual([p.x, p.y, p.heading], [0, 0, 0]);
  p = rp.update({ x_mm: 2000, y_mm: -200, heading_deg: 120 });             // 0.3 m along its own forward axis, 30 degrees left
  assert.ok(Math.abs(p.x - 0.3) < 1e-9 && Math.abs(p.y) < 1e-9 && Math.abs(p.heading - 30) < 1e-9, JSON.stringify(p));
  p = rp.update({ x_mm: 0, y_mm: 0, heading_deg: 0 });                     // simulator reset
  assert.ok(Math.abs(p.x - 0.3) < 1e-9 && Math.abs(p.heading - 30) < 1e-9, 'stays where it was in the room');
  p = rp.update({ x_mm: 100, y_mm: 0, heading_deg: 0 });
  assert.ok(Math.abs(p.x - (0.3 + 0.1 * Math.cos(Math.PI / 6))) < 1e-9 && Math.abs(p.y - 0.05) < 1e-9, JSON.stringify(p));
  rp.reset(); p = rp.update({ x_mm: 700, y_mm: 700, heading_deg: -40 });
  assert.deepEqual([p.x, p.y, p.heading], [0, 0, 0]);
});

// The whole loop in node: toy robot, the real renderer, the real perception, the real navigator.
for (const [name, opts] of [
  ['from the start point', {}],
  ['a robot that turns badly (like the simulated Flamy)', { yawGain: 0.08 }],
  ['facing the back wall', { start: { x: 0, y: 0, heading: 180 } }],
  ['next to the red box, turning badly, sluggish', { start: { x: 0.6, y: 0.9, heading: 20 }, yawGain: 0.3, lag: 0.5 }],
  ['starting with its nose at the front wall', { start: { x: 1.9, y: 0, heading: 0 } }],
]) {
  test(`closed loop, explore for 60 s without touching anything: ${name}`, () => {
    const r = runLoop({ mode: 'explore', seconds: 60, ...opts });
    console.log(`explore 60 s (${name}): closest ${r.minClear.toFixed(3)} m to a wall or box (robot radius ${r.robotRadius}), travelled ${r.path.toFixed(2)} m, ${JSON.stringify(r.statuses)}`);
    assert.ok(r.minClear > r.robotRadius, `came within ${r.minClear.toFixed(3)} m`);
    assert.ok(!r.statuses.stuck, 'never stuck');
    assert.ok(r.path > (opts.yawGain ? 1.0 : 3.0), `it did explore: ${r.path.toFixed(2)} m`);
  });
}

test('closed loop, follow the rolling ball for 90 s: stays centred, keeps its distance, touches nothing', () => {
  for (const yawGain of [1, 0.08]) {
    const r = runLoop({ mode: 'follow', seconds: 90, tapBall: true, ballMoves: true, yawGain });
    const late = r.ballDist.slice(200), xs = r.xs.slice(200).filter(v => v != null);
    const worstX = Math.max(...xs.map(Math.abs));
    console.log(`follow 90 s (yaw gain ${yawGain}): ball distance ${Math.min(...late).toFixed(2)} to ${Math.max(...late).toFixed(2)} m, worst off-centre ${worstX.toFixed(2)}, closest ${r.minClear.toFixed(2)} m to a wall or box`);
    assert.ok(Math.min(...r.ballDist) > 0.4 && Math.max(...late) < 0.95, 'keeps a steady distance');
    assert.ok(worstX < (yawGain === 1 ? 0.12 : 0.6), `centred: ${worstX}`);
    assert.ok(r.minClear > r.robotRadius);
  }
});
