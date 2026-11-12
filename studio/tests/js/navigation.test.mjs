import test from 'node:test';
import assert from 'node:assert/strict';
import { createPerception } from '../../web/js/phone/perception.js';
import { createNavigator, safetyFilter, createImuMonitor, explain, NAV_DEFAULTS } from '../../web/js/phone/navigation.js';
import { W, H, scene, boxAhead, reseed, UP } from './helpers.mjs';

const see = (over = {}) => ({ t: 0, ready: true, learning: false, dark: false, stale: false, free: [1, 1, 1], blocked: false, close: false, approaching: false, target: null, ...over });
// run the navigator on a fixed view for a while
function hold(nav, perception, seconds, t0 = 0, state = UP) {
  const out = [];
  for (let i = 0; i < seconds * 10; i++) { const now = t0 + i * 100; out.push(nav.step({ perception: { ...perception, t: now }, robotState: state, dt: 0.1, now })); }
  return out;
}

test('stop mode gives zero', () => {
  const nav = createNavigator();
  const o = nav.step({ perception: see(), robotState: UP, dt: 0.1, now: 0 });
  assert.deepEqual([o.v, o.w, o.status], [0, 0, 'stopped']);
});

test('explore on open floor: goes forward, gently, up to the cap and never above', () => {
  const nav = createNavigator({ maxV: 0.15, maxW: 1.2 });
  nav.setMode('explore');
  const o = hold(nav, see(), 3);
  assert.ok(o[0].v > 0 && o[0].v <= 0.031, `first step ${o[0].v}`);          // 0.3 m/s^2 * 0.1 s
  for (let i = 1; i < o.length; i++) assert.ok(o[i].v - o[i - 1].v <= 0.0301, 'speed rises gently');
  assert.equal(o.at(-1).v, 0.15); assert.equal(o.at(-1).w, 0); assert.equal(o.at(-1).status, 'clear');
});

test('explore: real frames, a box coming closer in the middle makes it slow, stop and turn to the freer side', () => {
  reseed();
  const p = createPerception({ width: W, height: H }), nav = createNavigator();
  nav.setMode('explore');
  let t = 0, o;
  const feed = (img) => { const r = p.process(img, W, H, { t }); o = nav.step({ perception: r, robotState: UP, dt: 0.1, now: t }); t += 100; return o; };
  for (let i = 0; i < 20; i++) feed(scene());
  assert.equal(o.v, 0.15);
  const speeds = [];
  // the box is a little to the left of the middle, so the right side is freer
  for (let i = 0; i <= 20; i++) speeds.push(feed(scene({ boxes: [boxAhead(i / 20, { cx: 70 })] })).v);
  assert.ok(speeds[10] < 0.15, `slows: ${speeds}`);
  for (let i = 0; i < 5; i++) feed(scene({ boxes: [boxAhead(1, { cx: 70 })] }));
  assert.ok(o.v <= 0, `no forward speed when blocked: ${o.v}`);
  for (let i = 0; i < 15; i++) feed(scene({ boxes: [boxAhead(0.8, { cx: 70 })] }));
  assert.equal(o.status, 'turning_right'); assert.ok(o.w < -0.5 && o.v === 0, `turns right on the spot: v ${o.v} w ${o.w}`);
  for (let i = 0; i < 12; i++) feed(scene());                                 // the way opens
  assert.ok(o.v > 0 && o.status === 'clear', `goes again: ${o.status} ${o.v}`);
});

test('explore: a symmetric obstacle does not make it swing left and right', () => {
  reseed();
  const p = createPerception({ width: W, height: H }), nav = createNavigator();
  nav.setMode('explore');
  let t = 0; const ws = [];
  const feed = (img) => { const r = p.process(img, W, H, { t }); const o = nav.step({ perception: r, robotState: UP, dt: 0.1, now: t }); t += 100; return o; };
  for (let i = 0; i < 10; i++) feed(scene());
  for (let i = 0; i < 200; i++) {                          // 20 s in front of a centred box whose picture jitters
    const jitter = (i * 7919) % 5 - 2;
    ws.push(feed(scene({ boxes: [boxAhead(0.75, { cx: 80 + jitter })] })).w);
  }
  const signs = ws.filter(w => Math.abs(w) > 0.05).map(Math.sign);
  assert.ok(signs.length > 150, 'it does turn');
  assert.ok(signs.every(s => s === signs[0]), 'always the same way');
});

test('explore: something right at the wheels: backs up a little, slowly, then turns', () => {
  const nav = createNavigator(); nav.setMode('explore');
  hold(nav, see(), 1);
  const o = hold(nav, see({ free: [0.5, 0.05, 0.9], blocked: true, close: true }), 3, 1000);
  const back = o.filter(x => x.status === 'backing');
  assert.ok(back.length >= 5 && back.length <= 11, `backs for about a second: ${back.length}`);
  assert.ok(o.every(x => x.v >= -NAV_DEFAULTS.backV - 1e-9), 'never faster than the reverse cap');
  assert.equal(o.at(-1).status, 'turning_right');
});

test('dark, stale, no camera: stop, and carry on when the picture is back', () => {
  const nav = createNavigator(); nav.setMode('explore');
  hold(nav, see(), 2);
  let o = nav.step({ perception: see({ t: 2000, dark: true, blocked: true, free: [0, 0, 0] }), robotState: UP, dt: 0.1, now: 2000 });
  assert.deepEqual([o.v, o.w, o.status, o.reason, o.halt], [0, 0, 'safety', 'dark', false]);
  assert.equal(explain(o.status, o.reason), "I can't see: too dark");
  o = nav.step({ perception: see({ t: 2000 }), robotState: UP, dt: 0.1, now: 2400 });     // picture is 400 ms old
  assert.deepEqual([o.v, o.w, o.reason], [0, 0, 'stale']);
  o = nav.step({ perception: see({ t: 2500, stale: true }), robotState: UP, dt: 0.1, now: 2500 });
  assert.equal(o.reason, 'stale');
  o = nav.step({ perception: null, robotState: UP, dt: 0.1, now: 2600 });
  assert.equal(o.reason, 'no_camera');
  o = hold(nav, see(), 1, 2700).at(-1);
  assert.ok(o.v > 0 && o.status === 'clear');
});

test('robot not standing, fallen, leaning, silent: stop and leave the mode (halt)', () => {
  for (const [state, reason] of [[{ ...UP, state_name: 'idle' }, 'not_ready'], [{ ...UP, state_name: 'fallen' }, 'fallen'], [{ ...UP, state_name: 'estop' }, 'estop'],
    [{ ...UP, state_name: 'getting_up' }, 'not_ready'], [{ ...UP, pitch_deg: 27 }, 'tilt'], [null, 'no_robot']]) {
    const nav = createNavigator(); nav.setMode('explore');
    hold(nav, see(), 1);
    const o = nav.step({ perception: see({ t: 1000 }), robotState: state, dt: 0.1, now: 1000 });
    assert.deepEqual([o.v, o.w, o.status, o.reason, o.halt], [0, 0, 'safety', reason, true], reason);
  }
  const nav = createNavigator(); nav.setMode('explore');
  const o = nav.step({ perception: see({ t: 0 }), robotState: UP, stateAge: 2000, dt: 0.1, now: 0 });
  assert.equal(o.reason, 'no_robot');
  assert.equal(nav.step({ perception: see({ t: 0 }), robotState: { ...UP, state_name: 'active' }, dt: 0.1, now: 0 }).status, 'clear');   // rover, crab
});

test('phone tilt and bump stop it', () => {
  const mon = createImuMonitor();
  for (let t = 0; t < 500; t += 16) mon.feed({ gx: 0, gy: -9.8, gz: 0.3, ux: 0.1, uy: 0, uz: 0 }, t);
  assert.ok(mon.read(500).tiltDeg < 2 && mon.read(500).bumpG < 0.1);
  let nav = createNavigator(); nav.setMode('explore');
  assert.equal(nav.step({ perception: see(), robotState: UP, imu: mon.read(500), dt: 0.1, now: 0 }).status, 'clear');
  for (let t = 500; t < 1500; t += 16) mon.feed({ gx: 0, gy: -6.5, gz: 7.3, ux: 0, uy: 0, uz: 0 }, t);      // tipped about 48 degrees
  assert.ok(mon.read(1500).tiltDeg > 40, `tilt ${mon.read(1500).tiltDeg}`);
  let o = nav.step({ perception: see(), robotState: UP, imu: mon.read(1500), dt: 0.1, now: 100 });
  assert.deepEqual([o.v, o.w, o.reason, o.halt], [0, 0, 'tilt', true]);
  const m2 = createImuMonitor();
  for (let t = 0; t < 300; t += 16) m2.feed({ gx: 0, gy: -9.8, gz: 0, ux: 0, uy: 0, uz: 0 }, t);
  m2.feed({ gx: 14, gy: -9.8, gz: 0, ux: 14, uy: 2, uz: 0 }, 310);                                           // a knock of 1.4 g
  nav = createNavigator(); nav.setMode('explore');
  o = nav.step({ perception: see(), robotState: UP, imu: m2.read(350), dt: 0.1, now: 0 });
  assert.deepEqual([o.v, o.reason, o.halt], [0, 'bump', true]);
  assert.equal(m2.read(1000).bumpG, 0, 'the knock is forgotten after a moment');
});

test('safetyFilter for the joystick: caps, no rolling forward into a closed way, reverse and turning stay', () => {
  const ctx = { robotState: UP, perception: see(), now: 0 };
  assert.deepEqual(safetyFilter(0.6, 5, ctx), { v: 0.15, w: 1.2, stop: false, halt: false, reason: '' });
  assert.deepEqual(safetyFilter(-0.6, -5, ctx), { v: -0.15, w: -1.2, stop: false, halt: false, reason: '' });
  const shut = { ...ctx, perception: see({ blocked: true, free: [0.4, 0.2, 0.4] }) };
  assert.deepEqual(safetyFilter(0.1, 0.5, shut), { v: 0, w: 0.5, stop: false, halt: false, reason: 'blocked' });
  assert.equal(safetyFilter(-0.1, 0, shut).v, -0.1);
  assert.equal(safetyFilter(0.1, 0, { ...ctx, perception: see({ approaching: true }) }).v, 0.05);
  assert.equal(safetyFilter(0.3, 0, { ...ctx, limits: { maxV: 0.25 } }).v, 0.25);
  // camera off in manual driving: perception is not required, the robot checks still are
  assert.equal(safetyFilter(0.1, 0, { robotState: UP, perception: null, needPerception: false }).v, 0.1);
  assert.equal(safetyFilter(0.1, 0, { robotState: UP, perception: null }).reason, 'no_camera');
  assert.equal(safetyFilter(0.1, 0, { robotState: { ...UP, state_name: 'fallen' }, perception: null, needPerception: false }).stop, true);
  assert.equal(safetyFilter(NaN, 0, ctx).stop, true);
});

test('follow: asks for a target, keeps it centred, comes to the set size, stops when blocked', () => {
  const nav = createNavigator(); nav.setMode('follow');
  assert.equal(nav.step({ perception: see(), robotState: UP, dt: 0.1, now: 0 }).status, 'need_target');
  let o = hold(nav, see({ target: { x: 0.5, y: 0, size: 0.05, seen: true } }), 1, 100).at(-1);
  assert.ok(o.w < -0.3 && o.status === 'following', `target on the right: turn right (${o.w})`);
  o = hold(nav, see({ target: { x: -0.5, y: 0, size: 0.05, seen: true } }), 1, 1100).at(-1);
  assert.ok(o.w > 0.3, `target on the left: turn left (${o.w})`);
  o = hold(nav, see({ target: { x: 0, y: 0, size: 0.05, seen: true } }), 2, 2100).at(-1);
  assert.ok(o.v > 0.1 && o.w === 0, `centred and far: forward (${o.v})`);
  o = hold(nav, see({ target: { x: 0, y: 0, size: 0.17, seen: true } }), 1, 4100).at(-1);
  assert.deepEqual([o.v, o.status], [0, 'arrived']);
  o = hold(nav, see({ blocked: true, free: [0.5, 0.2, 0.5], target: { x: 0, y: 0, size: 0.05, seen: true } }), 1, 5100).at(-1);
  assert.deepEqual([o.v, o.status, o.reason], [0, 'safety', 'blocked']);
});

test('follow: closed loop on a pretend bearing keeps a coloured blob centred', () => {
  reseed();
  const p = createPerception({ width: W, height: H }), nav = createNavigator();
  const pink = [232, 62, 140];
  let bearing = 0.5, t = 0, r;               // blob position in the picture, -1..1; the robot's turning moves it
  const frame = () => scene({ boxes: [{ x: 80 + bearing * 80 - 7, y: 62, w: 14, h: 14, color: pink }] });
  for (let i = 0; i < 6; i++) { r = p.process(frame(), W, H, { t }); t += 100; }
  p.setTarget((80 + bearing * 80) / W, 69 / H);
  nav.setMode('follow');
  const xs = [];
  for (let i = 0; i < 150; i++) {
    r = p.process(frame(), W, H, { t });
    const o = nav.step({ perception: r, robotState: UP, dt: 0.1, now: t });
    bearing += o.w * 0.1 / 0.61;           // turning left (w > 0) slides the picture right; 0.61 rad = half the view
    if (i === 60) bearing -= 0.6;          // the thing jumps to the left
    xs.push(r.target ? r.target.x : null); t += 100;
  }
  assert.ok(Math.abs(xs[55]) < 0.1, `centred after 5 s: ${xs[55]}`);
  assert.ok(xs[62] < -0.4, 'sees the jump');
  assert.ok(Math.abs(xs.at(-1)) < 0.1, `centred again: ${xs.at(-1)}`);
});

test('follow: target lost: looks around slowly toward where it went, then gives up', () => {
  const nav = createNavigator(); nav.setMode('follow');
  hold(nav, see({ target: { x: 0.6, y: 0, size: 0.05, seen: true } }), 1);
  const o = hold(nav, see({ target: { x: 0, y: 0, size: 0, seen: false } }), 30, 1000);
  assert.equal(o[2].status, 'following'); assert.equal(o[2].w === 0 || Math.abs(o[2].w) < 1.2, true);
  assert.equal(o[20].status, 'searching'); assert.ok(o[20].w < 0 && o[20].w >= -0.5 && o[20].v === 0, `slow turn to the right: ${o[20].w}`);
  assert.deepEqual([o.at(-1).status, o.at(-1).v, o.at(-1).w], ['lost', 0, 0]);
});

test('every status has plain words', () => {
  for (const s of ['stopped', 'clear', 'slowing', 'steer_left', 'steer_right', 'turning_left', 'turning_right', 'backing', 'looking', 'stuck', 'need_target', 'following', 'arrived', 'searching', 'lost']) {
    assert.ok(explain(s, '').length > 4 && !/[—_]/.test(explain(s, '')), s);
  }
  for (const r of ['dark', 'stale', 'no_camera', 'learning', 'blocked', 'no_robot', 'not_ready', 'fallen', 'estop', 'tilt', 'bump']) assert.ok(!/[—_]/.test(explain('safety', r)), r);
  assert.equal(explain('clear', ''), 'Path is clear');
  assert.equal(explain('turning_left', ''), 'Something in the way, turning left');
});
