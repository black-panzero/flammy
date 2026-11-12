// The whole loop without a browser: toy robot -> practice-room picture -> perception -> navigation -> toy robot.
import { createPerception } from '../../web/js/phone/perception.js';
import { createNavigator } from '../../web/js/phone/navigation.js';
import { createRoom, renderRoom, distanceToNearest, createRoomPose, ballAt } from '../../web/js/phone/practice_room.js';
import { W, H, unicycle } from './helpers.mjs';

export function runLoop({ mode = 'explore', seconds = 60, start = { x: 0, y: 0, heading: 0 }, yawGain = 1, lag = 0.2, ballMoves = false, tapBall = false, room = createRoom(), trace = false } = {}) {
  const robot = unicycle({ ...start, lag, yawGain });
  const p = createPerception({ width: W, height: H }), nav = createNavigator();
  const img = { data: new Uint8ClampedArray(W * H * 4), width: W, height: H };
  const poseOf = createRoomPose(start);
  let minClear = Infinity, statuses = {}, last = null, ballDist = [], xs = [];
  const steps = Math.round(seconds * 10);
  for (let i = 0; i < steps; i++) {
    const now = i * 100, ballT = ballMoves ? i * 0.1 : 0;
    // the room gets its pose the way the app does: from the robot's own x_mm, y_mm, heading_deg
    const pose = poseOf.update({ ...robot.state(), x_mm: robot.x * 1000 + 5000, y_mm: robot.y * 1000 - 3000 });
    renderRoom(room, pose, img, { ballT });
    const r = p.process(img.data, W, H, { t: now });
    if (i === 5) nav.setMode(mode);
    if (i === 5 && tapBall) {
      const b = ballAt(room, ballT), ha = pose.heading * Math.PI / 180, bx = b.x - pose.x, by = b.y - pose.y;
      const fwd = bx * Math.cos(ha) + by * Math.sin(ha), left = -bx * Math.sin(ha) + by * Math.cos(ha), f = (W / 2) / Math.tan(35 * Math.PI / 180);
      p.setTarget((W / 2 - f * left / fwd) / W, (H / 2 + f * (0.15 - b.r) / fwd) / H);
    }
    const o = nav.step({ perception: r, robotState: robot.state(), dt: 0.1, now });
    if (o.relearn) p.relearnFloor();
    robot.step(o.v, o.w, 0.1);
    const clear = distanceToNearest(room, robot.x, robot.y);
    if (clear < minClear) minClear = clear;
    statuses[o.status] = (statuses[o.status] || 0) + 1;
    const b = ballAt(room, ballT); ballDist.push(Math.hypot(b.x - robot.x, b.y - robot.y)); xs.push(r.target ? r.target.x : null);
    if (trace && i % 10 === 0) console.log(`${(i / 10).toFixed(0).padStart(3)}s  x ${robot.x.toFixed(2)} y ${robot.y.toFixed(2)} h ${robot.heading.toFixed(0).padStart(5)}  free ${r.free.map(v => v.toFixed(2))}  ${o.status}${o.reason ? ':' + o.reason : ''}  v ${o.v} w ${o.w}  clear ${clear.toFixed(2)}`);
    last = o;
  }
  return { minClear, path: robot.path, statuses, last, robot, ballDist, xs, robotRadius: room.robotRadius };
}

if (process.argv[1] && process.argv[1].endsWith('closed_loop.mjs')) {
  const a = Object.fromEntries(process.argv.slice(2).map(s => s.split('=')).map(([k, v]) => [k, v === undefined ? true : isNaN(+v) ? v : +v]));
  const r = runLoop({ ...a, trace: !!a.trace });
  console.log(JSON.stringify({ minClear: +r.minClear.toFixed(3), path: +r.path.toFixed(2), statuses: r.statuses, last: r.last }));
}
