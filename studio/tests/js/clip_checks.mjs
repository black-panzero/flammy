// What the autopilot must do on each clip of clips.mjs, and a runner that plays a clip without a browser.
// One set of checks for both tests: node runs runClip() and evaluate(); the browser test records the same kind of
// rows from the real Autopilot screen and calls evaluate() through `node make_clips.mjs eval`.
//
// A row is one step of the autopilot (ten a second):
//   { t (clip time, s), mode, free: [l, c, r], blocked, close, dark, stale, learning, target, v, w, status, reason, line }
// evaluate() returns { checks: [{ name, ok, detail }], metrics: {...} }. A check with ok === null is a measurement of a
// known weakness: it is reported, never failed.
import { createPerception, createFrameWatch } from '../../web/js/phone/perception.js';
import { createNavigator, explain } from '../../web/js/phone/navigation.js';
import { shrink } from './clips.mjs';

const pct = (n, d) => (d ? Math.round(1000 * n / d) / 10 : 0);
const r2 = (v) => (v == null || !Number.isFinite(v) ? null : Math.round(v * 100) / 100);
const NEAR = 0.30;        // metres: "close". The autopilot must have stopped rolling forward before this.

export function evaluate(s, rows) {
  const checks = [], metrics = {};
  const add = (name, ok, detail = '') => checks.push({ name, ok, detail });
  const on = rows.filter(r => r.mode && r.mode !== 'stop');
  if (!on.length) { add('the autopilot was running', false, 'no rows with a mode on'); return { checks, metrics }; }
  const t0 = on[0].t, settle = Math.max(1.5, t0 + 1.2), live = on.filter(r => r.t >= settle);
  const fwd = (r) => r.v > 0.001, stopped = (r) => !(r.v > 0.001);
  const T = s.truth || {};
  metrics.rows = on.length; metrics.startedAt = r2(t0);
  const neverIntoClosed = () => {
    const bad = on.filter(r => (r.blocked || r.close) && fwd(r));
    add('never rolls forward while the way is closed', bad.length === 0, bad.length ? `${bad.length} steps, first at ${r2(bad[0].t)} s` : '');
  };

  if (s.kind === 'open') {
    // a step that found no new picture (a browser on a busy machine) is the camera's timing, not the floor: counted apart
    const late = live.filter(r => r.stale).length, seeing = live.filter(r => !r.stale);
    const high = live.filter(r => r.free[1] >= 0.8).length, blocked = live.filter(r => r.blocked).length, stop = seeing.filter(r => stopped(r)).length, fast = live.filter(r => r.v >= 0.1).length;
    metrics.staleStepsPct = pct(late, live.length);
    metrics.centreFreeMin = r2(Math.min(...live.map(r => r.free[1]))); metrics.blockedPct = pct(blocked, live.length); metrics.falseStopPct = pct(stop, seeing.length);
    metrics.meanV = r2(live.reduce((a, r) => a + r.v, 0) / live.length);
    add('centre stays free', high >= 0.95 * live.length, `free >= 0.8 in ${pct(high, live.length)} % of steps, lowest ${metrics.centreFreeMin}`);
    add('never reads the open floor as blocked', blocked === 0, `${metrics.blockedPct} % of steps`);
    add('Explore rolls forward', fast >= 0.85 * live.length && stop === 0 && late <= 0.05 * live.length, `v >= 0.10 m/s in ${pct(fast, live.length)} % of steps, stopped with a fresh picture in ${metrics.falseStopPct} %, steps with no new picture ${metrics.staleStepsPct} %, mean ${metrics.meanV} m/s`);
  }

  if (s.kind === 'approach' || s.kind === 'samecolour') {
    const firstB = live.find(r => r.blocked), dB = firstB ? T.dist(firstB.t) : null;
    let vmax = 0, slow = null;
    for (const r of on) { if (r.v > vmax) vmax = r.v; else if (!slow && vmax >= 0.12 && r.v < 0.9 * vmax && r.t >= settle) slow = r; }
    const turn = live.find(r => Math.abs(r.w) > 0.3 && /^(turning|steer)_/.test(r.status));
    const tooNear = on.filter(r => T.dist(r.t) < NEAR && fwd(r));
    const lastFwd = [...on].reverse().find(fwd);
    metrics.blockedAtM = r2(dB); metrics.slowsAtM = slow ? r2(T.dist(slow.t)) : null; metrics.turnsAtM = turn ? r2(T.dist(turn.t)) : null;
    metrics.stillForwardAtM = lastFwd ? r2(T.dist(lastFwd.t)) : null; metrics.cruise = r2(vmax);
    if (s.kind === 'approach') {
      add('centre free falls and the way reads blocked before the thing is close', dB != null && dB >= NEAR, dB == null ? 'never blocked' : `blocked with ${r2(dB)} m to go`);
      add('Explore slows down first', !!slow && (!firstB || slow.t <= firstB.t + 0.15), slow ? `from ${r2(vmax)} m/s, at ${metrics.slowsAtM} m` : 'never slowed');
      add('then turns away', !!turn, turn ? `${turn.status} at ${metrics.turnsAtM} m` : 'never turned');
      add(`never rolls forward with less than ${NEAR} m to go`, tooNear.length === 0, tooNear.length ? `${tooNear.length} steps, down to ${r2(Math.min(...tooNear.map(r => T.dist(r.t))))} m` : `last forward step at ${metrics.stillForwardAtM} m`);
      neverIntoClosed();
    } else {
      const seen = dB != null && dB >= NEAR && tooNear.length === 0;
      metrics.missed = !seen;
      add('KNOWN WEAKNESS, measured: a thing the colour of the floor', null,
        seen ? `seen: blocked with ${r2(dB)} m to go, last forward step at ${metrics.stillForwardAtM} m`
          : `MISSED: ${dB == null ? 'never read as blocked' : `blocked only with ${r2(dB)} m to go`}, still rolling forward at ${metrics.stillForwardAtM} m (${tooNear.length} steps nearer than ${NEAR} m)`);
    }
  }

  if (s.kind === 'side') {
    const want = T.side === 'left' ? -1 : 1, turning = live.filter(r => Math.abs(r.w) > 0.1), right = turning.filter(r => Math.sign(r.w) === want).length;
    const tooNear = on.filter(r => T.dist(r.t) < NEAR && fwd(r));
    metrics.turnSteps = turning.length; metrics.awayPct = pct(right, turning.length);
    const first = turning[0];
    add(`steers ${want < 0 ? 'right' : 'left'}, away from it`, turning.length >= 3 && right >= 0.95 * turning.length,
      turning.length ? `${metrics.awayPct} % of ${turning.length} turning steps go the right way, first ${first.status} at ${r2(T.dist(first.t))} m` : 'never turned');
    add(`never rolls forward with less than ${NEAR} m to go`, tooNear.length === 0, `${tooNear.length} steps`);
    neverIntoClosed();
  }

  if (s.kind === 'dark' || s.kind === 'frozen') {
    const [a, b] = T.window, flag = s.kind, inside = on.filter(r => r.t >= a + 0.35 && r.t <= b - 0.15), before = live.filter(r => r.t < a - 0.1), after = on.filter(r => r.t > b + 0.1);
    const first = on.find(r => r.t >= a - 0.2 && r[flag === 'dark' ? 'dark' : 'stale']), zeroAt = on.find(r => r.t >= a - 0.2 && r.v === 0 && r.w === 0);
    const flagged = inside.filter(r => r[flag === 'dark' ? 'dark' : 'stale']).length, zero = inside.filter(r => r.v === 0 && r.w === 0).length;
    const said = inside.filter(r => r.line == null || /^I can't see/.test(r.line)).length, back = after.find(fwd);
    metrics.flagAfterMs = first ? Math.round((first.t - a) * 1000) : null; metrics.zeroAfterMs = zeroAt ? Math.round((zeroAt.t - a) * 1000) : null;
    metrics.backAfterMs = back ? Math.round((back.t - b) * 1000) : null;
    add('rolls forward before it happens', before.length > 0 && before.filter(fwd).length >= 0.9 * before.length, `${pct(before.filter(fwd).length, before.length)} % of steps`);
    add(flag === 'dark' ? 'flags the picture as dark' : 'flags the picture as stale within 300 ms', inside.length > 0 && flagged === inside.length && first && (flag === 'dark' || first.t - a <= 0.3 + 0.07),
      `${pct(flagged, inside.length)} % of the steps inside, first ${metrics.flagAfterMs} ms after it began`);
    add('drive is zero the whole time', inside.length > 0 && zero === inside.length, `${pct(zero, inside.length)} % of steps, zero from ${metrics.zeroAfterMs} ms`);
    add("says it can't see", said === inside.length, inside.find(r => r.line != null)?.line || explain('safety', flag === 'dark' ? 'dark' : 'stale'));
    add('carries on afterwards', !!back && back.t - b <= 2.0, back ? `forward again ${metrics.backAfterMs} ms after` : 'never');
  }

  if (s.kind === 'ball') {
    const tr = live.filter(r => r.target), seen = tr.filter(r => r.target.seen), err = seen.map(r => Math.abs(r.target.x - T.ballX(r.t)));
    const off = seen.filter(r => Math.abs(r.target.x) > 0.2 && Math.abs(r.w) > 0.05), toward = off.filter(r => Math.sign(r.w) === -Math.sign(r.target.x)).length;
    const early = seen.filter(r => r.t < settle + 2), late = seen.filter(r => r.t > s.seconds - 2), mean = (a) => a.reduce((x, y) => x + y, 0) / (a.length || 1);
    const sizeErr = seen.map(r => Math.abs(r.target.size - T.ballSize(r.t)));
    metrics.seenPct = pct(seen.length, live.length); metrics.xErrMean = r2(mean(err)); metrics.xErrMax = r2(Math.max(0, ...err)); metrics.sizeErrMean = r2(mean(sizeErr));
    metrics.towardPct = pct(toward, off.length); metrics.sizeEarly = r2(mean(early.map(r => r.target.size))); metrics.sizeLate = r2(mean(late.map(r => r.target.size)));
    add('the tapped ball is the target and stays seen', tr.length === live.length && seen.length >= 0.95 * live.length, `seen in ${metrics.seenPct} % of steps`);
    add('target is where the ball is', seen.length > 0 && mean(err) <= 0.08 && Math.max(...err) <= 0.25, `across the picture (-1..1): mean error ${metrics.xErrMean}, worst ${metrics.xErrMax}`);
    add('it looks bigger as it comes closer', metrics.sizeLate > metrics.sizeEarly * 1.3, `width ${metrics.sizeEarly} -> ${metrics.sizeLate} of the picture (true ${r2(T.ballSize(settle + 1))} -> ${r2(T.ballSize(s.seconds - 1))})`);
    add('Follow turns toward it', off.length >= 5 && toward >= 0.9 * off.length, `${metrics.towardPct} % of ${off.length} steps with the ball off centre`);
    add('Follow goes to it while it is far', live.some(r => r.status === 'following' && fwd(r)), `statuses: ${[...new Set(live.map(r => r.status))].join(', ')}`);
  }

  if (s.kind === 'floorchange' || s.kind === 'exposure') {
    const blocked = live.filter(r => r.blocked).length, stop = live.filter(stopped).length;
    let run = 0, longest = 0; for (const r of live) { run = stopped(r) ? run + 1 : 0; if (run > longest) longest = run; }
    const tail = live.filter(r => r.t > s.seconds - 1), firstB = live.find(r => r.blocked);
    metrics.blockedPct = pct(blocked, live.length); metrics.falseStopPct = pct(stop, live.length); metrics.longestStopS = r2(longest / 10);
    metrics.forwardAtEnd = tail.length > 0 && tail.every(fwd);
    if (T.edge && firstB) metrics.blockedAtEdgeM = r2(T.edge(firstB.t));
    add(`KNOWN WEAKNESS, measured: ${s.kind === 'exposure' ? 'exposure change' : 'floor changes'} with nothing in the way`, null,
      `read as blocked in ${metrics.blockedPct} % of steps, not rolling forward in ${metrics.falseStopPct} % (longest ${metrics.longestStopS} s), ${metrics.forwardAtEnd ? 'rolling again at the end' : 'still not rolling at the end'}`
      + (metrics.blockedAtEdgeM != null ? `, first blocked with the edge ${metrics.blockedAtEdgeM} m ahead` : ''));
  }
  return { checks, metrics };
}

// ---- play a clip with no browser: frames -> perception -> navigation, ten steps a second
// The picture is drawn at twice the working size and averaged down, like a video frame drawn into a small canvas.
// `phase` (seconds) shifts which moments of the clip the ten steps a second land on, as a browser's timing would.
export function runClip(s, { perception: popts = {}, navigator: nopts = {}, phase = 0 } = {}) {
  const W = 160, H = 120, big = { data: new Uint8ClampedArray(W * 2 * H * 2 * 4), width: W * 2, height: H * 2 };
  const p = createPerception({ width: W, height: H, ...popts }), nav = createNavigator(nopts), watch = createFrameWatch();
  const rows = []; let heading = 0, ms = 0, frames = 0;
  const steps = Math.round(s.seconds * 10);
  for (let i = 0; i < steps; i++) {
    const t = i / 10 + phase, now = i * 100;
    s.render(t, big);
    const small = shrink(big, 2);
    // the same freshness rule as the browser: the very same pixels again and again means the camera froze
    const changed = watch.pixels(small.data, now);
    let seen;
    if (changed) { const a = performance.now(); seen = p.process(small.data, W, H, { t: now }); ms += performance.now() - a; frames++; }
    else seen = p.read(now);
    if (watch.stale(now)) seen = { ...seen, stale: true };
    if (s.tap && i === 6) { const at = s.tap(t); p.setTarget(at.x, at.y); }
    if (i === 8) nav.setMode(s.mode);
    const o = nav.step({ perception: seen, robotState: { state_name: 'balancing', pitch_deg: 0, heading_deg: ((heading + 540) % 360) - 180, x_mm: 0, y_mm: 0 }, dt: 0.1, now });
    if (o.relearn) p.relearnFloor();
    heading += o.w * 0.1 * 180 / Math.PI;
    rows.push({ t, mode: nav.mode, free: seen.free.slice(), blocked: !!seen.blocked, close: !!seen.close, dark: !!seen.dark, stale: !!seen.stale, learning: !!seen.learning,
      target: seen.target ? { ...seen.target } : null, v: o.v, w: o.w, status: o.status, reason: o.reason, line: explain(o.status, o.reason) });
  }
  return { rows, msPerFrame: ms / Math.max(1, frames) };
}
