// Autopilot screen of the phone app: the phone looks, decides and sends `drive`.
//   const view = autopilotView(ctx);  parent.append(view.el);  ...  view.destroy();
//   ctx = { send(msg), on(type, fn) -> off, getState(), getDescriptor(), sensors, video }
// It never arms the robot and never switches robots. It sends `drive {v, w}` ten times a second only while Explore
// or Follow is on, a zero when it stops (also on destroy, when the page is hidden, when the robot is not up), and
// `nav {...}` twice a second so Studio can show what the phone is doing.
// With the virtual robot the picture is the practice room (practice_room.js); with a real robot only the camera is
// allowed, because driving a real robot by a pretend room would run it into real things.
//
// The camera, and what is assumed about it:
//   * The phone is docked on its side (landscape) with the screen and the front camera facing the way the robot
//     drives, the camera level and about 15 cm above the floor. The camera stream is not mirrored, so left in the
//     picture is the robot's left (see drawCover in perception.js). The same holds for the rear camera with the
//     phone turned round. A camera that looks backward cannot be told from here: the robot would steer by what is
//     behind it.
//   * The picture is cut to 4:3 around its middle, the same cut for the screen and for perception, so a tap on the
//     picture is the same spot in both. An upright phone (480 x 640) keeps the middle band: it sees less of the
//     floor near the wheels and judges distances about a quarter longer, the careful side.
//   * A rotation-locked phone sends the picture on its side. ctx.cameraTurn (0, 90, 180, 270, clockwise) puts it
//     upright; the shell derives it from the Screen turn setting. Worked out on paper, not yet seen on a phone.
//   * With the virtual robot and the camera, the phone is in a hand, not on the robot: a knock on the phone is
//     ignored, tipping it more than 25 degrees from where it was at the start pauses the drive (no halt).
import { createEye, drawCover } from './perception.js';
import { createNavigator, createImuMonitor, explain, UP_STATES } from './navigation.js';
import { createRoom, renderRoom, createRoomPose, insideObstacle, drawMiniMap } from './practice_room.js';

const PW = 320, PH = 240;          // the picture on screen (perception works on a 160 x 120 copy of it)
const TICK_MS = 100;

function loadCss() {
  if (document.getElementById('autopilot-css')) return;
  const l = document.createElement('link'); l.id = 'autopilot-css'; l.rel = 'stylesheet';
  l.href = new URL('../../css/autopilot.css', import.meta.url).href;
  document.head.append(l);
}
const h = (tag, cls, text) => { const e = document.createElement(tag); if (cls) e.className = cls; if (text != null) e.textContent = text; return e; };

export function autopilotView(ctx) {
  loadCss();
  const el = h('div', 'ap-root');
  const stage = h('div', 'ap-stage'), pic = h('canvas', 'ap-pic'), over = h('canvas', 'ap-over'), map = h('canvas', 'ap-map'), note = h('div', 'ap-note');
  pic.width = over.width = PW; pic.height = over.height = PH;
  const MAPW = 84, MAPH = 96, dpr = Math.min(window.devicePixelRatio || 1, 3);
  map.width = MAPW * dpr; map.height = MAPH * dpr;
  stage.append(pic, over, map, note);
  const side = h('div', 'ap-side');
  const seg = h('div', 'ap-seg'); seg.setAttribute('role', 'group'); seg.setAttribute('aria-label', 'What the robot looks at');
  const bRoom = h('button', '', 'Practice room'), bCam = h('button', '', 'Camera');
  seg.append(bRoom, bCam);
  const status = h('div', 'ap-status'), line = h('div', 'ap-line'), sub = h('div', 'ap-sub');
  status.setAttribute('role', 'status'); status.append(line, sub);
  const buttons = h('div', 'ap-buttons');
  const bExplore = h('button', 'ap-go', 'Explore'), bFollow = h('button', 'ap-go', 'Follow'), bStop = h('button', 'ap-stop', 'Stop');
  buttons.append(bExplore, bFollow, bStop);
  const floorBtn = h('button', 'ap-text', 'Learn the floor again');
  side.append(seg, status, buttons, floorBtn);
  el.append(stage, side);
  for (const b of el.querySelectorAll('button')) b.type = 'button';

  const g = pic.getContext('2d'), og = over.getContext('2d'), mg = map.getContext('2d');
  const frame = g.createImageData(PW, PH), img = { data: frame.data, width: PW, height: PH };
  const eye = createEye({ width: 160, height: 120 }), perception = eye.perception;
  const nav = createNavigator();
  const imuMon = createImuMonitor();
  const room = createRoom(), roomPose = createRoomPose();
  const trail = [];

  let source = 'practice', sourceChosen = false, link = null;      // link: 'sim' | 'real' | null (not known yet)
  let lastState = null, stateAt = -1e9, stateKey = null;
  let seen = null, out = { v: 0, w: 0, status: 'stopped', reason: '', mode: 'stop' };
  let halted = null, haltedAt = 0, ballT = 0, lastTick = performance.now(), ticks = 0, sentDrive = 0, sentNav = 0, tapAt = -1e9;
  let alive = true, testVideo = null, onTick = null, camInfo = null;
  const timing = { tickMs: 0, tickMaxMs: 0, lateMs: 0 };

  const camState = () => (ctx.sensors && ctx.sensors.status && ctx.sensors.status.camera) || 'off';      // 'on' | 'off' | 'denied' | 'needs https' | 'unavailable'
  const camTurn = () => { try { return +(typeof ctx.cameraTurn === 'function' ? ctx.cameraTurn() : ctx.cameraTurn) || 0; } catch { return 0; } };
  const send = (m) => { try { return ctx.send(m); } catch { return false; } };
  const video = () => {
    if (testVideo) return testVideo;
    let v = typeof ctx.video === 'function' ? ctx.video() : ctx.video;
    if (!v && ctx.sensors) v = ctx.sensors.video || null;       // the shell knows: null means the camera is off
    else if (!v) v = [...document.querySelectorAll('video')].find(x => x.srcObject && x.videoWidth) || null;   // a shell without sensors: any camera video on the page
    return v || null;
  };

  // ---- from Studio
  function onState(m) {
    if (!m) return;
    lastState = m; stateAt = performance.now();
    if (source === 'practice') {
      const p = roomPose.update(m), q = trail[trail.length - 1];
      if (!q || Math.hypot(p.x - q.x, p.y - q.y) > 0.03) { trail.push({ x: p.x, y: p.y }); if (trail.length > 400) trail.shift(); }
    }
  }
  function onLink(m) {
    if (!m) return;
    const was = link;
    link = m.connected === false ? null : m.target === 'sim' ? 'sim' : 'real';
    if (link === 'real' && source === 'practice') { stop('', true); setSource('camera', false); }
    if (link === 'sim' && was !== 'sim' && !sourceChosen) setSource('practice', false);
    if (link !== was) paint();
  }
  const offs = [];
  if (typeof ctx.on === 'function') {
    for (const [t, fn] of [['state', onState], ['link', onLink]]) { try { const off = ctx.on(t, fn); if (typeof off === 'function') offs.push(off); } catch { /* shell without this event */ } }
  }
  function pollState(now) {            // also works when the shell only offers getState()
    let s = null; try { s = ctx.getState ? ctx.getState() : null; } catch { s = null; }
    if (!s) return;
    const key = `${s.t_ms}|${s.seq}`;
    if (key !== stateKey) { stateKey = key; if (s !== lastState) onState(s); else stateAt = now; }
  }

  // ---- phone motion (only believed when the phone rides a real robot)
  function onMotion(e) {
    const a = e.accelerationIncludingGravity, u = e.acceleration;
    if (!a || a.x == null) return;
    imuMon.feed({ gx: a.x, gy: a.y, gz: a.z, ux: u && u.x != null ? u.x : NaN, uy: u ? u.y : NaN, uz: u ? u.z : NaN }, performance.now());
  }
  addEventListener('devicemotion', onMotion);

  // ---- modes
  function zero() { for (const d of [0, 120, 240]) setTimeout(() => send({ type: 'drive', v: 0, w: 0 }), d); }
  function stop(reason, quiet) {
    const was = nav.mode;
    nav.setMode('stop');
    if (was !== 'stop') zero();
    halted = reason || null; haltedAt = performance.now();
    out = { v: 0, w: 0, status: 'stopped', reason: '', mode: 'stop' };
    if (!quiet) paint();
  }
  function start(mode) {
    if (!alive) return;
    halted = null;
    if (link == null) { halted = 'no_robot'; haltedAt = performance.now(); paint(); return; }
    if (source === 'practice') {
      if (link !== 'sim') { setSource('camera', false); }
      else if (insideObstacle(room, roomPose.pose.x, roomPose.pose.y, room.robotRadius)) { roomPose.reset(); trail.length = 0; }   // put it back at the start
    }
    imuMon.rebase();
    nav.setMode(mode);
    paint();
  }
  function setSource(s, byUser) {
    if (s === 'practice' && link === 'real') return;
    if (s === source) return;
    if (nav.mode !== 'stop') stop('', true);
    source = s; if (byUser) { sourceChosen = true; halted = null; }
    perception.relearnFloor(); perception.clearTarget();
    if (s === 'practice') { roomPose.reset(); trail.length = 0; ballT = 0; }
    g.fillStyle = '#08080A'; g.fillRect(0, 0, PW, PH); og.clearRect(0, 0, PW, PH);
    paint();
  }
  bRoom.onclick = () => setSource('practice', true);
  bCam.onclick = () => setSource('camera', true);
  bExplore.onclick = () => start('explore');
  bFollow.onclick = () => start('follow');
  bStop.onclick = () => stop('');
  floorBtn.onclick = () => { perception.relearnFloor(); };
  // tap the picture: this is what to follow
  stage.addEventListener('pointerdown', (e) => {
    const r = pic.getBoundingClientRect();
    if (!r.width || e.target === map) return;
    perception.setTarget((e.clientX - r.left) / r.width, (e.clientY - r.top) / r.height);
    tapAt = performance.now(); paint();
  });

  // ---- one step: look, decide, drive
  function tick() {
    if (!alive) return;
    const now = performance.now(), dt = Math.min(0.5, Math.max(0.02, (now - lastTick) / 1000)); lastTick = now; ticks++;
    pollState(now);
    if (document.visibilityState === 'hidden') { if (nav.mode !== 'stop') stop(''); return; }

    let cam = null;
    if (source === 'practice') {
      if (nav.mode === 'follow') ballT += dt;
      renderRoom(room, roomPose.pose, img, { ballT });
      g.putImageData(frame, 0, 0);
      seen = eye.look(pic, now, { frameT: now });
    } else {
      cam = video();
      const turn = camTurn();
      seen = eye.look(cam, now, { turn });
      // the picture on screen: the same cut and turn as perception's copy. Not repainted while the camera is stopped
      // or frozen, so what shows is the last picture that was looked at.
      if (cam && !seen.stale && cam.videoWidth) { try { drawCover(g, cam, cam.videoWidth, cam.videoHeight, PW, PH, turn); } catch { /* not ready */ } }
      camInfo = cam ? { w: cam.videoWidth, h: cam.videoHeight, turn } : null;
    }

    const st = lastState;
    // The phone's motion sensor. On a real robot the phone rides along: tilt and bumps are the robot's. With the
    // virtual robot and the practice room it means nothing (a bump is the pretend robot inside a pretend box). With
    // the virtual robot and the camera the phone is in a hand: see phoneInHand in navigation.js.
    let imu = null, phoneInHand = false;
    if (link === 'real') { const m = imuMon.read(now); if (m.fresh) imu = m; }
    else if (source === 'practice') { if (insideObstacle(room, roomPose.pose.x, roomPose.pose.y, room.robotRadius)) imu = { tiltDeg: 0, bumpG: 9 }; }   // ran into a pretend box
    else if (link === 'sim') { const m = imuMon.read(now); if (m.fresh) { imu = m; phoneInHand = true; } }
    if (link == null && nav.mode !== 'stop') stop('no_robot', true);
    out = nav.step({ perception: seen, imu, phoneInHand, robotState: st, stateAge: now - stateAt, dt, now });
    if (out.relearn) perception.relearnFloor();
    if (out.halt) stop(out.status === 'stuck' ? 'stuck' : out.reason, true);
    else if (nav.mode !== 'stop') { send({ type: 'drive', v: out.v, w: out.w }); sentDrive++; }

    if (ticks % 5 === 0) {
      const t = seen && seen.target;
      send({ type: 'nav', mode: nav.mode, status: halted || out.status, reason: out.reason, free: seen ? seen.free : [0, 0, 0], blocked: seen ? !!seen.blocked : true,
        target: t ? { x: t.x, size: t.size, seen: t.seen } : null, v: nav.mode === 'stop' ? 0 : out.v, w: nav.mode === 'stop' ? 0 : out.w, source });
      sentNav++;
    }
    draw(now); paint();
    const took = performance.now() - now;
    timing.tickMs += (took - timing.tickMs) * 0.05; if (ticks > 10 && took > timing.tickMaxMs) timing.tickMaxMs = took;
    if (onTick) { try { onTick({ now, seen, out, mode: nav.mode, line: line.textContent }); } catch { /* a test hook must not stop the loop */ } }
  }

  // ---- drawing: a thin line where the floor ends, a ring on the thing to follow
  function draw(now) {
    og.clearRect(0, 0, PW, PH);
    const s = seen;
    if (s && !s.stale && !s.dark && s.ready && s.columns) {
      const n = s.gridW, cw = PW / n, hz = PH * perception.config.horizon;
      og.lineWidth = 2; og.lineJoin = 'round'; og.strokeStyle = s.blocked ? '#FF6A2B' : 'rgba(243,241,236,.9)';
      og.beginPath();
      for (let x = 0; x < n; x++) { const y = PH - s.columns[x] * (PH - hz); if (x) og.lineTo((x + 0.5) * cw, y); else og.moveTo(0.5 * cw, y); }
      og.stroke();
    }
    const t = s && s.target;
    if (t && t.seen) {
      const x = (t.x + 1) / 2 * PW, y = (t.y + 1) / 2 * PH, r = Math.max(9, t.size * PW * 0.5 + 5);
      og.lineWidth = 2.5; og.strokeStyle = '#FF6A2B'; og.beginPath(); og.arc(x, y, r, 0, 2 * Math.PI); og.stroke();
    }
    map.hidden = source !== 'practice';
    if (source === 'practice') { mg.setTransform(dpr, 0, 0, dpr, 0, 0); drawMiniMap(mg, room, roomPose.pose, MAPW, MAPH, { ballT, trail }); }
    void now;
  }

  // ---- words
  function words() {
    const s = seen, camOff = source === 'camera' && (!s || s.noSource);
    const camStuck = source === 'camera' && s && s.stale && !s.noSource;        // it was on, and the picture stopped coming
    if (nav.mode !== 'stop') {
      const what = nav.mode === 'explore' ? 'Exploring' : 'Following';
      return [explain(out.status, out.reason), `${what}. Press Stop to end.`];
    }
    if (halted) {
      const text = halted === 'stuck' ? explain('stuck', '') : explain('safety', halted);
      const tip = halted === 'not_ready' || halted === 'fallen' || halted === 'estop' ? 'Stand the robot up in Control, then try again.'
        : halted === 'no_robot' ? 'Connect a robot first.' : halted === 'bump' || halted === 'tilt' ? 'Check the robot, then try again.' : 'Stopped.';
      return [text, tip];
    }
    if (link == null) return ['Waiting for a robot', 'Connect a robot to use autopilot.'];
    if (camOff) {
      const cs = camState(), orRoom = link === 'sim' ? ', or use the practice room' : '';
      if (cs === 'denied') return ["I can't see: the camera is blocked", `Allow the camera for this page, then switch the sensors off and on in Settings${orRoom}.`];
      if (cs === 'needs https') return ["I can't see: the camera needs the secure address", `The steps are in Settings${orRoom}.`];
      if (cs === 'unavailable') return ["I can't see: no camera here", link === 'sim' ? 'Use the practice room.' : 'This device has no camera the app can use.'];
      if (cs === 'on') return ["I can't see: the camera is starting", 'One moment.'];
      return ["I can't see: the camera is off", `Turn the camera on in Settings${orRoom}.`];
    }
    if (camStuck) return ["I can't see: the picture stopped", 'Switch the sensors off and on in Settings if it does not come back.'];
    if (s && s.dark) return ["I can't see: too dark", 'Give the camera more light, and check nothing covers it.'];
    if (lastState && !UP_STATES.includes(lastState.state_name)) return ['The robot is not standing up', 'Stand it up in Control, then come back.'];
    if (performance.now() - tapAt < 4000 && perception.hasTarget()) return ['Got it', 'Press Follow and I will go after it.'];
    if (source === 'camera' && s && !s.ready) return ['Looking at the floor', 'Point the camera at clear floor, level, a hand above the ground.'];
    if (s && s.ready && s.blocked) return ['Something in the way', 'Explore will turn away from it.'];
    if (source === 'practice') return ['Ready', 'Explore the practice room, or tap the ball and press Follow.'];
    return ['Ready', link === 'sim' ? 'The virtual robot moves by what this camera sees. Tap something to follow it.' : 'Start with clear floor in front. Tap something to follow it.'];
  }
  let painted = '';
  function paint() {
    const [a, b] = words(), camOff = source === 'camera' && (!seen || seen.noSource), cs = camState();
    const camStuck = source === 'camera' && !camOff && seen.stale;
    const key = [a, b, source, link, nav.mode, camOff, camStuck, cs].join('|');
    if (key === painted) return; painted = key;
    line.textContent = a; sub.textContent = b;
    bRoom.setAttribute('aria-pressed', String(source === 'practice')); bCam.setAttribute('aria-pressed', String(source === 'camera'));
    bRoom.disabled = link === 'real';
    bExplore.setAttribute('aria-pressed', String(nav.mode === 'explore')); bFollow.setAttribute('aria-pressed', String(nav.mode === 'follow'));
    el.dataset.mode = nav.mode; el.dataset.source = source;
    floorBtn.hidden = source !== 'camera';
    note.hidden = !camOff && !camStuck;
    note.textContent = camStuck ? 'The picture stopped' : !camOff ? '' : cs === 'denied' ? 'Camera is blocked' : cs === 'needs https' ? 'Camera needs the secure address' : cs === 'unavailable' ? 'No camera' : cs === 'on' ? 'Camera is starting' : 'Camera is off';
    note.classList.toggle('ap-note-over', camStuck);
  }

  // ---- life
  const onHide = () => { if (nav.mode !== 'stop') stop(''); };
  const onVis = () => { if (document.visibilityState === 'hidden') onHide(); };
  addEventListener('pagehide', onHide); document.addEventListener('visibilitychange', onVis);
  let ro = null;
  const fit = () => { const r = el.getBoundingClientRect(); el.classList.toggle('ap-wide', r.width > r.height * 1.15); };
  if (typeof ResizeObserver !== 'undefined') { ro = new ResizeObserver(fit); ro.observe(el); }
  addEventListener('resize', fit); setTimeout(fit, 0);
  g.fillStyle = '#08080A'; g.fillRect(0, 0, PW, PH);
  // a timer, not requestAnimationFrame: the loop must keep its pace when the picture is not being repainted
  const timer = setInterval(tick, TICK_MS);
  paint();

  // for the dev harness and tests
  el.__autopilot = {
    get info() {
      return { mode: nav.mode, status: out.status, reason: out.reason, halted, source, link, v: out.v, w: out.w, pose: { ...roomPose.pose }, sentDrive, sentNav, ticks,
        free: seen ? seen.free : null, blocked: seen ? seen.blocked : null, target: seen ? seen.target : null, stale: seen ? seen.stale : null, dark: seen ? seen.dark : null,
        close: seen ? seen.close : null, learning: seen ? seen.learning : null, noSource: seen ? !!seen.noSource : null,
        line: line.textContent, sub: sub.textContent, note: note.hidden ? '' : note.textContent, state: lastState ? lastState.state_name : null,
        camera: camInfo, cameraState: camState(), eye: { ...eye.stats }, timing: { ...timing } };
    },
    room, perception, nav, eye, start, stop, setSource,
    useVideo(v) { testVideo = v || null; },          // tests: look through this <video> instead of the phone's camera
    set onTick(fn) { onTick = typeof fn === 'function' ? fn : null; },   // tests: called after every step with { now, seen, out, mode, line }
  };

  function destroy() {
    if (!alive) return;
    if (nav.mode !== 'stop') { nav.setMode('stop'); send({ type: 'drive', v: 0, w: 0 }); }
    alive = false;
    clearInterval(timer);
    for (const off of offs) { try { off(); } catch { /* already gone */ } }
    removeEventListener('devicemotion', onMotion); removeEventListener('pagehide', onHide); removeEventListener('resize', fit);
    document.removeEventListener('visibilitychange', onVis);
    if (ro) ro.disconnect();
    el.remove();
  }
  // stop(): the shell's big STOP button also ends Explore or Follow
  return { el, destroy, stop: () => stop('') };
}
