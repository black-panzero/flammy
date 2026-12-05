// Overview hero: the robot's CAD design (its URDF link tree + the STL meshes exported from FreeCAD),
// posed live from telemetry. Generic for every robot package; nothing in here names a robot.
//
// Telemetry -> model (protocol/STUDIO_API.md, PROTOCOL.md):
//   joints     JOINTS angles by name onto the URDF joints of the same name (revolute / continuous: about
//              the joint axis; prismatic: along it); <mimic> joints follow their master.
//   attitude   STATE pitch_deg (+ = nose / top forward) = +rotation about the body y axis (y left), and
//              roll_deg when the robot sends it (+ = right side down) = +rotation about x.
//   wheels     continuous joints that JOINTS doesn't carry and whose axis is the body's lateral axis are
//              wheels: spin integrated from v_left / v_right (by which side of the body they sit on) / radius.
//   odometry   x_mm, y_mm, heading_deg move and turn the ground grid under the robot; the robot stays centred.
//   ground     the posed model is lifted so its lowest point touches the grid.
// No telemetry for 1.5 s: the design eases back to its zero pose and says so.
//
// three.js is vendored (studio/web/vendor/three, MIT) and imported on first use, so other pages never load it.
// The WebGL context exists only while this workspace is active: switching robots disposes everything GPU-side
// (parsed meshes stay cached in memory, so coming back is quick). Rendering pauses off-screen and in hidden tabs.
import { h, setText, sfmt } from '../ui.js';
import { icon } from '../icons.js';
import { store } from '../store.js';
import { onFrame, reducedMotion } from '../frame.js';
import { tele, odo } from '../model.js';
import { loadRobotModel } from '../cad/urdf.js';
import { loadThree, makeCache, buildRobot, poseJoints, lowestZ, warmModel } from '../cad/robot3d.js';

// Start fetching and preparing the model the moment this module loads (the robot is in the address, #/<id>/...),
// and again whenever a view is about to need it: by the time the page has heard from Studio and laid out, the
// expensive part (three.js, the meshes, their normals and edge lines) is already done or well under way.
const TRACK_SEGS = 1500, ROUTE_SEGS = 256;   // floor ribbons: the driven line and the route
const warming = new Map();   // urdf url -> Promise
function warm(desc) {
  const id = desc?.id;
  const url = desc?.hardware?.urdf_url ?? (id ? `/robots/${id}/urdf/${id}.urdf` : null);
  if (!url) return Promise.resolve();
  if (!warming.has(url)) {
    warming.set(url, Promise.all([loadThree(), loadRobotModel(desc)]).then(([{ T }, model]) => warmModel(T, model))
      .catch(() => { warming.delete(url); }));
  }
  return warming.get(url);
}
{
  const first = (location.hash.match(/^#\/([\w-]+)\//) || [])[1];
  if (first && /^https?:$/.test(location.protocol)) warm({ id: first });
}

const D2R = Math.PI / 180, R2D = 180 / Math.PI;
const STALE_MS = 1500;
const GRID = 0.1;   // m per cell
const VIEWS = [      // camera direction in the robot frame (x forward, y left, z up)
  ['iso', '3/4', [1, -0.95, 0.7]],
  ['side', 'Side', [0.0001, -1, 0.1]],
  ['front', 'Front', [1, 0.0001, 0.12]],
  ['top', 'Top', [-0.02, 0, 1]],
];
const AUTO_KEY = 'perceptx.cad.autorotate';

const easeOut = (t) => 1 - Math.pow(1 - t, 3);

// ---------------------------------------------------------------- the view
export function cadView(ws) {
  const id = ws.id;
  const host = h('div.cad-canvas', { tabindex: '0', role: 'img', 'aria-roledescription': '3D view' });
  // while the model loads: two dots that pull together and merge like drops (an SVG "goo" filter), never a
  // picture, which showed a different robot pose on a different background and then jumped
  const goo = h('span.cad-goo-def');
  goo.innerHTML = '<svg width="0" height="0" aria-hidden="true"><defs><filter id="cad-goo">'
    + '<feGaussianBlur in="SourceGraphic" stdDeviation="2" result="blur"/>'
    + '<feColorMatrix in="blur" mode="matrix" values="1 0 0 0 0  0 1 0 0 0  0 0 1 0 0  0 0 0 15 -7" result="goo"/>'
    + '<feComposite in="SourceGraphic" in2="goo" operator="atop"/></filter></defs></svg>';
  const loader = h('div.cad-loader', { 'aria-hidden': 'true' }, goo, h('span.cad-dots', h('i'), h('i')));
  const statusDot = h('span.dot'), statusText = h('span', 'Loading design…');
  const status = h('span.cad-status', statusDot, statusText);
  const readout = h('div.cad-readout.num', { hidden: true });
  const R = {};
  for (const [k, l] of [['pitch', 'Pitch'], ['roll', 'Roll'], ['heading', 'Heading'], ['speed', 'Speed']]) {
    R[k] = h('span.num');
    readout.append(h('span.cad-ro', { 'data-k': k }, h('span.cad-ro-k', l), R[k]));
  }
  const viewSeg = h('div.seg.cad-views', { role: 'group', 'aria-label': 'Camera view' },
    VIEWS.map(([v, label]) => h('button', { 'data-view': v, 'aria-pressed': String(v === 'iso'), onclick: () => setView(v) }, label)));
  const autoBtn = h('button.btn.btn-sm.btn-icon.btn-quiet.cad-tool', { 'aria-pressed': 'false', title: 'Auto-rotate', 'aria-label': 'Auto-rotate', onclick: () => setAuto(!auto) }, icon('orbit'));
  const resetBtn = h('button.btn.btn-sm.btn-icon.btn-quiet.cad-tool', { title: 'Reset view (double-click)', 'aria-label': 'Reset view', onclick: () => setView('iso') }, icon('reset'));
  const tools = h('div.cad-tools', viewSeg, autoBtn, resetBtn);
  const hint = h('span.cad-hint', 'Drag or Shift+arrows to rotate · scroll to zoom · double-click to reset');
  const scale = h('span.cad-scale', `Grid ${GRID * 100} cm`);
  const foot = h('div.cad-foot', readout, h('div.cad-foot-r', hint, scale));
  const msg = h('div.cad-msg', { hidden: true });
  const el = h('div.cad', loader, host, h('div.cad-top', status, tools), foot, msg);

  let auto = false;
  try { auto = localStorage.getItem(AUTO_KEY) === '1'; } catch { /* storage blocked */ }
  autoBtn.setAttribute('aria-pressed', String(auto));

  // ---------------------------------------------------------------- state
  let S = null;             // the built scene, or null (cold)
  let building = null;      // Promise while building
  let failed = false;
  let visible = false;
  let gen = 0;              // bumps on teardown so a late build is dropped
  let lastV = -1, lastRx = 0, lastT = 0;

  const setStatus = (tone, text) => { status.dataset.tone = tone; setText(statusText, text); };

  function showMsg(title, text) {
    msg.hidden = false;
    msg.replaceChildren(h('strong', title), h('p', text));
  }

  // ---------------------------------------------------------------- build / teardown
  async function build() {
    const myGen = gen;
    const desc = ws.desc();
    const [{ T, OrbitControls }, model] = await Promise.all([loadThree(), loadRobotModel(desc)]);
    await warm(desc);   // normals and edge lines, prepared in slices (usually done already)
    if (myGen !== gen || !ws.active()) return;

    let renderer;
    try {
      renderer = new T.WebGLRenderer({ antialias: true, alpha: true, powerPreference: 'low-power', preserveDrawingBuffer: false });
    } catch (e) {
      throw Object.assign(new Error('WebGL is not available in this browser'), { webgl: true });
    }
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.outputColorSpace = T.SRGBColorSpace;
    if (T.NeutralToneMapping !== undefined) renderer.toneMapping = T.NeutralToneMapping;
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = T.PCFShadowMap;
    renderer.setClearColor(0x000000, 0);
    const canvas = renderer.domElement;
    canvas.addEventListener('webglcontextlost', (e) => { e.preventDefault(); teardown(); showMsg('The 3D view stopped', 'The graphics context was lost. It rebuilds when you come back to this page.'); });

    const scene = new T.Scene();
    const camera = new T.PerspectiveCamera(28, 1, 0.005, 60);
    camera.up.set(0, 0, 1);

    // lights: soft sky + one key that casts the contact shadow + a dim rim
    const hemi = new T.HemisphereLight(0xffffff, 0xd9d2c6, 1.9);
    hemi.position.set(0, 0, 1);
    const key = new T.DirectionalLight(0xffffff, 2.2);
    key.castShadow = true;
    key.shadow.mapSize.set(1024, 1024);
    key.shadow.bias = -0.0004;
    key.shadow.normalBias = 0.002;
    key.shadow.radius = 4;
    const rim = new T.DirectionalLight(0xfff4e8, 0.7);
    scene.add(hemi, key, key.target, rim);

    // ---- robot: lift (ground contact) > attitude (pitch / roll) > root link > joints ...
    const lift = new T.Group(), attitude = new T.Group();
    lift.add(attitude); scene.add(lift);
    const cache = makeCache(T);
    const disposables = [cache];
    const { root: rootLink, links: linkObj, joints, sampled } = buildRobot(T, model, cache);
    attitude.add(rootLink);
    scene.updateMatrixWorld(true);

    // wheels: continuous joints not reported by JOINTS whose axis is lateral in the body frame
    const reported = new Set(desc.joints || []);
    const rootInv = new T.Matrix4().copy(attitude.matrixWorld).invert();
    const tmpV = new T.Vector3(), tmpQ = new T.Quaternion();
    for (const J of joints.values()) {
      if (J.j.type !== 'continuous' || reported.has(J.j.name) || J.j.mimic) continue;
      J.frame.matrixWorld.decompose(tmpV, tmpQ, new T.Vector3());
      const ax = J.axis.clone().applyQuaternion(tmpQ);
      if (Math.abs(ax.y) < 0.7) continue;
      const p = new T.Vector3().setFromMatrixPosition(J.frame.matrixWorld).applyMatrix4(rootInv);
      // radius: a collision cylinder on the wheel link, else the visual's extent across the axis
      const L = model.urdf.links[J.j.child];
      let r = Math.max(0, ...L.collisions.filter(c => c.geometry.type === 'cylinder').map(c => c.geometry.radius));
      if (!r) {
        const box = new T.Box3().setFromObject(linkObj[J.j.child]);
        const s = box.getSize(new T.Vector3());
        r = Math.max(s.x, s.z) / 2;
      }
      if (r > 0.002) J.wheel = { side: p.y >= 0 ? 'left' : 'right', r, sign: Math.sign(ax.y) };
    }

    // ---- ground: fading grid that slides with odometry + a shadow catcher
    const gridOuter = new T.Group(), gridInner = new T.Group();
    gridOuter.add(gridInner); scene.add(gridOuter);
    const bbox0 = new T.Box3().setFromObject(lift);
    const size0 = bbox0.getSize(new T.Vector3());
    const radius = Math.max(0.08, bbox0.getBoundingSphere(new T.Sphere()).radius);
    const half = Math.ceil(Math.max(0.6, radius * 3.2) / GRID) * GRID;
    const gridGeo = (() => {
      const P = [], C = [], n = Math.round(half / GRID);
      const fade = (x, y) => Math.max(0, 1 - Math.hypot(x, y) / half) ** 1.6;
      for (let i = -n; i <= n; i++) {
        const major = i % 5 === 0, w = major ? 1 : 0.55;
        for (let s = -n; s < n; s++) {
          const a = s * GRID, b = (s + 1) * GRID, c = i * GRID;
          P.push(a, c, 0, b, c, 0, c, a, 0, c, b, 0);
          const fa = fade(a, c) * w, fb = fade(b, c) * w;
          C.push(1, 1, 1, fa, 1, 1, 1, fb, 1, 1, 1, fa, 1, 1, 1, fb);
        }
      }
      const g = new T.BufferGeometry();
      g.setAttribute('position', new T.Float32BufferAttribute(P, 3));
      g.setAttribute('color', new T.Float32BufferAttribute(C, 4));
      return g;
    })();
    const gridMat = new T.LineBasicMaterial({ vertexColors: true, transparent: true, depthWrite: false, opacity: 0.5 });
    const grid = new T.LineSegments(gridGeo, gridMat);
    grid.position.z = 0.0004;
    gridInner.add(grid);
    const shadowGeo = new T.PlaneGeometry(half * 2, half * 2);
    const shadowMat = new T.ShadowMaterial({ opacity: 0.14, depthWrite: false });
    const shadow = new T.Mesh(shadowGeo, shadowMat);
    shadow.receiveShadow = true;
    scene.add(shadow);
    disposables.push(gridGeo, gridMat, shadowGeo, shadowMat);

    // ---- the path on the floor: the line the robot has driven, and the route it is following / the one drawn on
    // the Missions map. They live in the world frame, so they slide and turn under the robot with the grid.
    const pathG = new T.Group();
    gridOuter.add(pathG);
    const ribbonMesh = (segs, color, opacity, z) => {
      const geo = new T.BufferGeometry();
      geo.setAttribute('position', new T.BufferAttribute(new Float32Array(segs * 18), 3));
      geo.setDrawRange(0, 0);
      const mat = new T.MeshBasicMaterial({ color, transparent: true, opacity, depthWrite: false, side: T.DoubleSide });
      const m = new T.Mesh(geo, mat);
      m.frustumCulled = false; m.position.z = z; m.renderOrder = 2;
      pathG.add(m); disposables.push(geo, mat);
      return { geo, mat, segs };
    };
    const trackR = ribbonMesh(TRACK_SEGS, 0x16140f, 0.7, 0.0012);
    const routeR = ribbonMesh(ROUTE_SEGS, 0xff5b1f, 0.95, 0.0009);
    const doneR = ribbonMesh(ROUTE_SEGS, 0xff5b1f, 0.3, 0.0009);
    const wpGeo = new T.CircleGeometry(1, 24), wpMat = new T.MeshBasicMaterial({ color: 0xff5b1f, depthWrite: false });
    const wpG = new T.Group(); wpG.position.z = 0.0015; pathG.add(wpG);
    disposables.push(wpGeo, wpMat);

    // ---- camera + controls
    const controls = new OrbitControls(camera, canvas);
    controls.enableDamping = true;
    controls.dampingFactor = 0.12;
    controls.rotateSpeed = 0.8;
    controls.zoomSpeed = 0.9;
    controls.screenSpacePanning = true;
    controls.minDistance = radius * 0.8;
    controls.maxDistance = radius * 9;
    controls.maxPolarAngle = Math.PI * 0.495;   // stay above the floor
    controls.autoRotateSpeed = 1.1;
    controls.autoRotate = auto && !reducedMotion();   // a remembered preference never starts motion under reduced motion
    autoBtn.setAttribute('aria-pressed', String(controls.autoRotate));
    host.append(canvas);

    S = {
      T, renderer, scene, camera, controls, lift, attitude, joints, sampled, gridOuter, gridInner, grid, gridMat,
      pathG, trackR, routeR, doneR, wpG, wpGeo, wpMat, trackV: -1, routeKey: null,
      shadowMat, key, rim, radius, size0, disposables, dirty: true, tween: null, view: 'iso',
      pose: { pitch: 0, roll: 0, x: 0, y: 0, psi: 0 }, home: null, interacted: false,
      snap: true,   // the first frame takes the telemetry pose at once and frames the camera on it
    };
    groundLift();
    resize();
    frameHome();
    controls.target.copy(S.home.target);
    placeCamera(dirOf('iso'), S.home.dist);
    placeLights();
    controls.addEventListener('change', () => { S && (S.dirty = true); });
    controls.addEventListener('start', () => {
      if (!S) return;
      S.tween = null; S.interacted = true; hint.classList.add('is-gone');
      if (S.view) { S.view = null; markView(null); }
    });
    canvas.addEventListener('dblclick', () => setView('iso'));
    applyTheme();
    resize();
  }

  function dirOf(v) {
    const d = VIEWS.find(x => x[0] === v)?.[2] || VIEWS[0][2];
    return new S.T.Vector3(...d).normalize();
  }

  /** Home framing for the pose the robot is in now (a walking crab is much smaller than its zero pose). */
  function frameHome() {
    const bb = new S.T.Box3().setFromObject(S.lift);
    S.home = { target: bb.getCenter(new S.T.Vector3()), dist: frameDistance(bb) };
  }

  function frameDistance(bb) {
    const sph = bb.getBoundingSphere(new S.T.Sphere());
    const fov = S.camera.fov * D2R, aspect = Math.max(0.5, S.camera.aspect || 1.5);
    const fit = Math.min(fov, 2 * Math.atan(Math.tan(fov / 2) * aspect));
    return (sph.radius / Math.sin(fit / 2)) * 1.14;
  }

  function placeCamera(dir, dist) {
    S.camera.position.copy(S.controls.target).addScaledVector(dir, dist);
    S.camera.lookAt(S.controls.target);
    S.controls.update();
  }

  function placeLights() {
    const r = S.radius, t = S.home.target;
    S.key.position.set(t.x + r * 1.6, t.y + r * 2.2, t.z + r * 4.2);
    S.key.target.position.copy(t);
    const sc = S.key.shadow.camera;
    sc.left = sc.bottom = -r * 1.6; sc.right = sc.top = r * 1.6; sc.near = 0.01; sc.far = r * 12;
    sc.updateProjectionMatrix();
    S.rim.position.set(t.x - r * 3, t.y - r * 1.5, t.z + r * 1.5);
  }

  function markView(v) { viewSeg.querySelectorAll('button').forEach(b => b.setAttribute('aria-pressed', String(b.dataset.view === v))); }

  function setView(v) {
    markView(v);
    if (!S) return;
    S.view = v;
    frameHome();
    const fromT = S.controls.target.clone(), toT = S.home.target.clone();
    const fromOff = S.camera.position.clone().sub(fromT);
    const toDir = dirOf(v), toDist = S.home.dist;
    if (reducedMotion()) { S.controls.target.copy(toT); placeCamera(toDir, toDist); S.dirty = true; return; }
    S.tween = { t0: performance.now(), dur: 520, fromT, toT, fromDir: fromOff.clone().normalize(), fromDist: fromOff.length(), toDir, toDist };
    S.dirty = true;
  }

  function stepTween(now) {
    const tw = S.tween; if (!tw) return;
    const k = Math.min(1, (now - tw.t0) / tw.dur), e = easeOut(k);
    S.controls.target.lerpVectors(tw.fromT, tw.toT, e);
    const dir = tw.fromDir.clone().lerp(tw.toDir, e);
    if (dir.lengthSq() < 1e-6) dir.copy(tw.toDir);
    placeCamera(dir.normalize(), tw.fromDist + (tw.toDist - tw.fromDist) * e);
    S.dirty = true;
    if (k >= 1) S.tween = null;
  }

  function setAuto(on) {
    auto = on;
    autoBtn.setAttribute('aria-pressed', String(on));
    try { localStorage.setItem(AUTO_KEY, on ? '1' : '0'); } catch { /* storage blocked */ }
    if (S) { S.controls.autoRotate = on; S.dirty = true; if (on) { S.view = null; markView(null); } }
  }

  // lowest posed point onto the ground plane
  function groundLift() {
    const { lift, sampled } = S;
    lift.position.z = 0;
    lift.updateMatrixWorld(true);
    const min = lowestZ(sampled);
    if (Number.isFinite(min)) { lift.position.z = -min; lift.updateMatrixWorld(true); }
  }

  function resize() {
    if (!S) return;
    const w = host.clientWidth, hh = host.clientHeight;
    if (w < 2 || hh < 2) return;
    S.renderer.setSize(w, hh, false);
    S.camera.aspect = w / hh;
    S.camera.updateProjectionMatrix();
    S.dirty = true;
  }

  function applyTheme() {
    if (!S) return;
    const css = getComputedStyle(el);
    const ink = css.getPropertyValue('--cad-grid').trim() || '#16140F';
    S.gridMat.color.set(ink);
    S.gridMat.opacity = Number(css.getPropertyValue('--cad-grid-a')) || 0.5;
    S.trackR.mat.color.set(ink);
    const ember = getComputedStyle(document.documentElement).getPropertyValue('--ember').trim() || '#FF5B1F';
    for (const m of [S.routeR.mat, S.doneR.mat, S.wpMat]) m.color.set(ember);
    S.shadowMat.opacity = Number(css.getPropertyValue('--cad-shadow-a')) || 0.14;
    S.dirty = true;
  }

  // flat ribbons on the floor (WebGL lines are 1 px wide whatever the zoom)
  function ribbon(R, pts, width) {
    const a = R.geo.attributes.position.array, n = Math.min(R.segs, Math.max(0, pts.length - 1)), from = pts.length - 1 - n;
    let k = 0, used = 0;
    for (let i = 0; i < n; i++) {
      const p = pts[from + i], q = pts[from + i + 1];
      const dx = q[0] - p[0], dy = q[1] - p[1], L = Math.hypot(dx, dy);
      if (L < 1e-5) continue;
      const nx = -dy / L * width / 2, ny = dx / L * width / 2;
      a[k++] = p[0] + nx; a[k++] = p[1] + ny; a[k++] = 0; a[k++] = p[0] - nx; a[k++] = p[1] - ny; a[k++] = 0; a[k++] = q[0] + nx; a[k++] = q[1] + ny; a[k++] = 0;
      a[k++] = q[0] + nx; a[k++] = q[1] + ny; a[k++] = 0; a[k++] = p[0] - nx; a[k++] = p[1] - ny; a[k++] = 0; a[k++] = q[0] - nx; a[k++] = q[1] - ny; a[k++] = 0;
      used++;
    }
    R.geo.setDrawRange(0, used * 6);
    R.geo.attributes.position.needsUpdate = true;
  }
  function drawPath(o) {
    const w = Math.max(0.006, S.radius * 0.035);
    if (odo.version !== S.trackV) {
      S.trackV = odo.version;
      ribbon(S.trackR, o ? [...odo.track.slice(-TRACK_SEGS + 1), [o.x, o.y]] : [], w * 0.8);
    }
    const run = (store.get('missions') || []).find(m => (m.robot || id) === id && m.path && (m.status === 'running' || m.status === 'queued'));
    const draft = store.get('pathPlan');
    const route = run ? run.path : draft?.ok && (!draft.robot || draft.robot === id) ? draft : null;
    const key = route ? `${run ? run.id : `d${draft.req}`}|${route.leg ?? ''}` : '';
    if (key === S.routeKey) return;
    S.routeKey = key;
    const legs = route?.legs || [], at = run ? Math.max(0, run.path.leg) : 0;
    const line = (ls) => (ls.length ? [ls[0].from, ...ls.map(l => l.to)] : []);
    ribbon(S.doneR, line(legs.slice(0, at)), w);
    ribbon(S.routeR, line(legs.slice(at)), w);
    S.wpG.clear();
    for (const wp of route?.waypoints || []) {
      const d = new S.T.Mesh(S.wpGeo, S.wpMat);
      d.position.set(wp[0], wp[1], 0); d.scale.setScalar(w * 1.9); d.renderOrder = 3;
      S.wpG.add(d);
    }
    S.dirty = true;
  }

  function teardown() {
    gen++;
    building = null;
    if (!S) return;
    const s = S; S = null;
    s.controls.dispose();
    for (const d of s.disposables) d.dispose?.();
    s.renderer.dispose();
    s.renderer.forceContextLoss?.();
    s.renderer.domElement.remove();
    el.classList.remove('is-ready');
  }

  function ensure() {
    if (S || building || failed || !visible || !ws.active()) return;
    setStatus('', 'Loading design…');
    building = build().then(() => {
      building = null;
      if (S) { el.classList.add('is-ready'); msg.hidden = true; lastT = 0; }
    }).catch((e) => {
      building = null;
      console.warn('CAD view:', e);
      failed = true;
      el.classList.add('is-failed');
      setStatus('off', 'No 3D model');
      showMsg(e.webgl ? '3D view needs WebGL' : 'The CAD model didn\'t load', e.webgl
        ? 'This browser can\'t draw 3D here.'
        : `robots/${id}/urdf: ${String(e.message || e).slice(0, 140)}`);
    });
  }

  // ---------------------------------------------------------------- per frame
  const lowpass = (cur, tgt, dt, tau) => cur + (tgt - cur) * (1 - Math.exp(-dt / tau));
  const wrapPi = (a) => Math.atan2(Math.sin(a), Math.cos(a));

  function frame(now) {
    if (!S || !visible || document.hidden || !ws.active() || el.offsetParent === null) { lastT = 0; return; }
    const dt = lastT ? Math.min(0.1, (now - lastT) / 1000) : 0;
    const ldt = S.snap ? 10 : dt;   // smoothing step (instant on the first frame)
    lastT = now;
    if (tele.version !== lastV) { lastV = tele.version; lastRx = now; }
    const s = tele.latest;
    const live = !!s && now - lastRx < STALE_MS;

    // targets
    const P = S.pose;
    const tgt = { pitch: 0, roll: 0 };
    if (live) {
      tgt.pitch = (Number(s.pitch_deg) || 0) * D2R;
      tgt.roll = Number.isFinite(s.roll_deg) ? s.roll_deg * D2R : 0;
    }
    const J = live ? tele.joints : null, byName = {};
    if (J?.names) J.names.forEach((n, i) => { byName[n] = J.angles_rad?.[i]; });
    // The head is not in JOINTS: the neck servos have no feedback, so the pose shown is the commanded one (params
    // neck_pan_deg / neck_tilt_deg slewed at neck_speed_dps), straight while the robot is down, like the firmware.
    if (live && S.joints.has('neck_pan_joint')) {
      const ps = store.get('params') || {}, st = store.get('robot')?.state_name;
      const tuck = st === 'fallen' || st === 'estop' || st === 'getting_up' || st === 'lowering';
      const rate = (tuck ? 600 : (Number(ps.neck_speed_dps) || 180)) * D2R * Math.min(dt, 0.1);
      const N = (S.neck ||= { pan: 0, tilt: 0 });
      const toward = (v, t) => (Math.abs(t - v) <= rate ? t : v + Math.sign(t - v) * rate);
      N.pan = toward(N.pan, tuck ? 0 : (Number(ps.neck_pan_deg) || 0) * D2R);
      N.tilt = toward(N.tilt, tuck ? 0 : (Number(ps.neck_tilt_deg) || 0) * D2R);
      byName.neck_pan_joint = N.pan; byName.neck_tilt_joint = N.tilt;
    }
    let moving = false, poseChanged = false;
    for (const q of S.joints.values()) {
      if (q.j.type === 'fixed' || q.j.mimic) continue;
      if (q.wheel) {
        if (live) {
          // no encoders: the speed is only the motor command, so the wheels are not turned by it
          const v = s.speed_est ? 0 : (q.wheel.side === 'left' ? s.v_left : s.v_right) || 0;
          if (Math.abs(v) > 2) { q.value += q.wheel.sign * (v / 1000) / q.wheel.r * dt; moving = true; poseChanged = true; }
        }
        continue;
      }
      const t = Number.isFinite(byName[q.j.name]) ? byName[q.j.name] : 0;
      const nv = lowpass(q.value, t, ldt, 0.07);
      if (Math.abs(nv - q.value) > 1e-5) poseChanged = true;
      q.value = nv;
    }
    poseJoints(S.joints);
    const np = lowpass(P.pitch, tgt.pitch, ldt, 0.06), nr = lowpass(P.roll, tgt.roll, ldt, 0.06);
    if (Math.abs(np - P.pitch) + Math.abs(nr - P.roll) > 1e-6) poseChanged = true;
    P.pitch = np; P.roll = nr;
    S.attitude.rotation.set(P.roll, P.pitch, 0, 'XYZ');

    // odometry: the world slides and turns under a centred robot
    if (live) {
      // Studio's calibrated odometry (`odom`) when it is there: the floor, the driven line and the route move under
      // the robot. Heading is the gyro (measured). Without encoders the distance is the commanded one (an estimate);
      // without `odom` either, the grid does not slide.
      const o = odo.latest;
      const x = o ? o.x : s.speed_est ? P.x : (s.x_mm || 0) / 1000, y = o ? o.y : s.speed_est ? P.y : (s.y_mm || 0) / 1000;
      const psi = (o ? o.heading_deg : s.heading_deg || 0) * D2R;
      const dx = x - P.x, dy = y - P.y;
      if (Math.hypot(dx, dy) > 0.5) { P.x = x; P.y = y; } else { P.x = lowpass(P.x, x, ldt, 0.05); P.y = lowpass(P.y, y, ldt, 0.05); }
      P.psi = P.psi + lowpass(0, wrapPi(psi - P.psi), ldt, 0.05);
      const sp = s.speed_est ? 0 : ((s.v_left || 0) + (s.v_right || 0)) / 2;
      if (Math.abs(sp) > 3 || Math.abs(s.yaw_rate_dps || 0) > 1) moving = true;
      S.gridOuter.rotation.z = -P.psi;
      const m = (a) => a - Math.floor(a / GRID) * GRID;
      S.gridInner.position.set(-m(P.x), -m(P.y), 0);
      S.pathG.position.set(-P.x, -P.y, 0);
      drawPath(o);
    }
    S.pathG.visible = !!live;
    if (poseChanged || live) { groundLift(); S.dirty = true; }
    if (S.snap) {
      S.snap = false;
      if (live) { frameHome(); S.controls.target.copy(S.home.target); placeCamera(dirOf('iso'), S.home.dist); placeLights(); }
    }
    if (S.tween) stepTween(now);
    if (S.controls.update(dt || undefined)) S.dirty = true;
    if (S.controls.autoRotate) S.dirty = true;

    // overlay
    const link = store.get('link');
    const where = link?.connected ? (link.target === 'sim' ? 'Simulator' : 'Robot') : (store.get('conn')?.mode === 'demo' ? 'Demo' : '');
    if (!live) setStatus('off', s ? 'No telemetry · design at zero pose' : 'Offline · design at zero pose');
    else setStatus(moving ? 'live' : 'idle', `${moving ? 'Moving' : 'Still'}${where ? ' · ' + where : ''}`);
    readout.hidden = !live;
    if (live) {
      setText(R.pitch, `${sfmt(s.pitch_deg || 0, 1)}°`);
      const hasRoll = Number.isFinite(s.roll_deg);
      R.roll.parentElement.hidden = !hasRoll;
      if (hasRoll) setText(R.roll, `${sfmt(s.roll_deg, 1)}°`);
      setText(R.heading, `${Math.round(s.heading_deg || 0)}°`);
      setText(R.speed, s.speed_est ? 'not measured' : `${(((s.v_left || 0) + (s.v_right || 0)) / 2000).toFixed(2)} m/s`);
    }

    if (S.dirty) { S.dirty = false; S.renderer.render(S.scene, S.camera); }
  }

  // ---------------------------------------------------------------- keyboard (focus the view)
  host.addEventListener('keydown', (e) => {
    if (!S || e.metaKey || e.ctrlKey || e.altKey) return;
    // plain arrows belong to driving (keyboard.js); Shift + arrows orbit the view
    if (e.key.startsWith('Arrow') && !e.shiftKey) return;
    const c = S.controls, off = S.camera.position.clone().sub(c.target);
    const rotZ = (a) => off.applyAxisAngle(new S.T.Vector3(0, 0, 1), a);
    const tilt = (a) => {
      const axis = new S.T.Vector3(0, 0, 1).cross(off).normalize();
      const n = off.clone().applyAxisAngle(axis, a);
      const pol = Math.acos(Math.max(-1, Math.min(1, n.z / n.length())));
      if (pol > 0.02 && pol < c.maxPolarAngle) off.copy(n);
    };
    let used = true;
    switch (e.key) {
      case 'ArrowLeft': rotZ(-12 * D2R); break;
      case 'ArrowRight': rotZ(12 * D2R); break;
      case 'ArrowUp': tilt(-8 * D2R); break;
      case 'ArrowDown': tilt(8 * D2R); break;
      case '+': case '=': off.multiplyScalar(0.88); break;
      case '-': case '_': off.multiplyScalar(1.12); break;
      case 'Home': case 'r': case 'R': setView('iso'); e.preventDefault(); e.stopPropagation(); return;
      default: used = false;
    }
    if (!used) return;
    e.preventDefault(); e.stopPropagation();
    const d = Math.max(c.minDistance, Math.min(c.maxDistance, off.length()));
    S.tween = null; S.view = null; markView(null);
    S.camera.position.copy(c.target).addScaledVector(off.normalize(), d);
    c.update(); S.dirty = true;
  });
  host.setAttribute('aria-label', `${ws.desc()?.name || id} CAD model, posed from live telemetry. Shift and arrow keys rotate, plus and minus zoom, R resets.`);

  // ---------------------------------------------------------------- lifecycle
  const io = new IntersectionObserver(([en]) => { visible = !!en?.isIntersecting; if (visible) { ensure(); if (S) S.dirty = true; } }, { threshold: 0.01 });
  io.observe(el);
  const ro = new ResizeObserver(() => resize());
  ro.observe(host);
  const offFrame = onFrame(frame);
  const offTheme = store.on('theme', () => setTimeout(applyTheme, 0));
  const offRobot = store.on('robotId', (rid) => {
    if (rid !== id) { teardown(); }
    else { failed = false; el.classList.remove('is-failed'); ensure(); }
  });
  const offDesc = store.on('descRev', () => { host.setAttribute('aria-label', `${ws.desc()?.name || id} CAD model, posed from live telemetry. Shift and arrow keys rotate, plus and minus zoom, R resets.`); });
  const mqReduce = matchMedia('(prefers-reduced-motion: reduce)');
  const onReduce = () => { if (S) S.controls.autoRotate = auto && !mqReduce.matches; };
  mqReduce.addEventListener?.('change', onReduce);
  const onVis = () => { if (!document.hidden && S) S.dirty = true; };
  document.addEventListener('visibilitychange', onVis);

  return {
    el,
    destroy() {
      teardown();
      io.disconnect(); ro.disconnect(); offFrame(); offTheme(); offRobot(); offDesc();
      mqReduce.removeEventListener?.('change', onReduce);
      document.removeEventListener('visibilitychange', onVis);
    },
  };
}
