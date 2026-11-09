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
import { tele } from '../model.js';
import { loadRobotModel } from '../cad/urdf.js';

let threeP = null;
const loadThree = () => threeP ||= Promise.all([
  import('../../vendor/three/three.module.min.js'),
  import('../../vendor/three/OrbitControls.js'),
]).then(([T, O]) => ({ T, OrbitControls: O.OrbitControls })).catch((e) => { threeP = null; throw e; });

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

// ---------------------------------------------------------------- geometry helpers (CPU, cached per URL)
const prep = new Map();   // positions array -> {normals, samples}

/** Smooth normals across edges flatter than `deg`, hard edges elsewhere (STL has no normals worth using).
 *  Corners at the same position (quantised to 0.05 mm) are chained through an Int32Array; no per-vertex objects. */
function creasedNormals(pos, deg = 32) {
  const nf = pos.length / 9, nc = nf * 3, fn = new Float32Array(nf * 3), cosC = Math.cos(deg * D2R);
  for (let f = 0; f < nf; f++) {
    const o = f * 9;
    const ax = pos[o + 3] - pos[o], ay = pos[o + 4] - pos[o + 1], az = pos[o + 5] - pos[o + 2];
    const bx = pos[o + 6] - pos[o], by = pos[o + 7] - pos[o + 1], bz = pos[o + 8] - pos[o + 2];
    const x = ay * bz - az * by, y = az * bx - ax * bz, z = ax * by - ay * bx;
    const l = Math.hypot(x, y, z) || 1; fn[f * 3] = x / l; fn[f * 3 + 1] = y / l; fn[f * 3 + 2] = z / l;
  }
  const q = (v) => Math.max(0, Math.min(65535, Math.round(v * 2e4) + 32768));
  const head = new Map(), next = new Int32Array(nc).fill(-1), keyOf = new Float64Array(nc);
  for (let c = 0; c < nc; c++) {
    const k = q(pos[c * 3]) * 4294967296 + q(pos[c * 3 + 1]) * 65536 + q(pos[c * 3 + 2]);
    keyOf[c] = k;
    const h0 = head.get(k);
    if (h0 !== undefined) next[c] = h0;
    head.set(k, c);
  }
  const out = new Float32Array(pos.length);
  for (let c = 0; c < nc; c++) {
    const f = (c / 3) | 0, fx = fn[f * 3], fy = fn[f * 3 + 1], fz = fn[f * 3 + 2];
    let x = 0, y = 0, z = 0;
    for (let d = head.get(keyOf[c]); d !== undefined && d >= 0; d = next[d]) {
      const g = (d / 3) | 0, gx = fn[g * 3], gy = fn[g * 3 + 1], gz = fn[g * 3 + 2];
      if (fx * gx + fy * gy + fz * gz >= cosC) { x += gx; y += gy; z += gz; }
    }
    const l = Math.hypot(x, y, z);
    if (l > 1e-9) { out[c * 3] = x / l; out[c * 3 + 1] = y / l; out[c * 3 + 2] = z / l; }
    else { out[c * 3] = fx; out[c * 3 + 1] = fy; out[c * 3 + 2] = fz; }
  }
  return out;
}

/** A few hundred vertices per mesh (strided + axis extremes) to find the posed model's lowest point. */
function samplePoints(pos, max = 360) {
  const n = pos.length / 3, stride = Math.max(1, Math.floor(n / max)), pts = [];
  const ext = new Array(6).fill(0);
  for (let i = 0; i < n; i++) {
    for (let a = 0; a < 3; a++) {
      if (pos[i * 3 + a] < pos[ext[a * 2] * 3 + a]) ext[a * 2] = i;
      if (pos[i * 3 + a] > pos[ext[a * 2 + 1] * 3 + a]) ext[a * 2 + 1] = i;
    }
    if (i % stride === 0) pts.push(i);
  }
  const idx = [...new Set([...pts, ...ext])];
  const out = new Float32Array(idx.length * 3);
  idx.forEach((i, k) => { out[k * 3] = pos[i * 3]; out[k * 3 + 1] = pos[i * 3 + 1]; out[k * 3 + 2] = pos[i * 3 + 2]; });
  return out;
}

function prepared(pos) {
  let p = prep.get(pos);
  if (!p) { p = { normals: creasedNormals(pos), samples: samplePoints(pos), edges: null }; prep.set(pos, p); }
  return p;
}

const easeOut = (t) => 1 - Math.pow(1 - t, 3);

// ---------------------------------------------------------------- the view
export function cadView(ws) {
  const id = ws.id;
  const host = h('div.cad-canvas', { tabindex: '0', role: 'img', 'aria-roledescription': '3D view' });
  const poster = h('div.cad-poster');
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
  const hint = h('span.cad-hint', 'Drag to rotate · scroll to zoom · double-click to reset');
  const scale = h('span.cad-scale', `Grid ${GRID * 100} cm`);
  const foot = h('div.cad-foot', readout, h('div.cad-foot-r', hint, scale));
  const msg = h('div.cad-msg', { hidden: true });
  const el = h('div.cad', poster, host, h('div.cad-top', status, tools), foot, msg);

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

  function poster0() {
    const r = ws.desc()?.hardware?.renders?.[0];
    if (poster.dataset.src !== (r || '')) {
      poster.dataset.src = r || '';
      poster.replaceChildren(...(r ? [h('img', { src: r, alt: '', decoding: 'async' })] : []));
    }
  }

  function showMsg(title, text) {
    msg.hidden = false;
    msg.replaceChildren(h('strong', title), h('p', text));
  }

  // ---------------------------------------------------------------- build / teardown
  async function build() {
    const myGen = gen;
    const desc = ws.desc();
    const [{ T, OrbitControls }, model] = await Promise.all([loadThree(), loadRobotModel(desc)]);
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
    const mats = new Map(), geoms = new Map(), disposables = [];
    const edgeMat = new T.LineBasicMaterial({ color: 0x16140f, transparent: true, opacity: 0.16, depthWrite: false });
    disposables.push(edgeMat);
    const matFor = (rgba) => {
      const c = rgba || [0.725, 0.702, 0.659, 1];
      const k = c.join(',');
      if (!mats.has(k)) {
        const luma = 0.2126 * c[0] + 0.7152 * c[1] + 0.0722 * c[2];
        const m = new T.MeshStandardMaterial({ roughness: luma < 0.25 ? 0.86 : 0.6, metalness: 0, transparent: c[3] < 1, opacity: c[3] });
        m.color.setRGB(c[0], c[1], c[2], T.SRGBColorSpace);
        mats.set(k, m); disposables.push(m);
      }
      return mats.get(k);
    };
    const geomFor = (url) => {
      if (geoms.has(url)) return geoms.get(url);
      const pos = model.meshes.get(url);
      if (!pos || !pos.length) { geoms.set(url, null); return null; }
      const p = prepared(pos);
      const g = new T.BufferGeometry();
      g.setAttribute('position', new T.BufferAttribute(pos, 3));
      g.setAttribute('normal', new T.BufferAttribute(p.normals, 3));
      g.computeBoundingBox(); g.computeBoundingSphere();
      if (!p.edges) { const e = new T.EdgesGeometry(g, 28); p.edges = e.attributes.position.array; e.dispose(); }
      const eg = new T.BufferGeometry();
      eg.setAttribute('position', new T.BufferAttribute(p.edges, 3));
      const rec = { g, eg, samples: p.samples };
      geoms.set(url, rec); disposables.push(g, eg);
      return rec;
    };
    const prim = (geo) => {
      let g;
      if (geo.type === 'box') g = new T.BoxGeometry(...geo.size);
      else if (geo.type === 'cylinder') { g = new T.CylinderGeometry(geo.radius, geo.radius, geo.length, 40); g.rotateX(Math.PI / 2); }
      else if (geo.type === 'sphere') g = new T.SphereGeometry(geo.radius, 24, 16);
      if (!g) return null;
      disposables.push(g);
      const pos = g.attributes.position.array;
      return { g, eg: null, samples: samplePoints(pos, 80) };
    };
    const setOrigin = (obj, o) => { obj.position.set(...o.xyz); obj.rotation.set(o.rpy[0], o.rpy[1], o.rpy[2], 'ZYX'); };

    const linkObj = {}, sampled = [];   // sampled: [{mesh, samples}]
    for (const [name, L] of Object.entries(model.urdf.links)) {
      const g = new T.Group(); g.name = name; linkObj[name] = g;
      for (const v of L.visuals) {
        const rec = v.geometry.type === 'mesh' ? (v.geometry.url ? geomFor(v.geometry.url) : null) : prim(v.geometry);
        if (!rec) continue;
        const mesh = new T.Mesh(rec.g, matFor(v.rgba));
        setOrigin(mesh, v);
        if (v.geometry.scale) mesh.scale.set(...v.geometry.scale);
        mesh.castShadow = true; mesh.receiveShadow = true;
        if (rec.eg) { const ln = new T.LineSegments(rec.eg, edgeMat); ln.raycast = () => {}; mesh.add(ln); }
        g.add(mesh);
        sampled.push({ mesh, samples: rec.samples });
      }
    }
    const joints = new Map();
    for (const j of model.urdf.joints) {
      const parent = linkObj[j.parent], child = linkObj[j.child];
      if (!parent || !child) continue;
      const frame = new T.Group(); setOrigin(frame, j);
      const motion = new T.Group();
      frame.add(motion); motion.add(child); parent.add(frame);
      joints.set(j.name, { j, frame, motion, axis: new T.Vector3(...j.axis), value: 0, target: 0, wheel: null });
    }
    attitude.add(linkObj[model.urdf.root]);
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
    let min = Infinity;
    for (const { mesh, samples } of sampled) {
      const m = mesh.matrixWorld.elements;
      for (let i = 0; i < samples.length; i += 3) {
        const x = samples[i], y = samples[i + 1], z = samples[i + 2];
        const wz = m[2] * x + m[6] * y + m[10] * z + m[14];
        if (wz < min) min = wz;
      }
    }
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
    S.shadowMat.opacity = Number(css.getPropertyValue('--cad-shadow-a')) || 0.14;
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
    poster0();
    setStatus('', 'Loading design…');
    building = build().then(() => {
      building = null;
      if (S) { el.classList.add('is-ready'); msg.hidden = true; lastT = 0; }
    }).catch((e) => {
      building = null;
      console.warn('CAD view:', e);
      failed = true;
      el.classList.add('is-failed');
      setStatus('', 'Design render');
      showMsg(e.webgl ? '3D view needs WebGL' : 'The CAD model didn\'t load', e.webgl
        ? 'This browser can\'t draw 3D here, so this is the static render.'
        : `robots/${id}/urdf: ${String(e.message || e).slice(0, 140)}. Showing the static render.`);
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
    let moving = false, poseChanged = false;
    for (const q of S.joints.values()) {
      if (q.j.type === 'fixed' || q.j.mimic) continue;
      if (q.wheel) {
        if (live) {
          const v = (q.wheel.side === 'left' ? s.v_left : s.v_right) || 0;
          if (Math.abs(v) > 2) { q.value += q.wheel.sign * (v / 1000) / q.wheel.r * dt; moving = true; poseChanged = true; }
        }
        continue;
      }
      const t = Number.isFinite(byName[q.j.name]) ? byName[q.j.name] : 0;
      const nv = lowpass(q.value, t, ldt, 0.07);
      if (Math.abs(nv - q.value) > 1e-5) poseChanged = true;
      q.value = nv;
    }
    for (const q of S.joints.values()) {
      if (!q.j.mimic) continue;
      const m = S.joints.get(q.j.mimic.joint);
      const nv = m ? m.value * (Number.isFinite(q.j.mimic.multiplier) ? q.j.mimic.multiplier : 1) + (Number.isFinite(q.j.mimic.offset) ? q.j.mimic.offset : 0) : 0;
      if (Math.abs(nv - q.value) > 1e-5) poseChanged = true;
      q.value = nv;
    }
    for (const q of S.joints.values()) {
      if (q.j.type === 'revolute' || q.j.type === 'continuous') q.motion.quaternion.setFromAxisAngle(q.axis, q.value);
      else if (q.j.type === 'prismatic') q.motion.position.copy(q.axis).multiplyScalar(q.value);
    }
    const np = lowpass(P.pitch, tgt.pitch, ldt, 0.06), nr = lowpass(P.roll, tgt.roll, ldt, 0.06);
    if (Math.abs(np - P.pitch) + Math.abs(nr - P.roll) > 1e-6) poseChanged = true;
    P.pitch = np; P.roll = nr;
    S.attitude.rotation.set(P.roll, P.pitch, 0, 'XYZ');

    // odometry: the world slides and turns under a centred robot
    if (live) {
      const x = (s.x_mm || 0) / 1000, y = (s.y_mm || 0) / 1000, psi = (s.heading_deg || 0) * D2R;
      const dx = x - P.x, dy = y - P.y;
      if (Math.hypot(dx, dy) > 0.5) { P.x = x; P.y = y; } else { P.x = lowpass(P.x, x, ldt, 0.05); P.y = lowpass(P.y, y, ldt, 0.05); }
      P.psi = P.psi + lowpass(0, wrapPi(psi - P.psi), ldt, 0.05);
      const sp = ((s.v_left || 0) + (s.v_right || 0)) / 2;
      if (Math.abs(sp) > 3 || Math.abs(s.yaw_rate_dps || 0) > 1) moving = true;
      S.gridOuter.rotation.z = -P.psi;
      const m = (a) => a - Math.floor(a / GRID) * GRID;
      S.gridInner.position.set(-m(P.x), -m(P.y), 0);
    }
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
      setText(R.speed, `${(((s.v_left || 0) + (s.v_right || 0)) / 2000).toFixed(2)} m/s`);
    }

    if (S.dirty) { S.dirty = false; S.renderer.render(S.scene, S.camera); }
  }

  // ---------------------------------------------------------------- keyboard (focus the view)
  host.addEventListener('keydown', (e) => {
    if (!S || e.metaKey || e.ctrlKey || e.altKey) return;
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
  host.setAttribute('aria-label', `${ws.desc()?.name || id} CAD model, posed from live telemetry. Arrow keys rotate, plus and minus zoom, R resets.`);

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
  const offDesc = store.on('descRev', () => { poster0(); host.setAttribute('aria-label', `${ws.desc()?.name || id} CAD model, posed from live telemetry. Arrow keys rotate, plus and minus zoom, R resets.`); });
  const mqReduce = matchMedia('(prefers-reduced-motion: reduce)');
  const onReduce = () => { if (S) S.controls.autoRotate = auto && !mqReduce.matches; };
  mqReduce.addEventListener?.('change', onReduce);
  const onVis = () => { if (!document.hidden && S) S.dirty = true; };
  document.addEventListener('visibilitychange', onVis);
  poster0();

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
