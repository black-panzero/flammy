// Training arena 3D view: the terrain of the current run (`arena_scene`) and the robot(s) posed from
// world poses (`arena_frame`), built from the same URDF + STL meshes as the Overview CAD view
// (js/cad/robot3d.js). Nothing in here names a robot.
//
//   arena_scene.terrain = {kind, size: [half_x, half_y] (m), hfield?, boxes?: [...]}
//     hfield = {nrow, ncol, size: [rx, ry, z_max, base], data: [nrow*ncol, 0..1, row-major, row 0 at -y]}
//              (MuJoCo's hfield convention, downsampled) or `heights` (m) in place of `data`; optional pos [x,y,z]
//     boxes  = [{pos: [x,y,z], size: [hx,hy,hz] (half sizes), quat?: [w,x,y,z], rgba?: [r,g,b,a]}]
//   arena_frame = {t, terrain, bodies: {base: {p: [x,y,z], q: [w,x,y,z]}}, joints: {name: rad}, reward, episode, phase}
//     optional `agents: [{bodies, joints, reward?, name?}]` puts several robots on the terrain at once.
// Poses are smoothed toward the newest frame so a 30 Hz stream renders at the display rate.
import { h } from '../ui.js';
import { store } from '../store.js';
import { onFrame } from '../frame.js';
import { arena } from '../model.js';
import { loadRobotModel } from '../cad/urdf.js';
import { loadThree, makeCache, buildRobot, poseJoints, lowestZ } from '../cad/robot3d.js';

const TRAIL_N = 400;

export function arenaView(ws, { onReady } = {}) {
  const host = h('div.cad-canvas.arena-canvas', { tabindex: '0', role: 'img', 'aria-roledescription': '3D view', 'aria-label': 'Training arena: terrain and the robot, posed from the simulator' });
  const msg = h('div.cad-msg', { hidden: true });
  const el = h('div.cad.arena-3d', host, msg);

  let S = null, building = null, failed = false, visible = false, gen = 0, lastT = 0;
  let follow = true;
  let lastFrameV = -1, lastSceneV = -1;

  function showMsg(title, text) { msg.hidden = false; msg.replaceChildren(h('strong', title), h('p', text)); }

  async function build() {
    const myGen = gen;
    const [{ T, OrbitControls }, model] = await Promise.all([loadThree(), loadRobotModel(ws.desc())]);
    if (myGen !== gen || !ws.active()) return;
    let renderer;
    try { renderer = new T.WebGLRenderer({ antialias: true, alpha: true, powerPreference: 'low-power' }); }
    catch { throw Object.assign(new Error('WebGL is not available in this browser'), { webgl: true }); }
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.outputColorSpace = T.SRGBColorSpace;
    if (T.NeutralToneMapping !== undefined) renderer.toneMapping = T.NeutralToneMapping;
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = T.PCFShadowMap;
    renderer.setClearColor(0x000000, 0);
    const canvas = renderer.domElement;
    canvas.addEventListener('webglcontextlost', (e) => { e.preventDefault(); teardown(); showMsg('The 3D view stopped', 'The graphics context was lost. It rebuilds when you come back to this page.'); });

    const scene = new T.Scene();
    const camera = new T.PerspectiveCamera(34, 1, 0.01, 80);
    camera.up.set(0, 0, 1);
    const hemi = new T.HemisphereLight(0xffffff, 0xd9d2c6, 1.7); hemi.position.set(0, 0, 1);
    const key = new T.DirectionalLight(0xffffff, 2.1);
    key.castShadow = true; key.shadow.mapSize.set(2048, 2048); key.shadow.bias = -0.0004; key.shadow.normalBias = 0.003;
    const rim = new T.DirectionalLight(0xfff4e8, 0.6); rim.position.set(-4, -3, 2);
    scene.add(hemi, key, key.target, rim);

    const cache = makeCache(T, { edges: true });
    const terrain = new T.Group(); scene.add(terrain);
    const agentsG = new T.Group(); scene.add(agentsG);
    // trail of the first robot, just above the ground
    const trailGeo = new T.BufferGeometry();
    trailGeo.setAttribute('position', new T.BufferAttribute(new Float32Array(TRAIL_N * 3), 3));
    trailGeo.setDrawRange(0, 0);
    const trailMat = new T.LineBasicMaterial({ color: 0xff5b1f, transparent: true, opacity: 0.7 });
    const trail = new T.Line(trailGeo, trailMat); trail.frustumCulled = false;
    scene.add(trail);

    const controls = new OrbitControls(camera, canvas);
    controls.enableDamping = true; controls.dampingFactor = 0.12; controls.rotateSpeed = 0.8; controls.zoomSpeed = 0.9;
    controls.screenSpacePanning = true; controls.minDistance = 0.25; controls.maxDistance = 14; controls.maxPolarAngle = Math.PI * 0.49;
    controls.addEventListener('start', () => { if (S) S.interacted = true; });
    controls.addEventListener('change', () => { if (S) S.dirty = true; });
    host.append(canvas);
    canvas.addEventListener('dblclick', () => resetView());

    S = { T, renderer, scene, camera, controls, key, terrain, agentsG, cache, model, agents: [], trail, trailGeo, trailN: 0,
      disposables: [trailGeo, trailMat], terrainDisposables: [], dirty: true, interacted: false, size: [3, 2],
      heightAt: () => 0, standZ: 0, focus: new T.Vector3(0, 0, 0.15) };
    // the robot's own standing height at zero pose (used before any frame arrives)
    const probe = agent(0);
    probe.base.position.set(0, 0, 0); probe.base.updateMatrixWorld(true);
    S.standZ = Number.isFinite(lowestZ(probe.sampled)) ? -lowestZ(probe.sampled) : 0;
    probe.p.z = S.standZ; probe.base.position.z = S.standZ;
    buildTerrain(arena.scene?.terrain || { kind: 'flat' });
    lastSceneV = arena.sceneVersion; lastFrameV = -1;
    resize();
    resetView(true);
    applyTheme();
  }

  function agent(i) {
    if (S.agents[i]) return S.agents[i];
    const r = buildRobot(S.T, S.model, S.cache);
    const base = new S.T.Group();
    base.add(r.root);
    base.position.set(0, i * 0.5, S.standZ || 0);
    S.agentsG.add(base);
    const A = { base, joints: r.joints, sampled: r.sampled, p: new S.T.Vector3(0, i * 0.5, S.standZ || 0), q: new S.T.Quaternion(), tp: null, tq: null, tj: {} };
    S.agents[i] = A;
    return A;
  }

  // ---------------------------------------------------------------- terrain
  function buildTerrain(tr) {
    const T = S.T;
    for (const c of [...S.terrain.children]) S.terrain.remove(c);
    for (const d of S.terrainDisposables) d.dispose?.();
    S.terrainDisposables = [];
    const css = getComputedStyle(el);
    const groundCol = new T.Color(css.getPropertyValue('--arena-ground').trim() || '#E4DFD6');
    const rockCol = new T.Color(css.getPropertyValue('--arena-rock').trim() || '#B9B2A6');
    const size = Array.isArray(tr.size) && tr.size.length >= 2 ? [Number(tr.size[0]) || 3, Number(tr.size[1]) || 2] : [3, 2];
    S.size = size;
    const hf = tr.hfield;
    let heightAt = () => 0;
    const groundMat = new T.MeshStandardMaterial({ color: groundCol, roughness: 0.95, metalness: 0 });
    S.terrainDisposables.push(groundMat);
    if (hf && (hf.data || hf.heights) && hf.nrow > 1 && hf.ncol > 1) {
      const [rx, ry, zmax = 1, base = 0] = hf.size || [size[0], size[1], 1, 0];
      const off = hf.pos || [0, 0, 0];
      const nr = hf.nrow, nc = hf.ncol, src = hf.heights || hf.data, scale = hf.heights ? 1 : zmax;
      const g = new T.PlaneGeometry(2 * rx, 2 * ry, nc - 1, nr - 1);
      const pos = g.attributes.position;
      for (let i = 0; i < nr; i++) for (let j = 0; j < nc; j++) {
        const v = i * nc + j, row = nr - 1 - i;   // PlaneGeometry rows run from +y down; hfield row 0 is at -y
        pos.setZ(v, (Number(src[row * nc + j]) || 0) * scale);
      }
      g.translate(off[0], off[1], off[2]);
      g.computeVertexNormals();
      const m = new T.Mesh(g, groundMat); m.receiveShadow = true; S.terrain.add(m);
      S.terrainDisposables.push(g);
      heightAt = (x, y) => {
        const u = ((x - off[0]) + rx) / (2 * rx) * (nc - 1), w = ((y - off[1]) + ry) / (2 * ry) * (nr - 1);
        if (u < 0 || w < 0 || u > nc - 1 || w > nr - 1) return 0;
        const j = Math.min(nc - 2, Math.floor(u)), i = Math.min(nr - 2, Math.floor(w)), fu = u - j, fw = w - i;
        const z = (r, c) => (Number(src[r * nc + c]) || 0) * scale;
        return off[2] + (z(i, j) * (1 - fu) + z(i, j + 1) * fu) * (1 - fw) + (z(i + 1, j) * (1 - fu) + z(i + 1, j + 1) * fu) * fw;
      };
      // a flat apron around the height field so the edge doesn't float
      if (base > 0) { /* MuJoCo base thickness: not drawn */ }
    }
    // floor plane (under / around the height field)
    const fg = new T.PlaneGeometry(2 * size[0] + 4, 2 * size[1] + 4);
    const floor = new T.Mesh(fg, groundMat); floor.position.z = hf ? -0.0005 : 0; floor.receiveShadow = true;
    S.terrain.add(floor); S.terrainDisposables.push(fg);
    // arena boundary + 0.5 m grid
    const css2 = getComputedStyle(el);
    const gridCol = new T.Color(css2.getPropertyValue('--cad-grid').trim() || '#16140F');
    const P = [];
    const step = 0.5;
    for (let x = -size[0]; x <= size[0] + 1e-6; x += step) P.push(x, -size[1], 0, x, size[1], 0);
    for (let y = -size[1]; y <= size[1] + 1e-6; y += step) P.push(-size[0], y, 0, size[0], y, 0);
    const gg = new T.BufferGeometry(); gg.setAttribute('position', new T.Float32BufferAttribute(P, 3));
    if (hf) { const p = gg.attributes.position; for (let k = 0; k < p.count; k++) p.setZ(k, heightAt(p.getX(k), p.getY(k)) + 0.002); }
    const gm = new T.LineBasicMaterial({ color: gridCol, transparent: true, opacity: 0.12, depthWrite: false });
    const grid = new T.LineSegments(gg, gm); grid.position.z = 0.001; S.terrain.add(grid);
    S.terrainDisposables.push(gg, gm);
    // boxes: steps, rocks, ramps
    const boxes = Array.isArray(tr.boxes) ? tr.boxes : [];
    const rockMat = new T.MeshStandardMaterial({ color: rockCol, roughness: 0.9, metalness: 0 });
    S.terrainDisposables.push(rockMat);
    const boxList = [];
    for (const b of boxes) {
      const sz = b.size || [0.1, 0.1, 0.05];
      const g = new T.BoxGeometry(2 * sz[0], 2 * sz[1], 2 * sz[2]);
      let mat = rockMat;
      if (Array.isArray(b.rgba)) { mat = new T.MeshStandardMaterial({ roughness: 0.9, metalness: 0 }); mat.color.setRGB(b.rgba[0], b.rgba[1], b.rgba[2], T.SRGBColorSpace); S.terrainDisposables.push(mat); }
      const m = new T.Mesh(g, mat);
      m.position.set(...(b.pos || [0, 0, sz[2]]));
      if (Array.isArray(b.quat)) m.quaternion.set(b.quat[1], b.quat[2], b.quat[3], b.quat[0]);
      m.castShadow = true; m.receiveShadow = true;
      S.terrain.add(m); S.terrainDisposables.push(g);
      m.updateMatrixWorld(true);
      boxList.push({ inv: m.matrixWorld.clone().invert(), m: m.matrixWorld.clone(), sz });
    }
    // height of the terrain under (x, y): the height field, or the top of a box
    const v = new T.Vector3();
    S.heightAt = (x, y) => {
      let z = heightAt(x, y);
      for (const b of boxList) {
        v.set(x, y, 0).applyMatrix4(b.inv);
        if (Math.abs(v.x) <= b.sz[0] && Math.abs(v.y) <= b.sz[1]) { v.set(x, y, 0); const top = new T.Vector3(0, 0, b.sz[2]).applyMatrix4(b.m).z; z = Math.max(z, top); }
      }
      return z;
    };
    // shadows cover the arena
    const sc = S.key.shadow.camera, R = Math.max(size[0], size[1]) + 0.5;
    S.key.position.set(R * 0.6, R * 0.9, R * 1.6); S.key.target.position.set(0, 0, 0);
    sc.left = sc.bottom = -R; sc.right = sc.top = R; sc.near = 0.05; sc.far = R * 6; sc.updateProjectionMatrix();
    S.dirty = true;
  }

  // ---------------------------------------------------------------- camera
  function resetView(instant = false) {
    if (!S) return;
    const f = S.agents[0]?.base.position || new S.T.Vector3();
    S.controls.target.set(f.x, f.y, f.z + 0.12);
    const span = S.agents.length > 1 ? Math.min(4.5, 1.4 + S.agents.length * 0.3) : 0.9;
    S.camera.position.set(f.x - span * 0.9, f.y - span * 1.25, f.z + span * 0.8);
    S.camera.lookAt(S.controls.target);
    S.controls.update();
    S.interacted = false; S.dirty = true;
    if (!instant) S.dirty = true;
  }
  function setFollow(on) { follow = on; if (S) S.dirty = true; }

  // ---------------------------------------------------------------- per frame
  const lp = (dt, tau) => 1 - Math.exp(-dt / tau);
  function frame(now) {
    if (!S || !visible || document.hidden || !ws.active() || el.offsetParent === null) { lastT = 0; return; }
    const dt = lastT ? Math.min(0.1, (now - lastT) / 1000) : 0.016; lastT = now;
    if (arena.sceneVersion !== lastSceneV) { lastSceneV = arena.sceneVersion; buildTerrain(arena.scene?.terrain || { kind: 'flat' }); resetTrail(); }
    const f = arena.latest;
    if (f && arena.version !== lastFrameV) {
      lastFrameV = arena.version;
      const list = Array.isArray(f.agents) && f.agents.length ? f.agents : [{ bodies: f.bodies, joints: f.joints }];
      list.forEach((a, i) => {
        const A = agent(i);
        const b = a.bodies?.base || Object.values(a.bodies || {})[0];
        if (b?.p) A.tp = new S.T.Vector3(b.p[0], b.p[1], b.p[2]);
        if (b?.q) A.tq = new S.T.Quaternion(b.q[1], b.q[2], b.q[3], b.q[0]).normalize();
        A.tj = a.joints || {};
        A.base.visible = true;
      });
      for (let i = list.length; i < S.agents.length; i++) S.agents[i].base.visible = false;
      if (list.length !== S.lastN) { const first = S.lastN == null; S.lastN = list.length; if (!S.interacted || first) { S.agents.slice(0, list.length).forEach(A => { if (A.tp) { A.p.copy(A.tp); A.base.position.copy(A.p); } }); resetView(); } }
      if (S.agents[0]?.tp) pushTrail(S.agents[0].tp);
    }
    let moving = false;
    const k = lp(dt, 0.045);
    for (const A of S.agents) {
      if (!A.base.visible) continue;
      if (A.tp) {
        const d = A.p.distanceTo(A.tp);
        if (d > 0.6) A.p.copy(A.tp); else A.p.lerp(A.tp, k);
        if (d > 1e-4) moving = true;
      }
      if (A.tq) { if (A.q.angleTo(A.tq) > 1e-4) moving = true; A.q.slerp(A.tq, k); }
      A.base.position.copy(A.p); A.base.quaternion.copy(A.q);
      for (const q of A.joints.values()) {
        if (q.j.type === 'fixed' || q.j.mimic) continue;
        const t = A.tj[q.j.name];
        if (!Number.isFinite(t)) continue;
        // continuous joints may wrap: move the short way
        let d = t - q.value;
        if (q.j.type === 'continuous') d = Math.atan2(Math.sin(d), Math.cos(d));
        if (Math.abs(d) > 1e-4) { q.value += d * k; moving = true; }
      }
      poseJoints(A.joints);
    }
    if (follow && S.agents[0] && !S.interacted) {
      const p = S.agents[0].base.position, c = S.controls.target;
      const want = new S.T.Vector3(p.x, p.y, p.z + 0.12);
      const delta = want.sub(c).multiplyScalar(lp(dt, 0.25));
      if (delta.lengthSq() > 1e-10) { c.add(delta); S.camera.position.add(delta); moving = true; }
    } else if (follow && S.agents[0] && S.interacted) {
      // after an orbit the view keeps following, keeping the user's angle and distance
      const p = S.agents[0].base.position, c = S.controls.target;
      const delta = new S.T.Vector3(p.x, p.y, p.z + 0.12).sub(c).multiplyScalar(lp(dt, 0.25));
      if (delta.lengthSq() > 1e-10) { c.add(delta); S.camera.position.add(delta); moving = true; }
    }
    if (moving) S.dirty = true;
    if (S.controls.update(dt)) S.dirty = true;
    if (S.dirty) { S.dirty = false; S.renderer.render(S.scene, S.camera); }
  }

  function resetTrail() { if (!S) return; S.trailN = 0; S.trailGeo.setDrawRange(0, 0); }
  function pushTrail(p) {
    const a = S.trailGeo.attributes.position.array;
    if (S.trailN) {
      const i = (S.trailN - 1) * 3;
      const d = Math.hypot(p.x - a[i], p.y - a[i + 1]);
      if (d > 0.8) { S.trailN = 0; }         // a new episode starts somewhere else
      else if (d < 0.02) return;
    }
    if (S.trailN >= TRAIL_N) { a.copyWithin(0, 3); S.trailN--; }
    const i = S.trailN * 3;
    a[i] = p.x; a[i + 1] = p.y; a[i + 2] = S.heightAt(p.x, p.y) + 0.004;
    S.trailN++;
    S.trailGeo.attributes.position.needsUpdate = true;
    S.trailGeo.setDrawRange(0, S.trailN);
  }

  function resize() {
    if (!S) return;
    const w = host.clientWidth, hh = host.clientHeight;
    if (w < 2 || hh < 2) return;
    S.renderer.setSize(w, hh, false);
    S.camera.aspect = w / hh; S.camera.updateProjectionMatrix(); S.dirty = true;
  }
  function applyTheme() { if (S) { buildTerrain(arena.scene?.terrain || { kind: 'flat' }); } }

  function teardown() {
    gen++; building = null;
    if (!S) return;
    const s = S; S = null;
    s.controls.dispose();
    for (const d of [...s.disposables, ...s.terrainDisposables]) d.dispose?.();
    s.cache.dispose();
    s.renderer.dispose(); s.renderer.forceContextLoss?.(); s.renderer.domElement.remove();
    el.classList.remove('is-ready');
  }
  function ensure() {
    if (S || building || failed || !visible || !ws.active()) return;
    building = build().then(() => { building = null; if (S) { el.classList.add('is-ready'); msg.hidden = true; onReady?.(); } })
      .catch((e) => {
        building = null; failed = true; console.warn('Arena view:', e);
        showMsg(e.webgl ? '3D view needs WebGL' : 'The robot model didn\'t load', e.webgl ? 'This browser can\'t draw 3D here.' : `robots/${ws.id}/urdf: ${String(e.message || e).slice(0, 140)}`);
      });
  }

  const io = new IntersectionObserver(([en]) => { visible = !!en?.isIntersecting; if (visible) { ensure(); if (S) S.dirty = true; } }, { threshold: 0.01 });
  io.observe(el);
  const ro = new ResizeObserver(() => resize()); ro.observe(host);
  const offFrame = onFrame(frame);
  const offTheme = store.on('theme', () => setTimeout(applyTheme, 0));
  const offRobot = store.on('robotId', (rid) => { if (rid !== ws.id) teardown(); else { failed = false; ensure(); } });
  host.addEventListener('keydown', (e) => {
    if (!S) return;
    if (e.key === 'r' || e.key === 'R' || e.key === 'Home') { resetView(); e.preventDefault(); }
    if (e.key === 'f' || e.key === 'F') { setFollow(!follow); e.preventDefault(); }
  });

  return {
    el, resetView: () => resetView(), setFollow, get follow() { return follow; },
    status: () => (S ? 'ready' : failed ? 'failed' : 'loading'),
    destroy() { teardown(); io.disconnect(); ro.disconnect(); offFrame(); offTheme(); offRobot(); },
  };
}
