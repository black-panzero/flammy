// three.js scene pieces shared by the Overview / Live CAD view and the Training arena: the vendored
// three.js loader, STL normal / sample preparation (cached per mesh), and the robot object built from a
// parsed URDF (loadRobotModel): link groups, joint frames you can pose by name, ground-contact samples.
//
//   buildRobot(T, model, cache?) -> {root, links, joints: Map(name -> J), sampled: [{mesh, samples}]}
//     J = {j (URDF joint), frame, motion, axis, value, wheel: null}
//     `cache` = makeCache(T) shares materials / geometry between several robots in one renderer (the
//     arena's population); dispose it with cache.dispose().
//   poseJoints(joints)            mimic joints follow their master, then every motion group is set from J.value
//   lowestZ(sampled)              world z of the lowest sampled vertex (call after updateMatrixWorld)

let threeP = null;
export const loadThree = () => threeP ||= Promise.all([
  import('../../vendor/three/three.module.min.js'),
  import('../../vendor/three/OrbitControls.js'),
]).then(([T, O]) => ({ T, OrbitControls: O.OrbitControls })).catch((e) => { threeP = null; throw e; });

const D2R = Math.PI / 180;

// ---------------------------------------------------------------- geometry helpers (CPU, cached per URL)
const prep = new Map();   // positions array -> {normals, samples, edges}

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
export function samplePoints(pos, max = 360) {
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

/** Prepare every mesh of `model` ahead of the first build (normals, ground samples, edge lines), one mesh
 *  per task so the page stays responsive. Results are cached per mesh; makeCache().geom() reuses them. */
export async function warmModel(T, model) {
  for (const pos of model.meshes.values()) {
    if (!pos || !pos.length) continue;
    const p = prepared(pos);
    if (!p.edges) {
      const g = new T.BufferGeometry();
      g.setAttribute('position', new T.BufferAttribute(pos, 3));
      const e = new T.EdgesGeometry(g, 28);
      p.edges = e.attributes.position.array;
      e.dispose(); g.dispose();
      await new Promise(r => setTimeout(r, 0));
    }
  }
}

// ---------------------------------------------------------------- GPU resources shared by robots in one renderer
export function makeCache(T, { edges = true } = {}) {
  const mats = new Map(), geoms = new Map(), disposables = [];
  const edgeMat = edges ? new T.LineBasicMaterial({ color: 0x16140f, transparent: true, opacity: 0.16, depthWrite: false }) : null;
  if (edgeMat) disposables.push(edgeMat);
  return {
    T, edgeMat, disposables,
    mat(rgba) {
      const c = rgba || [0.725, 0.702, 0.659, 1];
      const k = c.join(',');
      if (!mats.has(k)) {
        const luma = 0.2126 * c[0] + 0.7152 * c[1] + 0.0722 * c[2];
        const m = new T.MeshStandardMaterial({ roughness: luma < 0.25 ? 0.86 : 0.6, metalness: 0, transparent: c[3] < 1, opacity: c[3] });
        m.color.setRGB(c[0], c[1], c[2], T.SRGBColorSpace);
        mats.set(k, m); disposables.push(m);
      }
      return mats.get(k);
    },
    geom(url, pos) {
      if (geoms.has(url)) return geoms.get(url);
      if (!pos || !pos.length) { geoms.set(url, null); return null; }
      const p = prepared(pos);
      const g = new T.BufferGeometry();
      g.setAttribute('position', new T.BufferAttribute(pos, 3));
      g.setAttribute('normal', new T.BufferAttribute(p.normals, 3));
      g.computeBoundingBox(); g.computeBoundingSphere();
      let eg = null;
      if (edgeMat) {
        if (!p.edges) { const e = new T.EdgesGeometry(g, 28); p.edges = e.attributes.position.array; e.dispose(); }
        eg = new T.BufferGeometry();
        eg.setAttribute('position', new T.BufferAttribute(p.edges, 3));
        disposables.push(eg);
      }
      const rec = { g, eg, samples: p.samples };
      geoms.set(url, rec); disposables.push(g);
      return rec;
    },
    prim(geo) {
      const key = JSON.stringify(geo);
      if (geoms.has(key)) return geoms.get(key);
      let g = null;
      if (geo.type === 'box') g = new T.BoxGeometry(...geo.size);
      else if (geo.type === 'cylinder') { g = new T.CylinderGeometry(geo.radius, geo.radius, geo.length, 40); g.rotateX(Math.PI / 2); }
      else if (geo.type === 'sphere') g = new T.SphereGeometry(geo.radius, 24, 16);
      const rec = g ? { g, eg: null, samples: samplePoints(g.attributes.position.array, 80) } : null;
      if (g) disposables.push(g);
      geoms.set(key, rec);
      return rec;
    },
    dispose() { for (const d of disposables) d.dispose?.(); disposables.length = 0; mats.clear(); geoms.clear(); },
  };
}

const setOrigin = (obj, o) => { obj.position.set(...o.xyz); obj.rotation.set(o.rpy[0], o.rpy[1], o.rpy[2], 'ZYX'); };

/** The URDF link tree as three.js groups. Every joint is frame (origin) > motion (posed) > child link. */
export function buildRobot(T, model, cache) {
  const links = {}, sampled = [];
  for (const [name, L] of Object.entries(model.urdf.links)) {
    const g = new T.Group(); g.name = name; links[name] = g;
    for (const v of L.visuals) {
      const rec = v.geometry.type === 'mesh' ? (v.geometry.url ? cache.geom(v.geometry.url, model.meshes.get(v.geometry.url)) : null) : cache.prim(v.geometry);
      if (!rec) continue;
      const mesh = new T.Mesh(rec.g, cache.mat(v.rgba));
      setOrigin(mesh, v);
      if (v.geometry.scale) mesh.scale.set(...v.geometry.scale);
      mesh.castShadow = true; mesh.receiveShadow = true;
      if (rec.eg && cache.edgeMat) { const ln = new T.LineSegments(rec.eg, cache.edgeMat); ln.raycast = () => {}; mesh.add(ln); }
      g.add(mesh);
      sampled.push({ mesh, samples: rec.samples });
    }
  }
  const joints = new Map();
  for (const j of model.urdf.joints) {
    const parent = links[j.parent], child = links[j.child];
    if (!parent || !child) continue;
    const frame = new T.Group(); setOrigin(frame, j);
    const motion = new T.Group();
    frame.add(motion); motion.add(child); parent.add(frame);
    joints.set(j.name, { j, frame, motion, axis: new T.Vector3(...j.axis), value: 0, target: 0, wheel: null });
  }
  return { root: links[model.urdf.root], links, joints, sampled };
}

/** Mimic joints follow their master; then every joint's motion group takes its value. */
export function poseJoints(joints) {
  for (const q of joints.values()) {
    if (!q.j.mimic) continue;
    const m = joints.get(q.j.mimic.joint);
    q.value = m ? m.value * (Number.isFinite(q.j.mimic.multiplier) ? q.j.mimic.multiplier : 1) + (Number.isFinite(q.j.mimic.offset) ? q.j.mimic.offset : 0) : 0;
  }
  for (const q of joints.values()) {
    if (q.j.type === 'revolute' || q.j.type === 'continuous') q.motion.quaternion.setFromAxisAngle(q.axis, q.value);
    else if (q.j.type === 'prismatic') q.motion.position.copy(q.axis).multiplyScalar(q.value);
  }
}

/** World z of the lowest sampled vertex (matrixWorld must be current). */
export function lowestZ(sampled) {
  let min = Infinity;
  for (const { mesh, samples } of sampled) {
    const m = mesh.matrixWorld.elements;
    for (let i = 0; i < samples.length; i += 3) {
      const wz = m[2] * samples[i] + m[6] * samples[i + 1] + m[10] * samples[i + 2] + m[14];
      if (wz < min) min = wz;
    }
  }
  return min;
}
