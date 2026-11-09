// URDF + STL loading for the Overview's CAD view. No three.js in here: plain data that the viewer
// turns into scene objects, so it stays testable and the parse is shared by every robot.
//
//   parseURDF(text)  -> {name, materials, links: {name: {visuals: [...], collisions: [...]}},
//                        joints: [{name, type, parent, child, xyz, rpy, axis, limit, mimic}], root}
//   parseSTL(buffer) -> Float32Array of triangle positions (x,y,z per vertex, 9 floats per triangle)
//   meshUrl(filename, urdfUrl, robotId) -> where Studio serves that mesh (/robots/<id>/meshes/<file>)
//   loadRobotModel(desc) -> {urdf, meshes: Map(url -> Float32Array)}, cached per URL

const num3 = (s, d = [0, 0, 0]) => {
  if (s == null) return d.slice();
  const v = String(s).trim().split(/\s+/).map(Number);
  return v.length === 3 && v.every(Number.isFinite) ? v : d.slice();
};
const kids = (el, tag) => Array.from(el.children).filter(c => c.tagName === tag);
const kid = (el, tag) => kids(el, tag)[0] || null;

function origin(el) {
  const o = el && kid(el, 'origin');
  return { xyz: num3(o?.getAttribute('xyz')), rpy: num3(o?.getAttribute('rpy')) };
}

function color(el) {
  const c = el && kid(el, 'color');
  const v = c ? String(c.getAttribute('rgba') || '').trim().split(/\s+/).map(Number) : null;
  return v && v.length >= 3 && v.slice(0, 3).every(Number.isFinite) ? [v[0], v[1], v[2], Number.isFinite(v[3]) ? v[3] : 1] : null;
}

function geometry(el) {
  const g = el && kid(el, 'geometry');
  if (!g) return null;
  const m = kid(g, 'mesh'), b = kid(g, 'box'), c = kid(g, 'cylinder'), s = kid(g, 'sphere');
  if (m) return { type: 'mesh', filename: m.getAttribute('filename') || '', scale: num3(m.getAttribute('scale'), [1, 1, 1]) };
  if (b) return { type: 'box', size: num3(b.getAttribute('size'), [0.01, 0.01, 0.01]) };
  if (c) return { type: 'cylinder', radius: Number(c.getAttribute('radius')) || 0, length: Number(c.getAttribute('length')) || 0 };
  if (s) return { type: 'sphere', radius: Number(s.getAttribute('radius')) || 0 };
  return null;
}

export function parseURDF(text) {
  const doc = new DOMParser().parseFromString(text, 'application/xml');
  const robot = doc.documentElement;
  if (!robot || robot.tagName !== 'robot' || doc.getElementsByTagName('parsererror').length) throw new Error('not a URDF document');
  const materials = {};
  for (const m of kids(robot, 'material')) { const c = color(m); if (c) materials[m.getAttribute('name')] = c; }
  const links = {};
  for (const l of kids(robot, 'link')) {
    const part = (tag) => kids(l, tag).map(v => {
      const mat = kid(v, 'material');
      const rgba = mat ? (color(mat) || materials[mat.getAttribute('name')] || null) : null;
      if (mat && color(mat) && mat.getAttribute('name') && !materials[mat.getAttribute('name')]) materials[mat.getAttribute('name')] = color(mat);
      return { ...origin(v), geometry: geometry(v), material: mat?.getAttribute('name') || null, rgba };
    }).filter(v => v.geometry);
    links[l.getAttribute('name')] = { name: l.getAttribute('name'), visuals: part('visual'), collisions: part('collision') };
  }
  const joints = kids(robot, 'joint').map(j => {
    const lim = kid(j, 'limit'), mim = kid(j, 'mimic'), ax = kid(j, 'axis');
    const axis = num3(ax?.getAttribute('xyz'), [1, 0, 0]);
    const n = Math.hypot(...axis) || 1;
    return {
      name: j.getAttribute('name'), type: j.getAttribute('type') || 'fixed',
      parent: kid(j, 'parent')?.getAttribute('link'), child: kid(j, 'child')?.getAttribute('link'),
      ...origin(j), axis: axis.map(a => a / n),
      limit: lim ? { lower: Number(lim.getAttribute('lower')), upper: Number(lim.getAttribute('upper')) } : null,
      mimic: mim ? { joint: mim.getAttribute('joint'), multiplier: Number(mim.getAttribute('multiplier') ?? 1), offset: Number(mim.getAttribute('offset') ?? 0) } : null,
    };
  }).filter(j => j.parent && j.child && links[j.child]);
  const children = new Set(joints.map(j => j.child));
  const root = Object.keys(links).find(n => !children.has(n)) || Object.keys(links)[0];
  return { name: robot.getAttribute('name') || '', materials, links, joints, root };
}

/** Binary or ASCII STL -> non-indexed triangle positions. */
export function parseSTL(buf) {
  const dv = new DataView(buf);
  if (buf.byteLength >= 84) {
    const n = dv.getUint32(80, true);
    if (84 + n * 50 === buf.byteLength) {
      const out = new Float32Array(n * 9);
      for (let i = 0, o = 84; i < n; i++, o += 50) {
        for (let k = 0; k < 9; k++) out[i * 9 + k] = dv.getFloat32(o + 12 + k * 4, true);
      }
      return out;
    }
  }
  const text = new TextDecoder().decode(buf);
  if (!/^\s*solid/.test(text)) throw new Error('unknown STL format');
  const v = [];
  const re = /vertex\s+([-+\d.eE]+)\s+([-+\d.eE]+)\s+([-+\d.eE]+)/g;
  let m;
  while ((m = re.exec(text))) v.push(+m[1], +m[2], +m[3]);
  return new Float32Array(v.slice(0, v.length - (v.length % 9)));
}

/** Where Studio serves a URDF mesh. package://<pkg>/<path> is package-relative; plain paths resolve
 *  against the URDF's own URL; anything else falls back to meshes/<basename>. */
export function meshUrl(filename, urdfUrl, robotId) {
  const f = String(filename || '');
  const pkg = f.match(/^package:\/\/[^/]+\/(.+)$/);
  if (pkg) return `/robots/${robotId}/${pkg[1]}`;
  if (/^(file|https?):/i.test(f) || f.startsWith('/')) return `/robots/${robotId}/meshes/${f.split('/').pop()}`;
  const base = new URL(urdfUrl, 'http://x');
  const u = new URL(f, base);
  return u.pathname;
}

// The Studio UI is normally served by Studio (/robots/... is a route); when the repo itself is served,
// /robots/... lives two folders up from studio/web/. Try both, like the instrument plugins do.
async function fetchFirst(url, kind) {
  const tries = [url];
  if (url.startsWith('/robots/')) tries.push(new URL('../..' + url, document.baseURI).href);
  let err;
  for (const u of tries) {
    try {
      const r = await fetch(u);
      if (r.ok) return kind === 'text' ? await r.text() : await r.arrayBuffer();
      err = new Error(`${r.status} for ${url}`);
    } catch (e) { err = e; }
  }
  throw err;
}

const cache = new Map();   // url -> Promise (URDF text or STL positions); kept across workspace switches
const cached = (key, fn) => {
  if (!cache.has(key)) { const p = fn(); cache.set(key, p); p.catch(() => cache.delete(key)); }
  return cache.get(key);
};

export async function loadRobotModel(desc) {
  const id = desc?.id;
  const urdfUrl = desc?.hardware?.urdf_url ?? (id ? `/robots/${id}/urdf/${id}.urdf` : null);
  if (!urdfUrl) throw new Error('no URDF for this robot');
  const urdf = parseURDF(await cached(urdfUrl, () => fetchFirst(urdfUrl, 'text')));
  const urls = new Set();
  for (const l of Object.values(urdf.links)) for (const v of l.visuals) {
    if (v.geometry.type === 'mesh') { v.geometry.url = meshUrl(v.geometry.filename, urdfUrl, id); urls.add(v.geometry.url); }
  }
  const meshes = new Map();
  await Promise.all([...urls].map(async (u) => {
    try { meshes.set(u, await cached(u, async () => parseSTL(await fetchFirst(u, 'bin')))); }
    catch (e) { console.warn('CAD view: mesh failed', u, e); }   // a missing mesh drops one part, not the model
  }));
  return { urdf, urdfUrl, meshes };
}
