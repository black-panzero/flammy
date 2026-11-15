"""Product renders of Rover 6 from the FreeCAD part meshes (build/parts/*.stl, link frames).

Same pure-numpy software rasterizer as the 16-wheel rover's render.py (z-buffer, smooth normals with crease split,
key-light shadow map with PCF, fill/rim light, warm seamless backdrop, silhouette lines), composing the 15 links
from a pose: the zero pose from rover6_geometry.tree(), or a MuJoCo pose from Rover6Sim (`step` climbs the 80 mm
step, `rocks` drives the rock lane, `spin` parks the corners at the turn-in-place angles, `bow` plays a move).

    freecadcmd robots/rover6/cad/build_rover6.py   # first: writes build/parts/*.stl (scratch)
    python3 robots/rover6/cad/render.py            # all views -> cad/renders/rover6_*.png (+ ~/Pictures/Screenshots/Rover 6)
    python3 robots/rover6/cad/render.py step       # one view
"""
import json
import os
import shutil
import struct
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.image as mpimg

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, "..", "..", ".."))
BUILD = os.environ.get("ROVER6_BUILD", os.path.join(HERE, "build"))
OUT = os.path.join(HERE, "renders")
SHOTS = os.path.expanduser("~/Pictures/Screenshots/Rover 6")
W, H, SS = 1400, 1050, 2
sys.path.insert(0, HERE)
import rover6_geometry as G  # noqa: E402

def read_stl(fn):
    with open(fn, "rb") as f:
        data = f.read()
    n = int(np.frombuffer(data[80:84], np.uint32)[0])
    rec = np.frombuffer(data[84:84 + 50 * n], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    return rec["v"].astype(np.float64)


def srgb2lin(c):
    c = np.asarray(c, float)
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


def lin2srgb(c):
    c = np.clip(c, 0, 1)
    return np.where(c <= 0.0031308, 12.92 * c, 1.055 * c ** (1 / 2.4) - 0.055)


def hexcol(h):
    h = h.lstrip("#")
    return srgb2lin([int(h[i:i + 2], 16) / 255 for i in (0, 2, 4)])


def vertex_normals(tris, crease_deg=38.0):
    fn = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    fnu = fn / (np.linalg.norm(fn, axis=1, keepdims=True) + 1e-12)
    v = tris.reshape(-1, 3)
    key = np.round(v / 0.01).astype(np.int64)
    _, inv = np.unique(key, axis=0, return_inverse=True)
    inv = inv.reshape(-1)
    acc = np.zeros((inv.max() + 1, 3))
    np.add.at(acc, inv, np.repeat(fn, 3, axis=0))
    vn = acc[inv]
    vn /= np.linalg.norm(vn, axis=1, keepdims=True) + 1e-12
    fr = np.repeat(fnu, 3, axis=0)
    bad = (vn * fr).sum(1) < np.cos(np.radians(crease_deg))
    vn[bad] = fr[bad]
    return vn.reshape(-1, 3, 3), fnu


def look_at(eye, target, up=(0, 0, 1)):
    eye, target, up = map(lambda a: np.asarray(a, float), (eye, target, up))
    f = target - eye; f /= np.linalg.norm(f)
    r = np.cross(f, up); r /= np.linalg.norm(r)
    u = np.cross(r, f)
    return np.stack([r, u, -f]), eye


def raster(P2, Z, w, h, want_bary=True):
    depth = np.full((h, w), np.inf)
    fid = np.full((h, w), -1, np.int32)
    bary = np.zeros((h, w, 2), np.float32) if want_bary else None
    x0 = np.clip(np.floor(P2[:, :, 0].min(1)), 0, w - 1).astype(int)
    x1 = np.clip(np.ceil(P2[:, :, 0].max(1)), 0, w - 1).astype(int)
    y0 = np.clip(np.floor(P2[:, :, 1].min(1)), 0, h - 1).astype(int)
    y1 = np.clip(np.ceil(P2[:, :, 1].max(1)), 0, h - 1).astype(int)
    for i in np.nonzero((x1 >= x0) & (y1 >= y0) & np.isfinite(Z).all(1))[0]:
        (ax, ay), (bx, by), (cx, cy) = P2[i]
        den = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy)
        if abs(den) < 1e-12:
            continue
        X, Y = np.meshgrid(np.arange(x0[i], x1[i] + 1) + 0.5, np.arange(y0[i], y1[i] + 1) + 0.5)
        l0 = ((by - cy) * (X - cx) + (cx - bx) * (Y - cy)) / den
        l1 = ((cy - ay) * (X - cx) + (ax - cx) * (Y - cy)) / den
        l2 = 1 - l0 - l1
        m = (l0 >= -1e-6) & (l1 >= -1e-6) & (l2 >= -1e-6)
        if not m.any():
            continue
        z = l0 * Z[i, 0] + l1 * Z[i, 1] + l2 * Z[i, 2]
        sl = (slice(y0[i], y1[i] + 1), slice(x0[i], x1[i] + 1))
        dz = depth[sl]
        m &= z < dz
        if not m.any():
            continue
        dz[m] = z[m]
        fid[sl][m] = i
        if want_bary:
            bb = bary[sl]
            bb[..., 0][m] = l0[m]; bb[..., 1][m] = l1[m]
    return depth, fid, bary


# ----------------------------------------------------------------------------------- scene
SPEC = ("screen", "metal", "bearing", "bolt", "shaft", "tt_can", "tt_bolts", "iphone", "cam_bump", "lenses", "headlight", "horn",
        "standoffs", "module", "servo_case")


def zero_pose():
    """{link: (R 3x3, t mm)} at zero joint angles, world frame with the ground at z = 0."""
    z0 = G.P["hip_h"]
    return {n["name"]: (np.eye(3), np.array(n["abs"], float) + [0, 0, z0]) for n in G.tree()}


def load_robot(pose, hide=(), only=None):
    """hide: part-name prefixes to leave out (detail views look inside the tub); only: keep just the links whose
    name starts with one of these."""
    man = json.load(open(os.path.join(BUILD, "parts.json")))
    cache = {}
    T, Cc, Sp = [], [], []
    for n in G.tree():
        var = "base_link" if n["kind"] == "base" else f"{n['kind']}_{'left' if n['side'] > 0 else 'right'}"
        if only and not n["name"].startswith(tuple(only)):
            continue
        R, t = pose[n["name"]]
        for p in man["variants"][var]:
            if p["name"].startswith(tuple(hide)):
                continue
            if p["file"] not in cache:
                cache[p["file"]] = read_stl(os.path.join(BUILD, "parts", p["file"]))
            tr = cache[p["file"]] @ R.T + t
            T.append(tr)
            Cc.append(np.repeat(hexcol(p["color"])[None], len(tr), 0))
            Sp.append(np.full(len(tr), 0.55 if any(k in p["name"] for k in SPEC) else 0.16))
    return np.concatenate(T), np.concatenate(Cc), np.concatenate(Sp)


def _terrain_tris(m, name, off, half=900.0):
    """Triangles (mm, robot-centred) of the terrain geoms near the rover: the heightfield, boxes and capsules."""
    import mujoco
    tris = []
    if name == "rough":
        hf = m.hfield("rough"); gid = m.geom("rough").id
        nr, nc = int(m.hfield_nrow[hf.id]), int(m.hfield_ncol[hf.id])
        sx, sy, sz, _ = m.hfield_size[hf.id]
        hd = m.hfield_data[m.hfield_adr[hf.id]:m.hfield_adr[hf.id] + nr * nc].reshape(nr, nc)
        gp = m.geom_pos[gid]
        xs = (gp[0] + np.linspace(-sx, sx, nc)) * 1000 - off[0]
        ys = (gp[1] + np.linspace(-sy, sy, nr)) * 1000 - off[1]
        Z = hd * sz * 1000
        for r in range(nr - 1):
            for c in range(nc - 1):
                if abs(xs[c]) > half or abs(ys[r]) > half:
                    continue
                a = (xs[c], ys[r], Z[r, c]); b = (xs[c + 1], ys[r], Z[r, c + 1])
                cc = (xs[c + 1], ys[r + 1], Z[r + 1, c + 1]); d = (xs[c], ys[r + 1], Z[r + 1, c])
                tris += [[a, b, cc], [a, cc, d]]
        return np.array(tris, float)
    d = mujoco.MjData(m); mujoco.mj_forward(m, d)
    for g in range(m.ngeom):
        gt = int(m.geom_type[g])
        if m.geom_bodyid[g] != 0 or gt not in (int(mujoco.mjtGeom.mjGEOM_BOX), int(mujoco.mjtGeom.mjGEOM_CAPSULE)):
            continue
        p = d.geom_xpos[g] * 1000 - off; Rg = d.geom_xmat[g].reshape(3, 3); sz = m.geom_size[g] * 1000
        if abs(p[1]) > half + 600 or abs(p[0]) > half + 1200:
            continue
        if gt == int(mujoco.mjtGeom.mjGEOM_BOX):
            hx, hy, hz = sz
            pc = np.array([[sx_ * hx, sy_ * hy, sz_ * hz] for sx_ in (-1, 1) for sy_ in (-1, 1) for sz_ in (-1, 1)])
            v = pc @ Rg.T + p
            if m.geom_size[g][0] * 1000 > half:                   # long lane boxes: clip in x and y around the rover
                v[:, 0] = np.clip(v[:, 0], -half - 400, half + 400); v[:, 1] = np.clip(v[:, 1], -half - 400, half + 400)
            faces = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
            for f in faces:
                tris += [[v[f[0]], v[f[1]], v[f[2]]], [v[f[0]], v[f[2]], v[f[3]]]]
        else:
            r, hl = sz[0], sz[1]
            ax = Rg[:, 2]
            a, b = p - ax * hl, p + ax * hl
            tt = tube(a, b, r, 14)
            tris += list(tt)
            for c in (a, b):                                       # crude end caps
                for k in range(14):
                    u = np.cross(ax, [0, 0, 1.0]); u /= np.linalg.norm(u) + 1e-9; w_ = np.cross(ax, u)
                    a1, a2 = 2 * np.pi * k / 14, 2 * np.pi * (k + 1) / 14
                    tris.append([c, c + r * (np.cos(a1) * u + np.sin(a1) * w_), c + r * (np.cos(a2) * u + np.sin(a2) * w_)])
    return np.array(tris, float) if tris else np.zeros((0, 3, 3))


def tube(a, b, r, n=10):
    a, b = np.asarray(a, float), np.asarray(b, float)
    d = b - a; d /= np.linalg.norm(d) + 1e-12
    u = np.cross(d, [0, 0, 1.0] if abs(d[2]) < 0.9 else [1.0, 0, 0]); u /= np.linalg.norm(u)
    v = np.cross(d, u)
    ang = np.linspace(0, 2 * np.pi, n + 1)
    ring = np.cos(ang)[:, None] * u + np.sin(ang)[:, None] * v
    out = []
    for i in range(n):
        p0, p1 = ring[i] * r, ring[i + 1] * r
        out += [[a + p0, b + p0, b + p1], [a + p0, b + p1, a + p1]]
    return np.array(out)


def sim_pose(kind):
    """Drive / pose Rover6Sim; return (pose dict in mm, terrain triangles)."""
    sys.path.insert(0, os.path.join(REPO, "studio"))
    sys.path.insert(0, os.path.join(os.path.dirname(HERE), "sim"))
    from rover6_sim import Rover6Sim
    from perceptx_studio import protocol as Pr
    s = Rover6Sim()
    terrain = {"step": "step", "rocks": "rocks", "rough": "rough"}.get(kind, "flat")
    s.set_terrain(terrain)
    s.start_driving()
    best = None
    if kind == "step":                       # front wheels up on the step, bogies tilted, body levelled
        for i in range(int(12.0 / 0.01)):
            s.handle(Pr.DRIVE, Pr.drive(200, 0, 300), Pr.SRC_STUDIO); s.step(0.01)
            q = np.degrees(s.joints())
            if q[2] > 18 and s.d.xpos[s._bid][2] > 0.14:
                best = (s.d.xpos.copy(), s.d.xmat.copy()); break
    elif kind in ("rocks", "rough"):
        bs = -1
        for i in range(int(14.0 / 0.01)):
            s.handle(Pr.DRIVE, Pr.drive(220, 0, 300), Pr.SRC_STUDIO); s.step(0.01)
            x = s.d.xpos[s._bid][0]
            if 0.8 < x < 3.0 and i % 5 == 0:
                q = np.abs(s.joints())
                sc = q[:4].sum()
                if sc > bs and s.wheel_contacts().mean() > 0.6:
                    bs, best = sc, (s.d.xpos.copy(), s.d.xmat.copy())
    elif kind == "spin":                     # corners at the turn-in-place angles
        for i in range(int(1.2 / 0.01)):
            s.handle(Pr.DRIVE, Pr.drive(0, 300, 300), Pr.SRC_STUDIO); s.step(0.01)
        best = (s.d.xpos.copy(), s.d.xmat.copy())
    elif kind == "bow":                      # the bow move: nose dipped with the hips
        s.step(0.3)
        s.handle(Pr.SKILL, struct.pack("<BBh", 35, 1, 0), Pr.SRC_STUDIO)
        for i in range(int(1.6 / 0.01)):
            s.sup.last_rx[Pr.SRC_STUDIO] = s._now_ms(); s.step(0.01)
        best = (s.d.xpos.copy(), s.d.xmat.copy())
    xpos, xmat = best
    m = s.m
    base = xpos[m.body("base_link").id] * 1000.0
    off = np.array([base[0], base[1], 0.0])
    pose = {n["name"]: (xmat[m.body(n["name"]).id].reshape(3, 3), xpos[m.body(n["name"]).id] * 1000.0 - off)
            for n in G.tree()}
    print(kind, "pose: joints (deg)", np.round(np.degrees(s.joints()), 1))
    return pose, (_terrain_tris(m, terrain, off) if terrain != "flat" else np.zeros((0, 3, 3)))


def render(view, fname):
    if view.get("sim"):
        pose, terr = sim_pose(view["sim"])
    else:
        pose, terr = zero_pose(), np.zeros((0, 3, 3))
    tris, cols, spec = load_robot(pose, view.get("hide", ()), view.get("only"))
    if len(terr):
        k = len(terr)
        hz = terr[:, :, 2].mean(1)
        base_c = hexcol("#C9A27F")[None] * (0.86 + 0.28 * np.clip(hz / 60.0, 0, 1))[:, None]
        tris = np.concatenate([tris, terr]); cols = np.concatenate([cols, base_c]); spec = np.concatenate([spec, np.zeros(k)])
    lo, hi = tris[:len(tris) - len(terr)].reshape(-1, 3).min(0), tris[:len(tris) - len(terr)].reshape(-1, 3).max(0)
    ctr = (lo + hi) / 2
    g = np.linspace(-2500, 2500, 41)
    fl = []
    for i in range(40):
        for j in range(40):
            a, b, c, d = (g[i], g[j]), (g[i + 1], g[j]), (g[i + 1], g[j + 1]), (g[i], g[j + 1])
            fl += [[a, b, c], [a, c, d]]
    fl = np.concatenate([np.array(fl) + ctr[None, None, :2], np.full((len(fl), 3, 1), -0.3)], axis=2)
    floor_col = hexcol("#ECE8E1")
    allt = np.concatenate([tris, fl]); allc = np.concatenate([cols, np.repeat(floor_col[None], len(fl), 0)])
    alls = np.concatenate([spec, np.zeros(len(fl))])
    nf = len(tris)
    vn, _ = vertex_normals(allt)
    vn[nf:] = [0, 0, 1]

    az, el, dist, fov = view["az"], view["el"], view["dist"], view.get("fov", 24.0)
    tgt = np.array(view.get("target", [ctr[0], ctr[1], ctr[2] + view.get("zoff", -20)]))
    eye = tgt + dist * np.array([np.cos(np.radians(el)) * np.cos(np.radians(az)),
                                 np.cos(np.radians(el)) * np.sin(np.radians(az)), np.sin(np.radians(el))])
    R, e = look_at(eye, tgt)
    w, h = W * SS, H * SS
    fpx = 0.5 * h / np.tan(np.radians(fov) / 2)
    cam = (allt.reshape(-1, 3) - e) @ R.T
    zc = -cam[:, 2]
    zc_safe = np.where(zc > 1, zc, np.nan)
    px = np.stack([w / 2 + fpx * cam[:, 0] / zc_safe, h / 2 - fpx * cam[:, 1] / zc_safe], 1).reshape(-1, 3, 2)
    depth, fid, bary = raster(px, zc_safe.reshape(-1, 3), w, h)

    la = np.radians(az + view.get("light_az", 55.0)); le = np.radians(view.get("light_el", 52.0))
    Ldir = np.array([np.cos(le) * np.cos(la), np.cos(le) * np.sin(la), np.sin(le)])
    RL, _ = look_at(Ldir * 1000 + ctr, ctr, up=(1, 0, 0) if abs(Ldir[2]) > 0.99 else (0, 0, 1))
    lc = (tris.reshape(-1, 3) - ctr) @ RL.T
    S = 3072; ext = np.abs(lc[:, :2]).max() * 1.05 + 10
    sc = S / (2 * ext)
    lpx = np.stack([S / 2 + lc[:, 0] * sc, S / 2 - lc[:, 1] * sc], 1).reshape(-1, 3, 2)
    sdepth, _, _ = raster(lpx, (-lc[:, 2]).reshape(-1, 3), S, S, want_bary=False)

    hit = fid >= 0
    fi = fid[hit]; b0 = bary[..., 0][hit]; b1 = bary[..., 1][hit]; b2 = 1 - b0 - b1
    zt = zc.reshape(-1, 3)[fi]
    w0, w1, w2 = b0 / zt[:, 0], b1 / zt[:, 1], b2 / zt[:, 2]
    ws = w0 + w1 + w2
    b0, b1, b2 = w0 / ws, w1 / ws, w2 / ws
    n = vn[fi, 0] * b0[:, None] + vn[fi, 1] * b1[:, None] + vn[fi, 2] * b2[:, None]
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    pw = allt[fi, 0] * b0[:, None] + allt[fi, 1] * b1[:, None] + allt[fi, 2] * b2[:, None]
    vdir = e - pw; vdir /= np.linalg.norm(vdir, axis=1, keepdims=True)
    flip = (n * vdir).sum(1) < 0
    n[flip] *= -1
    base = allc[fi]
    q = (pw - ctr) @ RL.T
    sx = S / 2 + q[:, 0] * sc; sy = S / 2 - q[:, 1] * sc; sz = -q[:, 2]
    lit = np.zeros(len(fi)); k = 0
    for dx in (-1.5, 0, 1.5):
        for dy in (-1.5, 0, 1.5):
            ix = np.clip((sx + dx).astype(int), 0, S - 1); iy = np.clip((sy + dy).astype(int), 0, S - 1)
            lit += (sz <= sdepth[iy, ix] + 1.5).astype(float); k += 1
    lit /= k
    ndl = np.clip(n @ Ldir, 0, 1)
    fill = np.array([-0.6, -0.5, 0.35]); fill /= np.linalg.norm(fill)
    rim = np.array([-np.cos(np.radians(az)), -np.sin(np.radians(az)), 0.6]); rim /= np.linalg.norm(rim)
    hv = Ldir[None] + vdir; hv /= np.linalg.norm(hv, axis=1, keepdims=True)
    sp = np.clip((n * hv).sum(1), 0, 1) ** 48 * alls[fi] * lit
    sky = 0.5 + 0.5 * n[:, 2]
    amb = 0.20 + 0.16 * sky
    diffuse = 1.05 * ndl * lit + 0.30 * np.clip(n @ fill, 0, 1) + 0.22 * np.clip(n @ rim, 0, 1) ** 2
    col = base * (amb + diffuse)[:, None] + sp[:, None] * 0.9
    isfloor = fi >= nf
    fcol = floor_col * (0.66 + 0.40 * lit[isfloor])[:, None]
    r = np.linalg.norm(pw[isfloor, :2] - ctr[:2], axis=1)
    fcol *= (1.0 - 0.10 * np.clip(r / 900, 0, 1))[:, None]
    fcol *= (1 - np.exp(-((r / 260.0) ** 2)) * 0.10)[:, None]
    yy_f = np.nonzero(hit)[0][isfloor] / float(h)
    bgc = hexcol("#F4F2EE")[None] * (1 - yy_f[:, None]) + hexcol("#E6E1D9")[None] * yy_f[:, None]
    tfade = np.clip((r - 700.0) / 900.0, 0, 1)[:, None]
    tfade = tfade * tfade * (3 - 2 * tfade)
    shadow_keep = (1 - lit[isfloor])[:, None] * np.clip(1 - r / 1600.0, 0, 1)[:, None]
    col[isfloor] = fcol * (1 - tfade) + bgc * tfade * (1 - 0.35 * shadow_keep)

    img = np.empty((h, w, 3))
    yy = np.linspace(0, 1, h)[:, None]
    img[:] = (hexcol("#F4F2EE") * (1 - yy) + hexcol("#E6E1D9") * yy)[:, None, :] * np.ones((1, w, 1))
    img[hit] = col
    obj = (fid >= 0) & (fid < nf - len(terr))
    d = np.where(obj, depth, 1e9)
    nbuf = np.zeros((h, w, 3)); nbuf[hit] = n
    edge = np.zeros((h, w), bool)
    for ax in (0, 1):
        dd = np.abs(np.diff(d, axis=ax))
        nn = 1 - (nbuf.take(range(1, nbuf.shape[ax]), axis=ax) * nbuf.take(range(0, nbuf.shape[ax] - 1), axis=ax)).sum(-1)
        rel = dd / (np.minimum(d.take(range(1, d.shape[ax]), axis=ax), d.take(range(0, d.shape[ax] - 1), axis=ax)) + 1e-9)
        e_ = (rel > 0.012) | (nn > 0.45)
        e_ &= np.minimum(obj.take(range(1, obj.shape[ax]), axis=ax), obj.take(range(0, obj.shape[ax] - 1), axis=ax)) | (dd > 1e8)
        if ax == 0:
            edge[1:] |= e_
        else:
            edge[:, 1:] |= e_
    img[edge] *= 0.55
    out = lin2srgb(img).reshape(H, SS, W, SS, 3).mean((1, 3))
    os.makedirs(OUT, exist_ok=True)
    fn = os.path.join(OUT, fname)
    mpimg.imsave(fn, out)
    os.makedirs(SHOTS, exist_ok=True)
    shutil.copy(fn, os.path.join(SHOTS, fname))
    return fn


VIEWS = {
    "front34": dict(az=34, el=17, dist=1700, zoff=-40),
    "side": dict(az=-90, el=1.5, dist=5600, fov=6.6, zoff=-20),
    "top": dict(az=-30, el=62, dist=1750, zoff=-30),
    "rear34": dict(az=212, el=20, dist=1700, zoff=-40),
    "front": dict(az=0, el=6, dist=5600, fov=6.6, zoff=-20),
    "step": dict(az=-118, el=16, dist=1800, zoff=-30, sim="step"),
    "rocks": dict(az=-48, el=22, dist=1800, zoff=-50, sim="rocks"),
    "spin": dict(az=-35, el=55, dist=1800, zoff=-40, sim="spin"),
    "bow": dict(az=40, el=12, dist=1700, zoff=-40, sim="bow"),
    # servo mount details (the STS3215 from robots/parts/sts3215 and the printed parts that hold it)
    "corner": dict(az=128, el=24, dist=520, target=[-140, 150, 112], only=("left_rocker", "left_rear", "left_wheel_3")),
    "corner_top": dict(az=165, el=58, dist=470, target=[-138, 160, 118], only=("left_rocker", "left_rear", "left_wheel_3")),
    "hip": dict(az=-52, el=26, dist=520, target=[-10, 78, 125], only=("base_link", "left_rocker"),
                hide=("body_shell", "top_deck", "electronics", "status", "screw_", "battery", "kill", "usb", "antenna", "headlight",
                      "front_bar", "mast", "phone", "head_pin", "iphone", "face", "esp32", "tb6612", "servo_bus", "mp1584", "imu",
                      "standoffs", "wiring", "fasteners", "hip_servo_r", "hip_cradle_r", "hip_bearing_r")),
}

if __name__ == "__main__":
    for nm in sys.argv[1:] or list(VIEWS):
        print(render(VIEWS[nm], f"rover6_{nm}.png"), flush=True)
