"""Product renders of Flamy from the FreeCAD part meshes (build/parts/*.stl).

Pure numpy software rasterizer: z-buffer, smooth normals with crease split, key-light
shadow map, soft fill/rim light, warm seamless backdrop, faint silhouette lines.
No GPU / OpenGL needed.

    freecadcmd robots/flamy/cad/build_flamy.py    # first: writes build/parts/*.stl (scratch, ~2 MB)
    python3 robots/flamy/cad/render.py            # all views -> cad/renders/*.png (~40 s per view)
    python3 robots/flamy/cad/render.py front34    # one view
    python3 robots/flamy/cad/render.py stand_side stand_resting stand_servo stand_servo_parked   # parked on the kickstand, close-ups of its servo
"""
import json
import os
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.image as mpimg

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "renders")
# FLAMY_BUILD picks the part set written by build_flamy.py: "" = stepper, "_tt" = TT model,
# "_tt_<label>" / "_<label>" = a preview build (posed neck, landscape, another phone).
BUILD = os.environ.get("FLAMY_BUILD", "")
TT = BUILD.startswith("_tt")                       # the TT model lives in its own package, robots/flamy_dc/
PKG_CAD = os.path.join(os.path.dirname(os.path.dirname(HERE)), "flamy_dc", "cad") if TT else HERE
MP_FILE = os.path.join(PKG_CAD, "mass_properties.json")
OUT = os.path.join(PKG_CAD, "renders")
PREFIX = "flamy_dc" + BUILD[3:] if TT else "flamy" + BUILD
W, H, SS = 1400, 1050, 2


def read_stl(fn):
    with open(fn, "rb") as f:
        data = f.read()
    n = int(np.frombuffer(data[80:84], np.uint32)[0])
    if 84 + 50 * n == len(data):
        rec = np.frombuffer(data[84:84 + 50 * n], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
        return rec["v"].astype(np.float64)
    tri = []
    for line in data.decode().splitlines():
        line = line.strip()
        if line.startswith("vertex"):
            tri.append([float(x) for x in line.split()[1:]])
    return np.array(tri, float).reshape(-1, 3, 3)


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
    area = np.linalg.norm(fn, axis=1, keepdims=True) + 1e-12
    fnu = fn / area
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
    """P2 (n,3,2) pixel coords, Z (n,3) depth (smaller = nearer). Returns depth, face id, bary."""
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
        xs = np.arange(x0[i], x1[i] + 1) + 0.5
        ys = np.arange(y0[i], y1[i] + 1) + 0.5
        X, Y = np.meshgrid(xs, ys)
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


def rot_y_back(pts, ang, centre):
    """Rotate points (..., 3) about an axis parallel to y through centre so +z tips toward -x by ang (rad)."""
    c, s = np.cos(ang), np.sin(ang)
    d = pts - centre
    x = d[..., 0] * c - d[..., 2] * s
    z = d[..., 0] * s + d[..., 2] * c
    return np.stack([x + centre[0], d[..., 1] + centre[1], z + centre[2]], -1)


def stand_pose(parked=True):
    """(q_deg, lean_back_deg): parked = the leg on its hard stop and the body leaning back on it (the only rest
    pose of the MG90S parking leg); not parked = leg down on the stop with the body still upright."""
    mp = json.load(open(MP_FILE))
    q = float(np.degrees(mp["joints"]["stand_joint"]["limit_rad"][1]))
    return q, (float(mp["stand"]["park_lean_deg"]) if parked else 0.0)


def load_scene(explode=0.0, pose=None):
    """pose = dict(q_deg=stand joint angle, back_deg=body lean back about the axle) or None (as built)."""
    man = json.load(open(os.path.join(HERE, "build", "parts%s.json" % BUILD)))
    mp = json.load(open(MP_FILE))
    sp = mp.get("joints", {}).get("stand_joint")
    pivot = np.array(sp["xyz_m"]) * 1000.0 if sp else np.zeros(3)
    T, Cc, Sp = [], [], []
    for p in man:
        t = read_stl(os.path.join(HERE, "build", "parts" + BUILD, p["file"]))
        if pose:
            if p["link"] == "stand" and pose.get("q_deg"):
                t = rot_y_back(t, np.radians(pose["q_deg"]), pivot)
            if pose.get("back_deg"):
                t = rot_y_back(t, np.radians(pose["back_deg"]), np.zeros(3))
        if explode:
            t = t + np.asarray(p["explode"], float) * explode
        T.append(t)
        col = hexcol(p["color"])
        Cc.append(np.repeat(col[None], len(t), 0))
        spec = 0.55 if any(k in p["name"] for k in ("screen", "motor", "metal", "standoff", "coupler", "shaft", "heatsink",
                                                     "module", "usb", "iphone", "cam_bump", "caps", "cap_100")) else 0.18
        Sp.append(np.full(len(t), spec))
    return np.concatenate(T), np.concatenate(Cc), np.concatenate(Sp)


def render(view, explode=0.0, fname=None):
    pose = None
    if "parked" in view:
        q, back = stand_pose(view["parked"]); pose = dict(q_deg=q, back_deg=back)
    elif "q_deg" in view:
        pose = dict(q_deg=view["q_deg"], back_deg=view.get("back_deg", 0.0))
    tris, cols, spec = load_scene(explode, pose)
    lo, hi = tris.reshape(-1, 3).min(0), tris.reshape(-1, 3).max(0)
    floor_z = -json.load(open(MP_FILE))["params"]["wheel_d"] / 2.0  # wheel contact plane
    ctr = (lo + hi) / 2
    # backdrop floor (large quad)
    g = np.linspace(-1500, 1500, 41)
    fl = []
    for i in range(40):
        for j in range(40):
            a, b, c, d = (g[i], g[j]), (g[i + 1], g[j]), (g[i + 1], g[j + 1]), (g[i], g[j + 1])
            fl += [[a, b, c], [a, c, d]]
    fl = np.concatenate([np.array(fl) + ctr[None, None, :2], np.full((len(fl), 3, 1), floor_z)], axis=2)
    floor_col = hexcol("#ECE8E1")
    allt = np.concatenate([tris, fl]); allc = np.concatenate([cols, np.repeat(floor_col[None], len(fl), 0)])
    alls = np.concatenate([spec, np.zeros(len(fl))])
    nf = len(tris)
    vn, fnu = vertex_normals(allt)
    vn[nf:] = [0, 0, 1]

    az, el, dist, fov = view["az"], view["el"], view["dist"], view.get("fov", 24.0)
    tgt = view.get("target", [ctr[0], ctr[1], ctr[2] - 5])
    if isinstance(tgt, str) and tgt == "stand":         # close-up of the kickstand: aim at the servo axis
        mp_ = json.load(open(MP_FILE))
        tgt = np.array(mp_["joints"]["stand_joint"]["xyz_m"]) * 1000.0
        if pose and pose.get("back_deg"):
            tgt = rot_y_back(tgt[None], np.radians(pose["back_deg"]), np.zeros(3))[0]
        tgt = tgt + np.array([0.0, 0.0, -8.0 if pose else 12.0])
    tgt = np.array(tgt, float)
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

    # key light shadow map (orthographic)
    la = np.radians(az + view.get("light_az", 55.0)); le = np.radians(view.get("light_el", 52.0))
    Ldir = np.array([np.cos(le) * np.cos(la), np.cos(le) * np.sin(la), np.sin(le)])
    RL, _ = look_at(Ldir * 1000, np.zeros(3), up=(1, 0, 0) if abs(Ldir[2]) > 0.99 else (0, 0, 1))
    lc = tris.reshape(-1, 3) @ RL.T
    S = 2048; ext = np.abs(lc[:, :2]).max() * 1.05 + 10
    sc = S / (2 * ext)
    lpx = np.stack([S / 2 + lc[:, 0] * sc, S / 2 - lc[:, 1] * sc], 1).reshape(-1, 3, 2)
    sdepth, _, _ = raster(lpx, (-lc[:, 2]).reshape(-1, 3), S, S, want_bary=False)

    # deferred shading
    hit = fid >= 0
    fi = fid[hit]; b0 = bary[..., 0][hit]; b1 = bary[..., 1][hit]; b2 = 1 - b0 - b1
    zt = zc.reshape(-1, 3)[fi]                       # perspective-correct barycentrics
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
    # shadow lookup with PCF
    q = pw @ RL.T
    sx = S / 2 + q[:, 0] * sc; sy = S / 2 - q[:, 1] * sc; sz = -q[:, 2]
    lit = np.zeros(len(fi))
    k = 0
    for dx in (-1.5, 0, 1.5):
        for dy in (-1.5, 0, 1.5):
            ix = np.clip((sx + dx).astype(int), 0, S - 1); iy = np.clip((sy + dy).astype(int), 0, S - 1)
            lit += (sz <= sdepth[iy, ix] + 1.2).astype(float); k += 1
    lit /= k
    ndl = np.clip(n @ Ldir, 0, 1)
    fill = np.array([-0.6, -0.5, 0.35]); fill /= np.linalg.norm(fill)
    rim = -np.array([R[2][0], R[2][1], 0.0]) * -1; rim = np.array([-np.cos(np.radians(az)), -np.sin(np.radians(az)), 0.6]); rim /= np.linalg.norm(rim)
    hv = Ldir[None] + vdir; hv /= np.linalg.norm(hv, axis=1, keepdims=True)
    sp = np.clip((n * hv).sum(1), 0, 1) ** 48 * alls[fi] * lit
    sky = 0.5 + 0.5 * n[:, 2]
    amb = 0.20 + 0.16 * sky
    diffuse = 1.05 * ndl * lit + 0.30 * np.clip(n @ fill, 0, 1) + 0.22 * np.clip(n @ rim, 0, 1) ** 2
    col = base * (amb + diffuse)[:, None] + sp[:, None] * 0.9
    isfloor = fi >= nf
    # floor: keep it near-white paper and only show the shadow + gentle vignette
    fcol = floor_col * (0.66 + 0.40 * lit[isfloor])[:, None]
    r = np.linalg.norm(pw[isfloor, :2] - ctr[:2], axis=1)
    fcol *= (1.0 - 0.10 * np.clip(r / 600, 0, 1))[:, None]
    # contact AO under the wheels/body
    ao = np.exp(-((r / 95.0) ** 2)) * 0.18
    fcol *= (1 - ao)[:, None]
    # fade the floor into the backdrop with distance (seamless cyclorama)
    yy_f = np.nonzero(hit)[0][isfloor] / float(h)
    bgc = hexcol("#F4F2EE")[None] * (1 - yy_f[:, None]) + hexcol("#E6E1D9")[None] * yy_f[:, None]
    tfade = np.clip((r - 450.0) / 700.0, 0, 1)[:, None]
    tfade = tfade * tfade * (3 - 2 * tfade)
    shadow_keep = (1 - lit[isfloor])[:, None] * np.clip(1 - r / 1200.0, 0, 1)[:, None]
    col[isfloor] = fcol * (1 - tfade) + bgc * tfade * (1 - 0.35 * shadow_keep)

    img = np.empty((h, w, 3))
    yy = np.linspace(0, 1, h)[:, None]
    bg_top, bg_bot = hexcol("#F4F2EE"), hexcol("#E6E1D9")
    img[:] = (bg_top * (1 - yy) + bg_bot * yy)[:, None, :] * np.ones((1, w, 1))
    img[hit] = col
    # silhouette / crease lines from depth + face-normal discontinuities (objects only)
    obj = (fid >= 0) & (fid < nf)
    d = np.where(obj, depth, 1e9)
    nbuf = np.zeros((h, w, 3)); nbuf[hit] = n
    edge = np.zeros((h, w), bool)
    for ax in (0, 1):
        dd = np.abs(np.diff(d, axis=ax)); nn = 1 - (np.diff(nbuf, axis=ax) ** 2).sum(-1) * 0 - (
            (nbuf.take(range(1, nbuf.shape[ax]), axis=ax) * nbuf.take(range(0, nbuf.shape[ax] - 1), axis=ax)).sum(-1))
        rel = dd / (np.minimum(d.take(range(1, d.shape[ax]), axis=ax), d.take(range(0, d.shape[ax] - 1), axis=ax)) + 1e-9)
        e_ = (rel > 0.012) | (nn > 0.45)
        e_ &= np.minimum(obj.take(range(1, obj.shape[ax]), axis=ax), obj.take(range(0, obj.shape[ax] - 1), axis=ax)) | (dd > 1e8)
        if ax == 0:
            edge[1:] |= e_
        else:
            edge[:, 1:] |= e_
    img[edge] *= 0.55
    out = lin2srgb(img)
    out = out.reshape(H, SS, W, SS, 3).mean((1, 3))
    os.makedirs(OUT, exist_ok=True)
    fn = os.path.join(OUT, fname or f"{PREFIX}_{view['name']}.png")
    mpimg.imsave(fn, out)
    return fn


VIEWS = {
    "front34": dict(name="front34", az=32, el=14, dist=1080),
    "side": dict(name="side", az=90, el=3, dist=1100),
    "top": dict(name="top", az=-25, el=58, dist=1050),
    "rear34": dict(name="rear34", az=215, el=18, dist=1080),
    "exploded": dict(name="exploded", az=35, el=12, dist=1650, explode=1.0),
    # kickstand (MG90S parking leg): parked on it, the leg down with the body still upright, and close-ups of the
    # servo, bracket, stop bar and leg (stowed and parked)
    "stand_side": dict(name="stand_side", az=90, el=4, dist=1250, parked=True),
    "stand_front34": dict(name="stand_front34", az=40, el=16, dist=1250, parked=True),
    "stand_resting": dict(name="stand_resting", az=225, el=20, dist=1250, parked=True),
    "stand_down_upright": dict(name="stand_down_upright", az=90, el=4, dist=1250, parked=False),
    "stand_servo": dict(name="stand_servo", az=215, el=14, dist=420, fov=22.0, target="stand"),
    "stand_servo_side": dict(name="stand_servo_side", az=90, el=2, dist=420, fov=22.0, target="stand"),
    "stand_servo_parked": dict(name="stand_servo_parked", az=215, el=10, dist=420, fov=22.0, target="stand", parked=True),
    "stand_servo_parked_side": dict(name="stand_servo_parked_side", az=90, el=2, dist=420, fov=22.0, target="stand", parked=True),
    # the phone case close up (target in the axle frame, mm)
    "head_front34": dict(name="head_front34", az=28, el=12, dist=560, target=[20.0, 0.0, 250.0]),
    "head_rear34": dict(name="head_rear34", az=208, el=16, dist=560, target=[10.0, 0.0, 245.0]),
    "head_latch": dict(name="head_latch", az=118, el=12, dist=330, fov=22.0, target=[22.0, 30.0, 268.0]),
}

if __name__ == "__main__":
    names = sys.argv[1:] or list(VIEWS)
    for nm in names:
        v = VIEWS[nm]
        print(render(v, explode=v.get("explode", 0.0)))
