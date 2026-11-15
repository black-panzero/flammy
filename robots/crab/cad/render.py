"""Product renders of the Crab from the FreeCAD part meshes (build/parts/*.stl, link frames).

Same pure-numpy software rasterizer as Flamy (z-buffer, smooth normals with crease split, key-light
shadow map with PCF, fill/rim light, warm seamless backdrop, faint silhouette lines). The legs are
posed by forward kinematics from mass_properties.json, using the same leg IK and gait engine as the
simulator (robots/crab/sim/crab_sim.py), so every pose shown is one the robot really commands.

    freecadcmd robots/crab/cad/build_crab.py     # first: writes build/parts/*.stl (scratch)
    python3 robots/crab/cad/render.py            # all views -> cad/renders/crab_*.png
    python3 robots/crab/cad/render.py top        # one view
"""
import json
import math
import os
import shutil
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.image as mpimg
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", "..", ".."))
BUILD = os.environ.get("CRAB_BUILD", os.path.join(HERE, "build"))
OUT = os.path.join(HERE, "renders")
SHOTS = os.path.expanduser("~/Pictures/Screenshots")
W, H, SS = 1400, 1050, 2

sys.path.insert(0, os.path.join(ROOT, "studio"))
from perceptx_studio.sims.crab import load_kinematics  # noqa: E402  (same IK + gait engine as the sim)


# ------------------------------------------------------------------ mesh IO + colour
def read_stl(fn):
    with open(fn, "rb") as f:
        data = f.read()
    n = int(np.frombuffer(data[80:84], np.uint32)[0])
    if 84 + 50 * n == len(data):
        rec = np.frombuffer(data[84:84 + 50 * n], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
        return rec["v"].astype(np.float64)
    tri = [[float(x) for x in ln.split()[1:]] for ln in data.decode().splitlines() if ln.strip().startswith("vertex")]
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


# ------------------------------------------------------------------ kinematics / posing
def rotz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def rot_axis(axis, a):
    x, y, z = np.asarray(axis, float) / np.linalg.norm(axis)
    c, s, C = math.cos(a), math.sin(a), 1 - math.cos(a)
    return np.array([[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
                     [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                     [z * x * C - y * s, z * y * C + x * s, c + z * z * C]])


def rpy(r, p, y):
    return rotz(y) @ rot_axis((0, 1, 0), p) @ rot_axis((1, 0, 0), r)


def link_transforms(K, q, body_pos, body_R):
    """World transforms (R, t) in mm for base_link and every leg link, from 18 joint angles."""
    T = {"base_link": (body_R, np.asarray(body_pos, float))}
    for i, ang in enumerate(K["leg_angles_deg"]):
        th = math.radians(ang)
        c = np.array(K["coxa_joint_xyz_m"]) * 1000.0
        pc = rotz(th) @ c
        Rc = body_R @ rotz(th) @ rot_axis(K["axes"]["coxa"], q[3 * i])
        tc = body_R @ pc + T["base_link"][1]
        Rf = Rc @ rot_axis(K["axes"]["femur"], q[3 * i + 1])
        tf = tc + Rc @ (np.array(K["femur_joint_xyz_m"]) * 1000.0)
        Rt = Rf @ rot_axis(K["axes"]["tibia"], q[3 * i + 2])
        tt = tf + Rf @ (np.array(K["tibia_joint_xyz_m"]) * 1000.0)
        T[f"leg{i}_coxa"] = (Rc, tc); T[f"leg{i}_femur"] = (Rf, tf); T[f"leg{i}_tibia"] = (Rt, tt)
    return T


def load_scene(T, hide=(), legs=range(6)):
    """hide: part-name prefixes to leave out (detail views look inside the body); legs: which legs to draw."""
    man = json.load(open(os.path.join(BUILD, "parts.json")))
    cache = {}
    Tr, Cc, Sp = [], [], []
    for p in man:
        if p["name"].startswith(tuple(hide)):
            continue
        if p["file"] not in cache:
            cache[p["file"]] = read_stl(os.path.join(BUILD, "parts", p["file"]))
        t0 = cache[p["file"]]
        targets = ["base_link"] if p["link"] == "base_link" else [f"leg{i}_{p['link'][4:]}" for i in legs]
        col = hexcol(p["color"])
        nm = p["name"]
        spec = 0.6 if any(k in nm for k in ("screen", "servo", "horn", "idler", "iphone", "cam_bump", "lens", "knob")) else 0.2
        if "foot" in nm:
            spec = 0.1
        for tg in targets:
            R, t = T[tg]
            Tr.append(t0 @ R.T + t)
            Cc.append(np.repeat(col[None], len(t0), 0))
            Sp.append(np.full(len(t0), spec))
    return np.concatenate(Tr), np.concatenate(Cc), np.concatenate(Sp)


# ------------------------------------------------------------------ renderer
def render(tris, cols, spec, view, floor_z=0.0):
    lo, hi = tris.reshape(-1, 3).min(0), tris.reshape(-1, 3).max(0)
    ctr = (lo + hi) / 2
    g = np.linspace(-2500, 2500, 41)
    fl = []
    for i in range(40):
        for j in range(40):
            a, b, c, d = (g[i], g[j]), (g[i + 1], g[j]), (g[i + 1], g[j + 1]), (g[i], g[j + 1])
            fl += [[a, b, c], [a, c, d]]
    fl = np.concatenate([np.array(fl) + ctr[None, None, :2], np.full((len(fl), 3, 1), floor_z)], axis=2)
    floor_col = hexcol(view.get("floor", "#ECE8E1"))
    allt = np.concatenate([tris, fl]); allc = np.concatenate([cols, np.repeat(floor_col[None], len(fl), 0)])
    alls = np.concatenate([spec, np.zeros(len(fl))])
    nf = len(tris)
    vn, _ = vertex_normals(allt)
    vn[nf:] = [0, 0, 1]

    az, el, dist, fov = view["az"], view["el"], view["dist"], view.get("fov", 24.0)
    tgt = np.array(view.get("target", [ctr[0], ctr[1], ctr[2] - 5]))
    eye = tgt + dist * np.array([np.cos(np.radians(el)) * np.cos(np.radians(az)),
                                 np.cos(np.radians(el)) * np.sin(np.radians(az)), np.sin(np.radians(el))])
    R, e = look_at(eye, tgt, view.get("up", (0, 0, 1)))
    w, h = W * SS, H * SS
    fpx = 0.5 * h / np.tan(np.radians(fov) / 2)
    cam = (allt.reshape(-1, 3) - e) @ R.T
    zc = -cam[:, 2]
    zc_safe = np.where(zc > 1, zc, np.nan)
    px = np.stack([w / 2 + fpx * cam[:, 0] / zc_safe, h / 2 - fpx * cam[:, 1] / zc_safe], 1).reshape(-1, 3, 2)
    depth, fid, bary = raster(px, zc_safe.reshape(-1, 3), w, h)

    la = np.radians(az + view.get("light_az", 55.0)); le = np.radians(view.get("light_el", 55.0))
    Ldir = np.array([np.cos(le) * np.cos(la), np.cos(le) * np.sin(la), np.sin(le)])
    RL, _ = look_at(Ldir * 1000, np.zeros(3), up=(1, 0, 0) if abs(Ldir[2]) > 0.99 else (0, 0, 1))
    lc = tris.reshape(-1, 3) @ RL.T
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
    q = pw @ RL.T
    sx = S / 2 + q[:, 0] * sc; sy = S / 2 - q[:, 1] * sc; sz = -q[:, 2]
    lit = np.zeros(len(fi)); k = 0
    for dx in (-1.5, 0, 1.5):
        for dy in (-1.5, 0, 1.5):
            ix = np.clip((sx + dx).astype(int), 0, S - 1); iy = np.clip((sy + dy).astype(int), 0, S - 1)
            lit += (sz <= sdepth[iy, ix] + 1.0).astype(float); k += 1
    lit /= k
    ndl = np.clip(n @ Ldir, 0, 1)
    fill = np.array([-0.6, -0.5, 0.35]); fill /= np.linalg.norm(fill)
    rim = np.array([-np.cos(np.radians(az)), -np.sin(np.radians(az)), 0.6]); rim /= np.linalg.norm(rim)
    hv = Ldir[None] + vdir; hv /= np.linalg.norm(hv, axis=1, keepdims=True)
    sp = np.clip((n * hv).sum(1), 0, 1) ** 48 * alls[fi] * lit
    sky = 0.5 + 0.5 * n[:, 2]
    amb = 0.22 + 0.16 * sky
    diffuse = 1.0 * ndl * lit + 0.30 * np.clip(n @ fill, 0, 1) + 0.22 * np.clip(n @ rim, 0, 1) ** 2
    col = base * (amb + diffuse)[:, None] + sp[:, None] * 0.9
    isfloor = fi >= nf
    fcol = floor_col * (0.66 + 0.40 * lit[isfloor])[:, None]
    r = np.linalg.norm(pw[isfloor, :2] - ctr[:2], axis=1)
    fcol *= (1.0 - 0.10 * np.clip(r / 900, 0, 1))[:, None]
    ao = np.exp(-((r / 160.0) ** 2)) * 0.16
    fcol *= (1 - ao)[:, None]
    yy_f = np.nonzero(hit)[0][isfloor] / float(h)
    bgc = hexcol("#F4F2EE")[None] * (1 - yy_f[:, None]) + hexcol("#E6E1D9")[None] * yy_f[:, None]
    tfade = np.clip((r - 700.0) / 900.0, 0, 1)[:, None]
    tfade = tfade * tfade * (3 - 2 * tfade)
    shadow_keep = (1 - lit[isfloor])[:, None] * np.clip(1 - r / 1600.0, 0, 1)[:, None]
    col[isfloor] = fcol * (1 - tfade) + bgc * tfade * (1 - 0.35 * shadow_keep)

    img = np.empty((h, w, 3))
    yy = np.linspace(0, 1, h)[:, None]
    bg_top, bg_bot = hexcol("#F4F2EE"), hexcol("#E6E1D9")
    img[:] = (bg_top * (1 - yy) + bg_bot * yy)[:, None, :] * np.ones((1, w, 1))
    img[hit] = col
    obj = (fid >= 0) & (fid < nf)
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

    def project(P3):
        c = (np.asarray(P3, float) - e) @ R.T
        z = -c[:, 2]
        return np.stack([(w / 2 + fpx * c[:, 0] / z) / SS, (h / 2 - fpx * c[:, 1] / z) / SS], 1)
    return out, project


# ------------------------------------------------------------------ poses
def pose_stand(G, H_mm=None):
    """Standing on the nominal foot circle (sim defaults)."""
    q = G.stand_joints(H_mm)
    return q, np.array([0.0, 0.0, (H_mm or G.body_height_mm)]), np.eye(3)


def pose_stretched(G):
    q = np.zeros(18)
    K = G.K
    foot_z = (K["coxa_joint_xyz_m"][2] + K["femur_joint_xyz_m"][2]) * 1000.0
    return q, np.array([0.0, 0.0, -foot_z + K["foot_radius_m"] * 1000.0]), np.eye(3)


def pose_crabwalk(G, phase=0.30):
    """Tripod crab-walk to the left (+y) at 0.1 m/s, sampled mid-swing of tripod B from the gait engine."""
    q = G.sample_pose(vx=0.0, vy=0.10, w=0.0, gait=0, phase=phase)
    return q, np.array([0.0, 0.0, G.body_height_mm]), np.eye(3)


def save(img, name, overlay=None):
    os.makedirs(OUT, exist_ok=True)
    fn = os.path.join(OUT, f"crab_{name}.png")
    if overlay is None:
        mpimg.imsave(fn, img)
    else:
        fig = plt.figure(figsize=(W / 100, H / 100), dpi=100)
        ax = fig.add_axes([0, 0, 1, 1]); ax.imshow(img); ax.set_axis_off()
        overlay(ax)
        ax.set_xlim(0, W); ax.set_ylim(H, 0)
        fig.savefig(fn, dpi=100); plt.close(fig)
    if os.path.isdir(SHOTS):
        shutil.copy(fn, os.path.join(SHOTS, os.path.basename(fn)))
    return fn


VIEWS = {
    "front34": dict(az=35, el=17, dist=1250, pose="stand"),
    "side": dict(az=90, el=3, dist=1350, pose="stand"),
    "top": dict(az=0.0, el=89.99, dist=3300, fov=14.5, up=(1, 0, 0), pose="stretched", light_el=70),
    "crabwalk": dict(az=-30, el=19, dist=1300, pose="crabwalk"),
    "rear34": dict(az=152, el=22, dist=1250, pose="stand"),
    # servo mount details (the STS3215 from robots/parts/sts3215 and the printed parts that hold it)
    "leg": dict(az=62, el=20, dist=520, pose="stand", leg_target=(1, "femur", [55, 0, -8]), legs=(1,),
                hide=("iphone", "phone", "face", "cradle", "tilt")),
    "knee": dict(az=128, el=12, dist=330, pose="stand", leg_target=(1, "tibia", [-8, 0, -6]), legs=(1,),
                 hide=("iphone", "phone", "face", "cradle", "tilt")),
    "deck": dict(az=25, el=48, dist=560, pose="stand", base_target=[10, 10, 5], legs=(0, 1),
                 hide=("shell_lid", "rim", "iphone", "phone", "face", "cradle", "tilt", "esp32", "bus_adapter", "buck", "imu",
                       "standoffs", "wiring", "fasteners", "status", "power")),
}


def run(name):
    v = VIEWS[name]
    G = load_kinematics()
    pose = dict(stand=pose_stand, stretched=pose_stretched, crabwalk=pose_crabwalk)[v["pose"]]
    q, pos, R = pose(G)
    T = link_transforms(G.K, q, pos, R)
    tris, cols, spec = load_scene(T, v.get("hide", ()), v.get("legs", range(6)))
    if "leg_target" in v:                       # aim at a point given in one leg link's frame
        i, link, p = v["leg_target"]
        Rl, tl = T[f"leg{i}_{link}"]
        v = dict(v, target=(Rl @ np.array(p, float) + tl).tolist())
    elif "base_target" in v:
        Rb, tb = T["base_link"]
        v = dict(v, target=(Rb @ np.array(v["base_target"], float) + tb).tolist())
    img, project = render(tris, cols, spec, v)
    overlay = None
    if name == "top":
        K = G.K
        r_tip = (K["coxa_joint_xyz_m"][0] + K["femur_joint_xyz_m"][0] + K["tibia_joint_xyz_m"][0] +
                 K["foot_xyz_m"][0] + K["foot_radius_m"]) * 1000.0
        z_tip = pos[2] + (K["coxa_joint_xyz_m"][2] + K["femur_joint_xyz_m"][2]) * 1000.0
        # measured tip positions from the actual meshes (farthest vertex of each tibia)
        tips = []
        for i in range(6):
            Rt, tt = T[f"leg{i}_tibia"]
            tips.append(Rt @ np.array([(K["foot_xyz_m"][0] + K["foot_radius_m"]) * 1000.0, 0, 0]) + tt)
        tips = np.array(tips)
        rr = np.linalg.norm(tips[:, :2] - pos[:2], axis=1)
        a = np.linspace(0, 2 * np.pi, 361)
        circ = project(np.stack([r_tip * np.cos(a), r_tip * np.sin(a), np.full_like(a, z_tip)], 1))
        tp = project(tips)
        ctr = project(np.array([[0, 0, z_tip]]))[0]

        def overlay(ax):
            ax.plot(circ[:, 0], circ[:, 1], color="#FF5B1F", lw=1.6, ls=(0, (6, 4)))
            ax.scatter(tp[:, 0], tp[:, 1], s=36, facecolors="none", edgecolors="#FF5B1F", lw=1.5)
            ax.plot([ctr[0], circ[0, 0]], [ctr[1], circ[0, 1]], color="#55524D", lw=0.9)
            ax.text(18, 34, "Crab, fully stretched (all 18 joints at 0), top view", fontsize=15, color="#3A3835",
                    family="DejaVu Sans")
            ax.text(18, 62, f"leg tips on a circle: Ø {2 * r_tip:.0f} mm   (measured radii {rr.min():.1f} - "
                    f"{rr.max():.1f} mm, 6 legs every 60°)", fontsize=12, color="#55524D")
            ax.text((ctr[0] + circ[0, 0]) / 2, (ctr[1] + circ[0, 1]) / 2 - 8, f"R {r_tip:.0f}", fontsize=11, color="#55524D",
                    ha="center")
    return save(img, name, overlay)


if __name__ == "__main__":
    for nm in sys.argv[1:] or list(VIEWS):
        print(run(nm))
