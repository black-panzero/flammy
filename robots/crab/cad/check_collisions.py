"""Crab interference check: every servo and the printed part that holds it against its neighbours, through the
joint ranges.

    freecadcmd robots/crab/cad/check_collisions.py        (runs build_crab.py first, so it also rebuilds the CAD)

Legs 0 (30 deg) and 1 (90 deg) are placed with the body at three sets of joint angles (see USED / LIMIT / BEYOND
below) and Shape.common() is taken between every servo / mount solid and every other solid.  The room the bus
plugs need below each servo's idler face is tested as a solid too.  Prints one line per interfering pair (largest
overlap and the pose it happens at) and "COLLISIONS n" (USED + LIMIT).
CRAB_CHECK_TIBIA_MAX=<deg> limits the tibia grid (to find how far the knee folds before parts meet),
CRAB_CHECK_QUICK=1 runs a short list of poses, CHECK_LOG=<file> gets a progress line every 50 tests."""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in dir() else os.path.join(os.getcwd(), "robots", "crab", "cad")
if not os.path.exists(os.path.join(HERE, "build_crab.py")):
    HERE = os.path.join(os.getcwd(), "robots", "crab", "cad")
__file__ = os.path.join(HERE, "build_crab.py")
exec(compile(open(__file__).read(), __file__, "exec"))

TOL = 0.05
SKIP = ("_gearbox", "_label", "fasteners_misc", "wiring_harness", "face_eyes", "status_led", "iphone13_lens_glass")
# coxa servos 2..5 are copies of 0 and 1 turned by 60 deg steps: only the two next to legs 0 and 1 are tested
parts = [p for p in PARTS if not p["name"].endswith(SKIP) and p["name"] not in SKIP
         and not p["name"].startswith(("coxa_servo2", "coxa_servo3", "coxa_servo4", "coxa_servo5"))]
SERVO_PARTS = {k: v for k, v in SERVO_PARTS.items() if k[-1] not in "2345" or not k.startswith("coxa_servo")}
by_link = {}
for p in parts:
    by_link.setdefault(p["link"], []).append(dict(name=p["name"], shape=p["shape"]))
for name, (link, pl) in SERVO_PARTS.items():
    by_link[link].append(dict(name=name + "_plugroom", shape=pl(STS.plug_keepout())))

LIM = dict(coxa=(-45.8, 45.8), femur=(-80.2, 100.3), tibia=(-34.4, 137.5))
TMAX = float(os.environ.get("CRAB_CHECK_TIBIA_MAX", LIM["tibia"][1]))
LEGS = (0, 1)        # leg 1 goes through the whole grid; leg 0 joins it for the neighbour poses


def world(i, q):
    a = P["leg_angles_deg"][i]
    ca, sa = math.cos(math.radians(a)), math.sin(math.radians(a))
    cx = App.Placement(V(P["r_coxa"] * ca, P["r_coxa"] * sa, P["z_coxa"]), App.Rotation(V(0, 0, 1), a + q[0]))
    fm = cx.multiply(App.Placement(V(P["coxa_len"], 0, P["femur_dz"]), App.Rotation(V(0, -1, 0), q[1])))
    tb = fm.multiply(App.Placement(V(P["femur_len"], 0, 0), App.Rotation(V(0, 1, 0), q[2])))
    return dict(leg_coxa=cx, leg_femur=fm, leg_tibia=tb)


def placed(pose, legs):
    """[(owner, part name, shape, placement, link)] at a pose."""
    res = [("base", p["name"], p["shape"], App.Placement(), "base_link") for p in by_link["base_link"]]
    for i in legs:
        W = world(i, pose[i])
        for link, pl in W.items():
            for p in by_link[link]:
                sh = p["shape"].copy()
                sh.Placement = pl.multiply(sh.Placement)
                res.append((f"leg{i}", p["name"], sh, pl, link))
    return res


def relkey(pa, pb):
    """The pose of b seen from a, rounded: two pairs with the same key overlap by the same amount."""
    r = pa.inverse().multiply(pb)
    q = r.Rotation.Q
    return tuple(round(x, 3) for x in (r.Base.x, r.Base.y, r.Base.z)) + tuple(round(abs(x), 5) for x in q) + \
        (round(q[0] * q[3], 5), round(q[1] * q[3], 5), round(q[2] * q[3], 5))


def mine(n):            # the servos and what holds them
    return any(k in n for k in ("servo", "bracket", "femur_link", "tibia_shank", "idler", "deck"))


def own(na, nb):        # a plug room and the servo it belongs to
    for a, b in ((na, nb), (nb, na)):
        if a.endswith("_plugroom") and b.startswith(a[:-len("_plugroom")]) and b.endswith(("_case", "_caps", "_conn")):
            return True
    return False


# Three sets of poses:
#  USED    the envelope the gaits, the stand / sit poses and the 20 moves actually use (coxa +-30, femur -7..78,
#          tibia 52..128 deg, measured from the sim): every pair is tested, body and neighbouring leg included.
#  LIMIT   the full joint limits: pairs inside one leg, and the coxa link against the body.  This is the test of
#          the servos and their mounts.
#  BEYOND  leg against body and leg against leg outside the used envelope.  Reported, not counted: the URDF limits
#          are wider than the space round the body (true before this servo model too).
QUICK = os.environ.get("CRAB_CHECK_QUICK") == "1"       # a short list of poses while designing
USED, LIMIT, BEYOND = {}, {}, {}
USED["zero"] = ((0, 0, 0), (0, 0, 0))
for label, q in (("stand", (0.0, 36.7, 105.3)), ("sit", (0.0, 68.3, 116.0))):
    USED[label] = (q, q)
for c in ((0.0,) if QUICK else (-30.0, 0.0, 30.0)):
    for fm in (-7.0, 37.0, 78.0):
        for t in (52.0, 105.0, 128.0):
            USED[f"coxa {c:+.0f} femur {fm:+.0f} tibia {t:+.0f}"] = ((c, fm, t), (c, fm, t))
for fm in (-7.0, 37.0, 78.0):
    for t in (52.0, 128.0):
        USED[f"neighbours 30 deg towards each other, femur {fm:+.0f} tibia {t:+.0f}"] = ((30.0, fm, t), (-30.0, fm, t))
tib = [t for t in (-34.4, 0.0, 45.0, 90.0, 115.0, 137.5) if t <= TMAX + 1e-6]
if TMAX not in tib:
    tib.append(TMAX)
for c in ((0.0,) if QUICK else (-45.8, 0.0, 45.8)):
    for fm in ((-80.2, 37.0, 100.3) if QUICK else (-80.2, -40.0, 0.0, 50.0, 100.3)):
        for t in ((-34.4, 105.0, TMAX) if QUICK else tib):
            LIMIT[f"coxa {c:+.0f} femur {fm:+.0f} tibia {t:+.0f}"] = ((c, fm, t), (c, fm, t))
if not QUICK:
    for c in (-45.8, 0.0, 45.8):
        for fm in (85.0, 92.0, 100.3):
            for t in (-34.4, 52.0):
                BEYOND[f"coxa {c:+.0f} femur {fm:+.0f} tibia {t:+.0f}"] = ((c, fm, t), (c, fm, t))
    for c in (38.0, 45.8):
        BEYOND[f"neighbours {c:.0f} deg towards each other, femur +37 tibia +105"] = ((c, 37.0, 105.0), (-c, 37.0, 105.0))

import time
T0, slow, LOG = time.time(), {}, os.environ.get("CHECK_LOG")
seen, tests = {}, 0


def run(poses, kind):
    global tests
    hits, per_pose = {}, {}
    for label, pose in poses.items():
        both = kind == "USED" or label.startswith("neighbours")
        items = placed(pose, LEGS if both else LEGS[1:])
        for i, (la, na, sa, pa, ka) in enumerate(items):
            for lb, nb, sb, pb, kb in items[i + 1:]:
                if not (mine(na) or mine(nb)):
                    continue
                inside = la == lb or (("base" in (la, lb)) and "leg_coxa" in (ka, kb))
                if kind == "LIMIT" and not inside:
                    continue
                if kind == "BEYOND" and (inside or la == lb):
                    continue
                if la == lb and own(na, nb):
                    continue
                if na.endswith("_plugroom") and nb.endswith("_plugroom"):
                    continue
                if not sa.BoundBox.intersect(sb.BoundBox):
                    continue
                key = (la if la != "base" else "", na, lb if lb != "base" else "", nb, relkey(pa, pb))
                if la != lb and "base" not in (la, lb):
                    key = key + (label,)
                if key not in seen:
                    tests += 1
                    t0 = time.time()
                    try:
                        seen[key] = sa.common(sb).Volume
                    except Exception:
                        seen[key] = -1.0
                    slow[(na, nb)] = slow.get((na, nb), 0.0) + time.time() - t0
                    if LOG and tests % 50 == 0:
                        open(LOG, "a").write("%d tests, %.0f s, %s pose %s\n" % (tests, time.time() - T0, kind, label))
                v = seen[key]
                if v > TOL or v < 0:
                    hk = (la + ":" + na, lb + ":" + nb)
                    per_pose[label] = per_pose.get(label, 0.0) + v
                    if hk not in hits or v > hits[hk][0]:
                        hits[hk] = (v, label)
    return hits, per_pose


hits = {}
for kind, poses in (("USED", USED), ("LIMIT", LIMIT)):
    h, _ = run(poses, kind)
    print("%s poses %d: %d interfering pairs" % (kind, len(poses), len(h)))
    for (a, b), (v, label) in sorted(h.items(), key=lambda kv: -kv[1][0]):
        print("HIT %-5s %8.2f mm^3  %s  x  %s   (worst at: %s)" % (kind, v, a, b, label))
    hits.update({(kind,) + k: v for k, v in h.items()})
hb, per_pose = run(BEYOND, "BEYOND")
for label in BEYOND:
    print("BEYOND %-62s leg x body / leg x leg overlap %8.1f mm^3" % (label, per_pose.get(label, 0.0)))
POSES = dict(USED, **LIMIT)
print("CHECK poses %d used + %d limit + %d beyond (tibia up to %.1f deg), pair tests %d" % (len(USED), len(LIMIT), len(BEYOND), TMAX, tests))
for (na, nb), t in sorted(slow.items(), key=lambda kv: -kv[1])[:5]:
    print("slowest pair %s x %s: %.0f s" % (na, nb, t))
print("COLLISIONS %d" % len(hits))
