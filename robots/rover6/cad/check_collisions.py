"""Rover 6 interference check: every servo and servo mount against its neighbours, through the joint ranges.

    freecadcmd robots/rover6/cad/check_collisions.py        (runs build_rover6.py first, so it also rebuilds the CAD)

For each pose the solids of the links are moved to their place (left side; the right side is the mirror image) and
Shape.common() is taken between every "servo part" (servo case, caps, connector, horn, saddle / cradle, sleeve,
their screws, and the room the bus plugs need) and every other solid that is not a declared contact.  Prints one
line per interfering pair and a summary; exit text "COLLISIONS 0" means nothing overlaps."""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in dir() else os.path.join(os.getcwd(), "robots", "rover6", "cad")
if not os.path.exists(os.path.join(HERE, "build_rover6.py")):
    HERE = os.path.join(os.getcwd(), "robots", "rover6", "cad")
__file__ = os.path.join(HERE, "build_rover6.py")
exec(compile(open(__file__).read(), __file__, "exec"))

TOL = 0.05                                    # mm^3: below this it is a touching face, not an overlap
SERVO_KEYS = ("servo", "corner_collar", "cradle", "hip_shaft", "steer_horn")
by_link = {}
for p in PARTS:
    by_link.setdefault(p["link"], []).append(p)
# the room the bus plugs need, as extra solids
by_link["base"].append(dict(name="hip_servo_l_plugroom", link="base", shape=STS.place((0, HIP_Y, 0), (0, 1, 0), (-1, 0, 0))(STS.plug_keepout())))
by_link["rocker"].append(dict(name="rocker_corner_servo_plugroom", link="rocker",
                              shape=STS.place((cx_, cy_, cz_ + HORN_F), (0, 0, -1), (-sgn, 0, 0))(STS.plug_keepout())))
by_link["bogie"].append(dict(name="bogie_corner_servo_plugroom", link="bogie",
                             shape=STS.place((fx_, fy_, fz_ + HORN_F), (0, 0, -1), (-sgb, 0, 0))(STS.plug_keepout())))


def is_servo(n):
    return any(k in n for k in SERVO_KEYS)


def world(pose):
    """{link name: App.Placement} for the left side + base at a pose {joint: deg}."""
    out = {}
    for n in TREE:
        if n["side"] < 0:
            continue
        if n["parent"] is None:
            out[n["name"]] = App.Placement()
            continue
        q = pose.get(n["joint"], 0.0)
        out[n["name"]] = out[n["parent"]].multiply(App.Placement(V(*n["xyz"]), App.Rotation(V(*n["axis"]), q)))
    return out


def placed(pose):
    W = world(pose)
    res = []
    for n in TREE:
        if n["side"] < 0:
            continue
        for p in by_link[n["kind"]]:
            if n["kind"] == "base" and p["name"].endswith(("_r", "_r_case", "_r_caps", "_r_conn", "_r_horn", "_r_screws")):
                continue
            sh = p["shape"].copy()
            sh.Placement = W[n["name"]].multiply(sh.Placement)
            res.append((n["name"], p["name"], sh))
    return res


POSES = [dict(label="zero")]
for st in (-70, -35, 35, 70):
    POSES.append(dict(label=f"steer {st:+d}", left_front_steer=st, left_rear_steer=st))
for hip in (-35, 35):
    for bg in (-35, 0, 35):
        for st in (-70, 0, 70):
            POSES.append(dict(label=f"hip {hip:+d} bogie {bg:+d} steer {st:+d}", left_rocker=hip, left_bogie=bg,
                              left_front_steer=st, left_rear_steer=st))
for bg in (-35, 35):
    for st in (-70, 70):
        POSES.append(dict(label=f"bogie {bg:+d} steer {st:+d}", left_bogie=bg, left_front_steer=st, left_rear_steer=st))

hits, tests = {}, 0
for pose in POSES:
    label = pose.pop("label")
    items = placed(pose)
    for i, (la, na, sa) in enumerate(items):
        for lb, nb, sb in items[i + 1:]:
            if not (is_servo(na) or is_servo(nb)):
                continue
            if "plugroom" in na and "plugroom" in nb:
                continue
            # a plug room belongs to its own servo: its own case and connector are not "in the way"
            if "plugroom" in na + nb and la == lb and (na.replace("_plugroom", "") in nb or nb.replace("_plugroom", "") in na) \
                    and nb.endswith(("_case", "_caps", "_conn", "_plugroom")) and na.endswith(("_case", "_caps", "_conn", "_plugroom")):
                continue
            if not sa.BoundBox.intersect(sb.BoundBox):
                continue
            tests += 1
            try:
                v = sa.common(sb).Volume
            except Exception as e:
                v = -1.0
            if v > TOL or v < 0:
                key = (la + ":" + na, lb + ":" + nb)
                if key not in hits or v > hits[key][0]:
                    hits[key] = (v, label)
print("CHECK poses %d, pair tests with overlapping bounding boxes %d" % (len(POSES), tests))
for (a, b), (v, label) in sorted(hits.items(), key=lambda kv: -kv[1][0]):
    print("HIT %8.2f mm^3  %s  x  %s   (worst at: %s)" % (v, a, b, label))
print("COLLISIONS %d" % len(hits))
