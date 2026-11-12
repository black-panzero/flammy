"""Fake Flamy model with strong swing kickstands, front and rear, for testing the swing-leg and front-stand code.

No real Flamy has such legs any more: Flamy 1, 2 and 3 carry an MG90S parking leg at the back (skill runtime kind
TAIL) and nothing at the front. The shared sim / skill code still has the swing leg (a servo strong enough to push
the body up and to catch a fall) and the optional front stand, so this fake keeps them covered: it takes
robots/flamy/mjcf/flamy.xml (body, wheels, head as the CAD generates them), swaps the rear parking leg for the
161 mm leg on a 1.96 N m servo that Flamy 2 had before (LEGACY below, frozen numbers), mirrors that leg to the
front (`front_stand_joint`, 0 = stowed against the front, + = swings forward and down; `front_stand_servo`; the
front_stand_pos/vel/torque/touch sensors) and drops the `stand_park_only` flag.
"""
import os
import re
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
MJCF = REPO / "robots" / "flamy" / "mjcf"


def _mirror_vec(text: str, idx=(0,), n=3) -> str:
    v = [float(x) for x in text.split()]
    for i in range(0, len(v), n):
        for j in idx:
            v[i + j] = -v[i + j]
    return " ".join(repr(x) for x in v)


# Flamy 2's rear kickstand before the MG90S parking leg (robots/flamy/mjcf/flamy.xml at v0.7.0): a 161 mm cranked
# leg on a DS3218MG-class servo, pivot at x -33, z 20 mm, range 0..135 deg.
LEGACY_STAND = """<body name="stand" pos="-0.033 0 0.02">
        <joint name="stand_joint" type="hinge" axis="0 -1 0" range="0 2.35619" damping="0.280802" armature="0.002" frictionloss="0.03"/>
        <inertial pos="-0.00890449 0.00241132 0.0796303" mass="0.0337902" fullinertia="0.000151298 0.000132488 2.1447e-05 -7.25529e-07 1.05004e-05 6.4882e-06"/>
        <geom name="stand_foot" type="capsule" fromto="-0.014 -0.028 0.16 -0.014 0.028 0.16" size="0.006"
              group="3" density="0" friction="1.0 0.005 0.0001" rgba="0.1 0.1 0.1 0.5"/>
        <geom name="stand_arm_l" class="flamy_col" type="capsule" fromto="0 0.028 0 -0.009 0.028 0.024" size="0.004"/>
        <geom name="stand_arm_l2" class="flamy_col" type="capsule" fromto="-0.009 0.028 0.024 -0.014 0.028 0.16" size="0.0035"/>
        <geom name="stand_arm_r" class="flamy_col" type="capsule" fromto="0 -0.028 0 -0.009 -0.028 0.024" size="0.004"/>
        <geom name="stand_arm_r2" class="flamy_col" type="capsule" fromto="-0.009 -0.028 0.024 -0.014 -0.028 0.16" size="0.0035"/>
        <site name="stand_foot" type="capsule" fromto="-0.014 -0.028 0.16 -0.014 0.028 0.16" size="0.008" rgba="0 0 0 0" group="4"/>
      </body>"""
LEGACY_SERVO = {"kp": "22", "ctrlrange": "0 2.35619", "forcerange": "-1.96 1.96"}


def write_front_scene(out_dir: str) -> str:
    """Write flamy_front.xml + scene_front.xml into out_dir; returns the scene path."""
    tree = ET.parse(MJCF / "flamy.xml")
    root = tree.getroot()
    comp = root.find("compiler")
    comp.set("meshdir", str((MJCF / comp.get("meshdir", "../meshes")).resolve()))
    base = root.find(".//body[@name='base_link']")
    old = base.find("body[@name='stand']")
    if old is None:
        raise RuntimeError("flamy.xml has no rear stand to replace")
    idx = list(base).index(old)
    base.remove(old)
    rear = ET.fromstring(LEGACY_STAND)
    base.insert(idx, rear)                      # same place: joint indices do not move
    for cust in root.findall("custom"):         # a swing leg, not a parking leg
        for n in cust.findall("numeric[@name='stand_park_only']"):
            cust.remove(n)
    for g in base.findall("geom"):              # the parking leg's bracket, servo and rear guard are not on this robot
        if g.get("name") in ("col_stand_bracket", "col_rear_guard"):
            base.remove(g)
        elif g.get("name") == "col_servo":
            g.set("pos", "-0.033 0 0.01"); g.set("size", "0.01 0.018 0.02")
    front = ET.fromstring(ET.tostring(rear))
    front.set("name", "front_stand")
    front.set("pos", _mirror_vec(front.get("pos")))
    for el in list(front):
        if el.tag == "joint":
            el.set("name", "front_stand_joint")
            el.set("axis", "0 1 0")
        elif el.tag == "inertial":
            el.set("pos", _mirror_vec(el.get("pos")))
            if el.get("fullinertia"):   # ixy, ixz flip sign under x -> -x
                I = [float(x) for x in el.get("fullinertia").split()]
                I[3], I[4] = -I[3], -I[4]
                el.set("fullinertia", " ".join(repr(x) for x in I))
        elif el.tag == "geom" and el.get("type") == "mesh":
            front.remove(el)
        elif el.tag in ("geom", "site"):
            el.set("name", "front_" + el.get("name"))
            if el.get("fromto"):
                el.set("fromto", _mirror_vec(el.get("fromto")))
            if el.get("pos"):
                el.set("pos", _mirror_vec(el.get("pos")))
    base.append(front)
    act = root.find("actuator")
    servo = act.find("position[@name='stand_servo']")
    for k, v in LEGACY_SERVO.items():
        servo.set(k, v)
    fs = ET.fromstring(ET.tostring(servo))
    fs.set("name", "front_stand_servo")
    fs.set("joint", "front_stand_joint")
    act.append(fs)
    sens = root.find("sensor")
    for tag, name, attr, val in (("jointpos", "front_stand_pos", "joint", "front_stand_joint"),
                                 ("jointvel", "front_stand_vel", "joint", "front_stand_joint"),
                                 ("actuatorfrc", "front_stand_torque", "actuator", "front_stand_servo"),
                                 ("touch", "front_stand_touch", "site", "front_stand_foot")):
        ET.SubElement(sens, tag, {"name": name, attr: val})
    robot = os.path.join(out_dir, "flamy_front.xml")
    tree.write(robot)
    scene = (MJCF / "scene.xml").read_text()
    scene = re.sub(r'<include file="flamy.xml"\s*/>', '<include file="flamy_front.xml"/>', scene)
    path = os.path.join(out_dir, "scene_front.xml")
    Path(path).write_text(scene)
    return path


class FrontScene:
    """Context manager: a temp dir with the fake front-stand scene."""

    def __enter__(self) -> str:
        self._tmp = tempfile.TemporaryDirectory()
        return write_front_scene(self._tmp.name)

    def __exit__(self, *exc) -> None:
        self._tmp.cleanup()
