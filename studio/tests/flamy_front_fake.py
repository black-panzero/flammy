"""Fake Flamy model with a front kickstand, for testing the sim / skill code before the CAD has one.

Clones the rear `stand` body of robots/flamy/mjcf/flamy.xml into a mirrored `front_stand` body (pivot x -> -x,
hinge axis +y so + swings the leg forward/down, collision geoms mirrored, no visual mesh) with a
`front_stand_servo` like `stand_servo`, plus the front_stand_pos/vel/torque/touch sensors. Whatever the CAD
currently generates for the rear stand is reused, so the fake follows mass / geometry changes of either drive model.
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


def write_front_scene(out_dir: str) -> str:
    """Write flamy_front.xml + scene_front.xml into out_dir; returns the scene path."""
    tree = ET.parse(MJCF / "flamy.xml")
    root = tree.getroot()
    comp = root.find("compiler")
    comp.set("meshdir", str((MJCF / comp.get("meshdir", "../meshes")).resolve()))
    base = root.find(".//body[@name='base_link']")
    rear = base.find("body[@name='stand']")
    if rear is None:
        raise RuntimeError("flamy.xml has no rear stand to mirror")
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
