"""Renders of the Flamy 1 body shell (uses the software renderer of robots/flamy/cad/render.py).

    freecadcmd robots/flamy_dc/cad/body/build_body.py          # first: writes ../build/body_<head>/
    python3 robots/flamy_dc/cad/body/render_body.py            # all views -> body/renders/*.png
    python3 robots/flamy_dc/cad/body/render_body.py lock_front34 magsafe_head
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
CAD = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(CAD)), "flamy", "cad"))
import render as R  # noqa: E402

R.HERE = CAD                                   # part sets live in robots/flamy_dc/cad/build/
R.OUT = os.path.join(HERE, "renders")
MP = os.path.join(CAD, "build", "body_render_params.json")
os.makedirs(os.path.dirname(MP), exist_ok=True)
json.dump(dict(params=dict(wheel_d=100.0), joints={}), open(MP, "w"))
R.MP_FILE = MP

_load = R.load_scene
HIDE = []


def load_scene(explode=0.0, pose=None):
    """As render.load_scene, with a list of part-name fragments to leave out (cut-away views)."""
    man_fn = os.path.join(R.HERE, "build", "parts%s.json" % R.BUILD)
    man = json.load(open(man_fn))
    keep = [p for p in man if not any(h in p["name"] for h in HIDE)]
    tmp = man_fn.replace(".json", "_view.json")
    json.dump(keep, open(tmp, "w"))
    b = R.BUILD
    try:
        os.path.exists(tmp)
        R.BUILD = b + "_view"
        # the meshes stay in the original folder
        link = os.path.join(R.HERE, "build", "parts" + R.BUILD)
        if not os.path.exists(link):
            os.symlink(os.path.join(R.HERE, "build", "parts" + b), link)
        return _load(explode, pose)
    finally:
        R.BUILD = b


R.load_scene = load_scene

VIEWS = {
    "lock_front34": dict(set="lock", az=32, el=12, dist=1000),
    "lock_rear34": dict(set="lock", az=212, el=14, dist=1000),
    "lock_side": dict(set="lock", az=90, el=3, dist=1000),
    "lock_exploded": dict(set="lock", az=38, el=14, dist=1750, explode=1.0),
    "lock_inside": dict(set="lock", az=18, el=10, dist=620, target=[0, 0, 30], hide=["shell_front", "visor"]),
    "lock_inside_rear": dict(set="lock", az=198, el=10, dist=620, target=[0, 0, 30], hide=["shell_rear", "power_switch"]),
    "lock_inside_side": dict(set="lock", az=100, el=6, dist=640, target=[0, 0, 40], hide=["shell", "visor", "left_", "motor_L"]),
    "lock_inside_full": dict(set="lock", az=30, el=12, dist=1000, hide=["shell", "visor", "neck_turret", "neck_stalk", "neck_hood"]),
    "wheel_drive": dict(set="lock", az=62, el=16, dist=560, target=[0, 75, 0], explode=1.0,
                        hide=["shell", "visor", "shelf", "battery", "imu", "buck", "esp32", "drv", "power", "tail", "neck", "pan_", "tilt_",
                              "case_mount", "holder", "phone", "iphone", "face", "wiring", "right_", "motor_R"]),
    "lock_parked": dict(set="lock_taildown", az=122, el=8, dist=1000, back_deg=10.0),
    "magsafe_front34": dict(set="magsafe", az=32, el=12, dist=1000),
    "magsafe_rear34": dict(set="magsafe", az=212, el=14, dist=1000),
    "magsafe_inside": dict(set="magsafe", az=18, el=10, dist=620, target=[0, 0, 30], hide=["shell_front", "visor"]),
    "magsafe_inside_full": dict(set="magsafe", az=30, el=12, dist=1000, hide=["shell", "visor", "neck_turret", "neck_stalk", "neck_hood"]),
    "magsafe_exploded": dict(set="magsafe", az=38, el=14, dist=1750, explode=1.0),
    "magsafe_head": dict(set="magsafe", az=205, el=14, dist=520, target=[10, 0, 222]),
    "magsafe_head_open": dict(set="magsafe", az=38, el=14, dist=520, target=[10, 0, 222], hide=["iphone", "face_eyes"]),
}

if __name__ == "__main__":
    for nm in (sys.argv[1:] or list(VIEWS)):
        v = dict(VIEWS[nm]); v["name"] = nm
        R.BUILD = "_x"                                           # parts_x -> body_<set>
        for ext in ("", ".json"):
            dst = os.path.join(CAD, "build", "parts_x" + ext)
            if os.path.islink(dst):
                os.unlink(dst)
            os.symlink(os.path.join(CAD, "build", "body_" + v["set"] + ext), dst)
        HIDE[:] = v.get("hide", [])
        if "back_deg" in v:
            v["q_deg"] = 0.0
        R.PREFIX = "flamy1_body"
        print(R.render(v, explode=v.get("explode", 0.0), fname="flamy1_body_%s.png" % nm))
