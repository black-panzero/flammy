"""Rover geometry: the single source of the parametric dimensions and the kinematic tree.

Pure Python (no FreeCAD), imported by build_rover.py (under freecadcmd), export_models.py and the
renderer, so the CAD, the URDF and the MJCF can never disagree about where a joint is.

Frame (REP-103): base_link origin on the centreline at the bogie-pivot height, x forward (mast /
camera side), y left, z up.  Millimetres here; exporters convert to metres.

Suspension (per side): a FRONT and a REAR inverted-V bogie pivot on the body side at their apex.
Each V leg ends in a pivoting wheel-pair beam:
  pair_layout = "tandem": 2 wheels fore-aft on the beam, beam pitches about y (default)
  pair_layout = "dual":   2 wheels side by side on one beam, beam rolls about x
All suspension joints are passive.  Joint sign: + = nose up (axis -y for pitch joints).
"""
import math
import os

P = dict(
    pair_layout=os.environ.get("ROVER_PAIR_LAYOUT", "tandem"),   # tandem | dual
    # wheels
    wheel_d=56.0, wheel_w=20.0,
    track=float(os.environ.get("ROVER_TRACK", 280.0)),          # left-right wheel centre distance
    # tandem pair beam
    pair_pitch=62.0,                 # wheel centre spacing on one beam (tandem)
    dual_gap=4.0,                    # tyre-to-tyre gap (dual)
    pair_pivot_h=4.0,                # beam pivot above the wheel axles (low: no wheelie under traction)
    # inverted-V bogie
    leg_span=140.0,                  # distance between the two pair pivots of one V
    apex_h=52.0,                     # V apex (body pivot) above the pair pivots
    bogie_spacing=276.0,             # front apex x - rear apex x
    # body (base frame z = 0 at the bogie pivots)
    body_l=380.0, body_w=180.0, body_h=70.0,
    body_z0=-14.0,                   # body underside (base frame): pivots sit low on the body side
    wall=2.0, corner_r=26.0,
    # lateral planes (|y|, mm)
    bogie_y=106.0,                   # bogie hub / legs mid-plane
    beam_y=116.0,                    # pair beam plate mid-plane
    # joint limits (deg)
    bogie_range=35.0, pair_range=32.0,
    # phone mast
    mast_x=150.0, mast_h=62.0, phone_tilt=12.0,
    phone_h=146.7, phone_w=71.5, phone_t=7.65, phone_mass=174.0,
    # masses / materials
    pla_density=1.24e-3, tpu_density=1.21e-3, infill=0.20, shell=0.8,
    n20_mass=12.0, battery_mass=95.0,
    n20_rotor_reflected=2.0e-5,      # kg m^2: N20 rotor ~0.8 g cm^2 x (ratio 50)^2, seen at the wheel
)

if os.environ.get("ROVER_GEOM"):            # JSON overrides for design sweeps
    import json as _json
    P.update(_json.loads(os.environ["ROVER_GEOM"]))

SIDES = (("left", 1), ("right", -1))
FB = (("front", 1), ("rear", -1))


def wheel_r():
    return P["wheel_d"] / 2.0


def apex_ground_z():
    """Height of the bogie pivots (= base_link origin) above flat ground at zero joint angles."""
    return wheel_r() + P["pair_pivot_h"] + P["apex_h"]


def wheel_offsets():
    """Wheel centres relative to the pair pivot, (dx, dy_outboard, dz), first = front / outer."""
    hp = P["pair_pivot_h"]
    if P["pair_layout"] == "dual":
        o = (P["wheel_w"] + P["dual_gap"]) / 2.0
        return [(0.0, o, -hp), (0.0, -o, -hp)]
    return [(P["pair_pitch"] / 2.0, 0.0, -hp), (-P["pair_pitch"] / 2.0, 0.0, -hp)]


def tree():
    """Kinematic tree, ordered so every parent precedes its children.

    Returns a list of dicts: name (link), parent, joint, jtype, xyz (mm, in parent link frame),
    abs (mm, base frame at zero pose), axis, range (rad) or None, kind, side (+1/-1)."""
    out = [dict(name="base_link", parent=None, joint=None, jtype=None, xyz=(0, 0, 0), abs=(0, 0, 0),
                axis=None, range=None, kind="base", side=0)]
    yw = P["track"] / 2.0
    pair_axis = (0, -1, 0) if P["pair_layout"] == "tandem" else (1, 0, 0)
    wheel_idx = {}
    for sname, s in SIDES:
        k = 0
        for fname, f in FB:
            bx = f * P["bogie_spacing"] / 2.0
            bogie = f"{sname}_{fname}_bogie"
            babs = (bx, s * P["bogie_y"], 0.0)
            out.append(dict(name=bogie + "_link", parent="base_link", joint=bogie, jtype="revolute", xyz=babs,
                            abs=babs, axis=(0, -1, 0), range=math.radians(P["bogie_range"]), kind="bogie", side=s))
            for pname, pf in FB:
                pair = f"{bogie}_{pname}_pair"
                pxyz = (pf * P["leg_span"] / 2.0, s * (P["beam_y"] - P["bogie_y"]), -P["apex_h"])
                pabs = tuple(babs[i] + pxyz[i] for i in range(3))
                out.append(dict(name=pair + "_link", parent=bogie + "_link", joint=pair, jtype="revolute", xyz=pxyz,
                                abs=pabs, axis=pair_axis, range=math.radians(P["pair_range"]), kind="pair", side=s))
                for (dx, dyo, dz) in wheel_offsets():
                    k += 1
                    wl = f"{sname}_wheel_{k}"
                    wxyz = (dx, s * (yw - P["beam_y"] + dyo), dz)
                    wabs = tuple(pabs[i] + wxyz[i] for i in range(3))
                    out.append(dict(name=wl, parent=pair + "_link", joint=wl + "_joint", jtype="continuous", xyz=wxyz,
                                    abs=wabs, axis=(0, 1, 0), range=None, kind="wheel", side=s))
                    wheel_idx[wl] = k
    return out


def joint_order():
    """Manifest `joints:` order: 4 bogies, then 8 pairs (left first, front first)."""
    t = tree()
    return [n["joint"] for n in t if n["kind"] == "bogie"] + [n["joint"] for n in t if n["kind"] == "pair"]


if __name__ == "__main__":
    for n in tree():
        print(f"{n['name']:40s} {str(n['joint']):36s} abs=({n['abs'][0]:7.1f},{n['abs'][1]:7.1f},{n['abs'][2]:7.1f})")
    print("apex height above ground", apex_ground_z())
    print(joint_order())
