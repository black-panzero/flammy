"""Rover geometry: the single source of the parametric dimensions and the kinematic tree.

Pure Python (no FreeCAD), imported by build_rover.py (under freecadcmd), export_models.py and the
renderer, so the CAD, the URDF and the MJCF can never disagree about where a joint is.

Frame (REP-103): base_link origin on the centreline at the bogie-pivot height, x forward (mast /
camera side), y left, z up.  Millimetres here; exporters convert to metres.

Suspension (per side): a FRONT and a REAR inverted-V bogie pivot on the body side at their apex.
Each V leg ends in a pivoting wheel carrier:
  pair_layout = "dual":   (default, the evaluated design) a lorry-style DUAL wheel set: 2 tyres side by
                          side on the two shaft stubs of ONE dual-shaft TT gear motor (robots/parts/tt_motor) that
                          stands upright in the gap between the tyres; its carrier ROLLS about x on the leg-end pin.
                          The bogie leg comes down into that gap, so carrier centre = leg plane = track/2.
  pair_layout = "tandem": (legacy, not evaluated) 2 wheels fore-aft on a beam that pitches about y.
All suspension joints are passive.  Bogie joints: axis -y, + = nose up.  Dual carrier (pair) joints:
axis +x on both sides, + = right-hand about +x (the tyre at larger y, i.e. the left tyre, goes up).

Bogie tie (bogie_tie = True, the default): per side ONE pre-tensioned cable couples the front and the rear bogie.
It runs from a post 24 mm above the front bogie hub, back along the body flank to a sheave on the rear of the body,
round it, and forward to a post 16 mm above the rear bogie hub, with a soft extension spring in series.  The cable
pulls BOTH posts backwards, so it puts a nose-up torque T x arm on both bogies (front 24 mm, rear 16 mm) and the
two torques share one tension: an elastic coupling of q_front + q_rear.  Why a preload and not a rigid coupling:
README design note 7.  The rigid joint couplings that were evaluated (and rejected) are kept as `differential`
for comparison runs (MuJoCo equality constraints, URDF <mimic>): none (default) | lr_bar | fr_link | fr_cross |
diagonal (see DIFFERENTIALS).
"""
import math
import os

P = dict(
    pair_layout=os.environ.get("ROVER_PAIR_LAYOUT", "dual"),     # dual | tandem (legacy)
    # wheels
    wheel_d=56.0, wheel_w=22.0,
    track=float(os.environ.get("ROVER_TRACK", 284.0)),          # left-right distance of the dual-set centres
    # dual carrier: tyre inner faces dual_gap apart.  The gap holds ONE dual-shaft TT gear motor (18.8 mm housing,
    # upright, a tyre on each shaft stub), its mount plate and bolt heads, and the carrier's roll tubes fore and aft
    # of the gearbox ON the axle line; the leg ends in a boss beside the carrier, a 3 mm pin runs into the tube.
    dual_gap=36.0,
    pair_pivot_h=0.0,                # carrier roll pin above the axle line: 0 = on it (max roll stability)
    pair_pitch=62.0,                 # wheel centre spacing on one beam (tandem only)
    # inverted-V bogie
    leg_span=130.0,                  # distance between the two carrier pivots of one V
    apex_h=56.0,                     # V apex (body pivot) above the carrier pivots (apex stays 84 mm up)
    bogie_spacing=260.0,             # front apex x - rear apex x
    # body (base frame z = 0 at the bogie pivots)
    body_l=380.0, body_w=180.0, body_h=70.0,
    body_z0=-14.0,                   # body underside (base frame): pivots sit low on the body side
    wall=2.0, corner_r=26.0,
    # lateral planes (|y|, mm); dual: bogie legs run in the plane of the carrier centre (= track/2)
    bogie_y=142.0,                   # bogie hub / legs mid-plane (on a printed outrigger from the body side)
    beam_y=142.0,                    # carrier pivot plane (= track / 2: inner tyre face 96 mm off centre)
    # joint limits (deg)
    bogie_range=35.0, pair_range=32.0, pair_roll_range=20.0,
    # phone mast
    mast_x=150.0, mast_h=62.0, phone_tilt=12.0,
    phone_h=146.7, phone_w=71.5, phone_t=7.65, phone_mass=174.0,
    # masses / materials
    pla_density=1.24e-3, tpu_density=1.21e-3, infill=0.20, shell=0.8,
    motor_mass=30.6, battery_mass=95.0,
    # one TT gear motor 1:120 per dual set (6 V: ~90 rpm no-load, ~0.19 N m stall), both tyres on its shaft
    motor_ratio=120, motor_no_load_rpm=90.0, motor_stall_nm=0.19,
    motor_rotor_reflected=8.6e-4,    # kg m^2 per motor at the shaft: 130-size rotor ~0.6 g cm^2 x (ratio 120)^2
    leg_boss_in=31.0,                # dual: leg-end boss centre this far towards the apex from the carrier centre
    # bogie tie (pre-tensioned cable + spring, per side; see the module docstring and README note 7)
    bogie_tie=os.environ.get("ROVER_BOGIE_TIE", "1") not in ("0", "false", "off"),
    tie_arm_f=24.0,                  # cable post above the FRONT bogie hub (radius on the bogie lever)
    tie_arm_r=16.0,                  # cable post above the REAR bogie hub
    tie_y=106.0,                     # |y| of the cable plane: inboard of where an upright TT motor can swing (bogie pitch + carrier roll)
    tie_pulley_x=-175.0,             # sheave axle (along y) on a post from the rear of the body side
    tie_k=0.10,                      # N/mm, extension spring rate in series with the cable
    tie_preload=3.0,                 # N, cable tension at zero joint angles (set with the turnbuckle)
    # rigid joint couplings, evaluated and rejected (README note 7); none = independent bogies
    differential=os.environ.get("ROVER_DIFF", "none"),
)
if P["pair_layout"] == "tandem" and not os.environ.get("ROVER_GEOM"):   # legacy tandem numbers
    P.update(wheel_w=20.0, track=float(os.environ.get("ROVER_TRACK", 280.0)), pair_pivot_h=4.0, apex_h=52.0,
             leg_span=140.0, bogie_spacing=276.0, bogie_y=106.0, beam_y=116.0)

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


def dual():
    return P["pair_layout"] != "tandem"


def pair_range_deg():
    return P["pair_roll_range"] if dual() else P["pair_range"]


def dual_offset():
    """Lateral distance of each tyre centre from the carrier centre (dual)."""
    return (P["wheel_w"] + P["dual_gap"]) / 2.0


def wheel_offsets():
    """Wheel centres relative to the pair pivot, (dx, dy_outboard, dz), first = front / outer."""
    hp = P["pair_pivot_h"]
    if P["pair_layout"] == "dual":
        o = dual_offset()
        return [(0.0, o, -hp), (0.0, -o, -hp)]
    return [(P["pair_pitch"] / 2.0, 0.0, -hp), (-P["pair_pitch"] / 2.0, 0.0, -hp)]


def tree():
    """Kinematic tree, ordered so every parent precedes its children.

    Returns a list of dicts: name (link), parent, joint, jtype, xyz (mm, in parent link frame),
    abs (mm, base frame at zero pose), axis, range (rad) or None, kind, side (+1/-1)."""
    out = [dict(name="base_link", parent=None, joint=None, jtype=None, xyz=(0, 0, 0), abs=(0, 0, 0),
                axis=None, range=None, kind="base", side=0)]
    yw = P["track"] / 2.0
    pair_axis = (1, 0, 0) if dual() else (0, -1, 0)    # dual: roll, same axis both sides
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
                                abs=pabs, axis=pair_axis, range=math.radians(pair_range_deg()), kind="pair", side=s))
                for (dx, dyo, dz) in wheel_offsets():
                    k += 1
                    wl = f"{sname}_wheel_{k}"
                    wxyz = (dx, s * (yw - P["beam_y"] + dyo), dz)
                    wabs = tuple(pabs[i] + wxyz[i] for i in range(3))
                    out.append(dict(name=wl, parent=pair + "_link", joint=wl + "_joint", jtype="continuous", xyz=wxyz,
                                    abs=wabs, axis=(0, 1, 0), range=None, kind="wheel", side=s))
                    wheel_idx[wl] = k
    return out


# rigid bogie couplings: (slave joint, master joint, multiplier): q_slave = mult x q_master
DIFFERENTIALS = {
    "none": [],
    # left/right rocker bars over the body (front bar couples the front bogies, rear bar the rear ones)
    "lr_bar": [("right_front_bogie", "left_front_bogie", -1.0), ("right_rear_bogie", "left_rear_bogie", -1.0)],
    # same side, parallel link: front and rear bogie pitch together
    "fr_link": [("left_rear_bogie", "left_front_bogie", 1.0), ("right_rear_bogie", "right_front_bogie", 1.0)],
    # same side, crossed link: front nose-up drives the rear nose-down
    "fr_cross": [("left_rear_bogie", "left_front_bogie", -1.0), ("right_rear_bogie", "right_front_bogie", -1.0)],
    # diagonal bars: left front <-> right rear, right front <-> left rear
    "diagonal": [("right_rear_bogie", "left_front_bogie", -1.0), ("left_rear_bogie", "right_front_bogie", -1.0)],
}


def differential_pairs():
    return DIFFERENTIALS[P["differential"]]


def tie_on():
    return bool(P.get("bogie_tie")) and dual()


def tie_points(side=1):
    """Bogie tie cable path for one side (mm).  Returns dict with the two bogie posts in their bogie link frames
    (front, rear) and the four path points in the base frame at zero pose: A (front post), P1 / P2 (where the
    cable leaves / meets the sheave), B (rear post).  The sheave axle is along y, radius = (arm_f - arm_r) / 2."""
    s = side
    zc = 0.5 * (P["tie_arm_f"] + P["tie_arm_r"])
    r = 0.5 * (P["tie_arm_f"] - P["tie_arm_r"])
    dy = s * (P["tie_y"] - P["bogie_y"])
    bx = P["bogie_spacing"] / 2.0
    A = (bx, s * P["tie_y"], P["tie_arm_f"])
    B = (-bx, s * P["tie_y"], P["tie_arm_r"])
    P1 = (P["tie_pulley_x"], s * P["tie_y"], zc + r)
    P2 = (P["tie_pulley_x"], s * P["tie_y"], zc - r)
    return dict(front=(0.0, dy, P["tie_arm_f"]), rear=(0.0, dy, P["tie_arm_r"]), A=A, P1=P1, P2=P2, B=B,
                pulley=(P["tie_pulley_x"], s * P["tie_y"], zc), pulley_r=r)


def tie_length0():
    """Straight-segment cable length A-P1-P2-B at zero pose (mm), the way MuJoCo measures the site path."""
    t = tie_points()
    d = lambda a, b: math.dist(a, b)
    return d(t["A"], t["P1"]) + d(t["P1"], t["P2"]) + d(t["P2"], t["B"])


def tie_free_length():
    """Spring-slack path length: tension = tie_k x (L - L_free) when L > L_free, else 0."""
    return tie_length0() - P["tie_preload"] / P["tie_k"]


def joint_order():
    """Manifest `joints:` order: 4 bogies, then 8 pairs (left first, front first)."""
    t = tree()
    return [n["joint"] for n in t if n["kind"] == "bogie"] + [n["joint"] for n in t if n["kind"] == "pair"]


if __name__ == "__main__":
    for n in tree():
        print(f"{n['name']:40s} {str(n['joint']):36s} abs=({n['abs'][0]:7.1f},{n['abs'][1]:7.1f},{n['abs'][2]:7.1f})")
    print("apex height above ground", apex_ground_z())
    xs = sorted({round(n["abs"][0], 1) for n in tree() if n["kind"] == "wheel"})
    ys = sorted({round(n["abs"][1], 1) for n in tree() if n["kind"] == "wheel" and n["side"] > 0})
    print("wheel x positions", xs, " left wheel y", ys, " length", max(xs) - min(xs) + P["wheel_d"],
          " width", 2 * max(ys) + P["wheel_w"])
    print(joint_order())
