"""LQR synthesis for Flamy from the MuJoCo model, mapped onto the cascaded FWP1 param table.

    python3 robots/flamy/training/lqr.py [--phone-g 174] [--json]

1. Settle the MJCF robot upright on the floor (pose held), linearise one physics step with
   mujoco.mjd_transitionFD, and compose 5 steps -> the 200 Hz control period (ZOH).
2. Keep the sagittal states [pitch, pitch_rate, v_x, wheel rates] and add the firmware's own
   states: v_w (commanded common wheel speed, integrated from a_cmd) and z = integral of v_w.
   Input = a_cmd (common wheel acceleration, m/s^2), exactly what the firmware outputs.
3. Solve the discrete LQR on the full state, then optimise the *structured* gain the firmware can
   implement (feedback on pitch, pitch_rate, v_w, z only) by minimising the same quadratic cost.
4. Map:  kp_pitch = -K_th*pi/180, kd_pitch = -K_thd*pi/180,
         kp_speed = -K_v/(1000*kp_pitch), ki_speed = -K_z/(1000*kp_pitch).
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np
import mujoco
from scipy import linalg, optimize

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)                               # robots/flamy
MJCF = os.path.join(PKG, "mjcf", "scene.xml")
RESULTS = os.path.join(HERE, "results")
CTRL_DT = 0.005
WHEEL_R = 0.045


def settle(m, d, phone_g=None):
    mujoco.mj_resetDataKeyframe(m, d, 0) if m.nkey else mujoco.mj_resetData(m, d)
    d.ctrl[:] = 0
    q_up = np.array([1.0, 0, 0, 0])
    for _ in range(800):
        mujoco.mj_step(m, d)
        d.qpos[3:7] = q_up
        d.qvel[:2] = 0
        d.qvel[3:6] = 0
        d.qvel[6:8] = 0
    d.qvel[:] = 0
    mujoco.mj_forward(m, d)


def set_phone(m, delta_g):
    """Add delta_g grams at the phone site (same as FlamySim.set_phone_mass)."""
    if not delta_g:
        return
    b = m.body("base_link").id
    dm = delta_g / 1000.0
    d0 = mujoco.MjData(m)            # phone site in the base_link frame (it rides the neck_tilt body)
    mujoco.mj_forward(m, d0)
    pp = d0.xmat[b].reshape(3, 3).T @ (d0.site_xpos[m.site("phone").id] - d0.xpos[b])
    m0, c0 = float(m.body_mass[b]), m.body_ipos[b].copy()
    R = np.zeros(9); mujoco.mju_quat2Mat(R, m.body_iquat[b]); R = R.reshape(3, 3)
    I0 = R @ np.diag(m.body_inertia[b]) @ R.T
    M = m0 + dm; c = (m0 * c0 + dm * pp) / M
    I = np.zeros((3, 3))
    for mass, pos, Ic in ((m0, c0, I0), (dm, pp, np.zeros((3, 3)))):
        r = pos - c; I += Ic + mass * (r @ r * np.eye(3) - np.outer(r, r))
    w, V = np.linalg.eigh(I)
    if np.linalg.det(V) < 0:
        V[:, 0] *= -1
    q = np.zeros(4); mujoco.mju_mat2Quat(q, V.reshape(-1))
    m.body_mass[b], m.body_ipos[b], m.body_inertia[b], m.body_iquat[b] = M, c, w, q


def linearize(phone_delta_g=0.0, mjcf=MJCF):
    m = mujoco.MjModel.from_xml_path(mjcf)
    set_phone(m, phone_delta_g)
    d = mujoco.MjData(m)
    mujoco.mj_setConst(m, d)
    settle(m, d)
    nv, na, nu = m.nv, m.na, m.nu
    A = np.zeros((2 * nv + na, 2 * nv + na)); B = np.zeros((2 * nv + na, nu))
    mujoco.mjd_transitionFD(m, d, 1e-6, True, A, B, None, None)
    # compose to the control period with ZOH
    n = int(round(CTRL_DT / m.opt.timestep))
    Ad = np.linalg.matrix_power(A, n)
    Bd = sum(np.linalg.matrix_power(A, k) for k in range(n)) @ B
    # sagittal reduction. tangent-space state: [dq (nv), dqdot (nv)]; free joint dq: 0..2 pos, 3..5 rot
    idx = [4, nv + 4, nv + 0, nv + 6, nv + 7]          # pitch, pitch rate, vx, wl, wr
    Ar = Ad[np.ix_(idx, idx)]
    wheels = [m.actuator(n).id for n in ("left_motor", "right_motor")]   # not the stand servo
    Br = Bd[idx][:, wheels].sum(axis=1, keepdims=True)   # common wheel speed command (rad/s)
    return Ar, Br, m


def augment(Ar, Br):
    """States [th, thd, vx, wl, wr, v_w, z]; input a (m/s^2).  ctrl = v_w / r on both wheels."""
    n = Ar.shape[0]
    A = np.zeros((n + 2, n + 2)); B = np.zeros((n + 2, 1))
    A[:n, :n] = Ar
    A[:n, n] = Br[:, 0] / WHEEL_R                         # v_w drives the velocity servos
    A[n, n] = 1.0; B[n, 0] = CTRL_DT                      # v_w += a dt
    A[n + 1, n + 1] = 1.0; A[n + 1, n] = CTRL_DT          # z += v_w dt
    B[:n, 0] = Br[:, 0] / WHEEL_R * CTRL_DT * 0.5         # half-step effect of the new a within ZOH
    return A, B


def default_weights():
    # Bryson: 1/max^2 for [pitch rad, pitch rate, vx, wl, wr, v_w, z]; input a (m/s^2)
    q = np.array([1 / 0.03 ** 2, 1 / 0.6 ** 2, 1 / 0.4 ** 2, 0, 0, 1 / 0.25 ** 2, 1 / 1.0 ** 2])
    return np.diag(q), np.array([[1 / 4.0 ** 2]])


def lqr(A, B, Q, R):
    P = linalg.solve_discrete_are(A, B, Q, R)
    K = np.linalg.solve(R + B.T @ P @ B, B.T @ P @ A)
    return K, P


STRUCT = [0, 1, 5, 6]          # firmware-measurable: pitch, pitch rate, v_w, z


def cost(Ks, A, B, Q, R, X0):
    K = np.zeros((1, A.shape[0])); K[0, STRUCT] = Ks
    Acl = A - B @ K
    if np.max(np.abs(np.linalg.eigvals(Acl))) >= 0.9995:
        return 1e12
    Pk = linalg.solve_discrete_lyapunov(Acl.T, Q + K.T @ R @ K)
    return float(np.trace(Pk @ X0))


def to_params(Ks):
    k_th, k_thd, k_v, k_z = Ks
    kp_pitch = -k_th * math.pi / 180.0
    kd_pitch = -k_thd * math.pi / 180.0
    kp_speed = -k_v / (1000.0 * kp_pitch)
    ki_speed = -k_z / (1000.0 * kp_pitch)
    return dict(kp_pitch=kp_pitch, kd_pitch=kd_pitch, kp_speed=kp_speed, ki_speed=ki_speed)


def synthesize(phone_delta_g=0.0, q_scale=None, progress_cb=None):
    Ar, Br, m = linearize(phone_delta_g)
    A, B = augment(Ar, Br)
    Q, R = default_weights()
    if q_scale:
        Q = Q * np.diag(q_scale)
    K, _ = lqr(A, B, Q, R)
    if progress_cb:
        progress_cb(0.4, {"stage": "lqr", "K_full": K[0].round(4).tolist()})
    # initial structured gain: substitute vx ~ v_w + r*thd, wheel rates ~ v_w/r + thd... -> fold into v_w/thd
    k0 = np.array([K[0, 0], K[0, 1] + K[0, 2] * WHEEL_R, K[0, 5] + K[0, 2] + (K[0, 3] + K[0, 4]) / WHEEL_R, K[0, 6]])
    X0 = np.diag([0.05 ** 2, 0.3 ** 2, 0.1 ** 2, 1.0, 1.0, 0.1 ** 2, 0.05 ** 2])
    res = optimize.minimize(cost, k0, args=(A, B, Q, R, X0), method="Nelder-Mead",
                            options=dict(maxiter=4000, xatol=1e-6, fatol=1e-9))
    Ks = res.x
    Kfull = np.zeros((1, A.shape[0])); Kfull[0, STRUCT] = Ks
    eig = np.linalg.eigvals(A - B @ Kfull)
    ol = np.linalg.eigvals(Ar)
    params = to_params(Ks)
    out = dict(
        params={k: round(float(v), 5) for k, v in params.items()},
        K_full=K[0].tolist(), K_structured=Ks.tolist(),
        open_loop_unstable_pole_hz=float(max(np.log(np.abs(ol))) / CTRL_DT / (2 * math.pi)),
        closed_loop_max_abs_eig=float(max(abs(eig))),
        closed_loop_poles_s=[complex(np.log(e) / CTRL_DT) for e in eig if abs(e) > 1e-9],
        structured_cost=float(res.fun), phone_delta_g=phone_delta_g,
    )
    if progress_cb:
        progress_cb(1.0, {"stage": "done", **out["params"]})
    return out


def main():
    dg = 0.0
    if "--phone-g" in sys.argv:
        dg = float(sys.argv[sys.argv.index("--phone-g") + 1]) - 174.0
    out = synthesize(dg)
    if "--json" in sys.argv:
        print(json.dumps({k: (v if not isinstance(v, list) or not v or not isinstance(v[0], complex) else [str(x) for x in v])
                          for k, v in out.items()}, indent=2))
        return
    print("open-loop unstable pole: %.2f Hz (time constant %.0f ms)" % (out["open_loop_unstable_pole_hz"],
                                                                      1000 / (2 * math.pi * out["open_loop_unstable_pole_hz"])))
    print("full LQR K [th, thd, vx, wl, wr, v_w, z] =", np.round(out["K_full"], 4))
    print("structured K [th, thd, v_w, z] =", np.round(out["K_structured"], 4), " max|eig| = %.4f" % out["closed_loop_max_abs_eig"])
    print("closed-loop poles (1/s):", ", ".join(f"{p.real:.1f}{p.imag:+.1f}j" for p in out["closed_loop_poles_s"]))
    print("mapped params:", out["params"])
    os.makedirs(RESULTS, exist_ok=True)
    with open(os.path.join(RESULTS, "lqr.json"), "w") as f:
        json.dump(dict(out, closed_loop_poles_s=[str(p) for p in out["closed_loop_poles_s"]]), f, indent=2)


if __name__ == "__main__":
    main()
