"""Pre-print inspection of the Flamy 3 (locked holder) print files.

    python3 robots/flamy_dc/cad/body/inspect_print.py            # after build_body.py

Checks every STL in print/ that the locked robot needs, in the orientation it prints in, and writes
  print_inspection_lock.json                    all numbers
  ../../../flamy_shell/docs/PRINT_INSPECTION.md the report

This is a geometric check of the files, done by a program. It is not a certification: nothing here has been
printed or measured, and a pass means "no reason found in the file not to print it", nothing more.

Checks (limits in LIMITS):
  mesh       watertight (every edge shared by exactly two facets), outward normals, no zero-area facets, one body
  bed        fits the bed, rests on z = 0, contact area, how tall it stands on that contact
  overhang   area steeper than 45 deg from vertical that is not on the bed; flat ceilings and their widest span
  wall       thinnest wall: rays cast inward from 700 surface points, distance to the first face that looks back
"""
import json
import math
import os
import struct

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
LIMITS = dict(bed_mm=(220.0, 220.0, 250.0), wall_fail_mm=0.8, wall_warn_mm=1.2, bridge_warn_mm=12.0, bridge_fail_mm=30.0,
              slope_warn_mm2=40.0, slope_fail_mm2=400.0, slender_warn=6.0, contact_warn_mm2=60.0, rays=700)
RNG = np.random.default_rng(7)


def read_stl(path):
    with open(path, "rb") as f:
        f.read(80)
        n = struct.unpack("<I", f.read(4))[0]
        a = np.frombuffer(f.read(n * 50), dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    return a["v"].astype(np.float64)


def components(n, pairs):
    parent = np.arange(n)

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    for a, b in pairs:
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[ra] = rb
    return np.array([find(i) for i in range(n)])


def inspect(tris):
    r = {}
    key = np.round(tris.reshape(-1, 3) / 2e-3).astype(np.int64)
    _, idx = np.unique(key, axis=0, return_inverse=True)
    F = idx.reshape(-1, 3)
    cr = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    area = 0.5 * np.linalg.norm(cr, axis=1)
    ok = area > 1e-9
    nrm = np.zeros_like(cr)
    nrm[ok] = cr[ok] / (2 * area[ok, None])
    # ---- mesh
    e = np.concatenate([F[:, [0, 1]], F[:, [1, 2]], F[:, [2, 0]]])
    und = np.sort(e, axis=1)
    und = und[und[:, 0] != und[:, 1]]
    _, cnt = np.unique(und, axis=0, return_counts=True)
    vol = float(np.einsum("ij,ij->i", tris[:, 0], np.cross(tris[:, 1], tris[:, 2])).sum() / 6.0)
    comp = components(int(F.max()) + 1, F[:, :2].tolist() + F[:, 1:].tolist())
    r["facets"] = int(len(tris))
    r["open_edges"] = int((cnt == 1).sum())
    r["nonmanifold_edges"] = int((cnt > 2).sum())
    r["degenerate_facets"] = int((~ok).sum())
    r["bodies"] = int(len(np.unique(comp[F[:, 0]])))
    r["volume_cm3"] = round(vol / 1000.0, 2)
    r["normals_outward"] = bool(vol > 0)
    # ---- bed
    lo, hi = tris.reshape(-1, 3).min(0), tris.reshape(-1, 3).max(0)
    size = hi - lo
    r["size_mm"] = [round(float(v), 1) for v in size]
    r["z_min_mm"] = round(float(lo[2]), 3)
    zc = tris[:, :, 2].max(1)
    on_bed = (nrm[:, 2] < -0.99) & (zc < lo[2] + 0.06)
    contact = float(area[on_bed].sum())
    r["bed_contact_mm2"] = round(contact, 1)
    r["slenderness"] = round(float(size[2] / max(math.sqrt(contact), 1e-6)), 2) if contact > 0 else None
    # ---- overhang: steeper than 45 deg from vertical, off the bed
    down = (nrm[:, 2] < -0.72) & ~on_bed       # steeper than 46 deg from vertical (a 45 deg chamfer is the design rule) & (tris[:, :, 2].min(1) > lo[2] + 0.3)
    flat = down & (nrm[:, 2] < -0.995)
    r["overhang_slope_mm2"] = round(float(area[down & ~flat].sum()), 1)
    r["ceiling_mm2"] = round(float(area[flat].sum()), 1)
    span, spans = 0.0, []
    if flat.any():
        fi = np.where(flat)[0]
        loc = {v: k for k, v in enumerate(fi)}
        vmap = {}
        for k in fi:
            for v in F[k]:
                vmap.setdefault(int(v), []).append(loc[k])
        pairs = [(g[0], x) for g in vmap.values() for x in g[1:]]
        cc = components(len(fi), pairs)
        for c in np.unique(cc):
            pts = tris[fi[cc == c]].reshape(-1, 3)[:, :2]
            a_ = float(area[fi[cc == c]].sum())
            if a_ < 1.0:
                continue
            d = pts - pts.mean(0)                                   # width of the patch across its narrow direction
            w, v = np.linalg.eigh(d.T @ d)
            narrow = d @ v[:, 0]
            s_ = float(narrow.max() - narrow.min())
            ed = np.sort(np.concatenate([F[fi[cc == c]][:, [0, 1]], F[fi[cc == c]][:, [1, 2]], F[fi[cc == c]][:, [2, 0]]]), axis=1)
            ue, uc = np.unique(ed, axis=0, return_counts=True)
            V_ = np.zeros((int(F.max()) + 1, 3)); V_[F.reshape(-1)] = tris.reshape(-1, 3)
            per = float(np.linalg.norm(V_[ue[uc == 1][:, 0]] - V_[ue[uc == 1][:, 1]], axis=1).sum())
            if per > 0:                                        # a ring or a frame bridges its own width, not its diameter
                s_ = min(s_, 4.0 * a_ / per)
            spans.append((round(s_, 1), round(a_, 1), round(float(tris[fi[cc == c]][:, :, 2].mean()), 1)))
        spans.sort(reverse=True)
        span = spans[0][0] if spans else 0.0
    r["widest_ceiling_span_mm"] = span
    r["ceilings_top3"] = [dict(span_mm=s, area_mm2=a, z_mm=z) for s, a, z in spans[:3]]
    # ---- wall thickness: rays inward from random surface points
    n_r = min(LIMITS["rays"], len(tris))
    pick = RNG.choice(len(tris), size=n_r, replace=False, p=area / area.sum())
    v0, e1, e2 = tris[:, 0], tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]
    th = np.full(n_r, np.inf)
    for j, k in enumerate(pick):
        if not ok[k]:
            continue
        w = RNG.dirichlet((1.0, 1.0, 1.0))
        o = tris[k].T @ w - nrm[k] * 1e-3
        dvec = -nrm[k]
        p = np.cross(dvec, e2)
        det = np.einsum("ij,ij->i", e1, p)
        m = np.abs(det) > 1e-12
        inv = np.zeros_like(det)
        inv[m] = 1.0 / det[m]
        t_ = o - v0
        u = np.einsum("ij,ij->i", t_, p) * inv
        q = np.cross(t_, e1)
        vv = (q @ dvec) * inv
        tt = np.einsum("ij,ij->i", e2, q) * inv
        # only a face that looks back at this one counts as the other side of a wall; a neighbouring face met
        # across a chamfer or a convex corner is not a wall
        hit = m & (u >= -1e-9) & (vv >= -1e-9) & (u + vv <= 1 + 1e-9) & (tt > 2e-3) & ((nrm @ nrm[k]) < -0.7)
        hit[k] = False
        if hit.any():
            th[j] = float(tt[hit].min())
    th = th[np.isfinite(th)]
    r["wall_min_mm"] = round(float(th.min()), 2) if len(th) else None
    r["wall_p02_mm"] = round(float(np.percentile(th, 2)), 2) if len(th) else None
    r["wall_median_mm"] = round(float(np.median(th)), 2) if len(th) else None
    r["wall_under_0p8_share"] = round(float((th < LIMITS["wall_fail_mm"]).mean()), 3) if len(th) else None
    return r


def verdict(name, r, material):
    fails, notes = [], []
    L = LIMITS
    if r["open_edges"] or r["nonmanifold_edges"]:
        fails.append("mesh is not watertight (%d open, %d non-manifold edges)" % (r["open_edges"], r["nonmanifold_edges"]))
    if not r["normals_outward"]:
        fails.append("normals point inward")
    if r["degenerate_facets"]:
        notes.append("%d zero-area facets (harmless to slicers)" % r["degenerate_facets"])
    if r["bodies"] != 1:
        notes.append("%d separate bodies in one file" % r["bodies"])
    if any(s > b for s, b in zip(sorted(r["size_mm"][:2]), sorted(L["bed_mm"][:2]))) or r["size_mm"][2] > L["bed_mm"][2]:
        fails.append("does not fit a %g x %g x %g bed" % L["bed_mm"])
    if abs(r["z_min_mm"]) > 0.02:
        fails.append("does not rest on the bed (z min %.2f)" % r["z_min_mm"])
    if r["bed_contact_mm2"] < L["contact_warn_mm2"]:
        notes.append("small bed contact (%.0f mm2): use a brim" % r["bed_contact_mm2"])
    if r["slenderness"] is not None and r["slenderness"] > L["slender_warn"]:
        notes.append("tall for its footprint (height / sqrt(contact) = %.1f): brim, slow outer walls" % r["slenderness"])
    if r["overhang_slope_mm2"] > L["slope_fail_mm2"]:
        fails.append("%.0f mm2 of unsupported slope steeper than 45 deg: needs supports or a redesign" % r["overhang_slope_mm2"])
    elif r["overhang_slope_mm2"] > L["slope_warn_mm2"]:
        notes.append("%.0f mm2 of slope steeper than 45 deg: expect rough undersides there" % r["overhang_slope_mm2"])
    if r["widest_ceiling_span_mm"] > L["bridge_fail_mm"]:
        fails.append("flat ceiling spanning %.0f mm: too wide to bridge, needs support" % r["widest_ceiling_span_mm"])
    elif r["widest_ceiling_span_mm"] > L["bridge_warn_mm"]:
        notes.append("bridge of %.0f mm: print with bridging fan on, may sag slightly" % r["widest_ceiling_span_mm"])
    if r["wall_p02_mm"] is not None:
        if r["wall_p02_mm"] < L["wall_fail_mm"]:
            fails.append("walls thinner than %.1f mm on %.0f %% of the surface (2nd percentile %.2f mm)" % (L["wall_fail_mm"], 100 * r["wall_under_0p8_share"], r["wall_p02_mm"]))
        elif r["wall_p02_mm"] < L["wall_warn_mm"]:
            notes.append("thinnest walls about %.1f mm (2nd percentile): three perimeters will not fit, check the slicer preview" % r["wall_p02_mm"])
    if material == "TPU":
        notes.append("TPU: direct-drive extruder, 20-25 mm/s, no retraction tuning assumed")
    return ("FAIL" if fails else ("PASS WITH NOTES" if notes else "PASS")), fails, notes


def main():
    rep = json.load(open(os.path.join(HERE, "body_report_lock.json")))
    rows = []
    for p in rep["print"]:
        name = os.path.basename(p["file"])[:-4]
        r = inspect(read_stl(os.path.join(HERE, p["file"])))
        v, fails, notes = verdict(name, r, p["material"])
        rows.append(dict(part=name, file=p["file"], material=p["material"], mass_g=p["mass_g"], verdict=v, fails=fails, notes=notes, checks=r))
        print("%-18s %-16s %s" % (name, v, "; ".join(fails + notes)[:150]))
    out = dict(robot="flamy_shell", limits=LIMITS, clashes_in_assembly=rep["clashes"], parts=rows,
               summary={k: sum(1 for x in rows if x["verdict"] == k) for k in ("PASS", "PASS WITH NOTES", "FAIL")})
    json.dump(out, open(os.path.join(HERE, "print_inspection_lock.json"), "w"), indent=1)
    return out, rep


def report(out, rep):
    L = out["limits"]
    md = ["# Flamy 3 · Locked: pre-print inspection", "",
          "Generated by `robots/flamy_dc/cad/body/inspect_print.py` from the files in `robots/flamy_dc/cad/body/print/`.",
          "",
          "**What this is.** A program checked the geometry of every file the locked-holder robot needs, in the",
          "orientation it prints in. **What it is not:** a certification. Nothing has been printed or measured, no",
          "slicer was run, and strength, fit and surface finish are not judged. A pass means no reason was found in the",
          "file not to print it.",
          "",
          "## Result", "",
          "| verdict | parts |", "|---|---|"]
    for k in ("PASS", "PASS WITH NOTES", "FAIL"):
        md.append("| %s | %d |" % (k, out["summary"][k]))
    md += ["", "Assembly interference check (every pair of parts in the CAD): %s." %
           ("no clashes" if not out["clashes_in_assembly"] else "CLASHES: %s" % out["clashes_in_assembly"]), "",
           "## Limits used", "",
           "| check | pass | note | fail |", "|---|---|---|---|",
           "| mesh | watertight, one body, normals out | zero-area facets | any open or non-manifold edge |",
           "| bed | fits %g x %g x %g mm, rests on z = 0 | contact under %g mm2, or height / sqrt(contact) over %g | does not fit or does not rest |" % (L["bed_mm"] + (L["contact_warn_mm2"], L["slender_warn"])),
           "| slope steeper than 46 deg, off the bed | up to %g mm2 | up to %g mm2 | more |" % (L["slope_warn_mm2"], L["slope_fail_mm2"]),
           "| flat ceiling (bridge) | up to %g mm | up to %g mm | wider |" % (L["bridge_warn_mm"], L["bridge_fail_mm"]),
           "| wall thickness, 2nd percentile of %d rays | %g mm and up | %g to %g mm | under %g mm |" % (L["rays"], L["wall_warn_mm"], L["wall_fail_mm"], L["wall_warn_mm"], L["wall_fail_mm"]),
           "", "## Parts", "",
           "| part | material | mass g | size on bed mm | bed contact mm2 | slope mm2 | widest bridge mm | wall p2 / median mm | verdict |",
           "|---|---|---|---|---|---|---|---|---|"]
    for x in out["parts"]:
        c = x["checks"]
        md.append("| %s | %s | %s | %s | %.0f | %.0f | %.1f | %s / %s | %s |" % (
            x["part"], x["material"], x["mass_g"], " x ".join("%g" % v for v in c["size_mm"]), c["bed_contact_mm2"],
            c["overhang_slope_mm2"], c["widest_ceiling_span_mm"], c["wall_p02_mm"], c["wall_median_mm"], x["verdict"]))
    md += ["", "## Findings", ""]
    for x in out["parts"]:
        if x["fails"] or x["notes"]:
            md.append("**%s** (%s)" % (x["part"], x["verdict"]))
            md += ["- FAIL: " + f for f in x["fails"]] + ["- " + n for n in x["notes"]]
            md.append("")
    md += EXTRA
    open(os.path.join(HERE, "..", "..", "..", "flamy_shell", "docs", "PRINT_INSPECTION.md"), "w").write("\n".join(md) + "\n")


EXTRA = """## Not covered by this inspection

- Fits. The wheel bore, motor pockets (0.15 to 0.2 mm clearance), shelf rails, board cradles and snap beads are
  first guesses. Print `shaft_fit_gauge` and one shelf before the shells.
- Strength. The tail leg (8 x 7 mm solid PETG: about 3 MPa in the bar at the MG90S stall torque by a hand
  estimate; the web behind the horn recess is 3.8 mm), the collar at the end of the floor slot that the leg
  stops on, the two bosses of the tail servo mount, the hood beads and the cradle hooks are not analysed or
  tested. A fall backwards over the lowered leg loads the leg and the collar with far more than the servo can.
- The mast, tilt block, case mount and phone holder (cradle and cap) come from the Flamy 1 CAD
  (`robots/flamy/cad/build_flamy.py`). They are in `print/` and inspected above like every other part; a finding
  on one of them is fixed in that script, and Flamy 1 and Flamy 2 get the same fix.
- Printer and slicer behaviour: warping of the 125 x 124 mm shells on the bed, stringing, elephant foot,
  seam placement, support removal.
- Print settings assumed: 0.4 mm nozzle, 0.2 mm layers, PETG; `tail_leg` and `tail_mount` at 100 % infill; TPU
  for `tyre` and `tail_foot`.
- `tail_mount` and the bosses in `shell_rear` have M2 pilot holes (1.7 mm) that print lying down; run a 1.6 mm
  drill through them if the screws bind.

## Print order

1. `shaft_fit_gauge`, then rebuild with the bore that fits (`FLAMY_BORE_FIT`).
2. `shelf_high` and `shelf_low`: check every board clips into its cradle before printing the shells.
3. `wheel` + `cap` + `tyre`: check the press fit on a real motor.
4. `shell_rear`, `shell_front`, then the rest.
""".split("\n")

if __name__ == "__main__":
    report(*main())
