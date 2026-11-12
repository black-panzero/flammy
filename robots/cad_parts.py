"""Per-part CAD files for the Studio Hardware page, from a robot's FreeCAD model.

    FC=robots/rover/cad/Rover.FCStd OUT=robots/rover/cad/parts ASM=robots/rover/cad/rover.step freecadcmd robots/cad_parts.py

Writes one STEP + one STL per distinct part of the document into OUT (dry run when DRY=1), and with ASM the whole
robot as one STEP.  Used for Flamy 1 (flamy_dc), Flamy 2 (flamy), Rover, Rover 6 and Crab; the Flamy 3 packages get
their parts from robots/flamy_dc/cad/body/export_models.py.  Re-run after rebuilding a robot's CAD.
Parts that are the same solid placed several times (wheels, servos, legs) are written once; the manifest
parts.json lists every part with how many times it occurs and under which names."""
import FreeCAD as App, Part, MeshPart, os, json, re
src, out, dry = os.environ["FC"], os.environ["OUT"], os.environ.get("DRY") == "1"
d = App.openDocument(src)
objs = [o for o in d.Objects if o.TypeId.startswith("Part::") and hasattr(o, "Shape") and not o.Shape.isNull() and o.Shape.Solids]
inner = set()
for o in objs:                                   # a compound / fusion that only groups other listed objects
    for c in getattr(o, "OutList", []):
        inner.add(c.Name)
types = {}
for o in objs: types[o.TypeId] = types.get(o.TypeId, 0) + 1
def sig(s):
    b = s.BoundBox
    dims = sorted([round(b.XLength, 1), round(b.YLength, 1), round(b.ZLength, 1)])
    return (round(s.Volume, 0), round(s.Area, 0), len(s.Faces), tuple(dims))
groups = {}
for o in objs:
    groups.setdefault(sig(o.Shape), []).append(o)
print("REPORT %s: %d objects, types %s, %d referenced by others, %d distinct" % (os.path.basename(src), len(objs), types, len(inner), len(groups)))
if os.environ.get("ASM"):                     # the whole robot as one STEP (every part once, no group duplicates)
    Part.makeCompound([o.Shape for o in objs]).exportStep(os.environ["ASM"])
    print("REPORT assembly %s %.1f MB" % (os.path.basename(os.environ["ASM"]), os.path.getsize(os.environ["ASM"]) / 1e6))
if not dry:
    os.makedirs(out, exist_ok=True)
    man, used = [], set()
    for g in groups.values():
        o = g[0]
        base = re.sub(r"(_?[LR]?\d+|_(left|right|l|r|fl|fr|rl|rr|ml|mr)\d*)$", "", o.Name, flags=re.I) if len(g) > 1 else o.Name
        base = re.sub(r"[^A-Za-z0-9_.-]", "_", base).strip("_") or o.Name
        nm, k = base, 2
        while nm in used:
            nm = "%s_%d" % (base, k); k += 1
        used.add(nm)
        o.Shape.exportStep(os.path.join(out, nm + ".step"))
        MeshPart.meshFromShape(Shape=o.Shape, LinearDeflection=0.1, AngularDeflection=0.35, Relative=False).write(os.path.join(out, nm + ".stl"))
        man.append(dict(file=nm, count=len(g), names=[x.Name for x in g], volume_mm3=round(o.Shape.Volume, 1)))
    json.dump(dict(source=os.path.basename(src), note="one STEP + STL per distinct part, in the robot frame, at the pose of its first occurrence", parts=man),
              open(os.path.join(out, "parts.json"), "w"), indent=1)
    sz = sum(os.path.getsize(os.path.join(out, f)) for f in os.listdir(out))
    print("REPORT wrote %d parts, %.1f MB" % (len(man), sz / 1e6))
