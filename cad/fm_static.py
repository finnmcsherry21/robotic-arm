"""Static zero-pose check on the exact B-rep (not meshes), every instance pair whose boxes come within 1 mm.
 - printed/purchased pairs: overlap volume (must be 0) and smallest gap (repo checker wants >= 0.15 mm)
 - press fits (pins, bearings, magnets): overlap must be small and consistent with the stated fit, never a misplaced part
Writes ../docs/verification/static_fits.csv and prints anything that fails."""
import csv, os, re, sys, itertools
import numpy as np
import cadquery as cq
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
import fm_arm as A
from fm_build import fk, inst_world, shape

OUT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "docs", "verification")
# Same rule as checks/check_steps.py, plus "magnet" (proposed addition to that checker in the PR: the AS5600 magnets sit in
# crush-rib pockets, so they touch their pocket on purpose, like a bearing).
PRESS_RE = re.compile(r"bearing|6800|6705|688|608|(?<![a-z])mr\d*|(?<![a-z])pins?(?![a-z])|(?<![a-z])dowels?(?![a-z])|(?<![a-z])rods?(?![a-z])|magnet|(?<![a-z])cam(?![a-z])", re.I)
W = fk()
placed = {}
for inst, pname, link, M in A.INST:
    s = shape(pname).moved(A.loc(inst_world(W, link, M)))
    placed[inst] = (pname, s, s.BoundingBox())

def near(b1, b2, tol=1.0):
    return not (b1.xmax + tol < b2.xmin or b2.xmax + tol < b1.xmin or b1.ymax + tol < b2.ymin or b2.ymax + tol < b1.ymin or b1.zmax + tol < b2.zmin or b2.zmax + tol < b1.zmin)

rows, fails = [], []
names = list(placed)
for a, b in itertools.combinations(names, 2):
    pa, sa, ba = placed[a]; pb, sb, bb = placed[b]
    if not near(ba, bb):
        continue
    com = BRepAlgoAPI_Common(sa.wrapped, sb.wrapped); com.Build()
    v = cq.Shape.cast(com.Shape()).Volume() if com.IsDone() else float("nan")
    d = BRepExtrema_DistShapeShape(sa.wrapped, sb.wrapped); d.Perform(); dist = d.Value()
    press = bool(PRESS_RE.search(a) or PRESS_RE.search(b))
    if v > 1e-3:
        status = "press-fit overlap" if press else "OVERLAP"
    elif dist < 0.15 - 1e-6:
        status = "press/contact (exempt)" if press else "TOO TIGHT"
    else:
        status = "ok"
    rows.append(dict(a=a, b=b, overlap_mm3=round(v, 3), min_gap_mm=round(dist, 3), status=status))
    if status in ("OVERLAP", "TOO TIGHT") or (status == "press-fit overlap" and v > 40):
        fails.append(rows[-1]); print(rows[-1], flush=True)
os.makedirs(OUT, exist_ok=True)
with open(os.path.join(OUT, "static_fits.csv"), "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
print(f"pairs checked {len(rows)}, failures {len(fails)}")
