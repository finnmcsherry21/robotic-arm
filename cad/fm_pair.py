"""Exact (B-rep) check of instance pairs at a pose: overlap volume and minimum distance.
Used to confirm or clear what the mesh pose scan flags (mesh distances carry ~0.15 mm chord error)."""
import sys, json
import numpy as np
import cadquery as cq
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
import fm_arm as A
from fm_build import fk, inst_world, shape, props

BYNAME = {i[0]: i for i in A.INST}
def placed(inst, W):
    _, pname, link, M = BYNAME[inst]
    return shape(pname).moved(A.loc(inst_world(W, link, M)))

def pair(a, b, q=None, grip=None):
    W = fk(q, grip)
    sa, sb = placed(a, W), placed(b, W)
    com = BRepAlgoAPI_Common(sa.wrapped, sb.wrapped); com.Build()
    v = cq.Shape.cast(com.Shape()).Volume() if com.IsDone() else float("nan")
    d = BRepExtrema_DistShapeShape(sa.wrapped, sb.wrapped); d.Perform()
    dist = d.Value()
    pts = None
    if d.NbSolution():
        p1, p2 = d.PointOnShape1(1), d.PointOnShape2(1)
        pts = [(round(p1.X(), 2), round(p1.Y(), 2), round(p1.Z(), 2)), (round(p2.X(), 2), round(p2.Y(), 2), round(p2.Z(), 2))]
    return v, dist, pts

if __name__ == "__main__":
    q = json.loads(sys.argv[1]); grip = float(sys.argv[2]) if sys.argv[2] != "-" else None
    for pr in sys.argv[3:]:
        a, b = pr.split(",")
        v, d, pts = pair(a, b, q, grip)
        if v > 1e-3:
            W = fk(q, grip)
            com = BRepAlgoAPI_Common(placed(a, W).wrapped, placed(b, W).wrapped); com.Build()
            bb = cq.Shape.cast(com.Shape()).BoundingBox()
            print(f"{a} | {b}: OVERLAP {v:.2f} mm3  bbox x[{bb.xmin:.1f},{bb.xmax:.1f}] y[{bb.ymin:.1f},{bb.ymax:.1f}] z[{bb.zmin:.1f},{bb.zmax:.1f}]")
        else:
            print(f"{a} | {b}: clear, min dist {d:.3f} at {pts}")
