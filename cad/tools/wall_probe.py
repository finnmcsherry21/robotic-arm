"""Find WHERE Finn's repo checker (checks/check_steps.py) measures a thin wall: same rays, same faces, prints the
thinnest samples with their start point and ray direction. Usage: python wall_probe.py <checker dir> <step file> [n]"""
import sys, math
sys.path.insert(0, sys.argv[1])
import check_steps as C
oc = C.kernel()
parts, _ = C.load_parts(C.Path(sys.argv[2]))
N = int(sys.argv[3]) if len(sys.argv) > 3 and sys.argv[3].isdigit() else 6
SKIP_TEETH = "--skip-teeth" in sys.argv   # ignore GT2 tooth flanks (extrusion faces) to check a pulley body
for part in parts:
    out = []
    for solid in C.iter_solids(part.shape):
        faces = []
        ex = oc["TopExp_Explorer"](solid, oc["TopAbs_FACE"])
        while ex.More():
            f = oc["TopoDS"].Face_s(ex.Current()); p = oc["GProp_GProps"](); oc["BRepGProp"].SurfaceProperties_s(f, p)
            faces.append((p.Mass(), f)); ex.Next()
        faces.sort(key=lambda t: t[0], reverse=True); faces = faces[:C.MAX_FACES_PER_SOLID]
        it = oc["IntCurvesFace_ShapeIntersector"](); it.Load(solid, 1e-6)
        for area, f in faces:
            if SKIP_TEETH and oc["BRepAdaptor_Surface"](f).GetType() == __import__("OCP.GeomAbs", fromlist=["x"]).GeomAbs_SurfaceOfExtrusion: continue
            u1, u2, v1, v2 = oc["BRepTools"].UVBounds_s(f); s = oc["BRepAdaptor_Surface"](f)
            for fu, fv in ((0.5, 0.5), (0.32, 0.5), (0.68, 0.5), (0.5, 0.32), (0.5, 0.68)):
                u = u1 + (u2 - u1) * fu; v = v1 + (v2 - v1) * fv
                cl = oc["BRepClass_FaceClassifier"](f, oc["gp_Pnt2d"](u, v), 1e-6)
                if cl.State() not in (oc["TopAbs_IN"], oc["TopAbs_ON"]): continue
                pt = oc["gp_Pnt"](); du = oc["gp_Vec"](); dv = oc["gp_Vec"](); s.D1(u, v, pt, du, dv)
                n = du.Crossed(dv)
                if n.Magnitude() < 1e-9: continue
                n.Normalize()
                if f.Orientation() == oc["TopAbs_REVERSED"]: n.Reverse()
                d = (-n.X(), -n.Y(), -n.Z())
                st = oc["gp_Pnt"](pt.X() + d[0] * 0.05, pt.Y() + d[1] * 0.05, pt.Z() + d[2] * 0.05)
                if oc["BRepClass3d_SolidClassifier"](solid, st, 1e-6).State() != oc["TopAbs_IN"]: continue
                it.Perform(oc["gp_Lin"](st, oc["gp_Dir"](*d)), 0.0, 1e5)
                best = min([it.WParameter(i) for i in range(1, it.NbPnt() + 1) if it.WParameter(i) > 0.02], default=None)
                if best is None: continue
                out.append((best + 0.05, (round(pt.X(), 2), round(pt.Y(), 2), round(pt.Z(), 2)), tuple(round(x, 2) for x in d), round(area, 1), s.GetType()))
    out.sort()
    print(part.display, "press-fit" if part.is_press_fit() else "")
    for o in out[:N]: print("   t=%.2f at %s dir %s face area %s type %s" % o)
