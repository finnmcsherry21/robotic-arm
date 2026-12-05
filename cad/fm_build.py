"""Build the FM-6 arm: part STEPs (AP242, mm), the positioned assembly STEP, meshes for the
interference pose scan, a placement/mate table for SolidWorks, and a mass table for the URDF.

    python fm_build.py            # everything
    python fm_build.py --no-step  # meshes + tables only
"""
import json, math, os, sys, time
import numpy as np
import cadquery as cq
from OCP.Interface import Interface_Static
from OCP.STEPControl import STEPControl_Writer, STEPControl_AsIs
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
import fm_arm as A
from fm_params import *

HERE = os.path.dirname(os.path.abspath(__file__))
REL = os.path.dirname(HERE)
STEP_DIR = os.path.join(REL, "step")
PART_DIR = os.path.join(STEP_DIR, "parts")
MESH_DIR = os.path.join(REL, "cad", "_mesh")       # rebuildable cache

def set_ap242():
    from OCP.STEPControl import STEPControl_Controller
    STEPControl_Controller.Init_s()      # the STEP module must be initialised first, or the first file is written as AP214
    Interface_Static.SetCVal_s("write.step.schema", "AP242DIS")
    Interface_Static.SetCVal_s("write.step.unit", "MM")
    Interface_Static.SetCVal_s("write.step.product.name", "FM-6")

def fk(q=None, grip=None):
    """World 4x4 of every link. q in degrees (J1..J6), grip = jaw pad offset (mm)."""
    q = q or {}; s = GRIP_LIMITS[0] if grip is None else grip
    W = {"base": np.eye(4)}
    for name, parent, child, org, axis, typ in A.JOINTS:
        M = W[parent] @ A.Tm(*org)
        if typ == "revolute":
            a = q.get(name, 0.0)
            R = A.Rx(a) if axis == (1, 0, 0) else A.Ry(a) if axis == (0, 1, 0) else A.Rz(a)
            M = M @ R
        else:
            M = M @ A.Tm(0, s * axis[1], 0)
        W[child] = M
    return W

def inst_world(W, link, M):
    if link.startswith("@"):
        j = A.JOINT[link[1:]]
        return W[j[2]] @ np.linalg.inv(A.Tm(*j[3])) @ M
    return W[link] @ M

def inst_link(link):
    return A.JOINT[link[1:]][2] if link.startswith("@") else link

def inst_local(link, M):
    """Placement in its own link frame."""
    if link.startswith("@"):
        j = A.JOINT[link[1:]]
        return np.linalg.inv(A.Tm(*j[3])) @ M
    return M

_cache = {}
def shape(pname):
    if pname not in _cache:
        import print_plan as PP
        from fm_lib import bed_chamfer
        w = A.PARTS[pname]["fn"]()
        sols = w.solids().vals()
        s = sols[0] if len(sols) == 1 else cq.Compound.makeCompound(sols)
        if pname in PP.CHAMFER_PARTS and len(sols) == 1:
            s = bed_chamfer(s, PP.PLAN[pname][2], name=pname)
        _cache[pname] = s
    return _cache[pname]

def props(s):
    g = GProp_GProps(); BRepGProp.VolumeProperties_s(s.wrapped, g)
    v = g.Mass(); c = g.CentreOfMass(); m = g.MatrixOfInertia()
    I = np.array([[m.Value(i, j) for j in (1, 2, 3)] for i in (1, 2, 3)])
    ga = GProp_GProps(); BRepGProp.SurfaceProperties_s(s.wrapped, ga)
    return v, np.array([c.X(), c.Y(), c.Z()]), I, ga.Mass()

def export_part(pname, path):
    set_ap242()
    w = STEPControl_Writer()
    Interface_Static.SetCVal_s("write.step.product.name", "FM_" + pname)
    w.Transfer(shape(pname).wrapped, STEPControl_AsIs)
    assert w.Write(path) == 1

COLORS = {"PLA": (0.92, 0.92, 0.94), "PETG": (0.20, 0.45, 0.85), "steel": (0.45, 0.45, 0.48), "rubber": (0.1, 0.1, 0.1),
          "mixed": (0.15, 0.15, 0.15), "FR4": (0.1, 0.45, 0.15), "NdFeB": (0.6, 0.6, 0.6), "aluminium": (0.75, 0.75, 0.78)}

def export_assembly(path, q=None, grip=None):
    set_ap242()
    W = fk(q, grip)
    assy = cq.Assembly(name="FM_arm")
    for inst, pname, link, M in A.INST:
        col = COLORS.get(A.PARTS[pname]["material"], (0.8, 0.8, 0.8))
        if inst.startswith(("fm_cap", "base_drum")): col = (0.85, 0.2, 0.15) if inst.startswith("fm_cap") else col
        assy.add(shape(pname), name=inst, loc=A.loc(inst_world(W, link, M)), color=cq.Color(*col))
    assy.save(path, exportType="STEP", mode="default")

def tessellate(pname, tol=0.15):
    import trimesh
    p = os.path.join(MESH_DIR, pname + ".stl")
    if not os.path.exists(p):
        os.makedirs(MESH_DIR, exist_ok=True)
        cq.exporters.export(cq.Workplane().add(shape(pname)), p, tolerance=tol, angularTolerance=0.2)
    return p

def main():
    t0 = time.time()
    do_step = "--no-step" not in sys.argv
    os.makedirs(PART_DIR, exist_ok=True)
    used = sorted(set(p for _, p, _, _ in A.INST) | set(A.NOT_IN_ARM))
    table = {}
    for pname in used:
        s = shape(pname)
        v, c, I, area = props(s)
        bb = s.BoundingBox()
        table[pname] = dict(kind=A.PARTS[pname]["kind"], material=A.PARTS[pname]["material"], note=A.PARTS[pname]["note"],
                            volume_mm3=v, area_mm2=area, com_mm=c.tolist(), inertia_mm5=I.tolist(),
                            bbox=[bb.xmin, bb.xmax, bb.ymin, bb.ymax, bb.zmin, bb.zmax], solids=len(s.Solids()), valid=s.isValid(),
                            step=f"step/parts/FM_{pname}.step")
        if do_step:
            export_part(pname, os.path.join(PART_DIR, f"FM_{pname}.step"))
        tessellate(pname)
        print(f"{pname:30s} {v:10.0f} mm3  {time.time()-t0:6.1f}s", flush=True)
    insts = []
    W0 = fk()
    for inst, pname, link, M in A.INST:
        Mw = inst_world(W0, link, M)
        insts.append(dict(instance=inst, part=pname, link=inst_link(link), T_link=inst_local(link, M).tolist(), T_world_zero=Mw.tolist()))
    json.dump(dict(parts=table, instances=insts, joints=[dict(name=j[0], parent=j[1], child=j[2], origin=j[3], axis=j[4], type=j[5]) for j in A.JOINTS],
                   limits=LIMITS, grip_limits=GRIP_LIMITS), open(os.path.join(HERE, "fm_model.json"), "w"), indent=1)
    if do_step:
        export_assembly(os.path.join(STEP_DIR, "FM_arm_assembly.step"))
        print("assembly written", time.time() - t0)

if __name__ == "__main__":
    main()
