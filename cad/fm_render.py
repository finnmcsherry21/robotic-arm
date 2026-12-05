"""PNG renders of the assembly from the same CAD (VTK, off-screen).
    python fm_render.py  -> ../docs/renders/*.png"""
import os
import numpy as np
import trimesh, vtk
from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray
import fm_arm as A
from fm_build import fk, inst_world, tessellate

HERE = os.path.dirname(os.path.abspath(__file__)); OUTD = os.path.join(os.path.dirname(HERE), "docs", "renders")
# CP4 restyle palette: matte black structure (PLA and PETG), orange accents (shells, drum band, end caps), FM lettering only.
COL = {"PLA": (0.16, 0.16, 0.17), "PETG": (0.20, 0.20, 0.21), "steel": (0.62, 0.64, 0.67), "purchased": (0.30, 0.31, 0.33),
       "fm": (0.96, 0.42, 0.08), "belt": (0.05, 0.05, 0.05)}
ACCENT = ("fm_cap", "shell_", "drum_band")
PALETTE = os.environ.get("FM_PALETTE", "cp4")
if PALETTE == "cp3":   # the pre-restyle colours, for before/after renders
    COL = {"PLA": (0.93, 0.93, 0.95), "PETG": (0.20, 0.45, 0.85), "steel": (0.55, 0.57, 0.60), "purchased": (0.18, 0.18, 0.20),
           "fm": (0.95, 0.45, 0.10), "belt": (0.08, 0.08, 0.08)}
_mesh = {}

def colour(pname):
    info = A.PARTS[pname]
    if pname.startswith(ACCENT): return COL["fm"]
    if pname.startswith("Belt"): return COL["belt"]
    if info["kind"] == "printed": return COL["PETG"] if info["material"] == "PETG" else COL["PLA"]
    if pname.startswith(("Pin", "Bearing", "Spring")): return COL["steel"]
    return COL["purchased"]

def actor(m, T, rgb):
    v = np.asarray(m.vertices) @ T[:3, :3].T + T[:3, 3]
    pts = vtk.vtkPoints(); pts.SetData(numpy_to_vtk(np.ascontiguousarray(v), deep=True))
    f = np.hstack([np.full((len(m.faces), 1), 3), m.faces]).astype(np.int64).ravel()
    cells = vtk.vtkCellArray(); cells.SetCells(len(m.faces), numpy_to_vtkIdTypeArray(f, deep=True))
    pd = vtk.vtkPolyData(); pd.SetPoints(pts); pd.SetPolys(cells)
    n = vtk.vtkPolyDataNormals(); n.SetInputData(pd); n.SetFeatureAngle(35); n.SplittingOn()
    mp = vtk.vtkPolyDataMapper(); mp.SetInputConnection(n.GetOutputPort())
    a = vtk.vtkActor(); a.SetMapper(mp); a.GetProperty().SetColor(*rgb)
    a.GetProperty().SetSpecular(0.25); a.GetProperty().SetSpecularPower(20)
    return a

def scene(q, grip=None, only=None):
    W = fk(q, grip); acts = []
    for inst, p, link, M in A.INST:
        if only and not only(inst, p): continue
        if p not in _mesh: _mesh[p] = trimesh.load(tessellate(p))
        acts.append(actor(_mesh[p], inst_world(W, link, M), colour(p)))
    return acts

def shoot(name, acts, pos, focal, up=(0, 0, 1), size=(1600, 1200), title=None, plank=True):
    r = vtk.vtkRenderer(); r.SetBackground(1, 1, 1); r.SetBackground2(0.82, 0.86, 0.92); r.GradientBackgroundOn()
    for a in acts: r.AddActor(a)
    if plank:
        pl = vtk.vtkCubeSource(); pl.SetBounds(-225, 225, -140, 140, -19, -0.5)
        mp = vtk.vtkPolyDataMapper(); mp.SetInputConnection(pl.GetOutputPort()); pa = vtk.vtkActor(); pa.SetMapper(mp)
        pa.GetProperty().SetColor(0.80, 0.66, 0.45); r.AddActor(pa)
    if title:
        t = vtk.vtkTextActor(); t.SetInput(title); t.GetTextProperty().SetFontSize(28); t.GetTextProperty().SetColor(0.1, 0.1, 0.1)
        t.SetDisplayPosition(20, 20); r.AddActor2D(t)
    c = r.GetActiveCamera(); c.SetPosition(*pos); c.SetFocalPoint(*focal); c.SetViewUp(*up); c.SetViewAngle(30)
    r.ResetCameraClippingRange()
    lk = vtk.vtkLightKit(); lk.AddLightsToRenderer(r)
    w = vtk.vtkRenderWindow(); w.SetOffScreenRendering(1); w.AddRenderer(r); w.SetSize(*size); w.SetMultiSamples(8); w.Render()
    f = vtk.vtkWindowToImageFilter(); f.SetInput(w); f.Update()
    p = vtk.vtkPNGWriter(); p.SetFileName(os.path.join(OUTD, name)); p.SetInputConnection(f.GetOutputPort()); p.Write()
    print("wrote", name, flush=True)

def main():
    os.makedirs(OUTD, exist_ok=True)
    shoot("01_home_iso.png", scene({}), (900, -900, 700), (0, 0, 300), title="FM-6 at home (upright)")
    shoot("02_reach_horizontal_side.png", scene({"J2": 90}), (200, -1300, 250), (230, 0, 200), title="Full horizontal reach (454 mm to the pad centre)")
    shoot("03_work_pose_iso.png", scene({"J1": 30, "J2": 45, "J3": 60, "J4": 45}, grip=25), (900, -800, 600), (150, 0, 250), title="Typical work pose, gripper open")
    shoot("04_wrist_gripper.png", scene({}, grip=25, only=lambda i, p: True), (260, -260, 640), (0, 0, 560), plank=False, title="Wrist, J6 roll and gripper")
    shoot("05_base_turret.png", scene({}), (420, -420, 260), (-40, 0, 90), plank=True, title="Base, turret, J2 drive and counterbalance springs")
    shoot("06_back_spring.png", scene({"J2": 60}), (-700, -600, 400), (-60, 0, 150), title="From behind: spring counterbalance and J2 drive")

if __name__ == "__main__":
    main()
