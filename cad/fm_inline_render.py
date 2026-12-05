"""Close-up renders of the CP6 inline gearbox on its NEMA17 (docs/renders/inline_*.png)."""
import os, sys, tempfile
import numpy as np, trimesh, cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import fm_inline_cycloid as IC
from fm_lib import box
import fm_render as R
ORANGE, DARK, STEEL, MOTOR = (0.96, 0.42, 0.08), (0.16, 0.16, 0.17), (0.62, 0.64, 0.67), (0.30, 0.31, 0.33)
def col(n):
    if n in ("ic_housing", "ic_flange"): return ORANGE
    if n.startswith(("Bearing", "Pin")): return STEEL
    if n.startswith("Motor"): return MOTOR
    return DARK
def mesh(s):
    f = tempfile.NamedTemporaryFile(suffix=".stl", delete=False, dir=os.path.join(HERE, "_mesh")); f.close()
    cq.exporters.export(s, f.name, tolerance=0.05, angularTolerance=0.15); m = trimesh.load(f.name); os.unlink(f.name); return m
def acts(parts, cut=False, explode=0.0):
    out = []
    order = {"ic_housing": 0, "ic_cam": 1, "ic_flange": 7, "Bearing_6706": 6}
    for n, s in parts.items():
        if cut and (n.startswith(("ic_housing", "Bearing_6706", "ic_flange"))):
            s = s.cut(box(0, 60, -60, 0, -60, 80))                      # quarter section
        T = np.eye(4)
        if explode and not n.startswith("Motor"):
            k = order.get(n.rstrip("0123456789_").rstrip("_"), None)
            k = order.get(n, k)
            if k is None: k = 6 if n.startswith("Pin") else 2 + int(n[-1]) if n.startswith(("Bearing_6700", "ic_disc")) else 0
            T[2, 3] = explode * k
        out.append(R.actor(mesh(s), T, col(n)))
    return out
if __name__ == "__main__":
    os.makedirs(os.path.join(HERE, "_mesh"), exist_ok=True); os.makedirs(R.OUTD, exist_ok=True)
    A = IC.actuator("17HS16-2004S")
    R.shoot("inline_gearbox_on_motor.png", acts(A), (95, -120, 60), (0, 0, 2), plank=False,
            title="FM inline cycloid 20:1 on a NEMA17: OD 41 mm (motor 42.3 mm square), 33 mm tall")
    R.shoot("inline_gearbox_section.png", acts(A, cut=True), (90, -110, 75), (0, 0, 10), plank=False,
            title="Section: PETG triple cam, 4 discs (a-b-b-a), printed ring lobes, 8 steel output pins, 6706 output bearing")
    R.shoot("inline_gearbox_exploded.png", acts(A, explode=9.0), (120, -150, 90), (0, 0, 30), plank=False,
            title="Exploded: housing, cam, 4 discs + 6700s, 6706, flange + 3x25 pins")
