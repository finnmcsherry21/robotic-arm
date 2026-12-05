import sys, numpy as np, cadquery as cq
import os; sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__)))); os.chdir('/tmp')
import fm_fea as F
cq.exporters.export(cq.Workplane("XY").box(100, 10, 10, centered=(False, True, True)), "beam.step")
m, st = F.mesh_step("beam.step", 2.0)
print("nel", m.t.shape[1], "np", m.p.shape[1])
# isotropic check: make transverse-iso equal
F.MAT["ISO"] = dict(E_xy=2750.0, E_z=2750.0, nu=0.33, X_t=35, Z_t=31, S_z=18.6, rho=1e-9)
F.PROFILE["FULL"] = (1.0, 1.0)
for orient in ("as-is", "x+90", "y+90"):
    md = F.Model(m, "ISO", "FULL", orient, name="beam")
    md.fix(md.facets(lambda x, y, z: x < 1e-6))
    md.add_wrench(md.facets(lambda x, y, z: x > 100 - 1e-6), (0, 0, -10.0))
    md.solve()
    r = md.results()
    tip = md.rigid_fit(md.facets(lambda x, y, z: x > 100 - 1e-6))
    E, I = 2750.0, 10 ** 4 / 12
    print(orient, r["iters"], "tip uz", tip["t"][2], "analytic", -10 * 100 ** 3 / (3 * E * I), "vm max", r["vm_max_MPa"], "analytic root sigma", 10 * 100 * 5 / I)
    if orient == "as-is":
        # stress at mid span analytic 10*50*5/I = 3.0 MPa
        pass
