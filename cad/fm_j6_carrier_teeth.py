"""CP4: check the 46T teeth on the real j6_carrier part (not just a stand-alone gear): section the exported STEP at the
gear mid-height (z 4), keep the outline beyond the root circle minus 0.5 mm, and compare it with the exact gear outline.
Counts complete teeth and reports the largest deviation. Merges the result into gearbox_results.json (gears.J6.carrier_part)."""
import os, sys, json, math
import numpy as np
import cadquery as cq
sys.argv = [sys.argv[0]]
import fm_gearbox_check as G
from fm_params import J6_GEAR_T, J6_GEAR_PHASE
HERE = os.path.dirname(os.path.abspath(__file__))
step = os.path.join(HERE, "..", "step", "parts", "FM_j6_carrier.step")
s = cq.importers.importStep(step).val()
sec = cq.Workplane().add(s).section(4.0)
g = G.L.gear_geom(J6_GEAR_T)
pts = []
for w in sec.wires().vals():
    pts.append(G.sample_wire(w, 0.003))
pts = np.vstack(pts)
ref = G.spur_cad(J6_GEAR_T)
c, sn = math.cos(math.radians(J6_GEAR_PHASE)), math.sin(math.radians(J6_GEAR_PHASE))
ref = ref @ np.array([[c, sn], [-sn, c]])
r_pts = np.hypot(pts[:, 0], pts[:, 1]); band = pts[r_pts > g["rf"] - 0.5]
d_part_to_ref, d_ref_to_part = G.hausdorff(band, ref)
# complete teeth: a tooth counts if the part outline reaches the tip circle at its centre angle
ang = np.degrees(np.arctan2(band[:, 1], band[:, 0])) % 360
tip = band[np.hypot(band[:, 0], band[:, 1]) > g["ra"] - 0.01]
tip_ang = np.degrees(np.arctan2(tip[:, 1], tip[:, 0])) % 360
centres = (J6_GEAR_PHASE + np.arange(J6_GEAR_T) * 360 / J6_GEAR_T) % 360
present = sum(bool(np.any(np.abs((tip_ang - a + 180) % 360 - 180) < 0.5)) for a in centres)
res = dict(step="step/parts/FM_j6_carrier.step", section_z=4.0, teeth_expected=J6_GEAR_T, teeth_complete=int(present),
           part_to_exact_max_mm=d_part_to_ref, exact_to_part_max_mm=d_ref_to_part, ok=bool(present == J6_GEAR_T and max(d_part_to_ref, d_ref_to_part) < 0.01))
print(res)
P = os.path.join(G.OUT, "gearbox_results.json"); R = json.load(open(P))
R["gears"]["J6"]["carrier_part"] = res; json.dump(R, open(P, "w"), indent=1)
