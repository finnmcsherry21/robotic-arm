"""FM-6 CP5 analytic checks that go with the FEA: cycloid contact/pins/efficiency/lost motion at the CP5 geometry,
printed gear teeth (Lewis), heat-set insert loads.   python fm_cp5_analytic.py -> ../docs/verification/fea/analytic.json"""
import json, math, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); REL = os.path.dirname(HERE); sys.path.insert(0, HERE)
import fm_gearbox_opt as GO
import fm_dynamics as DY
from fm_params import *
import fm_fea_cases as FC

out = {"gearbox": {}, "gears": {}, "inserts": {}, "assumptions": []}
PLA_CONTACT_P0 = 1.67 * 50.0     # allowable peak Hertz pressure for PLA ~ 1.67 x compressive yield (yield ~50 MPa ASSUMED)
PIN_YIELD = 600.0                # steel dowel / pin yield (grade unknown, ASSUMED 600 MPa: plain carbon steel ~ 350-700)
out["assumptions"] += [f"PLA contact allowable p0 = {PLA_CONTACT_P0:.0f} MPa (1.67 x 50 MPa compressive yield, ASSUMED)",
                       f"steel pin yield {PIN_YIELD:.0f} MPa (grade unknown, ASSUMED)", "friction coefficients: see fm_gearbox_opt.MU (ASSUMED)"]
for sz, j in (("L", "J2"), ("S", "J4")):
    T1 = abs(FC.gravity_torque(j, FC.POSE_W, 2 * FC.LB)) * FC.DYN
    T2 = FC.stall_torque(j)
    rows = {}
    for tag, pin_clr in (("CP4 (pin clearance 0.16)", 0.16), ("CP5 (pin clearance 0.10)", CYC_PIN_CLR)):
        d = GO.Design(**GO.CUR[sz], clr=CYC_CLR, pin_clr=pin_clr, name=sz)
        lm = d.lost_motion()
        # as printed: holes ~0.05 mm small per side (pins effectively 0.05 tighter), lobe gap ~0.08 tighter (DFP T5; ASSUMED)
        dp = GO.Design(**GO.CUR[sz], clr=CYC_CLR - 0.08, pin_clr=max(pin_clr - 0.05, 0.005), name=sz)
        lmp = dp.lost_motion()
        r = dict(hole_d=d.hole_d, tip_r=d.tip_r, lam=d.lam,
                 lost_motion_cad_arcmin=dict(lobes=lm["lobes"], pins=lm["pins"], total=lm["lobes"] + lm["pins"], plus_minus=(lm["lobes"] + lm["pins"]) / 2),
                 lost_motion_as_printed_arcmin=dict(lobes=lmp["lobes"], pins=lmp["pins"], total=lmp["lobes"] + lmp["pins"], plus_minus=(lmp["lobes"] + lmp["pins"]) / 2))
        for lc, T in (("LC1", T1), ("LC2_stall", T2)):
            for lub in ("grease", "dry"):
                e = d.evaluate(T, lub, nth=6)
                r[f"{lc}_{lub}"] = {k: e[k] for k in ("T_out", "T_disc_design", "lobe_contacts", "lobe_F_max", "lobe_hertz_max", "pin_F_max", "pin_hertz_max",
                                                      "pin_bend_MPa", "pin_contacts", "windup_arcmin", "stiffness_Nm_per_arcmin", "f_lobe", "f_pin", "f_brg", "eta")}
            r[f"{lc}_checks"] = dict(lobe_contact_SF=PLA_CONTACT_P0 / r[f"{lc}_grease"]["lobe_hertz_max"],
                                     pin_contact_SF=PLA_CONTACT_P0 / r[f"{lc}_grease"]["pin_hertz_max"],
                                     pin_bending_SF=PIN_YIELD / r[f"{lc}_grease"]["pin_bend_MPa"])
        rows[tag] = r
    out["gearbox"][sz] = dict(joint=j, T_LC1=T1, T_stall=T2, designs=rows)

# printed gears (module 1, 20 deg, face 6 mm), MG996R stall 1.08 N m at 6 V (11 kg cm datasheet), Lewis tip load
Y = lambda z: 0.484 - 2.87 / z if z < 300 else 0.485         # Lewis form factor, 20 deg full depth (Shigley table fit)
T_servo = 1.08
mats = {"PLA": 35.0, "PETG": 51.0}
for name, z, mate, mat in (("J6 servo gear 54T", 54, "46T carrier", "PLA"), ("J6 carrier gear 46T", 46, "54T", "PLA"),
                           ("gripper pinion 38T", 38, "rack", "PLA"), ("gripper rack", 1e9, "38T pinion", "PLA"),
                           ("gripper pinion 38T (PETG)", 38, "rack", "PETG"), ("gripper rack (PETG jaw)", 1e9, "38T pinion", "PETG")):
    if "J6" in name: Ft = T_servo / (0.054 / 2)
    else: Ft = T_servo / (0.038 / 2)
    s = Ft / (6.0 * 1.0 * Y(z))
    out["gears"][name] = dict(teeth=z if z < 1e8 else "rack", Ft_N=Ft, lewis_Y=Y(z), stress_MPa=s, material=mat, SF=mats[mat] / s)
out["assumptions"].append("gear tooth: Lewis tip load, whole force on one tooth (contact ratio 1.3-1.4 not credited), servo stall 1.08 N m (6 V)")
# inserts (M3 heat-set in PLA): pull-out ~ 600-900 N (CNC Kitchen tests, typical); use 500 N ASSUMED
J5_T = FC.stall_torque("J5")
out["inserts"]["J5 cheek edge inserts (2x M3x10)"] = dict(T_stall=J5_T, force_per_insert_N=J5_T * 1000 / (30.0 - 12.0), allowable_N=500.0,
                                                          SF=500.0 / (J5_T * 1000 / 18.0))
for j, pts in (("J3", [(-16.75, -48), (16.75, -48), (-16.75, -71), (16.75, -71)]), ("J4", [(-16.25, 46), (16.25, 46), (-16.25, 63), (16.25, 63)])):
    T = FC.stall_torque(j); rr = [math.hypot(x, y) for x, y in pts]; J_ = sum(r * r for r in rr)
    F = T * 1000 * max(rr) / J_
    out["inserts"][f"{j} cheek screws (4x M3x18 in shear)"] = dict(T_stall=T, shear_per_screw_N=F, note="the cheek also rests on the link (0.2 mm gap closes); screws in shear carry the torque")
out["assumptions"].append("M3 heat-set insert pull-out 500 N in PLA (ASSUMED; CNC Kitchen tests ~600-900 N)")
json.dump(out, open(os.path.join(REL, "docs", "verification", "fea", "analytic.json"), "w"), indent=1, default=float)
for sz in ("L", "S"):
    g = out["gearbox"][sz]; print(sz, "T1 %.2f stall %.2f" % (g["T_LC1"], g["T_stall"]))
    for tag, r in g["designs"].items():
        print("  ", tag, "LM cad +/-%.1f printed +/-%.1f" % (r["lost_motion_cad_arcmin"]["plus_minus"], r["lost_motion_as_printed_arcmin"]["plus_minus"]),
              "eta grease LC1 %.3f dry %.3f" % (r["LC1_grease"]["eta"], r["LC1_dry"]["eta"]), "stall hertz lobe %.0f pin %.0f bend %.0f" % (r["LC2_stall_grease"]["lobe_hertz_max"], r["LC2_stall_grease"]["pin_hertz_max"], r["LC2_stall_grease"]["pin_bend_MPa"]),
              "k %.2f" % r["LC1_grease"]["stiffness_Nm_per_arcmin"], r["LC1_checks"], r["LC2_stall_checks"])
print(json.dumps(out["gears"], indent=0)); print(json.dumps(out["inserts"], indent=0))
