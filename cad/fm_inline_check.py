"""CP6 inline cycloid verification: analytic profile, kinematic sweep, 3D clash at several input angles, fits, load capacity.
Writes docs/verification/inline_gearbox.json (the report text is in docs/verification/GEARBOX_VERIFICATION.md)."""
import math, json, os, sys, itertools
import numpy as np
from scipy.spatial import cKDTree
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import fm_inline_cycloid as IC
import fm_gearbox_opt as GO
from fm_gearbox_check import cyc_analytic, curvature, sample_wire, bottom_face, fit_circle, hausdorff
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
VARIANT = "IC3" if "--short" in sys.argv else "IC"
import fm_params as _FP; assert IC.IC["N"] == _FP.IC_N, "fm_params.IC_N out of step with the generator"
c = getattr(IC, VARIANT); R, rp, e, N, clr = c["R"], c["rp"], c["e"], c["N"], c["clr"]; Z = N - 1
QUICK = "--quick" in sys.argv
res = dict(variant=VARIANT, params={k: v for k, v in c.items()}, ratio=Z, layout=IC.z_layout(c))

# ---------------------------------------------------------------- 1. profile
d = rp + clr
prof, _ = cyc_analytic(R, d, e, N, 300000)
area = 0.5 * np.sum(prof[:, 0] * np.roll(prof[:, 1], -1) - np.roll(prof[:, 0], -1) * prof[:, 1])
tro, _ = cyc_analytic(R, 0.0, e, N, 300000); kt = curvature(tro) * np.sign(area)
kp = curvature(prof) * np.sign(area)
import shapely.geometry as sg
disc = IC.disc(0).val(); f = bottom_face(disc)
cad = sample_wire(f.outerWire(), 0.003); h1, h2 = hausdorff(cad, prof)
holes = [fit_circle(sample_wire(w, 0.01)) for w in f.innerWires()]
seat = min(holes, key=lambda h: math.hypot(h[0], h[1])); ph = [h for h in holes if h is not seat]
res["profile"] = dict(lambda_=e * N / R, tip_radius=float(1 / kp[kp > 0].max()), undercut_margin=float(1 / kt[kt > 0].max() - d),
                      loop_free=bool(sg.LinearRing(prof[::25]).is_simple), cad_vs_analytic_max_mm=max(h1, h2),
                      seat_d=2 * seat[2], pin_holes=len(ph), pin_hole_d=float(np.mean([2 * h[2] for h in ph])),
                      pin_hole_r=float(np.mean([math.hypot(h[0], h[1]) for h in ph])),
                      disc_wall_hole_to_root=float(np.hypot(prof[:, 0], prof[:, 1]).min() - (c["pin_r"] + np.mean([h[2] for h in ph]))),
                      disc_wall_hole_to_seat=float(c["pin_r"] - np.mean([h[2] for h in ph]) - seat[2]))
res["profile"]["pass"] = bool(res["profile"]["cad_vs_analytic_max_mm"] < 0.01 and res["profile"]["undercut_margin"] > 0 and res["profile"]["loop_free"]
                              and res["profile"]["tip_radius"] > 0.9 and res["profile"]["disc_wall_hole_to_root"] >= 1.2 and res["profile"]["disc_wall_hole_to_seat"] >= 1.2)

# ---------------------------------------------------------------- 2. kinematic sweep (1 output turn, all 3 discs, 0.5 deg input)
tree = cKDTree(cad)
P = np.array([[R * math.cos(2 * math.pi * k / N), R * math.sin(2 * math.pi * k / N)] for k in range(N)])
Fp = np.array([[c["pin_r"] * math.cos(2 * math.pi * k / c["n_pins"]), c["pin_r"] * math.sin(2 * math.pi * k / c["n_pins"])] for k in range(c["n_pins"])])
H = np.array([[h[0], h[1]] for h in ph]); Hr = np.array([h[2] for h in ph])
def rot(a): cc, s = math.cos(a), math.sin(a); return np.array([[cc, -s], [s, cc]])
nin = Z * (180 if QUICK else 720); ths = np.linspace(0, 2 * math.pi * Z, nin, endpoint=False)
kin = {}
for i in range(c["ndisc"]):
    ph_i = math.radians(c["phases"][i]); gl, gp = [], []
    tree = cKDTree(cad @ rot(math.radians(IC.disc_phase(i, c))).T)          # disc i: lobes turned against its holes
    for th in ths:
        C = e * np.array([math.cos(th + ph_i), math.sin(th + ph_i)]); a = -th / Z
        q = (P - C) @ rot(a)                                   # ring lobes in the disc frame (row form of R(-a))
        gl.append(tree.query(q)[0].min() - rp)
        pw = Fp @ rot(a).T                                     # output pins turn with the output
        qp = (pw - C) @ rot(a)
        dd = np.linalg.norm(qp[:, None, :] - H[None, :, :], axis=2); j = dd.argmin(1)
        gp.append((Hr[j] - c["pin_d"] / 2 - dd[np.arange(len(j)), j]).min())
    kin[f"disc{i + 1}"] = dict(min_lobe_gap=float(min(gl)), max_lobe_gap=float(max(gl)), min_pin_gap=float(min(gp)), max_pin_gap=float(max(gp)))
res["kinematics"] = dict(input_steps=int(nin), output_turns=1, ratio=Z, discs=kin,
                         pass_=bool(all(v["min_lobe_gap"] > 0.15 - 0.005 and v["min_pin_gap"] > 0.0 for v in kin.values())))

# ---------------------------------------------------------------- 3. load model (Hertz, PLA lobes, steel output pins)
class D3(GO.Design):
    pass
SHARE_N = c["ndisc"]
dz = D3(R=R, rp=rp, e=e, N=N, clr=clr, t=c["t"], ndisc=c["ndisc"], pin_r=c["pin_r"], pin_d=c["pin_d"], pin_clr=c["pin_clr"],
        n_pins=c["n_pins"], pin_span=IC.z_layout(c)["brg"][0] - (IC.z_layout(c)["discs"][0][0] + c["t"] / 2), name="inline")
ev = dz.evaluate(1.0, "grease", nth=6 if QUICK else 12); evd = dz.evaluate(1.0, "dry", nth=6)
SHARE = 1.2      # 3 discs: one disc may carry 1.2x its third (print tolerance), as for the CP4 2-disc boxes
P_ALLOW = 84.0   # MPa, ASSUMED PLA contact limit (same basis as CP4/CP5)
T_lobe = (P_ALLOW / ev["lobe_hertz_max"]) ** 2 / SHARE
T_pinhz = (P_ALLOW / ev["pin_hertz_max"]) ** 2 / SHARE
T_pinbend = 600.0 / ev["pin_bend_MPa"] / SHARE
res["capacity"] = dict(share=SHARE, p_allow_MPa=P_ALLOW, T_lobe=T_lobe, T_pin_contact=T_pinhz, T_pin_bend=T_pinbend,
                       T_rated=min(T_lobe, T_pinhz, T_pinbend), eta_grease=ev["eta"], eta_dry=evd["eta"],
                       lost_motion_arcmin_total=ev["lost_motion_total_arcmin"], lost_motion_lobes=ev["lost_motion_arcmin"]["lobes"],
                       lost_motion_pins=ev["lost_motion_arcmin"]["pins"], stiffness_Nm_per_arcmin=ev["stiffness_Nm_per_arcmin"] * c["ndisc"])

# ---------------------------------------------------------------- 4. 3D clash + min gaps
def vol_common(a, b):
    try: return a.intersect(b).val().Volume()
    except Exception: return 0.0
def dist(a, b):
    x = BRepExtrema_DistShapeShape(a.val().wrapped, b.val().wrapped); x.Perform(); return x.Value()
FIT = lambda n1, n2: (("Bearing" in n1) or ("Pin" in n1) or ("Bearing" in n2) or ("Pin" in n2))
clash = []; gaps = {}
for th in ((0.0, 37.0) if QUICK else (0.0, 37.0, 90.0, 151.0, 200.0, 333.0)):
    A = IC.assembly(th, c)
    for (n1, s1), (n2, s2) in itertools.combinations(A.items(), 2):
        if "Pin" in n1 and "Pin" in n2: continue
        bb1, bb2 = s1.val().BoundingBox(), s2.val().BoundingBox()
        if bb1.xmax < bb2.xmin or bb2.xmax < bb1.xmin or bb1.ymax < bb2.ymin or bb2.ymax < bb1.ymin or bb1.zmax < bb2.zmin or bb2.zmax < bb1.zmin: continue
        v = vol_common(s1, s2)
        if v > 1e-3:
            clash.append(dict(theta=th, a=n1, b=n2, vol=v, fit=FIT(n1, n2)))
        elif not FIT(n1, n2):
            g = dist(s1, s2); k = f"{n1.split('_')[0]}_{n1.split('_')[1]}/{n2.split('_')[0]}_{n2.split('_')[1]}"
            gaps[k] = min(gaps.get(k, 9e9), g)
res["clash"] = dict(real=[x for x in clash if not x["fit"]], press_fits=sorted({(x["a"].rstrip("0123456789_"), x["b"].rstrip("0123456789_"), round(x["vol"], 2)) for x in clash if x["fit"]}),
                    min_gap_printed=gaps)
res["clash"]["pass"] = bool(not res["clash"]["real"] and all(v >= 0.15 - 1e-3 for v in gaps.values()))

# ---------------------------------------------------------------- 5. fits
res["fits"] = {
    "6700 in disc (grip, outer ring turns with disc)": dict(seat=c["seat_cam"], part=c["cam_brg"][1], fit=c["seat_cam"] - c["cam_brg"][1]),
    "6700 on cam (eccentric)": dict(seat=c["cam_brg"][0], part=c["cam_brg"][0], fit=0.0, note="line-to-line; PETG cam, coupon has no step: sand/ream if tight"),
    "flange hub in plain bore (greased)": dict(seat=c["bush_d"], part=c["out_brg"][0], fit=c["bush_d"] - c["out_brg"][0]),
    "option: 6706 in housing_6706 / on hub": dict(seat=c["seat_out"], part=c["out_brg"][1], fit=c["seat_out"] - c["out_brg"][1]),
    "3 mm pin in flange (press)": dict(seat=c["pin_press"], part=c["pin_d"], fit=c["pin_press"] - c["pin_d"], note="coupon 2.88/2.92/2.96"),
    "snug disc option (lobe clearance)": dict(seat=0.10, part=0.0, fit=0.10, note="lost motion see snug_lost_motion"),
    "3 mm pin in disc hole": dict(seat=c["pin_d"] + 2 * e + 2 * c["pin_clr"], part=c["pin_d"] + 2 * e, fit=2 * c["pin_clr"]),
    "cam bore on 5 mm D shaft": dict(seat=c["cam_bore"], part=5.0, fit=c["cam_bore"] - 5.0, note="coupon 5.00/5.05/5.10"),
    "motor boss pilot": dict(seat=c["boss"][0], part=22.0, fit=c["boss"][0] - 22.0),
}
L = IC.z_layout(c)
res["envelope"] = dict(OD=c["OD"], nema_square=42.3, height_above_motor_face=L["flange"][1], mass_g_printed=None)
ds = D3(R=R, rp=rp, e=e, N=N, clr=0.10, t=c["t"], ndisc=c["ndisc"], pin_r=c["pin_r"], pin_d=c["pin_d"], pin_clr=c["pin_clr"],
         n_pins=c["n_pins"], pin_span=dz.pin_span, name="snug")
res["snug_lost_motion_arcmin_total"] = ds.lost_motion()["lobes"] + ds.lost_motion()["pins"]
res["pass"] = bool(res["profile"]["pass"] and res["kinematics"]["pass_"] and res["clash"]["pass"])
out = os.path.join(HERE, "..", "docs", "verification", "inline_gearbox%s.json" % ("_3disc" if VARIANT == "IC3" else ""))
json.dump(res, open(out, "w"), indent=1, default=float)
print(json.dumps({k: res[k] for k in ("profile", "kinematics", "capacity", "clash", "pass")}, indent=1, default=float))
