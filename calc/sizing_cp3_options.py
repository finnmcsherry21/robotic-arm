"""Per-joint option table (current, belt ratio, J1 accel) on the corrected A4988 convention. Uses sizing_cp3 loads.
Belt lengths are Finn's owned closed loops in mm; centre distances from fm_params.gt2_center."""
import json, math, os, sys
import params as P, sizing_cp3 as S
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "cad"))
from fm_params import gt2_center, gt2_pd
d2r = math.pi / 180
B = S.build(); L = S.loads(B)
MOT = {"J1": "owned_nema17", "J2": "owned_nema17", "J3": "owned_nema17", "J4": "17HS13-1334S", "J5": "17HS13-1334S"}
TG = {"J1": 0.0, "J2": L["T2"] - L["T_cb"] * (1 - P.SPRING_ERROR), "J3": L["T3"], "J4": L["T4"], "J5": L["T5"]}
IN = {"J1": L["I1"], "J2": L["I2"], "J3": L["I3"], "J4": L["I4"], "J5": L["I5"]}
FR = {"J1": 0.30, "J2": 0.20, "J3": 0.15, "J4": 0.05, "J5": 0.05}
ACC = {"J1": 30.0, "J2": 36.0, "J3": P.MOTION["J3"][1], "J4": 90.0, "J5": 90.0}
SPD = {"J1": 30.0, "J2": 18.0, "J3": P.MOTION["J3"][0], "J4": 45.0, "J5": 45.0}
CYC = {"J1": 1.0, "J2": 25.0, "J3": 25.0, "J4": 25.0, "J5": 25.0}
BELT = {"J1": (280, 120), "J2": (300, 100), "J3": (200, 60), "J4": (158, 40), "J5": (122, 30)}
def margin(j, i=1.2, z2=None, acc=None, speed_keep_rpm=True):
    m = P.MOTORS[MOT[j]]; z2 = z2 or BELT[j][1]; N = CYC[j] * z2 / 20
    eta = P.ETA["belt"] * (P.ETA["cycloid"] if j != "J1" else 1.0)
    cur = min(1.0, i / (math.sqrt(2) * m["I_rated"]))
    Tav = m["T_hold"] * cur * P.K_SPEED * N * eta
    a = acc if acc is not None else ACC[j]
    req = TG[j] + (IN[j] + m["J_rotor"] * N * N) * a * d2r + FR[j]
    rpm0 = SPD[j] / 6 * CYC[j] * BELT[j][1] / 20
    return dict(joint=j, I_A=i, pulley_T=z2, belt_mm=BELT[j][0], N=N, centre_mm=round(gt2_center(BELT[j][0], 20, z2), 1),
                top_speed_deg_s=round(rpm0 * 6 / N, 1), accel=a, margin=round(Tav / req, 2))
rows = []
for j in MOT:
    for z2 in sorted({BELT[j][1], *{"J1": (120, 140), "J2": (100, 110, 120), "J3": (60, 70, 80), "J4": (40, 50, 60), "J5": (30,)}[j]}):
        for i in (1.2, 1.3, 1.4, 1.5, 1.6):
            for a in ((30.0, 20.0, 15.0) if j == "J1" else (None,)):
                try: rows.append(margin(j, i, z2, a))
                except ValueError: pass
json.dump(rows, open(os.path.join(os.path.dirname(__file__), "..", "docs", "calc", "cp3_options.json"), "w"), indent=1)
for r in rows: print(r)
