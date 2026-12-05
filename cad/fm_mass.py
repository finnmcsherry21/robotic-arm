"""Masses from the CAD (for the URDF) and a gravity-torque cross-check against the CP3 sizing.
    python fm_mass.py            -> fm_mass.json, ../docs/verification/mass_torque.md
Printed parts: m = rho * (V_shell + (V - V_shell) * infill), V_shell = min(V, surface area * shell thickness),
shell = walls x 0.42 mm (Bambu 0.4 nozzle line width ASSUMED). Densities ASSUMED: PLA 1.24, PETG 1.27 g/cm3.
Purchased parts: datasheet mass where one was read (VERIFIED), otherwise volume x density (ESTIMATE).
Inertia: CAD inertia of the solid scaled to the part mass (uniform-density ESTIMATE)."""
import json, math, os, sys
import numpy as np
import fm_arm as A
import print_plan as PP
from fm_build import shape, props, fk, inst_world, inst_link, inst_local
from fm_params import *

HERE = os.path.dirname(os.path.abspath(__file__)); REL = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(REL, "calc"))
G = 9.81
RHO = {"PLA": 1240.0, "PETG": 1270.0, "steel": 7850.0, "rubber": 1200.0, "FR4": 1850.0, "NdFeB": 7500.0, "aluminium": 2700.0, "mixed": 1200.0}
VERIFIED = {"Motor_17HS16-2004S": (0.30, "VERIFIED (datasheet, CP1)"), "Motor_17HS13-1334S": (0.22, "listing value, CP2"),
            "Servo_MG996R": (0.055, "VERIFIED (datasheet, CP1)")}
PAYLOAD = 0.907            # 2 lb
LINE_W = 0.42

def part_mass(p):
    s = shape(p); v, c, I, area = props(s)          # mm3, mm, mm5, mm2
    info = A.PARTS[p]
    if info["kind"] == "printed":
        mat, prof = PP.PLAN[p][0], PP.PLAN[p][1]
        mat = "PLA" if mat.startswith("PLA") else mat
        shell = min(v, area * PP.PROFILE_WALLS[prof] * LINE_W)
        veff = shell + (v - shell) * PP.PROFILE_INFILL[prof]
        m = RHO[mat] * veff * 1e-9; basis = f"{mat} {prof} (ESTIMATE)"
    elif p in VERIFIED:
        m, basis = VERIFIED[p]
    else:
        m = RHO.get(info["material"], 1200.0) * v * 1e-9; basis = f"volume x {info['material']} density (ESTIMATE)"
    Is = np.array(I) * (m / (v * 1e-9) if v > 0 else 0) * 1e-15      # kg m^2 about the COM (uniform density)
    # props() gives the inertia about the COM in mm^5 (volume units); scale by density m/V
    return dict(mass=m, com=(np.array(c) * 1e-3).tolist(), inertia=(np.array(I) * 1e-15 * (m / (v * 1e-9))).tolist(), basis=basis, volume_mm3=v)

def main():
    used = sorted(set(p for _, p, _, _ in A.INST))
    P = {p: part_mass(p) for p in used}
    # per-link totals (link frame), parallel-axis theorem
    links = {}
    for inst, p, link, M in A.INST:
        L = inst_link(link); T = inst_local(link, M)
        R, t = T[:3, :3], T[:3, 3] * 1e-3
        m = P[p]["mass"]; c = R @ np.array(P[p]["com"]) + t; Ic = R @ np.array(P[p]["inertia"]) @ R.T
        d = links.setdefault(L, dict(m=0.0, mc=np.zeros(3), items=[]))
        d["m"] += m; d["mc"] += m * c; d["items"].append((inst, m, c, Ic))
    out = {}
    for L, d in links.items():
        com = d["mc"] / d["m"]; I = np.zeros((3, 3))
        for inst, m, c, Ic in d["items"]:
            r = c - com; I += Ic + m * (np.dot(r, r) * np.eye(3) - np.outer(r, r))
        out[L] = dict(mass=d["m"], com=com.tolist(), inertia=I.tolist())
    # gravity torques at the worst poses (world frame, gravity -z)
    def torque(q, joint, payload=PAYLOAD, exclude=()):
        W = fk(q, grip=None)
        jj = A.JOINT[joint]; Mj = W[jj[1]] @ A.Tm(*jj[3]); pj = Mj[:3, 3] * 1e-3; ax = Mj[:3, :3] @ np.array(jj[4], float)
        order = ["link1", "link2", "link3", "link4", "link5", "link6", "jaw_l", "jaw_r"]
        distal = order[order.index(jj[2]):]
        tau = 0.0
        for L in distal:
            if L not in out or L in exclude: continue
            c = (W[L] @ np.r_[np.array(out[L]["com"]) * 1e3, 1])[:3] * 1e-3
            tau += np.dot(ax, np.cross(c - pj, [0, 0, -out[L]["mass"] * G]))
        if payload:
            c = (W["link6"] @ np.r_[0, 0, TOOL, 1])[:3] * 1e-3
            tau += np.dot(ax, np.cross(c - pj, [0, 0, -payload * G]))
        return abs(tau)
    horiz = {"J2": 90.0}
    T = dict(J2=torque(horiz, "J2"), J3=torque(horiz, "J3"), J4=torque(horiz, "J4"), J5=torque({"J5": 90.0}, "J5"))
    T_self_J2 = torque(horiz, "J2", payload=0)
    import sizing_cp3 as S
    B = S.build(); rows, L, Tcb = S.table(B, spring=True)
    R = {r["joint"]: r for r in rows}
    comp = []
    for j in ("J2", "J3", "J4", "J5"):
        r = R[j]
        Tg = T[j] - (Tcb if j == "J2" else 0.0)
        req = Tg + r["T_accel"] + r["T_fric"]
        comp.append(dict(joint=j, sizing_T_static=r["T_static"], cad_T_gravity=T[j], cad_T_static_after_spring=Tg,
                         T_accel=r["T_accel"], T_fric=r["T_fric"], T_avail=r["T_avail_speed"], sizing_margin=r["margin"], cad_margin=r["T_avail_speed"] / req))
    res = dict(parts=P, links=out, torque=T, T_self_J2=T_self_J2, sizing_T_cb=L["T_cb"], spring_T_used=Tcb, comparison=comp,
               payload_kg=PAYLOAD, total_arm_kg=sum(d["mass"] for k, d in out.items()),
               moving_kg=sum(d["mass"] for k, d in out.items() if k != "base"))
    json.dump(res, open(os.path.join(HERE, "fm_mass.json"), "w"), indent=1, default=float)
    md = ["# Mass and gravity-torque cross-check (from the CAD)\n",
          "Printed masses use the print profile (walls + infill) and ASSUMED densities PLA 1.24 / PETG 1.27 g/cm3. Motor and servo masses are datasheet values; other bought parts are volume x density estimates.\n",
          "| Link | Mass (g) | COM in link frame (mm) |", "|---|---|---|"]
    for k in ["base", "link1", "link2", "link3", "link4", "link5", "link6", "jaw_l", "jaw_r"]:
        if k in out:
            md.append(f"| {k} | {out[k]['mass']*1000:.0f} | {', '.join(f'{x*1000:.1f}' for x in out[k]['com'])} |")
    md += ["", f"Moving mass (everything above the base): **{res['moving_kg']*1000:.0f} g**.", "",
           "Worst-pose gravity torque with the 2 lb payload at the pad centre (J2-J4: arm straight out horizontally; J5: wrist turned 90 deg so the tool sticks out sideways):", "",
           "| Joint | Sizing static (N·m) | CAD gravity (N·m) | CAD after spring (N·m) | Accel + friction (N·m) | Motor torque available (N·m) | Margin, sizing | Margin, CAD |",
           "|---|---|---|---|---|---|---|---|"]
    for c in comp:
        md.append(f"| {c['joint']} | {c['sizing_T_static']:.2f} | {c['cad_T_gravity']:.2f} | {c['cad_T_static_after_spring']:.2f} | {c['T_accel']+c['T_fric']:.2f} | {c['T_avail']:.2f} | {c['sizing_margin']:.2f} | **{c['cad_margin']:.2f}** |")
    md += ["", f"J2 counterbalance: the arm's own weight (no payload) needs **{T_self_J2:.2f} N·m** at horizontal. The CAD spring set gives 2.60-3.46 N·m over the 45-60 mm crank holes; the sizing used {Tcb:.2f} N·m (90 % of {L['T_cb']:.2f})."]
    os.makedirs(os.path.join(REL, "docs", "verification"), exist_ok=True)
    open(os.path.join(REL, "docs", "verification", "mass_torque.md"), "w").write("\n".join(md) + "\n")
    print("\n".join(md))

if __name__ == "__main__":
    main()
