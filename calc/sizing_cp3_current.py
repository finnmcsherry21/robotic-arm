"""CP3 re-check of stepper torque with the correct A4988 current convention.
A4988: VREF sets ITripMAX, the PEAK phase current; at full-step positions each phase runs 70.71 % (Allegro A4988 datasheet, Table 2),
so the current-vector magnitude is ITripMAX. Rated holding torque is measured with rated current in BOTH phases (2-phase-on; the
17HS16-2004S drawing shows the 2-phase full-step excitation table), i.e. a vector of sqrt(2) x I_rated.
=> current factor = I_set / (sqrt(2) x I_rated), not I_set / I_rated.
Run: /workspace/fm-arm/venv/bin/python calc/sizing_cp3_current.py  -> checkpoint2/current_fix.json + .md"""
import json, math, os, copy
import params as P
import sizing_cp3 as S

OUT = os.path.join(os.path.dirname(__file__), "..", "docs", "calc")
J = ("J1", "J2", "J3", "J4", "J5")

def mout_fixed(mname, N, eta, i_set, k_speed=P.K_SPEED):
    m = P.MOTORS[mname]; cur = min(1.0, i_set / (math.sqrt(2) * m["I_rated"]))
    return m["T_hold"] * cur * k_speed * N * eta, m["T_hold"] * cur * N * eta, cur
OLD_MOUT = S.mout
def mout_cp2(mname, N, eta, i_set, k_speed=P.K_SPEED):     # the CP1/CP2 convention, for comparison only
    m = P.MOTORS[mname]; cur = min(1.0, i_set / m["I_rated"])
    return m["T_hold"] * cur * k_speed * N * eta, m["T_hold"] * cur * N * eta, cur

def margins(i_set=1.2, payload=None, scale=1.0, spring=True, tcb_scale=1.0, fixed=True, cp=None, acc_scale=None):
    S.mout = mout_fixed if fixed else mout_cp2
    saved = copy.deepcopy(S.CP2)
    if cp: 
        for k, v in cp.items():
            if isinstance(v, dict): S.CP2[k].update(v)
            else: S.CP2[k] = v
    try:
        B = S.build(payload=payload, scale=scale)
        rows, L, Tcb = S.table(B, spring=spring, i_set=i_set)
        if tcb_scale != 1.0:   # spring set to a different torque: redo J2 by hand
            r = [x for x in rows if x["joint"] == "J2"][0]
            T_sp = L["T_cb"] * tcb_scale * (1 - P.SPRING_ERROR)
            Tg_loaded = L["T2"] - T_sp; Tg_empty = abs(L["T2_self"] - T_sp * (1 + P.SPRING_ERROR) / (1 - P.SPRING_ERROR))
            Tg = max(Tg_loaded, Tg_empty)
            req = Tg + r["T_accel"] + r["T_fric"]; r["T_static"] = Tg; r["T_req"] = req; r["margin"] = r["T_avail_speed"] / req
        return {r["joint"]: r["margin"] for r in rows}, rows, L, Tcb
    finally:
        S.CP2.clear(); S.CP2.update(saved); S.mout = OLD_MOUT

def solve(fn, lo, hi, target=P.MARGIN_TARGET, n=40):
    for _ in range(n):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if fn(mid) >= target else (lo, mid)
    return lo

def minm(m, js=J): return min(m[j] for j in js)

def a4988_tj(i):
    irms = 0.707 * i
    p = 2 * irms ** 2 * (0.43 + 0.43) + 0.1        # max Rds(on) source+sink (Allegro), +0.1 W
    return dict(P_W=p, Tj_heatsink_fan_C=40 + p * 35.0, Tj_no_heatsink_C=40 + p * 60.0)

def main():
    res = {}
    old, _, _, _ = margins(1.2, fixed=False)
    base, rows, L, Tcb = margins(1.2)
    res["old_convention_1.2A"] = old; res["fixed_1.2A"] = base
    res["loads"] = {k: L[k] for k in ("T2", "T2_self", "T3", "T4", "T5", "T_cb")}; res["Tcb_used"] = Tcb
    # 1. reach cut at 1.2 A (2 lb) and payload cut at 454 mm, gravity joints J2-J5 and all J1-J5
    reach = lambda sc: (S.CP2["a2_mm"] + S.CP2["d4_mm"]) * sc + S.CP2["d6_mm"]
    sc_all = solve(lambda s: minm(margins(1.2, scale=s)[0]), 0.3, 1.5)
    sc_grav = solve(lambda s: minm(margins(1.2, scale=s)[0], ("J2", "J3", "J4", "J5")), 0.3, 1.5)
    pay = solve(lambda p: minm(margins(1.2, payload=p)[0]), 0.0, 2.0)
    pay_grav = solve(lambda p: minm(margins(1.2, payload=p)[0], ("J2", "J3", "J4", "J5")), 0.0, 2.0)
    res["reach_max_2lb_all_mm"] = reach(sc_all); res["reach_max_2lb_gravity_joints_mm"] = reach(sc_grav)
    res["payload_max_454_all_kg"] = pay; res["payload_max_454_gravity_joints_kg"] = pay_grav
    res["margins_at_reach_cut"] = margins(1.2, scale=sc_grav)[0]
    # 2. raise A4988 current
    cur = {}
    for i in (1.2, 1.3, 1.4, 1.5, 1.6, 1.7):
        m = margins(i)[0]; cur[f"{i:.1f}"] = dict(margins=m, min=minm(m), a4988=a4988_tj(i),
                                                 motor_rms_A=0.707 * i, J4J5_motor_rms_vs_rated=0.707 * i / 1.33)
    res["current_scan"] = cur
    res["current_needed_all"] = solve(lambda i: minm(margins(i)[0]), 1.2, 2.5)
    res["current_needed_gravity"] = solve(lambda i: minm(margins(i)[0], ("J2", "J3", "J4", "J5")), 1.2, 2.5)
    # 3. ratio changes with owned belts (motor rpm kept <= 375, so top speed drops by the same factor)
    import sys; sys.path.insert(0, "/workspace/fm-arm/release/cad")
    from fm_params import gt2_center
    owned = (110, 112, 122, 158, 200, 280, 300, 400)
    opts = []
    for j, z2s, base_c in (("J2", (110, 120, 130), 300), ("J3", (70, 80), 200)):
        for z2 in z2s:
            for Lb in owned:
                try: c = gt2_center(Lb * 2, 20, z2)   # loop length in mm = teeth x 2
                except ValueError: continue
                if c != c or c < 0.5 * (z2 * 2 / math.pi) + 26: continue
                ratio = z2 / 20
                cp = {j: dict(belt=ratio)} if j == "J2" else {"J3": dict(belt=ratio)}
                m = margins(1.2, cp=cp)[0]
                opts.append(dict(joint=j, pulley_T=z2, belt_teeth=Lb, centre_mm=round(c, 1), belt_ratio=ratio, margins=m))
    res["ratio_options"] = opts
    # J3 ratio enters through the fixed N=75 in S.table, so model it explicitly below
    j3 = []
    for z2 in (60, 70, 80):
        def t(i=1.2, z2=z2):
            S.mout = mout_fixed
            B = S.build(); rows, L, Tcb = S.table(B, i_set=i)
            r = [x for x in rows if x["joint"] == "J3"][0]
            N = 25 * z2 / 20; Ts = OLD_MOUT.__globals__  # placeholder
            m = P.MOTORS["owned_nema17"]; cur = min(1.0, i / (math.sqrt(2) * m["I_rated"]))
            Tav = m["T_hold"] * cur * P.K_SPEED * N * P.ETA["belt"] * P.ETA["cycloid"]
            Jr = m["J_rotor"] * N * N; Ja = (L["I3"] + Jr) * P.MOTION["J3"][1] * math.pi / 180
            S.mout = OLD_MOUT
            return Tav / (L["T3"] + Ja + r["T_fric"])
        cands = [(Lb, round(gt2_center(Lb * 2, 20, z2), 1)) for Lb in owned if gt2_center(Lb * 2, 20, z2) == gt2_center(Lb * 2, 20, z2)]
        j3.append(dict(pulley_T=z2, N=25 * z2 / 20, margin=t(), speed_deg_s_at_375rpm=375 * 6 / (25 * z2 / 20), owned_belt_centres=cands))
    res["J3_ratio"] = j3
    # 4. spring preload on J2 (both loaded and empty must pass)
    sp = []
    for f in (1.0, 1.1, 1.2, 1.3, 1.4):
        m = margins(1.2, tcb_scale=f)[0]
        sp.append(dict(spring_torque_Nm=res["loads"]["T_cb"] * f * 0.9, J2_margin=m["J2"]))
    res["spring"] = sp
    # 5. J1: lower accel (software only)
    for a in (30, 20, 15):
        res[f"J1_accel_{a}"] = margins(1.2, cp={"J1": dict(accel=float(a))})[0]["J1"]
    # combo: 1.5 A + reach as is
    json.dump(res, open(os.path.join(OUT, "current_fix.json"), "w"), indent=1, default=float)
    print(json.dumps({k: v for k, v in res.items() if k not in ("ratio_options",)}, indent=1, default=lambda x: round(x, 3) if isinstance(x, float) else str(x)))
    for o in res["ratio_options"]:
        print(o["joint"], o["pulley_T"], o["belt_teeth"], o["centre_mm"], {k: round(v, 2) for k, v in o["margins"].items()})

if __name__ == "__main__":
    main()
