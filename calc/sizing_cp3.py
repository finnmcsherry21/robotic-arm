"""Checkpoint-3 sizing for the FM desktop arm (460 mm reach, A4988 @ 1.2 A).
Run:  /workspace/fm-arm/venv/bin/python calc/sizing_cp2.py   (or any python3 with numpy+matplotlib)
Inputs come from params.py; CP2 changes are in CP2 below (tagged).  Writes checkpoint2/*."""
import math, csv, os, copy, json
import params as P

OUT = os.path.join(os.path.dirname(__file__), "..", os.environ.get("FM_OUT", os.path.join("docs", "calc"))); os.makedirs(OUT, exist_ok=True)
G = P.G; d2r = math.pi / 180

CP2 = dict(
    a2_mm=175.0, d4_mm=115.0, d6_mm=164.0,     # CP3 CAD: 175+115+164 = 454 mm (reach cut 10 mm: at 460 mm the 2 lb case sat exactly on the 1.5 margin). d6 = 60 J4->J5 + 104 J5->pad centre (24 J6 bearing plate + 2 + 42.9 gripper MG996R upright in the J6 carrier + 4 spline + 6 rack + 21 finger to pad centre). The J6 MG996R sits beside the carrier (44 mm off-axis) and turns it through a 44T:44T spur pair.
    d1_mm=129.0,                                 # DERIVED at CP1 (J2 axis above base bottom)
    i_set=1.2,                                   # Finn: A4988 at 1.2 A
    J1=dict(N=6.0, eta=P.ETA["belt"], accel=30.0, speed=30.0, friction=0.30),   # GT2 20T -> 120T printed, no cycloid
    J2=dict(belt=5.0, cyc=25.0, speed=18.0, accel=36.0), J3=dict(belt=3.0, cyc=25.0),  # J2: 20T->100T (was 4:1), 18 deg/s keeps motor at 375 rpm
    J4=dict(belt=2.0, cyc=25.0, speed=45.0, accel=90.0), J5=dict(belt=1.5, cyc=25.0, speed=45.0, accel=90.0),  # CP3: J5 20T->30T on the owned 122 mm loop  # GT2 20T->40T on both; wrist speed 45 deg/s keeps motors at 375 rpm
    spring=dict(a=0.060, b=0.060),               # zero-free-length counterbalance lever arms (m), chosen
    microstep={"J1": 16, "J2": 8, "J3": 8, "J4": 8, "J5": 8},  # chosen so step rate <= ~10 kHz on the Mega
)

def ring_bearing_mass(od, id_, w, fill=0.6, rho=7850):  # ESTIMATE
    return math.pi / 4 * (od**2 - id_**2) * w * 1e-9 * rho * fill
def pin_mass(d, l, rho=7850): return math.pi / 4 * d**2 * l * 1e-9 * rho
def shell_mass(w, h, L, wall, extra=0.30): return 2 * (w + h) * wall * L * 1e-9 * P.MAT["rho"] * (1 + extra)
M6802, M6807, M608, MPIN = ring_bearing_mass(24, 15, 5), ring_bearing_mass(47, 35, 7), ring_bearing_mass(22, 8, 7), pin_mass(6, 30)

def two_disc(printed=0.095):   # J2/J3: 2 cam 6802 + output 6802 + idle-side 6802 (encoder side) + 4 output pins + input pin
    return printed + 4 * M6802 + 5 * MPIN + 0.015 + 0.005
def one_disc(printed=0.055):   # J4/J5 CP3: input 6802 + cam 6802 + flange 6802 + 608 idle + 4 pins + input pin
    return printed + 3 * M6802 + M608 + 5 * MPIN + 0.010 + 0.005

def build(payload=None, scale=1.0, j45="17HS13-1334S"):
    a2, d4, d6 = CP2["a2_mm"] / 1000 * scale, CP2["d4_mm"] / 1000 * scale, CP2["d6_mm"] / 1000
    payload = P.PAYLOAD_KG if payload is None else payload
    M = P.MOTORS; xw = a2 + d4; xg = xw + d6
    up = shell_mass(56, 44, a2 * 1000, P.MAT["wall_mm"]); fa = shell_mass(46, 40, d4 * 1000, P.MAT["wall_mm"])
    items = [  # (name, kg, x from J2 axis [m], basis, group) arm horizontal & straight
        ("Upper-arm printed structure", up, a2 * 0.5, "ESTIMATE shell 56x44, 2.4 mm wall, +30 %", "upper"),
        ("J3 motor 17HS16-2004S on upper arm near J2", M["owned_nema17"]["mass"], a2 - 0.0597, "VERIFIED mass; CP3: 59.7 mm before J3 so Finn's owned 200 mm loop fits", "upper"),
        ("J3 GT2 3:1 stage (20T + 60T printed + owned 200 mm loop)", 0.025, a2 - 0.030, "ESTIMATE", "upper"),
        ("J2 spring cable bracket on upper arm", 0.010, 0.060, "ESTIMATE", "upper"),
        ("J3 two-disc 25:1 cycloid at elbow", two_disc(), a2, "ESTIMATE printed 95 g + 4x6802 + 5 pins + screws + AS5600", "elbow"),
        ("Forearm printed structure", fa, a2 + d4 * 0.5, "ESTIMATE shell 46x40, 2.4 mm wall, +30 %", "fore"),
        ("J4 motor 17HS13-1334S, 48.5 mm behind wrist (owned 158 mm loop)", M[j45]["mass"], xw - 0.0485, "VERIFIED mass", "fore"),
        ("J4 GT2 2:1, owned 158 mm loop (C = 48.5 mm) + pulleys", 0.020, xw - 0.025, "ESTIMATE", "fore"),
        ("J4 one-disc 25:1 cycloid at wrist", one_disc(), xw - 0.010, "ESTIMATE printed 60 g + 6802 + 2x608 + 5 pins", "wrist"),
        ("J5 motor 17HS13-1334S on J4 output", M[j45]["mass"], xw + 0.096, "VERIFIED mass; 35.9 mm beyond J5 (owned 122 mm loop)", "wrist"),
        ("J5 one-disc 25:1 cycloid + GT2 1.5:1 (owned 122 mm loop)", one_disc() + 0.012, xw + 0.060, "ESTIMATE", "wrist"),
        ("Wrist frame (link 4) + FM end caps", 0.110, xw + 0.030, "ESTIMATE", "wrist"),
        ("J6 MG996R (beside, at J5 height) + 44T gears + 6802 carrier bearing", P.SERVO_MG996R["mass"] + 0.035, xw + 0.060 + 0.000, "VERIFIED servo + ESTIMATE", "tool"),
        ("Gripper: MG996R + carrier + jaws + racks + pads", P.SERVO_MG996R["mass"] + 0.120, xw + 0.060 + 0.060, "VERIFIED servo + ESTIMATE", "tool"),
        ("LM2596 6 V servo buck (in forearm)", 0.015, a2 + 0.05, "ESTIMATE", "fore"),
        ("Wiring in arm", 0.070, a2 + 0.10, "ESTIMATE", "fore"),
        ("Inserts/fasteners not counted above", 0.045, a2 + 0.05, "ESTIMATE", "fore"),
        ("PAYLOAD 2 lb (COM at grasp point)", payload, xg, "Finn's target", "payload"),
    ]
    return dict(a2=a2, d4=d4, d6=d6, xw=xw, xg=xg, items=items, payload=payload, j45=j45)

def loads(B):
    it, a2, xw = B["items"], B["a2"], B["xw"]
    pl = lambda g: g == "payload"
    T2 = sum(m * G * x for n, m, x, b, g in it); I2 = sum(m * x * x for n, m, x, b, g in it)
    T2_self = sum(m * G * x for n, m, x, b, g in it if not pl(g))
    d3 = [(m, x, g) for n, m, x, b, g in it if g in ("fore", "wrist", "tool", "payload")]
    T3 = sum(m * G * (x - a2) for m, x, g in d3); I3 = sum(m * (x - a2) ** 2 for m, x, g in d3)
    T3_self = sum(m * G * (x - a2) for m, x, g in d3 if not pl(g))
    # J4 (pitch at wrist centre): everything beyond the J4 output (J5 motor/module, wrist housing, tool, payload)
    d4 = [(n, m, x, g) for n, m, x, b, g in it if g in ("tool", "payload") or n.startswith(("J5", "Wrist"))]
    T4 = sum(m * G * max(x - xw, 0.0) for n, m, x, g in d4) + 0.22 * G * 0.025  # J5 motor body ~25 mm off-axis ASSUMED
    I4 = sum(m * (x - xw) ** 2 for n, m, x, g in d4) + 0.0003
    # J5 (yaw): worst pose J4 at 90 deg so J5 axis is horizontal; carries tool + payload
    d5 = [(m, x) for n, m, x, b, g in it if g in ("tool", "payload")]
    x5 = xw + 0.060  # CP3: J5 axis is 60 mm beyond J4
    T5 = sum(m * G * (x - x5) for m, x in d5); I5 = sum(m * (x - x5) ** 2 for m, x in d5)
    I1 = I2 + 0.004  # + turret/J2 module about the vertical axis, ESTIMATE
    T_cb = sum(m * G * x for n, m, x, b, g in it if g == "upper") + sum(m * G * a2 for n, m, x, b, g in it if g in ("elbow", "fore", "wrist", "tool"))
    return dict(T2=T2, T2_self=T2_self, I2=I2, T3=T3, T3_self=T3_self, I3=I3, T4=T4, I4=I4, T5=T5, I5=I5, I1=I1, T_cb=T_cb)

def mout(mname, N, eta, i_set, k_speed=P.K_SPEED):
    # CP3 FIX: the A4988 VREF sets the PEAK phase current (current-vector magnitude = I_set, Allegro A4988 Table 2: 70.71 % per
    # phase at full step). Rated holding torque is with rated current in BOTH phases (vector sqrt(2) x I_rated).
    # CP1/CP2 used I_set / I_rated, which overstated every stepper margin by sqrt(2).
    m = P.MOTORS[mname]; cur = min(1.0, i_set / (math.sqrt(2) * m["I_rated"]))
    return m["T_hold"] * cur * k_speed * N * eta, m["T_hold"] * cur * N * eta, cur

def table(B, spring=True, i_set=None, j2belt=None):
    i_set = CP2["i_set"] if i_set is None else i_set
    L = loads(B); E = P.ETA; rows = []
    def add(j, act, trans, N, eta, Tg, I, fr, mname, acc, spd, note):
        Jr = P.MOTORS[mname]["J_rotor"] * N * N
        Treq = Tg + (I + Jr) * acc * d2r + fr
        Ts, Th, cur = mout(mname, N, eta, i_set)
        rpm = spd / 6 * N; ms = CP2["microstep"][j]
        rows.append(dict(joint=j, actuator=act, transmission=trans, N=N, eta=eta, current_factor=cur,
                         T_static=Tg, T_accel=(I + Jr) * acc * d2r, T_fric=fr, T_req=Treq, T_avail_speed=Ts,
                         margin=Ts / Treq, T_avail_hold=Th, hold_margin=(Th / Tg if Tg > 1e-9 else float("inf")),
                         motor_rpm=rpm, step_rate_kHz=rpm / 60 * 200 * ms / 1000, note=note))
    c = CP2; mo = P.MOTION
    add("J1", "17HS16-2004S (owned) in base", "GT2 20T->120T belt 6:1 (no cycloid)", c["J1"]["N"], c["J1"]["eta"], 0.0,
        L["I1"], c["J1"]["friction"], "owned_nema17", c["J1"]["accel"], c["J1"]["speed"], "vertical axis; accel cut to 30 deg/s^2")
    b2 = c["J2"]["belt"] if j2belt is None else j2belt
    Tcb = L["T_cb"] * (1 - P.SPRING_ERROR) if spring else 0.0
    add("J2", "17HS16-2004S (owned) in turret", f"GT2 {b2:.0f}:1 + two-disc 25:1 cycloid" + (" + spring" if spring else ""),
        b2 * 25, E["belt"] * E["cycloid"], L["T2"] - Tcb, L["I2"], 0.20, "owned_nema17", c["J2"]["accel"], c["J2"]["speed"], "gravity axis; 18 deg/s")
    add("J3", "17HS16-2004S (owned) on upper arm", "GT2 3:1 belt + two-disc 25:1 cycloid", 75, E["belt"] * E["cycloid"],
        L["T3"], L["I3"], 0.15, "owned_nema17", mo["J3"][1], mo["J3"][0], "gravity axis")
    add("J4", "17HS13-1334S (buy) 48.5 mm before J4", "GT2 2:1 long belt + one-disc 25:1 cycloid", 25 * c["J4"]["belt"], E["belt"] * E["cycloid"],
        L["T4"], L["I4"], 0.05, B["j45"], c["J4"]["accel"], c["J4"]["speed"], "wrist pitch, gravity axis; 45 deg/s")
    add("J5", "17HS13-1334S (buy) on J4 output", "GT2 1.5:1 (20T->30T) + one-disc 25:1 cycloid", 25 * c["J5"]["belt"], E["belt"] * E["cycloid"],
        L["T5"], L["I5"], 0.05, B["j45"], c["J5"]["accel"], c["J5"]["speed"], "wrist yaw; worst pose J4 at 90 deg; 45 deg/s")
    T6 = B["payload"] * G * 0.010
    rows.append(dict(joint="J6", actuator="MG996R (owned)", transmission="direct", N=1, eta=1.0, current_factor=None,
                     T_static=T6, T_accel=0.0004 * mo["J6"][1] * d2r, T_fric=0.02, T_req=T6 + 0.0004 * mo["J6"][1] * d2r + 0.02,
                     T_avail_speed=P.SERVO_MG996R["T_stall_6v"] * 0.5,
                     margin=P.SERVO_MG996R["T_stall_6v"] * 0.5 / (T6 + 0.0004 * mo["J6"][1] * d2r + 0.02),
                     T_avail_hold=P.SERVO_MG996R["T_stall_6v"], hold_margin=P.SERVO_MG996R["T_stall_6v"] / max(T6, 1e-9),
                     motor_rpm=None, step_rate_kHz=None, note="10 mm payload COM offset ASSUMED; 50 % of 6 V stall"))
    return rows, L, Tcb

def repeat(B):
    lev = {"J1": B["xg"], "J2": B["xg"], "J3": B["d4"] + B["d6"], "J4": B["d6"], "J5": B["d6"] - 0.060, "J6": 0.010}
    N = {"J1": CP2["J1"]["N"], "J2": 25 * CP2["J2"]["belt"], "J3": 75, "J4": 50, "J5": 37.5}
    lsb = 360 / 4096; noise3 = 3 * 0.015
    rows = []
    for j in ["J1", "J2", "J3", "J4", "J5", "J6"]:
        if j == "J6":
            s = {"encoder quantisation+noise": 0.0, "servo deadband": 0.45, "residual motor step": 0.0, "settle band +/-1 LSB": 0.0}
        else:
            s = {"encoder quantisation+noise": lsb / 2 + noise3, "servo deadband": 0.0,
                 "residual motor step": (1.8 / CP2["microstep"][j]) / N[j], "settle band +/-1 LSB": lsb}
        rows.append(dict(joint=j, lever_mm=lev[j] * 1000, **{k + " [mm]": v * d2r * lev[j] * 1000 for k, v in s.items()}))
    ks = [k for k in rows[0] if k.endswith("[mm]")]
    rss = math.sqrt(sum(r[k] ** 2 for r in rows for k in ks))
    wc = sum(r[k] for r in rows for k in ks)
    bl = P.BACKLASH_CYC_ARCMIN / 60
    ol = {"J1": 0.25 * d2r * lev["J1"] * 1000}  # GT2 belt backlash ~0.25 deg at 120T pulley ASSUMED
    for j in ["J2", "J3", "J4", "J5"]: ol[j] = bl * d2r * lev[j] * 1000
    return rows, dict(rss_closed_mm=rss, worst_case_closed_mm=wc, open_loop_backlash_mm=ol,
                      open_loop_worst_mm=sum(ol.values()) + rows[5]["servo deadband [mm]"], target_mm=5.0)

def poweroff(B, rows, L, Tcb):
    out = []
    for j, mname, N in (("J2", "owned_nema17", 25 * CP2["J2"]["belt"]), ("J3", "owned_nema17", 75), ("J4", B["j45"], 50), ("J5", B["j45"], 37.5)):
        resist = P.MOTORS[mname]["T_detent"] * N / P.ETA["cycloid_back"]
        Tg = [r for r in rows if r["joint"] == j][0]["T_static"]
        pay = P.PAYLOAD_KG * G * {"J2": B["xg"], "J3": B["d4"] + B["d6"], "J4": B["d6"], "J5": B["d6"] - 0.060}[j]
        out.append(dict(joint=j, detent_resist_Nm=resist, gravity_loaded_Nm=Tg, holds_loaded=resist > Tg,
                        gravity_empty_Nm=Tg - pay, holds_empty=resist > Tg - pay,
                        note="detent ASSUMED (not on datasheet); cycloid backdrive friction not counted -> conservative"))
    return out

def tradeoff(spring=True):
    def mn(scale, pay):
        B = build(payload=pay, scale=scale); r, _, _ = table(B, spring=spring)
        return min(x["margin"] for x in r if x["joint"] in ("J1", "J2", "J3", "J4", "J5"))
    lo, hi = 0.0, 3.0
    for _ in range(40):
        mid = (lo + hi) / 2; lo, hi = (mid, hi) if mn(1.0, mid) >= P.MARGIN_TARGET else (lo, mid)
    pay = lo; lo, hi = 0.5, 1.5
    for _ in range(40):
        mid = (lo + hi) / 2; lo, hi = (mid, hi) if mn(mid, P.PAYLOAD_KG) >= P.MARGIN_TARGET else (lo, mid)
    return dict(payload_max_at_460_kg=pay, reach_max_at_2lb_mm=(CP2["a2_mm"] + CP2["d4_mm"]) * lo + CP2["d6_mm"])

def power_budget(rows):
    """Supply-current estimate on the 24 V bus. RMS phase current = 0.707 x I_set (microstepping)."""
    I = CP2["i_set"]; irms = 0.707 * I
    res = []
    for j, mname in (("J1", "owned_nema17"), ("J2", "owned_nema17"), ("J3", "owned_nema17"), ("J4", "17HS13-1334S"), ("J5", "17HS13-1334S")):
        R = P.MOTORS[mname]["R_phase"]; cu = 2 * irms ** 2 * R
        r = [x for x in rows if x["joint"] == j][0]
        mech = r["T_req"] * {"J1": CP2["J1"]["speed"], "J2": CP2["J2"]["speed"], "J4": 45.0, "J5": 45.0}.get(j, P.MOTION[j][0]) * d2r
        drv = 2 * irms ** 2 * (0.32 + 0.32) + 0.1  # A4988 Rds(on) source+sink typ 320 mOhm each (VERIFIED datasheet) + 0.1 W quiescent ASSUMED
        drv_max = 2 * irms ** 2 * (0.43 + 0.43) + 0.1
        res.append(dict(load=f"{j} stepper", copper_W=cu, mech_peak_W=mech, driver_W=drv, driver_W_maxRds=drv_max, total_W=cu + mech + drv))
    servo = dict(load="J6 + gripper MG996R via LM2596 (6 V)", copper_W=0, mech_peak_W=0, driver_W=0, driver_W_maxRds=0,
                 total_W=(6.0 * (0.5 + 1.2)) / 0.85)   # ASSUMED avg 0.5 A J6 + 1.2 A gripper squeeze, 85 % buck efficiency
    logic = dict(load="Mega + encoders + RS-485 + relay + fan", copper_W=0, mech_peak_W=0, driver_W=0, driver_W_maxRds=0,
                 total_W=5 * 0.25 / 0.85 + 0.07 * 5 + 24 * 0.10)   # ASSUMED 250 mA @5 V, relay coil 70 mA, fan 0.1 A
    res += [servo, logic]
    tot = sum(r["total_W"] for r in res)
    peak = tot + (6 * 2 * 2.5 / 0.85 - servo["total_W"])  # both servos at stall (2.5 A each, tracker)
    return res, dict(typical_W=tot, typical_A_24V=tot / 24, peak_W=peak, peak_A_24V=peak / 24)

def thermal(pb):
    out = []
    for r in pb:
        if "stepper" not in r["load"]: continue
        for label, P_, rth in (("datasheet board (RthJA 32 C/W), typ Rds", r["driver_W"], 32.0),
                               ("2-layer clone, no heatsink (RthJA ~60 C/W ASSUMED), max Rds", r["driver_W_maxRds"], 60.0),
                               ("2-layer clone + stick-on heatsink + fan (~35 C/W ASSUMED), max Rds", r["driver_W_maxRds"], 35.0)):
            out.append(dict(joint=r["load"], case=label, P_W=P_, Tamb_C=40.0, Tj_C=40.0 + P_ * rth, TJmax_C=150.0))
    return out

def spring(L):
    a, b = CP2["spring"]["a"], CP2["spring"]["b"]
    k = L["T_cb"] / (a * b)
    dmax = math.sqrt(a * a + b * b + 2 * a * b * math.cos(math.radians(180 - 100)))  # J2 up to 100 deg from vertical
    return dict(T_cb_Nm=L["T_cb"], a_m=a, b_m=b, k_N_per_mm=k / 1000, max_stretch_mm=dmax * 1000, max_force_N=k * dmax,
                two_springs_each_k=k / 2000, note="T = k*a*b*sin(theta) matches m*g*r*sin(theta) at every angle (zero-free-length via cable)")

def fmt(x):
    if x is None: return "-"
    if isinstance(x, bool): return "yes" if x else "NO"
    if isinstance(x, float): return "inf" if math.isinf(x) else f"{x:.2f}"
    return str(x)
def md(rows, cols=None):
    cols = cols or list(rows[0].keys())
    return "| " + " | ".join(cols) + " |\n|" + "---|" * len(cols) + "\n" + "".join("| " + " | ".join(fmt(r[c]) for c in cols) + " |\n" for r in rows)
def wcsv(name, rows):
    with open(os.path.join(OUT, name), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)

def main():
    B = build(); rows, L, Tcb = table(B)
    rowsB, _, _ = table(B, spring=False)
    rows5, _, _ = table(B, spring=True, j2belt=4.0)
    mb = [dict(item=n, group=g, mass_g=m * 1000, x_from_J2_mm=x * 1000, basis=b) for n, m, x, b, g in B["items"]]
    moving = sum(r["mass_g"] for r in mb if r["group"] != "payload")
    rep, rs = repeat(B); po = poweroff(B, rows, L, Tcb); pb, pbs = power_budget(rows); th = thermal(pb); sp = spring(L)
    tA, tB = tradeoff(True), tradeoff(False)
    for n, r in (("torque_A_spring.csv", rows), ("torque_B_nospring.csv", rowsB), ("mass_budget.csv", mb), ("repeatability.csv", rep),
                 ("power_budget.csv", pb), ("a4988_thermal.csv", th), ("poweroff.csv", po)):
        wcsv(n, r)
    cols = ["joint", "actuator", "transmission", "N", "current_factor", "T_static", "T_accel", "T_fric", "T_req", "T_avail_speed",
            "margin", "T_avail_hold", "hold_margin", "motor_rpm", "step_rate_kHz"]
    s = ["# Sizing tables, CP3 (calc/sizing_cp3.py), A4988 current convention corrected (see ../verification/stepper_current_recheck.md)\n",
         f"Reach {B['xg']*1000:.0f} mm (a2 {B['a2']*1000:.0f} + d4 {B['d4']*1000:.0f} + d6 {B['d6']*1000:.0f}); "
         f"moving mass beyond J2 {moving:.0f} g; payload {B['payload']*1000:.0f} g at the grasp point. Torques in N*m at the joint output.\n",
         "## A. Recommended: J2 spring counterbalance\n", md(rows, cols),
         f"\nSpring torque used: {Tcb:.2f} N*m (= {L['T_cb']:.2f} target x 0.9 for 10 % error).\n",
         "## B. 5:1 belt but no spring (shows why the spring stays)\n", md(rowsB, cols),
         "## B2. Spring but the CP1 4:1 J2 belt (why the belt went to 5:1)\n", md(rows5, cols),
         "## Mass budget\n", md(mb), f"\nTotal moving mass beyond J2 (excl. payload): {moving:.0f} g\n",
         "## Repeatability at the grasp point (full reach, closed on output encoders)\n", md(rep),
         "```\n" + json.dumps(rs, indent=1, default=float) + "\n```\n",
         "## Power-off hold (no brake)\n", md(po),
         "## Reach/payload limits (margin >= 1.5 on J1-J5)\n```\n" + json.dumps(dict(with_spring=tA, without_spring=tB), indent=1) + "\n```\n",
         "## 24 V power budget\n", md(pb), "```\n" + json.dumps(pbs, indent=1) + "\n```\n",
         "## A4988 junction temperature at 1.2 A\n", md(th),
         "## J2 counterbalance spring\n```\n" + json.dumps(sp, indent=1) + "\n```\n"]
    open(os.path.join(OUT, "tables.md"), "w").write("".join(s))
    json.dump(dict(moving_g=moving, loads=L, Tcb_used=Tcb, repeat=rs, tradeoff=dict(A=tA, B=tB), power=pbs, spring=sp,
                   margins={r["joint"]: r["margin"] for r in rows}), open(os.path.join(OUT, "summary.json"), "w"), indent=1, default=float)
    print("".join(s))

if __name__ == "__main__":
    main()
