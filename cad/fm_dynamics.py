"""FM-6 CP6 dynamics (inline 20:1 cycloid on every J2-J5 motor face, no belts on J2-J5): MuJoCo model built from urdf/fm6.urdf (masses, inertias, joints) plus
  - reflected motor-rotor and pulley inertia through each reduction (MuJoCo 'armature'),
  - payload at the TCP, J2 counterbalance spring torque,
  - stepper pull-out torque vs speed (24 V, A4988 peak current per joint I_SET, sqrt(2) convention),
  - gearbox friction/efficiency (from fm_gearbox_friction.py),
and static joint wrenches for the FEA load cases.
    python fm_dynamics.py   -> ../docs/verification/dynamics/*.json + plots
"""
import json, math, os, sys
import xml.etree.ElementTree as ET
import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__)); REL = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(REL, "calc")); sys.path.insert(0, HERE)
import params as P
from fm_params import BELTS, CYC, SPRING_K_EACH, SPRING_N, SPRING_B, SPRING_A, J6_GEAR_T, J6_SERVO_GEAR_T
G = 9.81
LB = 0.45359237
JOINTS = ("J1", "J2", "J3", "J4", "J5", "J6")
import fm_inline_cycloid as ICM
CYC_RATIO = float(ICM.IC["N"] - 1)                               # 20:1 inline gearbox, motor shaft straight into the cam
RATIO = {"J1": BELTS["J1"][2] / BELTS["J1"][1]}                  # J1 keeps its 20T->120T belt (motor in the base drum, turret on 6807s)
for j in ("J2", "J3", "J4", "J5"):
    RATIO[j] = CYC_RATIO
MOTOR = {"J1": "owned_nema17", "J2": "owned_nema17", "J3": "owned_nema17", "J4": "17HS08-1004S", "J5": "17HS08-1004S"}
MICROSTEP = {"J1": 16, "J2": 16, "J3": 16, "J4": 16, "J5": 16}  # firmware joint_config.h
STEP_RATE_MAX = 10000.0                                          # JC_MAX_STEP_RATE_HZ
I_SET_J = {"J1": 1.2, "J2": 1.2, "J3": 1.5, "J4": 1.0, "J5": 1.0}   # A4988 peak. J3 1.5 A (Tj ~113 C with heat sink + base fan; stall output 3.44 < 3.47 lobe rating); J2 rides on 6 springs
I_SET = 1.2
V_BUS = 24.0
NP = 50                                                          # rotor pole pairs (1.8 deg hybrid stepper)
RDS = 0.43 * 2                                                   # A4988 source + sink on-resistance (ohm), Allegro max

# ---------------------------------------------------------------- inertia of the transmission parts (kg m^2), ASSUMED from the CAD sizes
def disc_J(m, r): return 0.5 * m * r * r
J_PULLEY20 = disc_J(0.008, 0.0065)              # owned aluminium 20T pulley with hub, ~8 g (ASSUMED)
def printed_pulley_J(z):                        # printed GT2 pulley, PLA ~40 % infill, PD = 2z/pi mm, 7 mm band + flanges
    r = z / math.pi * 1e-3; m = 1240 * math.pi * r * r * 0.009 * 0.55
    return disc_J(m, r)
J_JOURNAL = 4e-7                                 # input journal + eccentric + steel axle (small)
J_CAM = 1.2e-7                                    # PETG cam + 4 x 6700 inner rings on the motor shaft (ESTIMATE from the CAD)
def armature(j):
    """Joint-side reflected inertia: J1 (J_rotor + J_20T) N^2; J2-J5 (J_rotor + J_cam) 20^2."""
    m = P.MOTORS[MOTOR[j]] if j in MOTOR else None
    if j == "J1":
        return (m["J_rotor"] + J_PULLEY20) * RATIO[j] ** 2 + 0.0          # the 120T pulley turns with the joint (in link1 mass)
    if j in ("J2", "J3", "J4", "J5"):
        return (m["J_rotor"] + J_CAM) * RATIO[j] ** 2
    return 1e-5   # J6 servo (geared servo internals unknown; small)

# ---------------------------------------------------------------- stepper torque
def kt(mname):
    m = P.MOTORS[mname]; return m["T_hold"] / (math.sqrt(2) * m["I_rated"])

def pullout(mname, w_motor, i_set=None, v=V_BUS, j=None):
    """Max torque (N m) at motor speed w (rad/s): current limited by the chopper setting or by the bus voltage against
    back-EMF + inductive reactance (current in phase with back-EMF). Steady-state phasor model; ignores resonance and decay-mode
    limits, so the design uses it with a margin (MARGIN_DYN)."""
    if i_set is None: i_set = I_SET_J.get(j, I_SET)
    m = P.MOTORS[mname]; K = kt(mname); R = m["R_phase"] + RDS; L = m["L_mH"] * 1e-3
    we = NP * abs(w_motor); E = K * abs(w_motor)
    a = R * R + (we * L) ** 2; b = 2 * R * E; c = E * E - v * v
    imax = (-b + math.sqrt(max(b * b - 4 * a * c, 0))) / (2 * a) if c < 0 else 0.0
    return K * min(i_set, imax), min(i_set, imax)

MARGIN_DYN = 1.5      # demand must stay below pull-out / 1.5 (resonance, supply sag, model error)
J_FRICTION = {"J1": 0.30}   # N m at the joint while moving: turret 6807 pair + 120T belt drag (ASSUMED, CP3 sizing value; measure with a luggage scale)

# ---------------------------------------------------------------- MJCF from the URDF
def build_model(payload_kg=0.0, arm=True, urdf=os.path.join(REL, "urdf", "fm6.urdf")):
    r = ET.parse(urdf).getroot()
    links = {l.get("name"): l for l in r.findall("link")}
    joints = r.findall("joint")
    children = {}
    for jn in joints:
        children.setdefault(jn.find("parent").get("link"), []).append(jn)
    def inertial(l):
        it = l.find("inertial")
        if it is None: return ""
        o = it.find("origin").get("xyz"); m = float(it.find("mass").get("value")); I = it.find("inertia")
        f = lambda k: float(I.get(k))
        return (f'<inertial pos="{o}" mass="{m}" fullinertia="{f("ixx")} {f("iyy")} {f("izz")} {f("ixy")} {f("ixz")} {f("iyz")}"/>')
    def body(lname, jn=None, depth=1):
        s = ""
        if jn is not None:
            o = jn.find("origin").get("xyz"); ax = jn.find("axis").get("xyz") if jn.find("axis") is not None else "0 0 1"
            s += f'<body name="{lname}" pos="{o}">'
            t = jn.get("type"); name = jn.get("name")
            if t == "revolute":
                lim = jn.find("limit")
                s += (f'<joint name="{name}" type="hinge" axis="{ax}" range="{lim.get("lower")} {lim.get("upper")}" limited="true" '
                      f'armature="{armature(name) if arm else 0.0:.6g}" damping="0"/>')
            elif t == "prismatic":
                s += f'<joint name="{name}" type="slide" axis="{ax}" range="0.005 0.045"/>'
            elif t == "fixed":
                pass
        else:
            s += f'<body name="{lname}">'
        s += inertial(links[lname]) if lname in links and links[lname].find("inertial") is not None else ""
        if lname == "tcp":
            s += '<site name="tcp" pos="0 0 0"/>'
            if payload_kg > 0:
                s += f'<body name="payload" pos="0 0 0"><inertial pos="0 0 0" mass="{payload_kg}" diaginertia="2e-5 2e-5 2e-5"/></body>'
            elif True:
                s += '<inertial pos="0 0 0" mass="1e-6" diaginertia="1e-9 1e-9 1e-9"/>'
        for c in children.get(lname, []):
            s += body(c.find("child").get("link"), c, depth + 1)
        return s + "</body>"
    xml = ('<mujoco model="fm6"><compiler angle="radian" autolimits="true"/><option gravity="0 0 -9.81" timestep="0.001"/>'
           '<worldbody>' + body("base") + '</worldbody></mujoco>')
    # base is fixed: MuJoCo bodies without joints are welded to their parent (world)
    return mujoco.MjModel.from_xml_string(xml)

def qidx(m, name): return m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, name)]
def didx(m, name): return m.jnt_dofadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, name)]

def spring_torque(q2, scale=0.9):
    """J2 counterbalance (zero-free-length cable): T = k a b sin(q2), opposing the arm's tip-over. scale 0.9 = SPRING_ERROR."""
    return scale * SPRING_N * SPRING_K_EACH * SPRING_A * SPRING_B * 1e-3 * math.sin(q2)

def set_pose(m, d, pose):
    d.qpos[:] = 0; d.qvel[:] = 0; d.qacc[:] = 0
    for k, v in pose.items():
        d.qpos[qidx(m, k)] = math.radians(v)
    jl = qidx(m, "JL"); d.qpos[jl] = 0.025; d.qpos[qidx(m, "JR")] = 0.025

def joint_wrenches(pose, payload_kg, ext_tcp_force=(0, 0, 0)):
    """Static wrench carried by each joint (force and moment that the parent exerts on the child subtree, world axes, moment
    about the joint origin) from gravity of every body after the joint + payload + an extra TCP force. Returns dict and
    the joint-axis torque (without the spring)."""
    m = build_model(payload_kg); d = mujoco.MjData(m)
    set_pose(m, d, pose); mujoco.mj_forward(m, d)
    out = {}
    tcp = d.site_xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "tcp")].copy()
    for j in JOINTS:
        jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j); b0 = m.jnt_bodyid[jid]
        p = d.xanchor[jid].copy(); ax = d.xaxis[jid].copy()
        sub = [b for b in range(m.nbody) if is_desc(m, b, b0)]
        F = np.zeros(3); M = np.zeros(3)
        for b in sub:
            w = np.array([0, 0, -G * m.body_mass[b]]); c = d.xipos[b]
            F += w; M += np.cross(c - p, w)
        fe = np.asarray(ext_tcp_force, float); F += fe; M += np.cross(tcp - p, fe)
        # the joint carries the reaction: parent pushes with -(load)
        out[j] = dict(origin_mm=(p * 1000).tolist(), axis=ax.tolist(), F_N=(-F).tolist(), M_Nm=(-M).tolist(), T_axis_Nm=float(-M.dot(ax)),
                      tcp_mm=(tcp * 1000).tolist())
    return out

def is_desc(m, b, root):
    while b > 0:
        if b == root: return True
        b = m.body_parentid[b]
    return False

# ================================================================ CP5 dynamic check
FW_VMAX = {"J1": 30.0, "J2": 18.0, "J3": 30.0, "J4": 45.0, "J5": 45.0}     # firmware/fm_mega/joint_config.h
FW_ACC = {"J1": 30.0, "J2": 36.0, "J3": 60.0, "J4": 90.0, "J5": 90.0}
STEPS_PER_DEG = {j: 200 * MICROSTEP[j] * RATIO[j] / 360.0 for j in MICROSTEP}   # J1 53.33, J2-J5 177.78
ETA_BELT = 0.95
_ETA_TAB = {}
def eta_table():
    """Inline cycloid efficiency vs output torque (fm_gearbox_opt model, the IC geometry) for grease and dry, interpolated."""
    if _ETA_TAB: return _ETA_TAB
    import fm_gearbox_opt as GO
    c = ICM.IC
    d = GO.Design(R=c["R"], rp=c["rp"], e=c["e"], N=c["N"], clr=c["clr"], t=c["t"], ndisc=c["ndisc"], pin_r=c["pin_r"],
                  pin_d=c["pin_d"], pin_clr=c["pin_clr"], n_pins=c["n_pins"], name="IC")
    Ts = (0.25, 0.5, 1.0, 2.0, 3.0, 4.0)
    for lub in ("grease", "dry"):
        _ETA_TAB[("IC", lub)] = (np.array(Ts), np.array([d.evaluate(T, lub, nth=4)["eta"] for T in Ts]))
    return _ETA_TAB

def eta_joint(j, T_out, lub):
    if j == "J1": return ETA_BELT * 0.98            # belt + turret 6807 pair (ASSUMED 2 %)
    Ts, es = eta_table()[("IC", lub)]
    return float(np.interp(abs(T_out), Ts, es))                 # no belt on J2-J5

def motor_demand(j, tau_joint, lub="dry"):
    """Motor torque to produce joint torque tau (driving case: the gearbox losses add). Conservative for braking too."""
    return abs(tau_joint) / (RATIO[j] * eta_joint(j, tau_joint, lub))

def trap(dq, v, a, dt=0.002):
    """Trapezoid (or triangle) profile from 0 to dq (deg) at v (deg/s), a (deg/s^2): t, q, qd, qdd arrays."""
    s = math.copysign(1, dq) if dq else 1.0; D = abs(dq)
    if D < 1e-9: return np.array([0.0]), np.zeros(1), np.zeros(1), np.zeros(1)
    ta = v / a
    if a * ta * ta > D: ta = math.sqrt(D / a); v = a * ta; tc = 0.0
    else: tc = (D - a * ta * ta) / v
    T = 2 * ta + tc; t = np.arange(0, T + dt, dt)
    q = np.where(t < ta, 0.5 * a * t ** 2, np.where(t < ta + tc, 0.5 * a * ta ** 2 + v * (t - ta), D - 0.5 * a * np.clip(T - t, 0, None) ** 2))
    qd = np.where(t < ta, a * t, np.where(t < ta + tc, v, a * np.clip(T - t, 0, None)))
    qdd = np.where(t < ta, a, np.where(t < ta + tc, 0.0, -a))
    return t, s * q, s * qd, s * qdd

def spring_sign(m, d):
    set_pose(m, d, {"J2": 90}); mujoco.mj_forward(m, d)
    return math.copysign(1, d.qfrc_bias[didx(m, "J2")])

def run_moves(moves, payload_kg, vmax=FW_VMAX, acc=FW_ACC, lub="dry", dt=0.002):
    """Each move: (pose_from, pose_to). All joints start together, each on its own trapezoid. Inverse dynamics every dt."""
    m = build_model(payload_kg); d = mujoco.MjData(m); sg = spring_sign(m, d)
    stats = {j: dict(tau_max=0.0, demand_max=0.0, ratio_max=0.0, w_motor_max=0.0, step_rate_max=0.0) for j in FW_VMAX}
    series = []
    tt = 0.0
    for p0, p1 in moves:
        prof = {}
        for j in FW_VMAX:
            prof[j] = trap(p1.get(j, 0) - p0.get(j, 0), vmax[j], acc[j], dt)
        n = max(len(v[0]) for v in prof.values())
        for k in range(n):
            set_pose(m, d, {})
            for j in FW_VMAX:
                t, q, qd, qdd = prof[j]; kk = min(k, len(t) - 1); end = k >= len(t)
                d.qpos[qidx(m, j)] = math.radians(p0.get(j, 0) + q[kk])
                d.qvel[didx(m, j)] = 0.0 if end else math.radians(qd[kk])
                d.qacc[didx(m, j)] = 0.0 if end else math.radians(qdd[kk])
            mujoco.mj_inverse(m, d)
            row = {"t": tt + k * dt}
            for j in FW_VMAX:
                tau = float(d.qfrc_inverse[didx(m, j)])
                if j == "J2": tau -= sg * spring_torque(float(d.qpos[qidx(m, "J2")]))
                if j in J_FRICTION and (d.qvel[didx(m, j)] != 0 or d.qacc[didx(m, j)] != 0): tau = abs(tau) + J_FRICTION[j]
                w = abs(d.qvel[didx(m, j)]) * RATIO[j]
                dem = motor_demand(j, tau, lub); avail = pullout(MOTOR[j], w, j=j)[0]
                st = stats[j]; st["tau_max"] = max(st["tau_max"], abs(tau)); st["demand_max"] = max(st["demand_max"], dem)
                st["ratio_max"] = max(st["ratio_max"], dem / avail); st["w_motor_max"] = max(st["w_motor_max"], w * 60 / (2 * math.pi))
                st["step_rate_max"] = max(st["step_rate_max"], math.degrees(abs(d.qvel[didx(m, j)])) * STEPS_PER_DEG[j])
                row[j] = (tau, dem, avail)
            series.append(row)
        tt += n * dt
    for j, st in stats.items():
        st["margin"] = 1 / st["ratio_max"] if st["ratio_max"] > 0 else float("inf")
    return stats, series

def worst_single(j, payload_kg, a, v, lub="dry"):
    """Demand of joint j alone accelerating at a (deg/s^2) at speed v from its worst static pose (others fixed)."""
    pose = {"J2": 90.0}
    if j == "J5": pose.update({"J4": -90.0, "J5": -90.0})      # wrist down, tool turned sideways: J5's worst gravity pose
    m = build_model(payload_kg); d = mujoco.MjData(m); sg = spring_sign(m, d)
    worst = 0.0
    for sgn in (1, -1):
        set_pose(m, d, pose)
        d.qvel[didx(m, j)] = math.radians(v) * sgn; d.qacc[didx(m, j)] = math.radians(a) * sgn
        mujoco.mj_inverse(m, d)
        tau = float(d.qfrc_inverse[didx(m, j)])
        if j == "J2": tau -= sg * spring_torque(math.radians(90.0))
        if j in J_FRICTION and (a or v): tau = abs(tau) + J_FRICTION[j]
        w = math.radians(v) * RATIO[j]
        worst = max(worst, motor_demand(j, tau, lub) / pullout(MOTOR[j], w, j=j)[0])
    return worst, tau

def safe_accel(j, payload_kg, v, lub="dry", margin=MARGIN_DYN):
    lo, hi = 0.0, 5000.0
    if worst_single(j, payload_kg, 0.0, v, lub)[0] * margin > 1: return 0.0
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        if worst_single(j, payload_kg, mid, v, lub)[0] * margin <= 1: lo = mid
        else: hi = mid
    return lo

def main():
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    outd = os.path.join(REL, "docs", "verification", "dynamics"); os.makedirs(outd, exist_ok=True)
    PL = 0.5 * LB                                    # CP6 rated payload, 0.5 lb at full reach
    home = {"J2": 0, "J3": 0, "J4": 0, "J5": 0}
    reach = {"J2": 90, "J3": 0, "J4": 0, "J5": 0}
    pick = {"J1": -60, "J2": 60, "J3": 60, "J4": -30, "J5": 0}
    place = {"J1": 90, "J2": 45, "J3": 80, "J4": -35, "J5": -60}
    side = {"J1": 0, "J2": 90, "J3": 0, "J4": 0, "J5": -90}
    back = {"J1": -150, "J2": -60, "J3": -90, "J4": 60, "J5": 60}
    moves = [(home, reach), (reach, pick), (pick, place), (place, side), (side, back), (back, home), (home, {"J1": 150, "J2": 110, "J3": 0, "J4": 0, "J5": 0})]
    res = dict(firmware=dict(vmax=FW_VMAX, accel=FW_ACC, steps_per_deg=STEPS_PER_DEG, i_set=I_SET_J), ratio=RATIO,
               armature={j: armature(j) for j in FW_VMAX}, margin_required=MARGIN_DYN, payload_kg=PL,
               design_case="grease (the build notes require greased gearboxes); dry shown for reference", eta={}, cases={}, safe={}, pullout={})
    for j in ("J2", "J3", "J4", "J5"):
        res["eta"][j] = {lub: [[float(T), round(eta_joint(j, T, lub), 3)] for T in (0.5, 1, 2, 3)] for lub in ("grease", "dry")}
    for j in FW_VMAX:
        res["pullout"][j] = [[rpm, round(pullout(MOTOR[j], rpm * 2 * math.pi / 60, j=j)[0], 4)] for rpm in (0, 100, 200, 375, 600, 900)]
    for lub in ("grease", "dry"):
        st, ser = run_moves(moves, PL, lub=lub)
        res["cases"][f"0.5lb_{lub}"] = {j: {k: round(v, 4) for k, v in s_.items()} for j, s_ in st.items()}
        if lub == "grease":
            fig, ax = plt.subplots(5, 1, figsize=(10, 12), sharex=True)
            t = [r["t"] for r in ser]
            for i, j in enumerate(FW_VMAX):
                ax[i].plot(t, [r[j][1] for r in ser], label="motor torque needed (greased gearbox)")
                ax[i].plot(t, [r[j][2] / MARGIN_DYN for r in ser], "--", label="pull-out / 1.5")
                ax[i].set_ylabel(f"{j} N m"); ax[i].grid(alpha=.3)
            ax[0].legend(); ax[-1].set_xlabel("s"); ax[0].set_title("Pick-and-place sequence at the firmware speeds, 0.5 lb payload")
            fig.tight_layout(); fig.savefig(os.path.join(outd, "demand_0.5lb.png"), dpi=90); plt.close(fig)
    for j in FW_VMAX:
        v_step = 10000.0 / STEPS_PER_DEG[j]
        res["safe"][j] = dict(vmax_step_rate=round(v_step, 1), fw_vmax=FW_VMAX[j], fw_accel=FW_ACC[j],
                              safe_accel_grease=round(safe_accel(j, PL, FW_VMAX[j], "grease"), 1),
                              static_margin_grease=round(1 / max(1e-6, worst_single(j, PL, 0.0, 0.0, "grease")[0]), 2),
                              static_margin_dry=round(1 / max(1e-6, worst_single(j, PL, 0.0, 0.0, "dry")[0]), 2),
                              margin_at_fw_grease=round(1 / max(1e-6, worst_single(j, PL, FW_ACC[j], FW_VMAX[j], "grease")[0]), 2),
                              margin_at_fw_dry=round(1 / max(1e-6, worst_single(j, PL, FW_ACC[j], FW_VMAX[j], "dry")[0]), 2))
    json.dump(res, open(os.path.join(outd, "dynamics.json"), "w"), indent=1)
    print(json.dumps(res["safe"], indent=1)); print(json.dumps(res["cases"], indent=1))

if __name__ == "__main__":
    main()
