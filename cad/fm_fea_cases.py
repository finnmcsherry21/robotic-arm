"""FM-6 CP6 load cases for every structural printed part (FEA with fm_fea.py) and the analytic checks
(output pins, lobe contact, gear teeth, inserts).

    python fm_fea_cases.py [part ...]      -> ../docs/verification/fea/<part>.json  (+ summary.json via --summary)

Load cases
  LC1  0.5 lb payload (CP6 rating), worst pose (arm straight out, J5 turned 90 deg), x 1.2 dynamic factor.  Target SF >= 2.
  LC2  motor stall: the joint's motor at its A4988 current (fm_dynamics.I_SET_J) through the 20:1 inline gearbox (greased
       efficiency) pushing the arm against an obstacle at the TCP, with the 0.5 lb payload.  Target SF >= 1.5 in the bulk.
  CREEP sustained spring preload / parked-arm load: PLA stress <= 0.25 x tensile (ASSUMED long-term limit, DFP T22 has
       no number), so <= 8.75 MPa for PLA, 12.75 for PETG.
Each part is meshed from its own STEP (part frame = the frame fm_arm.py builds it in), printed-orientation anisotropy from
print/print_table.json, shell/infill per profile. Loads enter through RBE3-style distributed wrenches on the real screw /
pin / bearing surfaces; supports are the surfaces that bolt the part to its neighbour.
"""
import json, math, os, sys, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); REL = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import fm_fea as FE
import fm_dynamics as DY
import fm_gearbox_opt as GO
import mujoco
from fm_params import *
import fm_arm as A
import fm_lib as L

OUT = os.path.join(REL, "docs", "verification", "fea"); os.makedirs(OUT, exist_ok=True)
PT = {r["part"]: r for r in json.load(open(os.path.join(REL, "print", "print_table.json")))}
STEP = lambda n: os.path.join(REL, "step", "parts", f"FM_{n}.step")
LB = DY.LB; G = 9.81
DYN = 1.2
CREEP_FRAC = 0.25

# ------------------------------------------------------------------ predicates
AX = {"x": 0, "y": 1, "z": 2}
def cyl(c, ax, r, a0, a1, tol=0.35):
    i = AX[ax]; o = [k for k in range(3) if k != i]
    def p(x, y, z):
        P = (x, y, z)
        d = np.hypot(P[o[0]] - c[o[0]], P[o[1]] - c[o[1]])
        return (np.abs(d - r) < tol) & (P[i] >= a0 - 1e-6) & (P[i] <= a1 + 1e-6)
    return p
def plane(ax, v, lo=(-1e9, -1e9, -1e9), hi=(1e9, 1e9, 1e9), tol=0.05):
    i = AX[ax]
    def p(x, y, z):
        P = (x, y, z)
        m = np.abs(P[i] - v) < tol
        for k in range(3):
            if k != i: m &= (P[k] >= lo[k]) & (P[k] <= hi[k])
        return m
    return p
def OR(*ps):
    return lambda x, y, z: np.logical_or.reduce([p(x, y, z) for p in ps])

def bc(r, n, a0):
    return [(r * math.cos(math.radians(a0 + 360 * k / n)), r * math.sin(math.radians(a0 + 360 * k / n))) for k in range(n)]

# ------------------------------------------------------------------ joint loads from the MuJoCo model
def body_R(m, d, name):
    return d.xmat[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, name)].reshape(3, 3).copy()

def subtree_load(joint, pose, payload, ext=(0, 0, 0), frame="link2"):
    """Load the subtree after `joint` puts on the part before it: force and moment about the joint origin, in `frame`'s axes."""
    m = DY.build_model(payload); d = mujoco.MjData(m)
    DY.set_pose(m, d, pose); mujoco.mj_forward(m, d)
    jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, joint); b0 = m.jnt_bodyid[jid]; p = d.xanchor[jid].copy()
    F = np.zeros(3); M = np.zeros(3)
    for b in range(m.nbody):
        if DY.is_desc(m, b, b0):
            w = np.array([0, 0, -G * m.body_mass[b]]); F += w; M += np.cross(d.xipos[b] - p, w)
    tcp = d.site_xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "tcp")].copy()
    fe = np.asarray(ext, float); F += fe; M += np.cross(tcp - p, fe)
    R = body_R(m, d, frame)
    return R.T @ F, R.T @ M, dict(tcp_world_mm=(tcp * 1000).tolist(), axis_world=d.xaxis[jid].tolist(), origin_world_mm=(p * 1000).tolist())

def gravity_torque(joint, pose, payload):
    m = DY.build_model(payload); d = mujoco.MjData(m); DY.set_pose(m, d, pose); mujoco.mj_forward(m, d)
    t = float(d.qfrc_bias[DY.didx(m, joint)])
    if joint == "J2": t -= DY.spring_sign(m, mujoco.MjData(m)) * DY.spring_torque(math.radians(pose.get("J2", 0)))
    return t

def tcp_lever(joint, pose):
    """d(joint torque)/d(TCP force, world -z) (m): the horizontal lever of the TCP about the joint axis."""
    m = DY.build_model(0.0); d = mujoco.MjData(m); DY.set_pose(m, d, pose); mujoco.mj_forward(m, d)
    jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, joint)
    tcp = d.site_xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "tcp")]
    return float(np.cross(tcp - d.xanchor[jid], np.array([0, 0, -1.0])).dot(d.xaxis[jid]))

MOTOR_T = {j: DY.kt(DY.MOTOR[j]) * DY.I_SET_J[j] for j in ("J1", "J2", "J3", "J4", "J5")}
PAY = 0.5 * LB                              # CP6 rated payload
def stall_torque(j):
    """Joint torque at motor stall (1.2 A), greased gearbox (higher efficiency = higher load), iterated on eta(T)."""
    T = MOTOR_T[j] * DY.RATIO[j] * 0.8
    for _ in range(6):
        T = MOTOR_T[j] * DY.RATIO[j] * DY.eta_joint(j, T, "grease")
    return T

POSE_W = {"J2": 90.0}                       # arm straight out horizontally
POSE_W5 = {"J2": 90.0, "J4": -90.0, "J5": -90.0}   # arm out, wrist pointing down, J5 turned so the tool sticks out sideways (J5 worst)

def lc_sets(joint_for_stall, part_frame, at_joint, pose=POSE_W):
    """LC1 and LC2 subtree loads at `at_joint`, expressed in part_frame."""
    out = {}
    F, M, info = subtree_load(at_joint, pose, PAY, frame=part_frame)
    out["LC1"] = dict(F=(F * DYN).tolist(), M=(M * DYN * 1000).tolist(), note=f"0.5 lb at {pose} x {DYN}")
    Ts = stall_torque(joint_for_stall); g = gravity_torque(joint_for_stall, pose, PAY); lev = tcp_lever(joint_for_stall, pose)
    fext = (Ts - abs(g)) / abs(lev) if abs(lev) > 1e-6 else 0.0
    F2, M2, _ = subtree_load(at_joint, pose, PAY, ext=(0, 0, -fext), frame=part_frame)
    out["LC2"] = dict(F=F2.tolist(), M=(M2 * 1000).tolist(), note=f"{joint_for_stall} stall {Ts:.2f} N m: TCP force {fext:.1f} N down + 0.5 lb", T_stall=Ts, F_tcp=fext)
    return out

# ------------------------------------------------------------------ runner
def run_part(name, mesh_kw, setup, cases, material=None, profile=None, orient=None, extra_out=None):
    t0 = time.time()
    pt = PT.get(name, {})
    mat = material or pt.get("material", "PLA"); prof = profile or pt.get("profile", "STRONG"); ori = orient or pt.get("orientation", "as-is")
    if mat not in FE.MAT: mat = "PLA"
    mesh, steel = FE.mesh_step(STEP(name), **mesh_kw)
    mdl = FE.Model(mesh, mat, prof, ori, steel=steel, name=name)
    fixes = setup(mdl)
    for fac, comps, label in fixes:
        if len(fac) == 0: raise RuntimeError(f"{name}: empty fixed patch {label}")
        mdl.fix(fac, comps)
    res = dict(part=name, material=mat, profile=prof, orientation=ori, nel=int(mesh.t.shape[1]),
               fixed=[(label, int(len(f))) for f, _, label in fixes], cases={})
    for cname, loadfn in cases.items():
        mdl.reset_loads()
        meta = loadfn(mdl) or {}
        mdl.solve()
        r = mdl.results(); r.update(meta)
        r["loads"] = mdl.loads
        if "_post" in meta:
            r.update(meta.pop("_post")(mdl)); r.pop("_post", None)
        res["cases"][cname] = r
        print(f"  {name} {cname}: SF {r['SF']:.2f} ({r['SF_mode']}) at {r['at_mm']}, vm {r['vm_true_max_MPa']:.1f} MPa, "
              f"max disp {r['max_disp_mm']:.3f} mm, {r['seconds']:.0f}s", flush=True)
    if extra_out: res.update(extra_out)
    res["seconds"] = time.time() - t0
    json.dump(res, open(os.path.join(OUT, f"{name}.json"), "w"), indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
    return res

def need(fac, label):
    if len(fac) == 0: raise RuntimeError(f"empty load patch {label}")
    return fac

def wrench_case(patch_pred, F, M, about, label, post=None):
    def f(mdl):
        fac = need(mdl.facets(patch_pred), label)
        mdl.add_wrench(fac, F, M, about)
        meta = dict(load_patch=label, n_load_facets=int(len(fac)))
        if post: meta["_post"] = post(fac)
        return meta
    return f

# ------------------------------------------------------------------ hub interface patches (child side of a reducer flange)
def hub_patch(j, face, into):
    """CP6: the 6 hub-screw holes where actuator j's flange bolts to a link (link frame, joint at origin)."""
    Mred = np.linalg.inv(A.Tm(*A.JOINT[j][3])) @ A.red_T(j)
    preds = []
    for (x, y) in A.HUB_SCREWS:
        p = Mred @ np.array([x, y, 0, 1]); is_pin = False
        r = M3_CLR / 2
        depth = A.HUB_WALL[j]
        if j == "J5":
            if not is_pin and p[2] > 1.0: continue
            a0, a1 = sorted((face, face + into * depth)); preds.append(cyl(p[:3], "x", r, a0, a1, tol=0.5))
        else:
            a0, a1 = sorted((face, face + into * depth)); preds.append(cyl(p[:3], "y", r, a0, a1))
    return OR(*preds)

def sag_post(tcp_part_frame, scale):
    """TCP displacement from the rigid motion of the loaded patch (relative to the fixed end), scaled to the 2 lb nominal load."""
    def mk(fac):
        def post(mdl):
            rf = mdl.rigid_fit(fac)
            r = np.asarray(tcp_part_frame) - rf["center"]
            u = (rf["t"] + np.cross(rf["w"], r)) * scale
            return dict(patch_t_mm=(rf["t"] * scale).tolist(), patch_w_rad=(rf["w"] * scale).tolist(), tcp_disp_mm=u.tolist())
        return post
    return mk

def tcp_in(frame, pose=POSE_W):
    m = DY.build_model(0.0); d = mujoco.MjData(m); DY.set_pose(m, d, pose); mujoco.mj_forward(m, d)
    b = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, frame)
    tcp = d.site_xpos[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "tcp")]
    return (body_R(m, d, frame).T @ (tcp - d.xpos[b])) * 1000

# ================================================================== part definitions
def P_upper_arm():
    h = A.L_h["J2"]; yi0, yi1 = -(A.L_h["J3"] + CLR + 8.0), -(A.L_h["J3"] + CLR); yb1 = A.red_T("J3")[1, 3]
    load = OR(cyl((0, 0, A2), "y", SEAT_6802 / 2, yi0, yi1), *[cyl((x, 0, A2 + y), "y", INS_M3x10[0] / 2, yb1 - INS_M3x10[1], yb1) for x, y in A.CHEEK_LINK_SCREWS["J3"]])
    def setup(m):
        return [(m.facets(hub_patch("J2", -h, +1)), (0, 1, 2), "J2 flange pins+screws"),
                (m.facets(cyl((0, 0, 0), "y", 7.5, h, h + 8.6)), (0, 2), "J2 idle stub (radial)")]
    L = lc_sets("J2", "link2", "J2")
    tcp = tcp_in("link2")
    cases = {k: wrench_case(load, v["F"], v["M"], (0, 0, 0), "J3 idle seat + J3 cheek inserts", post=sag_post(tcp, 1 / DYN if k == "LC1" else 1.0)) for k, v in L.items()}
    for k in cases: cases[k] = _with_note(cases[k], L[k])
    L3 = lc_sets("J3", "link2", "J2")
    cases["LC2_J3stall"] = _with_note(wrench_case(load, L3["LC2"]["F"], L3["LC2"]["M"], (0, 0, 0), "J3 idle seat + J3 cheek inserts"), L3["LC2"])
    return run_part("upper_arm", dict(h=3.5, hmin=0.7, curv=12), setup, cases)

def _with_note(fn, info):
    def f(mdl):
        meta = fn(mdl); meta.update({k: v for k, v in info.items() if k in ("note", "T_stall", "F_tcp")}); return meta
    return f

def P_forearm():
    h = A.L_h["J3"]; yi0 = 33.7 + 8.0 + CLR; yi1 = yi0 + 8.0; yb4 = A.red_T("J4")[1, 3]
    load = OR(cyl((0, 0, D4), "y", SEAT_608 / 2, yi0, yi1), *[cyl((x, 0, D4 - y), "y", INS_M3x10[0] / 2, yb4, yb4 + INS_M3x10[1]) for x, y in A.CHEEK_LINK_SCREWS["J4"]])
    def setup(m):
        return [(m.facets(hub_patch("J3", h, -1)), (0, 1, 2), "J3 flange pins+screws"),
                (m.facets(cyl((0, 0, 0), "y", 7.5, -(h + 8.6), -h)), (0, 2), "J3 idle stub (radial)")]
    L = lc_sets("J3", "link3", "J3"); tcp = tcp_in("link3")
    cases = {k: _with_note(wrench_case(load, v["F"], v["M"], (0, 0, 0), "J4 idle seat + J4 cheek inserts", post=sag_post(tcp, 1 / DYN if k == "LC1" else 1.0)), v) for k, v in L.items()}
    return run_part("forearm", dict(h=3.0, hmin=0.6, curv=12), setup, cases)

def P_wrist_frame():
    yd0 = -A.L_h["J4"]; xc0 = A.L_h["J5"] + CLR + 0.2; xc1 = xc0 + 8.0; xc = A.red_T("J5")[0, 3] - CLR - CHEEK_T / 2
    load = OR(cyl((0, 0, D5), "x", SEAT_608 / 2, xc0, xc1, tol=0.6),
              *[cyl((xc, 0, D5 - xl), "y", M3_CLR / 2, yd0 + 8, A.J5_CHEEK_EDGE_Y - CLR) for xl in A.J5_EDGE_INSERTS])
    def setup(m):
        return [(m.facets(hub_patch("J4", yd0, +1)), (0, 1, 2), "J4 flange pins+screws"),
                (m.facets(cyl((0, 0, 0), "y", 4.0, 41.7, 50.0)), (0, 2), "J4 idle stub (radial)")]
    L = lc_sets("J4", "link4", "J4", pose=POSE_W); tcp = tcp_in("link4", POSE_W)
    cases = {k: _with_note(wrench_case(load, v["F"], v["M"], (0, 0, 0), "J5 idle seat + J5 cheek screws", post=sag_post(tcp, 1 / DYN if k == "LC1" else 1.0)), v) for k, v in L.items()}
    L5 = lc_sets("J5", "link4", "J4", pose=POSE_W5)
    cases["LC2_J5stall"] = _with_note(wrench_case(load, L5["LC2"]["F"], L5["LC2"]["M"], (0, 0, 0), "J5 idle seat + J5 cheek screws"), L5["LC2"])
    return run_part("wrist_frame", dict(h=2.5, hmin=0.5, curv=12), setup, cases)

def P_turret_base():
    feet = OR(*[cyl((x, y, 0), "z", M3_CLR / 2, 40.0, 46.0) for x, y in A.CHEEK_DECK_SCREWS],
              *[plane("z", 46.0, (x - 6, y - 6, 0), (x + 6, y + 6, 99)) for x, y in A.CHEEK_DECK_SCREWS])
    def setup(m):
        return [(m.facets(OR(*[cyl((x, y, 0), "z", INS_M3x8[0] / 2, 16.0, 16.7 + INS_M3x8[1]) for x, y in bc(27.8, 6, 0)])), (0, 1, 2), "120T pulley screws"),
                (m.facets(cyl((0, 0, 0), "z", SEAT_6807 / 2, 16.7, 40.0, tol=0.5)), (0, 1), "6807 seat (radial)"),
                (m.facets(plane("z", 16.7, (-32, -32, 0), (32, 32, 99))), (2,), "bottom face on the lower 6807 (axial)")]
    # load: everything after J2 + the J2 drive group (motor, cheeks) at the deck feet, about the J2 axis point
    L = lc_sets("J2", "link1", "J2")
    extra_m = 0.30 + 0.25                        # J2 motor + cheeks/bracket/reducer housing on the deck (kg, ASSUMED from the mass table)
    for k, v in L.items():
        sc = DYN if k == "LC1" else 1.0
        v["F"] = (np.array(v["F"]) + np.array([0, 0, -G * extra_m * sc])).tolist()
    tcp = tcp_in("link1")
    cases = {k: _with_note(wrench_case(feet, v["F"], v["M"], (0, 0, J2_DZ), "deck feet (5 cheek screws)", post=sag_post(tcp, 1 / DYN if k == "LC1" else 1.0)), v) for k, v in L.items()}
    return run_part("turret_base", dict(h=4.0, hmin=0.8, curv=12), setup, cases)

# ---------------- drive cheeks: reducer-local frame, plate z [-8.2, -0.2]
SPAN = {"J2": 86.0, "J3": 80.0, "J4": 121.0, "J5": 79.0}      # drive-cheek to idle-cheek distance (mm, from the CAD)
def cheek_loads(j, pose):
    jo = {"J2": "J2", "J3": "J3", "J4": "J4", "J5": "J5"}[j]
    parent = {"J2": "link1", "J3": "link2", "J4": "link3", "J5": "link4"}[j]
    Rred = A.red_T(j)[:3, :3]                         # reducer axes in the parent link frame
    out = {}
    for lc in ("LC1", "LC2"):
        L = lc_sets(j, parent, jo, pose=pose)[lc]
        F = Rred.T @ np.array(L["F"]); M = Rred.T @ np.array(L["M"])     # reducer-local: z = joint axis
        Fp = np.array([F[0], F[1], 0.0]); Mp = np.array([M[0], M[1], 0.0])
        Fr = 0.6 * np.linalg.norm(Fp) + np.linalg.norm(Mp) / SPAN[j]
        dirv = Fp / np.linalg.norm(Fp) if np.linalg.norm(Fp) > 1e-9 else np.array([1.0, 0, 0])
        Tz = (L["T_stall"] if lc == "LC2" else abs(gravity_torque(j, pose, PAY)) * DYN) * 1000
        out[lc] = dict(F=(dirv * Fr).tolist(), M=[0.0, 0.0, Tz], note=L["note"] + f"; drive-cheek share: radial {Fr:.0f} N, housing torque {Tz/1000:.2f} N m")
    return out

def P_cheek(j):
    zc0, zc1 = A.ACT_CHEEK; zm = (zc0 + zc1) / 2                   # CP6: plate on the housing foot, actuator frame
    q = A.ACT["motor_hole"] / 2
    hb = OR(*[cyl((x, y, 0), "z", M3_CLR / 2, zc0, zc1) for x, y in ((q, q), (-q, q), (-q, -q), (q, -q))])
    s_ = A.ACT["foot"] / 2
    housing = OR(hb, plane("z", zc0, (-s_, -s_, -99), (s_, s_, 99)))       # foot top face + the motor screws (2 fitted, 4 modelled)
    if j == "J2":
        fix = OR(*[cyl((x, 43.8 - INS_M3x10[1] / 2, zm), "y", INS_M3x10[0] / 2, 43.8 - INS_M3x10[1], 43.8) for x, _ in A.J2_DRIVE_FEET])
    elif j == "J5":
        fix = OR(*[cyl((x, 0, zm), "y", INS_M3x10[0] / 2, A.J5_CHEEK_EDGE_Y, A.J5_CHEEK_EDGE_Y + INS_M3x10[1]) for x in A.J5_EDGE_INSERTS])
    else:
        fix = OR(*[cyl((x, y, 0), "z", M3_CLR / 2, zc0, zc1) for x, y in A.CHEEK_LINK_SCREWS[j]])
    def setup(m):
        out = [(m.facets(fix), (0, 1, 2), "link screws / inserts")]
        if j == "J2": out.append((m.facets(plane("y", 43.8, (-60, 0, -99), (60, 99, 99))), (1,), "bottom edge on the deck"))
        if j == "J5": out.append((m.facets(plane("y", A.J5_CHEEK_EDGE_Y, (-99, -99, -99), (99, 99, 99))), (1,), "edge on the wrist-frame stub"))
        return out
    Lc = cheek_loads(j, POSE_W5 if j == "J5" else POSE_W)
    def rot_post(fac):
        def post(mdl):
            rf = mdl.rigid_fit(fac); return dict(housing_rot_rad=rf["w"].tolist(), housing_t_mm=rf["t"].tolist())
        return post
    cases = {k: _with_note(wrench_case(housing, v["F"], v["M"], (0, 0, zc0), "housing foot + motor screws", post=rot_post), v) for k, v in Lc.items()}
    return run_part(f"{j}_cheek_drive", dict(h=3.0, hmin=0.6, curv=12), setup, cases)

def P_idle_cheek_J2():
    y0, y1 = A.L_h["J2"] + CLR, A.L_h["J2"] + CLR + 8.0
    def setup(m):
        return [(m.facets(OR(*[cyl((x, y, 0), "z", INS_M3x10[0] / 2, 46.2, 46.2 + INS_M3x10[1]) for x, y in A.J2_IDLE_FEET])), (0, 1, 2), "deck inserts"),
                (m.facets(plane("z", 46.2, (-30, y0, 0), (30, y1, 99))), (2,), "bottom edge on the deck")]
    out = {}
    for lc in ("LC1", "LC2"):
        L = lc_sets("J2", "link1", "J2")[lc]
        F = np.array(L["F"]); M = np.array(L["M"])
        Fp = np.array([F[0], 0, F[2]]); Mp = np.array([M[0], 0, M[2]])
        Fr = 0.4 * np.linalg.norm(Fp) + np.linalg.norm(Mp) / SPAN["J2"]
        out[lc] = dict(F=(Fp / np.linalg.norm(Fp) * Fr).tolist(), note=L["note"] + f"; idle share {Fr:.0f} N")
    seat = cyl((0, 0, J2_DZ), "y", SEAT_6802 / 2, y0, y1)
    def mk(v):
        def f(mdl):
            fac = need(mdl.facets(seat), "6802 seat"); mdl.add_bearing(fac, v["F"], (0, 1, 0), (0, 0, J2_DZ)); return dict(note=v["note"])
        return f
    return run_part("turret_cheek_idle_J2", dict(h=2.5, hmin=0.5, curv=12), setup, {k: mk(v) for k, v in out.items()})

# ---------------- CP6 inline gearbox parts (actuator frame = part frame; z = 0 at the housing foot underside)
import fm_inline_cycloid as ICM
IC = ICM.IC; ICL = ICM.z_layout(IC)
def ic_design():
    return GO.Design(R=IC["R"], rp=IC["rp"], e=IC["e"], N=IC["N"], clr=IC["clr"], t=IC["t"], ndisc=IC["ndisc"], pin_r=IC["pin_r"],
                     pin_d=IC["pin_d"], pin_clr=IC["pin_clr"], n_pins=IC["n_pins"], name="IC")
def ic_torques():
    """Worst joint torque on any inline gearbox: LC1 = J2 gravity after the springs at 0.5 lb x 1.2 (or J3, whichever is larger); LC2 = stall."""
    t1 = max(abs(gravity_torque("J2", POSE_W, PAY)) - DY.spring_torque(math.radians(90.0)), abs(gravity_torque("J3", POSE_W, PAY))) * DYN
    return {"LC1": t1, "LC2": max(stall_torque("J2"), stall_torque("J3"))}
def ic_disc_T(T):
    return T / IC["ndisc"] * 1.2                    # 4 discs in two 180-deg pairs; 1.2 share factor (as the gearbox check)

def P_ic_disc():
    D = ic_design()
    def setup(m):
        return [(m.facets(cyl((0, 0, 0), "z", IC["seat_cam"] / 2, 0, IC["t"])), (0, 1, 2), "6700 seat")]
    def mk(lc):
        def f(mdl):
            T = ic_torques()[lc]; Td = ic_disc_T(T)
            g = D.lobes(0.0); ls = D.lobe_share(Td, 0.0); msk = g["arm"] > 1e-6
            C = np.array([D.e, 0.0]); psi = 2 * np.pi * np.arange(D.N) / D.N; pins = D.R * np.c_[np.cos(psi), np.sin(psi)]
            P = D.e * D.N * np.array([1.0, 0.0])
            bf = mdl.m.boundary_facets(); cc = mdl.m.p[:, mdl.m.facets[:, bf]].mean(axis=1)
            rr = np.hypot(cc[0], cc[1]); outer = rr > D.R - D.rp - 2 * D.e - 0.5
            th_step = np.arctan2(cc[1][outer], cc[0][outer])[np.argmax(rr[outer])]
            prr = np.hypot(D.prof[:, 0], D.prof[:, 1]); th_an = math.atan2(*D.prof[np.argmax(prr)][::-1])
            dth = th_step - th_an; Rz = np.array([[math.cos(dth), -math.sin(dth)], [math.sin(dth), math.cos(dth)]])
            Mlobe = 0.0; n = 0
            for k, Fk in zip(np.where(msk)[0], ls["F"]):
                if Fk <= 0: continue
                pd = pins[k] - C; _, idx = D.tree.query(pd); cp = Rz @ D.prof[idx]
                u = Rz @ ((P - pins[k]) / np.linalg.norm(P - pins[k])); Fv = u * Fk
                pred = lambda x, y, z, p=cp: (np.hypot(x - p[0], y - p[1]) < 1.2) & (np.hypot(x, y) > D.R - D.rp - 2 * D.e - 0.6)
                fac = mdl.facets(pred)
                if len(fac) == 0: continue
                mdl.add_wrench(fac, [Fv[0], Fv[1], 0.0], (0, 0, 0), None); Mlobe += cp[0] * Fv[1] - cp[1] * Fv[0]; n += 1
            ps = D.pin_share(Td, 0.0); fdir = -(Rz @ np.array([1.0, 0.0]))
            holes = [np.array(h_) for h_ in bc(D.pin_r, D.n_pins, 0)]
            mom = [h_[0] * fdir[1] - h_[1] * fdir[0] for h_ in holes]
            cand = sorted([k for k in range(len(holes)) if mom[k] * Mlobe < 0], key=lambda k: -abs(mom[k]))
            for k, F_ in zip(cand, sorted([F for F in ps["F"] if F > 0], reverse=True)):
                cpos = holes[k]
                fac = need(mdl.facets(cyl((cpos[0], cpos[1], 0), "z", D.hole_d / 2, 0, IC["t"], tol=0.4)), "pin hole")
                mdl.add_bearing(fac, [fdir[0] * F_, fdir[1] * F_, 0.0], (0, 0, 1), (cpos[0], cpos[1], 0))
            return dict(note=f"{lc}: output {T:.2f} N m, disc {Td:.2f} N m; {n} lobes loaded (max {ls['Fmax']:.0f} N, Hertz {ls['p0max']:.0f} MPa)",
                        lobe_F_max=ls["Fmax"], lobe_hertz=ls["p0max"], pin_F_max=ps["Fmax"], pin_hertz=ps["p0max"], pin_bend=ps["pin_bend_MPa"])
        return f
    return run_part("ic_disc", dict(h=1.2, hmin=0.3, curv=16), setup, {"LC1": mk("LC1"), "LC2": mk("LC2")})

def P_ic_housing():
    D = ic_design(); q = IC["motor_hole"] / 2; s_ = IC["foot"] / 2
    def setup(m):
        return [(m.facets(OR(*[cyl((x, y, 0), "z", M3_CLR / 2, 0, IC["foot_t"]) for x, y in ((q, q), (-q, q), (-q, -q), (q, -q))])), (0, 1, 2), "motor screws"),
                (m.facets(plane("z", IC["foot_t"], (-s_, -s_, -99), (s_, s_, 99))), (2,), "foot under the cheek")]
    def mk(lc):
        def f(mdl):
            T = ic_torques()[lc]; Td = ic_disc_T(T)
            g = D.lobes(0.0); ls = D.lobe_share(Td, 0.0); msk = np.where(g["arm"] > 1e-6)[0]
            k = msk[int(np.argmax(ls["F"]))]; psi = 2 * np.pi * k / D.N
            P = D.e * D.N * np.array([1.0, 0.0]); pin = D.R * np.array([math.cos(psi), math.sin(psi)]); u = (P - pin) / np.linalg.norm(P - pin)
            for (z0, z1) in ICL["discs"][:2]:          # the most-loaded lobe carries a disc of each phase over its 4 mm
                fac = mdl.facets(cyl((pin[0], pin[1], 0), "z", D.rp, z0, z1, tol=0.3))
                if len(fac) == 0:                      # lobe positions are phased per disc: take the nearest lobe face at that height
                    fac = need(mdl.facets(lambda x, y, z, z0=z0, z1=z1: (z >= z0 - 0.05) & (z <= z1 + 0.05) & (np.hypot(x - pin[0], y - pin[1]) < 3.0) & (np.hypot(x, y) < D.R + 0.05)), "ring lobe")
                mdl.add_bearing(fac, (-u * ls["Fmax"]).tolist() + [0.0], (0, 0, 1), (pin[0], pin[1], 0))
            return dict(note=f"{lc}: output {T:.2f} N m, most-loaded ring lobe {ls['Fmax']:.0f} N per disc, 2 discs, Hertz {ls['p0max']:.0f} MPa")
        return f
    return run_part("ic_housing", dict(h=2.0, hmin=0.35, curv=14), setup, {"LC1": mk("LC1"), "LC2": mk("LC2")})

def P_ic_flange():
    D = ic_design(); zf1 = ICL["flange"][1]; zb0, zb1 = ICL["brg"]
    pins = bc(IC["pin_r"], IC["n_pins"], 0); zp0 = IC["foot_t"] + 0.25
    extra = [(x, y, zp0, IC["pin_press"] / 2, 25.0, "z") for x, y in pins]
    def setup(m):
        return [(m.facets(OR(*[cyl((x, y, 0), "z", IC["ins"][0] / 2, zf1 - IC["ins"][1], zf1) for x, y in bc(IC["ins_r"], IC["n_ins"], IC["ins_a0"])])), (0, 1, 2), "hub screws (inserts)"),
                (m.facets(plane("z", zf1, (-99, -99, -99), (99, 99, 99))), (2,), "outer face on the link"),
                (m.facets(cyl((0, 0, 0), "z", IC["out_brg"][0] / 2, zb0 + 0.2, zb1)), (0, 1), "hub in the housing bore (radial)")]
    def mk(lc):
        def f(mdl):
            T = ic_torques()[lc]; Td = ic_disc_T(T); ps = D.pin_share(Td, 0.0); Fp = ps["Fmax"]
            x, y = pins[1]; tang = np.array([-y, x]) / math.hypot(x, y)
            z0, z1 = ICL["discs"][0]                       # the far disc: longest lever on the pin
            fac = need(mdl.facets(cyl((x, y, 0), "z", IC["pin_press"] / 2, z0, z1, tol=0.3)), "pin surface")
            mdl.add_bearing(fac, (tang * Fp).tolist() + [0.0], (0, 0, 1), (x, y, 0))
            return dict(note=f"{lc}: output {T:.2f} N m, one pin carries {Fp:.0f} N at the far disc (z {z0:.1f}-{z1:.1f})")
        return f
    return run_part("ic_flange", dict(h=1.5, hmin=0.35, curv=14, extra=extra), setup, {"LC1": mk("LC1"), "LC2": mk("LC2")})

def P_crank():
    y0 = A.L_h["J2"] + 8.4 + 0.2; y1 = SPRING_Y - 1.4
    def setup(m):
        hexp = lambda x, y, z: (y > y0 - 0.01) & (y < y0 + 2.21) & (np.hypot(x, z) < 6.0)
        return [(m.facets(hexp), (0, 1, 2), "hex on the J2 stub")]
    T90 = SPRING_N * SPRING_K_EACH * math.hypot(SPRING_A, SPRING_B)
    slot = lambda x, y, z: (np.abs(np.abs(x) - M4_CLR / 2) < 0.3) & (z < -50.0) & (z > -56.0)
    def mk(F, note):
        def f(mdl):
            fac = need(mdl.facets(slot), "M4 slot"); d = np.array([math.sin(math.radians(45)), 0, math.cos(math.radians(45))])
            mdl.add_wrench(fac, (d * F).tolist(), (0, 0, 0), None); return dict(note=note)
        return f
    return run_part("j2_spring_crank", dict(h=1.5, hmin=0.4, curv=14), setup,
                    {"CREEP": mk(T90, f"cable tension at J2 90 deg (arm parked straight out): {T90:.0f} N (zero-length model, 4 springs)"),
                     "LC1": mk(T90 * 1.15 * DYN, f"J2 at the 110 deg limit, x {DYN}")})

def P_idler_bracket():
    y0 = SPRING_Y + 2.8
    def setup(m):
        return [(m.facets(OR(*[cyl((x, A.IDLER_BRACKET_Y, 0), "z", M3_CLR / 2, 46.2, 49.2) for x in A.IDLER_BRACKET_X])), (0, 1, 2), "deck screws"),
                (m.facets(plane("z", 46.2, (-30, -99, 0), (30, 99, 99))), (2,), "feet on the deck")]
    T90 = SPRING_N * SPRING_K_EACH * math.hypot(SPRING_A, SPRING_B)
    hole = cyl((0, 0, J2_DZ - SPRING_B), "y", M4_CLR / 2, y0, y0 + 6.0)
    def mk(F, note):
        def f(mdl):
            fac = need(mdl.facets(hole), "M4 hole"); mdl.add_bearing(fac, (0.0, 0.0, F), (0, 1, 0), (0, 0, J2_DZ - SPRING_B)); return dict(note=note)
        return f
    Fi = T90 * math.sqrt(2)
    return run_part("spring_idler_bracket", dict(h=1.5, hmin=0.4, curv=14), setup,
                    {"CREEP": mk(Fi, f"idler bolt load {Fi:.0f} N (cable {T90:.0f} N turning 90 deg, arm parked straight out)"),
                     "LC1": mk(Fi * 1.15 * DYN, f"J2 at 110 deg x {DYN}")})

PARTS = {
    "upper_arm": P_upper_arm, "forearm": P_forearm, "wrist_frame": P_wrist_frame, "turret_base": P_turret_base,
    "J2_cheek_drive": lambda: P_cheek("J2"), "J3_cheek_drive": lambda: P_cheek("J3"), "J4_cheek_drive": lambda: P_cheek("J4"), "J5_cheek_drive": lambda: P_cheek("J5"),
    "turret_cheek_idle_J2": P_idle_cheek_J2,
    "ic_disc": P_ic_disc, "ic_housing": P_ic_housing, "ic_flange": P_ic_flange,
    "j2_spring_crank": P_crank, "spring_idler_bracket": P_idler_bracket,
}

if __name__ == "__main__":
    names = [a for a in sys.argv[1:] if not a.startswith("--")] or list(PARTS)
    for n in names:
        print(f"== {n} {time.strftime('%H:%M:%S')}", flush=True)
        try:
            PARTS[n]()
        except Exception as ex:
            import traceback; traceback.print_exc()
            json.dump(dict(part=n, error=repr(ex)), open(os.path.join(OUT, f"{n}.json"), "w"))
