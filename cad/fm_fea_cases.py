"""FM-6 CP5 load cases for every structural printed part (FEA with fm_fea.py) and the analytic checks
(output pins, lobe contact, gear teeth, inserts).

    python fm_fea_cases.py [part ...]      -> ../docs/verification/fea/<part>.json  (+ summary.json via --summary)

Load cases
  LC1  2 lb payload, worst pose (arm straight out, J5 turned 90 deg), x 1.2 dynamic factor.  Target SF >= 2.
  LC2  motor stall: the joint's motor at its full 1.2 A torque through belt + cycloid (greased efficiency) pushing the
       arm against an obstacle at the TCP, with the 0.8 lb payload.  Target SF >= 1.5 in the bulk.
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

MOTOR_T = {j: DY.kt(DY.MOTOR[j]) * DY.I_SET for j in ("J1", "J2", "J3", "J4", "J5")}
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
    F, M, info = subtree_load(at_joint, pose, 2 * LB, frame=part_frame)
    out["LC1"] = dict(F=(F * DYN).tolist(), M=(M * DYN * 1000).tolist(), note=f"2 lb at {pose} x {DYN}")
    Ts = stall_torque(joint_for_stall); g = gravity_torque(joint_for_stall, pose, 0.8 * LB); lev = tcp_lever(joint_for_stall, pose)
    fext = (Ts - abs(g)) / abs(lev) if abs(lev) > 1e-6 else 0.0
    F2, M2, _ = subtree_load(at_joint, pose, 0.8 * LB, ext=(0, 0, -fext), frame=part_frame)
    out["LC2"] = dict(F=F2.tolist(), M=(M2 * 1000).tolist(), note=f"{joint_for_stall} stall {Ts:.2f} N m: TCP force {fext:.1f} N down + 0.8 lb", T_stall=Ts, F_tcp=fext)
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
    """Pin holes + screw holes where reducer j's flange bolts to a link (link frame, joint at origin)."""
    c = CYC[A.RED_SIZE[j]]
    Mred = np.linalg.inv(A.Tm(*A.JOINT[j][3])) @ A.red_T(j)
    preds = []
    for (x, y) in bc(c["pin_r"], 4, 45) + bc(c["ins_r"], 4, 0):
        p = Mred @ np.array([x, y, 0, 1]); is_pin = abs(math.hypot(x, y) - c["pin_r"]) < 0.01
        r = (PIN_SLIP / 2 - 0.1) if is_pin else M3_CLR / 2
        depth = 16.5 if is_pin else A.HUB_WALL[j]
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
        Tz = (L["T_stall"] if lc == "LC2" else abs(gravity_torque(j, pose, 2 * LB)) * DYN) * 1000
        out[lc] = dict(F=(dirv * Fr).tolist(), M=[0.0, 0.0, Tz], note=L["note"] + f"; drive-cheek share: radial {Fr:.0f} N, housing torque {Tz/1000:.2f} N m")
    return out

def P_cheek(j):
    c = CYC[A.RED_SIZE[j]]; zc0, zc1 = -CHEEK_T - CLR, -CLR; zm = (zc0 + zc1) / 2
    if c["bolts"] == "front":
        hb = OR(*[cyl((x, y, 0), "z", INS_M3[0] / 2, zc1 - A.ins_depth(INS_M3, zc1 - zc0), zc1) for x, y in bc(c["bolt_r"], 4, 45)])
    else:
        hb = OR(*[cyl((x, y, 0), "z", M3_CLR / 2, zc0, zc1) for x, y in bc(c["bolt_r"], 4, 45)])
    housing = OR(hb, plane("z", zc1, (-c["OD"] / 2, -c["OD"] / 2, -99), (c["OD"] / 2, c["OD"] / 2, 99)))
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
    cases = {k: _with_note(wrench_case(housing, v["F"], v["M"], (0, 0, -0.2), "housing bolts + face", post=rot_post), v) for k, v in Lc.items()}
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

def P_bracket(j):
    mx, my, d, ux, uy, ang = A._cheek_frame(j)
    zc0 = -CHEEK_T - CLR; ztop = zc0 - CLR; zp0 = MOTOR_FACE_Z + CLR + 1.0
    holes = []
    for (hx, hy) in [(-NEMA_HOLE / 2, -NEMA_HOLE / 2), (NEMA_HOLE / 2, -NEMA_HOLE / 2), (-NEMA_HOLE / 2, NEMA_HOLE / 2), (NEMA_HOLE / 2, NEMA_HOLE / 2)]:
        holes.append((mx + hx * math.cos(math.radians(ang)) - hy * math.sin(math.radians(ang)), my + hx * math.sin(math.radians(ang)) + hy * math.cos(math.radians(ang))))
    pads = OR(*[plane("z", zp0 - 1.0, (x - 5, y - 5, -99), (x + 5, y + 5, 99), tol=0.08) for x, y in holes])
    def setup(m):
        return [(m.facets(OR(*[cyl((x, y, 0), "z", INS_M3x10[0] / 2, ztop - INS_M3x10[1], ztop) for x, y in A.bracket_screws(j)])), (0, 1, 2), "cheek screws (inserts)"),
                (m.facets(plane("z", ztop, (-999, -999, -99), (999, 999, 99))), (2,), "wall tops against the cheek")]
    Te = MOTOR_T[j] / 0.006366; Fhub = 2 * 25.0 + Te          # belt: 2 x 25 N pretension (ASSUMED) + effective pull at stall
    zpul = sum(PULLEY_Z) / 2
    Fv = [-ux * Fhub, -uy * Fhub, 0.0]
    cases = {"LC2": lambda mdl: (mdl.add_wrench(need(mdl.facets(pads), "motor pads"), Fv, (0, 0, MOTOR_T[j] * 1000), (mx, my, zpul)), dict(note=f"belt hub load {Fhub:.0f} N toward the reducer at the pulley plane + motor stall reaction {MOTOR_T[j]:.3f} N m"))[1]}
    return run_part(f"{j}_motor_bracket", dict(h=2.5, hmin=0.5, curv=12), setup, cases)

# ---------------- gearbox parts
def gb_design(sz):
    return GO.Design(**GO.CUR[sz], clr=CYC_CLR, pin_clr=CYC_PIN_CLR, name=sz)
GB_T = {"L": {"LC1": abs(gravity_torque("J2", POSE_W, 2 * LB)) * DYN, "LC2": None}, "S": {"LC1": abs(gravity_torque("J4", POSE_W, 2 * LB)) * DYN, "LC2": None}}
def gb_torques():
    GB_T["L"]["LC2"] = stall_torque("J2"); GB_T["S"]["LC2"] = stall_torque("J4")
    return GB_T

def disc_loads(sz, T):
    D = gb_design(sz); Td = T / D.ndisc * (1.2 if D.ndisc == 2 else 1.0)
    g = D.lobes(0.0); ls = D.lobe_share(Td, 0.0)
    msk = g["arm"] > 1e-6
    C = np.array([D.e, 0.0])
    psi = 2 * np.pi * np.arange(D.N) / D.N; pins = D.R * np.c_[np.cos(psi), np.sin(psi)]
    P = D.e * D.N * np.array([1.0, 0.0])
    lobe = []
    for k, Fk in zip(np.where(msk)[0], ls["F"]):
        if Fk <= 0: continue
        pd = pins[k] - C; _, idx = D.tree.query(pd); cp = D.prof[idx]
        u = (P - pins[k]) / np.linalg.norm(P - pins[k])          # force on the disc is along +u (pin pushes the disc toward the pitch point side)
        lobe.append(dict(pt=cp.tolist(), F=(u * Fk).tolist()))
    ps = D.pin_share(Td, 0.0)
    beta = math.pi / 4 + 2 * math.pi * np.arange(D.n_pins) / D.n_pins
    pinl = [dict(c=(D.pin_r * np.array([math.cos(b), math.sin(b)])).tolist(), F=Fk) for b, Fk in zip(beta, ps["F"]) if Fk > 0]
    return D, Td, lobe, pinl, ls, ps

def P_disc(sz):
    name = f"cyc{sz}_disc"
    def setup(m):
        return [(m.facets(cyl((0, 0, 0), "z", SEAT_6802_GRIP / 2, 0, CYC_T)), (0, 1, 2), "cam bearing seat")]
    def mk(lc):
        def f(mdl):
            T = gb_torques()[sz][lc]
            D, Td, lobe, pinl, ls, ps = disc_loads(sz, T)
            # align the analytic profile with the STEP profile (lobe tip angle)
            bf = mdl.m.boundary_facets(); cc = mdl.m.p[:, mdl.m.facets[:, bf]].mean(axis=1)
            rr = np.hypot(cc[0], cc[1]); outer = rr > D.R - D.rp - 2 * D.e - 0.5
            th_step = np.arctan2(cc[1][outer], cc[0][outer])[np.argmax(rr[outer])]
            prr = np.hypot(D.prof[:, 0], D.prof[:, 1]); th_an = math.atan2(*D.prof[np.argmax(prr)][::-1])
            dth = th_step - th_an; cR, sR = math.cos(dth), math.sin(dth); Rz = np.array([[cR, -sR], [sR, cR]])
            Mlobe = 0.0
            for lb in lobe:
                p = Rz @ np.array(lb["pt"]); Fv = Rz @ np.array(lb["F"])
                pred = lambda x, y, z, p=p: (np.hypot(x - p[0], y - p[1]) < 1.6) & (np.hypot(x, y) > D.R - D.rp - 2 * D.e - 0.6)
                fac = need(mdl.facets(pred), "lobe patch")
                mdl.add_wrench(fac, [Fv[0], Fv[1], 0.0], (0, 0, 0), None)
                Mlobe += p[0] * Fv[1] - p[1] * Fv[0]
            n_e = Rz @ np.array([1.0, 0.0]); fdir = -n_e                  # pins push the hole walls back along the eccentric line
            holes = [np.array(h_) for h_ in bc(D.pin_r, 4, 45)]           # STEP hole positions
            mom = [h_[0] * fdir[1] - h_[1] * fdir[0] for h_ in holes]
            cand = sorted([k for k in range(4) if mom[k] * Mlobe < 0], key=lambda k: -abs(mom[k]))
            Fs = sorted([q["F"] for q in pinl], reverse=True)
            for k, F_ in zip(cand, Fs):
                cpos = holes[k]
                fac = need(mdl.facets(cyl((cpos[0], cpos[1], 0), "z", D.hole_d / 2, 0, CYC_T, tol=0.4)), "pin hole")
                mdl.add_bearing(fac, [fdir[0] * F_, fdir[1] * F_, 0.0], (0, 0, 1), (cpos[0], cpos[1], 0))
            return dict(note=f"{lc}: output {T:.2f} N m, disc {Td:.2f} N m; {len(lobe)} lobes in contact (max {ls['Fmax']:.0f} N, Hertz {ls['p0max']:.0f} MPa); "
                             f"pins {[round(q['F']) for q in pinl]} N", lobe_F_max=ls["Fmax"], lobe_hertz=ls["p0max"], pin_F_max=ps["Fmax"],
                        pin_hertz=ps["p0max"], pin_bend=ps["pin_bend_MPa"])
        return f
    return run_part(name, dict(h=1.6, hmin=0.35, curv=16), setup, {"LC1": mk("LC1"), "LC2": mk("LC2")})

def P_ring(sz):
    c = CYC[sz]; Lc = L.cyc_len(c["ndisc"]); zr = Lc["ring_end"]; zd1 = Lc["discs"][-1][1] + 0.3
    def setup(m):
        if c["bolts"] == "front":
            fx = OR(*[cyl((x, y, 0), "z", M3_CLR / 2, 0, zr - 4.0) for x, y in bc(c["bolt_r"], 4, 45)])
        else:
            fx = OR(*[cyl((x, y, 0), "z", INS_M3x4[0] / 2, 0, INS_M3x4[1]) for x, y in bc(c["bolt_r"], 4, 45)])
        return [(m.facets(fx), (0, 1, 2), "housing screws"), (m.facets(plane("z", 0.0, (-99, -99, -9), (99, 99, 9))), (2,), "back face on the cheek")]
    def mk(lc):
        def f(mdl):
            T = gb_torques()[sz][lc]; D = gb_design(sz); Td = T / D.ndisc * (1.2 if D.ndisc == 2 else 1.0)
            g = D.lobes(0.0); ls = D.lobe_share(Td, 0.0); msk = np.where(g["arm"] > 1e-6)[0]
            k = msk[int(np.argmax(ls["F"]))]; psi = 2 * np.pi * k / D.N
            P = D.e * D.N * np.array([1.0, 0.0]); pin = D.R * np.array([math.cos(psi), math.sin(psi)]); u = (P - pin) / np.linalg.norm(P - pin)
            # the ring pin with the highest force; both discs (L) load the same pin over their own 6 mm
            for (z0, z1) in Lc["discs"]:
                fac = need(mdl.facets(cyl((pin[0], pin[1], 0), "z", D.rp, z0, z1, tol=0.25)), "ring lobe")
                mdl.add_bearing(fac, (-u * ls["Fmax"]).tolist() + [0.0], (0, 0, 1), (pin[0], pin[1], 0))
            return dict(note=f"{lc}: output {T:.2f} N m, most-loaded ring lobe {ls['Fmax']:.0f} N per disc, Hertz {ls['p0max']:.0f} MPa")
        return f
    return run_part(f"cyc{sz}_ring", dict(h=2.5, hmin=0.4, curv=14, refine=None), setup, {"LC1": mk("LC1"), "LC2": mk("LC2")})

def P_flange(sz):
    c = CYC[sz]; D = gb_design(sz); z1 = CYC_FLANGE_T; span = D.pin_span
    pins = bc(c["pin_r"], 4, 45)
    extra = [(x, y, -(span + 3.0), PIN[0] / 2 - 0.05, span + 3.0 + z1, "z") for x, y in pins]
    def setup(m):
        return [(m.facets(OR(*[cyl((x, y, 0), "z", INS_M3[0] / 2, z1 - A.ins_depth(INS_M3, z1), z1) for x, y in bc(c["ins_r"], 4, 0)])), (0, 1, 2), "link screws (inserts)"),
                (m.facets(plane("z", z1, (-99, -99, -99), (99, 99, 99))), (2,), "outer face on the link"),
                (m.facets(cyl((0, 0, 0), "z", SEAT_6802 / 2, 0, 5.0)), (0, 1), "output 6802 (radial)")]
    def mk(lc):
        def f(mdl):
            T = gb_torques()[sz][lc]; Td = T / D.ndisc * (1.2 if D.ndisc == 2 else 1.0)
            ps = D.pin_share(Td, 0.0); Fp = ps["Fmax"]          # the two L discs run 180 deg apart, so they load different pins
            x, y = pins[0]; tang = np.array([-y, x]) / math.hypot(x, y)
            fac = need(mdl.facets(cyl((x, y, 0), "z", PIN[0] / 2 - 0.05, -(span + 3.0), -(span - 3.0), tol=0.3)), "pin surface")
            mdl.add_bearing(fac, (tang * Fp).tolist() + [0.0], (0, 0, 1), (x, y, 0))
            return dict(note=f"{lc}: output {T:.2f} N m, one pin carries {Fp:.0f} N at {span:.1f} mm from the flange face (analytic pin bending {ps['pin_bend_MPa']:.0f} MPa per disc)")
        return f
    return run_part(f"cyc{sz}_flange", dict(h=1.8, hmin=0.4, curv=14, extra=extra), setup, {"LC1": mk("LC1"), "LC2": mk("LC2")})

def P_journal(sz):
    c = CYC[sz]; Lc = L.cyc_len(c["ndisc"]); d1 = Lc["discs"][0]
    z0 = PULLEY_Z[0] - 2; z1 = d1[1] + 5
    extra = [(0, 0, PULLEY_Z[0] + 0.5, PIN_PRESS / 2, d1[1] + 4.0 - (PULLEY_Z[0] + 0.5), "z")]
    def setup(m):
        hexr = lambda x, y, z: (z > PULLEY_Z[0] + 0.6) & (z < -6.5) & (np.hypot(x, y) > 5.0)
        front = lambda x, y, z: (z > d1[1] + 0.1) & (z < d1[1] + 3.9) & (np.hypot(x, y) > 4.0)
        return [(m.facets(hexr), (0, 1, 2), "rear hex in the pulley"),
                (m.facets(cyl((0, 0, 0), "z", JOURNAL_15_GRIP / 2, 0.0, 5.0)), (0, 1), "input 6802 (radial)"),
                (m.facets(front), (0, 1), "front hex (radial, into the front piece)")]
    def mk(lc):
        def f(mdl):
            T = gb_torques()[sz][lc]; Td = T / c["ndisc"] * (1.2 if c["ndisc"] == 2 else 1.0)
            Fres = 4 * Td * 1000 / (math.pi * c["e"] * (CYC_N - 1))
            jj = "J2" if sz == "L" else "J4"
            Tin = T / (CYC_N - 1) / 0.75 * 1000                   # input torque (N mm), efficiency 0.75 (conservative)
            fac = need(mdl.facets(cyl((c["e"], 0, 0), "z", 7.5, d1[0], d1[1], tol=0.3)), "eccentric")
            mdl.add_bearing(fac, (Fres, 0.0, 0.0), (0, 0, 1), (c["e"], 0, 0))
            mdl.add_wrench(fac, (0, 0, 0), (0, 0, Tin), (0, 0, 0))
            return dict(note=f"{lc}: output {T:.2f} N m: cam-bearing load {Fres:.0f} N, input torque {Tin/1000:.2f} N m")
        return f
    return run_part(f"cyc{sz}_input_journal", dict(h=1.5, hmin=0.35, curv=14, extra=extra), setup, {"LC1": mk("LC1"), "LC2": mk("LC2")})

# ---------------- spring path (creep)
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
    "J2_motor_bracket": lambda: P_bracket("J2"), "J3_motor_bracket": lambda: P_bracket("J3"), "J4_motor_bracket": lambda: P_bracket("J4"), "J5_motor_bracket": lambda: P_bracket("J5"),
    "cycL_disc": lambda: P_disc("L"), "cycS_disc": lambda: P_disc("S"), "cycL_ring": lambda: P_ring("L"), "cycS_ring": lambda: P_ring("S"),
    "cycL_flange": lambda: P_flange("L"), "cycS_flange": lambda: P_flange("S"), "cycL_input_journal": lambda: P_journal("L"), "cycS_input_journal": lambda: P_journal("S"),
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
