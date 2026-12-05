"""FM-6 gear checks. CP6: run with --cp6 (J1 belt, J6 spur pair, gripper rack); the cycloid parts below are the CP4 reducers, kept as a library for fm_inline_check.\nOld text: cycloid reducers J2-J5, GT2 belts J1-J5, J6 spur pair, gripper rack and pinion.

Every check reads the same B-rep the STEP files are written from (fm_lib / fm_build), samples its edges densely and
compares with the analytic curve, then runs a 2-D rigid kinematic simulation. Writes
docs/verification/gearbox/gearbox_results.json and the plots used in docs/verification/GEARBOX_VERIFICATION.md.
Run: venv/bin/python cad/fm_gearbox_check.py [--quick]
"""
import sys, os, math, json, time
import numpy as np
from scipy.spatial import cKDTree
from scipy.optimize import brentq
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import cadquery as cq
import fm_lib as L
from fm_params import *

OUT = os.environ.get("FM_GB_OUT", os.path.join(HERE, "..", "docs", "verification", "gearbox")); os.makedirs(OUT, exist_ok=True)
QUICK = "--quick" in sys.argv
RES = {}
TOL_PROFILE = 0.01

def sample_wire(w, step=0.004):
    pts = []
    for e in w.Edges():
        n = max(8, int(math.ceil(e.Length() / step)))
        ts = np.linspace(0, 1, n, endpoint=False)
        pts += [(p.x, p.y) for p in e.positions(list(ts))]
    return np.array(pts)

def bottom_face(shape, z=None):
    fs = [f for f in shape.Faces() if f.geomType() == "PLANE" and abs(f.normalAt().z) > 0.999]
    zmin = min(f.Center().z for f in fs) if z is None else z
    fs = [f for f in fs if abs(f.Center().z - zmin) < 1e-6]
    return max(fs, key=lambda f: f.Area())

def fit_circle(p):
    A = np.c_[2 * p[:, 0], 2 * p[:, 1], np.ones(len(p))]; b = (p ** 2).sum(1)
    cx, cy, c = np.linalg.lstsq(A, b, rcond=None)[0]; r = math.sqrt(c + cx * cx + cy * cy)
    return cx, cy, r, float(np.abs(np.hypot(p[:, 0] - cx, p[:, 1] - cy) - r).max())

def hausdorff(a, b):
    """(max distance from a to b, max from b to a) with point clouds; a dense b approximates the curve."""
    return float(cKDTree(b).query(a)[0].max()), float(cKDTree(a).query(b)[0].max())

def rot(a):
    c, s = math.cos(a), math.sin(a); return np.array([[c, -s], [s, c]])

# =============================================================================== 1. cycloid
def cyc_analytic(R, rp, e, n, M):
    t = np.linspace(0, 2 * np.pi, M, endpoint=False)
    psi = np.arctan2(np.sin((1 - n) * t), R / (e * n) - np.cos((1 - n) * t))
    x = R * np.cos(t) - rp * np.cos(t + psi) - e * np.cos(n * t)
    y = -R * np.sin(t) + rp * np.sin(t + psi) + e * np.sin(n * t)
    return np.c_[x, y], t

def curvature(p):
    d1 = (np.roll(p, -1, 0) - np.roll(p, 1, 0)) / 2; d2 = np.roll(p, -1, 0) - 2 * p + np.roll(p, 1, 0)
    return (d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]) / np.hypot(d1[:, 0], d1[:, 1]) ** 3

def cycloid_check(sz):
    c = CYC[sz]; R, rp, e, N = c["R"], c["rp"], c["e"], CYC_N; clr = CYC_CLR; d = rp + clr
    r = dict(size=sz, joints=[j for j, s in {"J2": "L", "J3": "L", "J4": "S", "J5": "S"}.items() if s == sz],
             R=R, Rr=rp, E=e, N=N, lobes=N - 1, ratio_nominal=N - 1, disc_offset=d, equidistant_clearance=clr,
             lambda_=e * N / R, ndisc=c["ndisc"], disc_t=CYC_T, pin_circle_r=c["pin_r"], pins=4, pin_d=PIN[0],
             disc_hole_d=PIN[0] + 2 * e + 2 * CYC_PIN_CLR, pin_clearance=CYC_PIN_CLR)
    # --- undercut: inward offset d must stay below the trochoid's smallest convex radius of curvature
    tro, _ = cyc_analytic(R, 0.0, e, N, 400000)
    k = curvature(tro); area = 0.5 * np.sum(tro[:, 0] * np.roll(tro[:, 1], -1) - np.roll(tro[:, 0], -1) * tro[:, 1])
    ks = k * np.sign(area)
    rho_convex = float(1 / ks[ks > 0].max()); r["trochoid_rho_min_convex"] = rho_convex
    r["undercut_margin"] = rho_convex - d; r["no_undercut"] = bool(rho_convex > d and r["lambda_"] < 1)
    prof, tt = cyc_analytic(R, d, e, N, 400000)
    kp = curvature(prof) * np.sign(area)
    r["profile_rho_min_convex"] = float(1 / kp[kp > 0].max()); r["profile_rho_min_concave"] = float(1 / -kp[kp < 0].min())
    import shapely.geometry as sg
    r["profile_simple"] = bool(sg.LinearRing(prof[::20]).is_simple)
    # --- CAD disc vs analytic
    disc = L.cyc_disc(sz).val(); f = bottom_face(disc)
    cad = sample_wire(f.outerWire(), 0.003)
    h1, h2 = hausdorff(cad, prof); r["cad_vs_analytic_max"] = max(h1, h2); r["cad_vs_analytic_cad_to_curve"] = h1
    r["cad_vs_analytic_curve_to_cad"] = h2; r["profile_within_0.01"] = bool(max(h1, h2) <= TOL_PROFILE)
    dist = cKDTree(prof).query(cad)[0]
    holes = []
    for w in f.innerWires():
        p = sample_wire(w, 0.01); holes.append(fit_circle(p))
    seat = min(holes, key=lambda h: math.hypot(h[0], h[1])); pinh = [h for h in holes if h is not seat]
    r["disc_seat_d"] = 2 * seat[2]; r["disc_seat_centre_err"] = math.hypot(seat[0], seat[1])
    r["disc_holes"] = [dict(x=h[0], y=h[1], d=2 * h[2], roundness=h[3]) for h in pinh]
    fig, ax = plt.subplots(1, 2, figsize=(11, 4.2))
    ang = np.degrees(np.arctan2(cad[:, 1], cad[:, 0]))
    ax[0].plot(ang, dist * 1000, ",", ms=1); ax[0].set_xlabel("polar angle on disc (deg)"); ax[0].set_ylabel("CAD to analytic (um)")
    ax[0].set_title(f"cyc{sz} disc: B-rep vs analytic, max {max(h1, h2) * 1000:.2f} um (limit 10 um)")
    ax[1].plot(tro[::50, 0], tro[::50, 1], "k:", lw=0.6, label="pin-centre trochoid")
    ax[1].plot(prof[::50, 0], prof[::50, 1], "b-", lw=0.8, label=f"profile (offset {d:.2f})")
    ax[1].plot(cad[::40, 0], cad[::40, 1], "r.", ms=1, label="CAD B-rep")
    for kk in range(N):
        a = 2 * math.pi * kk / N; ax[1].add_patch(plt.Circle((R * math.cos(a) - e, R * math.sin(a)), rp, fill=False, color="g", lw=0.6))
    ax[1].set_aspect("equal"); ax[1].legend(fontsize=7, loc="lower left"); ax[1].set_title(f"cyc{sz}: disc at theta = 0 in disc frame, ring lobes green")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, f"cyc{sz}_profile.png"), dpi=130); plt.close(fig)
    return r, cad, pinh

def cycloid_sim(sz, r, cad, pinh):
    c = CYC[sz]; R, rp, e, N = c["R"], c["rp"], c["e"], CYC_N; Z = N - 1
    tree = cKDTree(cad)
    P = np.array([[R * math.cos(2 * math.pi * k / N), R * math.sin(2 * math.pi * k / N)] for k in range(N)])
    holes = np.array([[h["x"], h["y"]] for h in r["disc_holes"]]); hole_r = np.array([h["d"] / 2 for h in r["disc_holes"]])
    F = np.array([[c["pin_r"] * math.cos(math.radians(45 + 90 * k)), c["pin_r"] * math.sin(math.radians(45 + 90 * k))] for k in range(4)])
    pin_r = PIN[0] / 2
    def disc_state(th, disc):
        s = 1 if disc == 0 else -1; beta = 0.0 if disc == 0 else math.pi
        return np.array([s * e * math.cos(th), s * e * math.sin(th)]), -th / Z + beta
    def lobe_gaps(th, disc, dl, rpe=rp):
        cc, ph = disc_state(th, disc); q = (P - cc) @ rot(ph + dl)   # pins in the disc frame  (row-vector form of R(-a) v)
        return tree.query(q)[0] - rpe, q
    def pin_gaps(th, disc, dl, dout):
        cc, ph = disc_state(th, disc); beta = 0.0 if disc == 0 else math.pi
        pw = F @ rot(-th / Z + dout).T                               # pins with the flange, ring frame
        q = (pw - cc) @ rot(ph + dl)
        # hole k of this disc: disc 2 is the same part turned 180 deg, its holes are the same set
        dd = np.linalg.norm(q[:, None, :] - holes[None, :, :], axis=2); j = dd.argmin(1)
        return hole_r[j] - pin_r - dd[np.arange(4), j]
    def first_contact(fn, sgn, lim=0.03):
        g0 = fn(0.0)
        if g0 <= 0: return 0.0
        hi = sgn * 1e-4
        while fn(hi) > 0 and abs(hi) < lim: hi *= 1.6
        return brentq(fn, 0.0, hi, xtol=1e-10)
    nin = Z * (180 if QUICK else 720)         # one full OUTPUT revolution = 25 input turns, 0.5 deg input steps
    ths = np.linspace(0, 2 * math.pi * Z, nin, endpoint=False)
    out = {}
    for disc in range(c["ndisc"]):
        g0 = np.array([lobe_gaps(t, disc, 0.0)[0].min() for t in ths])
        pg0 = np.array([pin_gaps(t, disc, 0.0, 0.0).min() for t in ths])
        out[disc] = dict(min_lobe_gap=float(g0.min()), max_lobe_gap_of_min=float(g0.max()), min_pin_gap=float(pg0.min()), max_pin_gap=float(pg0.max()),
                         g0=g0)
    # backlash, ratio, contacts, pressure angle on a coarser grid (still > 1 output rev)
    sub = ths[:: (5 if QUICK else 4)]
    rows = []
    for th in sub:
        row = dict(th=th)
        for disc in range(c["ndisc"]):
            f = lambda dl: lobe_gaps(th, disc, dl)[0].min()
            dp = first_contact(f, +1); dm = -first_contact(lambda x: f(-x), +1)
            fp = lambda dd: pin_gaps(th, disc, 0.0, dd).min()
            pp = first_contact(fp, +1); pm = -first_contact(lambda x: fp(-x), +1)
            gaps, q = lobe_gaps(th, disc, dp)
            nn = tree.query(q)[1]; cp = cad[nn]; nvec = (q - cp); nvec /= np.linalg.norm(nvec, axis=1)[:, None]
            tvec = np.c_[-cp[:, 1], cp[:, 0]]; tvec /= np.linalg.norm(tvec, axis=1)[:, None]
            pa = np.degrees(np.arccos(np.clip(np.abs((nvec * tvec).sum(1)), 0, 1)))
            # drive direction: the disc pushed +dl; pins that carry load have the normal force with a +rotation moment
            mom = cp[:, 0] * (-nvec[:, 1]) - cp[:, 1] * (-nvec[:, 0])   # reaction moment on the disc; loaded pins resist +dl (< 0)
            con01 = (gaps < 0.01) & (mom < 0); con05 = (gaps < 0.05) & (mom < 0)
            row[disc] = dict(dp=dp, dm=dm, pp=pp, pm=pm, n01=int(con01.sum()), n05=int(con05.sum()),
                             pa_min=float(pa[con05].min()) if con05.any() else float("nan"),
                             pa_mean=float(pa[con05].mean()) if con05.any() else float("nan"))
        rows.append(row)
    # print / assembly tolerance sweep on the lobe clearance (backlash scales with it)
    def lm_at(clr_eff, th):
        f = lambda dl: lobe_gaps(th, 0, dl, rpe=rp + (CYC_CLR - clr_eff))[0].min()
        return first_contact(f, +1) + first_contact(lambda x: f(-x), +1)
    tol = {}
    for clr_eff in (0.04, 0.08, 0.12, 0.16, 0.20):
        v = [lm_at(clr_eff, th) for th in sub[:: max(1, len(sub) // 60)]]
        tol[clr_eff] = (float(np.mean(v)), float(np.max(v)))
    def pm_at(pc, th):
        global_hr = hole_r.copy(); hole_r[:] = global_hr - (CYC_PIN_CLR - pc)
        try:
            fp = lambda dd: pin_gaps(th, 0, 0.0, dd).min()
            return first_contact(fp, +1) + first_contact(lambda x: fp(-x), +1)
        finally:
            hole_r[:] = global_hr
    ptol = {}
    for pc in (0.04, 0.08, 0.12, 0.16, 0.20):
        v = [pm_at(pc, th) for th in sub[:: max(1, len(sub) // 60)]]
        ptol[pc] = (float(np.mean(v)), float(np.max(v)))
    th = np.array([rw["th"] for rw in rows])
    res = dict()
    for disc in range(c["ndisc"]):
        dp = np.array([rw[disc]["dp"] for rw in rows]); dm = np.array([rw[disc]["dm"] for rw in rows])
        pp = np.array([rw[disc]["pp"] for rw in rows]); pm = np.array([rw[disc]["pm"] for rw in rows])
        mid = (dp + dm) / 2; phi = -th / Z + mid
        slope = np.polyfit(th, phi, 1)[0]
        res[f"disc{disc + 1}"] = dict(
            min_lobe_gap_nominal=out[disc]["min_lobe_gap"], max_of_min_lobe_gap=out[disc]["max_lobe_gap_of_min"],
            min_pin_hole_gap=out[disc]["min_pin_gap"], max_pin_hole_gap=out[disc]["max_pin_gap"],
            interference=bool(out[disc]["min_lobe_gap"] < 0 or out[disc]["min_pin_gap"] < 0),
            ratio_sim=float(-1 / slope), transmission_error_arcsec=float((mid.max() - mid.min()) * 180 / math.pi * 3600),
            lobe_lost_motion_arcmin_mean=float(np.degrees(dp - dm).mean() * 60), lobe_lost_motion_arcmin_max=float(np.degrees(dp - dm).max() * 60),
            pin_lost_motion_arcmin_mean=float(np.degrees(pp - pm).mean() * 60), pin_lost_motion_arcmin_max=float(np.degrees(pp - pm).max() * 60),
            contacts_rigid_min=int(min(rw[disc]["n01"] for rw in rows)), contacts_rigid_mean=float(np.mean([rw[disc]["n01"] for rw in rows])),
            contacts_50um_min=int(min(rw[disc]["n05"] for rw in rows)), contacts_50um_mean=float(np.mean([rw[disc]["n05"] for rw in rows])),
            pressure_angle_min=float(np.nanmin([rw[disc]["pa_min"] for rw in rows])), pressure_angle_mean=float(np.nanmean([rw[disc]["pa_mean"] for rw in rows])))
    if c["ndisc"] == 2:
        # phasing: disc 2 must equal disc 1 half an input turn later; radial cam loads opposite
        k = len(ths) // (2 * Z) if False else None
        g1 = out[0]["g0"]; g2 = out[1]["g0"]; half = int(round(len(ths) / Z / 2))
        res["phasing_max_gap_difference"] = float(np.abs(np.roll(g1, -half) - g2).max())
        res["phasing_ok"] = bool(res["phasing_max_gap_difference"] < 1e-3)
        res["output_lost_motion_both_discs_arcmin_mean"] = float(np.mean([
            np.degrees(min(rw[0]["dp"] + rw[0]["pp"], rw[1]["dp"] + rw[1]["pp"]) - max(rw[0]["dm"] + rw[0]["pm"], rw[1]["dm"] + rw[1]["pm"])) * 60 for rw in rows]))
    res["clearance_sweep_lobe_lost_motion_arcmin"] = {f"{k:.2f}": [v[0] * 180 / math.pi * 60, v[1] * 180 / math.pi * 60] for k, v in tol.items()}
    res["clearance_sweep_pin_lost_motion_arcmin"] = {f"{k:.2f}": [v[0] * 180 / math.pi * 60, v[1] * 180 / math.pi * 60] for k, v in ptol.items()}
    res["steps_gap"] = len(ths); res["steps_backlash"] = len(sub); res["input_turns"] = Z
    # plots
    fig, ax = plt.subplots(2, 2, figsize=(12, 7))
    for disc in range(c["ndisc"]):
        ax[0, 0].plot(np.degrees(ths) / Z, out[disc]["g0"], lw=0.6, label=f"disc {disc + 1}")
        ax[0, 1].plot(np.degrees(th) / Z, np.degrees(np.array([rw[disc]["dp"] - rw[disc]["dm"] for rw in rows])) * 60, lw=0.7, label=f"disc {disc + 1} lobes")
        ax[0, 1].plot(np.degrees(th) / Z, np.degrees(np.array([rw[disc]["pp"] - rw[disc]["pm"] for rw in rows])) * 60, lw=0.7, ls="--", label=f"disc {disc + 1} pins")
        ax[1, 0].plot(np.degrees(th) / Z, [rw[disc]["n01"] for rw in rows], lw=0.6, label=f"disc {disc + 1}, < 0.01 mm")
        ax[1, 0].plot(np.degrees(th) / Z, [rw[disc]["n05"] for rw in rows], lw=0.6, ls="--", label=f"disc {disc + 1}, < 0.05 mm")
        ax[1, 1].plot(np.degrees(th) / Z, [rw[disc]["pa_min"] for rw in rows], lw=0.6, label=f"disc {disc + 1} min")
        ax[1, 1].plot(np.degrees(th) / Z, [rw[disc]["pa_mean"] for rw in rows], lw=0.6, ls="--", label=f"disc {disc + 1} mean")
    ax[0, 0].set_title("min disc-to-lobe gap at nominal phase (mm)"); ax[0, 1].set_title("lost motion at the output (arcmin)")
    ax[1, 0].set_title("loaded pins after backlash take-up"); ax[1, 1].set_title("pressure angle of loaded pins (deg)")
    for a in ax.flat: a.set_xlabel("output angle (deg)"); a.legend(fontsize=7); a.grid(alpha=0.3)
    fig.suptitle(f"cyc{sz} ({'/'.join(r['joints'])}): rigid simulation over one output revolution ({len(ths)} gap steps, {len(sub)} backlash steps)")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, f"cyc{sz}_sim.png"), dpi=120); plt.close(fig)
    return res

def cycloid_3d(sz, steps=24):
    """Moving-part clash check in 3-D over one input turn: discs, cams, journal, front piece vs ring, pins, flange."""
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    c = CYC[sz]; Lz = cyc_len(c["ndisc"]); e = c["e"]; Z = CYC_N - 1
    ring = L.cyc_ring(sz).val(); flange = L.cyc_flange(sz).val().translate(cq.Vector(0, 0, Lz["flange"][0]))
    journal = L.cyc_input_journal(sz).val(); front = L.cyc_input_front(sz).val(); disc = L.cyc_disc(sz).val()
    pins = [L.pin().val().translate(cq.Vector(x, y, 6.5)) for (x, y) in L.bolt_circle(c["pin_r"], 4, 45)]
    def dist(a, b):
        d = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped); d.Perform(); return d.Value()
    worst = {}
    for i in range(steps):
        th = 2 * math.pi * i / steps; out = -th / Z
        Rin = lambda s: s.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), math.degrees(th))
        Rout = lambda s: s.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), math.degrees(out))
        J = Rin(journal); Fr = Rin(front); Fl = Rout(flange); Pn = [Rout(p) for p in pins]
        D = []
        for k, (z0, z1) in enumerate(Lz["discs"]):
            s = 1 if k == 0 else -1
            d = disc.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), 180 * k).rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), math.degrees(out))
            D.append(d.translate(cq.Vector(s * e * math.cos(th), s * e * math.sin(th), z0)))
        pairs = {}
        for k, d in enumerate(D):
            pairs[f"disc{k + 1}-ring"] = (d, ring); pairs[f"disc{k + 1}-flange"] = (d, Fl)
            pairs[f"disc{k + 1}-pins"] = (d, Pn); pairs[f"disc{k + 1}-journal"] = (d, J); pairs[f"disc{k + 1}-front"] = (d, Fr)
        if len(D) == 2: pairs["disc1-disc2"] = (D[0], D[1])
        pairs["journal-flange"] = (J, Fl); pairs["front-ring"] = (Fr, ring); pairs["journal-ring"] = (J, ring)
        pairs["pins-ring"] = (ring, Pn); pairs["pins-journal"] = (J, Pn); pairs["pins-front"] = (Fr, Pn)
        for nm, (a, b) in pairs.items():
            v = min(dist(a, x) for x in b) if isinstance(b, list) else dist(a, b)
            worst[nm] = min(worst.get(nm, 9e9), v)
    return {k: round(v, 4) for k, v in worst.items()}


# =============================================================================== 1b. lobe load and contact stress (estimate)
E_STAR_PLA = 3500.0 / (2 * (1 - 0.36 ** 2))   # MPa, PLA on PLA (E 3.5 GPa, nu 0.36), effective modulus for two equal materials
def lobe_load(sz, T_out):
    """Blanche & Yang load share for a cycloid with no clearance: F(phi) = 4 T / (e N^2) * sin(phi) on the loaded half
    (phi = angle between the pin and the line of eccentricity; on the disc profile it is (N-1) t, so phi 0 / pi
    are the lobe tip and valley and the most loaded pins touch the flanks), split over the discs. Hertz line contact over the disc thickness
    between the lobe (radius rp) and the disc profile at that pin (signed curvature from the analytic curve).
    Rigid, perfect-share ESTIMATE; with clearance fewer lobes carry load (see the contact count in the simulation)."""
    c = CYC[sz]; R, rp, e, N = c["R"], c["rp"], c["e"], CYC_N
    Td = T_out / c["ndisc"] * (1.2 if c["ndisc"] == 2 else 1.0)      # two discs: 60/40 share allowance
    prof, t = cyc_analytic(R, rp + CYC_CLR, e, N, 200000)
    area = 0.5 * np.sum(prof[:, 0] * np.roll(prof[:, 1], -1) - np.roll(prof[:, 0], -1) * prof[:, 1])
    kp = curvature(prof) * np.sign(area)                            # + convex, - concave
    Fmax = 4 * Td * 1000 / (e * N * N)                              # N (T in N m, e in mm)
    phi = np.mod((N - 1) * t, 2 * np.pi); m = phi < np.pi          # angle from the eccentricity line: (N-1) t (psi uses (1-N) t); tips/valleys at 0 / pi
    F = Fmax * np.sin(phi[m]); inv_R = 1 / rp + kp[m]               # convex lobe on the disc profile
    ok = inv_R > 0
    p = np.zeros_like(F); p[ok] = np.sqrt(F[ok] * E_STAR_PLA * inv_R[ok] / (math.pi * CYC_T))
    i = int(np.argmax(p))
    # the lobe tip (smallest convex radius) sits at phi = 0 / pi where F -> 0; report its stress for a 10 % Fmax load anyway
    tip = float(np.sqrt(0.1 * Fmax * E_STAR_PLA * (1 / rp + kp[m].max()) / (math.pi * CYC_T)))
    return dict(T_out_Nm=T_out, T_per_disc_Nm=Td, F_max_N=Fmax, hertz_max_MPa=float(p[i]), at_phi_deg=float(np.degrees(phi[m][i])),
                tip_hertz_at_10pct_Fmax_MPa=tip, E_star_MPa=E_STAR_PLA)

# =============================================================================== 2. belts
def belts():
    rows = []
    owned = [110, 112, 122, 158, 200, 280, 300, 400]
    for j, (Lb, z1, z2) in BELTS.items():
        C = BELT_C[j]; D, d = gt2_pd(z2), gt2_pd(z1); b = math.asin((D - d) / (2 * C))
        wrap = 180 - 2 * math.degrees(b); tim = z1 * wrap / 360
        Lc = gt2_belt_length(C, z1, z2)
        dLp = gt2_belt_length(C + 2.0, z1, z2) - Lb; dLm = gt2_belt_length(C - 2.0, z1, z2) - Lb
        rows.append(dict(joint=j, belt=Lb, owned=Lb in owned, teeth=Lb / 2, teeth_integer=(Lb / 2).is_integer(), z_motor=z1, z_driven=z2,
                         ratio=z2 / z1, pd_small=d, pd_large=D, centre_exact=C, length_check=Lc, length_err=Lc - Lb,
                         wrap_small_deg=wrap, teeth_in_mesh=tim, teeth_in_mesh_full=int(math.floor(tim)), gates_ok=tim >= 6,
                         slot=(-2.0, 2.0), belt_length_range=(dLm, dLp), stretch_pct_at_plus2=100 * dLp / Lb,
                         belt_width=6.0, pulley_band=PULLEY_Z[1] - PULLEY_Z[0] if j != "J1" else 7.0))
    return rows

def gt2_profile():
    """Printed pulley groove (B-rep) vs the GT2 reference polygon, plus a belt-tooth fit check."""
    out = []
    import shapely.geometry as sg
    for z in (30, 40, 60, 100, 120):
        solid = L.gt2_prism(z, 0, 7).val(); f = bottom_face(solid); cad = sample_wire(f.outerWire(), 0.002)
        ref = np.array(L.gt2_groove_xy(z, 0))
        dense = np.concatenate([np.linspace(ref[i], ref[i + 1], 400, endpoint=False) for i in range(len(ref) - 1)])
        ro = gt2_pd(z) / 2 - L.GT2_PLD
        ang = np.arctan2(cad[:, 1], cad[:, 0]); sel = np.abs(ang) < math.pi / z
        g = cad[sel]; ingroove = np.hypot(g[:, 0], g[:, 1]) < ro - 1e-4
        d_cad_ref = cKDTree(dense).query(g[ingroove])[0].max(); d_ref_cad = cKDTree(cad).query(ref)[0].max()
        depth = ro - np.hypot(g[:, 0], g[:, 1]).min()
        od_err = np.abs(np.hypot(g[~ingroove, 0], g[~ingroove, 1]) - ro).max()
        # GT2 belt tooth (Gates 2 mm): height 0.75, tip radius 0.555, root radius 0.15, sitting on the OD; check it fits
        rt, ht = 0.555, 0.75
        tooth = sg.Point(ro - ht + rt, 0).buffer(rt, 256).union(sg.box(ro - ht + rt, -rt, ro + 0.01, rt))
        groove_poly = sg.Polygon(np.r_[ref, [[ro + 1.0, ref[-1][1]], [ro + 1.0, ref[0][1]]]])
        land = 2 * math.pi * ro / z - 2 * L.GT2_GROOVE[0][0]
        out.append(dict(z=z, PD=gt2_pd(z), OD=2 * ro, OD_formula_err=abs(2 * ro - (2 * z / math.pi - 0.508)), groove_width_at_od=2 * L.GT2_GROOVE[0][0],
                        groove_depth=float(depth), cad_to_reference_max=float(d_cad_ref), reference_points_to_cad_max=float(d_ref_cad),
                        od_arc_err=float(od_err), belt_tooth_fits=bool(groove_poly.buffer(1e-6).contains(tooth.intersection(sg.Point(0, 0).buffer(ro, 1024)))),
                        tooth_clearance_min=float(groove_poly.exterior.distance(sg.Point(ro - ht + rt, 0)) - rt), tooth_land_at_od=land))
    return out

# =============================================================================== 3. involute gears and rack
def gear_outline_dense(z, m=1.0, per=600):
    g = L.gear_geom(z, m); fl = L.involute_flank(z, m, per); pts = []; pitch = 2 * math.pi / z
    a_root = fl[0][1]
    for k in range(z):
        c = k * pitch
        if fl[0][0] > g["rf"] + 1e-6:
            pts += [((g["rf"] + (fl[0][0] - g["rf"]) * i / 40) * math.cos(c - a_root), (g["rf"] + (fl[0][0] - g["rf"]) * i / 40) * math.sin(c - a_root)) for i in range(40)]
        pts += [(r * math.cos(c - a), r * math.sin(c - a)) for r, a in fl]
        tip_a = fl[-1][1]; pts += [(g["ra"] * math.cos(c + t), g["ra"] * math.sin(c + t)) for t in np.linspace(-tip_a, tip_a, 200)]
        pts += [(r * math.cos(c + a), r * math.sin(c + a)) for r, a in reversed(fl)]
        if fl[0][0] > g["rf"] + 1e-6:
            pts += [((fl[0][0] - (fl[0][0] - g["rf"]) * i / 40) * math.cos(c + a_root), (fl[0][0] - (fl[0][0] - g["rf"]) * i / 40) * math.sin(c + a_root)) for i in range(40)]
        pts += [(g["rf"] * math.cos(t), g["rf"] * math.sin(t)) for t in np.linspace(c + a_root, c + pitch - a_root, 300)]
    return np.array(pts)

def spur_cad(z):
    s = L.spur(z, 6.0, 0.1).val(); return sample_wire(bottom_face(s).outerWire(), 0.003)

def involute_checks():
    a20 = math.radians(20); out = {}
    for z in (38, 46, 54):
        cad = spur_cad(z); ref = gear_outline_dense(z)
        h1, h2 = hausdorff(cad, ref); g = L.gear_geom(z)
        out[z] = dict(z=z, module=1.0, pitch_d=2 * g["rp"], tip_d=2 * g["ra"], root_d=2 * g["rf"], base_d=2 * g["rb"],
                      cad_vs_involute_max=max(h1, h2), undercut=bool(z < 2 / math.sin(a20) ** 2), z_min_no_undercut=2 / math.sin(a20) ** 2,
                      tooth_thickness_pitch=math.pi / 2)
    return out

def mesh_sim(name, A, B, motion, rng, nsteps, bstep, rb_a, pitch_r_b, dense=None, thr=0.001):
    """A (a gear, star-shaped about its centre) and B (mating gear or rack): dense CAD outline points in their own frames.
    motion(u, db) -> (RA, tA, RB, tB) world placements; db is extra motion of B (rad or mm) used to close the backlash.
    Signed gap: nearest-point distance, negative when a B point lies inside A (polar radius below A's at that angle)."""
    tA = cKDTree(A)
    angA = np.arctan2(A[:, 1], A[:, 0]); o = np.argsort(angA); angA = angA[o]; radA = np.hypot(A[:, 0], A[:, 1])[o]
    angA = np.r_[angA - 2 * np.pi, angA, angA + 2 * np.pi]; radA = np.r_[radA, radA, radA]
    us = np.linspace(rng[0], rng[1], nsteps)
    def gap(u, db=0.0):
        RA, tA_, RB, tB = motion(u, db)
        pb = B @ RB.T + tB
        near = np.hypot(pb[:, 0] - motion.mesh_pt[0], pb[:, 1] - motion.mesh_pt[1]) < motion.zone
        pa = (pb[near] - tA_) @ RA
        d, idx = tA.query(pa)
        inside = np.hypot(pa[:, 0], pa[:, 1]) < np.interp(np.arctan2(pa[:, 1], pa[:, 0]), angA, radA)
        return np.where(inside, -d, d), pa, idx
    g0 = np.array([gap(u)[0].min() for u in us])
    def fc(u, sgn):
        f = lambda x: gap(u, sgn * x)[0].min()
        hi = 1e-4
        while f(hi) > 0 and hi < motion.lim: hi *= 1.6
        return brentq(f, 0.0, hi, xtol=1e-9) if f(hi) <= 0 else float("nan")
    ub = us[::bstep]; bp, bm, nc = [], [], []
    A2, B2 = dense if dense is not None else (A, B); tA2 = cKDTree(A2)
    for u in ub:
        p = fc(u, +1); m_ = fc(u, -1); bp.append(p); bm.append(m_)
        # contact count on the dense analytic outlines (CAD = analytic within 2 um), 1 um threshold
        RA, tA_, RB, tB = motion(u, p)
        pb = B2 @ RB.T + tB; near = np.hypot(pb[:, 0] - motion.mesh_pt[0], pb[:, 1] - motion.mesh_pt[1]) < motion.zone
        d, idx = tA2.query((pb[near] - tA_) @ RA)
        pts = A2[idx[d < thr]]
        if len(pts):
            angs = np.sort(np.arctan2(pts[:, 1], pts[:, 0])); nc.append(1 + int((np.diff(angs) > 0.5 * motion.pitch_a).sum()))
        else: nc.append(0)
    return dict(us=us, g0=g0, ub=ub, back=np.array(bp) + np.array(bm), nc=np.array(nc))

def gears():
    res = {}
    a20 = math.radians(20)
    # ---- J6: 46T carrier at the origin, 54T servo gear at (J6_CD, 0) turned by half a tooth
    z1, z2 = J6_GEAR_T, J6_SERVO_GEAR_T; A = gear_outline_dense(z1, per=300); B = gear_outline_dense(z2, per=300)
    cadA, cadB = spur_cad(z1), spur_cad(z2)
    a0 = (z1 + z2) / 2; ap = math.acos(a0 * math.cos(a20) / J6_CD)
    g1, g2 = L.gear_geom(z1), L.gear_geom(z2)
    eps = (math.sqrt(g1["ra"] ** 2 - g1["rb"] ** 2) + math.sqrt(g2["ra"] ** 2 - g2["rb"] ** 2) - J6_CD * math.sin(ap)) / (math.pi * math.cos(a20))
    jn = (z1 + z2) * math.cos(a20) * (L.inv(ap) - L.inv(a20))
    r_s1 = math.sqrt(g1["rb"] ** 2 + (J6_CD * math.sin(ap) - math.sqrt(g2["ra"] ** 2 - g2["rb"] ** 2)) ** 2)
    r_s2 = math.sqrt(g2["rb"] ** 2 + (J6_CD * math.sin(ap) - math.sqrt(g1["ra"] ** 2 - g1["rb"] ** 2)) ** 2)
    def mot(u, db=0.0):
        return rot(u), np.zeros(2), rot(-u * z1 / z2 + math.pi / z2 + db), np.array([J6_CD, 0.0])
    mot.mesh_pt = (z1 / 2 + 0.25, 0.0); mot.zone = 5.0; mot.lim = 0.05; mot.pitch_a = 2 * math.pi / z1
    rng = (math.radians(-60), math.radians(60))
    sim = mesh_sim("J6", cadA, cadB, mot, rng, 1200 if QUICK else 4801, 10 if QUICK else 20, g1["rb"], z2 / 2,
                   dense=(gear_outline_dense(z1, per=4000), gear_outline_dense(z2, per=4000)))
    res["J6"] = dict(pair=f"{z1}T carrier / {z2}T servo", module=1.0, centre_nominal=a0, centre_cad=J6_CD, centre_offset=J6_CD - a0,
                     operating_pressure_angle=math.degrees(ap), backlash_normal_analytic=jn, backlash_circ_analytic=jn / math.cos(ap),
                     contact_ratio_analytic=eps, active_profile_start_r=(r_s1, r_s2), involute_start_r=(max(g1["rb"], g1["rf"]), max(g2["rb"], g2["rf"])),
                     no_interference=bool(r_s1 > max(g1["rb"], g1["rf"]) and r_s2 > max(g2["rb"], g2["rf"])),
                     tip_root_clearance=(J6_CD - g1["ra"] - g2["rf"], J6_CD - g2["ra"] - g1["rf"]),
                     sim_range_deg=(-60, 60), sim_steps=len(sim["us"]), min_gap_nominal=float(sim["g0"].min()), max_gap_nominal=float(sim["g0"].max()),
                     backlash_circ_sim_min=float(np.nanmin(sim["back"]) * z2 / 2), backlash_circ_sim_max=float(np.nanmax(sim["back"]) * z2 / 2),
                     backlash_normal_sim_mean=float(np.nanmean(sim["back"]) * z2 / 2 * math.cos(ap)),
                     contacts_min=int(sim["nc"].min()), contacts_max=int(sim["nc"].max()), contact_ratio_sim=float(sim["nc"].mean()),
                     interference=bool(sim["g0"].min() < 0))
    sims = {"J6": sim}
    # ---- gripper: 38T pinion at the origin, rack pitch line x = RACK_X, jaw travel GRIP_LIMITS
    zp = PINION_T; gp = L.gear_geom(zp); P = spur_cad(zp)
    jaw = None
    import fm_arm as FA
    jw = FA.jaw(+1).val()
    # rack teeth = the jaw's outline in the rack plane, near x = RACK_X
    sec = jw.intersect(cq.Solid.makeBox(8, 80, 2, cq.Vector(RACK_X - 4, -60, 60.0))) if False else None
    zmid = 61.2
    face = cq.Workplane("XY").add(jw).section(zmid).val() if False else None
    slab = cq.Workplane("XY").add(jw).intersect(cq.Workplane("XY").box(10, 70, 0.5, centered=(True, True, True)).translate((RACK_X, -26, zmid)))
    fz = [f for f in slab.val().Faces() if f.geomType() == "PLANE" and f.normalAt().z < -0.999][0]
    rk = sample_wire(fz.outerWire(), 0.003); rk = rk[(rk[:, 0] < RACK_X + 1.3) & (rk[:, 0] > RACK_X - 1.1)]
    # analytic rack: straight 20 deg flanks, tooth p/2 thick on the pitch line, addendum 1, dedendum 1.25
    pr = math.pi; ystart = -17 * pr; ref = []
    ht, hrr = pr / 4 - math.tan(a20), pr / 4 + 1.25 * math.tan(a20)
    for k in range(17):
        yc = ystart + (k + 0.5) * pr
        seg = [((RACK_X + 1.25, yc - pr / 2), (RACK_X + 1.25, yc - hrr)), ((RACK_X + 1.25, yc - hrr), (RACK_X - 1.0, yc - ht)),
               ((RACK_X - 1.0, yc - ht), (RACK_X - 1.0, yc + ht)), ((RACK_X - 1.0, yc + ht), (RACK_X + 1.25, yc + hrr)),
               ((RACK_X + 1.25, yc + hrr), (RACK_X + 1.25, yc + pr / 2))]
        for (xa, ya), (xb, yb) in seg:
            ref += list(np.linspace((xa, ya), (xb, yb), 800))
    ref = np.array(ref)
    rk = rk[(rk[:, 1] > ystart + 0.01) & (rk[:, 1] < -0.01)]
    hr1, hr2 = cKDTree(ref).query(rk)[0].max(), 0.0
    fl = rk[(rk[:, 0] > RACK_X - 0.9) & (rk[:, 0] < RACK_X + 1.15)]
    fl = fl[np.argsort(fl[:, 0])]
    # flank angle and tooth thickness on the pitch line, measured on the CAD outline of the tooth nearest y = -p/2
    t0 = rk[(np.abs(rk[:, 1] + pr / 2) < 1.4)]
    left = t0[t0[:, 1] < -pr / 2]; right = t0[t0[:, 1] > -pr / 2]
    def y_at(pts_, x):
        pts_ = pts_[(pts_[:, 0] > RACK_X - 0.95) & (pts_[:, 0] < RACK_X + 1.2)]
        return float(np.polyval(np.polyfit(pts_[:, 0], pts_[:, 1], 1), x)), math.degrees(math.atan(abs(np.polyfit(pts_[:, 0], pts_[:, 1], 1)[0])))
    yl, angl = y_at(left, RACK_X); yr, angr = y_at(right, RACK_X)
    flank_angle = (angl + angr) / 2; tooth_at_pitch = yr - yl
    def motr(u, db=0.0):
        s = u * zp / 2                          # jaw position (mm); pinion angle u - GRIP_LIMITS[0]/r phase as placed
        return rot(u - GRIP_LIMITS[0] / (zp / 2)), np.zeros(2), np.eye(2), np.array([0.0, s + db])
    # pinion is placed with Rz(GRIP_LIMITS[0] / r): its own angle is (u - u0) + u0 = u -> keep as placed: rotation = u
    def motr2(u, db=0.0):
        s = u * zp / 2
        return rot(u), np.zeros(2), np.eye(2), np.array([0.0, s + db])
    motr2.mesh_pt = (zp / 2 + 0.25, 0.0); motr2.zone = 5.0; motr2.lim = 1.0; motr2.pitch_a = 2 * math.pi / zp
    rngr = (GRIP_LIMITS[0] / (zp / 2), GRIP_LIMITS[1] / (zp / 2))
    refd = []
    for k in range(17):
        yc = ystart + (k + 0.5) * pr
        for (xa, ya), (xb, yb) in [((RACK_X + 1.25, yc - hrr), (RACK_X - 1.0, yc - ht)), ((RACK_X - 1.0, yc - ht), (RACK_X - 1.0, yc + ht)),
                                   ((RACK_X - 1.0, yc + ht), (RACK_X + 1.25, yc + hrr))]:
            refd += list(np.linspace((xa, ya), (xb, yb), 5000))
    simr = mesh_sim("rack", P, rk, motr2, rngr, 1000 if QUICK else 4001, 10 if QUICK else 20, gp["rb"], 1.0,
                    dense=(gear_outline_dense(zp, per=4000), np.array(refd)))
    dx = RACK_X - zp / 2
    eps_r = (math.sqrt(gp["ra"] ** 2 - gp["rb"] ** 2) - gp["rp"] * math.sin(a20) + (1.0 - dx) / math.sin(a20)) / (math.pi * math.cos(a20))
    rs = math.sqrt(gp["rb"] ** 2 + (gp["rp"] * math.sin(a20) - (1.0 - dx) / math.sin(a20)) ** 2)
    res["gripper"] = dict(pair=f"{zp}T pinion / rack m1", module=1.0, rack_flank_angle=flank_angle, rack_tooth_at_pitch=tooth_at_pitch,
                          rack_cad_vs_reference_max=float(hr1), pitch_line_nominal=zp / 2, pitch_line_cad=RACK_X, offset=dx,
                          backlash_circ_analytic=2 * dx * math.tan(a20), backlash_normal_analytic=2 * dx * math.sin(a20),
                          contact_ratio_analytic=eps_r, active_profile_start_r=rs, involute_start_r=max(gp["rb"], gp["rf"]),
                          no_interference=bool(rs > max(gp["rb"], gp["rf"])), tip_root_clearance=(RACK_X - 1.0 - gp["rf"], RACK_X + 1.25 - gp["ra"]),
                          sim_range_mm=GRIP_LIMITS, sim_steps=len(simr["us"]), min_gap_nominal=float(simr["g0"].min()), max_gap_nominal=float(simr["g0"].max()),
                          backlash_circ_sim_min=float(np.nanmin(simr["back"])), backlash_circ_sim_max=float(np.nanmax(simr["back"])),
                          contacts_min=int(simr["nc"].min()), contacts_max=int(simr["nc"].max()), contact_ratio_sim=float(simr["nc"].mean()),
                          interference=bool(simr["g0"].min() < 0))
    sims["gripper"] = simr
    fig, ax = plt.subplots(2, 2, figsize=(12, 6.5))
    ax[0, 0].plot(np.degrees(sim["us"]), sim["g0"], lw=0.6); ax[0, 0].set_title("J6 54:46 min flank gap, centred (mm)"); ax[0, 0].set_xlabel("J6 angle (deg)")
    ax[0, 1].plot(np.degrees(sim["ub"]), sim["back"] * z2 / 2, ".-", lw=0.6, ms=2); ax[0, 1].set_title("J6 circular backlash on the 54T pitch circle (mm)"); ax[0, 1].set_xlabel("J6 angle (deg)")
    ax[0, 1].step(np.degrees(sim["ub"]), sim["nc"] * 0.05, where="mid", lw=0.6, label="tooth pairs in contact x 0.05"); ax[0, 1].legend(fontsize=7)
    ax[1, 0].plot(simr["us"] * zp / 2, simr["g0"], lw=0.6); ax[1, 0].set_title("gripper rack min flank gap, centred (mm)"); ax[1, 0].set_xlabel("jaw position (mm)")
    ax[1, 1].plot(simr["ub"] * zp / 2, simr["back"], ".-", lw=0.6, ms=2); ax[1, 1].set_title("rack backlash along the rack (mm)"); ax[1, 1].set_xlabel("jaw position (mm)")
    ax[1, 1].step(simr["ub"] * zp / 2, simr["nc"] * 0.05, where="mid", lw=0.6, label="tooth pairs in contact x 0.05"); ax[1, 1].legend(fontsize=7)
    for a in ax.flat: a.grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "gears_sim.png"), dpi=120); plt.close(fig)
    return res

def fits():
    c = CYC
    return [
        dict(fit="6802 OD in ring (input) and in flange", cad=SEAT_6802, part="ring, flange", ring_turns="no (stationary load)", coupon=[23.95, 24.05, 24.15, 24.25], dfp="T17 snug + axial stop", class_="snug 0.05"),
        dict(fit="6802 OD in cycloid disc", cad=SEAT_6802_GRIP, part="disc", ring_turns="yes (outer ring vs rotating cam load)", coupon=[23.85, 23.95, 24.05], dfp="T17 interference", class_="press -0.05"),
        dict(fit="6802 ID on input journal", cad=JOURNAL_15_GRIP, part="journal", ring_turns="yes (belt pull fixed, journal turns)", coupon=[15.00, 15.05, 15.10, 15.15], dfp="T17 interference", class_="press +0.08"),
        dict(fit="6802 ID on eccentric cam", cad=15.00, part="journal / front", ring_turns="no (load turns with the cam)", coupon=[14.95, 15.00, 15.05], dfp="T17 snug", class_="line-to-line"),
        dict(fit="6802 ID on front journal (flange bearing)", cad=15.00, part="front", ring_turns="yes, light", coupon=[15.00, 15.05, 15.10, 15.15], dfp="T17", class_="line-to-line"),
        dict(fit="6 mm pin pressed in flange", cad=PIN_PRESS, part="flange", ring_turns="-", coupon=[5.8, 5.9, 6.0, 6.1, 6.2, 6.3], dfp="T18/T19", class_="press -0.10"),
        dict(fit="6 mm pin in disc hole", cad=PIN[0] + 2 * c["L"]["e"] + 2 * CYC_PIN_CLR, part="disc L", ring_turns="-", coupon=[7.70, 7.80, 7.90, 8.00], dfp="T16 moving >= 0.3 dia", class_="0.10 radial over 2e (CP5)"),
        dict(fit="6 mm pin in disc hole", cad=PIN[0] + 2 * c["S"]["e"] + 2 * CYC_PIN_CLR, part="disc S", ring_turns="-", coupon=[7.70, 7.80, 7.90, 8.00], dfp="T16", class_="0.10 radial over 2e (CP5)"),
        dict(fit="6 mm steel axle in journal core", cad=PIN_PRESS, part="journal, front", ring_turns="-", coupon=[5.8, 5.9, 6.0], dfp="T18", class_="press -0.10"),
        dict(fit="keyed front hex (journal into front)", cad="8.6 A/F in 9.0 A/F", part="journal / front", ring_turns="-", coupon=["KEY socket + male on lobe disc"], dfp="T16", class_="0.2 per flat"),
        dict(fit="disc lobes to ring lobes", cad=CYC_CLR, part="disc / ring", ring_turns="-", coupon=["5-lobe ring sector + 4-lobe disc sector"], dfp="no source (skill: bench test)", class_="0.16 equidistant"),
    ]

def j(x):
    if isinstance(x, dict): return {str(k): j(v) for k, v in x.items() if not isinstance(v, np.ndarray)}
    if isinstance(x, (list, tuple)): return [j(v) for v in x]
    if isinstance(x, (np.floating,)): return float(x)
    if isinstance(x, (np.integer,)): return int(x)
    if isinstance(x, np.bool_): return bool(x)
    return x

if __name__ == "__main__":
    t0 = time.time()
    # --cyc L : re-check only that cycloid size and merge into the existing results (belts and gears unchanged)
    only = sys.argv[sys.argv.index("--cyc") + 1] if "--cyc" in sys.argv else None
    P_JSON = os.path.join(OUT, "gearbox_results.json")
    if only:
        RES.update(json.load(open(P_JSON)))
    if "--cp6" in sys.argv:   # CP6: J2-J5 use the inline cycloid (fm_inline_check.py); only the J1 belt and the J6/gripper gears remain here
        RES["belts"] = [b for b in belts() if b["joint"] == "J1"]; print("belts", RES["belts"], flush=True)
        RES["involute"] = involute_checks(); print("inv", RES["involute"], flush=True)
        RES["gears"] = gears(); print("gears", RES["gears"], flush=True)
        RES["runtime_s"] = time.time() - t0
        json.dump(j(RES), open(P_JSON, "w"), indent=1); print("done", RES["runtime_s"]); sys.exit(0)
    T_RATED = {"L": 8.50, "S": 2.50}    # N m at the output: the stall-limited motor torque through the reducer (fm_mass table, J2 / J4)
    for sz in ((only,) if only else ("L", "S")):
        r, cad, pinh = cycloid_check(sz); print(sz, "profile", {k: r[k] for k in ("cad_vs_analytic_max", "no_undercut", "trochoid_rho_min_convex", "profile_rho_min_convex")}, flush=True)
        r["lobe_load"] = lobe_load(sz, T_RATED[sz]); print(sz, "load", r["lobe_load"], flush=True)
        r["sim"] = cycloid_sim(sz, r, cad, pinh); print(sz, "sim", r["sim"], flush=True)
        r["clash_3d_min_distance"] = cycloid_3d(sz, 12 if QUICK else 36); print(sz, "3d", r["clash_3d_min_distance"], flush=True)
        RES[f"cyc{sz}"] = r
    if only:
        for sz in ("L", "S"):
            if sz != only: RES[f"cyc{sz}"]["lobe_load"] = lobe_load(sz, T_RATED[sz])
    else:
        RES["belts"] = belts(); print("belts done", flush=True)
        RES["gt2_profile"] = gt2_profile(); print("gt2", RES["gt2_profile"], flush=True)
        RES["involute"] = involute_checks(); print("inv", RES["involute"], flush=True)
        RES["gears"] = gears(); print("gears", RES["gears"], flush=True)
    RES["fits"] = fits()
    RES["runtime_s"] = time.time() - t0
    json.dump(j(RES), open(P_JSON, "w"), indent=1)
    print("done", RES["runtime_s"])
