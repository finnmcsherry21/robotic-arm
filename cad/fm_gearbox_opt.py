"""FM-6 CP5 cycloid reducer analysis and design sweep (no CAD needed: analytic profile + contact mechanics).

For a design (R ring-lobe pitch radius, rp lobe radius, e eccentricity, N ring lobes, clr equidistant clearance, t disc thickness,
pin_r output-pin circle, pin clearance) and an output torque it computes:
  - lost motion (rigid): rotation from contact on one side to contact on the other, lobes and output pins separately;
  - elastic load share with the real clearance: lobe and pin contact forces from line-contact Hertz compliance
    (Johnson, Contact Mechanics eq. 5.36), number of lobes touching, peak contact stress, torsional stiffness;
  - friction losses: lobe sliding (fixed printed lobes: slip speed = omega_out x distance from the pitch point),
    output-pin sliding (slip = e x N x omega_out), ball-bearing + 2RS seal drag at input speed; efficiency;
  - printability: smallest convex radius of the disc profile (lobe tip), lambda.
    python fm_gearbox_opt.py  -> ../docs/verification/gearbox/cp5_gearbox_opt.json
"""
import json, math, os, sys
import numpy as np
from scipy.spatial import cKDTree
from scipy.optimize import brentq

HERE = os.path.dirname(os.path.abspath(__file__)); REL = os.path.dirname(HERE)
E_PLA, NU_PLA = 2750.0, 0.33          # MPa (Bambu PLA Basic bending modulus XY)
E_ST, NU_ST = 200000.0, 0.29
MU = {   # friction coefficients, ASSUMED (no measured values for these exact pairs; bench-test with the gearbox coupon)
    "dry":    dict(pla_pla=0.30, steel_pla=0.25),
    "grease": dict(pla_pla=0.12, steel_pla=0.10),
}
MU_BALL = 0.0015            # deep-groove ball bearing (SKF simplified constant friction coefficient, radial load)
M_SEAL_2RS = 0.0025         # N m per 6802-2RS at low speed, ASSUMED (contact-seal drag of small sealed bearings, ~1-4 N mm)

def cyc_profile(R, d, e, N, M=200000):
    t = np.linspace(0, 2 * np.pi, M, endpoint=False)
    psi = np.arctan2(np.sin((1 - N) * t), R / (e * N) - np.cos((1 - N) * t))
    x = R * np.cos(t) - d * np.cos(t + psi) - e * np.cos(N * t)
    y = -R * np.sin(t) + d * np.sin(t + psi) + e * np.sin(N * t)
    return np.c_[x, y]

def curvature(p):
    d1 = (np.roll(p, -1, 0) - np.roll(p, 1, 0)) / 2; d2 = np.roll(p, -1, 0) - 2 * p + np.roll(p, 1, 0)
    return (d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]) / np.hypot(d1[:, 0], d1[:, 1]) ** 3

def estar(E1, n1, E2, n2): return 1 / ((1 - n1 ** 2) / E1 + (1 - n2 ** 2) / E2)

def line_delta(F, L, R1, R2, E1, n1, E2, n2):
    """Approach of two cylinders (length L) under F (Johnson 5.36 style); R2 < 0 for a concave surface."""
    if F <= 0: return 0.0
    Re = 1 / (1 / R1 + 1 / R2); Es = estar(E1, n1, E2, n2)
    b = math.sqrt(4 * F * Re / (math.pi * L * Es))
    a1 = (1 - n1 ** 2) / E1 * (math.log(4 * abs(R1) / b) - 0.5)
    a2 = (1 - n2 ** 2) / E2 * (math.log(4 * abs(R2) / b) - 0.5)
    return 2 * F / (math.pi * L) * (a1 + a2)

def line_force(delta, L, R1, R2, E1, n1, E2, n2):
    if delta <= 0: return 0.0
    hi = 1.0
    while line_delta(hi, L, R1, R2, E1, n1, E2, n2) < delta: hi *= 2
    return brentq(lambda F: line_delta(F, L, R1, R2, E1, n1, E2, n2) - delta, 0.0, hi, xtol=1e-10)

def hertz_p0(F, L, R1, R2, E1, n1, E2, n2):
    Re = 1 / (1 / R1 + 1 / R2); return math.sqrt(F * estar(E1, n1, E2, n2) / (math.pi * L * Re))

class Design:
    def __init__(self, R, rp, e, N=26, clr=0.16, t=6.0, ndisc=1, pin_r=18.2, pin_d=6.0, pin_clr=0.16, n_pins=4,
                 pin_span=None, name="", mod=None):
        self.__dict__.update(dict(R=R, rp=rp, e=e, N=N, clr=clr, t=t, ndisc=ndisc, pin_r=pin_r, pin_d=pin_d, pin_clr=pin_clr,
                                  n_pins=n_pins, name=name, mod=mod or {}))
        dR = self.mod.get("dR", 0.0); drp = self.mod.get("drp", clr)      # profile generated with (R + dR, rp + drp)
        self.prof = cyc_profile(R + dR, rp + drp, e, N)
        area = 0.5 * np.sum(self.prof[:, 0] * np.roll(self.prof[:, 1], -1) - np.roll(self.prof[:, 0], -1) * self.prof[:, 1])
        self.kp = curvature(self.prof) * np.sign(area)
        self.tree = cKDTree(self.prof)
        self.lam = e * N / R
        self.tip_r = float(1 / self.kp[self.kp > 0].max())
        self.root_r = float(1 / -self.kp[self.kp < 0].min()) if (self.kp < 0).any() else float("inf")
        self.hole_d = pin_d + 2 * e + 2 * pin_clr
        self.pin_span = pin_span or (6.5 + t / 2 if ndisc == 1 else 6.5 + t + 0.5)   # flange face to the far disc mid-plane (mm), lever of the pin load

    # ------------------------------------------------ lobe geometry at an input angle (ring frame -> disc frame)
    def lobes(self, th):
        R, e, N = self.R, self.e, self.N
        C = e * np.array([math.cos(th), math.sin(th)])
        thd = -th / (N - 1)                                   # disc rotation (ring fixed): output = -input/(N-1)
        P = e * N * np.array([math.cos(th), math.sin(th)])     # pitch point
        psi = 2 * np.pi * np.arange(N) / N
        pins = R * np.c_[np.cos(psi), np.sin(psi)]
        u = P - pins; u /= np.linalg.norm(u, axis=1)[:, None]
        arm = (pins - C)[:, 0] * u[:, 1] - (pins - C)[:, 1] * u[:, 0]
        # disc frame: rotate (pin - C) by -thd
        c, s = math.cos(-thd), math.sin(-thd)
        pd = (pins - C) @ np.array([[c, -s], [s, c]]).T
        dist, idx = self.tree.query(pd)
        gap = dist - self.rp                                  # normal gap from pin surface to the disc profile
        rho = 1 / self.kp[idx]                                # + convex, - concave (disc profile radius at the contact)
        contact = pins + self.rp * u
        dP = np.linalg.norm(contact - P, axis=1)
        return dict(arm=arm, gap=gap, rho=rho, dP=dP)

    def lost_motion(self, nth=64):
        """Rigid lost motion (arcmin, total = both directions) of lobes and output pins, mean over input angle."""
        lob = []
        for th in np.linspace(0, 2 * np.pi / self.N, nth, endpoint=False):
            g = self.lobes(th)
            ap = g["arm"] > 1e-6; an = g["arm"] < -1e-6
            lob.append(np.min(g["gap"][ap] / g["arm"][ap]) + np.min(g["gap"][an] / -g["arm"][an]))
        pin = []
        for th in np.linspace(0, 2 * np.pi, 180, endpoint=False):
            pin.append(self._pin_free(th, +1) + self._pin_free(th, -1))
        k = 180 * 60 / math.pi
        return dict(lobes=float(np.mean(lob) * k), pins=float(np.mean(pin) * k), lobes_max=float(np.max(lob) * k), pins_max=float(np.max(pin) * k))

    def _pin_geom(self, th, a):
        """pin-hole distances at disc rotation a (rad) relative to the output, eccentric direction th (output frame)."""
        beta = math.pi / 4 + 2 * math.pi * np.arange(self.n_pins) / self.n_pins
        pins = self.pin_r * np.c_[np.cos(beta), np.sin(beta)]
        n = np.array([math.cos(th), math.sin(th)])
        c, s = math.cos(a), math.sin(a)
        holes = pins @ np.array([[c, -s], [s, c]]).T + self.e * n
        d = np.linalg.norm(holes - pins, axis=1)
        return d, pins, holes

    def _pin_free(self, th, sgn):
        rh = self.hole_d / 2; rpn = self.pin_d / 2
        f = lambda a: np.min(rh - rpn - self._pin_geom(th, sgn * a)[0])
        return brentq(f, 0, 0.2)

    # ------------------------------------------------ elastic load share at output torque T (N m) on one disc
    def lobe_share(self, Td_Nm, th):
        g = self.lobes(th); T = Td_Nm * 1000
        m = g["arm"] > 1e-6
        arm, gap, rho, dP = g["arm"][m], g["gap"][m], g["rho"][m], g["dP"][m]
        R2 = np.where(np.abs(rho) > 200, 200 * np.sign(rho), rho)
        def forces(a):
            dl = a * arm - gap
            return np.array([line_force(x, self.t, self.rp, r2, E_PLA, NU_PLA, E_PLA, NU_PLA) if x > 0 else 0.0 for x, r2 in zip(dl, R2)])
        a0 = np.min(gap / arm)
        f = lambda a: np.sum(forces(a) * arm) - T
        hi = a0 + 1e-4
        while f(hi) < 0: hi = a0 + (hi - a0) * 2
        a = brentq(f, a0, hi, xtol=1e-12)
        F = forces(a)
        p0 = np.array([hertz_p0(Fi, self.t, self.rp, r2, E_PLA, NU_PLA, E_PLA, NU_PLA) if Fi > 0 else 0 for Fi, r2 in zip(F, R2)])
        return dict(a=a - a0, F=F, p0=p0, ncontact=int((F > 1e-6).sum()), sumFd=float(np.sum(F * dP)), Fmax=float(F.max()), p0max=float(p0.max()))

    def pin_share(self, Td_Nm, th):
        """output pins: steel pin (bending lever pin_span, cantilever from the flange) in a PLA hole (conformal Hertz)."""
        T = Td_Nm * 1000; rh = self.hole_d / 2; rpn = self.pin_d / 2
        I = math.pi * self.pin_d ** 4 / 64; k_b = 3 * E_ST * I / self.pin_span ** 3
        beta = math.pi / 4 + 2 * math.pi * np.arange(self.n_pins) / self.n_pins
        pins = self.pin_r * np.c_[np.cos(beta), np.sin(beta)]
        def state(a):
            d, _, holes = self._pin_geom(th, a)
            pen = d - (rh - rpn)                      # >0 = interference (approach)
            F = np.zeros(len(d)); M = 0.0
            for k in range(len(d)):
                if pen[k] > 0:
                    # series: pin bending + contact approach
                    fc = brentq(lambda F_: F_ / k_b + line_delta(F_, self.t, rpn, -rh, E_ST, NU_ST, E_PLA, NU_PLA) - pen[k], 0, 1e5)
                    F[k] = fc
                    dirv = (holes[k] - pins[k]) / d[k]
                    M += (pins[k][0] * dirv[1] - pins[k][1] * dirv[0]) * fc * -1
            return F, M
        a0 = self._pin_free(th, +1)
        # sign: positive a rotates the disc; torque from pins resists
        f = lambda a: abs(state(a)[1]) - T
        hi = a0 + 1e-4
        while f(hi) < 0: hi = a0 + (hi - a0) * 2
        a = brentq(f, a0, hi, xtol=1e-12)
        F, _ = state(a)
        p0 = [hertz_p0(Fi, self.t, rpn, -rh, E_ST, NU_ST, E_PLA, NU_PLA) for Fi in F if Fi > 0]
        sb = max(F) * self.pin_span * (self.pin_d / 2) / I        # pin bending stress at the flange face (MPa)
        return dict(a=a - a0, F=F, sumF=float(F.sum()), Fmax=float(F.max()), p0max=float(max(p0)), pin_bend_MPa=float(sb), ncontact=int((F > 0).sum()))

    # ------------------------------------------------ everything at one torque
    def evaluate(self, T_out_Nm, lub="grease", nth=12, share=1.2):
        Td = T_out_Nm / self.ndisc * (share if self.ndisc == 2 else 1.0)
        Tn = T_out_Nm / self.ndisc
        mu = MU[lub]
        L, Pn = [], []
        for th in np.linspace(0, 2 * np.pi / self.N, nth, endpoint=False):
            L.append(self.lobe_share(Td, th))
        for th in np.linspace(0, math.pi / 2, nth, endpoint=False):
            Pn.append(self.pin_share(Td, th))
        # friction at the nominal (equal) share
        Ln = [self.lobe_share(Tn, th) for th in np.linspace(0, 2 * np.pi / self.N, 6, endpoint=False)]
        Pn_n = [self.pin_share(Tn, th) for th in np.linspace(0, math.pi / 2, 6, endpoint=False)]
        f_lobe = mu["pla_pla"] * np.mean([x["sumFd"] for x in Ln]) / (Tn * 1000)
        f_pin = mu["steel_pla"] * np.mean([x["sumF"] for x in Pn_n]) * self.N * self.e / (Tn * 1000)
        # bearings: per disc, the cam bearing carries the lobe-force resultant (~ the vector sum); input + flange bearings
        Fres = 4 * Tn * 1000 / (math.pi * self.e * (self.N - 1)) / 1.0     # Blanche-Yang resultant estimate (N)
        M_b = self.ndisc * (0.5 * MU_BALL * Fres * 15.0 / 1000 + M_SEAL_2RS) + M_SEAL_2RS   # cam bearings + input bearing (N m), input speed
        f_brg = (self.N - 1) * M_b / T_out_Nm + M_SEAL_2RS * 1.0 / T_out_Nm               # flange bearing turns at output speed
        eta = 1 / (1 + f_lobe + f_pin + f_brg)
        kt_lobe = Td / np.mean([x["a"] for x in L]) if np.mean([x["a"] for x in L]) > 0 else float("inf")
        lm = self.lost_motion()
        k = 180 * 60 / math.pi
        a_l = np.mean([x["a"] for x in L]); a_p = np.mean([x["a"] for x in Pn])
        return dict(name=self.name, R=self.R, rp=self.rp, e=self.e, N=self.N, clr=self.clr, t=self.t, ndisc=self.ndisc, pin_r=self.pin_r,
                    lam=self.lam, tip_r=self.tip_r, hole_d=self.hole_d, T_out=T_out_Nm, T_disc_design=Td,
                    lost_motion_arcmin=lm, lost_motion_total_arcmin=lm["lobes"] + lm["pins"],
                    lobe_contacts=float(np.mean([x["ncontact"] for x in L])), lobe_F_max=float(max(x["Fmax"] for x in L)),
                    lobe_hertz_max=float(max(x["p0max"] for x in L)), pin_F_max=float(max(x["Fmax"] for x in Pn)),
                    pin_hertz_max=float(max(x["p0max"] for x in Pn)), pin_bend_MPa=float(max(x["pin_bend_MPa"] for x in Pn)),
                    pin_contacts=float(np.mean([x["ncontact"] for x in Pn])),
                    windup_arcmin=float((a_l + a_p) * k), stiffness_Nm_per_arcmin=float(Td / ((a_l + a_p) * k)) * (self.ndisc if self.ndisc == 2 else 1),
                    f_lobe=float(f_lobe), f_pin=float(f_pin), f_brg=float(f_brg), eta=float(eta), lub=lub)

CUR = {"L": dict(R=28.0, rp=2.25, e=0.80, ndisc=2, pin_r=18.2), "S": dict(R=26.0, rp=2.0, e=0.75, ndisc=1, pin_r=17.6)}

if __name__ == "__main__":
    for sz, T in (("L", 8.5), ("S", 2.5)):
        d = Design(**CUR[sz], name=sz)
        for lub in ("grease", "dry"):
            r = d.evaluate(T, lub, nth=6)
            print(json.dumps({k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()}))
