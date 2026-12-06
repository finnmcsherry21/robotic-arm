"""FM-6 CP6: motor-mounted inline cycloid reducer (generator).

One size for every gearbox joint: it sits straight on a NEMA17 face, round housing OD 41.0 mm (smaller than the 42.3 mm
motor square), 20:1. Parts (motor face at z = 0, output toward +z):
  ic_housing   printed, PLA: square foot that matches the motor face + round housing with 21 printed ring lobes
  ic_cam       printed, PETG: four eccentrics (0/180/180/0 deg) on the motor's 5 mm D shaft (press + D flat)
  ic_disc x4   printed, PLA, 100 % infill: cycloid discs (20 lobes), each on a 6700ZZ (10x15x4); discs 2 and 3 go on turned 45 deg
  ic_flange    printed, PETG: output flange, 8 steel 3x25 output pins pressed in; its hub runs in a greased printed bore
               (or a 6706 30x37x4 thin bearing with ic_housing_6706),
               6 M3x4 inserts on top for the next part (the six screws on top, as in the reference)
Bought: 4x 6700ZZ, 8x 3x25 dowel pins per gearbox (pins stand 1 mm proud of the flange as dowels into the next part); 4x M3x8 motor screws (owned).
Design choices (CP6 sizing, docs/verification/INLINE_GEARBOX.md): printed ring lobes, not steel rollers, because a steel roller
on a printed disc raises the contact stress (stiffer pair) and halves the lobe capacity in the Hertz model; steel only where
bending matters (output pins)."""
import math, json, os, sys
import numpy as np
import cadquery as cq
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
from fm_lib import cylz, box, ring, spline_prism, cycloid_pts, bolt_circle, poly_prism

IC = dict(
    N=21, R=16.75, rp=1.75, e=0.50, clr=0.16,          # ring lobes, eccentricity, lobe clearance (0.16 = repo 0.15 print-gap rule, as CYC_CLR)
    OD=41.0, foot=42.3, foot_t=4.0, boss=(22.35, 2.2), # housing OD < NEMA square; pilot for the 22 x 2 boss (0.175 modelled gap > repo 0.15 rule; prints ~22.25)
    mount_t=7.7, neck_r=18.8,                         # link plate (7.3 + 2x0.2 gaps) clamped on the foot by the 4 motor screws (owned M3x16: 4.1 mm into the motor); housing necks to r 18.8 there
    ndisc=4, phases=(0.0, 180.0, 180.0, 0.0), t=4.0, gap=0.3, z_disc0=4.4,   # 4 discs a-b-b-a (balanced, no rocking couple); one disc part
    cam_brg=(10.0, 15.0, 4.0), seat_cam=14.95,         # 6700ZZ, grip seat in the disc (outer ring turns with the disc)
    out_brg=(30.0, 37.0, 4.0), seat_out=37.05,         # output support zone 30 x 37 x 4 (6706 envelope)
    plain=True, bush_d=30.5,                           # CP6 cost cut: flange hub (PETG) runs in a 30.5 printed bore, greased (0.25 gap; FDM bores print ~0.1 small).
                                                       # plain=False: drop-in 6706 in a 37.05 seat (+$16.14 for 4), same flange
    pin_d=3.0, pin_len=25.0, pin_r=11.0, n_pins=8, pin_clr=0.05, pin_press=2.92,
    shaft=5.0, shaft_flat=4.5, cam_bore=5.05,
    motor_hole=31.0, m3_clr=3.4, slot_r=18.0, slot_w=6.4,
    ins=(4.0, 5.0), n_ins=6, ins_a0=30.0, ins_r=16.0,
)
IC_6706 = dict(IC, plain=False)                             # upgrade: ball-bearing output
IC_SNUG = dict(IC, clr=0.10)                                # selective fit: disc 0.06 mm fuller (use only if it turns freely in the coupon sector)
IC3 = dict(IC, ndisc=3, phases=(0.0, 120.0, 240.0))   # short variant: 3 discs at 120 deg (3 different disc parts), 4.3 mm lower, 18 % less torque
RATIO = IC["N"] - 1

def z_layout(c=IC):
    d = [(c["z_disc0"] + k * (c["t"] + c["gap"]), c["z_disc0"] + k * (c["t"] + c["gap"]) + c["t"]) for k in range(c["ndisc"])]
    z_brg0 = d[-1][1] + 0.5                       # 6706 seat starts above the stack
    z_brg1 = z_brg0 + c["out_brg"][2]
    return dict(discs=d, brg=(z_brg0, z_brg1), housing_top=z_brg1, flange=(z_brg0 + 0.2, z_brg1 + GAP_TOP + 6.5))
GAP_TOP = 0.25     # flange plate to housing top (repo rule >= 0.15 between printed parts)

def housing(c=IC):
    L = z_layout(c); zt = L["housing_top"]; s = c["foot"] / 2
    foot = box(-s, s, -s, s, 0, c["foot_t"]).edges("|Z").chamfer(3.0)
    zn = c["foot_t"] + c["mount_t"]
    cone = cq.Solid.makeCone(c["neck_r"], c["OD"] / 2, c["OD"] / 2 - c["neck_r"], cq.Vector(0, 0, zn), cq.Vector(0, 0, 1))
    h = foot.union(cylz(c["neck_r"], 0, zn + 0.01)).union(cq.Workplane("XY").add(cone))      # 45 deg step from the neck: no overhang
    h = h.union(cylz(c["OD"] / 2, zn + c["OD"] / 2 - c["neck_r"] - 0.01, zt))
    h = h.cut(cylz(c["boss"][0] / 2, -0.1, c["boss"][1]))                       # motor pilot
    h = h.cut(cylz(6.2, -0.1, c["foot_t"] + 0.1))                               # cam passes the floor
    h = h.cut(cylz(c["R"], c["foot_t"], L["brg"][0] + 0.01))                    # lobe chamber
    for k in range(c["N"]):
        a = 2 * math.pi * k / c["N"]
        h = h.union(cylz(c["rp"], c["foot_t"], L["brg"][0], c["R"] * math.cos(a), c["R"] * math.sin(a)))
    h = h.cut(cylz((c["bush_d"] if c["plain"] else c["seat_out"]) / 2, L["brg"][0], zt + 0.1))   # plain bore or 6706 seat
    p = c["motor_hole"] / 2
    for (x, y) in ((p, p), (-p, p), (-p, -p), (p, -p)):
        h = h.cut(cylz(c["m3_clr"] / 2, -0.1, c["foot_t"] + 0.1, x, y))
        a = math.degrees(math.atan2(y, x))                                      # flat-bottomed slot for the M3x16 head + driver: plane at r 18.0
        h = h.cut(box(c["slot_r"], 32.0, -c["slot_w"] / 2, c["slot_w"] / 2, zn, zt + 0.1).rotate((0, 0, 0), (0, 0, 1), a))
        # (a round scallop left a 0.3 mm skin over the 6706 seat; the flat slot opens a clean 6.4 mm window there instead, 78 % of the race still seated)
    return h

def disc_phase(i, c=IC):
    """Disc i rides on the cam lobe at 360 i / ndisc deg. All discs turn together with the output pins, so disc i's lobes are
    turned -phase / (N - 1) against its pin holes (otherwise discs 2 and 3 clash with the ring: CP6 kinematic check)."""
    return -c["phases"][i] / (c["N"] - 1)

def disc(i=0, c=IC):
    pts = cycloid_pts(c["R"], c["rp"] + c["clr"], c["e"], n=c["N"], samples=2100)
    a = math.radians(disc_phase(i, c)); ca, sa = math.cos(a), math.sin(a)
    pts = [(x * ca - y * sa, x * sa + y * ca) for (x, y) in pts]
    d = spline_prism(pts, 0, c["t"], nseg=4 * (c["N"] - 1))
    d = d.cut(cylz(c["seat_cam"] / 2, -1, c["t"] + 1))
    hd = c["pin_d"] + 2 * c["e"] + 2 * c["pin_clr"]
    for (x, y) in bolt_circle(c["pin_r"], c["n_pins"], 0):
        d = d.cut(cylz(hd / 2, -1, c["t"] + 1, x, y))
    return d

def cam(c=IC):
    L = z_layout(c); z0 = L["discs"][0][0] - 0.1; r_ecc = c["cam_brg"][0] / 2
    k = None
    for i, (a0, a1) in enumerate(L["discs"]):
        ang = math.radians(c["phases"][i])
        lo = a0 - (0.1 if i == 0 else c["gap"] / 2); hi = a1 + (c["gap"] / 2 if i < c["ndisc"] - 1 else 0.0)
        part = cylz(r_ecc, lo, hi, c["e"] * math.cos(ang), c["e"] * math.sin(ang))
        k = part if k is None else k.union(part)
    k = k.cut(cylz(c["cam_bore"] / 2, z0 - 1, L["discs"][-1][1] + 1))
    fl = c["shaft_flat"] - c["shaft"] / 2                                       # D flat 0.5 mm deep (4.5 across)
    zf = 10.0                                                                   # the motor shafts' flat starts at ~8 (17HS16) / ~9 (17HS13) above the face
    k = k.union(box(fl, c["cam_bore"] / 2 + 0.01, -3, 3, zf, L["discs"][-1][1]).intersect(cylz(c["cam_bore"] / 2 + 0.01, zf, L["discs"][-1][1])))
    return k

def flange(c=IC):
    L = z_layout(c); zb0, zb1 = L["brg"]; zf1 = L["flange"][1]
    f = cylz(c["out_brg"][0] / 2, zb0 + 0.2, zb1)                                # hub in the 6706 bore (0.2 above the ring lobes' ends)
    step_r = c["out_brg"][0] / 2 if c["plain"] else 16.0                        # 6706 option: step on the inner race; plain bore: none
    f = f.union(cylz(step_r, zb1, zb1 + GAP_TOP)).union(cylz(c["OD"] / 2 - 0.75, zb1 + GAP_TOP, zf1))   # (+ plate)
    f = f.cut(cylz(3.5, zb0 - 1, zf1 + 1))                                       # motor shaft tip clearance
    for (x, y) in bolt_circle(c["pin_r"], c["n_pins"], 0):
        f = f.cut(cylz(c["pin_press"] / 2, zb0 - 1, zf1 + 1, x, y))
    for (x, y) in bolt_circle(c["ins_r"], c["n_ins"], c["ins_a0"]):
        f = f.cut(cylz(c["ins"][0] / 2, zf1 - c["ins"][1], zf1 + 1, x, y))
    return f

def bearing(idd, od, w, z0): return ring(od / 2, idd / 2, z0, z0 + w)

def assembly(theta_deg=0.0, c=IC):
    """Parts placed for input (cam) angle theta: disc i is shifted by e at theta + 120 i and turned by -theta/(N-1)."""
    L = z_layout(c); th = math.radians(theta_deg); out = {}
    out["ic_housing"] = housing(c)
    out["ic_cam"] = cam(c).rotate((0, 0, 0), (0, 0, 1), theta_deg)
    rot_out = -theta_deg / RATIO
    for i, (a0, a1) in enumerate(L["discs"]):
        ang = th + math.radians(c["phases"][i])
        cx, cy = c["e"] * math.cos(ang), c["e"] * math.sin(ang)
        out[f"ic_disc_{i}"] = disc(i, c).rotate((0, 0, 0), (0, 0, 1), rot_out).translate((cx, cy, a0))
        out[f"Bearing_6700_{i}"] = bearing(*c["cam_brg"], a0).translate((cx, cy, 0))
    out["ic_flange"] = flange(c).rotate((0, 0, 0), (0, 0, 1), rot_out)
    if not c["plain"]:
        out["Bearing_6706"] = bearing(*c["out_brg"], L["brg"][0])
    for k, (x, y) in enumerate(bolt_circle(c["pin_r"], c["n_pins"], 0)):
        p = cylz(c["pin_d"] / 2, c["foot_t"] + 0.25, c["foot_t"] + 0.25 + c["pin_len"], x, y)   # 3x25: 1 mm proud of the flange = dowels into the next part
        out[f"Pin_3x25_{k}"] = p.rotate((0, 0, 0), (0, 0, 1), rot_out)
    return out

def coupon(c=IC):
    """Print-first fit coupon (PLA, 4 mm, ~12 g). Left to right: 6700 grip seat (disc), motor-boss pilot (housing foot),
    3 mm pin press holes 2.88 / 2.92 / 2.96 (flange), disc pin hole 4.10, D-shaft bores 5.00 / 5.05 / 5.10 (cam, print the cam
    in PETG to be exact), and a 5-lobe ring sector to try a printed disc against. The 6706 seat is checked on the housing itself."""
    p = box(-34, 34, -15, 16.5, 0, 4.0).edges("|Z").fillet(2.0)
    p = p.cut(cylz(c["seat_cam"] / 2, -1, 5, -24, 0))
    p = p.cut(cylz(c["boss"][0] / 2, -1, 5, 0, 0))
    for k, d in enumerate((2.88, 2.92, 2.96)):
        p = p.cut(cylz(d / 2, -1, 5, 16 + 6 * (k % 2), -9 + 6 * k))
    p = p.cut(cylz((c["pin_d"] + 2 * c["e"] + 2 * c["pin_clr"]) / 2, -1, 5, 28, 8))
    for k, d in enumerate((5.00, 5.05, 5.10)):
        x, y = (-29.5, -23, -16.5)[k], 11.5
        fl = c["shaft_flat"] - c["shaft"] / 2
        h = cylz(d / 2, -1, 5, x, y).cut(box(x + fl, x + 3, y - 3, y + 3, -2, 6))
        p = p.cut(h)
    seg = ring(c["R"] + 3.0, c["R"], 0, 4.0)
    for k in range(-2, 3):
        a = -math.pi / 2 + 2 * math.pi * k / c["N"]
        seg = seg.union(cylz(c["rp"], 0, 4.0, c["R"] * math.cos(a), c["R"] * math.sin(a)))
    wedge = poly_prism([(0, 0), (30 * math.sin(math.radians(42)), -30 * math.cos(math.radians(42))),
                        (-30 * math.sin(math.radians(42)), -30 * math.cos(math.radians(42)))], -1, 5)
    seg = seg.intersect(wedge).translate((0, -5.0, 0))                          # 5 lobes, radial ends (no slivers)
    for sx in (-1, 1):
        seg = seg.union(box(sx * 11.0 - 1.25, sx * 11.0 + 1.25, -18.0, -14.99, 0, 4.0) if sx > 0 else box(-12.25, -9.75, -18.0, -14.99, 0, 4.0))
    return p.union(seg)

def actuator(model="17HS16-2004S", theta_deg=0.0, c=IC):
    """Motor + gearbox, motor face 0.2 mm under the housing foot (modelled gap at bolted faces)."""
    from fm_lib import nema17
    out = assembly(theta_deg, c)
    out[f"Motor_{model}"] = nema17(model).rotate((0, 0, 0), (0, 0, 1), theta_deg).translate((0, 0, -0.2))
    out["ic_cam"] = out["ic_cam"]
    return out

def export_actuator(path, model="17HS16-2004S"):
    a = cq.Assembly(name=f"FM_inline_actuator_{model}")
    col = {"ic_housing": (0.95, 0.45, 0.1), "ic_flange": (0.95, 0.45, 0.1)}
    for n, s in actuator(model).items():
        a.add(s, name=n, color=cq.Color(*col.get(n, (0.25, 0.25, 0.27))))
    a.save(path, exportType="STEP")

# disc b (cam at 180 deg) is disc a turned 45 deg: lobes move 45 = 2.5 lobes = -9 deg mod 18, the 8 pin holes land on themselves.
PARTS = {"ic_housing": housing, "ic_cam": cam, "ic_disc": lambda: disc(0), "ic_flange": flange, "ic_coupon": coupon,
         "ic_housing_6706": lambda: housing(IC_6706), "ic_disc_snug": lambda: disc(0, IC_SNUG)}

if __name__ == "__main__":
    import fm_build as B
    B.set_ap242()
    out = os.path.join(HERE, "..", "step", "inline"); os.makedirs(out, exist_ok=True)
    for n, f in PARTS.items():
        s = f(); v = s.val().Volume(); bb = s.val().BoundingBox()
        a = cq.Assembly(name="FM_" + n); a.add(s, name=n); a.save(os.path.join(out, f"FM_{n}.step"), exportType="STEP")   # product name = part name
        print(n, "vol %.0f mm3" % v, "bbox %.1f x %.1f x %.1f" % (bb.xlen, bb.ylen, bb.zlen), "valid", s.val().isValid())
    export_actuator(os.path.join(out, "FM_inline_actuator_17HS16.step"))
    print(json.dumps(z_layout()))
