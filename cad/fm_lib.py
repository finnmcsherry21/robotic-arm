"""Geometry helpers, purchased-part stand-ins and the shared cycloid / pulley / gear parts."""
import math
import cadquery as cq
from fm_params import *

V = cq.Vector

def W(shape):
    return cq.Workplane("XY").add(shape)

def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))

def cyl(r, p0, d, h):
    """Cylinder of radius r starting at point p0 along unit direction d, length h."""
    return W(cq.Solid.makeCylinder(r, h, V(*p0), V(*d)))

def cylz(r, z0, z1, x=0.0, y=0.0):
    return cyl(r, (x, y, z0), (0, 0, 1), z1 - z0)

def cyly(r, y0, y1, x=0.0, z=0.0):
    return cyl(r, (x, y0, z), (0, 1, 0), y1 - y0)

def cylx(r, x0, x1, y=0.0, z=0.0):
    return cyl(r, (x0, y, z), (1, 0, 0), x1 - x0)

def ring(ro, ri, z0, z1):
    return cylz(ro, z0, z1).cut(cylz(ri, z0 - 1, z1 + 1))

def poly_prism(pts, z0, z1):
    return cq.Workplane("XY").workplane(offset=z0).polyline(pts).close().extrude(z1 - z0)

def spline_prism(pts, z0, z1, nseg=24):
    """Closed outline as nseg B-spline segments (one smooth face per lobe/tooth: small STEP files,
    and OCC volume/mass properties stay exact, which a single periodic spline does not)."""
    n = len(pts); edges = []
    for k in range(nseg):
        i0, i1 = k * n // nseg, (k + 1) * n // nseg
        seg = [pts[i % n] for i in range(i0, i1 + 1)]
        edges.append(cq.Edge.makeSpline([cq.Vector(x, y, z0) for x, y in seg]))
    f = cq.Face.makeFromWires(cq.Wire.assembleEdges(edges))
    return cq.Workplane("XY").add(cq.Solid.extrudeLinear(f, cq.Vector(0, 0, z1 - z0)))

def _frame(axis, up):
    """Rotation whose columns are (u, v, w): w = hole axis, v = 'up as printed' projected normal to the axis."""
    import numpy as np
    w = np.array(axis, float); w /= np.linalg.norm(w)
    v = np.array(up, float); v = v - w * v.dot(w); v /= np.linalg.norm(v)
    u = np.cross(v, w)
    return u, v, w

def teardrop(r, p0, axis, length, up, flat=False):
    """Sideways hole with a 90 deg teardrop tip pointing 'up as printed' (DFP T4).
    flat=True cuts the tip off level with the top of the circle (flat-top teardrop, bridge 0.83*r; e.g. 6.7 mm for dia 16.2)."""
    import numpy as np
    u, v, w = _frame(axis, up)
    tip = r * math.sqrt(2.0)
    a0 = math.radians(45); n = 24
    # circle from 45 deg past 'up' around the bottom to 135 deg, then the two tangent lines to the tip
    pts2 = []
    for i in range(n + 1):
        a = math.radians(-225) + (math.radians(270) * i / n)        # -225 .. 45 (measured from +u toward +v)
        pts2.append((r * math.cos(a), r * math.sin(a)))
    if flat:
        h = r                                                               # flat at the top of the circle: bridge = 0.83 * r
        xh = tip - h                                                        # half-width of the flat
        pts2 += [(xh, h), (-xh, h)]
    else:
        pts2.append((0.0, tip))
    pts3 = [tuple(np.array(p0) + x * u + y * v) for x, y in pts2]
    wire = cq.Wire.makePolygon([cq.Vector(*q) for q in pts3], close=True)
    face = cq.Face.makeFromWires(wire)
    return W(cq.Solid.extrudeLinear(face, cq.Vector(*(w * length))))

def magnet_pocket(p0, axis, depth, ribs=3):
    """AS5600 magnet pocket: bore 5.3 with 3 crush ribs 0.15 mm proud (DFP T18 / J59); glue as well."""
    import numpy as np
    u, v, w = _frame(axis, (0, 0, 1) if abs(axis[2]) < 0.9 else (1, 0, 0))
    hole = cyl(2.65, p0, tuple(w), depth)
    for k in range(ribs):
        a = 2 * math.pi * k / ribs
        c = np.array(p0) + (2.65 + 0.35) * (math.cos(a) * u + math.sin(a) * v)    # rib = r0.5 cylinder, tip 0.15 proud
        hole = hole.cut(cyl(0.5, tuple(c), tuple(w), depth))
    return hole

def holes_z(part, pts, d, z0, z1):
    for (x, y) in pts:
        part = part.cut(cylz(d / 2, z0, z1, x, y))
    return part

def bolt_circle(r, n, a0=0.0):
    return [(r * math.cos(math.radians(a0 + 360 * k / n)), r * math.sin(math.radians(a0 + 360 * k / n))) for k in range(n)]

def fm_text(z, size, height, x=0.0, y=0.0):
    return cq.Workplane("XY").workplane(offset=z).center(x, y).text("FM", size, height, kind="bold", halign="center", valign="center")

# ---------------------------------------------------------------- 2-D profiles
def cycloid_pts(R, rp, e, n=CYC_N, samples=1500):
    pts = []
    for i in range(samples):
        t = 2 * math.pi * i / samples
        psi = math.atan2(math.sin((1 - n) * t), (R / (e * n)) - math.cos((1 - n) * t))
        x = R * math.cos(t) - rp * math.cos(t + psi) - e * math.cos(n * t)
        y = -R * math.sin(t) + rp * math.sin(t + psi) + e * math.sin(n * t)
        pts.append((x, y))
    return pts

# GT2 2 mm groove (droftarts Parametric Pulley, from Gates PowerGrip GT2 data): x across the groove, y into the pulley
# from the chord where the groove meets the OD. Groove width at the OD 1.494 mm, depth 0.764 mm below that chord.
GT2_GROOVE = [(0.747183, 0), (0.647876, 0.037218), (0.598311, 0.130528), (0.578556, 0.238423), (0.547158, 0.343077),
              (0.504649, 0.443762), (0.451556, 0.53975), (0.358229, 0.636924), (0.2484, 0.707276), (0.127259, 0.750044),
              (0, 0.76447), (-0.127259, 0.750044), (-0.2484, 0.707276), (-0.358229, 0.636924), (-0.451556, 0.53975),
              (-0.504797, 0.443762), (-0.547291, 0.343077), (-0.578605, 0.238423), (-0.598311, 0.130528),
              (-0.648009, 0.037218), (-0.747183, 0)]
GT2_PLD = 0.254                     # pitch line differential: OD = PD - 2 * 0.254

def gt2_groove_xy(z, k, extra_w=0.0):
    """Groove k of a z-tooth pulley as (x, y) points, centred on angle 2 pi k / z (extra_w widens it for coupons)."""
    ro = gt2_pd(z) / 2 - GT2_PLD
    hw = GT2_GROOVE[0][0]; sw = (hw + extra_w / 2) / hw
    d0 = math.sqrt(ro * ro - (hw * sw) ** 2)
    c = 2 * math.pi * k / z; u = (math.cos(c), math.sin(c)); t = (-math.sin(c), math.cos(c))
    return [((d0 - y) * u[0] + x * sw * t[0], (d0 - y) * u[1] + x * sw * t[1]) for x, y in reversed(GT2_GROOVE)]

def gt2_face(z, z0, extra_w=0.0):
    """Exact pulley outline: OD arcs between the teeth, one spline through the reference points per groove."""
    ro = gt2_pd(z) / 2 - GT2_PLD; edges = []
    for k in range(z):
        g = gt2_groove_xy(z, k, extra_w); g2 = gt2_groove_xy(z, k + 1, extra_w)
        edges.append(cq.Edge.makeSpline([cq.Vector(x, y, z0) for x, y in g]))
        am = 2 * math.pi * (k + 0.5) / z
        edges.append(cq.Edge.makeThreePointArc(cq.Vector(*g[-1], z0), cq.Vector(ro * math.cos(am), ro * math.sin(am), z0), cq.Vector(*g2[0], z0)))
    return cq.Face.makeFromWires(cq.Wire.assembleEdges(edges))

def gt2_prism(z, z0, z1, extra_w=0.0):
    return cq.Workplane("XY").add(cq.Solid.extrudeLinear(gt2_face(z, z0, extra_w), cq.Vector(0, 0, z1 - z0)))

def inv(a):
    return math.tan(a) - a

def gear_geom(z, m=1.0, alpha=20.0):
    rp = m * z / 2
    return dict(rp=rp, ra=rp + m, rf=rp - 1.25 * m, rb=rp * math.cos(math.radians(alpha)),
                t_half=math.pi / (2 * z) + inv(math.radians(alpha)))   # half tooth angle on the base-circle involute origin

def involute_flank(z, m=1.0, samples=24):
    """(r, polar half-angle) along one flank from max(rb, rf) to ra; the half-angle is measured from the tooth centre."""
    g = gear_geom(z, m); r0 = max(g["rb"], g["rf"]); out = []
    for i in range(samples + 1):
        r = r0 + (g["ra"] - r0) * i / samples
        out.append((r, g["t_half"] - inv(math.acos(min(g["rb"] / r, 1.0)))))
    return out

def gear_face(z, m=1.0, z0=0.0, samples=24):
    """Exact 20 deg involute spur outline (zero-backlash tooth; backlash comes from centre distance): per tooth a radial
    line from the root circle to the base circle where rb > rf, the involute (spline through 25 exact points), a tip arc,
    the other involute and line, then a root arc to the next tooth."""
    g = gear_geom(z, m); fl = involute_flank(z, m, samples); edges = []
    P = lambda r, a: cq.Vector(r * math.cos(a), r * math.sin(a), z0)
    pitch = 2 * math.pi / z
    for k in range(z):
        c = k * pitch
        L = [P(r, c - a) for r, a in fl]; Rr = [P(r, c + a) for r, a in reversed(fl)]
        a_root = fl[0][1]
        if fl[0][0] > g["rf"] + 1e-6:
            edges.append(cq.Edge.makeLine(P(g["rf"], c - a_root), L[0]))
        edges.append(cq.Edge.makeSpline(L))
        edges.append(cq.Edge.makeThreePointArc(L[-1], P(g["ra"], c), Rr[0]))
        edges.append(cq.Edge.makeSpline(Rr))
        if fl[0][0] > g["rf"] + 1e-6:
            edges.append(cq.Edge.makeLine(Rr[-1], P(g["rf"], c + a_root)))
        cn = c + pitch
        edges.append(cq.Edge.makeThreePointArc(P(g["rf"], c + a_root), P(g["rf"], c + pitch / 2), P(g["rf"], cn - a_root)))
    return cq.Face.makeFromWires(cq.Wire.assembleEdges(edges))

# ---------------------------------------------------------------- purchased stand-ins
def nema17(model="17HS16-2004S"):
    """Local frame: mounting face at z=0, body toward -z, shaft +z."""
    L = NEMA_L[model]; s = NEMA_W / 2
    body = box(-s, s, -s, s, -L, 0).edges("|Z").chamfer(3.0)
    sh = NEMA_SHAFT[model]
    shaft = cylz(2.5, 0, sh).cut(box(2.0, 3.0, -3.0, 3.0, sh - 15.0, sh + 1))       # CP6: 5 mm D shaft, 0.5 mm flat on the last 15 mm
    body = body.union(cylz(NEMA_BOSS[0] / 2, 0, NEMA_BOSS[1])).union(shaft)
    return body

def bearing(od, idd, w):
    return ring(od / 2, idd / 2, 0, w)

def pin():
    return cylz(PIN[0] / 2, 0, PIN[1])

def mg996r():
    """Local frame: origin on the output axis at the top face, body toward -z, long axis along x."""
    L, Wd, H = MG996R
    x0 = -(L - MG996R_SHAFT_OFF); x1 = MG996R_SHAFT_OFF
    body = box(x0, x1, -Wd / 2, Wd / 2, -H, 0)
    xc = (x0 + x1) / 2
    ear = box(xc - MG996R_EAR[0] / 2, xc + MG996R_EAR[0] / 2, -Wd / 2, Wd / 2, -H + MG996R_EAR[2], -H + MG996R_EAR[2] + MG996R_EAR[1])
    return body.union(ear).union(cylz(2.9, 0, 4.0))

def as5600():
    """Local frame: board bottom at z=0, chip on top (z = 1.6 .. 3.1) centred."""
    a, b, t = AS5600_PCB
    return box(-a / 2, a / 2, -b / 2, b / 2, 0, t).union(box(-2.5, 2.5, -2.0, 2.0, t, t + 1.5))

def magnet():
    return cylz(MAGNET[0] / 2, 0, MAGNET[1])

def gt2_20t_owned():
    """Owned GT2 20T pulley (5 mm bore). Dimensions ASSUMED typical: hub 16 dia x 7, flanges 16 dia x 1, teeth 7 long.
    Local: hub end at z=0 .. flange top z=16; teeth z [8, 15]. Bore modelled 5.4 (0.2 mm modelling gap)."""
    p = cylz(8, 0, 7).union(cylz(8, 7, 8)).union(gt2_prism(20, 8, 15)).union(cylz(8, 15, 16))
    return p.cut(cylz(2.7, -1, 17))

def spring_body():
    return cylz(SPRING[0] / 2, 0, SPRING[1]).cut(cylz(SPRING[0] / 2 - 1.2, -1, SPRING[1] + 1))

def _hull_wp(c1, ra, c2, rb, z0):
    """Workplane outline of the belt path around two circles: two tangent lines + two arcs."""
    (x1, y1), (x2, y2) = c1, c2
    d = math.hypot(x2 - x1, y2 - y1); base = math.atan2(y2 - y1, x2 - x1)
    beta = math.asin((ra - rb) / d)
    a_up = base + math.pi / 2 - beta            # external-tangent point angle (same on both circles)
    a_dn = base - math.pi / 2 + beta
    P = lambda c, r, a: (c[0] + r * math.cos(a), c[1] + r * math.sin(a))
    w = cq.Workplane("XY").workplane(offset=z0).moveTo(*P(c1, ra, a_up))
    w = w.threePointArc(P(c1, ra, base + math.pi), P(c1, ra, a_dn + 2 * math.pi))
    w = w.lineTo(*P(c2, rb, a_dn))
    w = w.threePointArc(P(c2, rb, base), P(c2, rb, a_up))
    return w.close()

def belt_loop(c1, r1, c2, r2, z0, z1, t=1.4, gap=0.2):
    """Closed belt around two pulleys in the local XY plane (centres c1, c2; tooth-tip radii r1, r2)."""
    outer = _hull_wp(c1, r1 + gap + t, c2, r2 + gap + t, z0).extrude(z1 - z0)
    inner = _hull_wp(c1, r1 + gap, c2, r2 + gap, z0 - 1).extrude(z1 - z0 + 2)
    return outer.cut(inner)

# ---------------------------------------------------------------- cycloid reducer parts (local z = joint axis)
def cyc_ring(size):
    c = CYC[size]; L = cyc_len(c["ndisc"]); zr = L["ring_end"]; zd1 = L["discs"][-1][1] + 0.3
    body = cylz(c["OD"] / 2, 0, zr)
    # CP3 repo-check fix: the 1.0 mm back lip that held the input 6802 is gone (repo minimum 1.2 mm). The seat now opens at
    # the back face; the bearing moves back to z 0..5 and the cheek plate (journal hole r 10.5) backs its outer ring.
    body = body.cut(cylz(SEAT_6802 / 2, -1, 6.01))             # input 6802 seat
    body = body.cut(cylz(c["R"], 6.0, zd1))                    # lobe chamber
    for k in range(CYC_N):
        a = 2 * math.pi * k / CYC_N
        body = body.union(cylz(c["rp"], 6.0, zd1, c["R"] * math.cos(a), c["R"] * math.sin(a)))
    body = body.cut(cylz(c["fl_d"] / 2 + 0.5, zd1 - 0.3, zr + 1))    # flange pocket (0.3 mm axial gap to the flange)
    body = body.cut(ring(c["pin_r"] + 4.6, max(c["pin_r"] - 4.6, SEAT_6802 / 2 + MIN_FLOOR), 5.0, 6.01))   # relief for the pin tips (CP3: >= 1.3 mm wall to the 6802 seat; S ring was 0.97)
    for (x, y) in bolt_circle(c["bolt_r"], 4, 45):
        if c["bolts"] == "front":   # M3x30 from the front, counterbored, through 4 external lugs, into inserts in the cheek
            lug = cylz(c["lug_d"] / 2, 0, zr, x, y)
            a = math.atan2(y, x); rr = c["OD"] / 2 - 2.0
            lug = lug.union(box(rr, c["bolt_r"], -c["lug_d"] / 2, c["lug_d"] / 2, 0, zr).rotate((0, 0, 0), (0, 0, 1), math.degrees(a)))
            body = body.union(lug)
    for (x, y) in bolt_circle(c["bolt_r"], 4, 45):
        if c["bolts"] == "front":
            body = body.cut(cylz(M3_CLR / 2, -1, zr + 1, x, y)).cut(cylz(3.1, zr - 4.0, zr + 1, x, y))
        else:                       # M3x12 from behind the cheek into M3x4 inserts in the back wall (depth = 4 + 1)
            body = body.cut(cylz(INS_M3x4[0] / 2, -1, INS_M3x4[1], x, y))
    return body

def cyc_disc(size):
    c = CYC[size]
    d = spline_prism(cycloid_pts(c["R"], c["rp"] + CYC_CLR, c["e"], samples=2500), 0, CYC_T, nseg=4 * (CYC_N - 1))   # CYC_CLR equidistant clearance to the lobes (CP4: 25 exact points per quarter lobe)
    d = d.cut(cylz(SEAT_6802_GRIP / 2, -1, CYC_T + 1))                 # grip seat (outer ring turns vs load); print solid
    for (x, y) in bolt_circle(c["pin_r"], 4, 45):
        d = d.cut(cylz((PIN[0] + 2 * c["e"] + 2 * CYC_PIN_CLR) / 2, -1, CYC_T + 1, x, y))
    return d

def cyc_flange(size):
    """Local: inner face z=0 (toward the discs), outer face z=8 (bolts to the next link)."""
    c = CYC[size]; z1 = CYC_FLANGE_T
    f = cylz(c["fl_d"] / 2, 0, z1)
    f = f.cut(cylz(SEAT_6802 / 2, -1, 5.0)).cut(cylz(10.0, 4.9, z1 + 1))
    for (x, y) in bolt_circle(c["pin_r"], 4, 45):
        f = f.cut(cylz(PIN_PRESS / 2, -1, z1 + 1, x, y))
    for (x, y) in bolt_circle(c["ins_r"], 4, 0):
        f = f.cut(cylz(INS_M3[0] / 2, z1 - ins_depth(INS_M3, z1), z1 + 1, x, y))
    return f

HEX_IN = [(5.77 * math.cos(math.radians(60 * k)), 5.77 * math.sin(math.radians(60 * k))) for k in range(6)]     # 10 mm A/F
HEX_OUT = [(6.0 * math.cos(math.radians(60 * k)), 6.0 * math.sin(math.radians(60 * k))) for k in range(6)]      # socket: 0.2 mm per flat (10.4 A/F)

def keyed_hex(af, key_r):
    """Hex (vertices at 0, 60 .. deg) with the +x vertex cut off at radius key_r: fits one way only, so eccentric 2
    can only go on 180 deg from eccentric 1. Used for the journal's front hex and the front piece's socket."""
    rc = af / math.sqrt(3); pts = []
    for k in range(6):
        a = math.radians(60 * k)
        if k == 0:
            # cut the vertex: points where the chord x = key_r meets the two adjacent edges
            for a2 in (math.radians(-60), math.radians(60)):
                v0 = (rc, 0.0); v1 = (rc * math.cos(a2), rc * math.sin(a2)); f = (rc - key_r) / (rc - v1[0])
                pts.append((rc + (v1[0] - rc) * f, v1[1] * f))
            pts[-2], pts[-1] = pts[-2], pts[-1]
        else:
            pts.append((rc * math.cos(a), rc * math.sin(a)))
    # order: (-y chord point), (+y chord point), 60, 120 .. 300 deg
    return pts

HEX_IN_F = keyed_hex(8.6, 4.30)     # journal front hex: 8.6 A/F, +x vertex cut at r 4.30 (corners r 4.97); key flat to the 5.9 axle bore = 1.35 mm (CP4: 4.10 gave 1.15)
HEX_OUT_F = keyed_hex(9.0, 4.50)    # front-piece socket: 0.2 mm per flat and at the key (4.50 vs 4.30); an uncut male corner (4.97) cannot pass the key; corners r 5.20 -> 7.5 - 0.80 - 5.20 = 1.50 mm wall to the -e eccentric (cycL e 0.80; cycS 0.75 -> 1.55)

def cyc_input_journal(size):
    """Input journal: rear hex (drives from the pulley), journal through the input 6802, eccentric 1, front hex.
    Goes in from the inside of the housing; the pulley goes on from outside."""
    c = CYC[size]; L = cyc_len(c["ndisc"]); d1 = L["discs"][0]
    p = poly_prism(HEX_IN, PULLEY_Z[0] + 0.5, -6.4)                  # rear hex inside the pulley
    p = p.union(cylz(7.5, -6.4, -0.4))                                 # journal (cheek hole)
    p = p.union(cylz(JOURNAL_15_GRIP / 2, -0.4, 6.4))                  # grip journal under the input 6802 (CP3: bearing z 0..5, ring lip removed)
    p = p.union(cylz(7.5, 6.4, d1[0]))
    p = p.union(cylz(7.5, d1[0], d1[1], c["e"], 0))                    # eccentric 1 (+e)
    p = p.union(poly_prism(HEX_IN_F, d1[1], d1[1] + 4.0))              # keyed front hex into the front piece (CP4)
    return p.cut(cylz(PIN_PRESS / 2, PULLEY_Z[0] - 2, d1[1] + 5))      # 6 mm steel axle core

def pulley_input(teeth):
    """Printed GT2 input pulley with flanges and a hex socket (local z = reducer z)."""
    rf = gt2_pd(teeth) / 2 + 1.0
    p = gt2_prism(teeth, PULLEY_Z[0], PULLEY_Z[1])
    ro = gt2_pd(teeth) / 2 - 0.254
    p = p.union(cylz(rf, PULLEY_Z[0] - 1.0, PULLEY_Z[0] + 0.3))       # flat bottom flange (on the bed); CP3: 1.3 thick (was 1.0), belt band 6.7 mm
    p = p.union(W(cq.Solid.makeCone(ro - 0.6, rf, (rf - ro) + 0.6, V(0, 0, PULLEY_Z[1] - 0.6), V(0, 0, 1))))   # 45 deg cone top flange (DFP A11)
    p = p.union(cylz(rf, PULLEY_Z[1], PULLEY_Z[1] + (rf - ro)))           # CP3: flat band over the cone so the rim is 1.25 mm, not a knife edge (repo min 1.2)
    p = p.cut(poly_prism(HEX_OUT, PULLEY_Z[0] - 2, PULLEY_Z[1] + 3))
    if teeth >= 60:                                                    # lightening windows
        rin, rout = 9.0, gt2_pd(teeth) / 2 - 4.5
        for k in range(6):
            a0 = math.radians(60 * k + 8); a1 = math.radians(60 * k + 52)
            pts = [(rin * math.cos(a0), rin * math.sin(a0))] + [(rout * math.cos(a0 + (a1 - a0) * i / 8), rout * math.sin(a0 + (a1 - a0) * i / 8)) for i in range(9)] + [(rin * math.cos(a1), rin * math.sin(a1))]
            p = p.cut(poly_prism(pts, PULLEY_Z[0] - 2, PULLEY_Z[1] + 3))
    return p

def cyc_input_front(size):
    """Second eccentric (two-disc) and the front journal that carries the flange 6802."""
    c = CYC[size]; ndisc = c["ndisc"]; L = cyc_len(ndisc); d1 = L["discs"][0]; fz = L["flange"]
    z0 = d1[1] + 0.2
    hexs = HEX_OUT_F
    if ndisc == 2:
        d2 = L["discs"][1]
        p = cylz(7.5, z0, d2[1], -c["e"], 0)                                 # eccentric 2 (-e)
        p = p.union(cylz(7.5, d2[1], fz[0] + 5.0))
    else:
        p = cylz(7.5, z0, fz[0] + 5.0)
    p = p.cut(poly_prism(hexs, z0 - 0.1, z0 + 4.2))                          # hex socket (0.1 mm per flat clearance)
    p = p.cut(cylz(PIN_PRESS / 2, z0 - 1, fz[0] + 6))
    return p

# ---------------------------------------------------------------- gears for J6 and the gripper
def spur(z, t, bore, m=1.0):
    g = cq.Workplane("XY").add(cq.Solid.extrudeLinear(gear_face(z, m, 0.0), cq.Vector(0, 0, t)))
    return g.cut(cylz(bore / 2, -1, t + 1))

# ---------------------------------------------------------------- bed-face chamfers (DFP T6/T7, E31-E33)
ORIENT_R = {"as-is": (0, 0, 0), "flip": (1, 0, 180), "x+90": (1, 0, 90), "x-90": (1, 0, -90), "y+90": (2, 0, 90), "y-90": (2, 0, -90)}
SEAT_RADII = [SEAT_6802 / 2, SEAT_6802_GRIP / 2, SEAT_608 / 2, SEAT_6807 / 2, PIN_PRESS / 2, PIN_SLIP / 2 - 0.1]
CHAMFER_LOG = {}

def _orient(shape, orient, inverse=False):
    ax, _, ang = ORIENT_R[orient]
    if ang == 0: return shape
    axis = [(1, 0, 0), (0, 1, 0)][ax - 1]
    return shape.rotate(V(0, 0, 0), V(*axis), -ang if inverse else ang)

def bed_chamfer(shape, orient, outer=0.6, bore=0.4, name=""):
    """0.6 mm x 45 deg on the outer edges of the face that sits on the bed, 0.4 mm on bearing-seat and pin-hole
    edges in that face, nothing on insert or screw holes. Edges that OCC can't chamfer are skipped and logged."""
    from OCP.BRepAdaptor import BRepAdaptor_Curve
    from OCP.GeomAbs import GeomAbs_Circle
    s = _orient(shape, orient)
    zmin = s.BoundingBox().zmin
    outer_e, bore_e = [], []
    for f in s.Faces():
        if f.geomType() != "PLANE": continue
        n = f.normalAt(); bb = f.BoundingBox()
        if n.z > -0.999 or abs(bb.zmax - zmin) > 1e-3: continue
        ow = f.outerWire()
        oh = set(e.hashCode() for e in ow.Edges())
        outer_e += ow.Edges()
        for w in f.innerWires():
            for e in w.Edges():
                if e.geomType() == "CIRCLE":
                    r = e.radius()
                    if any(abs(r - rr) < 0.01 for rr in SEAT_RADII):
                        bore_e.append(e)
    done = {"outer": 0, "bore": 0, "skipped": 0}
    def try_ch(solid, edges, d):
        try:
            out = solid.chamfer(d, None, edges)
            # a 45 deg chamfer moves about d^2/2 per mm of edge; CP4: anything far beyond that is a bad OCC result
            lim = d * d * sum(e.Length() for e in edges) + 5.0
            if out.isValid() and abs(out.Volume() - solid.Volume()) < min(0.2 * solid.Volume(), lim): return out
        except Exception:
            pass
        return None
    # CP4: the edges are picked in the print frame but chamfered on the part in its own frame. Rotating a chamfered solid back
    # could give an invalid solid (turret_base: valid before the rotation, invalid and 2 % smaller after it).
    ax, _, ang = ORIENT_R[orient]
    axis = V(*[(1, 0, 0), (0, 1, 0)][ax - 1]) if ang else None
    def back(p):
        return p if not ang else cq.Vertex.makeVertex(p.x, p.y, p.z).rotate(V(0, 0, 0), axis, -ang).Center()
    cur = shape
    for group, d, key in ((outer_e, outer, "outer"), (bore_e, bore, "bore")):
        if not group: continue
        # edges must be re-found on the current solid (a chamfer makes a new shape): match by midpoint
        mids = [back(e.positionAt(0.5)) for e in group]
        def find(sol, ms):
            return [e for e in sol.Edges() if any((e.positionAt(0.5) - m).Length < 1e-3 for m in ms)]
        out = try_ch(cur, find(cur, mids), d)
        if out is not None:
            cur = out; done[key] += len(group); continue
        for m in mids:                                   # one edge at a time, 0.6 then 0.4
            es = find(cur, [m])
            ok = False
            for dd in (d, 0.4) if d > 0.4 else (d,):
                out = try_ch(cur, es, dd) if es else None
                if out is not None:
                    cur = out; ok = True; break
            done[key if ok else "skipped"] += 1
    if not cur.isValid():
        CHAMFER_LOG[name] = dict(done, fallback="no chamfer (invalid result)")
        return shape
    CHAMFER_LOG[name] = done
    return cur
