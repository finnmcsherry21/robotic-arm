"""FM-6 arm: every custom part (parametric) + where each part sits.

Frames: world = base frame, origin at the centre of the base floor underside, z up.
Zero pose = arm straight up. Each link frame sits on its joint axis and is parallel
to world at zero pose. Part STEP files are written in their own local frame; the
assembly places them with the 4x4 transforms in INST (also written to the
SolidWorks placement table).
"""
import math
import numpy as np
import cadquery as cq
from OCP.gp import gp_Trsf
from fm_params import *
from fm_lib import *

# ------------------------------------------------------------------ transforms
def Tm(x=0, y=0, z=0):
    M = np.eye(4); M[:3, 3] = (x, y, z); return M
def Rx(a):
    c, s = math.cos(math.radians(a)), math.sin(math.radians(a)); M = np.eye(4); M[1:3, 1:3] = [[c, -s], [s, c]]; return M
def Ry(a):
    c, s = math.cos(math.radians(a)), math.sin(math.radians(a)); M = np.eye(4); M[0, 0] = c; M[0, 2] = s; M[2, 0] = -s; M[2, 2] = c; return M
def Rz(a):
    c, s = math.cos(math.radians(a)), math.sin(math.radians(a)); M = np.eye(4); M[0:2, 0:2] = [[c, -s], [s, c]]; return M
def loc(M):
    t = gp_Trsf(); t.SetValues(*[float(M[i, j]) for i in range(3) for j in range(4)]); return cq.Location(t)

# ------------------------------------------------------------------ joints
L_h = {"J2": 25.0, "J3": 22.0, "J4": 49.7, "J5": 24.6}           # child hub face distance on the drive side
JOINTS = [  # name, parent, child, origin in parent frame, axis, type
    ("J1", "base", "link1", (0, 0, J1_Z), (0, 0, 1), "revolute"),
    ("J2", "link1", "link2", (0, 0, J2_DZ), (0, 1, 0), "revolute"),
    ("J3", "link2", "link3", (0, 0, A2), (0, 1, 0), "revolute"),
    ("J4", "link3", "link4", (0, 0, D4), (0, 1, 0), "revolute"),
    ("J5", "link4", "link5", (0, 0, D5), (1, 0, 0), "revolute"),
    ("J6", "link5", "link6", (0, 0, D6_J6), (0, 0, 1), "revolute"),
    ("JL", "link6", "jaw_l", (0, 0, 0), (0, 1, 0), "prismatic"),
    ("JR", "link6", "jaw_r", (0, 0, 0), (0, -1, 0), "prismatic"),
]
JOINT = {j[0]: j for j in JOINTS}

def red_T(j):
    """Reducer local frame (z = joint axis, z=0 at housing back face) in the parent link frame."""
    c = CYC["L" if j in ("J2", "J3") else "S"]; L = cyc_len(c["ndisc"])
    back = L_h[j] + CLR + L["out_face"]
    if j == "J2": return Tm(0, -back, J2_DZ) @ Rx(-90)    # drive on -y, local y -> world -z
    if j == "J3": return Tm(0, back, A2) @ Rx(90)         # drive on +y, local y -> world +z
    if j == "J4": return Tm(0, -back, D4) @ Rx(-90)
    if j == "J5": return Tm(-back, 0, D5) @ Ry(90)        # drive on -x, local x -> world -z
MOTOR_XY = {"J2": (-BELT_C["J2"], 0.0), "J3": (0.0, -BELT_C["J3"]), "J4": (0.0, BELT_C["J4"]), "J5": (-BELT_C["J5"], 0.0)}
MOTOR_MODEL = {"J2": "17HS16-2004S", "J3": "17HS16-2004S", "J4": "17HS13-1334S", "J5": "17HS13-1334S"}
RED_SIZE = {"J2": "L", "J3": "L", "J4": "S", "J5": "S"}
RED_TEETH = {"J2": 100, "J3": 60, "J4": 40, "J5": 30}

# ------------------------------------------------------------------ registry
PARTS = {}
INST = []
def part(name, kind, material, note=""):
    def deco(fn):
        PARTS[name] = dict(fn=fn, kind=kind, material=material, note=note); return fn
    return deco
def place(inst, pname, link, M):
    INST.append((inst, pname, link, M))

# ------------------------------------------------------------------ purchased (simplified) parts
part("Motor_17HS16-2004S", "purchased", "steel", "owned x3; simplified")(lambda: nema17("17HS16-2004S"))
part("Motor_17HS13-1334S", "purchased", "steel", "buy x2; simplified; shaft length ASSUMED 24 mm")(lambda: nema17("17HS13-1334S"))
part("Bearing_6802", "purchased", "steel", "15x24x5")(lambda: bearing(*B6802))
part("Bearing_6807", "purchased", "steel", "35x47x7")(lambda: bearing(*B6807))
part("Bearing_608", "purchased", "steel", "8x22x7")(lambda: bearing(*B608))
part("Pin_6x30", "purchased", "steel", "owned 25")(pin)
part("Servo_MG996R", "purchased", "mixed", "owned; ears and spline position ASSUMED")(mg996r)
part("Encoder_AS5600_board", "purchased", "FR4", "board size ASSUMED 23x23")(as5600)
part("Magnet_5x2_diametric", "purchased", "NdFeB", "")(magnet)
part("Pulley_GT2_20T_owned", "purchased", "aluminium", "owned x8; hub/flange sizes ASSUMED")(gt2_20t_owned)
part("Spring_ext_1.2x10x115", "purchased", "steel", "Harfington; shown at free length")(spring_body)

# ------------------------------------------------------------------ shared reducer parts
for sz in "LS":
    part(f"cyc{sz}_ring", "printed", "PLA", "lobed ring housing")(lambda sz=sz: cyc_ring(sz))
    part(f"cyc{sz}_disc", "printed", "PLA", "25-lobe disc, 100 % infill")(lambda sz=sz: cyc_disc(sz))
    part(f"cyc{sz}_flange", "printed", "PLA", "output flange, 4 pins pressed")(lambda sz=sz: cyc_flange(sz))
    part(f"cyc{sz}_input_journal", "printed", "PLA", "input journal + eccentric 1")(lambda sz=sz: cyc_input_journal(sz))
    part(f"cyc{sz}_input_front", "printed", "PLA", "front journal (+ eccentric 2 on L)")(lambda sz=sz: cyc_input_front(sz))
for j, t in RED_TEETH.items():
    part(f"pulley_{t}T_{j}", "printed", "PLA", f"GT2 {t}T, hex drive")(lambda t=t: pulley_input(t))

def belt_shape(j):
    t = RED_TEETH[j]; mx, my = MOTOR_XY[j]
    L = BELTS[j][0]
    b = belt_loop((0, 0), gt2_pd(t) / 2 - 0.254, (mx, my), gt2_pd(20) / 2 - 0.254, PULLEY_Z[0] + 0.5, PULLEY_Z[1] - 0.5)
    return b
for j in RED_TEETH:
    part(f"Belt_GT2_{BELTS[j][0]}mm_{j}", "purchased", "rubber", f"owned closed loop {BELTS[j][0]} mm, shown as a smooth band")(lambda j=j: belt_shape(j))

# ------------------------------------------------------------------ cheek plate + separate motor bracket (one pair per reducer)
# DFP A10/F35: the motor plate used to be a 42 mm bridge with a hole in it. Each cheek is now two parts that both print flat
# with every hole vertical: (a) the cheek plate, (b) a U-shaped motor bracket screwed to it with 2x M3x12 into M3x6 inserts.
# J4/J5 brackets are PETG (motor case can reach ~58 C) and the motor face touches only 4 raised pads 1.0 mm high.
def _cheek_frame(j):
    mx, my = MOTOR_XY[j]; d = math.hypot(mx, my); ux, uy = mx / d, my / d
    return mx, my, d, ux, uy, math.degrees(math.atan2(uy, ux))

def bracket_screws(j):
    """Bracket-to-cheek screw points (reducer-local x, y): in the far wall, beyond the motor."""
    mx, my, d, ux, uy, ang = _cheek_frame(j)
    return [((d + 22.0) * ux - k * uy, (d + 22.0) * uy + k * ux) for k in (-12.0, 12.0)]

def cheek_plate(j, extra_rect=None, disk_r=None):
    """Drive-side cheek plate in reducer-local coords: z [-8.2, -0.2]."""
    c = CYC[RED_SIZE[j]]; mx, my, d, ux, uy, ang = _cheek_frame(j)
    r = disk_r or (c["OD"] / 2 + 2.0)
    zc0, zc1 = -CHEEK_T - CLR, -CLR
    pl = cylz(r, zc0, zc1)
    pl = pl.union(box(0, d + 26, -25, 25, zc0, zc1).rotate((0, 0, 0), (0, 0, 1), ang))      # stadium toward the motor
    if extra_rect:
        for (x0, x1, y0, y1) in extra_rect:
            pl = pl.union(box(x0, x1, y0, y1, zc0, zc1))
    for (x, y) in bolt_circle(c["bolt_r"], 4, 45):
        if c["bolts"] == "front":                                                       # boss under each housing lug
            pl = pl.union(cylz(c["lug_d"] / 2, zc0, zc1, x, y))
    pl = pl.cut(cylz(10.5, zc0 - 1, zc1 + 1))                                  # journal hole
    pl = pl.cut(cylz(11.5, zc0 - 1, zc1 + 1, mx, my))                          # pulley-hub clearance at the motor
    for (x, y) in bolt_circle(c["bolt_r"], 4, 45):
        if c["bolts"] == "front":
            pl = pl.cut(cylz(INS_M3[0] / 2, zc1 - ins_depth(INS_M3, zc1 - zc0), zc1 + 1, x, y))  # M3x6 insert, M3x30 from the housing front
        else:
            pl = pl.cut(cylz(M3_CLR / 2, zc0 - 1, zc1 + 1, x, y)).cut(cylz(3.1, zc0 - 1, zc0 + 2.0, x, y))
    for (x, y) in bracket_screws(j):
        pl = pl.cut(cylz(M3_CLR / 2, zc0 - 1, zc1 + 1, x, y))                 # M3x16 down into the bracket's inserts
    if j == "J2":                                                              # bottom edge sits on the turret deck: M3x10 inserts, M3x16 up through the deck
        for (x, _) in J2_DRIVE_FEET:
            pl = pl.cut(cyly(INS_M3x10[0] / 2, 43.8 - INS_M3x10[1], 43.8 + 0.01, x, (zc0 + zc1) / 2))
    for (x, y) in CHEEK_LINK_SCREWS.get(j, []):                                # CP5: M3x18 through the cheek into the link
        pl = pl.cut(cylz(M3_CLR / 2, zc0 - 1, zc1 + 1, x, y))
    if j == "J5":                                                              # CP5: -y edge trimmed flat at y -33.5, 2 M3x10 inserts in it
        pl = pl.cut(box(-80, 80, -80, J5_CHEEK_EDGE_Y, zc0 - 1, zc1 + 1))
        for x in J5_EDGE_INSERTS:
            pl = pl.cut(cyly(INS_M3x10[0] / 2, J5_CHEEK_EDGE_Y - 0.01, J5_CHEEK_EDGE_Y + INS_M3x10[1], x, (zc0 + zc1) / 2))
    return pl

def motor_bracket(j):
    """U-shaped motor bracket in reducer-local coords: motor plate + far wall + two side walls; top 0.2 mm under the cheek."""
    mx, my, d, ux, uy, ang = _cheek_frame(j)
    zc0 = -CHEEK_T - CLR; ztop = zc0 - CLR
    zp0 = MOTOR_FACE_Z + CLR + 1.0; zp1 = zp0 + 4.0                            # plate sits on 1 mm pads above the motor face
    s = NEMA_W / 2 + 4
    R = lambda w: w.rotate((0, 0, 0), (0, 0, 1), ang)
    mp = R(box(-s, s, -s, s, zp0, zp1)).translate((mx, my, 0))
    mp = mp.cut(cylz(NEMA_BOSS[0] / 2 + 0.4, zp0 - 2, zp1 + 1, mx, my))
    wl = R(box(d + 18.0, d + 26, -s, s, zp1 - 0.01, ztop))                    # far wall, 8 mm (takes the 2 inserts)
    cutn = R(box(0, d - 8, -60, 60, -60, 60))
    side = R(box(0, d + 26, s - 4, s, zp1 - 0.01, ztop)).cut(cutn)
    side2 = R(box(0, d + 26, -s, -s + 4, zp1 - 0.01, ztop)).cut(cutn)
    rim = R(box(-s, s, -s, s, zp0 - 1.0, zp0 + 0.01).cut(box(-NEMA_W / 2 - 0.5, NEMA_W / 2 + 0.5, -NEMA_W / 2 - 0.5, NEMA_W / 2 + 0.5, zp0 - 2, zp0 + 1))).translate((mx, my, 0))
    br = mp.union(wl).union(side).union(side2).union(rim)                      # rim outside the motor outline: plate prints flat on the bed
    holes = []
    for (hx, hy) in [(-NEMA_HOLE / 2, -NEMA_HOLE / 2), (NEMA_HOLE / 2, -NEMA_HOLE / 2), (-NEMA_HOLE / 2, NEMA_HOLE / 2), (NEMA_HOLE / 2, NEMA_HOLE / 2)]:
        cx = mx + (hx * math.cos(math.radians(ang)) - hy * math.sin(math.radians(ang)))
        cy = my + (hx * math.sin(math.radians(ang)) + hy * math.cos(math.radians(ang)))
        br = br.union(cylz(4.5, zp0 - 1.0, zp0 + 0.01, cx - 2 * ux, cy - 2 * uy)).union(cylz(4.5, zp0 - 1.0, zp0 + 0.01, cx + 2 * ux, cy + 2 * uy))
        br = br.union(R(box(-2, 2, -4.5, 4.5, zp0 - 1.0, zp0 + 0.01)).translate((cx, cy, 0)))     # raised pad (slot +/-2 mm)
        holes.append((cx, cy))
    for (cx, cy) in holes:                                                     # slotted +/-2 mm along the belt line for tension
        for k in (-2, -1, 0, 1, 2):
            br = br.cut(cylz(M3_CLR / 2, zp0 - 2, zp1 + 1, cx + ux * k, cy + uy * k))
    for (x, y) in bracket_screws(j):
        br = br.cut(cylz(INS_M3x10[0] / 2, ztop - INS_M3x10[1], ztop + 1, x, y))   # M3x10 inserts in the far wall top (M3x16 from the cheek)
    return br

# extra plate area joining each cheek to its link body (reducer-local rectangles)
CHEEK_EXTRA = {
    "J2": [(-44, 44, 0, 43.8)],          # down to the turret deck (local +y = world down), 0.2 mm above it
    "J3": [(-22, 22, -60, 0)],           # down the upper arm toward the bridge (local -y = world down)
    "J4": [(-21, 21, 0, 40)],            # down to the forearm bridge
    "J5": [(0, 36, -24, 24), (0, 36, -33.5, -24)],   # local +x = world down: toward the wrist web; CP5: down to y -33.5 to meet the wrist-frame stub
}
CHEEK_DISK_R = {"J2": 43.8}          # J2: 0.2 mm above the turret deck
# CP5: the J3/J4/J5 drive cheeks (which carry the reducer housing, so they react the full joint torque) had no fastener to
# their link: the SolidWorks table locked them, but in the real build they would only rest against the link 0.2 mm away
# (J5: 6.4 mm away). Each now has M3x18 screws (owned) into M3x10 inserts (owned) in the link. Reducer-local (x, y).
CHEEK_LINK_SCREWS = {
    "J3": [(-16.75, -48.0), (16.75, -48.0), (-16.75, -71.0), (16.75, -71.0)],   # through the cheek into the upper-arm bridge (z 127 / 104)
    "J4": [(-16.25, 46.0), (16.25, 46.0), (-16.25, 63.0), (16.25, 63.0)],       # through the cheek into the forearm bridge (z 69 / 52)
}
J5_EDGE_INSERTS = [30.0, 12.0]       # J5: reducer-local x of 2 inserts in the cheek's -y edge (y = -33.5); M3x18 from the wrist-frame stub (world z 30 / 48)
J5_CHEEK_EDGE_Y = -33.5
for j in RED_TEETH:
    part(f"{j}_cheek_drive", "printed", "PLA", "drive cheek plate")(lambda j=j: cheek_plate(j, CHEEK_EXTRA[j], CHEEK_DISK_R.get(j)))
    part(f"{j}_motor_bracket", "printed", "PETG" if j in ("J4", "J5") else "PLA",
         "motor bracket on 4 raised pads, slotted for belt tension" + (" (PETG: motor heat)" if j in ("J4", "J5") else ""))(lambda j=j: motor_bracket(j))

# ------------------------------------------------------------------ BASE (world frame)
FLOOR_BOLT_R = 80.0
DRUM_LUG_R = 92.0
@part("base_floor", "printed", "PETG", "6x M4x10 inserts from below for the plank bolts")
def base_floor():
    f = cylz(100, 0, 5)
    for (x, y) in bolt_circle(FLOOR_BOLT_R, 6, 30):
        f = f.union(cylz(6, 5, 17, x, y)).cut(cylz(INS_M4[0] / 2, -1, INS_M4[1], x, y))
    for (x, y) in bolt_circle(DRUM_LUG_R, 6, 0):  # drum lugs screw down here (M3x12 into M3x6 inserts)
        f = f.union(cylz(4.0, 5, 11, x, y)).cut(cylz(INS_M3x8[0] / 2, 11 - INS_M3x8[1], 12, x, y))   # M3x8 insert, M3x12 from the drum lug
    # Mega 2560 standoffs (hole positions ASSUMED from the Arduino Mega drawing; check before printing)
    ox, oy = -82.0, -26.7
    for (hx, hy) in [(14.0, 2.5), (15.3, 50.7), (66.1, 35.5), (90.2, 50.7), (96.5, 2.5)]:
        f = f.union(cylz(4.0, 5, 13, ox + hx, oy + hy)).cut(cylz(INS_M3x8[0] / 2, 13 - INS_M3x8[1], 14, ox + hx, oy + hy))   # dia 8 boss, M3x8 insert, M3x8 screw
    # fan / module pads
    for (x, y) in [(-30, 60), (10, 60), (-30, -62), (10, -62)]:
        f = f.union(box(x - 4, x + 4, y - 4, y + 4, 5, 9))
    return f

@part("base_drum", "printed", "PETG", "drum + deck; print deck-down")
def base_drum():
    d = cylz(100, 5 + CLR, 80).cut(cylz(97, 4, 75))
    for (x, y) in bolt_circle(DRUM_LUG_R, 6, 0):  # lugs sit on the floor bosses (boss top z 11)
        a = math.atan2(y, x)
        lug = cylz(5.0, 11 + CLR, 17, x, y).union(box(0, 6, -5, 5, 11 + CLR, 17).rotate((0, 0, 0), (0, 0, 1), math.degrees(a)).translate((x, y, 0)))
        d = d.union(lug.cut(cylz(M3_CLR / 2, 0, 20, x, y)))
    d = d.cut(cylz(100.5, 0, 5 + CLR + 0.01).cut(cylz(97, -1, 20)))
    # post bolts: bosses under the deck for M4x10 inserts
    for (x, y) in bolt_circle(28, 4, 45):
        d = d.union(cylz(6.5, 64, 75.01, x, y)).cut(cylz(INS_M4[0] / 2, 80 - INS_M4[1], 81, x, y))
    # J1 motor: shaft/boss hole + slotted M3 holes (belt tension along x)
    mx = BELT_C["J1"]
    d = d.cut(cylz(12.0, 70, 81, mx, 0))
    for sx in (-1, 1):
        for sy in (-1, 1):
            for k in (-2, -1, 0, 1, 2):
                d = d.cut(cylz(M3_CLR / 2, 70, 81, mx + sx * 15.5 + k, sy * 15.5))
    # cable hole up into the post, GX16-8 socket (16 mm), USB access, fan grille (60 mm fan ASSUMED)
    d = d.cut(cylz(11.0, 70, 81))
    d = d.cut(teardrop(8.1, (-101, 0, 40), (1, 0, 0), 6, (0, 0, -1), flat=True))     # GX16 socket; drum prints deck-down so 'up' = -z
    d = d.cut(box(-101, -94, -40, -26, 20, 36))
    for k in range(-2, 3):
        for m in range(-2, 3):
            d = d.cut(teardrop(4.0, (12 * k, 90, 40 + 11 * m), (0, 1, 0), 12, (0, 0, -1)))   # CP3: rows 10 -> 11 mm apart, holes start at y 90 (outer columns were blind with a 0.34 mm skin)
    # FM badge on the front
    pad = box(96.0, 102.0, -22, 22, 28, 52)
    d = d.union(pad)
    txt = cq.Workplane("YZ").workplane(offset=102.0).center(0, 40).text("FM", 18, 1.2, kind="bold", halign="center", valign="center")
    for ang in DRUM_BAND_SCREWS:                                                   # CP4: accent-band screws, 2.5 mm self-tap pilots
        d = d.cut(cylx(M3_TAP / 2, 96.5, 100.5, 0.0, 73.0).rotate((0, 0, 0), (0, 0, 1), ang))
    return d.union(txt)

@part("turret_post", "printed", "PLA", "fixed 35 mm post for 2x 6807; cable bore 20.5 mm")
def turret_post():
    z0 = J1_Z + CLR
    p = cylz(35, z0, z0 + 5)
    for (x, y) in bolt_circle(28, 4, 45):
        p = p.cut(cylz(M4_CLR / 2, z0 - 1, z0 + 6, x, y))
    p = p.union(cylz(19.5, z0 + 5, J1_Z + 16.8)).union(cylz(POST_35_GRIP / 2, J1_Z + 16.8, J1_Z + 40.0))   # grip journal for the 6807 inner rings
    p = p.cut(cylz(10.25, z0 - 1, J1_Z + 41))
    for (x, y) in bolt_circle(13.9, 3, 90):
        p = p.cut(cylz(INS_M3x8[0] / 2, J1_Z + 40 - INS_M3x8[1], J1_Z + 41, x, y))   # M3x8 inserts, M3x8 through the clamp ring
    return p

@part("turret_clamp_ring", "printed", "PLA", "holds the upper 6807 inner ring and the J1 AS5600; cable slots")
def turret_clamp_ring():
    z0 = J1_Z + 40.2
    r = cylz(19.5, z0, z0 + 2.8)
    r = r.cut(box(-12, 12, -12, 12, z0 + 1.2, z0 + 3))          # board recess
    r = r.cut(box(-20, -9, -6, 6, z0 - 1, z0 + 4))                # cable slot
    for (x, y) in bolt_circle(13.9, 3, 90):
        r = r.cut(cylz(M3_CLR / 2, z0 - 1, z0 + 4, x, y))
    # CP3 repo-check fix: the +y hole sat 0.2 mm outside the board recess (a 0.2 mm sliver at the top). Open it into the
    # recess like the other two holes already are; the screw head still laps 0.3 mm over the board edge as a clamp.
    r = r.cut(box(-M3_CLR / 2, M3_CLR / 2, 11.0, 13.9, z0 + 1.2, z0 + 3))
    return r

# ------------------------------------------------------------------ J1 drive
@part("j1_pulley_120T", "printed", "PLA", "GT2 120T, bolts under the turret hub; carries the J1 limit cam")
def j1_pulley():
    p = gt2_prism(120, 8.5, 15.5)
    rf = gt2_pd(120) / 2 + 1.0
    ro = gt2_pd(120) / 2 - 0.254
    p = p.union(W(cq.Solid.makeCone(rf, ro - 0.6, (rf - ro) + 0.6, V(0, 0, 8.5 - (rf - ro)), V(0, 0, 1))))   # 45 deg cone (top as printed)
    p = p.union(cylz(rf, 8.5 - (rf - ro), 8.5))                       # CP3: flat band under the cone (rim 1.25 mm, not a knife edge)
    p = p.union(cylz(rf, 15.2, 16.5))                                          # flat flange (on the bed as printed); CP3: 1.3 thick (was 1.0), belt band 6.7 mm
    p = p.cut(cylz(20.0, 0, 20))
    for (x, y) in bolt_circle(27.8, 6, 0):
        p = p.cut(cylz(M3_CLR / 2, 0, 20, x, y))
    # lightening windows
    for k in range(6):
        a0 = math.radians(60 * k + 12); a1 = math.radians(60 * k + 48); rin, rout = 31, 33.5
        pts = [(rin * math.cos(a0 + (a1 - a0) * i / 6), rin * math.sin(a0 + (a1 - a0) * i / 6)) for i in range(7)] + \
              [(rout * math.cos(a1 - (a1 - a0) * i / 6), rout * math.sin(a1 - (a1 - a0) * i / 6)) for i in range(7)]
        p = p.cut(poly_prism(pts, 0, 20))                                      # DFP A12: windows are now cut
    # limit cam tab under the pulley (front, angle 0)
    cam = box(37.0, 46.0, -4, 4, 1.5, 7.5)
    return p.union(cam)

DECK_X0 = -205.0
_J2_BACK = L_h["J2"] + CLR + cyc_len(CYC["L"]["ndisc"])["out_face"]
J2_DRIVE_FEET = [(-38.0, -_J2_BACK - CHEEK_T / 2 - CLR), (0.0, -_J2_BACK - CHEEK_T / 2 - CLR), (38.0, -_J2_BACK - CHEEK_T / 2 - CLR)]
J2_IDLE_FEET = [(-24.0, L_h["J2"] + CLR + 4.0), (24.0, L_h["J2"] + CLR + 4.0)]
CHEEK_DECK_SCREWS = J2_DRIVE_FEET + J2_IDLE_FEET
BOSS_SCREWS = [(27.0, 0.0), (-23.38, 13.5), (-23.38, -13.5)]
@part("turret_base", "printed", "PLA", "hub for 2x 6807 + deck")
def turret_base():
    h = cylz(32, 16.7, 40).cut(cylz(SEAT_6807 / 2, 16.0, 40.01))
    for (x, y) in bolt_circle(27.8, 6, 0):
        h = h.cut(cylz(INS_M3x8[0] / 2, 16.0, 16.7 + INS_M3x8[1], x, y))   # M3x8 inserts, M3x16 up through the 120T pulley
    # deck pieces z [40, 46]
    deck = cylz(40, 40, 46).union(box(-118, 44, -61.5, -38, 40, 46)).union(box(DECK_X0, 44, 25.5, 62, 40, 46))   # 249 mm long (bed is 256)
    # CP5 FEA: the -y strip (J2 drive cheek + motor) met the round deck through a 25 mm neck only (J2 torque: SF 0.15).
    # Filled from x -50 to 30 up to y -20 (inside the J1 swing envelope the strip already sweeps; nothing else lives there).
    deck = deck.union(box(-50, 30, -40, -20, 40, 46))
    # CP5 FEA pass 2: still SF 0.98 at 6 mm, so the drive side of the deck is 11 mm thick (z 35-46) from x -60 to 44.
    # Below the deck there is only the J1 motor (x > 40.4, |y| < 21), which the 6 mm deck already sweeps at the same angles;
    # the drum is clear out to r 92.
    deck = deck.union(box(-60, 44, -61.5, -38, 35, 40)).union(box(-60, 38, -40, -20, 35, 40))
    # CP5 FEA pass 3: SF 1.37 (J2 stall) at the inside corner (x 30, y -38) where the top fill stopped 8 mm short of the
    # thick under-layer. Top fill now runs to x 38 like the under-layer, and a 45 deg corner web (38,-38)-(44,-38)-(38,-32)
    # through the full 11 mm takes out the remaining inside corner.
    deck = deck.union(box(-50, 38, -40, -20, 40, 46))
    deck = deck.union(poly_prism([(38.0, -38.01), (44.0, -38.01), (38.0, -32.0)], 35, 46))
    # ... and a 45 deg collar under the deck round the hub (r 32 at z 27 -> r 40 at z 35): the deck-to-hub corner was the
    # next peak (layer tension, SF 2.0). Prints flipped, so the collar narrows upward: no overhang.
    collar = (cq.Workplane("XZ").polyline([(31.5, 27.0), (32.0, 27.0), (40.0, 35.0), (40.0, 40.0), (31.5, 40.0)]).close()
              .revolve(360, (0, 0, 0), (0, 1, 0)))
    # CP5 repo check (CI, 0.57 mm wall): on the +y side the collar sat under the J2 idle-cheek feet (M3x16 from below: blind
    # holes with 0.6-0.8 mm skins) and next to the crank slot. No collar in the 35-145 deg sector (flat radial ends, so no slivers);
    # the stress peaks it was added for are on the -y (drive) side.
    _c, _s = math.cos(math.radians(35)), math.sin(math.radians(35))
    collar = collar.cut(poly_prism([(0.0, 0.0), (60 * _c, 60 * _s), (0.0, 80.0), (-60 * _c, 60 * _s)], 20.0, 40.5))
    deck = deck.union(collar)
    boss = cylz(32, 40, 46)                                  # the raised boss is now the separate turret_boss_ring
    t = h.union(deck).union(boss)
    t = t.cut(cylz(SEAT_6807 / 2, 16.0, 40.01))                               # CP5 static check: the 11 mm deck boxes (z 35-46, y to -20) reached into the 6807 seat; re-cut it
    t = t.cut(cylz(20.5, 39.9, 44.7))                                         # encoder cavity (CP3: top 45.5 -> 44.7, 1.3 mm roof under the boss ring)
    t = t.cut(cylz(MAGNET[0] / 2 + 0.4, 44.6, 46.1))                          # magnet passes up into the boss ring (window down to the cavity)
    t = t.cut(cylz(3.7, 44.6, 46.1))                                          # CP4: round chip window (was a box: the chip on the fixed base hit its corners as J1 turned)
    for (x, y) in BOSS_SCREWS:
        t = t.cut(cylz(INS_M3x4[0] / 2, 46 - INS_M3x4[1], 46.1, x, y))       # boss ring: M3x8 into M3x4 inserts
    t = t.cut(box(-34, -15, -6, 6, 40.0, 44.7))                               # cable channel to the back (CP3: 1.3 mm roof)
    t = t.cut(box(-50, 50, 33.2, SPRING_Y + 3.0, 39, 47))                               # slot: the J2 spring crank swings through here (CP4: +/-40 -> +/-50; the 60.6 mm crank crosses the deck up to J2 +/-43 deg)
    t = t.cut(box(-14, -1, 33.2, SPRING_Y + 7.0, 39, 47))
    t = t.cut(box(-50, 50, 33.2, SPRING_Y + 3.0, 20, 39.5))                   # CP5 static check: the crank tip swings down to z 28.6 here; keep the collar out of its slot                                 # cable down to the lower idler
    # inserts for cheeks, springs block, cable cover
    for (x, y) in CHEEK_DECK_SCREWS:                                           # M3x16 up through the deck into the cheeks' bottom edges
        t = t.cut(cylz(M3_CLR / 2, 34, 47, x, y))
        if y < -20:
            t = t.cut(cylz(6.5 / 2, 34.9, 40.0, x, y))                         # CP5: 5 mm counterbore under the thick deck (same M3x16 grip)
    t = t.cut(cylz(INS_M3x4[0] / 2, 39.9, 46.1, LOW_IDLER[0], SPRING_Y + 13.0))  # lower idler bracket, insert from below (CP3: through, was a 1.0 mm skin)
    for x in IDLER_BRACKET_X:
        t = t.cut(cylz(INS_M3x4[0] / 2, 39.9, 46.1, x, IDLER_BRACKET_Y))   # top idler bracket (CP3: two side feet; insert hole through the 6 mm deck)
    for (x, y) in SPRING_ANCHOR_SCREWS:
        t = t.cut(cylz(M3_CLR / 2, 39, 47, x, y))                              # M3x12 down into the spring anchor
    return t

@part("turret_boss_ring", "printed", "PLA", "raised boss on the turret deck, carries the J1 magnet; 3x M3x8 into the deck")
def turret_boss_ring():
    z0 = 46 + CLR
    b = cylz(24.5, z0, 51)
    for (x, y) in BOSS_SCREWS:
        b = b.union(cylz(4.0, z0, 51, x, y))
    for (x, y) in BOSS_SCREWS:
        b = b.cut(cylz(M3_CLR / 2, z0 - 1, 52, x, y))
    b = b.cut(cylz(11.0, z0 - 1, z0 + 0.6))                                    # keeps the ring off the deck's thin encoder roof
    return b.cut(magnet_pocket((0, 0, z0 - 0.01), (0, 0, 1), 47.8 - z0 + 0.01))   # magnet pocket, crush ribs + glue

def turret_cheek_idle():
    y0, y1 = L_h["J2"] + CLR, L_h["J2"] + CLR + 8.0
    c = cyly(30, y0, y1, 0, J2_DZ).union(box(-30, 30, y0, y1, 46.2, J2_DZ))
    c = c.cut(cyly(SEAT_6802 / 2, y0 - 1, y1 + 1, 0, J2_DZ))
    c = c.cut(cyly(3.5, y0 - 1, y1 + 1, CYC["L"]["ins_r"], J2_DZ))             # hub-screw access hole
    for (x, y) in J2_IDLE_FEET:
        c = c.cut(cylz(INS_M3x10[0] / 2, 46.2 - 0.01, 46.2 + INS_M3x10[1], x, y))   # M3x10 inserts in the bottom edge
    # encoder bracket over the axis (top half only: the spring crank swings through the lower half)
    yb0 = SPRING_Y + 2.8 + CLR                    # PCB holder plate
    c = c.union(box(-15, 15, y1 - 0.01, yb0 + 3.0, J2_DZ + 22, J2_DZ + 30))
    c = c.union(box(-15, 15, yb0, yb0 + 3.0, J2_DZ - 13.5, J2_DZ + 30))   # CP3: bottom -12 -> -13.5 (0.3 mm lip under the board pocket)
    c = c.cut(box(-11.7, 11.7, yb0 - 1, yb0 + 1.5, J2_DZ - 11.7, J2_DZ + 11.7))
    return c

IDLER_BRACKET_Y = SPRING_Y + 2.8 + 3.6   # >= 1.2 mm from the crank slot (y SPRING_Y + 3) in the deck
IDLER_BRACKET_X = (-17.5, 17.5)   # outside the deck's cable slot (x -14..-1)
@part("spring_idler_bracket", "printed", "PLA", "holds the top cable idler on an M4 bolt; screws to the deck")
def spring_idler_bracket():
    y0 = SPRING_Y + 2.8
    # CP3 repo-check fix: the old +y foot (top z 49.2) sat in the M4 bolt's path (hole bottom z 48.75) and left a
    # 0.09 mm sliver; it would also have blocked the bolt head. Feet now go sideways, two M3x8 into deck inserts.
    # CP5 FEA: 9.3 MPa steady bearing stress above the M4 hole (PLA creep guide ~8.75): 2 mm more material above the hole
    c = box(-9, 9, y0, y0 + 6, 46.2, J2_DZ - SPRING_B + 9).union(box(-21, 21, y0, y0 + 6, 46.2, 49.2)).union(box(-21, -9, y0, y0 + 8, 46.2, 49.2)).union(box(9, 21, y0, y0 + 8, 46.2, 49.2))
    c = c.cut(cyly(M4_CLR / 2, y0 - 1, y0 + 7, 0, J2_DZ - SPRING_B))
    # CP5 static check: the +2 mm top met the r 30 FM cap on the J2 hub (0 gap). A 0.35 mm-deep arc under the cap keeps the repo gap.
    c = c.cut(cyly(30.0 + 0.35, SPRING_Y + 2.8 + CLR + 3.0 + CLR - 0.3, y0 + 7, 0, J2_DZ))
    for x in IDLER_BRACKET_X:
        c = c.cut(cylz(M3_CLR / 2, 45, 50.0, x, IDLER_BRACKET_Y))   # M3x8 down into a deck insert (vertical hole: plain round)
    return c
part("turret_cheek_idle_J2", "printed", "PLA", "J2 idle bearing, AS5600 bracket, spring idler")(turret_cheek_idle)

SPRING_ROWS = [(SPRING_Y + 1.0, 22.5), (SPRING_Y + 13.0, 22.5), (SPRING_Y + 1.0, 34.0), (SPRING_Y + 13.0, 34.0)]   # CP5: was y 40 / 52 with the cable plane at 39
CRANK_HEX_L = 4.0
LOW_IDLER = (-10.0, 24.0)    # lower cable idler (x, z) in the link1 frame: outside the crank's 59 mm swing circle
@part("spring_idler_bracket_low", "printed", "PLA", "hangs the lower cable idler under the deck on an M4 bolt; one M3 screw up into a deck insert")
def spring_idler_bracket_low():
    y0 = SPRING_Y + 2.8
    x0, z0 = LOW_IDLER
    c = box(x0 - 6, x0 + 6, y0, y0 + 6, z0 - 7, 39.8).union(box(x0 - 6, x0 + 6, y0 + 4.4, SPRING_Y + 17.0, 33.8, 39.8))
    c = c.cut(cyly(M4_CLR / 2, y0 - 1, y0 + 7, x0, z0)).cut(teardrop(M3_CLR / 2, (x0, SPRING_Y + 13.0, 30), (0, 0, 1), 11, (0, 1, 0)))
    return c

@part("spring_idler", "printed", "PETG", "cable idler, runs on an M4 bolt")
def spring_idler():
    return cylz(5, 0, 3.6).cut(cylz(M4_CLR / 2, -1, 5)).cut(ring(5.5, 4.2, 1.2, 2.4))

SPRING_ANCHOR_SCREWS = [(-199.0, SPRING_Y - 5.0), (-199.0, SPRING_Y + 7.0)]   # CP5: between the spring rows (cable plane moved +4)
@part("spring_anchor", "printed", "PLA", "fixed spring anchor under the turret deck")
def spring_anchor():
    a = box(-205, -193, SPRING_Y - 9.0, 62, 16.5, 39.8)
    for (x, y) in SPRING_ANCHOR_SCREWS:
        a = a.cut(cylz(INS_M3x10[0] / 2, 39.8 - 13.0, 40.0, x, y))   # M3x10 insert, hole 13 deep for the M3x18 from the deck
    for (y, z) in SPRING_ROWS:
        a = a.cut(teardrop(1.6, (-206, y, z), (1, 0, 0), 14, (0, 0, 1)))
    return a

@part("spring_yoke", "printed", "PLA", "whiffletree: 4 springs to 1 cable")
def spring_yoke():
    return box(0, 6, SPRING_Y - 5.0, SPRING_Y + 19.0, 17.5, 39.0).cut(cylx(1.0, -1, 7, SPRING_Y + 0.6, LOW_IDLER[1] - 4.2))

# ------------------------------------------------------------------ LINK2 upper arm
# Hub screws (M3x20 into the flange's M3x6 inserts) seat on the inner face of the hub wall. A 6.5 mm access
# bore runs on through the rest of the part so the screw and a 2.5 mm ball-end key go in from the far side.
HUB_WALL = {"J2": 16.0, "J3": 16.0, "J4": 16.0, "J5": 14.0}
ACCESS_D = 6.5
def hub_holes(part_, j, face_y, into):
    """Pins + M3 screws on the face that meets reducer j's flange. face_y: hub face y, into: +1/-1 toward hub."""
    c = CYC[RED_SIZE[j]]
    Mred = np.linalg.inv(Tm(*JOINT[j][3])) @ red_T(j)     # reducer frame expressed in the CHILD link frame (joint at origin)
    for (x, y) in bolt_circle(c["pin_r"], 4, 45) + bolt_circle(c["ins_r"], 4, 0):
        p = Mred @ np.array([x, y, 0, 1])
        is_pin = abs(math.hypot(x, y) - c["pin_r"]) < 0.01
        if j in ("J5",):
            X0 = face_y
            if is_pin:      # sideways as printed: teardrop, tip up (+z)
                part_ = part_.cut(teardrop(PIN_SLIP / 2 - 0.1, (min(X0, X0 + into * 16.5), p[1], p[2]), (1, 0, 0), 16.5, (0, 0, 1)))
            else:
                if p[2] > 1.0:      # under the J6 bearing plate: no tool access, so J5 uses 3 hub screws (the 4 pins carry the torque)
                    continue
                a0, a1 = X0, X0 + into * HUB_WALL[j]
                part_ = part_.cut(teardrop(M3_CLR / 2, (min(a0, a1), p[1], p[2]), (1, 0, 0), abs(a1 - a0), (0, 0, 1)))
                part_ = part_.cut(teardrop(ACCESS_D / 2, (min(a1, a1 + into * 5.6), p[1], p[2]), (1, 0, 0), 5.6, (0, 0, 1)))
        else:
            if is_pin:
                part_ = part_.cut(cyly(PIN_SLIP / 2 - 0.1, min(face_y, face_y + into * 16.5), max(face_y, face_y + into * 16.5), p[0], p[2]))
            else:
                a0, a1 = face_y, face_y + into * HUB_WALL[j]
                part_ = part_.cut(cyly(M3_CLR / 2, min(a0, a1), max(a0, a1), p[0], p[2]))
                part_ = part_.cut(cyly(ACCESS_D / 2, min(a1, a1 + into * 60), max(a1, a1 + into * 60), p[0], p[2]))
    return part_

@part("upper_arm", "printed", "PLA", "J2 hub + beam + J3 yoke; print on its side")
def upper_arm():
    h = L_h["J2"]
    hub = cyly(34, -h, h).cut(cyly(30, -h + 16, h - 4)).cut(box(-19, 19, -19, 19, 0, 40))
    stub = cyly(7.5, h, h + CLR + 8.0 + 0.2)
    hexs = poly_prism(HEX_IN, 0, CRANK_HEX_L).rotate((0, 0, 0), (1, 0, 0), -90).translate((0, h + 8.4 - 0.01, 0))   # CP5: 2 -> 4 mm (spring torque)
    beam = box(-22, 22, -h, 22, 20, 140)                                      # bed-side wall flush with the hub face (DFP A8)
    beam = beam.union(box(-22, 22, UA_BED_Y, -h + 0.01, 56, 140))            # ... and down to the idle-cheek plane where the J2 reducer is out of reach
    win = box(-19, 19, -19, 19, 32, 128)
    arm = hub.union(stub).union(hexs).union(beam).cut(win).union(box(-1, 1, -19.01, 19.01, 31.99, 128.01))   # 2 mm mid rib: void roof spans 17 mm (DFP A7)
    # J3 idle cheek (-y) and bridge to the drive cheek (+y)
    yi0, yi1 = -(L_h["J3"] + CLR + 8.0), -(L_h["J3"] + CLR)
    arm = arm.union(cyly(30, yi0, yi1, 0, A2)).union(box(-22, 22, yi0, yi1, 100, A2)).union(box(-22, 22, yi1 - 0.01, -21.9, 100, 140))
    arm = arm.cut(cyly(SEAT_6802 / 2, yi0 - 1, yi1 + 1, 0, A2))
    arm = arm.cut(cyly(3.5, yi0 - 1, yi1 + 1, CYC["L"]["ins_r"], A2))           # J3 hub-screw access hole
    yb1 = red_T("J3")[1, 3]                       # 0.2 mm short of the J3 drive cheek (screwed on)
    arm = arm.union(box(-22, 22, 21.9, yb1, 96, 132.5))
    for (x, y) in CHEEK_LINK_SCREWS["J3"]:                                    # CP5: M3x10 inserts for the J3 drive cheek screws
        arm = arm.cut(cyly(INS_M3x10[0] / 2, yb1 - INS_M3x10[1], yb1 + 0.01, x, A2 + y))
    for (x, z) in ENC3_SCREWS:                                                 # J3 encoder bracket is now a separate part (keeps the bed side flat)
        arm = arm.cut(cyly(INS_M3[0] / 2, yi0 - 0.01, yi0 + ins_depth(INS_M3, yi1 - yi0), x, z))
    arm = hub_holes(arm, "J2", -h, +1)
    return shell_pilots(arm, UA_SHELL_SCREWS, 22.0)          # CP4: side-shell screws

ENC3_SCREWS = [(-10.0, A2 - 25.0), (10.0, A2 - 25.0)]
UA_BED_Y = -(L_h["J3"] + CLR + 8.0)            # upper-arm bed plane when printed idle-side down
@part("j3_encoder_bracket", "printed", "PLA", "holds the J3 AS5600 board; 2x M3x12 into M3x6 inserts in the upper arm's idle cheek")
def j3_encoder_bracket():
    yi0 = UA_BED_Y
    b = box(-15, 15, yi0 - 7.6, yi0 - CLR, A2 - 30, A2 - 20).union(box(-15, 15, yi0 - 7.6, yi0 - 4.6, A2 - 30, A2 + 13.5))   # CP3: top 12 -> 13.5 (was a 0.3 mm lip over the board pocket)
    b = b.cut(box(-11.7, 11.7, yi0 - 6.1, yi0 - 4.5, A2 - 11.7, A2 + 11.7))
    for (x, z) in ENC3_SCREWS:
        b = b.cut(cyly(M3_CLR / 2, yi0 - 9, yi0 + 1, x, z))
    return b

CRANK_SLOT_MAX = 57.0   # CP3: crank slot 45-57 mm (was holes 45-60; 60 never existed in the CAD)
@part("j2_spring_crank", "printed", "PLA", "tail crank for the counterbalance cable; magnet for the J2 AS5600 in its face")
def j2_spring_crank():
    y0 = L_h["J2"] + 8.4 + 0.2; y1 = SPRING_Y - 1.4      # 33.6 .. 37.6
    # CP3 repo-check fix: the four M4 holes at 45/50/55/60 mm were 5 mm apart (0.5 mm webs) and the 60 mm one fell off
    # the end of the arm. Now one M4 slot, 45-57 mm; the cable post is the M4x20 screw itself (nut on the far side),
    # nominal 53 mm. The arm's rounded end grows from 59 to 60.6 mm radius (crank body stays in y 33.6-37.6).
    SLOT = (45.0, CRANK_SLOT_MAX)
    # CP5 FEA: the 4 mm crank on a 2 mm hex reached 49 MPa under the steady spring pull (PLA creep limit ~9). Now 8 mm thick
    # (cable plane moved out 4 mm), 16 mm arm, r 14 hub, 4 mm hex.
    # CP5 FEA pass 2: a straight 16 mm arm still peaked at 21 MPa where it met the hub (SF 1.7), so the arm is now a tapered web
    # tangent to the r 14 hub and the r 8 slot end (28 mm wide at the hub, no inside corner).
    L = SLOT[1] - 2.4; r1, r2 = 14.0, 8.0; sa = (r1 - r2) / L; ca = math.sqrt(1 - sa * sa)
    web = [(r1 * ca, r1 * sa), (r2 * ca, L + r2 * sa), (-r2 * ca, L + r2 * sa), (-r1 * ca, r1 * sa)]   # (x, -z) for the rotate below
    web = poly_prism(web, 0, y1 - y0).rotate((0, 0, 0), (1, 0, 0), -90).translate((0, y0, 0))
    c = cyly(r1, y0, y1).union(web).union(cyly(r2, y0, y1, 0, -L))
    c = c.cut(poly_prism(HEX_OUT, 0, CRANK_HEX_L + 0.2).rotate((0, 0, 0), (1, 0, 0), -90).translate((0, y0 - 0.01, 0)))
    c = c.cut(magnet_pocket((0, y1 - MAGNET[1] - 0.2, 0), (0, 1, 0), MAGNET[1] + 0.21))
    c = c.cut(box(-M4_CLR / 2, M4_CLR / 2, y0 - 1, y1 + 1, -SLOT[1], -SLOT[0]))
    for z in SLOT:
        c = c.cut(cyly(M4_CLR / 2, y0 - 1, y1 + 1, 0, -z))
    return c

# ------------------------------------------------------------------ LINK3 forearm
@part("forearm", "printed", "PLA", "J3 hub + beam + J4 yoke")
def forearm():
    FA_BRIDGE_Z0 = 53.0   # +y bridge and J4 idle cheek start above the J3 ring lugs (r 51) so J3 can swing the full range
    h = L_h["J3"]
    hub = cyly(34, -h, h).cut(cyly(30, -h + 4, h - 16)).cut(box(-18, 18, -19, 19, 0, 40))
    stub = cyly(7.5, -(h + CLR + 8.0 + 0.2), -h)
    beam = box(-21, 21, -22, 22, 20, 75).cut(box(-18, 18, -19, 19, 34, 72)).union(box(-1, 1, -19.01, 19.01, 33.99, 72.01))   # 2 mm mid rib (DFP A7)
    f = hub.union(stub).union(beam)
    # J4 idle cheek (+y) and bridges
    yi0 = 33.7 + 8.0 + CLR; yi1 = yi0 + 8.0
    f = f.union(cyly(20, yi0, yi1, 0, D4)).union(box(-20, 20, yi0, yi1, FA_BRIDGE_Z0, D4))
    f = f.cut(cyly(SEAT_608 / 2, yi0 - 1, yi1 + 1, 0, D4))
    f = f.union(box(-21, 21, 21.9, yi0 + 0.01, FA_BRIDGE_Z0, 75))
    f = f.union(box(-21, 21, red_T("J4")[1, 3], -21.9, 40, 75))                 # bridge, 0.2 mm short of the J4 drive cheek
    yb4 = red_T("J4")[1, 3]
    for (x, y) in CHEEK_LINK_SCREWS["J4"]:                                    # CP5: M3x10 inserts for the J4 drive cheek screws
        f = f.cut(cyly(INS_M3x10[0] / 2, yb4 - 0.01, yb4 + INS_M3x10[1], x, D4 - y))
    # encoder bracket J4 (+y)
    f = f.union(box(-15, 15, yi1 - 0.01, yi1 + 7.6, D4 - 30, D4 - 19)).union(box(-15, 15, yi1 + 4.6, yi1 + 7.6, D4 - 30, D4 + 13.5))   # CP3: top 12 -> 13.5 (0.3 mm lip over the board pocket)
    f = f.cut(box(-11.7, 11.7, yi1 + 4.5, yi1 + 6.1, D4 - 11.7, D4 + 11.7))
    f = hub_holes(f, "J3", h, -1)
    f = f.cut(magnet_pocket((0, -(h + 8.4 + 0.01), 0), (0, 1, 0), MAGNET[1] + 0.21))
    return shell_pilots(f, FA_SHELL_SCREWS, 21.0)            # CP4: side-shell screws

# ------------------------------------------------------------------ LINK4 wrist frame
@part("wrist_frame", "printed", "PLA", "J4 output frame carrying J5")
def wrist_frame():
    yd0, yd1 = -L_h["J4"], -33.7
    w = cyly(26.5, yd0, yd1)
    yi0, yi1 = 33.7, 33.7 + 8.0
    w = w.union(cyly(15, yi0, yi1)).union(cyly(4.0, yi1, yi1 + CLR + 8.0 + 0.2))
    w = w.union(box(-15, 15, yd1 - 0.01, yi0 + 0.01, -15, 15))                # crossbar
    # J5 idle cheek (+x) x [22.4, 30.4] around (z = D5)
    xc0, xc1 = L_h["J5"] + CLR + 0.2, L_h["J5"] + CLR + 0.2 + 8.0
    w = w.union(cylx(15, xc0, xc1, 0, D5)).union(box(xc0, xc1, -15, 15, 10, D5))
    w = w.union(box(xc0, xc1, -15, yi1, 0, 22)).union(box(10, xc1, 14, yi1, -12, 22))
    # CP5 FEA: the J5 idle cheek turned a sharp inside corner at (y 15, z 22) on its way to the +y side (LC1 SF 1.7, J4 stall
    # SF 0.36). Gusset in the cheek's own 8 mm slab fills that corner (the J5 body never enters this slab); 44 deg from the print axis (y), no support.
    w = w.union(cq.Workplane("YZ").polyline([(14.0, 22.0), (14.0, 47.0), (yi1 - 2.0, 22.0)]).close().extrude(xc1 - xc0).translate((xc0, 0, 0)))
    w = w.cut(teardrop(SEAT_608 / 2, (xc0 - 1, 0, D5), (1, 0, 0), xc1 - xc0 + 2, (0, -1, 0), flat=True))
    # -x web from the J4 plate to the J5 drive cheek
    xr = red_T("J5")[0, 3]
    wpts = [(-22, -12), (xr - CLR - CHEEK_T, 24), (xr - CLR - CHEEK_T, 36), (xr - CLR, 36), (-6, 2)]
    wb = cq.Workplane("XZ").polyline(wpts).close().extrude(-(yd1 - yd0)).translate((0, yd0, 0))   # XZ extrudes toward -y
    w = w.union(wb)
    # CP5: stub on the web's end, 0.2 mm from the J5 cheek's trimmed -y edge; 2x M3x18 along +y (counterbored) into the cheek's edge inserts
    xs0, xs1 = xr - CLR - CHEEK_T - 2.2, xr - CLR + 2.2                       # 12.4 wide (cheek 8 + 2.2 each side): 2.95 mm walls round the counterbore
    w = w.union(box(xs0, xs1, yd0, J5_CHEEK_EDGE_Y - CLR, 24.0, 56.0))
    xc = xr - CLR - CHEEK_T / 2
    for xl in J5_EDGE_INSERTS:
        zc = D5 - xl
        w = w.cut(cyly(ACCESS_D / 2, yd0 - 0.01, yd0 + 8.0, xc, zc)).cut(cyly(M3_CLR / 2, yd0 + 7.99, J5_CHEEK_EDGE_Y - CLR + 0.01, xc, zc))
    # J5 encoder bracket (+x): a bar under the axis, out past the J5 stub, and a board plate
    w = w.union(box(xc0, 38.4, -6, 6, D5 - 45, D5 - 39)).union(box(35.4, 38.4, -6, 6, D5 - 45, D5 - 11.0))
    w = w.union(cylx(18.6, 35.4, 41.4, 0, D5))                                 # round board plate (clears the yaw body)
    w = w.cut(box(35.3, 38.0, -11.7, 11.7, D5 - 11.7, D5 + 11.7))             # board pocket, chip faces the magnet
    w = hub_holes(w, "J4", yd0, +1)
    w = w.cut(magnet_pocket((0, yi1 + 8.4 - MAGNET[1] - 0.2, 0), (0, 1, 0), MAGNET[1] + 0.21))
    return w

# ------------------------------------------------------------------ LINK5 J5 output: J6 bearing plate + J6 servo bracket
@part("wrist_yaw_body", "printed", "PLA", "J5 output: J6 bearing, J6 servo cradle")
def wrist_yaw_body():
    h = L_h["J5"]
    b = cylx(24.5, -h, -6).cut(box(-h - 1, -5, -30, 30, 24.0, 30))
    b = b.union(box(-h, -6, -14, 14, 0, 24)).union(box(14, h, -12, 12, 0, 24))
    b = b.union(cylx(12, 14, h)).union(cylx(4.0, h, h + CLR + 0.2 + 8.0 + 0.2))
    b = b.union(box(-h, J6_CD + 13.05, -14, 14, 18, 24))                      # top plate (under both gears)
    b = b.cut(cylz(SEAT_6802 / 2, 18.5, 24.1)).cut(cylz(10.0, 17, 19))
    # J6 servo cradle: servo inverted, shaft down at x = J6_CD, long axis along y
    sx = J6_CD; Lb, Wb, Hb = MG996R
    z_top = 31.0 + 4.0 + CLR                                                   # servo spline face (inverted)
    xo = sx + Wb / 2 + CLR                                                     # outer face of the servo body
    b = b.cut(box(34.9, 42.0, -14.1, 14.1, 17.9, 19.5))                         # relief: J5 encoder plate swings under here
    b = b.union(box(sx - 7.0, xo + 3.0, -40.5, -14 + 0.01, 18, 24))           # side arm
    b = b.union(box(xo, xo + 3.0, -40.5, 20, 35.0, z_top + Hb + CLR + 3.0))   # outer wall (starts above the 46T gear and its hub)
    b = b.union(box(sx - 7.0, xo + 0.01, -40.5, -37.8, 18, z_top + Hb + CLR + 3.0))   # end wall (beyond the ear)
    # CP3: no roof. The J6 carrier's frame plate (link6 z 54.5 = link5 z 78.5, r up to 66 mm) swings over this cradle
    # when J6 turns, so everything here stays below link5 z 77.3. The servo is held by its two ears instead:
    # M3x8 self-tapping down through each ear into a ledge (ear position ASSUMED from MG996R_EAR; check on the coupon/servo).
    z_body_bot = z_top + Hb                                                    # inverted: body bottom is the top face
    ear_lo = z_body_bot - MG996R_EAR[2] - MG996R_EAR[1]                        # ear face toward the spline (faces down)
    y_end_far, y_end_near = -(Lb - MG996R_SHAFT_OFF), MG996R_SHAFT_OFF         # body ends along y (shaft at y = 0)
    ear_len = (MG996R_EAR[0] - Lb) / 2
    for (ya, yb, yh) in ((-37.8, y_end_far - CLR, y_end_far - ear_len / 2), (y_end_near + CLR, 20.0, y_end_near + ear_len / 2)):
        led = box(sx - Wb / 2, xo + 0.01, ya, yb, 24.0 if ya < 0 else 35.0, ear_lo - CLR)
        b = b.union(led).cut(cylz(M3_TAP / 2, ear_lo - CLR - 9.0, ear_lo, sx, yh))
    b = b.cut(box(30.0, 120.0, -60, 60, J6_PLATE_Z - 1.2, 200))                  # stay under the carrier plate's swing
    b = hub_holes(b, "J5", -h, +1)
    b = b.cut(magnet_pocket((h + 8.6 - MAGNET[1] - 0.2, 0, 0), (1, 0, 0), MAGNET[1] + 0.21))
    return b

@part("j6_gear_servo", "printed", "PLA", "54T m1 on the J6 servo horn (54:46, servo +/-51 deg = J6 +/-60 deg)")
def j6_gear_servo():
    return spur(J6_SERVO_GEAR_T, 6.0, 6.5).cut(cylz(3.2, -1, 8)).union(ring(6.0, 3.2, 6.0, 9.6))

# ------------------------------------------------------------------ LINK6 carrier + gripper
@part("j6_carrier", "printed", "PLA", "J6 rotating carrier: 46T gear, journal, gripper-servo cage, jaw rails")
def j6_carrier():
    c = cylz(7.5, -5.5, 1.01)                                                  # journal into the 6802 (link6 frame: z=0 at plate top)
    c = c.union(spur(J6_GEAR_T, 6.0, 0.1).rotate(V(0, 0, 0), V(0, 0, 1), J6_GEAR_PHASE).translate((0, 0, 1.0)))             # gear z [1, 7] (link5 z 25..31)
    Lb, Wb, Hb = MG996R
    z0 = GRIP_SERVO_Z0                                                         # servo bottom
    cage = box(-Wb / 2 - 2.7, Wb / 2 + 2.7, -(Lb - MG996R_SHAFT_OFF) - 2.7, MG996R_SHAFT_OFF + 2.7, z0 - 0.4, z0 + Hb).cut(
        box(-Wb / 2 - CLR, Wb / 2 + CLR, -(Lb - MG996R_SHAFT_OFF) - CLR, MG996R_SHAFT_OFF + CLR, z0 - CLR, z0 + Hb + 1))
    ez0, ez1 = z0 + MG996R_EAR[2] - CLR, z0 + MG996R_EAR[2] + MG996R_EAR[1] + 1.5          # ear slots at both ends
    cage = cage.cut(box(-Wb / 2 - CLR, Wb / 2 + CLR, -40, -(Lb - MG996R_SHAFT_OFF) + 0.01, ez0, ez1))
    cage = cage.cut(box(-Wb / 2 - CLR, Wb / 2 + CLR, MG996R_SHAFT_OFF - 0.01, 20, ez0, ez1))
    cage = cage.intersect(cylz(34.5, 0, 80))
    # CP3: with the servo 3 mm higher the cage walls must still reach down to the gear (z 7); below z0 they stay inside
    # r 23.5 so they clear the J5 reducer ring as J6 turns
    low = box(-Wb / 2 - 2.7, Wb / 2 + 2.7, -(Lb - MG996R_SHAFT_OFF) - 2.7, MG996R_SHAFT_OFF + 2.7, 6.9, z0 - 0.39).cut(
        box(-Wb / 2 - CLR, Wb / 2 + CLR, -(Lb - MG996R_SHAFT_OFF) - CLR, MG996R_SHAFT_OFF + CLR, 6.0, z0 + 1))
    cage = cage.union(low.intersect(cylz(23.5, 0, 80)))
    # (SERVO_GRIP_RZ = 0: +x was tried and fails - the servo ears then hit the J6 servo. See GRIP_SERVO_Z0 instead.)
    R90 = lambda s: s.rotate(V(0, 0, 0), V(0, 0, 1), SERVO_GRIP_RZ)
    c = c.union(R90(cage))
    # CP4: the servo pocket used to start at z 3.0 (left over from before the CP3 servo raise to z0 10.4). It cut 4 mm into the 46T gear
    # (z 1-7) and removed the teeth from 246 to 295 deg, slicing the tooth at 297 deg down to a 1.15 mm wall, and that tooth carries the
    # mesh at J6 +60. The pocket now starts above the gear, so the gear is a full 46T ring.
    c = c.cut(R90(box(-Wb / 2 - CLR, Wb / 2 + CLR, -(Lb - MG996R_SHAFT_OFF) - CLR, MG996R_SHAFT_OFF + CLR, 7.5, 30)))
    # frame plate + rails on top, z [54.5, 58]
    zf0, zf1 = 54.5, 58.0
    fr = box(-28, 28, -60, 60, zf0, zf1).cut(cylz(9.0, zf0 - 1, zf1 + 1))
    fr = fr.cut(ring(70.0, 36.0, zf0 - 1, zf0 + 0.8))                         # 0.8 mm underside relief: >= 1 mm over the J6 servo as it swings
    fr = fr.union(box(25.4 + SLIDE_CLR, 28.0, -60, 60, zf1 - 0.01, zf1 + 8.4)).union(box(-28.0, -25.4 - SLIDE_CLR, -60, 60, zf1 - 0.01, zf1 + 8.4))   # 0.3 mm sliding gap
    posts = box(-28, -18, -16, 16, z0 + Hb - 0.01, zf0 + 0.01).union(box(18, 28, -16, 16, z0 + Hb - 0.01, zf0 + 0.01))
    endw = box(-12.7, 12.7, MG996R_SHAFT_OFF + 2.7 - 0.01, MG996R_SHAFT_OFF + 2.7 + 3, z0, zf0 + 0.01)
    endw = endw.cut(box(-Wb / 2 - CLR, Wb / 2 + CLR, MG996R_SHAFT_OFF - 0.01, 20, ez0, ez1))      # ear slot
    posts = posts.union(R90(endw))
    return c.union(fr).union(posts).cut(cylz(7.5, z0 + Hb, zf1 + 1))

def jaw(side):
    """One jaw in the link6 frame with its pad face at y = 0 (the prismatic joint moves it to y = s).
    Rack (teeth toward the pinion) at x = RACK_X, an arm that passes over the pinion, and the finger."""
    s0 = 0.0
    zr0, zr1 = 58.2, 64.2                                                     # rack plane = pinion plane
    p = math.pi
    # CP4: standard m1 20 deg basic rack (tooth p/2 on the pitch line, addendum 1, dedendum 1.25; was 0.09 mm thinned and
    # off-centre). Gaps sit at y = k p, so a gap faces the pinion tooth at +x when the jaw is at y = 0 (pinion phase as placed).
    ystart = s0 - 17 * p
    ht, hr = p / 4 - math.tan(math.radians(20)), p / 4 + 1.25 * math.tan(math.radians(20))   # half widths at tip and root
    pts = [(RACK_X + 1.25, ystart)]
    for k in range(17):
        yc = ystart + (k + 0.5) * p
        pts += [(RACK_X + 1.25, yc - hr), (RACK_X - 1.0, yc - ht), (RACK_X - 1.0, yc + ht), (RACK_X + 1.25, yc + hr)]
    yend = ystart + 17 * p
    pts += [(RACK_X + 1.25, yend), (RACK_X + 2.5, yend), (RACK_X + 2.5, ystart)]   # closes behind the root line (no overlapping edges)
    rk = poly_prism(pts, zr0, zr1).union(box(RACK_X + 1.25 - 0.01, 25.4, ystart, s0 + 11.2, zr0, zr1))
    yf0 = s0 + 3.2
    arm = box(-10, 25.4, yf0, yf0 + 8, zr1 + CLR, zr1 + CLR + 6.0).union(box(RACK_X + 1.25, 25.4, yf0, yf0 + 8, zr1 - 0.01, zr1 + CLR + 0.01))
    fin = box(-10, 10, yf0, yf0 + 8, zr1 + CLR + 5.99, 96.0)
    j = rk.union(arm).union(fin)
    for zz in (72.0, 88.0):
        j = j.cut(cyly(M3_TAP / 2, yf0 - 1, yf0 + 5, 0, zz))                     # pad screws (M3 self-tapping, 2.5 pilot)
    return j

part("gripper_jaw", "printed", "PETG", "rack + finger; the second jaw is the same part turned 180 deg about z")(lambda: jaw(+1))

@part("gripper_pad", "printed", "PETG", "flexure pad, 3 mm, ribbed")
def gripper_pad():
    z0 = TOOL - 15.0
    p = box(-10, 10, 0, 3.0, z0, z0 + 30.0)
    for k in range(6):
        p = p.cut(box(-11, 11, -0.1, 1.0, z0 + 2 + 5 * k, z0 + 3.5 + 5 * k))
    return p

@part("gripper_pinion", "printed", "PETG", "38T m1 on the gripper servo horn")
def gripper_pinion():
    g = spur(PINION_T, 6.0, 0.1).translate((0, 0, 58.2))
    hub0 = GRIP_SERVO_Z0 + MG996R[2] + 1.1                                    # hub starts 1.1 mm above the servo top (CP3: servo raised 3 mm)
    return g.union(cylz(7.0, hub0, 58.21)).cut(cylz(3.2, hub0 - 2, 66))

# ------------------------------------------------------------------ CP4 restyle: cosmetic shells (orange accents, FM lettering only)
# Rounded stadium covers on the broad faces of the upper arm and forearm (the reference look: dark links with orange
# rounded side shells) and an accent band round the base drum. Non-structural 3.0 / 2.4 mm PLA held by M3x8 screws
# self-tapped into 2.5 mm pilots in the 3 mm link / drum walls (heads stay visible, like the reference's cap screws),
# over a modelled 0.2 mm gap. Nothing moves across these faces (checked by fm_interference / fm_limits).
SHELL_T = 3.0
UA_SHELL_SCREWS = [(0.0, 66.0), (0.0, 116.0)]
FA_SHELL_SCREWS = [(0.0, 45.0), (0.0, 63.0)]       # (y, z) on the forearm's +/-x faces
DRUM_BAND_SCREWS = [30.0, 150.0, 270.0]            # deg, z 73
def stadium_panel(x0, t, yc, zc, w, h, chamfer=0.8):
    """Panel normal +x from x0 to x0 + t; rounded-rectangle outline w (y) x h (z), end radius w/2 - 0.5."""
    p = cq.Workplane("YZ", origin=(x0, 0, 0)).center(yc, zc).rect(w, h).extrude(t)
    p = p.edges("|X").fillet(min(w, h) / 2 - 0.5)
    return p.faces(">X").edges().chamfer(chamfer)

@part("shell_upper_arm", "printed", "PLA", "cosmetic orange side shell, upper arm (x2, 2x M3x8 self-tapping each)")
def shell_upper_arm():
    x0 = 22.0 + CLR
    s = stadium_panel(x0, SHELL_T, 0.0, 94.5, 38.0, 73.0)          # z 58-131: the lower end clears turret_boss_ring and the turret deck to J2 +115 (z 31/38/48 hit them at 112.5-115)
    for (y, z) in UA_SHELL_SCREWS:
        s = s.cut(cylx(M3_CLR / 2, x0 - 1, x0 + SHELL_T + 1, y, z))
    return s.union(fm_text_x(x0 + SHELL_T, 0.0, 94.5, 14.0))

@part("shell_forearm", "printed", "PLA", "cosmetic orange side shell, forearm (x2, 2x M3x8 self-tapping each)")
def shell_forearm():
    x0 = 21.0 + CLR
    s = stadium_panel(x0, SHELL_T, 0.0, 54.0, 38.0, 32.0)          # z 38-70: starts 8 mm up the beam so J3 keeps +/-110 (shell at z 30 hit the upper arm at 112.5)
    for (y, z) in FA_SHELL_SCREWS:
        s = s.cut(cylx(M3_CLR / 2, x0 - 1, x0 + SHELL_T + 1, y, z))
    return s

@part("drum_band", "printed", "PLA", "cosmetic orange accent band round the top of the base drum (3x M3x8 self-tapping)")
def drum_band():
    b = ring(100.0 + CLR + 2.4, 100.0 + CLR, 68.0, 78.0)
    for a in DRUM_BAND_SCREWS:
        b = b.cut(cylx(M3_CLR / 2, 95.0, 106.0, 0.0, 73.0).rotate((0, 0, 0), (0, 0, 1), a))
    return b

def shell_pilots(part_, screws, x_face, wall=3.0):
    """2.5 mm self-tap pilots through a link's +/-x walls for the shell screws."""
    for sx in (1, -1):
        for (y, z) in screws:
            x_out = sx * x_face
            part_ = part_.cut(cylx(M3_TAP / 2, min(x_out, x_out - sx * (wall + 0.5)) - 0.01, max(x_out, x_out - sx * (wall + 0.5)) + 0.01, sx * y, z))
    return part_

def fm_text_x(x0, yc, zc, size, height=0.8):
    """Raised FM on a face whose normal is +x."""
    return cq.Workplane("YZ", origin=(x0 - 0.01, 0, 0)).center(yc, zc).text("FM", size, height + 0.01, kind="bold", halign="center", valign="center")

# ------------------------------------------------------------------ FM end caps (branding where the reference shows it)
def end_cap(r, t=2.0):
    """Solid disc (prints FM-side up with no bridging); glue on with CA or double-sided foam tape."""
    return cylz(r, 0, t).union(fm_text(t, r * 0.95, 1.0))
part("fm_cap_30", "printed", "PLA", "joint end cap, raised FM 1 mm (two-colour optional)")(lambda: end_cap(30))
part("fm_cap_20", "printed", "PLA", "joint end cap, raised FM 1 mm")(lambda: end_cap(17.5))

# ------------------------------------------------------------------ test + calibration (separate files, not in the arm)
def _label(c, x, y, z, txt, size=3.0):
    return c.cut(cq.Workplane("XY").workplane(offset=z - 0.6).center(x, y).text(txt, size, 1.0, halign="center", valign="center"))

@part("calibration_coupon", "printed", "PLA/PETG", "fit coupon: 6802/608 seats, journals, pins (vertical + sideways), hex, inserts, clearance, magnet, elephant foot")
def coupon():
    """Print once in PLA and once in PETG with the real profile (>= 4 walls), before anything else (DFP section J)."""
    T = 8.0
    c = box(0, 206, 0, 108, 0, T)
    # row 1: 6802 seats (7 deep over a 1 mm lip) and 10 mm A/F hex sockets
    for k, d in enumerate([23.95, 24.05, 24.15, 24.25]):
        x = 16 + 30 * k
        c = c.cut(cylz(d / 2, 1.0, T + 1, x, 17)).cut(cylz(10.0, -1, 1.1, x, 17))
        c = _label(c, x, 3.2, T, f"{d:.2f}", 2.6)
    for k, e in enumerate([0.05, 0.10, 0.15]):
        x = 136 + 24 * k; R = (5.0 + e) / math.cos(math.radians(30))
        hx = [(R * math.cos(math.radians(60 * i)), R * math.sin(math.radians(60 * i))) for i in range(6)]
        c = c.cut(poly_prism([(x + a, 17 + b) for a, b in hx], -1, T + 1))
        c = _label(c, x, 3.2, T, f"+{e:.2f}", 2.6)
    # row 2: 608 seats and 15 mm journals (posts the 6802 inner ring presses onto)
    for k, d in enumerate([21.95, 22.05, 22.15, 22.25]):
        x = 16 + 28 * k
        c = c.cut(cylz(d / 2, 1.0, T + 1, x, 46)).cut(cylz(9.0, -1, 1.1, x, 46))
        c = _label(c, x, 32.0, T, f"{d:.2f}", 2.6)
    for k, d in enumerate([15.00, 15.05, 15.10, 15.15]):
        x = 130 + 22 * k
        c = c.union(cylz(d / 2, T - 0.01, T + 6.0, x, 46))
        c = _label(c, x, 32.0, T, f"{d:.2f}", 2.6)
    # row 3: vertical 6 mm pin holes, M3 insert holes (7 deep), magnet pockets, 10 mm clearance holes
    for k, d in enumerate([5.8, 5.9, 6.0, 6.1, 6.2, 6.3]):
        x = 9 + 11 * k
        c = c.cut(cylz(d / 2, -1, T + 1, x, 70))
        c = _label(c, x, 62.5, T, f"{d:.1f}", 2.4)
    for k, d in enumerate([3.70, 3.85, 4.00, 4.15]):
        x = 80 + 11 * k
        c = c.cut(cylz(d / 2, T - 7.0, T + 1, x, 70))
        c = _label(c, x, 62.5, T, f"{d:.2f}", 2.2)
    c = c.cut(magnet_pocket((128, 70, T - 2.2), (0, 0, 1), 2.21)).cut(cylz(2.7, T - 2.2, T + 1, 140, 70))
    c = _label(c, 128, 62.5, T, "5.3r", 2.2); c = _label(c, 140, 62.5, T, "5.4", 2.2)
    for k, d in enumerate([10.2, 10.3, 10.4]):
        x = 158 + 16 * k
        c = c.cut(cylz(d / 2, -1, T + 1, x, 70))
        c = _label(c, x, 62.5, T, f"{d:.1f}", 2.4)
    # row 4: 14 mm wall with sideways holes (pin round / teardrop / flat teardrop, M3 insert 3.85 / 4.00) and M4 inserts from the top
    c = c.union(box(0, 100, 84, 100, T - 0.01, 14.0))
    c = c.cut(cyly(3.05, 83, 101, 9, 7)).cut(teardrop(3.05, (23, 83, 7), (0, 1, 0), 18, (0, 0, 1))).cut(teardrop(3.05, (37, 83, 7), (0, 1, 0), 18, (0, 0, 1), flat=True))
    c = c.cut(teardrop(1.925, (50, 83.99, 7), (0, 1, 0), 7.0, (0, 0, 1))).cut(teardrop(2.0, (60, 83.99, 7), (0, 1, 0), 7.0, (0, 0, 1)))
    for k, d in enumerate([5.50, 5.65, 5.80, 5.95]):
        c = c.cut(cylz(d / 2, 14.0 - 11.0, 15, 70 + 8.5 * k, 92))
    for (x, t) in [(9, "O"), (23, "TD"), (37, "FT"), (50, "3.85"), (60, "4.0")]:
        c = _label(c, x, 104.0, T, t, 2.4)
    for k, d in enumerate([5.50, 5.65, 5.80, 5.95]):
        c = _label(c, 70 + 8.5 * k, 104.0, T, f"{d:.2f}"[1:] if d < 10 else f"{d}", 2.0)
    c = _label(c, 85, 76.5, T, "M4", 2.4)
    # male 10 mm A/F hex peg, printed like the journal
    c = c.union(poly_prism([(115 + a, 94 + b) for a, b in HEX_IN], T - 0.01, T + 8.0))
    # loose 10 mm peg for the clearance holes, held by two 1 mm break-off tabs
    c = c.union(cylz(5.0, 0, 12.0, 140, 120)).union(box(139.5, 140.5, 107.9, 115.2, 0, 1.0))
    # elephant-foot gauge 25 x 25 x 10 (measure bottom minus top), break-off tab
    c = c.union(box(165, 190, 112, 137, 0, 10.0)).union(box(176.5, 177.5, 107.9, 112.1, 0, 1.0))
    c = c.union(fm_text(T, 8, 0.6, 190, 96))
    return c

# CP4 gearbox coupon (B4): the cycloid fits that the main coupon does not cover, at the real disc thickness (6 mm).
def _lobe_ring_sector(sz, nlobe=5, band=5.0, base=2.0, h=CYC_T):
    """Ring band R .. R + band with nlobe ring lobes (exact CAD lobes), centred on +y, ring centre at the origin."""
    c = CYC[sz]; R = c["R"]; pit = 2 * math.pi / CYC_N; a0 = math.pi / 2 - (nlobe / 2) * pit; a1 = math.pi / 2 + (nlobe / 2) * pit
    arc = lambda r, a, b, n=40: [(r * math.cos(a + (b - a) * i / n), r * math.sin(a + (b - a) * i / n)) for i in range(n + 1)]
    sec = poly_prism(arc(R + band, a0, a1) + list(reversed(arc(R - c["rp"] - 1.0, a0, a1))), 0, base + h)
    sec = sec.cut(cylz(R, base, base + h + 1))
    for k in range(nlobe):
        a = a0 + (k + 0.5) * pit
        sec = sec.union(cylz(c["rp"], base - 0.01, base + h, R * math.cos(a), R * math.sin(a)))
    return sec

@part("calibration_coupon_gearbox", "printed", "PLA", "gearbox coupon: 5-lobe L ring sector, disc seats 23.85-24.05, disc pin holes, cam pegs, keyed hex socket")
def coupon_gearbox():
    T = 2.0; H = CYC_T
    c = box(0, 112, 0, 92, 0, T)
    # row 1: disc 6802 grip seats in 3 mm rings, 6 mm tall like the disc (nominal SEAT_6802_GRIP 23.95)
    for k, d in enumerate([23.85, 23.95, 24.05]):
        x = 18 + 32 * k
        c = c.union(ring(d / 2 + 3.0, d / 2, T - 0.01, T + H).translate((x, 20, 0))).cut(cylz(d / 2 - 1.5, -1, T + 1, x, 20))
        c = _label(c, x, 2.5, T, f"{d:.2f}", 2.2)
    # row 2: disc output-pin holes for the 6 mm pins (CP5 nominal 6 + 2e + 2 x CYC_PIN_CLR: S 7.70, L 7.80; 7.90 / 8.00 = the looser CP4 fits) in a 6 mm pad
    c = c.union(box(4, 58, 44, 58, T - 0.01, T + H))
    for k, d in enumerate([7.70, 7.80, 7.90, 8.00]):
        x = 10.5 + 13.5 * k
        c = c.cut(cylz(d / 2, -1, T + H + 1, x, 51))
        c = _label(c, x, 40.5, T, f"{d:.2f}", 2.2)
    # row 2 right: eccentric cam pegs (6802 inner ring on the printed cam; nominal 15.00)
    for k, d in enumerate([14.95, 15.00, 15.05]):
        x = 68 + 16.5 * k
        c = c.union(cylz(d / 2, T - 0.01, T + 5.0, x, 51))
        c = _label(c, x, 40.5, T, f"{d:.2f}", 2.2)
    # row 3: 5-lobe L ring sector (exact CAD lobes, open chamber toward the centre) + keyed front-hex socket on a -e cam
    c = c.union(_lobe_ring_sector("L").translate((34, 44, 0)))
    cx, cy = 92, 76
    cam = cylz(7.5, T - 0.01, T + H, cx - CYC["L"]["e"], cy)
    cam = cam.cut(poly_prism([(cx + a, cy + b) for a, b in HEX_OUT_F], T + H - 4.2, T + H + 1)).cut(cylz(PIN_PRESS / 2, -1, T + H + 1, cx, cy))
    c = c.union(cam)
    c = _label(c, 92, 87.5, T, "KEY", 2.2)
    c = c.union(fm_text(T, 6, 0.6, 9, 84))
    return c

@part("calibration_coupon_lobe_disc", "printed", "PLA", "gearbox coupon: 4-lobe L disc sector (exact CAD profile) + keyed male front hex")
def coupon_lobe_disc():
    c = CYC["L"]; pit = 2 * math.pi / (CYC_N - 1)
    d = cyc_disc("L")
    a0 = math.pi / 2 - 2 * pit; a1 = math.pi / 2 + 2 * pit
    wedge = poly_prism([(0, 0)] + [(40 * math.cos(a0 + (a1 - a0) * i / 30), 40 * math.sin(a0 + (a1 - a0) * i / 30)) for i in range(31)], -1, CYC_T + 1)
    s = d.intersect(wedge).intersect(ring(40, c["R"] - 14.0, -1, CYC_T + 1))
    s = s.union(poly_prism([(a, c["R"] - 8.5 + b) for a, b in HEX_IN_F], CYC_T - 0.01, CYC_T + 4.0))   # male keyed hex (same as the journal's)
    return s

@part("calibration_coupon_6807", "printed", "PLA/PETG", "6807 fit coupon: 4 seat rings (8 deep + 1 mm lip, 3 mm wall) and 4 journals for the inner ring")
def coupon_6807():
    c = box(4, 228, 51, 59, 0, 2.0)                                            # spine with the size labels
    for k, d in enumerate([46.95, 47.05, 47.15, 47.25]):
        x = 30 + 56 * k
        r = cylz(d / 2 + 3.0, 0, 9.0, x, 24).cut(cylz(d / 2, 1.0, 10, x, 24)).cut(cylz(20.5, -1, 2, x, 24))
        c = c.union(r).union(box(x - 3, x + 3, 24 + d / 2 + 2.0, 51.01, 0, 2.0))
        c = _label(c, x - 13, 55, 2.0, f"{d:.2f}", 3.0)
    for k, d in enumerate([35.00, 35.05, 35.10, 35.15]):
        x = 30 + 56 * k
        post = cylz(21.0, 0, 2.0, x, 84).union(cylz(d / 2, 1.99, 10.0, x, 84)).cut(cylz(13.5, -1, 11, x, 84))
        c = c.union(post).union(box(x - 3, x + 3, 58.99, 84 - 20.0, 0, 2.0))
        c = _label(c, x + 13, 55, 2.0, f"{d:.2f}", 3.0)
    return c

@part("test_caddy_2lb", "printed", "PETG", "cup for 907 g of coins/sand + a 30 mm handle block the gripper holds")
def test_caddy():
    cup = cylz(45, 0, 110).cut(cylz(42.6, 2.4, 111))
    lid = box(-45, 45, -15, 15, 107, 110).intersect(cylz(44.9, 100, 120))
    handle = box(-15, 15, -15, 15, 110, 150).cut(box(-17, 17, -9, 9, 118, 142))
    return cup.union(lid).union(handle)

@part("control_box_base", "printed", "PETG", "holds relay+ULN2003, LM2596 5 V, fuse holder, RS-485, Nano; DC jack and GX16 on the back")
def control_box_base():
    b = box(0, 160, 0, 110, 0, 55).cut(box(2.4, 157.6, 2.4, 107.6, 2.4, 60))
    b = b.cut(teardrop(8.1, (40, -1, 28), (0, 1, 0), 4, (0, 0, 1), flat=True)).cut(teardrop(5.6, (80, -1, 28), (0, 1, 0), 4, (0, 0, 1), flat=True))   # GX16-8 (16 mm) and DC-099 jack (11 mm hole).cut(box(110, 122, -1, 3, 20, 32))
    for (x, y) in [(5, 5), (155, 5), (5, 105), (155, 105)]:
        b = b.union(cylz(4, 0, 55, x, y)).cut(cylz(INS_M3x10[0] / 2, 55 - INS_M3x10[1], 56, x, y))   # M3x10 inserts, lid M3x12
    return b

@part("control_box_lid", "printed", "PETG", "22 mm E-stop hole, raised FM")
def control_box_lid():
    l = box(0, 160, 0, 110, 0, 3).cut(cylz(11.2, -1, 4, 50, 55))
    for (x, y) in [(5, 5), (155, 5), (5, 105), (155, 105)]:
        l = l.cut(cylz(M3_CLR / 2, -1, 4, x, y))
    return l.union(fm_text(3, 30, 1.0, 115, 55))

@part("plank_foot", "printed", "PETG", "4x under the plank corners: M4 nut trap keeps bolt heads off the desk")
def plank_foot():
    f = cylz(12, 0, 12).cut(cylz(M4_CLR / 2, -1, 13))
    hexn = [(4.1 * math.cos(math.radians(60 * k + 30)), 4.1 * math.sin(math.radians(60 * k + 30))) for k in range(6)]
    return f.cut(poly_prism(hexn, -1, 3.6))

NOT_IN_ARM = ["calibration_coupon", "calibration_coupon_6807", "calibration_coupon_gearbox", "calibration_coupon_lobe_disc", "test_caddy_2lb", "control_box_base", "control_box_lid", "plank_foot"]

# ================================================================== PLACEMENT
I = np.eye(4)
# base
place("base_floor", "base_floor", "base", I)
place("base_drum", "base_drum", "base", I)
place("drum_band", "drum_band", "base", I)
place("turret_post", "turret_post", "base", I)
place("turret_clamp_ring", "turret_clamp_ring", "base", I)
place("Encoder_AS5600_J1", "Encoder_AS5600_board", "base", Tm(0, 0, J1_Z + 40.2 + 1.2 + CLR) @ Rz(0) @ Rx(0))
place("Motor_J1", "Motor_17HS16-2004S", "base", Tm(BELT_C["J1"], 0, J1_Z - 5 - CLR))
place("Pulley_GT2_20T_owned_J1", "Pulley_GT2_20T_owned", "base", Tm(BELT_C["J1"], 0, J1_Z + 0.5))
for k, a in enumerate((152.0 + 4, -152.0 - 4)):
    # switch body tangential at r 52 (lever not modelled); cam tab reaches it at about +/-150 deg
    place(f"Switch_V153_J1_{k}", "Switch_V153", "base", Rz(a) @ Tm(52.0 + V153[1] / 2, 0, J1_Z + CLR))
# link1 turret
place("Bearing_6807_lower", "Bearing_6807", "link1", Tm(0, 0, 17.0))
place("Bearing_6807_upper", "Bearing_6807", "link1", Tm(0, 0, 33.0))
place("turret_bearing_spacer", "turret_bearing_spacer", "link1", I)
place("j1_pulley_120T", "j1_pulley_120T", "link1", I)
place("turret_base", "turret_base", "link1", I)
place("turret_boss_ring", "turret_boss_ring", "link1", I)
place("Magnet_J1", "Magnet_5x2_diametric", "link1", Tm(0, 0, 45.6))
place("Belt_GT2_280mm_J1", "Belt_GT2_280mm_J1", "base", I)
place("turret_cheek_idle_J2", "turret_cheek_idle_J2", "link1", I)
place("Bearing_6802_J2_idle", "Bearing_6802", "link1", Tm(0, L_h["J2"] + CLR + 1.5, J2_DZ) @ Rx(-90))
place("Encoder_AS5600_J2", "Encoder_AS5600_board", "link1", Tm(0, SPRING_Y + 2.8 + CLR, J2_DZ) @ Rx(90))
place("spring_idler_top", "spring_idler", "link1", Tm(0, SPRING_Y - 1.2, J2_DZ - SPRING_B) @ Rx(-90))
place("spring_idler_low", "spring_idler", "link1", Tm(LOW_IDLER[0], SPRING_Y - 1.2, LOW_IDLER[1]) @ Rx(-90))
place("spring_idler_bracket_low", "spring_idler_bracket_low", "link1", I)
place("spring_anchor", "spring_anchor", "link1", I)
place("spring_idler_bracket", "spring_idler_bracket", "link1", I)
place("fm_cap_J2", "fm_cap_30", "link1", Tm(0, SPRING_Y + 2.8 + CLR + 3.0 + CLR, J2_DZ) @ Rx(-90))
# springs: free length 115; zero-pose stretch = |b - a|
s_zero = abs(SPRING_B - SPRING_A)
xa = -193.0
for k, (y, z) in enumerate(SPRING_ROWS):
    place(f"Spring_ext_J2_{k}", "Spring_ext_1.2x10x115", "link1", Tm(xa + 2.0, y, z) @ Ry(90))
place("spring_yoke", "spring_yoke", "link1", Tm(xa + 2.0 + SPRING[1] + s_zero + 0.5, 0, 0))

# reducers
for j in RED_TEETH:
    parent = JOINT[j][1]; M = red_T(j); sz = RED_SIZE[j]; c = CYC[sz]; L = cyc_len(c["ndisc"])
    place(f"{j}_cheek_drive", f"{j}_cheek_drive", parent, M)
    place(f"{j}_motor_bracket", f"{j}_motor_bracket", parent, M)
    place(f"{j}_ring", f"cyc{sz}_ring", parent, M)
    place(f"Bearing_6802_{j}_input", "Bearing_6802", parent, M @ Tm(0, 0, 0.0))   # CP3: z 0..5, backed by the cheek (ring lip removed)
    place(f"{j}_input_journal", f"cyc{sz}_input_journal", parent, M)   # rotates with the motor (parent side for CAD)
    place(f"{j}_input_front", f"cyc{sz}_input_front", parent, M)
    place(f"{j}_pulley", f"pulley_{RED_TEETH[j]}T_{j}", parent, M)
    place(f"Pin_6x30_{j}_axle", "Pin_6x30", parent, M @ Tm(0, 0, (L["discs"][0][1] + 6) - 30))
    for i, (z0, z1) in enumerate(L["discs"]):
        sgn = 1 if i == 0 else -1
        Md = M @ Tm(sgn * c["e"], 0, z0) @ (Rz(180) if i == 1 else I)
        place(f"{j}_disc{i+1}", f"cyc{sz}_disc", parent, Md)
        place(f"Bearing_6802_{j}_cam{i+1}", "Bearing_6802", parent, M @ Tm(sgn * c["e"], 0, z0 + 0.5))
    child = JOINT[j][2]
    # flange + its bearing + pins belong to the child (they turn with it); expressed in child frame at zero pose
    place(f"{j}_flange", f"cyc{sz}_flange", "@" + j, M @ Tm(0, 0, L["flange"][0]))
    place(f"Bearing_6802_{j}_flange", "Bearing_6802", parent, M @ Tm(0, 0, L["flange"][0]))
    for i, (x, y) in enumerate(bolt_circle(c["pin_r"], 4, 45)):
        place(f"Pin_6x30_{j}_{i}", "Pin_6x30", "@" + j, M @ Tm(x, y, 6.5))
    mx, my = MOTOR_XY[j]
    place(f"Motor_{j}", f"Motor_{MOTOR_MODEL[j]}", parent, M @ Tm(mx, my, MOTOR_FACE_Z))
    place(f"Pulley_GT2_20T_owned_{j}", "Pulley_GT2_20T_owned", parent, M @ Tm(mx, my, PULLEY_Z[0] - 8.0))
    place(f"Belt_{j}", f"Belt_GT2_{BELTS[j][0]}mm_{j}", parent, M)

# link2 upper arm
place("upper_arm", "upper_arm", "link2", I)
place("shell_upper_arm_a", "shell_upper_arm", "link2", I)
place("shell_upper_arm_b", "shell_upper_arm", "link2", Rz(180))
place("j3_encoder_bracket", "j3_encoder_bracket", "link2", I)
place("j2_spring_crank", "j2_spring_crank", "link2", I)
place("Magnet_J2", "Magnet_5x2_diametric", "link2", Tm(0, SPRING_Y - 1.4 - MAGNET[1] - 0.0, 0) @ Rx(-90))
place("Bearing_6802_J3_idle", "Bearing_6802", "link2", Tm(0, -(L_h["J3"] + CLR + 1.5), A2) @ Rx(90))
place("Encoder_AS5600_J3", "Encoder_AS5600_board", "link2", Tm(0, -(L_h["J3"] + CLR + 8.0 + 6.1 - 0.2), A2) @ Rx(-90))
place("fm_cap_J3", "fm_cap_30", "link2", Tm(0, -(L_h["J3"] + CLR + 8.0 + 7.6 + CLR), A2) @ Rx(90))
# link3 forearm
place("forearm", "forearm", "link3", I)
place("shell_forearm_a", "shell_forearm", "link3", I)
place("shell_forearm_b", "shell_forearm", "link3", Rz(180))
place("Magnet_J3", "Magnet_5x2_diametric", "link3", Tm(0, -(L_h["J3"] + 8.4), 0) @ Rx(-90))
place("Bearing_608_J4_idle", "Bearing_608", "link3", Tm(0, 33.7 + 8.0 + CLR + 0.5, D4) @ Rx(-90))
place("Encoder_AS5600_J4", "Encoder_AS5600_board", "link3", Tm(0, 33.7 + 16.2 + 4.5 + 1.4, D4) @ Rx(90))
place("fm_cap_J4", "fm_cap_20", "link3", Tm(0, 33.7 + 16.2 + 7.6 + CLR, D4) @ Rx(-90))
# link4 wrist frame
place("wrist_frame", "wrist_frame", "link4", I)
place("Magnet_J4", "Magnet_5x2_diametric", "link4", Tm(0, 33.7 + 8.0 + 8.4 - MAGNET[1], 0) @ Rx(-90))
place("Encoder_AS5600_J5", "Encoder_AS5600_board", "link4", Tm(37.8, 0, D5) @ Ry(-90))
place("Bearing_608_J5_idle", "Bearing_608", "link4", Tm(L_h["J5"] + CLR + 0.2 + 0.5, 0, D5) @ Ry(90))
# link5 wrist yaw body
place("wrist_yaw_body", "wrist_yaw_body", "link5", I)
place("Magnet_J5", "Magnet_5x2_diametric", "link5", Tm(L_h["J5"] + 8.6 - MAGNET[1], 0, 0) @ Ry(90))
place("Bearing_6802_J6", "Bearing_6802", "link5", Tm(0, 0, 18.5))
place("Servo_MG996R_J6", "Servo_MG996R", "link5", Tm(J6_CD, 0, 31.0 + 4.0 + CLR) @ Rx(180) @ Rz(-90))
place("j6_gear_servo", "j6_gear_servo", "link5", Tm(J6_CD, 0, 25.0) @ Rz(180.0 / J6_SERVO_GEAR_T - J6_GEAR_PHASE * J6_GEAR_T / J6_SERVO_GEAR_T))
# link6 carrier and gripper
place("j6_carrier", "j6_carrier", "link6", I)
place("Servo_MG996R_grip", "Servo_MG996R", "link6", Tm(0, 0, GRIP_SERVO_Z0 + MG996R[2]) @ Rz(90 + SERVO_GRIP_RZ))
place("gripper_pinion", "gripper_pinion", "link6", Rz(math.degrees(GRIP_LIMITS[0] / (PINION_T / 2.0))))   # tooth phase matches the jaws at the closed-limit pose (grip 5 mm)
place("gripper_jaw_l", "gripper_jaw", "jaw_l", I)
place("gripper_jaw_r", "gripper_jaw", "jaw_r", Rz(180))
place("gripper_pad_l", "gripper_pad", "jaw_l", I)
place("gripper_pad_r", "gripper_pad", "jaw_r", Rz(180))

@part("turret_bearing_spacer", "printed", "PLA", "between the two 6807 outer rings")
def turret_bearing_spacer():
    return ring(SEAT_6807 / 2 - 0.25, 20.5, 24.2, 32.8)

@part("Switch_V153", "purchased", "mixed", "owned V-153-1C25 (body only, lever not modelled)")
def switch_v153():
    L, Wd, H, P = V153
    return box(-Wd / 2, Wd / 2, -L / 2, L / 2, 0, H)

TOOL0 = ("link6", Tm(0, 0, TOOL))

@part("Belt_GT2_280mm_J1", "purchased", "rubber", "owned closed loop 280 mm x 6 mm")
def belt_j1():
    return belt_loop((0, 0), gt2_pd(120) / 2 - 0.254, (BELT_C["J1"], 0), gt2_pd(20) / 2 - 0.254, J1_Z + 9.0, J1_Z + 15.0)
