"""FM-6 desktop arm - every driving dimension in one place (mm, degrees).

Edit a number here, then run `python build_all.py` to regenerate every STEP,
the URDF and the SolidWorks mate table. Values marked ASSUMED are not on a
datasheet we could open; measure the real part before printing.
"""
import math

# ---------------- kinematics (zero pose = arm straight up) ----------------
J1_Z = 80.0          # J1 frame: top of the base deck (world z, from the bottom of the base floor)
J2_DZ = 90.0         # J1 frame -> J2 axis (world z of J2 = 170)
A2 = 175.0           # J2 -> J3 (upper arm)
D4 = 115.0          # J3 -> J4 (forearm)
D5 = 60.0           # J4 -> J5 (wrist offset)
SERVO_GRIP_RZ = 0.0            # gripper servo orientation in the carrier (long end toward -y)
GRIP_SERVO_Z0 = 10.4           # gripper servo bottom in the link6 frame (CP3: was 7.4; +3 mm so the servo and cage clear the J5 ring at J6 +/-60)
J6_PLATE_Z = 24.0 + 54.5      # link5 z of the underside of the J6 carrier frame plate (carrier zf0 54.5)
D6_J6 = 24.0         # J5 -> J6 carrier frame (top of the J6 bearing plate)
TOOL = 80.0          # J6 frame -> pad centre (tool0); J4 -> tool0 = 60 + 24 + 80 = 164
REACH = A2 + D4 + D5 + D6_J6 + TOOL      # 454 mm

# software limits (deg). Hard stops / switches sit 5 deg beyond. Set from the interference pose scan.
LIMITS = {"J1": (-150, 150), "J2": (-80, 110), "J3": (-110, 110),   # CP3: from fm_limits.py (docs/verification/joint_travel.json), 5 deg inside first contact; J1 kept at +/-150 for the cable twist
          "J4": (-70, 85), "J5": (-95, 70), "J6": (-60, 60)}
GRIP_LIMITS = (5.0, 45.0)      # each jaw, mm from the centre line (opening 10-90 mm)
VEL = {"J1": 30, "J2": 18, "J3": 30, "J4": 45, "J5": 45, "J6": 60}   # deg/s (CP2, approved)

# ---------------- printing / fits ----------------
CLR = 0.2            # modelled gap at every bolted or static face (repo checker wants >= 0.15)
SLIDE_CLR = 0.3      # moving/sliding clearance per side (gripper jaw rails), DFP T16
# Bearing fits (DFP skill T17: grip the ring that turns relative to its load; tune every one on the coupon)
SEAT_6802 = 24.05    # snug seat for a 24 mm OD bearing (outer ring stationary vs load)
SEAT_6802_GRIP = 23.95   # grip seat: cycloid discs (outer ring turns vs the cam load). Lightest grip that passes the coupon
JOURNAL_15_GRIP = 15.08  # input journal under the input 6802 (inner ring turns vs belt pull): 15.05-15.10 on the coupon
POST_35_GRIP = 35.08     # turret post under the 6807s (inner ring turns vs the arm moment): 35.05-35.10 on the coupon
SEAT_6807 = 47.05
SEAT_608 = 22.05
PIN_PRESS = 5.9      # 6 mm steel pin pressed into printed part
PIN_SLIP = 6.3
# Heat-set inserts (INCLY; OD 4.2 mm M3 / 6 mm M4). Depth = insert length + 1 mm (CNC Kitchen, T20).
# Hole dia is the tracker value; the coupon tests M3 3.70/3.85/4.00/4.15 and M4 5.50/5.65/5.80/5.95.
INS_M3 = (4.0, 7.0)    # M3x6 inserts (default)
INS_M3x4 = (4.0, 5.0)  # M3x4 inserts (6 mm deck, S-ring back wall)
INS_M3x8 = (4.0, 9.0)  # M3x8 inserts (owned 30)
INS_M3x10 = (4.0, 11.0)  # M3x10 inserts (owned 30)
INS_M4 = (5.8, 11.0)   # M4x10 inserts
MIN_FLOOR = 1.3        # CP3 repo check: blind insert holes leave >= 1.3 mm floor (repo checker min wall 1.2)
def ins_depth(ins, t):
    """Insert hole depth: length + 1 (DFP), but never closer than MIN_FLOOR to the far face of a t-thick wall."""
    return min(ins[1], t - MIN_FLOOR)
M3_TAP = 2.5           # self-tapping M3 pilot (tracker tap drill)
M3_CLR, M4_CLR = 3.4, 4.5

# ---------------- cycloid reducers (L = J2/J3 two-disc, S = J4/J5 one-disc) ----------------
CYC_N = 26           # ring lobes; disc has 25 lobes -> 25:1
CYC_T = 6.0          # disc thickness
CYC_CLR = 0.16       # CP4: disc-to-lobe equidistant clearance (was 0.20). Lost motion scales with it (GEARBOX_VERIFICATION.md); >= 0.15 repo gap
CYC_PIN_CLR = 0.10   # CP5: radial clearance of the 6 mm output pins in the disc holes beyond 2e (CP4 0.16, CP3 0.20): hole = 6 + 2e + 2 x 0.10.
                     # The pins are steel (a 'pin' to the repo checker, so the 0.15 printed-gap floor does not apply) and the pins were 55 %
                     # of the lost motion. Holes print ~0.05 mm small per side, so ~0.05 is left; the gearbox coupon has 7.70-8.00 to pick from.
CYC = {
    # R lobe pitch radius, rp lobe radius, e eccentricity (lambda = e*N/R = 0.743 / 0.750, profiles checked loop-free)
    # CP4: L was rp 2.5, e 0.90 (lambda 0.836): the disc lobe tip had a 0.19 mm convex radius, a near-cusp a 0.4 mm nozzle can't
    # print. rp 2.25, e 0.80 gives 1.06 mm (S: 1.02). Same housing, bearings, pins, pin circle and 0.16 clearances.
    "L": dict(R=28.0, rp=2.25, e=0.80, OD=84.0, bolt_r=45.0, lug_d=12.0, pin_r=18.2, fl_d=70.0, ins_r=28.0, ndisc=2, bolts="front"),   # DFP: bolts on 4 external lugs (counterbore wall was 0.4 mm)
    "S": dict(R=26.0, rp=2.0, e=0.75, OD=66.0, bolt_r=29.0, pin_r=17.6, fl_d=48.0, ins_r=20.0, ndisc=1, bolts="back"),   # DFP: insert walls >= 2 mm
}
CYC_FLANGE_T = 8.0

def cyc_len(ndisc):
    """Axial layout of a reducer, local z from the housing back face."""
    zf = 6.0 + ndisc * (CYC_T + 0.5) + 0.3
    return dict(back=(0.0, 6.0), discs=[(6.5 + i * (CYC_T + 0.5), 6.5 + i * (CYC_T + 0.5) + CYC_T) for i in range(ndisc)],
                flange=(zf, zf + CYC_FLANGE_T), ring_end=zf + CYC_FLANGE_T - 0.3, out_face=zf + CYC_FLANGE_T)

# pulley plane (local z of the reducer): teeth between these
PULLEY_Z = (-16.75, -9.75)   # DFP: moved 0.75 mm away from the cheek to make room for the 45 deg cone top flange
CHEEK_T = 8.0        # cheek plate behind the housing: z [-8.2, -0.2]
MOTOR_FACE_Z = -32.0 # motor face plane (motor body further out)

# ---------------- GT2 belt stages (Finn's owned loops) ----------------
def gt2_pd(z):
    return 2.0 * z / math.pi
def gt2_belt_length(C, z1, z2):
    """Exact pitch length of an open two-pulley loop: L = 2 C cos(b) + pi (D + d) / 2 + b (D - d), sin(b) = (D - d) / 2C."""
    D, d = gt2_pd(z2), gt2_pd(z1)
    b = math.asin((D - d) / (2 * C))
    return 2 * C * math.cos(b) + math.pi * (D + d) / 2 + b * (D - d)
def gt2_center(L, z1, z2):
    """Exact centre distance for a closed GT2 loop of pitch length L (mm): bisection on gt2_belt_length to 1e-9 mm.
    CP4: was the usual closed-form approximation (up to 0.0x mm off at high ratios)."""
    D, d = gt2_pd(z2), gt2_pd(z1)
    lo, hi = (D - d) / 2 + 1e-9, L / 2
    for _ in range(200):
        mid = (lo + hi) / 2
        if gt2_belt_length(mid, z1, z2) < L: lo = mid
        else: hi = mid
    return (lo + hi) / 2
BELTS = {   # joint: (loop length, motor teeth, driven teeth)
    "J1": (280, 20, 120), "J2": (300, 20, 100), "J3": (200, 20, 60),
    "J4": (158, 20, 40), "J5": (122, 20, 30)}
BELT_C = {j: gt2_center(*v) for j, v in BELTS.items()}

# ---------------- purchased parts (VERIFIED unless marked) ----------------
NEMA_W = 42.3
IC_N = 21             # CP6 inline gearbox ring lobes (20:1); fm_inline_cycloid.IC["N"] must match (fm_inline_check asserts)
NEMA_L = {"17HS16-2004S": 40.0, "17HS13-1334S": 34.0, "17HS08-1004S": 21.5}
NEMA_SHAFT = {"17HS16-2004S": 23.0, "17HS13-1334S": 24.0, "17HS08-1004S": 20.0}   # 17HS13 shaft length ASSUMED (datasheet PDF refused download)
NEMA_HOLE = 31.0
NEMA_BOSS = (22.0, 2.0)
B6802 = (24.0, 15.0, 5.0); B6807 = (47.0, 35.0, 7.0); B608 = (22.0, 8.0, 7.0)
PIN = (6.0, 30.0)
MG996R = (40.7, 19.7, 42.9)      # VERIFIED body
MG996R_SHAFT_OFF = 10.2          # ASSUMED: output spline 10.2 mm from the near end (measure)
MG996R_EAR = (54.5, 2.5, 29.5)   # ASSUMED: ear span, thickness, height of ear underside above body bottom
J6_GEAR_T = 46                   # carrier gear, module 1
J6_SERVO_GEAR_T = 54             # CP3: servo gear 54T (was 46T) so the J6 servo sits further out and the gripper-servo ears clear it at J6 +/-60.
                                 # J6 = servo angle x 54/46 (servo +/-51 deg -> J6 +/-60 deg); firmware must apply this ratio
J6_CD = (46 + 54) / 2 + 0.45     # CP4: +0.45 (was 0.6): normal backlash 0.31 mm = 0.156 mm per flank (repo 0.15 gap), contact ratio 1.32; DFP T23 0.3 mm start
J6_GEAR_PHASE = 0.0              # deg: carrier teeth turned CCW by this; the servo gear turns back by phase x 46/54 so the mesh is unchanged (kept at 0: teeth symmetric about the servo pocket)
PINION_T = 38                    # gripper pinion, module 1 (PD 38: 40 mm jaw travel per ~120 deg)
RACK_X = 19.45                   # CP4: rack pitch line 19 + 0.45 mm (was 0.6): normal backlash 2 x 0.45 sin20 = 0.31 mm, contact ratio 1.40
AS5600_PCB = (23.0, 23.0, 1.6)   # ASSUMED board size (WWZMDiB) - measure
MAGNET = (5.0, 2.0)              # Finn's magnets: 5 x 2 mm (must be DIAMETRIC for AS5600)
MAG_GAP = 1.5                    # chip-to-magnet gap (AS5600 doc: 0.5-3 mm)
SPRING = (10.0, 115.0)           # Harfington 1.2 x 10 x 115 mm extension spring
V153 = (27.8, 10.3, 15.9, 22.2)  # Omron V size: L, W, H, hole pitch (VERIFIED, Omron V datasheet)

# ---------------- J2 counterbalance (zero-free-length via cable) ----------------
SPRING_K_EACH = 0.37     # N/mm DERIVED from wire/coil size, not on the listing: measure before fitting
SPRING_N = 6             # CP6: 4 -> 6 (third row) for the 20:1 J2; 2 spares left in the 8-pack
SPRING_B = 39.0          # idler below J2 axis (mm)
SPRING_A = 53.0          # cable pin on the arm tail crank (mm); slot 45-60 for tuning
SPRING_Y = 43.0          # cable plane (+y side, outboard of the idle cheek). CP5: 39 -> 43 so the spring crank can be 8 mm thick (FEA: the 4 mm crank crept/failed)
