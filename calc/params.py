"""All inputs for the Checkpoint-1 sizing. Every number carries a tag:
  VERIFIED  = read from a manufacturer page/datasheet (URL in SOURCES)
  DERIVED   = computed from verified numbers or measured from a file we have
  ASSUMED   = engineering assumption / estimate, to be confirmed (by datasheet, Finn, or test)
Units: SI (m, kg, s, N, N*m, rad) unless the name says otherwise (_mm, _deg, _g).
"""
G = 9.81  # m/s^2
LB = 0.45359237  # kg

SOURCES = {
    "ref_arm": "reference arm product page (CP1 research notes; not linked here)",
    "ref_hd_cyc": "reference arm cycloid video (CP1 research notes)",
    "ref_planetary": "reference planetary gearbox page (CP1 research notes)",
    "as5600": "https://files.seeedstudio.com/wiki/Grove-12-bit-Magnetic-Rotary-Position-Sensor-AS5600/res/Magnetic%20Rotary%20Position%20Sensor%20AS5600%20Datasheet.pdf",
    "mg996r": "https://www.electronicoscaldas.com/datasheet/MG996R_Tower-Pro.pdf",
    "a4988": "https://www.allegromicro.com/-/media/files/datasheets/a4988-datasheet.pdf",
    "17hs13": "https://www.omc-stepperonline.com/nema-17-bipolar-1-8deg-22ncm-31oz-in-1-33a-2-8v-42x42x34mm-4-wires-17hs13-1334s",
    "17hs19": "https://www.omc-stepperonline.com/nema-17-bipolar-59ncm-84oz-in-2a-42x48mm-4-wires-w-1m-cable-connector-17hs19-2004s1",
    "motor_step": "https://github.com/finnmcsherry21/robotic-arm/blob/main/step/Stepper%20Motor%20Nema17%204.4Kgcm.step",
    "motor_datasheet": "Finn upload: StepperOnline 17HS16-2004S drawing (2017-03-09)",
    "17hs16_page": "https://www.omc-stepperonline.com/nema-17-bipolar-1-8deg-45ncm-64oz-in-2a-2-8v-42x42x40mm-4-wires-17hs16-2004s",
}

# ---------------- Reference arm (the commercial desktop arm this design is sized against) ----------------
REF_ARM = dict(
    dof=6,                 # VERIFIED ref_arm
    payload_kg=0.750,      # VERIFIED
    reach_mm=475.0,        # VERIFIED ("Maximum Reach 475mm") - measuring point not stated
    repeat_mm=1.0,         # VERIFIED (+/-1 mm)
    psu="24 V DC, 10 A",   # VERIFIED
    motors="2x 23 mm, 3x 37.5 mm, 1x 60 mm NEMA 17",  # VERIFIED (BOM on product page)
)

# ---------------- Geometry ----------------
# Side-elevation render (DERIVED pixel ratios): two long links nearly equal (170:168 px),
# then a J4-to-J5 offset (146 px) and gripper (94 px). Joint housings 58 px.
# If the reference arm's 475 mm is to the wrist centre, scale is 0.981 mm/px, housing 57 mm
# (fits the 40x52x7 bearings on the product page), and grasp reach is ~569 mm.
# Recommended design (below) uses a compact near-spherical wrist and 475 mm to the
# grasp point, matching the published figure; see sizing output for the 569 mm case.
# Zero pose: arm straight up. Grasp point = midpoint between the finger pads.
# J4 is a pitch (UR "wrist 1"), confirmed by the side view and the reference app's joint labels.
GEOM = dict(
    d1_mm=129.0,  # DERIVED: J2 above base bottom, 132 px * 0.981 mm/px
    a2_mm=200.0,  # chosen so a2+d4+d6 = 475 mm; long-link ratio from render is ~1:1
    d4_mm=190.0,  # chosen (forearm to compact wrist centre)
    d6_mm=85.0,   # chosen (wrist centre -> grasp); render ~94 mm at the 0.981 scale
    shoulder_offset_mm=0.0,  # DERIVED: J1 and J2 appear to intersect in the side view
    render_wrist_reach_mm=475.0,  # if 475 mm is to the wrist centre
    render_grasp_reach_mm=569.0,  # 475 + ~94 mm gripper at that scale
)

# ---------------- Motors ----------------
MOTORS = {
    # Finn's 3 motors. Tracker: "model and current rating unknown". File name "4.4Kgcm" -> 0.431 N*m.
    # Body length 47.5 mm, 42x42, 5 mm D-shaft 25 mm, 22 mm boss: DERIVED from the STEP in his repo.
    # Finn's 3 motors. Datasheet PDF title 17HS16-2004S (file metadata 17HS16-2004S1).
    # VERIFIED from that drawing, also saved at ref/17HS16-2004S.pdf.
    "owned_nema17": dict(model="17HS16-2004S",
                         T_hold=0.45, T_hold_tag="VERIFIED (datasheet: 0.45 N*m / 3.98 lb-in)",
                         I_rated=2.00, I_tag="VERIFIED (2.00 A/phase)",
                         R_phase=1.10, L_mH=2.60,  # VERIFIED +/-10% R, +/-20% L
                         mass=0.30, mass_tag="VERIFIED (0.30 kg / 0.66 lb)",
                         length_mm=40, shaft_mm=23,  # VERIFIED body 40 MAX, shaft 23+/-0.5, 5 mm D-shaft
                         T_detent=0.015,  # ASSUMED (not on the drawing)
                         J_rotor=54e-7,  # VERIFIED 54.00 g*cm^2
                         price=0.0),
    # Purchase candidate for J4/J5 (light, short): StepperOnline 17HS13-1334S, VERIFIED 17hs13
    "17HS13-1334S": dict(T_hold=0.22, T_hold_tag="VERIFIED", I_rated=1.33, I_tag="VERIFIED", mass=0.22,
                         mass_tag="VERIFIED", T_detent=0.010, J_rotor=35e-7, price=8.72,
                         R_phase=2.1, L_mH=2.5, length_mm=34),
    # CP6 J4/J5 motor: StepperOnline 17HS08-1004S pancake, product page read 2026-12-05 (16 N*cm, 1.0 A, 3.7 ohm, 4.5 mH,
    # 140 g, body 21.5 mm, shaft 20 mm with a 16.5 mm D cut, $7.99). Rotor inertia not read: ASSUMED 20 g*cm^2 (size class).
    "17HS08-1004S": dict(T_hold=0.16, T_hold_tag="VERIFIED (product page)", I_rated=1.0, I_tag="VERIFIED", mass=0.14,
                         mass_tag="VERIFIED", T_detent=0.008, J_rotor=20e-7, price=7.99,
                         R_phase=3.7, L_mH=4.5, length_mm=21.5, shaft_mm=20.0),
    # Alternative stronger motor (for J2 if Finn's motors turn out weaker): 17HS19-2004S1, VERIFIED 17hs19
    "17HS19-2004S1": dict(T_hold=0.59, T_hold_tag="VERIFIED", I_rated=2.0, I_tag="VERIFIED", mass=0.39,
                          mass_tag="VERIFIED", T_detent=0.020, J_rotor=82e-7, price=9.62,
                          R_phase=1.6, L_mH=3.0, length_mm=48),
}
# Detent torque and rotor inertia above are ASSUMED (not on the product pages read); they only affect
# the power-off and acceleration terms by a few percent.

SERVO_MG996R = dict(T_stall_4v8=9.4 * G / 100, T_stall_6v=11.0 * G / 100, mass=0.055,
                    deadband_us=5.0)  # VERIFIED mg996r

DRIVER = dict(name="A4988 (owned, x5)", I_max_abs=2.0,  # VERIFIED a4988 (+/-2 A abs max, 35 V)
              I_set=1.2,  # ASSUMED usable per-phase setting with heatsink + fan in the control box
              microstep=16)

K_SPEED = 0.50  # ASSUMED: torque available at <=375 rpm on 24 V, as fraction of (current-scaled) holding
                # torque. No pull-out curve available yet; replace with the datasheet curve.

# ---------------- Transmissions ----------------
ETA = dict(belt=0.95,      # ASSUMED, GT2 single stage
           cycloid=0.75,   # ASSUMED, printed cycloid (the reference arm claims 92.5 % for its roller cycloid)
           cycloid_back=0.55)  # ASSUMED backdrive efficiency (power-off check)
BACKLASH_CYC_ARCMIN = 26.0  # CP5: +/- per printed cycloid stage, typical as printed (lobes 0.08 mm effective + output pins 0.05 mm effective after CYC_PIN_CLR 0.16 -> 0.10; GEARBOX_VERIFICATION.md section 5: L +/-24.3, S +/-25.6). CP4 was 32. Open-loop worst case 11.4 -> 9.6 mm.

# ---------------- Motion profile (chosen) ----------------
MOTION = {  # joint: (max speed deg/s, max accel deg/s^2)
    "J1": (30, 60), "J2": (22.5, 45), "J3": (30, 60), "J4": (90, 180), "J5": (90, 180), "J6": (90, 180),
}
DUTY = dict(move_fraction=0.25, session_min=30, full_ext_hold_s=30)

MARGIN_TARGET = 1.5
SPRING_ERROR = 0.10  # ASSUMED: counterbalance spring torque error as fraction of the balanced torque
J2_BELT = 4.0       # chosen GT2 pre-stage at J2 (20T owned -> 80T printed)  # required output torque margin at speed (static + accel)

# ---------------- Printed-part material ----------------
MAT = dict(name="PLA (design must also work in PETG)", rho=1240.0,  # kg/m^3 ASSUMED typical
           E_eff=2.5e9,  # ASSUMED effective printed modulus along the link (PETG ~2.0e9)
           wall_mm=2.4, infill=0.20)

PAYLOAD_KG = 2 * LB  # 0.907 kg, Finn's target
