"""How each printed part is printed: material, profile, infill, orientation and support.
Used by fm_print.py (print docs, oriented STLs, printer-fit table) and fm_mass.py (URDF masses).
Orientation = rotation applied to the part's STEP frame before laying it on the bed:
   "as-is"  | "flip" (180 deg about X) | "x+90" / "x-90" (about X) | "y+90" / "y-90" (about Y)
Profiles (see ../print/bambu/): STD = 4 walls 20 % gyroid, STRONG = 4 walls 40 % gyroid (5 top/bottom),
SOLID = 4 walls 100 %, PULLEY = 3 walls 40 % (each tooth is pure perimeter), GEAR = 3 walls 100 %.
DFP skill: >= 4 walls on any part with heat-set inserts; PETG <= 50 % infill."""

PROFILE_INFILL = {"STD": 0.20, "STRONG": 0.40, "SOLID": 1.00, "PULLEY": 0.40, "GEAR": 1.00}
PROFILE_WALLS = {"STD": 4, "STRONG": 4, "SOLID": 4, "PULLEY": 3, "GEAR": 3}

# part: (material, profile, orientation, support, note)
PLAN = {
    "cycL_ring":            ("PLA",  "STRONG", "as-is", "none", "back face down; lobes print upright"),
    "cycS_ring":            ("PLA",  "STRONG", "as-is", "none", "back face down"),
    "cycL_disc": ("PLA",  "SOLID",  "as-is", "none", "flat, 100 %: the bearing seat is a grip fit on a thin ring"),
    "cycS_disc": ("PLA",  "SOLID",  "as-is", "none", "flat, 100 %: grip seat on thin ligaments"),
    "cycL_flange": ("PLA",  "STRONG", "flip",  "none", "outer face (z = 8) down so the bore never hangs over the seat"),
    "cycS_flange": ("PLA",  "STRONG", "flip",  "none", "outer face (z = 8) down"),
    "cycL_input_journal":   ("PLA",  "SOLID",  "as-is", "none", "stands on the rear hex"),
    "cycS_input_journal":   ("PLA",  "SOLID",  "as-is", "none", "stands on the rear hex"),
    "cycL_input_front":     ("PLA",  "SOLID",  "as-is", "none", ""),
    "cycS_input_front":     ("PLA",  "SOLID",  "as-is", "none", ""),
    "pulley_100T_J2": ("PLA",  "PULLEY", "as-is", "none", "flat flange down, cone flange up; paint the seam onto a flange"),
    "pulley_60T_J3": ("PLA",  "PULLEY", "as-is", "none", "flat flange down, cone flange up; seam on a flange"),
    "pulley_40T_J4": ("PLA",  "PULLEY", "as-is", "none", "flat flange down, cone flange up; seam on a flange"),
    "pulley_30T_J5": ("PLA",  "PULLEY", "as-is", "none", "PRINT THIS FIRST and try the 122 mm belt on it by hand"),
    "J2_cheek_drive": ("PLA",  "STRONG", "as-is", "none", "flat plate, every hole vertical"),
    "J3_cheek_drive": ("PLA",  "STRONG", "as-is", "none", "flat plate"),
    "J4_cheek_drive": ("PLA",  "STRONG", "as-is", "none", "flat plate"),
    "J5_cheek_drive": ("PLA",  "STRONG", "as-is", "none", "flat plate"),
    "base_floor":           ("PETG", "STRONG", "as-is", "none", "flat; insert holes open underneath"),
    "base_drum": ("PETG", "STRONG", "flip",  "build plate only", "deck down; supports under the 6 floor lugs; brim ears if it lifts"),
    "turret_post":          ("PLA",  "STRONG", "as-is", "none", "flange down"),
    "turret_clamp_ring":    ("PLA",  "STD",    "as-is", "none", ""),
    "turret_bearing_spacer": ("PLA", "STRONG", "as-is", "none", ""),
    "j1_pulley_120T": ("PLA",  "PULLEY", "flip",  "none", "flat flange down, cone flange and limit-cam tab on top"),
    "turret_base": ("PLA",  "STRONG", "flip",  "none", "deck top face down, hub grows up, 6807 seat opens upward"),
    "turret_cheek_idle_J2": ("PLA",  "STRONG", "x+90",  "build plate only", "plate down; support under the encoder plate"),
    "spring_idler_bracket": ("PLA",  "SOLID",  "x+90",  "none", "CP5 FEA: solid (100% infill) for the steady cable load on the M4 hole"),
    "spring_idler_bracket_low": ("PLA", "STD", "x+90",  "build plate only", ""),
    "spring_idler":         ("PETG", "SOLID",  "as-is", "none", ""),
    "spring_anchor":        ("PLA",  "STRONG", "as-is", "none", ""),
    "spring_yoke":          ("PLA",  "SOLID",  "y+90",  "none", ""),
    "upper_arm": ("PLA",  "STRONG", "x+90",  "build plate only", "on its side, idle side down: hub axes vertical; ~5 mm of support under the J2 hub only"),
    "j2_spring_crank":      ("PLA",  "SOLID",  "x-90",  "none", "hex face down"),
    "forearm": ("PLA",  "STRONG", "x+90",  "build plate only", "on its side (hub axes vertical); tree support under the hub (stands on the J4 bridge)"),
    "wrist_frame": ("PLA",  "STRONG", "x-90",  "build plate only", "J4 axis vertical; J5 seat is a flat-top teardrop"),
    "wrist_yaw_body": ("PLA",  "STRONG", "as-is", "build plate only", "J6 seat vertical; J5 hub holes are teardrops; support under the servo roof"),
    "j6_gear_servo": ("PLA",  "GEAR",   "as-is", "none", "seam off the teeth"),
    "j6_carrier": ("PLA",  "STRONG", "flip",  "build plate only", "rails down: gear and journal on top, teeth in XY"),
    "gripper_jaw": ("PETG", "SOLID",  "as-is", "none", "print 2; rack down, teeth in XY. CP5: PETG for rack tooth strength (Lewis SF 1.8 in PLA)"),
    "gripper_pad":          ("PETG", "SOLID",  "x+90",  "none", "print 2; ribbed face up"),
    "gripper_pinion": ("PETG", "GEAR",   "flip",  "none", "gear face down. CP5: PETG (Lewis SF 1.5 in PLA, 2.1 in PETG)"),
    "fm_cap_30":            ("PLA",  "STD",    "as-is", "none", "print 2; FM up (optional colour change at the letters)"),
    "shell_upper_arm":      ("PLA",  "STD",    "y-90", "none", "orange; print 2, outer face up so the FM and chamfer stay clean; VHB tape"),
    "shell_forearm":        ("PLA",  "STD",    "y-90", "none", "orange; print 2, outer face up; VHB tape"),
    "drum_band":            ("PLA",  "STD",    "as-is", "none", "orange accent band; slides over the drum top, VHB tape"),
    "fm_cap_20":            ("PLA",  "STD",    "as-is", "none", "FM up"),
    "calibration_coupon": ("PLA/PETG", "STRONG", "as-is", "none", "print one in PLA AND one in PETG before anything else; snap off the peg and the gauge"),
    "test_caddy_2lb":       ("PETG", "STD",    "as-is", "build plate only", "support under the lid bar and handle"),
    "control_box_base": ("PETG", "STRONG", "as-is", "none", "open side up; jack holes are flat-top teardrops"),
    "control_box_lid":      ("PETG", "STD",    "as-is", "none", "FM up"),
    "plank_foot":           ("PETG", "STRONG", "as-is", "none", "print 4; nut trap down"),
    "J2_motor_bracket":     ("PLA",  "STRONG", "as-is", "none", "motor plate down; inserts in the wall tops"),
    "J3_motor_bracket":     ("PLA",  "STRONG", "as-is", "none", "motor plate down"),
    "J4_motor_bracket":     ("PETG", "STRONG", "as-is", "none", "PETG: motor heat; motor plate down"),
    "J5_motor_bracket":     ("PETG", "STRONG", "as-is", "none", "PETG: motor heat; motor plate down"),
    "turret_boss_ring":     ("PLA",  "STRONG", "flip",  "none", "top face down; magnet pocket opens up"),
    "j3_encoder_bracket":   ("PLA",  "STD",    "x+90",  "none", "board plate down"),
    "calibration_coupon_6807": ("PLA/PETG", "STRONG", "as-is", "none", "print with the main coupon, PLA and PETG"),
    "calibration_coupon_gearbox": ("PLA", "STRONG", "as-is", "none", "print with the main coupon; check disc seat, pin holes, cam pegs, keyed hex and the 0.2 mm lobe gap (GEARBOX_VERIFICATION.md section 6)"),
    "calibration_coupon_lobe_disc": ("PLA", "STRONG", "as-is", "none", "print with the gearbox coupon (100 % infill like the disc); fit into the ring sector"),
}
QTY_EXTRA = {"plank_foot": 4, "calibration_coupon": 2, "calibration_coupon_6807": 2, "calibration_coupon_gearbox": 1, "calibration_coupon_lobe_disc": 1, "test_caddy_2lb": 1, "control_box_base": 1, "control_box_lid": 1}

# parts that get the 0.6 / 0.4 mm bed-face chamfers in CAD (links, cheeks, flanges, rings, base, control box)
CHAMFER_PARTS = ["cycL_ring", "cycS_ring", "cycL_flange", "cycS_flange", "J2_cheek_drive", "J3_cheek_drive", "J4_cheek_drive",
                 "J5_cheek_drive", "J2_motor_bracket", "J3_motor_bracket", "J4_motor_bracket", "J5_motor_bracket", "base_floor",
                 "base_drum", "turret_post", "turret_base", "turret_boss_ring", "turret_cheek_idle_J2", "upper_arm", "forearm",
                 "wrist_frame", "wrist_yaw_body", "j6_carrier", "spring_anchor", "control_box_base", "control_box_lid", "plank_foot"]
