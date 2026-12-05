"""FM arm electrical design - single source for the KiCad schematic (gen_schematic.py).

Every component, its pins (as labelled on the real part / module) and the net on each pin.
The harness CSV (harness/fm_harness.csv) is written separately, cable by cable, and
check_harness.py compares it against the netlist KiCad exports from the schematic.

Pin types follow KiCad ERC: power_in / power_out / input / output / bidirectional / passive /
open_collector. A pin mapped to None gets a no-connect flag.
Areas: BOX = control box, BASE = arm base, ARM = on the arm.
"""

# --------------------------------------------------------------------------- symbol kinds
# kind: (description, left pins, right pins); pin = (number, name, type)
P, PI, PO, I, O, B, OC = "passive", "power_in", "power_out", "input", "output", "bidirectional", "open_collector"

KINDS = {
    "PSU_24V": ("Mean Well GST120A24-P1M 24 V 5 A adapter (P1M plug: centre +)", [], [("+V", "+V", PO), ("-V", "-V", PO)]),
    "DCJACK": ("DC-099 5.5x2.5 mm threaded panel jack, 30 V 10 A (seller), solder lugs", [("1", "PIN(+)", P), ("2", "SLEEVE(-)", P), ("3", "SWITCH (if fitted)", P)], []),
    "FUSE": ("ATO blade fuse in 12 AWG inline holder", [("1", "1", P)], [("2", "2", P)]),
    "RELAY": ("Songle SRD-05VDC-SL-C relay", [("C1", "COIL+", P), ("C2", "COIL-", P)], [("COM", "COM", P), ("NO", "NO", P), ("NC", "NC", P)]),
    "BUCK": ("LM2596 buck module", [("IN+", "IN+", PI), ("IN-", "IN-", PI)], [("OUT+", "OUT+", PO), ("OUT-", "OUT-", P)]),
    "ULN": ("ULN2003 driver module (Elegoo)", [("IN1", "IN1", I), ("IN2", "IN2", I), ("IN3", "IN3", I), ("IN4", "IN4", I)],
            [("+", "+ (5-12V)", PI), ("-", "- (GND)", PI), ("OUT1", "OUT1 (socket)", OC), ("OUT2", "OUT2", OC), ("OUT3", "OUT3", OC), ("OUT4", "OUT4", OC)]),
    "NANO": ("Arduino Nano (ATmega328P), USB-powered", [("D4", "D4 RELAY_REQ", O), ("D5", "D5 NC_SENSE", I), ("D6", "D6 NO_SENSE", I), ("D7", "D7 LED", O),
             ("A0", "A0 VMOT_SENSE", I)], [("D8", "D8 RX(AltSoftSerial)", I), ("D9", "D9 TX(AltSoftSerial)", O), ("5V", "5V", PO), ("GND", "GND", PI), ("VIN", "VIN", PI)]),
    "RS485": ("TTL-RS485 module, automatic direction", [("VCC", "VCC", PI), ("TXD", "TXD (in)", I), ("RXD", "RXD (out)", O), ("GND", "GND", PI)],
              [("A", "A+", B), ("B", "B-", B)]),
    "ESTOP": ("22 mm latching E-stop, 1NC + 1NO", [("11", "NC 11", P), ("12", "NC 12", P)], [("13", "NO 13", P), ("14", "NO 14", P)]),
    "R": ("resistor 1/4 W", [("1", "1", P)], [("2", "2", P)]),
    "C_POL": ("electrolytic capacitor", [("+", "+", P)], [("-", "-", P)]),
    "LED": ("LED", [("A", "A", P)], [("K", "K", P)]),
    "LEVER2": ("lever splice 1:1 (2 ports)", [("1", "1", P)], [("2", "2", P)]),
    "LEVER3": ("lever connector 1:2 (3 ports)", [("1", "1", P)], [("2", "2", P), ("3", "3", P)]),
    "LEVER4": ("lever connector 1:3 (4 ports)", [("1", "1", P)], [("2", "2", P), ("3", "3", P), ("4", "4", P)]),
    "LEVER5": ("lever connector 1:4 (5 ports)", [("1", "1", P)], [("2", "2", P), ("3", "3", P), ("4", "4", P), ("5", "5", P)]),
    "LEVER6": ("lever connector 1:5 (6 ports)", [("1", "1", P)], [("2", "2", P), ("3", "3", P), ("4", "4", P), ("5", "5", P), ("6", "6", P)]),
    "GX16_8": ("GX16-8 aviation connector", [(str(n), str(n), P) for n in range(1, 9)], []),
    "FAN": ("Nidec D06K-24TU 24 V 0.1 A fan", [("+", "+ (red)", PI), ("-", "- (black)", PI)], []),
    "MEGA_CNC": ("Arduino Mega 2560 + CNC Shield V3.00 (4x A4988 in X/Y/Z/A)",
                 [("VIN", "VIN (underside)", PI), ("GND1", "GND (underside)", PI), ("5V", "5V (ICSP2 pin 2)", PO), ("GND2", "GND (ICSP2 pin 6)", P),
                  ("3V3", "3V3 (underside)", PO), ("D18", "D18 TX1", O), ("D19", "D19 RX1", I), ("D20", "D20 SDA", B), ("D21", "D21 SCL", B),
                  ("D22", "D22 J5_STEP", O), ("D23", "D23 J5_DIR", O), ("D24", "D24 J5_EN", O), ("D44", "D44 SERVO_J6", O),
                  ("D45", "D45 SERVO_GRIP", O), ("A8", "A8 VMOT_SENSE", I), ("GND3", "GND (digital header)", P)],
                 [("VM+", "shield VMOT +", PI), ("VM-", "shield VMOT -", PI)]
                 + [(f"{ax}.{c}", f"{ax} {c}", O) for ax in "XYZA" for c in ("2B", "2A", "1A", "1B")]
                 + [("X-S", "X- endstop S (D9)", I), ("X-G", "X- endstop GND", P), ("Y-S", "Y- endstop S (D10)", I), ("Y-G", "Y- endstop GND", P),
                    ("Z-S", "Z- endstop S (D11)", I), ("Z-G", "Z- endstop GND", P)]),
    "A4988": ("HiLetgo A4988 carrier (Pololu pinout)", [("EN", "ENABLE", I), ("MS1", "MS1", I), ("MS2", "MS2", I), ("MS3", "MS3", I),
              ("RST", "RESET", I), ("SLP", "SLEEP (pull-up on board)", P), ("STEP", "STEP", I), ("DIR", "DIR", I)],
              [("VMOT", "VMOT", PI), ("GNDM", "GND (motor)", PI), ("2B", "2B", O), ("2A", "2A", O), ("1A", "1A", O), ("1B", "1B", O),
               ("VDD", "VDD", PI), ("GND", "GND (logic)", PI)]),
    "TCA9548A": ("TCA9548A I2C mux breakout", [("VIN", "VIN", PI), ("GND", "GND", PI), ("SDA", "SDA", B), ("SCL", "SCL", B), ("RST", "RST", I),
                 ("A0", "A0", I), ("A1", "A1", I), ("A2", "A2", I)],
                 [(f"{s}{n}", f"{s}{n}", B) for n in range(8) for s in ("SD", "SC")]),
    "AS5600": ("AS5600 magnetic encoder module (WWZMDiB)", [("VCC", "VCC", PI), ("GND", "GND", PI), ("DIR", "DIR", I)],
               [("SDA", "SDA", B), ("SCL", "SCL", I), ("OUT", "OUT", O), ("GPO", "GPO", I)]),
    "STEPPER": ("bipolar stepper, 4-wire (A=BLK, A\\=GRN, B=RED, B\\=BLU)", [("1", "A (BLK)", P), ("2", "A\\ (GRN)", P), ("3", "B (RED)", P), ("4", "B\\ (BLU)", P)], []),
    "LIMIT": ("Omron-type V-153-1C25 SPDT limit switch", [("COM", "COM", P)], [("NC", "NC", P), ("NO", "NO", P)]),
    "SERVO": ("MG996R servo (brown GND, red V+, orange signal)", [("1", "GND (brown)", PI), ("2", "V+ (red)", PI), ("3", "SIG (orange)", I)], []),
    "PWR_FLAG": ("ERC power flag", [("1", "1", PO)], []),
}

# --------------------------------------------------------------------------- instances
# ref: (kind, value, area, {pin: net or None})
GND = "GND"
D = {}


def add(ref, kind, value, area, pins, **props):
    D[ref] = dict(kind=kind, value=value, area=area, pins=pins, props=props)


# ---- control box ----------------------------------------------------------------------
add("PS1", "PSU_24V", "GST120A24-P1M", "BOX", {"+V": "+24V_IN", "-V": GND}, note="plugs into J1; -V is tied to mains earth inside the adapter")
add("J1", "DCJACK", "DC-099 5.5x2.5", "BOX", {"1": "+24V_IN", "2": GND, "3": None})
add("F1", "FUSE", "5 A ATO (owned)", "BOX", {"1": "+24V_IN", "2": "+24V_F"})
add("WL1", "LEVER3", "lever 1:2", "BOX", {"1": "+24V_F", "2": "+24V_F", "3": "+24V_F"})
add("K1", "RELAY", "SRD-05VDC-SL-C", "BOX", {"C1": "+5V_BOX", "C2": "RLY_COIL_N", "COM": "+24V_F", "NO": "VMOT_RLY", "NC": None})
add("F2", "FUSE", "3 A ATO 0287003.PXCN", "BOX", {"1": "VMOT_RLY", "2": "VMOT_SW"})
add("F3", "FUSE", "1 A ATO 0287001.PXCN", "BOX", {"1": "+24V_F", "2": "+24V_LOG"})
add("WL2", "LEVER4", "lever 1:3", "BOX", {"1": "VMOT_SW", "2": "VMOT_SW", "3": "VMOT_SW", "4": "VMOT_SW"})
add("WL3", "LEVER3", "lever 1:2", "BOX", {"1": "+24V_LOG", "2": "+24V_LOG", "3": "+24V_LOG"})
add("WL4", "LEVER5", "lever 1:4", "BOX", {str(n): GND for n in range(1, 6)})
add("U1", "BUCK", "LM2596 set 5.20 V", "BOX", {"IN+": "+24V_LOG", "IN-": GND, "OUT+": "+5V_BOX", "OUT-": GND})
add("U2", "ULN", "ULN2003 module", "BOX", {"IN1": "RLY_DRV", "IN2": None, "IN3": None, "IN4": None, "+": "+5V_BOX", "-": GND,
                                           "OUT1": "RLY_COIL_N", "OUT2": None, "OUT3": None, "OUT4": None})
add("U3", "NANO", "Arduino Nano", "BOX", {"D4": "RLY_REQ", "D5": "RLY_DRV", "D6": "ESTOP_NO", "D7": "LED_PWR", "A0": "VMOT_SENSE_BOX",
                                          "D8": "BOX_485_RO", "D9": "BOX_TX", "5V": "+5V_NANO", "GND": GND, "VIN": None})
add("U4", "RS485", "TTL-RS485 auto-dir", "BOX", {"VCC": "+5V_NANO", "TXD": "BOX_485_DI", "RXD": "BOX_485_RO", "GND": GND, "A": "RS485_A", "B": "RS485_B"})
add("R1", "R", "1k", "BOX", {"1": "BOX_TX", "2": "BOX_485_DI"})
add("R2", "R", "330", "BOX", {"1": "RLY_REQ", "2": "RLY_REQ_R"})
add("S1", "ESTOP", "E-stop 1NC+1NO", "BOX", {"11": "RLY_REQ_R", "12": "RLY_DRV", "13": "ESTOP_NO", "14": GND})
add("R3", "R", "100k", "BOX", {"1": "RLY_DRV", "2": GND})
add("R4", "R", "100k", "BOX", {"1": "VMOT_SW", "2": "VMOT_SENSE_BOX"})
add("R5", "R", "10k", "BOX", {"1": "VMOT_SENSE_BOX", "2": GND})
add("R6", "R", "10k (bleeder)", "BOX", {"1": "VMOT_SW", "2": GND})
add("R7", "R", "10k (bleeder)", "BOX", {"1": "VMOT_SW", "2": GND})
add("R8", "R", "220", "BOX", {"1": "LED_PWR", "2": "LED_A"})
add("D1", "LED", "green", "BOX", {"A": "LED_A", "K": GND})
add("P1", "GX16_8", "GX16-8 cable plug (W1, base end)", "BOX", {"1": "VMOT_SW", "2": GND, "3": "VMOT_SW", "4": GND, "5": "RS485_A", "6": "RS485_B", "7": "+24V_LOG", "8": GND})

# ---- arm base -----------------------------------------------------------------------------
add("J2", "GX16_8", "GX16-8 panel socket (base)", "BASE", {"1": "VMOT_SW", "2": GND, "3": "VMOT_SW", "4": GND, "5": "RS485_A", "6": "RS485_B", "7": "+24V_LOG", "8": GND})
add("WL5", "LEVER5", "lever 1:4", "BASE", {str(n): "VMOT_SW" for n in range(1, 6)})
add("WL6", "LEVER6", "lever 1:5", "BASE", {**{str(n): GND for n in range(1, 6)}, "6": None})   # port 6 spare
add("WL7", "LEVER3", "lever 1:2", "BASE", {str(n): "+24V_LOG" for n in range(1, 4)})
add("WL8", "LEVER3", "lever 1:2", "BASE", {str(n): GND for n in range(1, 4)})
add("FAN1", "FAN", "Nidec D06K-24TU", "BASE", {"+": "+24V_LOG", "-": GND})
add("U7", "BUCK", "LM2596 set 7.5 V", "BASE", {"IN+": "+24V_LOG", "IN-": GND, "OUT+": "+7V5", "OUT-": GND})
mega = {"VIN": "+7V5", "GND1": GND, "5V": "+5V_MEGA", "GND2": GND, "3V3": "+3V3", "D18": "MEGA_TX", "D19": "MEGA_485_RO",
        "D20": "I2C_SDA", "D21": "I2C_SCL", "D22": "J5_STEP", "D23": "J5_DIR", "D24": "J5_EN", "D44": "SERVO_J6_SIG",
        "D45": "SERVO_GRIP_SIG", "A8": "VMOT_SENSE_ARM", "GND3": GND, "VM+": "VMOT_SW", "VM-": GND,
        "X-S": "LIM1_S", "X-G": GND, "Y-S": "LIM2_S", "Y-G": GND, "Z-S": "LIM3_S", "Z-G": GND}
for ax, j in zip("XYZA", (1, 2, 3, 4)):
    for c in ("2B", "2A", "1A", "1B"):
        mega[f"{ax}.{c}"] = f"J{j}_{c}"
add("U5", "MEGA_CNC", "Mega 2560 + CNC Shield V3.00", "BASE", mega)
add("U6", "A4988", "A4988 (J5) on proto module", "BASE", {"EN": "J5_EN", "MS1": "+5V_MEGA", "MS2": "+5V_MEGA", "MS3": GND, "RST": "J5_SLP",
                                                          "SLP": "J5_SLP", "STEP": "J5_STEP", "DIR": "J5_DIR", "VMOT": "VMOT_SW", "GNDM": GND,
                                                          "2B": "J5_2B", "2A": "J5_2A", "1A": "J5_1A", "1B": "J5_1B", "VDD": "+5V_MEGA", "GND": GND})
add("R11", "R", "10k", "BASE", {"1": "J5_EN", "2": "+5V_MEGA"})
add("C1", "C_POL", "1000uF 25V", "BASE", {"+": "VMOT_SW", "-": "CAP_MID"})
add("C2", "C_POL", "1000uF 25V", "BASE", {"+": "CAP_MID", "-": GND})
add("R16", "R", "100k", "BASE", {"1": "VMOT_SW", "2": "CAP_MID"})
add("R17", "R", "100k", "BASE", {"1": "CAP_MID", "2": GND})
add("R14", "R", "100k", "BASE", {"1": "VMOT_SW", "2": "VMOT_SENSE_ARM"})
add("R15", "R", "10k", "BASE", {"1": "VMOT_SENSE_ARM", "2": GND})
add("U8", "RS485", "TTL-RS485 auto-dir", "BASE", {"VCC": "+5V_MEGA", "TXD": "MEGA_485_DI", "RXD": "MEGA_485_RO", "GND": GND, "A": "RS485_A", "B": "RS485_B"})
add("R10", "R", "1k", "BASE", {"1": "MEGA_TX", "2": "MEGA_485_DI"})
tca = {"VIN": "+3V3", "GND": GND, "SDA": "I2C_SDA", "SCL": "I2C_SCL", "RST": "+3V3", "A0": GND, "A1": GND, "A2": GND}
for n in range(8):
    tca[f"SD{n}"] = f"ENC{n + 1}_SDA" if n < 5 else None
    tca[f"SC{n}"] = f"ENC{n + 1}_SCL" if n < 5 else None
add("U9", "TCA9548A", "TCA9548A @0x70", "BASE", tca)
add("R12", "R", "10k", "BASE", {"1": "I2C_SDA", "2": "+5V_MEGA"})
add("R13", "R", "10k", "BASE", {"1": "I2C_SCL", "2": "+5V_MEGA"})
for n in range(5):
    add(f"R{20 + 2 * n}", "R", "4.7k (fit only if the encoder module has no pull-up)", "BASE", {"1": f"ENC{n + 1}_SDA", "2": "+3V3"}, fit="if needed")
    add(f"R{21 + 2 * n}", "R", "4.7k (fit only if the encoder module has no pull-up)", "BASE", {"1": f"ENC{n + 1}_SCL", "2": "+3V3"}, fit="if needed")
add("U10", "AS5600", "AS5600 J1", "BASE", {"VCC": "+3V3", "GND": GND, "DIR": GND, "SDA": "ENC1_SDA", "SCL": "ENC1_SCL", "OUT": None, "GPO": None})
add("M1", "STEPPER", "17HS16-2004S J1", "BASE", {"1": "J1_2B", "2": "J1_2A", "3": "J1_1A", "4": "J1_1B"})
add("M2", "STEPPER", "17HS16-2004S J2", "ARM", {"1": "J2_2B", "2": "J2_2A", "3": "J2_1A", "4": "J2_1B"})
add("M3", "STEPPER", "17HS16-2004S J3", "ARM", {"1": "J3_2B", "2": "J3_2A", "3": "J3_1A", "4": "J3_1B"})
for j, (a, b) in zip((1, 2, 3), ((1, 2), (3, 4), (5, 6))):
    area = "BASE" if j == 1 else "ARM"
    add(f"SW{a}", "LIMIT", f"V-153-1C25 J{j} (-)", area, {"COM": f"LIM{j}_S", "NC": f"LIM{j}_M", "NO": None})
    add(f"SW{b}", "LIMIT", f"V-153-1C25 J{j} (+)", area, {"COM": f"LIM{j}_M", "NC": GND, "NO": None})

# ---- on the arm -------------------------------------------------------------------------
for n, j in zip(range(11, 15), (2, 3, 4, 5)):
    add(f"U{n}", "AS5600", f"AS5600 J{j}", "ARM", {"VCC": "+3V3", "GND": GND, "DIR": GND, "SDA": f"ENC{j}_SDA", "SCL": f"ENC{j}_SCL", "OUT": None, "GPO": None})
add("M4", "STEPPER", "17HS08-1004S J4", "ARM", {"1": "J4_2B", "2": "J4_2A", "3": "J4_1A", "4": "J4_1B"})
add("M5", "STEPPER", "17HS08-1004S J5", "ARM", {"1": "J5_2B", "2": "J5_2A", "3": "J5_1A", "4": "J5_1B"})
# J4/J5 motor leads are extended with staggered solder splices (CP2) - splices are harness items, not parts
add("U15", "BUCK", "LM2596 set 6.0 V", "ARM", {"IN+": "VMOT_SW", "IN-": GND, "OUT+": "+6V_SERVO", "OUT-": GND})
add("C3", "C_POL", "1000uF 25V", "ARM", {"+": "+6V_SERVO", "-": GND})
add("SV1", "SERVO", "MG996R J6 wrist roll", "ARM", {"1": GND, "2": "+6V_SERVO", "3": "SERVO_J6_SIG"})
add("SV2", "SERVO", "MG996R gripper", "ARM", {"1": GND, "2": "+6V_SERVO", "3": "SERVO_GRIP_SIG"})

# ERC power flags: nets fed only through fuses / relay / levers
for k, net in enumerate(["VMOT_SW", "+24V_LOG", "+24V_F"], start=1):
    add(f"#FLG{k}", "PWR_FLAG", "PWR_FLAG", "BOX", {"1": net})
