"""FM arm wiring harness - written cable by cable (NOT generated from the schematic).

Run:  python electrical/harness/harness_source.py   -> writes fm_harness.csv next to this file.
Then: python electrical/tools/check_harness.py      -> compares it with the KiCad netlist.

Each row is one conductor (or one connection that is not a wire: plug mating, PCB trace,
breadboard contact, solder bridge). Endpoints use the schematic reference + pin number.
Refs starting with SP are solder splices (only in the harness). Columns are documented in
docs/electrical-harness-routing.md.
"""
import csv
import pathlib

# gauge / kind of each "cable" group
CABLES = {
    "W1": ("Cat6 patch cable 1.5 m, 24 AWG stranded (main detachable cable)", "24 AWG"),
    "W3": ("Cat6 offcut, J4/J5 motor extension (one twisted pair per coil)", "24 AWG"),
    "W4": ("Cat6 offcut, encoders J2 + J3", "24 AWG"),
    "W5": ("Cat6 offcut, encoders J4 + J5", "24 AWG"),
    "W6": ("Cat6 offcut, servo power + signals, J2/J3 limit loops", "24 AWG"),
    "FH": ("lead of an owned 12 AWG inline fuse holder", "12 AWG"),
    "PWR": ("Cat6 offcut conductors", "24 AWG"),
    "PWR2": ("two Cat6 conductors twisted together, ends tinned", "2x24 AWG (~21 AWG)"),
    "SIG": ("Cat6 offcut conductor", "24 AWG"),
    "DUP": ("pre-crimped Dupont jumper", "Dupont jumper (gauge not marked)"),
    "MLEAD": ("motor's own factory lead", "factory lead"),
    "SLEAD": ("servo's own factory lead + its 3-pin plug", "factory lead"),
    "BB": ("breadboard contact (same row) on the ada65 tiny breadboard", "breadboard"),
    "PROTO": ("wire link / component lead soldered on the Mega proto module", "solder link"),
    "SOLDER": ("solder joint (component lead to lead), insulated with tape", "solder joint"),
    "PCB": ("connected on the module's own PCB (verify by continuity)", "PCB"),
    "MATE": ("connector mating (plug into socket)", "connector"),
    "BUS": ("lever connector's internal bus bar (all ports of one lever are common)", "bus bar"),
}

# voltage of each signal, typed here independently of the schematic
VOLT = {
    "+24V_IN": "24 V", "+24V_F": "24 V", "VMOT_RLY": "24 V (switched)", "VMOT_SW": "24 V (switched)", "+24V_LOG": "24 V",
    "GND": "0 V", "+5V_BOX": "5.2 V", "+5V_NANO": "5 V (USB)", "+5V_MEGA": "5 V", "+3V3": "3.3 V", "+7V5": "7.5 V", "+6V_SERVO": "6 V",
    "RLY_COIL_N": "0 / 5.2 V (coil low side)", "RLY_REQ": "5 V logic", "RLY_REQ_R": "5 V logic", "RLY_DRV": "5 V logic", "ESTOP_NO": "5 V logic",
    "LED_PWR": "5 V logic", "LED_A": "~2 V", "VMOT_SENSE_BOX": "0-2.4 V analog", "VMOT_SENSE_ARM": "0-2.4 V analog", "CAP_MID": "12 V",
    "BOX_TX": "5 V logic", "BOX_485_DI": "5 V logic", "BOX_485_RO": "5 V logic", "MEGA_TX": "5 V logic", "MEGA_485_DI": "5 V logic",
    "MEGA_485_RO": "5 V logic", "RS485_A": "RS-485 0-5 V", "RS485_B": "RS-485 0-5 V", "I2C_SDA": "5 V I2C", "I2C_SCL": "5 V I2C",
    "J5_STEP": "5 V logic", "J5_DIR": "5 V logic", "J5_EN": "5 V logic", "J5_SLP": "5 V logic", "SERVO_J6_SIG": "5 V PWM",
    "SERVO_GRIP_SIG": "5 V PWM", "LIM1_S": "5 V logic", "LIM2_S": "5 V logic", "LIM3_S": "5 V logic", "LIM1_M": "5 V logic",
    "LIM2_M": "5 V logic", "LIM3_M": "5 V logic",
}
for j in range(1, 6):
    VOLT[f"ENC{j}_SDA"] = VOLT[f"ENC{j}_SCL"] = "3.3 V I2C"
    for c in ("1A", "1B", "2A", "2B"):
        VOLT[f"J{j}_{c}"] = "motor coil, 24 V chopped, 1.2 A peak"

ROWS = []


def w(cable, conductor, signal, a, b, length_mm="", notes="", a_conn="", b_conn=""):
    """a, b = (area, ref, pin)"""
    ROWS.append(dict(cable=cable, conductor=conductor, signal=signal, a=a, b=b, length_mm=length_mm, notes=notes, a_conn=a_conn, b_conn=b_conn))


BOX, BASE, ARM = "BOX", "BASE", "ARM"

# ============================== CONTROL BOX =======================================================
w("MATE", "-", "+24V_IN", (BOX, "PS1", "+V"), (BOX, "J1", "1"), notes="adapter plug centre pin", a_conn="P1M 5.5x2.5 plug centre", b_conn="DC-099 centre-pin lug")
w("MATE", "-", "GND", (BOX, "PS1", "-V"), (BOX, "J1", "2"), notes="adapter plug sleeve", a_conn="P1M plug sleeve", b_conn="DC-099 sleeve lug")
w("FH", "F1 lead A", "+24V_IN", (BOX, "J1", "1"), (BOX, "F1", "1"), 80, "solder to the jack centre-pin lug", "DC-099 centre-pin lug (solder)", "fuse holder")
w("FH", "F1 lead B", "+24V_F", (BOX, "F1", "2"), (BOX, "WL1", "1"), 80, "", "fuse holder", "lever port")
w("FH", "spare holder lead 1", "+24V_F", (BOX, "WL1", "2"), (BOX, "K1", "COM"), 100, "cut from the 4th (unused) fuse holder; solder to relay COM pin", "lever port", "relay pin (solder)")
w("FH", "F3 lead A", "+24V_F", (BOX, "WL1", "3"), (BOX, "F3", "1"), 80, "", "lever port", "fuse holder")
w("FH", "F3 lead B", "+24V_LOG", (BOX, "F3", "2"), (BOX, "WL3", "1"), 80, "", "fuse holder", "lever port")
w("FH", "F2 lead A", "VMOT_RLY", (BOX, "K1", "NO"), (BOX, "F2", "1"), 80, "solder to relay NO pin", "relay pin (solder)", "fuse holder")
w("FH", "F2 lead B", "VMOT_SW", (BOX, "F2", "2"), (BOX, "WL2", "1"), 80, "", "fuse holder", "lever port")
w("FH", "spare holder lead 2", "GND", (BOX, "J1", "2"), (BOX, "WL4", "1"), 100, "cut from the 4th fuse holder; solder to jack SLEEVE lug", "DC-099 sleeve lug (solder)", "lever port")
w("PWR", "BR/W offcut", "+24V_LOG", (BOX, "WL3", "2"), (BOX, "U1", "IN+"), 120, "", "lever port", "buck IN+ pad (solder)")
w("PWR", "BR offcut", "GND", (BOX, "WL4", "2"), (BOX, "U1", "IN-"), 120, "", "lever port", "buck IN- pad (solder)")
w("PCB", "-", "GND", (BOX, "U1", "IN-"), (BOX, "U1", "OUT-"), notes="LM2596 module: IN- and OUT- are the same copper")
w("PWR", "O/W offcut", "+5V_BOX", (BOX, "U1", "OUT+"), (BOX, "K1", "C1"), 100, "set U1 to 5.20 V BEFORE connecting", "buck OUT+ pad (solder)", "relay coil pin (solder)")
w("DUP", "red", "+5V_BOX", (BOX, "U1", "OUT+"), (BOX, "U2", "+"), 150, "female end on ULN module '+' pin, other end soldered", "buck OUT+ pad (solder)", "ULN '+' header pin")
w("DUP", "black", "GND", (BOX, "U1", "OUT-"), (BOX, "U2", "-"), 150, "", "buck OUT- pad (solder)", "ULN '-' header pin")
w("DUP", "brown", "RLY_COIL_N", (BOX, "U2", "OUT1"), (BOX, "K1", "C2"), 120, "female end on the motor-socket pin that beeps to ULN2003 pin 16 (OUT1)", "ULN 5-pin socket (OUT1 pin)", "relay coil pin (solder)")
w("BB", "-", "RLY_REQ", (BOX, "U3", "D4"), (BOX, "R2", "1"), notes="R2 lead in the D4 row")
w("SIG", "G/W offcut", "RLY_REQ_R", (BOX, "R2", "2"), (BOX, "S1", "11"), 250, "soldered to R2's other lead (tape it), screw at E-stop NC", "R2 lead (solder)", "E-stop NC terminal 11 (screw)")
w("SIG", "G offcut", "RLY_DRV", (BOX, "S1", "12"), (BOX, "U3", "D5"), 250, "tinned end into the D5 row", "E-stop NC terminal 12 (screw)", "breadboard D5 row")
w("DUP", "yellow", "RLY_DRV", (BOX, "U3", "D5"), (BOX, "U2", "IN1"), 120, "male end in D5 row, female end on ULN IN1", "breadboard D5 row", "ULN IN1 header pin")
w("BB", "-", "RLY_DRV", (BOX, "U3", "D5"), (BOX, "R3", "1"), notes="R3 (100k) lead in the D5 row")
w("BB", "-", "GND", (BOX, "R3", "2"), (BOX, "U3", "GND"), notes="R3 other lead in a Nano GND row")
w("SIG", "B/W offcut", "ESTOP_NO", (BOX, "S1", "13"), (BOX, "U3", "D6"), 250, "", "E-stop NO terminal 13 (screw)", "breadboard D6 row")
w("SIG", "B offcut", "GND", (BOX, "S1", "14"), (BOX, "U3", "GND"), 250, "", "E-stop NO terminal 14 (screw)", "breadboard GND row")
w("BB", "-", "LED_PWR", (BOX, "U3", "D7"), (BOX, "R8", "1"), notes="R8 (220) lead in the D7 row")
w("SIG", "O/W offcut", "LED_A", (BOX, "R8", "2"), (BOX, "D1", "A"), 250, "LED on the box lid; solder + tape", "R8 lead (solder)", "LED long leg (solder)")
w("SIG", "O offcut", "GND", (BOX, "D1", "K"), (BOX, "U3", "GND"), 250, "", "LED short leg (solder)", "breadboard GND row")
w("PWR", "BR/W offcut", "VMOT_SW", (BOX, "WL2", "2"), (BOX, "R4", "1"), 100, "24 V tap kept OFF the breadboard: R4, R6, R7 soldered together on this wire end, taped", "lever port", "solder junction")
w("SOLDER", "-", "VMOT_SW", (BOX, "R4", "1"), (BOX, "R6", "1"), notes="bleeder")
w("SOLDER", "-", "VMOT_SW", (BOX, "R4", "1"), (BOX, "R7", "1"), notes="bleeder")
w("SOLDER", "-", "GND", (BOX, "R6", "2"), (BOX, "R7", "2"))
w("PWR", "BR offcut", "GND", (BOX, "R6", "2"), (BOX, "U1", "OUT-"), 100, "", "solder junction", "buck OUT- pad (solder)")
w("SIG", "G/W offcut", "VMOT_SENSE_BOX", (BOX, "R4", "2"), (BOX, "U3", "A0"), 150, "R4 (100k) lead soldered to the wire, tinned end into A0 row", "R4 lead (solder)", "breadboard A0 row")
w("BB", "-", "VMOT_SENSE_BOX", (BOX, "U3", "A0"), (BOX, "R5", "1"), notes="R5 (10k) lead in the A0 row")
w("BB", "-", "GND", (BOX, "R5", "2"), (BOX, "U3", "GND"), notes="R5 other lead in a GND row")
w("SIG", "G offcut", "GND", (BOX, "U3", "GND"), (BOX, "U1", "OUT-"), 150, "Nano ground = box ground (needed for the ULN input and RS-485)", "breadboard GND row", "buck OUT- pad (solder)")
w("DUP", "red", "+5V_NANO", (BOX, "U3", "5V"), (BOX, "U4", "VCC"), 150, "Nano 5V pin is fed by USB only; never connect the box buck to it", "breadboard 5V row", "RS-485 VCC pin")
w("DUP", "black", "GND", (BOX, "U3", "GND"), (BOX, "U4", "GND"), 150, "", "breadboard GND row", "RS-485 GND pin")
w("DUP", "green", "BOX_485_RO", (BOX, "U4", "RXD"), (BOX, "U3", "D8"), 150, "module output -> Nano D8 (AltSoftSerial RX)", "RS-485 RXD pin", "breadboard D8 row")
w("BB", "-", "BOX_TX", (BOX, "U3", "D9"), (BOX, "R1", "1"), notes="R1 (1k) lead in the D9 row")
w("DUP", "white", "BOX_485_DI", (BOX, "R1", "2"), (BOX, "U4", "TXD"), 150, "R1 lead soldered to the cut end, female end on module TXD", "R1 lead (solder)", "RS-485 TXD pin")

# ---- W1: main detachable cable (box end hard-wired, base end GX16-8 plug P1) ----------------------
for pin, col, sig, box_end, bconn in [
        ("1", "O/W", "VMOT_SW", ("WL2", "3"), "lever port"), ("2", "O", "GND", ("WL4", "3"), "lever port"),
        ("3", "G/W", "VMOT_SW", ("WL2", "4"), "lever port"), ("4", "G", "GND", ("WL4", "4"), "lever port"),
        ("5", "B/W", "RS485_A", ("U4", "A"), "RS-485 A+ screw terminal"), ("6", "B", "RS485_B", ("U4", "B"), "RS-485 B- screw terminal"),
        ("7", "BR/W", "+24V_LOG", ("WL3", "3"), "lever port"), ("8", "BR", "GND", ("WL4", "5"), "lever port")]:
    w("W1", col, sig, (BOX, box_end[0], box_end[1]), (BOX, "P1", pin), 1500, "", bconn, f"GX16-8 plug solder cup {pin}")
for pin, sig in zip("12345678", ["VMOT_SW", "GND", "VMOT_SW", "GND", "RS485_A", "RS485_B", "+24V_LOG", "GND"]):
    w("MATE", "-", sig, (BOX, "P1", pin), (BASE, "J2", pin), notes="GX16-8 plug into base socket (keyed)", a_conn="GX16 plug", b_conn="GX16 socket")

# ============================== ARM BASE ==========================================================
w("PWR", "O/W offcut", "VMOT_SW", (BASE, "J2", "1"), (BASE, "WL5", "1"), 120, "", "GX16 socket cup 1 (solder)", "lever port")
w("PWR", "G/W offcut", "VMOT_SW", (BASE, "J2", "3"), (BASE, "WL5", "2"), 120, "", "GX16 socket cup 3 (solder)", "lever port")
w("PWR", "O offcut", "GND", (BASE, "J2", "2"), (BASE, "WL6", "1"), 120, "", "GX16 socket cup 2 (solder)", "lever port")
w("PWR", "G offcut", "GND", (BASE, "J2", "4"), (BASE, "WL6", "2"), 120, "", "GX16 socket cup 4 (solder)", "lever port")
w("PWR", "BR/W offcut", "+24V_LOG", (BASE, "J2", "7"), (BASE, "WL7", "1"), 120, "", "GX16 socket cup 7 (solder)", "lever port")
w("PWR", "BR offcut", "GND", (BASE, "J2", "8"), (BASE, "WL8", "1"), 120, "", "GX16 socket cup 8 (solder)", "lever port")
w("SIG", "B/W offcut", "RS485_A", (BASE, "J2", "5"), (BASE, "U8", "A"), 150, "keep A/B twisted", "GX16 socket cup 5 (solder)", "RS-485 A+ screw terminal")
w("SIG", "B offcut", "RS485_B", (BASE, "J2", "6"), (BASE, "U8", "B"), 150, "", "GX16 socket cup 6 (solder)", "RS-485 B- screw terminal")
w("PWR2", "pair", "VMOT_SW", (BASE, "WL5", "3"), (BASE, "U5", "VM+"), 150, "check polarity twice: reversed VMOT destroys the drivers", "lever port", "shield VMOT + screw terminal")
w("PWR2", "pair", "GND", (BASE, "WL6", "3"), (BASE, "U5", "VM-"), 150, "", "lever port", "shield VMOT - screw terminal")
w("PWR", "O/W offcut", "VMOT_SW", (BASE, "WL5", "4"), (BASE, "C1", "+"), 150, "proto module VMOT rail", "lever port", "proto pad (solder)")
w("PWR", "O offcut", "GND", (BASE, "WL6", "4"), (BASE, "C2", "-"), 150, "proto module GND rail", "lever port", "proto pad (solder)")
w("PWR", "G/W offcut", "+24V_LOG", (BASE, "WL7", "2"), (BASE, "U7", "IN+"), 100, "", "lever port", "buck IN+ pad (solder)")
w("PWR", "G offcut", "GND", (BASE, "WL8", "2"), (BASE, "U7", "IN-"), 100, "", "lever port", "buck IN- pad (solder)")
w("PCB", "-", "GND", (BASE, "U7", "IN-"), (BASE, "U7", "OUT-"), notes="LM2596 module common ground")
w("PWR", "fan red lead", "+24V_LOG", (BASE, "WL7", "3"), (BASE, "FAN1", "+"), 150, "fan's own lead", "lever port", "fan lead")
w("PWR", "fan black lead", "GND", (BASE, "WL8", "3"), (BASE, "FAN1", "-"), 150, "fan's own lead", "lever port", "fan lead")
w("PWR", "B/W offcut", "+7V5", (BASE, "U7", "OUT+"), (BASE, "U5", "VIN"), 150, "solder to the UNDERSIDE of the Mega VIN header pin (shield covers the top); set U7 to 7.5 V first", "buck OUT+ pad (solder)", "Mega VIN pin, underside (solder)")
w("PWR", "B offcut", "GND", (BASE, "U7", "OUT-"), (BASE, "U5", "GND1"), 150, "underside of a Mega GND pin", "buck OUT- pad (solder)", "Mega GND pin, underside (solder)")
w("PCB", "-", "GND", (BASE, "U5", "GND1"), (BASE, "U5", "GND2"), notes="Mega ground plane")
w("PCB", "-", "GND", (BASE, "U5", "GND2"), (BASE, "U5", "GND3"), notes="Mega ground plane")
w("PCB", "-", "GND", (BASE, "U5", "GND1"), (BASE, "U5", "VM-"), notes="CNC shield joins motor GND and Arduino GND - verify by continuity")
for s in ("X-G", "Y-G", "Z-G"):
    w("PCB", "-", "GND", (BASE, "U5", "GND1"), (BASE, "U5", s), notes="shield endstop GND row")
# motors J1-J3: their own leads plug onto the shield headers
for m, ax, area in (("M1", "X", BASE), ("M2", "Y", ARM), ("M3", "Z", ARM)):
    j = {"X": 1, "Y": 2, "Z": 3}[ax]
    for pin, col, c in (("1", "BLK", "2B"), ("2", "GRN", "2A"), ("3", "RED", "1A"), ("4", "BLU", "1B")):
        w("MLEAD", col, f"J{j}_{c}", (area, m, pin), (BASE, "U5", f"{ax}.{c}"), 1000,
          "Harwin 4-pin plug onto the shield header; coil A (BLK/GRN) on 2B/2A, coil B (RED/BLU) on 1A/1B", f"motor lead {col}", f"shield {ax} motor header")
# J1 limit loop (in the base, Cat6 offcut)
w("SIG", "O/W offcut", "LIM1_S", (BASE, "U5", "X-S"), (BASE, "SW1", "COM"), 300, "female Dupont end on the X- S pin", "shield X- endstop S pin", "switch COM (solder)")
w("SIG", "O offcut", "LIM1_M", (BASE, "SW1", "NC"), (BASE, "SW2", "COM"), 300, "", "switch NC (solder)", "switch COM (solder)")
w("SIG", "G/W offcut", "GND", (BASE, "SW2", "NC"), (BASE, "U5", "X-G"), 300, "", "switch NC (solder)", "shield X- endstop GND pin")
# J1 encoder (in the base)
w("SIG", "G offcut", "ENC1_SDA", (BASE, "U9", "SD0"), (BASE, "U10", "SDA"), 250, "pair with GND", "TCA SD0 pad (solder)", "encoder SDA pin (solder)")
w("SIG", "B/W offcut", "ENC1_SCL", (BASE, "U9", "SC0"), (BASE, "U10", "SCL"), 250, "pair with 3V3", "TCA SC0 pad (solder)", "encoder SCL pin (solder)")
w("SIG", "B offcut", "+3V3", (BASE, "U9", "VIN"), (BASE, "U10", "VCC"), 250, "", "TCA VIN pad (solder)", "encoder VCC pin (solder)")
w("SIG", "BR offcut", "GND", (BASE, "U9", "GND"), (BASE, "U10", "GND"), 250, "", "TCA GND pad (solder)", "encoder GND pin (solder)")
w("SOLDER", "-", "GND", (BASE, "U10", "DIR"), (BASE, "U10", "GND"), notes="DIR tied to GND at the module (floating DIR is erratic)")

# ---- Mega <-> proto module (Dupont male end in the Mega header, cut end soldered on the proto module) ----
w("DUP", "orange", "J5_STEP", (BASE, "U5", "D22"), (BASE, "U6", "STEP"), 200, "", "Mega D22", "proto pad at A4988 STEP")
w("DUP", "yellow", "J5_DIR", (BASE, "U5", "D23"), (BASE, "U6", "DIR"), 200, "", "Mega D23", "proto pad at A4988 DIR")
w("DUP", "green", "J5_EN", (BASE, "U5", "D24"), (BASE, "U6", "EN"), 200, "", "Mega D24", "proto pad at A4988 EN")
w("DUP", "red", "+5V_MEGA", (BASE, "U5", "5V"), (BASE, "U6", "VDD"), 200, "female end on ICSP (2560) pin 2", "Mega ICSP pin 2 (5V)", "proto 5V rail")
w("DUP", "black", "GND", (BASE, "U5", "GND2"), (BASE, "U6", "GND"), 200, "female end on ICSP (2560) pin 6", "Mega ICSP pin 6 (GND)", "proto GND rail")
w("DUP", "white", "+3V3", (BASE, "U5", "3V3"), (BASE, "U9", "VIN"), 200, "soldered to the UNDERSIDE of the Mega 3V3 header pin", "Mega 3V3 pin, underside (solder)", "proto 3V3 rail")
w("DUP", "blue", "I2C_SDA", (BASE, "U5", "D20"), (BASE, "U9", "SDA"), 200, "", "Mega D20/SDA", "TCA SDA pad")
w("DUP", "purple", "I2C_SCL", (BASE, "U5", "D21"), (BASE, "U9", "SCL"), 200, "", "Mega D21/SCL", "TCA SCL pad")
w("DUP", "grey", "VMOT_SENSE_ARM", (BASE, "U5", "A8"), (BASE, "R14", "2"), 200, "", "Mega A8", "proto pad (divider mid-point)")
w("DUP", "brown", "MEGA_TX", (BASE, "U5", "D18"), (BASE, "R10", "1"), 200, "", "Mega D18/TX1", "proto pad (R10)")
w("DUP", "green", "MEGA_485_DI", (BASE, "R10", "2"), (BASE, "U8", "TXD"), 150, "", "proto pad (R10)", "RS-485 TXD pin")
w("DUP", "blue", "MEGA_485_RO", (BASE, "U8", "RXD"), (BASE, "U5", "D19"), 200, "module output -> Mega RX1", "RS-485 RXD pin", "Mega D19/RX1")
w("DUP", "red", "+5V_MEGA", (BASE, "R13", "2"), (BASE, "U8", "VCC"), 150, "", "proto 5V rail", "RS-485 VCC pin")
w("DUP", "black", "GND", (BASE, "U5", "GND3"), (BASE, "U8", "GND"), 200, "", "Mega GND (digital header)", "RS-485 GND pin")
# ---- proto module internal links ----
w("PCB", "-", "GND", (BASE, "U6", "GND"), (BASE, "U6", "GNDM"), notes="A4988 carrier: both GND pins common")
for a, b, sig in [
        (("U6", "VDD"), ("U6", "MS1"), "+5V_MEGA"), (("U6", "MS1"), ("U6", "MS2"), "+5V_MEGA"), (("U6", "VDD"), ("R11", "2"), "+5V_MEGA"),
        (("R11", "2"), ("R12", "2"), "+5V_MEGA"), (("R12", "2"), ("R13", "2"), "+5V_MEGA"),
        (("U6", "GND"), ("U6", "MS3"), "GND"), (("U6", "RST"), ("U6", "SLP"), "J5_SLP"), (("U6", "EN"), ("R11", "1"), "J5_EN"),
        (("C1", "+"), ("U6", "VMOT"), "VMOT_SW"), (("C1", "+"), ("R16", "1"), "VMOT_SW"), (("C1", "+"), ("R14", "1"), "VMOT_SW"),
        (("C1", "-"), ("C2", "+"), "CAP_MID"), (("C2", "+"), ("R16", "2"), "CAP_MID"), (("R16", "2"), ("R17", "1"), "CAP_MID"),
        (("C2", "-"), ("R17", "2"), "GND"), (("C2", "-"), ("U6", "GNDM"), "GND"), (("C2", "-"), ("R15", "2"), "GND"), (("U6", "GND"), ("C2", "-"), "GND"),
        (("R14", "2"), ("R15", "1"), "VMOT_SENSE_ARM"),
        (("U9", "SDA"), ("R12", "1"), "I2C_SDA"), (("U9", "SCL"), ("R13", "1"), "I2C_SCL"),
        (("U9", "GND"), ("U6", "GND"), "GND"), (("U9", "A0"), ("U9", "GND"), "GND"), (("U9", "A1"), ("U9", "GND"), "GND"), (("U9", "A2"), ("U9", "GND"), "GND"),
        (("U9", "RST"), ("U9", "VIN"), "+3V3")]:
    w("PROTO", "-", sig, (BASE, a[0], a[1]), (BASE, b[0], b[1]))
for n in range(5):   # optional downstream pull-ups (fit only if the encoder modules have none)
    w("PROTO", "-", f"ENC{n + 1}_SDA", (BASE, f"R{20 + 2 * n}", "1"), (BASE, "U9", f"SD{n}"), notes="ONLY IF FITTED")
    w("PROTO", "-", f"ENC{n + 1}_SCL", (BASE, f"R{21 + 2 * n}", "1"), (BASE, "U9", f"SC{n}"), notes="ONLY IF FITTED")
    w("PROTO", "-", "+3V3", (BASE, f"R{20 + 2 * n}", "2"), (BASE, "U9", "VIN"), notes="ONLY IF FITTED")
    w("PROTO", "-", "+3V3", (BASE, f"R{21 + 2 * n}", "2"), (BASE, "U9", "VIN"), notes="ONLY IF FITTED")

# ============================== ON THE ARM ========================================================
# ---- W3: J4/J5 motor extensions: base end = female Dupont (J4 on shield A header) / soldered on proto (J5)
for k, (pair, col, sig, base_end, bconn, motor_pin, mcol) in enumerate([
        ("1", "O/W", "J4_2B", ("U5", "A.2B"), "shield A motor header (female Dupont)", ("M4", "1"), "BLK"),
        ("1", "O", "J4_2A", ("U5", "A.2A"), "shield A motor header (female Dupont)", ("M4", "2"), "GRN"),
        ("2", "G/W", "J4_1A", ("U5", "A.1A"), "shield A motor header (female Dupont)", ("M4", "3"), "RED"),
        ("2", "G", "J4_1B", ("U5", "A.1B"), "shield A motor header (female Dupont)", ("M4", "4"), "BLU"),
        ("3", "B/W", "J5_2B", ("U6", "2B"), "proto pad at A4988 2B (solder)", ("M5", "1"), "BLK"),
        ("3", "B", "J5_2A", ("U6", "2A"), "proto pad at A4988 2A (solder)", ("M5", "2"), "GRN"),
        ("4", "BR/W", "J5_1A", ("U6", "1A"), "proto pad at A4988 1A (solder)", ("M5", "3"), "RED"),
        ("4", "BR", "J5_1B", ("U6", "1B"), "proto pad at A4988 1B (solder)", ("M5", "4"), "BLU")], start=1):
    sp = f"SP{k}"
    w("W3", col, sig, (BASE, base_end[0], base_end[1]), (ARM, sp, "1"), 1100, f"pair {pair} = one coil; staggered splice in the forearm", bconn, "staggered solder splice, taped")
    w("MLEAD", mcol, sig, (ARM, sp, "1"), (ARM, motor_pin[0], motor_pin[1]), 400, "17HS13-1334S factory lead (400 mm)", "staggered solder splice, taped", f"motor lead {mcol}")

# ---- W4 / W5: encoders (SDA paired with GND, SCL paired with 3V3) ----------------------------------
for cable, encs in (("W4", ((2, "U11", 1), (3, "U12", 2))), ("W5", ((4, "U13", 3), (5, "U14", 4)))):
    cols = iter(["O/W", "O", "G/W", "G", "B/W", "B", "BR/W", "BR"])
    for j, ref, ch in encs:
        L = {2: 450, 3: 700, 4: 950, 5: 1100}[j]
        w(cable, next(cols), f"ENC{j}_SCL", (BASE, "U9", f"SC{ch}"), (ARM, ref, "SCL"), L, "twisted with the 3V3 wire", f"TCA SC{ch} pad (solder)", "encoder SCL pin (solder)")
        w(cable, next(cols), "+3V3", (BASE, "U9", "VIN"), (ARM, ref, "VCC"), L, "", "proto 3V3 rail", "encoder VCC pin (solder)")
        w(cable, next(cols), f"ENC{j}_SDA", (BASE, "U9", f"SD{ch}"), (ARM, ref, "SDA"), L, "twisted with the GND wire", f"TCA SD{ch} pad (solder)", "encoder SDA pin (solder)")
        w(cable, next(cols), "GND", (BASE, "U9", "GND"), (ARM, ref, "GND"), L, "", "proto GND rail", "encoder GND pin (solder)")
        w("SOLDER", "-", "GND", (ARM, ref, "DIR"), (ARM, ref, "GND"), notes="DIR tied to GND at the module")

# ---- W6: servo power + signals, J2/J3 limit loops ------------------------------------------------
w("W6", "O/W", "VMOT_SW", (BASE, "WL5", "5"), (ARM, "U15", "IN+"), 950, "servo buck input (switched by the E-stop relay)", "lever port", "buck IN+ pad (solder)")
w("W6", "O", "GND", (BASE, "WL6", "5"), (ARM, "U15", "IN-"), 950, "", "lever port", "buck IN- pad (solder)")
w("W6", "G/W", "SERVO_J6_SIG", (BASE, "U5", "D44"), (ARM, "SV1", "3"), 1100, "male Dupont end soldered at the arm end, plugs into the servo's orange socket", "Mega D44 (male Dupont)", "servo plug signal (male Dupont)")
w("W6", "G", "SERVO_GRIP_SIG", (BASE, "U5", "D45"), (ARM, "SV2", "3"), 1200, "crosses J6: service loop", "Mega D45 (male Dupont)", "servo plug signal (male Dupont)")
w("W6", "B/W", "LIM2_S", (BASE, "U5", "Y-S"), (ARM, "SW3", "COM"), 450, "breaks out at J2", "shield Y- S pin (female Dupont)", "switch COM (solder)")
w("W6", "B", "GND", (BASE, "U5", "Y-G"), (ARM, "SW4", "NC"), 450, "breaks out at J2", "shield Y- GND pin (female Dupont)", "switch NC (solder)")
w("W6", "BR/W", "LIM3_S", (BASE, "U5", "Z-S"), (ARM, "SW5", "COM"), 700, "breaks out at J3", "shield Z- S pin (female Dupont)", "switch COM (solder)")
w("W6", "BR", "GND", (BASE, "U5", "Z-G"), (ARM, "SW6", "NC"), 700, "breaks out at J3", "shield Z- GND pin (female Dupont)", "switch NC (solder)")
w("SIG", "offcut", "LIM2_M", (ARM, "SW3", "NC"), (ARM, "SW4", "COM"), 150, "between the J2 (-) and (+) switches", "switch NC (solder)", "switch COM (solder)")
w("SIG", "offcut", "LIM3_M", (ARM, "SW5", "NC"), (ARM, "SW6", "COM"), 150, "between the J3 (-) and (+) switches", "switch NC (solder)", "switch COM (solder)")
w("PCB", "-", "GND", (ARM, "U15", "IN-"), (ARM, "U15", "OUT-"), notes="LM2596 module common ground")
w("SOLDER", "-", "+6V_SERVO", (ARM, "U15", "OUT+"), (ARM, "C3", "+"), notes="C3 soldered across the buck output pads (stripe = -)")
w("SOLDER", "-", "GND", (ARM, "U15", "OUT-"), (ARM, "C3", "-"))
w("PWR", "offcut + male Dupont", "+6V_SERVO", (ARM, "U15", "OUT+"), (ARM, "SV1", "2"), 150, "set U15 to 6.0 V before plugging servos in", "buck OUT+ pad (solder)", "servo plug red (male Dupont)")
w("PWR", "offcut + male Dupont", "GND", (ARM, "U15", "OUT-"), (ARM, "SV1", "1"), 150, "", "buck OUT- pad (solder)", "servo plug brown (male Dupont)")
w("PWR", "offcut + male Dupont", "+6V_SERVO", (ARM, "U15", "OUT+"), (ARM, "SV2", "2"), 300, "crosses J6: service loop", "buck OUT+ pad (solder)", "servo plug red (male Dupont)")
w("PWR", "offcut + male Dupont", "GND", (ARM, "U15", "OUT-"), (ARM, "SV2", "1"), 300, "crosses J6: service loop", "buck OUT- pad (solder)", "servo plug brown (male Dupont)")

# lever connectors: all ports of one lever are joined inside it
for ref, n, sig, area in (("WL1", 3, "+24V_F", BOX), ("WL2", 4, "VMOT_SW", BOX), ("WL3", 3, "+24V_LOG", BOX), ("WL4", 5, "GND", BOX),
                          ("WL5", 5, "VMOT_SW", BASE), ("WL6", 5, "GND", BASE), ("WL7", 3, "+24V_LOG", BASE), ("WL8", 3, "GND", BASE)):
    for k in range(2, n + 1):
        w("BUS", "-", sig, (area, ref, "1"), (area, ref, str(k)))


def main():
    out = pathlib.Path(__file__).with_name("fm_harness.csv")
    cols = ["wire_id", "cable", "conductor", "signal", "voltage", "gauge", "length_mm",
            "from_area", "from_ref", "from_connector", "from_pin", "to_area", "to_ref", "to_connector", "to_pin", "cable_description", "notes"]
    counters = {}
    with out.open("w", newline="") as f:
        wr = csv.DictWriter(f, fieldnames=cols)
        wr.writeheader()
        for r in ROWS:
            counters[r["cable"]] = counters.get(r["cable"], 0) + 1
            desc, gauge = CABLES[r["cable"]]
            wr.writerow(dict(
                wire_id=f"{r['cable']}-{counters[r['cable']]:02d}", cable=r["cable"], conductor=r["conductor"], signal=r["signal"],
                voltage=VOLT[r["signal"]], gauge=gauge, length_mm=r["length_mm"],
                from_area=r["a"][0], from_ref=r["a"][1], from_connector=r["a_conn"], from_pin=r["a"][2],
                to_area=r["b"][0], to_ref=r["b"][1], to_connector=r["b_conn"], to_pin=r["b"][2],
                cable_description=desc, notes=r["notes"]))
    print(f"wrote {out} ({len(ROWS)} rows)")


if __name__ == "__main__":
    main()
