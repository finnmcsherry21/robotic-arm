"""Wiring diagram + connector drawings (SVG and PNG) for the FM arm.

    python electrical/tools/gen_drawings.py   -> electrical/drawings/*.svg, *.png
Every connector drawing states whether it is the MATING FACE (looking into the connector from the
side the other half plugs in) or the WIRE-ENTRY / SOLDER side (the side you solder or screw wires to).
"""
import pathlib

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Circle, FancyBboxPatch, Rectangle  # noqa: E402

OUT = pathlib.Path(__file__).resolve().parents[1] / "drawings"
C = {"24": "#d62728", "VM": "#ff7f0e", "GND": "black", "SIG": "#1f77b4", "I2C": "#2ca02c", "485": "#9467bd", "MOT": "#8c564b", "5V": "#e377c2"}


def save(fig, name):
    OUT.mkdir(parents=True, exist_ok=True)
    fig.savefig(OUT / f"{name}.svg", bbox_inches="tight")
    fig.savefig(OUT / f"{name}.png", dpi=130, bbox_inches="tight")
    plt.close(fig)


# ----------------------------------------------------------------------------------------- wiring diagram
def box(ax, x, y, w, h, title, lines=(), fc="#fffbe6"):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.4", fc=fc, ec="black", lw=1))
    ax.text(x + w / 2, y + h - 1.2, title, ha="center", va="top", fontsize=7.5, weight="bold")
    for k, t in enumerate(lines):
        ax.text(x + 0.6, y + h - 3.4 - 1.7 * k, t, ha="left", va="top", fontsize=5.6)


def wire(ax, pts, col, label=None, lw=1.6, lpos=0.5, dy=0.6):
    xs, ys = zip(*pts)
    ax.plot(xs, ys, color=col, lw=lw, solid_capstyle="round")
    if label:
        i = max(0, min(len(pts) - 2, int(lpos * (len(pts) - 1))))
        mx, my = (pts[i][0] + pts[i + 1][0]) / 2, (pts[i][1] + pts[i + 1][1]) / 2
        ax.text(mx, my + dy, label, fontsize=5.3, color=col, ha="center", va="bottom",
                bbox=dict(fc="white", ec="none", pad=0.3, alpha=0.85))


def wiring_diagram():
    fig, ax = plt.subplots(figsize=(17, 11))
    ax.set_xlim(0, 170); ax.set_ylim(0, 110); ax.axis("off")
    for x0, x1, t in ((1, 52, "CONTROL BOX (on the desk)"), (55, 112, "ARM BASE"), (115, 169, "ON THE ARM")):
        ax.add_patch(Rectangle((x0, 1), x1 - x0, 104, fc="none", ec="grey", ls="--"))
        ax.text((x0 + x1) / 2, 106.5, t, ha="center", fontsize=11, weight="bold")
    # ---- box
    box(ax, 2, 92, 14, 9, "PS1 GST120A24-P1M", ["Mean Well 24 V 5 A", "plug 5.5x2.5, centre +"])
    box(ax, 19, 92, 11, 9, "J1 panel jack", ["DC-099 5.5x2.5", "pin = +24 V"])
    box(ax, 33, 92, 8, 9, "F1 5 A", ["owned ATO", "inline holder"])
    box(ax, 44, 92, 7, 9, "WL1", ["lever 1:2", "+24V_F"])
    box(ax, 33, 78, 11, 10, "K1 relay", ["SRD-05VDC-SL-C", "COM <- +24V_F", "NO -> F2"])
    box(ax, 46, 78, 5.5, 10, "F2 3 A", ["VMOT_SW"])
    box(ax, 44, 64, 7, 10, "WL2", ["lever 1:3", "VMOT_SW", "+ R6/R7 bleed", "+ R4 sense"])
    box(ax, 33, 64, 9, 10, "F3 1 A", ["+24V_LOG"])
    box(ax, 33, 50, 9, 10, "WL3", ["lever 1:2", "+24V_LOG"])
    box(ax, 44, 50, 7, 10, "WL4", ["lever 1:4", "GND"])
    box(ax, 19, 66, 11, 10, "U1 LM2596", ["set 5.20 V", "relay coil +", "ULN '+'"])
    box(ax, 19, 50, 11, 12, "U2 ULN2003", ["IN1 <- E-stop NC", "OUT1 -> coil -", "(flyback diode", "built in)"])
    box(ax, 2, 72, 14, 14, "S1 E-STOP", ["NC 11-12 in relay", "  drive loop", "NO 13-14 -> D6", "(pressed = LOW)"], fc="#ffe0e0")
    box(ax, 2, 40, 14, 28, "U3 Arduino Nano", ["USB to laptop (power", "  + data, 115200)", "D4 -> 330R -> NC 11", "D5 <- NC 12 (sense)",
                                               "D6 <- NO 13", "D7 -> 220R -> LED", "A0 <- VMOT 100k/10k", "D9 -> 1k -> RS485 TXD", "D8 <- RS485 RXD",
                                               "5V -> RS485 VCC", "GND -> box GND"])
    box(ax, 19, 34, 11, 12, "U4 RS-485", ["auto-direction", "A+ / B-", "no 120R link"])
    box(ax, 2, 28, 14, 8, "D1 LED (lid)", ["green = power on", "blink = needs reset"])
    ax.text(3, 22, "Laptop USB -> Nano (fmarm Python package)", fontsize=7, color=C["SIG"])
    wire(ax, [(16, 96), (19, 96)], C["24"], "+24V_IN")
    wire(ax, [(30, 96), (33, 96)], C["24"], "")
    wire(ax, [(41, 96), (44, 96)], C["24"], "+24V_F")
    wire(ax, [(47.5, 92), (47.5, 90), (38, 90), (38, 88)], C["24"], "COM", lpos=0.4)
    wire(ax, [(44, 83), (46, 83)], C["VM"], "NO")
    wire(ax, [(48.7, 78), (48.7, 74)], C["VM"], "")
    wire(ax, [(45, 92), (45, 91), (43, 91), (43, 76), (37.5, 76), (37.5, 74)], C["24"], "", lpos=0.6)
    wire(ax, [(37.5, 64), (37.5, 60)], C["24"], "")
    wire(ax, [(33, 55), (30, 55), (30, 70)], C["24"], "", lpos=0.5)
    wire(ax, [(24.5, 66), (24.5, 62)], C["5V"], "+5.2 V")
    wire(ax, [(24.5, 76), (24.5, 82), (33, 82)], C["5V"], "coil +", lpos=0.8)
    wire(ax, [(30, 52), (32, 52), (32, 80), (33, 80)], C["SIG"], "OUT1 -> coil -", lpos=0.5, dy=-2.5)
    wire(ax, [(16, 60), (17.5, 60), (17.5, 76), (16, 76)], C["SIG"], "D4 / D5", lpos=0.5)
    wire(ax, [(9, 72), (9, 70), (17, 70), (17, 57), (19, 57)], C["SIG"], "NC12 -> IN1", lpos=0.75)
    wire(ax, [(16, 44), (19, 44)], C["SIG"], "TX/RX")
    wire(ax, [(9, 40), (9, 36)], C["SIG"], "")
    # W1
    wire(ax, [(51, 69), (54, 69), (54, 66), (56, 66)], C["VM"], "W1 1+3", lpos=0.0, lw=2.5)
    wire(ax, [(51, 55), (53, 55), (53, 63), (56, 63)], C["GND"], "W1 2,4,8", lpos=0.0, lw=2.5, dy=-2)
    wire(ax, [(42, 53), (43, 53), (43, 47), (52, 47), (52, 60), (56, 60)], C["24"], "W1 pin 7", lpos=0.4, lw=2.0)
    wire(ax, [(30, 40), (51, 40), (51, 57), (56, 57)], C["485"], "W1 5/6 RS-485 A/B (one pair)", lpos=0.2, lw=2.0)
    ax.text(40, 30, "W1 = 1.5 m Cat6 (24 AWG stranded), hard-wired in the box,\nGX16-8 plug P1 at the base end -> base socket J2", fontsize=7, ha="center",
            bbox=dict(fc="#eef", ec="grey"))
    # ---- base
    box(ax, 56, 55, 10, 14, "J2 GX16-8", ["panel socket", "1,3 VMOT_SW", "2,4,8 GND", "5 A, 6 B", "7 +24V_LOG"])
    box(ax, 68, 88, 9, 9, "WL5 / WL6", ["VMOT 1:4", "GND 1:5"])
    box(ax, 68, 74, 9, 9, "WL7 / WL8", ["+24V_LOG 1:2", "GND 1:2"])
    box(ax, 80, 74, 9, 8, "U7 LM2596", ["set 7.5 V", "-> Mega VIN"])
    box(ax, 80, 88, 9, 8, "FAN1", ["Nidec 24 V", "0.1 A"])
    box(ax, 80, 22, 30, 46, "U5 Mega 2560 + CNC Shield V3", ["shield VMOT screw terminal <- WL5 / WL6",
                                                             "X = J1 (1/16), Y = J2, Z = J3, A = J4 (1/8)",
                                                             "A-axis jumpers -> D12/D13", "X-/Y-/Z- endstops = J1/J2/J3 limit loops",
                                                             "D18/D19 Serial1 -> base RS-485", "D20/D21 I2C -> TCA9548A (proto)",
                                                             "D22/D23/D24 -> J5 A4988 (proto)", "D44 J6 servo, D45 gripper (W6)",
                                                             "A8 <- VMOT 100k/10k (proto)", "VIN / 3V3: solder on underside",
                                                             "5V / GND: ICSP header pins 2 / 6", "", "M1 (J1) plugs into X header",
                                                             "M2 (J2) -> Y, M3 (J3) -> Z", "W3 J4 pair -> A header"], fc="#eef8ff")
    box(ax, 56, 18, 21, 32, "PROTO module (beside the Mega)", ["U6 A4988 (J5) in female headers", "  MS1+MS2 5V, MS3 GND = 1/8",
                                                                "  RESET-SLEEP tied, EN 10k pull-up", "C1+C2 1000uF in series + 2x100k",
                                                                "R14/R15 VMOT sense -> A8", "U9 TCA9548A @0x70 on 3V3",
                                                                "  SD0..4/SC0..4 = J1..J5 encoders", "  R12/R13 10k pull-ups to 5V",
                                                                "U8 RS-485 + R10 1k", "U10 encoder J1 (Dupont, base)"], fc="#f0fff0")
    wire(ax, [(66, 66), (72, 66), (72, 88)], C["VM"], "VMOT", lpos=0.3)
    wire(ax, [(66, 62), (73.5, 62), (73.5, 74)], C["24"], "+24V_LOG", lpos=0.0)
    wire(ax, [(77, 92), (80, 92)], C["24"], "")
    wire(ax, [(77, 78), (80, 78)], C["24"], "")
    wire(ax, [(84.5, 74), (84.5, 68)], C["5V"], "7.5 V")
    wire(ax, [(77, 90), (95, 90), (95, 68)], C["VM"], "shield VMOT", lpos=0.6)
    wire(ax, [(68, 89), (67.5, 89), (67.5, 50)], C["VM"], "proto VMOT", lpos=0.5)
    wire(ax, [(60.5, 55), (60.5, 50)], C["485"], "")
    wire(ax, [(77, 40), (80, 40)], C["SIG"], "Dupont")
    # ---- arm
    box(ax, 117, 88, 15, 12, "M2 J2 / M3 J3", ["17HS16-2004S", "own 1 m leads ->", "shield Y / Z"])
    box(ax, 135, 88, 15, 12, "M4 J4 / M5 J5", ["17HS13-1334S", "400 mm leads,", "staggered splices"])
    box(ax, 117, 66, 15, 14, "U11..U14 AS5600", ["J2..J5 joint outputs", "3.3 V, DIR->GND", "SDA+GND / SCL+3V3", "pairs"])
    box(ax, 135, 66, 15, 14, "Limit switches", ["2x NC in series per", "joint: J2 SW3/4,", "J3 SW5/6", "(J1 SW1/2 in base)"])
    box(ax, 117, 40, 15, 16, "U15 LM2596 (forearm)", ["set 6.0 V", "+ C3 1000 uF", "fed from VMOT_SW", "(E-stop cuts it)"])
    box(ax, 135, 40, 15, 16, "SV1 J6 / SV2 gripper", ["MG996R", "brown GND, red 6 V,", "orange signal", "(male Dupont ends)"])
    wire(ax, [(110, 64), (114, 64), (114, 94), (117, 94)], C["MOT"], "M2/M3 leads", lpos=0.5)
    wire(ax, [(110, 62), (152, 62), (152, 94), (150, 94)], C["MOT"], "W3: 4 pairs, one per coil (J4 -> shield A, J5 -> proto)", lpos=0.25)
    wire(ax, [(77, 30), (113, 30), (113, 73), (117, 73)], C["I2C"], "W4 (J2,J3)  W5 (J4,J5) encoders", lpos=0.3)
    wire(ax, [(110, 50), (116, 50), (116, 46), (117, 46)], C["VM"], "W6 VMOT + GND", lpos=0.2)
    wire(ax, [(110, 26), (153, 26), (153, 48), (150, 48)], C["SIG"], "W6 D44 / D45 servo signals", lpos=0.3)
    wire(ax, [(110, 28), (154, 28), (154, 73), (150, 73)], C["SIG"], "W6 Y-/Z- limit loops", lpos=0.6, dy=-2)
    wire(ax, [(132, 48), (135, 48)], C["5V"], "6 V")
    ax.text(142, 12, "All Cat6 offcuts: 24 AWG stranded.\nSplices: solder, stagger, tape (no heat gun).\nService loops: docs/electrical-harness-routing.md",
            fontsize=7, ha="center", bbox=dict(fc="#eef", ec="grey"))
    handles = [plt.Line2D([], [], color=v, lw=2, label=k) for k, v in
               {"+24 V (always on)": C["24"], "VMOT_SW (switched by E-stop relay)": C["VM"], "GND": C["GND"], "logic signal": C["SIG"],
                "I2C encoders": C["I2C"], "RS-485": C["485"], "motor coil": C["MOT"], "5-7.5 V regulated": C["5V"]}.items()]
    ax.legend(handles=handles, loc="lower left", fontsize=7, ncol=4, bbox_to_anchor=(0.0, -0.03))
    ax.set_title("FM arm - wiring overview (pin-by-pin detail: harness/fm_harness.csv, schematic: kicad/fm_arm.pdf)", fontsize=12)
    save(fig, "wiring_diagram")


# ----------------------------------------------------------------------------------------- connector drawings
def pinbox(ax, x, y, label, num, col="#ddd", r=0.45, rot=0):
    ax.add_patch(Circle((x, y), r, fc=col, ec="black"))
    ax.text(x, y, num, ha="center", va="center", fontsize=7, weight="bold")
    if label:
        ax.text(x, y - r - 0.25, label, ha="right" if rot else "center", va="top", fontsize=6, rotation=rot, rotation_mode="anchor")


def panel(ax, title, view):
    ax.set_aspect("equal"); ax.axis("off")
    ax.set_title(title, fontsize=9, weight="bold")
    ax.text(0.5, -0.02, view, transform=ax.transAxes, ha="center", va="top", fontsize=7, color="#a00", wrap=True)


def connectors():
    import math
    fig, axs = plt.subplots(3, 3, figsize=(16, 16))
    axs = axs.ravel()
    sig = {1: ("VMOT_SW", C["VM"]), 2: ("GND", "#999"), 3: ("VMOT_SW", C["VM"]), 4: ("GND", "#999"), 5: ("RS485 A", C["485"]),
           6: ("RS485 B", C["485"]), 7: ("+24V_LOG", C["24"]), 8: ("GND", "#999")}
    cat = {1: "O/W", 2: "O", 3: "G/W", 4: "G", 5: "B/W", 6: "B", 7: "BR/W", 8: "BR"}
    for k, (ttl, view, mirror) in enumerate([
            ("J2 GX16-8 panel socket (arm base)", "MATING FACE: looking INTO the socket from outside the base.\nPin positions are schematic: always use the numbers moulded on the insert.", False),
            ("P1 GX16-8 cable plug (end of W1)", "WIRE-ENTRY / SOLDER-CUP side (mirror of its mating face).\nSolder Cat6 colours as shown; 5 A per pin (seller listing).", True)]):
        ax = axs[k]; panel(ax, ttl, view)
        ax.add_patch(Circle((0, 0), 4.2, fc="#f4f4f4", ec="black", lw=1.5))
        ax.add_patch(Rectangle((-0.5, 3.9), 1.0, 0.8, fc="black"))
        ax.text(0, 5.0, "key", ha="center", fontsize=7)
        for n in range(1, 8):
            a = math.radians(90 - 360 / 7 * (n - 0.5)) * (-1 if mirror else 1) + (math.pi if mirror else 0) * 0
            a = math.radians(90 - (360 / 7) * (n - 0.5)) if not mirror else math.radians(90 + (360 / 7) * (n - 0.5))
            x, y = 2.7 * math.cos(a), 2.7 * math.sin(a)
            pinbox(ax, x, y, f"{sig[n][0]}\n{cat[n]}", str(n), sig[n][1])
        pinbox(ax, 0, 0, f"{sig[8][0]}\n{cat[8]}", "8", sig[8][1])
        ax.set_xlim(-5.5, 5.5); ax.set_ylim(-5.5, 5.8)
    # CNC shield motor header
    ax = axs[2]; panel(ax, "CNC Shield V3 motor header (X=J1, Y=J2, Z=J3, A=J4)",
                       "Looking DOWN at the shield (mating face of the header pins).\nOrder follows the A4988 pins 2B-2A-1A-1B (Pololu pinout); confirm with a beep test\nfrom each header pin to the driver socket pin.")
    ax.add_patch(Rectangle((-3.5, -1.5), 7, 5, fc="#c33", ec="black", alpha=0.25))
    ax.add_patch(Rectangle((-1.2, 0.2), 2.4, 3.0, fc="#225", ec="black")); ax.text(0, 1.7, "A4988\n(pot side\naway from\nheader)", color="white", ha="center", va="center", fontsize=6)
    for i, (p, lead, col) in enumerate((("2B", "BLK (A)", "black"), ("2A", "GRN (A\\)", "green"), ("1A", "RED (B)", "red"), ("1B", "BLU (B\\)", "blue"))):
        pinbox(ax, -2.25 + 1.5 * i, -0.6, f"{p}\nlead {lead}", str(i + 1), col)
    ax.text(0, -3.0, "Motor plug pin 1-4 = BLK, GRN, RED, BLU.\nPairs BLK/GRN and RED/BLU must stay on (2B,2A) and (1A,1B).\nWrong direction is fixed in software (fmarm cal motor-sign), not by re-wiring.\nNever plug/unplug a motor with power on.", ha="center", va="top", fontsize=6.5)
    ax.set_xlim(-4, 4); ax.set_ylim(-6, 4.2)
    # AS5600
    ax = axs[3]; panel(ax, "AS5600 encoder module (WWZMDiB, x5)", "COMPONENT side up, header at the bottom. Silk-screen names rule:\nread YOUR board's labels - the order on clones varies.")
    ax.add_patch(Rectangle((-3, -1), 6, 6, fc="#36c", ec="black", alpha=0.35))
    ax.add_patch(Rectangle((-0.7, 1.6), 1.4, 1.4, fc="black")); ax.text(0, 3.4, "AS5600 chip\n(magnet 0.5-3 mm above)", ha="center", fontsize=6)
    for i, (nm, use, col) in enumerate((("VCC", "+3V3", C["24"]), ("OUT", "n.c.", "#eee"), ("GND", "GND", "#999"), ("DIR", "-> GND here", "#999"),
                                        ("SCL", "SCLn (pair w/ 3V3)", C["I2C"]), ("SDA", "SDAn (pair w/ GND)", C["I2C"]), ("GPO", "n.c.", "#eee"))):
        pinbox(ax, -2.7 + 0.9 * i, -0.3, f"{nm}: {use}", str(i + 1), col, r=0.35, rot=60)
    ax.text(0, -4.0, "Run at 3.3 V only (VCC from Mega 3V3). Solder DIR to GND on the module.\nCheck for on-board SDA/SCL pull-ups (resistor VCC->SDA reads 2-10 k);\nif none, fit R20-R29 4.7k on the proto module.", ha="center", va="top", fontsize=6.5)
    ax.set_xlim(-4.5, 4); ax.set_ylim(-6.5, 5.5)
    # servo
    ax = axs[4]; panel(ax, "MG996R servo plug (SV1 J6, SV2 gripper)", "MATING FACE of the servo's female plug (the side the male pins go into).\nColours per MG996R datasheet: brown GND, red V+, orange PWM.")
    ax.add_patch(Rectangle((-3.0, -0.8), 6.0, 1.6, fc="#222", ec="black"))
    for i, (nm, col, use) in enumerate((("GND", "#7b4a1e", "brown -> GND"), ("V+", "red", "red -> +6V_SERVO"), ("SIG", "orange", "orange -> D44 / D45"))):
        pinbox(ax, -2.2 + 2.2 * i, 0, f"\n\n{use}", nm, col, r=0.5)
    ax.text(0, -2.6, "Male Dupont ends are soldered to the Cat6/offcut wires and\npushed into this plug. Tape the three together so they can't rotate.\nV+ is in the middle: a reversed plug does not reverse power.", ha="center", va="top", fontsize=6.5)
    ax.set_xlim(-4, 4); ax.set_ylim(-5, 3)
    # RS-485 module
    ax = axs[5]; panel(ax, "TTL-RS485 auto-direction module (U4 box, U8 base)", "COMPONENT side up. Logic header left, screw terminal right (wire-entry side).\nTXD/RXD naming varies between sellers - see commissioning step 6.5.")
    ax.add_patch(Rectangle((-3.5, -2), 7, 4.4, fc="#2a6", ec="black", alpha=0.3))
    for i, (nm, use, col) in enumerate((("VCC", "5 V", C["24"]), ("TXD", "<- MCU TX via 1k", C["SIG"]), ("RXD", "-> MCU RX", C["SIG"]), ("GND", "GND", "#999"))):
        pinbox(ax, -3.0, 1.5 - 1.1 * i, "", str(i + 1), col, r=0.35); ax.text(-2.5, 1.5 - 1.1 * i, f"{nm}  {use}", va="center", fontsize=6.5)
    for i, (nm, use) in enumerate((("A+", "W1 pin 5 (B/W)"), ("B-", "W1 pin 6 (B)"))):
        ax.add_patch(Rectangle((2.6, 0.9 - 1.3 * i), 0.8, 0.9, fc="#3a8", ec="black")); ax.text(2.5, 1.35 - 1.3 * i, f"{nm}  {use}", ha="right", va="center", fontsize=6.5)
    ax.text(0, -2.6, "Leave the 120 ohm termination link (R0) OPEN on both modules\n(1.5 m at 38400 baud does not need it). A to A, B to B at both ends.", ha="center", va="top", fontsize=6.5)
    ax.set_xlim(-4, 4); ax.set_ylim(-4.5, 3)
    # E-stop
    ax = axs[6]; panel(ax, "S1 E-stop contact block (1 NC + 1 NO)", "WIRE-ENTRY side: looking at the screw terminals from inside the box lid.\nTerminal numbers moulded on the block rule: x1-x2 = NC, x3-x4 = NO (IEC convention).")
    for blk, x0, (a, b), kind, uses in (("NC (red/x1-x2)", -3, ("11", "12"), "#f88", ("<- D4 via 330R", "-> ULN IN1 + D5")),
                                         ("NO (green/x3-x4)", 0.5, ("13", "14"), "#8c8", ("-> Nano D6", "-> GND"))):
        ax.add_patch(Rectangle((x0, -1.5), 2.5, 3.5, fc=kind, ec="black"))
        ax.text(x0 + 1.25, 2.3, blk, ha="center", fontsize=7)
        pinbox(ax, x0 + 0.6, 0.6, "", a, "white", r=0.45); pinbox(ax, x0 + 1.9, 0.6, "", b, "white", r=0.45)
        ax.text(x0 + 1.25, -0.4, f"{a}: {uses[0]}\n{b}: {uses[1]}", ha="center", va="top", fontsize=6)
    ax.text(0, -3.0, "Beep test: released -> 11-12 closed, 13-14 open; pressed (latched) -> 11-12 open,\n13-14 closed. If your block is marked differently, find NC/NO this way.", ha="center", va="top", fontsize=6.5)
    ax.set_xlim(-4, 4); ax.set_ylim(-5, 3)
    # relay
    ax = axs[7]; panel(ax, "K1 SRD-05VDC-SL-C relay", "BOTTOM view (pin side, where you solder). Identify pins with the meter -\ndo not trust the drawing alone.")
    ax.add_patch(Rectangle((-2.5, -2), 5, 4, fc="#3af", ec="black", alpha=0.3))
    for (x, y, nm, use) in ((-1.6, 1.1, "C1", "coil + (5.2 V)"), (-1.6, -1.1, "C2", "coil - (ULN OUT1)"), (-0.6, 0, "COM", "+24V_F"),
                            (1.7, 1.1, "NC", "unused"), (1.7, -1.1, "NO", "-> F2 -> VMOT_SW")):
        pinbox(ax, x, y, use, nm, "#ddd", r=0.45)
    ax.text(0, -3.0, "Meter: C1-C2 about 70 ohm (coil). COM-NC beeps with the coil off.\nCOM-NO beeps only when 5 V is on the coil. Songle datasheet, form C relay:\n7 A / 28 VDC resistive, 3 A / 28 VDC inductive. F2 (3 A) protects them.", ha="center", va="top", fontsize=6.5)
    ax.set_xlim(-4, 4); ax.set_ylim(-5, 3)
    # barrel jack
    ax = axs[8]; panel(ax, "J1 DC-099 5.5 x 2.5 mm panel jack (box)", "REAR / WIRE-ENTRY side (solder lugs, inside the box). Front = 5.5 x 2.5 mm socket.\nMount: 11 mm hole (seller listing; CAD box hole 11.2 mm), nut + washer from the inside.")
    ax.add_patch(Circle((0, 0.3), 2.0, fc="#ccc", ec="black"))
    pinbox(ax, 0, 0.3, "CENTRE-PIN lug\n+24 V -> F1", "1", C["24"], r=0.55)
    pinbox(ax, -2.6, -1.6, "SLEEVE lug\nGND -> WL4", "2", "#999", r=0.5)
    pinbox(ax, 2.6, -1.6, "3rd lug (switch)\nif fitted: leave empty", "3", "#eee", r=0.5)
    ax.text(0, -3.1, "Lug layout differs between batches: IDENTIFY BY METER, not by position.\nCentre-pin lug beeps to the centre pin inside the socket; sleeve lug beeps to the barrel\nwith a plug inserted. Rated 30 V DC 10 A (seller listing, not a datasheet).\nCheck the Mean Well 2.5 mm plug grips firmly (some batches ship 2.1 mm pins).", ha="center", va="top", fontsize=6.5)
    ax.set_xlim(-4, 4); ax.set_ylim(-5.5, 3)
    fig.suptitle("FM arm connector drawings - every panel says which side you are looking at", fontsize=13, weight="bold")
    fig.tight_layout(rect=(0, 0.02, 1, 0.97))
    save(fig, "connectors")


if __name__ == "__main__":
    wiring_diagram()
    connectors()
    print("wrote", sorted(p.name for p in OUT.iterdir()))
