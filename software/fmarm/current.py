"""A4988 current-limit (Vref) numbers for the commissioning reminders.

Allegro A4988 datasheet: ITripMAX = VREF / (8 x RS)  (peak coil current, per phase).
The common red/green A4988 carrier boards use RS = 0.050, 0.068, 0.100 or 0.200 ohm; the tiny
resistors next to the chip are marked R050 / R068 / R100 / R200. The HiLetgo listing for Finn's
boards does not state it - READ THE MARKING (or measure, see docs/commissioning.md step 7) before
setting Vref. Check: right after power-up/reset, before any STEP pulse, the A4988 sits in its
"Home" state (datasheet Table 2: both phases at 70.71 % of ITripMAX, in every microstep mode), so a
meter in series with one coil reads 0.707 x ITrip. That also gives Rs = Vref / (8 x I_coil / 0.7071).
"""
SENSE_OPTIONS = {"R050": 0.050, "R068": 0.068, "R100": 0.100, "R200": 0.200}
DEFAULT_RS = 0.100          # most likely for these boards, NOT verified
ITRIP_A = 1.2               # chosen peak current per phase (CP2), all five drivers


def vref_for(itrip_a: float, rs_ohm: float) -> float:
    return 8.0 * rs_ohm * itrip_a


def itrip_for(vref_v: float, rs_ohm: float) -> float:
    return vref_v / (8.0 * rs_ohm)


def reminder_text(cfg=None) -> str:
    lines = [
        "A4988 current limit - set BEFORE a motor is connected, with motor power on and the driver enabled or not",
        "(Vref is a DC voltage: meter black on GND, red on the trim-pot's metal top).",
        f"Target: ITrip = {ITRIP_A:.2f} A peak per phase (= {ITRIP_A / 2 ** 0.5:.2f} A RMS in microstep mode).",
        "Vref = 8 x Rs x ITrip:",
    ]
    for mark, rs in SENSE_OPTIONS.items():
        lines.append(f"   sense resistor {mark} ({rs:.3f} ohm) -> Vref = {vref_for(ITRIP_A, rs):.2f} V")
    lines += [
        f"Most likely {next(k for k, v in SENSE_OPTIONS.items() if v == DEFAULT_RS)} -> {vref_for(ITRIP_A, DEFAULT_RS):.2f} V. "
        "Read the marking on YOUR boards first; if unsure, start at 0.30 V and check coil current.",
        "Check: meter (10 A range) in series with one coil, driver enabled, NO steps since power-up",
        f"(A4988 Home state, both coils at 70.71 %) -> 0.707 x ITrip = {0.7071 * ITRIP_A:.2f} A.",
        "Then Rs = Vref / (8 x I_meter / 0.7071). See docs/commissioning.md step 7.",
        "Per driver:",
    ]
    if cfg is not None:
        for j in cfg.steppers:
            lines.append(f"   {j.name}: {j.driver_slot:<20} {j.motor:<14} 1/{j.microstep} step, "
                         f"Vref {vref_for(ITRIP_A, DEFAULT_RS):.2f} V (if R100)")
    lines.append("Heatsinks on all five A4988s and the 24 V fan running before long moves.")
    return "\n".join(lines)
