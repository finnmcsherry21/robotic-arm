# FM arm - electrical design

Owner: electrical/firmware worker. Numbers in this file come from `electrical/tools/elec_calcs.py`
(output: `electrical/calc/elec_checks.md`), the schematic (`electrical/kicad/`), the harness
(`electrical/harness/fm_harness.csv`) and the datasheets listed at the end. Anything not on a datasheet
is marked **ASSUMED** or **VERIFY** and has a measurement step in `docs/commissioning.md`.

Related files:
- Wiring overview: `electrical/drawings/wiring_diagram.svg` (and `.png`)
- Connector drawings, each labelled mating face or wire-entry side: `electrical/drawings/connectors.svg`
- Schematic: `electrical/kicad/fm_arm.pdf` (ERC: 0 violations), netlist: `electrical/kicad/fm_arm.net`
- Pin-to-pin harness: `electrical/harness/fm_harness.csv` (checked against the netlist by `electrical/tools/check_harness.py`)
- Routing, service loops and travel limits: `docs/HARNESS_ROUTING.md`
- Commissioning: `docs/commissioning.md`. Protocol: `docs/protocol.md`

## 1. Architecture (one paragraph per block)

**Control box (on the desk).** Mean Well GST120A24-P1M (24 V, 5 A, 5.5 x 2.5 mm plug) -> DC-099 5.5 x 2.5 mm panel jack -> F1 5 A ->
lever WL1 (`+24V_F`). From there, two branches:
- **Motor power:** relay K1 (SRD-05VDC-SL-C, COM -> NO) -> F2 3 A -> `VMOT_SW`.
- **Logic power:** F3 1 A -> `+24V_LOG`. This branch is always on while the brick is plugged in.

The relay coil is driven from a 5.20 V LM2596 (U1) through ULN2003 channel 1 (U2). Channel 1's input comes
from the Nano's D4 through a 330 ohm resistor and the E-stop's **NC** contact. So pressing the E-stop, cutting
a wire, unplugging USB or a Nano crash all drop the relay. Hardware alone does this; no software is in the path.

The Nano (U3) is powered from the laptop's USB only. It:
- bridges USB to RS-485 (U4, 38400 baud);
- reads the E-stop NC (D5) and NO (D6) contacts;
- measures `VMOT_SW` through a 100k/10k divider (A0) for "relay on but no voltage" and "welded relay" checks;
- drives the lid LED (D7).

R6/R7 (2 x 10k in parallel) bleed `VMOT_SW` so a welded relay can be told apart from charged capacitors.

**W1 cable (1.5 m Cat6, GX16-8).** One detachable cable carries everything to the arm. Pins 1+3 are
`VMOT_SW` and pins 2/4/8 are GND. Pins 5/6 are RS-485 A/B on one twisted pair. Pin 7 is `+24V_LOG`.
The full pin list is in `connectors.svg`.

**Arm base.** These boards sit in the base:
- Mega 2560 (U5) with the CNC Shield V3. Its X, Y, Z and A slots drive J1-J4.
- A standalone proto module (not stacked). It holds the J5 A4988 (U6, D22/D23/D24), the VMOT bulk capacitor
  (2 x 1000 uF 25 V in series with 100k balancers), the A8 VMOT divider, the TCA9548A I2C mux (U9, 0x70, 3.3 V)
  and the base RS-485 module (U8, on Serial1).
- LM2596 U7 at 7.5 V, feeding Mega VIN.
- The 24 V Nidec fan, blowing over the five A4988 heat sinks.

**On the arm.** Five AS5600 encoders sit on the joint outputs (J1 in the base, J2-J5 over W4/W5). They run at
3.3 V, one per TCA channel 0-4, so all five keep address 0x36.

Limit switches are on J1-J3 only: two NC switches in series per joint, wired to the shield's X-/Y-/Z- endstop
pins. An open loop means "over-travel or broken wire".

J6 (wrist roll) and the gripper are MG996R servos. They run from a 6.0 V LM2596 (U15) in the forearm, which is fed from
`VMOT_SW`, so the E-stop also kills the servos.

## 2. A4988 current setting (Vref), sense resistor, RMS vs peak

**Formula (Allegro A4988 datasheet, "Internal PWM Current Control"):** `ITripMAX = VREF / (8 x RS)`.
ITripMAX is the **peak** current in one coil. In microstep mode the coils follow a sine/cosine table
(datasheet Table 2), so:
- one coil reaches the full ITrip only at the 0/90/180/270 deg positions;
- the RMS current per coil is ITrip / sqrt(2);
- the current **vector** stays at ITrip: sqrt(I1^2 + I2^2) = ITrip (Pololu product page 1182).

Chosen setting (CP6, inline 20:1 gearboxes): **J1, J2 1.20 A peak; J3 1.50 A peak; J4, J5 1.00 A peak** (17HS08-1004S, rated 1.0 A).
J3 at 1.50 A runs the driver at about 113 °C junction with the stick-on heat sink and the base fan (table below), inside the
150 °C limit; the base fan must run whenever the motors are powered. (CP2 had 1.20 A on all five.)

| sense resistor marking on the board | Rs | Vref for 1.20 A |
|---|---|---|
| R050 | 0.050 ohm | 0.48 V |
| R068 | 0.068 ohm | 0.65 V |
| R100 | 0.100 ohm | 0.96 V |
| R200 | 0.200 ohm | 1.92 V |

**The exact Rs on Finn's HiLetgo boards is NOT KNOWN.** The HiLetgo listing does not state it. The hardware tracker
suggests R100, which is plausible but **unverified**. Pololu's own boards use 0.068 ohm since 2017 and 0.050 ohm before.
Find it in one of two ways (commissioning step 7):
1. **Read it.** The two small resistors next to the chip carry a code. "R100" = 0.100 ohm, "R068" = 0.068 ohm,
   "R050" = 0.050 ohm. Use a phone camera with zoom.
2. **Measure it.** At power-up and before any STEP pulse, the A4988 sits in its "Home" state: both coils at
   **70.71 %** of ITripMAX, in every microstep mode (datasheet Table 2, "Home microstep position at Step Angle 45°").
   Put the multimeter (10 A range) in series with one coil, enable the driver, send no steps, and read I.
   Then `Rs = Vref / (8 x I / 0.7071)`. At the target the meter should read 0.85 A.
   Pololu describes the same check for full-step mode ("the current you are measuring is only 70 % of the
   actual current limit setting").

Start at a low Vref (0.30 V) if unsure. That is at most 0.75 A even with R050 boards.
Never turn the pot with a metal screwdriver touching other pins. Measure Vref from GND to the pot's metal top.

## 3. Torque per joint (CP6)

Holding torque is rated with both phases at rated current, and the A4988 keeps the current *vector* at ITrip, so usable torque = holding torque x ITrip / (sqrt(2) x I_rated) (Oriental Motor holding-torque definition; Pololu/Allegro A4988 microstep table).

| Joint | Motor | ITrip | Torque factor | Driver Tj (35 °C/W ASSUMED) |
|---|---|---|---|---|
| J1, J2 | 17HS16-2004S | 1.2 A | 0.42 | 87 °C |
| J3 | 17HS16-2004S | 1.5 A | 0.53 | 113 °C (heat sink + base fan required) |
| J4, J5 | 17HS08-1004S | 1.0 A | 0.71 | 73 °C |

Margins at 0.5 lb and 460 mm (20:1 inline cycloids, greased / dry): J2 1.75 / 1.40, J3 1.51 / 1.19, J4 1.67 / 1.36, J5 3.0 / 2.5 (`cad/fm_dynamics.py`). J3 at 1.5 A gives 3.44 N·m at stall, just under the 3.47 N·m lobe rating.

## 4. Voltage drop (peak load, worst-case PSU tolerance)

- Peak `VMOT_SW` current: **2.44 A**. This is the CP2 peak of 62.8 W minus 4.2 W of logic.
- W1, 24 AWG at 84.2 mOhm/m:
  - `VMOT_SW` on 2 conductors: 63 mOhm.
  - GND on 3 conductors: 42 mOhm.
  - Drop: **0.26 V**.
- Fuses F1 + F2 (cold): 49 mOhm, 0.12 V.
- **Drivers see at least 22.9 V** (24 V - 3 % - drops). The firmware enables only above 20 V and E-stops below 16 V.
- **Not specified by any seller, so measured instead (commissioning step 13.2):** relay contact, GX16 pins and
  lever connectors. Pass: < 0.5 V from the jack to the shield VMOT terminal at a 1 A test load.
- W6 servo buck feed: 0.15 V drop at the LM2596's 3 A rating (0.94 A in at 24 V).
- W3 J4/J5 motor extension: adds 0.19 ohm per coil. Harmless, because the driver regulates current.
- **VERIFY:** the cable must be **solid copper, not copper-clad aluminium (CCA)**. CCA has about 1.5 x the
  resistance. Check the listing or scrape a strand: it should be copper all the way through.

## 5. Connector and contact ratings

| part | rating (source) | worst current here | verdict |
|---|---|---|---|
| DC-099 5.5 x 2.5 mm panel jack (E-outstanding, in the CAD/BOM) | 30 V DC 10 A (seller listing, not a manufacturer datasheet) | 2.6 A peak | OK with margin. Rule anyway: plug the brick into the jack first, then into the wall. Check the plug grips (commissioning 3.1); reviews report some batches with 2.1 mm pins |
| GX16-8 (Harfington listing) | 5 A per pin (seller listing, not a datasheet) | 1.22 A per VMOT pin (2 pins), 2.44 A if one pin's solder fails | OK. Never mate or unmate W1 with power on (the GX16 has no first-make ground). |
| SRD-05VDC-SL-C relay (form C) | 7 A / 28 VDC resistive, 3 A / 28 VDC inductive (Songle datasheet) | 2.44 A steady, ~80 A for << 1 ms on closing into the bulk capacitors (estimate) | Steady state OK. Inrush is the main wear item, see risks. Weld detection in the Nano firmware. |
| E-stop contacts (Harfington p-1105166) | seller lists 3 A | < 20 mA (relay drive loop) | OK. |
| Omron V-153-1C25 limit switches (silver contacts) | minimum applicable load **5 VDC 160 mA** (reference value, Omron V catalogue) | ~0.1-0.25 mA (Mega internal pull-up) | Below the minimum load, so the contacts may become unreliable over time (oxide film). The failure is **safe** (a loop reads open, giving a false LIMIT fault, never a missed one). The firmware debounces 3 samples. If false trips appear, use Omron's gold-contact micro-load V variant. |
| ATOF fuse holders (owned, 12 AWG) | sized for the fuse | - | OK |
| Lever connectors (xalxmaw, Wago-221 style) | **no rating published** | ≤ 2.6 A | Probably fine, **VERIFY**: check warmth after the 10 min run in commissioning step 13.5 |
| CNC shield motor headers, 2.54 mm | not rated by the shield seller | 1.2 A peak (1.5 A if raised) | Common practice. Keep the plugs fully seated. |
| MG996R servo plug | - | 0.9 A running, 2.5 A stall at 6 V (MG996R datasheet) | OK for short stalls. The gripper should not be left stalled on an object. |

## 6. Fuses

- **F1 5 A** (owned ATO kit fuse) on `+24V_IN`. Protects the jack and the 12 AWG leads. The PSU itself is
  limited to 5 A. Peak load is 2.62 A (52 %).
- **F2 3 A** (Littelfuse 0287003.PXCN) on `VMOT_SW`. Protects the relay contacts, the two W1 VMOT conductors,
  the drivers and the servo buck.
  - Peak load is 2.44 A (81 %). That is OK, because ATOF fuses carry 110 % for at least 100 h.
  - The 3 A fuse derates to 2 A at 85 °C (Littelfuse derating table). Keep the box away from heat.
  - Inrush I^2t on relay closing is about 1.2 A^2s, less than the fuse's typical 7.4 A^2s, so no nuisance blowing.
- **F3 1 A** (0287001.PXCN) on `+24V_LOG`. Protects the Mega buck, the fan and W1 pin 7. Load is 0.18 A.
- **Limitation:** F2 is too big to protect a **single** 24 AWG conductor against a slow overload. One example is a
  partial short in the W6 servo feed (one conductor). Between 3 and 4 A the ATOF datasheet allows up to 600 s.
  A hard short opens F2 in well under a second. For extra protection, add a 1 A fuse at the base end of W6 later.
  This is listed as a risk, not a purchase.

## 7. Cooling

- **A4988s:**
  - 1.02-1.34 W each at 1.20 A, and 2.1 W at 1.50 A.
  - Datasheet RθJA is 32 °C/W, but only on a 4-layer JEDEC board. The clone carriers are 2-layer.
    CP2 assumed 60 °C/W bare and 35 °C/W with stick-on heat sink + fan.
  - Finn confirmed the boards have heat sinks.
  - The Nidec 24 V 0.1 A fan runs from `+24V_LOG`. It is always on while the brick is plugged in, even during an
    E-stop, so drivers cool down after a fault.
  - **Symptom of overheating:** the A4988 thermal shutdown (165 °C, 15 °C hysteresis) disables the outputs. The
    joint loses steps, the firmware raises a FOLLOW fault and stops the arm. The driver recovers by itself once
    it cools (15 °C hysteresis), then `fmarm power on` + `fmarm enable`. Commissioning step 13.6 checks this.
- **Mega regulator:** VIN is 7.5 V from U7, which is within the 7-12 V range on the Arduino datasheet. The on-board
  5 V regulator drops 2.5 V x the 5 V load. That load is small: Mega, five A4988 logic supplies at 8 mA max each,
  RS-485 module, TCA. Running from 7.5 V instead of 12 V keeps the regulator cool.
- **LM2596 modules:** U7 and U1 are lightly loaded. U15 (servos) gets warm on gripper stalls. Its 6 V output at
  3 A is within the LM2596 3 A rating.
- **3.3 V:** 5 x AS5600 at 6.5 mA = 32.6 mA of the Mega's 50 mA 3V3 limit (Arduino store page). Nothing else may
  use 3V3.

## 8. Behaviour (startup, homing, feedback loss, E-stop, power loss)

All states and fault bits are in `docs/protocol.md`. The faults are:

| bit | name | meaning |
|---|---|---|
| 0x0001 | ESTOP | |
| 0x0002 | VMOT_LOW | |
| 0x0004 | ENC_COMM | |
| 0x0008 | ENC_MAGNET | |
| 0x0010 | ENC_JUMP | |
| 0x0020 | FOLLOW | |
| 0x0040 | LIMIT | |
| 0x0080 | HOST_TIMEOUT | warning only |
| 0x0100 | NOT_CAL | |
| 0x0200 | EEPROM | |

**Startup.**
- Plugging in the brick powers `+24V_LOG`, so the Mega boots. The relay stays **off**: the Nano latches motor power
  off until the host sends `POWER,ON`.
- The Mega starts DISABLED with drivers off (EN high) and servos unpowered, and starts polling the encoders.
- `fmarm power on` closes the relay. If VMOT is not above 20 V 300 ms later, the Nano opens the relay again and
  raises VMOT_NOT_UP (check F2, the PSU and the relay coil).
- `fmarm enable` is accepted only if:
  - VMOT ≥ 20 V;
  - calibration is stored (CRC OK);
  - all five encoders read valid with the magnet in range.

**Homing: none needed.**
- The AS5600s sit on the joint **outputs**, are absolute within one turn, and every joint travels less than 360°.
- On ENABLE the firmware copies the encoder angles into the step counters. No joint moves at power-up.
- Encoder zero and direction are calibrated once (`fmarm cal ...`) and stored in EEPROM.

**During motion.**
- The step counters run open loop.
- The encoder is compared every cycle. A difference over 3° (J1-J3) or 4° (J4-J5) is a FOLLOW fault (lost steps or a stall).
- At rest, small differences are corrected.

**Loss of feedback.** Any of these is a *latching* fault:
- 3 I2C errors in a row: ENC_COMM.
- Magnet missing, too weak or too strong (AS5600 STATUS MD/ML/MH): ENC_MAGNET.
- An implausible jump: ENC_JUMP.

What happens:
- All motion stops at once.
- The drivers **stay enabled and holding**, so the arm does not drop.
- The joint mask shows which encoder failed.
- Recovery: fix the cause, then `fmarm power on` (clears faults; sends box RESET + POWER,ON + arm RESET) and `fmarm enable`. ENABLE refuses while any encoder is invalid.

**Over-travel (J1-J3 switches).**
- An open loop while enabled gives a LIMIT fault and stops everything.
- After `fmarm power on`, ENABLE replies `recover=<mask>`. Those joints may only move **back toward 0**.
- The same applies to any joint found outside its soft limits (all five, from the encoders).

**Host timeout.** No valid frame for 2 s while moving gives a controlled STOP and warning 0x80. Drivers keep holding.

**E-stop (hardware first).**
- Pressing the mushroom opens NC 11-12, so the relay drops and `VMOT_SW` is cut to all five drivers and the servo
  buck within the relay release time. No software is involved.
- The Nano then:
  - sees NC open / NO closed;
  - raises ESTOP;
  - sends `@A,0,ESTOP` to the Mega up to 10 times (every 200 ms).
- The Mega also sees VMOT < 16 V and disables the drivers.
- **The arm is then unpowered.** The 20:1 cycloids are not self-locking, so expect the arm to sag or drop on E-stop, more with a payload (J2's springs carry most of the empty upper arm). Not measured yet: keep clear, and keep a hand under the gripper during the first tests.
- Recovery: twist the mushroom to release it, then `fmarm power on` (box RESET + POWER,ON + arm RESET) and `fmarm enable`.

**Power loss (wall unplugged or brick fails).**
- Both rails drop and the Mega browns out.
- The Nano stays up on USB, reports VMOT_LOST and keeps the relay request off.
- When power returns:
  - the Mega reboots into DISABLED;
  - the relay stays off until `POWER,ON`;
  - nothing moves without a host command.

**Relay welded.** If VMOT is still above 12 V 10 s after the relay was released, the Nano flags RELAY_WELDED (0x08).
That is long enough for the bleeder to drain the capacitors. Replace the relay before further use.

## 9. Step-rate feasibility (why the Mega is enough)

The firmware is tested in the simavr ATmega2560 simulator (`firmware/tests/run_simavr.sh`, PASS), with all five
steppers at their maximum rate at once:

| joint | max step rate |
|---|---|
| J1 | 1.6 kHz |
| J2 | 10 kHz |
| J3 | 10 kHz |
| J4 | 10 kHz |
| J5 | 7.5 kHz |

Results:
- The step interrupt (Timer1, 30 kHz tick, 533-cycle budget) takes at most 340-373 cycles including latency.
  The body alone is 203 cycles, about 38 % of the CPU.
- The 2 ms planner never overran.
- All axes reached full speed and landed exactly after reversal.
- Coordinated MOVEJ finished together.
- **Not covered:** the selftest does not include I2C encoder polling. Run `fmarm diag isr` on the real hardware
  (commissioning step 13.3).

## 10. Open items needing a physical check

These are listed in `docs/commissioning.md` with the step that settles each one:
- A4988 Rs marking.
- AS5600 module pull-ups and VDD jumper.
- RS-485 TXD/RXD labelling.
- Shield Z-limit pin and header order.
- Shield capacitor voltage rating.
- Lever port count.
- ULN OUT1 pin.
- Shield VMOT GND to Arduino GND continuity.
- Resistor values in the kit.
- E-stop terminal numbers.
- Relay pins.
- Cable copper vs CCA.

## Datasheets and sources

- Allegro A4988: https://www.allegromicro.com/-/media/files/datasheets/a4988-datasheet.pdf
- Pololu A4988 carrier (current limit, 70 % note, sense resistors): https://www.pololu.com/product/1182
- Oriental Motor, holding torque definition (2-phase excitation, rated current): https://www.orientalmotor.com/products/pdfs/C_VEXTA/StIntro.pdf
- Oriental Motor stepper handbook (torque saturation above rated current): https://www.orientalmotor.eu/system/files/document/products/ome_stepper-handbook_en.pdf
- StepperOnline 17HS16-2004S (2 A, 0.45 N*m, 1.10 ohm, "2 phase energized"): https://www.omc-stepperonline.com/nema-17-bipolar-45ncm-64oz-in-2a-42x42x40mm-4-wires-w-1m-cable-connector-17hs16-2004s1 (datasheet https://files.omc-stepperonline.com/17HS16-2004S1_Full_Datasheet.pdf)
- StepperOnline 17HS08-1004S (1.0 A, 0.13-0.16 N*m, 3.5 ohm): https://www.omc-stepperonline.com/nema-17-bipolar-1-8deg-13ncm-18-4oz-in-1a-3-5v-42x42x20mm-4-wires-17hs08-1004s
- AS5600: https://files.seeedstudio.com/wiki/Grove-12-bit-Magnetic-Rotary-Position-Sensor-AS5600/res/Magnetic%20Rotary%20Position%20Sensor%20AS5600%20Datasheet.pdf
- TCA9548A: https://www.ti.com/lit/ds/symlink/tca9548a.pdf
- ULN2003A: https://www.ti.com/lit/ds/symlink/uln2003a.pdf
- LM2596: https://www.ti.com/lit/ds/symlink/lm2596.pdf
- SRD relay: https://www.circuitbasics.com/wp-content/uploads/2015/11/SRD-05VDC-SL-C-Datasheet.pdf
- Arduino Mega 2560 Rev3: https://store.arduino.cc/products/arduino-mega-2560-rev3 , https://docs.arduino.cc/resources/datasheets/A000067-datasheet.pdf
- Arduino Nano: https://docs.arduino.cc/resources/datasheets/A000005-datasheet.pdf
- Mean Well GST120A: https://www.meanwell.com/Upload/PDF/GST120A/GST120A-SPEC.PDF
- MG996R: https://www.electronicoscaldas.com/datasheet/MG996R_Tower-Pro.pdf
- Omron V-series (limit switches): https://omronfs.omron.com/en_US/ecb/products/pdf/en-v.pdf
- DC-099 5.5 x 2.5 mm panel jack (E-outstanding 5-pack, 30 V 10 A, 11 mm hole): https://www.amazon.com/outstanding-5-Pack-Threaded-Connector-Adapter/dp/B07C4F7BP5
- Littelfuse ATOF 287 fuses: https://www.mouser.com/catalog/specsheets/littelfuse_littelfuse_atof_datasheet.pdf
- 24 AWG resistance: https://en.wikipedia.org/wiki/American_wire_gauge
- CNC Shield V3 (Protoneer mirror): http://web.bluecomtech.com/Protoneer/blog.protoneer.co.nz/arduino-cnc-shield/index.html
