# FM arm - electrical commissioning

Work through the steps **in order**. Each step has a pass line; do not go on until it passes. Write the measured
values in the "got" column (print this page or copy it). Times and values are for the design in
`docs/electrical-design.md`; references (U5, WL2, ...) match the schematic `electrical/kicad/fm_arm.pdf`, the
wiring overview `electrical/drawings/wiring_diagram.svg` and the harness list `electrical/harness/fm_harness.csv`.
Connector views (mating face vs wire-entry side) are on `electrical/drawings/connectors.svg`.

**No bench supply?** The current limit for first power-up comes from three things:
- **1 A fuses**: F1, F2 and F3 are all 1 A for steps 5-8. `bom/electrical_additions.csv` buys 4 x 0287001 (1 A) and 2 x 0287003 (3 A).
- **Staging**: no A4988s, motors or servos are plugged in until their own step.
- **The multimeter on its 10 A range in series**: it shows any excess current at once.

## 1. Tools, safety, test points

Tools:
- the AstroAI AM33D multimeter (continuity beep, DC V, 10 A DC);
- a small plastic or ceramic screwdriver for the Vref pots (a metal one works if you only touch the pot);
- tape and a marker;
- the laptop with `pip install ./software` done (`fmarm --help` works).

Safety rules for every step:
- Never plug or unplug a motor, the W1 GX16 cable or a servo with power on.
- Plug the brick into the DC-099 jack first, then into the wall. Unplug from the wall first.
- One hand on the wall plug during every first power-up. Pull it at smoke, a smell, a click-click-click, or a
  reading outside the pass band.
- With the arm powered, keep fingers out of the belts and cycloids. The E-stop cuts motor power, but the arm may
  then sag (`electrical-design.md` §8).

**Test points** (TP). Meter black lead on GND unless stated. On a lever connector, probe the test opening on top of the lever if yours has one; otherwise probe the solder joint of any wire on that net:

| TP | where | net | expected (powered) |
|---|---|---|---|
| TP1 | DC-099 jack: centre-pin lug (+) / sleeve lug (-) | +24V_IN | 23.3-24.7 V |
| TP2 | WL1 | +24V_F | = TP1 within 0.1 V |
| TP3 | WL2 | VMOT_SW (box) | 0 V relay open / = TP2 relay closed |
| TP4 | WL3 | +24V_LOG (box) | = TP2 within 0.1 V |
| TP5 | U1 OUT+ pad | +5V_BOX | 5.15-5.25 V |
| TP6 | relay coil pins C1 (+) to C2 (-) | coil voltage | ≥ 4.0 V closed, 0 V open |
| TP7 | GND: WL4 (box), WL6 (base) | GND | reference |
| TP8 | WL5 (base) | VMOT_SW (base) | = TP3 within 0.3 V |
| TP9 | shield VMOT screw terminal + / - | VMOT at drivers | = TP8 within 0.2 V |
| TP10 | WL7 (base) | +24V_LOG (base) | = TP4 within 0.1 V |
| TP11 | U7 OUT+ pad | Mega VIN | 7.45-7.55 V |
| TP12 | Mega ICSP pin 2 (+) / pin 6 (-) | +5V | 4.75-5.25 V |
| TP13 | Mega 3V3 pin (underside solder joint) | +3V3 | 3.2-3.4 V |
| TP14 | Mega A8 pin | VMOT / 11 | TP9 / 11 (2.18 V at 24 V) |
| TP15 | Nano A0 pin | box VMOT / 11 | TP3 / 11 |
| TP16 | each A4988 trim-pot metal top | Vref | step 7 table |
| TP17 | U15 OUT+ pad (forearm) | +6V_SERVO | 5.95-6.05 V |

## 2. Bench prep (unpowered parts)

| # | check | how | pass | got |
|---|---|---|---|---|
| 2.1 | Resistor values from the kit: 330 ohm (R2), 1k (R10, Nano TX), 10k (R6/R7, R12/R13, EN pull-up), 100k (dividers, balancers), 4.7k (R20-R29, only if step 3.9 says so), 220 ohm (LED) | meter on ohms, resistor out of circuit | within ±5 % of the value. If a value is missing from the kit, it is not on the order yet: add it to the same Digi-Key order as the fuses (any 1/4 W, 5 % or better) | |
| 2.2 | Preset U1 to **5.20 V**, U7 to **7.50 V**, U15 to **6.00 V** before their outputs are wired | feed each module's IN+/IN- from the brick through the fused box input (F1 = 1 A) with temporary leads; meter on OUT+/OUT-; turn the brass pot (many turns) | within ±0.05 V; no load connected | |
| 2.3 | Capacitor voltage on the CNC shield (the big electrolytic near the VMOT terminal) | read the print on the can | ≥ 35 V. If it is 25 V, replace it with a ≥ 35 V cap before step 6, because 24 V on a 25 V cap is too close | |
| 2.4 | Proto VMOT bank: 2 x 1000 uF 25 V **in series**, 100k across each | meter: 100k ±5 % across each cap, ~200k across the pair; stripe (-) of the top cap to the + of the bottom cap | correct, as on the schematic | |
| 2.5 | W1/W3-W6 Cat6 is copper, not CCA | scrape one strand end with a knife | copper colour all the way through, no silver core | |

## 3. Unpowered continuity and part identification (nothing connected to power)

| # | check | how | pass | got |
|---|---|---|---|---|
| 3.1 | Brick plug polarity and jack fit | brick in the wall, NOT in the box; probe the plug: red in the centre hole, black on the outside barrel. Then (unplugged) push the plug into the DC-099: it must grip, not wobble; identify the jack lugs by beeping (centre pin / sleeve) | +23.3 to +24.7 V (positive). Unplug again. Plug grips; lugs identified | |
| 3.2 | E-stop terminal numbers | beep 11-12 and 13-14, button released and then pressed | released: 11-12 beeps, 13-14 open. Pressed: 11-12 open, 13-14 beeps | |
| 3.3 | Relay pins (`connectors.svg` panel K1) | ohms between the 5 pins | coil pair reads about 70 ohm (datasheet 70 ohm ±10 % for the 05 V "L" coil). COM-NC beeps, COM-NO open | |
| 3.4 | ULN2003 OUT1 pin | beep from ULN2003 chip pin 16 to the module's motor-socket pins | exactly one socket pin beeps. That is OUT1, which goes to relay C2 | |
| 3.5 | W1 cable, every pin | GX16 plug pin n to its box-end conductor (W1-01...W1-08), and pin n to every other pin | each pin beeps only to its own conductor. No beep between any two pins: **check 1/3 vs 2/4/8 especially** | |
| 3.6 | GX16 socket J2 in the base, solder cups | same, cup to the lever/terminal it goes to | as `fm_harness.csv`; no whiskers between cups | |
| 3.7 | CNC shield: VMOT terminal (-) to Arduino GND | beep | beeps (shield GND is common) | |
| 3.8 | CNC shield header order and endstops | beep from each motor-header pin to the A4988 socket pins 2B/2A/1A/1B; from Z- endstop S pin to Mega D11; X- to D9, Y- to D10 | matches the drawing; Z- beeps to D11 | |
| 3.9 | AS5600 modules: pull-ups and VDD jumper | ohms from VCC to SDA and VCC to SCL on each module; look for the 3.3 V jumper/pad on the module | 2-10k = on-board pull-ups present, **do not** fit R20-R29. Open = fit 4.7k pull-ups. 3V3 jumper: module set for 3.3 V operation (VDD3V3 tied to VDD5V, per AS5600 datasheet) | |
| 3.10 | Lever connector port counts | count the ports on each lever | WL1/WL3/WL7/WL8 = 3 ports (1:2), WL2 = 4 (1:3), WL4/WL5 = 5 (1:4), WL6 = 6 (1:5, port 6 spare). If a lever has fewer ports than assumed (1:N = N+1 ports), tell the designer: the harness changes | |
| 3.11 | Motor coils (each motor, at its plug) | ohms pin 1-2 and pin 3-4; pin 1 to pin 3; any pin to the motor case | J1-J3: 1.0-1.3 ohm per pair (1.10 ±10 % + leads). J4-J5 (17HS08-1004S) at the shield/proto end of W3: 3.3-4.1 ohm (3.5 ±10 % + 0.19 extension). No beep 1-3, no beep to the case | |
| 3.12 | Limit loops | `X-`, `Y-`, `Z-` endstop S to GND with the switches released | X- (J1) beeps through its two NC switches; press either: opens. Y- (J2) and Z- (J3) have no switches in CP6: fit a wire jumper on each, and both beep | |

## 4. Unpowered resistance between rails (catches shorts and swapped wires)

W1 connected, A4988s, motors and servos **out**, Nano USB unplugged, meter on ohms, black on GND (TP7):

| # | between | pass | got |
|---|---|---|---|
| 4.1 | TP1 + and - (jack) | > 1 kohm after a few seconds (rising while caps charge) | |
| 4.2 | TP3 VMOT_SW (box) to GND | about 4-5 kohm (bleeder 5k parallel with the dividers), rising slowly. **< 100 ohm = short: stop** | |
| 4.3 | TP9 shield VMOT + to - | same as 4.2 (it is the same net through W1) | |
| 4.4 | TP4 +24V_LOG to GND | > 1 kohm | |
| 4.5 | VMOT_SW to +24V_LOG | > 1 kohm (they must never be joined) | |
| 4.6 | TP12 Mega 5V to GND, TP13 3V3 to GND | > 100 ohm | |
| 4.7 | RS-485 A to B (W1 pins 5-6, both modules fitted) | > 1 kohm (no 120 ohm link fitted, as per the drawing) | |

## 5. Box-only power-up (current limited)

W1 **unplugged**. F1 = **1 A**, F2 = **1 A**, F3 = 1 A. Nano on laptop USB.
1. Brick into the jack, then the wall. Then:

| # | check | pass | got |
|---|---|---|---|
| 5.1 | TP1, TP2, TP4 | 23.3-24.7 V, all within 0.1 V of each other | |
| 5.2 | TP5 (U1) | 5.15-5.25 V | |
| 5.3 | TP3 relay open | 0 V (< 0.5 V) | |
| 5.4 | `fmarm --port <box port> box status` | `relay open, E-stop released, VMOT_SW 0.x V`, no box faults except maybe ESTOP from an earlier press | |
| 5.5 | `fmarm --port <box port> box reset` then `... box on` | relay clicks; `relay CLOSED`; TP3 = TP2 within 0.2 V; TP6 coil ≥ 4.0 V (5.2 V minus the ULN2003's ~1 V saturation; pull-in needs ≤ 3.75 V, 75 % of 5 V) | |
| 5.6 | TP15 Nano A0 | TP3 / 11 (≈ 2.18 V); `box status` VMOT within 0.5 V of TP3 | |
| 5.7 | Press the E-stop | relay drops at once (click), TP3 decays to < 12 V in under 10 s (bleeder), `box status` shows E-stop PRESSED and fault ESTOP, LED blinks | |
| 5.8 | Release the button (twist), `box reset`, `box on`; then unplug the Nano's USB | relay drops when USB is pulled (fail-safe) | |
| 5.9 | Brick current (optional): meter 10 A range in place of F1 (probes in the empty fuse holder blade slots) | < 0.1 A with the relay closed, box only | |

## 6. Arm base power-up without drivers (current limited)

W1 plugged in. Fuses still 1 A. **All five A4988s out**, motors and servos unplugged.
Mega USB not connected; the Mega is fed by U7.

| # | check | pass | got |
|---|---|---|---|
| 6.1 | TP10 (base +24V_LOG) | = TP4 within 0.1 V | |
| 6.2 | TP11 U7 → Mega VIN | 7.45-7.55 V | |
| 6.3 | TP12 Mega 5V, TP13 3V3 | 4.75-5.25 V; 3.2-3.4 V | |
| 6.4 | Fan | runs | |
| 6.5 | `fmarm --port <box> ping` | `arm: fm-mega-1.0.0`, `box: fm-box-1.0.0`. **If the box answers but "no answer" for the arm**, the RS-485 TXD/RXD labels on one module are the other way round. Power off, swap TXD/RXD at the **base** module (U8) only, retry. If still no answer, check A-A / B-B on W1 pins 5/6 | |
| 6.6 | `fmarm box reset`, `fmarm box on`, then TP8 and TP9 | = TP3 within 0.3 V | |
| 6.7 | TP14 A8 and `fmarm status` VMOT | TP9/11; status within 0.5 V of TP9 | |
| 6.8 | `fmarm status` | state DISABLED; NOT_CAL fault (normal before step 9); limits: all closed | |
| 6.9 | `fmarm box off`, then TP9 after 10 s | < 12 V | |

## 7. A4988 current (Vref) and the sense resistor, one driver at a time

Do this for each driver J1 → J5, **one driver plugged in at a time**, motor **unplugged**.
**Check the A4988 orientation** against the shield silkscreen: EN pin to EN, VMOT/GND at the pot side as printed.
A reversed A4988 is destroyed at power-up.

1. Read the sense-resistor marking (two tiny resistors next to the chip, phone camera zoom): R050 / R068 / R100 / R200.
   Write it down.
2. `fmarm box on` (motor power). Meter black on GND (TP7 or the A4988 GND pin), red on the **pot's metal top**
   (TP16). Turn gently until the reading matches the table, then motor power off (`fmarm box off`).

| sense resistor | J1, J2: 1.20 A peak | J3: 1.50 A peak (CP6) | J4, J5: 1.00 A peak (CP6, 17HS08) |
|---|---|---|---|
| R050 | 0.48 V | 0.60 V | 0.40 V |
| R068 | 0.65 V | 0.82 V | 0.54 V |
| R100 | 0.96 V | 1.20 V | 0.80 V |
| R200 | 1.92 V | 2.40 V | 1.60 V |
| unreadable | start at **0.30 V**, then measure as in 3 below | |

3. **Measure the real current** with the motor connected. This also tells you Rs if the marking was unreadable.
   - Power off.
   - Plug the motor in.
   - Break **one** coil wire and put the meter (10 A range) in series. Use the motor plug's pin 1 lead: unplug it
     from the header and bridge it with the meter leads and clips.
   - `fmarm box on`, then `fmarm diag jog J<n> 0`. This enables the drivers and sends no steps.
   - After power-up the A4988 is in its **Home state**: both coils at 70.71 % (Allegro datasheet Table 2).
   - Read I. Then motor power off.

| # | check | pass | got |
|---|---|---|---|
| 7.1 | coil current, each driver | **0.80-0.90 A** (target 0.707 x 1.20 = 0.85 A; at 1.30 A: 0.87-0.97 A) | J1 __ J2 __ J3 __ J4 __ J5 __ |
| 7.2 | sense resistor from the measurement: Rs = Vref / (8 x I / 0.7071) | matches the marking (0.050 / 0.068 / 0.100 / 0.200 ohm within ~10 %) | |
| 7.3 | supply current: meter in place of F2 during 7.1 | < 0.6 A (the chopper draws less from 24 V than the coil current) | |

If you had to start at 0.30 V: compute Rs from 7.2, set Vref = 8 x Rs x I (I from the table header for that joint), then repeat 7.1. J3 at 1.50 A needs its heat sink and the base fan running.

## 8. One motor at a time: direction

Fuses: F2 stays **1 A** while only one motor is connected (one motor draws well under 1 A from 24 V).
Joint near the middle of its travel; belt fitted; nothing in the way.

| # | check | pass | got |
|---|---|---|---|
| 8.1 | `fmarm diag jog J<n> 200` (small move) | the motor turns smoothly, no buzzing/stalling; the joint turns a little | |
| 8.2 | direction | **+** must follow the right-hand rule about the joint axis (`fmarm joints` prints the axis; zero pose = arm straight up). Wrong way: `fmarm diag off`, `fmarm cal motor-sign J<n> -1` | |
| 8.3 | `fmarm diag jog J<n> -200` | returns to where it started | |
| 8.4 | `fmarm diag off` | motors off, state DISABLED | |

Do not swap motor wires to change direction. The software sign does it and keeps the harness CSV true.

## 9. Encoders: magnet, direction, zero

| # | check | pass | got |
|---|---|---|---|
| 9.1 | `fmarm diag encoder J<n> --watch`, turn the joint slowly by hand (motors off) | `magnet OK` over the **whole** travel; AGC near the middle of 0-128 (the 3.3 V range per the AS5600 datasheet; aim 40-90). If it says too weak or too strong, adjust the magnet gap (datasheet typical 0.5-3 mm) | |
| 9.2 | same, raw counts | change smoothly, no jumps; ~11.4 counts per degree of joint output | |
| 9.3 | direction: `fmarm diag jog J<n> 200` with `--watch` in a second window | raw counts **increase** for a + jog. If they decrease: `fmarm cal encoder-sign J<n> -1` | |
| 9.4 | zero: put the joint at its CAD zero with the printed jig, `fmarm cal zero J<n>` | prints the stored raw value | |
| 9.5 | after all five: `fmarm cal done`, then `fmarm status` | NOT_CAL gone; encoder angles read 0.0 ± 0.3° at the jig pose | |
| 9.6 | wiring fault test: with the arm enabled (`fmarm power on`, `fmarm enable`), pull one encoder's SDA Dupont at the TCA | within a fraction of a second: state FAULT, ENC_COMM on that joint, motors stop and **keep holding**. Refit, `fmarm power on`, `fmarm enable` works again | |

## 10. Limit switches (J1-J3) and over-travel recovery

| # | check | pass | got |
|---|---|---|---|
| 10.1 | `fmarm limits` | "all limit loops closed" | |
| 10.2 | press each of the 6 switches by hand, run `fmarm limits` while holding | only that joint listed, for both switches of the pair | |
| 10.3 | unplug the J2 endstop plug on the shield, `fmarm limits` | J2 listed (broken wire = tripped). Refit | |
| 10.4 | enabled, `fmarm move J1 20`, then press a J1 switch by hand | LIMIT fault, J1 in the joint mask, all motion stops | |
| 10.5 | keep **holding** the switch: `fmarm power on`, `fmarm enable` | `enabled - RECOVERY for J1`; `fmarm move J1 30` refused (away from 0); `fmarm move J1 10` accepted (toward 0). Release the switch: normal moves work again | |
| 10.6 | each joint: `fmarm move J<n> <limit - 2°>` slowly (`--speed 20`), watch the hard stop / switch | stops at the target before the switch; the switch actuator has a visible gap (< 5° of travel) | |

## 11. E-stop, host timeout and power loss (arm connected)

| # | check | pass | got |
|---|---|---|---|
| 11.1 | `fmarm diag estop` running; enabled arm, empty gripper; press the E-stop | relay opens immediately; event ESTOP printed; `fmarm status`: state ESTOP; motors go limp (hold the arm). VMOT < 16 V shown within a second or two | |
| 11.2 | `fmarm power on` with the button still pressed | refused ("faults still present: ESTOP") | |
| 11.3 | release, `fmarm power on`, `fmarm enable` | enabled, no jump in position (encoders) | |
| 11.4 | host timeout: `fmarm move J1 90 --speed 20 --no-wait` (returns at once and then stays silent), wait 3 s, `fmarm status` | J1 stopped at roughly 10-15° (not 90°), warning HOST_TIMEOUT, motors holding. (Without `--no-wait` the CLI waits and keeps the link alive.) `fmarm move J1 0` | |
| 11.5 | enabled, empty arm, at zero pose: pull the **wall** plug | arm goes limp (holds on detent, empty), Nano reports VMOT_LOST; plug back in: Mega reboots to DISABLED, relay stays **open** until `fmarm power on` | |
| 11.6 | 10 s after `fmarm box off`: `fmarm box status` | no RELAY_WELDED; VMOT < 12 V | |

## 12. Servos

| # | check | pass | got |
|---|---|---|---|
| 12.1 | TP17 U15 with motor power on, servos unplugged | 5.95-6.05 V | |
| 12.2 | plug in J6 servo (brown = GND, **check against the drawing**), `fmarm servo 0` | servo at centre. Calibrate: `fmarm diag servo J6 <center_us> <us_per_deg_x100>` until ±60° commands give ±60° | |
| 12.3 | gripper: `fmarm grip 90`, `fmarm grip 10` | full open / closed without the servo stalling at the end (buzzing = closed_us/open_us too far; adjust with `fmarm diag servo GRIP`) | |
| 12.4 | `fmarm cal done` | saved | |

## 13. Full connected-harness test (before the covers go on)

Now fit **F1 = 5 A, F2 = 3 A, F3 = 1 A**. All drivers, motors, encoders and servos connected.

| # | check | pass | got |
|---|---|---|---|
| 13.1 | `fmarm power on`, `fmarm enable`, every joint `fmarm move J<n> <soft limit>` and back at `--speed 30`, one joint at a time, watching each service loop and the J1 twist zone | loops never tight, never rub a belt or pulley, no kink; J1 bundle twists in its free zone only | |
| 13.2 | voltage drop under load: all joints holding + a `movej` running; meter TP1 vs TP9 | TP1 - TP9 < 0.5 V (design 0.38 V at full peak) | |
| 13.3 | `fmarm diag isr` (encoders polling, real hardware) | cycles used below the budget (533); no planner overruns | |
| 13.4 | 10-minute run: a loop of `movej` moves over the whole workspace (no payload first, then the 0.9 kg test payload) | no FOLLOW faults; no missed steps (encoder vs step agree at rest) | |
| 13.5 | temperatures right after 13.4 | A4988 heat sinks: can be touched briefly (≈ under 60 °C); levers, fuse holders, GX16 shell, DC jack, W1: at most warm; motors: warm-hot is normal (rated 80 °C rise, datasheet) | |
| 13.6 | thermal shutdown watch | no FOLLOW fault without a mechanical cause (a hot driver shuts down at 165 °C, the joint loses steps and the firmware stops the arm). If it happens with hot heat sinks: more airflow, or lower Vref | |
| 13.7 | E-stop during a `movej` | as 11.1 | |
| 13.8 | `electrical/run_checks.sh` on the laptop if any wire was changed during the build, and update `harness_source.py` to match | PASS | |

## 14. Covers on

Fit the covers. Repeat 13.1 (stop to stop on every joint). Covers can pinch a loop. Repeat 11.1. Done.

Record date, Vref per driver, measured Rs and the 7.1 currents in `docs/electrical-design.md` §2 (or a note
next to it), so the next person knows the real setting.
