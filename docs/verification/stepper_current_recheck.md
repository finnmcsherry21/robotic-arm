# Stepper torque re-check: A4988 current convention (CP3)

## What was wrong
- The A4988's VREF sets **ITripMAX, the peak phase current**. At the full-step positions each phase runs 70.71 % of it (Allegro A4988 datasheet, Table 2 "Step Sequencing Settings", and the Itrip = VREF / (8 x RS) formula) (https://www.allegromicro.com/-/media/files/datasheets/a4988-datasheet.pdf). So at the 1.2 A setting the current "vector" in the motor is 1.2 A.
- Holding torque on a stepper datasheet is measured with rated current in **both** phases (2-phase-on). Finn's 17HS16-2004S drawing gives 0.45 N·m at 2.0 A/phase and shows the "FULL STEP 2 PHASE-Ex." excitation table; it does not spell out the test condition in words, but 2-phase-on at rated current is the normal industry convention. StepperOnline's pages give only "Rated Current/phase" 2 A / 45 N·cm and 1.33 A / 22 N·cm (https://www.omc-stepperonline.com/nema-17-bipolar-45ncm-64oz-in-2a-42x42x40mm-4-wires-w-1m-cable-connector-17hs16-2004s1) (https://www.omc-stepperonline.com/nema-17-bipolar-1-8deg-22ncm-31oz-in-1-33a-2-8v-42x42x34mm-4-wires-17hs13-1334s). Both phases at rated current = a vector of 1.414 x rated.
- So the torque factor is I_set / (1.414 x I_rated): **0.42** for the 17HS16-2004S (2.0 A) and **0.64** for the 17HS13-1334S (1.33 A) at 1.2 A. CP1/CP2 used 0.60 and 0.90. Every stepper margin was overstated by 1.41x.
- Fixed in calc/sizing_cp3.py (`mout`). Re-run outputs: checkpoint3_sizing/ (full tables) and checkpoint2/current_fix.json, cp3_options.json (option study). J5 uses the CP3 ratio 1.5 x 25 = 37.5.

## Margins at 1.2 A, 2 lb at 454 mm (target 1.5)
| Joint | Old convention | Corrected |
|---|---|---|
| J1 base | 1.61 | **1.14** |
| J2 shoulder | 1.80 | **1.27** |
| J3 elbow | 1.56 | **1.10** |
| J4 wrist pitch | 1.60 | **1.13** |
| J5 wrist yaw | 2.40 | **1.70** |
| J6 servo | 4.89 | 4.89 |

These still use the CP3 sizing masses. The CAD mass cross-check (docs/verification/mass_torque.md) runs after the final CAD build.

## Options, in Finn's priority order
**1. Cut reach (keeps 2 lb).** That doesn't work on its own. J2 needs reach cut to 390 mm and J3 to 307 mm (-147 mm, -32 %). J4 and J5 only see the wrist-to-pad length and the payload, so a shorter arm doesn't help them, and J4 stays at 1.13. J1 is set by inertia and friction, not reach.

**2. Cut payload (keeps 454 mm).** The weakest joint limits the payload: J3 to 0.47 kg (1.0 lb), J4 0.58 kg, J2 0.69 kg. J1 still fails with no payload, so it needs option 4 anyway.

**3. Raise A4988 current** (each driver has its own VREF pot). Estimated A4988 junction temperature uses max Rds(on) and an ASSUMED 35 °C/W with the stick-on heatsink and fan, with 40 °C inside the base:

| Current | J1 | J2 | J3 | J4 | J5 | A4988 Tj est. | 17HS13 heat vs 1.2 A |
|---|---|---|---|---|---|---|---|
| 1.2 A | 1.14 | 1.27 | 1.10 | 1.13 | 1.70 | 87 °C | 1.0x |
| 1.4 A | 1.33 | 1.49 | 1.28 | 1.32 | 1.98 | 103 °C | 1.36x |
| 1.6 A | 1.52 | 1.70 | 1.47 | 1.51 | 2.27 | 121 °C | 1.78x |

Current alone needs about 1.6-1.7 A, and that is a problem for the J4/J5 motors. At 1.6 A the 17HS13 copper loss is 0.72x its rated loss, so the case would run about +58 °C over room temperature (if it has the same 80 °C rise spec as the 17HS16; its datasheet wasn't opened). That's hotter than the PETG motor bracket can take (HDT about 70 °C). J1-J3 (17HS16) at 1.3-1.4 A only add about +12-17 °C. **So keep J4/J5 at 1.2 A, and allow up to 1.3-1.4 A on J1-J3.**

**4. Belt ratios, using only belts Finn owns (reprint one pulley, no purchase).** Motor rpm stays at or under 375, so top speed drops by the same factor:

| Joint | Change | Belt (owned) | Centre distance | Top speed | Margin at 1.2 A | at 1.3 A |
|---|---|---|---|---|---|---|
| J2 | 100T -> 110T | 300 mm | 79.9 mm | 18 -> 16.4 °/s | 1.40 | **1.52** |
| J2 | 100T -> 120T | 300 mm | 73.1 mm | 18 -> 15.0 °/s | **1.52** | 1.65 |
| J3 | 60T -> 80T | 200 mm | 46.0 mm | 30 -> 22.5 °/s | 1.46 | **1.58** |
| J4 | 40T -> 50T | 158 mm | 42.9 mm | 45 -> 36 °/s | 1.41 | 1.53 |
| J4 | 40T -> 60T | 158 mm | 36.8 mm | 45 -> 30 °/s | **1.68** | 1.83 |
| J1 | 120T -> 140T | 280 mm | 43.1 mm | - | not possible: the pulleys would overlap | |

**5. J1 acceleration (software only):** 30 -> 20 °/s² gives 1.30 at 1.2 A and 1.51 at 1.4 A. 30 -> 15 °/s² gives 1.40 at 1.2 A and 1.51 at 1.3 A. J1's load is mostly the 0.30 N·m bearing/belt friction, which is ASSUMED, so measure it at commissioning.

**6. J2 spring preload.** More spring helps the loaded case but makes the empty arm overbalanced, and both cases were checked. 1.2x the balance torque (3.31 N·m) gives J2 1.39; 1.4x (3.86 N·m) gives 1.53. The current 4-spring set tops out at 3.46 N·m (crank hole 60). 3.86 N·m needs 5 springs, and 4 spares come in the 8-pack already in the BOM. This fixes J2 only.

## Recommendation (smallest practical change, no purchase, keeps 2 lb and 454 mm)
- **J1:** set the acceleration to 15 °/s² in firmware and VREF to 1.3 A. Margin 1.51.
- **J2:** reprint the J2 pulley as 110T, same 300 mm belt, VREF 1.3 A. Margin 1.52, shoulder 16.4 °/s.
- **J3:** reprint the J3 pulley as 80T, same 200 mm belt, VREF 1.3 A. Margin 1.58, elbow 22.5 °/s.
- **J4:** reprint the J4 pulley as 60T, same 158 mm belt, keep 1.2 A. Margin 1.68, wrist pitch 30 °/s. The motor gets no hotter.
- **J5:** no change (1.70).
- A4988s for J1-J3 at 1.3 A: estimated Tj 94 °C with the heatsink and fan. J4/J5 stay at 1.2 A (87 °C).
- Cost: three reprinted pulleys and three motor brackets moved closer to their joints (centre distances above), plus slower top speeds. **These CAD changes are NOT applied yet. Finn picks first.**
- If he'd rather not change speeds, the alternative that keeps the CAD is: payload cut to 1.0 lb (0.47 kg), plus the J1 firmware change.

## Physical tests this adds
- Measure J1 breakaway friction with a luggage scale on the turret. The sizing assumes 0.30 N·m.
- 30-minute hold at full extension with 2 lb: the A4988 heatsinks must stay under about 80 °C (finger-test limit: you can't hold it), and any motor touching PLA must stay at or under 45 °C (J4/J5 PETG brackets: 60 °C or less).

## The three choices for Finn (CP3)
| Option | Margins J1 / J2 / J3 / J4 / J5 (target 1.5) | What has to be rebuilt | Downsides |
|---|---|---|---|
| **A. 1.2 A as built** | 1.14 / 1.27 / 1.10 / 1.13 / 1.70 | nothing | Rated for **1.0 lb (0.47 kg)** at 454 mm, not 2 lb. J1 acceleration is set to 15 °/s² in firmware. |
| **B. 1.3 A + three new pulleys** (recommended) | 1.51 / 1.52 / 1.58 / 1.68 / 1.70 | CAD regenerate and reprint: pulleys 110T (J2), 80T (J3), 60T (J4); the J2/J3/J4 cheek plates and motor brackets, whose motor holes move to the new belt centre distances (79.9 / 46.0 / 36.8 mm). Same owned belts. Firmware: steps-per-degree for J2/J3/J4, J1 acceleration 15 °/s², VREF for J1-J3 at 1.3 A. About 1 h of CAD and about 9 parts to reprint. | Slower: shoulder 16.4 °/s, elbow 22.5 °/s, wrist pitch 30 °/s. A4988 Tj about 94 °C (estimate). |
| **C. 1.5 A, no reprint** | 1.42 / 1.59 / 1.38 / 1.13* / 1.70* | J2/J3 motor brackets reprinted in PETG (motor heat). VREF change only. | *J4/J5 must stay at 1.2 A: at 1.5 A the 17HS13 runs about +51 °C (about 76 °C case), too hot for the brackets. So J4 stays at 1.13 and J1/J3 stay under 1.5. A4988 Tj about 111 °C (estimate; Allegro's limit is 150 °C junction, but the heatsink figure is ASSUMED). **This doesn't reach 2 lb.** |

## Update after the CAD mass check (supersedes the margins above)
The finished CAD weighs more than the sizing assumed. Moving mass is 3.44 kg; links 2 to 6 come to 2.43 kg vs 1.97 kg in sizing. The arm's own weight at J2 is 5.71 N·m, not 3.06 (docs/verification/mass_torque.md). Recomputed with the CAD loads:

| Option | J2 | J3 | J4 | J5 | What it needs |
|---|---|---|---|---|---|
| A. 1.2 A as built | 1.14 | 1.05 | 1.11 | 1.63 | nothing. **Rated payload drops to about 0.8 lb (0.37 kg)**, limited by J3. |
| A + 6 springs | 1.69 | 1.05 | 1.11 | 1.63 | J2 fixed, but J3/J4 are still short |
| **B. 1.3 A + J3 80T + J4 60T + 6 springs** (recommended) | **2.02** (1.83 even on the 100T pulley) | **1.51** | **1.67** | **1.63** | Use 6 of the 8 springs already in the BOM (no purchase). CAD: spring yoke + anchor for 6 springs; J3/J4 pulleys, cheek plates and motor brackets for the new centre distances (46.0 / 36.8 mm, same owned 200/158 mm belts). The J2 pulley can stay 100T. Reprint about 8 parts. Firmware: J3/J4 steps per degree, VREF 1.3 A on J1-J3, J1 acceleration 10 °/s². |
| C. 1.5 A, no reprint | 1.43 | 1.31 | 1.11 | 1.63 | J2/J3 brackets in PETG. J4/J5 can't go above 1.2 A (motor heat). **Doesn't reach 2 lb.** |
| C + 6 springs | 2.12 | 1.31 | 1.11 | 1.63 | same, plus the 6-spring yoke/anchor |

- **J1** with the heavier arm: about 1.36 at 1.3 A with 15 °/s² acceleration. It needs about 10 °/s² for 1.5 (estimate; the 0.30 N·m friction is ASSUMED, so measure it first).
- 6 springs at the 60 mm crank hole give about 5.2 N·m (linear scaling of the 4-spring 3.46 N·m, ESTIMATE). That's still under the 5.71 N·m empty-arm weight, so the empty arm doesn't flip upward.
- **None of these CAD changes are applied.** The release CAD is option A geometry.
