# Sizing tables, CP3 (calc/sizing_cp3.py), A4988 current convention corrected (see ../verification/stepper_current_recheck.md)
Reach 454 mm (a2 175 + d4 115 + d6 164); moving mass beyond J2 1965 g; payload 907 g at the grasp point. Torques in N*m at the joint output.
## A. Recommended: J2 spring counterbalance
| joint | actuator | transmission | N | current_factor | T_static | T_accel | T_fric | T_req | T_avail_speed | margin | T_avail_hold | hold_margin | motor_rpm | step_rate_kHz |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| J1 | 17HS16-2004S (owned) in base | GT2 20T->120T belt 6:1 (no cycloid) | 6.00 | 0.42 | 0.00 | 0.18 | 0.30 | 0.48 | 0.54 | 1.14 | 1.09 | inf | 30.00 | 1.60 |
| J2 | 17HS16-2004S (owned) in turret | GT2 5:1 + two-disc 25:1 cycloid + spring | 125.00 | 0.42 | 6.21 | 0.27 | 0.20 | 6.67 | 8.50 | 1.27 | 17.00 | 2.74 | 375.00 | 10.00 |
| J3 | 17HS16-2004S (owned) on upper arm | GT2 3:1 belt + two-disc 25:1 cycloid | 75 | 0.42 | 4.34 | 0.14 | 0.15 | 4.63 | 5.10 | 1.10 | 10.20 | 2.35 | 375.00 | 10.00 |
| J4 | 17HS13-1334S (buy) 48.5 mm before J4 | GT2 2:1 long belt + one-disc 25:1 cycloid | 50.00 | 0.64 | 2.10 | 0.06 | 0.05 | 2.21 | 2.50 | 1.13 | 5.00 | 2.38 | 375.00 | 10.00 |
| J5 | 17HS13-1334S (buy) on J4 output | GT2 1.5:1 (20T->30T) + one-disc 25:1 cycloid | 37.50 | 0.64 | 1.03 | 0.02 | 0.05 | 1.10 | 1.88 | 1.70 | 3.75 | 3.65 | 281.25 | 7.50 |
| J6 | MG996R (owned) | direct | 1 | - | 0.09 | 0.00 | 0.02 | 0.11 | 0.54 | 4.89 | 1.08 | 12.13 | - | - |

Spring torque used: 2.76 N*m (= 3.06 target x 0.9 for 10 % error).
## B. 5:1 belt but no spring (shows why the spring stays)
| joint | actuator | transmission | N | current_factor | T_static | T_accel | T_fric | T_req | T_avail_speed | margin | T_avail_hold | hold_margin | motor_rpm | step_rate_kHz |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| J1 | 17HS16-2004S (owned) in base | GT2 20T->120T belt 6:1 (no cycloid) | 6.00 | 0.42 | 0.00 | 0.18 | 0.30 | 0.48 | 0.54 | 1.14 | 1.09 | inf | 30.00 | 1.60 |
| J2 | 17HS16-2004S (owned) in turret | GT2 5:1 + two-disc 25:1 cycloid | 125.00 | 0.42 | 8.96 | 0.27 | 0.20 | 9.43 | 8.50 | 0.90 | 17.00 | 1.90 | 375.00 | 10.00 |
| J3 | 17HS16-2004S (owned) on upper arm | GT2 3:1 belt + two-disc 25:1 cycloid | 75 | 0.42 | 4.34 | 0.14 | 0.15 | 4.63 | 5.10 | 1.10 | 10.20 | 2.35 | 375.00 | 10.00 |
| J4 | 17HS13-1334S (buy) 48.5 mm before J4 | GT2 2:1 long belt + one-disc 25:1 cycloid | 50.00 | 0.64 | 2.10 | 0.06 | 0.05 | 2.21 | 2.50 | 1.13 | 5.00 | 2.38 | 375.00 | 10.00 |
| J5 | 17HS13-1334S (buy) on J4 output | GT2 1.5:1 (20T->30T) + one-disc 25:1 cycloid | 37.50 | 0.64 | 1.03 | 0.02 | 0.05 | 1.10 | 1.88 | 1.70 | 3.75 | 3.65 | 281.25 | 7.50 |
| J6 | MG996R (owned) | direct | 1 | - | 0.09 | 0.00 | 0.02 | 0.11 | 0.54 | 4.89 | 1.08 | 12.13 | - | - |
## B2. Spring but the CP1 4:1 J2 belt (why the belt went to 5:1)
| joint | actuator | transmission | N | current_factor | T_static | T_accel | T_fric | T_req | T_avail_speed | margin | T_avail_hold | hold_margin | motor_rpm | step_rate_kHz |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| J1 | 17HS16-2004S (owned) in base | GT2 20T->120T belt 6:1 (no cycloid) | 6.00 | 0.42 | 0.00 | 0.18 | 0.30 | 0.48 | 0.54 | 1.14 | 1.09 | inf | 30.00 | 1.60 |
| J2 | 17HS16-2004S (owned) in turret | GT2 4:1 + two-disc 25:1 cycloid + spring | 100.00 | 0.42 | 6.21 | 0.25 | 0.20 | 6.65 | 6.80 | 1.02 | 13.60 | 2.19 | 300.00 | 8.00 |
| J3 | 17HS16-2004S (owned) on upper arm | GT2 3:1 belt + two-disc 25:1 cycloid | 75 | 0.42 | 4.34 | 0.14 | 0.15 | 4.63 | 5.10 | 1.10 | 10.20 | 2.35 | 375.00 | 10.00 |
| J4 | 17HS13-1334S (buy) 48.5 mm before J4 | GT2 2:1 long belt + one-disc 25:1 cycloid | 50.00 | 0.64 | 2.10 | 0.06 | 0.05 | 2.21 | 2.50 | 1.13 | 5.00 | 2.38 | 375.00 | 10.00 |
| J5 | 17HS13-1334S (buy) on J4 output | GT2 1.5:1 (20T->30T) + one-disc 25:1 cycloid | 37.50 | 0.64 | 1.03 | 0.02 | 0.05 | 1.10 | 1.88 | 1.70 | 3.75 | 3.65 | 281.25 | 7.50 |
| J6 | MG996R (owned) | direct | 1 | - | 0.09 | 0.00 | 0.02 | 0.11 | 0.54 | 4.89 | 1.08 | 12.13 | - | - |
## Mass budget
| item | group | mass_g | x_from_J2_mm | basis |
|---|---|---|---|---|
| Upper-arm printed structure | upper | 135.41 | 87.50 | ESTIMATE shell 56x44, 2.4 mm wall, +30 % |
| J3 motor 17HS16-2004S on upper arm near J2 | upper | 300.00 | 115.30 | VERIFIED mass; CP3: 59.7 mm before J3 so Finn's owned 200 mm loop fits |
| J3 GT2 3:1 stage (20T + 60T printed + owned 200 mm loop) | upper | 25.00 | 145.00 | ESTIMATE |
| J2 spring cable bracket on upper arm | upper | 10.00 | 60.00 | ESTIMATE |
| J3 two-disc 25:1 cycloid at elbow | elbow | 174.26 | 175.00 | ESTIMATE printed 95 g + 4x6802 + 5 pins + screws + AS5600 |
| Forearm printed structure | fore | 76.52 | 232.50 | ESTIMATE shell 46x40, 2.4 mm wall, +30 % |
| J4 motor 17HS13-1334S, 48.5 mm behind wrist (owned 158 mm loop) | fore | 220.00 | 241.50 | VERIFIED mass |
| J4 GT2 2:1, owned 158 mm loop (C = 48.5 mm) + pulleys | fore | 20.00 | 265.00 | ESTIMATE |
| J4 one-disc 25:1 cycloid at wrist | wrist | 133.65 | 280.00 | ESTIMATE printed 60 g + 6802 + 2x608 + 5 pins |
| J5 motor 17HS13-1334S on J4 output | wrist | 220.00 | 386.00 | VERIFIED mass; 35.9 mm beyond J5 (owned 122 mm loop) |
| J5 one-disc 25:1 cycloid + GT2 1.5:1 (owned 122 mm loop) | wrist | 145.65 | 350.00 | ESTIMATE |
| Wrist frame (link 4) + FM end caps | wrist | 110.00 | 320.00 | ESTIMATE |
| J6 MG996R (beside, at J5 height) + 44T gears + 6802 carrier bearing | tool | 90.00 | 350.00 | VERIFIED servo + ESTIMATE |
| Gripper: MG996R + carrier + jaws + racks + pads | tool | 175.00 | 410.00 | VERIFIED servo + ESTIMATE |
| LM2596 6 V servo buck (in forearm) | fore | 15.00 | 225.00 | ESTIMATE |
| Wiring in arm | fore | 70.00 | 275.00 | ESTIMATE |
| Inserts/fasteners not counted above | fore | 45.00 | 225.00 | ESTIMATE |
| PAYLOAD 2 lb (COM at grasp point) | payload | 907.18 | 454.00 | Finn's target |

Total moving mass beyond J2 (excl. payload): 1965 g
## Repeatability at the grasp point (full reach, closed on output encoders)
| joint | lever_mm | encoder quantisation+noise [mm] | servo deadband [mm] | residual motor step [mm] | settle band +/-1 LSB [mm] |
|---|---|---|---|---|---|
| J1 | 454.00 | 0.70 | 0.00 | 0.15 | 0.70 |
| J2 | 454.00 | 0.70 | 0.00 | 0.01 | 0.70 |
| J3 | 279.00 | 0.43 | 0.00 | 0.01 | 0.43 |
| J4 | 164.00 | 0.25 | 0.00 | 0.01 | 0.25 |
| J5 | 104.00 | 0.16 | 0.00 | 0.01 | 0.16 |
| J6 | 10.00 | 0.00 | 0.08 | 0.00 | 0.00 |
```
{
 "rss_closed_mm": 1.5946118792985455,
 "worst_case_closed_mm": 4.770420987118114,
 "open_loop_backlash_mm": {
  "J1": 1.9809487010135638,
  "J2": 4.226023895495603,
  "J3": 2.5970499269675624,
  "J4": 1.5265813190777069,
  "J5": 0.9680759584395215
 },
 "open_loop_worst_mm": 11.377219617333703,
 "target_mm": 5.0
}
```
## Power-off hold (no brake)
| joint | detent_resist_Nm | gravity_loaded_Nm | holds_loaded | gravity_empty_Nm | holds_empty | note |
|---|---|---|---|---|---|---|
| J2 | 3.41 | 6.21 | NO | 2.17 | yes | detent ASSUMED (not on datasheet); cycloid backdrive friction not counted -> conservative |
| J3 | 2.05 | 4.34 | NO | 1.86 | yes | detent ASSUMED (not on datasheet); cycloid backdrive friction not counted -> conservative |
| J4 | 0.91 | 2.10 | NO | 0.64 | yes | detent ASSUMED (not on datasheet); cycloid backdrive friction not counted -> conservative |
| J5 | 0.68 | 1.03 | NO | 0.10 | yes | detent ASSUMED (not on datasheet); cycloid backdrive friction not counted -> conservative |
## Reach/payload limits (margin >= 1.5 on J1-J5)
```
{
 "with_spring": {
  "payload_max_at_460_kg": 0.0,
  "reach_max_at_2lb_mm": 309.0
 },
 "without_spring": {
  "payload_max_at_460_kg": 0.0,
  "reach_max_at_2lb_mm": 309.0
 }
}
```
## 24 V power budget
| load | copper_W | mech_peak_W | driver_W | driver_W_maxRds | total_W |
|---|---|---|---|---|---|
| J1 stepper | 1.58 | 0.25 | 1.02 | 1.34 | 2.86 |
| J2 stepper | 1.58 | 2.10 | 1.02 | 1.34 | 4.70 |
| J3 stepper | 1.58 | 2.43 | 1.02 | 1.34 | 5.03 |
| J4 stepper | 3.02 | 1.73 | 1.02 | 1.34 | 5.78 |
| J5 stepper | 3.02 | 0.87 | 1.02 | 1.34 | 4.91 |
| J6 + gripper MG996R via LM2596 (6 V) | 0 | 0 | 0 | 0 | 12.00 |
| Mega + encoders + RS-485 + relay + fan | 0 | 0 | 0 | 0 | 4.22 |
```
{
 "typical_W": 39.497342409942085,
 "typical_A_24V": 1.6457226004142536,
 "peak_W": 62.79146005700091,
 "peak_A_24V": 2.6163108357083713
}
```
## A4988 junction temperature at 1.2 A
| joint | case | P_W | Tamb_C | Tj_C | TJmax_C |
|---|---|---|---|---|---|
| J1 stepper | datasheet board (RthJA 32 C/W), typ Rds | 1.02 | 40.00 | 72.68 | 150.00 |
| J1 stepper | 2-layer clone, no heatsink (RthJA ~60 C/W ASSUMED), max Rds | 1.34 | 40.00 | 120.28 | 150.00 |
| J1 stepper | 2-layer clone + stick-on heatsink + fan (~35 C/W ASSUMED), max Rds | 1.34 | 40.00 | 86.83 | 150.00 |
| J2 stepper | datasheet board (RthJA 32 C/W), typ Rds | 1.02 | 40.00 | 72.68 | 150.00 |
| J2 stepper | 2-layer clone, no heatsink (RthJA ~60 C/W ASSUMED), max Rds | 1.34 | 40.00 | 120.28 | 150.00 |
| J2 stepper | 2-layer clone + stick-on heatsink + fan (~35 C/W ASSUMED), max Rds | 1.34 | 40.00 | 86.83 | 150.00 |
| J3 stepper | datasheet board (RthJA 32 C/W), typ Rds | 1.02 | 40.00 | 72.68 | 150.00 |
| J3 stepper | 2-layer clone, no heatsink (RthJA ~60 C/W ASSUMED), max Rds | 1.34 | 40.00 | 120.28 | 150.00 |
| J3 stepper | 2-layer clone + stick-on heatsink + fan (~35 C/W ASSUMED), max Rds | 1.34 | 40.00 | 86.83 | 150.00 |
| J4 stepper | datasheet board (RthJA 32 C/W), typ Rds | 1.02 | 40.00 | 72.68 | 150.00 |
| J4 stepper | 2-layer clone, no heatsink (RthJA ~60 C/W ASSUMED), max Rds | 1.34 | 40.00 | 120.28 | 150.00 |
| J4 stepper | 2-layer clone + stick-on heatsink + fan (~35 C/W ASSUMED), max Rds | 1.34 | 40.00 | 86.83 | 150.00 |
| J5 stepper | datasheet board (RthJA 32 C/W), typ Rds | 1.02 | 40.00 | 72.68 | 150.00 |
| J5 stepper | 2-layer clone, no heatsink (RthJA ~60 C/W ASSUMED), max Rds | 1.34 | 40.00 | 120.28 | 150.00 |
| J5 stepper | 2-layer clone + stick-on heatsink + fan (~35 C/W ASSUMED), max Rds | 1.34 | 40.00 | 86.83 | 150.00 |
## J2 counterbalance spring
```
{
 "T_cb_Nm": 3.0636790856196,
 "a_m": 0.06,
 "b_m": 0.06,
 "k_N_per_mm": 0.8510219682276666,
 "max_stretch_mm": 91.92533317427737,
 "max_force_N": 78.23047796795754,
 "two_springs_each_k": 0.4255109841138333,
 "note": "T = k*a*b*sin(theta) matches m*g*r*sin(theta) at every angle (zero-free-length via cable)"
}
```
