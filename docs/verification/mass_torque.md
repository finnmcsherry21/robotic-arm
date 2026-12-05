# Mass and gravity-torque cross-check (from the CAD)

Printed masses use the print profile (walls + infill) and ASSUMED densities PLA 1.24 / PETG 1.27 g/cm3. Motor and servo masses are datasheet values; other bought parts are volume x density estimates.

| Link | Mass (g) | COM in link frame (mm) |
|---|---|---|
| base | 907 | 20.5, -0.5, 49.9 |
| link1 | 1033 | -51.3, -35.4, 66.8 |
| link2 | 911 | -0.0, 44.0, 109.3 |
| link3 | 666 | 0.0, -54.7, 63.1 |
| link4 | 557 | -48.5, -5.1, 61.8 |
| link5 | 187 | 19.5, -4.7, 25.8 |
| link6 | 131 | 0.0, -5.1, 36.9 |
| jaw_l | 12 | 6.6, -0.5, 74.8 |
| jaw_r | 12 | -6.6, 0.5, 74.8 |

Moving mass (everything above the base): **3509 g**.

Worst-pose gravity torque with the 2 lb payload at the pad centre (J2-J4: arm straight out horizontally; J5: wrist turned 90 deg so the tool sticks out sideways):

| Joint | Sizing static (N·m) | CAD gravity (N·m) | CAD after spring (N·m) | Accel + friction (N·m) | Motor torque available (N·m) | Margin, sizing | Margin, CAD |
|---|---|---|---|---|---|---|---|
| J2 | 6.21 | 9.82 | 7.06 | 0.47 | 8.50 | 1.27 | **1.13** |
| J3 | 4.34 | 4.60 | 4.60 | 0.29 | 5.10 | 1.10 | **1.04** |
| J4 | 2.10 | 2.15 | 2.15 | 0.11 | 2.50 | 1.13 | **1.11** |
| J5 | 1.03 | 1.07 | 1.07 | 0.07 | 1.88 | 1.70 | **1.63** |

J2 counterbalance: the arm's own weight (no payload) needs **5.78 N·m** at horizontal. The CAD spring set gives 2.60-3.46 N·m over the 45-60 mm crank holes; the sizing used 2.76 N·m (90 % of 3.06).
