# Mass and gravity-torque cross-check (from the CAD)

Printed masses use the print profile (walls + infill) and ASSUMED densities PLA 1.24 / PETG 1.27 g/cm3. Motor and servo masses are datasheet values; other bought parts are volume x density estimates.

| Link | Mass (g) | COM in link frame (mm) |
|---|---|---|
| base | 953 | 19.0, -0.9, 49.0 |
| link1 | 927 | -33.9, -18.6, 58.5 |
| link2 | 714 | -0.0, 35.9, 126.1 |
| link3 | 503 | -0.0, -44.0, 77.9 |
| link4 | 376 | -32.9, -6.1, 39.9 |
| link5 | 170 | 22.2, -5.1, 28.1 |
| link6 | 131 | 0.0, -5.1, 36.9 |
| jaw_l | 12 | 6.6, -0.5, 74.8 |
| jaw_r | 12 | -6.6, 0.5, 74.8 |

Moving mass (everything above the base): **2846 g**.

Static check, 0.5 lb at the pad centre (J2-J4: arm straight out horizontally; J5: tool turned sideways). Motor torque at the A4988 current x 20:1 x gearbox efficiency at that load (moving with the dynamics: `docs/verification/dynamics/`):

| Joint | Motor, current | Gravity (N·m) | After spring (N·m) | Available greased (N·m) | Margin greased | Margin dry |
|---|---|---|---|---|---|---|
| J2 | owned_nema17, 1.2 A | 5.63 | 1.50 | 2.62 | **1.75** | 1.40 |
| J3 | owned_nema17, 1.5 A | 2.28 | 2.28 | 3.44 | **1.51** | 1.19 |
| J4 | 17HS08-1004S, 1.0 A | 0.85 | 0.85 | 1.43 | **1.67** | 1.36 |
| J5 | 17HS08-1004S, 1.0 A | 0.38 | 0.38 | 1.14 | **3.00** | 2.54 |

J2 counterbalance: the empty arm needs **4.62 N·m** at horizontal; the 4 springs on the 53 mm crank hole give 4.13 N·m (90 % of nominal).
