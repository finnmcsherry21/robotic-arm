# FM-6 stress, sag and motion check (CP5)

Run on 2026-12-05 on the final CP5 geometry. Two simulations that the earlier rounds didn't have:

- **FEA (finite-element stress analysis)** of every load-carrying printed part, meshed straight from its STEP file. Engine: `cad/fm_fea.py` (gmsh tetra mesh + scikit-fem quadratic elements). Load cases and supports per part: `cad/fm_fea_cases.py`. Results: `docs/verification/fea/<part>.json`.
- **Dynamics** in MuJoCo, built from `urdf/fm6.urdf` (`cad/fm_dynamics.py`, results `docs/verification/dynamics/`): the motor torque each joint needs during a pick-and-place sequence at the firmware speeds, against what the stepper can give at that speed.

Checked against hand numbers: a 100 x 10 x 10 mm PLA test beam (`cad/tools/cp5_val_beam.py`) bends 1.4525 mm in the FEA vs 1.4545 mm from beam theory (0.14 %), the same in all three print orientations.

## 1. What the FEA checks

- Printed plastic is weaker between layers, so every part is checked in the orientation it prints in (print/print_table.json): along the layers against the Bambu tensile strength (PLA 35 MPa, PETG 51), across the layers against the layer strength (PLA 31, PETG 35) plus layer shear. Walls are solid to 1.6 mm, the inside is gyroid infill.
- **LC1, payload**: 2 lb in the gripper with the arm straight out (454 mm), times 1.2 for starts and stops. Target safety factor (SF) >= 2. The rated payload is 0.8 lb, so this is 2.5x the rated load.
- **LC2, crash/stall**: the joint's motor at its full 1.2 A torque pushing the arm into an obstacle (through the belt and a greased gearbox, the higher-load case) with 0.8 lb in the gripper. Target SF >= 1.5.
- **Creep**: parts under a steady load (the J2 balance springs) must stay below about a quarter of the material strength (PLA 8.75 MPa, PETG 12.75; ASSUMED long-term limit).
- SF = strength / stress at the worst element. The first 1.5 mm next to a fixed support is left out (supports make an artificial stress point); the raw value is in the json.

## 2. FEA results, final geometry

| part | material | LC1 payload SF (>= 2) | LC2 stall SF (>= 1.5) | creep: peak stress MPa (limit) | max deflection (mm) | result |
|---|---|---|---|---|---|---|
| turret_base | PLA STRONG | 3.13 | 1.77 | - | 1.24 | PASS |
| turret_cheek_idle_J2 | PLA STRONG | 104.15 | 72.86 | - | 0.01 | PASS |
| J2_cheek_drive | PLA STRONG | 11.33 | 5.41 | - | 0.11 | PASS |
| J3_cheek_drive | PLA STRONG | 6.79 | 3.33 | - | 0.22 | PASS |
| J4_cheek_drive | PLA STRONG | 10.27 | 5.15 | - | 0.16 | PASS |
| J5_cheek_drive | PLA STRONG | 26.42 | 8.50 | - | 0.06 | PASS |
| J2_motor_bracket | PLA STRONG | - | 2.36 | - | 0.19 | PASS |
| J3_motor_bracket | PLA STRONG | - | 2.37 | - | 0.19 | PASS |
| J4_motor_bracket | PETG STRONG | - | 3.01 | - | 0.25 | PASS |
| J5_motor_bracket | PETG STRONG | - | 2.99 | - | 0.25 | PASS |
| upper_arm | PLA STRONG | 7.42 | 3.74 | - | 1.15 | PASS |
| forearm | PLA STRONG | 8.64 | 4.25 | - | 0.52 | PASS |
| wrist_frame | PLA STRONG | 3.60 | 1.72 | - | 1.46 | PASS |
| cycL_disc | PLA SOLID | 3.33 | 1.59 | - | 0.07 | PASS |
| cycS_disc | PLA SOLID | 5.63 | 3.09 | - | 0.03 | PASS |
| cycL_ring | PLA STRONG | 4.07 | 2.21 | - | 0.03 | PASS |
| cycS_ring | PLA STRONG | 6.39 | 3.89 | - | 0.01 | PASS |
| cycL_flange | PLA STRONG | 3.79 | 1.83 | - | 0.08 | PASS |
| cycS_flange | PLA STRONG | 7.52 | 3.78 | - | 0.03 | PASS |
| cycL_input_journal | PLA SOLID | 6.12 | 2.90 | - | 0.01 | PASS |
| cycS_input_journal | PLA SOLID | 11.35 | 5.59 | - | 0.01 | PASS |
| j2_spring_crank | PLA SOLID | 2.58 | - | 9.8 peak / 5.1 bulk (8.75) | 0.40 | PASS |
| spring_idler_bracket | PLA SOLID | 3.29 | - | 7.7 peak / 6.9 bulk (8.75) | 0.02 | PASS |

Motor brackets only carry the belt pull and the motor's reaction torque, so they have the stall case only. The two LC2 rows for the upper arm and wrist frame are the worse of the joint before and the joint after stalling.

### 2.1 What failed the first time and what changed

- **turret_base: SF 0.15** (would have broken). The deck strip that carries the J2 drive cheek and motor joined the round deck through a 25 mm neck. Filled the gap (x -50 to 38, y -40 to -20), made the drive side 11 mm thick (was 6) with counterbored screws, added a 45 deg collar under the deck round the hub and a corner web at the last inside corner. Pass 2: 0.98, pass 3: 1.37 (an inside corner where the top fill stopped short), then LC1 3.21 / LC2 1.81; after re-cutting the 6807 bearing seat (the thicker deck had grown into it) LC1 2.86 / LC2 1.62, and after the repo-checker fix (no collar under the J2 idle-cheek feet) the final part is LC1 3.13 / LC2 1.77. Nothing else lives in that space; the base drum is clear out to r 92.
- **j2_spring_crank: SF 0.52, creep 49 MPa** (the balance springs pull on it all the time; it would have crept and snapped). The crank was 4 mm thick on a 2 mm hex. Now 8 mm thick with a tapered web (28 mm wide at the hub, no inside corner) and a 4 mm hex. The cable plane moved out 4 mm to make room (springs, idlers, anchor and deck slot moved with it). Now LC1 2.58; bulk creep stress 5.1 MPa. The 9.8 MPa peak sits on the sharp corner of the hex socket (a point the mesh can't resolve; the printed corner is rounded by the nozzle).
- **spring_idler_bracket: creep 9.3 MPa** (limit 8.75). 2 mm more plastic above the M4 hole: 7.6 MPa, LC1 3.33.
- **wrist_frame: SF 0.36 under J4 stall** at a sharp inside corner of the J5 idle cheek. A gusset in the cheek's own slab (44 deg, prints without support): LC1 3.60, J4 stall 1.90, J5 stall 1.72.
- **Drive cheeks J3, J4, J5 had no screws into their link.** They carry the reducer housing, so they react the full joint torque, but in the build they would only have rested against the link (the SolidWorks table locked them, which hid it). Each now has M3x18 screws into M3x10 heat-set inserts in the link (J3, J4: 4 each; J5: 2 into inserts in the trimmed cheek edge from a stub on the wrist frame). All owned.
- **Gripper pinion and jaw rack teeth: SF 1.51 / 1.79** (Lewis tooth bending at the MG996R stall torque, the whole force on one tooth). Printed in PETG instead of PLA: 2.20 / 2.61. Same shape, no cost.

## 3. How much the arm sags at full reach (454 mm)

Gripper movement from each part bending, arm straight out, 2 lb in the gripper (FEA LC1 without the 1.2 factor), from the rigid motion of each part's loaded end:

| part | gripper moves (mm) |
|---|---|
| turret_base | 2.12 |
| upper_arm | 1.33 |
| forearm | 0.42 |
| wrist_frame | 0.72 |
| **total (straight sum)** | **4.6** |

Most of the load is the arm's own weight (5.78 N m at the shoulder vs 4.04 N m from a 2 lb payload), so at the rated 0.8 lb the bending sag is about 3.5 mm, and about 2.7 mm empty. The same amount is there every time the arm is in that pose, so it is mostly a calibration offset, not a repeatability error.

On top of that the J2 gearbox twists about 11 arcmin under the 2 lb load (1.4 mm at the gripper). The AS5600 encoders read the joint outputs and the firmware re-syncs at rest, so gearbox twist and lost motion are corrected; link bending is not (the encoders sit before the links bend).

## 4. Gearboxes, gears and inserts (hand calculations)

Full detail in GEARBOX_VERIFICATION.md section 8. Contact stress uses an ASSUMED PLA contact limit of 84 MPa.

| item | rated 0.8 lb x 1.2 | 2 lb x 1.2 (LC1) | motor stall (LC2) |
|---|---|---|---|
| cycL (J2/J3) lobe contact SF | 1.23 | 1.05 | 0.75 |
| cycL output-pin contact SF | 1.64 | 1.35 | 0.97 |
| cycL steel pin bending SF | - | 3.18 | 1.62 |
| cycS (J4/J5) lobe contact SF | 1.51 | 1.26 | 0.95 |
| cycS output-pin contact SF | 2.43 | 1.90 | 1.34 |
| cycS steel pin bending SF | - | 8.27 | 4.09 |
| J6 servo gear 54T tooth bending (Lewis, servo stall) | | | 2.26 |
| J6 carrier gear 46T tooth bending (Lewis, servo stall) | | | 2.21 |
| gripper pinion 38T tooth bending (Lewis, servo stall) | | | 1.51 |
| gripper rack tooth bending (Lewis, servo stall) | | | 1.79 |
| gripper pinion 38T (PETG) tooth bending (Lewis, servo stall) | | | 2.20 |
| gripper rack (PETG jaw) tooth bending (Lewis, servo stall) | | | 2.61 |
| J5 cheek edge inserts (2x M3x10) | | | 2.31 |

The stall case puts the cycL lobes over the assumed contact limit (0.75): in a crash the lobes could take a small dent, which shows up as extra play, not a break. In normal use (rated row) everything is above 1.2. The sweep in GEARBOX_VERIFICATION.md section 8 found no change at the same size and cost that fixes the stall case without giving up lost motion or efficiency.

## 5. Motion: torque needed vs what the motors give

Model: the URDF masses and inertias, plus the motor rotor and pulleys reflected through each reduction (MuJoCo armature = J x ratio^2), the payload at the gripper, the J2 springs at 90 % of nominal (spring tolerance), J1 turret friction 0.30 N m (ASSUMED, from CP3), and the gearbox efficiency from the friction model (dry, the worse case). Motor torque available vs speed: A4988 at 1.2 A peak (torque factor 1.2 / (1.414 x rated current)), 24 V, minus the back-voltage and coil inductance at speed. Required: needed torque <= available / 1.5 everywhere.

| joint | total ratio | reflected inertia at the joint (kg m^2) | firmware speed (deg/s) | firmware accel (deg/s^2) | hold margin, 2 lb | margin at firmware speed+accel, 0.8 lb / 2 lb | safe accel at 0.8 lb (deg/s^2) | speed cap (step rate) |
|---|---|---|---|---|---|---|---|---|
| J1 | 6:1 | 0.0002 | 30 | 30 | no gravity load | 2.41 / 2.13 | 87 | 187.5 |
| J2 | 125:1 | 0.0935 | 18 | 36 | 1.97 | 2.84 / 1.89 | 765 | 18 |
| J3 | 75:1 | 0.0324 | 30 | 60 | 1.80 | 2.55 / 1.74 | 1358 | 30 |
| J4 | 50:1 | 0.0096 | 45 | 90 | 1.89 | 3.00 / 1.83 | 2823 | 45 |
| J5 | 37.5:1 | 0.0055 | 45 | 90 | 2.73 | 5.12 / 2.67 | 5000 | 60 |

Pick-and-place sequence (home, reach out, pick, place, side, back, home, full J1 swing) at the firmware limits:

| joint | 0.8 lb: peak joint torque (N m) | margin | 2 lb: peak joint torque | margin |
|---|---|---|---|---|
| J1 | 0.45 | 2.38 | 0.53 | 2.00 |
| J2 | 4.86 | 2.84 | 7.36 | 1.89 |
| J3 | 3.19 | 2.57 | 4.72 | 1.76 |
| J4 | 1.33 | 2.96 | 2.22 | 1.82 |
| J5 | 0.47 | 5.68 | 0.97 | 3.02 |

Plots: dynamics/demand_0.8lb.png, dynamics/demand_2lb.png.

Motor torque available at 1.2 A, 24 V (model): 17HS16 0.191 N m flat to about 900 rpm; 17HS13 0.140 N m flat to about 900 rpm. The firmware never runs a motor above 375 rpm (10 kHz step rate at 1/8 step).

**What this means:**
- The firmware speeds and accelerations are safe at the rated 0.8 lb with at least a 2x margin on every joint, so **they stay as they are**. Top speed is set by the 10 kHz step-pulse limit, not by torque (J2 18 deg/s, J3 30, J4/J5 45, J1 30, J6 60).
- The accelerations could go several times higher (the safe-accel column), but they're kept low on purpose for smooth motion and less shake in the printed parts.
- This model is more optimistic than the CP3 sizing: CP3 assumed only half the holding torque is left at 375 rpm, this model says nearly all of it is. Real A4988 drivers lose some torque to their current-decay behaviour and to resonance, which the model doesn't include, so **the payload rating stays 0.8 lb** until a bench test (hold 2 lb at full reach, then a slow move) shows more. Even with CP3's 50 % assumption, 0.8 lb still passes.

Gearbox efficiency used (cycloid only, the belt adds 0.95):

| reducer output torque (N m) | 0.5 | 1.0 | 2.0 | 4.0 | 8.0 |
|---|---|---|---|---|---|
| cycL dry | 0.48 | 0.53 | 0.56 | 0.58 | 0.58 |
| cycL grease | 0.58 | 0.66 | 0.71 | 0.73 | 0.74 |
| cycS dry | 0.52 | 0.56 | 0.58 | 0.58 | 0.59 |
| cycS grease | 0.64 | 0.69 | 0.73 | 0.74 | 0.75 |

Losses, biggest first: disc lobes sliding on the printed ring, output pins sliding in the disc holes, then the bearing seals (which is why efficiency drops at light load).

## 6. The 25 colliding wrist poses

Every joint can be inside its limits while a combination folds the wrist into the upper arm or the base, or reaches below the plank. Joint limits can't stop that, so the Python library (`software/fmarm/keepout.py`, used by `Arm.move_joint`, `move`, `jog`, `grip`) checks every target and the straight path to it before sending it, using link boxes fitted to the CAD collision scan (`cad/fm_keepout_fit.py`), with 5 mm extra margin.

- Fit data: 500 random poses checked against the real CAD meshes, 40 collide, **all refused**; 51 clear poses are refused too (the price of using boxes).
- Held-out test, the 167-pose combination scan: 25 collide, **missed 0**, 17 clear poses refused.
- Second held-out test, 500 new random poses: 47 collide, **missed 0**, 39 clear poses refused.
- The guard can be switched off (`arm.keepout = False`) to back out of a pose it refuses. The firmware itself still only checks single-joint limits.

## 7. ASSUMED inputs (measure these)

- PLA contact limit 84 MPa, creep limits (0.25 x strength), infill stiffness, layer shear strength 0.6 x layer tensile.
- Friction coefficients PLA on PLA 0.30 dry / 0.12 greased, steel on PLA 0.25 / 0.10; bearing seal drag 2.5 N mm each.
- J1 friction 0.30 N m, spring rate 0.37 N/mm each (derived from wire size), heat-set insert pull-out 500 N.
- Stepper torque vs speed from the phase resistance and inductance (no resonance, no decay-mode loss).

Overall FEA status: all parts pass.
