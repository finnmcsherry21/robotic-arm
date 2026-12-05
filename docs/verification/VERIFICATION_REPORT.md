# FM-6 mechanical verification report (CP5)

Three kinds of evidence, kept separate:
- **Software checks**: run on the final CAD on 2026-12-05 (CP5: after the stress/motion fixes). Pass/fail is automatic.
- **Calculations**: hand-model numbers. Only as good as their inputs, so every ASSUMED input is listed.
- **Physical tests still pending**: nothing has been printed or powered yet.

## 1. Software checks (final geometry)
| Check | Tool | Result |
|---|---|---|
| STEP export and re-open | cad/fm_build.py + cad/fm_verify_step.py -> step_reopen.csv | **CP5: 78/78 pass.** 77 parts + assembly; AP242 header, mm units, valid B-rep, one solid per part, volume/box match the source. The assembly has 144 named components, placement error 7e-12 mm. |
| Static fits at the assembly pose, exact B-rep | cad/fm_static.py -> static_fits.csv | **CP5: 541 touching or near pairs, 0 failures.** No overlap except bearings/pins/magnets, and every other gap is at least 0.15 mm (the repo rule). |
| Repo checker (Finn's checks/check_steps.py) on the FM STEPs | `python checks/check_steps.py --dir step` | **CP4, final STEPs. Patched checker (checks/check_steps.py in this PR): exit 0, 78/78 files "No problems found"** (repocheck7_patched.log). **Unpatched: exit 1, 72/78 clean, 14 flags, all in the exemption set:** 5 magnet press-fit contacts, the 4 J2 springs plus the spring part (1.20 mm wire at the 1.2 floor), and 4 calibration coupons (0.15–0.89 mm test features) (repocheck7_orig.log). CP3 had 28 unpatched flags. Exemptions: `magnet` added to the press-fit names; new WALL_EXEMPT_RE (`spring_ext`, `_owned`, `pulley`, `calibration_coupon`) skips only the thin-wall test; collisions and gaps are still checked for those parts. |
| Travel limits, one joint at a time | cad/fm_limits.py -> joint_travel.json | J1 ±150 (clear to ±175), J2 -80/+110, J3 ±110, J4 -70/+85, J5 -95/+70, J6 ±60 (docs/travel_limits.md). Re-run on the CP4 geometry with a fresh mesh cache (the CP3 run had partly used stale cached meshes). |
| Combined-pose scan | cad/fm_interference.py -> interference_poses.csv | CP4 re-run: 167 poses (14 named, 150 random inside the limits, 3 gripper). **142 clear; 25 collide**, and every one is a multi-joint pose: the wrist folding into the upper arm or base, or reaching below the plank top (stow, folded back, all joints at +limit / -limit, 5 random). Joint limits can't stop these, so the Python software/firmware must check a pose before moving (URDF + collision, or at least keep the gripper above the plank). |
| SolidWorks macro inputs (offline; SolidWorks itself is not available here) | cad/fm_sw_check.py -> solidworks_check.md | **PASS.** 144 placements, 150 mates, 10 reference axes, all parts present |
| URDF | yourdfpy load + forward kinematics | loads; 9 joints; TCP 454 mm out at J2 = 90° |
| Printer fit | cad/fm_print.py -> print/printer_fit.csv | all parts fit 256 mm beds; turret_base 249 mm is tight (no brim) |
| Bed-face chamfers | fm_build bed_chamfer log | applied; some lug/junction edges skipped where OCC couldn't chamfer (logged) |

## 2. Calculations
- **Motor torque**: docs/verification/stepper_current_recheck.md. The A4988 current convention was corrected: the earlier CP1/CP2 margins were 1.41x too optimistic. With the real CAD masses (mass_torque.md), at 1.2 A: J2 1.13 (CP4 shells +0.01 N m), J3 1.05, J4 1.11, J5 1.63 (target 1.5). **As built, the arm is rated about 0.8 lb at 454 mm, not 2 lb.** Option B gets 2 lb (Finn chooses).
- **Repeatability** (docs/calc/repeatability.csv, summary.json): with the AS5600 encoders closing the loop, about ±1.6 mm RSS and ±4.8 mm worst case at full reach (target ±5). Without encoders the worst case would be about 9.6 mm (CP5: output-pin clearance 0.10 mm, cycloid lost motion about +/-26 arcmin per stage as printed; CP4 was 11.4 mm at +/-32).
- **Power**: about 39 W typical, 63 W peak, on the 120 W brick.
- **Mass**: moving mass 3.44 kg; whole arm about 4.3 kg plus plank.

## 3. CP3 changes found by these checks (all applied)
- DFP pass (design-for-fdm-printing): cycL lugs, cycS insert radii, split J2-J5 cheeks/brackets (J4/J5 PETG), grip fits, insert depths, Mega standoffs, ribs, turret split, coupons, teardrops/chamfers, orientations, 0.3 mm jaw slide gap, J1 pulley windows.
- Gear meshes (CP4): J6 centre distance 50.45, rack pitch line 19.45, exact involute teeth and a standard basic rack: 0.31 mm normal backlash, contact ratio 1.32 / 1.40. Full gearbox verification (cycloids, belts, GT2 grooves, gears): GEARBOX_VERIFICATION.md.
- J3 ±10° clash with the new lugs fixed (forearm bridge raised). J6 ±35° clash fixed: J6 servo roof removed (2 ear screws instead), gripper servo +3 mm, **J6 servo gear 54T (J6 = servo x 54/46)**, carrier relief, cage walls reconnected (verify caught a 2-solid carrier).
- AP242: the first file was being written as AP214. Fixed.
- Repo-checker thin walls (all real, all fixed): spring_idler_bracket (foot in the M4 bolt path, 0.09 mm; feet moved sideways, 2 screws), turret_clamp_ring (0.20 sliver at a bolt hole), j3_encoder_bracket / forearm / turret_cheek_idle_J2 (0.30 lips at the AS5600 pockets), j2_spring_crank (0.5 mm webs between adjust holes; now one 45-57 mm slot, so option B's pin radius is 57 mm max, not 60), turret_base (0.5 roof over the encoder cavity; 1.3 roof + chip window), base_drum (blind fan-grille holes), blind insert floors 1.0 -> 1.3 mm (cheeks, flanges, upper arm), cycloid ring back lip removed (input 6802 now backed by the cheek), S-ring pin relief, pulley flange rims 1.25-1.3 mm. Purchased-part instances renamed (Pulley_GT2_20T_owned_*, Spring_ext_J2_*).

## 3a. CP4 (restyle + gearbox verification)
- Gearboxes: see GEARBOX_VERIFICATION.md. Every cycloid, belt, GT2 pulley and gear was checked against its exact curve and simulated. Fixes: exact GT2 grooves and belt centres; exact involutes; J6/rack backlash 0.41/0.39 -> 0.31; standard rack; cycloid clearances 0.20 -> 0.16; cycL Rr 2.25 / E 0.80 (lobe-tip radius 0.19 -> 1.06 mm); keyed input hex (one way only, 1.35 / 1.50 mm walls); the J6 carrier gear is now a full 46T ring (the servo pocket had removed 6 teeth).
- Restyle: dark grey parts with orange side shells (upper arm, forearm) and an orange band on the base, held by M3x8 self-tapping screws. The joint limits are kept: the J1 chip window is now round, the J2 crank slot is +/-50 deg, and the shells were trimmed so they clear the turret at J2 +115 and the upper arm at J3 +115.
- turret_base: the bed chamfer made an invalid solid after rotating back. It is now applied in the part frame.

## 3b. CP5 (stress, sag and motion check): see FEA_AND_DYNAMICS.md
- **FEA** (gmsh + scikit-fem, print-direction strength) on every load-carrying printed part: all pass static SF >= 2 at 2 lb x 1.2, motor-stall SF >= 1.5, and PLA/PETG creep. Fixed on the way: J2 spring crank (SF 0.52, 8 mm thick + 4 mm hex now: 2.58), turret_base (SF 0.15 neck; now LC1 3.13 / stall 1.77), wrist_frame (J5 stall 0.36, gusset: 1.72), spring idler bracket (creep), gripper pinion/jaw to PETG, cheek screws at J3/J4/J5.
- **Sag** at full reach (454 mm): about 4.6 mm at 2 lb, 3.5 mm at 0.8 lb, 2.7 mm empty (a fixed offset in that pose, not a repeatability error).
- **Dynamics** (MuJoCo, reflected inertia, friction, motor speed-torque at 1.2 A / 24 V): at the firmware speeds every joint has >= 2.4x torque margin at 0.8 lb dry (>= 1.76x at 2 lb). Firmware limits unchanged.
- **Gearboxes**: output-pin clearance 0.16 -> 0.10 mm (lost motion -34 %, about +/-25 arcmin). At the rated 0.8 lb x 1.2 the cycL lobe contact SF is 1.23; at full motor stall it is 0.75 (local surface dent in a crash, not a fracture; see GEARBOX_VERIFICATION.md sec 8).
- **Static check regressions found and fixed**: crank swing vs the turret collar, idler bracket vs the FM cap, 6807 seat cut by the thicker deck.
- **Repo checker (CI, push 0af3a13)**: one thin wall, turret_base 0.57 mm: the CP5 collar ran under the J2 idle-cheek feet, turning their M3 holes into blind holes with 0.6-0.8 mm skins (and the screws could not be fitted from below). Fixed in 847f0e2 (no collar in the 35-145 deg sector); thinnest turret_base wall now 1.30 mm.
- **Rerun on the final CP5 geometry (847f0e2)**: repo checker in CI passes on every STEP file (run 47571636082, 14.6 min, under the 30 min limit); travel limits unchanged (J1 +/-175 clear, J2 -87.5/+115, J3 +/-115, J4 -77.5/+92.5 clear vs the software limits); combined-pose scan 167 poses, 24 collide, all multi-joint folds, all refused by the keepout.
- **Keepout** (software/fmarm/keepout.py, host side): refuses every colliding pose in the 500-pose fit scan, the combo scan and a 500-pose hold-out; about 8-12 % of clear poses are refused too (conservative).

## 4. Not done (DFP items deferred) and open items
- C21 journal chamfer, I52 servo-horn interface, E34 0.5 mm mating chamfers, extra wrist/forearm supports.
- J2/J3 limit-switch mounts, the forearm 6 V buck mount, and cable clips are not modelled.
- The J4 range is smaller than planned (-70/+85).
- Purchased parts are simplified shapes; ASSUMED dims: MG996R ears and spline offset, GT2 20T hub, AS5600 board 23x23 mm.

## 5. Physical tests pending (in order)
1. Coupons in PLA and PETG: bearing seats, pins, hex, inserts, holes, magnet pocket, elephant foot.
2. 30T pulley + 122 mm belt fit by hand.
3. Each reducer turned by hand for smoothness and backlash before mounting a motor.
4. J1 friction with a luggage scale (sizing assumes 0.30 N·m).
5. Commissioning (docs/commissioning.md, electrical work), then a 30-minute hold at full reach with the payload while watching driver and motor temperatures.
6. Repeatability: 20 returns to one point, measured with a dial gauge or a pen mark.
