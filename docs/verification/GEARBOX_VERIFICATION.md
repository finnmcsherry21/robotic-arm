# FM-6 gearbox verification (CP5)

Every number below comes from `cad/fm_gearbox_check.py`, which reads the same B-rep the STEP files are written from, samples its edges (2-4 um spacing), compares them with the analytic curves, and runs rigid 2-D kinematic simulations. Raw results: `docs/verification/gearbox/gearbox_results.json`. Plots are in `docs/verification/gearbox/`. Re-run: `venv/bin/python cad/fm_gearbox_check.py && venv/bin/python cad/fm_gearbox_report.py` (full run 46 min on the build box).

Rigid means no part deflects and every printed surface is exactly at its CAD size. Section 5 adds print tolerance.

## 1. Summary

| item | check | result | status |
|---|---|---|---|
| cycL (J2/J3) profile | CAD disc vs analytic curve <= 0.010 mm | 1.5 um | PASS |
| cycL undercut | offset Rr + clearance < smallest convex radius of the pin-centre trochoid | 2.410 < 3.471 mm (margin 1.061) | PASS |
| cycL printable lobe tip | smallest convex radius of the final disc profile >= 1.0 mm (0.4 mm nozzle; no near-cusp) | 1.061 mm (lambda 0.743) | PASS |
| cycL interference | min gap over one output turn, every disc, lobes and output pins | lobes 0.1600 mm, pins 0.1000 mm | PASS |
| cycL ratio | simulated vs nominal 25:1 | 25.000000:1 | PASS |
| cycL 3-D clash | all moving pairs over one input turn (36 steps), min distance: printed pairs >= 0.15, disc to steel pin >= 0.10 | printed 0.160 mm, pins 0.100 mm | PASS |
| cycS (J4/J5) profile | CAD disc vs analytic curve <= 0.010 mm | 1.5 um | PASS |
| cycS undercut | offset Rr + clearance < smallest convex radius of the pin-centre trochoid | 2.160 < 3.185 mm (margin 1.025) | PASS |
| cycS printable lobe tip | smallest convex radius of the final disc profile >= 1.0 mm (0.4 mm nozzle; no near-cusp) | 1.025 mm (lambda 0.750) | PASS |
| cycS interference | min gap over one output turn, every disc, lobes and output pins | lobes 0.1600 mm, pins 0.1000 mm | PASS |
| cycS ratio | simulated vs nominal 25:1 | 25.000000:1 | PASS |
| cycS 3-D clash | all moving pairs over one input turn (36 steps), min distance: printed pairs >= 0.15, disc to steel pin >= 0.10 | printed 0.160 mm, pins 0.100 mm | PASS |
| cycL two-disc phasing | disc 2 = disc 1 half an input turn later (gap traces) | max difference 2.6e-14 mm | PASS |
| belts J1-J5 | owned loop, integer teeth, exact centre, >= 6 teeth in mesh | all owned, all integer, length error <= 5.7e-14 mm, min 6.54 teeth | PASS |
| GT2 groove | CAD through the GT2 reference points, OD = PD - 0.508, belt tooth fits | points 1.0 um, OD error 0.09 um, tooth fits all sizes | PASS |
| involute 38/46/54T | CAD flank vs exact involute | <= 2.1 um; no undercut (z >= 17.1) | PASS |
| J6 54:46 mesh | backlash 0.15-0.30 mm (normal), contact ratio > 1.2, no interference over +/-60 deg | normal 0.315 mm (circular 0.338), CR 1.32 (sim 1.46), min gap 0.1590 | PASS (backlash: see 4.2) |
| J6 carrier part | the 46T teeth on the real j6_carrier STEP (section at mid-face) vs the exact gear | 46 of 46 teeth complete, max deviation 0.0 um | PASS |
| gripper rack | same, over the full 5-45 mm jaw travel | normal 0.308 mm (along the rack 0.328), CR 1.40 (sim 1.57), min gap 0.1539 | PASS (backlash: see 4.2) |

## 2. Cycloidal reducers (J2, J3: size L, two discs; J4, J5: size S, one disc)

Profile: the standard equidistant (offset) cycloid, in the disc frame (t = 0..2 pi):

    psi = atan2(sin((1 - N) t), R / (E N) - cos((1 - N) t))
    x = R cos t - Rr' cos(t + psi) - E cos(N t)
    y = -R sin t + Rr' sin(t + psi) + E sin(N t),   Rr' = Rr + clearance

### 2.1 Parameters

| parameter | cycL (J2, J3) | cycS (J4, J5) |
|---|---|---|
| ring pin circle R (mm) | 28.0000 | 26.0000 |
| ring lobe radius Rr (mm) | 2.2500 | 2.0000 |
| eccentricity E (mm) | 0.8000 | 0.7500 |
| ring lobes N | 26 | 26 |
| disc lobes N - 1 | 25 | 25 |
| ratio (fixed ring) | 25 | 25 |
| equidistant clearance (mm) | 0.1600 | 0.1600 |
| disc offset Rr' (mm) | 2.4100 | 2.1600 |
| shortening coefficient lambda = E N / R | 0.7429 | 0.7500 |
| discs | 2 | 1 |
| disc thickness (mm) | 6.0000 | 6.0000 |
| output pins | 4 | 4 |
| output pin diameter (mm, steel) | 6.0000 | 6.0000 |
| output pin circle radius (mm) | 18.2000 | 17.6000 |
| disc hole diameter (mm) = 6 + 2E + 2 x pin clearance | 7.8000 | 7.7000 |
| min convex radius of the pin-centre trochoid (mm) | 3.4712 | 3.1847 |
| undercut margin (mm) | 1.0612 | 1.0247 |
| min convex / concave radius of the final profile (mm) | 1.061 / 2.511 | 1.025 / 2.248 |
| profile is a simple closed curve | True | True |
| disc 6802 seat (mm, measured on the B-rep) | 23.9500 | 23.9500 |

No undercut: the profile is the trochoid offset inward by Rr'; it would cusp where the trochoid's convex radius of curvature drops below Rr'. Both sizes keep a margin (table), lambda < 1 (curtate), and the offset curve is a simple closed loop.

Printable lobe tip: the margin is also the smallest convex radius left on the disc lobe tip. CP4 first had cycL at Rr 2.5, E 0.90 (lambda 0.836): a 0.19 mm tip radius, a near-cusp that a 0.4 mm nozzle can't print. The tip would round off by an uncontrolled amount and carry a high contact stress. cycL is now Rr 2.25, E 0.80 (lambda 0.743, like cycS at 0.750), with a 1.06 mm tip radius. Housing, R 28, N 26 / 25:1, bearings, output pins, pin circle and the 0.16 mm clearances are unchanged, and the disc pin holes shrink 8.12 -> 7.92 mm (thicker walls).

### 2.1a Lobe load and contact stress (estimate)

Blanche & Yang load share with no clearance: F(phi) = 4 T / (E N^2) sin(phi), split over the discs (cycL: 60 % on one disc). Hertz line contact over the 6 mm disc between the lobe (Rr) and the disc profile at the same point, PLA on PLA (E* = 2.0 GPa). The torque used is the motor's stall-limited output (fm_mass: J2 8.5 N m, J4 2.5 N m), so this is the worst case. With clearance fewer lobes share the load, so treat the absolute numbers as an estimate and the old/new comparison as the result.

| | cycL old (Rr 2.5, E 0.90) | cycL now (Rr 2.25, E 0.80) | cycS |
|---|---|---|---|
| peak lobe force (N) | 33.5 | 37.7 | 19.7 |
| peak contact stress (MPa) | 133 | 74 | 55 |
| lobe tip stress at 10 % of peak force (MPa) | 45 | 24 | 18 |

A smaller E raises the lobe force by 12.5 % (F is proportional to 1/E), but the flanks are much less sharply curved, so the peak contact stress drops 44 %. Motor sizing is unchanged: the ratio, efficiency assumption and output torque are the same. Even the new peak is near PLA's compressive strength at stall, and it falls with the square root of the torque (J2 at its 7.5 N m working load: about 70 MPa). Print the discs and the ring at 100 % infill, as the print plan says.

### 2.2 CAD disc vs the analytic curve

| size | CAD to curve, max | curve to CAD, max | limit |
|---|---|---|---|
| cycL | 1.39 um | 1.50 um | 10 um |
| cycS | 1.28 um | 1.50 um | 10 um |

The disc outline is 100 B-spline segments (one per quarter lobe), each through 25 exact points of the equation. Deviation plots: `gearbox/cycL_profile.png`, `gearbox/cycS_profile.png`.

![cycL profile](gearbox/cycL_profile.png)

### 2.3 Kinematic simulation (one full output revolution = 25 input turns)

Ring lobes are exact circles at the CAD positions; the disc is the sampled CAD outline; output pins are 6.000 mm circles on the flange pin circle; disc holes are circles fitted to the CAD. Disc centre at E at the input angle, disc rotation -input/25. Gaps every 0.5 deg of input (18,000 steps); backlash, contacts and pressure angle every 2 deg (4,500 steps). Lost motion: with the input held, the disc (or flange) is turned each way until first contact (root-found to 1e-10 rad).

| result | cycL disc 1 | cycL disc 2 | cycS disc |
|---|---|---|---|
| min disc-to-lobe gap (mm) | 0.1600 | 0.1600 | 0.1600 |
| max of the min gap over the cycle (mm) | 0.1600 | 0.1600 | 0.1600 |
| min pin-to-hole gap (mm) | 0.1000 | 0.1000 | 0.1000 |
| interference | False | False | False |
| simulated ratio | 25.000000 | 25.000000 | 25.000000 |
| transmission error, peak-peak (arcsec) | 8.6 | 8.6 | 6.2 |
| lost motion from the lobes (arcmin, mean / max) | 55.2 / 55.3 | 55.2 / 55.3 | 58.9 / 59.0 |
| lost motion from the output pins (arcmin, mean / max) | 41.7 / 50.6 | 41.7 / 50.6 | 43.1 / 52.2 |
| loaded lobes within 0.01 mm after take-up (min / mean) | 3 / 3.3 | 3 / 3.3 | 3 / 3.3 |
| loaded lobes within 0.05 mm (min / mean) | 7 / 7.4 | 7 / 7.4 | 7 / 7.5 |
| pressure angle of loaded lobes (deg, min / mean) | 39.2 / 45.4 | 39.2 / 45.4 | 38.7 / 44.9 |

Two-disc phasing (cycL): disc 2 sits at -E turned 180 deg (12.5 lobes). Its gap trace equals disc 1's half an input turn later to 2.6e-14 mm, so the discs are exactly opposed and the cam forces cancel. Output lost motion with both discs and the shared pins: 96.9 arcmin mean.

![cycL simulation](gearbox/cycL_sim.png)

![cycS simulation](gearbox/cycS_sim.png)

### 2.4 3-D clash check over one input turn

Journal and front piece turn with the input, discs translate and turn, flange and pins turn with the output (36 steps, OCC exact distance). Bearings are not in the list: they are the intended press or snug fits of 2.5.

| pair | cycL min (mm) | cycS min (mm) |
|---|---|---|
| disc1-disc2 | 0.5 | - |
| disc1-flange | 6.8 | 0.3 |
| disc1-front | 2.8819 | 3.7304 |
| disc1-journal | 3.6364 | 3.6864 |
| disc1-pins | 0.1 | 0.1 |
| disc1-ring | 0.16 | 0.16 |
| disc2-flange | 0.3 | - |
| disc2-front | 3.675 | - |
| disc2-journal | 2.9182 | - |
| disc2-pins | 0.1 | - |
| disc2-ring | 0.16 | - |
| front-ring | 7.6659 | 8.0849 |
| journal-flange | 7.5948 | 3.7869 |
| journal-ring | 3.7584 | 3.808 |
| pins-front | 6.9 | 7.1 |
| pins-journal | 6.9 | 6.35 |
| pins-ring | 1.5 | 1.3695 |

### 2.5 Bearing and pin fits vs the coupons and the DFP rules

| fit | CAD (mm) | part | ring turns vs load? | coupon steps | DFP | class |
|---|---|---|---|---|---|---|
| 6802 OD in ring (input) and in flange | 24.05 | ring, flange | no (stationary load) | 23.95, 24.05, 24.15, 24.25 | T17 snug + axial stop | snug 0.05 |
| 6802 OD in cycloid disc | 23.95 | disc | yes (outer ring vs rotating cam load) | 23.85, 23.95, 24.05 | T17 interference | press -0.05 |
| 6802 ID on input journal | 15.08 | journal | yes (belt pull fixed, journal turns) | 15.0, 15.05, 15.1, 15.15 | T17 interference | press +0.08 |
| 6802 ID on eccentric cam | 15.0 | journal / front | no (load turns with the cam) | 14.95, 15.0, 15.05 | T17 snug | line-to-line |
| 6802 ID on front journal (flange bearing) | 15.0 | front | yes, light | 15.0, 15.05, 15.1, 15.15 | T17 | line-to-line |
| 6 mm pin pressed in flange | 5.9 | flange | - | 5.8, 5.9, 6.0, 6.1, 6.2, 6.3 | T18/T19 | press -0.10 |
| 6 mm pin in disc hole | 7.8 | disc L | - | 7.7, 7.8, 7.9, 8.0 | T16 moving >= 0.3 dia | 0.10 radial over 2e (CP5) |
| 6 mm pin in disc hole | 7.7 | disc S | - | 7.7, 7.8, 7.9, 8.0 | T16 | 0.10 radial over 2e (CP5) |
| 6 mm steel axle in journal core | 5.9 | journal, front | - | 5.8, 5.9, 6.0 | T18 | press -0.10 |
| keyed front hex (journal into front) | 8.6 A/F in 9.0 A/F | journal / front | - | KEY socket + male on lobe disc | T16 | 0.2 per flat |
| disc lobes to ring lobes | 0.16 | disc / ring | - | 5-lobe ring sector + 4-lobe disc sector | no source (skill: bench test) | 0.16 equidistant |

Eccentric bearings: the cam load turns with the inner ring (stationary relative to it), so the cam is snug (15.00) and the disc grips the outer ring (23.95, DFP T17). The keyed front hex (8.6 A/F, one corner cut) fits one way only, which fixes eccentric 2 at 180 deg; its socket keeps a 1.40 mm wall to the -E eccentric surface.

## 3. GT2 belts

| joint | owned belt (mm) | teeth | pulleys | ratio | exact centre (mm) | wrap on 20T | teeth in mesh | tension slot | loop change over the slot (mm) | belt / pulley width |
|---|---|---|---|---|---|---|---|---|---|---|
| J1 | 280 | 140 | 20T / 120T | 6.00 | 61.5722 | 117.7 deg | 6.54 | +/-2 mm | -3.40 / +3.44 | 6 / 7.0 |
| J2 | 300 | 150 | 20T / 100T | 5.00 | 86.2110 | 145.6 deg | 8.09 | +/-2 mm | -3.82 / +3.83 | 6 / 7.0 |
| J3 | 200 | 100 | 20T / 60T | 3.00 | 58.6115 | 154.9 deg | 8.61 | +/-2 mm | -3.90 / +3.91 | 6 / 7.0 |
| J4 | 158 | 79 | 20T / 40T | 2.00 | 48.5823 | 164.9 deg | 9.16 | +/-2 mm | -3.96 / +3.97 | 6 / 7.0 |
| J5 | 122 | 61 | 20T / 30T | 1.50 | 35.8586 | 169.8 deg | 9.43 | +/-2 mm | -3.98 / +3.99 | 6 / 7.0 |

Centre distance is solved from the exact open-belt length L = 2C cos(b) + pi (D + d) / 2 + b (D - d), sin(b) = (D - d) / 2C (CP4: was the closed-form approximation, 0.23 mm long on J1). The motor brackets sit at the exact value with +/-2 mm slots, so every loop can be fitted slack and tensioned. Gates' rule is >= 6 teeth in mesh on the small sprocket (DFP T24): J1 is the tightest.

### 3.1 Printed pulley tooth profile vs the GT2 reference

| teeth | PD (mm) | OD (mm) | OD formula error | groove width at OD | groove depth | CAD through the reference points | CAD vs the reference polygon chords | belt-tooth clearance (r 0.555 tip, 0.75 high) | tooth land at OD |
|---|---|---|---|---|---|---|---|---|---|
| 30 | 19.099 | 18.591 | 0.08 um | 1.494 | 0.795 | 1.0 um | 11.9 um | 18 um | 0.452 |
| 40 | 25.465 | 24.957 | 0.09 um | 1.494 | 0.787 | 1.0 um | 11.9 um | 15 um | 0.466 |
| 60 | 38.197 | 37.689 | 0.06 um | 1.494 | 0.779 | 1.0 um | 11.9 um | 12 um | 0.479 |
| 100 | 63.662 | 63.154 | 0.07 um | 1.494 | 0.773 | 1.0 um | 11.9 um | 10 um | 0.490 |
| 120 | 76.394 | 75.886 | 0.09 um | 1.494 | 0.772 | 1.0 um | 11.9 um | 10 um | 0.492 |

Reference: the GT2 2 mm groove polygon from the droftarts Parametric Pulley (built from Gates PowerGrip GT2 data), pitch 2 mm, pitch-line differential 0.254 mm. The CAD groove is one B-spline through those 21 points (within 1 um of every point); between points it rounds the polygon's chords by up to 12 um. The motor pulleys are Finn's owned metal 20T. No source gives measured accuracy for printed GT2 teeth (DFP skill), so try the 122 mm belt on the 30T pulley first (print plan) and use `gt2_prism(..., extra_w)` to widen the grooves if the belt rides up.

## 4. J6 spur pair and gripper rack

### 4.1 Geometry

| gear | z | module | pitch d | tip d | root d | base d | CAD vs involute | undercut |
|---|---|---|---|---|---|---|---|---|
| gripper pinion | 38 | 1 | 38.00 | 40.00 | 35.50 | 35.708 | 2.0 um | no (z min 17.1) |
| J6 carrier | 46 | 1 | 46.00 | 48.00 | 43.50 | 43.226 | 2.0 um | no (z min 17.1) |
| J6 servo | 54 | 1 | 54.00 | 56.00 | 51.50 | 50.743 | 2.1 um | no (z min 17.1) |

Rack: flank angle 20.00 deg, tooth thickness on the pitch line 1.5708 mm (pi/2 = 1.5708), addendum 1.00, dedendum 1.25, CAD vs the basic rack 10.0 um.

### 4.2 Meshes

| result | J6 46T / 54T | gripper 38T / rack |
|---|---|---|
| centre distance / pitch line (mm) | 50.45 (nominal 50.00, +0.45) | 19.45 (nominal 19.00, +0.45) |
| operating pressure angle | 21.36 deg | 20.00 deg |
| backlash, analytic: normal / circular (mm) | 0.318 / 0.341 | 0.308 / 0.328 |
| backlash, simulated: circular min / max (mm) | 0.338 / 0.338 | 0.328 / 0.328 |
| min flank gap with the teeth centred (mm) | 0.1590 | 0.1539 |
| contact ratio, analytic | 1.322 | 1.396 |
| tooth pairs in contact after take-up (sim, 1 um): min / max / mean | 1 / 2 / 1.46 | 1 / 2 / 1.57 |
| start of active profile vs start of involute (mm) | 22.58 > 21.75; 26.59 > 25.75 | 18.51 > 17.85 |
| tip-to-root clearance (mm) | 0.70 / 0.70 | 0.70 / 0.70 |
| simulated range / steps | J6 -60..+60 deg / 4801 | jaw 5..45 mm / 4001 |
| interference | False | False |

Contact ratio: the analytic value (length of the path of contact over the base pitch) is the design figure. The simulated count is an upper bound: after the backlash is closed it counts every tooth pair within 1 um, and a tooth tip that has just left the line of action separates only quadratically, so it stays within 1 um a little longer. Both meshes alternate between 1 and 2 pairs (with CR 1.32 two pairs share the load about a third of the time), which is normal for spur gears with CR below 2.


Why 0.31 and not <= 0.30: the repo's STEP checker requires a gap of at least 0.15 mm between any two parts in the assembly. Meshing teeth have two flanks, so 2 x 0.15 = 0.30 mm normal backlash is the floor the checker allows in CAD. 0.31 is that floor plus a small allowance for spline and centre-distance rounding (0.156 per flank).

Backlash detail: the brief asks for 0.15-0.30 mm. With the teeth centred, the per-flank gap rule forces >= 0.30 mm normal backlash in CAD. Both meshes now sit at 0.31 mm normal (0.156 per flank), the smallest value that passes the checker, inside DFP T23's 0.3 mm starting point. Printed teeth come out slightly fat (outer surfaces grow, DFP T5), so the as-printed backlash will be lower than the CAD value, typically 0.15-0.25 mm normal. The J6 servo's own gear train and deadband (about 0.45 deg) dominate J6 lost motion anyway.

![gear meshes](gearbox/gears_sim.png)

## 5. Lost motion with print tolerance

Lost motion is linear in the clearances (simulation sweep below; lobes and pins are independent and add). Printed surfaces move about 0.02-0.05 mm each (outer surfaces grow, holes shrink, DFP T5/T7), which closes the modelled clearances. Effective clearance 0.16 is the CAD value; 0.08 is typical after printing; 0.04 is a tight print (check the coupon spins freely).

| effective clearance (mm) | cycL lobes (arcmin, mean) | cycL pins | cycS lobes | cycS pins |
|---|---|---|---|---|
| 0.04 | 13.8 | 16.9 | 14.7 | 17.4 |
| 0.08 | 27.6 | 33.5 | 29.4 | 34.6 |
| 0.12 | 41.4 | 50.0 | 44.1 | 51.6 |
| 0.16 | 55.2 | 66.3 | 58.9 | 68.5 |
| 0.20 | 69.1 | 82.5 | 73.7 | 85.2 |

Bearing play (6802, normal internal clearance 3-18 um at 15 mm bore) adds under 2 arcmin. These are rigid-body numbers: under load PLA deflection spreads the load over 6-7 lobes (table 2.3) and also adds wind-up. The AS5600 encoders read the joint outputs, so this lost motion sits inside the position loop: it costs stiffness and settling, not the closed-loop repeatability figure. The CP1-CP3 sizing assumed +/-20 arcmin per stage for the open-loop estimate; CP4 used +/-32. CP5 (output-pin clearance 0.16 -> 0.10) uses +/-26: lobes at the 0.08 mm row plus pins at about 0.05 mm (the 0.10 CAD gap less the usual hole shrink), worst of L (+/-24.3) and S (+/-25.6). That lowers the open-loop worst case from 11.4 to 9.6 mm. The closed-loop figures are unchanged.

## 6. Gearbox fit coupon and what to check before the reducers

Two new parts, printed with the main coupons in PLA (STRONG profile; the disc sector at 100 % infill like the discs):

- `calibration_coupon_gearbox`: disc grip seats 23.85 / 23.95 / 24.05 in 6 mm rings (press a 6802 in by the outer ring: 23.95 should need a vise and spin smoothly), disc output-pin holes 7.70 / 7.80 / 7.90 / 8.00 for the 6 mm pins (CP5 nominal cycS 7.70, cycL 7.80; 7.80 / 7.90 are the looser CP4 fits), eccentric cam pegs 14.95 / 15.00 / 15.05 for the 6802 bore, the keyed front-hex socket on a -E cam, and a 5-lobe sector of the cycL ring with the exact CAD lobes.
- `calibration_coupon_lobe_disc`: a 4-lobe sector of the cycL disc (exact CAD profile) carrying the male keyed hex. Set it in the ring sector at the lobe phase: a 0.15 mm feeler should pass at the closest lobe and 0.20 should not.

If the coupon says the printer closes more than about 0.12 mm of clearance, raise `CYC_CLR` / `CYC_PIN_CLR` in `cad/fm_params.py` by the difference and rebuild; if less, the reducer will have more lost motion than the 0.08 mm row of section 5 and the parameters can come down to 0.15 (the checker floor).

## 7. Fixes made in CP4

- Front hex of the input journal: 10 mm A/F left a 0.6 mm wall (1.0 at the next corner) in the -E eccentric of the cycL front piece and fitted 6 ways (5 wrong). Now 8.6 A/F keyed (one corner cut): 1.50 mm wall to the -E eccentric at cycL E 0.80, one way only. The key flat sits at r 4.30, leaving 1.35 mm to the 5.9 mm axle bore (r 4.10 gave 1.15, which the repo checker flagged); the socket key is at r 4.50.
- J6 carrier gear: the gripper-servo pocket started at z 3.0, left over from before the CP3 servo raise, and cut 4 mm into the 46T gear. Teeth from 246 to 295 deg were missing and the tooth at 297 deg was sliced to a 1.15 mm wall, and that tooth carries the mesh at J6 +60. The pocket now starts above the gear (z 7.5): a full 46T ring with a 1.65 mm minimum wall.
- cycL lobe tip: Rr 2.5 / E 0.90 (lambda 0.836) left a 0.19 mm convex radius, a near-cusp. Now Rr 2.25 / E 0.80 (lambda 0.743): 1.06 mm tip radius, peak contact stress -44 %, disc pin holes 8.12 -> 7.92.
- Cycloid disc outline: 10 -> 25 exact points per quarter-lobe spline (CAD error 7.7 -> 2.7 um).
- Cycloid clearances 0.20 -> 0.16 mm (lobes and output pins): lost motion -20 %, still above the 0.15 mm repo gap.
- GT2 printed pulleys: groove was a 1.11 mm semicircle sampled at 8 points per tooth; now the GT2 reference groove (1.494 wide, 0.764 deep) with exact OD arcs.
- Belt centre distances: closed-form approximation -> exact solution (J1 -0.231 mm, J2 -0.029 mm).
- Spur gears: 4 points per flank through one spline from root to tip -> exact involute edges (2 um), radial lines, tip and root arcs.
- J6 centre distance 50.60 -> 50.45 and rack pitch line 19.60 -> 19.45: normal backlash 0.41 / 0.39 -> 0.31 mm, contact ratio 1.27 / 1.25 -> 1.32 / 1.40.
- Rack: teeth were 0.09 mm thin and 0.05 mm off-centre (asymmetric gaps 0.155 / 0.24). Now a standard basic rack with gaps on y = k pi, so both flanks have the same 0.154 mm gap.
- New gearbox coupon parts (section 6).

## 8. CP5: loads, friction and the optimisation round

Numbers from `cad/fm_gearbox_opt.py` (analytic profile, elastic lobe and pin load share with the real clearances, Hertz line contact, sliding friction) via `cad/fm_cp5_analytic.py` -> `docs/verification/fea/analytic.json`. PLA contact allowable p0 = 84 MPa and the friction coefficients are ASSUMED (see the json). Full write-up: FEA_AND_DYNAMICS.md.

| reducer | load case | output torque (N m) | lobe contact SF | pin contact SF | pin bending SF | efficiency greased / dry | wind-up (arcmin) |
|---|---|---|---|---|---|---|---|
| cycL (J2) | 2 lb x 1.2 at 454 mm | 8.45 | 1.05 | 1.35 | 3.18 | 0.78 / 0.61 | 13.1 |
| cycL (J2) | motor stall at 1.2 A | 17.86 | 0.75 | 0.97 | 1.62 | 0.79 / 0.61 | 23.2 |
| cycS (J4) | 2 lb x 1.2 at 454 mm | 2.57 | 1.26 | 1.90 | 8.27 | 0.77 / 0.61 | 7.1 |
| cycS (J4) | motor stall at 1.2 A | 5.23 | 0.95 | 1.34 | 4.09 | 0.78 / 0.62 | 12.3 |

At the rated 0.8 lb (x 1.2): cycL lobe contact SF 1.23, pins 1.64; cycS lobes 1.51, pins 2.43 (cad/tools/cp5_rated.py).

What changed in CP5 and why:

- Output-pin clearance 0.16 -> 0.10 mm radial (disc holes L 7.92 -> 7.80, S 7.82 -> 7.70). The pins are steel, so the printed-part 0.15 mm gap rule does not apply, and the pins were the larger half of the lost motion. Lost motion as printed: L +/-36.7 -> +/-24.3 arcmin, S +/-38.4 -> +/-25.6 (-34 %). No cost, no new parts. The coupon steps moved to 7.70-8.00 so the fit can be picked after printing.
- Kept: the cycloid profiles (L Rr 2.25 / E 0.80, S Rr 2.0 / E 0.75), the 0.16 mm lobe clearance, the ring OD and disc thickness. A sweep over Rr, E, R and disc thickness (cad/tools/cp5_sweep_t2.py, cp5_sweep_t3.py) found no same-size change that is better on every count: profiles with more contact strength (+8-12 %) cost +15-25 % lobe lost motion and 1-2 points of efficiency. Getting the cycL stall case to SF >= 1 needs R 30 and 8 mm discs, which need 6 x 35 pins (a purchase) and a 4 mm larger housing.
- Rejected: rolling ring pins (26 steel rollers per ring, 104 in all: not owned, a purchase, and steel-on-PLA contact raises the Hertz stress by about 1.4x); output-pin sleeves (no 6 mm ID sleeves owned; a printed sleeve would be a 1 mm wall and only cuts pin sliding by about 25 %).
- Friction: dry efficiency is about 0.61 per reducer, greased about 0.78 (lobe sliding is the biggest loss, then the output pins). The torque margins use the dry numbers; a thin coat of PTFE or lithium grease, or plain petroleum jelly (safe on PLA and PETG), on the lobes and pins is recommended but not required.
- Stall: at the full 1.2 A stall torque the cycL lobe contact is over the assumed allowable (SF 0.75, a local surface dent, not a fracture: bending and pin SF stay above 1.6). The firmware's following-error trip (3 deg on J2/J3) stops the move as soon as the motor slips, but the drivers keep holding, so the jam force stays until the obstacle is cleared (or DISABLE / the E-stop). In normal use the joints see at most the gravity + acceleration torque (rated case above); the stall case only happens in a crash.
