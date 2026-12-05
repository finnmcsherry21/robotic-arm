# FM-6 print guide

**Printers:** Bambu P2S (main) and A1 (also fine). Both have a 256 x 256 x 256 mm bed, and every part below fits on either one.
**Start from** Bambu's "0.20mm Standard" process for your printer, then import the matching FM preset from print/bambu/ (File > Import > Import Configs).
The presets only change walls, infill, top/bottom layers and seam. They also set hole and elephant-foot compensation to 0, because the CAD already carries the fits and the bed-face chamfers.

## Before anything else
1. **Dry the PETG** (about 65 °C for 4-6 h in a filament dryer or the oven's lowest setting with the door ajar). Wet PETG strings and gives undersized holes.
2. **Print the calibration coupons** (FM_calibration_coupon and FM_calibration_coupon_6807), one set in PLA and one in PETG, STRONG profile. Then check:
   - which 6802 / 608 / 6807 seat holds a bearing by hand-press without rocking (the CAD uses 24.05 for a snug 6802 and 23.95 for the grip seats);
   - which pin hole (5.8-6.3) a 6 mm pin pushes into with a vice; which hex socket (+0.05 / +0.10 / +0.15) the printed hex peg slides into with no wobble (this sets the motor-pulley-to-journal hex);
   - insert holes: press an M3 insert into each, using **225 °C for PLA and 245 °C for PETG** on the soldering iron. The CAD uses 4.0 mm.
   - teardrop vs round vs flat-top holes in the 14 mm wall: the horizontal holes in the arm use teardrops.
   - elephant-foot gauge: the first layer should not flare more than 0.2 mm.
   If a different size wins, tell me which, and I change one number in cad/fm_params.py and regenerate every STEP.
3. **Print FM_pulley_30T_J5 first** and loop the 122 mm belt over it and a 20T pulley by hand. If the belt feels tight or loose, the pulley tooth size needs tuning before the big pulleys are printed.

## Parts
| Part | Qty | Material | Profile | Orientation (from the STEP) | Support | Size on bed (mm) | Notes |
|---|---|---|---|---|---|---|---|
| FM_J2_cheek_drive | 1 | PLA | STRONG | as-is | none | 156.2 x 87.6 x 8.0 | flat plate, every hole vertical |
| FM_J2_motor_bracket | 1 | PLA | STRONG | as-is | none | 51.2 x 50.3 x 23.4 | motor plate down; inserts in the wall tops |
| FM_J3_cheek_drive | 1 | PLA | STRONG | as-is | none | 88.0 x 128.6 x 8.0 | flat plate |
| FM_J3_motor_bracket | 1 | PLA | STRONG | as-is | none | 50.3 x 51.2 x 23.4 | motor plate down |
| FM_J4_cheek_drive | 1 | PLA | STRONG | as-is | none | 70.0 x 109.6 x 8.0 | flat plate |
| FM_J4_motor_bracket | 1 | PETG | STRONG | as-is | none | 50.3 x 51.2 x 23.4 | PETG: motor heat; motor plate down |
| FM_J5_cheek_drive | 1 | PLA | STRONG | as-is | none | 97.9 x 68.5 x 8.0 | flat plate |
| FM_J5_motor_bracket | 1 | PETG | STRONG | as-is | none | 51.2 x 50.3 x 23.4 | PETG: motor heat; motor plate down |
| FM_base_drum | 1 | PETG | STRONG | flip | build plate only | 203.2 x 200.0 x 74.8 | deck down; supports under the 6 floor lugs; brim ears if it lifts |
| FM_base_floor | 1 | PETG | STRONG | as-is | none | 200.0 x 200.0 x 17.0 | flat; insert holes open underneath |
| FM_calibration_coupon | 2 | PLA/PETG | STRONG | as-is | none | 206.0 x 137.0 x 16.0 | print one in PLA AND one in PETG before anything else; snap off the peg and the gauge |
| FM_calibration_coupon_6807 | 2 | PLA/PETG | STRONG | as-is | none | 224.5 x 107.6 x 10.0 | print with the main coupon, PLA and PETG |
| FM_calibration_coupon_gearbox | 1 | PLA | STRONG | as-is | none | 112.0 x 92.0 x 8.0 | print with the main coupon; check disc seat, pin holes, cam pegs, keyed hex and the 0.2 mm lobe gap (GEARBOX_VERIFICATION.md section 6) |
| FM_calibration_coupon_lobe_disc | 1 | PLA | STRONG | as-is | none | 24.5 x 14.1 x 10.0 | print with the gearbox coupon (100 % infill like the disc); fit into the ring sector |
| FM_control_box_base | 1 | PETG | STRONG | as-is | none | 160.0 x 110.0 x 55.0 | open side up; jack holes are flat-top teardrops |
| FM_control_box_lid | 1 | PETG | STD | as-is | none | 160.0 x 110.0 x 4.0 | FM up |
| FM_cycL_disc | 4 | PLA | SOLID | as-is | none | 52.6 x 52.7 x 6.0 | flat, 100 %: the bearing seat is a grip fit on a thin ring |
| FM_cycL_flange | 2 | PLA | STRONG | flip | none | 70.0 x 70.0 x 8.0 | outer face (z = 8) down so the bore never hangs over the seat |
| FM_cycL_input_front | 2 | PLA | SOLID | as-is | none | 15.8 x 15.0 x 11.6 |  |
| FM_cycL_input_journal | 2 | PLA | SOLID | as-is | none | 15.8 x 15.1 x 32.8 | stands on the rear hex |
| FM_cycL_ring | 2 | PLA | STRONG | as-is | none | 84.0 x 84.0 x 27.0 | back face down; lobes print upright |
| FM_cycS_disc | 2 | PLA | SOLID | as-is | none | 49.0 x 49.1 x 6.0 | flat, 100 %: grip seat on thin ligaments |
| FM_cycS_flange | 2 | PLA | STRONG | flip | none | 48.0 x 48.0 x 8.0 | outer face (z = 8) down |
| FM_cycS_input_front | 2 | PLA | SOLID | as-is | none | 15.0 x 15.0 x 5.1 |  |
| FM_cycS_input_journal | 2 | PLA | SOLID | as-is | none | 15.8 x 15.1 x 32.8 | stands on the rear hex |
| FM_cycS_ring | 2 | PLA | STRONG | as-is | none | 66.0 x 66.0 x 20.5 | back face down |
| FM_drum_band | 1 | PLA | STD | as-is | none | 205.2 x 205.2 x 10.0 | orange accent band; slides over the drum top, VHB tape |
| FM_fm_cap_20 | 1 | PLA | STD | as-is | none | 35.0 x 35.0 x 3.0 | FM up |
| FM_fm_cap_30 | 2 | PLA | STD | as-is | none | 60.0 x 60.0 x 3.0 | print 2; FM up (optional colour change at the letters) |
| FM_forearm | 1 | PLA | STRONG | x+90 | build plate only | 68.0 x 169.0 x 128.2 | on its side (hub axes vertical); tree support under the hub (stands on the J4 bridge) |
| FM_gripper_jaw | 2 | PETG | SOLID | as-is | none | 35.4 x 64.6 x 37.8 | print 2; rack down, teeth in XY. CP5: PETG for rack tooth strength (Lewis SF 1.8 in PLA) |
| FM_gripper_pad | 2 | PETG | SOLID | x+90 | none | 20.0 x 30.0 x 3.0 | print 2; ribbed face up |
| FM_gripper_pinion | 1 | PETG | GEAR | flip | none | 40.0 x 39.9 x 9.8 | gear face down. CP5: PETG (Lewis SF 1.5 in PLA, 2.1 in PETG) |
| FM_j1_pulley_120T | 1 | PLA | PULLEY | flip | none | 85.2 x 78.4 x 15.0 | flat flange down, cone flange and limit-cam tab on top |
| FM_j2_spring_crank | 1 | PLA | SOLID | x-90 | none | 28.0 x 76.6 x 8.0 | hex face down |
| FM_j3_encoder_bracket | 1 | PLA | STD | x+90 | none | 30.0 x 43.5 x 7.4 | board plate down |
| FM_j6_carrier | 1 | PLA | STRONG | flip | build plate only | 56.0 x 120.0 x 71.9 | rails down: gear and journal on top, teeth in XY |
| FM_j6_gear_servo | 1 | PLA | GEAR | as-is | none | 56.0 x 55.9 x 9.6 | seam off the teeth |
| FM_plank_foot | 4 | PETG | STRONG | as-is | none | 24.0 x 24.0 x 12.0 | print 4; nut trap down |
| FM_pulley_100T_J2 | 1 | PLA | PULLEY | as-is | none | 65.7 x 65.7 x 9.3 | flat flange down, cone flange up; paint the seam onto a flange |
| FM_pulley_30T_J5 | 1 | PLA | PULLEY | as-is | none | 21.1 x 21.1 x 9.3 | PRINT THIS FIRST and try the 122 mm belt on it by hand |
| FM_pulley_40T_J4 | 1 | PLA | PULLEY | as-is | none | 27.5 x 27.5 x 9.3 | flat flange down, cone flange up; seam on a flange |
| FM_pulley_60T_J3 | 1 | PLA | PULLEY | as-is | none | 40.2 x 40.2 x 9.3 | flat flange down, cone flange up; seam on a flange |
| FM_shell_forearm | 2 | PLA | STD | y-90 | none | 32.0 x 38.0 x 3.0 | orange; print 2, outer face up; VHB tape |
| FM_shell_upper_arm | 2 | PLA | STD | y-90 | none | 73.0 x 38.0 x 3.8 | orange; print 2, outer face up so the FM and chamfer stay clean; VHB tape |
| FM_spring_anchor | 1 | PLA | STRONG | as-is | none | 12.0 x 28.0 x 23.3 |  |
| FM_spring_idler | 2 | PETG | SOLID | as-is | none | 10.0 x 10.0 x 3.6 |  |
| FM_spring_idler_bracket | 1 | PLA | SOLID | x+90 | none | 42.0 x 13.8 x 8.0 | CP5 FEA: solid (100% infill) for the steady cable load on the M4 hole |
| FM_spring_idler_bracket_low | 1 | PLA | STD | x+90 | build plate only | 12.0 x 22.8 x 14.2 |  |
| FM_spring_yoke | 1 | PLA | SOLID | y+90 | none | 21.5 x 24.0 x 6.0 |  |
| FM_test_caddy_2lb | 1 | PETG | STD | as-is | build plate only | 90.0 x 90.0 x 150.0 | support under the lid bar and handle |
| FM_turret_base | 1 | PLA | STRONG | flip | none | 249.0 x 123.5 x 29.3 | deck top face down, hub grows up, 6807 seat opens upward |
| FM_turret_bearing_spacer | 1 | PLA | STRONG | as-is | none | 46.5 x 46.5 x 8.6 |  |
| FM_turret_boss_ring | 1 | PLA | STRONG | flip | none | 58.4 x 49.0 x 4.8 | top face down; magnet pocket opens up |
| FM_turret_cheek_idle_J2 | 1 | PLA | STRONG | x+90 | build plate only | 60.0 x 73.8 x 23.8 | plate down; support under the encoder plate |
| FM_turret_clamp_ring | 1 | PLA | STD | as-is | none | 38.1 x 39.0 x 2.8 |  |
| FM_turret_post | 1 | PLA | STRONG | as-is | none | 70.0 x 70.0 x 39.8 | flange down |
| FM_upper_arm | 1 | PLA | STRONG | x+90 | build plate only | 68.0 x 239.0 x 79.7 | on its side, idle side down: hub axes vertical; ~5 mm of support under the J2 hub only |
| FM_wrist_frame | 1 | PLA | STRONG | x-90 | build plate only | 97.4 x 105.1 x 99.8 | J4 axis vertical; J5 seat is a flat-top teardrop |
| FM_wrist_yaw_body | 1 | PLA | STRONG | as-is | build plate only | 88.1 x 65.0 x 101.8 | J6 seat vertical; J5 hub holes are teardrops; support under the servo roof |

Orientation key: "as-is" = as modelled; "flip" = upside down (180° about X); "x+90" etc. = rotated about that axis. The STLs in print/stl/ are already rotated and sitting on the bed, so just load them.

## Exceptions: parts that need extra care
- **Supports are needed only on**: base_drum (under the 6 floor lugs), upper_arm (~5 mm under the J2 hub), forearm (tree support under the hub), wrist_frame and wrist_yaw_body (small areas), turret_cheek_idle_J2 (encoder plate), spring_idler_bracket_low and the test caddy. Use "build plate only" so no support grows inside a bearing seat.
- **Pulleys and gears**: seam set to "back". In Bambu Studio, use the seam painting tool to put it on a flange, not on the teeth. 3 walls, so each tooth is solid perimeter.
- **Grip-fit seats** (cycloid discs, J1 post, input journals): SOLID profile. Don't change the infill; the thin ring around the bearing needs to be solid.
- **Motor brackets for J4 and J5 are PETG** because the motors run warm. The J2/J3 brackets are PLA at 1.2 A. If you raise J2/J3 above 1.3 A, print those in PETG too.
- **CP5 material swaps (from the stress analysis, docs/verification/FEA_AND_DYNAMICS.md)**: the gripper pinion and both gripper jaws are now **PETG** (their teeth had a safety factor of 1.5-1.8 in PLA, 2.2-2.6 in PETG). The J2 spring crank stays PLA but must be SOLID (100 % infill): it carries the spring pull all the time. Print the gearbox coupon again if you printed it before CP5: the disc pin holes are now 7.70-8.00 mm.
- **Inserts**: every part with heat-set inserts has at least 4 walls, so the insert melts into solid plastic.
- **Bridges**: the horizontal 608 seat and the jack/GX16 holes are flat-topped teardrops. A short bridge over them is normal; clean any droop with a 6 mm drill or a round file.
- **A1 notes**: the A1's bed-slinger motion can shake tall, thin prints. Print upper_arm, forearm and base_drum slower (Bambu "Silent" speed mode) and add brim ears if a corner lifts. Everything else prints the same.
- **PETG**: textured PEI plate, or glue stick on smooth PEI, so it releases cleanly.
