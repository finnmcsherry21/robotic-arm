# FM-6 assembly order

Tools: hex keys (2.5 / 3 mm), soldering iron with an insert tip (225 °C for PLA, 245 °C for PETG), a vice or a clamp for pressing bearings and pins, a borrowed drill (4.5 mm bit for the plank), a luggage scale for the checks.
Every printed part is named FM_<part> in step/parts/ and print/stl/. Screw lengths and insert sizes are in bom/BOM.md ("fasteners").
The order works from the bottom up. Each joint is finished and turned by hand before the next link goes on.

## 0. Prep
1. Print FM_calibration_coupon_inline first and check it (print/PRINT_GUIDE.md). Fix any fit numbers before printing the arm.
2. Fit all heat-set inserts first, while each part is flat on the bench. Push straight down and stop flush.

## 1. Base (link "base")
1. Plank: drill four 4.5 mm holes for the feet (FM_plank_foot, M4x35 + nut) and six for the base (M4x30). The hole pattern is in step/parts/FM_base_floor.step.
2. FM_base_floor: M3x8 inserts in the Mega standoffs and floor lugs, M4x10 inserts. Bolt it to the plank.
3. Mount the J1 motor (17HS16) with its 20T pulley, the two J1 limit switches and the base AS5600 board.
4. FM_turret_post into FM_base_drum (4x M4x14), then the drum onto the floor lugs (6x M3x12). The GX16 socket goes in the drum's flat-top hole.

## 2. Turret (J1, link1)
1. Press both 6807 bearings onto the post (grip fit 35.08) with FM_turret_bearing_spacer between them. FM_turret_clamp_ring (3x M3x8) holds them.
2. FM_turret_base (6807 seat) drops over the bearings. FM_j1_pulley_120T bolts under the hub (6x M3x16 into the M3x8 hub inserts).
3. Loop the 280 mm belt. Slide the J1 motor in its slots until the belt deflects about 3-4 mm under a firm finger press, then tighten.
4. FM_turret_boss_ring (3x M3x8 into deck M3x4 inserts) carries the J1 magnet over the base AS5600 through the deck hole.

## 3. Inline gearbox (same for J2-J5, build four)
1. Press 8 steel 3x25 pins into FM_ic_flange (PETG) with a vice; they stand 1 mm proud on top.
2. Press a 6700ZZ into each of the 4 FM_ic_disc. Press FM_ic_cam (PETG) onto the motor's D shaft, flat to flat, down to the stop.
3. Slide the discs over the cam lobes: discs 1 and 4 one way, discs 2 and 3 turned 45 deg (the lobes then mesh with no clash). Grease the lobes, pin holes and the flange bore (PTFE or lithium grease, or petroleum jelly). Grease is the design case: about 0.66 efficiency vs 0.53 dry.
4. FM_ic_housing over the discs, foot on the motor face; the drive cheek plate goes over the foot, then the motor screws (2x M3x16 diagonal, all 4 if you have spares).
5. Drop the flange in so the pins enter the disc holes. Turn the motor shaft by hand: 20 turns = one output turn, smooth with no tight spot. If it binds, print the coupon sector again before blaming the gearbox.
6. Optional: ic_disc_snug (0.10 clearance) cuts the play from about ±71 to ±50 arcmin; use it only if the coupon sector turns freely.

## 4. Shoulder (J2) and spring
1. J2 actuator (17HS16) on FM_J2_cheek_drive, then onto the deck: 3x M3x16 up through the deck into the cheek's M3x10 inserts. FM_turret_cheek_idle_J2 with the J2 AS5600: 2x M3x16.
2. Spring: FM_spring_anchor (2x M3x18), both idler brackets, 6 springs on FM_spring_yoke (3 rows). Hook up after the upper arm is on.
3. FM_act_cover_17HS16 over the motor: 2x M3x12 into the M3x6 inserts in the cheek ears. Lead out through the cover notch.

## 5. Upper arm (link2) and elbow (J3)
1. FM_upper_arm onto the J2 flange (6x M3x20 into the flange inserts) and the idle-side 6802. Fit FM_j2_spring_crank (printed SOLID), cable pin in the 53 mm hole.
2. J3 actuator (17HS16) on FM_J3_cheek_drive; 4x M3x18 through the cheek into the upper-arm bridge inserts. Cover on.
3. FM_j3_encoder_bracket (2x M3x12) with the J3 AS5600. Run W4/M3 through the beam channels (docs/HARNESS_ROUTING.md).

## 6. Forearm (link3), wrist, gripper
1. FM_forearm onto the J3 flange (6x M3x20). J4 actuator (17HS08 pancake) on FM_J4_cheek_drive, 4x M3x18 into the forearm bridge. FM_act_cover_17HS08_bay goes on J4: the servo LM2596 (U15) sits on its standoffs under FM_lm2596_bay_lid. 608 on the idle side.
2. FM_wrist_frame on the J4 flange (6x M3x20). J5 actuator (17HS08) on FM_J5_cheek_drive: 2x M3x18 through the wrist-frame stub into the cheek's M3x10 inserts. Cover on.
3. FM_wrist_yaw_body on the J5 flange (4x M3x18). J6 MG996R upside down with FM_j6_gear_servo on its horn, 2x M3x8 through its ears (ear position ASSUMED: check first). FM_j6_carrier in its 6802.
4. Gripper: MG996R + FM_gripper_pinion (PETG), two FM_gripper_jaw (PETG) on the rails, FM_gripper_pad (4x M3x8 self-tapping).
5. FM caps glue onto the hub faces.

## 7. Check before power
- Every joint turns by hand through its travel (limits in docs/verification/VERIFICATION.md) with no tight spot. J1 belt doesn't rub its flanges.
- Wiring and first power-up: docs/HARNESS_ROUTING.md, docs/electrical-design.md, docs/commissioning.md (jumper the J2/J3 limit inputs).
