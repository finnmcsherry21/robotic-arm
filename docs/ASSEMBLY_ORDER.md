# FM-6 assembly order

Tools: hex keys (2.5 / 3 mm), soldering iron with an insert tip (225 °C for PLA, 245 °C for PETG), a vice or a clamp for pressing bearings and pins, a borrowed drill (4.5 mm bit for the plank), a luggage scale for the checks.
Every printed part is named FM_<part> in step/parts/ and print/stl/. Screw lengths and insert sizes are in bom/BOM.md ("fasteners").
The order works from the bottom up. Each joint is finished and turned by hand before the next link goes on.

## 0. Prep
1. Print and check the coupons (print/PRINT_GUIDE.md). Fix any fit numbers before printing the arm.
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

## 3. Shoulder (J2) drive and spring
1. Build the J2 reducer (large cycloid): 2 discs onto the input journal + front with the 6802s, ring FM_cycL_ring (4x M3x30 through its lugs into the cheek M3x6 inserts), 4 pins 6x30 through the discs into FM_cycL_flange. Before closing it, wipe a thin film of grease on the disc lobes and in the pin holes: PTFE or lithium grease, or plain petroleum jelly (all safe on PLA/PETG). It is optional (the torque numbers assume dry), but it raises gearbox efficiency from about 0.61 to 0.78 and makes it smoother and quieter. Same for every reducer.
2. FM_J2_cheek_drive with the reducer onto the deck: 3x M3x16 up through the deck into the cheek's bottom-edge M3x10 inserts. FM_turret_cheek_idle_J2 (with the J2 AS5600 board): 2x M3x16 the same way.
3. FM_J2_motor_bracket + motor (4x M3x8 motor, 2x M3x16 bracket). 20T pulley, 300 mm belt to FM_pulley_100T_J2.
4. Spring: FM_spring_anchor (2x M3x18), both idler brackets (M3x8 + M4x20 idler bolts), 4 springs on FM_spring_yoke. Hook up after the upper arm is on (step 4).

## 4. Upper arm (link2) and elbow (J3)
1. FM_upper_arm onto the J2 flange (4x M3x20) and the idle-side 6802. Fit FM_j2_spring_crank (4 mm hex, printed SOLID). The cable pin sits 53 mm out in a 45-60 mm slot: further out = more lift (see verification/stepper_current_recheck.md, option 6).
2. J3 reducer the same way as J2, on FM_J3_cheek_drive. **CP5: fix the cheek to the upper arm with 4x M3x18 through the cheek into the M3x10 inserts in the upper-arm bridge** (the cheek carries the full J3 torque). FM_J3_motor_bracket, motor, 200 mm belt to FM_pulley_60T_J3.
3. FM_j3_encoder_bracket (2x M3x12) with the J3 AS5600.

## 5. Forearm (link3) and wrist pitch (J4)
1. FM_forearm onto the J3 flange (4x M3x20).
2. Small cycloid (FM_cycS_*), 1 disc, on FM_J4_cheek_drive; J4 housing back 4x M3x12 into M3x4 inserts. **CP5: 4x M3x18 through the cheek into the M3x10 inserts in the forearm bridge.** FM_J4_motor_bracket (**PETG**) with the 17HS13, 158 mm belt to FM_pulley_40T_J4. 608 on the idle side.

## 6. Wrist (link4/link5), J5 yaw, J6 roll, gripper
1. FM_wrist_frame on the J4 flange (4x M3x20). J5 reducer on FM_J5_cheek_drive; **CP5: 2x M3x10 inserts in the cheek's flat lower edge, then 2x M3x18 through the counterbored stub on the wrist frame into them.** FM_J5_motor_bracket (**PETG**) + 17HS13, 122 mm belt to FM_pulley_30T_J5.
2. FM_wrist_yaw_body on the J5 flange (3x M3x20). The J6 MG996R goes in upside down (spline down) with FM_j6_gear_servo on its horn, held by 2x M3x8 through its ears into the ledges. Check the ear holes line up first; the ear position is ASSUMED. FM_j6_carrier goes in its 6802.
3. Gripper: MG996R + FM_gripper_pinion (**PETG**), two FM_gripper_jaw (**PETG**) on the rails (0.3 mm sliding clearance), FM_gripper_pad (4x M3x8 self-tapping into the 2.5 mm pilots).
4. FM caps (FM_fm_cap_30 x2, FM_fm_cap_20) glue onto the hub faces (CA glue or double-sided foam tape).

## 7. Check before power
- Every joint turns by hand through its travel (docs/TRAVEL_LIMITS.md) with no tight spot. Belts don't rub the flanges.
- Wiring and first power-up follow docs/electrical-*.md and docs/commissioning.md.
