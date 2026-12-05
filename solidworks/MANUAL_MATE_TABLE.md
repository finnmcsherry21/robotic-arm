# FM-6 manual mate table (fallback if the macro can't run)

Use this if `FM_BuildAssembly.bas` stops part-way. Everything here is the same data the macro reads.

1. Open every part STEP from `step/parts/` and save it as `.SLDPRT` in `solidworks/parts/` (same name).
2. In the parts listed under 'Reference axes' add an axis (Insert > Reference Geometry > Axis > Two Planes) and rename it as shown (**FM_AXIS_X**, **FM_AXIS_Y** or **FM_AXIS_Z**).
3. Easiest placement: File > Open `step/FM_arm_assembly.step` (it is already positioned), then add the mates below. Or insert each part and type its position from `placement_table.csv` (Move with Triad > Show Translate XYZ Box).
4. Fix every component listed under 'Fixed' (right-click > Fix).
5. Add the mates in order. Planes are the default ones each part has (Front = XY, Top = XZ, Right = YZ).

## Reference axes

| Part | Axis | Select these two planes |
|---|---|---|
| FM_base_drum | FM_AXIS_Z | Top Plane + Right Plane |
| FM_forearm | FM_AXIS_Y | Front Plane + Right Plane |
| FM_ic_housing | FM_AXIS_Z | Top Plane + Right Plane |
| FM_j6_carrier | FM_AXIS_Z | Top Plane + Right Plane |
| FM_turret_base | FM_AXIS_Z | Top Plane + Right Plane |
| FM_upper_arm | FM_AXIS_Y | Front Plane + Right Plane |
| FM_wrist_frame | FM_AXIS_Y | Front Plane + Right Plane |
| FM_wrist_yaw_body | FM_AXIS_X | Front Plane + Top Plane |
| FM_wrist_yaw_body | FM_AXIS_Z | Top Plane + Right Plane |

## Fixed (base, never move)

base_floor, base_drum, base_fan_bracket, base_lm2596_tray, Fan_base, LM2596_U7, drum_band, turret_post, turret_clamp_ring, Encoder_AS5600_J1, Motor_J1, Pulley_GT2_20T_owned_J1, Switch_V153_J1_0, Switch_V153_J1_1, Belt_GT2_280mm_J1

## Joint and gripper mates

| # | Mate | Component 1 / entity | Component 2 / entity | Value | Limits | What it does |
|---|---|---|---|---|---|---|
| 1 | coincident_axis (closest) | base_drum / FM_AXIS_Z | turret_base / FM_AXIS_Z |  |  | J1: joint axis (collinear) |
| 2 | distance (closest) | base_drum / Front Plane | turret_base / Front Plane | 80.0 |  | J1: axial position |
| 3 | limit_angle (aligned) | base_drum / Top Plane | turret_base / Top Plane | 0 | 0 .. 150 | J1: software limits -150..150 deg; SolidWorks measures the unsigned angle, so this allows +/-150 |
| 4 | coincident_axis (closest) | J2_ic_housing / FM_AXIS_Z | upper_arm / FM_AXIS_Y |  |  | J2: joint axis (collinear) |
| 5 | distance (closest) | J2_ic_housing / Front Plane | upper_arm / Top Plane | 57.75 |  | J2: axial position |
| 6 | limit_angle (aligned) | J2_ic_housing / Right Plane | upper_arm / Right Plane | 0 | 0 .. 110 | J2: software limits -80..110 deg; SolidWorks measures the unsigned angle, so this allows +/-110 |
| 7 | coincident_axis (closest) | J3_ic_housing / FM_AXIS_Z | forearm / FM_AXIS_Y |  |  | J3: joint axis (collinear) |
| 8 | distance (closest) | J3_ic_housing / Front Plane | forearm / Top Plane | 54.75 |  | J3: axial position |
| 9 | limit_angle (aligned) | J3_ic_housing / Top Plane | forearm / Front Plane | 0 | 0 .. 110 | J3: software limits -110..110 deg; SolidWorks measures the unsigned angle, so this allows +/-110 |
| 10 | coincident_axis (closest) | J4_ic_housing / FM_AXIS_Z | wrist_frame / FM_AXIS_Y |  |  | J4: joint axis (collinear) |
| 11 | distance (closest) | J4_ic_housing / Front Plane | wrist_frame / Top Plane | 82.45 |  | J4: axial position |
| 12 | limit_angle (aligned) | J4_ic_housing / Right Plane | wrist_frame / Right Plane | 0 | 0 .. 85 | J4: software limits -70..85 deg; SolidWorks measures the unsigned angle, so this allows +/-85 |
| 13 | coincident_axis (closest) | J5_ic_housing / FM_AXIS_Z | wrist_yaw_body / FM_AXIS_X |  |  | J5: joint axis (collinear) |
| 14 | distance (closest) | J5_ic_housing / Front Plane | wrist_yaw_body / Right Plane | 57.35 |  | J5: axial position |
| 15 | limit_angle (aligned) | J5_ic_housing / Top Plane | wrist_yaw_body / Top Plane | 0 | 0 .. 95 | J5: software limits -95..70 deg; SolidWorks measures the unsigned angle, so this allows +/-95 |
| 16 | coincident_axis (closest) | wrist_yaw_body / FM_AXIS_Z | j6_carrier / FM_AXIS_Z |  |  | J6: joint axis (collinear) |
| 17 | distance (closest) | wrist_yaw_body / Front Plane | j6_carrier / Front Plane | 24.0 |  | J6: axial position |
| 18 | limit_angle (aligned) | wrist_yaw_body / Top Plane | j6_carrier / Top Plane | 0 | 0 .. 60 | J6: software limits -60..60 deg; SolidWorks measures the unsigned angle, so this allows +/-60 |
| 19 | coincident (closest) | j6_carrier / Front Plane | gripper_jaw_l / Front Plane |  |  | jaw stays in the carrier's height |
| 20 | coincident (closest) | j6_carrier / Right Plane | gripper_jaw_l / Right Plane |  |  | jaw stays on the carrier centre line |
| 21 | limit_distance (closest) | j6_carrier / Top Plane | gripper_jaw_l / Top Plane | 5.0 | 5.0 .. 45.0 | jaw travel 5..45 mm (opening 10..90 mm) |
| 22 | coincident (closest) | j6_carrier / Front Plane | gripper_jaw_r / Front Plane |  |  | jaw stays in the carrier's height |
| 23 | coincident (closest) | j6_carrier / Right Plane | gripper_jaw_r / Right Plane |  |  | jaw stays on the carrier centre line |
| 24 | limit_distance (closest) | j6_carrier / Top Plane | gripper_jaw_r / Top Plane | 5.0 | 5.0 .. 45.0 | jaw travel 5..45 mm (opening 10..90 mm) |
| 25 | symmetric (closest) | gripper_jaw_l / Top Plane | gripper_jaw_r / Top Plane |  |  | sym plane = j6_carrier Top Plane (jaws move together) |

## Lock mates (each part rigid on its link)

| Link anchor | Locked part |
|---|---|
| turret_base | Bearing_6807_lower |
| turret_base | Bearing_6807_upper |
| turret_base | turret_bearing_spacer |
| turret_base | j1_pulley_120T |
| turret_base | turret_boss_ring |
| turret_base | Magnet_J1 |
| turret_base | turret_cheek_idle_J2 |
| turret_base | Bearing_6802_J2_idle |
| turret_base | Encoder_AS5600_J2 |
| turret_base | spring_idler_top |
| turret_base | spring_idler_low |
| turret_base | spring_idler_bracket_low |
| turret_base | spring_anchor |
| turret_base | spring_idler_bracket |
| turret_base | fm_cap_J2 |
| turret_base | Spring_ext_J2_0 |
| turret_base | Spring_ext_J2_1 |
| turret_base | Spring_ext_J2_2 |
| turret_base | Spring_ext_J2_3 |
| turret_base | Spring_ext_J2_4 |
| turret_base | Spring_ext_J2_5 |
| turret_base | spring_yoke |
| turret_base | J2_cheek_drive |
| turret_base | J2_ic_housing |
| turret_base | J2_ic_cam |
| turret_base | J2_ic_disc1 |
| turret_base | Bearing_6700_J2_1 |
| turret_base | J2_ic_disc2 |
| turret_base | Bearing_6700_J2_2 |
| turret_base | J2_ic_disc3 |
| turret_base | Bearing_6700_J2_3 |
| turret_base | J2_ic_disc4 |
| turret_base | Bearing_6700_J2_4 |
| upper_arm | J2_ic_flange |
| upper_arm | Pin_3x25_J2_0 |
| upper_arm | Pin_3x25_J2_1 |
| upper_arm | Pin_3x25_J2_2 |
| upper_arm | Pin_3x25_J2_3 |
| upper_arm | Pin_3x25_J2_4 |
| upper_arm | Pin_3x25_J2_5 |
| upper_arm | Pin_3x25_J2_6 |
| upper_arm | Pin_3x25_J2_7 |
| turret_base | Motor_J2 |
| turret_base | J2_act_cover |
| upper_arm | J3_cheek_drive |
| upper_arm | J3_ic_housing |
| upper_arm | J3_ic_cam |
| upper_arm | J3_ic_disc1 |
| upper_arm | Bearing_6700_J3_1 |
| upper_arm | J3_ic_disc2 |
| upper_arm | Bearing_6700_J3_2 |
| upper_arm | J3_ic_disc3 |
| upper_arm | Bearing_6700_J3_3 |
| upper_arm | J3_ic_disc4 |
| upper_arm | Bearing_6700_J3_4 |
| forearm | J3_ic_flange |
| forearm | Pin_3x25_J3_0 |
| forearm | Pin_3x25_J3_1 |
| forearm | Pin_3x25_J3_2 |
| forearm | Pin_3x25_J3_3 |
| forearm | Pin_3x25_J3_4 |
| forearm | Pin_3x25_J3_5 |
| forearm | Pin_3x25_J3_6 |
| forearm | Pin_3x25_J3_7 |
| upper_arm | Motor_J3 |
| upper_arm | J3_act_cover |
| forearm | J4_cheek_drive |
| forearm | J4_ic_housing |
| forearm | J4_ic_cam |
| forearm | J4_ic_disc1 |
| forearm | Bearing_6700_J4_1 |
| forearm | J4_ic_disc2 |
| forearm | Bearing_6700_J4_2 |
| forearm | J4_ic_disc3 |
| forearm | Bearing_6700_J4_3 |
| forearm | J4_ic_disc4 |
| forearm | Bearing_6700_J4_4 |
| wrist_frame | J4_ic_flange |
| wrist_frame | Pin_3x25_J4_0 |
| wrist_frame | Pin_3x25_J4_1 |
| wrist_frame | Pin_3x25_J4_2 |
| wrist_frame | Pin_3x25_J4_3 |
| wrist_frame | Pin_3x25_J4_4 |
| wrist_frame | Pin_3x25_J4_5 |
| wrist_frame | Pin_3x25_J4_6 |
| wrist_frame | Pin_3x25_J4_7 |
| forearm | Motor_J4 |
| forearm | J4_act_cover |
| forearm | lm2596_bay_lid |
| forearm | LM2596_U15 |
| wrist_frame | J5_cheek_drive |
| wrist_frame | J5_ic_housing |
| wrist_frame | J5_ic_cam |
| wrist_frame | J5_ic_disc1 |
| wrist_frame | Bearing_6700_J5_1 |
| wrist_frame | J5_ic_disc2 |
| wrist_frame | Bearing_6700_J5_2 |
| wrist_frame | J5_ic_disc3 |
| wrist_frame | Bearing_6700_J5_3 |
| wrist_frame | J5_ic_disc4 |
| wrist_frame | Bearing_6700_J5_4 |
| wrist_yaw_body | J5_ic_flange |
| wrist_yaw_body | Pin_3x25_J5_0 |
| wrist_yaw_body | Pin_3x25_J5_1 |
| wrist_yaw_body | Pin_3x25_J5_2 |
| wrist_yaw_body | Pin_3x25_J5_3 |
| wrist_yaw_body | Pin_3x25_J5_4 |
| wrist_yaw_body | Pin_3x25_J5_5 |
| wrist_yaw_body | Pin_3x25_J5_6 |
| wrist_yaw_body | Pin_3x25_J5_7 |
| wrist_frame | Motor_J5 |
| wrist_frame | J5_act_cover |
| upper_arm | shell_upper_arm_a |
| upper_arm | shell_upper_arm_b |
| upper_arm | j3_encoder_bracket |
| upper_arm | j2_spring_crank |
| upper_arm | Magnet_J2 |
| upper_arm | Bearing_6802_J3_idle |
| upper_arm | Encoder_AS5600_J3 |
| upper_arm | fm_cap_J3 |
| forearm | shell_forearm_a |
| forearm | shell_forearm_b |
| forearm | Magnet_J3 |
| forearm | Bearing_608_J4_idle |
| forearm | Encoder_AS5600_J4 |
| forearm | fm_cap_J4 |
| wrist_frame | Magnet_J4 |
| wrist_frame | Encoder_AS5600_J5 |
| wrist_frame | Bearing_608_J5_idle |
| wrist_yaw_body | Magnet_J5 |
| wrist_yaw_body | Bearing_6802_J6 |
| wrist_yaw_body | Servo_MG996R_J6 |
| wrist_yaw_body | j6_gear_servo |
| j6_carrier | Servo_MG996R_grip |
| j6_carrier | gripper_pinion |
| gripper_jaw_l | gripper_pad_l |
| gripper_jaw_r | gripper_pad_r |
