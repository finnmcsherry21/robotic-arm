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
| FM_cycL_ring | FM_AXIS_Z | Top Plane + Right Plane |
| FM_cycS_ring | FM_AXIS_Z | Top Plane + Right Plane |
| FM_forearm | FM_AXIS_Y | Front Plane + Right Plane |
| FM_j6_carrier | FM_AXIS_Z | Top Plane + Right Plane |
| FM_turret_base | FM_AXIS_Z | Top Plane + Right Plane |
| FM_upper_arm | FM_AXIS_Y | Front Plane + Right Plane |
| FM_wrist_frame | FM_AXIS_Y | Front Plane + Right Plane |
| FM_wrist_yaw_body | FM_AXIS_X | Front Plane + Top Plane |
| FM_wrist_yaw_body | FM_AXIS_Z | Top Plane + Right Plane |

## Fixed (base, never move)

base_floor, base_drum, drum_band, turret_post, turret_clamp_ring, Encoder_AS5600_J1, Motor_J1, Pulley_GT2_20T_owned_J1, Switch_V153_J1_0, Switch_V153_J1_1, Belt_GT2_280mm_J1

## Joint and gripper mates

| # | Mate | Component 1 / entity | Component 2 / entity | Value | Limits | What it does |
|---|---|---|---|---|---|---|
| 1 | coincident_axis (closest) | base_drum / FM_AXIS_Z | turret_base / FM_AXIS_Z |  |  | J1: joint axis (collinear) |
| 2 | distance (closest) | base_drum / Front Plane | turret_base / Front Plane | 80.0 |  | J1: axial position |
| 3 | limit_angle (aligned) | base_drum / Top Plane | turret_base / Top Plane | 0 | 0 .. 150 | J1: software limits -150..150 deg; SolidWorks measures the unsigned angle, so this allows +/-150 |
| 4 | coincident_axis (closest) | J2_ring / FM_AXIS_Z | upper_arm / FM_AXIS_Y |  |  | J2: joint axis (collinear) |
| 5 | distance (closest) | J2_ring / Front Plane | upper_arm / Top Plane | 52.5 |  | J2: axial position |
| 6 | limit_angle (aligned) | J2_ring / Right Plane | upper_arm / Right Plane | 0 | 0 .. 110 | J2: software limits -80..110 deg; SolidWorks measures the unsigned angle, so this allows +/-110 |
| 7 | coincident_axis (closest) | J3_ring / FM_AXIS_Z | forearm / FM_AXIS_Y |  |  | J3: joint axis (collinear) |
| 8 | distance (closest) | J3_ring / Front Plane | forearm / Top Plane | 49.5 |  | J3: axial position |
| 9 | limit_angle (aligned) | J3_ring / Top Plane | forearm / Front Plane | 0 | 0 .. 110 | J3: software limits -110..110 deg; SolidWorks measures the unsigned angle, so this allows +/-110 |
| 10 | coincident_axis (closest) | J4_ring / FM_AXIS_Z | wrist_frame / FM_AXIS_Y |  |  | J4: joint axis (collinear) |
| 11 | distance (closest) | J4_ring / Front Plane | wrist_frame / Top Plane | 70.7 |  | J4: axial position |
| 12 | limit_angle (aligned) | J4_ring / Right Plane | wrist_frame / Right Plane | 0 | 0 .. 85 | J4: software limits -70..85 deg; SolidWorks measures the unsigned angle, so this allows +/-85 |
| 13 | coincident_axis (closest) | J5_ring / FM_AXIS_Z | wrist_yaw_body / FM_AXIS_X |  |  | J5: joint axis (collinear) |
| 14 | distance (closest) | J5_ring / Front Plane | wrist_yaw_body / Right Plane | 45.6 |  | J5: axial position |
| 15 | limit_angle (aligned) | J5_ring / Top Plane | wrist_yaw_body / Top Plane | 0 | 0 .. 95 | J5: software limits -95..70 deg; SolidWorks measures the unsigned angle, so this allows +/-95 |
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
| turret_base | spring_yoke |
| turret_base | J2_cheek_drive |
| turret_base | J2_motor_bracket |
| turret_base | J2_ring |
| turret_base | Bearing_6802_J2_input |
| turret_base | J2_input_journal |
| turret_base | J2_input_front |
| turret_base | J2_pulley |
| turret_base | Pin_6x30_J2_axle |
| turret_base | J2_disc1 |
| turret_base | Bearing_6802_J2_cam1 |
| turret_base | J2_disc2 |
| turret_base | Bearing_6802_J2_cam2 |
| upper_arm | J2_flange |
| turret_base | Bearing_6802_J2_flange |
| upper_arm | Pin_6x30_J2_0 |
| upper_arm | Pin_6x30_J2_1 |
| upper_arm | Pin_6x30_J2_2 |
| upper_arm | Pin_6x30_J2_3 |
| turret_base | Motor_J2 |
| turret_base | Pulley_GT2_20T_owned_J2 |
| turret_base | Belt_J2 |
| upper_arm | J3_cheek_drive |
| upper_arm | J3_motor_bracket |
| upper_arm | J3_ring |
| upper_arm | Bearing_6802_J3_input |
| upper_arm | J3_input_journal |
| upper_arm | J3_input_front |
| upper_arm | J3_pulley |
| upper_arm | Pin_6x30_J3_axle |
| upper_arm | J3_disc1 |
| upper_arm | Bearing_6802_J3_cam1 |
| upper_arm | J3_disc2 |
| upper_arm | Bearing_6802_J3_cam2 |
| forearm | J3_flange |
| upper_arm | Bearing_6802_J3_flange |
| forearm | Pin_6x30_J3_0 |
| forearm | Pin_6x30_J3_1 |
| forearm | Pin_6x30_J3_2 |
| forearm | Pin_6x30_J3_3 |
| upper_arm | Motor_J3 |
| upper_arm | Pulley_GT2_20T_owned_J3 |
| upper_arm | Belt_J3 |
| forearm | J4_cheek_drive |
| forearm | J4_motor_bracket |
| forearm | J4_ring |
| forearm | Bearing_6802_J4_input |
| forearm | J4_input_journal |
| forearm | J4_input_front |
| forearm | J4_pulley |
| forearm | Pin_6x30_J4_axle |
| forearm | J4_disc1 |
| forearm | Bearing_6802_J4_cam1 |
| wrist_frame | J4_flange |
| forearm | Bearing_6802_J4_flange |
| wrist_frame | Pin_6x30_J4_0 |
| wrist_frame | Pin_6x30_J4_1 |
| wrist_frame | Pin_6x30_J4_2 |
| wrist_frame | Pin_6x30_J4_3 |
| forearm | Motor_J4 |
| forearm | Pulley_GT2_20T_owned_J4 |
| forearm | Belt_J4 |
| wrist_frame | J5_cheek_drive |
| wrist_frame | J5_motor_bracket |
| wrist_frame | J5_ring |
| wrist_frame | Bearing_6802_J5_input |
| wrist_frame | J5_input_journal |
| wrist_frame | J5_input_front |
| wrist_frame | J5_pulley |
| wrist_frame | Pin_6x30_J5_axle |
| wrist_frame | J5_disc1 |
| wrist_frame | Bearing_6802_J5_cam1 |
| wrist_yaw_body | J5_flange |
| wrist_frame | Bearing_6802_J5_flange |
| wrist_yaw_body | Pin_6x30_J5_0 |
| wrist_yaw_body | Pin_6x30_J5_1 |
| wrist_yaw_body | Pin_6x30_J5_2 |
| wrist_yaw_body | Pin_6x30_J5_3 |
| wrist_frame | Motor_J5 |
| wrist_frame | Pulley_GT2_20T_owned_J5 |
| wrist_frame | Belt_J5 |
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
