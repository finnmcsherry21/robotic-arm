# FM-6 travel limits (CP3)

How these were found: cad/fm_limits.py turns one joint at a time (others at zero, arm upright) in 2.5° steps and checks every pair of moving parts with mesh collision (python-fcl). A pose counts as clear while every pair keeps at least 1 mm, or its own built-in gap if that is smaller. The **software limit** is 5° inside the first contact, rounded to 5°. Raw results: docs/verification/joint_travel.json. Combined poses: docs/verification/interference_poses.csv.

| Joint | Software limit (deg) | First contact (deg) and what touches | CP2 plan | Change |
|---|---|---|---|---|
| J1 base | -150 / +150 | none up to ±175 | ±150 | kept at ±150, set by the cable twist in the post (electrical-harness-routing.md §4) |
| J2 shoulder | -80 / +110 | -90: J3 drive cheek on the turret deck; +117.5: upper arm on the boss ring | ±100 | can't lean back past 80° (the longer deck carries the spring anchor) |
| J3 elbow | -110 / +110 | ±117.5: forearm on the upper arm | ±130 | -20° each way |
| J4 wrist pitch | -70 / +85 | +95 / -80: wrist frame (J5 encoder bracket / J4 plate) on the forearm beam end | ±115 | biggest loss; see note |
| J5 wrist yaw | -95 / +70 | +80: gripper servo on the J4 drive cheek; -102.5: yaw body on the wrist frame | ±90 | asymmetric |
| J6 wrist roll | -60 / +60 | none within ±60 | ±60 | needed the CP3 fixes below |
| Gripper | 5-45 mm per jaw (10-90 mm opening) | - | same | - |

Fixes made in CP3 so these limits are reachable:
- J3 was blocked at ±10° by the new external lugs on the J3 reducer ring. The forearm's +y bridge and J4 idle cheek now start above the lugs (z 53).
- J6 was blocked at about ±35°. The roof over the J6 servo was removed (the servo is now held by two ear screws), the gripper servo sits 3 mm higher in the carrier, the J6 servo gear went from 46T to 54T (the servo sits further out), and the carrier plate has a 0.8 mm underside relief. **J6 = servo angle x 54/46**, so the firmware must scale it (servo ±51° gives J6 ±60°).

Notes:
- J4 -70/+85 and J5 -95/+70 are smaller than CP2's ±115/±90. Widening J4 needs the forearm beam end and the J5 encoder bracket reshaped; that wasn't done in CP3.
- The firmware's joint table (electrical work: firmware/fm_mega/joint_config.h) is generated from cad/fm_params.py LIMITS and must be regenerated with these values.
- SolidWorks limit mates can only hold the larger magnitude (unsigned angle), so they allow ±max; the firmware enforces the real asymmetric limits.
- The service loops in electrical-harness-routing.md were sized for the older, wider ranges, so they are on the safe side.
