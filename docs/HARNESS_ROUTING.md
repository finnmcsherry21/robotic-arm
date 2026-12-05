# FM-6 harness routing (mechanical path, CP6)

Where the cables run through the printed parts and how much slack each joint needs. Pins, gauges, connectors and the wire list are in docs/electrical-design.md and docs/electrical-harness-routing.md. For wires and pins the electrical file wins; for holes and slots this one wins.

## Path through the CAD
| Stage | Path | Feature in the CAD |
|---|---|---|
| Control box -> arm | W1 Cat6, 1.5 m, GX16-8 | flat-top teardrop hole in FM_control_box_base and FM_base_drum (16 mm GX16 thread) |
| Base | GX16 -> Mega/shield on the floor standoffs. J1 motor, J1 switches and J1 AS5600 wire straight to the shield. The 24 V fan stands on FM_base_fan_bracket and blows over the A4988s; the 7.5 V LM2596 (U7) sits on FM_base_lm2596_tray | FM_base_floor: Mega bosses, 4 pads with M3x6 inserts |
| Base -> turret (J1) | up the middle of the fixed post | FM_turret_post bore 20.5 mm; cable slot in FM_turret_clamp_ring |
| Turret | out of the post top into the channel at the back of the deck, to the J2 motor (lead out of the J2 cover's notch) and the J2 AS5600 on the idle cheek | FM_turret_base channel (x -34..-15, 5 mm deep); cover notch 12 x 7 mm, r 3 corners |
| Turret -> upper arm (J2) | 60 mm service loop behind J2, then in through the hub-wall slot facing the turret | FM_upper_arm hub slot 12 x 9 mm (r 3), at the J2 axis height |
| Upper arm | inside the hollow beam (two 18 x 38 mm channels either side of the mid rib), out through the +x wall above the side shell | FM_upper_arm exit slot 14 x 7 mm (r 3), z 132-139 |
| Upper arm -> forearm (J3) | 60 mm service loop on the +x side of J3; J3 motor lead from its cover notch; in through the forearm hub slot facing +x | FM_forearm hub slot 12 x 9 mm (r 3) |
| Forearm | inside the hollow beam, out through the +x wall above the side shell (shell now ends at z 64) to the J4 motor and the J4 cover bay | FM_forearm exit slot 14 x 7 mm (r 3), z 65-72.5 |
| J4 cover bay | the 6 V servo LM2596 (U15) lives in a closed bay on the J4 cover's end, under FM_lm2596_bay_lid. 24 V in and 6 V out pass the lead notch | FM_act_cover_17HS08_bay, 2 standoffs |
| Wrist | J5 motor lead from its cover notch; servo leads along the wrist frame to J6 and the gripper, zip-tied to the frame | - |

Every motor sits inside an orange cover (FM_act_cover_*), so no motor, gearbox or wire shows except the short service loops at the joints. J2-J5 have no belts. J1 keeps its 280 mm belt inside the base drum (motor under the turret, out of sight).

## Bend radius and slack
- Motor leads and Cat6: bend radius at least 25 mm (about 4 x the Cat6 diameter); the slots have 3 mm corner radii so no edge cuts a jacket.
- Service loop at each joint: 60 mm of free cable, formed as a loose U on the side named above; that covers each joint's full travel (J2 -80..110, J3 -110..110, J4 -70..85, J5 -95..70) with the loop never pulled straight. Loop lengths per cable are in docs/electrical-harness-routing.md section 3.
- J1: twist, not a loop; keep at least 150 mm of free length inside the post (bundle through 20.5 mm).

## Not modelled (open)
- J2 and J3 limit switches: no mount yet. The AS5600 absolute encoder on every joint plus the firmware soft limits and the follow-error trip cover end of travel for now; the J1 pair is modelled.
- Cable clips: the harness runs inside the beams, so only the service loops and the wrist need zip ties.
