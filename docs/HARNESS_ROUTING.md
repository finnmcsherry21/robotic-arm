# FM-6 harness routing (mechanical path)

This file covers **where the cables physically run through the printed parts** and how much slack each joint needs. The pinout, wire gauges, connectors and the wiring list are in docs/electrical-design.md and docs/electrical-harness-routing.md, which the electrical work owns. If the two files disagree, the electrical file wins for wires and pins, and this one wins for holes and slots.

## Path through the CAD
| Stage | Path | Feature in the CAD |
|---|---|---|
| Control box -> arm | W1 Cat6, 1.5 m, GX16-8 | flat-top teardrop hole in FM_control_box_base and FM_base_drum (16 mm GX16 thread) |
| Base | GX16 -> Mega/shield on the floor standoffs; J1 motor, J1 switches and J1 AS5600 wire straight to the shield | open floor, M3x8 standoffs in FM_base_floor |
| Base -> turret (J1) | up the middle of the fixed post | FM_turret_post bore 20.5 mm; cable slot in FM_turret_clamp_ring |
| Turret | out of the post top into the channel at the back of the deck, then to the J2 motor, the J2 AS5600 (on the idle cheek) and up the arm | FM_turret_base channel (x -34..-15, 5 mm deep) |
| Upper arm, forearm, wrist | along the outside of each link beam, zip-tied. **No dedicated clips are modelled.** Keep clear of the belts and the spring crank's swing (59 mm circle around J2). | - |
| Forearm | the 6 V LM2596 for the servos lives here (per the electrical design) | **mount not modelled yet; see open items** |

## Slack at each joint
Service-loop and J1 twist lengths are sized in docs/electrical-harness-routing.md, sections 3 and 4. Use those numbers.
**Note for that file:** the post bore is now **20.5 mm**, not the 25 mm CP2 value. The DFP pass thickened the wall around the post inserts. Keep at least 150 mm of free length inside the post, as that file says. The bundle has to fit through 20.5 mm (GX16-8 Cat6 and the J1-area wires only; the motor and switch wires for J1 stay in the base).

## Open items (mechanical)
- J2 and J3 limit switches: the electrical design calls for two NC switches per joint on J1-J3. Only the J1 pair has a modelled mount. J2/J3 switch mounts are still to be added.
- The forearm LM2596 mount and the base proto module / LM2596 / fan mounts are not modelled. The base has room on the floor; the forearm does not yet.
- Cable clips on the links are not modelled; use zip ties.
