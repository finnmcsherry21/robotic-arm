# FM arm - harness routing, service loops and travel limits

The pin-by-pin list is `electrical/harness/fm_harness.csv` (240 rows). It is generated from
`electrical/harness/harness_source.py` and checked against the KiCad netlist by `electrical/tools/check_harness.py`
(run `electrical/run_checks.sh`). Numbers below come from `electrical/calc/elec_checks.md`.

## 1. How to read fm_harness.csv

| column | meaning |
|---|---|
| wire_id | unique label. Write it on a piece of tape on the wire, e.g. `W4-03` |
| cable | W1 = detachable Cat6. W3-W6 = Cat6 offcuts in the arm. MLEAD = motor's own leads. FH = fuse-holder leads. PWR/SIG/DUP = short wires inside the box or base. PCB/BUS/SOLDER/MATE/PROTO = links that are part of a board, lever, solder joint or plug (no wire to cut) |
| conductor | Cat6 colour (O/W = orange-white stripe, O = solid orange, etc.) or Dupont colour |
| signal | net name, same as the schematic |
| voltage | what a meter should read on that net, to GND, when powered |
| gauge, length_mm | wire size; cut length **including** the service loop (add 20 mm for stripping and soldering) |
| from_* / to_* | area (BOX / BASE / ARM), reference (U5 = Mega...), the connector and the pin |
| notes | twisting, splices, which joint it crosses |

## 2. Cables and which joints they cross

| cable | content | length | crosses |
|---|---|---|---|
| W1 | Cat6 patch, box <-> base, GX16-8 at the base | 1.5 m | (desk) |
| M2, M3 leads | J2/J3 motors' own 1 m leads to shield Y/Z | 1 m | J1 (M2); J1, J2 (M3) |
| W3 | J4/J5 motor extensions, 1 twisted pair per coil, spliced in the forearm | 1.1 m | J1, J2, J3; J5 pairs also cross J4 |
| W4 | encoders J2 + J3 (SCL+3V3 pair, SDA+GND pair per encoder) | 0.45 / 0.7 m | J1; the J3 branch also crosses J2 |
| W5 | encoders J4 + J5 | 0.95 / 1.1 m | J1, J2, J3; the J5 branch also crosses J4 |
| W6 | VMOT_SW + GND to the servo buck, J6 and gripper signals, J2/J3 limit loops | 0.45-1.2 m | J1, J2, J3. The limit pairs break out at J2 / J3 |
| servo leads | 6 V + GND + signal from U15 (forearm) to J6 and the gripper | 0.15 / 0.3 m | J4, J5; the gripper leads also cross J6 |

Inside the base and box, the wires do not move. Only the cables above need loops.

## 3. Service loops (J2-J6)

When a cable crosses a joint at distance **r** from the joint axis, its path length changes by
**dL = r x (travel in radians)** between the two end stops. The loop must supply that length without pulling tight
at one end or kinking at the other.

The software limits are the CAD values. The hard stop or switch sits up to 5° beyond each soft limit
(`cad/fm_limits.py`), so the loop is sized for **soft range + 10°**:

| joint | software limits | travel to hard stops | slack needed at r = 10 mm | 20 mm | 30 mm | 40 mm |
|---|---|---|---|---|---|---|
| J1 | +/-150° | 310° | twist, see section 4 | | | |
| J2 | +/-100° | 210° | 37 mm | 73 mm | 110 mm | 147 mm |
| J3 | +/-130° | 270° | 47 mm | 94 mm | 141 mm | 188 mm |
| J4 | +/-115° | 240° | 42 mm | 84 mm | 126 mm | 168 mm |
| J5 | +/-90° | 190° | 33 mm | 66 mm | 99 mm | 133 mm |
| J6 | +/-60° | 130° | 23 mm | 45 mm | 68 mm | 91 mm |

How to use the table:
1. On the printed part, measure **r**: the distance from the joint axis to where the cable crosses, i.e. the
   centre of the printed cable channel beside the joint. The CAD does not fix this number, so measure it.
2. Read the slack and add **+20 mm** so the loop is never straight at either end. Example: J3 with the channel at
   r = 25 mm needs 118 + 20 ≈ 140 mm of loose length across the joint.
3. Form the loop as a **"U"** lying in the plane of rotation, centred on the joint at **mid-travel (0°)**. Fix the
   bundle with tape or a printed clip on **both** sides of the joint, so the loop is the only part that moves.
4. Move the joint by hand (motors unpowered) from stop to stop. The loop must not:
   - go tight;
   - rub on a belt, pulley or cycloid lobe;
   - fold back on itself into a sharp kink.

   Keep any bend gentle, roughly no tighter than a 10 mm radius. **Cat6 pairs must not be untwisted more than
   needed at the ends.**
5. Do this **before** the covers go on (commissioning steps 13.1 and 14).

The `length_mm` values in the CSV are estimates from the CP2 layout. Check them against your measured r plus
the routed path before cutting, and cut longer if in doubt. Spare length is harmless; a tight loop is not.

## 4. J1: twist instead of a loop

J1 cables run up through the fixed post's bore (CP2: 25 mm) and leave it through a side window under the encoder cap.
So instead of looping, they **twist** by up to ±155° (to the hard stops). Over a free length L, a conductor at
radius rho from the bundle centre lengthens by sqrt(L^2 + (rho x theta)^2) - L:

| free twisting length L | rho = 5 mm | rho = 10 mm | twist per 100 mm |
|---|---|---|---|
| 100 mm | 0.9 mm | 3.6 mm | 155° |
| 150 mm | 0.6 mm | 2.4 mm | 103° |
| 200 mm | 0.5 mm | 1.8 mm | 78° |

Rules:
- Keep at least **150 mm of free, un-taped length** inside the post. CP2 assumed ~100 mm; 150 mm or more halves
  the twist per length.
- Tie the bundle loosely to itself at the top and bottom of that zone **only**. Fix it to the base below and to
  the turret above, so the twist happens in the zone and not at a solder joint.
- No splices, no Dupont joints and no lever connectors inside the twist zone.
- Check at both stops that nothing tightens around the window edge.

## 5. Travel limits: why the cables cannot wind up

Cables only survive if no joint can keep turning in one direction. Four layers make sure of that:
1. **Firmware soft limits.** The limits are the CAD values in `firmware/fm_mega/joint_config.h`, generated from
   `cad/fm_params.py`. Every MOVE/JOG/MOVEJ target outside the limits is refused.
2. **Absolute position on every joint.** The AS5600s sit on the joint *outputs* and each joint travels less than one
   turn. So the arm knows its true angle at power-up, and no "homing" move can wind a cable the wrong way.
   An encoder fault stops motion (section 8 of `electrical-design.md`).
3. **Over-travel switches on J1-J3.** Each joint has two NC switches in series, about 5° beyond each soft limit.
   An open loop stops everything. After a trip, the joint may only move back toward 0 (`recover=` mask).
4. **Hard stops in the print** (CAD) at the same place. They are the last line of defence for J4/J5, which have
   no switches. J6 is a servo, mechanically limited to its ±60° (the MG996R turns about 120°).

`fmarm diag jog` bypasses layers 1 and 2. That is why commissioning only uses it with small step counts and with
the joint near 0.

## 6. Termination methods (no crimper, no heat gun)

- **Solder + tape.** Splice Cat6 conductors with an inline (Western Union / lineman) twist, solder, then wrap each
  splice in electrical tape. Then tape the bundle. **Stagger** the splices by about 20 mm so no two bare joints sit
  side by side (SP1-SP8 on W3, per CP2).
- **Dupont male pins** onto Cat6 for the servo plugs and the Mega header pins: solder the conductor into the pin's
  crimp barrel, then tape. Push it into the servo's female plug and tape the plug so it cannot rotate.
- **GX16-8 solder cups.** Tin the cup and the wire, then solder. Slide the plug's shell and clamp onto the cable
  **before** soldering. Check for whiskers between cups with the meter (commissioning step 3.6).
- **Lever connectors.** Strip 11 mm (Wago-221-style levers; check the strip gauge moulded on your levers). Twist
  the two Cat6 conductors of a power pair together first. Tug-test each wire.
- **Screw terminals** (shield VMOT, RS-485 A/B, E-stop): tin lightly or twist tight. Re-tighten after the first
  hour of running.
- **Strain relief.** Every cable that leaves a board is fixed with tape or a printed clip within 30 mm of the
  solder joint, so movement never bends at the joint.
