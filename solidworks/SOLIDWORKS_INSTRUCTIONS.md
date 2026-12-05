# Opening the FM-6 arm in SOLIDWORKS 2026

There are two ways in. Try **A** first; **B** always works.

## A. Build native parts + a mated assembly with the macro (about 5-10 minutes)

1. Copy the whole repository folder to your PC (keep the folder layout: `step/`, `solidworks/`, ...).
2. Start SOLIDWORKS 2026. Make sure a default assembly template is set
   (Tools > Options > System Options > Default Templates).
3. Optional but recommended: Tools > Options > System Options > FeatureManager >
   tick **Allow component renaming from FeatureManager tree**. Then the parts in the tree get the same names
   as in the tables (`upper_arm`, `J2_ring`, ...). If you skip this, the macro still works; names just look like `FM_upper_arm-1`.
4. Tools > Macro > **New**, save it as `solidworks\FM_BuildAssembly.swp` (it must sit in the `solidworks` folder,
   because it finds the tables next to itself).
5. In the macro editor: File > **Import File...** > pick `solidworks\FM_BuildAssembly.bas`. Delete the empty
   module SOLIDWORKS created, then File > Save, and close the editor.
6. Tools > Macro > **Run** > `FM_BuildAssembly.swp`. When it finishes, a box tells you how many problems it hit.
7. Read `solidworks\FM_build_log.txt`. Every part, axis, component and mate gets one line; anything that failed
   starts with `PROBLEM:`.

What you get:

| File | What it is |
|---|---|
| `solidworks/parts/FM_*.SLDPRT` | one native part per unique part in the arm (66), each with its STEP geometry. The coupons, control box, plank feet and test caddy are printed from their STEP/STL files and are not in the assembly. |
| `solidworks/FM_arm.SLDASM` | the arm at zero pose (straight up), base fixed |
| `solidworks/FM_arm_PackAndGo/` | the assembly + every part in one folder (zip this to share it) |

Mates the macro adds (same list as `mate_table.csv`):
- each joint J1-J6: the two joint axes made collinear, the axial position, and a **limit angle** of +/- the
  software limit (drag a link and it stops at the limit);
- the two gripper jaws slide on the carrier, move symmetrically, and stop at 5 and 45 mm (10-90 mm opening);
- every other part is **lock-mated** to the main part of its link, so each link moves as one body.

Opening first: `solidworks/FM_arm.SLDASM` (or the copy in `FM_arm_PackAndGo/`).

Checking it worked:
- Drag the upper arm: it should swing about the shoulder and stop at the limit.
- Tools > Evaluate > **Interference Detection** at a few poses. Expect only the intended contacts listed in
  `docs/verification/static_fits.csv` (bearings on seats, pins in press holes).
- Things the macro can't know: SOLIDWORKS limit-angle mates measure an unsigned angle, so a joint whose limits
  are not symmetric (see `docs/travel_limits.md`) is limited to the larger of the two in SOLIDWORKS. The real
  limit is enforced in software and by the hard stops.

## B. Manual route (if the macro stops part-way)

- Quickest look: File > Open > `step/FM_arm_assembly.step`. SOLIDWORKS imports it as an assembly with every part
  already in place (no mates). Good for measuring and interference checks.
- To make it move, follow `MANUAL_MATE_TABLE.md`: it lists the reference axes to add, the parts to fix, and the
  joint mates with their values and limits. The lock mates at the bottom make each link rigid.
- Placement numbers for every part (if you insert parts one at a time) are in `placement_table.csv`:
  `m00..m22` is the rotation, `m03, m13, m23` the position in mm, world frame = centre of the base underside, Z up.

## Notes
- Units are millimetres everywhere. STEP files are AP242, one solid per part.
- Purchased parts (motors, bearings, pins, servos, encoders, belts, springs) are simplified stand-in shapes with
  the right outside size and mounting features, named `Motor_*`, `Bearing_*`, `Pin_*` and so on.
- To change a dimension, edit `cad/fm_params.py`, re-run `cad/fm_build.py` (regenerates every STEP) and
  `cad/fm_sw_tables.py` (regenerates these tables), then run the macro again in an empty `solidworks/parts` folder.
- The macro was written against the documented SOLIDWORKS API but has not been run on SOLIDWORKS yet (there is no
  SOLIDWORKS on the build machine). The pose of every part is read back and checked as it is placed, so a wrong
  position is reported rather than silently saved.
