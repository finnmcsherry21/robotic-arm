# STEP checker

This program reads a STEP file and writes a plain-English report.

GitHub runs it on every push to `main` that changes something in `step/`. You can also run it by hand: on the website, open **Actions**, choose **STEP check**, and click **Run workflow**. A manual run checks every STEP file in `step/`, not only the ones just changed.

The check uses the normal GitHub computers (CPU only, no graphics card). It needs Python 3.12 and a pinned copy of Open CASCADE (`cadquery-ocp-novtk`, listed in `requirements.txt`).

If `step/` has no STEP files yet, the check passes and says there is nothing to look at.

## What it looks for

- **Parts colliding.** Two parts overlap by more than about 0.001 mm³. The report names both parts and the overlap. Move them apart in SolidWorks.
- **Too tight for 3D printing.** The parts do not overlap, but the gap is under 0.15 mm. Printed parts that need to move should have at least that much clearance.
- **Thin walls.** A printed part with a wall under 1.2 mm. The check samples points on the faces and measures inward. It can miss a thin spot that the sample points do not land on. On a very detailed part it only looks at the 400 largest faces. Bearings, pins, dowels, and rods are not checked for wall thickness.
- **Expected press fits.** Bearings pressed into pockets, pins, dowels, and steel rods are supposed to touch. If a part name contains `bearing`, `608`, `6800`, `6705`, `688`, `MR` (for example MR105), `pin`, `dowel`, `rod`, `magnet`, or `cam` (a cam pressed on a motor shaft), a touch or overlap with that part is listed as a press fit and does **not** fail the check. The word `pin` does not match `pinion`, so a gear pinion is still checked as a normal part.

Name the bought parts. A bearing called `Part1` looks like printed plastic, and a thin bearing race can then show up as a thin wall.

The check fails only when it finds a real problem. A clean file passes. Press fits pass. If the program crashes, the log has a line that starts with `CHECKER ERROR:`. That is a problem in the checker, not in the CAD.

## Run it on your computer

From the project folder, with Python 3.12:

```bash
python -m pip install -r checks/requirements.txt
python checks/check_steps.py checks/tests/clearance_ok.step
python checks/tests/run_tests.py
```

Sample STEP files live in `checks/tests/`. They are not the arm. Do not put them in `step/`.
