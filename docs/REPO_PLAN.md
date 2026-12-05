# Repo layout of the FM-6 branch (fm-6-arm)

Everything Finn already had is kept unchanged. The FM-6 files are added next to it, in the same folder layout the
generator scripts use, so `python cad/fm_build.py` etc. run straight from the repo root.

## Kept exactly as they were
- `cad/*.SLDPRT`, `cad/*.SLDASM`, `cad/Stepper Motor Nema17 4.4Kgcm.step`: the original SolidWorks gearbox.
- `step/*.STEP` (19 files) and `step/README.md`: the original exports.
- `sim/README.md`, `bom/README.md`, `.github/workflows/step-check.yml`.

## Added
| Path | What it is |
|---|---|
| `step/FM_arm_assembly.step`, `step/parts/FM_*.step` | AP242 mm exports, one solid per part (77 parts + assembly) |
| `cad/fm_*.py`, `cad/print_plan.py`, `cad/fm_model.json`, `cad/fm_mass.json`, `cad/tools/wall_probe.py` | parametric CAD source (CadQuery 2.8) that writes every STEP, STL and table; wall_probe shows where the repo checker measures a thin wall |
| `solidworks/` | SOLIDWORKS 2026 build macro, mate/placement tables, instructions |
| `urdf/` | fm6.urdf + one STL per link |
| `print/` | Bambu presets, print guide, plates, printer-fit table. **print/stl/ is not committed** (195 MB): rebuild with `python cad/fm_print.py` |
| `cad/fm_gearbox_check.py`, `cad/fm_gearbox_report.py`, `docs/verification/GEARBOX_VERIFICATION.md`, `docs/verification/gearbox/` | gearbox verification (cycloids, belts, GT2 grooves, involute gears and rack) against the exact curves, with plots and raw JSON |
| `docs/renders/` | assembly renders; `before_cp3/` keeps the earlier look and `compare_*.png` shows the two side by side |
| `docs/`, `calc/` | assembly order, harness routing, travel limits, verification, sizing scripts and results |
| `bom/BOM.md`, `bom/FM_BOM.csv`, `bom/electrical_additions.csv` | bill of materials, owned vs to-buy |
| `electrical/`, `firmware/`, `software/` | KiCad schematic + harness, Mega and Nano firmware, Python library and CLI |

## Changed
- `README.md`: new "FM-6 arm" section at the end. The existing text stays.
- `checks/check_steps.py`: `magnet` added to the press-fit names, and a new `WALL_EXEMPT_RE`
  (`spring_ext`, `_owned`, `pulley`, `calibration_coupon`) that skips only the thin-wall test for bought springs, owned metal
  pulleys, printed GT2 pulleys (tooth lands are set by the belt standard) and the calibration coupons (engraved labels).
  Collisions and gaps are still checked for those parts. Tests added in `checks/tests/run_tests.py`.

## How step-check.yml behaves
- It runs on push to main and by hand (workflow_dispatch). It does not run on the pull request.
- On the merge push it checks only the changed STEP files, i.e. all 78 new FM files. A full local run took 20.6 min
  (48.9 min on a loaded machine) against the workflow's 30 min limit, so the merge run may time out.
