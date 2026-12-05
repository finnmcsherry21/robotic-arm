# Robot arm

Finn McSherry's 3D-printed robot arm.

NEMA 17 stepper motors drive the joints. Each joint has a printed 19:1 cycloidal gearbox. The gearboxes use bearings and steel rods, and the rest of the structure is printed plastic.

The later goal is to train the arm in Isaac Lab (a robot simulator) so it can slide and rotate a gripper around an upright cylinder.

## Folders

- `cad/` — SolidWorks files (the parts and assemblies you edit)
- `step/` — STEP files exported from SolidWorks (these get checked automatically)
- `sim/` — the Isaac Lab simulation, later
- `bom/` — the parts list
- `checks/` — the program that checks STEP files

## How to upload a new version

1. In SolidWorks, open the gearbox or the whole arm.
2. Click **File > Save As**.
3. Set the file type to **STEP AP242**.
4. Save it into the `step` folder. Keep the parts separate when SolidWorks asks (do not merge everything into one solid).
5. Open GitHub Desktop.
6. The new STEP file shows up in the list of changes.
7. Write a one-line note, for example `Update wrist gearbox`.
8. Click **Commit to main**.
9. Click **Push origin**.

GitHub then runs a check called **STEP check**. On the website, open the **Actions** tab and click the latest run. The report at the top is in plain English.

- A green check means no problems were found.
- A red X means two parts collide, printed parts are closer than 0.15 mm, or a printed wall is thinner than 1.2 mm.
- Bearings, pins, dowels, and steel rods are allowed to touch their holes. Name those parts so the name contains `bearing`, `608`, `6800`, `6705`, `688`, `MR`, `pin`, `dowel`, or `rod`.

## Large files

GitHub rejects a single file bigger than 100 MB. A normal gearbox STEP file is much smaller than that. If GitHub Desktop refuses the upload, export one gearbox at a time instead of the whole arm.

## More detail

The checker and its limits are described in `checks/README.md`.

## FM-6 arm

FM-6 is a complete 6-axis desktop arm with a gripper, built around your NEMA 17 motors. It runs on 24 V wall power and is controlled from Python. Every printed part has its own STEP file, and the same Python CAD scripts make all of them.

**Open these first**
1. `docs/verification/VERIFICATION_REPORT.md`: what was checked and the results
   - `docs/verification/GEARBOX_VERIFICATION.md`: cycloid, belt, GT2 pulley and gear checks, compared against the exact curves
   - `docs/verification/FEA_AND_DYNAMICS.md`: stress analysis of every load-carrying printed part, how much the arm sags, and the motor torque needed while moving (CP5)
2. `bom/BOM.md`: what to buy (owned vs to-buy)
3. `docs/ASSEMBLY_ORDER.md`: build order
4. `print/PRINT_GUIDE.md` and `print/PLATES.md`: what to print, in which material and orientation
5. `solidworks/SOLIDWORKS_INSTRUCTIONS.md`: open the arm in SOLIDWORKS 2026 (or just open `step/FM_arm_assembly.step`)
6. `docs/commissioning.md`: first power-up, step by step

**Rating as built:** 454 mm reach (shoulder axis to the gripper pads), about 0.8 lb (0.37 kg) at full reach with the A4988 drivers at 1.2 A, 24 V / 120 W brick. `docs/verification/stepper_current_recheck.md` explains how to reach 2 lb later (option B).

**FM-6 gearboxes:** 25:1 printed cycloids behind a GT2 belt stage (J2 125:1, J3 75:1, J4 50:1, J5 37.5:1 overall). Lost motion about ±25 arcmin per gearbox as printed (inside the encoder loop), efficiency about 0.61 dry / 0.78 greased. Details: `docs/verification/GEARBOX_VERIFICATION.md`.

**Folders added:** `step/parts/` (part STEPs), `cad/fm_*.py` (CAD source, CadQuery 2.8), `solidworks/`, `urdf/`, `print/` (presets and guide; rebuild the STLs with `python cad/fm_print.py`), `docs/`, `calc/`, `electrical/`, `firmware/`, `software/`.

**STEP check names:** magnets now count as press fits, like bearings. The thin-wall test is skipped for bought springs (`Spring_ext`), owned metal pulleys (`_owned`), GT2 belt pulleys (their teeth are about 1 mm wide by design) and the calibration coupons. Collisions and gaps are still checked for those parts.

**Look:** dark grey links with orange side shells and an orange band round the base, with FM lettering. The shells and band are cosmetic and held on with M3x8 self-tapping screws. Renders are in `docs/renders/`; `docs/renders/compare_*.png` shows the earlier look next to the new one.

**Print the gearbox coupons first:** `calibration_coupon_gearbox` and `calibration_coupon_lobe_disc` (see GEARBOX_VERIFICATION.md section 6).
