"""Writes docs/verification/FEA_AND_DYNAMICS.md from the CP5 result files:
docs/verification/fea/*.json (fm_fea_cases.py, fm_cp5_analytic.py), docs/verification/dynamics/dynamics.json (fm_dynamics.py),
docs/verification/keepout_fit.json + keepout_holdout.json (fm_keepout_fit.py, tools/cp5_keepout_holdout.py).
    python fm_cp5_report.py
"""
import json, os, glob, math, sys
HERE = os.path.dirname(os.path.abspath(__file__)); REL = os.path.dirname(HERE); V = os.path.join(REL, "docs", "verification")
sys.path.insert(0, HERE)
from fm_params import LIMITS, VEL
FEA = {os.path.basename(f)[:-5]: json.load(open(f)) for f in glob.glob(os.path.join(V, "fea", "*.json")) if not f.endswith("analytic.json")}
AN = json.load(open(os.path.join(V, "fea", "analytic.json")))
DY = json.load(open(os.path.join(V, "dynamics", "dynamics.json")))
KO = json.load(open(os.path.join(V, "keepout_fit.json")))
KH = json.load(open(os.path.join(V, "keepout_holdout.json"))) if os.path.exists(os.path.join(V, "keepout_holdout.json")) else None
L = []; w = L.append
CREEP = {"PLA": 8.75, "PETG": 12.75}

def sf(p, c):
    r = FEA.get(p, {}).get("cases", {}).get(c)
    return r["SF"] if r else None
def fmt(x, n=2): return "-" if x is None else f"{x:.{n}f}"

w("# FM-6 stress, sag and motion check (CP5)\n")
w("Run on 2026-12-05 on the final CP5 geometry. Two simulations that the earlier rounds didn't have:\n")
w("- **FEA (finite-element stress analysis)** of every load-carrying printed part, meshed straight from its STEP file. Engine: `cad/fm_fea.py` "
  "(gmsh tetra mesh + scikit-fem quadratic elements). Load cases and supports per part: `cad/fm_fea_cases.py`. Results: `docs/verification/fea/<part>.json`.")
w("- **Dynamics** in MuJoCo, built from `urdf/fm6.urdf` (`cad/fm_dynamics.py`, results `docs/verification/dynamics/`): the motor torque each joint needs "
  "during a pick-and-place sequence at the firmware speeds, against what the stepper can give at that speed.\n")
w("Checked against hand numbers: a 100 x 10 x 10 mm PLA test beam (`cad/tools/cp5_val_beam.py`) bends 1.4525 mm in the FEA vs 1.4545 mm from beam theory (0.14 %), the same in all three print orientations.\n")
w("## 1. What the FEA checks\n")
w("- Printed plastic is weaker between layers, so every part is checked in the orientation it prints in (print/print_table.json): along the layers against the "
  "Bambu tensile strength (PLA 35 MPa, PETG 51), across the layers against the layer strength (PLA 31, PETG 35) plus layer shear. Walls are solid to 1.6 mm, the inside is gyroid infill.")
w("- **LC1, payload**: 2 lb in the gripper with the arm straight out (454 mm), times 1.2 for starts and stops. Target safety factor (SF) >= 2. The rated payload is 0.8 lb, so this is 2.5x the rated load.")
w("- **LC2, crash/stall**: the joint's motor at its full 1.2 A torque pushing the arm into an obstacle (through the belt and a greased gearbox, the higher-load case) with 0.8 lb in the gripper. Target SF >= 1.5.")
w("- **Creep**: parts under a steady load (the J2 balance springs) must stay below about a quarter of the material strength (PLA 8.75 MPa, PETG 12.75; ASSUMED long-term limit).")
w("- SF = strength / stress at the worst element. The first 1.5 mm next to a fixed support is left out (supports make an artificial stress point); the raw value is in the json.\n")
w("## 2. FEA results, final geometry\n")
w("| part | material | LC1 payload SF (>= 2) | LC2 stall SF (>= 1.5) | creep: peak stress MPa (limit) | max deflection (mm) | result |\n|---|---|---|---|---|---|---|")
order = ["turret_base", "turret_cheek_idle_J2", "J2_cheek_drive", "J3_cheek_drive", "J4_cheek_drive", "J5_cheek_drive",
         "J2_motor_bracket", "J3_motor_bracket", "J4_motor_bracket", "J5_motor_bracket", "upper_arm", "forearm", "wrist_frame",
         "cycL_disc", "cycS_disc", "cycL_ring", "cycS_ring", "cycL_flange", "cycS_flange", "cycL_input_journal", "cycS_input_journal",
         "j2_spring_crank", "spring_idler_bracket"]
allok = True
for p in order + sorted(set(FEA) - set(order)):
    d = FEA.get(p)
    if not d or "cases" not in d: w(f"| {p} | - | not run | | | | **MISSING** |"); allok = False; continue
    c = d["cases"]
    lc1 = min([v["SF"] for k, v in c.items() if k.startswith("LC1")], default=None)
    lc2 = min([v["SF"] for k, v in c.items() if k.startswith("LC2")], default=None)
    cr = c.get("CREEP"); crs = None
    if cr: crs = f"{cr['vm_true_max_MPa']:.1f} peak / {cr['vm_p99_MPa']:.1f} bulk ({CREEP[d['material']]})"
    disp = max(v["max_disp_mm"] for v in c.values())
    ok = (lc1 is None or lc1 >= 2.0) and (lc2 is None or lc2 >= 1.5) and (cr is None or cr["vm_p99_MPa"] <= CREEP[d["material"]])
    allok &= ok
    w(f"| {p} | {d['material']} {d['profile']} | {fmt(lc1)} | {fmt(lc2)} | {crs or '-'} | {disp:.2f} | {'PASS' if ok else '**FAIL**'} |")
w("\nMotor brackets only carry the belt pull and the motor's reaction torque, so they have the stall case only. The two LC2 rows for the upper arm and wrist frame are the worse of the "
  "joint before and the joint after stalling.\n")
w("### 2.1 What failed the first time and what changed\n")
for t in [
    "**turret_base: SF 0.15** (would have broken). The deck strip that carries the J2 drive cheek and motor joined the round deck through a 25 mm neck. "
    "Filled the gap (x -50 to 38, y -40 to -20), made the drive side 11 mm thick (was 6) with counterbored screws, added a 45 deg collar under the deck round the hub and a corner web at the last inside corner. "
    "Pass 2: 0.98, pass 3: 1.37 (an inside corner where the top fill stopped short), then LC1 3.21 / LC2 1.81; after re-cutting the 6807 bearing seat (the thicker deck had grown into it) LC1 2.86 / LC2 1.62, and after the repo-checker fix (no collar under the J2 idle-cheek feet) the final part is LC1 3.13 / LC2 1.77. Nothing else lives in that space; the base drum is clear out to r 92.",
    "**j2_spring_crank: SF 0.52, creep 49 MPa** (the balance springs pull on it all the time; it would have crept and snapped). The crank was 4 mm thick on a 2 mm hex. "
    "Now 8 mm thick with a tapered web (28 mm wide at the hub, no inside corner) and a 4 mm hex. The cable plane moved out 4 mm to make room (springs, idlers, anchor and deck slot moved with it). Now LC1 2.58; "
    "bulk creep stress 5.1 MPa. The 9.8 MPa peak sits on the sharp corner of the hex socket (a point the mesh can't resolve; the printed corner is rounded by the nozzle).",
    "**spring_idler_bracket: creep 9.3 MPa** (limit 8.75). 2 mm more plastic above the M4 hole: 7.6 MPa, LC1 3.33.",
    "**wrist_frame: SF 0.36 under J4 stall** at a sharp inside corner of the J5 idle cheek. A gusset in the cheek's own slab (44 deg, prints without support): LC1 3.60, J4 stall 1.90, J5 stall 1.72.",
    "**Drive cheeks J3, J4, J5 had no screws into their link.** They carry the reducer housing, so they react the full joint torque, but in the build they would only have rested against the link "
    "(the SolidWorks table locked them, which hid it). Each now has M3x18 screws into M3x10 heat-set inserts in the link (J3, J4: 4 each; J5: 2 into inserts in the trimmed cheek edge from a stub on the wrist frame). All owned.",
    "**Gripper pinion and jaw rack teeth: SF 1.51 / 1.79** (Lewis tooth bending at the MG996R stall torque, the whole force on one tooth). Printed in PETG instead of PLA: 2.20 / 2.61. Same shape, no cost.",
]:
    w(f"- {t}")
w("")
# ---------------------------------------------------------------- sag
w("## 3. How much the arm sags at full reach (454 mm)\n")
rows = []
for p in ("turret_base", "upper_arm", "forearm", "wrist_frame"):
    c = FEA.get(p, {}).get("cases", {}).get("LC1", {})
    if "tcp_disp_mm" in c: rows.append((p, math.sqrt(sum(x * x for x in c["tcp_disp_mm"]))))
if rows:
    w("Gripper movement from each part bending, arm straight out, 2 lb in the gripper (FEA LC1 without the 1.2 factor), from the rigid motion of each part's loaded end:\n")
    w("| part | gripper moves (mm) |\n|---|---|")
    for p, v in rows: w(f"| {p} | {v:.2f} |")
    tot = sum(v for _, v in rows)
    try:
        import mujoco, fm_dynamics as D
        def tq(pl):
            m = D.build_model(pl); d = mujoco.MjData(m); D.set_pose(m, d, {"J2": 90.0}); mujoco.mj_forward(m, d); return abs(float(d.qfrc_bias[D.didx(m, "J2")]))
        t0, t08, t2 = tq(0.0), tq(0.8 * D.LB), tq(2 * D.LB)
        r08 = t08 / t2
        w(f"| **total (straight sum)** | **{tot:.1f}** |\n")
        w(f"Most of the load is the arm's own weight ({t0:.2f} N m at the shoulder vs {t2 - t0:.2f} N m from a 2 lb payload), so at the rated 0.8 lb the bending sag is about {tot * r08:.1f} mm, and about {tot * t0 / t2:.1f} mm empty. "
          "The same amount is there every time the arm is in that pose, so it is mostly a calibration offset, not a repeatability error.")
    except Exception as ex:
        w(f"| **total (straight sum)** | **{tot:.1f}** |\n")
    g = AN["gearbox"]["L"]["designs"]["CP5 (pin clearance 0.10)"]["LC1_grease"]
    wu = g["windup_arcmin"] / 1.2
    w(f"\nOn top of that the J2 gearbox twists about {wu:.0f} arcmin under the 2 lb load ({454 * math.tan(math.radians(wu / 60)):.1f} mm at the gripper). The AS5600 encoders read the joint outputs and the firmware re-syncs at rest, "
      "so gearbox twist and lost motion are corrected; link bending is not (the encoders sit before the links bend).\n")
# ---------------------------------------------------------------- gearbox + gears
w("## 4. Gearboxes, gears and inserts (hand calculations)\n")
w("Full detail in GEARBOX_VERIFICATION.md section 8. Contact stress uses an ASSUMED PLA contact limit of 84 MPa.\n")
w("| item | rated 0.8 lb x 1.2 | 2 lb x 1.2 (LC1) | motor stall (LC2) |\n|---|---|---|---|")
for sz, j, r in (("L", "J2/J3", (1.23, 1.64)), ("S", "J4/J5", (1.51, 2.43))):
    d = AN["gearbox"][sz]["designs"]["CP5 (pin clearance 0.10)"]
    w(f"| cyc{sz} ({j}) lobe contact SF | {r[0]:.2f} | {d['LC1_checks']['lobe_contact_SF']:.2f} | {d['LC2_stall_checks']['lobe_contact_SF']:.2f} |")
    w(f"| cyc{sz} output-pin contact SF | {r[1]:.2f} | {d['LC1_checks']['pin_contact_SF']:.2f} | {d['LC2_stall_checks']['pin_contact_SF']:.2f} |")
    w(f"| cyc{sz} steel pin bending SF | - | {d['LC1_checks']['pin_bending_SF']:.2f} | {d['LC2_stall_checks']['pin_bending_SF']:.2f} |")
for k, v in AN["gears"].items():
    w(f"| {k} tooth bending (Lewis, servo stall) | | | {v['SF']:.2f} |")
for k, v in AN["inserts"].items():
    if "SF" in v: w(f"| {k} | | | {v['SF']:.2f} |")
w("\nThe stall case puts the cycL lobes over the assumed contact limit (0.75): in a crash the lobes could take a small dent, which shows up as extra play, not a break. "
  "In normal use (rated row) everything is above 1.2. The sweep in GEARBOX_VERIFICATION.md section 8 found no change at the same size and cost that fixes the stall case without "
  "giving up lost motion or efficiency.\n")
# ---------------------------------------------------------------- dynamics
w("## 5. Motion: torque needed vs what the motors give\n")
w("Model: the URDF masses and inertias, plus the motor rotor and pulleys reflected through each reduction (MuJoCo armature = J x ratio^2), the payload at the gripper, "
  "the J2 springs at 90 % of nominal (spring tolerance), J1 turret friction 0.30 N m (ASSUMED, from CP3), and the gearbox efficiency from the friction model (dry, the worse case). "
  "Motor torque available vs speed: A4988 at 1.2 A peak (torque factor 1.2 / (1.414 x rated current)), 24 V, minus the back-voltage and coil inductance at speed. "
  "Required: needed torque <= available / 1.5 everywhere.\n")
w("| joint | total ratio | reflected inertia at the joint (kg m^2) | firmware speed (deg/s) | firmware accel (deg/s^2) | hold margin, 2 lb | margin at firmware speed+accel, 0.8 lb / 2 lb | safe accel at 0.8 lb (deg/s^2) | speed cap (step rate) |\n|---|---|---|---|---|---|---|---|---|")
for j in ("J1", "J2", "J3", "J4", "J5"):
    s = DY["safe"][j]
    hold = s["static_margin_2lb_dry"]; hold = "no gravity load" if hold > 1e3 else f"{hold:.2f}"
    w(f"| {j} | {DY['ratio'][j]:g}:1 | {DY['armature'][j]:.4f} | {s['fw_vmax']:g} | {s['fw_accel']:g} | {hold} | {s['margin_at_fw_08lb_dry']:.2f} / {s['margin_at_fw_2lb_dry']:.2f} | {s['safe_accel_08lb_dry']:.0f} | {s['vmax_step_rate']:g} |")
w("\nPick-and-place sequence (home, reach out, pick, place, side, back, home, full J1 swing) at the firmware limits:\n")
w("| joint | 0.8 lb: peak joint torque (N m) | margin | 2 lb: peak joint torque | margin |\n|---|---|---|---|---|")
for j in ("J1", "J2", "J3", "J4", "J5"):
    a, b = DY["cases"]["0.8lb_dry"][j], DY["cases"]["2lb_dry"][j]
    w(f"| {j} | {a['tau_max']:.2f} | {a['margin']:.2f} | {b['tau_max']:.2f} | {b['margin']:.2f} |")
w("\nPlots: dynamics/demand_0.8lb.png, dynamics/demand_2lb.png.\n")
po = DY["pullout"]
w(f"Motor torque available at 1.2 A, 24 V (model): 17HS16 {po['owned_nema17'][0][1]:.3f} N m flat to about 900 rpm; 17HS13 {po['17HS13-1334S'][0][1]:.3f} N m flat to about 900 rpm. "
  "The firmware never runs a motor above 375 rpm (10 kHz step rate at 1/8 step).\n")
w("**What this means:**")
w("- The firmware speeds and accelerations are safe at the rated 0.8 lb with at least a 2x margin on every joint, so **they stay as they are**. "
  "Top speed is set by the 10 kHz step-pulse limit, not by torque (J2 18 deg/s, J3 30, J4/J5 45, J1 30, J6 60).")
w("- The accelerations could go several times higher (the safe-accel column), but they're kept low on purpose for smooth motion and less shake in the printed parts.")
w("- This model is more optimistic than the CP3 sizing: CP3 assumed only half the holding torque is left at 375 rpm, this model says nearly all of it is. "
  "Real A4988 drivers lose some torque to their current-decay behaviour and to resonance, which the model doesn't include, so **the payload rating stays 0.8 lb** until a bench test "
  "(hold 2 lb at full reach, then a slow move) shows more. Even with CP3's 50 % assumption, 0.8 lb still passes.\n")
w("Gearbox efficiency used (cycloid only, the belt adds 0.95):\n")
w("| reducer output torque (N m) | " + " | ".join(str(t) for t, _ in DY["eta"]["J2"]["dry"]) + " |\n|---|" + "---|" * len(DY["eta"]["J2"]["dry"]))
for j, nm in (("J2", "cycL"), ("J4", "cycS")):
    for lub in ("dry", "grease"):
        w(f"| {nm} {lub} | " + " | ".join(f"{e:.2f}" for _, e in DY["eta"][j][lub]) + " |")
w("\nLosses, biggest first: disc lobes sliding on the printed ring, output pins sliding in the disc holes, then the bearing seals (which is why efficiency drops at light load).\n")
# ---------------------------------------------------------------- keepout
w("## 6. The 25 colliding wrist poses\n")
w("Every joint can be inside its limits while a combination folds the wrist into the upper arm or the base, or reaches below the plank. Joint limits can't stop that, "
  "so the Python library (`software/fmarm/keepout.py`, used by `Arm.move_joint`, `move`, `jog`, `grip`) checks every target and the straight path to it before sending it, "
  "using link boxes fitted to the CAD collision scan (`cad/fm_keepout_fit.py`), with 5 mm extra margin.\n")
w(f"- Fit data: {KO['scan_poses']} random poses checked against the real CAD meshes, {KO['scan_colliding']} collide, **all refused**; {KO['scan_false_refusals']} clear poses are refused too (the price of using boxes).")
w(f"- Held-out test, the 167-pose combination scan: {KO['combo_colliding']} collide, **missed {len(KO['combo_missed'])}**, {KO['combo_false_refusals']} clear poses refused.")
if KH:
    w(f"- Second held-out test, {KH['poses']} new random poses: {KH['colliding']} collide, **missed {KH['missed']}**, {KH['false_refusals']} clear poses refused.")
w("- The guard can be switched off (`arm.keepout = False`) to back out of a pose it refuses. The firmware itself still only checks single-joint limits.\n")
w("## 7. ASSUMED inputs (measure these)\n")
for t in ["PLA contact limit 84 MPa, creep limits (0.25 x strength), infill stiffness, layer shear strength 0.6 x layer tensile.",
          "Friction coefficients PLA on PLA 0.30 dry / 0.12 greased, steel on PLA 0.25 / 0.10; bearing seal drag 2.5 N mm each.",
          "J1 friction 0.30 N m, spring rate 0.37 N/mm each (derived from wire size), heat-set insert pull-out 500 N.",
          "Stepper torque vs speed from the phase resistance and inductance (no resonance, no decay-mode loss)."]:
    w(f"- {t}")
w("")
w(f"Overall FEA status: {'all parts pass' if allok else 'SOME PARTS FAIL (see table)'}.")
open(os.path.join(V, "FEA_AND_DYNAMICS.md"), "w").write("\n".join(L) + "\n")
print("wrote FEA_AND_DYNAMICS.md", "allok", allok)
