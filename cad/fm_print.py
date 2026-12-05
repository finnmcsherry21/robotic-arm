"""Print package: oriented STLs, printer-fit table, Bambu Studio user process presets and the print guide.
    python fm_print.py
Reads print_plan.PLAN (orientation etc.) and fm_build.shape (the same geometry as the STEPs)."""
import csv, json, math, os
import cadquery as cq
import fm_arm as A
import print_plan as PP
from fm_build import shape
from fm_lib import _orient

HERE = os.path.dirname(os.path.abspath(__file__)); REL = os.path.dirname(HERE)
PR = os.path.join(REL, "print"); STL = os.path.join(PR, "stl"); BAM = os.path.join(PR, "bambu")
BED = (256.0, 256.0, 256.0)          # P2S and A1 build volume (Bambu machine profiles, verified)
MARGIN = 5.0                         # wanted clearance to the bed edge for brim ears / skirt

# Bambu Studio user process presets. Keys checked against BambuStudio resources/profiles/BBL/process/fdm_process_common.json
PROFILES = {
    "STD":    dict(wall_loops="4", sparse_infill_density="20%", sparse_infill_pattern="gyroid", top_shell_layers="5", bottom_shell_layers="5"),
    "STRONG": dict(wall_loops="4", sparse_infill_density="40%", sparse_infill_pattern="gyroid", top_shell_layers="5", bottom_shell_layers="5"),
    "SOLID":  dict(wall_loops="4", sparse_infill_density="100%", sparse_infill_pattern="zig-zag", top_shell_layers="5", bottom_shell_layers="5"),
    "PULLEY": dict(wall_loops="3", sparse_infill_density="40%", sparse_infill_pattern="gyroid", top_shell_layers="5", bottom_shell_layers="5"),
    "GEAR":   dict(wall_loops="3", sparse_infill_density="100%", sparse_infill_pattern="zig-zag", top_shell_layers="5", bottom_shell_layers="5"),
}
PRINTERS = {"P2S": "0.20mm Standard @BBL P2S", "A1": "0.20mm Standard @BBL A1"}

def presets():
    os.makedirs(BAM, exist_ok=True)
    for pk, base in PRINTERS.items():
        for name, over in PROFILES.items():
            d = {"type": "process", "name": f"FM {name} @{pk}", "inherits": base, "from": "User", "instantiation": "true",
                 "seam_position": "aligned", "xy_hole_compensation": "0", "elefant_foot_compensation": "0"}
            d.update(over)
            if name in ("PULLEY", "GEAR"):
                d["seam_position"] = "back"      # then paint the seam onto a flange / off the teeth in Bambu Studio
            json.dump(d, open(os.path.join(BAM, f"FM_{name}_{pk}.json"), "w"), indent=2)

def printed_parts():
    used = sorted(set(p for _, p, _, _ in A.INST) | set(A.NOT_IN_ARM))
    return [p for p in used if A.PARTS[p]["kind"] == "printed"]

def qty(p):
    n = sum(1 for _, pn, _, _ in A.INST if pn == p)
    return PP.QTY_EXTRA.get(p, n) if n == 0 else n

def main():
    presets()
    os.makedirs(STL, exist_ok=True)
    rows = []
    for p in printed_parts():
        mat, prof, orient, sup, note = PP.PLAN[p]
        s = _orient(shape(p), orient)
        bb = s.BoundingBox()
        s = s.translate(cq.Vector(-(bb.xmin + bb.xmax) / 2, -(bb.ymin + bb.ymax) / 2, -bb.zmin))
        cq.exporters.export(cq.Workplane().add(s), os.path.join(STL, f"FM_{p}.stl"), tolerance=0.02, angularTolerance=0.1)
        dx, dy, dz = bb.xlen, bb.ylen, bb.zlen
        a, b = sorted((dx, dy), reverse=True)
        straight = a <= BED[0] - 2 * MARGIN and b <= BED[1] - 2 * MARGIN
        # best diagonal fit: rotate about z and take the smallest square that holds the footprint
        best = min((abs(dx * math.cos(t) ) + abs(dy * math.sin(t)), abs(dx * math.sin(t)) + abs(dy * math.cos(t)), t)
                   for t in [math.radians(k) for k in range(0, 91, 1)])
        rot_ok = max(best[0], best[1]) <= BED[0] - 2 * MARGIN
        fit = "yes" if straight else ("yes, rotated %d deg" % round(math.degrees(best[2])) if rot_ok else
              ("yes, tight (under 5 mm to the bed edge: no brim)" if a <= BED[0] - 1 and b <= BED[1] - 1 else "NO"))
        if dz > BED[2] - 1: fit = "NO (height)"
        rows.append(dict(part=p, qty=qty(p), material=mat, profile=prof, orientation=orient, support=sup,
                         x_mm=round(dx, 1), y_mm=round(dy, 1), z_mm=round(dz, 1), fits_P2S_A1=fit, note=note))
        print(p, fit, flush=True)
    with open(os.path.join(PR, "printer_fit.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    json.dump(rows, open(os.path.join(PR, "print_table.json"), "w"), indent=1)
    guide(rows)

GUIDE_HEAD = """# FM-6 print guide

**Printers:** Bambu P2S (main) and A1 (also fine). Both have a 256 x 256 x 256 mm bed, and every part below fits on either one.
**Start from** Bambu's "0.20mm Standard" process for your printer, then import the matching FM preset from print/bambu/ (File > Import > Import Configs).
The presets only change walls, infill, top/bottom layers and seam. They also set hole and elephant-foot compensation to 0, because the CAD already carries the fits and the bed-face chamfers.

## Before anything else
1. **Dry the PETG** (about 65 °C for 4-6 h in a filament dryer or the oven's lowest setting with the door ajar). Wet PETG strings and gives undersized holes.
2. **Print FM_calibration_coupon_inline first** (PLA, 4 mm, about 12 g). Check: a 6700 presses into the grip seat by hand and does not spin loose; the motor boss enters the pilot; the cam bore (print one in PETG too) slides onto the 5 mm D shaft with a firm push; a 3 mm pin presses in with a vice; the printed disc sector turns in the 5-lobe ring sector with no binding. If the sector turns freely with almost no play, print FM_ic_disc_snug instead of FM_ic_disc (about 50 instead of 71 arcmin of play).
3. **Print the other calibration coupons** (FM_calibration_coupon and FM_calibration_coupon_6807), one set in PLA and one in PETG, STRONG profile. Then check:
   - which 6802 / 608 / 6807 seat holds a bearing by hand-press without rocking (the CAD uses 24.05 for a snug 6802 and 23.95 for the grip seats);
   - which hex socket (+0.05 / +0.10 / +0.15) the printed hex peg slides into with no wobble (this sets the J2 spring-crank hex);
   - insert holes: press an M3 insert into each, using **225 °C for PLA and 245 °C for PETG** on the soldering iron. The CAD uses 4.0 mm.
   - teardrop vs round vs flat-top holes in the 14 mm wall: the horizontal holes in the arm use teardrops.
   - elephant-foot gauge: the first layer should not flare more than 0.2 mm.
   If a different size wins, tell me which, and I change one number in cad/fm_params.py and regenerate every STEP.
4. **Build one gearbox on a motor first** (plate 3), grease the lobes and pins, and turn it by hand: it should turn smoothly all the way round with no tight spot. Then print the other three.

## Parts
| Part | Qty | Material | Profile | Orientation (from the STEP) | Support | Size on bed (mm) | Notes |
|---|---|---|---|---|---|---|---|
"""
GUIDE_TAIL = """
Orientation key: "as-is" = as modelled; "flip" = upside down (180° about X); "x+90" etc. = rotated about that axis. The STLs in print/stl/ are already rotated and sitting on the bed, so just load them.

## Exceptions: parts that need extra care
- **Supports are needed only on**: base_drum (under the 6 floor lugs), upper_arm (~5 mm under the J2 hub), forearm (tree support under the hub), wrist_frame and wrist_yaw_body (small areas), turret_cheek_idle_J2 (encoder plate), spring_idler_bracket_low and the test caddy. Use "build plate only" so no support grows inside a bearing seat.
- **Pulleys and gears**: seam set to "back". In Bambu Studio, use the seam painting tool to put it on a flange, not on the teeth. 3 walls, so each tooth is solid perimeter.
- **Grip-fit seats** (cycloid discs, J1 post, input journals): SOLID profile. Don't change the infill; the thin ring around the bearing needs to be solid.
- **Motor brackets for J4 and J5 are PETG** because the motors run warm. The J2/J3 brackets are PLA at 1.2 A. If you raise J2/J3 above 1.3 A, print those in PETG too.
- **CP5 material swaps (from the stress analysis, docs/verification/FEA_AND_DYNAMICS.md)**: the gripper pinion and both gripper jaws are now **PETG** (their teeth had a safety factor of 1.5-1.8 in PLA, 2.2-2.6 in PETG). The J2 spring crank stays PLA but must be SOLID (100 % infill): it carries the spring pull all the time. Print the gearbox coupon again if you printed it before CP5: the disc pin holes are now 7.70-8.00 mm.
- **Inserts**: every part with heat-set inserts has at least 4 walls, so the insert melts into solid plastic.
- **Bridges**: the horizontal 608 seat and the jack/GX16 holes are flat-topped teardrops. A short bridge over them is normal; clean any droop with a 6 mm drill or a round file.
- **A1 notes**: the A1's bed-slinger motion can shake tall, thin prints. Print upper_arm, forearm and base_drum slower (Bambu "Silent" speed mode) and add brim ears if a corner lifts. Everything else prints the same.
- **PETG**: textured PEI plate, or glue stick on smooth PEI, so it releases cleanly.
"""

def guide(rows):
    out = [GUIDE_HEAD]
    for r in rows:
        out.append(f"| FM_{r['part']} | {r['qty']} | {r['material']} | {r['profile']} | {r['orientation']} | {r['support']} | "
                   f"{r['x_mm']} x {r['y_mm']} x {r['z_mm']} | {r['note']} |\n")
    out.append(GUIDE_TAIL)
    open(os.path.join(PR, "PRINT_GUIDE.md"), "w").write("".join(out))

if __name__ == "__main__":
    main()
