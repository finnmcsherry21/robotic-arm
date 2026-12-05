"""Plate list: groups the printed parts (with quantities) onto 256 x 256 mm plates, one material + profile per plate,
using a simple shelf packing of each part's bounding box (5 mm spacing). Reads ../print/print_table.json (fm_print.py).
    python fm_plates.py -> ../print/PLATES.md, ../print/plates.json"""
import json, os
HERE = os.path.dirname(os.path.abspath(__file__)); PR = os.path.join(os.path.dirname(HERE), "print")
BED, GAP = 256.0 - 10.0, 5.0          # 5 mm edge margin each side
rows = json.load(open(os.path.join(PR, "print_table.json")))
items = []
for r in rows:
    if r["part"].startswith("calibration_coupon"): continue   # own first plates
    mats = ["PLA", "PETG"] if r["material"] == "PLA/PETG" else [r["material"]]
    for m in mats:
        for k in range(int(r["qty"])):
            a, b = sorted((r["x_mm"], r["y_mm"]), reverse=True)
            items.append(dict(part=r["part"], mat=m, prof=r["profile"], w=a, d=b, h=r["z_mm"], support=r["support"]))
plates = []
for key in sorted({(i["mat"], i["prof"]) for i in items}):
    group = sorted([i for i in items if (i["mat"], i["prof"]) == key], key=lambda i: (-i["d"], -i["w"]))
    open_plates = []
    for it in group:
        placed = False
        for p in open_plates:
            for sh in p["shelves"]:                       # existing shelf with room
                if it["d"] <= sh["d"] and sh["x"] + it["w"] <= BED:
                    sh["x"] += it["w"] + GAP; p["parts"].append(it["part"]); placed = True; break
            if not placed and p["y"] + it["d"] <= BED:   # new shelf
                p["shelves"].append(dict(d=it["d"], x=it["w"] + GAP)); p["y"] += it["d"] + GAP; p["parts"].append(it["part"]); placed = True
            if placed: break
        if not placed:
            open_plates.append(dict(mat=key[0], prof=key[1], shelves=[dict(d=it["d"], x=it["w"] + GAP)], y=it["d"] + GAP, parts=[it["part"]]))
    plates += open_plates
md = ["# Plate list\n", "Plates are 256 x 256 mm (P2S and A1). Each plate is one material and one profile, so one preset per plate. The packing is a simple estimate; Bambu Studio's Arrange (A key) usually fits more.\n",
      "| Plate | Material | Profile (preset) | Parts |", "|---|---|---|---|",
      "| 1 | PLA | STRONG (FM_STRONG) | FM_calibration_coupon_inline (print first: gearbox fits) + FM_calibration_coupon + FM_calibration_coupon_6807 |",
      "| 2 | PETG | STRONG (FM_STRONG) | FM_calibration_coupon + FM_calibration_coupon_6807 (PETG fits: cam bore, flange) |",
      "| 3 | PLA + PETG | SOLID | one test gearbox: 1 FM_ic_housing, 4 FM_ic_disc, 1 FM_ic_cam (PETG), 1 FM_ic_flange (PETG); build it on a motor before printing the other three |"]
n = 4
for p in plates:
    from collections import Counter
    c = Counter(p["parts"])
    md.append(f"| {n} | {p['mat']} | {p['prof']} (FM_{p['prof']}) | " + ", ".join(f"FM_{k}" + (f" x{v}" if v > 1 else "") for k, v in c.items()) + " |"); n += 1
open(os.path.join(PR, "PLATES.md"), "w").write("\n".join(md) + "\n")
json.dump(plates, open(os.path.join(PR, "plates.json"), "w"), indent=1, default=str)
print(f"{n-1} plates")
