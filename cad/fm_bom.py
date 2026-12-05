"""BOM: purchases (within the $100 budget), owned parts used (counts from the CAD), fasteners and inserts (counts by joint),
printed parts (from the print plan). Merges ../bom/electrical_additions.csv if the electrical worker has written it.
    python fm_bom.py -> ../bom/FM_BOM.csv, ../bom/BOM.md"""
import csv, os
from collections import Counter
import fm_arm as A
import print_plan as PP

HERE = os.path.dirname(os.path.abspath(__file__)); REL = os.path.dirname(HERE); BOMD = os.path.join(REL, "bom")
cnt = Counter(p for _, p, _, _ in A.INST)

# status, item, spec/part number, qty required, qty owned, qty to buy, unit $, supplier, url, note
BUY = [
    ("Stepper motor (J4, J5)", "StepperOnline 17HS13-1334S, 22 N·cm, 1.33 A", 2, 0, 2, 8.72, "StepperOnline",
     "https://www.omc-stepperonline.com/nema-17-bipolar-1-8deg-22ncm-31oz-in-1-33a-2-8v-42x42x34mm-4-wires-17hs13-1334s", "short motors for the wrist; Finn's 3x 17HS16 run J1-J3"),
    ("Bearing 6802-2RS 15x24x5, 10-pack", "6802-2RS", cnt["Bearing_6802"], 8, 10, 0.944, "Harfington", "https://www.harfington.com/products/p-1456271", "pack of 10 ($9.44)"),
    ("E-stop 22 mm latching, 1NO+1NC", "22 mm mushroom", 1, 0, 1, 7.35, "Harfington", "https://www.harfington.com/products/p-1105166", ""),
    ("GX16-8 aviation connector pair", "GX16-8, solder cups", 1, 0, 1, 6.80, "Harfington", "https://www.harfington.com/products/p-1375237", "no crimper needed"),
    ("Extension springs 1.2 x 10 x 115 mm, 8-pack", "Harfington p-2034922", 4, 0, 8, 1.335, "Harfington", "https://www.harfington.com/products/p-2034922", "4 used, 4 spare (a 5th can raise J2 preload)"),
    ("M3x8 socket head screws, 100 pcs", "Uxcell 12.9 alloy steel", 51, 20, 100, 0.0682, "Harfington", "https://www.harfington.com/products/p-1031341", "you own 20; the design needs 51 ($6.82 pack)"),
    ("AS5600 encoder, 2-pack", "AS5600 + magnet", 5, 4, 2, 2.53, "eBay", "https://www.ebay.com/itm/114471842333", "5 joints, you own 4"),
    ("TCA9548A I2C multiplexer", "TCA9548A breakout", 1, 0, 1, 1.65, "eBay", "https://www.ebay.com/itm/254313983276", "all AS5600s share one address"),
    ("TTL-RS485 module, auto direction", "MAX485-type auto-flow", 2, 0, 2, 1.90, "esp32s.com",
     "https://esp32s.com/product/ttl-turn-to-rs485-module-485-to-serial-uart-level-mutual-conversion-hardware-automatic-flow-control-3-3v-5v-power-supply-module/", ""),
    ("Cat6 patch cable 5 ft", "24 AWG stranded copper", 3, 0, 3, 2.34, "Bridge Wholesale", "https://bridgewholesale.com/products/5ft-cat-6-patch-cable", "1 arm cable + 2 cut for extensions"),
    ("Solder 63/37 rosin core 0.8 mm", "", 1, 0, 1, 8.99, "Amazon", "https://www.amazon.com/dp/B075WB98FJ", "tracker says you need solder"),
    ("Pine board 1x12 x 3 ft", "cut to 450 mm", 1, 0, 1, 6.39, "Menards",
     "https://www.menards.com/main/building-materials/lumber-boards/boards/1-x-12-standard-pine-board/1031394/p-1444422482108-c-13115.htm", "plank; through-bolted with M4x30 (drill)"),
    ("DC panel jack 5.5 x 2.5 mm, 5-pack", "E-outstanding DC-099, 30 V 10 A, 11 mm hole", 1, 0, 5, 1.598, "Amazon",
     "https://www.amazon.com/outstanding-5-Pack-Threaded-Connector-Adapter/dp/B07C4F7BP5", "matches the Mean Well 5.5x2.5 plug; your pigtail is 2.1 mm with 5 in of wire"),
]
OWNED = [  # item, qty required, qty owned, note
    ("Stepper 17HS16-2004S (J1-J3)", 3, 3, ""), ("Bearing 6807 35x47x7", cnt["Bearing_6807"], 2, "turret"),
    ("Bearing 608 8x22x7", cnt["Bearing_608"], 5, "J4/J5 idle"), ("Steel pin 6x30", cnt["Pin_6x30"], 25, "4 per reducer + axle"),
    ("GT2 20T pulley 5 mm bore", cnt["Pulley_GT2_20T_owned"], 8, ""), ("MG996R servo", cnt["Servo_MG996R"], 8, "J6 + gripper"),
    ("GT2 closed belts 280/300/200/158/122 mm", 5, 8, "J1 280, J2 300, J3 200, J4 158, J5 122"),
    ("V-153-1C25 limit switch", cnt["Switch_V153"], 10, "J1 pair modelled; J2/J3 per wiring docs"),
    ("AS5600 magnets 5x2", cnt["Magnet_5x2_diametric"], 4, "come with the encoders (+2 with the new pack)"),
]
FAST = [  # size, qty, owned, where
    ("M3x8 SHCS", 51, 20, "motors 20, boss ring 3, clamp ring 3, Mega 5, top idler bracket 2 (CP3) + low 1, gripper pads 4 + J6 servo ears 2 (self-tap), CP4 shells 8 + drum band 3 (self-tap)"),
    ("M3x12 SHCS", 20, 20, "drum lugs 6, J4/J5 housing backs 8, control-box lid 4, J3 encoder bracket 2"),
    ("M3x16 SHCS", 19, 20, "J1 120T pulley 6, motor brackets 8, J2 cheeks to deck 5"),
    ("M3x18 SHCS", 12, 20, "spring anchor 2, CP5: J3 + J4 drive cheeks to their links 8, J5 cheek to the wrist frame 2"),
    ("M3x20 SHCS", 15, 20, "reducer flange to link hubs (4+4+4+3)"),
    ("M3x30 SHCS", 8, 20, "J2/J3 housing lugs"),
    ("M4x30 SHCS", 6, 35, "base to plank"), ("M4x35 SHCS + nut", 4, 15, "plank feet"), ("M4x14 SHCS", 4, 20, "turret post"),
    ("M4x20 SHCS + nut", 3, 20, "2 cable idlers + crank cable post"),
    ("M3x4 insert (4.2 OD)", 14, 30, "deck 6 (CP3: top idler bracket now 2), J4/J5 housing back walls 8"),
    ("M3x6 insert", 25, 30, "J2/J3 cheek lugs 8, flanges 15, J3 encoder 2"),
    ("M3x8 insert", 20, 30, "floor 6, Mega 5, turret hub 6, post 3"),
    ("M3x10 insert", 29, 30, "motor brackets 8, control box 4, anchor 2, J2 cheek edges 5, CP5: upper-arm 4 + forearm 4 bridges, J5 cheek edge 2"),
    ("M4x10 insert", 10, 22, "floor 6, drum post 4"),
]

def main():
    os.makedirs(BOMD, exist_ok=True)
    rows = []
    for item, spec, req, own, buy, unit, sup, url, note in BUY:
        rows.append(dict(status="BUY", item=item, spec=spec, qty_required=req, qty_owned=own, qty_to_buy=buy, unit_usd=round(unit, 4),
                         cost_usd=round(unit * buy, 2), supplier=sup, url=url, note=note))
    for item, req, own, note in OWNED:
        rows.append(dict(status="OWNED", item=item, spec="", qty_required=req, qty_owned=own, qty_to_buy=0, unit_usd=0, cost_usd=0, supplier="owned", url="", note=note))
    for item, req, own, note in FAST:
        rows.append(dict(status="OWNED" if own >= req else "BUY", item=item, spec="Kwokker/VGBUY/INCLY kits", qty_required=req, qty_owned=own,
                         qty_to_buy=0, unit_usd=0, cost_usd=0, supplier="owned", url="", note=note + ("" if own >= req else " (covered by the M3x8 pack)")))
    ext = os.path.join(BOMD, "electrical_additions.csv")
    if os.path.exists(ext):
        for r in csv.DictReader(open(ext)):
            q = int(float(r["qty"])); u = float(r["unit_usd"])
            rows.append(dict(status="BUY", item=r["part"], spec=r["part_number"], qty_required=q, qty_owned=0, qty_to_buy=q, unit_usd=u,
                             cost_usd=round(float(r["total_usd"]), 2), supplier=r["supplier"], url=r["url"],
                             note=(r["needed_for"] + " [electrical_additions.csv]")))
    for p in sorted(set(cnt) | set(A.NOT_IN_ARM)):
        if A.PARTS[p]["kind"] != "printed": continue
        mat, prof, orient, sup, note = PP.PLAN[p]
        q = cnt.get(p, 0) or PP.QTY_EXTRA.get(p, 1)
        rows.append(dict(status="PRINT", item=f"FM_{p}", spec=f"{mat}, {prof}", qty_required=q, qty_owned=0, qty_to_buy=0, unit_usd=0, cost_usd=0,
                         supplier="print", url="", note=f"step/parts/FM_{p}.step; {orient}; support {sup}"))
    with open(os.path.join(BOMD, "FM_BOM.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    tot = sum(r["cost_usd"] for r in rows if r["status"] == "BUY" and isinstance(r["cost_usd"], (int, float)))
    md = ["# FM-6 bill of materials\n", f"**Purchases: ${tot:.2f} before shipping and tax** (budget $100, not counting the 24 V power brick and the control-box enclosure). "
          "The Harfington items come to $41.09, over the $20 free-shipping line. Shipping on the other sellers (StepperOnline, eBay, Amazon, Menards, Bridge Wholesale, Digi-Key) wasn't checked.\n",
          "| To buy | Spec | Need | Own | Buy | Cost | Where |", "|---|---|---|---|---|---|---|"]
    for r in rows:
        if r["status"] == "BUY" and r["cost_usd"]:
            md.append(f"| {r['item']} | {r['spec']} | {r['qty_required']} | {r['qty_owned']} | {r['qty_to_buy']} | ${r['cost_usd']:.2f} | {r['supplier']} ({r['url']}) |")
    md += ["", f"**Over budget by ${tot-100:.2f} before shipping.** Ways to get under $100, smallest change first (Finn picks):",
           f"1. Borrow solder instead of buying it (-$8.99, which leaves ${tot-8.99:.2f}). This is the only single cut that gets under $100.",
           "2. Skip the 2 female headers and solder the 5th A4988 straight to the proto board (-$1.16). That makes the driver harder to swap.",
           "3. Shipping: the three Digi-Key items ($3.80) are a separate order and add Digi-Key's shipping. Their 1 A / 3 A ATO blade fuses are a common size, so an auto-parts store may stock them instead.",
           "Nothing structural was cut to fit the budget."]
    md += ["", "Outside the $100: Mean Well GST120A24-P1M 24 V 5 A brick (https://www.ebay.com/itm/820112446886) and the printed control box.", "",
           "Dropped since CP2: belts (yours fit), A4988 heatsinks (yours have them), wood screws (through-bolted instead).", "",
           "## Owned parts used", "| Item | Need | Own |", "|---|---|---|"]
    md += [f"| {r['item']} | {r['qty_required']} | {r['qty_owned']} |" for r in rows if r["status"] == "OWNED"]
    md += ["", "## Printed parts", "| Part | Material / profile | Qty | Notes |", "|---|---|---|---|"]
    md += [f"| {r['item']} | {r['spec']} | {r['qty_required']} | {r['note']} |" for r in rows if r["status"] == "PRINT"]
    open(os.path.join(BOMD, "BOM.md"), "w").write("\n".join(md) + "\n")
    print(f"total ${tot:.2f}, rows {len(rows)}, electrical merged: {os.path.exists(ext)}")

if __name__ == "__main__":
    main()
