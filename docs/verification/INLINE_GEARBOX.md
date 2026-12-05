# Inline gearbox (CP6)

One gearbox for every joint J2–J5. It bolts straight onto the NEMA17 face, like the reference picture.

![on motor](../renders/inline_gearbox_on_motor.png) ![section](../renders/inline_gearbox_section.png)

| Item | Value |
|---|---|
| Ratio | 20:1 (21 printed ring lobes, 20-lobe discs) |
| Size | OD 41.0 mm (motor is 42.3 mm square), 32.6 mm tall above the motor face |
| Discs | 4 × 4 mm PLA at 100 % infill, cam lobes 0/180/180/0°. It is the same part every time: discs 2 and 3 go on turned 45° |
| Cam | PETG, pressed on the 5 mm D shaft and carried by the motor's own bearings |
| Bought parts per gearbox | 4× 6700ZZ (10×15×4), 1× 6706 (30×37×4), 8× 3×25 mm steel dowels |
| Lobe clearance | 0.16 mm (the repo checker needs ≥ 0.15 between printed parts) |
| Output pin clearance | 0.05 mm |
| Torque rating (lobes, PLA contact limit 84 MPa ASSUMED, one disc taking 1.2× its share) | 3.47 N·m |
| Output pins | 8.5 N·m on contact, 5.4 N·m on bending |
| Efficiency (model) | 0.66 greased, 0.53 dry |
| Play (lost motion) | ±71 arcmin (±1.2°), set by the 0.16 mm print clearance. The joint encoders close the loop on the output |

Generator: `cad/fm_inline_cycloid.py`. Check: `cad/fm_inline_check.py`, with results in `inline_gearbox.json`. Close-up renders: `cad/fm_inline_render.py`.

## Checks (all pass)

| Check | Result |
|---|---|
| Disc vs exact cycloid | 0.0015 mm max error. Lobe tip radius 1.03 mm (printable), no undercut, no loops |
| Walls in the disc | 1.29 mm at the hole-to-root spot, 1.47 mm at the hole-to-bearing spot |
| Motion sweep, 1 output turn (14 400 steps, all 4 discs) | Lobe gap is 0.160 mm the whole way and pin gap is 0.050 mm. Nothing jams, ratio 20.000 |
| 3D clash at 6 input angles | No overlaps except the intended press fits. Printed gaps: disc–ring 0.16, flange–housing 0.20, cam–housing 0.76 |
| Repo STEP checker | All gearbox STEPs and the motor+gearbox assembly pass |
| Fits | 6700 grip 14.95, 6706 seat 37.05, pin press 2.92, cam bore 5.05 (D flat), motor pilot 22.35. Coupon ladders cover each one |

## Torque per joint at 0.5 lb, full reach, arm level

These use CP5 masses, so they are conservative: the inline drives are lighter. Motor torque = holding torque × I / (√2 × rated I) × 20 × 0.66.

| Joint | Motor | Need (N·m) | Motor gives at 1.5 A | Margin | Stall vs gearbox rating |
|---|---|---|---|---|---|
| J2 | 17HS16 | 1.3 (6.8 minus 8 springs ≈ 5.5) | 3.13 | 2.4 | 3.13 / 3.47 → safe (1.11) |
| J3 | 17HS16 | 2.7 | 3.13 | **1.1, too low** | 1.11 |
| J4 | 17HS13 | 1.05 | 2.30 | 2.2 | 1.51 |
| J5 | 17HS13 | 0.38 | 2.30 | 6 | 1.51 |

**Stall:** at 1.5 A no motor can push the gearbox past its rating, so a crash slips the motor before it damages the lobes. The firmware's follow-error trip (3° on J1–J3, 4° on J4/J5) stops motion when it slips.

**J3 is the limit.** A 41 mm gearbox can't hold 0.5 lb at full level reach with the usual 1.5× margin. Fixes, cheapest first:
1. A J3 counterbalance spring referenced to the turret (about 1–1.5 N·m)
2. Keep 0.5 lb inside about 80 % reach
3. Run J3 at 2.0 A with a fan on the drivers (margin 1.5, but stall then exceeds the lobe rating)

## Cost (gearbox parts for 4 joints)

| Part | Qty | Price |
|---|---|---|
| 6700ZZ 10-pack × 2 | 16 | $16.64 (https://www.harfington.com/products/p-1837223) |
| 6706-2RS 2-pack × 2 | 4 | $16.14 (https://www.harfington.com/products/p-1912451) |
| 3×25 mm dowels, 50 pcs | 32 | $8.16 (https://shop.com/products/8964227694841/50pcs-dowel-pins-m3-3mm-x-25mm-stainless-steel-shelf-support-peg-pin) |
| The 6802 10-pack is no longer needed (3 used, 8 owned) | | −$9.44 |
| **Net** | | **+$31.50** |

To get under +$20, replace the 6706 with a printed PETG bushing (−$16.14 → +$15.36). That adds friction and wear, so try the 6706 version first.

## Print first

1. `FM_ic_coupon.step` (PLA, 12 g). Fit a 6700, a motor boss, 3 mm pins (pick 2.88/2.92/2.96), the 5 mm D shaft (pick 5.00/5.05/5.10), and a printed disc against the 5-lobe ring sector.
2. One full gearbox on a spare motor. Turn it by hand: it should be smooth, with no tight spot over a full output turn.
