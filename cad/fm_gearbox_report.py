"""Writes docs/verification/GEARBOX_VERIFICATION.md from docs/verification/gearbox/gearbox_results.json."""
import json, os, math, sys
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
from fm_params import *
V = os.path.join(HERE, "..", "docs", "verification"); G = os.path.join(V, "gearbox")
R = json.load(open(os.path.join(G, "gearbox_results.json")))
f = lambda x, n=3: f"{x:.{n}f}"
ok = lambda b: "PASS" if b else "FAIL"
L = []
w = L.append
w("# FM-6 gearbox verification (CP5)\n")
w("Every number below comes from `cad/fm_gearbox_check.py`, which reads the same B-rep the STEP files are written from, samples its edges "
  "(2-4 um spacing), compares them with the analytic curves, and runs rigid 2-D kinematic simulations. Raw results: "
  "`docs/verification/gearbox/gearbox_results.json`. Plots are in `docs/verification/gearbox/`. Re-run: "
  "`venv/bin/python cad/fm_gearbox_check.py && venv/bin/python cad/fm_gearbox_report.py` "
  f"(full run {R['runtime_s'] / 60:.0f} min on the build box).\n")
w("Rigid means no part deflects and every printed surface is exactly at its CAD size. Section 5 adds print tolerance.\n")
# ---------------------------------------------------------------- summary
cl, cs = R["cycL"], R["cycS"]; J6 = R["gears"]["J6"]; GR = R["gears"]["gripper"]
w("## 1. Summary\n")
w("| item | check | result | status |\n|---|---|---|---|")
for k, c in (("L", cl), ("S", cs)):
    s = c["sim"]["disc1"]
    w(f"| cyc{k} ({'/'.join(c['joints'])}) profile | CAD disc vs analytic curve <= 0.010 mm | {c['cad_vs_analytic_max'] * 1000:.1f} um | {ok(c['profile_within_0.01'])} |")
    w(f"| cyc{k} undercut | offset Rr + clearance < smallest convex radius of the pin-centre trochoid | {f(c['disc_offset'])} < {f(c['trochoid_rho_min_convex'])} mm (margin {f(c['undercut_margin'])}) | {ok(c['no_undercut'])} |")
    w(f"| cyc{k} printable lobe tip | smallest convex radius of the final disc profile >= 1.0 mm (0.4 mm nozzle; no near-cusp) | {f(c['profile_rho_min_convex'])} mm (lambda {f(c['lambda_'])}) | {ok(c['profile_rho_min_convex'] >= 1.0)} |")
    w(f"| cyc{k} interference | min gap over one output turn, every disc, lobes and output pins | lobes {f(min(c['sim'][d]['min_lobe_gap_nominal'] for d in c['sim'] if d.startswith('disc')), 4)} mm, pins {f(min(c['sim'][d]['min_pin_hole_gap'] for d in c['sim'] if d.startswith('disc')), 4)} mm | {ok(not any(c['sim'][d]['interference'] for d in c['sim'] if d.startswith('disc')))} |")
    w(f"| cyc{k} ratio | simulated vs nominal {c['ratio_nominal']}:1 | {s['ratio_sim']:.6f}:1 | {ok(abs(s['ratio_sim'] - c['ratio_nominal']) < 1e-4)} |")
    cd = c['clash_3d_min_distance']; pr = {a: b for a, b in cd.items() if not a.endswith('-pins') and not a.startswith('pins-')}; st = {a: b for a, b in cd.items() if a not in pr}
    # CP5: printed-printed pairs keep the repo's 0.15 mm gap; the disc-to-steel-pin pairs are a pin fit (CYC_PIN_CLR, 0.10 mm radial, coupon-tuned)
    w(f"| cyc{k} 3-D clash | all moving pairs over one input turn (36 steps), min distance: printed pairs >= 0.15, disc to steel pin >= {CYC_PIN_CLR:.2f} | printed {min(pr.values()):.3f} mm, pins {min(st.values()):.3f} mm | {ok(min(pr.values()) > 0.15 - 1e-3 and min(st.values()) > CYC_PIN_CLR - 1e-3)} |")
cl2 = cl["sim"]
w(f"| cycL two-disc phasing | disc 2 = disc 1 half an input turn later (gap traces) | max difference {cl2['phasing_max_gap_difference']:.1e} mm | {ok(cl2['phasing_ok'])} |")
bl = R["belts"]
w(f"| belts J1-J5 | owned loop, integer teeth, exact centre, >= 6 teeth in mesh | all owned, all integer, length error <= {max(abs(b['length_err']) for b in bl):.1e} mm, min {min(b['teeth_in_mesh'] for b in bl):.2f} teeth | {ok(all(b['owned'] and b['teeth_integer'] and b['gates_ok'] for b in bl))} |")
g2 = R["gt2_profile"]
w(f"| GT2 groove | CAD through the GT2 reference points, OD = PD - 0.508, belt tooth fits | points {max(g['reference_points_to_cad_max'] for g in g2) * 1000:.1f} um, OD error {max(g['od_arc_err'] for g in g2) * 1000:.2f} um, tooth fits all sizes | {ok(all(g['belt_tooth_fits'] for g in g2))} |")
inv = R["involute"]
w(f"| involute 38/46/54T | CAD flank vs exact involute | <= {max(v['cad_vs_involute_max'] for v in inv.values()) * 1000:.1f} um; no undercut (z >= 17.1) | {ok(all(not v['undercut'] for v in inv.values()))} |")
w(f"| J6 54:46 mesh | backlash 0.15-0.30 mm (normal), contact ratio > 1.2, no interference over +/-60 deg | normal {f(J6['backlash_normal_sim_mean'])} mm (circular {f(J6['backlash_circ_sim_min'])}), CR {f(J6['contact_ratio_analytic'], 2)} (sim {f(J6['contact_ratio_sim'], 2)}), min gap {f(J6['min_gap_nominal'], 4)} | {ok(not J6['interference'] and J6['contact_ratio_analytic'] > 1.2)} (backlash: see 4.2) |")
CP = J6.get("carrier_part")
if CP:
    w(f"| J6 carrier part | the 46T teeth on the real j6_carrier STEP (section at mid-face) vs the exact gear | {CP['teeth_complete']} of {CP['teeth_expected']} teeth complete, max deviation {max(CP['part_to_exact_max_mm'], CP['exact_to_part_max_mm']) * 1000:.1f} um | {ok(CP['ok'])} |")
w(f"| gripper rack | same, over the full 5-45 mm jaw travel | normal {f(GR['backlash_circ_sim_min'] * math.cos(math.radians(20)))} mm (along the rack {f(GR['backlash_circ_sim_min'])}), CR {f(GR['contact_ratio_analytic'], 2)} (sim {f(GR['contact_ratio_sim'], 2)}), min gap {f(GR['min_gap_nominal'], 4)} | {ok(not GR['interference'] and GR['contact_ratio_analytic'] > 1.2)} (backlash: see 4.2) |")
w("")
# ---------------------------------------------------------------- cycloid
w("## 2. Cycloidal reducers (J2, J3: size L, two discs; J4, J5: size S, one disc)\n")
w("Profile: the standard equidistant (offset) cycloid, in the disc frame (t = 0..2 pi):\n")
w("    psi = atan2(sin((1 - N) t), R / (E N) - cos((1 - N) t))")
w("    x = R cos t - Rr' cos(t + psi) - E cos(N t)")
w("    y = -R sin t + Rr' sin(t + psi) + E sin(N t),   Rr' = Rr + clearance\n")
w("### 2.1 Parameters\n")
w("| parameter | cycL (J2, J3) | cycS (J4, J5) |\n|---|---|---|")
rows = [("ring pin circle R (mm)", "R"), ("ring lobe radius Rr (mm)", "Rr"), ("eccentricity E (mm)", "E"), ("ring lobes N", "N"), ("disc lobes N - 1", "lobes"),
        ("ratio (fixed ring)", "ratio_nominal"), ("equidistant clearance (mm)", "equidistant_clearance"), ("disc offset Rr' (mm)", "disc_offset"),
        ("shortening coefficient lambda = E N / R", "lambda_"), ("discs", "ndisc"), ("disc thickness (mm)", "disc_t"), ("output pins", "pins"),
        ("output pin diameter (mm, steel)", "pin_d"), ("output pin circle radius (mm)", "pin_circle_r"), ("disc hole diameter (mm) = 6 + 2E + 2 x pin clearance", "disc_hole_d"),
        ("min convex radius of the pin-centre trochoid (mm)", "trochoid_rho_min_convex"), ("undercut margin (mm)", "undercut_margin"),
        ("min convex / concave radius of the final profile (mm)", None), ("profile is a simple closed curve", "profile_simple"),
        ("disc 6802 seat (mm, measured on the B-rep)", "disc_seat_d")]
for lab, k in rows:
    if k is None:
        w(f"| {lab} | {f(cl['profile_rho_min_convex'])} / {f(cl['profile_rho_min_concave'])} | {f(cs['profile_rho_min_convex'])} / {f(cs['profile_rho_min_concave'])} |"); continue
    a, b = cl[k], cs[k]
    fm = (lambda v: f(v, 4) if isinstance(v, float) else str(v))
    w(f"| {lab} | {fm(a)} | {fm(b)} |")
w("")
w("No undercut: the profile is the trochoid offset inward by Rr'; it would cusp where the trochoid's convex radius of curvature drops below Rr'. "
  "Both sizes keep a margin (table), lambda < 1 (curtate), and the offset curve is a simple closed loop.\n")
w("Printable lobe tip: the margin is also the smallest convex radius left on the disc lobe tip. CP4 first had cycL at Rr 2.5, E 0.90 "
  "(lambda 0.836): a 0.19 mm tip radius, a near-cusp that a 0.4 mm nozzle can't print. The tip would round off by an uncontrolled amount "
  "and carry a high contact stress. cycL is now Rr 2.25, E 0.80 (lambda 0.743, like cycS at 0.750), with a 1.06 mm tip radius. Housing, "
  "R 28, N 26 / 25:1, bearings, output pins, pin circle and the 0.16 mm clearances are unchanged, and the disc pin holes shrink "
  "8.12 -> 7.92 mm (thicker walls).\n")
w("### 2.1a Lobe load and contact stress (estimate)\n")
w("Blanche & Yang load share with no clearance: F(phi) = 4 T / (E N^2) sin(phi), split over the discs (cycL: 60 % on one disc). "
  "Hertz line contact over the 6 mm disc between the lobe (Rr) and the disc profile at the same point, PLA on PLA (E* = 2.0 GPa). "
  "The torque used is the motor's stall-limited output (fm_mass: J2 8.5 N m, J4 2.5 N m), so this is the worst case. With clearance "
  "fewer lobes share the load, so treat the absolute numbers as an estimate and the old/new comparison as the result.\n")
w("| | cycL old (Rr 2.5, E 0.90) | cycL now (Rr 2.25, E 0.80) | cycS |\n|---|---|---|---|")
LLo = dict(F_max_N=33.53, hertz_max_MPa=132.96, tip_hertz_at_10pct_Fmax_MPa=45.28)   # same function on the old parameters
LLn, LLs = cl["lobe_load"], cs["lobe_load"]
w(f"| peak lobe force (N) | {LLo['F_max_N']:.1f} | {LLn['F_max_N']:.1f} | {LLs['F_max_N']:.1f} |")
w(f"| peak contact stress (MPa) | {LLo['hertz_max_MPa']:.0f} | {LLn['hertz_max_MPa']:.0f} | {LLs['hertz_max_MPa']:.0f} |")
w(f"| lobe tip stress at 10 % of peak force (MPa) | {LLo['tip_hertz_at_10pct_Fmax_MPa']:.0f} | {LLn['tip_hertz_at_10pct_Fmax_MPa']:.0f} | {LLs['tip_hertz_at_10pct_Fmax_MPa']:.0f} |")
w("\nA smaller E raises the lobe force by 12.5 % (F is proportional to 1/E), but the flanks are much less sharply curved, so the peak "
  "contact stress drops 44 %. Motor sizing is unchanged: the ratio, efficiency assumption and output torque are the same. Even the new "
  "peak is near PLA's compressive strength at stall, and it falls with the square root of the torque (J2 at its 7.5 N m working load: "
  f"about {LLn['hertz_max_MPa'] * (7.49 / 8.5) ** 0.5:.0f} MPa). Print the discs and the ring at 100 % infill, as the print plan says.\n")
w("### 2.2 CAD disc vs the analytic curve\n")
w("| size | CAD to curve, max | curve to CAD, max | limit |\n|---|---|---|---|")
for k, c in (("L", cl), ("S", cs)):
    w(f"| cyc{k} | {c['cad_vs_analytic_cad_to_curve'] * 1000:.2f} um | {c['cad_vs_analytic_curve_to_cad'] * 1000:.2f} um | 10 um |")
w("\nThe disc outline is 100 B-spline segments (one per quarter lobe), each through 25 exact points of the equation. "
  "Deviation plots: `gearbox/cycL_profile.png`, `gearbox/cycS_profile.png`.\n")
w("![cycL profile](gearbox/cycL_profile.png)\n")
w("### 2.3 Kinematic simulation (one full output revolution = 25 input turns)\n")
w("Ring lobes are exact circles at the CAD positions; the disc is the sampled CAD outline; output pins are 6.000 mm circles on the flange "
  "pin circle; disc holes are circles fitted to the CAD. Disc centre at E at the input angle, disc rotation -input/25. "
  "Gaps every 0.5 deg of input (18,000 steps); backlash, contacts and pressure angle every 2 deg (4,500 steps). "
  "Lost motion: with the input held, the disc (or flange) is turned each way until first contact (root-found to 1e-10 rad).\n")
w("| result | cycL disc 1 | cycL disc 2 | cycS disc |\n|---|---|---|---|")
d1, d2, ds = cl["sim"]["disc1"], cl["sim"]["disc2"], cs["sim"]["disc1"]
for lab, k, n in [("min disc-to-lobe gap (mm)", "min_lobe_gap_nominal", 4), ("max of the min gap over the cycle (mm)", "max_of_min_lobe_gap", 4),
                  ("min pin-to-hole gap (mm)", "min_pin_hole_gap", 4), ("interference", "interference", 0), ("simulated ratio", "ratio_sim", 6),
                  ("transmission error, peak-peak (arcsec)", "transmission_error_arcsec", 1),
                  ("lost motion from the lobes (arcmin, mean / max)", ("lobe_lost_motion_arcmin_mean", "lobe_lost_motion_arcmin_max"), 1),
                  ("lost motion from the output pins (arcmin, mean / max)", ("pin_lost_motion_arcmin_mean", "pin_lost_motion_arcmin_max"), 1),
                  ("loaded lobes within 0.01 mm after take-up (min / mean)", ("contacts_rigid_min", "contacts_rigid_mean"), 1),
                  ("loaded lobes within 0.05 mm (min / mean)", ("contacts_50um_min", "contacts_50um_mean"), 1),
                  ("pressure angle of loaded lobes (deg, min / mean)", ("pressure_angle_min", "pressure_angle_mean"), 1)]:
    def cell(d):
        if isinstance(k, tuple): return f"{d[k[0]]:.{n}f} / {d[k[1]]:.{n}f}" if isinstance(d[k[0]], float) else f"{d[k[0]]} / {d[k[1]]:.{n}f}"
        v = d[k]; return str(v) if isinstance(v, bool) else f"{v:.{n}f}"
    w(f"| {lab} | {cell(d1)} | {cell(d2)} | {cell(ds)} |")
w(f"\nTwo-disc phasing (cycL): disc 2 sits at -E turned 180 deg (12.5 lobes). Its gap trace equals disc 1's half an input turn later to "
  f"{cl['sim']['phasing_max_gap_difference']:.1e} mm, so the discs are exactly opposed and the cam forces cancel. "
  f"Output lost motion with both discs and the shared pins: {cl['sim']['output_lost_motion_both_discs_arcmin_mean']:.1f} arcmin mean.\n")
w("![cycL simulation](gearbox/cycL_sim.png)\n\n![cycS simulation](gearbox/cycS_sim.png)\n")
w("### 2.4 3-D clash check over one input turn\n")
w("Journal and front piece turn with the input, discs translate and turn, flange and pins turn with the output (36 steps, OCC exact distance). "
  "Bearings are not in the list: they are the intended press or snug fits of 2.5.\n")
w("| pair | cycL min (mm) | cycS min (mm) |\n|---|---|---|")
keys = sorted(set(cl["clash_3d_min_distance"]) | set(cs["clash_3d_min_distance"]))
for k in keys:
    w(f"| {k} | {cl['clash_3d_min_distance'].get(k, '-')} | {cs['clash_3d_min_distance'].get(k, '-')} |")
w("")
w("### 2.5 Bearing and pin fits vs the coupons and the DFP rules\n")
w("| fit | CAD (mm) | part | ring turns vs load? | coupon steps | DFP | class |\n|---|---|---|---|---|---|---|")
for r in R["fits"]:
    w(f"| {r['fit']} | {r['cad']} | {r['part']} | {r['ring_turns']} | {', '.join(str(x) for x in r['coupon'])} | {r['dfp']} | {r['class_']} |")
w("\nEccentric bearings: the cam load turns with the inner ring (stationary relative to it), so the cam is snug (15.00) and the disc grips "
  "the outer ring (23.95, DFP T17). The keyed front hex (8.6 A/F, one corner cut) fits one way only, which fixes eccentric 2 at 180 deg; "
  "its socket keeps a 1.40 mm wall to the -E eccentric surface.\n")
# ---------------------------------------------------------------- belts
w("## 3. GT2 belts\n")
w("| joint | owned belt (mm) | teeth | pulleys | ratio | exact centre (mm) | wrap on 20T | teeth in mesh | tension slot | loop change over the slot (mm) | belt / pulley width |\n|---|---|---|---|---|---|---|---|---|---|---|")
for b in bl:
    w(f"| {b['joint']} | {b['belt']} | {int(b['teeth'])} | {b['z_motor']}T / {b['z_driven']}T | {b['ratio']:.2f} | {b['centre_exact']:.4f} | {b['wrap_small_deg']:.1f} deg | {b['teeth_in_mesh']:.2f} | +/-2 mm | {b['belt_length_range'][0]:+.2f} / {b['belt_length_range'][1]:+.2f} | 6 / {b['pulley_band']:.1f} |")
w("\nCentre distance is solved from the exact open-belt length L = 2C cos(b) + pi (D + d) / 2 + b (D - d), sin(b) = (D - d) / 2C (CP4: was the "
  "closed-form approximation, 0.23 mm long on J1). The motor brackets sit at the exact value with +/-2 mm slots, so every loop can be "
  "fitted slack and tensioned. Gates' rule is >= 6 teeth in mesh on the small sprocket (DFP T24): J1 is the tightest.\n")
w("### 3.1 Printed pulley tooth profile vs the GT2 reference\n")
w("| teeth | PD (mm) | OD (mm) | OD formula error | groove width at OD | groove depth | CAD through the reference points | CAD vs the reference polygon chords | belt-tooth clearance (r 0.555 tip, 0.75 high) | tooth land at OD |\n|---|---|---|---|---|---|---|---|---|---|")
for g in g2:
    w(f"| {g['z']} | {g['PD']:.3f} | {g['OD']:.3f} | {g['od_arc_err'] * 1000:.2f} um | {g['groove_width_at_od']:.3f} | {g['groove_depth']:.3f} | {g['reference_points_to_cad_max'] * 1000:.1f} um | {g['cad_to_reference_max'] * 1000:.1f} um | {g['tooth_clearance_min'] * 1000:.0f} um | {g['tooth_land_at_od']:.3f} |")
w("\nReference: the GT2 2 mm groove polygon from the droftarts Parametric Pulley (built from Gates PowerGrip GT2 data), pitch 2 mm, "
  "pitch-line differential 0.254 mm. The CAD groove is one B-spline through those 21 points (within 1 um of every point); between points "
  "it rounds the polygon's chords by up to 12 um. The motor pulleys are Finn's owned metal 20T. No source gives measured accuracy for "
  "printed GT2 teeth (DFP skill), so try the 122 mm belt on the 30T pulley first (print plan) and use `gt2_prism(..., extra_w)` to widen "
  "the grooves if the belt rides up.\n")
# ---------------------------------------------------------------- gears
w("## 4. J6 spur pair and gripper rack\n")
w("### 4.1 Geometry\n")
w("| gear | z | module | pitch d | tip d | root d | base d | CAD vs involute | undercut |\n|---|---|---|---|---|---|---|---|---|")
for z, v in inv.items():
    w(f"| {'gripper pinion' if int(z) == PINION_T else ('J6 carrier' if int(z) == J6_GEAR_T else 'J6 servo')} | {z} | 1 | {v['pitch_d']:.2f} | {v['tip_d']:.2f} | {v['root_d']:.2f} | {v['base_d']:.3f} | {v['cad_vs_involute_max'] * 1000:.1f} um | {'yes' if v['undercut'] else 'no'} (z min 17.1) |")
w(f"\nRack: flank angle {GR['rack_flank_angle']:.2f} deg, tooth thickness on the pitch line {GR['rack_tooth_at_pitch']:.4f} mm (pi/2 = 1.5708), "
  f"addendum 1.00, dedendum 1.25, CAD vs the basic rack {GR['rack_cad_vs_reference_max'] * 1000:.1f} um.\n")
w("### 4.2 Meshes\n")
w("| result | J6 46T / 54T | gripper 38T / rack |\n|---|---|---|")
for lab, a, b in [("centre distance / pitch line (mm)", f"{J6['centre_cad']:.2f} (nominal {J6['centre_nominal']:.2f}, +{J6['centre_offset']:.2f})", f"{GR['pitch_line_cad']:.2f} (nominal {GR['pitch_line_nominal']:.2f}, +{GR['offset']:.2f})"),
                  ("operating pressure angle", f"{J6['operating_pressure_angle']:.2f} deg", "20.00 deg"),
                  ("backlash, analytic: normal / circular (mm)", f"{J6['backlash_normal_analytic']:.3f} / {J6['backlash_circ_analytic']:.3f}", f"{GR['backlash_normal_analytic']:.3f} / {GR['backlash_circ_analytic']:.3f}"),
                  ("backlash, simulated: circular min / max (mm)", f"{J6['backlash_circ_sim_min']:.3f} / {J6['backlash_circ_sim_max']:.3f}", f"{GR['backlash_circ_sim_min']:.3f} / {GR['backlash_circ_sim_max']:.3f}"),
                  ("min flank gap with the teeth centred (mm)", f"{J6['min_gap_nominal']:.4f}", f"{GR['min_gap_nominal']:.4f}"),
                  ("contact ratio, analytic", f"{J6['contact_ratio_analytic']:.3f}", f"{GR['contact_ratio_analytic']:.3f}"),
                  ("tooth pairs in contact after take-up (sim, 1 um): min / max / mean", f"{J6['contacts_min']} / {J6['contacts_max']} / {J6['contact_ratio_sim']:.2f}", f"{GR['contacts_min']} / {GR['contacts_max']} / {GR['contact_ratio_sim']:.2f}"),
                  ("start of active profile vs start of involute (mm)", f"{J6['active_profile_start_r'][0]:.2f} > {J6['involute_start_r'][0]:.2f}; {J6['active_profile_start_r'][1]:.2f} > {J6['involute_start_r'][1]:.2f}", f"{GR['active_profile_start_r']:.2f} > {GR['involute_start_r']:.2f}"),
                  ("tip-to-root clearance (mm)", f"{J6['tip_root_clearance'][0]:.2f} / {J6['tip_root_clearance'][1]:.2f}", f"{GR['tip_root_clearance'][0]:.2f} / {GR['tip_root_clearance'][1]:.2f}"),
                  ("simulated range / steps", f"J6 -60..+60 deg / {J6['sim_steps']}", f"jaw 5..45 mm / {GR['sim_steps']}"),
                  ("interference", str(J6["interference"]), str(GR["interference"]))]:
    w(f"| {lab} | {a} | {b} |")
w("\nContact ratio: the analytic value (length of the path of contact over the base pitch) is the design figure. The simulated count "
  "is an upper bound: after the backlash is closed it counts every tooth pair within 1 um, and a tooth tip that has just left the line "
  "of action separates only quadratically, so it stays within 1 um a little longer. Both meshes alternate between 1 and 2 pairs "
  "(with CR 1.32 two pairs share the load about a third of the time), which is normal for spur gears with CR below 2.\n")
w("\nWhy 0.31 and not <= 0.30: the repo's STEP checker requires a gap of at least 0.15 mm between any two parts in the assembly. "
  "Meshing teeth have two flanks, so 2 x 0.15 = 0.30 mm normal backlash is the floor the checker allows in CAD. 0.31 is that floor plus a "
  "small allowance for spline and centre-distance rounding (0.156 per flank).\n")
w("Backlash detail: the brief asks for 0.15-0.30 mm. With the teeth centred, the per-flank gap rule forces >= 0.30 mm normal backlash in CAD. Both meshes now sit at 0.31 mm normal (0.156 per flank), the "
  "smallest value that passes the checker, inside DFP T23's 0.3 mm starting point. Printed teeth come out slightly fat (outer surfaces "
  "grow, DFP T5), so the as-printed backlash will be lower than the CAD value, typically 0.15-0.25 mm normal. The J6 servo's own gear "
  "train and deadband (about 0.45 deg) dominate J6 lost motion anyway.\n")
w("![gear meshes](gearbox/gears_sim.png)\n")
# ---------------------------------------------------------------- tolerance
w("## 5. Lost motion with print tolerance\n")
w("Lost motion is linear in the clearances (simulation sweep below; lobes and pins are independent and add). Printed surfaces move "
  "about 0.02-0.05 mm each (outer surfaces grow, holes shrink, DFP T5/T7), which closes the modelled clearances. "
  "Effective clearance 0.16 is the CAD value; 0.08 is typical after printing; 0.04 is a tight print (check the coupon spins freely).\n")
w("| effective clearance (mm) | cycL lobes (arcmin, mean) | cycL pins | cycS lobes | cycS pins |\n|---|---|---|---|---|")
for k in cl["sim"]["clearance_sweep_lobe_lost_motion_arcmin"]:
    w(f"| {k} | {cl['sim']['clearance_sweep_lobe_lost_motion_arcmin'][k][0]:.1f} | {cl['sim']['clearance_sweep_pin_lost_motion_arcmin'][k][0]:.1f} | {cs['sim']['clearance_sweep_lobe_lost_motion_arcmin'][k][0]:.1f} | {cs['sim']['clearance_sweep_pin_lost_motion_arcmin'][k][0]:.1f} |")
w("\nBearing play (6802, normal internal clearance 3-18 um at 15 mm bore) adds under 2 arcmin. These are rigid-body numbers: under load "
  "PLA deflection spreads the load over 6-7 lobes (table 2.3) and also adds wind-up. The AS5600 encoders read the joint outputs, so this "
  "lost motion sits inside the position loop: it costs stiffness and settling, not the closed-loop repeatability figure. "
  "The CP1-CP3 sizing assumed +/-20 arcmin per stage for the open-loop estimate; CP4 used +/-32. CP5 (output-pin clearance 0.16 -> 0.10) uses +/-26: "
  "lobes at the 0.08 mm row plus pins at about 0.05 mm (the 0.10 CAD gap less the usual hole shrink), worst of L (+/-24.3) and S (+/-25.6). "
  "That lowers the open-loop worst case from 11.4 to 9.6 mm. The closed-loop figures are unchanged.\n")
# ---------------------------------------------------------------- coupon
w("## 6. Gearbox fit coupon and what to check before the reducers\n")
w("Two new parts, printed with the main coupons in PLA (STRONG profile; the disc sector at 100 % infill like the discs):\n")
w("- `calibration_coupon_gearbox`: disc grip seats 23.85 / 23.95 / 24.05 in 6 mm rings (press a 6802 in by the outer ring: 23.95 should need a vise and spin smoothly), "
  "disc output-pin holes 7.70 / 7.80 / 7.90 / 8.00 for the 6 mm pins (CP5 nominal cycS 7.70, cycL 7.80; 7.80 / 7.90 are the looser CP4 fits), eccentric cam pegs 14.95 / 15.00 / 15.05 for the 6802 bore, the keyed front-hex socket on a -E cam, "
  "and a 5-lobe sector of the cycL ring with the exact CAD lobes.")
w("- `calibration_coupon_lobe_disc`: a 4-lobe sector of the cycL disc (exact CAD profile) carrying the male keyed hex. Set it in the ring sector at the lobe phase: a 0.15 mm feeler should pass at the closest lobe and 0.20 should not.\n")
w("If the coupon says the printer closes more than about 0.12 mm of clearance, raise `CYC_CLR` / `CYC_PIN_CLR` in `cad/fm_params.py` by the difference and rebuild; "
  "if less, the reducer will have more lost motion than the 0.08 mm row of section 5 and the parameters can come down to 0.15 (the checker floor).\n")
w("## 7. Fixes made in CP4\n")
for t in [
    "Front hex of the input journal: 10 mm A/F left a 0.6 mm wall (1.0 at the next corner) in the -E eccentric of the cycL front piece and fitted 6 ways (5 wrong). Now 8.6 A/F keyed (one corner cut): 1.50 mm wall to the -E eccentric at cycL E 0.80, one way only. The key flat sits at r 4.30, leaving 1.35 mm to the 5.9 mm axle bore (r 4.10 gave 1.15, which the repo checker flagged); the socket key is at r 4.50.",
    "J6 carrier gear: the gripper-servo pocket started at z 3.0, left over from before the CP3 servo raise, and cut 4 mm into the 46T gear. Teeth from 246 to 295 deg were missing and the tooth at 297 deg was sliced to a 1.15 mm wall, and that tooth carries the mesh at J6 +60. The pocket now starts above the gear (z 7.5): a full 46T ring with a 1.65 mm minimum wall.",
    "cycL lobe tip: Rr 2.5 / E 0.90 (lambda 0.836) left a 0.19 mm convex radius, a near-cusp. Now Rr 2.25 / E 0.80 (lambda 0.743): 1.06 mm tip radius, peak contact stress -44 %, disc pin holes 8.12 -> 7.92.",
    "Cycloid disc outline: 10 -> 25 exact points per quarter-lobe spline (CAD error 7.7 -> 2.7 um).",
    "Cycloid clearances 0.20 -> 0.16 mm (lobes and output pins): lost motion -20 %, still above the 0.15 mm repo gap.",
    "GT2 printed pulleys: groove was a 1.11 mm semicircle sampled at 8 points per tooth; now the GT2 reference groove (1.494 wide, 0.764 deep) with exact OD arcs.",
    "Belt centre distances: closed-form approximation -> exact solution (J1 -0.231 mm, J2 -0.029 mm).",
    "Spur gears: 4 points per flank through one spline from root to tip -> exact involute edges (2 um), radial lines, tip and root arcs.",
    "J6 centre distance 50.60 -> 50.45 and rack pitch line 19.60 -> 19.45: normal backlash 0.41 / 0.39 -> 0.31 mm, contact ratio 1.27 / 1.25 -> 1.32 / 1.40.",
    "Rack: teeth were 0.09 mm thin and 0.05 mm off-centre (asymmetric gaps 0.155 / 0.24). Now a standard basic rack with gaps on y = k pi, so both flanks have the same 0.154 mm gap.",
    "New gearbox coupon parts (section 6)."]:
    w(f"- {t}")
w("")
# ---------------------------------------------------------------- CP5
_A = os.path.join(V, "fea", "analytic.json")
if os.path.exists(_A):
    AN = json.load(open(_A))
    w("## 8. CP5: loads, friction and the optimisation round\n")
    w("Numbers from `cad/fm_gearbox_opt.py` (analytic profile, elastic lobe and pin load share with the real clearances, Hertz line contact, "
      "sliding friction) via `cad/fm_cp5_analytic.py` -> `docs/verification/fea/analytic.json`. PLA contact allowable p0 = 84 MPa and the friction "
      "coefficients are ASSUMED (see the json). Full write-up: FEA_AND_DYNAMICS.md.\n")
    w("| reducer | load case | output torque (N m) | lobe contact SF | pin contact SF | pin bending SF | efficiency greased / dry | wind-up (arcmin) |\n|---|---|---|---|---|---|---|---|")
    for sz in ("L", "S"):
        g = AN["gearbox"][sz]; d = g["designs"]["CP5 (pin clearance 0.10)"]
        for lc, ck in (("LC1_grease", "LC1_checks"), ("LC2_stall_grease", "LC2_stall_checks")):
            dry = d[lc.replace("grease", "dry")]
            name = "2 lb x 1.2 at 454 mm" if lc.startswith("LC1") else "motor stall at 1.2 A"
            w(f"| cyc{sz} ({g['joint']}) | {name} | {d[lc]['T_out']:.2f} | {d[ck]['lobe_contact_SF']:.2f} | {d[ck]['pin_contact_SF']:.2f} | {d[ck]['pin_bending_SF']:.2f} | {d[lc]['eta']:.2f} / {dry['eta']:.2f} | {d[lc]['windup_arcmin']:.1f} |")
    w("\nAt the rated 0.8 lb (x 1.2): cycL lobe contact SF 1.23, pins 1.64; cycS lobes 1.51, pins 2.43 (cad/tools/cp5_rated.py).\n")
    w("What changed in CP5 and why:\n")
    for t in [
        "Output-pin clearance 0.16 -> 0.10 mm radial (disc holes L 7.92 -> 7.80, S 7.82 -> 7.70). The pins are steel, so the printed-part 0.15 mm gap rule does not apply, and the pins were the larger half of the lost motion. "
        "Lost motion as printed: L +/-36.7 -> +/-24.3 arcmin, S +/-38.4 -> +/-25.6 (-34 %). No cost, no new parts. The coupon steps moved to 7.70-8.00 so the fit can be picked after printing.",
        "Kept: the cycloid profiles (L Rr 2.25 / E 0.80, S Rr 2.0 / E 0.75), the 0.16 mm lobe clearance, the ring OD and disc thickness. A sweep over Rr, E, R and disc thickness "
        "(cad/tools/cp5_sweep_t2.py, cp5_sweep_t3.py) found no same-size change that is better on every count: profiles with more contact strength (+8-12 %) cost +15-25 % lobe lost motion "
        "and 1-2 points of efficiency. Getting the cycL stall case to SF >= 1 needs R 30 and 8 mm discs, which need 6 x 35 pins (a purchase) and a 4 mm larger housing.",
        "Rejected: rolling ring pins (26 steel rollers per ring, 104 in all: not owned, a purchase, and steel-on-PLA contact raises the Hertz stress by about 1.4x); "
        "output-pin sleeves (no 6 mm ID sleeves owned; a printed sleeve would be a 1 mm wall and only cuts pin sliding by about 25 %).",
        "Friction: dry efficiency is about 0.61 per reducer, greased about 0.78 (lobe sliding is the biggest loss, then the output pins). The torque margins use the dry numbers; "
        "a thin coat of PTFE or lithium grease, or plain petroleum jelly (safe on PLA and PETG), on the lobes and pins is recommended but not required.",
        "Stall: at the full 1.2 A stall torque the cycL lobe contact is over the assumed allowable (SF 0.75, a local surface dent, not a fracture: bending and pin SF stay above 1.6). "
        "The firmware's following-error trip (3 deg on J2/J3) stops the move as soon as the motor slips, but the drivers keep holding, so the jam force stays until the obstacle is cleared "
        "(or DISABLE / the E-stop). In normal use the joints see at most the gravity + acceleration torque (rated case above); the stall case only happens in a crash.",
    ]:
        w(f"- {t}")
    w("")
open(os.path.join(V, "GEARBOX_VERIFICATION.md"), "w").write("\n".join(L))
print("wrote GEARBOX_VERIFICATION.md")
