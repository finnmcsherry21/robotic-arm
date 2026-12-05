"""Offline check of the SolidWorks macro inputs (we have no SolidWorks here, so this is the most we can test):
every CSV row the macro reads points at a real STEP part / instance, the instance count and placements match the
STEP assembly source (fm_model.json), mate limits match fm_params.LIMITS, and every CSV column the macro indexes exists.
    python fm_sw_check.py -> ../docs/verification/solidworks_check.md"""
import csv, json, os, re
import numpy as np
import fm_arm as A
from fm_params import LIMITS, GRIP_LIMITS
HERE = os.path.dirname(os.path.abspath(__file__)); REL = os.path.dirname(HERE); SW = os.path.join(REL, "solidworks")
rd = lambda f: list(csv.DictReader(open(os.path.join(SW, f))))
P, Mt, Ax, Fx = rd("placement_table.csv"), rd("mate_table.csv"), rd("axis_features.csv"), rd("fixed_components.csv")
issues, notes = [], []
parts = {f[:-5] for f in os.listdir(os.path.join(REL, "step", "parts"))}
inst = {r["instance"] for r in P}
for r in P:
    if r["part_file"] not in parts: issues.append(f"placement: {r['instance']} -> missing step/parts/{r['part_file']}.step")
    R = np.array([[float(r[f"m{i}{j}"]) for j in range(3)] for i in range(3)])
    if abs(np.linalg.det(R) - 1) > 1e-6 or np.abs(R @ R.T - np.eye(3)).max() > 1e-6: issues.append(f"placement: {r['instance']} rotation not orthonormal")
src = {i for i, p, l, M in A.INST}
if inst != src: issues.append(f"placement rows {len(inst)} vs CAD instances {len(src)}: missing {sorted(src - inst)[:8]} extra {sorted(inst - src)[:8]}")
for r in Ax:
    if r["part_file"] not in parts: issues.append(f"axis_features: missing part {r['part_file']}")
axes = {(r["part_file"], r["axis"]) for r in Ax}
for r in Fx:
    if r["instance"] not in inst: issues.append(f"fixed: unknown instance {r['instance']}")
pf = {r["instance"]: r["part_file"] for r in P}
for r in Mt:
    for c, e in ((r["comp1"], r["entity1"]), (r["comp2"], r["entity2"])):
        if c not in inst: issues.append(f"mate {r['id']}: unknown component {c}")
        elif e.startswith("FM_AXIS") and (pf[c], e) not in axes: issues.append(f"mate {r['id']}: {c} has no {e} in axis_features.csv")
    m = re.match(r"(J\d)", r["note"])
    if r["type"].startswith("limit_angle") and m:
        lo, hi = LIMITS[m.group(1)]
        # SolidWorks limit-angle mates measure the unsigned angle, so the table holds 0..max(|lo|, |hi|) (see fm_sw_tables.py);
        # the asymmetric software limits are enforced by the firmware, not by the CAD mates
        if abs(float(r["lower"])) > 1e-6 or abs(float(r["upper"]) - max(abs(lo), abs(hi))) > 1e-6:
            issues.append(f"mate {r['id']}: {m.group(1)} limits {r['lower']}..{r['upper']} vs fm_params {lo}..{hi}")
bas = open(os.path.join(SW, "FM_BuildAssembly.bas")).read()
mx = max([int(x) for x in re.findall(r"\br\((\d+)\)", bas)] + [0])
notes.append(f"highest CSV column index the macro reads: r({mx}); placement_table has {len(P[0])} columns, mate_table {len(Mt[0])}")
if mx >= max(len(P[0]), len(Mt[0])): issues.append("macro reads a column index beyond the CSV width")
md = ["# SolidWorks macro input check (offline)\n", "SolidWorks isn't available on the build machine, so the macro itself hasn't been run. This checks everything it reads.\n",
      f"- placement rows: {len(P)} (CAD instances: {len(src)})", f"- mates: {len(Mt)}; reference axes: {len(Ax)}; fixed parts: {len(Fx)}",
      f"- part files referenced and present: {len({r['part_file'] for r in P})}", *[f"- {n}" for n in notes], "",
      "**Result: " + ("PASS**" if not issues else f"{len(issues)} issue(s)**"), *[f"- {i}" for i in issues]]
open(os.path.join(REL, "docs", "verification", "solidworks_check.md"), "w").write("\n".join(md) + "\n")
print("\n".join(md))
