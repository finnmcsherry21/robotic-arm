"""Write the SolidWorks placement table and mate table (read by ../solidworks/FM_BuildAssembly.bas)
and a human-readable manual mate table (fallback if the macro cannot run).
Units in the CSVs: mm and degrees. Transforms are world 4x4 (zero pose = arm straight up), row-major."""
import csv, os, math
import numpy as np
import fm_arm as A
from fm_build import fk, inst_world, inst_link
from fm_params import LIMITS, GRIP_LIMITS

SW = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "solidworks")
os.makedirs(SW, exist_ok=True)
W = fk()
T = {inst: inst_world(W, link, M) for inst, p, link, M in A.INST}
PART = {inst: p for inst, p, link, M in A.INST}
LINK = {inst: inst_link(link) for inst, p, link, M in A.INST}

# which instance carries each link, and which parent instance carries each joint axis (local axis given)
ANCHOR = {"base": "base_drum", "link1": "turret_base", "link2": "upper_arm", "link3": "forearm", "link4": "wrist_frame",
          "link5": "wrist_yaw_body", "link6": "j6_carrier", "jaw_l": "gripper_jaw_l", "jaw_r": "gripper_jaw_r"}
AXIS_PARENT = {"J1": "base_drum", "J2": "J2_ic_housing", "J3": "J3_ic_housing", "J4": "J4_ic_housing", "J5": "J5_ic_housing", "J6": "wrist_yaw_body"}
# SolidWorks default planes: Front = XY (normal Z), Top = XZ (normal Y), Right = YZ (normal X)
NORMAL_PLANE = {0: "Right Plane", 1: "Top Plane", 2: "Front Plane"}
AXIS_PLANES = {0: ("Front Plane", "Top Plane"), 1: ("Front Plane", "Right Plane"), 2: ("Top Plane", "Right Plane")}

def local_axis(inst, world_dir):
    R = T[inst][:3, :3]
    v = R.T @ np.asarray(world_dir, float)
    k = int(np.argmax(np.abs(v)))
    assert abs(abs(v[k]) - 1) < 1e-6, (inst, v)
    return k

rows = []
for inst, p, link, M in A.INST:
    Mw = T[inst]
    rows.append([inst, f"FM_{p}", LINK[inst]] + [round(float(Mw[i, j]), 6) for i in range(3) for j in range(4)])
with open(os.path.join(SW, "placement_table.csv"), "w", newline="") as f:
    w = csv.writer(f); w.writerow(["instance", "part_file", "link"] + [f"m{i}{j}" for i in range(3) for j in range(4)]); w.writerows(rows)

axis_parts = set()   # (part file, local axis index) that get an FM_AXIS_<X|Y|Z> reference axis
mates = []
def add(kind, c1, e1, c2, e2, align="closest", value="", lo="", hi="", note=""):
    mates.append([len(mates) + 1, kind, c1, e1, c2, e2, align, value, lo, hi, note])

for name, parent, child, org, axis, typ in A.JOINTS:
    if typ != "revolute":
        continue
    pa, ch = AXIS_PARENT[name], ANCHOR[child]
    wdir = W[parent][:3, :3] @ np.asarray(axis, float)
    kp, kc = local_axis(pa, wdir), local_axis(ch, wdir)
    for inst, k in ((pa, kp), (ch, kc)):
        axis_parts.add((PART[inst], k))
    add("coincident_axis", pa, f"FM_AXIS_{'XYZ'[kp]}", ch, f"FM_AXIS_{'XYZ'[kc]}", note=f"{name}: joint axis (collinear)")
    # axial position: distance between the two planes normal to the axis
    off = abs(float(np.dot(T[ch][:3, 3] - T[pa][:3, 3], wdir)))
    if off < 1e-6:
        add("coincident", pa, NORMAL_PLANE[kp], ch, NORMAL_PLANE[kc], note=f"{name}: axial position")
    else:
        add("distance", pa, NORMAL_PLANE[kp], ch, NORMAL_PLANE[kc], value=round(off, 3), note=f"{name}: axial position")
    # angle limit: a plane containing the axis on each side, parallel at zero pose
    found = None
    for ep in AXIS_PLANES[kp]:
        np_ = T[pa][:3, :3][:, {"Front Plane": 2, "Top Plane": 1, "Right Plane": 0}[ep]]
        for ec in AXIS_PLANES[kc]:
            nc = T[ch][:3, :3][:, {"Front Plane": 2, "Top Plane": 1, "Right Plane": 0}[ec]]
            if abs(abs(float(np.dot(np_, nc))) - 1) < 1e-6:
                cand = (ep, ec, "aligned" if np.dot(np_, nc) > 0 else "anti-aligned")
                if found is None or (found[2] != "aligned" and cand[2] == "aligned"):
                    found = cand
    lo, hi = LIMITS[name]
    L = max(abs(lo), abs(hi))
    add("limit_angle", pa, found[0], ch, found[1], align=found[2], value=0, lo=0, hi=L,
        note=f"{name}: software limits {lo}..{hi} deg; SolidWorks measures the unsigned angle, so this allows +/-{L}")

# gripper jaws: slide along y, symmetric about the carrier's XZ plane, 5..45 mm each
for jaw in ("gripper_jaw_l", "gripper_jaw_r"):
    add("coincident", "j6_carrier", "Front Plane", jaw, "Front Plane", note="jaw stays in the carrier's height")
    add("coincident", "j6_carrier", "Right Plane", jaw, "Right Plane", note="jaw stays on the carrier centre line")
    add("limit_distance", "j6_carrier", "Top Plane", jaw, "Top Plane", value=GRIP_LIMITS[0], lo=GRIP_LIMITS[0], hi=GRIP_LIMITS[1],
        note="jaw travel 5..45 mm (opening 10..90 mm)")
add("symmetric", "gripper_jaw_l", "Top Plane", "gripper_jaw_r", "Top Plane", note="sym plane = j6_carrier Top Plane (jaws move together)")

# everything else: locked to its link's anchor part; base parts are fixed
fixed = []
for inst, p, link, M in A.INST:
    l = LINK[inst]
    if l == "base":
        fixed.append(inst); continue
    if inst == ANCHOR[l]:
        continue
    add("lock", ANCHOR[l], "COMPONENT", inst, "COMPONENT", note=f"rigid on {l}")
with open(os.path.join(SW, "mate_table.csv"), "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["id", "type", "comp1", "entity1", "comp2", "entity2", "align", "value", "lower", "upper", "note"])
    w.writerows(mates)
with open(os.path.join(SW, "axis_features.csv"), "w", newline="") as f:
    w = csv.writer(f); w.writerow(["part_file", "axis", "plane1", "plane2"])
    for pf, k in sorted(axis_parts):
        w.writerow([f"FM_{pf}", f"FM_AXIS_{'XYZ'[k]}"] + list(AXIS_PLANES[k]))
with open(os.path.join(SW, "fixed_components.csv"), "w", newline="") as f:
    w = csv.writer(f); w.writerow(["instance"]); [w.writerow([i]) for i in fixed]

# manual fallback (markdown)
md = ["# FM-6 manual mate table (fallback if the macro can't run)", "",
      "Use this if `FM_BuildAssembly.bas` stops part-way. Everything here is the same data the macro reads.", "",
      "1. Open every part STEP from `step/parts/` and save it as `.SLDPRT` in `solidworks/parts/` (same name).",
      "2. In the parts listed under 'Reference axes' add an axis (Insert > Reference Geometry > Axis > Two Planes) and rename it as shown (**FM_AXIS_X**, **FM_AXIS_Y** or **FM_AXIS_Z**).",
      "3. Easiest placement: File > Open `step/FM_arm_assembly.step` (it is already positioned), then add the mates below. "
      "Or insert each part and type its position from `placement_table.csv` (Move with Triad > Show Translate XYZ Box).",
      "4. Fix every component listed under 'Fixed' (right-click > Fix).", "5. Add the mates in order. Planes are the default ones each part has (Front = XY, Top = XZ, Right = YZ).", "",
      "## Reference axes", "", "| Part | Axis | Select these two planes |", "|---|---|---|"]
for pf, k in sorted(axis_parts):
    md.append(f"| FM_{pf} | FM_AXIS_{'XYZ'[k]} | {AXIS_PLANES[k][0]} + {AXIS_PLANES[k][1]} |")
md += ["", "## Fixed (base, never move)", "", ", ".join(fixed), "", "## Joint and gripper mates", "",
       "| # | Mate | Component 1 / entity | Component 2 / entity | Value | Limits | What it does |", "|---|---|---|---|---|---|---|"]
for m in mates:
    if m[1] == "lock":
        continue
    lim = f"{m[8]} .. {m[9]}" if m[8] != "" else ""
    md.append(f"| {m[0]} | {m[1]} ({m[6]}) | {m[2]} / {m[3]} | {m[4]} / {m[5]} | {m[7]} | {lim} | {m[10]} |")
md += ["", "## Lock mates (each part rigid on its link)", "", "| Link anchor | Locked part |", "|---|---|"]
for m in mates:
    if m[1] == "lock":
        md.append(f"| {m[2]} | {m[4]} |")
open(os.path.join(SW, "MANUAL_MATE_TABLE.md"), "w").write("\n".join(md) + "\n")
print(len(rows), "instances,", len(mates), "mates,", len(axis_parts), "axis parts,", len(fixed), "fixed")
