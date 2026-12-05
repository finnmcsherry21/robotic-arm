"""Interference pose scan: every axis alone across its range, then combined poses and a random set.

Distances are mesh-to-mesh (0.15 mm chord tolerance) with python-fcl. Parts on the SAME link are
not compared here (their static fits are checked on the assembly STEP by the repo checker).
Bearings and pins are left out: they touch both sides of a joint by design.
Writes ../docs/verification/interference_poses.{csv,json,md}
"""
import json, math, os, sys, itertools, random
import numpy as np
import trimesh
from trimesh.collision import CollisionManager
import fm_arm as A
from fm_build import fk, inst_world, inst_link, tessellate
from fm_params import LIMITS, GRIP_LIMITS

OUT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "docs", "verification")
os.makedirs(OUT, exist_ok=True)
SKIP = ("Bearing_", "Pin_")
PRESS = lambda n: n.startswith(SKIP)
LINKS = ["base", "link1", "link2", "link3", "link4", "link5", "link6", "jaw_l", "jaw_r"]
ADJ = {("base", "link1"), ("link1", "link2"), ("link2", "link3"), ("link3", "link4"), ("link4", "link5"), ("link5", "link6"),
       ("link6", "jaw_l"), ("link6", "jaw_r")}

meshes = {}
groups = {l: [] for l in LINKS}
for inst, pname, link, M in A.INST:
    if PRESS(pname):
        continue
    if pname not in meshes:
        meshes[pname] = trimesh.load(tessellate(pname))
    groups[inst_link(link)].append((inst, pname, link, M))
# the plank the base sits on (450 x 280 x 19 mm, top at z = 0) and the desk under it
plank = trimesh.creation.box(extents=(450, 280, 19)); plank.apply_translation((0, 0, -9.5))

def build(q, grip):
    W = fk(q, grip)
    mans = {}
    for l in LINKS:
        cm = CollisionManager()
        for inst, pname, link, M in groups[l]:
            if inst in MESH_GEARS: continue
            cm.add_object(inst, meshes[pname], transform=inst_world(W, link, M))
        if l == "base":
            cm.add_object("PLANK", plank)
        mans[l] = cm
    return mans

# pairs that touch by design and are checked separately (gear/rack mesh: the pinion turns with the jaws,
# which the pose scan does not model; the mesh itself is checked exactly at the zero pose by fm_pair.py)
EXEMPT = {frozenset(("gripper_pinion", "gripper_jaw_l")), frozenset(("gripper_pinion", "gripper_jaw_r")),
          frozenset(("j6_carrier", "j6_gear_servo"))}   # meshing gears turn together; their mesh gap is checked in the static B-rep check

# The driving gear of each meshing pair is left out of the pose scan entirely: it turns with its partner in reality, the pose scan
# can't model that, and fcl would report the interlocked teeth as a collision or a 0 mm gap. The mesh gaps themselves are
# checked exactly (B-rep) at the assembly pose by fm_static.py.
MESH_GEARS = {"j6_gear_servo", "gripper_pinion"}

def check(q, grip=GRIP_LIMITS[0]):
    """Per link pair: negative = overlap (fcl penetration depth estimate), positive = clearance (mm)."""
    mans = build(q, grip)
    res = {}
    for a, b in itertools.combinations(LINKS, 2):
        hit, data = mans[a].in_collision_other(mans[b], return_data=True)
        worst = None
        if hit:
            for c in data:
                if frozenset(c.names) in EXEMPT:
                    continue
                if worst is None or c.depth > worst[0]:
                    worst = (c.depth, tuple(sorted(c.names)))
        if worst is not None:
            res[(a, b)] = (-worst[0], worst[1])
        else:
            d, names = mans[a].min_distance_other(mans[b], return_names=True)
            res[(a, b)] = (d, tuple(names))
    return res

def summarise(res):
    worst_non = min(((d, k, n) for k, (d, n) in res.items() if k not in ADJ), key=lambda t: t[0])
    worst_adj = min(((d, k, n) for k, (d, n) in res.items() if k in ADJ), key=lambda t: t[0])
    return worst_non, worst_adj

rows = []
def run(label, q, grip=GRIP_LIMITS[0]):
    res = check(q, grip)
    (dn, kn, nn), (da, ka, na) = summarise(res)
    rows.append(dict(case=label, q=dict(q), grip=grip, min_nonadjacent_mm=round(dn, 2), nonadj_pair=f"{nn[0]} | {nn[1]}",
                     min_adjacent_mm=round(da, 2), adj_pair=f"{na[0]} | {na[1]}"))
    print(f"{label:34s} non-adj {dn:7.2f} ({nn[0]} | {nn[1]})   adj {da:6.2f} ({na[0]} | {na[1]})", flush=True)
    return dn, da

if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    step = float(args[0]) if args else 10.0
    # 1) each axis alone, others at zero (upright); skip with --combo (fm_limits.py already covers single axes)
    for j, (lo, hi) in ([] if "--combo" in sys.argv else LIMITS.items()):
        n = int(round((hi - lo) / step))
        for k in range(n + 1):
            a = lo + (hi - lo) * k / n
            run(f"single {j} {a:+.0f}", {j: a})
    for g in (GRIP_LIMITS[0], 25.0, GRIP_LIMITS[1]):
        run(f"single grip {g:.0f}", {}, g)
    # 2) combined poses
    L = LIMITS
    combo = {
        "folded (stow)": {"J2": -30, "J3": L["J3"][1], "J4": L["J4"][1]},
        "folded forward": {"J2": 40, "J3": L["J3"][1], "J4": 0},
        "folded back": {"J2": -60, "J3": L["J3"][0], "J4": L["J4"][0]},
        "fully extended horizontal": {"J2": 90, "J3": 0, "J4": 0},
        "extended, gripper open": {"J2": 90, "J3": 0, "J4": 0, "J6": 60},
        "extended, max reach down": {"J2": L["J2"][1], "J3": 0, "J4": 0},
        "extended back": {"J2": L["J2"][0], "J3": 0, "J4": 0},
        "reach to the plank": {"J2": 100, "J3": 30, "J4": 50},
        "wrist pitch+yaw max": {"J2": 45, "J3": 45, "J4": L["J4"][1], "J5": L["J5"][1], "J6": 60},
        "wrist pitch-yaw min": {"J2": 45, "J3": 45, "J4": L["J4"][0], "J5": L["J5"][0], "J6": -60},
        "cable-critical: all at +limit": {j: L[j][1] for j in L},
        "cable-critical: all at -limit": {j: L[j][0] for j in L},
        "cable-critical: J1+ J2- J3+": {"J1": L["J1"][1], "J2": L["J2"][0], "J3": L["J3"][1], "J4": L["J4"][0], "J5": L["J5"][1]},
        "cable-critical: J1- J2+ J3-": {"J1": L["J1"][0], "J2": L["J2"][1], "J3": L["J3"][0], "J4": L["J4"][1], "J5": L["J5"][0]},
    }
    for k, q in combo.items():
        run(k, q, GRIP_LIMITS[1] if "open" in k else GRIP_LIMITS[0])
    # 3) random poses inside the software limits
    random.seed(6)
    for i in range(int(args[1]) if len(args) > 1 else 150):
        q = {j: random.uniform(*L[j]) for j in L}
        run(f"random {i:03d}", q, random.uniform(*GRIP_LIMITS))
    json.dump(rows, open(os.path.join(OUT, "interference_poses.json"), "w"), indent=1)
    import csv
    with open(os.path.join(OUT, "interference_poses.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); [w.writerow(r) for r in rows]
