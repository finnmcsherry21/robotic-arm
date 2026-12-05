"""Pose keep-out check: refuse joint targets (and the straight joint-space path to them) where the arm would hit
itself, the base, the turret or the plank.

Joint limits alone can't stop these: every joint is inside its range, but a combination folds the wrist into the
upper arm or the base, or reaches below the plank top (docs/verification/interference_poses.csv, 25 of 167 poses).

Model: each moving link (forearm, wrist, J5 body, J6 carrier + jaws) is a grid of points on its CAD bounding box,
carried through the forward kinematics. The obstacles are the plank top (z = 0), the base drum (a vertical cylinder),
the turret (its CAD box, turning with J1) and the upper arm (its CAD box, turning with J2). A pose is refused when a
link's points come closer to an obstacle than that pair's keep-out size plus MARGIN. Boxes and sizes are in
data/keepout.json, written by cad/fm_keepout_fit.py from the CAD mesh collision scan so that every colliding scan pose
is refused (docs/verification/keepout_fit.json). Geometry (mm) from release/cad/fm_params.py: J1_Z 80, J2 90 above
J1, A2 175, D4 115, D5 60, D6 24.
"""
import json
import math
import os
from typing import Dict, List, Optional, Tuple

# joint origins in the parent frame (mm) and axes, from fm_params.py / urdf/fm6.urdf
CHAIN = [("J1", "base", "link1", (0, 0, 80.0), "z"), ("J2", "link1", "link2", (0, 0, 90.0), "y"),
         ("J3", "link2", "link3", (0, 0, 175.0), "y"), ("J4", "link3", "link4", (0, 0, 115.0), "y"),
         ("J5", "link4", "link5", (0, 0, 60.0), "x"), ("J6", "link5", "link6", (0, 0, 24.0), "z")]
TCP = (0, 0, 80.0)          # gripper pad centre in the J6 frame
GROUPS = {"fore": ["link3"], "wrist": ["link4"], "yaw": ["link5"], "tool": ["link6", "jaw_l", "jaw_r"]}
OBSTACLES = ("plank", "base", "turret", "upper")
MARGIN = 5.0                # extra clearance demanded on top of the fitted sizes (mm)
STEP = 30.0                 # point spacing on the boxes (mm)

_DATA = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "data", "keepout.json")))
BOX: Dict[str, Tuple[List[float], List[float]]] = _DATA["boxes"]       # link-frame boxes (min xyz, max xyz)
BASE_R: float = _DATA["base_r"]
BASE_H: float = _DATA["base_h"]
KEEP: Dict[str, float] = _DATA["keep"]


def _rot(axis: str, deg: float):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    if axis == "x":
        return [[1, 0, 0], [0, c, -s], [0, s, c]]
    if axis == "y":
        return [[c, 0, s], [0, 1, 0], [-s, 0, c]]
    return [[c, -s, 0], [s, c, 0], [0, 0, 1]]


def _mm(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _mv(a, v):
    return [sum(a[i][k] * v[k] for k in range(3)) for i in range(3)]


def _tv(a, v):          # transpose(a) @ v
    return [sum(a[k][i] * v[k] for k in range(3)) for i in range(3)]


def frames(q: Dict[str, float], grip_mm: float = 5.0) -> Dict[str, Tuple[list, list]]:
    """World (R, p) of every link for joint angles q (deg) and jaw offset grip_mm (each jaw, from the centre line)."""
    F = {"base": ([[1, 0, 0], [0, 1, 0], [0, 0, 1]], [0.0, 0.0, 0.0])}
    for name, parent, child, org, ax in CHAIN:
        R, p = F[parent]
        F[child] = (_mm(R, _rot(ax, q.get(name, 0.0))), [p[i] + v for i, v in enumerate(_mv(R, org))])
    R6, p6 = F["link6"]
    for jaw, sgn in (("jaw_l", 1.0), ("jaw_r", -1.0)):
        F[jaw] = (R6, [p6[i] + v for i, v in enumerate(_mv(R6, (0, sgn * grip_mm, 0)))])
    return F


def points(q: Dict[str, float]) -> Dict[str, List[float]]:
    """World positions (mm) of the joint origins J1..J6 and the pad centre."""
    F = frames(q)
    out = {name: F[child][1] for name, _, child, _, _ in CHAIN}
    R6, p6 = F["link6"]
    out["TCP"] = [p6[i] + v for i, v in enumerate(_mv(R6, TCP))]
    return out


def _grid(lo, hi):
    axes = []
    for a, b in zip(lo, hi):
        n = max(1, int(math.ceil((b - a) / STEP)))
        axes.append([a + (b - a) * k / n for k in range(n + 1)])
    pts = []
    for x in axes[0]:
        for y in axes[1]:
            for z in axes[2]:
                # surface points only (an inside point is never the closest one)
                if x in (axes[0][0], axes[0][-1]) or y in (axes[1][0], axes[1][-1]) or z in (axes[2][0], axes[2][-1]):
                    pts.append((x, y, z))
    return pts


_PTS = {link: _grid(*BOX[link]) for g in GROUPS.values() for link in g}


def _box_clear(p, lo, hi) -> float:
    """Signed distance from point p to an axis-aligned box (negative inside)."""
    d = [max(lo[i] - p[i], p[i] - hi[i]) for i in range(3)]
    out = math.sqrt(sum(max(v, 0.0) ** 2 for v in d))
    return out if out > 0 else max(d)


def features(q: Dict[str, float], grip_mm: float = 5.0) -> Dict[str, float]:
    """Smallest clearance (mm, before the keep-out sizes) between each moving link group and each obstacle."""
    F = frames(q, grip_mm)
    R1, p1 = F["link1"]; R2, p2 = F["link2"]
    out = {}
    for g, links in GROUPS.items():
        c = {o: 1e9 for o in OBSTACLES}
        for link in links:
            R, p = F[link]
            for v in _PTS[link]:
                w = [p[i] + u for i, u in enumerate(_mv(R, v))]
                c["plank"] = min(c["plank"], w[2])
                r = math.hypot(w[0], w[1])
                c["base"] = min(c["base"], max(r - BASE_R, w[2] - BASE_H))   # >0 outside the drum cylinder (approx.)
                c["turret"] = min(c["turret"], _box_clear(_tv(R1, [w[i] - p1[i] for i in range(3)]), *BOX["link1"]))
                if g != "fore":
                    c["upper"] = min(c["upper"], _box_clear(_tv(R2, [w[i] - p2[i] for i in range(3)]), *BOX["link2"]))
        for o in OBSTACLES:
            if not (g == "fore" and o == "upper"):
                out[f"{g}-{o}"] = c[o]
    return out


def clearances(q: Dict[str, float], grip_mm: float = 5.0, keep: Optional[Dict[str, float]] = None) -> Dict[str, float]:
    """Clearance (mm, negative = inside the keep-out) for each link/obstacle pair."""
    keep = keep or KEEP
    return {k: v - keep[k] for k, v in features(q, grip_mm).items()}


def check_pose(q: Dict[str, float], grip_mm: float = 5.0, margin: float = MARGIN) -> List[str]:
    """Names of the pairs closer than `margin` (empty list = pose is fine)."""
    return [k for k, v in clearances(q, grip_mm).items() if v < margin]


def check_path(q0: Dict[str, float], q1: Dict[str, float], grip_mm: float = 5.0, step_deg: float = 2.0,
               margin: float = MARGIN) -> Optional[Tuple[Dict[str, float], List[str]]]:
    """Check the straight joint-space path q0 -> q1 (the firmware's coordinated move: every joint arrives together,
    so the path is a straight line in joint space). Returns (first bad pose, pairs) or None when the whole path is clear."""
    names = sorted(set(q0) | set(q1))
    span = max([abs(q1.get(n, q0.get(n, 0.0)) - q0.get(n, 0.0)) for n in names] + [0.0])
    n = max(1, int(math.ceil(span / step_deg)))
    for k in range(n + 1):
        q = {m: q0.get(m, 0.0) + (q1.get(m, q0.get(m, 0.0)) - q0.get(m, 0.0)) * k / n for m in names}
        bad = check_pose(q, grip_mm, margin)
        if bad:
            return q, bad
    return None
