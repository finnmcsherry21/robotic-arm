"""Find each joint's collision-free travel with the other joints at zero (upright), in 2.5 deg steps.
A pose counts as clear when every link pair keeps >= REQ mm (moving parts; printed tolerance + flex).
Software limit = last clear angle - 5 deg (the hard stop / switch sits in that 5 deg), rounded to 5 deg.
Writes ../docs/verification/joint_travel.json"""
import json, os, sys
from fm_interference import check, OUT, ADJ
from fm_params import LIMITS, GRIP_LIMITS

REQ = 1.0
SEARCH = {"J1": 175, "J2": 135, "J3": 160, "J4": 150, "J5": 120, "J6": 60}

BASE = check({})        # zero-pose clearance per link pair (static modelled gaps, e.g. 0.2 mm at a bearing face)
def need(k):
    # a pair may never get closer than REQ, or than its own zero-pose gap if that is smaller (concentric
    # running gaps stay constant as the joint turns); 0.12 mm allowance for mesh faceting (0.15 mm chord)
    return max(min(REQ, BASE[k][0]) - 0.12, 0.03)

def worst(q, grip=GRIP_LIMITS[0]):
    """Returns (margin, pair, names): margin < 0 means the pose violates the clearance rule."""
    res = check(q, grip)
    k = min(res, key=lambda k: res[k][0] - need(k))
    return res[k][0] - need(k), k, res[k][1], res[k][0]

# optional: python fm_limits.py J3 J6  -> re-run only those joints and merge into the existing joint_travel.json
ONLY = [a for a in sys.argv[1:] if a in SEARCH]
P = os.path.join(OUT, "joint_travel.json")
out = json.load(open(P)) if ONLY and os.path.exists(P) else {}
for j, top in SEARCH.items():
    if ONLY and j not in ONLY: continue
    out[j] = {}
    for sgn in (+1, -1):
        # coarse 10 deg steps, then 2.5 deg steps back from the first failing angle
        last, hit, a = 0.0, None, 10.0
        while a <= top + 1e-9:
            m, k, n, d = worst({j: sgn * a})
            if m < 0:
                break
            last = a; a += 10.0
        a = last + 2.5
        while a <= min(last + 10.0, top) + 1e-9:
            m, k, n, d = worst({j: sgn * a})
            if m < 0:
                hit = dict(angle=sgn * a, clearance=round(d, 2), pair=list(n), links=list(k)); break
            last = a; a += 2.5
        soft = sgn * (5 * int((last - (5 if hit else 0)) // 5))
        out[j]["+" if sgn > 0 else "-"] = dict(last_clear=sgn * last, first_contact=hit, software_limit=soft)
        print(j, sgn, out[j]["+" if sgn > 0 else "-"], flush=True)
json.dump(out, open(P, "w"), indent=1)
