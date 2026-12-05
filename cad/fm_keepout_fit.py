"""Fit the host-software pose keep-out (software/fmarm/keepout.py) to the CAD mesh collision scan.

Data: 500 random poses inside the joint limits (random jaw opening), each checked against the real CAD meshes with
fm_interference.check (docs/verification/keepout_scan.json, every non-adjacent link pair's distance), plus the 167 named
combination poses of fm_interference --combo (docs/verification/interference_poses.json), used only as a held-out test.
A pose "collides" when a non-adjacent link pair is closer than 0.5 mm, ignoring link4|link6 (J5 ring and J6 carrier,
1.0-1.1 mm apart by design in every pose).

Model inputs (written to software/fmarm/data/keepout.json): every link's bounding box in its own frame (from the CAD
placements), the base drum as a vertical cylinder, and one keep-out size per (moving link group, obstacle) pair:
  - turret (link1) and upper arm (link2) pairs: the size is the largest box clearance seen in a colliding scan pose of
    that pair (so every one is refused), 0 when the scan has none (box contact itself is refused);
  - plank pairs: not fitted. The plank itself is not a solid in the CAD scan, so its size is 0: any box point below the
    plank top (plus MARGIN) is refused;
  - base (drum) pairs: the largest drum clearance seen in a colliding scan pose not already refused by the plank rule.
The run-time check adds MARGIN (5 mm) on top. Writes docs/verification/keepout_fit.json."""
import json, os, sys
REL = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REL, "software"))
from fmarm import keepout as K

EXCL = {"link4|link6"}
THR = 0.5
GROUP_OF = {"link3": "fore", "link4": "wrist", "link5": "yaw", "link6": "tool", "jaw_l": "tool", "jaw_r": "tool"}
DATA = os.path.join(REL, "software", "fmarm", "data", "keepout.json")

def collides(r):
    return any(v <= THR for k, v in r["pairs"].items() if k not in EXCL)

def refused(f, keep, margin):
    return any(v - keep[k] < margin for k, v in f.items())

def pair_hits(r):
    """(group, obstacle) pairs that collide in this scan pose."""
    out = set()
    for k, v in r["pairs"].items():
        if k in EXCL or v > THR: continue
        a, b = k.split("|")
        if a in GROUP_OF and b in GROUP_OF: continue                      # moving-moving pairs other than upper arm: none collide in the scan
        other, mover = (a, b) if b in GROUP_OF else (b, a)
        g = GROUP_OF.get(mover)
        if g is None: continue
        out.add((g, {"base": "base", "link1": "turret", "link2": "upper"}[other]))
    return out

def fit(scan, base_h):
    K.BASE_H = base_h
    F = [(K.features(r["q"], r["grip"]), collides(r), pair_hits(r)) for r in scan]
    keep = {}
    for g in K.GROUPS:
        for o in ("turret", "upper"):
            k = f"{g}-{o}"
            if k not in F[0][0]: continue
            pos = [f[k] for f, c, h in F if (g, o) in h]
            keep[k] = round(max(pos) + 0.1, 1) if pos else 0.0
        kb, kp = f"{g}-base", f"{g}-plank"
        keep[kp] = 0.0
        pos = [f[kb] for f, c, h in F if (g, "base") in h and not f[kp] < K.MARGIN]
        keep[kb] = round(max(pos) + 0.1, 1) if pos else 0.0
    fp = sum(1 for f, c, _ in F if not c and refused(f, keep, K.MARGIN))
    fn = sum(1 for f, c, _ in F if c and not refused(f, keep, K.MARGIN))
    return keep, fp, fn, sum(1 for _, c, _ in F if c), len(F)

def main():
    scan = json.load(open(os.path.join(REL, "docs", "verification", "keepout_scan.json")))
    combo = json.load(open(os.path.join(REL, "docs", "verification", "interference_poses.json")))
    best = None
    for h in (80.0, 100.0, 124.7):
        keep, fp, fn, npos, n = fit(scan, h)
        print(f"drum height {h}: false refusals {fp} of {n - npos} clear poses, missed {fn} of {npos}", flush=True)
        if fn == 0 and (best is None or fp < best[1]): best = (h, fp, keep, npos, n)
    h, fp, keep, npos, n = best
    K.BASE_H = h; K.KEEP = keep
    test = []
    for r in combo:
        c = r["min_nonadjacent_mm"] <= THR and r["nonadj_pair"] != "J5_ring | j6_carrier"
        rf = refused(K.features(r["q"], r["grip"]), keep, K.MARGIN)
        test.append(dict(case=r["case"], collides=c, refused=rf, min_mm=r["min_nonadjacent_mm"], pair=r["nonadj_pair"]))
    missed = [t for t in test if t["collides"] and not t["refused"]]
    d = json.load(open(DATA)); d["base_h"] = h; d["keep"] = keep
    json.dump(d, open(DATA, "w"), indent=1)
    out = dict(base_r=K.BASE_R, base_h=h, keep=keep, margin=K.MARGIN, scan_poses=n, scan_colliding=npos,
               scan_false_refusals=fp, combo_poses=len(test), combo_colliding=sum(t["collides"] for t in test),
               combo_missed=missed, combo_false_refusals=sum(1 for t in test if t["refused"] and not t["collides"]), combo=test)
    json.dump(out, open(os.path.join(REL, "docs", "verification", "keepout_fit.json"), "w"), indent=1)
    print("drum height", h); print("KEEP", keep)
    print(f"scan: {npos} colliding of {n}, all refused; clear poses refused: {fp} of {n - npos}")
    print(f"combo test: {out['combo_colliding']} colliding, missed {len(missed)}, false refusals {out['combo_false_refusals']} of {len(test) - out['combo_colliding']}")
    for m in missed: print("  MISSED", m)

if __name__ == "__main__":
    main()
