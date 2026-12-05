"""Second held-out test of the host keep-out: new random poses (seeds 303, 404; cp5 scratch keepout_<seed>.json written by the same
mesh check as keepout_scan.json) that the fit never saw. Writes docs/verification/keepout_holdout.json.
    python tools/cp5_keepout_holdout.py /path/keepout_303.json /path/keepout_404.json"""
import json, os, sys
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); REL = os.path.dirname(HERE)
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(REL, "software"))
import fm_keepout_fit as KF
from fmarm import keepout as K
scan = [r for f in sys.argv[1:] for r in json.load(open(f))]
rows = []
for r in scan:
    c = KF.collides(r); rf = KF.refused(K.features(r["q"], r["grip"]), K.KEEP, K.MARGIN)
    rows.append(dict(q={k: round(v, 2) for k, v in r["q"].items()}, grip=round(r["grip"], 2), collides=c, refused=rf, min_nonadj_mm=r["min_nonadj"]))
out = dict(poses=len(rows), colliding=sum(r["collides"] for r in rows), missed=sum(1 for r in rows if r["collides"] and not r["refused"]),
           false_refusals=sum(1 for r in rows if r["refused"] and not r["collides"]), rows=rows)
json.dump(out, open(os.path.join(REL, "docs", "verification", "keepout_holdout.json"), "w"), indent=1)
print({k: v for k, v in out.items() if k != "rows"})
for r in rows:
    if r["collides"] and not r["refused"]: print("MISSED", r)
