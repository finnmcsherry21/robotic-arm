"""Random-pose CAD collision scan for the host keep-out fit (input to cad/fm_keepout_fit.py).
Run from the repo root:  python cad/tools/keepout_scan.py [n=500] [seed=1]  -> docs/verification/keepout_scan.json"""
import sys, os, json, random
HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, HERE); os.chdir(HERE)
import fm_interference as FI
from fm_params import LIMITS, GRIP_LIMITS
n = int(sys.argv[1]) if len(sys.argv) > 1 else 500
random.seed(int(sys.argv[2]) if len(sys.argv) > 2 else 1)
OUT = os.path.join(os.path.dirname(HERE), "docs", "verification", "keepout_scan.json")
out = []
for i in range(n):
    q = {j: random.uniform(*LIMITS[j]) for j in LIMITS}; g = random.uniform(*GRIP_LIMITS)
    res = FI.check(q, g)
    (dn, kn, nn), _ = FI.summarise(res)
    out.append(dict(q=q, grip=g, min_nonadj=dn, pair=list(kn), names=list(nn),
                    pairs={f"{a}|{b}": d for (a, b), (d, _) in res.items() if (a, b) not in FI.ADJ}))
    if i % 25 == 0:
        json.dump(out, open(OUT, "w")); print(i, flush=True)
json.dump(out, open(OUT, "w")); print("done", len(out))
