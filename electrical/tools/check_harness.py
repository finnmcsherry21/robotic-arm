"""Cross-check the harness CSV against the netlist KiCad exported from the schematic.

    python electrical/tools/check_harness.py [--netlist kicad/fm_arm.net] [--harness harness/fm_harness.csv] [--selftest]

Checks
  1. every harness endpoint (ref + pin) exists in the KiCad netlist (refs SPn = solder splices, harness only)
  2. the signal name on each harness row equals the KiCad net of both of its ends
  3. no harness path joins two different nets (short)
  4. every net's pins are all reached and joined by harness conductors (nothing left unwired / open)
--selftest also corrupts the harness in three ways and confirms each is caught.
Exit code 0 = pass.
"""
import argparse
import csv
import pathlib
import re
import sys

HERE = pathlib.Path(__file__).resolve().parents[1]


def parse_netlist(path):
    txt = pathlib.Path(path).read_text()
    pin_net, nets = {}, {}
    for m in re.finditer(r'\(net \(code "\d+"\) \(name "([^"]*)"\)(.*?)\)\s*(?=\(net \(code|\)\s*\)\s*$)', txt, re.S):
        name = m.group(1).lstrip("/")
        nodes = re.findall(r'\(node \(ref "([^"]+)"\) \(pin "([^"]+)"\)', m.group(2))
        if name.startswith("unconnected-") or name.startswith("Net-("):
            for n in nodes:
                pin_net[n] = None
            continue
        nets[name] = set(nodes)
        for n in nodes:
            pin_net[n] = name
    comps = set(re.findall(r'\(comp \(ref "([^"]+)"\)', txt))
    return pin_net, nets, comps


def load_rows(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


class UF:
    def __init__(self):
        self.p = {}

    def find(self, x):
        self.p.setdefault(x, x)
        while self.p[x] != x:
            self.p[x] = self.p[self.p[x]]
            x = self.p[x]
        return x

    def union(self, a, b):
        self.p[self.find(a)] = self.find(b)


def check(rows, pin_net, nets, quiet=False):
    errs = []
    uf = UF()
    is_splice = lambda ref: re.fullmatch(r"SP\d+", ref) is not None
    for r in rows:
        ends = [(r["from_ref"], r["from_pin"]), (r["to_ref"], r["to_pin"])]
        for ref, pin in ends:
            if is_splice(ref):
                continue
            if (ref, pin) not in pin_net:
                errs.append(f"{r['wire_id']}: {ref}.{pin} does not exist in the schematic netlist")
            elif pin_net[(ref, pin)] is None:
                errs.append(f"{r['wire_id']}: {ref}.{pin} is a no-connect pin in the schematic")
            elif pin_net[(ref, pin)] != r["signal"]:
                errs.append(f"{r['wire_id']}: {ref}.{pin} is net {pin_net[(ref, pin)]} in the schematic, harness says {r['signal']}")
        uf.union(ends[0], ends[1])
    # shorts: one harness group touching two nets
    groups = {}
    for node in list(uf.p):
        groups.setdefault(uf.find(node), set()).add(node)
    for g in groups.values():
        gnets = {pin_net.get(n) for n in g if not is_splice(n[0]) and pin_net.get(n)}
        if len(gnets) > 1:
            errs.append(f"SHORT: harness joins nets {sorted(gnets)} via {sorted('.'.join(n) for n in g)[:6]}...")
    # opens: every pin of every net reached, all in one group
    for net, pins in sorted(nets.items()):
        missing = [p for p in pins if p not in uf.p]
        if missing:
            errs.append(f"OPEN: net {net}: pins never wired: {', '.join(sorted('.'.join(p) for p in missing))}")
        present = [p for p in pins if p in uf.p]
        roots = {uf.find(p) for p in present}
        if len(roots) > 1:
            parts = [sorted('.'.join(p) for p in present if uf.find(p) == r) for r in roots]
            errs.append(f"OPEN: net {net} is split into {len(roots)} unconnected groups: " + " | ".join(", ".join(x[:4]) for x in parts))
    return errs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--netlist", default=str(HERE / "kicad" / "fm_arm.net"))
    ap.add_argument("--harness", default=str(HERE / "harness" / "fm_harness.csv"))
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args()
    pin_net, nets, comps = parse_netlist(a.netlist)
    rows = load_rows(a.harness)
    errs = check(rows, pin_net, nets)
    wired = {(r[k + "_ref"], r[k + "_pin"]) for r in rows for k in ("from", "to")}
    n_pins = sum(len(p) for p in nets.values())
    print(f"netlist: {len(comps)} components, {len(nets)} nets, {n_pins} connected pins")
    print(f"harness: {len(rows)} rows ({sum(1 for r in rows if r['cable'] in ('W1', 'W3', 'W4', 'W5', 'W6'))} cable conductors), "
          f"{len([w for w in wired if not w[0].startswith('SP')])} distinct pins touched")
    if errs:
        print(f"FAIL: {len(errs)} problem(s)")
        for e in errs:
            print("  -", e)
    else:
        print("PASS: every harness conductor matches the schematic net at both ends, no shorts, every net fully wired")
    ok = not errs
    if a.selftest:
        import copy
        tests = []
        r1 = copy.deepcopy(rows)          # swap RS-485 A/B at the GX16 plug
        for r in r1:
            if r["wire_id"] in ("W1-05", "W1-06"):
                r["to_pin"] = "6" if r["to_pin"] == "5" else "5"
        tests.append(("swapped W1 A/B conductors", r1))
        r2 = [r for r in rows if not (r["cable"] == "W4" and r["signal"] == "ENC3_SDA")]
        tests.append(("missing encoder J3 SDA conductor", r2))
        r3 = copy.deepcopy(rows)
        for r in r3:
            if r["cable"] == "MLEAD" and r["from_ref"] == "M1" and r["from_pin"] == "2":
                r["to_pin"] = "X.1A"
        tests.append(("J1 motor GRN lead on the wrong header pin", r3))
        for name, rr in tests:
            e = check(rr, pin_net, nets)
            print(f"selftest '{name}': {'caught' if e else 'NOT CAUGHT'} ({len(e)} problem(s); first: {e[0] if e else '-'})")
            ok &= bool(e)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
