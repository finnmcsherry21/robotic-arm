"""Re-open every exported STEP and compare it with the source model (fm_model.json from fm_build.py).
    python fm_verify_step.py   -> ../docs/verification/step_reopen.csv + summary on stdout
Checks: AP242 schema and millimetre units in the file header, the file re-reads, BRepCheck validity, one solid per part,
volume and bounding box within tolerance of the source, and for the assembly: component count, names and placements."""
import csv, json, os, re, sys
import numpy as np
from OCP.STEPControl import STEPControl_Reader
from OCP.IFSelect import IFSelect_RetDone
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.GProp import GProp_GProps
from OCP.BRepGProp import BRepGProp
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SOLID
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TDF import TDF_LabelSequence
from OCP.TDataStd import TDataStd_Name

HERE = os.path.dirname(os.path.abspath(__file__)); REL = os.path.dirname(HERE)
M = json.load(open(os.path.join(HERE, "fm_model.json")))

def header_ok(path):
    txt = open(path, "r", errors="ignore").read()   # whole file: big parts put the unit block far down
    ap242 = "AP242" in txt.upper() or "MANAGED_MODEL_BASED_3D_ENGINEERING" in txt.upper()
    mm = bool(re.search(r"SI_UNIT\s*\(\s*\.MILLI\.\s*,\s*\.METRE\.\s*\)", txt))
    return ap242, mm

def read(path):
    r = STEPControl_Reader()
    if r.ReadFile(path) != IFSelect_RetDone: return None
    r.TransferRoots(); return r.OneShape()

def nsolids(s):
    e = TopExp_Explorer(s, TopAbs_SOLID); n = 0
    while e.More(): n += 1; e.Next()
    return n

def vol(s):
    g = GProp_GProps(); BRepGProp.VolumeProperties_s(s, g); return g.Mass()

def bbox(s):
    b = Bnd_Box(); BRepBndLib.AddOptimal_s(s, b, False, False); return list(b.Get())   # xmin ymin zmin xmax ymax zmax

def main():
    rows = []; bad = 0
    for p, d in sorted(M["parts"].items()):
        path = os.path.join(REL, d["step"])
        ap, mm = header_ok(path)
        s = read(path)
        if s is None:
            rows.append(dict(file=d["step"], reread=False)); bad += 1; continue
        v = vol(s); bb = bbox(s); src = d["bbox"]
        bb_src = [src[0], src[2], src[4], src[1], src[3], src[5]]
        dv = abs(v - d["volume_mm3"]) / max(d["volume_mm3"], 1e-9)
        dbb = max(abs(a - b) for a, b in zip(bb, bb_src))
        ok = ap and mm and BRepCheck_Analyzer(s).IsValid() and nsolids(s) == 1 and dv < 1e-4 and dbb < 0.05
        bad += not ok
        rows.append(dict(file=d["step"], reread=True, ap242=ap, mm=mm, valid=BRepCheck_Analyzer(s).IsValid(), solids=nsolids(s),
                         volume_mm3=round(v, 2), volume_rel_err=f"{dv:.2e}", bbox_max_err_mm=round(dbb, 4), ok=ok))
    # assembly: names + placements through XCAF
    path = os.path.join(REL, "step", "FM_arm_assembly.step")
    ap, mm = header_ok(path)
    doc = TDocStd_Document(TCollection_ExtendedString("doc"))
    rd = STEPCAFControl_Reader(); rd.SetNameMode(True)
    assert rd.ReadFile(path) == IFSelect_RetDone and rd.Transfer(doc)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    tops = TDF_LabelSequence(); st.GetFreeShapes(tops)
    comps = {}
    def walk(lab, T):
        seq = TDF_LabelSequence(); st.GetComponents_s(lab, seq)
        for i in range(1, seq.Length() + 1):
            c = seq.Value(i)
            nm = TDataStd_Name(); name = c.FindAttribute(TDataStd_Name.GetID_s(), nm) and nm.Get().ToExtString() or ""
            loc = st.GetLocation_s(c).Transformation()
            Tc = np.eye(4)
            for r in range(3):
                for k in range(4): Tc[r, k] = loc.Value(r + 1, k + 1)
            ref = c
            from OCP.TDF import TDF_Label
            refl = TDF_Label()
            if st.GetReferredShape_s(c, refl): ref = refl
            sub = TDF_LabelSequence(); st.GetComponents_s(ref, sub)
            if sub.Length() > 0: walk(ref, T @ Tc)
            else: comps[name] = T @ Tc
    for i in range(1, tops.Length() + 1): walk(tops.Value(i), np.eye(4))
    want = {d["instance"]: np.array(d["T_world_zero"]) for d in M["instances"]}
    missing = sorted(set(want) - set(comps)); extra = sorted(set(comps) - set(want))
    perr = max((np.abs(comps[n] - want[n]).max() for n in want if n in comps), default=-1)
    asm_ok = ap and mm and not missing and not extra and perr < 1e-6
    bad += not asm_ok
    rows.append(dict(file="step/FM_arm_assembly.step", reread=True, ap242=ap, mm=mm, solids=len(comps), ok=asm_ok,
                     volume_mm3="", volume_rel_err="", bbox_max_err_mm=f"placement max err {perr:.2e}; missing {len(missing)}; extra {len(extra)}"))
    os.makedirs(os.path.join(REL, "docs", "verification"), exist_ok=True)
    keys = ["file", "reread", "ap242", "mm", "valid", "solids", "volume_mm3", "volume_rel_err", "bbox_max_err_mm", "ok"]
    with open(os.path.join(REL, "docs", "verification", "step_reopen.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); [w.writerow({k: r.get(k, "") for k in keys}) for r in rows]
    print(f"files {len(rows)}, failing {bad}; assembly components {len(comps)} (expected {len(want)}), missing {missing[:5]}, extra {extra[:5]}, placement err {perr:.2e}")

if __name__ == "__main__":
    main()
