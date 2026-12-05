"""Generate the KiCad 9 project for the FM arm from fm_design.py.

Writes electrical/kicad/: fm_arm.kicad_pro, fm_arm.kicad_sch, fm.kicad_sym, sym-lib-table.
The schematic is drawn net-label style: every pin has a short wire and a net label, components
are grouped by where they live (control box / arm base / on the arm). Run from anywhere:
    python electrical/tools/gen_schematic.py
then
    kicad-cli sch erc electrical/kicad/fm_arm.kicad_sch
    kicad-cli sch export netlist electrical/kicad/fm_arm.kicad_sch -o electrical/kicad/fm_arm.net
"""
import json
import pathlib
import sys
import uuid

sys.path.insert(0, str(pathlib.Path(__file__).parent))
from fm_design import D, KINDS  # noqa: E402

OUT = pathlib.Path(__file__).resolve().parents[1] / "kicad"
G = 2.54
NS = uuid.UUID("6f6d2d61-726d-4b69-9361-645f736368ff")


def uid(*parts):
    return str(uuid.uuid5(NS, "/".join(map(str, parts))))


def q(s):
    return '"' + str(s).replace("\\", "\\\\").replace('"', '\\"') + '"'


def snap(v):
    return round(v / G) * G


def font(hide=False, justify=None):
    j = f" (justify {justify})" if justify else ""
    h = " (hide yes)" if hide else ""
    return f"(effects (font (size 1.27 1.27)){j}{h})"


def sym_geom(kind):
    desc, left, right = KINDS[kind]
    n = max(len(left), len(right), 1)
    lw = max([len(p[1]) for p in left] or [0])
    rw = max([len(p[1]) for p in right] or [0])
    w = snap(max(12.7, (lw + rw) * 1.3 + 7.62))
    if kind in ("R", "FUSE", "LEVER2", "C_POL", "LED"):
        w = 7.62 + (2.54 if kind == "FUSE" else 0)
    h = (n + 1) * G
    return desc, left, right, w, h


def lib_symbol(kind, prefix=""):
    desc, left, right, w, h = sym_geom(kind)
    name = prefix + kind
    power = kind == "PWR_FLAG"
    top = h / 2
    s = [f"(symbol {q(name)}"]
    if power:
        s.append("(power) (pin_numbers (hide yes)) (pin_names (offset 0) (hide yes))")
    else:
        s.append("(pin_names (offset 0.508))" if kind not in ("R", "FUSE", "LEVER2", "C_POL", "LED") else "(pin_names (offset 0.508) (hide yes))")
    s.append("(exclude_from_sim no) (in_bom yes) (on_board yes)")
    ref = {"PWR_FLAG": "#FLG"}.get(kind, "U")
    s.append(f"(property \"Reference\" {q(ref)} (at 0 {top + 1.27:.2f} 0) {font(hide=power)})")
    s.append(f"(property \"Value\" {q(kind)} (at 0 {-top - 1.27:.2f} 0) {font()})")
    s.append(f"(property \"Footprint\" \"\" (at 0 0 0) {font(hide=True)})")
    s.append(f"(property \"Datasheet\" \"\" (at 0 0 0) {font(hide=True)})")
    s.append(f"(property \"Description\" {q(desc)} (at 0 0 0) {font(hide=True)})")
    base = kind
    if power:
        s.append(f"(symbol \"{base}_0_1\" (polyline (pts (xy 0 0) (xy 0 1.27) (xy -1.016 1.905) (xy 0 2.54) (xy 1.016 1.905) (xy 0 1.27)) "
                 "(stroke (width 0) (type default)) (fill (type none))))")
        s.append(f"(symbol \"{base}_1_1\" (pin power_out line (at 0 0 90) (length 0) (name \"1\" {font()}) (number \"1\" {font()})))")
        s.append(")")
        return "\n".join(s)
    s.append(f"(symbol \"{base}_0_1\" (rectangle (start {-w / 2:.2f} {top:.2f}) (end {w / 2:.2f} {-top:.2f}) "
             "(stroke (width 0.254) (type default)) (fill (type background))))")
    pins = []
    for k, (num, pname, ptype) in enumerate(left):
        y = top - G * (k + 1)
        pins.append(f"(pin {ptype} line (at {-w / 2 - G:.2f} {y:.2f} 0) (length {G}) (name {q(pname)} {font()}) (number {q(num)} {font()}))")
    for k, (num, pname, ptype) in enumerate(right):
        y = top - G * (k + 1)
        pins.append(f"(pin {ptype} line (at {w / 2 + G:.2f} {y:.2f} 180) (length {G}) (name {q(pname)} {font()}) (number {q(num)} {font()}))")
    s.append(f"(symbol \"{base}_1_1\" " + " ".join(pins) + ")")
    s.append(")")
    return "\n".join(s)


def pin_points(kind, sx, sy):
    """Schematic coordinates of each pin's connection point (+ which side)."""
    desc, left, right, w, h = sym_geom(kind)
    top = h / 2
    pts = {}
    for k, (num, _, _) in enumerate(left):
        pts[num] = (sx - w / 2 - G, sy - (top - G * (k + 1)), "L")
    for k, (num, _, _) in enumerate(right):
        pts[num] = (sx + w / 2 + G, sy - (top - G * (k + 1)), "R")
    return pts


AREAS = [("BOX", "CONTROL BOX (desk side)"), ("BASE", "ARM BASE (Mega + CNC shield + proto module)"), ("ARM", "ON THE ARM (encoders, J4/J5 motors, servos, limits)")]


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    root = uid("root")
    kinds = sorted({c["kind"] for c in D.values()})
    lib = ["(kicad_symbol_lib (version 20241209) (generator \"fm_gen\") (generator_version \"9.0\")"]
    lib += [lib_symbol(k) for k in kinds]
    lib.append(")")
    (OUT / "fm.kicad_sym").write_text("\n".join(lib) + "\n")
    (OUT / "sym-lib-table").write_text('(sym_lib_table\n  (version 7)\n  (lib (name "fm")(type "KiCad")(uri "${KIPRJMOD}/fm.kicad_sym")(options "")(descr "FM arm symbols"))\n)\n')

    items = []
    texts = []
    # --- layout: area columns, shelf packing inside each column
    col_x = {"BOX": 15.24, "BASE": 15.24, "ARM": 15.24}
    widths = {"BOX": 520, "BASE": 520, "ARM": 520}
    y0 = 25.4
    y_area = y0
    label_room = 33.02
    for area, title in AREAS:
        comps = [r for r in D if D[r]["area"] == area and D[r]["kind"] != "PWR_FLAG"]
        if area == "BOX":
            comps += [r for r in D if D[r]["kind"] == "PWR_FLAG"]
        def keyf(r):
            k = D[r]["kind"]
            order = ["PSU_24V", "DCJACK", "FUSE", "RELAY", "ESTOP", "ULN", "BUCK", "NANO", "RS485", "MEGA_CNC", "A4988", "TCA9548A", "AS5600",
                     "GX16_8", "LEVER6", "LEVER5", "LEVER4", "LEVER3", "LEVER2", "STEPPER", "LIMIT", "SERVO", "FAN", "R", "C_POL", "LED", "PWR_FLAG"]
            return (order.index(k) if k in order else 99, r)
        comps.sort(key=keyf)
        texts.append((col_x[area], y_area, f"{title}", 3.0))
        x, y, shelf_h = col_x[area] + label_room, y_area + 12.7, 0
        for ref in comps:
            c = D[ref]
            _, left, right, w, h = sym_geom(c["kind"])
            cell_w = w + 2 * G + (label_room if left else 5.08) + (label_room if right else 5.08)
            if x + cell_w > col_x[area] + 1150:
                x, y, shelf_h = col_x[area] + label_room, y + shelf_h + 10.16, 0
            sx = snap(x + (label_room if left else 5.08) + w / 2 + G - label_room)
            sy = snap(y + h / 2 + 5.08)
            c["_at"] = (sx, sy)
            x += cell_w + 5.08
            shelf_h = max(shelf_h, h + 10.16)
        y_area = y + shelf_h + 20.32
    paper_w, paper_h = 1220, int(y_area + 20)

    # --- symbols, stubs, labels, no-connects
    for ref, c in D.items():
        kind = c["kind"]
        sx, sy = c["_at"]
        _, left, right, w, h = sym_geom(kind)
        props = [f"(property \"Reference\" {q(ref)} (at {sx:.2f} {sy - h / 2 - 1.27:.2f} 0) {font(hide=kind == 'PWR_FLAG')})",
                 f"(property \"Value\" {q(c['value'])} (at {sx:.2f} {sy + h / 2 + 1.27:.2f} 0) {font(hide=kind == 'PWR_FLAG')})",
                 f"(property \"Footprint\" \"\" (at {sx:.2f} {sy:.2f} 0) {font(hide=True)})",
                 f"(property \"Datasheet\" \"\" (at {sx:.2f} {sy:.2f} 0) {font(hide=True)})",
                 f"(property \"Location\" {q(c['area'])} (at {sx:.2f} {sy:.2f} 0) {font(hide=True)})"]
        for k, v in c["props"].items():
            props.append(f"(property {q(k.capitalize())} {q(v)} (at {sx:.2f} {sy:.2f} 0) {font(hide=True)})")
        pins_s = " ".join(f"(pin {q(num)} (uuid {q(uid(ref, 'pin', num))}))" for num, _, _ in left + right)
        dnp = "yes" if c["props"].get("fit") == "if needed" else "no"
        items.append(f"(symbol (lib_id \"fm:{kind}\") (at {sx:.2f} {sy:.2f} 0) (unit 1) (exclude_from_sim no) (in_bom yes) (on_board yes) (dnp {dnp}) "
                     f"(uuid {q(uid(ref))}) {' '.join(props)} {pins_s} "
                     f"(instances (project \"fm_arm\" (path {q('/' + root)} (reference {q(ref)}) (unit 1)))))")
        if kind == "PWR_FLAG":
            px, py = sx, sy
            net = c["pins"]["1"]
            items.append(f"(wire (pts (xy {px:.2f} {py:.2f}) (xy {px:.2f} {py + G:.2f})) (stroke (width 0) (type default)) (uuid {q(uid(ref, 'w'))}))")
            items.append(f"(label {q(net)} (at {px:.2f} {py + G:.2f} 0) {font(justify='left bottom')} (uuid {q(uid(ref, 'l'))}))")
            continue
        for num, (px, py, side) in pin_points(kind, sx, sy).items():
            net = c["pins"].get(num, "__missing__")
            if net == "__missing__":
                raise SystemExit(f"{ref} pin {num} not assigned in fm_design.py")
            if net is None:
                items.append(f"(no_connect (at {px:.2f} {py:.2f}) (uuid {q(uid(ref, 'nc', num))}))")
                continue
            ex = px - G if side == "L" else px + G
            items.append(f"(wire (pts (xy {px:.2f} {py:.2f}) (xy {ex:.2f} {py:.2f})) (stroke (width 0) (type default)) (uuid {q(uid(ref, 'w', num))}))")
            ang, just = (180, "right bottom") if side == "L" else (0, "left bottom")
            items.append(f"(label {q(net)} (at {ex:.2f} {py:.2f} {ang}) {font(justify=just)} (uuid {q(uid(ref, 'l', num))}))")
        extra = set(c["pins"]) - {p[0] for p in left + right}
        if extra:
            raise SystemExit(f"{ref}: pins {extra} not in symbol {kind}")

    for k, (tx, ty, t, size) in enumerate(texts):
        items.append(f"(text {q(t)} (exclude_from_sim no) (at {tx:.2f} {ty:.2f} 0) (effects (font (size {size} {size}) (thickness 0.6) (bold yes)) (justify left bottom)) (uuid {q(uid('text', k))}))")
    notes = ("FM arm electrical schematic - generated by electrical/tools/gen_schematic.py from fm_design.py; do not edit by hand. "
             "Net-label style: pins with the same label are connected. Physical wiring (which wire, which cable) is in harness/fm_harness.csv. "
             "R20-R29 (DNP) = downstream I2C pull-ups, fit only if the AS5600 modules have none.")
    items.append(f"(text {q(notes)} (exclude_from_sim no) (at 15.24 12.7 0) {font(justify='left bottom')} (uuid {q(uid('notes'))}))")

    libsyms = "\n".join(lib_symbol(k, prefix="fm:") for k in kinds)
    sch = [f"(kicad_sch (version 20250114) (generator \"eeschema\") (generator_version \"9.0\") (uuid {q(root)})",
           f"(paper \"User\" {paper_w} {paper_h})",
           "(title_block (title \"FM 6-axis desktop arm - electrical\") (rev \"1.0\") (company \"Finn McSherry\") (comment 1 \"generated from electrical/tools/fm_design.py\"))",
           f"(lib_symbols\n{libsyms}\n)"]
    sch += items
    sch.append("(sheet_instances (path \"/\" (page \"1\")))")
    sch.append("(embedded_fonts no)")
    sch.append(")")
    (OUT / "fm_arm.kicad_sch").write_text("\n".join(sch) + "\n")
    pro = {"meta": {"filename": "fm_arm.kicad_pro", "version": 3}, "schematic": {"legacy_lib_dir": "", "legacy_lib_list": []},
           "sheets": [[root, "Root"]], "erc": {"erc_exclusions": [], "meta": {"version": 0}, "pin_map": [], "rule_severities": {}},
           "boards": [], "text_variables": {}}
    (OUT / "fm_arm.kicad_pro").write_text(json.dumps(pro, indent=2) + "\n")
    print(f"wrote {OUT}: {len(D)} symbols, paper {paper_w}x{paper_h} mm")


if __name__ == "__main__":
    main()
