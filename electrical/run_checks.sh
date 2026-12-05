#!/usr/bin/env bash
# Regenerate the KiCad project from tools/fm_design.py, run ERC, export the netlist,
# regenerate the harness CSV and cross-check it against the netlist. Exit != 0 on any failure.
set -euo pipefail
cd "$(dirname "$0")"
python3 tools/gen_schematic.py
cd kicad
kicad-cli sch erc fm_arm.kicad_sch -o erc.rpt --exit-code-violations
grep -E "ERC messages" erc.rpt
kicad-cli sch export netlist fm_arm.kicad_sch -o fm_arm.net
kicad-cli sch export pdf fm_arm.kicad_sch -o fm_arm.pdf
kicad-cli sch export svg fm_arm.kicad_sch -o .
cd ..
python3 harness/harness_source.py
python3 tools/check_harness.py --selftest
# drawings and the electrical design numbers (need matplotlib: use the project venv if present)
PY=python3
[ -x ../../venv-elec/bin/python ] && PY=../../venv-elec/bin/python
"$PY" tools/gen_drawings.py
"$PY" tools/elec_calcs.py > /dev/null
echo "drawings + electrical/calc/elec_checks.md regenerated"
