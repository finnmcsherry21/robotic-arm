#!/bin/bash
# re-export the named parts' STEPs and probe them with the repo checker's wall rays
cd /workspace/fm-arm/release/cad
PY=/workspace/robotic-arm-check/venv/bin/python
for p in "$@"; do
  $PY -c "import fm_build as B; B.export_part('$p', '../step/parts/FM_$p.step')" 2>&1 | grep -v Warn
  timeout 600 $PY tools/wall_probe.py /tmp/ra/checks ../step/parts/FM_$p.step 3 2>&1 | grep -v Warn
done
