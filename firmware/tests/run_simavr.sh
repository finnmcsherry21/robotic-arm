#!/usr/bin/env bash
# Step-rate feasibility test for the Mega firmware, run in the simavr ATmega2560 simulator.
# Builds fm_mega with -DFM_SELFTEST (no encoders, motor power forced OK, limits forced OK),
# runs all five steppers at their maximum speed at once for 1.5 s and checks the timing numbers.
# Usage: firmware/tests/run_simavr.sh      (needs arduino-cli with arduino:avr, and simavr)
set -euo pipefail
here="$(cd "$(dirname "$0")/.." && pwd)"
build="${TMPDIR:-/tmp}/fm_mega_selftest"
cd "$here"
arduino-cli compile -b arduino:avr:mega --libraries libraries \
  --build-property "compiler.cpp.extra_flags=-DFM_SELFTEST" --build-path "$build" fm_mega >/dev/null
out="$(timeout 120 simavr -m atmega2560 -f 16000000 "$build/fm_mega.ino.elf" 2>&1 | sed 's/\x1b\[[0-9;]*m//g; s/\.\.$//' )"
echo "$out" | grep SELFTEST
python3 - "$out" <<'PY'
import re, sys
out = sys.argv[1]
m = re.search(r"isr_max_cycles=(\d+) isr_body_max=(\d+) budget=(\d+) loop_max_us=(\d+) plan_overruns=(\d+)", out)
assert m, "selftest summary line missing"
isr_max, body, budget, loop_us, overruns = map(int, m.groups())
ok = True
def check(cond, msg):
    global ok
    print(("PASS " if cond else "FAIL ") + msg); ok &= cond
check(isr_max < budget, f"step interrupt finishes inside one tick ({isr_max} of {budget} cycles, incl. waiting behind other interrupts)")
check(body * 100 // budget <= 50, f"step interrupt body uses <= 50% of the CPU at the worst moment ({body}/{budget} = {100*body/budget:.0f}%)")
check(overruns == 0, f"2 ms planner never late (overruns={overruns})")
check(loop_us < 4000, f"longest main-loop pass {loop_us} us < 4000 us (host link and encoder polling keep up)")
for j, steps, vend, vmax in re.findall(r"SELFTEST J(\d) steps=(-?\d+) v_end=(-?\d+) vmax=(\d+)", out):
    check(int(vend) == int(vmax) and int(steps) > 0, f"J{j} reached {vend} of {vmax} steps/s, {steps} steps issued")
m = re.search(r"movej reply: #A,2,OK,t=([\d.]+)", out)
check(bool(m), "coordinated MOVEJ accepted" + (f" (planned {m.group(1)} s)" if m else ""))
m2 = re.search(r"movej_time_ms=(\d+) moving_mask=(\d+)", out)
check(bool(m2) and m2.group(2) == "0", "all axes stopped after the MOVEJ" + (f" ({m2.group(1)} ms)" if m2 else ""))
for j, pos, tgt in re.findall(r"SELFTEST J(\d) final_pos=(-?\d+) target=(-?\d+)", out):
    check(pos == tgt, f"J{j} landed exactly on its target after reversing ({pos} / {tgt} microsteps)")
m3 = re.search(r"rest movej reply: #A,3,OK,t=([\d.]+)", out)
check(bool(m3), "MOVEJ from rest accepted")
done = re.findall(r"SELFTEST J(\d) rest_done_ms=(\d+) pos=(-?\d+)", out)
if m3 and done:
    T = float(m3.group(1)); ts = [int(t)/1000 for _, t, _ in done]
    check(all(int(p) == 0 for _, _, p in done), "all axes back exactly at 0")
    check(max(ts) - min(ts) < 0.1 and abs(max(ts) - T) < 0.1, f"coordinated: all axes finish together on the planned time (planned {T:.2f} s, finished {min(ts):.2f}-{max(ts):.2f} s)")
sys.exit(0 if ok else 1)
PY
