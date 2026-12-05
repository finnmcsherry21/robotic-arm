# fmarm

Host control package and command-line tool for the FM 6-axis desktop arm.

    pip install ./software            # from release/ ; add [test] for pytest
    fmarm --sim demo                  # no hardware needed
    fmarm --port /dev/ttyUSB0 status  # Windows: --port COM5

Protocol: `../docs/protocol.md`. Commissioning procedure: `../docs/commissioning.md`.
The joint table (`fmarm/data/joint_config.json`) is generated from the CAD files by
`tools/gen_joint_config.py`; `pytest` fails if it is stale.

## Moves and the 2 s host timeout

The arm stops any move by itself if the laptop has been silent for 2 s, so a crashed program cannot leave it
running. `fmarm move`, `jog` and `movej` therefore **wait** and keep polling until the joint arrives (Ctrl-C stops
the arm). In your own Python code, call `arm.wait_idle()` after a move, or keep calling `arm.status()`.
`--no-wait` returns at once, and the move is then cut off after 2 s (commissioning step 11.4 uses this on purpose).

Box-only commands for commissioning, which work with the arm cable unplugged: `fmarm box status|on|off|reset`.
