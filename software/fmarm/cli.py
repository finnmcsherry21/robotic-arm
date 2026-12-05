"""fmarm command line.

Examples
  fmarm --port /dev/ttyUSB0 status          (Windows: --port COM5)
  fmarm --port /dev/ttyUSB0 power on        (after an E-stop: release the button first)
  fmarm --port /dev/ttyUSB0 enable
  fmarm --port /dev/ttyUSB0 move J2 30 --speed 50
  fmarm --port /dev/ttyUSB0 movej 0 20 -40 20 0
  fmarm --port /dev/ttyUSB0 diag jog J3 200          (raw motor steps, for direction checks)
  fmarm --sim demo                                     (no hardware: built-in simulator)
Set FMARM_PORT to skip --port.
"""
import argparse
import os
import sys
import time

from . import __version__
from .arm import Arm, BOX_FAULTS, decode_faults
from .config import load_config
from .current import reminder_text
from .transport import DeviceError, LinkTimeout, open_transport


def _num(s):
    return None if s in ("-", "_") else float(s)


def print_status(arm: Arm):
    st = arm.status()
    print(f"arm state : {st.state}    motor power at arm: {st.vmot:.1f} V    calibrated: {'yes' if st.calibrated else 'NO'}")
    print("joint      step-count   encoder   limits")
    for i, name in enumerate(arm.names):
        j = arm.cfg.joint(name)
        enc = "  ---  " if st.enc[i] != st.enc[i] else f"{st.enc[i]:8.2f}"
        lim = "OPEN" if (i < 3 and st.limits & (1 << i)) else ("ok" if i < 3 else "(none)")
        mv = " moving" if st.moving & (1 << i) else ""
        print(f"  {name}  {st.pos[i]:9.2f} deg  {enc} deg  {lim:6s} [{j.lower_deg:g}, {j.upper_deg:g}]{mv}")
    print(f"  J6  {'off' if st.j6 is None else f'{st.j6:.1f} deg'}     gripper: {'off' if st.grip is None else f'{st.grip:.1f} mm'}")
    for t in st.fault_text:
        print("  FAULT:", t)
    if arm.has_box:
        b = arm.box_status()
        print(f"box       : relay {'CLOSED (motor power on)' if b.relay else 'open (motor power off)'}, "
              f"E-stop {'PRESSED' if b.estop_pressed else 'released'}, VMOT {b.vmot:.1f} V")
        for t in b.fault_text:
            print("  BOX FAULT:", t)


def cmd_demo(arm: Arm):
    print("Simulator demo: power on, enable, move, E-stop, recover.")
    arm.cal_done()
    arm.power_on()
    print("enable ->", arm.enable() or "ok")
    T = arm.move_joints([30, 20, -30, 15, 10], speed=100)
    print(f"movej planned {T:.2f} s")
    arm.wait_idle(timeout=T + 5)
    arm.servo(20); arm.grip(40)
    print_status(arm)
    sim = arm.t.sim
    print("\n-- pressing the E-stop --")
    sim.press_estop()
    print_status(arm)
    sim.release_estop()
    print("\n-- released; software reset (power on + enable) --")
    arm.power_on(); arm.enable()
    print_status(arm)


NOWAIT = "return at once instead of waiting for the move to finish (the arm then stops after 2 s: host timeout)"


def main(argv=None):
    p = argparse.ArgumentParser(prog="fmarm", description="FM arm control and commissioning tool",
                                formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    p.add_argument("--port", default=os.environ.get("FMARM_PORT"), help="serial port of the control box (or of the Mega with --direct)")
    p.add_argument("--sim", action="store_true", help="use the built-in simulator instead of hardware")
    p.add_argument("--direct", action="store_true", help="laptop is plugged into the Mega's USB directly (no control box)")
    p.add_argument("--version", action="version", version=f"fmarm {__version__}")
    sub = p.add_subparsers(dest="cmd", required=True)

    sub.add_parser("ping", help="check both boards answer, print firmware versions")
    sub.add_parser("status", help="state, positions, encoders, limits, faults, E-stop")
    sub.add_parser("joints", help="print the joint table (from the CAD files)")
    s = sub.add_parser("power", help="motor power on (= software reset after an E-stop) / off"); s.add_argument("onoff", choices=["on", "off"])
    sub.add_parser("enable", help="motors on (position from the absolute encoders, no homing move)")
    sub.add_parser("disable", help="motors off (arm may sag!)")
    sub.add_parser("stop", help="decelerate all joints to a stop, keep holding")
    sub.add_parser("estop", help="software E-stop (relay open + arm stopped)")
    s = sub.add_parser("move", help="move one joint to an angle"); s.add_argument("joint"); s.add_argument("deg", type=float); s.add_argument("--speed", type=float, default=100); s.add_argument("--no-wait", action="store_true", help=NOWAIT)
    s = sub.add_parser("jog", help="move one joint by an amount"); s.add_argument("joint"); s.add_argument("delta", type=float); s.add_argument("--speed", type=float, default=30); s.add_argument("--no-wait", action="store_true", help=NOWAIT)
    s = sub.add_parser("movej", help="coordinated move J1..J5 ('-' = leave alone)"); s.add_argument("degs", nargs=5); s.add_argument("--speed", type=float, default=100); s.add_argument("--no-wait", action="store_true", help=NOWAIT)
    s = sub.add_parser("servo", help="wrist roll J6 angle"); s.add_argument("deg", type=float)
    s = sub.add_parser("grip", help="gripper opening in mm"); s.add_argument("mm", type=float)
    sub.add_parser("servos-off", help="stop driving both servos")
    sub.add_parser("limits", help="which over-travel loops are open")
    s = sub.add_parser("wait", help="wait until no joint is moving"); s.add_argument("--timeout", type=float, default=30)
    sub.add_parser("demo", help="simulator walk-through (use with --sim)")
    s = sub.add_parser("box", help="control box only (works with the arm unplugged): status / power on|off / reset")
    s.add_argument("action", choices=["status", "on", "off", "reset"])

    d = sub.add_parser("diag", help="commissioning diagnostics").add_subparsers(dest="dcmd", required=True)
    d.add_parser("current", help="A4988 Vref / current-limit reminder for every driver")
    s = d.add_parser("jog", help="raw motor steps on one joint (no encoder checks)"); s.add_argument("joint"); s.add_argument("steps", type=int); s.add_argument("--hz", type=float, default=400)
    s = d.add_parser("encoder", help="raw AS5600 reading + magnet status"); s.add_argument("joint"); s.add_argument("--watch", action="store_true")
    s = d.add_parser("estop", help="watch the E-stop / relay while you press and release it"); s.add_argument("--seconds", type=float, default=30)
    d.add_parser("off", help="leave diagnostic mode (motors off)")
    d.add_parser("isr", help="step interrupt timing (cycles used of the budget)")
    s = d.add_parser("servo", help="send a raw servo calibration: J6 <center_us> <us_per_deg_x100> | GRIP <closed_us> <open_us>")
    s.add_argument("which", choices=["J6", "GRIP", "j6", "grip"]); s.add_argument("a", type=int); s.add_argument("b", type=int)

    c = sub.add_parser("cal", help="encoder zero / direction calibration").add_subparsers(dest="ccmd", required=True)
    c.add_parser("get")
    s = c.add_parser("zero", help="store the current encoder reading as the CAD zero pose"); s.add_argument("joint"); s.add_argument("--raw", type=int)
    s = c.add_parser("motor-sign", help="+1/-1 so + commands move the joint by the right-hand rule"); s.add_argument("joint"); s.add_argument("sign", type=int, choices=[1, -1])
    s = c.add_parser("encoder-sign", help="+1/-1 so the encoder counts up for + motion"); s.add_argument("joint"); s.add_argument("sign", type=int, choices=[1, -1])
    c.add_parser("done", help="mark calibrated and save to EEPROM")

    args = p.parse_args(argv)
    cfg = load_config()

    if args.cmd == "joints":
        for j in cfg.joints:
            extra = f"{j.ratio:g}:1, 1/{j.microstep} step, {j.steps_per_deg:.2f} steps/deg, max {j.step_rate_max_hz:.0f} Hz" if j.kind == "stepper" else "servo"
            print(f"{j.name}: axis {j.axis}, limits [{j.lower_deg:g}, {j.upper_deg:g}] deg, {j.vmax_deg_s:g} deg/s, {extra}, {j.motor}")
        print(f"gripper: {cfg.grip_min_mm:g}-{cfg.grip_max_mm:g} mm opening")
        print("zero pose = CAD zero (arm straight up); + = right-hand rule about the axis (URDF)")
        return 0
    if args.cmd == "diag" and args.dcmd == "current":
        print(reminder_text(cfg))
        return 0

    if args.sim:
        tr = open_transport("sim", direct=args.direct)
    elif args.port:
        tr = open_transport(args.port, direct=args.direct)
    else:
        p.error("give --port (or set FMARM_PORT), or --sim")
    arm = Arm(tr, cfg)
    try:
        return _run(arm, args) or 0
    except DeviceError as e:
        print("refused:", e, file=sys.stderr)
        return 2
    except LinkTimeout as e:
        print("no answer:", e, file=sys.stderr)
        print("check: USB cable/port, box powered, GX16 cable plugged in, arm powered (24V_LOG).", file=sys.stderr)
        return 3
    except ValueError as e:
        print("error:", e, file=sys.stderr)
        return 4
    finally:
        tr.close()


def _follow(arm: Arm, no_wait: bool):
    """Stay connected until the move ends. Polling STATUS is also the keep-alive: the Mega stops any move
    when the host has been silent for 2 s (HOST_TIMEOUT). Ctrl-C stops the arm."""
    if no_wait:
        print("ok (not waiting: the arm stops by itself after 2 s unless your program keeps talking to it)")
        return
    try:
        arm.wait_idle(timeout=600)
    except KeyboardInterrupt:
        arm.stop(); print("\nstopped (Ctrl-C)"); return
    print("ok, arrived")


def _box(arm: Arm, action: str):
    """Talk to the Nano only. Used in commissioning before the arm (W1 cable) is connected."""
    if not arm.has_box:
        print("no control box on this port (use the box's USB port, not --direct)"); return 1
    if action == "reset":
        left = int(arm.b("RESET").kv().get("f", "0"), 16)
        print("box faults cleared" if not left else "box faults still present (cause not gone)")
    elif action == "on":
        arm.b("POWER", "ON"); print("relay request ON (the E-stop must be released)")
    elif action == "off":
        arm.b("POWER", "OFF"); print("relay request OFF")
    b = arm.box_status()
    print(f"box: relay {'CLOSED' if b.relay else 'open'}, E-stop {'PRESSED' if b.estop_pressed else 'released'}, VMOT_SW {b.vmot:.1f} V")
    for t in b.fault_text:
        print("  BOX FAULT:", t)
    return 0


def _run(arm: Arm, a):
    c = a.cmd
    if c == "ping":
        for k, v in arm.ping().items():
            print(f"{k}: {v}")
    elif c == "status":
        print_status(arm)
    elif c == "power":
        if a.onoff == "on":
            arm.power_on(); print("motor power ON, arm faults cleared. Next: fmarm enable")
        else:
            arm.power_off(); print("motor power OFF")
    elif c == "enable":
        rec = arm.enable()
        print("enabled" + (f" - RECOVERY for {', '.join(rec)}: those joints only move back toward 0" if rec else ""))
    elif c == "disable":
        arm.disable(); print("motors off")
    elif c == "stop":
        arm.stop(); print("stopping")
    elif c == "estop":
        arm.estop(); print("E-STOP: relay open, arm stopped. Release the button (if pressed) and run: fmarm power on")
    elif c == "move":
        arm.move(a.joint, a.deg, a.speed); _follow(arm, a.no_wait)
    elif c == "jog":
        arm.jog(a.joint, a.delta, a.speed); _follow(arm, a.no_wait)
    elif c == "movej":
        print(f"ok, about {arm.move_joints([_num(x) for x in a.degs], a.speed):.2f} s"); _follow(arm, a.no_wait)
    elif c == "servo":
        arm.servo(a.deg); print("ok")
    elif c == "grip":
        arm.grip(a.mm); print("ok")
    elif c == "servos-off":
        arm.servos_off(); print("ok")
    elif c == "limits":
        lim = arm.limits()
        print("open (tripped or wire broken): " + ", ".join(lim) if lim else "all limit loops closed (J1-J3)")
    elif c == "wait":
        arm.wait_idle(a.timeout); print("idle")
    elif c == "demo":
        if not a.sim:
            print("demo only runs with --sim"); return 1
        cmd_demo(arm)
    elif c == "box":
        return _box(arm, a.action)
    elif c == "diag":
        return _diag(arm, a)
    elif c == "cal":
        if a.ccmd == "get":
            for k, v in arm.cal_get().items():
                print(f"{k}: {v}")
        elif a.ccmd == "zero":
            print("zero =", arm.cal_zero(a.joint, a.raw))
        elif a.ccmd == "motor-sign":
            arm.cal_motor_sign(a.joint, a.sign); print("ok (not saved until: fmarm cal done)")
        elif a.ccmd == "encoder-sign":
            arm.cal_encoder_sign(a.joint, a.sign); print("ok (not saved until: fmarm cal done)")
        elif a.ccmd == "done":
            arm.cal_done(); print("calibration saved to the Mega EEPROM")


def _diag(arm: Arm, a):
    d = a.dcmd
    if d == "jog":
        print(reminder_text(None).splitlines()[2])
        st = arm.status()
        if st.state != "DIAG":
            arm.diag_on()
        arm.diag_jog_raw(a.joint, a.steps, a.hz)
        print(f"jogging {a.joint.upper()} {a.steps} motor microsteps at {a.hz:g} Hz. "
              "Watch which way the joint turns; + should follow the right-hand rule about its axis "
              "(see: fmarm joints). Wrong way -> fmarm diag off; fmarm cal motor-sign <J> -1")
    elif d == "off":
        arm.diag_off(); print("diagnostic mode off, motors off")
    elif d == "isr":
        print(arm.diag_isr())
    elif d == "servo":
        arm.cal_servo(a.which, a.a, a.b); print("ok (not saved until: fmarm cal done)")
    elif d == "encoder":
        while True:
            e = arm.encoder(a.joint)
            mag = "magnet OK" if e["md"] and not e["ml"] and not e["mh"] else \
                ("NO MAGNET" if not e["md"] else ("magnet too WEAK/far" if e["ml"] else "magnet too STRONG/close"))
            print(f"{a.joint.upper()} raw {e['raw']:4d}  ({e['raw'] * 360 / 4096:6.1f} deg)  AGC {e['agc']:3d}  "
                  f"magnitude {e['mag']:4d}  {mag}")
            if not a.watch:
                break
            time.sleep(0.2)
    elif d == "estop":
        if not arm.has_box:
            print("needs the control box (not --direct)"); return 1
        print("Press and release the E-stop now. Ctrl-C to stop.")
        last = None
        t_end = time.monotonic() + a.seconds
        while time.monotonic() < t_end:
            b = arm.box_status()
            now = (b.relay, b.estop_pressed, b.nc, round(b.vmot), b.faults)
            if now != last:
                print(f"relay {'closed' if b.relay else 'open  '}  button {'PRESSED ' if b.estop_pressed else 'released'}  "
                      f"NC {'-' if b.nc is None else ('closed' if b.nc else 'OPEN')}  VMOT {b.vmot:4.1f} V  "
                      f"faults: {', '.join(decode_faults(b.faults, BOX_FAULTS)) or 'none'}")
                last = now
            for ev in arm.t.poll_events():
                print("  event:", ",".join(ev.fields[1:]))
            time.sleep(0.1)


if __name__ == "__main__":
    sys.exit(main())
