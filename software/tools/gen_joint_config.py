"""Generate the joint table used by the firmware and the Python package.

Single source of truth for geometry = the CAD worker's files:
  release/cad/fm_params.py   (LIMITS, VEL, BELTS (J1), IC_N (inline gearbox J2-J5), GRIP_LIMITS)
  release/cad/fm_model.json  (joint axes / parents = URDF convention)
Electrical choices (microstepping, accelerations, driver slot, pins) live in ELEC below.

Run:  python software/tools/gen_joint_config.py      (from release/)
Writes software/fmarm/data/joint_config.json and firmware/fm_mega/joint_config.h.
Never hand-edit those two outputs. tests/test_joint_config.py re-runs this and fails if
they are stale or disagree with the CAD files.
"""
import importlib.util
import json
import math
import pathlib
import sys

REL = pathlib.Path(__file__).resolve().parents[2]          # release/
CAD = REL / "cad"

# ---- electrical choices (CP2, approved) -------------------------------------------
FULL_STEPS = 200                     # 1.8 deg motors (17HS16-2004S, 17HS08-1004S datasheets)
ELEC = {
    #      microstep  accel deg/s^2  motor            driver slot          follow-error deg
    "J1": dict(microstep=16, accel=30.0, motor="17HS16-2004S", slot="shield X", follow_err=3.0),
    "J2": dict(microstep=16, accel=36.0, motor="17HS16-2004S", slot="shield Y", follow_err=3.0),
    "J3": dict(microstep=16, accel=60.0, motor="17HS16-2004S", slot="shield Z", follow_err=3.0),
    "J4": dict(microstep=16, accel=90.0, motor="17HS08-1004S", slot="shield A (D12/D13)", follow_err=4.0),
    "J5": dict(microstep=16, accel=90.0, motor="17HS08-1004S", slot="proto A4988 #5", follow_err=4.0),
}
SERVO = {
    "J6": dict(accel=180.0, us_center=1500, us_per_deg=500.0 / 60.0),   # MG996R ~120 deg over 1000-2000 us (doc)
    "GRIP": dict(us_closed=1000, us_open=2000),                       # calibrate with `fmarm diag servo`
}
CYCLOID_RATIO = 20.0   # CP6 inline gearbox: 21-lobe printed ring / 20-lobe disc (fm_params IC_N = 21), on the motor shaft


def load_params():
    spec = importlib.util.spec_from_file_location("fm_params", CAD / "fm_params.py")
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def build():
    P = load_params()
    model = json.loads((CAD / "fm_model.json").read_text())
    jdef = {j["name"]: j for j in model["joints"]}
    assert P.IC_N - 1 == CYCLOID_RATIO, "inline gearbox ratio changed in CAD; update CYCLOID_RATIO"
    joints = []
    for name in ["J1", "J2", "J3", "J4", "J5"]:
        if name == "J1":
            L, z1, z2 = P.BELTS[name]; ratio = z2 / z1; belt = f"GT2 {z1}T->{z2}T, {L} mm loop"   # J1: belt only (CP2)
        else:
            ratio = CYCLOID_RATIO; belt = "none (20:1 inline cycloid on the motor face)"
        e = ELEC[name]
        spd = FULL_STEPS * e["microstep"] * ratio / 360.0           # motor microsteps per output degree
        vmax = float(P.VEL[name])
        joints.append(dict(
            name=name, kind="stepper", axis=jdef[name]["axis"], parent=jdef[name]["parent"],
            child=jdef[name]["child"], lower_deg=float(P.LIMITS[name][0]), upper_deg=float(P.LIMITS[name][1]),
            zero="CAD zero pose (arm straight up)", positive="right-hand rule about 'axis' (URDF)",
            belt=belt, ratio=ratio, microstep=e["microstep"],
            steps_per_deg=spd, vmax_deg_s=vmax, accel_deg_s2=e["accel"],
            step_rate_max_hz=spd * vmax, motor_rpm_max=vmax * ratio / 6.0,
            motor=e["motor"], driver_slot=e["slot"], follow_err_deg=e["follow_err"],
            hard_stop_margin_deg=5.0))
    j6 = jdef["J6"]
    joints.append(dict(name="J6", kind="servo", axis=j6["axis"], parent=j6["parent"], child=j6["child"],
                       lower_deg=float(P.LIMITS["J6"][0]), upper_deg=float(P.LIMITS["J6"][1]),
                       zero="CAD zero pose", positive="right-hand rule about 'axis' (URDF)",
                       vmax_deg_s=float(P.VEL["J6"]), accel_deg_s2=SERVO["J6"]["accel"],
                       us_center=SERVO["J6"]["us_center"],
                       # CP3: servo gear 54T drives the 46T carrier, so J6 = servo angle x 54/46. us_per_deg is per
                       # J6 (output) degree, so the firmware needs no change: servo us/deg x 46/54.
                       gear_ratio=P.J6_SERVO_GEAR_T / P.J6_GEAR_T,
                       us_per_deg=SERVO["J6"]["us_per_deg"] * P.J6_GEAR_T / P.J6_SERVO_GEAR_T,
                       servo_us_per_servo_deg=SERVO["J6"]["us_per_deg"],
                       motor="MG996R"))
    g_lo, g_hi = P.GRIP_LIMITS
    gripper = dict(name="GRIP", kind="servo_gripper", opening_min_mm=2 * g_lo, opening_max_mm=2 * g_hi,
                   us_closed=SERVO["GRIP"]["us_closed"], us_open=SERVO["GRIP"]["us_open"], motor="MG996R",
                   note="opening = distance between jaw pads; CAD GRIP_LIMITS are per jaw from the centre line")
    return dict(source=dict(params=str((CAD / "fm_params.py").relative_to(REL)),
                            model=str((CAD / "fm_model.json").relative_to(REL)),
                            generator="software/tools/gen_joint_config.py"),
                joints=joints, gripper=gripper)


def header(cfg):
    st = [j for j in cfg["joints"] if j["kind"] == "stepper"]
    j6 = cfg["joints"][5]
    g = cfg["gripper"]
    f = lambda xs: ", ".join(xs)
    lines = [
        "// GENERATED by software/tools/gen_joint_config.py from release/cad/fm_params.py + fm_model.json.",
        "// Do not edit by hand. Order: J1..J5 steppers.",
        "#pragma once",
        "#define N_STEPPERS 5",
        f"static const float JC_STEPS_PER_DEG[N_STEPPERS] = {{{f(f'{j['steps_per_deg']:.6f}f' for j in st)}}};",
        f"static const float JC_LOWER_DEG[N_STEPPERS] = {{{f(f'{j['lower_deg']:.2f}f' for j in st)}}};",
        f"static const float JC_UPPER_DEG[N_STEPPERS] = {{{f(f'{j['upper_deg']:.2f}f' for j in st)}}};",
        f"static const float JC_VMAX_DEG_S[N_STEPPERS] = {{{f(f'{j['vmax_deg_s']:.2f}f' for j in st)}}};",
        f"static const float JC_ACCEL_DEG_S2[N_STEPPERS] = {{{f(f'{j['accel_deg_s2']:.2f}f' for j in st)}}};",
        f"static const float JC_FOLLOW_ERR_DEG[N_STEPPERS] = {{{f(f'{j['follow_err_deg']:.2f}f' for j in st)}}};",
        f"#define JC_J6_LOWER_DEG {j6['lower_deg']:.2f}f",
        f"#define JC_J6_UPPER_DEG {j6['upper_deg']:.2f}f",
        f"#define JC_J6_VMAX_DEG_S {j6['vmax_deg_s']:.2f}f",
        f"#define JC_J6_US_CENTER {j6['us_center']}",
        f"#define JC_J6_US_PER_DEG {j6['us_per_deg']:.4f}f",
        f"#define JC_J6_GEAR_RATIO {j6['gear_ratio']:.4f}f   /* J6 deg per servo deg (54T servo gear : 46T carrier) */",
        f"#define JC_GRIP_MIN_MM {g['opening_min_mm']:.2f}f",
        f"#define JC_GRIP_MAX_MM {g['opening_max_mm']:.2f}f",
        f"#define JC_GRIP_US_CLOSED {g['us_closed']}",
        f"#define JC_GRIP_US_OPEN {g['us_open']}",
        f"#define JC_MAX_STEP_RATE_HZ {max(j['step_rate_max_hz'] for j in st):.1f}f",
        "",
    ]
    return "\n".join(lines)


def main(check=False):
    cfg = build()
    js = json.dumps(cfg, indent=2) + "\n"
    hd = header(cfg)
    out_js = REL / "software/fmarm/data/joint_config.json"
    out_h = REL / "firmware/fm_mega/joint_config.h"
    if check:
        ok = out_js.exists() and out_js.read_text() == js and out_h.exists() and out_h.read_text() == hd
        return ok
    out_js.write_text(js)
    out_h.write_text(hd)
    for j in cfg["joints"]:
        if j["kind"] == "stepper":
            print(f"{j['name']}: ratio {j['ratio']:.2f}:1  1/{j['microstep']}  {j['steps_per_deg']:.2f} steps/deg  "
                  f"vmax {j['vmax_deg_s']} deg/s -> {j['step_rate_max_hz']:.0f} Hz, motor {j['motor_rpm_max']:.0f} rpm  "
                  f"limits {j['lower_deg']}..{j['upper_deg']}")
    return True


if __name__ == "__main__":
    sys.exit(0 if main(check="--check" in sys.argv) else 1)
