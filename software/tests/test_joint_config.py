"""Joint names, zero, directions and limits must match the CAD (fm_params.py / fm_model.json / URDF)."""
import importlib.util
import json
import re
import subprocess
import sys
import xml.etree.ElementTree as ET

import pytest

from fmarm.config import load_config


def _params(rel):
    spec = importlib.util.spec_from_file_location("fm_params", rel / "cad" / "fm_params.py")
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def test_generated_files_up_to_date(rel):
    r = subprocess.run([sys.executable, str(rel / "software/tools/gen_joint_config.py"), "--check"],
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr


def test_matches_fm_params(rel):
    p = _params(rel)
    cfg = load_config()
    names = [j.name for j in cfg.joints]
    assert names == ["J1", "J2", "J3", "J4", "J5", "J6"]
    for j in cfg.joints:
        lo, hi = p.LIMITS[j.name]
        assert (j.lower_deg, j.upper_deg) == (lo, hi)
        assert j.vmax_deg_s == p.VEL[j.name]


def test_matches_fm_model_axes(rel):
    model = json.loads((rel / "cad" / "fm_model.json").read_text())
    joints = model["joints"] if isinstance(model, dict) and "joints" in model else model
    axes = {}
    for jm in (joints.values() if isinstance(joints, dict) else joints):
        name = jm.get("name")
        if name and "axis" in jm:
            axes[name] = tuple(jm["axis"])
    cfg = load_config()
    for j in cfg.joints:
        if j.name in axes:
            assert tuple(j.axis) == axes[j.name], j.name


def test_firmware_header_matches(rel):
    h = (rel / "firmware/fm_mega/joint_config.h").read_text()
    cfg = load_config()
    lo = [float(x.rstrip("f")) for x in re.search(r"JC_LOWER_DEG\[N_STEPPERS\] = \{([^}]*)\}", h).group(1).split(",")]
    hi = [float(x.rstrip("f")) for x in re.search(r"JC_UPPER_DEG\[N_STEPPERS\] = \{([^}]*)\}", h).group(1).split(",")]
    spd = [float(x.rstrip("f")) for x in re.search(r"JC_STEPS_PER_DEG\[N_STEPPERS\] = \{([^}]*)\}", h).group(1).split(",")]
    for i, j in enumerate(cfg.steppers):
        assert (lo[i], hi[i]) == (j.lower_deg, j.upper_deg)
        assert abs(spd[i] - j.steps_per_deg) < 1e-4


def test_step_rates_within_firmware_limit():
    for j in load_config().steppers:
        assert j.steps_per_deg * j.vmax_deg_s <= 10000 + 1e-6, j.name
        # 200 full steps * microstep * ratio / 360
        assert abs(j.steps_per_deg - 200 * j.microstep * j.ratio / 360) < 1e-9


def test_urdf_if_present(rel):
    urdfs = sorted((rel / "urdf").glob("*.urdf"))
    if not urdfs:
        pytest.skip("CAD worker has not produced release/urdf/*.urdf yet")
    root = ET.parse(urdfs[0]).getroot()
    cfg = load_config().by_name()
    seen = 0
    for jt in root.iter("joint"):
        name = jt.get("name", "").upper()
        key = next((k for k in cfg if name == k or name.endswith("_" + k) or name.startswith(k)), None)
        if not key or jt.get("type") not in ("revolute", "continuous"):
            continue
        seen += 1
        lim = jt.find("limit")
        if lim is not None and lim.get("lower") is not None:
            import math
            assert abs(math.degrees(float(lim.get("lower"))) - cfg[key].lower_deg) < 0.01, key
            assert abs(math.degrees(float(lim.get("upper"))) - cfg[key].upper_deg) < 0.01, key
        ax = jt.find("axis")
        if ax is not None:
            assert tuple(float(v) for v in ax.get("xyz").split()) == tuple(float(v) for v in cfg[key].axis), key
    assert seen >= 5
