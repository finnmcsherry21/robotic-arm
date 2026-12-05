"""Run the sample STEP files through the checker and check the verdicts.

    python checks/tests/run_tests.py

Exit 0 when every sample behaves as expected.
"""

from __future__ import annotations

import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CHECKS = ROOT / "checks"
TESTS = Path(__file__).resolve().parent
sys.path.insert(0, str(CHECKS))

import check_steps  # noqa: E402


def run_checker(args: list[str], summary: Path | None = None) -> subprocess.CompletedProcess[str]:
    env = os.environ.copy()
    # Do not inherit a GitHub Actions flag from the machine running the tests.
    # Passing files (or --dir) is what selects them.
    env.pop("GITHUB_ACTIONS", None)
    env.pop("GITHUB_EVENT_NAME", None)
    if summary is None:
        env.pop("GITHUB_STEP_SUMMARY", None)
    else:
        env["GITHUB_STEP_SUMMARY"] = str(summary)
    return subprocess.run(
        [sys.executable, str(CHECKS / "check_steps.py"), *args],
        cwd=ROOT,
        env=env,
        text=True,
        capture_output=True,
        check=False,
    )


def expect(name: str, args: list[str], code: int, must: list[str], must_not: list[str] | None = None) -> None:
    result = run_checker(args)
    output = result.stdout + "\n" + result.stderr
    problems = []
    if result.returncode != code:
        problems.append(f"exit code {result.returncode}, expected {code}")
    for text in must:
        if text not in output:
            problems.append(f"missing {text!r}")
    for text in must_not or []:
        if text in output:
            problems.append(f"unexpected {text!r}")
    if problems:
        print(f"FAIL {name}: {', '.join(problems)}")
        print(output)
        raise SystemExit(1)
    print(f"ok   {name}")


def test_names() -> None:
    yes = [
        "608ZZ bearing",
        "6800",
        "6705_bearing",
        "688ZZ",
        "MR105",
        "mr",
        "roller_pin",
        "dowel_4mm",
        "steel rod",
        "pins",
        "Magnet_J1",
        "magnet_5x2_diametric",
    ]
    no = ["link_a", "pinion", "gear", "arm", "housing", "printed_shell", "spin_plate", "magnetic_mount"]
    for name in yes:
        if not check_steps.name_is_press_fit(name):
            print(f"FAIL name should be a press fit: {name}")
            raise SystemExit(1)
    for name in no:
        if check_steps.name_is_press_fit(name):
            print(f"FAIL name should not be a press fit: {name}")
            raise SystemExit(1)
    print("ok   press-fit names")


def test_wall_exempt_names() -> None:
    """Thin-wall check is skipped only for bought springs, owned metal pulleys, GT2 pulleys and calibration coupons."""
    yes = ["Spring_ext_J2_0", "FM_Spring_ext_1.2x10x115", "Pulley_GT2_20T_owned_J1", "j1_pulley_120T",
           "J2_pulley", "FM_pulley_60T_J3", "FM_calibration_coupon", "calibration_coupon_6807"]
    no = ["spring_idler_bracket", "spring_anchor", "j2_spring_crank", "spring_yoke", "spring_idler",
          "upper_arm", "turret_base", "gripper_pinion", "owner_plate", "base_drum"]
    for name in yes:
        if not check_steps.WALL_EXEMPT_RE.search(name):
            print(f"FAIL name should skip the thin-wall check: {name}")
            raise SystemExit(1)
    for name in no:
        if check_steps.WALL_EXEMPT_RE.search(name):
            print(f"FAIL name should still get the thin-wall check: {name}")
            raise SystemExit(1)
    print("ok   thin-wall exempt names")


def test_wall_rules() -> None:
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
    from OCP.BRepFilletAPI import BRepFilletAPI_MakeFillet
    from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
    from OCP.TopAbs import TopAbs_EDGE
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS
    from OCP.gp import gp_Pnt

    def box(dx, dy, dz, x=0.0, y=0.0, z=0.0):
        return BRepPrimAPI_MakeBox(gp_Pnt(x, y, z), dx, dy, dz).Shape()

    solid = box(10, 10, 10)
    outer = box(20, 20, 20)
    inner = box(18.4, 18.4, 18.4, 0.8, 0.8, 0.8)
    hollow = BRepAlgoAPI_Cut(outer, inner).Shape()
    thick_inner = box(16, 16, 16, 2, 2, 2)
    thick = BRepAlgoAPI_Cut(outer, thick_inner).Shape()

    fillet_maker = BRepFilletAPI_MakeFillet(solid)
    explorer = TopExp_Explorer(solid, TopAbs_EDGE)
    while explorer.More():
        fillet_maker.Add(0.5, TopoDS.Edge_s(explorer.Current()))
        explorer.Next()
    fillet_maker.Build()
    if not fillet_maker.IsDone():
        print("FAIL could not build a filleted test block")
        raise SystemExit(1)
    filleted = fillet_maker.Shape()

    def thickness(shape):
        value, _capped = check_steps.thinnest_wall(shape)
        return value

    solid_t = thickness(solid)
    hollow_t = thickness(hollow)
    thick_t = thickness(thick)
    fillet_t = thickness(filleted)
    if solid_t is None or solid_t < 1.2:
        print(f"FAIL solid block thickness {solid_t}")
        raise SystemExit(1)
    if hollow_t is None or hollow_t >= 1.2:
        print(f"FAIL hollow 0.8 mm wall measured {hollow_t}")
        raise SystemExit(1)
    if thick_t is None or thick_t < 1.2:
        print(f"FAIL 2 mm wall measured {thick_t}")
        raise SystemExit(1)
    if fillet_t is None or fillet_t < 1.2:
        print(f"FAIL filleted block looked thin ({fillet_t})")
        raise SystemExit(1)
    print(
        "ok   wall thickness "
        f"(solid {solid_t:.2f} mm, thin {hollow_t:.2f} mm, "
        f"thick {thick_t:.2f} mm, fillet {fillet_t:.2f} mm)"
    )


def test_summary_file() -> None:
    with tempfile.TemporaryDirectory() as tmp:
        summary = Path(tmp) / "summary.md"
        result = run_checker([str(TESTS / "clearance_ok.step")], summary=summary)
        text = summary.read_text(encoding="utf-8") if summary.exists() else ""
        if result.returncode != 0 or "No problems found" not in text:
            print("FAIL job summary was not written")
            print(result.stdout)
            print(text)
            raise SystemExit(1)
    print("ok   job summary file")


def test_empty_folder() -> None:
    with tempfile.TemporaryDirectory() as tmp:
        result = run_checker(["--dir", tmp])
        if result.returncode != 0 or "No STEP files to check yet" not in result.stdout:
            print("FAIL empty folder")
            print(result.stdout)
            print(result.stderr)
            raise SystemExit(1)
    print("ok   empty folder")


def test_workflow_file() -> None:
    text = (ROOT / ".github" / "workflows" / "step-check.yml").read_text(encoding="utf-8")
    required = [
        "name: STEP check",
        "workflow_dispatch",
        "ubuntu-latest",
        "step/**",
        "checks/check_steps.py",
        'python-version: "3.12"',
    ]
    for item in required:
        if item not in text:
            print(f"FAIL workflow file is missing {item!r}")
            raise SystemExit(1)
    if "nvidia" in text.lower() or "gpu" in text.lower():
        print("FAIL workflow should stay on a normal CPU runner")
        raise SystemExit(1)
    print("ok   workflow file")


def main() -> int:
    needed = [
        "overlap.step",
        "tight.step",
        "clearance_ok.step",
        "press_fit.step",
        "touching_dowel.step",
        "pinion_overlap.step",
        "thin_wall.step",
        "thick_wall.step",
        "solid_block.step",
        "nested_clear.step",
        "flattened_overlap.step",
        "not_really.step",
    ]
    missing = [name for name in needed if not (TESTS / name).is_file()]
    if missing:
        print("Sample STEP files are missing. Build them with checks/tests/make_test_steps.py")
        print(", ".join(missing))
        return 1

    test_names()
    test_wall_exempt_names()
    test_wall_rules()
    expect(
        "overlap",
        [str(TESTS / "overlap.step")],
        1,
        ["Problems found", "Parts colliding", "link_a", "link_b", "overlap"],
        ["No problems found", "CHECKER ERROR"],
    )
    expect(
        "tight 0.1 mm",
        [str(TESTS / "tight.step")],
        1,
        ["Too tight for 3D printing", "0.10 mm", "link_a", "link_b"],
        ["No problems found", "CHECKER ERROR"],
    )
    expect(
        "2 mm clearance",
        [str(TESTS / "clearance_ok.step")],
        0,
        ["No problems found", "link_a", "link_b"],
        ["Problems found", "Too tight", "Parts colliding", "CHECKER ERROR"],
    )
    expect(
        "press fit bearing",
        [str(TESTS / "press_fit.step")],
        0,
        ["No problems found", "Expected press fits", "608_bearing", "housing"],
        ["Problems found", "Thin wall", "CHECKER ERROR"],
    )
    expect(
        "touching dowel",
        [str(TESTS / "touching_dowel.step")],
        0,
        ["No problems found", "Expected press fits", "dowel_pin"],
        ["Problems found", "CHECKER ERROR"],
    )
    expect(
        "pinion is not a pin",
        [str(TESTS / "pinion_overlap.step")],
        1,
        ["Problems found", "Parts colliding", "pinion", "gear"],
        ["No problems found", "CHECKER ERROR"],
    )
    expect(
        "thin wall",
        [str(TESTS / "thin_wall.step")],
        1,
        ["Thin wall", "printed_shell", "1.2 mm"],
        ["No problems found", "CHECKER ERROR"],
    )
    expect(
        "thick wall",
        [str(TESTS / "thick_wall.step")],
        0,
        ["No problems found", "printed_link"],
        ["Thin wall", "Problems found", "CHECKER ERROR"],
    )
    expect(
        "solid block",
        [str(TESTS / "solid_block.step")],
        0,
        ["No problems found", "printed_block"],
        ["Thin wall", "Problems found", "CHECKER ERROR"],
    )
    expect(
        "nested assembly placement",
        [str(TESTS / "nested_clear.step")],
        1,
        ["Problems found", "Parts colliding", "base", "shell"],
        ["No problems found", "CHECKER ERROR", "wrist", "elbow"],
    )
    expect(
        "unnamed overlapping solids",
        [str(TESTS / "flattened_overlap.step")],
        1,
        ["Problems found", "Parts colliding", "Part 1", "Part 2"],
        ["No problems found", "CHECKER ERROR"],
    )
    expect(
        "unreadable file",
        [str(TESTS / "not_really.step")],
        1,
        ["could not be read", "Problems found"],
        ["No problems found", "CHECKER ERROR"],
    )
    test_summary_file()
    test_empty_folder()
    test_workflow_file()
    print("All sample checks passed.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
