"""Read STEP files and report parts that collide, sit too close, or have thin walls.

The report is plain English. It is printed for the log and, on GitHub,
appended to the job summary.

Exit codes:
  0  nothing to check, or no design problems
  1  a real design problem (collision, tight gap, thin wall, or unreadable file)
  2  the checker itself failed (the log line starts with "CHECKER ERROR:")
"""

from __future__ import annotations

import argparse
import math
import os
import re
import subprocess
import sys
import traceback
from dataclasses import dataclass, field
from pathlib import Path

# Shared volume above this counts as a collision (cubic millimetres).
OVERLAP_MM3 = 0.001
# Printed parts closer than this are too tight to print and still move.
MIN_GAP_MM = 0.15
# Printed walls thinner than this are flagged.
MIN_WALL_MM = 1.2
# How far inside a face to start the thickness ray, in millimetres.
WALL_RAY_START_MM = 0.05
# Ignore thickness hits closer than this to the start (self-hits).
WALL_RAY_MIN_MM = 0.02
# Cap so a very detailed part cannot make the check run forever.
MAX_FACES_PER_SOLID = 400

# Bearings, pins, dowels, steel rods, magnets, and a cam pressed on a motor shaft are meant to touch their holes.
# "pin" does not match "pinion", so a gear pinion is still checked normally.
PRESS_FIT_RE = re.compile(
    r"bearing"
    r"|6800|6705|688|608"
    r"|(?<![a-z])mr\d*"
    r"|(?<![a-z])pins?(?![a-z])"
    r"|(?<![a-z])dowels?(?![a-z])"
    r"|(?<![a-z])rods?(?![a-z])"
    r"|(?<![a-z])magnets?(?![a-z])"
    r"|(?<![a-z])cam(?![a-z])",
    re.IGNORECASE,
)
# Parts that are not printed walls: bought steel springs, owned metal pulleys (names carry "_owned"), printed GT2
# pulleys (tooth lands are set by the belt standard, ~1 mm), and the calibration coupons (engraved size labels).
# Only the thin-wall check is skipped for these; collisions and clearances are still checked.
WALL_EXEMPT_RE = re.compile(
    r"spring_ext"
    r"|_owned(?![a-z])"
    r"|(?<![a-z])pulley"
    r"|calibration_coupon",
    re.IGNORECASE,
)
GENERIC_NAME_RE = re.compile(r"(solid|compound)([_\-\s]*\d+)?", re.IGNORECASE)
STEP_SUFFIXES = {".step", ".stp"}


class UnreadableStep(Exception):
    """The STEP file is there, but it is not a STEP file we can read."""


class CompareError(Exception):
    """Geometry comparison failed. This is a checker problem, not a design one."""


def name_is_press_fit(name: str) -> bool:
    return bool(name and PRESS_FIT_RE.search(name))


def usable_name(name: str) -> bool:
    cleaned = (name or "").strip()
    if not cleaned:
        return False
    if cleaned.lower().startswith("open cascade"):
        return False
    # STEP files sometimes label a body with only an entity number ("16").
    # A real part name that is just a bearing size, such as "608", still counts.
    if cleaned.isdigit() and not name_is_press_fit(cleaned):
        return False
    return GENERIC_NAME_RE.fullmatch(cleaned) is None


def choose_display_name(instance: str, definition: str) -> str:
    if usable_name(instance):
        return instance.strip()
    if usable_name(definition):
        return definition.strip()
    return ""


def format_volume(value: float) -> str:
    if value >= 10:
        return f"{value:.0f} mm³"
    if value >= 1:
        return f"{value:.1f} mm³"
    return f"{value:.4f} mm³"


def gap_words(distance: float) -> str:
    if distance < 0.0005:
        return "are touching, with no gap"
    return f"are only {distance:.2f} mm apart"


def pretty_path(path: Path) -> str:
    resolved = path.resolve()
    try:
        return resolved.relative_to(Path.cwd().resolve()).as_posix()
    except ValueError:
        return path.name


def publish(markdown: str) -> None:
    print(markdown, flush=True)
    summary = os.environ.get("GITHUB_STEP_SUMMARY")
    if not summary:
        return
    with open(summary, "a", encoding="utf-8") as handle:
        handle.write(markdown)
        if not markdown.endswith("\n"):
            handle.write("\n")


def load_opencascade():
    """Import the CAD kernel once. Versions are pinned in requirements.txt."""
    from OCP.BRepAdaptor import BRepAdaptor_Surface
    from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
    from OCP.BRepBndLib import BRepBndLib
    from OCP.BRepBuilderAPI import BRepBuilderAPI_Copy, BRepBuilderAPI_Transform
    from OCP.TopLoc import TopLoc_Location
    from OCP.BRepClass import BRepClass_FaceClassifier
    from OCP.BRepClass3d import BRepClass3d_SolidClassifier
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    from OCP.BRepGProp import BRepGProp
    from OCP.BRepTools import BRepTools
    from OCP.Bnd import Bnd_Box
    from OCP.GProp import GProp_GProps
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.IntCurvesFace import IntCurvesFace_ShapeIntersector
    from OCP.Interface import Interface_Static
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDF import TDF_Label, TDF_LabelSequence
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDocStd import TDocStd_Document
    from OCP.TopAbs import TopAbs_FACE, TopAbs_IN, TopAbs_ON, TopAbs_REVERSED, TopAbs_SOLID
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopoDS import TopoDS
    from OCP.XCAFApp import XCAFApp_Application
    from OCP.XCAFDoc import XCAFDoc_DocumentTool
    from OCP.gp import gp_Dir, gp_Lin, gp_Pnt, gp_Pnt2d, gp_Vec

    Interface_Static.SetCVal_s("xstep.cascade.unit", "MM")
    return locals()


# Filled in by main() / tests so geometry helpers can call the kernel.
OC = None


def kernel():
    global OC
    if OC is None:
        OC = load_opencascade()
    return OC


@dataclass
class Part:
    display: str
    names: list[str]
    shape: object
    solid_count: int
    box: tuple[float, float, float, float, float, float] | None = None

    def is_press_fit(self) -> bool:
        blob = " ".join(self.names + [self.display])
        return name_is_press_fit(blob)

    def is_wall_exempt(self) -> bool:
        blob = " ".join(self.names + [self.display])
        return bool(WALL_EXEMPT_RE.search(blob))


@dataclass
class FileResult:
    title: str
    parts: list[Part] = field(default_factory=list)
    problems: list[str] = field(default_factory=list)
    press_fits: list[str] = field(default_factory=list)
    notes: list[str] = field(default_factory=list)
    checker_errors: list[str] = field(default_factory=list)


def label_name(label) -> str:
    oc = kernel()
    attr = oc["TDataStd_Name"]()
    if not label.FindAttribute(oc["TDataStd_Name"].GetID_s(), attr):
        return ""
    text = attr.Get().ToExtString()
    return str(text or "").replace("\x00", "").strip()


def copy_shape(shape):
    oc = kernel()
    return oc["BRepBuilderAPI_Copy"](shape).Shape()


def located_copy(shape, location):
    """Copy `shape` and move it by an assembly location. Identity leaves it put."""
    oc = kernel()
    if location is None or location.IsIdentity():
        return copy_shape(shape)
    moved = oc["BRepBuilderAPI_Transform"](shape, location.Transformation(), True)
    return moved.Shape()


def iter_solids(shape):
    oc = kernel()
    explorer = oc["TopExp_Explorer"](shape, oc["TopAbs_SOLID"])
    while explorer.More():
        yield oc["TopoDS"].Solid_s(explorer.Current())
        explorer.Next()


def bounding_box(shape):
    oc = kernel()
    box = oc["Bnd_Box"]()
    oc["BRepBndLib"].Add_s(shape, box)
    if box.IsVoid():
        return None
    return box.Get()


def box_gap(a, b) -> float:
    ax0, ay0, az0, ax1, ay1, az1 = a
    bx0, by0, bz0, bx1, by1, bz1 = b
    dx = max(0.0, ax0 - bx1, bx0 - ax1)
    dy = max(0.0, ay0 - by1, by0 - ay1)
    dz = max(0.0, az0 - bz1, bz0 - az1)
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def overlap_volume(shape_a, shape_b) -> float:
    oc = kernel()
    common = oc["BRepAlgoAPI_Common"](shape_a, shape_b)
    common.Build()
    if not common.IsDone():
        raise CompareError("the overlap calculation did not finish")
    shape = common.Shape()
    if shape is None or shape.IsNull():
        return 0.0
    props = oc["GProp_GProps"]()
    oc["BRepGProp"].VolumeProperties_s(shape, props)
    return abs(float(props.Mass()))


def min_distance(shape_a, shape_b) -> float:
    oc = kernel()
    tool = oc["BRepExtrema_DistShapeShape"](shape_a, shape_b)
    tool.Perform()
    if not tool.IsDone() or tool.NbSolution() < 1:
        raise CompareError("the gap calculation did not finish")
    return float(tool.Value())


def _face_thickness_samples(solid, face, intersector) -> list[float]:
    """Thickness samples for one face. Empty if the face cannot be measured."""
    oc = kernel()
    try:
        u1, u2, v1, v2 = oc["BRepTools"].UVBounds_s(face)
    except Exception:
        return []
    if not all(math.isfinite(value) for value in (u1, u2, v1, v2)):
        return []
    if (u2 - u1) < 1e-9 or (v2 - v1) < 1e-9:
        return []
    if (u2 - u1) > 1e6 or (v2 - v1) > 1e6:
        return []

    surface = oc["BRepAdaptor_Surface"](face)
    samples = []
    for fu, fv in ((0.5, 0.5), (0.32, 0.5), (0.68, 0.5), (0.5, 0.32), (0.5, 0.68)):
        u = u1 + (u2 - u1) * fu
        v = v1 + (v2 - v1) * fv
        try:
            classifier = oc["BRepClass_FaceClassifier"](face, oc["gp_Pnt2d"](u, v), 1e-6)
        except Exception:
            continue
        state = classifier.State()
        if state != oc["TopAbs_IN"] and state != oc["TopAbs_ON"]:
            continue
        point = oc["gp_Pnt"]()
        du = oc["gp_Vec"]()
        dv = oc["gp_Vec"]()
        try:
            surface.D1(u, v, point, du, dv)
        except Exception:
            continue
        normal = du.Crossed(dv)
        if normal.Magnitude() < 1e-9:
            continue
        normal.Normalize()
        if face.Orientation() == oc["TopAbs_REVERSED"]:
            normal.Reverse()
        inward = oc["gp_Vec"](-normal.X(), -normal.Y(), -normal.Z())
        start = oc["gp_Pnt"](point.X(), point.Y(), point.Z())
        start.Translate(
            oc["gp_Vec"](
                inward.X() * WALL_RAY_START_MM,
                inward.Y() * WALL_RAY_START_MM,
                inward.Z() * WALL_RAY_START_MM,
            )
        )
        solid_class = oc["BRepClass3d_SolidClassifier"](solid, start, 1e-6)
        if solid_class.State() != oc["TopAbs_IN"]:
            continue
        line = oc["gp_Lin"](start, oc["gp_Dir"](inward.X(), inward.Y(), inward.Z()))
        intersector.Perform(line, 0.0, 1e5)
        best = None
        for index in range(1, intersector.NbPnt() + 1):
            distance = intersector.WParameter(index)
            if distance > WALL_RAY_MIN_MM and (best is None or distance < best):
                best = distance
        if best is None:
            continue
        samples.append(best + WALL_RAY_START_MM)
    return samples


def thinnest_wall(shape) -> tuple[float | None, bool]:
    """Return (thinnest thickness in mm or None, True if some faces were skipped).

    None means nothing could be measured, not that the part is thick.
    """
    oc = kernel()
    thinnest = None
    capped = False
    for solid in iter_solids(shape):
        faces = []
        explorer = oc["TopExp_Explorer"](solid, oc["TopAbs_FACE"])
        while explorer.More():
            face = oc["TopoDS"].Face_s(explorer.Current())
            props = oc["GProp_GProps"]()
            oc["BRepGProp"].SurfaceProperties_s(face, props)
            faces.append((float(props.Mass()), face))
            explorer.Next()
        faces.sort(key=lambda item: item[0], reverse=True)
        if len(faces) > MAX_FACES_PER_SOLID:
            capped = True
            faces = faces[:MAX_FACES_PER_SOLID]
        intersector = oc["IntCurvesFace_ShapeIntersector"]()
        intersector.Load(solid, 1e-6)
        for _area, face in faces:
            for thickness in _face_thickness_samples(solid, face, intersector):
                if thinnest is None or thickness < thinnest:
                    thinnest = thickness
    return thinnest, capped


def new_document():
    oc = kernel()
    app = oc["XCAFApp_Application"].GetApplication_s()
    doc = oc["TDocStd_Document"](oc["TCollection_ExtendedString"]("MDTV-XCAF"))
    app.InitDocument(doc)
    return doc


def load_parts(path: Path) -> tuple[list[Part], list[str]]:
    """Return (parts, notes) from one STEP file."""
    oc = kernel()
    reader = oc["STEPCAFControl_Reader"]()
    reader.SetNameMode(True)
    try:
        status = reader.ReadFile(str(path))
    except Exception as exc:
        raise UnreadableStep(str(exc)) from exc
    if status != oc["IFSelect_RetDone"]:
        raise UnreadableStep(f"the STEP reader returned {status}")
    doc = new_document()
    try:
        transferred = reader.Transfer(doc)
    except Exception as exc:
        raise UnreadableStep(str(exc)) from exc
    if not transferred:
        raise UnreadableStep("the assembly could not be transferred")

    shape_tool = oc["XCAFDoc_DocumentTool"].ShapeTool_s(doc.Main())
    free = oc["TDF_LabelSequence"]()
    shape_tool.GetFreeShapes(free)
    free_labels = [free.Value(index) for index in range(1, free.Length() + 1)]

    parts: list[Part] = []
    notes: list[str] = []
    missing_names = False
    identity = oc["TopLoc_Location"]()

    def add_leaf(shape, instance: str, definition: str, is_component: bool) -> None:
        nonlocal missing_names
        solids = list(iter_solids(shape))
        if not solids:
            return
        names = [name for name in (instance, definition) if name]
        display = choose_display_name(instance, definition)
        # A named component with several bodies is one multibody part.
        # A free compound with no part name is split so the bodies can still
        # be checked against each other.
        keep_together = is_component and bool(display)
        if len(solids) > 1 and not keep_together:
            missing_names = True
            for number, solid in enumerate(solids, start=1):
                part_shape = copy_shape(solid)
                parts.append(Part(f"Part {number}", names, part_shape, 1, bounding_box(part_shape)))
            return
        if not display:
            display = "Part"
            missing_names = True
        stored = shape if len(solids) > 1 else solids[0]
        part_shape = copy_shape(stored)
        parts.append(Part(display, names, part_shape, len(solids), bounding_box(part_shape)))

    def component_labels(label):
        comps = oc["TDF_LabelSequence"]()
        if shape_tool.GetComponents_s(label, comps) and comps.Length() > 0:
            return [comps.Value(index) for index in range(1, comps.Length() + 1)]
        return []

    def same_label(left, right) -> bool:
        return bool(left.IsEqual(right))

    # Part and sub-assembly definitions are sometimes also free shapes.
    # Walking those as well as the top assembly would check every part twice.
    referred: list = []
    seen: list = []

    def harvest(label) -> None:
        if any(same_label(label, item) for item in seen):
            return
        seen.append(label)
        referred_to = oc["TDF_Label"]()
        if shape_tool.GetReferredShape_s(label, referred_to):
            referred.append(referred_to)
            harvest(referred_to)
        for child in component_labels(label):
            harvest(child)

    for label in free_labels:
        harvest(label)
    roots = [label for label in free_labels if not any(same_label(label, item) for item in referred)]
    if not roots:
        roots = free_labels

    def walk(label, acc_location) -> None:
        """Walk one assembly label.

        `acc_location` moves a shape from this label's frame into the world.
        A simple part's GetShape is already in that frame. A sub-assembly
        often stores its children on the definition, still in the definition's
        own frame, so the instance location has to be applied on the way down.
        """
        instance = label_name(label)
        referred = oc["TDF_Label"]()
        has_ref = bool(shape_tool.GetReferredShape_s(label, referred))
        definition = label_name(referred) if has_ref else ""
        own_children = component_labels(label)
        if own_children and not has_ref:
            for child in own_children:
                walk(child, acc_location)
            return
        if has_ref:
            ref_children = component_labels(referred)
            if ref_children:
                combined = acc_location.Multiplied(shape_tool.GetLocation_s(label))
                for child in ref_children:
                    walk(child, combined)
                return
        shape = shape_tool.GetShape_s(label)
        if shape is None or shape.IsNull():
            return
        placed = located_copy(shape, acc_location)
        add_leaf(placed, instance, definition, bool(shape_tool.IsComponent_s(label)))

    for root in roots:
        walk(root, identity)

    if missing_names:
        notes.append(
            "Some bodies had no part name, so they are listed as Part 1, Part 2, and so on."
        )
    _number_duplicate_names(parts)
    return parts, notes


def _number_duplicate_names(parts: list[Part]) -> None:
    counts: dict[str, int] = {}
    for part in parts:
        counts[part.display] = counts.get(part.display, 0) + 1
    seen: dict[str, int] = {}
    for part in parts:
        if counts[part.display] < 2:
            continue
        seen[part.display] = seen.get(part.display, 0) + 1
        part.display = f"{part.display} {seen[part.display]}"


def check_file(path: Path) -> FileResult:
    result = FileResult(title=pretty_path(path))
    try:
        parts, notes = load_parts(path)
    except UnreadableStep as exc:
        result.problems.append(
            "This file could not be read. In SolidWorks, use "
            "File > Save As > STEP AP242 and upload it again."
        )
        result.notes.append(f"Reader detail: {exc}")
        return result

    result.parts = parts
    result.notes.extend(notes)
    if not parts:
        result.problems.append(
            "No solid parts were found. Export solid bodies, and keep each part separate."
        )
        return result

    wall_capped = False
    for part in parts:
        if part.is_press_fit():
            continue
        if part.is_wall_exempt():
            result.notes.append(
                f'Thin-wall check was skipped for "{part.display}": the name says it is a bought spring, '
                "an owned metal pulley, a GT2 pulley (belt teeth), or a calibration coupon."
            )
            continue
        try:
            thickness, capped = thinnest_wall(part.shape)
        except Exception:
            result.notes.append(
                f'Thin-wall check was skipped for "{part.display}" because that '
                "shape could not be measured. Collision and clearance were still checked."
            )
            continue
        wall_capped = wall_capped or capped
        if thickness is not None and thickness < MIN_WALL_MM:
            result.problems.append(
                f'**Thin wall:** "{part.display}" is about {thickness:.2f} mm thick '
                f"in at least one spot. Printed walls should be at least {MIN_WALL_MM:.1f} mm "
                "thick, or they can snap."
            )
    if wall_capped:
        result.notes.append(
            "Thin-wall check looked at the largest faces only, so a tiny feature could be missed."
        )

    for index, left in enumerate(parts):
        for right in parts[index + 1 :]:
            if left.box is None or right.box is None:
                result.checker_errors.append(
                    f'CHECKER ERROR: could not measure the size of "{left.display}" '
                    f'or "{right.display}".'
                )
                continue
            if box_gap(left.box, right.box) >= MIN_GAP_MM:
                continue
            try:
                kind, volume, distance = _classify_pair(left, right)
            except CompareError as exc:
                result.checker_errors.append(
                    f'CHECKER ERROR: could not compare "{left.display}" and '
                    f'"{right.display}" ({exc}).'
                )
                continue
            if kind is None:
                continue
            press = left.is_press_fit() or right.is_press_fit()
            if kind == "overlap":
                if press:
                    result.press_fits.append(
                        f'"{left.display}" and "{right.display}" overlap by about '
                        f"{format_volume(volume)}. The name says this is a bearing, pin, "
                        "dowel, or rod pressed into a hole, so it is expected."
                    )
                else:
                    result.problems.append(
                        f'**Parts colliding:** "{left.display}" and "{right.display}" '
                        f"overlap by about {format_volume(volume)}. They occupy the same space. "
                        "Move them apart in SolidWorks."
                    )
            else:
                how_close = gap_words(distance)
                if press:
                    result.press_fits.append(
                        f'"{left.display}" and "{right.display}" {how_close}. '
                        "The name says this is a bearing, pin, dowel, or rod, so it is expected."
                    )
                else:
                    result.problems.append(
                        f'**Too tight for 3D printing:** "{left.display}" and "{right.display}" '
                        f"{how_close}. Leave at least {MIN_GAP_MM:.2f} mm of clearance so "
                        "printed parts do not stick together."
                    )
    return result


def _classify_pair(left: Part, right: Part):
    gap = box_gap(left.box, right.box)
    overlap = 0.0
    if gap <= 1e-7:
        overlap = overlap_volume(left.shape, right.shape)
    if overlap > OVERLAP_MM3:
        return "overlap", overlap, None
    distance = min_distance(left.shape, right.shape)
    if distance < MIN_GAP_MM:
        return "gap", overlap, distance
    return None, overlap, distance


def render_file(result: FileResult) -> str:
    lines = [f"## {result.title}", ""]
    if result.problems:
        lines.append("**Problems found.**")
        lines.append("")
        for problem in result.problems:
            lines.append(f"- {problem}")
    else:
        lines.append("**No problems found.**")

    if result.parts:
        lines.append("")
        lines.append("Parts in this file:")
        for part in result.parts:
            extra = f" ({part.solid_count} solid bodies)" if part.solid_count > 1 else ""
            lines.append(f"- {part.display}{extra}")

    if result.press_fits:
        lines.append("")
        lines.append("Expected press fits (not counted as problems):")
        for item in result.press_fits:
            lines.append(f"- {item}")

    if result.notes:
        lines.append("")
        lines.append("Notes:")
        for note in result.notes:
            lines.append(f"- {note}")

    if result.checker_errors:
        lines.append("")
        for error in result.checker_errors:
            lines.append(error)
    lines.append("")
    return "\n".join(lines)


def list_step_files(folder: Path) -> list[Path]:
    if not folder.is_dir():
        return []
    found = [
        path
        for path in folder.rglob("*")
        if path.is_file() and path.suffix.lower() in STEP_SUFFIXES
    ]
    return sorted(found, key=lambda path: path.as_posix().lower())


def changed_step_files() -> list[Path] | None:
    """STEP files changed in this push.

    None means the previous commit is unknown, so the caller should check
    every STEP file under step/.
    """
    before = os.environ.get("BEFORE_SHA") or ""
    after = os.environ.get("GITHUB_SHA") or "HEAD"
    if before in {"", "null", "None"} or set(before) <= {"0"}:
        return None
    probe = subprocess.run(
        ["git", "cat-file", "-e", f"{before}^{{commit}}"],
        capture_output=True,
        text=True,
    )
    if probe.returncode != 0:
        return None
    diff = subprocess.run(
        [
            "git",
            "diff",
            "--name-only",
            "--diff-filter=ACMR",
            before,
            after,
            "--",
            "step",
        ],
        capture_output=True,
        text=True,
        check=True,
    )
    files = []
    for line in diff.stdout.splitlines():
        path = Path(line.strip())
        if path.suffix.lower() in STEP_SUFFIXES and path.is_file():
            files.append(path)
    return files


def empty_message() -> str:
    return (
        "# STEP check\n\n"
        "No STEP files to check yet. Upload a `.step` file into the `step` folder "
        "when the CAD is ready.\n"
    )


def select_files(args) -> list[Path] | None:
    """Return the files to check, or None when there is nothing to do.

    A missing return is not used: the caller looks at the message instead.
    This function returns a list. An empty list means "nothing to check".
    """
    if args.files:
        return [Path(item) for item in args.files]

    folder = Path(args.dir) if args.dir else Path("step")
    on_github = os.environ.get("GITHUB_ACTIONS") == "true"
    explicit_folder = args.dir is not None or args.all
    if on_github and not explicit_folder:
        event = os.environ.get("GITHUB_EVENT_NAME", "")
        if event == "workflow_dispatch":
            return list_step_files(folder)
        if event == "push":
            changed = changed_step_files()
            if changed is None:
                return list_step_files(folder)
            return changed
        return list_step_files(folder)
    return list_step_files(folder)


def run(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Check STEP files for the printed robot arm.")
    parser.add_argument("files", nargs="*", help="STEP files to check. If omitted, look in step/.")
    parser.add_argument(
        "--dir",
        default=None,
        help="Folder to scan when no files are named. Defaults to step/.",
    )
    parser.add_argument(
        "--all",
        action="store_true",
        help="Check every STEP file in the folder, even on GitHub.",
    )
    args = parser.parse_args(argv)

    try:
        kernel()
    except Exception as exc:
        publish(f"CHECKER ERROR: could not load the CAD library ({exc})")
        return 2

    try:
        files = select_files(args)
    except Exception as exc:
        publish(f"CHECKER ERROR: could not decide which files to check ({exc})")
        traceback.print_exc()
        return 2

    if not files:
        folder = Path(args.dir) if args.dir else Path("step")
        if list_step_files(folder) and not args.files:
            publish("# STEP check\n\nNo STEP files changed in this push.\n")
        else:
            publish(empty_message())
        return 0

    sections = ["# STEP check", ""]
    design_problem = False
    checker_error = False
    for path in files:
        if not path.is_file():
            missing = FileResult(title=pretty_path(path))
            missing.problems.append(
                "This file was listed but it is not on disk. Save it into the step folder and push again."
            )
            sections.append(render_file(missing))
            design_problem = True
            continue
        try:
            result = check_file(path)
        except Exception as exc:
            checker_error = True
            line = f"CHECKER ERROR: failed while reading {pretty_path(path)} ({exc})"
            print(line, flush=True)
            traceback.print_exc()
            sections.append(f"## {pretty_path(path)}\n\n{line}\n")
            continue
        if result.problems:
            design_problem = True
        if result.checker_errors:
            checker_error = True
            for line in result.checker_errors:
                print(line, flush=True)
        sections.append(render_file(result))

    publish("\n".join(sections))
    if checker_error:
        return 2
    if design_problem:
        return 1
    return 0


def main(argv: list[str] | None = None) -> int:
    try:
        return run(argv)
    except Exception as exc:
        publish(f"CHECKER ERROR: {exc}")
        traceback.print_exc()
        return 2


if __name__ == "__main__":
    sys.exit(main())
