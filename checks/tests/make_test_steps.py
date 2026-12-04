"""Build the small STEP files used to test the checker.

Run from the project folder:

    python checks/tests/make_test_steps.py

The files land in checks/tests/. They are samples, not the robot arm.
"""

from __future__ import annotations

import sys
from pathlib import Path

from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
from OCP.IFSelect import IFSelect_RetDone
from OCP.Interface import Interface_Static
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopLoc import TopLoc_Location
from OCP.XCAFApp import XCAFApp_Application
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ShapeTool
from OCP.gp import gp_Pnt, gp_Trsf, gp_Vec
from OCP.BRep import BRep_Builder
from OCP.TopoDS import TopoDS_Compound

HERE = Path(__file__).resolve().parent


def box(dx, dy, dz, x=0.0, y=0.0, z=0.0):
    return BRepPrimAPI_MakeBox(gp_Pnt(x, y, z), dx, dy, dz).Shape()


def hollow_box(outer, wall):
    inner = outer - 2 * wall
    outer_shape = box(outer, outer, outer)
    inner_shape = box(inner, inner, inner, wall, wall, wall)
    return BRepAlgoAPI_Cut(outer_shape, inner_shape).Shape()


def new_doc():
    app = XCAFApp_Application.GetApplication_s()
    doc = TDocStd_Document(TCollection_ExtendedString("MDTV-XCAF"))
    app.InitDocument(doc)
    return doc


def set_name(label, name):
    TDataStd_Name.Set_s(label, TCollection_ExtendedString(name))


def write_doc(doc, path: Path) -> None:
    Interface_Static.SetCVal_s("write.step.schema", "AP242DIS")
    Interface_Static.SetCVal_s("write.step.unit", "MM")
    writer = STEPCAFControl_Writer()
    writer.SetNameMode(True)
    if not writer.Transfer(doc):
        raise RuntimeError(f"could not transfer {path.name}")
    status = writer.Write(str(path))
    if status != IFSelect_RetDone:
        raise RuntimeError(f"could not write {path.name}: {status}")


def place_assembly(path: Path, placed: list[tuple[str, object]]):
    """Each shape is already in its final position. One assembly, named parts."""
    XCAFDoc_ShapeTool.SetAutoNaming_s(False)
    doc = new_doc()
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    asm = tool.NewShape()
    set_name(asm, "sample")
    for name, shape in placed:
        component = tool.AddComponent(asm, shape, False)
        set_name(component, name)
    tool.UpdateAssemblies()
    write_doc(doc, path)


def single_part(path: Path, name: str, shape) -> None:
    XCAFDoc_ShapeTool.SetAutoNaming_s(False)
    doc = new_doc()
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    label = tool.AddShape(shape, False)
    set_name(label, name)
    tool.UpdateAssemblies()
    write_doc(doc, path)


def nested_clear(path: Path) -> None:
    """Two levels of assembly placement.

    The shell is 10 mm + 20 mm along X from the arm origin, so it occupies
    x = 30 to 40. The base occupies x = 25 to 35. They overlap only when both
    placements are applied. Dropping or doubling a level misses the overlap.
    """
    XCAFDoc_ShapeTool.SetAutoNaming_s(False)
    doc = new_doc()
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())

    wrist = tool.NewShape()
    set_name(wrist, "wrist")
    shell = tool.AddComponent(wrist, box(10, 10, 10), False)
    set_name(shell, "shell")

    elbow = tool.NewShape()
    set_name(elbow, "elbow")
    move_wrist = gp_Trsf()
    move_wrist.SetTranslation(gp_Vec(20, 0, 0))
    wrist_instance = tool.AddComponent(elbow, wrist, TopLoc_Location(move_wrist))
    set_name(wrist_instance, "wrist")

    arm = tool.NewShape()
    set_name(arm, "arm")
    base = tool.AddComponent(arm, box(10, 10, 10, 25, 0, 0), False)
    set_name(base, "base")
    move_elbow = gp_Trsf()
    move_elbow.SetTranslation(gp_Vec(10, 0, 0))
    elbow_instance = tool.AddComponent(arm, elbow, TopLoc_Location(move_elbow))
    set_name(elbow_instance, "elbow")
    tool.UpdateAssemblies()
    write_doc(doc, path)


def flattened_overlap(path: Path) -> None:
    """Two overlapping solids and no part names. The checker should still see them."""
    compound = TopoDS_Compound()
    builder = BRep_Builder()
    builder.MakeCompound(compound)
    builder.Add(compound, box(10, 10, 10, 0, 0, 0))
    builder.Add(compound, box(10, 10, 10, 9, 0, 0))
    writer = STEPControl_Writer()
    writer.Transfer(compound, STEPControl_AsIs)
    status = writer.Write(str(path))
    if status != IFSelect_RetDone:
        raise RuntimeError(f"could not write {path.name}: {status}")


def main() -> int:
    HERE.mkdir(parents=True, exist_ok=True)
    place_assembly(
        HERE / "overlap.step",
        [
            ("link_a", box(10, 10, 10, 0, 0, 0)),
            ("link_b", box(10, 10, 10, 9, 0, 0)),
        ],
    )
    place_assembly(
        HERE / "tight.step",
        [
            ("link_a", box(10, 10, 10, 0, 0, 0)),
            ("link_b", box(10, 10, 10, 10.1, 0, 0)),
        ],
    )
    place_assembly(
        HERE / "clearance_ok.step",
        [
            ("link_a", box(10, 10, 10, 0, 0, 0)),
            ("link_b", box(10, 10, 10, 12, 0, 0)),
        ],
    )
    # A thin bearing fully inside a block. Overlap is expected, and the
    # bearing's 0.5 mm thickness must not be flagged as a printed wall.
    place_assembly(
        HERE / "press_fit.step",
        [
            ("housing", box(30, 30, 30, 0, 0, 0)),
            ("608_bearing", box(10, 10, 0.5, 10, 10, 10)),
        ],
    )
    place_assembly(
        HERE / "touching_dowel.step",
        [
            ("link_hole", box(10, 10, 10, 0, 0, 0)),
            ("dowel_pin", box(10, 10, 10, 10, 0, 0)),
        ],
    )
    place_assembly(
        HERE / "pinion_overlap.step",
        [
            ("pinion", box(10, 10, 10, 0, 0, 0)),
            ("gear", box(10, 10, 10, 9, 0, 0)),
        ],
    )
    single_part(HERE / "thin_wall.step", "printed_shell", hollow_box(20, 0.8))
    single_part(HERE / "thick_wall.step", "printed_link", hollow_box(20, 2.0))
    single_part(HERE / "solid_block.step", "printed_block", box(10, 10, 10))
    nested_clear(HERE / "nested_clear.step")
    flattened_overlap(HERE / "flattened_overlap.step")
    (HERE / "not_really.step").write_text("this is not a STEP file\n", encoding="utf-8")
    print(f"Wrote sample STEP files in {HERE}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
