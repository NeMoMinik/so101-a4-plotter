"""Экспорт сборки через Open CASCADE и проверка геометрии после импорта STEP."""
import argparse
import json
import math
import sys
from pathlib import Path

from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepGProp import BRepGProp
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakeSphere
from OCP.GProp import GProp_GProps
from OCP.IFSelect import IFSelect_RetDone
from OCP.Quantity import Quantity_Color, Quantity_TOC_RGB
from OCP.STEPCAFControl import STEPCAFControl_Reader, STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_AsIs
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label
from OCP.OCP.collections import Sequence_TDF_Label
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopLoc import TopLoc_Location
from OCP.XCAFDoc import XCAFDoc_ColorGen, XCAFDoc_DocumentTool
from OCP.gp import gp_Ax1, gp_Pnt, gp_Dir, gp_Trsf, gp_Vec

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from design.model import A, B, HOME, ORIGINS, PARTS, TIP, frames, tip_mm  # noqa: E402

ASSEMBLY = "SO101_A4_Plotter"


def shape_for(part):
    x, y, z = part.center
    if part.kind == "box":
        dx, dy, dz = part.size
        return BRepPrimAPI_MakeBox(gp_Pnt(x - dx/2, y - dy/2, z - dz/2), dx, dy, dz).Shape()
    if part.kind == "cylinder":
        radius, height = part.size
        transform = gp_Trsf()
        transform.SetTranslation(gp_Vec(x, y, z - height/2))
        return BRepPrimAPI_MakeCylinder(radius, height).Shape().Moved(TopLoc_Location(transform))
    return BRepPrimAPI_MakeSphere(gp_Pnt(x, y, z), part.size[0]).Shape()


def set_name(label, string):
    TDataStd_Name.Set_s(label, TCollection_ExtendedString(string))


def document():
    doc = TDocStd_Document(TCollection_ExtendedString("BinXCAF"))
    return doc, XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())


def placement(position, angle):
    transform = gp_Trsf()
    transform.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), angle)
    transform.SetTranslationPart(gp_Vec(*position))
    return TopLoc_Location(transform)


def export(path):
    path.parent.mkdir(parents=True, exist_ok=True)
    doc, shapes = document()
    colors = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    main = shapes.NewShape()
    set_name(main, ASSEMBLY)
    for name, (position, angle) in frames(HOME).items():
        body = shapes.NewShape()
        set_name(body, name)
        instance = shapes.AddComponent(main, body, placement(position, angle))
        set_name(instance, name)
        for part in PARTS[name]:
            label = shapes.AddShape(shape_for(part), False)
            set_name(label, part.name)
            colors.SetColor(label, Quantity_Color(*part.color[:3], Quantity_TOC_RGB), XCAFDoc_ColorGen)
            instance = shapes.AddComponent(body, label, TopLoc_Location())
            set_name(instance, part.name)
    shapes.UpdateAssemblies()
    writer = STEPCAFControl_Writer()
    writer.SetColorMode(True)
    writer.SetNameMode(True)
    if not writer.Transfer(doc, STEPControl_AsIs) or writer.Write(str(path)) != IFSelect_RetDone:
        raise RuntimeError("Не удалось записать сборку STEP")


def name_of(label):
    attr = TDataStd_Name()
    if not label.FindAttribute(TDataStd_Name.GetID_s(), attr):
        raise RuntimeError("В STEP обнаружена деталь без имени")
    return attr.Get().ToExtString()


def reopen(path):
    doc, shapes = document()
    reader = STEPCAFControl_Reader()
    if reader.ReadFile(str(path)) != IFSelect_RetDone or not reader.Transfer(doc):
        raise RuntimeError("Не удалось открыть сборку STEP")
    top = Sequence_TDF_Label()
    shapes.GetFreeShapes(top)
    if top.Length() != 1 or name_of(top.Value(1)) != ASSEMBLY:
        raise RuntimeError("В STEP ожидалась одна корневая сборка")

    def children(parent):
        components = Sequence_TDF_Label()
        shapes.GetComponents_s(parent, components, False)
        for i in range(1, components.Length() + 1):
            component = components.Value(i)
            label = TDF_Label()
            if not shapes.GetReferredShape_s(component, label):
                raise RuntimeError("В исходной сборке потеряна ссылка на деталь")
            yield name_of(label), label, shapes.GetLocation_s(component)

    found = {}
    groups = {}
    for group, label, offset in children(top.Value(1)):
        groups[group] = []
        for name, part, local in children(label):
            shape = shapes.GetShape_s(part).Moved(offset.Multiplied(local))
            if shape.ShapeType() != TopAbs_SOLID or not BRepCheck_Analyzer(shape).IsValid():
                raise RuntimeError(f"Некорректное тело STEP: {name}")
            if name in found:
                raise RuntimeError(f"Дублированное имя детали: {name}")
            found[name] = shape
            groups[group].append(name)
    if {g: set(names) for g, names in groups.items()} != {g: {p.name for p in v} for g, v in PARTS.items()}:
        raise RuntimeError(f"Состав сборки изменился при экспорте: {groups}")
    return found, groups


def center(shape):
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, props)
    return props.CentreOfMass().Coord()


def bounds(shape):
    bbox = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape, bbox, False, False)
    return (*bbox.CornerMin().Coord(), *bbox.CornerMax().Coord())


def measure(path):
    shapes, groups = reopen(path)
    # Проверяем габариты и положение каждой детали, в том числе направляющих и хомута.
    for group, (position, angle) in frames(HOME).items():
        location = placement(position, angle)
        for part in PARTS[group]:
            expected = shape_for(part).Moved(location)
            error = max(abs(a - b) for a, b in zip(bounds(shapes[part.name]), bounds(expected)))
            if error > .001:
                raise RuntimeError(f"Габариты или положение {part.name} в STEP расходятся с моделью на {error:.4f} мм")
    shoulder = center(shapes["shoulder_hub"])
    elbow = center(shapes["elbow_hub"])
    hand = center(shapes["marker"])
    nib = shapes["nib"]
    bbox = Bnd_Box()
    BRepBndLib.AddOptimal_s(nib, bbox, False, False)
    tool_tip = (*center(nib)[:2], bbox.CornerMin().Z())
    # Центры ступиц смещены от осей по Z. Вычитаем разницу этих смещений.
    hub_offsets = [next(p.center[2] for p in PARTS[body] if p.name == name)
                   for body, name in (("upper_arm", "shoulder_hub"), ("forearm", "elbow_hub"))]
    z_step = elbow[2] - shoulder[2] - (hub_offsets[1] - hub_offsets[0])
    marker_offset = tool_tip[2] - (shoulder[2] - hub_offsets[0] + z_step + 1000 * HOME[2])
    lengths = [math.dist(shoulder[:2], elbow[:2]), math.dist(elbow[:2], hand[:2])]
    deltas = [abs(lengths[0] - A), abs(lengths[1] - B), abs(z_step - ORIGINS[1][2]),
              abs(marker_offset - TIP), math.dist(tool_tip, tip_mm(HOME))]
    if max(deltas) > .001:
        raise RuntimeError(f"Геометрия STEP расходится с расчётом: {deltas}")
    return {"assembly": ASSEMBLY, "solid_count": len(shapes), "groups": groups,
            "axis_distances_xy_mm": lengths, "elbow_rise_mm": z_step,
            "tip_relative_to_carriage_mm": marker_offset, "home_tip_mm": tool_tip,
            "max_difference_mm": max(deltas)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--step", type=Path, default=ROOT / "build/cad/assembly.step")
    parser.add_argument("--report", type=Path, default=ROOT / "build/cad/cad.json")
    parser.add_argument("--check", action="store_true", help="проверить существующий STEP")
    args = parser.parse_args()
    if not args.check:
        export(args.step)
    result = json.dumps(measure(args.step), indent=2) + "\n"
    args.report.parent.mkdir(parents=True, exist_ok=True)
    args.report.write_text(result, encoding="utf-8")
    print(result)


if __name__ == "__main__":
    main()
