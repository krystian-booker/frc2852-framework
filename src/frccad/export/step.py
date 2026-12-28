"""STEP files for Onshape, Inventor and SolidWorks, written once per part and read back before you get them.

Example::

    from frccad.export.step import write_step
    done = write_step(robot, Path("out/robot.step"), pose="deployed")
    print(done.describe())  # what the file holds, and what it cannot hold

Each distinct part is stored once and placed many times. Parts, instances and subassemblies keep their
names, and parts keep their colours. build123d's own writer is not used, because it writes every instance's
name onto the shared part, so two bolts come back with one name.

The same assembly always gives the same file, byte for byte, so files can be compared by checksum.
"""

from __future__ import annotations

import io
import os
import re
import threading
from collections.abc import Iterable, Iterator, Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import TYPE_CHECKING, Any, cast

import numpy as np

from frccad.core.assembly import Assembly, Placed
from frccad.core.frames import Frame, Vec3
from frccad.core.part import LOD, Mirrored, Part, Representation

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound

FIXED_TIME = "2000-01-01T00:00:00"  # a real clock would make two equal exports differ
LOST = (
    "parameters and design rules; the Python source stays the master",
    "joints and limits; the file shows one pose",
    "named interfaces, fits and joins",
    "threads and hole callouts; a tapped hole is a plain hole at its tap drill size",
    "materials, masses and supplier data",
)


class ExportError(RuntimeError):
    """A file could not be written, or did not match the design when it was read back."""


@dataclass(frozen=True, slots=True)
class Exported:
    """A file that was written and checked. ``lost`` is what this format cannot carry."""

    path: Path
    format: str
    parts: int  # how many part instances it holds
    lost: tuple[str, ...]
    notes: tuple[str, ...] = ()

    def describe(self) -> str:
        lines = [f"{self.path}: {self.format}, {self.parts} part{'s' if self.parts != 1 else ''}"]
        lines += [f"  note: {n}" for n in self.notes]
        lines += [f"  not in this file: {item}" for item in self.lost]
        return "\n".join(lines)


@dataclass(frozen=True, slots=True)
class StepPart:
    """One part instance found in a STEP file, in the file's own coordinates."""

    path: str  # instance names from the top, "arm/bolt_2"; "" for a file that holds one bare part
    product: str
    color: tuple[float, float, float] | None
    solids: int
    volume: float
    center: Vec3


def write_step(
    assembly: Assembly,
    path: Path,
    *,
    pose: str | Mapping[str, float] | None = None,
    lod: LOD = LOD.MECHANICAL,
) -> Exported:
    """Write the assembly at one pose, then read the file back and compare every part instance."""
    placed = assembly.parts(pose)
    if not placed:
        raise ExportError(f"{assembly.name} has no parts to export")
    writer = _Document()
    root = writer.add_assembly(assembly, assembly.pose(pose), {p.path: p for p in placed}, lod)
    assert root is not None
    writer.save(path, assembly.name)
    _compare(path, [(p.path, p.part, p.frame) for p in placed], lod)
    return Exported(path, "STEP AP214, mm", len(placed), LOST, shape_notes((p.part for p in placed), lod))


def write_part_step(part: Part, path: Path, *, lod: LOD = LOD.MECHANICAL) -> Exported:
    """Write one part in its own coordinates, then read the file back and compare it."""
    writer = _Document()
    writer.add_part(part, lod)
    writer.save(path, product_name(part))
    _compare(path, [("", part, Frame.identity())], lod)
    return Exported(path, "STEP AP214, mm", 1, LOST, shape_notes([part], lod))


def shop_number(part: Part) -> str:
    """The number on the part's drawing, or empty. The other hand of a part has a number of its own."""
    number = str(getattr(part, "part_id", "") or "")
    if number or not isinstance(part, Mirrored):
        return number
    other = shop_number(part.base)
    return f"{other}-M" if other else ""


def product_name(part: Part) -> str:
    """Shop number or order number, then the description: ``"INT-003 left support"``."""
    base = part.base if isinstance(part, Mirrored) else part
    number = shop_number(part) or getattr(base, "order_number", None)
    return f"{number} {part.description}" if number else part.description


def shape_notes(parts: Iterable[Part], lod: LOD) -> tuple[str, ...]:
    """Which shapes are not the real thing, so that nobody measures a simplified part and trusts it."""
    found: dict[Representation, set[str]] = {}
    for part in parts:
        kind = part.representation(lod)
        if kind not in {Representation.EXACT, Representation.VENDOR_CAD}:
            found.setdefault(kind, set()).add(part.description)
    return tuple(f"{kind.value} shape: {'; '.join(sorted(found[kind]))}" for kind in sorted(found))


def clean_body(part: Part, lod: LOD = LOD.MECHANICAL) -> Body:
    """The part's geometry with nothing left over from this session.

    A shape remembers meshes made earlier, and may carry a placement that hides it from the STEP writer.
    Going through BREP text drops the first and applying the placement removes the second, so what is
    exported does not depend on what ran before.
    """
    from build123d import export_brep, import_brep
    from build123d.topology import Compound
    from nanocct.BRepBuilderAPI import BRepBuilderAPI_Transform
    from nanocct.TopLoc import TopLoc_Location

    text = io.BytesIO()
    export_brep(part.shape(lod), text, triangulation=False)
    text.seek(0)
    body = import_brep(text)
    where = body.wrapped.Location()
    if not where.IsIdentity():
        bare = body.wrapped.Located(TopLoc_Location())
        body = Compound.cast(BRepBuilderAPI_Transform(bare, where.Transformation(), True).Shape())
    return cast("Body", body)


class _Document:
    """An Open CASCADE document: named, coloured parts and the assemblies that place them."""

    def __init__(self) -> None:
        from nanocct.TCollection import TCollection_ExtendedString
        from nanocct.TDocStd import TDocStd_Document
        from nanocct.XCAFApp import XCAFApp_Application
        from nanocct.XCAFDoc import XCAFDoc_DocumentTool

        self.document = TDocStd_Document(TCollection_ExtendedString("XmlOcaf"))
        XCAFApp_Application.GetApplication_s().InitDocument(self.document)
        XCAFDoc_DocumentTool.SetLengthUnit_s(self.document, 0.001)
        self.shapes = XCAFDoc_DocumentTool.ShapeTool_s(self.document.Main())
        self.colors = XCAFDoc_DocumentTool.ColorTool_s(self.document.Main())
        self.shapes.SetAutoNaming_s(False)
        self.labels: dict[Any, Any] = {}
        self.names: set[str] = set()

    def _name(self, label: Any, name: str) -> None:
        from nanocct.TCollection import TCollection_ExtendedString
        from nanocct.TDataStd import TDataStd_Name

        TDataStd_Name.Set_s(label, TCollection_ExtendedString(name, True))

    def _unique(self, name: str) -> str:
        """Some CAD programs treat equal product names as one part, so no two products share a name."""
        unique, n = name, 2
        while unique in self.names:
            unique, n = f"{name} ({n})", n + 1
        self.names.add(unique)
        return unique

    def add_part(self, part: Part, lod: LOD) -> Any:
        """The label of this part, added the first time it is seen in this colour."""
        from nanocct.Quantity import Quantity_ColorRGBA
        from nanocct.XCAFDoc import XCAFDoc_ColorType

        red, green, blue, opacity = part_color(part)
        key = (part.key, red, green, blue, opacity)
        if key not in self.labels:
            label = self.shapes.AddShape(clean_body(part, lod).wrapped, False)
            self._name(label, self._unique(product_name(part)))
            # Kernel colours are linear light, and the STEP writer turns them back into display values.
            rgba = Quantity_ColorRGBA(_linear(red), _linear(green), _linear(blue), opacity)
            self.colors.SetColor(label, rgba, XCAFDoc_ColorType.XCAFDoc_ColorSurf)
            self.labels[key] = label
        return self.labels[key]

    def add_assembly(
        self,
        assembly: Assembly,
        pose: Mapping[str, float],
        placed: Mapping[str, Placed],
        lod: LOD,
        prefix: str = "",
    ) -> Any | None:
        """The label of this assembly at this pose, or None when it holds no parts."""
        inner = tuple((k.removeprefix(prefix), v) for k, v in pose.items() if k.startswith(prefix))
        key = (id(assembly), inner)
        if key in self.labels:
            return self.labels[key]
        children = []
        done: dict[str, Any] = {}
        for node in assembly.nodes.values():
            path = prefix + node.name
            if isinstance(node.item, Assembly):
                child = self.add_assembly(node.item, pose, placed, lod, f"{path}/")
            else:
                child = self.add_part(placed[path].part, lod)
            if child is not None:
                children.append((node.name, child, assembly._locate(node, pose, prefix, done)[0]))
        if not children:
            return None
        label = self.shapes.NewShape()
        self._name(label, self._unique(assembly.name))
        for name, child, frame in children:
            component = self.shapes.AddComponent(label, child, frame.to_location().wrapped)
            self._name(component, name)
        self.labels[key] = label
        return label

    def save(self, path: Path, title: str) -> None:
        from nanocct.APIHeaderSection import APIHeaderSection_MakeHeader
        from nanocct.IFSelect import IFSelect_ReturnStatus
        from nanocct.Interface import Interface_Static
        from nanocct.STEPCAFControl import STEPCAFControl_Writer
        from nanocct.STEPControl import STEPControl_StepModelType
        from nanocct.TCollection import TCollection_HAsciiString
        from nanocct.XSControl import XSControl_WorkSession

        _hush()
        self.shapes.UpdateAssemblies()
        writer = STEPCAFControl_Writer(XSControl_WorkSession(), False)
        writer.SetColorMode(True)
        writer.SetNameMode(True)
        header = APIHeaderSection_MakeHeader(writer.Writer().Model())
        if not header.IsDone():
            header = APIHeaderSection_MakeHeader(0)
            header.Apply(writer.Writer().Model())
        header.SetName(TCollection_HAsciiString(_ascii(title)))
        header.SetTimeStamp(TCollection_HAsciiString(FIXED_TIME))
        header.SetOriginatingSystem(TCollection_HAsciiString("frccad"))
        header.SetDescriptionValue(
            1, TCollection_HAsciiString("Exported by frccad. Not included: " + "; ".join(LOST))
        )
        # These settings are shared by the whole process, so set them every time.
        Interface_Static.SetIVal_s("write.surfacecurve.mode", 1)
        Interface_Static.SetIVal_s("write.precision.mode", 0)
        writer.Transfer(self.document, STEPControl_StepModelType.STEPControl_AsIs)
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = private_name(path)
        if writer.Write(str(temporary)) != IFSelect_ReturnStatus.IFSelect_RetDone:
            temporary.unlink(missing_ok=True)
            raise ExportError(f"the CAD kernel could not write {path}")
        temporary.write_bytes(_sorted_styles(_renumbered(_plain_zeros(temporary.read_bytes()))))
        temporary.replace(path)


def private_name(path: Path) -> Path:
    """A name beside ``path`` that no other program or thread writes to."""
    return path.with_name(f".{path.name}.{os.getpid()}-{threading.get_ident()}")


def write_whole(path: Path, data: bytes) -> Path:
    """Write a file so that nobody ever reads half of it, also when two programs write it at once."""
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = private_name(path)
    try:
        temporary.write_bytes(data)
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)
    return path


_TRIPLE = re.compile(rb"(?:DIRECTION|CARTESIAN_POINT)\('',\([^()']*\)\)")


def _plain_zeros(data: bytes) -> bytes:
    """Write -0. as 0. The sign of a zero depends on whether a shape was just built or came from the cache."""
    return _TRIPLE.sub(lambda m: re.sub(rb"-0\.(?=[,)])", b"0.", m[0]), data)


_USE = re.compile(rb"NEXT_ASSEMBLY_USAGE_OCCURRENCE\((?:[^;']|'[^']*')*;")


def _renumbered(data: bytes) -> bytes:
    """Number the placements from 1. The kernel keeps counting for as long as the process runs."""
    count = 0

    def fix(match: re.Match[bytes]) -> bytes:
        nonlocal count
        count += 1
        one_line = re.sub(rb"\r?\n {0,2}", b"", match[0])  # where it was wrapped depends on the old number
        return re.sub(rb"\('\d+'", b"('%d'" % count, one_line, count=1)

    return _USE.sub(fix, data)


_STYLES = re.compile(rb"^#\d+ = MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION\(", re.MULTILINE)
_ENTITY = re.compile(rb"#(\d+) = ((?:[^';]+|'[^']*')*);")


def _sorted_styles(data: bytes) -> bytes:
    """Put the colours in a fixed order. The kernel writes them last, ordered by memory address."""
    first = _STYLES.search(data)
    if first is None:
        return data
    end = data.index(b"ENDSEC;", first.start())
    entities = {
        int(number): re.sub(rb"\r?\n *", b"", text)
        for number, text in _ENTITY.findall(data, first.start(), end)
    }
    used = {int(n) for text in entities.values() for n in re.findall(rb"#(\d+)", text)}
    text_of: dict[int, bytes] = {}

    def full(number: int) -> bytes:
        """The entity with its own references written out, which does not depend on numbering."""
        if number not in entities:
            return b"#%d" % number
        if number not in text_of:
            text_of[number] = re.sub(rb"#(\d+)", lambda m: full(int(m[1])), entities[number])
        return text_of[number]

    lines: list[bytes] = []
    given: dict[bytes, int] = {}
    start = min(entities)

    def write(number: int) -> int:
        if number not in entities:
            return number
        if (key := full(number)) not in given:
            text = re.sub(rb"#(\d+)", lambda m: b"#%d" % write(int(m[1])), entities[number])
            given[key] = start + len(lines)
            lines.append(b"#%d = %s;\n" % (given[key], text))
        return given[key]

    for root in sorted(set(entities) - used, key=lambda n: (_first_target(full(n)), full(n))):
        write(root)
    return data[: first.start()] + b"".join(lines) + data[end:]


def _first_target(text: bytes) -> int:
    return min((int(n) for n in re.findall(rb"#(\d+)", text)), default=0)


def _hush() -> None:
    """Stop the kernel printing transfer statistics to the terminal."""
    from nanocct.Message import Message, Message_Gravity

    for printer in Message.DefaultMessenger_s().Printers():
        printer.SetTraceLevel(Message_Gravity.Message_Fail)


def _ascii(text: str) -> str:
    return text.encode("ascii", "replace").decode()


def part_color(part: Part) -> tuple[float, float, float, float]:
    """Red, green, blue and opacity from 0 to 1, the same as in the viewer."""
    from frccad.export.glb import appearance

    red, green, blue, opacity, *_ = appearance(cast(Placed, _Bare(part)))
    return red, green, blue, opacity


@dataclass(frozen=True, slots=True)
class _Bare:
    """``appearance`` looks only at the part, so a part that is not placed yet needs just this."""

    part: Part


def _linear(v: float) -> float:
    """A display (sRGB) colour value as linear light."""
    return v / 12.92 if v <= 0.04045 else ((v + 0.055) / 1.055) ** 2.4


def _display(v: float) -> float:
    return v * 12.92 if v <= 0.0031308 else 1.055 * v ** (1 / 2.4) - 0.055


# Reading back ---------------------------------------------------------------------------------------


def read_step(path: Path) -> list[StepPart]:
    """Every part instance in a STEP file, with its full path of instance names."""
    from nanocct.IFSelect import IFSelect_ReturnStatus
    from nanocct.STEPCAFControl import STEPCAFControl_Reader
    from nanocct.TCollection import TCollection_ExtendedString
    from nanocct.TDocStd import TDocStd_Document
    from nanocct.XCAFDoc import XCAFDoc_DocumentTool

    if not path.exists():
        raise FileNotFoundError(path)
    _hush()
    document = TDocStd_Document(TCollection_ExtendedString("XCAF"))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    reader.SetColorMode(True)
    if reader.ReadFile(str(path)) != IFSelect_ReturnStatus.IFSelect_RetDone or not reader.Transfer(document):
        raise ExportError(f"{path} could not be read as STEP")
    tool = XCAFDoc_DocumentTool.ShapeTool_s(document.Main())
    colors = XCAFDoc_DocumentTool.ColorTool_s(document.Main())
    return list(_instances(tool, colors, None, "", np.eye(4)))


def _instances(tool: Any, colors: Any, parent: Any, prefix: str, base: Any) -> Iterator[StepPart]:
    from nanocct.NCollection import NCollection_Sequence
    from nanocct.TDF import TDF_Label

    labels = NCollection_Sequence[TDF_Label]()
    if parent is None:
        tool.GetFreeShapes(labels)
    else:
        tool.GetComponents_s(parent, labels)
    for label in labels:
        product, name = label, ""
        if tool.IsReference_s(label):
            product, name = TDF_Label(), _label_name(label)
            tool.GetReferredShape_s(label, product)
        here = base @ _matrix(tool.GetLocation_s(label))
        path = f"{prefix}/{name}" if prefix else name
        if tool.IsAssembly_s(product):
            yield from _instances(tool, colors, product, path, here)
        else:
            shape = tool.GetShape_s(product)
            solids, volume, center = _measure(shape)
            where = here[:3, :3] @ center + here[:3, 3]
            yield StepPart(
                path, _label_name(product), _shape_color(colors, product, shape), solids, volume,
                (float(where[0]), float(where[1]), float(where[2])),
            )  # fmt: skip


def _label_name(label: Any) -> str:
    from nanocct.TDataStd import TDataStd_Name

    found, attribute = label.FindAttribute(TDataStd_Name.GetID_s())
    return str(cast(Any, attribute).Get().ToExtString()) if found else ""


def _matrix(location: Any) -> Any:
    t = location.Transformation()
    out = np.eye(4)
    for i in range(3):
        for j in range(4):
            out[i, j] = t.Value(i + 1, j + 1)
    return out


def _measure(shape: Any) -> tuple[int, float, Any]:
    from build123d.topology import Shape

    body = Shape.cast(shape)
    solids = body.solids()
    volume = sum(s.volume for s in solids)
    if volume <= 0:
        return len(solids), 0.0, np.zeros(3)
    weighted = sum(np.array(tuple(s.center())) * s.volume for s in solids)
    return len(solids), volume, weighted / volume


def _shape_color(colors: Any, label: Any, shape: Any) -> tuple[float, float, float] | None:
    """The part's own colour, or that of its first coloured solid or face."""
    from nanocct.Quantity import Quantity_ColorRGBA
    from nanocct.TopAbs import TopAbs_ShapeEnum
    from nanocct.TopExp import TopExp_Explorer
    from nanocct.XCAFDoc import XCAFDoc_ColorType

    kinds = (XCAFDoc_ColorType.XCAFDoc_ColorSurf, XCAFDoc_ColorType.XCAFDoc_ColorGen)
    found = Quantity_ColorRGBA()

    def display() -> tuple[float, float, float]:
        rgb = found.GetRGB()
        return _display(rgb.Red()), _display(rgb.Green()), _display(rgb.Blue())

    if any(colors.GetColor_s(label, kind, found) for kind in kinds):
        return display()
    for size in (TopAbs_ShapeEnum.TopAbs_SOLID, TopAbs_ShapeEnum.TopAbs_FACE):
        pieces = TopExp_Explorer(shape, size)
        while pieces.More():
            if any(colors.GetColor(pieces.Current(), kind, found) for kind in kinds):
                return display()
            pieces.Next()
    return None


def _compare(path: Path, wanted: list[tuple[str, Part, Frame]], lod: LOD) -> None:
    """Raise unless the file holds exactly these parts: same paths, solids, volumes and places."""
    got = {p.path: p for p in read_step(path)}
    problems = []
    names = {name for name, _, _ in wanted}
    if missing := names - set(got):
        problems.append(f"missing: {', '.join(sorted(missing))}")
    if extra := set(got) - names:
        problems.append(f"unexpected: {', '.join(sorted(extra))}")
    measured: dict[str, tuple[int, float, Any]] = {}
    for name, part, frame in wanted:
        if name not in got:
            continue
        if part.key not in measured:
            measured[part.key] = _measure(part.shape(lod).wrapped)
        solids, volume, center = measured[part.key]
        found, label = got[name], name or part.description
        if found.solids != solids:
            problems.append(f"{label} has {found.solids} solids, not {solids}")
        if abs(found.volume - volume) > 1e-5 * volume:
            problems.append(f"{label} has volume {found.volume:.3f} mm^3, not {volume:.3f}")
        off = float(np.linalg.norm(np.array(frame.point(center)) - np.array(found.center)))
        if off > 1e-3:
            problems.append(f"{label} is {off:.4f} mm out of place")
        want = part_color(part)[:3]
        if found.color is None or max(abs(a - b) for a, b in zip(found.color, want, strict=True)) > 0.01:
            problems.append(f"{label} has colour {found.color}, not {want}")
    if problems:
        shown = "\n  ".join(problems[:20])
        path.unlink(missing_ok=True)
        raise ExportError(
            f"{path.name} did not match the design when read back, so it was removed:\n  {shown}"
        )
