"""Game pieces and field elements, as reference parts that are never counted as robot.

    from frccad.rules.field import apriltag_frames, field_cad, field_element, game_piece

    scene.add(game_piece(2026, "FUEL"), at=Frame.at(z=300))          # a ball, centred where you put it
    scene.add(field_element(2026, "TRENCH"), at=Frame.at(x=2000))    # simple solids from the manual's sizes
    scene.add(field_cad(2026, "GE-26500: Tower", only=1), at=...)    # the official CAD, when it is downloaded
    apriltag_frames(2026)[1]                                         # where tag 1 is, X out of its face

The field frame has its origin on the carpet at the middle of the field, +X towards the blue alliance wall
and +Z up. This is WPILib's frame from 2027 on. Elements have their own origin: carpet level, middle of the
footprint, +X from the alliance wall into the field.
"""

from __future__ import annotations

import hashlib
import json
import math
import warnings
from collections.abc import Callable, Iterator, Mapping
from dataclasses import dataclass, field
from pathlib import Path
from typing import TYPE_CHECKING, Any, ClassVar

import numpy as np

from frccad.catalog.assets import asset_dir, sha256_of
from frccad.core.frames import Frame
from frccad.core.interfaces import Interface
from frccad.core.part import LOD, MassProperties, Origin, Part, Representation
from frccad.rules.package import Season, load_season
from frccad.rules.schema import (
    CadRecord,
    ElementRecord,
    Measure,
    PieceRecord,
    SolidRecord,
    axes_frame,
    convert,
)
from frccad.values import MissingDataError, Source, Sourced, Status

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound


def sourced(season: Season, measure: Measure, what: str) -> Sourced:
    """One measured field value with its document. The middle of a range is marked as calculated."""
    if measure.value is None:
        return Sourced.unknown(measure.note or f"{what} is not published")
    doc = season.info.sources[measure.source]
    source = Source(
        doc.url, "manufacturer", str(doc.retrieved), f"page {measure.page}" if measure.page else ""
    )
    if isinstance(measure.value, list):
        low, high = (convert(v, measure.unit) for v in measure.value)
        note = f"the middle of {measure.value[0]:g} to {measure.value[1]:g} {measure.unit}"
        return Sourced((low + high) / 2, Status.CALCULATED, source, note)
    return Sourced(convert(measure.value, measure.unit), measure.status, source, measure.note)


@dataclass(eq=False, kw_only=True)
class _FieldPart(Part):
    """Shared by everything that belongs to the field and not to the robot."""

    season: int
    default_origin: ClassVar[Origin] = Origin.REFERENCE

    def interfaces(self) -> Mapping[str, Interface]:
        return {}

    def mass_properties(self) -> MassProperties:
        return MassProperties(
            Sourced.unknown("not part of the robot"), self.bounds_center(), Status.ESTIMATED
        )


@dataclass(eq=False, kw_only=True)
class GamePiece(_FieldPart):
    """A game piece, centred on its own origin. A pipe lies along Z."""

    id: str

    @property
    def record(self) -> PieceRecord:
        return _find(load_season(self.season).field.game_pieces, self.id, f"{self.season} game piece")

    def value(self, name: str) -> Sourced:
        """A measured value, such as ``value("diameter")``, in internal units."""
        found = self.record.values.get(name)
        if found is None:
            raise MissingDataError(name, f"{self.season} {self.id}")
        return sourced(load_season(self.season), found, name)

    def geometry_inputs(self) -> str:
        return _fingerprint(self.record)

    @property
    def description(self) -> str:
        return self.name or f"{self.season} {self.id}"

    def build(self, lod: LOD) -> Body:
        from build123d import Cylinder, Sphere

        if self.record.shape == "sphere":
            return Sphere(self.value("diameter").require("diameter", self.id) / 2)
        if self.record.shape == "pipe":
            outer, inner, length = (
                self.value(n).require(n, self.id) for n in ("outer_diameter", "inner_diameter", "length")
            )
            return Cylinder(outer / 2, length) - Cylinder(inner / 2, length + 2)
        raise MissingDataError("the shape", f"{self.season} {self.id}")

    def mass_properties(self) -> MassProperties:
        return MassProperties(self.value("mass"), (0, 0, 0), Status.CALCULATED)


def game_piece(season: int, id: str) -> GamePiece:
    """A game piece by the manual's name, such as ``game_piece(2026, "FUEL")``."""
    piece = GamePiece(season=season, id=id)
    return GamePiece(season=season, id=id, color=piece.record.color)


@dataclass(eq=False, kw_only=True)
class FieldElement(_FieldPart):
    """A field element drawn with a few plain solids. Read its numbers with :meth:`value`."""

    id: str

    @property
    def record(self) -> ElementRecord:
        return _find(load_season(self.season).field.elements, self.id, f"{self.season} field element")

    def value(self, name: str) -> Sourced:
        """A measured value, such as ``value("passage_height")``, in internal units."""
        found = self.record.values.get(name)
        if found is None:
            raise KeyError(f"{self.id} has no value {name!r}; it has: {', '.join(self.record.values)}")
        return sourced(load_season(self.season), found, name)

    def geometry_inputs(self) -> str:
        return _fingerprint(self.record)

    @property
    def description(self) -> str:
        return self.name or f"{self.season} {self.record.title}"

    def build(self, lod: LOD) -> Body:
        from build123d import Compound

        if not self.record.solids:
            raise MissingDataError("a shape", f"{self.season} {self.id}")
        scale = convert(1.0, self.record.solids_unit)
        solids: list[Any] = []
        for record in self.record.solids:
            shape = _solid(record, scale)
            solids = [s - shape for s in solids] if record.cut else [*solids, shape]
        return solids[0] if len(solids) == 1 else Compound(children=solids)


def field_element(season: int, id: str) -> FieldElement:
    """A field element by the manual's name, such as ``field_element(2026, "TRENCH")``."""
    element = FieldElement(season=season, id=id, color="#9aa4b0")
    if not element.record.solids:
        raise MissingDataError("a shape to draw", f"{season} {id}; use its values, or field_cad()")
    return element


def _solid(record: SolidRecord, scale: float) -> Any:
    from build123d import Box, Cylinder, Polygon, Pos, Rot, extrude

    turn = {"Z": Rot(0, 0, 0), "X": Rot(0, 90, 0), "Y": Rot(90, 0, 0)}[record.along]
    if record.box:
        shape: Any = Box(record.box[0] * scale, record.box[1] * scale, record.box[2] * scale)
    elif record.cylinder:
        shape = turn * Cylinder(record.cylinder[0] / 2 * scale, record.cylinder[1] * scale)
    else:
        assert record.prism
        assert record.length
        outline = Polygon(*((x * scale, y * scale) for x, y in record.prism), align=None)
        shape = turn * extrude(outline, record.length * scale / 2, both=True)
    return Pos(*(v * scale for v in record.at)) * shape


# Official field CAD -----------------------------------------------------------------------------------


class FieldFileError(FileNotFoundError):
    """A field file is missing or is not the one the package describes. The message says what to do."""


def field_folder() -> Path:
    """Where downloaded field files belong. Git ignores it, because the files are not ours to pass on."""
    return asset_dir() / "fields"


def field_cad_file(season: int, folder: Path | None = None) -> Path:
    """The downloaded field STEP file of a season, checked against the package."""
    record = _step_record(season)
    path = (folder or field_folder()) / record.file
    if not path.exists():
        raise FieldFileError(
            f"the {season} field CAD is not at {path}. Download {record.url} and save it there. "
            f"{record.note}".strip()
        )
    if record.sha256 and sha256_of(path) != record.sha256:
        raise FieldFileError(
            f"{path} is not the file that seasons/{season}/field.yaml describes, so its axes may differ. "
            "Check it against the AprilTag positions, then update sha256 there"
        )
    return path


def _step_record(season: int) -> CadRecord:
    found = [c for c in load_season(season).field.cad if c.file and c.axes]
    if not found:
        raise FieldFileError(
            f"seasons/{season}/field.yaml lists no field STEP file; none may be published yet"
        )
    return found[0]


@dataclass(eq=False, kw_only=True)
class FieldCad(_FieldPart):
    """The official field CAD, or the pieces of it with a certain name.

    ``label`` is a name in the file, or part of one when no name matches it exactly.

    Pieces keep their place in the field frame. With ``centred`` they move so that the middle of their
    footprint is at X = 0 and Y = 0, still at their own height. ``only`` takes one of several pieces with the
    same name, counted from 1 in the order of the file.

    A few solids in FIRST's files are damaged. They are repaired, or left out with a Python warning when that
    fails; in the 2026 file this drops eight quick-release pins.
    """

    label: str = ""
    only: int | None = None
    centred: bool = False
    folder: Path | None = field(default=None, metadata={"key": False})  # the file's hash is the key instead

    def geometry_inputs(self) -> str:
        return sha256_of(field_cad_file(self.season, self.folder))

    def representation(self, lod: LOD) -> Representation:
        return Representation.VENDOR_CAD

    @property
    def description(self) -> str:
        return self.name or f"{self.season} field CAD{': ' + self.label if self.label else ''}"

    def build(self, lod: LOD) -> Body:
        from build123d import Compound, Pos

        record = _step_record(self.season)
        assert record.axes
        turn = axes_frame(record.axes).to_location()
        nodes = _pieces(self.season, self.folder, self.label)
        if self.only is not None:
            if not 1 <= self.only <= len(nodes):
                raise FieldFileError(
                    f"{self.label!r} occurs {len(nodes)} times, so only={self.only} is not there"
                )
            nodes = [nodes[self.only - 1]]
        body: Any = Compound(children=_sound([node.moved(turn) for node in nodes], self.description))
        if self.centred:
            box = body.bounding_box()
            body = body.moved(Pos(-(box.min.X + box.max.X) / 2, -(box.min.Y + box.max.Y) / 2, 0))
        return body


def field_cad(
    season: int,
    label: str = "",
    *,
    only: int | None = None,
    centred: bool = False,
    folder: Path | None = None,
) -> FieldCad:
    """Official field CAD from ``vendor_cad/fields``. ``field_cad_labels`` lists the names in the file."""
    field_cad_file(season, folder)  # say what is missing now, not when something draws it
    return FieldCad(season=season, label=label, only=only, centred=centred, folder=folder)


def field_cad_labels(season: int, folder: Path | None = None) -> dict[str, int]:
    """The name of every piece in the field STEP file, and how many times it occurs."""
    names: dict[str, int] = {}
    for label in _labels(_import(field_cad_file(season, folder))):
        names[label] = names.get(label, 0) + 1
    return dict(sorted(names.items()))


def _pieces(season: int, folder: Path | None, label: str) -> list[Any]:
    whole = _import(field_cad_file(season, folder))
    if not label:
        return [whole]
    wanted = label.casefold()
    exact = any(name.casefold() == wanted for name in _labels(whole))
    found: list[Any] = []
    _collect(whole, None, (lambda name: name == wanted) if exact else (lambda name: wanted in name), found)
    if not found:
        raise FieldFileError(
            f"nothing in the {season} field CAD is named {label!r}; see field_cad_labels({season})"
        )
    return found


_IMPORTED: dict[Path, Any] = {}


def _import(path: Path) -> Any:
    if path not in _IMPORTED:
        from build123d import import_step

        _IMPORTED[path] = import_step(path)
    return _IMPORTED[path]


def _sound(nodes: list[Any], what: str) -> list[Any]:
    """The solids of ``nodes``, with damaged ones repaired or left out."""
    solids = [solid for node in nodes for solid in node.solids()]
    repaired = [solid if solid.is_valid else solid.fix() for solid in solids]
    good = [solid for solid in repaired if solid.is_valid]
    if len(good) < len(solids):
        warnings.warn(
            f"{what}: left out {len(solids) - len(good)} damaged solids of {len(solids)}", stacklevel=2
        )
    return good


def _collect(node: Any, above: Any, wanted: Callable[[str], bool], found: list[Any]) -> None:
    """The outermost pieces with a matching name, in the file's coordinates."""
    here = node if above is None else node.moved(above)
    if wanted(node.label.casefold()):
        found.append(here)
        return
    for child in node.children:
        _collect(child, here.location, wanted, found)


def _labels(node: Any) -> Iterator[str]:
    yield node.label
    for child in node.children:
        yield from _labels(child)


# AprilTags --------------------------------------------------------------------------------------------


def apriltag_frames(season: int, path: str | Path | None = None) -> dict[int, Frame]:
    """Where every AprilTag is, by id, in the field frame: origin at the tag's middle, X out of its face.

    Reads a WPILib layout file. Without ``path`` it looks for the season's file in ``vendor_cad/fields``.
    Both of WPILib's formats work. The one used up to 2026 puts the origin at the blue right corner, and is
    converted here.
    """
    layouts = load_season(season).field.apriltags.layouts
    if path is None:
        names = [field_folder() / layout.url.rsplit("/", 1)[-1] for layout in layouts]
        path = next((n for n in names if n.exists()), None)
        if path is None:
            urls = " or ".join(layout.url for layout in layouts)
            where = f"Download {urls} into {field_folder()}" if urls else "None is published yet"
            raise FieldFileError(f"there is no AprilTag layout file for {season}. {where}")
    data = json.loads(Path(path).read_text())
    if "field-tags" in data:  # the format from 2027 on, already in our frame
        return {t["ID"]: _tag_pose(t["pose"]) for t in data["field-tags"]}
    if "tags" not in data or "field" not in data:
        raise ValueError(f"{path} is not a WPILib AprilTag layout file")
    half_length, half_width = data["field"]["length"] * 500, data["field"]["width"] * 500
    corner = Frame.at(half_length, half_width).turned(180)
    return {t["ID"]: corner @ _tag_pose(t["pose"]) for t in data["tags"]}


def _tag_pose(pose: dict[str, Any]) -> Frame:
    q = pose["rotation"]["quaternion"]
    w, x, y, z = (float(q[k]) for k in "WXYZ")
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / norm, x / norm, y / norm, z / norm
    matrix = np.eye(4)
    matrix[:3, :3] = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
    matrix[:3, 3] = [pose["translation"][k] * 1000 for k in "xyz"]
    return Frame(matrix)


def _find(records: list[Any], id: str, what: str) -> Any:
    for record in records:
        if record.id == id:
            return record
    raise KeyError(f"no {what} {id!r}; there are: {', '.join(r.id for r in records) or 'none'}")


def _fingerprint(record: Any) -> str:
    return hashlib.sha256(record.model_dump_json().encode()).hexdigest()[:16]
