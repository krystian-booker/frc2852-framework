"""Shaft collars and spacers, and the shared base for every bought part that rides on a shaft.

Pick a part by its number, or by what it is. Both ways give the same part::

    collar = Collar(component_id="rev.half-hex-shaft-collar", part_number="REV-21-2900-PK4")
    spacer = Spacer(component_id="rev.half-hex-spacer", width=inch(0.25))
    a.on_shaft(collar["bore"], shaft["axis"], at=40)      # near face 40 mm along the shaft

Every part here lies along +Z with its ``bore`` starting at z=0. A hex bore has flats facing +X and -X, the
same as :class:`~frccad.parts.stock.HexShaft`, so the two line up without a ``turn``.
"""

from __future__ import annotations

import math
import re
from collections.abc import Mapping
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any

from frccad.catalog.registry import CatalogError, Component, component
from frccad.core.frames import Frame
from frccad.core.interfaces import Bore, Face, Interface, Profile
from frccad.parts.bought import BoughtPart
from frccad.parts.motors import SPLINE_15T, SPLINE_FALCON, spline_diameter
from frccad.units import inch, to_inch, to_internal
from frccad.values import MissingDataError, Source, Sourced, Status

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound

HALF_HEX = "1/2 in hex"
SIZE_TOLERANCE = 0.02  # mm: 28.575 and 28.58 in two datasheets are the same bearing


# Bores ----------------------------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class BoreSize:
    """A bore or shaft section. ``size`` is across flats for hex and the largest diameter otherwise."""

    profile: Profile
    size: float
    standard: str = ""  # names a spline: "MAXSpline", or a name from frccad.parts.motors
    corner: float | None = None  # diameter over the corners of a rounded hex

    @property
    def envelope(self) -> float:
        """The diameter of the smallest round hole that this section passes through."""
        if self.profile is Profile.HEX:
            return self.size * 2 / math.sqrt(3)
        return self.corner or self.size


_SIZE = re.compile(r"(\d+-\d+/\d+|\d+/\d+|\d*\.?\d+)\s*(mm|in)\b")


def read_bore(text: str) -> BoreSize:  # noqa: PLR0911 - one return per kind of bore
    """Turn a catalog's bore text, such as ``"1/2 in hex"`` or ``"8 mm keyed"``, into a size.

    Raises ``MissingDataError`` when the text does not name one known size ("hub", "plate"), so that a
    check reports it as unresolved.
    """
    main = re.sub(r"\(.*?\)", " ", text.lower())  # what is in brackets says what the bore is used with
    if " or " in main:
        raise MissingDataError(f"one bore size ({text!r} gives more than one; choose one of them)")
    if "maxspline" in main:
        across = component("rev.maxhubs").get("outside_diameter")  # a MAXHub fills a MAXSpline bore
        return BoreSize(Profile.SPLINE, across, "MAXSpline")
    if "hxl" in main:
        tube = component("wcp.hxl-tube")
        return BoreSize(Profile.ROUNDED_HEX, tube.get("across_flats"), corner=tube.get("round_diameter"))
    if "splinexs" in main or "15t" in main:
        return _motor_spline("rev.vortex-shaft-15t", SPLINE_15T)
    if "falcon" in main:
        return _motor_spline("rev.vortex-shaft-falcon", SPLINE_FALCON)
    if "splinexl" in main or "square" in main:
        raise MissingDataError(f"the size of a {text!r} bore")
    sizes = [_length(*found) for found in _SIZE.findall(main)]
    if not sizes and re.search(r"\d", main):
        raise MissingDataError(f"the unit in {text!r} (write it like '1/2 in hex' or '8 mm keyed')")
    if not sizes:
        raise MissingDataError(f"a bore size ({text!r} does not give one)")
    if "rounded hex" in main:
        corners = [_length(*found) for found in _SIZE.findall(text.lower()) if found[1] == "mm"]
        if not corners and abs(sizes[0] - inch(0.5)) < SIZE_TOLERANCE:
            corners = [component("rev.half-inch-rounded-hex-shaft").get("round_diameter")]
        return BoreSize(Profile.ROUNDED_HEX, sizes[0], corner=corners[0] if corners else None)
    if "hex" in main:
        return BoreSize(Profile.HEX, sizes[0])
    return BoreSize(Profile.KEYED if "keyed" in main else Profile.ROUND, sizes[0])


def _motor_spline(shaft: str, name: str) -> BoreSize:
    """A bore that fits one of the splined motor shafts, sized from the shaft's own description."""
    described = component(shaft).text("spline")
    if described is None:
        raise MissingDataError("spline", shaft)
    return BoreSize(Profile.SPLINE, spline_diameter(described), name)


def _length(number: str, unit: str) -> float:
    whole, _, rest = number.rpartition("-")
    top, _, bottom = rest.partition("/")
    value = float(top) / float(bottom) if bottom else float(top)
    return to_internal(value + (float(whole) if whole else 0), unit)


def bore_texts(row_text: str) -> list[str]:
    """The separate choices in a catalog bore: "8 mm SplineXS or 1/2 in hex" is two."""
    return [part.strip() for part in re.split(r"\bor\b", row_text) if part.strip()]


def same_bore(row_text: str | None, wanted: str) -> bool:
    """Whether a catalog row's bore is the one asked for, however each of them is written."""
    if row_text is None:
        return False
    if row_text == wanted:
        return True
    try:
        want = read_bore(wanted)
    except MissingDataError:
        return False
    for text in bore_texts(row_text):
        try:
            have = read_bore(text)
        except MissingDataError:
            continue
        if (have.profile, have.standard) == (want.profile, want.standard) and abs(
            have.size - want.size
        ) <= SIZE_TOLERANCE:
            return True
    return False


# The base -------------------------------------------------------------------------------------------------


def row_number(owner: Component, row: Mapping[str, Any], name: str) -> Sourced:
    """A number from one option row, such as ``flange_od_mm``, or from the component if the row has none.

    The unit is the end of the key: ``_mm``, ``_in``, ``_g`` or ``_lb``.
    """
    for unit in ("mm", "in", "g", "lb"):
        value = row.get(f"{name}_{unit}")
        if value is not None and not isinstance(value, (list, dict)):
            status = row.get(f"{name}_status") or row.get("status") or Status.PROVISIONAL
            cited = owner.record.sources.get(row.get(f"{name}_source") or row.get("source") or "")
            source = Source(cited.url, cited.kind, cited.retrieved.isoformat()) if cited else None
            return Sourced(to_internal(value, unit), Status(status), source, str(row.get("note", "")))
    return owner.value(name)


@dataclass(eq=False, kw_only=True)
class CatalogRow(BoughtPart):
    """One row of a catalog component's options, chosen by part number or by what it is.

    Subclasses say which rows count with :meth:`_matches`. After construction every identifying field is
    filled in from the row, so two ways of naming the same part give equal keys.

    A component with several rows can have a part number for the whole family. It does not say which row, so
    it never becomes the part number of one.
    """

    def __post_init__(self) -> None:
        rows = [r for r in self.component.record.options or [{}] if self._matches(r)]
        if self.part_number is not None and self.component.record.options:
            rows = [r for r in rows if r.get("part_number") == self.part_number]
        if len(rows) > 1:
            rows = self._narrow(rows)
        if len(rows) != 1:
            raise CatalogError(self._not_one(rows))
        self._row: dict[str, Any] = dict(rows[0])
        self.part_number = self._row.get("part_number") or self._only_number
        self._fill()

    @property
    def _only_number(self) -> str | None:
        """The component's own part number, when it is sold in one version only."""
        return None if self.component.record.options else self.component.record.part_number

    @property
    def order_number(self) -> str | None:
        return self.part_number or self._only_number

    def _matches(self, row: Mapping[str, Any]) -> bool:
        raise NotImplementedError

    def _narrow(self, rows: list[dict[str, Any]]) -> list[dict[str, Any]]:
        """Called when several rows match, to drop those that match less exactly."""
        return rows

    def _fill(self) -> None:
        """Copy the row's identity into the fields."""

    def _choices(self, row: Mapping[str, Any]) -> dict[str, Any]:
        """What to write in this class's own fields to get a row. A list means any of its values."""
        return {}

    def _not_one(self, found: list[dict[str, Any]]) -> str:
        asked = ", ".join(
            f"{k}={v!r}" for k, v in self.parameters().items() if v is not None and k != "component_id"
        )
        if not found:
            some = "; ".join(_label(r) for r in self.component.record.options[:40]) or self.component.name
            return f"{self.component_id} has no row with {asked}. It lists: {some}"
        fields = [self._choices(r) for r in found]
        apart = [k for k in fields[0] if any(f[k] != fields[0][k] for f in fields)]
        how = " or ".join(apart) or "part_number"
        some = "; ".join(
            f"{_label(r)} ({', '.join(_wanted(k, f[k]) for k in apart)})" if apart else _label(r)
            for f, r in zip(fields[:12], found, strict=False)
        )
        match = f"match {asked}" if asked else "to choose from"
        return f"{self.component_id}: {len(found)} rows {match}. Add {how}: {some}"

    @property
    def option(self) -> dict[str, Any]:
        return self._row

    @property
    def row_status(self) -> Status:
        """How far the catalog trusts this row. ``provisional`` means: check with the supplier first."""
        return Status(self._row.get("status", Status.PROVISIONAL))

    def number(self, name: str) -> Sourced:
        """A number from this part's row, or from its component. Unknown stays unknown."""
        return row_number(self.component, self._row, name)

    def dim(self, name: str) -> float:
        return self.number(name).require(name, self.label)

    def mass(self) -> Sourced:
        return self.number("mass")

    @property
    def label(self) -> str:
        """What to call this part in a message: its number, or its family and row."""
        return self.part_number or f"{self.component_id} {_label(self._row)}"


def _wanted(name: str, value: Any) -> str:
    """``belt_width=9 or 15``, to show a user what to write."""
    values = value if isinstance(value, list) else [value]
    return f"{name}={' or '.join(repr(v) for v in values) or 'not stated'}"


def _label(row: Mapping[str, Any]) -> str:
    out = [str(row["part_number"])] if row.get("part_number") else []
    if row.get("teeth") is not None:
        out.append(f"{row['teeth']}T")
    out += [str(row[k]) for k in ("bore", "style", "material") if row.get(k)]
    if row.get("width_in") is not None:
        out.append(f"{row['width_in']} in wide")
    return " ".join(out)


# Shapes ---------------------------------------------------------------------------------------------------


def disc(diameter: float, z0: float, z1: float) -> Any:
    """A solid cylinder on the Z axis from ``z0`` to ``z1``."""
    from build123d import Cylinder, Pos

    return Pos(0, 0, (z0 + z1) / 2) * Cylinder(diameter / 2, z1 - z0)


def bored(body: Any, bore: BoreSize, length: float) -> Any:
    """``body`` with a bore cut along Z. Splines and keyways are cut as plain round holes."""
    from build123d import Pos, RegularPolygon, extrude

    if bore.profile in (Profile.HEX, Profile.ROUNDED_HEX):
        section = RegularPolygon(bore.size / 2, 6, major_radius=False, rotation=30)
        cutter: Any = Pos(0, 0, -1) * extrude(section, length + 2)
        if bore.corner:
            cutter &= disc(bore.corner, -2, length + 2)
        return body - cutter
    return body - disc(bore.size, -1, length + 1)


def bore_interface(bore: BoreSize, length: float, *, drives: bool, name: str = "bore") -> Interface:
    return Interface(name, Frame.identity(), Bore(bore.profile, bore.size, length, drives, bore.standard))


def ring_faces(diameter: float, length: float) -> dict[str, Interface]:
    """``start`` and ``end``: the flat faces at z=0 and z=length."""
    face = Face(diameter, diameter)
    return {
        "start": Interface("start", Frame.looking((0, 0, 0), "-Z"), face),
        "end": Interface("end", Frame.looking((0, 0, length), "+Z"), face),
    }


# Collars and spacers --------------------------------------------------------------------------------------


class _Ring(CatalogRow):
    """A plain ring: an outside diameter, a width and a bore."""

    drives = False

    @property
    def bore_size(self) -> BoreSize:
        text = self._row.get("bore") or self.component.text("bore") or self.component.name
        return read_bore(str(text))

    @property
    def outside_diameter(self) -> float:
        return self.dim("outer_diameter")

    @property
    def length(self) -> float:
        """How much shaft it takes up."""
        return self.dim("width")

    def interfaces(self) -> Mapping[str, Interface]:
        return {
            "bore": bore_interface(self.bore_size, self.length, drives=False),
            **ring_faces(self.outside_diameter, self.length),
        }

    def model(self) -> Body:
        return bored(disc(self.outside_diameter, 0, self.length), self.bore_size, self.length)


@dataclass(eq=False, kw_only=True)
class Collar(_Ring):
    """A clamping shaft collar. It grips the shaft, so parts cannot slide past it.

    The clamp screw and split are not modelled. No supplier publishes how much force a collar holds.
    """

    def _matches(self, row: Mapping[str, Any]) -> bool:
        return True

    @property
    def description(self) -> str:
        return self.name or f"{self.component.name}, {self._row.get('style', '')}".rstrip(", ")

    @property
    def split(self) -> bool:
        """True when it can be fitted without sliding it over the end of the shaft."""
        return str(self._row.get("style", "")).startswith("2 piece")


@dataclass(eq=False, kw_only=True)
class Spacer(_Ring):
    """A loose spacer. Choose it by ``part_number`` or by ``width`` in mm."""

    width: float | None = None

    def _matches(self, row: Mapping[str, Any]) -> bool:
        if self.width is None:
            return True
        width = row_number(self.component, row, "width").value
        return width is not None and abs(width - self.width) <= SIZE_TOLERANCE

    def _choices(self, row: Mapping[str, Any]) -> dict[str, Any]:
        return {"width": row_number(self.component, row, "width").value}

    def _fill(self) -> None:
        self.width = self.dim("width")

    @property
    def description(self) -> str:
        return self.name or f"{self.component.name}, {to_inch(self.length):g} in"


# Toothed wheels -------------------------------------------------------------------------------------------


@dataclass(eq=False, kw_only=True)
class ToothedWheel(CatalogRow):
    """What pulleys, sprockets and gears share. Choose one by ``part_number``, or by ``teeth`` and ``bore``.

    Nothing is chosen silently: when several sizes match, the error lists them.
    """

    teeth: int | None = None
    bore: str | None = None
    material: str | None = None

    def _matches(self, row: Mapping[str, Any]) -> bool:
        if self.teeth is not None and row.get("teeth") != self.teeth:
            return False
        if self.material is not None and row.get("material") != self.material:
            return False
        return self.bore is None or same_bore(row.get("bore"), self.bore)

    def _choices(self, row: Mapping[str, Any]) -> dict[str, Any]:
        return {k: row.get(k) for k in ("teeth", "bore", "material")}

    def _not_one(self, found: list[dict[str, Any]]) -> str:
        if (
            not found
            and self.bore is not None
            and not any(r.get("bore") == self.bore for r in self.component.record.options)
        ):
            try:
                read_bore(self.bore)
            except MissingDataError as problem:
                return f"{super()._not_one(found)}. Also, {problem}"
        return super()._not_one(found)

    def _narrow(self, rows: list[dict[str, Any]]) -> list[dict[str, Any]]:
        exact = [r for r in rows if r.get("bore") == self.bore]  # so "1/2 in hex" is not "1/2 in hex MotionX"
        return exact or rows

    def _fill(self) -> None:
        self.teeth = int(self._row["teeth"])
        self.material = self._row.get("material")
        sold = self._row.get("bore")
        if sold is not None and " or " in re.sub(r"\(.*?\)", "", sold):
            if self.bore is None:
                raise CatalogError(f"{self.label}: give bore, one of {', '.join(bore_texts(sold))}")
        else:
            self.bore = sold

    @property
    def count(self) -> int:
        """The number of teeth. Always known once the part exists."""
        assert self.teeth is not None  # set by _fill
        return self.teeth

    @property
    def _unnumbered(self) -> str:
        """The material, for the name of a part that can only be ordered by its description."""
        return f", {self.material}" if self.part_number is None and self.material else ""

    @property
    def bore_size(self) -> BoreSize:
        return read_bore(self.bore or "unknown")

    @property
    def grips(self) -> bool:
        """Whether the bore turns with its shaft. Plain round bores do not, unless pressed on."""
        return self.bore_size.profile is not Profile.ROUND or "press" in (self.bore or "")

    @property
    def pitch_diameter(self) -> float:
        raise NotImplementedError

    @property
    def outside_diameter(self) -> float:
        """Diameter over the teeth."""
        raise NotImplementedError

    @property
    def clearance_diameter(self) -> float:
        """The circle to keep clear of everything else, with the belt, chain or gear mesh in place."""
        raise NotImplementedError

    def _centered(self) -> bool:
        """Whether the catalog confirms that the teeth are midway along the part."""
        return self.component.text("tooth_position") == "centered"

    def _hub_diameter(self) -> tuple[float, bool]:
        """(diameter, whether it is a guess) of the part that sticks out past the teeth."""
        known = self.number("hub_diameter").value
        return (known, False) if known is not None else (self.bore_size.envelope + 4.4, True)


HUB_GUESS = "hub diameter: taken as the bore plus 4.4 mm, as on REV's 1/2 in hex sprockets and gears"
CENTER_GUESS = "position of the teeth along the part: taken as the middle"
