"""Bought wheels and flywheels: compliant, grip, traction, omni, Colson, flap, cone, solid and metal.

Name one exactly, or search for one. Both give the same part::

    wheel = Wheel(component_id="rev.compliant-wheels", part_number="REV-21-2029-PK4")
    wheel = find_wheels(kind="compliant", diameter=inch(2), bore="1/2 in hex", durometer="30A")[0]
    a.on_shaft(a.add(wheel, "wheel")["bore"], a.nodes["shaft"]["axis"], at=80)   # near face 80 mm along

A wheel lies along +Z with its ``bore`` starting at z=0. ``mount`` is its bolt circle, when one is published.
Its angle against the bore is not published, so do not rely on it.

Shapes are plain discs with the right bore, outside size and width. Spokes, tread, rollers and flaps are not
modelled: a flap wheel is the space its flaps sweep. A MAXSpline bore is cut as a round hole at the bottom of
the spline. REV's bigger wheels need a :class:`WheelHub` to sit on 1/2 in hex shaft.

Nobody publishes how hard a compliant wheel must be pressed, and only one family has a speed limit. Those
values stay unknown here: see :meth:`Wheel.stiffness` and :meth:`Wheel.max_speed`.
"""

from __future__ import annotations

import re
from collections.abc import Iterator, Mapping
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any

from frccad.catalog.assets import LocalCad, local_cad
from frccad.catalog.registry import CatalogError, Component, component
from frccad.catalog.schema import InterfaceRecord, ValueRecord
from frccad.core.frames import Frame
from frccad.core.interfaces import Hole, HolePattern, Interface, Profile, Shaft
from frccad.parts.bought import BoughtPart
from frccad.parts.collars import (
    BoreSize,
    bore_interface,
    bore_texts,
    bored,
    disc,
    read_bore,
    ring_faces,
    same_bore,
)
from frccad.units import inch, to_inch
from frccad.values import MissingDataError, Sourced, Status

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound

KINDS = {
    "rev.compliant-wheels": "compliant", "wcp.flex-wheels": "compliant", "ttb.squish-wheels": "compliant",
    "rev.grip-wheels": "grip", "rev.traction-wheels": "traction", "rev.omni-wheels": "omni",
    "rev.flap-wheels": "flap", "rev.cone-wheels": "cone", "ttb.solid-urethane-wheels": "solid",
    "wcp.colson-wheels": "colson", "sds.wheel-colson-4x1-5": "colson",
    "sds.wheel-billet-4x1-5": "aluminium", "wcp.aluminium-wheels": "aluminium",
    "sds.4in-brass-flywheel": "flywheel", "wcp.stainless-flywheel": "flywheel",
}  # fmt: skip
COLORS = {"compliant": "#3c7a52", "aluminium": "#9aa0a6", "omni": "#5b6470", "cone": "#3c7a52"}
METALS = {"brass": "#cca64d", "stainless": "#a9adb2"}
RUBBER = "#33363b"
SAME_SIZE = 0.05  # mm


def option_value(owner: Component, row: Mapping[str, Any], name: str) -> Sourced:
    """A number from one option row written as ``{value, unit, status, source}``. Unknown if it is absent."""
    entry = row.get(name)
    if not isinstance(entry, dict):
        return Sourced.unknown(f"{name} is not in the catalog row")
    return owner.record.sourced(ValueRecord.model_validate(entry))


@dataclass(eq=False, kw_only=True)
class Wheel(BoughtPart):
    """One wheel. Give ``part_number``, or ``size`` for suppliers that list sizes without numbers.

    ``durometer`` chooses the hardness where one listing covers several. ``bore`` chooses between two bores in
    one listing, or names the shaft that a stretchy bore is pulled onto. ``width`` is only for wheels whose
    width the catalog lacks or lists as a choice: measure the wheel and pass it.
    """

    size: str | None = None
    durometer: str | None = None
    bore: str | None = None
    width: float | None = None

    def __post_init__(self) -> None:
        if self.component_id not in KINDS:
            raise CatalogError(f"{self.component_id} is not a wheel; choose from {', '.join(KINDS)}")
        rows = self.component.record.options
        named = (self.part_number, self.size) != (None, None)
        if not rows and named:
            raise CatalogError(f"{self.component_id} is a single product: leave out part_number and size")
        found = [
            r
            for r in rows
            if self.part_number in (None, r.get("part_number")) and self.size in (None, r.get("name"))
        ]
        if rows and (len(found) != 1 or not named):
            lines = "; ".join(str(r.get("part_number") or r.get("name")) for r in (found if named else rows))
            raise CatalogError(
                f"{self.component_id}: choose one part_number or size: {lines or 'none match'}"
            )
        self._row: dict[str, Any] = dict(found[0]) if rows else {}
        self.part_number, self.size = self._row.get("part_number"), self._row.get("name")
        self.durometer = self._hardness()
        self._check_width()
        self.color = self.color or self._default_color()

    # Choices --------------------------------------------------------------------------------------------

    def _hardness(self) -> str | None:
        entry = self._row.get("durometer")
        listed = entry.get("value") if isinstance(entry, dict) else self.component.text("durometer")
        if listed is not None:
            if self.durometer not in (None, listed):
                raise CatalogError(f"{self.label} is {listed}, not {self.durometer}")
            return str(listed)
        choices = _durometers(self.component)
        if choices and self.durometer not in choices:
            raise CatalogError(f"{self.label} is sold in {', '.join(choices)}: give durometer=")
        return self.durometer

    def _check_width(self) -> None:
        listed = self._number("width").value
        record = self.component.record.values.get("tread_widths")
        if listed is not None:
            if self.width is not None and abs(self.width - listed) > SAME_SIZE:
                raise CatalogError(
                    f"{self.label} is {to_inch(listed):g} in wide, not {to_inch(self.width):g}"
                )
            self.width = listed
        elif record is not None and record.value is not None and self.width is not None:
            choices = self.component.table("tread_widths")
            if not any(abs(self.width - w) <= SAME_SIZE for w in choices):
                sizes = ", ".join(f"{to_inch(w):g}" for w in choices)
                raise CatalogError(f"{self.label} comes {sizes} in wide, not {to_inch(self.width):g}")

    def _default_color(self) -> str:
        material = (self.component.text("material") or "").lower()
        metal = next((c for word, c in METALS.items() if word in material), None)
        return (metal if self.kind == "flywheel" else None) or COLORS.get(self.kind, RUBBER)

    # Numbers --------------------------------------------------------------------------------------------

    @property
    def option(self) -> dict[str, Any]:
        return self._row

    @property
    def kind(self) -> str:
        """``compliant``, ``grip``, ``traction``, ``omni``, ``colson``, ``flywheel`` and so on."""
        return KINDS[self.component_id]

    @property
    def label(self) -> str:
        return self.part_number or " ".join(filter(None, (self.component_id, self.size)))

    def _number(self, name: str) -> Sourced:
        """From this wheel's row, or from its family when the family is a single product."""
        found = option_value(self.component, self._row, name)
        return found if found.known or self._row else self.component.value(name)

    @property
    def diameter(self) -> float:
        """Outside diameter, unloaded; the bigger end of a cone."""
        return max(self._diameters())

    def _diameters(self) -> tuple[float, float]:
        """Diameter at z=0 and at the far face. They differ only for a cone."""
        entry = self._row.get("diameter_range")
        if isinstance(entry, dict):
            low, high = entry["value"]
            unit = ValueRecord.model_validate({**entry, "value": 1.0})
            scale = self.component.record.sourced(unit).require("diameter_range")
            return high * scale, low * scale
        for name in ("outside_diameter", "diameter"):
            found = self._number(name)
            if found.value is not None:
                return found.value, found.value
        raise MissingDataError("outside_diameter", self.label)

    @property
    def length(self) -> float:
        """How much shaft it takes up."""
        if self.width is None:
            choices = (
                "choose a tread width" if "tread_widths" in self.component.record.values else "measure it"
            )
            raise MissingDataError(f"width ({choices} and pass width=)", self.label)
        return self.width

    @property
    def bore_size(self) -> BoreSize:
        """The bore as installed. A stretchy bore has the size of the shaft it is pulled onto."""
        entry = self._row.get("bore")
        flats = self._number("bore_across_flats").value
        if isinstance(entry, dict):
            return BoreSize(Profile.ROUND, option_value(self.component, self._row, "bore").require("bore"))
        if flats is not None:
            return self._stretched_over(BoreSize(Profile.HEX, flats))
        texts = [i.hole for i in self.component.record.interfaces if i.kind == "bore" and i.hole]
        text = str(entry or (texts[0] if texts else ""))
        if not text:
            raise MissingDataError("bore", self.label)
        if self.bore is not None:
            match = [t for t in bore_texts(text) if same_bore(_installed(t), self.bore)]
            if not match:
                raise CatalogError(f"{self.label} has a bore of {text!r}, not {self.bore!r}")
            return read_bore(_installed(match[0]))
        return read_bore(_installed(text))

    def _stretched_over(self, free: BoreSize) -> BoreSize:
        if self.bore is None:
            return free
        shaft = read_bore(self.bore)
        soft = self.kind == "compliant" and shaft.profile is free.profile
        if abs(shaft.size - free.size) > inch(0.01) and not (
            soft and free.size < shaft.size < 1.4 * free.size
        ):
            raise CatalogError(f"{self.label} has a {to_inch(free.size):g} in hex bore, not {self.bore!r}")
        return shaft if shaft.size > free.size else free

    def mass(self) -> Sourced:
        return self._number("mass")

    def inertia(self) -> Sourced:
        """About the axis, in kg-m^2. The maker's figure, or an estimate from mass and size.

        The estimate spreads the mass evenly from bore to outside. A wheel with a hollow core and a heavy
        tread really has more, but never as much as mass x radius^2.
        """
        published = self._number("moment_of_inertia")
        if published.known:
            return published
        if not self.mass().known:
            return Sourced.unknown(f"no inertia or mass is published for {self.label}")
        try:
            hole = self.bore_size.size
        except MissingDataError:
            hole = 0.0
        return _spread(self.mass(), self._diameters(), hole)

    def max_speed(self) -> Sourced:
        """The maker's speed limit in rpm. Unknown for almost every FRC wheel."""
        record = self.component.record.values.get("max_speed")
        if record is None or record.value is None:
            return Sourced.unknown(f"no speed limit is published for {self.label}")
        if isinstance(record.value, list):
            # "Rated up to 10,000 to 12,000 rpm": the lower number is the one to trust.
            lowest = record.model_copy(update={"value": float(min(record.value))})
            return self.component.record.sourced(lowest)
        return self.component.value("max_speed")

    def stiffness(self) -> Sourced:
        """Force for each mm of squeeze. No supplier publishes it: press the wheel on a scale and measure."""
        return Sourced.unknown(f"no supplier publishes the stiffness of {self.label}; measure it")

    # Part -----------------------------------------------------------------------------------------------

    @property
    def description(self) -> str:
        chosen = self._row.get("name") or ""
        hardness = self.durometer if self.durometer and self.durometer not in chosen else ""
        return self.name or ", ".join(filter(None, (self.component.name, chosen, hardness)))

    def guesses(self) -> list[str]:
        out = []
        if not self._number("width").known:
            out.append("width: given by the design, not in the catalog")
        try:
            _ = self.bore_size
        except MissingDataError as missing:
            out.append(f"bore: {missing.what} is not in the catalog, so the wheel is drawn without one")
        return out

    def interfaces(self) -> Mapping[str, Interface]:
        out = dict(ring_faces(self.diameter, self.length))
        try:
            size = self.bore_size
        except MissingDataError:
            return out
        out["bore"] = bore_interface(size, self.length, drives=size.profile is not Profile.ROUND)
        pattern = self._bolt_circle()
        if pattern is not None:
            out["mount"] = Interface("mount", Frame.at(z=self.length), pattern)
        return out

    def _bolt_circle(self) -> HolePattern | None:
        for record in self.component.record.interfaces:
            if record.kind == "bolt_circle" and self._is_for_this_size(record):
                numbers = {k: self.component.record.sourced(v).value for k, v in record.values.items()}
                circle, hole = numbers.get("diameter"), numbers.get("hole_diameter")
                if record.count and circle and hole:
                    return HolePattern.circle(record.count, circle, Hole(hole))
        return None

    def _is_for_this_size(self, record: InterfaceRecord) -> bool:
        """Bolt circles are listed by wheel size, as in "3 in wheel web holes"."""
        named = re.search(r"(\d+(?:\.\d+)?) in\b", record.name)
        return named is None or abs(inch(float(named[1])) - self.diameter) < 1

    def _vendor(self) -> LocalCad | None:
        """A family's CAD file shows one size only, so it is used only when it is named for this part."""
        return local_cad(f"{self.component_id}/{self.part_number}" if self._row else self.component_id)

    def model(self) -> Body:
        from build123d import Cone, Pos

        near, far = self._diameters()
        body: Any = disc(near, 0, self.length)
        if near != far:
            body = Pos(0, 0, self.length / 2) * Cone(near / 2, far / 2, self.length)
        table = self.interfaces()
        if "bore" in table:
            body = bored(body, self.bore_size, self.length)
        if "mount" in table:
            pattern = table["mount"].spec
            assert isinstance(pattern, HolePattern)
            body -= [
                Pos(x, y, 0) * disc(pattern.hole.diameter, -1, self.length + 1) for x, y in pattern.points
            ]
        return body


@dataclass(eq=False, kw_only=True)
class WheelHub(BoughtPart):
    """Puts a MAXSpline wheel on 1/2 in hex shaft. ``WheelHub.sizes()`` lists the part numbers.

    A MAXHub is a thin disc, so use one in each side of a wheel. A hub adapter fills the wheel's whole width.
    ``spline`` goes into the wheel's ``bore`` and ``bore`` goes on the shaft. Both start at z=0. The ring of
    six #10 holes in a MAXHub is not modelled.
    """

    component_id: str = ""

    def __post_init__(self) -> None:
        rows = {r["part_number"]: (id, r) for id, r in _hub_rows()}
        if self.part_number not in rows:
            raise CatalogError(f"no 1/2 in hex hub {self.part_number!r}; choose from {', '.join(rows)}")
        self.component_id, self._row = rows[self.part_number]
        metal = self._row.get("material") == "aluminium"
        self.color = self.color or (COLORS["aluminium"] if metal else RUBBER)

    @staticmethod
    def sizes() -> dict[str, float]:
        """Width in mm of every hub, by part number."""
        return {r["part_number"]: WheelHub(part_number=r["part_number"]).length for _, r in _hub_rows()}

    @property
    def option(self) -> dict[str, Any]:
        return self._row

    @property
    def description(self) -> str:
        return self.name or str(self._row["name"])

    @property
    def length(self) -> float:
        """How much shaft it takes up."""
        own = option_value(self.component, self._row, "width")
        return (own if own.known else self.component.value("width")).require("width", self.part_number or "")

    def mass(self) -> Sourced:
        return option_value(self.component, self._row, "mass")

    def inertia(self) -> Sourced:
        """About the axis, in kg-m^2, with the mass spread evenly from bore to spline."""
        if not self.mass().known:
            return self.mass()
        across = read_bore("MAXSpline").size
        return _spread(self.mass(), (across, across), read_bore("1/2 in hex").size)

    def interfaces(self) -> Mapping[str, Interface]:
        outside = read_bore("MAXSpline")
        spline = Shaft(outside.profile, outside.size, self.length, outside.standard)
        return {
            "bore": bore_interface(read_bore("1/2 in hex"), self.length, drives=True),
            "spline": Interface("spline", Frame.identity(), spline),
            **ring_faces(outside.size, self.length),
        }

    def _vendor(self) -> LocalCad | None:
        return local_cad(f"{self.component_id}/{self.part_number}")

    def model(self) -> Body:
        body = disc(read_bore("MAXSpline").size, 0, self.length)
        return bored(body, read_bore("1/2 in hex"), self.length)


def _hub_rows() -> list[tuple[str, dict[str, Any]]]:
    """The hubs that go from MAXSpline to 1/2 in hex. The families also hold other bores and styles."""
    families = ("rev.maxhubs", "rev.hub-adapters")
    return [(id, r) for id in families for r in component(id).record.options if "1/2in Hex" in r["name"]]


def _spread(mass: Sourced, diameters: tuple[float, float], hole: float) -> Sourced:
    """Inertia of a mass spread evenly from a hole to the outside. Two diameters make it a cone."""
    a, b = (d / 2000 for d in diameters)
    # For a cone: integral of r^4 over integral of r^2 along its length, less the bore.
    fourth = (a**5 - b**5) / (5 * (a - b)) if a != b else a**4
    second = (a * a + a * b + b * b) / 3
    h = hole / 2000
    value = mass.require("mass") * (fourth - h**4) / (second - h**2) / 2
    status = max(Status.ESTIMATED, mass.status, key=lambda s: s.rank)
    return Sourced(value, status, mass.source, "mass spread evenly from bore to outside diameter")


def _installed(text: str) -> str:
    """The shaft a bore ends up on: "9 mm hex, stretches onto 1/2 in hex" is a 1/2 in hex bore."""
    return text.rpartition("stretches onto")[2].strip()


def _durometers(owner: Component) -> list[str]:
    record = owner.record.values.get("durometers")
    if record is None or not isinstance(record.value, list):
        return []
    return [str(v) for v in record.value]


def find_wheels(
    *,
    kind: str | None = None,
    diameter: float | None = None,
    bore: str | None = None,
    durometer: str | None = None,
) -> list[Wheel]:
    """Every catalog wheel that fits what you ask for, best-known data first.

    ``bore`` is written as in the catalog, such as ``"1/2 in hex"`` or ``"MAXSpline"``. Wheels whose diameter
    or bore is not published are left out when you ask for one.
    """
    if kind is not None and kind not in KINDS.values():
        raise ValueError(f"no kind {kind!r}; choose from {', '.join(sorted(set(KINDS.values())))}")
    want = read_bore(bore) if bore else None
    out = []
    for id, its_kind in KINDS.items():
        for wheel in _all_of(id, bore) if kind in (None, its_kind) else ():
            try:
                fits = (
                    durometer in (None, wheel.durometer)
                    and (diameter is None or abs(wheel.diameter - diameter) <= SAME_SIZE)
                    and (want is None or _fits(wheel.bore_size, want))
                )
            except (MissingDataError, CatalogError):
                continue  # what was asked about is not published for this wheel
            if fits:
                out.append(wheel)
    return sorted(out, key=lambda w: (len(w.guesses()), w.mass().status.rank))


def _fits(have: BoreSize, want: BoreSize) -> bool:
    same = (have.profile, have.standard) == (want.profile, want.standard)
    return same and -SAME_SIZE <= have.size - want.size <= inch(0.01)


def _all_of(id: str, bore: str | None) -> Iterator[Wheel]:
    """Every row in every hardness. ``bore`` settles listings that cover two bores, or that stretch."""
    owner = component(id)
    for row in owner.record.options or [{}]:
        number, size = row.get("part_number"), row.get("name")
        for hardness in ([None] if "durometer" in row else _durometers(owner)) or [None]:
            wheel = Wheel(component_id=id, part_number=number, size=size, durometer=hardness)
            free = option_value(owner, row, "bore_across_flats").value
            two_bores = " or " in str(row.get("bore"))
            if bore and (two_bores or free is not None):
                wheel = Wheel(component_id=id, part_number=number, size=size, durometer=hardness, bore=bore)
            yield wheel
