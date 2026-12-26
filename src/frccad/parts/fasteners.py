"""Screws, nuts, washers, rivets, rivet nuts, tee nuts, heat-set inserts and retaining rings.

Every size comes from the catalog, and only lengths a maker lists can be created. Threads are plain
cylinders at the major diameter, so a screw in a tapped hole overlaps it on purpose: join them with
``contact="thread"``. ``frccad.generators.fastening.fasten`` does all of this for you.

    from frccad.parts.fasteners import Screw, Nut
    from frccad.units import inch

    screw = Screw(thread="10-32", length=inch(0.75), head="button")
    nut = Nut(thread="10-32")
    screw.head_diameter, nut.height  # mm, from the catalog

Coordinates. Anything pushed into a hole (a screw, rivet, rivet nut, tee nut or insert) has its ``mount`` face
at the origin with +Z along the shank, so ``assembly.mount(screw["mount"], plate["top"])`` puts the head on
the plate and the shank in it. Nuts and washers rest on ``mount`` at z=0 and extend to +Z.
"""

from __future__ import annotations

import math
import re
from collections.abc import Iterable, Mapping
from dataclasses import dataclass, field
from fractions import Fraction
from functools import cache
from typing import TYPE_CHECKING, Any, ClassVar, Literal

from frccad.catalog.materials import density
from frccad.catalog.registry import Component, catalog, component
from frccad.core.frames import Frame
from frccad.core.interfaces import Bore, Face, Hole, HolePattern, Interface, Profile, Shaft
from frccad.core.part import MassProperties
from frccad.parts.bought import BoughtPart
from frccad.parts.stock import Groove
from frccad.units import MM_PER_INCH, inch, to_inch, to_internal
from frccad.values import MissingDataError, Sourced, Status

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound

THREAD_TABLES = ("generic.thread-and-hole-table-inch", "generic.thread-and-hole-table-metric")
STEEL = "alloy steel"  # material name whose density gives screw masses
LENGTH_TOLERANCE = 0.02  # mm between a requested length and a listed one
_SUFFIX_UNITS = {
    "_in": "in", "_mm": "mm", "_lb": "lbf", "_inlb": "lbf*in", "_nm": "N*m", "_in2": "in2", "_mm2": "mm2",
    "_g": "g",
}  # fmt: skip

Fit = Literal["close", "free", "tapped"]


# Reading option rows -----------------------------------------------------------------------------------


def row_value(row: Mapping[str, Any], owner: str, *names: str) -> float:
    """The first of ``names`` present in a catalog option row, in internal units.

    Rows store the unit in the key (``head_dia_max_in``, ``head_dia_mm``) or in a nested record
    (``length: {value: 2, unit: in}``). Raises ``MissingDataError`` when no name is there.
    """
    for name in names:
        nested = row.get(name)
        if isinstance(nested, dict) and isinstance(nested.get("value"), (int, float)):
            return to_internal(nested["value"], nested.get("unit", ""))
        for suffix, unit in _SUFFIX_UNITS.items():
            value = row.get(name + suffix)
            if isinstance(value, (int, float)):
                return to_internal(value, unit)
        kilonewtons = row.get(name + "_kn")
        if isinstance(kilonewtons, (int, float)):
            return kilonewtons * 1000.0
    raise MissingDataError(" or ".join(names), owner)


def _row_lengths(row: Mapping[str, Any], name: str) -> tuple[float, ...]:
    for suffix, unit in (("_in", "in"), ("_mm", "mm")):
        if row.get(name + suffix):
            return tuple(to_internal(v, unit) for v in row[name + suffix])
    return ()


def _row_for(owner: Component, thread_name: str) -> dict[str, Any]:
    """The option row for a thread. Some tables list only the diameter, such as "1/4" or 10."""
    diameter = thread_name.partition("-")[0]
    for wanted in (thread_name, diameter):
        for row in owner.record.options:
            if str(row.get("size", row.get("thread", ""))) == wanted:
                return row
    raise MissingDataError(f"size {thread_name}", owner.id)


# Threads -----------------------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class Thread:
    """One screw thread. Lengths in mm, stress area in mm^2."""

    name: str
    major: float
    pitch: float
    pitch_diameter: float
    stress_area: float
    tap_drill: float | None = None
    close: float | None = None  # drilled clearance hole; #9 for 10-32
    free: float | None = None

    @property
    def is_metric(self) -> bool:
        return self.name.startswith("M")

    def hole(self, fit: Fit = "close", depth: float | None = None) -> Hole:
        """The hole to drill for this screw."""
        size = {"close": self.close, "free": self.free, "tapped": self.tap_drill}[fit]
        if size is None:
            raise MissingDataError(f"{fit} hole size", f"thread {self.name}")
        if fit == "tapped":
            return Hole(size, depth, thread=self.name)
        return Hole(size, depth, for_fastener=self.name)


def _clean(name: str) -> str:
    """``"#10-32"``, ``"10-32 UNF"`` and ``"M5x0.8"`` all have one short form."""
    text = name.strip().removeprefix("#").split()[0] if name.strip() else ""
    return text.split("x")[0] if text.startswith("M") else text


@cache
def thread(name: str) -> Thread:
    """Look up a thread: ``thread("10-32")``, ``thread("1/4-20")`` or ``thread("M5")``."""
    short = _clean(name)
    for table in THREAD_TABLES:
        for row in component(table).record.options:
            if row["thread"] == short:
                return _thread_from_row(row, table, name)
    return _thread_from_name(short, name)


def _thread_from_row(row: Mapping[str, Any], table: str, asked: str) -> Thread:
    pitch = MM_PER_INCH / row["threads_per_in"] if "threads_per_in" in row else row_value(row, table, "pitch")
    extra = re.search(r"x\s*([\d.]+)", asked) if asked.strip().startswith("M") else None
    if extra and abs(float(extra[1]) - pitch) > 1e-6:
        raise MissingDataError(f"thread {asked} (only the coarse pitch, {pitch:g} mm, is listed)", table)

    def optional(*names: str) -> float | None:
        try:
            return row_value(row, table, *names)
        except MissingDataError:
            return None

    return Thread(
        row["thread"],
        row_value(row, table, "major_dia"),
        pitch,
        row_value(row, table, "pitch_dia"),
        row_value(row, table, "stress_area"),
        optional("tap_drill_aluminum", "tap_drill"),
        optional("clearance_shop_close", "clearance_close"),
        optional("clearance_shop_free", "clearance_normal"),
    )


def _thread_from_name(short: str, asked: str) -> Thread:
    """An inch thread that is not in the table, such as the 10-24 on 1/4 in shoulder screws.

    The name itself defines the basic size (ASME B1.1): number n is 0.060 + 0.013 n inches. Stress area is
    pi/4 (D - 0.9743 p)^2 and pitch diameter D - 0.6495 p. Clearance holes depend only on the diameter, so
    they are taken from a listed thread of the same diameter. The tap drill is not known.
    """
    match = re.fullmatch(r"(?:(\d+)|(\d+/\d+))-(\d+)", short)
    if match is None:
        known = ", ".join(r["thread"] for t in THREAD_TABLES for r in component(t).record.options)
        raise MissingDataError(f"thread {asked!r} (write it like {known})", "thread table")
    major = inch(0.060 + 0.013 * int(match[1])) if match[1] else inch(float(Fraction(match[2])))
    pitch = MM_PER_INCH / int(match[3])
    same = next((t for t in all_threads() if abs(t.major - major) < 0.005 and not t.is_metric), None)
    return Thread(
        short, major, pitch, major - 0.64951905 * pitch, math.pi / 4 * (major - 0.9743 * pitch) ** 2,
        None, same.close if same else None, same.free if same else None,
    )  # fmt: skip


@cache
def all_threads() -> tuple[Thread, ...]:
    """Every thread in the catalog."""
    return tuple(
        _thread_from_row(row, table, row["thread"])
        for table in THREAD_TABLES
        for row in component(table).record.options
    )


# Shape helpers -----------------------------------------------------------------------------------------


def _rod(diameter: float, z0: float, z1: float) -> Any:
    from build123d import Cylinder, Pos

    return Pos(0, 0, (z0 + z1) / 2) * Cylinder(diameter / 2, z1 - z0)


def _hex(across_flats: float, z0: float, z1: float) -> Any:
    from build123d import Pos, RegularPolygon, extrude

    return Pos(0, 0, z0) * extrude(RegularPolygon(across_flats / 2, 6, major_radius=False), z1 - z0)


def _dome(diameter: float, height: float) -> Any:
    """A spherical cap on z=0 rising to z=-height."""
    from build123d import Pos, Sphere

    r = diameter / 2
    radius = (r * r + height * height) / (2 * height)
    return (Pos(0, 0, radius - height) * Sphere(radius)) & _rod(diameter, -height, 0)


# Screws ------------------------------------------------------------------------------------------------

Head = Literal["socket", "button", "flat", "hex", "shaft_end"]
_SCREWS: dict[tuple[str, str, str], str] = {
    ("socket", "inch", "alloy"): "unbrako.socket-head-cap-screw-inch",
    ("socket", "inch", "stainless"): "unbrako.socket-head-cap-screw-inch-stainless",
    ("button", "inch", "alloy"): "unbrako.button-head-cap-screw-inch",
    ("flat", "inch", "alloy"): "unbrako.flat-head-cap-screw-inch",
    ("hex", "inch", "alloy"): "generic.hex-cap-screw-inch",
    ("shaft_end", "inch", "alloy"): "rev.10-32-shaft-end-screw",
    ("socket", "metric", "alloy"): "unbrako.socket-head-cap-screw-metric",
    ("button", "metric", "alloy"): "unbrako.button-head-cap-screw-metric",
    ("flat", "metric", "alloy"): "unbrako.flat-head-cap-screw-metric",
}


class UnlistedLengthError(ValueError):
    """A screw length no listed supplier makes."""


class _Hardware(BoughtPart):
    """Loose hardware: it belongs to no subsystem of a contract."""

    is_hardware = True


@dataclass(eq=False, kw_only=True)
class Screw(_Hardware):
    """A machine screw. ``length`` is from under the head to the tip; for a flat head, the overall length.

    ``head`` is "socket", "button", "flat", "hex" or "shaft_end" (REV's wide-head screw for tapped shaft
    ends). ``reason`` says why the thread is not the team's standard one. ``threadlocker`` is an assembly
    instruction and does not change what is ordered.
    """

    component_id: str = ""  # found from the head, thread and material
    thread: str = "10-32"
    length: float
    head: Head = "socket"
    material: Literal["alloy", "stainless"] = "alloy"
    threadlocker: bool = field(default=False, metadata={"key": False})
    reason: str = field(default="", metadata={"key": False})

    def __post_init__(self) -> None:
        self.thread = thread(self.thread).name
        self.length = float(self.length)
        if self.head == "shaft_end" and self.thread != "10-32":
            raise MissingDataError(f"shaft end screw in {self.thread} (REV makes 10-32 only)", "catalog")
        self.component_id = screw_family(self.thread, self.head, self.material)
        listed = self.lengths(self.thread, self.head, self.material)
        near = [v for v in listed if abs(v - self.length) <= LENGTH_TOLERANCE]
        if near:
            self.length = near[0]  # so that 19.05 and inch(0.75) are one part number
        elif listed:
            raise UnlistedLengthError(
                f"{self.thread} {self.head} head screws are not listed at {to_inch(self.length):.3f} in "
                f"({self.length:.2f} mm). Listed: {_sizes(listed, self.info.is_metric)}. Pick one, or add "
                f"the length to {self.component_id} in the catalog with its supplier"
            )
        if self.head == "shaft_end":
            self.part_number = str(self.row["part_number"])

    @staticmethod
    def lengths(thread_name: str, head: Head = "socket", material: str = "alloy") -> tuple[float, ...]:
        """Lengths a maker lists, in mm, shortest first. Empty means the catalog has no list."""
        owner = component(screw_family(thread_name, head, material))
        if head == "shaft_end":
            return tuple(sorted({row_value(r, owner.id, "length") for r in owner.record.options}))
        return tuple(sorted(_row_lengths(_row_for(owner, thread(thread_name).name), "stocked_lengths")))

    @property
    def length_is_listed(self) -> bool:
        """False when no source says this length can be bought."""
        return bool(self.lengths(self.thread, self.head, self.material))

    @property
    def info(self) -> Thread:
        return thread(self.thread)

    @property
    def row(self) -> dict[str, Any]:
        """Strength and torque values for this screw."""
        if self.head == "shaft_end":
            rows = [
                r
                for r in self.component.record.options
                if abs(row_value(r, self.component_id, "length") - self.length) <= LENGTH_TOLERANCE
            ]
            return min(rows, key=lambda r: str(r.get("version", "")) != "V2")
        return _row_for(self.component, self.thread)

    @property
    def _shape_row(self) -> dict[str, Any]:
        """The maker says stainless screws have the alloy screw's head, and prints the sizes once."""
        if self.material == "stainless":
            return _row_for(component(screw_family(self.thread, self.head, "alloy")), self.thread)
        return self.row

    def _shape_value(self, *names: str) -> float:
        return row_value(self._shape_row, self.component_id, *names)

    @property
    def head_diameter(self) -> float:
        """The widest part of the head. Hex heads give the size across corners."""
        if self.head == "hex":
            return self._shape_value("across_corners_max")
        if self.head == "shaft_end":
            return self.component.get(f"{str(self.row['version']).lower()}_head_diameter")
        return self._shape_value("head_dia_max", "head_dia_max_theoretical", "head_dia")

    @property
    def bearing_diameter(self) -> float:
        """The width that rests on the part whichever way the head is turned."""
        return self.key_size if self.head == "hex" else self.head_diameter

    @property
    def head_height(self) -> float:
        if self.head == "shaft_end":
            known = self.component.value(f"{str(self.row['version']).lower()}_head_height")
            return known.value if known.value is not None else self.info.major * 0.6  # see guesses()
        return self._shape_value("head_height_max", "head_height_ref", "head_height")

    @property
    def key_size(self) -> float:
        """Hex key across flats, or the wrench size of a hex head."""
        if self.head == "hex":
            return self._shape_value("across_flats_max")
        if self.head == "shaft_end":
            return self.component.get(f"{str(self.row['version']).lower()}_hex_key")
        key = self._shape_row.get("hex_key")
        if isinstance(key, str) and "/" in key:
            return inch(float(Fraction(key)))
        return self._shape_value("hex_key")

    @property
    def _socket_depth(self) -> float:
        """Zero when the maker does not give it; the socket is then not drawn."""
        try:
            return self._shape_value("socket_depth_min")
        except MissingDataError:
            return 0.0

    @property
    def thread_start(self) -> float:
        """Where the full thread begins, below the head. Short screws are threaded all the way.

        Raises ``MissingDataError`` when the maker does not say.
        """
        row = self._shape_row
        for suffix, unit in (("_in", "in"), ("_mm", "mm")):
            full = row.get("threaded_to_head_up_to" + suffix)
            if full is not None and self.length <= to_internal(full, unit) + LENGTH_TOLERANCE:
                return 0.0
        return max(0.0, self.length - self._shape_value("thread_length"))

    @property
    def shank_end(self) -> float:
        """How far below the head a plain shank as thick as the thread reaches. No thread passes it."""
        return 0.0 if "neck_dia_mm" in self.row else self.thread_start

    @property
    def shank_diameter(self) -> float:
        return self.info.major

    @property
    def tip(self) -> float:
        """Distance from the ``mount`` face to the end of the thread."""
        return self.length

    @property
    def description(self) -> str:
        heads = {"socket": "socket head", "button": "button head", "flat": "flat head", "hex": "hex head",
                 "shaft_end": "wide head shaft end"}  # fmt: skip
        steel = "stainless " if self.material == "stainless" else ""
        size = _size(self.length, self.info.is_metric)
        return self.name or f"{self.thread} x {size} {steel}{heads[self.head]} screw"

    def guesses(self) -> list[str]:
        if self.head == "shaft_end":
            name = f"{str(self.row['version']).lower()}_head_height"
            if not self.component.value(name).known:
                return ["head height (drawn as 0.6 x thread diameter)"]
        return []

    def interfaces(self) -> Mapping[str, Interface]:
        d, h = self.head_diameter, self.head_height
        top = 0.0 if self.head == "flat" else -h
        return {
            "mount": Interface("mount", Frame.identity(), Face(d, d)),
            "axis": Interface("axis", Frame.identity(), Shaft(Profile.ROUND, self.info.major, self.length)),
            "top": Interface("top", Frame.looking((0, 0, top), "-Z"), Face(d, d)),
        }

    def model(self) -> Body:
        d, h, major = self.head_diameter, self.head_height, self.info.major
        shank = _rod(major, 0, self.length)
        if self.head == "flat":
            from build123d import Cone, Pos

            return shank + Pos(0, 0, h / 2) * Cone(d / 2, major / 2, h)
        if self.head == "hex":
            return shank + _hex(self.key_size, -h, 0)
        if self.head == "button":
            return shank + _dome(d, h)
        body = shank + _rod(d, -h, 0)
        if self.head == "socket" and self._socket_depth:
            body -= _hex(self.key_size, -h - 1, -h + self._socket_depth)
        return body

    def mass(self) -> Sourced:
        if self.head == "shaft_end":
            return Sourced(
                row_value(self.row, self.component_id, "mass"), Status.MANUFACTURER_VERIFIED,
                note="maker's figure",
            )  # fmt: skip
        d, h = self.head_diameter, self.head_height
        head = {
            "socket": math.pi / 4 * d * d * h,
            "button": math.pi * h / 6 * (3 * d * d / 4 + h * h),
            "flat": math.pi * h / 12 * (d * d + d * self.info.major + self.info.major**2),
            "hex": math.sqrt(3) / 2 * self.key_size**2 * h,
        }[self.head]
        if self.head == "socket" and self._socket_depth:
            head -= math.sqrt(3) / 2 * self.key_size**2 * self._socket_depth
        shank = self.length - (h if self.head == "flat" else 0)
        # A 60 degree thread holds the same metal as a rod at the pitch diameter.
        return _steel_mass(head + math.pi / 4 * self.info.pitch_diameter**2 * shank)

    def mass_properties(self) -> MassProperties:
        return MassProperties(self.mass(), (0.0, 0.0, self.length / 3), Status.ESTIMATED)


def _steel_mass(volume_mm3: float) -> Sourced:
    return _mass_of(volume_mm3, STEEL)


def _mass_of(volume_mm3: float, material_name: str) -> Sourced:
    rho = density(material_name)
    if rho.value is None:
        return Sourced.unknown(f"no density for {material_name} in the catalog")
    return Sourced(volume_mm3 * 1e-9 * rho.value, Status.ESTIMATED, rho.source, "volume x density")


def screw_family(thread_name: str, head: str = "socket", material: str = "alloy") -> str:
    """The catalog component that lists a kind of screw."""
    system = "metric" if thread(thread_name).is_metric else "inch"
    found = _SCREWS.get((head, system, material))
    if found is None:
        same = [f"{h} ({m})" for h, s, m in _SCREWS if s == system]
        raise MissingDataError(
            f"{material} {head} head screw in {system} sizes (listed: {', '.join(same)})", "catalog"
        )
    return found


def _size(length: float, metric: bool) -> str:
    return f"{length:g} mm" if metric else f"{_fraction(to_inch(length))} in"


def _sizes(lengths: Iterable[float], metric: bool) -> str:
    unit = "mm" if metric else "in"
    return ", ".join(f"{v:g}" if metric else _fraction(to_inch(v)) for v in lengths) + f" {unit}"


def _fraction(inches: float) -> str:
    """``0.75`` as "3/4" and ``1.25`` as "1-1/4", the way bags of screws are labelled."""
    exact = Fraction(inches).limit_denominator(64)
    if abs(float(exact) - inches) > 5e-4:
        return f"{inches:.3f}"
    whole, rest = divmod(exact, 1)
    if not rest:
        return str(whole)
    return f"{whole}-{rest}" if whole else str(rest)


@dataclass(eq=False, kw_only=True)
class ShoulderScrew(_Hardware):
    """A screw with a ground shoulder that parts can turn on. ``length`` is the shoulder length.

    ``shoulder`` is the nominal size, such as "1/4" or "8 mm". A standard 1/4 in shoulder has a **10-24**
    thread. ``maker="wcp"`` gives WestCoast Products' 10-32 version, whose head size nobody publishes.
    """

    component_id: str = ""
    shoulder: str = "1/4"
    length: float
    maker: Literal["unbrako", "wcp"] = "unbrako"
    threadlocker: bool = field(default=False, metadata={"key": False})
    reason: str = field(default="", metadata={"key": False})

    def __post_init__(self) -> None:
        self.shoulder = self.shoulder.replace(" in", "").strip()
        metric = "mm" in self.shoulder
        self.component_id = (
            "wcp.shoulder-screw"
            if self.maker == "wcp"
            else "unbrako.shoulder-screw-metric"
            if metric
            else "unbrako.shoulder-screw-inch"
        )
        listed = self._listed()
        near = [v for v in listed if abs(v - self.length) <= LENGTH_TOLERANCE]
        if near:
            self.length = near[0]
        elif listed:
            raise UnlistedLengthError(
                f"{self.shoulder} shoulder screws are not listed with a {to_inch(self.length):.3f} in "
                f"shoulder. Listed: {_sizes(listed, metric)}"
            )

    def _listed(self) -> tuple[float, ...]:
        text = self.row.get("shoulder_lengths")
        if isinstance(text, str):  # "3/8, 7/8, 21/32, 23/32 in"
            unit = text.split()[-1]
            numbers = text.removesuffix(unit).split(",")
            return tuple(sorted(to_internal(float(Fraction(n.strip())), unit) for n in numbers))
        return _row_lengths(self.row, "stocked_shoulder_lengths")

    @property
    def length_is_listed(self) -> bool:
        return bool(self._listed())

    @property
    def row(self) -> dict[str, Any]:
        wanted = self.shoulder.replace(" mm", "")
        for row in self.component.record.options:
            size = str(row.get("shoulder", row.get("shoulder_mm", row.get("shoulder_dia", ""))))
            if size.removesuffix(" in").removesuffix(" mm") == wanted:
                return row
        raise MissingDataError(f"shoulder size {self.shoulder}", self.component_id)

    def _value(self, *names: str) -> float:
        return row_value(self.row, self.component_id, *names)

    @property
    def thread(self) -> str:
        return thread(str(self.row["thread"])).name

    @property
    def info(self) -> Thread:
        return thread(self.thread)

    @property
    def head(self) -> str:
        return "shoulder"

    @property
    def material(self) -> str:
        return "alloy"

    @property
    def shank_diameter(self) -> float:
        """The shoulder. This is the size of the hole in the parts that turn on it."""
        if "shoulder_dia_max_in" in self.row or "shoulder_mm" in self.row:
            return self._value("shoulder_dia_max", "shoulder")
        number, unit = str(self.row["shoulder_dia"]).split()
        return to_internal(float(Fraction(number)), unit)

    @property
    def thread_length(self) -> float:
        return self._value("thread_length")

    @property
    def thread_start(self) -> float:
        return self.length

    @property
    def shank_end(self) -> float:
        return self.length

    @property
    def tip(self) -> float:
        return self.length + self.thread_length

    @property
    def head_diameter(self) -> float:
        return self._value("head_dia_max", "head_dia")

    @property
    def bearing_diameter(self) -> float:
        return self.head_diameter

    @property
    def head_height(self) -> float:
        return self._value("head_height_max", "head_height")

    @property
    def key_size(self) -> float:
        key = self.row.get("hex_key")
        return inch(float(Fraction(str(key)))) if key is not None else self._value("hex_key")

    @property
    def description(self) -> str:
        size = _size(self.length, "mm" in self.shoulder)
        unit = "" if "mm" in self.shoulder else " in"
        return self.name or f"{self.shoulder}{unit} x {size} shoulder screw, {self.thread} thread"

    def interfaces(self) -> Mapping[str, Interface]:
        d = self.head_diameter
        return {
            "mount": Interface("mount", Frame.identity(), Face(d, d)),
            "axis": Interface(
                "axis", Frame.identity(), Shaft(Profile.ROUND, self.shank_diameter, self.length)
            ),
            "top": Interface("top", Frame.looking((0, 0, -self.head_height), "-Z"), Face(d, d)),
        }

    def model(self) -> Body:
        head = _rod(self.head_diameter, -self.head_height, 0)
        return head + _rod(self.shank_diameter, 0, self.length) + _rod(self.info.major, self.length, self.tip)

    def mass(self) -> Sourced:
        area = math.pi / 4
        return _steel_mass(
            area * self.head_diameter**2 * self.head_height
            + area * self.shank_diameter**2 * self.length
            + area * self.info.pitch_diameter**2 * self.thread_length
        )

    def mass_properties(self) -> MassProperties:
        return MassProperties(self.mass(), (0.0, 0.0, self.length / 3), Status.ESTIMATED)


AnyScrew = Screw | ShoulderScrew


# Nuts and washers --------------------------------------------------------------------------------------

NutStyle = Literal["nylon", "plain", "flange"]
_NUTS: dict[tuple[str, str], str] = {
    ("nylon", "inch"): "generic.nylon-locknut-inch",
    ("plain", "inch"): "generic.hex-nut-inch",
    ("flange", "inch"): "generic.nylon-flange-locknut-inch",
    ("nylon", "metric"): "generic.nylon-locknut-metric-din-985",
    ("plain", "metric"): "generic.hex-nut-metric",
}


@dataclass(eq=False, kw_only=True)
class Nut(_Hardware):
    """A hex nut resting on z=0. ``style`` is "nylon" (locking, the default), "plain" or "flange"."""

    component_id: str = ""
    thread: str = "10-32"
    style: NutStyle = "nylon"

    def __post_init__(self) -> None:
        self.thread = thread(self.thread).name
        system = "metric" if self.info.is_metric else "inch"
        found = _NUTS.get((self.style, system))
        if found is None:
            raise MissingDataError(f"{self.style} nut in {system} sizes", "catalog")
        self.component_id = found
        _row_for(self.component, self.thread)  # fail now, with a clear message, if the size is not listed

    @property
    def info(self) -> Thread:
        return thread(self.thread)

    @property
    def _row(self) -> dict[str, Any]:
        return _row_for(self.component, self.thread)

    @property
    def across_flats(self) -> float:
        """Wrench size."""
        return row_value(self._row, self.component_id, "across_flats_max", "across_flats")

    @property
    def across_corners(self) -> float:
        return self.across_flats * 2 / math.sqrt(3)

    @property
    def widest(self) -> float:
        """The diameter that must fit past everything when the nut goes on."""
        if self.style == "flange":
            return max(self.across_corners, row_value(self._row, self.component_id, "flange_dia"))
        return self.across_corners

    @property
    def bearing_diameter(self) -> float:
        """The diameter that presses on the part."""
        return self.widest if self.style == "flange" else self.across_flats

    @property
    def height(self) -> float:
        return row_value(self._row, self.component_id, "thickness_max", "height_max", "height")

    @property
    def description(self) -> str:
        kind = {"nylon": "nylon insert locknut", "plain": "hex nut", "flange": "nylon insert flange locknut"}
        return self.name or f"{self.thread} {kind[self.style]}"

    def guesses(self) -> list[str]:
        return ["flange thickness (drawn as 1/5 of the height)"] if self.style == "flange" else []

    def interfaces(self) -> Mapping[str, Interface]:
        w = self.bearing_diameter
        return {
            "mount": Interface("mount", Frame.looking((0, 0, 0), "-Z"), Face(w, w)),
            "top": Interface("top", Frame.at(z=self.height), Face(w, w)),
            "bore": Interface("bore", Frame.identity(), Bore(Profile.ROUND, self.info.major, self.height)),
        }

    @property
    def _bore(self) -> float:
        return self.info.tap_drill or self.info.pitch_diameter

    def model(self) -> Body:
        body = _hex(self.across_flats, 0, self.height)
        if self.style == "flange":
            body += _rod(self.widest, 0, self.height / 5)
        return body - _rod(self._bore, -1, self.height + 1)

    def mass(self) -> Sourced:
        solid = math.sqrt(3) / 2 * self.across_flats**2 - math.pi / 4 * self.info.pitch_diameter**2
        return _steel_mass(solid * self.height)

    def mass_properties(self) -> MassProperties:
        return MassProperties(self.mass(), (0.0, 0.0, self.height / 2), Status.ESTIMATED)


WasherStyle = Literal["standard", "large", "small"]


@dataclass(eq=False, kw_only=True)
class Washer(_Hardware):
    """A flat washer resting on z=0.

    "standard" is the SAE or DIN 125 size. "large" spreads load on plastic, and "small" fits the common
    1/2 in hole grid; both exist only for #10. Do not use washers as precision spacers: a standard #10
    washer may be anywhere from 0.036 to 0.065 in thick.
    """

    component_id: str = ""
    thread: str = "10-32"
    style: WasherStyle = "standard"

    def __post_init__(self) -> None:
        self.thread = thread(self.thread).name
        if self.style != "standard":
            if abs(self.info.major - thread("10-32").major) > 0.01:
                raise MissingDataError(
                    f"{self.style} washer for {self.thread} (only #10 is listed)", "catalog"
                )
            self.component_id = "wcp.washer-10"
        else:
            metric = self.info.is_metric
            self.component_id = "generic.din-125-washer" if metric else "brighton-best.sae-flat-washer"
        self._row  # noqa: B018 - fail now if the size is not listed

    @property
    def info(self) -> Thread:
        return thread(self.thread)

    @property
    def _row(self) -> dict[str, Any]:
        if self.style == "standard":
            return _row_for(self.component, self.thread)

        def size(row: Mapping[str, Any]) -> tuple[float, float]:
            value = row_value(row, self.component_id, "outer_dia")
            return (value if self.style == "large" else -value), row_value(
                row, self.component_id, "thickness"
            )

        return max(self.component.record.options, key=size)

    @property
    def inner_diameter(self) -> float:
        return row_value(self._row, self.component_id, "inner_dia")

    @property
    def outer_diameter(self) -> float:
        return row_value(self._row, self.component_id, "outer_dia")

    @property
    def thickness(self) -> float:
        return row_value(self._row, self.component_id, "thickness_nominal", "thickness")

    @property
    def description(self) -> str:
        size = self.thread if self.info.is_metric else self.thread.partition("-")[0]
        size = f"#{size}" if size.isdigit() else size
        if self.info.is_metric:
            return self.name or f"{size} flat washer, {self.outer_diameter:g} mm outside"
        return self.name or f"{size} {self.style} flat washer, {to_inch(self.outer_diameter):g} in outside"

    def interfaces(self) -> Mapping[str, Interface]:
        d, t = self.outer_diameter, self.thickness
        return {
            "mount": Interface("mount", Frame.looking((0, 0, 0), "-Z"), Face(d, d)),
            "top": Interface("top", Frame.at(z=t), Face(d, d)),
            "bore": Interface("bore", Frame.identity(), Bore(Profile.ROUND, self.inner_diameter, t)),
        }

    def model(self) -> Body:
        return _rod(self.outer_diameter, 0, self.thickness) - _rod(
            self.inner_diameter, -1, self.thickness + 1
        )

    def mass(self) -> Sourced:
        ring = math.pi / 4 * (self.outer_diameter**2 - self.inner_diameter**2)
        return _steel_mass(ring * self.thickness)

    def mass_properties(self) -> MassProperties:
        return MassProperties(self.mass(), (0.0, 0.0, self.thickness / 2), Status.ESTIMATED)


# Rivets, rivet nuts and inserts ------------------------------------------------------------------------

RIVETS = {
    "aluminum": "marson.blind-rivet-aluminum-steel-mandrel",
    "all_aluminum": "marson.blind-rivet-aluminum",
    "steel": "marson.blind-rivet-steel",
}


@dataclass(eq=False, kw_only=True)
class BlindRivet(_Hardware):
    """A set (already pulled) blind rivet holding ``stack`` mm of material.

    Choose one with ``frccad.select.fasteners.choose_rivet(stack)``, which reads the grip ranges.
    """

    component_id: str = "marson.blind-rivet-aluminum-steel-mandrel"
    part_number: str | None = None
    stack: float

    def __post_init__(self) -> None:
        if not self.part_number:
            raise ValueError("a rivet needs a part_number; choose_rivet(stack) picks one by grip range")
        self.option  # noqa: B018 - fail now if the number is not listed

    @property
    def diameter(self) -> float:
        size = self.option.get("diameter")
        return inch(float(Fraction(str(size)))) if size else self.dim("diameter")

    @property
    def grip(self) -> tuple[float, float]:
        """Thinnest and thickest stack this rivet is made for."""
        nested = self.option.get("grip_range")
        if isinstance(nested, dict):
            low, high = nested["value"]
            return to_internal(low, nested["unit"]), to_internal(high, nested["unit"])
        owner = self.component_id
        return row_value(self.option, owner, "grip_min"), row_value(self.option, owner, "grip_max")

    @property
    def hole_range(self) -> tuple[float, float]:
        owner = self.component_id
        return row_value(self.option, owner, "hole_min"), row_value(self.option, owner, "hole_max")

    @property
    def head_diameter(self) -> float:
        return row_value(self.option, self.component_id, "head_dia")

    @property
    def head_height(self) -> float:
        try:
            return row_value(self.option, self.component_id, "head_height")
        except MissingDataError:
            return self.diameter / 3  # see guesses()

    @property
    def tail_diameter(self) -> float:
        return self.diameter * 1.5

    @property
    def tail_length(self) -> float:
        """How far the formed end stands out behind the stack."""
        return self.diameter

    @property
    def shear_strength(self) -> float:
        """Ultimate shear of one rivet, in newtons. Not a working load."""
        return row_value(self.option, self.component_id, "shear")

    @property
    def tension_strength(self) -> float:
        return row_value(self.option, self.component_id, "tension")

    @property
    def description(self) -> str:
        code = self.option.get("code") or self.part_number
        low, high = (to_inch(v) for v in self.grip)
        return self.name or f"{to_inch(self.diameter):.4g} in blind rivet {code}, grip {low:g}-{high:g} in"

    def guesses(self) -> list[str]:
        return ["head height (drawn as 1/3 diameter)", "formed end (drawn as 1.5 x 1 diameters)"]

    def interfaces(self) -> Mapping[str, Interface]:
        d = self.head_diameter
        return {
            "mount": Interface("mount", Frame.identity(), Face(d, d)),
            "axis": Interface("axis", Frame.identity(), Shaft(Profile.ROUND, self.diameter, self.stack)),
        }

    def model(self) -> Body:
        body = _rod(self.diameter, 0, self.stack + self.tail_length)
        tail = _rod(self.tail_diameter, self.stack, self.stack + self.tail_length)
        return body + tail + _dome(self.head_diameter, self.head_height)

    def mass(self) -> Sourced:
        """Shank, head and formed end. A steel mandrel leaves a stub inside, taken as 0.55 of the diameter."""
        shank = math.pi / 4 * self.diameter**2 * self.stack
        tail = math.pi / 4 * self.tail_diameter**2 * self.tail_length
        head = math.pi / 6 * self.head_height * (0.75 * self.head_diameter**2 + self.head_height**2)
        stub = 0.0
        if "steel-mandrel" in self.component_id:
            stub = math.pi / 4 * (0.55 * self.diameter) ** 2 * (self.stack + self.tail_length)
        body, core = _mass_of(shank + tail + head - stub, "5052-H32"), _steel_mass(stub)
        if body.value is None or core.value is None:
            return Sourced.unknown("no density for the rivet's materials in the catalog")
        note = "volume x density; heads and stub are estimates"
        return Sourced(body.value + core.value, Status.ESTIMATED, body.source, note)

    def mass_properties(self) -> MassProperties:
        return MassProperties(self.mass(), (0.0, 0.0, self.stack / 2), Status.ESTIMATED)


@dataclass(eq=False, kw_only=True)
class RivetNut(_Hardware):
    """A threaded rivet set in a wall ``stack`` mm thick. Its flange sits outside, on z=0.

    Choose one with ``frccad.select.fasteners.choose_rivet_nut(wall, thread="10-32")``.
    """

    component_id: str = "mcmaster.rivet-nut-10-32"
    part_number: str | None = None
    stack: float

    def __post_init__(self) -> None:
        if not self.part_number:
            raise ValueError("a rivet nut needs a part_number; choose_rivet_nut(wall) picks one")
        self.option  # noqa: B018 - fail now if the number is not listed

    @property
    def thread(self) -> str:
        return "1/4-20" if "1-4-20" in self.component_id else "10-32"

    @property
    def info(self) -> Thread:
        return thread(self.thread)

    @property
    def grip(self) -> tuple[float, float]:
        owner = self.component_id
        return row_value(self.option, owner, "grip_min"), row_value(self.option, owner, "grip_max")

    @property
    def hole(self) -> Hole:
        """What to drill in the wall."""
        return Hole(
            row_value(self.option, self.component_id, "drill"),
            for_fastener=self.part_number,
            screw=self.thread,
        )

    @property
    def flange_diameter(self) -> float:
        return row_value(self.option, self.component_id, "flange_dia")

    @property
    def flange_thickness(self) -> float:
        return self.info.major * 0.15  # see guesses()

    @property
    def length(self) -> float:
        """From under the flange to the inner end, once set."""
        return row_value(self.option, self.component_id, "installed_length")

    @property
    def description(self) -> str:
        return self.name or f"{self.thread} {self.option.get('material', '')} rivet nut {self.part_number}"

    def guesses(self) -> list[str]:
        return ["flange thickness", "bulge behind the wall (drawn 1.25 x the hole)"]

    def interfaces(self) -> Mapping[str, Interface]:
        d, t = self.flange_diameter, self.flange_thickness
        bore = Bore(Profile.ROUND, self.info.major, self.length + t)
        return {
            "mount": Interface("mount", Frame.identity(), Face(d, d)),
            "top": Interface("top", Frame.looking((0, 0, -t), "-Z"), Face(d, d)),
            "bore": Interface("bore", Frame.at(z=-t), bore),
        }

    def model(self) -> Body:
        t, d = self.flange_thickness, self.hole.diameter
        body = _rod(self.flange_diameter, -t, 0) + _rod(d, 0, self.length)
        if self.length > self.stack:
            bulge = min(self.length, self.stack + d / 3)
            body += _rod(d * 1.25, self.stack, bulge)
        return body - _rod(self.info.tap_drill or self.info.pitch_diameter, -t - 1, self.length + 1)

    def mass(self) -> Sourced:
        return Sourced.unknown("the maker does not publish a mass")

    def mass_properties(self) -> MassProperties:
        return MassProperties(self.mass(), (0.0, 0.0, self.length / 2), Status.ESTIMATED)


@dataclass(eq=False, kw_only=True)
class HeatSetInsert(_Hardware):
    """A brass insert melted flush into a printed part. It fills z=0 down to z=``length``.

    The hole belongs to the insert, not to the thread: a tapered 10-32 insert needs a different hole.
    """

    component_id: str = ""
    thread: str = "10-32"
    length: float

    def __post_init__(self) -> None:
        self.thread = thread(self.thread).name
        self.component_id, listed = insert_lengths(self.thread)
        near = [v for v in listed if abs(v - self.length) <= LENGTH_TOLERANCE]
        if not near:
            raise UnlistedLengthError(
                f"{self.thread} heat-set inserts are listed at {_sizes(listed, self.info.is_metric)}, not "
                f"{self.length:.2f} mm"
            )
        self.length = near[0]

    @property
    def info(self) -> Thread:
        return thread(self.thread)

    @property
    def _row(self) -> dict[str, Any]:
        rows = _insert_rows(component(self.component_id), self.thread)
        return next(
            (r for r in rows if "length_mm" in r and abs(r["length_mm"] - self.length) < 0.02), rows[0]
        )

    @property
    def outside_diameter(self) -> float:
        try:
            return row_value(self._row, self.component_id, "insert_dia")
        except MissingDataError:
            return self.hole.diameter  # see guesses()

    @property
    def hole(self) -> Hole:
        """The printed hole, two thread pitches deeper than the insert so melted plastic has room."""
        extra = component("spirol.heat-set-insert-straight").get("hole_depth_extra")
        size = row_value(self._row, self.component_id, "hole_dia")
        return Hole(
            size, self.length + extra * self.info.pitch, for_fastener=self.description, screw=self.thread
        )

    @property
    def boss_diameter(self) -> float:
        """The smallest printed boss that should hold it."""
        try:
            wall = row_value(self._row, self.component_id, "min_wall")
            return self.hole.diameter + 2 * wall
        except MissingDataError:
            ratio = component("spirol.heat-set-insert-straight").get("min_boss_diameter_ratio")
            return ratio * self.outside_diameter

    @property
    def description(self) -> str:
        return self.name or f"{self.thread} heat-set insert, {_size(self.length, self.info.is_metric)} long"

    def guesses(self) -> list[str]:
        known = "insert_dia_mm" in self._row or "insert_dia_in" in self._row
        return [] if known else ["knurl diameter (drawn at the hole size)"]

    def interfaces(self) -> Mapping[str, Interface]:
        d = self.outside_diameter
        return {
            "mount": Interface("mount", Frame.identity(), Face(d, d)),
            "top": Interface("top", Frame.looking((0, 0, 0), "-Z"), Face(d, d)),
            "bore": Interface("bore", Frame.identity(), Bore(Profile.ROUND, self.info.major, self.length)),
        }

    def model(self) -> Body:
        bore = self.info.tap_drill or self.info.pitch_diameter
        return _rod(self.outside_diameter, 0, self.length) - _rod(bore, -1, self.length + 1)

    def mass(self) -> Sourced:
        return Sourced.unknown("the maker does not publish a mass")

    def mass_properties(self) -> MassProperties:
        return MassProperties(self.mass(), (0.0, 0.0, self.length / 2), Status.ESTIMATED)


def _insert_rows(owner: Component, thread_name: str) -> list[dict[str, Any]]:
    return [
        r
        for r in owner.record.options
        if thread_name in (r.get("thread_inch"), str(r.get("thread", "")).removesuffix("-short"))
    ]


def insert_lengths(thread_name: str) -> tuple[str, tuple[float, ...]]:
    """(catalog component, listed lengths) of straight heat-set inserts for a thread."""
    name = thread(thread_name).name
    order = ("spirol.heat-set-insert-straight", "cnc-kitchen.heat-set-insert")
    for owner in (component(i) for i in (reversed(order) if name.startswith("M") else order)):
        found = []
        for row in _insert_rows(owner, name):
            for key in ("length_short", "length_long", "length"):
                try:
                    found.append(row_value(row, owner.id, key))
                except MissingDataError:
                    continue
        if found:
            return owner.id, tuple(sorted(found))
    raise MissingDataError(f"heat-set insert for {name}", "catalog")


@dataclass(eq=False, kw_only=True)
class RetainingRing(_Hardware):
    """An external snap ring in its groove, from z=0 up to its thickness.

    Turn the groove on the lathe: ``HexShaft(..., grooves=(ring.groove(at=10),))``.
    The model is the full circle the ring needs, including its lugs, so it is right for clearance only.
    """

    component_id: str = "rotor-clip.sh-external-ring"
    shaft_diameter: float

    def __post_init__(self) -> None:
        self._row  # noqa: B018 - fail now if the size is not listed

    @property
    def _row(self) -> dict[str, Any]:
        for row in self.component.record.options:
            if abs(row_value(row, self.component_id, "shaft_dia") - self.shaft_diameter) <= 0.05:
                return row
        sizes = ", ".join(str(r.get("shaft_dia_in")) for r in self.component.record.options)
        raise MissingDataError(f"ring for a {to_inch(self.shaft_diameter):.3f} in shaft (listed: {sizes} in)",
                               self.component_id)  # fmt: skip

    @property
    def order_number(self) -> str | None:
        return str(self._row["ring_no"])

    @property
    def thickness(self) -> float:
        return row_value(self._row, self.component_id, "ring_thickness")

    @property
    def clearance_diameter(self) -> float:
        """The room the ring needs once it has snapped into the groove."""
        return row_value(self._row, self.component_id, "clearance_dia_released")

    @property
    def fitting_diameter(self) -> float:
        """The room it needs while the pliers hold it open."""
        return row_value(self._row, self.component_id, "clearance_dia_expanded")

    @property
    def thrust_load(self) -> float:
        """The maker's groove rating in newtons, for a round steel shaft. Hex and aluminium carry less."""
        return row_value(self._row, self.component_id, "thrust_groove")

    def groove(self, at: float) -> Groove:
        """The groove to turn, with its near edge ``at`` mm from the shaft's start."""
        owner = self.component_id
        return Groove(
            at, row_value(self._row, owner, "groove_width"), row_value(self._row, owner, "groove_dia")
        )

    @property
    def description(self) -> str:
        return self.name or f"External retaining ring {self._row['ring_no']}"

    def interfaces(self) -> Mapping[str, Interface]:
        groove = row_value(self._row, self.component_id, "groove_dia")
        d = self.clearance_diameter
        return {
            "bore": Interface("bore", Frame.identity(), Bore(Profile.ROUND, groove, self.thickness)),
            "mount": Interface("mount", Frame.looking((0, 0, 0), "-Z"), Face(d, d)),
            "top": Interface("top", Frame.at(z=self.thickness), Face(d, d)),
        }

    def model(self) -> Body:
        groove = row_value(self._row, self.component_id, "groove_dia")
        return _rod(self.clearance_diameter, 0, self.thickness) - _rod(groove, -1, self.thickness + 1)

    def mass(self) -> Sourced:
        return Sourced.unknown("the maker's table does not give a mass")

    def mass_properties(self) -> MassProperties:
        return MassProperties(self.mass(), (0.0, 0.0, self.thickness / 2), Status.ESTIMATED)


def hex_key_reach(key_size: float) -> float | None:
    """The longest short arm of a standard hex key, in mm, or None when the catalog does not list it."""
    for name in ("unbrako.hex-key-inch", "unbrako.hex-key-metric"):
        owner = catalog().get(name)
        for row in owner.record.options if owner else ():
            if abs(row_value(row, name, "across_flats") - key_size) <= 0.03:
                return row_value(row, name, "short_arm_max", "short_arm")
    return None


@dataclass(eq=False, kw_only=True)
class TeeNut(_Hardware):
    """A tee nut pressed into wood. Its flange lies on z=0, outside the wood, and its barrel goes in along +Z.

    The screw comes from the far side of the wood and pulls the flange against it.
    """

    component_id: str = "generic.tee-nut-1-4-20"
    part_number: str | None = "1409NT4"
    thread: ClassVar[str] = "1/4-20"

    @classmethod
    def for_board(cls, thickness: float) -> TeeNut:
        """The longest one that leaves 1/8 in of wood in front of its barrel."""
        rows = component(cls.component_id).record.options
        fits = [
            (row_value(r, cls.component_id, "barrel_height"), r["part_number"])
            for r in rows
            if row_value(r, cls.component_id, "barrel_height") <= thickness - inch(0.125) + 1e-6
        ]
        if not fits:
            raise ValueError(f"no listed tee nut is short enough for a {to_inch(thickness):.2f} in board")
        return cls(part_number=max(fits)[1])

    @property
    def material(self) -> str:
        return "steel"

    @property
    def barrel(self) -> float:
        """Length of thread, from the wood's surface inwards."""
        return row_value(self.option, self.component_id, "barrel_height")

    @property
    def hole(self) -> Hole:
        """What to drill through the wood."""
        return Hole(self.dim("drill"), for_fastener=self.part_number, screw=self.thread)

    @property
    def description(self) -> str:
        return self.name or f"{self.component.name}, {self.part_number}"

    def interfaces(self) -> Mapping[str, Interface]:
        flange = Face(self.dim("flange_diameter"), self.dim("flange_diameter"))
        size = thread(self.thread)
        mouth = Hole(size.tap_drill or size.pitch_diameter, depth=self.barrel, thread=size.name)
        return {
            "mount": Interface("mount", Frame.identity(), flange),
            "top": Interface("top", Frame.looking((0, 0, -self.dim("flange_thickness")), "-Z"), flange),
            "thread": Interface("thread", Frame.at(z=self.barrel), HolePattern(((0.0, 0.0),), mouth)),
        }

    def model(self) -> Body:
        size, t = thread(self.thread), self.dim("flange_thickness")
        body = _rod(self.dim("flange_diameter"), -t, 0) + _rod(self.dim("barrel_diameter"), 0, self.barrel)
        return body - _rod(size.tap_drill or size.pitch_diameter, -t - 1, self.barrel + 1)

    def mass(self) -> Sourced:
        """From its drawn shape, without the four small prongs."""
        return _steel_mass(self.shape().volume)


HARDWARE = (Screw, ShoulderScrew, Nut, Washer, BlindRivet, RivetNut, TeeNut, HeatSetInsert, RetainingRing)
"""Loose hardware. Everything else along a screw's axis is one of the parts it clamps."""
