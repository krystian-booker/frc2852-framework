"""Lists of what a design is made of: bill of materials, cut list, print list, hardware list and masses.

Example::

    from frccad.export.bom import build_bom, cut_list, hardware_list, print_list

    bom = build_bom(robot)
    print(bom.mass().describe())  # "31.402 kg, plus 4 parts whose mass is unknown"
    bom.save(Path("out/bom.csv"))  # or .json
    cut_list(bom).save(Path("out/cuts.csv"))  # which piece comes from which bar

The bill of materials is for one robot. The other lists take ``robots=`` and say how many they are for.
Parts with the same key are one line. Made, printed, bought and reference parts are kept apart, and
reference parts (game pieces, field elements) never count towards mass or cost. A mass, price or order
number that nobody knows is listed as unknown. It is never counted as zero.

A bar in the cut list is not used to its last millimetre: see ``BAR_RESERVE_MM``. A part for the lathe has two
lengths there, the one to saw and the finished one, and the job card gives the same two.
"""

from __future__ import annotations

import csv
import dataclasses
import io
import json
import math
import re
from collections import Counter
from collections.abc import Callable, Iterable, Mapping, Sequence
from dataclasses import dataclass, field
from fractions import Fraction
from pathlib import Path
from typing import Any, cast

from frccad.core.assembly import Assembly, Placed
from frccad.core.features import EndCut, MadePart, made
from frccad.core.part import LOD, Mirrored, Origin, Part, Representation
from frccad.export.step import shop_number
from frccad.inventory.model import plain_number
from frccad.inventory.sizes import RAW_STOCK
from frccad.parts.bought import BoughtPart
from frccad.parts.fasteners import Screw
from frccad.parts.rollers import RollerHub
from frccad.team.profile import TeamProfile, load_profile
from frccad.units import inch, to_inch
from frccad.values import MissingDataError, Sourced, weakest

SECTIONS = (Origin.MADE, Origin.PRINTED, Origin.BOUGHT, Origin.REFERENCE)
HARDWARE = frozenset({"fastener", "nut", "washer", "insert", "spacer"})
SOLD_BY_LENGTH = frozenset({"chain", "rope", "material"})  # material: bumper foam and wheel tread
NOT_A_SIZE = frozenset({"name", "color", "component_id", "part_number", "included_in"})
# Parameters that only choose the catalog entry, which is named beside the size anyway.
SAID_BY_THE_ENTRY = {
    "fastener": frozenset({"head", "material", "maker"}), "nut": frozenset({"style"}),
    "spacer": frozenset({"material"}),
}  # fmt: skip
UNKNOWN = "unknown"
ASSUMED_KERF_MM = 3.2  # a common mitre saw blade; every cut list that uses it says so
BAR_RESERVE_MM = 25.4  # kept on each bar that several pieces share, for one bad cut end. Our own choice
FACING_MM = inch(1 / 16)  # sawn longer for the lathe, which takes it off again when it faces the ends
DO_NOT_CUT = "DO NOT CUT"  # in the name of a part whose size is only an estimate. See ``is_estimate``


# Prices ---------------------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class Price:
    """What one pack costs. ``high`` is None when the catalog gives only a "from" price."""

    low: float
    high: float | None
    currency: str
    pack: int = 1  # pieces in the pack
    pack_known: bool = True  # False when no source gives a pack size, so single pieces are assumed
    note: str = ""  # what the catalog adds, such as "clearance price"

    def packs(self, pieces: int) -> int:
        return math.ceil(pieces / self.pack)


@dataclass(frozen=True, slots=True)
class Cost:
    """A total that never hides its gaps. Currencies are kept apart, because no exchange rate is known."""

    low: Mapping[str, float]  # by currency
    high: Mapping[str, float | None]  # None when some price has no upper end
    unpriced: tuple[str, ...]  # what has no price at all

    @classmethod
    def of(cls, entries: Iterable[tuple[str, int | None, Price | None]]) -> Cost:
        """Add up (name, pieces, price), buying whole packs. An unknown count counts as an unknown price."""
        low: dict[str, float] = {}
        high: dict[str, float | None] = {}
        unpriced = []
        for name, pieces, price in entries:
            if price is None or pieces is None:
                unpriced.append(name)
            elif pieces:
                packs, unit = price.packs(pieces), price.currency
                low[unit] = round(low.get(unit, 0.0) + packs * price.low, 2)
                top = high.get(unit, 0.0)
                if top is not None:
                    high[unit] = None if price.high is None else round(top + packs * price.high, 2)
        order = sorted(low)
        return cls({c: low[c] for c in order}, {c: high[c] for c in order}, tuple(sorted(set(unpriced))))

    def describe(self) -> str:
        parts = []
        for unit, low in self.low.items():
            high = self.high[unit]
            if high is None:
                parts.append(f"at least {low:.2f} {unit}")
            else:
                parts.append(f"{low:.2f} {unit}" if high == low else f"{low:.2f} to {high:.2f} {unit}")
        n = len(self.unpriced)
        known = " plus ".join(parts) or ("an unknown amount" if n else "nothing")
        return f"{known}; {n} item{'s have' if n != 1 else ' has'} no known price" if n else known

    def to_dict(self) -> dict[str, Any]:
        return {
            "low": dict(self.low), "high": dict(self.high), "price_unknown": list(self.unpriced)
        }  # fmt: skip


def chosen_row(component_id: str, part_number: str | None) -> dict[str, Any]:
    """The catalog's option row for a part number, or an empty dict when it has none."""
    from frccad.catalog.registry import component

    wanted = plain_number(part_number or "")
    for row in component(component_id).record.options:
        if wanted and plain_number(str(row.get("part_number") or "")) == wanted:
            return row
    return {}


def pack_size(
    component_id: str, part_number: str | None = None, *, row: Mapping[str, Any] | None = None
) -> int | None:
    """Pieces in one pack, or None when no source says. REV part numbers end in ``-PK4`` for a 4-pack."""
    from frccad.catalog.registry import component

    record = component(component_id).record
    row = row or chosen_row(component_id, part_number)
    if row.get("pack_quantity"):
        return int(row["pack_quantity"])
    number = str(row.get("part_number") or part_number or record.part_number or "")
    if match := re.search(r"-PK(\d+)$", number, re.IGNORECASE):
        return int(match[1])
    stated = record.values.get("pack_quantity")
    return int(stated.value) if stated is not None and isinstance(stated.value, (int, float)) else None


def price_of(
    component_id: str,
    part_number: str | None = None,
    *,
    row: Mapping[str, Any] | None = None,
    currency: str = "CAD",
) -> Price | None:
    """The catalog price, in ``currency`` when the catalog has it, otherwise in the one it does have.

    A clearance or sale price will not last, so the list price is the upper end. ``row`` is the option row,
    for parts that have no part number. None means the price is unknown.
    """
    from frccad.catalog.registry import component

    record = component(component_id).record
    row = row or chosen_row(component_id, part_number)
    pack = pack_size(component_id, part_number, row=row)
    for_this = {
        match[1].upper(): float(value)
        for name, value in row.items()
        if (match := re.fullmatch(r"price_([a-z]{3})", name)) and isinstance(value, (int, float))
    }
    for_all = {p.currency: p for p in reversed(record.prices)}
    if for_this and (currency in for_this or currency not in for_all):
        unit, note = currency if currency in for_this else next(iter(for_this)), str(row.get("note") or "")
        return Price(for_this[unit], _top(for_this[unit], note), unit, pack or 1, pack is not None, note)
    if not for_all:
        return None
    p = for_all.get(currency) or record.prices[0]
    # One price for a family of sizes is the cheapest of them, not the price of this one.
    starts_at = p.high is None and (len(record.options) > 1 or p.note.lower().startswith("from"))
    high = None if starts_at else _top(p.value, p.note) if p.high is None else p.high
    return Price(p.value, high, p.currency, pack or 1, pack is not None, p.note)


def _top(price: float, note: str) -> float | None:
    """The most this may cost. A reduced price may go back up: to the list price, or to an unknown one."""
    if listed := re.search(r"\blist(?: price)?\s+(\d+(?:\.\d+)?)", note):
        return max(price, float(listed[1]))
    return None if re.search(r"\b(clearance|sale)\b", note) else price


def supply_warning(component_id: str, row: Mapping[str, Any], price: Price | None = None) -> str:
    """Why an order may fail: the catalog says out of stock or discontinued. Empty when it does not."""
    from frccad.catalog.registry import component

    values, found = component(component_id).record.values, []
    if (life := values.get("lifecycle")) and life.value == "discontinued":
        found.append(f"discontinued; {life.note}" if life.note else "discontinued")
    if (stock := values.get("in_stock")) and stock.value is False:
        found.append(stock.note or "out of stock when the catalog was read")
    if not found:
        notes = (str(row.get("note") or ""), price.note if price else "")
        found = [n for n in notes if re.search(r"out of stock|discontinued|unavailable", n)]
    return "; ".join(dict.fromkeys(found))


# Bill of materials ----------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class Mass:
    """A total mass that says how much of it is missing."""

    known_kg: float
    unknown: tuple[str, ...]  # one path for each part instance with no known mass
    status: str  # of the known part: no better than its weakest value

    @classmethod
    def of(cls, lines: Iterable[tuple[Sourced, Sequence[str]]]) -> Mass:
        """Add up (mass of one, paths of every instance)."""
        known, unknown, used = 0.0, [], []
        for mass, paths in lines:
            if mass.value is None:
                unknown += paths
            else:
                known += mass.value * len(paths)
                used.append(mass)
        return cls(round(known, 6), tuple(sorted(unknown)), weakest(*used).value if used else UNKNOWN)

    @property
    def is_complete(self) -> bool:
        return not self.unknown

    def describe(self) -> str:
        n = len(self.unknown)
        missing = f", plus {n} part{'s' if n != 1 else ''} whose mass is unknown" if n else ""
        return f"{self.known_kg:.3f} kg{missing}"

    def to_dict(self) -> dict[str, Any]:
        return {
            "known_kg": self.known_kg, "status": self.status, "complete": self.is_complete,
            "mass_unknown": list(self.unknown),
        }  # fmt: skip


@dataclass(frozen=True, slots=True)
class BomLine:
    """One part number and every place it is used."""

    key: str
    origin: Origin
    name: str
    quantity: int
    used_in: tuple[str, ...]  # path of every instance
    shop_numbers: tuple[str, ...]  # made and printed parts
    component_id: str | None
    order_number: str | None  # None when it is not known
    variant: str  # the size, for bought parts whose order number does not say it
    manufacturer: str
    material: str
    unit_mass: Sourced  # kg
    price: Price | None
    geometry: Representation
    notes: tuple[str, ...]
    part: Part = field(repr=False, compare=False)

    @property
    def comes_with_another_part(self) -> bool:
        """A moving piece of a bought unit, drawn by itself so that it can move, such as a swerve wheel.

        The unit's own line has its mass, order number and price, so nothing is ordered for this one.
        """
        return bool(self.part.comes_with)

    @property
    def total_mass_kg(self) -> float | None:
        return None if self.unit_mass.value is None else self.unit_mass.value * self.quantity

    def to_dict(self) -> dict[str, Any]:
        ordered = self.origin is Origin.BOUGHT and not self.comes_with_another_part
        price = self.price
        return {
            "section": self.origin.value,
            "quantity": self.quantity,
            "quantity_is_for": robots_text(1),
            "name": self.name,
            "shop_number": " / ".join(self.shop_numbers),
            "order_number": (self.order_number or UNKNOWN) if ordered else "",
            "component_id": self.component_id or "",
            "variant": self.variant,
            "manufacturer": self.manufacturer,
            "material": self.material,
            "unit_mass_kg": _rounded(self.unit_mass.value),
            "total_mass_kg": _rounded(self.total_mass_kg),
            "mass_status": self.unit_mass.status.value,
            "pack_size": (price.pack if price and price.pack_known else UNKNOWN) if ordered else "",
            "pack_price_low": (price.low if price else UNKNOWN) if ordered else "",
            "pack_price_high": (UNKNOWN if price is None or price.high is None else price.high)
            if ordered
            else "",
            "currency": price.currency if price else "",
            "geometry": self.geometry.value,
            "key": self.key,
            "used_in": list(self.used_in),
            "notes": list(self.notes),
        }


@dataclass(frozen=True, slots=True)
class Bom:
    """The bill of materials. ``lines`` are sorted by section and then name."""

    assembly: str
    lines: tuple[BomLine, ...]
    settings: str = ""  # the settings of the design that somebody changed, for every list
    current_limits: tuple[tuple[str, float], ...] = ()  # path of each motor, and the A that the code must set
    no_limit: tuple[str, ...] = ()  # motors for which the design gives none

    def section(self, *origins: Origin) -> tuple[BomLine, ...]:
        return tuple(line for line in self.lines if line.origin in origins)

    @property
    def made(self) -> tuple[BomLine, ...]:
        return self.section(Origin.MADE)

    @property
    def printed(self) -> tuple[BomLine, ...]:
        return self.section(Origin.PRINTED)

    @property
    def bought(self) -> tuple[BomLine, ...]:
        return self.section(Origin.BOUGHT)

    @property
    def reference(self) -> tuple[BomLine, ...]:
        """Things that are drawn but are not part of the robot."""
        return self.section(Origin.REFERENCE)

    @property
    def on_robot(self) -> tuple[BomLine, ...]:
        return self.section(Origin.MADE, Origin.PRINTED, Origin.BOUGHT)

    def mass(self) -> Mass:
        """Everything on the robot, without reference parts."""
        return Mass.of((line.unit_mass, line.used_in) for line in self.on_robot)

    def mass_by_subsystem(self, depth: int = 1) -> dict[str, Mass]:
        """Mass of each top-level subassembly. ``depth=2`` splits each of those once more."""
        groups: dict[str, list[tuple[Sourced, list[str]]]] = {}
        for line in self.on_robot:
            places: dict[str, list[str]] = {}
            for path in line.used_in:
                places.setdefault(subsystem(path, depth), []).append(path)
            for name, paths in places.items():
                groups.setdefault(name, []).append((line.unit_mass, paths))
        return {name: Mass.of(groups[name]) for name in sorted(groups)}

    def cost(self) -> Cost:
        """What it costs to buy every bought part new, in whole packs. Raw stock is not included."""
        packs: dict[tuple[str, ...], tuple[str, int, Price | None]] = {}
        for line in self.bought:
            if line.comes_with_another_part:
                continue
            name, count, price = packs.get(identity(line), (line.name, 0, line.price))
            packs[identity(line)] = (name, count + line.quantity, price)
        return Cost.of(packs.values())

    def to_dict(self) -> dict[str, Any]:
        bought = self.bought
        return {
            "assembly": self.assembly,
            "built_with": self.settings,
            "quantities_are_for": robots_text(1),
            "units": {"mass": "kg", "length": "mm"},
            "current_limits_a": dict(self.current_limits),
            "current_limit_unknown": list(self.no_limit),
            "mass": self.mass().to_dict(),
            "mass_by_subsystem": {name: m.to_dict() for name, m in self.mass_by_subsystem().items()},
            "cost_to_buy_everything": self.cost().to_dict(),
            "order_number_unknown": sorted(
                {b.name for b in bought if b.order_number is None and not b.comes_with_another_part}
            ),
            **{
                origin.value: [
                    {k: v for k, v in line.to_dict().items() if k != "section"}
                    for line in self.section(origin)
                ]
                for origin in SECTIONS
            },
        }

    def save(self, path: Path) -> Path:
        """Write ``.csv`` (one row for each line) or ``.json`` (totals as well)."""
        rows = [line.to_dict() for line in self.lines]
        return save_table(path, built_with(self.settings, rows), self.to_dict)


def build_bom(assembly: Assembly, *, currency: str = "CAD", settings: str = "") -> Bom:
    """Count every part in the assembly. ``currency`` is preferred where the catalog has a choice.

    ``settings`` are those of the design that somebody changed, such as ``length=12in``.
    """
    groups: dict[tuple[Origin, str], list[Placed]] = {}
    for placed in assembly.parts():
        groups.setdefault((placed.part.origin, _line_key(placed.part)), []).append(placed)
    lines = [_line(group, currency) for group in groups.values()]
    lines.sort(key=lambda b: (SECTIONS.index(b.origin), b.name, b.order_number or "", b.variant, b.key))
    return Bom(assembly.name, tuple(lines), settings, *current_limits(assembly))


def _line_key(part: Part) -> str:
    """Equal for parts on one line. An estimate never shares the line of a real part of the same shape."""
    return f"{part.key}-estimate" if is_estimate(part) else part.key


def current_limits(assembly: Assembly) -> tuple[tuple[tuple[str, float], ...], tuple[str, ...]]:
    """The current limit in A of each motor, by its path, and the motors for which the design gives none."""
    found = {p.path: p.part for p in assembly.parts() if hasattr(p.part, "current_limit_a")}
    limits = {path: getattr(motor, "current_limit_a", None) for path, motor in found.items()}
    given = tuple((path, float(amps)) for path, amps in limits.items() if amps is not None)
    return given, tuple(path for path, amps in limits.items() if amps is None)


SET_LIMITS = "Set these current limits in the robot code"


def limit_lines(limits: Sequence[tuple[str, float]], none: Sequence[str]) -> list[str]:
    """One line for each motor, for a list under :data:`SET_LIMITS`."""
    out = [f"{path}: {amps:g} A" for path, amps in limits]
    return [*out, *(f"{path}: the design gives no limit. Ask a mentor before it runs" for path in none)]


def _line(group: list[Placed], currency: str) -> BomLine:
    part = group[0].part
    base = part.base if isinstance(part, Mirrored) else part
    names = sorted({_name(p.part) for p in group})
    notes: list[str] = []
    order_number, variant, manufacturer, price = None, "", "", None
    if isinstance(base, BoughtPart):
        order_number, manufacturer = base.order_number, base.component.record.manufacturer
        # A row without a number of its own shares the number of its family, so it has to name its size.
        if not order_number or (base.option and not base.option.get("part_number")):
            variant = variant_of(base)
        price = price_of(base.component_id, base.order_number, row=base.option, currency=currency)
        if isinstance(part, Mirrored) and not by_length(base):
            same = " ".join(filter(None, (order_number or base.component_id, variant)))
            variant = f"mirror image of {same}"
            notes.append("check that this hand is sold")
            order_number, price = None, None
        if by_length(base):
            length = run_length(base)
            total = f"{length * len(group) / 1000:.2f} m in all" if length else "the quantity is pieces"
            notes.append(f"{total}; sold by length, so check what one roll gives")
            if price:  # pieces times the price of a roll would mean nothing
                notes.append(f"one length or roll costs {price.low:.2f} {price.currency} or more")
                price = None
        elif getattr(base, "sold", True) is False:
            notes.append("the supplier does not list this size; choose one that is sold")
        elif price and price.note:
            notes.append(f"price: {price.note}")
        if warning := supply_warning(base.component_id, base.option, price):
            notes.append(f"may not be for sale: {warning}")
        notes += [f"not published: {g}" for g in base.guesses()]
    shop = {shop_number(p.part) for p in group} - {""}
    if len(names) > 1:
        notes.append(f"also called {', '.join(names[1:])}")
    mass = unit_mass(part)
    if not mass.value:
        notes.append(f"mass: {mass.note or 'not known'}")
    limits = {p.path: amps for p in group if (amps := getattr(p.part, "current_limit_a", None)) is not None}
    notes += [f"current limit to set in the robot code: {amps:g} A, {path}" for path, amps in limits.items()]
    return BomLine(
        key=_line_key(part),
        origin=part.origin,
        name=names[0],
        quantity=len(group),
        used_in=tuple(sorted(p.path for p in group)),
        shop_numbers=tuple(sorted(shop)),
        component_id=part.catalog_id,
        order_number=order_number,
        variant=variant,
        manufacturer=manufacturer,
        material=str(getattr(base, "material", "") or ""),
        unit_mass=mass,
        price=price,
        geometry=part.representation(LOD.MECHANICAL),
        notes=tuple(notes),
        part=part,
    )


def _name(part: Part) -> str:
    """The description, with the length of a bought shaft that does not say it."""
    base = part.base if isinstance(part, Mirrored) else part
    text, long = part.description, getattr(base, "option", {}).get("length_in")
    if "shaft" in text.lower() and isinstance(long, (int, float)) and f"{long:g} in" not in text:
        return f"{text}, {long:g} in long"
    return text


def is_estimate(part: Part) -> bool:
    """Whether the design says that nobody may cut this part yet, because its size is only an estimate.

    It says so with a field ``estimate`` on the part, or in its name.
    """
    base = part.base if isinstance(part, Mirrored) else part
    return any(getattr(p, "estimate", False) or DO_NOT_CUT in p.name.upper() for p in (part, base))


def saw_length(part: MadePart) -> float:
    """How long to saw a part: longer than the finished one when the lathe faces its ends afterwards."""
    turned = any(getattr(part, end, None) for end in ("start_turn", "end_turn", "start_tap", "end_tap"))
    stock = part.stock()
    return float(stock["length"]) + (FACING_MM if turned or stock["form"] == "round bar" else 0.0)


def unit_mass(part: Part) -> Sourced:
    """The mass of one part in kg, or unknown. A part that cannot be drawn yet has an unknown mass."""
    base = part.base if isinstance(part, Mirrored) else part
    try:
        return base.mass() if isinstance(base, BoughtPart) else base.mass_properties().mass
    except MissingDataError as missing:
        return Sourced.unknown(str(missing))


def variant_of(part: BoughtPart) -> str:
    """The size of a bought part, such as ``10-32 x 1 in``, from the parameters that say what to buy.

    Written like this under ``variants`` in the inventory, it names this very size. A parameter that only
    says how a design uses the part, such as how far a sensor must see, has ``metadata={"buy": False}``.
    """
    if by_length(part):
        return ""  # cut from a roll, so every length is the same purchase
    skip = NOT_A_SIZE | SAID_BY_THE_ENTRY.get(part.component.category, frozenset())
    found = {
        f.name: getattr(part, f.name)
        for f in dataclasses.fields(part)
        if f.metadata.get("key", True) and f.metadata.get("buy", True) and f.name not in skip
    }
    first = str(found.get("thread") or found.get("shoulder") or "")
    metric = first.startswith("M") or "mm" in first
    size = [first] if first else []
    if isinstance(length := found.get("length"), (int, float)):
        size.append(_length_text(length, metric))
    rest = [
        _in_words(name, value, metric)
        for name, value in found.items()
        if name not in {"thread", "shoulder", "length"} and isinstance(value, (bool, int, float, str))
    ]
    return ", ".join(filter(None, [" x ".join(size), *rest]))


_PLAIN = frozenset({"size", "bore", "material", "durometer", "style", "kind"})  # clear without their names


def _in_words(name: str, value: bool | float | str, metric: bool) -> str:
    label = name.replace("_", " ")
    if isinstance(value, bool):
        return label if value else f"not {label}"
    if isinstance(value, str):
        return value if name in _PLAIN or not value else f"{label} {value}"
    return f"{value} {label}" if isinstance(value, int) else f"{label} {_length_text(value, metric)}"


def _length_text(length: float, metric: bool) -> str:
    """Inches as bags of screws are labelled, such as ``1-1/4 in``, when it is a sixty-fourth; else mm."""
    exact = Fraction(round(to_inch(length) * 64), 64)
    if metric or abs(inch(float(exact)) - length) > 0.01:
        return f"{length:g} mm"
    whole, rest = divmod(exact, 1)
    return f"{'-'.join(str(n) for n in (whole, rest) if n) or 0} in"


def run_length(part: Part) -> float | None:
    """The length in mm cut from a roll, such as for a wire or a chain, or None for anything else."""
    length = getattr(part, "length", None)
    if callable(length) and not getattr(part, "ready_made", ""):  # a network cable is one piece
        return float(cast(Any, length)()) * int(getattr(part, "conductors", 1))
    along = getattr(part, "nominal_length", length)
    rolled = isinstance(part, BoughtPart) and part.component.category in SOLD_BY_LENGTH
    return float(along) if rolled and isinstance(along, (int, float)) else None


def by_length(part: Part) -> bool:
    """Whether a bought part is cut from something sold by the metre, foot or roll."""
    if run_length(part) is not None:
        return True
    if not isinstance(part, BoughtPart) or part.component.category not in SOLD_BY_LENGTH:
        return False
    # A connecting link is filed with the chain, but its row names it. A turnbuckle has a mass and no length.
    values = part.component.record.values
    return not part.option.get("item") and ("mass" not in values or "length" in values)


def identity(line: BomLine) -> tuple[str, ...]:
    """What makes two lines the same purchase, even when they are bent or stretched differently."""
    return (line.component_id or line.key, plain_number(line.order_number or ""), line.variant)


def robots_text(robots: int) -> str:
    """What the quantities in a list are for."""
    return "1 robot" if robots == 1 else f"{robots} robots"


def subsystem(path: str, depth: int = 1) -> str:
    """The subassembly a part belongs to: ``"intake/roller/shaft"`` is in ``"intake"``."""
    groups = path.split("/")[:-1][:depth]
    return "/".join(groups) or "(top level)"


# Hardware list --------------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class HardwareLine:
    """One size of screw, nut, washer, insert or spacer, counted over the whole assembly."""

    kind: str
    thread: str  # "10-32", or "" when the catalog does not say
    diameter_mm: float | None
    length_mm: float | None
    style: str  # the head or nut type
    order_number: str | None
    quantity: int
    by_subsystem: tuple[tuple[str, int], ...]
    robots: int = 1

    def to_dict(self) -> dict[str, Any]:
        return {
            "kind": self.kind,
            "thread": self.thread or UNKNOWN,
            "diameter_mm": _rounded(self.diameter_mm, 3),
            "length_in": "" if self.length_mm is None else round(to_inch(self.length_mm), 4),
            "length_mm": "" if self.length_mm is None else round(self.length_mm, 3),
            "style": self.style,
            "order_number": self.order_number or UNKNOWN,
            "quantity": self.quantity,
            "quantity_is_for": robots_text(self.robots),
            "used_in": [f"{name}: {n}" for name, n in self.by_subsystem],
        }


@dataclass(frozen=True, slots=True)
class HardwareList:
    assembly: str
    lines: tuple[HardwareLine, ...]
    settings: str = ""

    def save(self, path: Path) -> Path:
        rows = built_with(self.settings, [line.to_dict() for line in self.lines])
        return save_table(path, rows, lambda: {"assembly": self.assembly, "hardware": rows})


def hardware_list(design: Assembly | Bom, *, robots: int = 1) -> HardwareList:
    """Every fastener to buy, sorted by diameter, thread, length and type, for one order and one parts tray.

    Screws that come fitted to a bought unit are left out. The screws of a roller hub are in: they come loose
    in its kit, and the drawing does not show them because the maker does not say where they go.
    """
    from frccad.catalog.registry import component

    groups: dict[tuple[Any, ...], tuple[BomLine, Counter[str]]] = {}
    for line in _bom(design).bought:
        if line.component_id is None or component(line.component_id).category not in HARDWARE:
            continue
        if line.comes_with_another_part:
            continue
        key = (*identity(line), *_thread_and_length(line))
        _, where = groups.setdefault(key, (line, Counter()))
        where.update(subsystem(path) for path in line.used_in)
    lines = []
    for line, where in groups.values():
        assert line.component_id is not None
        found = component(line.component_id)
        thread, length = _thread_and_length(line)
        places = tuple((name, n * robots) for name, n in sorted(where.items()))
        lines.append(
            HardwareLine(
                found.category, thread, _major_diameter(thread), length, found.name, line.order_number,
                where.total() * robots, places, robots,
            )
        )  # fmt: skip
    lines += _hub_screws(_bom(design), robots)
    lines.sort(
        key=lambda h: (
            h.diameter_mm is None, h.diameter_mm or 0, h.thread, h.kind, h.style, h.length_mm or 0,
            h.order_number or "",
        )
    )  # fmt: skip
    return HardwareList(_bom(design).assembly, tuple(lines), _bom(design).settings)


def _hub_screws(bom: Bom, robots: int) -> list[HardwareLine]:
    """The two screws that hold each roller hub in its tube, from what its maker says about the kit."""
    out = []
    for hub, line in hubs_of(bom):
        screws = hub_screws(hub)
        style = "button head screws, from the kit of the hub"
        if screws.buy:
            style = "button head screws for the hub of the drum. Those in its kit are too long, so get these"
        places = Counter(subsystem(path) for path in line.used_in)
        out.append(
            HardwareLine(
                "fastener", screws.thread, _major_diameter(screws.thread), screws.length, style, None,
                2 * line.quantity * robots,
                tuple((name, 2 * n * robots) for name, n in sorted(places.items())), robots,
            )
        )  # fmt: skip
    return out


@dataclass(frozen=True, slots=True)
class HubScrews:
    """The two screws that hold one roller hub in its tube. Every paper takes its words from here."""

    words: str  # "two 10-32 x 3/8 in button head screws from its kit, through 13/64 in holes in the tube"
    thread: str  # "" when the maker does not say it in a way that can be read here
    length: float | None  # mm
    buy: Screw | None = None  # None when those in the kit of the hub fit


def hub_screws(hub: RollerHub) -> HubScrews:
    """What holds a hub in its tube, from what its maker says about the kit.

    In the drum of a winch the screws of the kit would reach the shaft. The longest one that a maker lists and
    that does not reach it takes their place.
    """
    from frccad.generators.winch import DrumHub

    words = hub.component.text("tube_screws") or "the screws of its kit"
    said = re.match(r"two (\S+) x (\S+) in button head screws from its kit, (through .+)$", words)
    if said is None:
        return HubScrews(words, "", None)
    thread, size, where = said.groups()
    if not isinstance(hub, DrumHub):
        return HubScrews(words, thread, inch(float(Fraction(size))))
    most = math.floor(to_inch(hub.longest_screw) * 16)
    fits = [n for n in Screw.lengths(thread, "button") if n <= inch(most / 16) + 0.01]
    if not fits:
        raise MissingDataError(f"a {thread} button head screw no longer than {most}/16 in", "catalog")
    screw = Screw(thread=thread, length=fits[-1], head="button")
    words = (
        f"two {screw.description}s, {where}. Do not use the {size} in screws from its kit: longer than "
        f"{Fraction(most, 16)} in, they reach the shaft"
    )
    return HubScrews(words, thread, screw.length, screw)


def hubs_of(bom: Bom) -> list[tuple[RollerHub, BomLine]]:
    found = [(line.part.base if isinstance(line.part, Mirrored) else line.part, line) for line in bom.bought]
    return [(hub, line) for hub, line in found if isinstance(hub, RollerHub)]


def _thread_and_length(line: BomLine) -> tuple[str, float | None]:
    """From the part's own parameters first, then from its catalog row."""
    part = line.part.base if isinstance(line.part, Mirrored) else line.part
    assert isinstance(part, BoughtPart)
    row = part.option or chosen_row(part.component_id, part.order_number)
    own = (getattr(part, "thread", None), getattr(part, "size", None), row.get("thread"), row.get("size"))
    thread = next((str(v) for v in own if isinstance(v, (str, int)) and v), "")
    length = getattr(part, "length", None)
    if isinstance(length, (int, float)):
        return thread, float(length)
    for name, factor in (("length_mm", 1.0), ("length_in", 25.4), ("width_in", 25.4)):
        if isinstance(row.get(name), (int, float)):
            return thread, row[name] * factor
    nested = row.get("length")
    if isinstance(nested, dict) and isinstance(nested.get("value"), (int, float)):
        from frccad.units import to_internal

        return thread, to_internal(nested["value"], nested.get("unit", ""), "length")
    return thread, None


def _major_diameter(thread: str) -> float | None:
    """Nominal diameter from the catalog's thread tables."""
    from frccad.catalog.registry import catalog

    for table, name, factor in (
        ("generic.thread-and-hole-table-inch", "major_dia_in", 25.4),
        ("generic.thread-and-hole-table-metric", "major_dia_mm", 1.0),
    ):
        found = catalog().get(table)
        for row in found.record.options if found else []:
            if thread and str(row.get("thread")) == thread and isinstance(row.get(name), (int, float)):
                return row[name] * factor
    return None


# Cut list -------------------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class Piece:
    """One part to cut. ``length`` is what to saw, over everything, long point to long point."""

    label: str
    length: float
    width: float | None  # sheet blanks only
    quantity: int
    ends: str  # "square", or the miter at each end and where its long point is
    used_in: tuple[str, ...]
    finished: float  # after the lathe has faced the ends; else the same as ``length``
    estimate: bool = False  # nobody may cut it yet, so it is on no bar


@dataclass(frozen=True, slots=True)
class Bar:
    """One bar from the rack, in the order to cut it."""

    pieces: tuple[tuple[str, float], ...]  # (label, length)
    offcut: float


@dataclass(frozen=True, slots=True)
class StockCuts:
    """Everything cut from one kind of stock."""

    stock_id: str  # use this id in team/inventory.csv to record bars on the rack
    label: str
    bar_length: float | None  # None when the team profile does not list this stock, or it is sheet
    pieces: tuple[Piece, ...]
    bars: tuple[Bar, ...]
    too_long: tuple[str, ...]
    notes: tuple[str, ...]
    size: str = ""  # of the section, such as "0.75 x 0.625 in"

    @property
    def total_length(self) -> float:
        return sum(p.length * p.quantity for p in self.pieces)


@dataclass(frozen=True, slots=True)
class CutList:
    assembly: str
    kerf_mm: float
    stock: tuple[StockCuts, ...]
    assumptions: tuple[str, ...]
    robots: int = 1
    settings: str = ""

    def _rows(self) -> list[dict[str, Any]]:
        rows = []
        for s in self.stock:
            ends = {p.label: p for p in s.pieces}
            cuts = [(n, i, bar) for n, bar in enumerate(s.bars, 1) for i in range(len(bar.pieces))]
            for n, i, bar in cuts:
                label, length = bar.pieces[i]
                last = i == len(bar.pieces) - 1
                rows.append(_cut_row(s, f"{n}", i + 1, ends[label], length, 1, bar.offcut if last else None))
            loose = [p for p in s.pieces if not p.estimate and (not s.bars or p.label in s.too_long)]
            rows += [_cut_row(s, "not nested", "", p, p.length, p.quantity, None) for p in loose]
        for s in self.stock:
            for p in s.pieces:
                if p.estimate:  # last, and without a size that somebody could cut
                    row = _cut_row(s, "do not cut yet", "", p, p.length, p.quantity, None)
                    sizes = dict.fromkeys(("length_in", "length_mm", "finished_in", "width_in", "ends"), "")
                    rows.append(row | sizes | {"notes": ["its size is only an estimate; settle it first"]})
        for row in rows:
            row["quantity_is_for"] = robots_text(self.robots)
        return built_with(self.settings, rows)

    def to_dict(self) -> dict[str, Any]:
        return {
            "assembly": self.assembly,
            "built_with": self.settings,
            "quantities_are_for": robots_text(self.robots),
            "kerf_mm": self.kerf_mm,
            "reserve_on_each_bar_mm": BAR_RESERVE_MM,
            "assumptions": list(self.assumptions),
            "stock": [
                {
                    "stock_id": s.stock_id,
                    "stock": s.label,
                    "bar_length_mm": s.bar_length,
                    "bars": len(s.bars) if s.bars else None,
                    "total_length_mm": round(s.total_length, 3),
                    "too_long": list(s.too_long),
                    "notes": list(s.notes),
                }
                for s in self.stock
            ],
            "cuts": self._rows(),
        }

    def save(self, path: Path) -> Path:
        return save_table(path, self._rows(), self.to_dict)


def _cut_row(
    s: StockCuts, bar: str, order: int | str, p: Piece, length: float, quantity: int, offcut: float | None
) -> dict[str, Any]:
    return {
        "stock": s.label,
        "stock_id": s.stock_id,
        "bar": bar,
        "cut": order,
        "part": p.label,
        "quantity": quantity,
        "length_in": round(to_inch(length), 3),
        "length_mm": round(length, 2),
        "finished_in": round(to_inch(p.finished), 3),
        "width_in": "" if p.width is None else round(to_inch(p.width), 3),
        "ends": p.ends,
        "offcut_in": "" if offcut is None else round(to_inch(offcut), 3),
        "used_in": list(p.used_in),
        "notes": list(s.notes),
    }


def cut_list(
    design: Assembly | Bom,
    *,
    team: TeamProfile | None = None,
    kerf_mm: float | None = None,
    robots: int = 1,
) -> CutList:
    """Every made part, arranged on bars from the team's rack.

    Long pieces go first, each into the fullest bar that still has room. Each bar loses one saw kerf
    to square its end and one after each piece. ``kerf_mm`` is the width of the saw cut; without it the
    team profile's ``limits.saw_kerf_mm`` is used, then an assumed value that the result reports.
    ``robots`` cuts the pieces of several robots from shared bars.

    Pieces that share a bar leave ``BAR_RESERVE_MM`` of it. A bar can be a little short, and a cut can go
    wrong. A part whose name says ``DO NOT CUT`` is on no bar.
    """
    team = team or load_profile()
    bom, assumptions = _bom(design), []
    if kerf_mm is None:
        known = team.limits.get("saw_kerf_mm")
        kerf_mm = known.value if known else ASSUMED_KERF_MM
        if known is None or not known.confirmed:
            assumptions.append(f"saw kerf {kerf_mm:g} mm is assumed; measure the blade and pass kerf_mm")
    groups: dict[tuple[str, str], list[tuple[BomLine, dict[str, Any]]]] = {}
    for line in bom.made:
        part = line.part.base if isinstance(line.part, Mirrored) else line.part
        if isinstance(part, MadePart):
            stock = part.stock()
            groups.setdefault((stock_id(stock), stock_label(stock)), []).append((line, stock))
    out = []
    for id, label in sorted(groups):
        lines = groups[id, label]
        bar, notes = _rack(lines[0][1], team)
        assumptions += [f"{label}: {n}" for n in notes if "not confirmed" in n]
        out.append(_nest(id, lines, bar, notes, kerf_mm, robots))
    if any(len(b.pieces) > 1 for s in out for b in s.bars):
        assumptions.append(
            f"at least {to_inch(BAR_RESERVE_MM):g} in of every bar that is shared stays unused, as a reserve"
        )
    return CutList(bom.assembly, kerf_mm, tuple(out), tuple(assumptions), robots, bom.settings)


_SHORT = {"rectangular tube": "tube", "hex shaft": "hex", "rounded hex shaft": "rounded-hex"}


def stock_id(stock: Mapping[str, Any]) -> str:
    """The inventory id of raw stock, such as ``stock.tube-1x2x0.125-6061-t6``. Sizes are in inches.

    Material bought as a catalog product, such as roller tube, keeps its catalog id.
    """
    if stock.get("catalog_id"):  # a bought tube has its own catalog entry
        return str(stock["catalog_id"])
    form = str(stock["form"])
    parts = [_SHORT.get(form, form), "x".join(_section(stock)), _alloy(stock)]
    return RAW_STOCK + _slug("-".join(p for p in parts if p))


def stock_label(stock: Mapping[str, Any]) -> str:
    """Raw stock in words: ``"1 x 2 x 0.125 in 6061-T6 rectangular tube"``."""
    size = _size_text(stock)
    product = f"({stock['catalog_id']})" if stock.get("catalog_id") else ""
    return " ".join(p for p in (size, _alloy(stock), str(stock["form"]), product) if p)


def _size_text(stock: Mapping[str, Any]) -> str:
    sizes = _section(stock)
    return f"{' x '.join(sizes)} in" if sizes else ""


def _alloy(stock: Mapping[str, Any]) -> str:
    """The material in shop words: ``generic.aluminum-6061-t6`` and ``6061-T6`` are the same bar."""
    text = str(stock.get("material", ""))
    found = re.search(r"\b\d{4}-[THO]\d*\b", text, re.IGNORECASE)
    return found[0].upper() if found else text


def _section(stock: Mapping[str, Any]) -> list[str]:
    """The sizes that say which bar or sheet to take, in inches. Cut sizes are left out."""
    if stock["form"] == "rectangular tube":
        return [*map(_inches, sorted((stock["width"], stock["height"]))), _inches(stock["wall"])]
    if stock["form"] == "sheet":
        return [_inches(stock["thickness"])]
    other = {k: v for k, v in stock.items() if k not in {"form", "material", "length", "catalog_id"}}
    return [_inches(v) if isinstance(v, (int, float)) else str(v) for v in other.values()]


def _inches(length_mm: Any) -> str:
    return f"{round(to_inch(float(length_mm)), 4):g}"


def _slug(text: str) -> str:
    return re.sub(r"[^a-z0-9.]+", "-", text.lower()).strip("-")


_NOT_LISTED = "not in the team profile's stock, so it is listed without nesting"


def _rack(stock: Mapping[str, Any], team: TeamProfile) -> tuple[float | None, list[str]]:
    """(bar length in mm or None, notes) from the team profile."""
    form, material = stock["form"], _alloy(stock)
    if form == "sheet":
        return None, _sheet_notes(stock["thickness"], material, team)
    if stock.get("catalog_id"):
        return _sold_length(str(stock["catalog_id"]))
    found = None
    if form == "rectangular tube":
        found = team.tube_stock(stock["width"], stock["height"], stock["wall"])
    elif form == "hex shaft":
        shafts = team.stock.hex_shaft
        found = next((s for s in shafts if abs(inch(s.across_flats_in) - stock["across_flats"]) < 0.05), None)
    if found is None:
        return None, [_NOT_LISTED]
    if found.material.lower() != material.lower():
        return None, [f"the profile lists this size in {found.material}, not {material}; {_NOT_LISTED}"]
    bar = inch(found.length_in)
    if found.confirmed:
        return bar, []
    return bar, [f"bar length {found.length_in:g} in and alloy are not confirmed by the team"]


def _sold_length(catalog_id: str) -> tuple[float | None, list[str]]:
    from frccad.catalog.registry import component

    sold = component(catalog_id).value("length").value
    if sold is None:
        return None, ["the catalog does not say how long this is sold, so it is listed without nesting"]
    return sold, [f"sold {to_inch(sold):g} in long, from the catalog"]


def _sheet_notes(thickness: float, material: str, team: TeamProfile) -> list[str]:
    plastic = "polycarbonate" in material.lower()
    listed = team.stock.polycarbonate if plastic else team.stock.aluminum_sheet
    same = [s for s in listed if abs(inch(s.thickness_in) - thickness) < 0.05]
    if not same:
        return [f"this thickness is {_NOT_LISTED}"]
    notes = ["the profile gives no sheet size, so blanks are listed but not nested"]
    return notes if same[0].confirmed else [*notes, "thickness not confirmed by the team"]


def _nest(
    id: str,
    lines: list[tuple[BomLine, dict[str, Any]]],
    bar: float | None,
    notes: list[str],
    kerf: float,
    robots: int,
) -> StockCuts:
    names = Counter(_piece_label(line) for line, _ in lines)
    pieces = []
    for line, stock in lines:
        label = _piece_label(line)
        if names[label] > 1:  # two parts with one name must not be mixed up on the bench
            label = f"{label} [{line.key[:6]}]"
        width = float(stock["width"]) if stock["form"] == "sheet" else None
        base = line.part.base if isinstance(line.part, Mirrored) else line.part
        assert isinstance(base, MadePart)
        pieces.append(
            Piece(
                label, saw_length(base), width, line.quantity * robots, _ends(line.part), line.used_in,
                float(stock["length"]), is_estimate(line.part),
            )
        )  # fmt: skip
    pieces.sort(key=lambda p: (-p.length, p.label))
    bars: list[list[tuple[str, float]]] = []
    ends_at: list[float] = []  # where the last cut on each bar finishes
    too_long = []
    for p in pieces if bar is not None else []:
        assert bar is not None
        if p.estimate:
            continue
        whole = abs(p.length - bar) < 0.01  # used as it comes, with no cuts
        if p.length + kerf > bar and not whole:
            too_long.append(p.label)
            continue
        for _ in range(p.quantity):
            most = bar - p.length - kerf - BAR_RESERVE_MM + 1e-6  # the cut after this piece takes its share
            room = [i for i, end in enumerate(ends_at) if end <= most]
            if room:
                i = max(room, key=lambda i: (ends_at[i], -i))
            else:
                i = len(bars)
                bars.append([])
                ends_at.append(0.0 if whole else kerf)
            bars[i].append((p.label, p.length))
            ends_at[i] += p.length + kerf
    finished = tuple(
        Bar(tuple(cut), max(0.0, (bar or 0) - end)) for cut, end in zip(bars, ends_at, strict=True)
    )
    tight = [b for b in finished if b.offcut < BAR_RESERVE_MM and b.pieces[0][1] < (bar or 0) - 0.01]
    if tight:
        words = ", ".join(dict.fromkeys(b.pieces[0][0] for b in tight))
        notes = [*notes, f"measure the bar first, because hardly anything is left over: {words}"]
    if too_long:
        notes = [*notes, f"longer than the bar: {', '.join(too_long)}"]
    return StockCuts(
        id, stock_label(lines[0][1]), bar, tuple(pieces), finished, tuple(too_long), tuple(notes),
        _size_text(lines[0][1]),
    )  # fmt: skip


def _piece_label(line: BomLine) -> str:
    return f"{' / '.join(line.shop_numbers)} {line.name}".strip()


# For a miter seen on the first face: the sides its long point can be on, for a positive and a negative angle.
_LONG_POINT = {"top": ("right", "left"), "left": ("bottom", "top")}


def _ends(part: Part) -> str:
    """How to cut both ends. The long point says which way to tilt the saw."""
    base: Any = part.base if isinstance(part, Mirrored) else part
    if not any(cut and cut.angle for cut in (_cut(base, "start"), _cut(base, "end"))):
        return "square"
    try:
        tube: Any = made(part)
    except MissingDataError as missing:
        return f"mitered, but the angles are not known here: {missing}"
    start, end = _cut(tube, "start"), _cut(tube, "end")
    out = [f"{cut.end} {abs(cut.angle):g} deg miter across the {cut.face} face, long point on the "
           f"{_long_point(cut)}" for cut in (start, end) if cut and cut.angle]  # fmt: skip
    if start and end and start.angle and end.angle and start.face == end.face:
        if _long_point(start) == _long_point(end):
            out.append(f"both long points are on the {_long_point(start)}, so the cuts lean opposite ways")
        else:
            across = tube.width if start.face == "top" else tube.height
            faces = [
                f"{_long_point(cut)} {to_inch(tube.length - _setback(across, other)):.3f} in"
                for cut, other in ((start, end), (end, start))
            ]
            lean = "are parallel" if abs(abs(start.angle) - abs(end.angle)) < 1e-6 else "lean the same way"
            out.append(f"the cuts {lean}, so no face has the full length: {', '.join(faces)}")
    return "; ".join([*out, "the length is from long point to long point"])


def _cut(part: Any, end: str) -> EndCut | None:
    return getattr(part, f"{end}_cut", None)


def _long_point(cut: EndCut) -> str:
    return _LONG_POINT[cut.face][0 if cut.angle > 0 else 1]


def _setback(across: float, cut: EndCut) -> float:
    """How far the short side of a miter is behind its long point."""
    return across * math.tan(math.radians(abs(cut.angle)))


# Print list -----------------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class PrintLine:
    name: str
    shop_numbers: tuple[str, ...]
    quantity: int
    material: str
    volume_cm3: float | None  # of the solid shape; infill and supports are not known here
    mass: Sourced  # kg
    size: tuple[float, float, float] | None  # mm, in the part's own axes
    printers: tuple[str, ...]  # printers whose build volume it fits, turned square to the axes
    notes: tuple[str, ...]
    key: str
    robots: int = 1

    def to_dict(self) -> dict[str, Any]:
        return {
            "quantity": self.quantity,
            "quantity_is_for": robots_text(self.robots),
            "name": self.name,
            "shop_number": " / ".join(self.shop_numbers),
            "material": self.material or UNKNOWN,
            "volume_cm3": _rounded(self.volume_cm3, 2),
            "mass_kg": _rounded(self.mass.value),
            "mass_status": self.mass.status.value,
            "size_mm": UNKNOWN if self.size is None else " x ".join(f"{s:.1f}" for s in self.size),
            "fits_printers": list(self.printers),
            "key": self.key,
            "notes": list(self.notes),
        }


@dataclass(frozen=True, slots=True)
class PrintList:
    assembly: str
    lines: tuple[PrintLine, ...]
    settings: str = ""

    def save(self, path: Path) -> Path:
        rows = built_with(self.settings, [line.to_dict() for line in self.lines])
        return save_table(path, rows, lambda: {"assembly": self.assembly, "prints": rows})


def print_list(design: Assembly | Bom, *, team: TeamProfile | None = None, robots: int = 1) -> PrintList:
    """Every printed part with its material, size and the printers it fits."""
    team, bom, out = team or load_profile(), _bom(design), []
    for line in bom.printed:
        notes, size, volume, fits = list(line.notes), None, None, ()
        try:
            low, high = line.part.bounds()
            size = (high[0] - low[0], high[1] - low[1], high[2] - low[2])
            volume = line.part.shape().volume / 1000
        except MissingDataError as missing:
            notes.append(f"cannot be drawn yet: {missing}")
        if size is not None:
            wanted = sorted(size)
            fits = tuple(
                p.name
                for p in team.printers
                if all(a <= b for a, b in zip(wanted, sorted(p.build_mm), strict=True))
            )
            if not fits:
                notes.append("too big for every printer in the team profile; split it or turn it diagonally")
            able = {p.name for p in team.printers if line.material in p.materials}
            if line.material and not able & set(fits) and fits:
                notes.append(f"no printer it fits lists {line.material}")
        if not line.material:
            notes.append("no material chosen")
        out.append(
            PrintLine(
                line.name, line.shop_numbers, line.quantity * robots, line.material, volume, line.unit_mass,
                size, fits, tuple(notes), line.key, robots,
            )
        )  # fmt: skip
    return PrintList(bom.assembly, tuple(out), bom.settings)


# Files ----------------------------------------------------------------------------------------------


def built_with(settings: str, rows: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """The rows with a column that says which settings of the design were changed, when any were."""
    return [{**row, "built_with": settings} for row in rows] if settings else rows


def save_table(path: Path, rows: Sequence[Mapping[str, Any]], document: Callable[[], Any]) -> Path:
    """Write rows as ``.csv``, or the whole document as ``.json``. The same input gives the same bytes."""
    kind = path.suffix.lower()
    if kind == ".json":
        text = json.dumps(document(), indent=2, ensure_ascii=False, allow_nan=False) + "\n"
    elif kind == ".csv":
        out = io.StringIO()
        writer = csv.writer(out, lineterminator="\n")
        writer.writerow(rows[0] if rows else ["nothing in this list"])  # an empty file looks like a failure
        for row in rows:
            writer.writerow("; ".join(map(str, v)) if isinstance(v, list) else v for v in row.values())
        text = out.getvalue()
    else:
        raise ValueError(f"{path.name}: use a .csv or .json file")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8", newline="")
    return path


def _bom(design: Assembly | Bom) -> Bom:
    return build_bom(design) if isinstance(design, Assembly) else design


def _rounded(value: float | None, places: int = 6) -> float | str:
    return UNKNOWN if value is None else round(value, places)
