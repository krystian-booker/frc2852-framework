"""Choosing a belt, chain or gear pair between two shafts, from parts that are really sold.

A roller shaft that should turn half as fast as the shaft that drives it::

    choice = select_drive(
        (0, 0), (120, 40), ratio=2, torque_nm=3, speed_rpm=2000,
        availability=frccad.inventory.availability,
    )
    print(choice.report())
    best = choice.best
    best.new_driven            # where the driven shaft has to go: belts only come in some lengths
    best.driver.part()         # the pulley, ready to put on a shaft
    best.connect(a, p1, p2)    # runs the belt round both, once they are on their shafts
    best.shopping              # component ids and part numbers

Positions are mm in the plane of the belt. ``ratio`` is driver turns for each turn of the driven shaft, so 2
is slower and stronger. ``torque_nm`` and ``speed_rpm`` are at the **driver**.

Rows the catalog marks ``provisional`` are offered but marked: check them with the supplier before you order.
"""

from __future__ import annotations

import math
import re
from collections import Counter
from collections.abc import Callable, Iterable, Iterator, Mapping, Sequence
from dataclasses import dataclass, field, replace
from typing import Any, Literal

from frccad.calc.transmission import (
    CHAIN_CLOSER,
    RT25,
    RT25_GUIDE,
    BeltRating,
    LoopError,
    belt_center_distance,
    belt_tension,
    center_distance_tolerance,
    chain_center_distance,
    chain_length,
    gear_center_distance,
    rate_belt,
    sprocket_pitch_diameter,
    static_tension,
    teeth_in_mesh,
    wrap_angle,
)
from frccad.catalog.registry import CatalogError, Component, component, of_category
from frccad.core.assembly import Assembly, Join, Node
from frccad.core.interfaces import Shaft
from frccad.inventory import Rank
from frccad.parts.belts import belt_around
from frccad.parts.chain import chain_around
from frccad.parts.collars import HALF_HEX, ToothedWheel, bore_texts, read_bore, same_bore
from frccad.parts.gears import Gear, mesh_gears
from frccad.parts.pulleys import Pulley, belt_profile, takes_belt
from frccad.parts.sprockets import Sprocket, chain_standard
from frccad.units import inch
from frccad.values import MissingDataError, Status

Kind = Literal["belt", "chain", "gear"]
Availability = Callable[[str, str | None], float]
type Allowed = Callable[[WheelChoice], bool]

FEW_TEETH, TOO_FEW_TEETH = 6, 3  # Gates derates a belt with fewer in mesh than 6, and rejects under 3
CHAIN_WRAP = 120.0  # degrees: the usual rule for chain
HAND_DRILLED = 0.25  # mm: how far off a hole drilled by hand to a centre punch can easily be. Our estimate.
GEAR_CLEARANCE = (inch(0.0015), inch(0.003))  # WCP: add this to a gear pair's exact distance
_ADAPTERS = {"MAXSpline": ("rev.maxhubs", "1/2 in hex, aluminum")}  # what puts these bores on 1/2 in hex


@dataclass(frozen=True, slots=True)
class Item:
    """One thing to order."""

    component_id: str
    part_number: str | None
    what: str
    provisional: bool = False
    quantity: int = 1

    def __str__(self) -> str:
        number = self.part_number or f"no part number in the catalog, see {self.component_id}"
        count = f"{self.quantity} x " if self.quantity > 1 else ""
        return f"{count}{self.what} ({number}{', PROVISIONAL' if self.provisional else ''})"


@dataclass(frozen=True)
class WheelChoice:
    """One pulley, sprocket or gear, and what it needs to fit the shaft."""

    component_id: str
    part_number: str | None
    teeth: int
    bore: str
    pitch_diameter: float
    status: Status
    build: Callable[[], ToothedWheel] = field(repr=False, compare=False)
    spacing_teeth: int | None = None
    adapter: Item | None = None
    old_stock: bool = False

    def part(self) -> ToothedWheel:
        """The real part, to put in an assembly."""
        return self.build()

    @property
    def provisional(self) -> bool:
        return not self.status.is_firm

    @property
    def items(self) -> tuple[Item, ...]:
        own = Item(self.component_id, self.part_number, self.build().description, self.provisional)
        return (own,) if self.adapter is None else (own, self.adapter)


@dataclass(frozen=True)
class DriveOption:
    """One way to connect the two shafts. Lengths are mm."""

    kind: Kind
    driver: WheelChoice
    driven: WheelChoice
    ratio: float  # driver turns for each turn of the driven shaft
    center_distance: float  # exact. Drill to ``fixed_distance`` when nothing adjusts it
    shift: float  # how far the driven shaft moves away from the driver; negative is closer
    new_driven: tuple[float, float]
    loop: Item | None  # the belt or chain
    loop_teeth: int | None  # belt teeth, or chain links
    wraps: tuple[float, float]  # degrees on the driver and the driven wheel
    teeth_meshed: int | None  # on the wheel with fewest
    reverses: bool  # True when the driven shaft turns the other way
    pull: float  # N: force that carries the torque
    utilisation: float | None  # load / rating; None means there is no rating to compare with
    rating: str  # where the rating comes from, or "no vendor rating"
    overloaded: bool | None  # None means that nobody can tell from what is published
    adjust_closer: float | None  # how much closer and further apart the shafts must be able to go
    adjust_further: float | None
    diameters: tuple[float, float]  # circle to keep clear round each wheel
    width: float
    guide: float | None = None  # without a rating: load / the nearest one there is. A note names it
    most_torque_nm: float | None = None  # at the driver. More is known to overload it; None: nobody can tell
    extras: tuple[Item, ...] = ()  # connecting links that do not come with the chain
    availability: float = 0.0
    ranks: tuple[float, ...] = ()  # the same for each item in ``shopping``; empty when nobody asked
    problems: tuple[str, ...] = ()
    notes: tuple[str, ...] = ()
    same_geometry: int = 1  # how many catalog choices give exactly this geometry

    @property
    def fixed_distance(self) -> float:
        """How far apart to draw the shafts when nothing can adjust the belt or chain.

        A chain hangs a little slack there, so that drilled holes may be off by the same either way.
        """
        return self.center_distance - (CHAIN_CLOSER if self.kind == "chain" else 0.0)

    def fixed_at(self, exact: tuple[float, float]) -> tuple[float, float]:
        """That distance from (0, 0), for a shaft whose exact place is given."""
        share = self.fixed_distance / math.hypot(*exact)
        return exact[0] * share, exact[1] * share

    @property
    def shopping(self) -> tuple[Item, ...]:
        """Everything to order."""
        loop = (self.loop,) if self.loop else ()
        return (*self.driver.items, *self.driven.items, *loop, *self.extras)

    def connect(self, assembly: Assembly, driver: Node, driven: Node, name: str = "") -> Node | Join:
        """Run the belt or chain round the two wheels, or mesh the gears.

        ``driver`` and ``driven`` are this option's own wheels, already on their shafts in ``assembly``.
        Returns the belt or chain, or the join between the gears. The gears may be up to 0.003 in further
        apart than ``center_distance``, for clearance.
        """
        if self.kind == "gear":
            return mesh_gears(assembly, driver, driven)
        assert self.loop is not None
        assert self.loop_teeth is not None
        name = name or self.kind
        if self.kind == "belt":
            belt = self.loop.component_id
            return belt_around(assembly, belt, teeth=self.loop_teeth, on=[driver, driven], name=name)
        spec = self.driver.part().interface("pitch").spec
        assert isinstance(spec, Shaft)
        chain = chain_standard(spec.standard).id
        return chain_around(assembly, chain, links=self.loop_teeth, on=[driver, driven], name=name)

    @property
    def provisional(self) -> bool:
        """True when any part of this comes from a source that nobody has confirmed."""
        return any(i.provisional for i in self.shopping)

    @property
    def title(self) -> str:
        wheels = f"{self.driver.teeth}T:{self.driven.teeth}T"
        if self.kind == "gear":
            return f"gears {wheels}"
        unit = "T belt" if self.kind == "belt" else " links"
        return f"{self.kind} {wheels}, {self.loop_teeth}{unit}"

    def __str__(self) -> str:
        used = self.rating if self.utilisation is None else f"{self.utilisation:.0%} of rating"
        if self.guide is not None:
            used += f" ({self.guide:.0%} of the nearest one)"
        mark = "  PROVISIONAL" if self.provisional else ""
        return (
            f"{self.title}: ratio {self.ratio:.3f}, centres {self.center_distance:.3f} mm "
            f"({self.center_distance / 25.4:.4f} in), move {self.shift:+.2f} mm, {used}{mark}"
        )


@dataclass(frozen=True)
class DriveChoice:
    """The answer from :func:`select_drive`: options best first, and why the others were left out."""

    options: tuple[DriveOption, ...]
    found: int  # before the list was cut to ``limit``
    rejected: Mapping[str, int]  # reason: how many combinations

    @property
    def best(self) -> DriveOption:
        if not self.options:
            raise LookupError("nothing fits. " + self.why())
        return self.options[0]

    def why(self) -> str:
        """What ruled out the most combinations, most common first."""
        most = sorted(self.rejected.items(), key=lambda r: -r[1])
        return "Left out: " + "; ".join(f"{n} because {why}" for why, n in most) if most else ""

    def report(self) -> str:
        """The options as text, with everything to order and every warning."""
        lines = [f"{len(self.options)} of {self.found} options"]
        for i, o in enumerate(self.options, start=1):
            lines.append(f"{i}. {o}")
            x, y = o.new_driven
            wrap = "" if o.kind == "gear" else f", wrap {o.wraps[0]:.0f} and {o.wraps[1]:.0f} degrees"
            way = "the other way" if o.reverses else "the same way"
            lines.append(f"   driven shaft at ({x:.3f}, {y:.3f}), turns {way}{wrap}")
            if o.adjust_closer is not None and o.adjust_further is not None:
                closer, further = o.adjust_closer, o.adjust_further
                lines.append(f"   let the shafts move {closer:.2f} mm closer and {further:.2f} mm apart")
            ranks = [f": {_rank_name(r)}" for r in o.ranks] or [""] * len(o.shopping)
            lines += [f"   order: {item}{rank}" for item, rank in zip(o.shopping, ranks, strict=True)]
            lines += [f"   problem: {p}" for p in o.problems]
            lines += [f"   note: {n}" for n in o.notes]
        return "\n".join([*lines, self.why()])


@dataclass(frozen=True)
class _Job:
    """What was asked for."""

    driver: tuple[float, float]
    driven: tuple[float, float]
    ratio: float
    torque_nm: float
    speed_rpm: float
    max_shift: float
    ratio_tolerance: float
    max_driver_diameter: float
    max_driven_diameter: float
    max_width: float
    service_factor: float | None
    availability: Availability | None
    driver_ok: Allowed | None
    driven_ok: Allowed | None
    rejected: Counter[str]

    @property
    def distance(self) -> float:
        return math.dist(self.driver, self.driven)

    def ratio_fits(self, driver_teeth: int, driven_teeth: int) -> bool:
        return abs(driven_teeth / driver_teeth / self.ratio - 1) <= self.ratio_tolerance + 1e-9

    def moved(self, center_distance: float) -> tuple[float, float]:
        (x, y), (u, v) = self.driver, self.driven
        k = center_distance / self.distance
        return x + (u - x) * k, y + (v - y) * k

    def rank(self, items: Sequence[Item]) -> float:
        """The hardest item to get decides how hard the drive is to get."""
        if self.availability is None:
            return 0.0
        return max(float(self.availability(i.component_id, i.part_number)) for i in items)


def select_drive(
    driver: tuple[float, float],
    driven: tuple[float, float],
    *,
    ratio: float,
    torque_nm: float,
    speed_rpm: float,
    driver_bore: str = HALF_HEX,
    driven_bore: str = HALF_HEX,
    kinds: Sequence[Kind] = ("belt", "chain", "gear"),
    max_shift: float = 6.0,
    ratio_tolerance: float = 0.05,
    max_driver_diameter: float = math.inf,
    max_driven_diameter: float = math.inf,
    max_width: float = math.inf,
    reverses: bool | None = None,
    service_factor: float | None = None,
    availability: Availability | None = None,
    driver_ok: Allowed | None = None,
    driven_ok: Allowed | None = None,
    limit: int = 10,
) -> DriveChoice:
    """Every way to connect two shafts with parts from the catalog, best first.

    ``driver_bore`` and ``driven_bore`` say what each shaft is, as in the catalog: ``"1/2 in hex"``,
    ``"8 mm SplineXS"``, ``"8 mm keyed"``. ``max_shift`` is how far the driven shaft may move towards or away
    from the driver, in mm. The diameters and width are the room there is, with flanges and chain included.
    ``reverses`` keeps only drives that do, or do not, change direction. ``availability(component_id,
    part_number)`` returns a rank, lower for easier to get, such as :func:`frccad.inventory.availability`.
    A sprocket with two rows of teeth is never offered, because this is about one chain.
    ``driver_ok`` and ``driven_ok`` say whether a :class:`WheelChoice` may be used on that shaft. Only one
    wheel is offered for each number of teeth, the easiest to get, so filter with these and not afterwards.

    Order: options without problems first, then those whose load is known to be within a rating, then what
    is easiest to get, then confirmed parts before provisional ones, then the closest to the ratio and
    position you asked for. Overloaded options come in order of how far they are overloaded.
    """
    if ratio <= 0:
        raise ValueError("ratio must be positive; it is driver turns for each turn of the driven shaft")
    if math.dist(driver, driven) < 1:
        raise ValueError("the two shafts are in the same place")
    if unknown := set(kinds) - {"belt", "chain", "gear"}:
        raise ValueError(f"unknown kinds {', '.join(sorted(unknown))}; use belt, chain or gear")
    for bore in (driver_bore, driven_bore):
        try:
            read_bore(bore)
        except MissingDataError as problem:
            problem.args = (f"{problem}. The catalog has parts for {', '.join(_known_bores())}",)
            raise
    job = _Job(
        driver, driven, ratio, abs(torque_nm), abs(speed_rpm), max_shift, ratio_tolerance,
        max_driver_diameter, max_driven_diameter, max_width, service_factor, availability, driver_ok,
        driven_ok, Counter(),
    )  # fmt: skip
    makers = {"belt": _belts, "chain": _chains, "gear": _gears}
    options: list[DriveOption] = []
    for kind in dict.fromkeys(kinds):
        if reverses is None or reverses == (kind == "gear"):
            options += makers[kind](job, driver_bore, driven_bore)
        else:
            job.rejected[f"{kind}s turn the driven shaft the wrong way"] += 1
    options.sort(key=lambda o: _order(o, job))
    return DriveChoice(tuple(options[:limit]), len(options), dict(job.rejected))


def _known_bores() -> list[str]:
    """One way to write each bore that a pulley, sprocket or gear is sold with."""
    names: dict[tuple, str] = {}
    for category in ("pulley", "sprocket", "gear"):
        for owner in of_category(category):
            for row in owner.record.options:
                for text in bore_texts(re.sub(r"\(.*?\)", "", str(row.get("bore") or ""))):
                    try:
                        size = read_bore(text)
                    except MissingDataError:
                        continue
                    if "," in text:  # a plate described by its holes
                        continue
                    key = size.profile, round(size.size, 2), size.standard
                    names[key] = min(names.get(key, text), text, key=lambda t: (len(t), t))
    return sorted(names.values())


def _rank_name(rank: float) -> str:
    known = {float(r): r.name.lower().replace("_", " ") for r in Rank}
    return known.get(rank, f"rank {rank:g}")


def _order(o: DriveOption, job: _Job) -> tuple:
    off_ratio = abs(o.ratio / job.ratio - 1) / max(job.ratio_tolerance, 0.01)
    move = abs(o.shift) / max(job.max_shift, 0.1)
    load = o.guide if o.utilisation is None else o.utilisation
    use = 0.0 if load is None else max(0.0, load - 0.5)  # under half of its rating is comfortable
    use += 0.25 * (o.kind == "belt" and (o.teeth_meshed or 0) < FEW_TEETH)
    size = sum(o.diameters) / job.distance / 2
    unnumbered = any(i.part_number is None for i in o.shopping)
    cost = round(off_ratio + move + use + size, 3)
    over = round(load, 1) if load is not None and o.overloaded else 1.0
    return (
        len(o.problems), o.overloaded is None, over, o.availability, o.provisional, cost, unnumbered, o.width,
        o.title,
    )  # fmt: skip


# Wheels in the catalog ------------------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class _Group:
    """Wheels that are the same to a belt, chain or gear, whoever makes them."""

    family: tuple  # ("HTD 5M", 15.0), ("#25",) or (20.0, 14.5)
    teeth: int
    spacing: int


type _Rows = list[tuple[Component, dict[str, Any], Item | None]]


def _wheels(
    category: str, bore: str, families: Callable[[Component, Mapping], Iterator[tuple]]
) -> dict[_Group, _Rows]:
    """Catalog wheels that go on this shaft, by :class:`_Group`."""
    out: dict[_Group, _Rows] = {}
    for owner in of_category(category):
        for row in owner.record.options:
            sold, adapter = _fits(row.get("bore"), bore)
            if sold is None or row.get("teeth") is None:
                continue
            spacing = row.get("spacing_teeth", row["teeth"])
            for family in families(owner, row):
                for s in spacing if isinstance(spacing, list) else [spacing]:
                    group = _Group(family, int(row["teeth"]), int(s))
                    out.setdefault(group, []).append((owner, {**row, "bore": sold}, adapter))
    return out


def _fits(row_bore: str | None, shaft: str) -> tuple[str | None, Item | None]:
    """The bore of a row that suits this shaft, out of those it lists, and an adapter if it needs one."""
    if row_bore is None:
        return None, None
    choices = bore_texts(row_bore)
    for text in choices if len(choices) > 1 else [row_bore]:
        if same_bore(text, shaft) or ("rounded hex" in shaft and same_bore(text, _sharp(shaft))):
            return text, None
    if same_bore(HALF_HEX, _sharp(shaft)):
        for name, (hub, style) in _ADAPTERS.items():
            if name in row_bore and "plate" not in row_bore:
                option = component(hub).option(style=style)
                what = f"{component(hub).name}, {style}, 2 pack, to fit the {name} bore"
                return row_bore, Item(hub, option["part_number"], what)
    return None, None


def _sharp(shaft: str) -> str:
    """The plain hex bore that a rounded hex shaft also fits: "1/2 in rounded hex" goes in "1/2 in hex"."""
    return shaft.partition("(")[0].replace("rounded hex", "hex").strip()


def _choices(
    job: _Job, group: _Group, rows: _Rows, make: Callable[..., ToothedWheel], allowed: Allowed | None
) -> list[WheelChoice]:
    """The rows of one group as wheels that the caller allows, easiest to get and best confirmed first."""
    out = []
    for owner, row, adapter in rows:

        def build(owner=owner, row=row) -> ToothedWheel:
            return make(owner, row, group)

        try:
            wheel = build()
            diameter = wheel.pitch_diameter
            wheel.interfaces()  # every size the drawing needs, so that nothing fails later
        except (CatalogError, MissingDataError):
            job.rejected["the catalog does not describe the wheel well enough"] += 1
            continue
        if isinstance(wheel, Sprocket) and wheel.rows > 1:
            # One chain is laid out on the middle of the sprocket, and this one has no teeth there.
            job.rejected["the sprocket has two rows of teeth, and there is one chain"] += 1
            continue
        notes = (owner.record.notes or "").lower()
        out.append(
            WheelChoice(
                owner.id, wheel.part_number, group.teeth, wheel.bore or "", diameter,
                Status(row.get("status", Status.PROVISIONAL)), build, group.spacing, adapter,
                "legacy" in notes or "do not auto-select" in notes,
            )
        )  # fmt: skip
    if out and allowed is not None and not (out := [w for w in out if allowed(w)]):
        job.rejected["the wheel is not one that may be used here"] += 1
    return sorted(out, key=lambda w: (w.old_stock, job.rank(w.items), w.provisional, w.adapter is not None,
                                      w.part_number is None, _length(w)))  # fmt: skip


def _length(wheel: WheelChoice) -> float:
    """How much shaft a wheel takes up."""
    part = wheel.part()
    assert isinstance(part, (Pulley, Sprocket, Gear))
    return part.length


def _pairs(job: _Job, a: Iterable[_Group], b: Iterable[_Group]) -> Iterator[tuple[_Group, _Group]]:
    by_family: dict[tuple, list[_Group]] = {}
    for g in b:
        by_family.setdefault(g.family, []).append(g)
    for g in a:
        for h in by_family.get(g.family, ()):
            if job.ratio_fits(g.teeth, h.teeth):
                yield g, h
            else:
                job.rejected["the ratio is too far off"] += 1


def _finish(job: _Job, option: DriveOption) -> DriveOption | None:
    """Drop what does not fit the space, and add what is known about every kind of drive."""
    a, b = option.diameters
    if a > job.max_driver_diameter or b > job.max_driven_diameter:
        job.rejected["a wheel is too large for the space"] += 1
        return None
    if option.width > job.max_width:
        job.rejected["it is too wide for the space"] += 1
        return None
    problems, notes = list(option.problems), list(option.notes)
    if option.utilisation is not None and option.utilisation > 1:
        problems.append(f"the load is {option.utilisation:.1f} times the rating")
    ranks = () if job.availability is None else tuple(job.rank([i]) for i in option.shopping)
    for item, rank in zip(option.shopping, ranks, strict=False):
        if rank >= Rank.UNAVAILABLE:
            why = "is not allowed" if rank >= Rank.PROHIBITED else "cannot be had"
            problems.append(f"{item.what} {why}, says the inventory: choose another part")
    if option.driver.old_stock or option.driven.old_stock:
        problems.append("old stock that suppliers may not have any more")
    if option.kind != "gear" and (a + b) / 2 > option.center_distance:
        problems.append("the two wheels touch each other")
    guesses = {g for w in (option.driver, option.driven) for g in w.part().guesses()}
    if guesses:
        notes.append(f"some sizes of the wheels are not published ({len(guesses)}); see part().guesses()")
    if missing := [i.component_id for i in option.shopping if i.part_number is None]:
        notes.append(f"the catalog has no part number for {', '.join(dict.fromkeys(missing))}: order by size")
    return replace(
        option, problems=tuple(dict.fromkeys(problems)), notes=tuple(notes), ranks=ranks,
        availability=max(ranks, default=0.0),
    )  # fmt: skip


# Belts ----------------------------------------------------------------------------------------------------


type _Sold = dict[int, list[tuple[Component, dict[str, Any]]]]


def _belts_sold() -> dict[tuple[str, float], _Sold]:
    """Closed drive belts by (tooth shape, width), then by number of teeth."""
    belts: dict[tuple[str, float], _Sold] = {}
    for owner in of_category("belt"):
        width, rows = owner.value("width").value, owner.record.options
        if width is None or not rows or "teeth" not in rows[0] or "coated" in owner.id:
            continue  # rating tables, round belts, and belts with a grippy back for moving game pieces
        try:
            family = (belt_profile(owner), width)
        except CatalogError:
            continue
        for row in rows:
            belts.setdefault(family, {}).setdefault(row["teeth"], []).append((owner, row))
    return belts


def _lengths(job: _Job, a: int, b: int, sold: _Sold, pitch: float) -> list[tuple[int, float]]:
    """Belts that need a small enough move, as (teeth, exact centre distance)."""
    out = []
    for teeth in sold:
        try:
            c = belt_center_distance(a, b, teeth, pitch)
        except LoopError:
            continue
        if abs(c - job.distance) <= job.max_shift:
            out.append((teeth, c))
    return out


def _belts(job: _Job, driver_bore: str, driven_bore: str) -> Iterator[DriveOption]:
    belts = _belts_sold()
    widths = sorted({w for _, w in belts})

    def families(owner: Component, row: Mapping) -> Iterator[tuple]:
        for w in widths:
            if takes_belt(row, w):
                yield belt_profile(owner), w

    def make(owner: Component, row: Mapping, group: _Group) -> Pulley:
        return Pulley(
            component_id=owner.id, part_number=row.get("part_number"), teeth=group.teeth, bore=row["bore"],
            material=row.get("material"), belt_width=group.family[1],
        )  # fmt: skip

    a, b = _wheels("pulley", driver_bore, families), _wheels("pulley", driven_bore, families)
    for g, h in _pairs(job, a, b):
        sold = belts.get(g.family)
        if not sold:
            job.rejected["no belt is sold for the pulleys"] += 1
            continue
        pitch = next(iter(sold.values()))[0][0].get("pitch")
        lengths = _lengths(job, g.teeth, h.teeth, sold, pitch)
        if not lengths:
            job.rejected["no belt length is close enough; allow a larger max_shift"] += 1
            continue
        first = _choices(job, g, a[g], make, job.driver_ok)
        second = _choices(job, h, b[h], make, job.driven_ok)
        if not first or not second:
            continue
        for teeth, c in lengths:
            option = _belt_option(job, g, h, first, second, teeth, c, pitch, sold[teeth])
            if (done := _finish(job, option)) is not None:
                yield done


def _belt_option(
    job: _Job, g: _Group, h: _Group, first: list[WheelChoice], second: list[WheelChoice],
    teeth: int, c: float, pitch: float, sold: list[tuple[Component, dict]],
) -> DriveOption:  # fmt: skip
    profile, width = g.family
    driver, driven = first[0], second[0]
    wraps = (
        wrap_angle(driver.pitch_diameter, driven.pitch_diameter, c),
        wrap_angle(driven.pitch_diameter, driver.pitch_diameter, c),
    )
    meshed = min(teeth_in_mesh(g.teeth, wraps[0]), teeth_in_mesh(h.teeth, wraps[1]))
    small_is_driver = g.teeth <= h.teeth
    share = 1.0 if small_is_driver else h.teeth / g.teeth  # torque and speed at the smaller pulley
    rating: BeltRating = rate_belt(
        profile, width=width, belt_teeth=teeth, small_teeth=min(g.teeth, h.teeth), teeth_meshed=meshed,
        torque_nm=job.torque_nm * share, speed_rpm=job.speed_rpm / share, service_factor=job.service_factor,
    )  # fmt: skip
    problems, notes = [], []
    if meshed < FEW_TEETH:
        (problems if meshed < TOO_FEW_TEETH else notes).append(f"only {meshed} teeth in mesh")
    basis = rating.basis
    if rating.utilisation is None and basis != "no vendor rating":
        basis = "rating table does not cover it"
    if rating.problem:
        (problems if "nothing smaller" in rating.problem else notes).append(rating.problem)
    if rating.note:
        notes.append(rating.note)
    if rating.guide is not None:
        text = f"the load is {rating.guide:.1f} times {rating.guide_basis}"
        (problems if rating.overloaded else notes).append(text)
    tension = belt_tension(
        job.torque_nm, driver.pitch_diameter, wrap_deg=min(wraps),
        minimum_static=static_tension(profile, width, "minimum").value or 0.0,
    )  # fmt: skip
    notes.append(
        f"belt pull {tension.effective:.0f} N; tension each span to {tension.static:.0f} N; "
        f"about {tension.shaft_load:.0f} N on each shaft"
    )
    length = teeth * pitch
    tolerance = center_distance_tolerance(length)
    if tolerance.value is None:
        notes.append(f"how much adjustment to allow is not known: {tolerance.note}")
    elif profile not in ("HTD 5M", "GT2 3M"):
        notes.append("the adjustment is Gates' belt length tolerance; this maker publishes none")
    notes.append(f"add your own error to the adjustment: a hole drilled by hand can be {HAND_DRILLED} mm off")
    belt = min(
        (Item(o.id, r.get("part_number"), f"{teeth}T {profile} belt, {width:g} mm wide", _provisional(r))
         for o, r in sold),
        key=lambda i: ("vex." in i.component_id, job.rank([i]), i.provisional, i.part_number is None),
    )  # fmt: skip
    wheels = (driver.part(), driven.part())
    load = rating.guide if rating.utilisation is None else rating.utilisation
    most = job.torque_nm / load * (RT25_GUIDE if profile == RT25 else 1) if load else None
    return DriveOption(
        "belt", driver, driven, h.teeth / g.teeth, c, c - job.distance, job.moved(c), belt, teeth, wraps,
        meshed, False, tension.effective, rating.utilisation, basis, rating.overloaded, tolerance.value,
        tolerance.value, (wheels[0].clearance_diameter, wheels[1].clearance_diameter),
        max(_length(driver), _length(driven)), guide=rating.guide, most_torque_nm=most,
        problems=tuple(problems), notes=tuple(notes), same_geometry=len(first) * len(second) * len(sold),
    )  # fmt: skip


def _provisional(row: Mapping[str, Any]) -> bool:
    return not Status(row.get("status", Status.PROVISIONAL)).is_firm


# Chain ----------------------------------------------------------------------------------------------------


def _chains(job: _Job, driver_bore: str, driven_bore: str) -> Iterator[DriveOption]:
    def families(owner: Component, row: Mapping) -> Iterator[tuple]:
        text = f"{row.get('chain', '')} {row.get('kind', '')}"
        pitch = owner.value("chain_pitch").value
        if "#25" in text or (pitch is not None and abs(pitch - inch(0.25)) < 0.01):
            yield ("#25",)
        elif "#35" in text or pitch is not None:
            yield ("#35",)

    def make(owner: Component, row: Mapping, group: _Group) -> Sprocket:
        return Sprocket(
            component_id=owner.id, part_number=row.get("part_number"), teeth=group.teeth, bore=row["bore"],
            material=row.get("material"), chain=group.family[0],
        )  # fmt: skip

    a, b = _wheels("sprocket", driver_bore, families), _wheels("sprocket", driven_bore, families)
    for g, h in _pairs(job, a, b):
        size = g.family[0]
        standard = chain_standard(size)
        pitch = standard.get("pitch")
        try:
            need = chain_length(g.teeth, h.teeth, pitch, job.distance)
        except LoopError:
            job.rejected["the shafts are too close for the sprockets"] += 1
            continue
        fits = []
        for links in (2 * math.floor(need / 2), 2 * math.floor(need / 2) + 2):
            try:
                c = chain_center_distance(g.teeth, h.teeth, links, pitch)
            except LoopError:
                continue
            if abs(c - job.distance) <= job.max_shift:
                fits.append((links, c))
        if not fits:
            job.rejected["no even number of links is close enough; allow a larger max_shift"] += 1
            continue
        first = _choices(job, g, a[g], make, job.driver_ok)
        second = _choices(job, h, b[h], make, job.driven_ok)
        if not first or not second:
            continue
        for links, c in fits:
            option = _chain_option(job, g, h, first, second, links, c, pitch, standard)
            if (done := _finish(job, option)) is not None:
                yield done


def _chain_option(
    job: _Job, g: _Group, h: _Group, first: list[WheelChoice], second: list[WheelChoice],
    links: int, c: float, pitch: float, standard: Component,
) -> DriveOption:  # fmt: skip
    driver, driven = first[0], second[0]
    da, db = sprocket_pitch_diameter(g.teeth, pitch), sprocket_pitch_diameter(h.teeth, pitch)
    wraps = wrap_angle(da, db, c), wrap_angle(db, da, c)
    pull = 2 * job.torque_nm * 1000 / da
    loads = [standard.value(n).value for n in ("rated_working_load", "max_working_load_wcp")]
    rated = min(
        (v for v in loads if v is not None), default=None
    )  # which maker's chain this is, is not known
    problems, notes = [], ["the rating is for a steady pull: leave a margin for shock loads"]
    if min(wraps) < CHAIN_WRAP:
        problems.append(f"only {min(wraps):.0f} degrees of wrap")
    if links % 2 == 0 and (g.teeth % 2 == 0 or h.teeth % 2 == 0):
        notes.append("an even tooth count with an even chain wears the same teeth; odd sprockets last longer")
    wheels = (driver.part(), driven.part())
    chain, extras = _chain_to_buy(job, links, standard)
    return DriveOption(
        "chain", driver, driven, h.teeth / g.teeth, c, c - job.distance, job.moved(c), chain, links, wraps,
        min(teeth_in_mesh(g.teeth, wraps[0]), teeth_in_mesh(h.teeth, wraps[1])), False, pull,
        pull / rated if rated else None, f"{standard.name} working load" if rated else "no vendor rating",
        pull > rated if rated else None,
        # Worn chain can be shortened by a pair of links once it has stretched two pitches, which is one
        # pitch of centre distance. Until then the shafts have to be able to follow it.
        0.0, pitch,
        (wheels[0].clearance_diameter, wheels[1].clearance_diameter),
        max(standard.get("overall_width_over_pin"), _length(driver), _length(driven)), extras=extras,
        most_torque_nm=rated * da / 2000 if rated else None,
        problems=tuple(problems), notes=tuple(notes), same_geometry=len(first) * len(second),
    )  # fmt: skip


def _chain_to_buy(job: _Job, links: int, standard: Component) -> tuple[Item, tuple[Item, ...]]:
    """The rolls to cut the loop from, and the connecting links that do not come with them."""
    pitch = standard.get("pitch")
    found: list[tuple[Item, tuple[Item, ...]]] = [
        (Item(standard.id, None, f"{links} links of {standard.name}"), ())
    ]
    for owner in of_category("chain"):
        if abs((owner.value("pitch").value or 0) - pitch) > 0.01 or "25h" in owner.id:
            continue
        roll = owner.value("length").value
        if owner.record.part_number is None or roll is None:
            continue
        rolls = math.ceil(links * pitch / roll - 1e-6)
        what = f"{owner.name}, to cut {links} links from"
        if rolls > 1:
            what += f". One roll is too short, so join {rolls} pieces with {rolls} connecting links"
        extras = ()
        if rolls > rolls * (owner.value("connecting_links_included").value or 0):
            packs = [r for r in owner.record.options if "connecting link" in r.get("item", "")]
            extras = tuple(Item(owner.id, r["part_number"], f"{owner.name}: {r['item']}") for r in packs[:1])
        found.append((Item(owner.id, owner.record.part_number, what, quantity=rolls), extras))
    return min(found, key=lambda i: (job.rank([i[0]]), i[0].part_number is None))


# Gears ----------------------------------------------------------------------------------------------------


def _gears(job: _Job, driver_bore: str, driven_bore: str) -> Iterator[DriveOption]:
    def families(owner: Component, row: Mapping) -> Iterator[tuple]:
        pitch = owner.value("diametral_pitch").value
        if pitch is not None and "gear" in str(row.get("kind", "gear")).lower() and row.get("spacing_teeth"):
            yield (pitch,)

    def make(owner: Component, row: Mapping, group: _Group) -> Gear:
        return Gear(
            component_id=owner.id, part_number=row.get("part_number"), teeth=group.teeth, bore=row["bore"],
            material=row.get("material"), spacing_teeth=group.spacing,
        )  # fmt: skip

    a, b = _wheels("gear", driver_bore, families), _wheels("gear", driven_bore, families)
    for g, h in _pairs(job, a, b):
        c = gear_center_distance(g.spacing, h.spacing, g.family[0])
        if abs(c - job.distance) > job.max_shift:
            job.rejected["the gears are the wrong size for the distance"] += 1
            continue
        first = _choices(job, g, a[g], make, job.driver_ok)
        second = _choices(job, h, b[h], make, job.driven_ok)
        matched = [(x, y) for x in first for y in second if _same_angle(x, y)]
        if not matched:
            continue
        driver, driven = matched[0]
        wheels = (driver.part(), driven.part())
        low, high = GEAR_CLEARANCE
        option = DriveOption(
            "gear", driver, driven, h.teeth / g.teeth, c, c - job.distance, job.moved(c), None, None,
            (0.0, 0.0), None, True, 2 * job.torque_nm * 1000 / driver.pitch_diameter, None,
            "no vendor rating", None, 0.0, high,
            (wheels[0].clearance_diameter, wheels[1].clearance_diameter),
            max(_length(w) for w in (driver, driven)),
            notes=(
                f"drill {low:.3f} to {high:.3f} mm further apart than the exact distance. A hole drilled by "
                f"hand can be {HAND_DRILLED} mm off, so use a printed guide or a sliding mount",
                "no supplier rates these gears; compare with what other teams run",
                *_angle_note(driver, driven),
            ),
            same_geometry=len(matched),
        )  # fmt: skip
        if (done := _finish(job, option)) is not None:
            yield done


def _angles(a: WheelChoice, b: WheelChoice) -> list[float | None]:
    return [component(w.component_id).value("pressure_angle").value for w in (a, b)]


def _same_angle(a: WheelChoice, b: WheelChoice) -> bool:
    found = _angles(a, b)
    return None in found or abs((found[0] or 0) - (found[1] or 0)) < 0.1


def _angle_note(a: WheelChoice, b: WheelChoice) -> list[str]:
    if None not in _angles(a, b) or a.component_id == b.component_id:
        return []
    return ["the pressure angle of these gears is not published: ask the supplier whether they run together"]


__all__ = ["DriveChoice", "DriveOption", "Item", "WheelChoice", "select_drive"]
