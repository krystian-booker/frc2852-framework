"""The procurement report, and one call that writes every list for a design.

Example::

    from frccad.export.reports import procurement_report, write_reports

    report = procurement_report(robot)
    print(report.to_text())
    write_reports(robot, Path("out/lists"))  # BOM, cuts, prints, hardware, masses and procurement
    write_part_files(robot, Path("out/parts"))  # STEP, STL, 3MF and DXF of each part the team makes

The report compares what a design needs with ``team/inventory.csv``. It is advice only. Nothing here buys,
reserves or changes stock.
"""

from __future__ import annotations

import json
import re
from collections import Counter
from collections.abc import Collection, Iterable, Mapping, Sequence
from dataclasses import dataclass, replace
from enum import StrEnum
from pathlib import Path
from typing import Any

from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.core.part import Mirrored, Origin
from frccad.export.bom import (
    UNKNOWN,
    Bom,
    BomLine,
    Cost,
    Price,
    build_bom,
    built_with,
    by_length,
    chosen_row,
    cut_list,
    hardware_list,
    hub_screws,
    hubs_of,
    identity,
    is_estimate,
    pack_size,
    price_of,
    print_list,
    robots_text,
    run_length,
    save_table,
    subsystem,
    supply_warning,
)
from frccad.export.step import Exported
from frccad.inventory import Inventory, Item, Rank, Stock, availability, load_inventory
from frccad.inventory.model import plain_number
from frccad.inventory.sizes import RAW_STOCK
from frccad.parts.bought import BoughtPart
from frccad.team.profile import TeamProfile, load_profile

CURRENCY = {"CA": "CAD", "US": "USD"}

# Spares to carry, by catalog category, where the research gives a number. Everything else follows the
# min_spares column of the inventory.
SPARES = {"swerve_module": (1, "teams carry one complete spare module (docs/research/07, section 12)")}


class Need(StrEnum):
    """What has to happen for one item."""

    AVAILABLE = "available"  # counted, and enough are free
    CONFIRM = "confirm"  # the team may have it; someone must look
    BUY = "buy"
    SHORT = "short"  # counted, but too few
    REPLACE = "replace"  # unavailable or prohibited, so the design has to change


_NEEDS = {
    Rank.IN_STOCK: Need.AVAILABLE,
    Rank.LIKELY: Need.CONFIRM,
    Rank.COMMON: Need.CONFIRM,
    Rank.UNKNOWN: Need.CONFIRM,
    Rank.PURCHASE: Need.BUY,
    Rank.SPECIAL_ORDER: Need.BUY,
    Rank.UNAVAILABLE: Need.REPLACE,
    Rank.PROHIBITED: Need.REPLACE,
}


@dataclass(frozen=True, slots=True)
class Substitute:
    """Another catalog part with the same key sizes. Someone must still check that it fits."""

    component_id: str
    part_number: str | None
    name: str
    same: tuple[str, ...]  # the sizes that were compared and are equal
    rank: Rank

    def describe(self) -> str:
        same = ", ".join(self.same).replace("_mm", "").replace("_", " ")
        rank = self.rank.name.lower().replace("_", " ")
        number = self.part_number or f"{self.component_id}, order number unknown"
        return f"{self.name} [{number}] (same {same}; compare strength and shape; availability: {rank})"


@dataclass(frozen=True, slots=True)
class ProcurementLine:
    """One thing the design needs, from every place it is used."""

    need: Need
    name: str
    component_id: str
    order_number: str | None
    variant: str
    needed: int | None  # None for sheet and rolls, because nobody knows how many pieces that takes
    free: int | None  # counted and not reserved; None when nobody has counted
    missing: int | None  # pieces to buy if no uncounted stock turns up
    spares: int  # extra pieces to have at competition
    spares_reason: str
    price: Price | None
    supplier: str
    lead_time_days: int | None
    why: str
    supply: str  # why an order may fail, such as "out of stock"; empty when the catalog does not say so
    used_by: tuple[tuple[str, int], ...]
    substitutes: tuple[Substitute, ...]

    def to_dict(self) -> dict[str, Any]:
        cost = Cost.of([(self.name, self.missing, self.price)])
        return {
            "need": self.need.value,
            "name": self.name,
            "order_number": self.order_number or UNKNOWN,
            "component_id": self.component_id,
            "variant": self.variant,
            "needed": UNKNOWN if self.needed is None else self.needed,
            "free_in_stock": UNKNOWN if self.free is None else self.free,
            "missing": UNKNOWN if self.missing is None else self.missing,
            "packs_to_buy": UNKNOWN
            if self.price is None or self.missing is None
            else self.price.packs(self.missing),
            "cost": UNKNOWN if cost.unpriced else cost.describe() if self.missing else "",
            "suggested_spares": self.spares,
            "supplier": self.supplier or UNKNOWN,
            "lead_time_days": UNKNOWN if self.lead_time_days is None else self.lead_time_days,
            "why": "; ".join(filter(None, (self.why, self.spares_reason))),
            "supply_problem": self.supply,
            "used_by": [f"{name}: {n}" for name, n in self.used_by],
            "substitutes": [s.describe() for s in self.substitutes],
        }


@dataclass(frozen=True, slots=True)
class ToolPart:
    """Something to buy that helps to make the robot and is not on it, such as a drill guide's bushing."""

    part: BoughtPart
    quantity: int  # for all the robots together
    note: str


@dataclass(frozen=True, slots=True)
class ProcurementReport:
    assembly: str
    robots: int
    lines: tuple[ProcurementLine, ...]
    assumptions: tuple[str, ...]
    settings: str = ""  # of the design, those that somebody changed

    def of(self, *needs: Need) -> tuple[ProcurementLine, ...]:
        return tuple(line for line in self.lines if line.need in needs)

    @property
    def available(self) -> tuple[ProcurementLine, ...]:
        return self.of(Need.AVAILABLE)

    @property
    def confirm(self) -> tuple[ProcurementLine, ...]:
        return self.of(Need.CONFIRM)

    @property
    def buy(self) -> tuple[ProcurementLine, ...]:
        return self.of(Need.BUY)

    @property
    def short(self) -> tuple[ProcurementLine, ...]:
        return self.of(Need.SHORT)

    @property
    def replace(self) -> tuple[ProcurementLine, ...]:
        return self.of(Need.REPLACE)

    @property
    def spares(self) -> tuple[ProcurementLine, ...]:
        return tuple(line for line in self.lines if line.spares)

    def cost_to_buy(self) -> Cost:
        """What must be bought for certain: the ``buy`` and ``short`` lines."""
        return _cost(self.of(Need.BUY, Need.SHORT))

    def cost_if_nothing_is_found(self) -> Cost:
        """The extra cost if every ``confirm`` line turns out to be missing."""
        return _cost(self.confirm)

    def cost_of_spares(self) -> Cost:
        return Cost.of((line.name, line.spares, line.price) for line in self.spares)

    def headline(self) -> str:
        """What is known about the shopping, in one or two sentences. A gap is never written as nothing."""
        out = []
        if certain := self.of(Need.BUY, Need.SHORT):
            out.append(f"{_items(certain)} must be bought: {self.cost_to_buy().describe()}.")
        if self.confirm:
            cost = self.cost_if_nothing_is_found()
            words = f"{_items(self.confirm)} {_is(self.confirm)} not confirmed in stock"
            if cost.unpriced:
                n = len(cost.unpriced)
                words += f", and {n} of them ha{'ve' if n != 1 else 's'} no price"
            out.append(f"{words}.")
        if self.replace:
            out.append(f"{_items(self.replace)} may not be used, or cannot be had.")
        return " ".join(out) or "Everything is in stock."

    def to_dict(self) -> dict[str, Any]:
        return {
            "assembly": self.assembly,
            "built_with": self.settings,
            "robots": self.robots,
            "headline": self.headline(),
            "advice_only": "nothing was bought or reserved",
            "counts": {need.value: len(self.of(need)) for need in Need},
            "cost_to_buy": self.cost_to_buy().to_dict(),
            "extra_cost_if_nothing_is_found": self.cost_if_nothing_is_found().to_dict(),
            "cost_of_spares": self.cost_of_spares().to_dict(),
            "assumptions": list(self.assumptions),
            "lines": [line.to_dict() for line in self.lines],
        }

    def save(self, path: Path) -> Path:
        """Write ``.csv``, ``.json`` or ``.txt``."""
        if path.suffix.lower() == ".txt":
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(self.to_text(), encoding="utf-8", newline="")
            return path
        rows = [line.to_dict() for line in self.lines]
        return save_table(path, built_with(self.settings, rows), self.to_dict)

    def to_text(self) -> str:
        """The whole report in plain words, most urgent first."""
        titles = {
            Need.REPLACE: "Change the design: these may not be used, or cannot be had",
            Need.SHORT: "Not enough in stock",
            Need.BUY: "To buy",
            Need.CONFIRM: "Look for these before ordering",
            Need.AVAILABLE: "In stock",
        }
        robots = f" for {robots_text(self.robots)}" if self.robots > 1 else ""
        out = [f"Procurement for {self.assembly}{robots}"]
        out += [f"Built with {self.settings}"] if self.settings else []
        out += [self.headline(), "Advice only. Nothing was bought or reserved.", ""]
        for need, title in titles.items():
            lines = self.of(need)
            if not lines:
                continue
            out.append(f"{title} ({len(lines)})")
            for line in lines:
                number = ", ".join(filter(None, (line.order_number, line.variant))) or "order number unknown"
                count = "quantity unknown" if line.needed is None else f"{line.needed} needed"
                if line.price and line.price.pack > 1:
                    count += f", sold in packs of {line.price.pack}"
                out.append(f"  {line.name} [{number}]: {count}; {line.why}")
                if line.missing and line.price and need in {Need.BUY, Need.SHORT}:
                    cost = Cost.of([(line.name, line.missing, line.price)]).describe()
                    out.append(
                        f"      buy {_order(line.missing, line.price)} for {cost}"
                        f"{', if it can be had' if line.supply else ''}"
                    )
                if line.supply and need is not Need.AVAILABLE:
                    out.append(f"      may not be for sale, so find a source first: {line.supply}")
                out += [f"      may be replaced by {s.describe()}" for s in line.substitutes]
            out.append("")
        if self.spares:
            out.append(f"Suggested spares ({len(self.spares)})")
            out += [f"  {line.name}: {line.spares} more; {line.spares_reason}" for line in self.spares]
            out.append("")
        if self.of(Need.BUY, Need.SHORT):
            out.append(f"To buy for certain: {self.cost_to_buy().describe()}")
        if self.confirm:
            out.append(f"If none of the unconfirmed parts is found, they cost: {self._extra()}")
        if self.spares:
            out.append(f"Spares: {self.cost_of_spares().describe()}")
        if self.assumptions:
            out += ["", "Assumptions", *(f"  {a}" for a in self.assumptions)]
        return "\n".join(out) + "\n"

    def _extra(self) -> str:
        return self.cost_if_nothing_is_found().describe()


def _order(missing: int, price: Price) -> str:
    """What to type into the shop's order form. An order number that is a pack counts packs, not pieces."""
    if price.pack == 1:
        return str(missing)
    packs = price.packs(missing)
    return f"{packs} pack{'s' if packs > 1 else ''} of {price.pack} ({missing} needed)"


def _items(lines: Sequence[ProcurementLine]) -> str:
    return f"{len(lines)} item{'s' if len(lines) != 1 else ''}"


def _is(lines: Sequence[ProcurementLine]) -> str:
    return "are" if len(lines) != 1 else "is"


def _cost(lines: Iterable[ProcurementLine]) -> Cost:
    return Cost.of((line.name, line.missing, line.price) for line in lines)


def procurement_report(
    design: Assembly | Bom,
    *,
    inventory: Inventory | None = None,
    team: TeamProfile | None = None,
    robots: int = 1,
    settings: str = "",
    tools: Sequence[ToolPart] = (),
) -> ProcurementReport:
    """Compare what the design needs with what the team has. ``robots`` multiplies every quantity.

    Raw bars are included: the cut list says how many, and the inventory row is found by its stock id.
    ``tools`` help to make the robot and are not on it: see :func:`frccad.fab.guide_tools`. ``settings`` are
    those of the design that somebody changed.
    """
    if robots < 1:
        raise ValueError("robots must be at least 1")
    team = team or load_profile()
    inventory = load_inventory() if inventory is None else inventory
    currency = CURRENCY.get(team.suppliers.ship_to, "USD")
    new = isinstance(design, Assembly)
    bom = build_bom(design, currency=currency, settings=settings) if new else design
    assumptions = [f"inventory: {p}" for p in inventory.problems()]
    wanted = _bought_parts(bom, inventory, robots, assumptions)
    for tool in tools:
        [one] = _bought_parts(_several(tool.part, tool.quantity, currency), inventory, 1, assumptions)
        one["notes"].insert(0, tool.note)
        wanted.append(one | {"used_by": {"making the parts": tool.quantity}})
    for hub, line in hubs_of(bom):
        if screw := hub_screws(hub).buy:  # they are not drawn, so no line of the parts list has them
            [one] = _bought_parts(
                _several(screw, 2 * line.quantity, currency), inventory, robots, assumptions
            )
            one["notes"].insert(0, "for the hubs of a winch drum. Those in the kit of the hub are too long")
            places = Counter(subsystem(path) for path in line.used_in)
            wanted.append(one | {"used_by": {place: 2 * n * robots for place, n in places.items()}})
    wanted += _raw_stock(bom, team, inventory, robots, currency, assumptions)
    used: Counter[int] = Counter()  # pieces that other lines have taken, by inventory row
    out = []
    wanted.sort(key=lambda one: not one["stock"].exact)  # whoever names its row goes first
    last = {id(row): n for n, one in enumerate(wanted) for row in one["stock"].rows}
    for n, one in enumerate(wanted):
        final = {row for row, use in last.items() if use == n}
        one["stock"], taken = _share(one["stock"], one["needed"], used, final)
        if taken:
            one["notes"].append(f"{taken} more in stock, but other lines of this report use them")
        out.append(_decide(**one, inventory=inventory))
    order = list(Need)
    out.sort(key=lambda p: (order.index(p.need), p.name, p.order_number or "", p.variant))
    return ProcurementReport(bom.assembly, robots, tuple(out), tuple(assumptions), bom.settings)


def _several(part: BoughtPart, count: int, currency: str) -> Bom:
    """A parts list of something that is not in the design."""
    lot = Assembly("extra")
    for n in range(count):
        lot.add(part, f"{n}", at=Frame.identity())
    return build_bom(lot, currency=currency)


def _bought_parts(
    bom: Bom, inventory: Inventory, robots: int, assumptions: list[str]
) -> list[dict[str, Any]]:
    """What to know about each product, before the pieces on the shelf are shared out."""
    from frccad.catalog.registry import component

    groups: dict[tuple[str, ...], list[BomLine]] = {}
    for line in bom.bought:
        if not line.comes_with_another_part:
            groups.setdefault(identity(line), []).append(line)
    out, singles = [], set()
    for group in groups.values():
        first, name = group[0], group[0].name
        needed: int | None = robots * sum(line.quantity for line in group)
        places = Counter(subsystem(path) for line in group for path in line.used_in)
        id, mirrored = first.component_id, isinstance(first.part, Mirrored)
        row = {} if mirrored else getattr(first.part, "option", None) or {}
        if id is None:  # a bought part outside the catalog: nothing is known about it
            stock, price = Stock("", None, (), False), first.price
            category, url, notes, supply = "", "", ["not in the catalog"], ""
        else:
            found = component(id)
            stock = inventory.look_up(id, first.order_number, variant=first.variant)
            category, url = "" if mirrored else found.category, found.record.product_url or ""
            notes = ["check that this hand is sold"] if mirrored else []
            if by_length(first.part):
                name, needed = found.name, None  # one roll gives every length
                total = robots * sum((run_length(line.part) or 0) * line.quantity for line in group)
                metres = f"{total / 1000:.2f} m needed in all" if total else "the length needed is not known"
                notes = [f"{metres}; sold by length, so measure what is left"]
            price = _team_price(stock, id, first.order_number, row) or first.price
            supply = supply_warning(id, row or chosen_row(id, first.order_number), price)
        if price is not None and price.note:
            notes.append(f"price: {price.note}")
        if price is not None and not price.pack_known:
            singles.add(name)
        out.append(
            {
                "name": name, "component_id": id or "", "order_number": first.order_number,
                "variant": first.variant, "needed": needed, "stock": stock, "price": price,
                "category": category, "supplier": first.manufacturer or url, "notes": notes,
                "supply": supply, "used_by": {place: n * robots for place, n in places.items()}, "row": row,
            }
        )  # fmt: skip
    if singles:
        assumptions.append(f"no pack size is stated, so sold singly: {', '.join(sorted(singles))}")
    return out


def _share(stock: Stock, needed: int | None, used: Counter[int], final: Collection[int]) -> tuple[Stock, int]:
    """(what other lines leave on the shelf for this one, pieces they took), so none is promised twice.

    ``final`` has the rows that no later line uses. Only then is it clear how many spares are left of a count.
    """
    left: list[Item] = []
    still, before = needed or 0, sum(used[id(row)] for row in stock.rows)
    for row in stock.rows:
        spares = row.min_spares if row.quantity is None or id(row) in final else None
        taken_before = {"reserved": row.reserved + used[id(row)], "min_spares": spares}
        left.append(row.model_copy(update=taken_before))
        taken = min(still, left[-1].free or 0)
        used[id(row)] += taken
        still -= taken
    return replace(stock, rows=tuple(left)), before


def _team_price(
    stock: Stock, component_id: str, order_number: str | None, row: Mapping[str, Any] | None = None
) -> Price | None:
    """The replacement cost the team wrote down. That is for one piece, and the supplier may sell packs."""
    for item in stock.rows if stock.exact else ():
        if item.unit_cost is not None:
            raw = component_id.startswith(RAW_STOCK)
            pack = 1 if raw else pack_size(component_id, order_number, row=row)
            cost = round(item.unit_cost * (pack or 1), 2)
            note = "from the team's inventory"
            return Price(cost, cost, item.currency, pack or 1, pack is not None, note)
    return None


def _decide(
    *,
    name: str,
    component_id: str,
    order_number: str | None,
    variant: str,
    needed: int | None,
    stock: Stock,
    price: Price | None,
    category: str,
    supplier: str,
    notes: list[str],
    supply: str,
    used_by: Mapping[str, int],
    inventory: Inventory,
    row: Mapping[str, Any] | None = None,
) -> ProcurementLine:
    asked = needed or 1  # with no count, ask for one and never call it available
    need, free = _NEEDS[stock.rank(asked)], stock.counted
    if needed is None and need is Need.AVAILABLE:
        need = Need.CONFIRM
    have = free
    if need is Need.BUY and not stock.exact:
        have = stock.at_most  # even if every piece of the family is the right one, the rest is missing
    if need is Need.BUY and have:
        need = Need.SHORT
    missing = 0 if need is Need.AVAILABLE else None if needed is None else needed - (have or 0)
    spares, reason = _spares(stock, category, asked)
    record = stock.rows[0] if stock.rows else None
    return ProcurementLine(
        need=need,
        name=name,
        component_id=component_id,
        order_number=order_number,
        variant=variant,
        needed=needed,
        free=free,
        missing=missing,
        spares=spares,
        spares_reason=reason,
        price=price,
        supplier=(record.supplier if record else "") or supplier,
        lead_time_days=record.lead_time_days if record else None,
        why="; ".join([stock.explain(needed), *notes]),
        supply=supply,
        used_by=tuple(sorted(used_by.items())),
        substitutes=()
        if need is Need.AVAILABLE or category not in _MUST_MATCH
        else tuple(substitutes(component_id, order_number, row=row, inventory=inventory)),
    )


def _spares(stock: Stock, category: str, needed: int) -> tuple[int, str]:
    """(pieces to add, why). The team's own number wins over the general advice."""
    wanted, reason = SPARES.get(category, (0, ""))
    if stock.min_spares is not None:
        wanted, reason = stock.min_spares, f"the inventory asks for {stock.min_spares} spare"
    left = max(0, (stock.counted or 0) - needed)
    extra = max(0, wanted - left)
    return extra, reason if extra else ""


def _raw_stock(
    bom: Bom, team: TeamProfile, inventory: Inventory, robots: int, currency: str, assumptions: list[str]
) -> list[dict[str, Any]]:
    """Bars to take from the rack. Sheet and unlisted stock is named, but not counted."""
    from frccad.catalog.registry import component

    cuts, out = cut_list(bom, team=team, robots=robots), []
    assumptions += cuts.assumptions
    for s in cuts.stock:
        places = Counter(subsystem(path) for p in s.pieces for path in p.used_in)
        count = sum(p.quantity for p in s.pieces if not p.estimate)
        guesses = sum(p.quantity for p in s.pieces if p.estimate)
        pieces = f"{count} piece{'s' if count != 1 else ''}"
        if guesses:
            pieces += f", and {guesses} more whose size is only an estimate, so do not order for those yet"
        if s.bars and s.bar_length and not s.too_long:
            needed = len(s.bars)
            notes = [f"bars of {s.bar_length / 25.4:g} in, for {pieces}"]
        else:
            needed, notes = None, [f"for {pieces}", *s.notes]
        number, size, supplier, price, supply = None, "", "", None, ""
        if not s.stock_id.startswith(RAW_STOCK):  # bought as a catalog product, such as roller tube
            record = component(s.stock_id).record
            number, supplier, size = record.part_number, record.manufacturer, s.size
            if len(record.options) <= 1:
                size = ""  # one product, so its number says it all
            price = price_of(s.stock_id, number, currency=currency)
            supply = supply_warning(s.stock_id, {}, price)
        stock = inventory.look_up(s.stock_id, number, variant=size)
        out.append(
            {
                "name": s.label, "component_id": s.stock_id, "order_number": number,
                "variant": size or ("" if number else "raw stock"), "needed": needed, "stock": stock,
                "price": _team_price(stock, s.stock_id, number) or price, "category": "",
                "supplier": supplier, "notes": notes, "supply": supply,
                "used_by": {place: n * robots for place, n in places.items()},
            }
        )  # fmt: skip
    return out


# Substitutes ----------------------------------------------------------------------------------------

# Sizes that must all be known and equal before one part is offered in place of another.
_MUST_MATCH = {
    "belt": ("tooth_shape", "pitch", "width", "teeth", "surface"),
    "sprocket": ("chain_pitch", "teeth", "bore"),
    "pulley": ("tooth_shape", "pitch", "teeth", "bore", "belt_width"),
    "gear": ("diametral_pitch", "pressure_angle", "teeth", "bore"),
    "bearing": ("bore", "outer_diameter_mm", "width_mm"),
    "wheel": ("wheel_kind", "durometer", "outside_diameter", "width", "bore"),
}


def substitutes(
    component_id: str,
    part_number: str | None = None,
    *,
    row: Mapping[str, Any] | None = None,
    inventory: Inventory | None = None,
    limit: int = 3,
) -> list[Substitute]:
    """Catalog parts with the same key sizes, easiest to get first.

    Only sizes both entries state are compared, and all of the listed ones must be known. Strength,
    material, face width or hub shape may still differ, so check before using one. ``row`` is the option row,
    for parts that have no part number.
    """
    from frccad.catalog.registry import component, of_category

    inventory = load_inventory() if inventory is None else inventory
    source = component(component_id)
    row = row or chosen_row(component_id, part_number)
    names = _MUST_MATCH.get(source.category)
    wanted = _sizes(source, row, names) if names else None
    if names is None or wanted is None:
        return []
    mine, out = plain_number(part_number or ""), []
    for other in of_category(source.category):
        for option in other.record.options or [{}]:
            number = option.get("part_number")
            if option == row or (mine and plain_number(str(number or "")) == mine):
                continue  # this very part, perhaps listed under another component
            if _sizes(other, option, names) == wanted:
                rank = availability(other.id, number, inventory=inventory)
                if rank < Rank.UNAVAILABLE:
                    name = ", ".join(filter(None, (option.get("name") or other.name, option.get("material"))))
                    out.append(Substitute(other.id, number, name, names, rank))
    out.sort(key=lambda s: (s.rank, s.component_id, s.part_number or ""))
    return out[:limit]


def _sizes(source: Any, row: Mapping[str, Any], names: Iterable[str]) -> tuple[Any, ...] | None:
    """The named sizes of one option, or None when any of them is missing."""
    from frccad.units import to_internal

    out: list[Any] = []
    worked_out = {
        "tooth_shape": _tooth_shape, "wheel_kind": _wheel_kind, "belt_width": _belt_widths,
        "surface": _belt_surface,
    }  # fmt: skip
    for name in names:
        value = worked_out[name](source, row) if name in worked_out else row.get(name)
        if isinstance(value, dict):
            number = value.get("value")
            value = to_internal(number, value.get("unit", "")) if isinstance(number, (int, float)) else number
        if value is None and name in source.record.values:
            record = source.record.values[name]
            number = record.value
            value = to_internal(number, record.unit) if isinstance(number, (int, float)) else number
        if value is None:
            return None
        out.append(round(value, 3) if isinstance(value, float) else value)
    return tuple(out)


def _wheel_kind(source: Any, row: Mapping[str, Any]) -> str | None:
    """An omni wheel slides sideways and a grip wheel does not, so only wheels of one kind compare."""
    from frccad.parts.wheels import KINDS

    kind = KINDS.get(source.id)
    return f"{kind} {row.get('flaps')}" if kind == "flap" else kind


def _belt_surface(source: Any, row: Mapping[str, Any]) -> str:
    """Rubber-coated belts carry game pieces; plain ones slip."""
    return "coated" if "coated" in source.name.lower() else "plain"


def _belt_widths(source: Any, row: Mapping[str, Any]) -> tuple[float, ...] | None:
    """The belts a pulley takes. None when the catalog gives only the width of the pulley."""
    widths = [w for w in row.get("belt_widths_mm") or [row.get("belt_width_mm")] if w is not None]
    return tuple(sorted(float(w) for w in widths)) or None


def _tooth_shape(source: Any, row: Mapping[str, Any]) -> str | None:
    """HTD and GT2 belts do not mix, even at the same pitch. None when the catalog does not say which."""
    from frccad.catalog.registry import CatalogError
    from frccad.parts.pulleys import belt_profile

    try:
        return belt_profile(source)
    except CatalogError:
        return None


# Everything -----------------------------------------------------------------------------------------


def write_reports(
    assembly: Assembly,
    folder: Path,
    *,
    inventory: Inventory | None = None,
    team: TeamProfile | None = None,
    robots: int = 1,
    settings: str = "",
    tools: Sequence[ToolPart] = (),
) -> list[Path]:
    """Write every list for a design into one folder, and return the files.

    ``settings`` and ``tools`` are explained at :func:`procurement_report`.
    """
    team = team or load_profile()
    bom = build_bom(assembly, currency=CURRENCY.get(team.suppliers.ship_to, "USD"), settings=settings)
    report = procurement_report(bom, inventory=inventory, team=team, robots=robots, tools=tools)
    masses = [{"subsystem": name, **mass.to_dict()} for name, mass in bom.mass_by_subsystem().items()]
    masses.append({"subsystem": "TOTAL", **bom.mass().to_dict()})
    masses = [{**row, "mass_is_for": robots_text(1)} for row in masses]
    return [
        bom.save(folder / "bom.csv"),
        bom.save(folder / "bom.json"),
        cut_list(bom, team=team, robots=robots).save(folder / "cut-list.csv"),
        print_list(bom, team=team, robots=robots).save(folder / "print-list.csv"),
        hardware_list(bom, robots=robots).save(folder / "hardware-list.csv"),
        save_table(folder / "mass-by-subsystem.csv", built_with(settings, masses), lambda: masses),
        report.save(folder / "procurement.csv"),
        report.save(folder / "procurement.json"),
        report.save(folder / "procurement.txt"),
    ]


MANIFEST = "written-by-frccad.json"  # which files in a folder came from which design


def write_part_files(
    design: Assembly | Bom,
    folder: Path,
    *,
    formats: Iterable[str] = ("step", "stl", "3mf", "dxf"),
    include_bought: bool = False,
) -> list[Exported]:
    """One file per distinct part and format, for the parts the team makes and prints.

    STL and 3MF are written for printed parts, and DXF for flat plates; STEP is written for all of them.
    Files that an earlier run wrote for this design are removed when their part has changed or is gone, so
    that nobody makes an old version. A design with a note that starts with ``DO NOT MAKE`` gets no files.
    """
    from frccad.export.dxf import write_dxf
    from frccad.export.meshes import write_3mf, write_stl
    from frccad.export.step import write_part_step
    from frccad.fab.shop import refuse_to_make

    wanted = set(formats)
    if unknown := wanted - {"step", "stl", "3mf", "dxf"}:
        raise ValueError(f"no format {', '.join(sorted(unknown))}; use step, stl, 3mf or dxf")
    if isinstance(design, Assembly):
        refuse_to_make(design)
    bom = build_bom(design) if isinstance(design, Assembly) else design
    names = _file_names(bom)
    folder.mkdir(parents=True, exist_ok=True)
    written = _drop_old_files(folder, bom.assembly, {names[line.key]: line.key for line in bom.on_robot})
    out = []
    try:
        for line in bom.on_robot if include_bought else bom.section(Origin.MADE, Origin.PRINTED):
            part, path = line.part, folder / names[line.key]
            stock = getattr(part.base if isinstance(part, Mirrored) else part, "stock", None)
            done = [write_part_step(part, _with(path, "step"))] if "step" in wanted else []
            if line.origin is Origin.PRINTED:
                done += [write_stl(part, _with(path, "stl"))] if "stl" in wanted else []
                done += [write_3mf(part, _with(path, "3mf"))] if "3mf" in wanted else []
            elif "dxf" in wanted and stock and stock()["form"] == "sheet":
                done.append(write_dxf(part, _with(path, "dxf")))
            if len(line.shop_numbers) > 1:
                note = f"{', '.join(line.shop_numbers)} are the same part, so they share this file"
                done = [replace(e, notes=(note, *e.notes)) for e in done]
            done = [replace(e, notes=tuple(f"{e.path.name}: {n}" for n in e.notes)) for e in done]
            written |= {e.path.name: line.key for e in done}
            out += done
    finally:
        _remember(folder, bom.assembly, written)
    return out


def _with(path: Path, suffix: str) -> Path:
    return path.with_name(f"{path.name}.{suffix}")  # with_suffix() would cut a name such as "plate 0.25"


def _file_names(bom: Bom) -> dict[str, str]:
    """A file name for each part key: every shop number, then the name."""
    from frccad.export.step import product_name

    names = {
        line.key: _file_name(
            f"{' '.join(line.shop_numbers)} {_estimate(line)}{line.part.description}"
            if line.shop_numbers
            else product_name(line.part)
        )
        for line in bom.on_robot
    }
    # Different parts with one name need different files, and most computers treat "Hub" and "hub" as one.
    count = Counter(name.lower() for name in names.values())
    return {key: name if count[name.lower()] == 1 else f"{name}-{key[:6]}" for key, name in names.items()}


def _estimate(line: BomLine) -> str:
    return "ESTIMATE DO NOT CUT " if is_estimate(line.part) else ""


def _file_name(text: str) -> str:
    return re.sub(r"[^A-Za-z0-9.]+", "-", text).strip("-.")[:80] or "part"


def _records(folder: Path) -> dict[str, dict[str, str]]:
    """For each design, the files in the folder and the key of the part each one shows."""
    try:
        return dict(json.loads((folder / MANIFEST).read_text(encoding="utf-8")))
    except (FileNotFoundError, ValueError):
        return {}


def _drop_old_files(folder: Path, design: str, current: Mapping[str, str]) -> dict[str, str]:
    """Remove files of this design that no longer show one of its parts. Returns the ones that still do."""
    kept = {}
    for name, key in _records(folder).get(design, {}).items():
        if current.get(name.rpartition(".")[0]) == key:
            kept[name] = key
        elif Path(name).name == name:  # never leave this folder, whatever the record says
            (folder / name).unlink(missing_ok=True)
    return kept


def _remember(folder: Path, design: str, written: Mapping[str, str]) -> None:
    records = {
        other: {name: key for name, key in files.items() if name not in written}
        for other, files in _records(folder).items()
    }
    records[design] = dict(written)
    text = json.dumps({k: v for k, v in records.items() if v}, indent=2, sort_keys=True, ensure_ascii=False)
    (folder / MANIFEST).write_text(text + "\n", encoding="utf-8", newline="")
