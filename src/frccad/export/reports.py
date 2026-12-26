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

import re
from collections import Counter
from collections.abc import Iterable, Mapping
from dataclasses import dataclass
from enum import StrEnum
from pathlib import Path
from typing import Any

from frccad.core.assembly import Assembly
from frccad.core.features import MadePart
from frccad.core.part import Mirrored, Origin
from frccad.export.bom import (
    UNKNOWN,
    Bom,
    Cost,
    Price,
    build_bom,
    by_length,
    chosen_row,
    cut_list,
    hardware_list,
    identity,
    price_of,
    print_list,
    run_length,
    save_table,
    subsystem,
)
from frccad.export.step import Exported
from frccad.inventory import Inventory, Rank, Stock, availability, load_inventory
from frccad.inventory.model import RAW_STOCK, plain_number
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
        return f"{self.name} [{number}] (same {same}; availability: {rank})"


@dataclass(frozen=True, slots=True)
class ProcurementLine:
    """One thing the design needs, from every place it is used."""

    need: Need
    name: str
    component_id: str
    order_number: str | None
    variant: str
    needed: int | None  # None for sheet, because the cut list cannot say how many sheets
    free: int | None  # counted and not reserved; None when nobody has counted
    missing: int | None  # pieces to buy if no uncounted stock turns up
    spares: int  # extra pieces to have at competition
    spares_reason: str
    price: Price | None
    supplier: str
    lead_time_days: int | None
    why: str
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
            "used_by": [f"{name}: {n}" for name, n in self.used_by],
            "substitutes": [s.describe() for s in self.substitutes],
        }


@dataclass(frozen=True, slots=True)
class ProcurementReport:
    assembly: str
    robots: int
    lines: tuple[ProcurementLine, ...]
    assumptions: tuple[str, ...]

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

    def to_dict(self) -> dict[str, Any]:
        return {
            "assembly": self.assembly,
            "robots": self.robots,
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
        return save_table(path, [line.to_dict() for line in self.lines], self.to_dict)

    def to_text(self) -> str:
        """The whole report in plain words, most urgent first."""
        titles = {
            Need.REPLACE: "Change the design: these may not be used, or cannot be had",
            Need.SHORT: "Not enough in stock",
            Need.BUY: "To buy",
            Need.CONFIRM: "Look for these before ordering",
            Need.AVAILABLE: "In stock",
        }
        robots = f" for {self.robots} robots" if self.robots > 1 else ""
        out = [f"Procurement for {self.assembly}{robots}", "Advice only. Nothing was bought or reserved.", ""]
        for need, title in titles.items():
            lines = self.of(need)
            if not lines:
                continue
            out.append(f"{title} ({len(lines)})")
            for line in lines:
                number = line.order_number or line.variant or "order number unknown"
                count = "quantity unknown" if line.needed is None else f"{line.needed} needed"
                out.append(f"  {line.name} [{number}]: {count}; {line.why}")
                if line.missing and line.price and need in {Need.BUY, Need.SHORT}:
                    cost = Cost.of([(line.name, line.missing, line.price)]).describe()
                    out.append(f"      buy {line.missing} for {cost}")
                out += [f"      may be replaced by {s.describe()}" for s in line.substitutes]
            out.append("")
        if self.spares:
            out.append(f"Suggested spares ({len(self.spares)})")
            out += [f"  {line.name}: {line.spares} more; {line.spares_reason}" for line in self.spares]
            out.append("")
        out.append(f"To buy: {self.cost_to_buy().describe()}")
        if self.confirm:
            out.append(f"Extra if none of the unconfirmed parts is found: {self._extra()}")
        if self.spares:
            out.append(f"Spares: {self.cost_of_spares().describe()}")
        if self.assumptions:
            out += ["", "Assumptions", *(f"  {a}" for a in self.assumptions)]
        return "\n".join(out) + "\n"

    def _extra(self) -> str:
        return self.cost_if_nothing_is_found().describe()


def _cost(lines: Iterable[ProcurementLine]) -> Cost:
    return Cost.of((line.name, line.missing, line.price) for line in lines)


def procurement_report(
    design: Assembly | Bom,
    *,
    inventory: Inventory | None = None,
    team: TeamProfile | None = None,
    robots: int = 1,
) -> ProcurementReport:
    """Compare what the design needs with what the team has. ``robots`` multiplies every quantity.

    Raw bars are included: the cut list says how many, and the inventory row is found by its stock id.
    """
    from frccad.catalog.registry import component

    if robots < 1:
        raise ValueError("robots must be at least 1")
    team = team or load_profile()
    inventory = load_inventory() if inventory is None else inventory
    currency = CURRENCY.get(team.suppliers.ship_to, "USD")
    bom = build_bom(design, currency=currency) if isinstance(design, Assembly) else design
    groups: dict[tuple[str, ...], list[Any]] = {}
    for line in bom.bought:
        if line.comes_with_another_part:
            continue
        groups.setdefault(identity(line), []).append(line)
    out, assumptions = [], [f"inventory: {p}" for p in inventory.problems()]
    singles = []
    for group in groups.values():
        first, name = group[0], group[0].name
        needed = robots * sum(line.quantity for line in group)
        places = Counter(subsystem(path) for line in group for path in line.used_in)
        id = first.component_id
        if id is None:  # a bought part outside the catalog: nothing is known about it
            stock, category, url, notes = Stock("", None, (), False), "", "", ["not in the catalog"]
        else:
            found = component(id)
            stock = inventory.look_up(id, first.order_number, variant=first.variant)
            category, url = found.category, found.record.product_url or ""
            notes = []
            if by_length(first.part):
                name = found.name  # one roll gives every length
                total = robots * sum((run_length(line.part) or 0) * line.quantity for line in group)
                metres = f"{total / 1000:.2f} m in all, " if total else ""
                notes = [f"{metres}sold by length, so one roll may be enough"]
        price = _team_price(stock) or first.price
        if price is not None and not price.pack_known:
            singles.append(name)
        out.append(
            _decide(
                name=name, component_id=id or "", order_number=first.order_number,
                variant=first.variant, needed=needed, stock=stock, price=price, category=category,
                supplier=first.manufacturer or url, notes=notes,
                used_by={place: n * robots for place, n in places.items()}, inventory=inventory,
                row=getattr(first.part, "option", None),
            )
        )  # fmt: skip
    out += _raw_stock(bom, team, inventory, robots, currency, assumptions)
    if singles:
        assumptions.append(f"no pack size is stated, so sold singly: {', '.join(sorted(set(singles)))}")
    order = list(Need)
    out.sort(key=lambda p: (order.index(p.need), p.name, p.order_number or "", p.variant))
    return ProcurementReport(bom.assembly, robots, tuple(out), tuple(assumptions))


def _team_price(stock: Stock) -> Price | None:
    """The replacement cost the team wrote down, which is for one piece."""
    for row in stock.rows if stock.exact else ():
        if row.unit_cost is not None:
            return Price(row.unit_cost, row.unit_cost, row.currency, note="from the team's inventory")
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
    used_by: Mapping[str, int],
    inventory: Inventory,
    row: Mapping[str, Any] | None = None,
) -> ProcurementLine:
    asked = needed or 1  # with no count, ask for one and never call it available
    rank, free = stock.rank(asked), stock.counted
    need = _NEEDS[rank]
    if needed is None and need is Need.AVAILABLE:
        need = Need.CONFIRM
    if need is Need.BUY and free:
        need = Need.SHORT
    missing = 0 if need is Need.AVAILABLE else None if needed is None else needed - (free or 0)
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
        why="; ".join([stock.explain(asked), *notes]),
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
) -> list[ProcurementLine]:
    """Bars to take from the rack. Sheet and unlisted stock is named, but not counted."""
    cuts, out = cut_list(bom, team=team, robots=robots), []
    assumptions += cuts.assumptions
    for s in cuts.stock:
        stock = inventory.look_up(s.stock_id)
        places = Counter(subsystem(path) for p in s.pieces for path in p.used_in)
        count = sum(p.quantity for p in s.pieces)
        pieces = f"{count} piece{'s' if count != 1 else ''}"
        if s.bars and s.bar_length and not s.too_long:
            needed = len(s.bars)
            notes = [f"bars of {s.bar_length / 25.4:g} in, for {pieces}"]
        else:
            needed, notes = None, [f"for {pieces}", *s.notes]
        price = _team_price(stock)
        if price is None and not s.stock_id.startswith(RAW_STOCK):
            price = price_of(s.stock_id, currency=currency)
        line = _decide(
            name=s.label, component_id=s.stock_id, order_number=None, variant="raw stock", needed=needed,
            stock=stock, price=price, category="", supplier="", notes=notes,
            used_by={place: n * robots for place, n in places.items()}, inventory=inventory,
        )  # fmt: skip
        out.append(line)
    return out


# Substitutes ----------------------------------------------------------------------------------------

# Sizes that must all be known and equal before one part is offered in place of another.
_MUST_MATCH = {
    "belt": ("tooth_shape", "pitch", "width", "teeth"),
    "sprocket": ("chain_pitch", "teeth", "bore"),
    "pulley": ("tooth_shape", "pitch", "teeth", "bore"),
    "gear": ("diametral_pitch", "pressure_angle", "teeth", "bore"),
    "bearing": ("bore", "outer_diameter_mm", "width_mm"),
    "wheel": ("outside_diameter", "width", "bore"),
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
    coating, face width or hub shape may still differ, so check before using one. ``row`` is the option row,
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
                    name = str(option.get("name") or other.name)
                    out.append(Substitute(other.id, number, name, names, rank))
    out.sort(key=lambda s: (s.rank, s.component_id, s.part_number or ""))
    return out[:limit]


def _sizes(source: Any, row: Mapping[str, Any], names: Iterable[str]) -> tuple[Any, ...] | None:
    """The named sizes of one option, or None when any of them is missing."""
    from frccad.units import to_internal

    out: list[Any] = []
    for name in names:
        value = _tooth_shape(source) if name == "tooth_shape" else row.get(name)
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


def _tooth_shape(source: Any) -> str | None:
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
) -> list[Path]:
    """Write every list for a design into one folder, and return the files."""
    team = team or load_profile()
    bom = build_bom(assembly, currency=CURRENCY.get(team.suppliers.ship_to, "USD"))
    report = procurement_report(bom, inventory=inventory, team=team, robots=robots)
    masses = [{"subsystem": name, **mass.to_dict()} for name, mass in bom.mass_by_subsystem().items()]
    masses.append({"subsystem": "TOTAL", **bom.mass().to_dict()})
    return [
        bom.save(folder / "bom.csv"),
        bom.save(folder / "bom.json"),
        cut_list(bom, team=team).save(folder / "cut-list.csv"),
        print_list(bom, team=team).save(folder / "print-list.csv"),
        hardware_list(bom).save(folder / "hardware-list.csv"),
        save_table(folder / "mass-by-subsystem.csv", masses, lambda: masses),
        report.save(folder / "procurement.csv"),
        report.save(folder / "procurement.json"),
        report.save(folder / "procurement.txt"),
    ]


def write_part_files(
    design: Assembly | Bom,
    folder: Path,
    *,
    formats: Iterable[str] = ("step", "stl", "3mf", "dxf"),
    include_bought: bool = False,
) -> list[Exported]:
    """One file per distinct part and format, for the parts the team makes and prints.

    STL and 3MF are written for printed parts, and DXF for flat plates; STEP is written for all of them.
    """
    from frccad.export.dxf import write_dxf
    from frccad.export.meshes import write_3mf, write_stl
    from frccad.export.step import product_name, write_part_step

    wanted = set(formats)
    if unknown := wanted - {"step", "stl", "3mf", "dxf"}:
        raise ValueError(f"no format {', '.join(sorted(unknown))}; use step, stl, 3mf or dxf")
    bom = build_bom(design) if isinstance(design, Assembly) else design
    lines = bom.on_robot if include_bought else bom.section(Origin.MADE, Origin.PRINTED)
    # Most computers treat "Hub" and "hub" as one file name.
    names = Counter(_file_name(product_name(line.part)).lower() for line in lines)
    out = []
    for line in lines:
        name = _file_name(product_name(line.part))
        if names[name.lower()] > 1:  # different parts with one name need different files
            name = f"{name}-{line.key[:6]}"
        printed = line.origin is Origin.PRINTED
        if "step" in wanted:
            out.append(write_part_step(line.part, folder / f"{name}.step"))
        if printed and "stl" in wanted:
            out.append(write_stl(line.part, folder / f"{name}.stl"))
        if printed and "3mf" in wanted:
            out.append(write_3mf(line.part, folder / f"{name}.3mf"))
        base = line.part.base if isinstance(line.part, Mirrored) else line.part
        if "dxf" in wanted and not printed and isinstance(base, MadePart) and base.stock()["form"] == "sheet":
            out.append(write_dxf(line.part, folder / f"{name}.dxf"))
    return out


def _file_name(text: str) -> str:
    return re.sub(r"[^A-Za-z0-9.]+", "-", text).strip("-.")[:80] or "part"
