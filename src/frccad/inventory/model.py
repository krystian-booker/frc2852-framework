"""Inventory rows, and what they say about one part."""

from __future__ import annotations

import datetime as dt
import re
from collections.abc import Iterable, Iterator
from dataclasses import dataclass
from enum import IntEnum, StrEnum
from typing import Any

from pydantic import BaseModel, ConfigDict, Field, field_validator, model_validator

RAW_STOCK = "stock."  # ids for uncut bars and sheets, such as "stock.tube-1x2x0.125-6061-t6"
CATEGORY = "category:"  # "category:belt" covers every catalog belt that has no row of its own


class InventoryError(ValueError):
    """An inventory file has bad rows. The message lists every one of them with its line number."""

    def __init__(self, where: str, problems: Iterable[str]) -> None:
        self.problems = list(problems)
        listed = "\n".join(f"  {p}" for p in self.problems)
        super().__init__(f"{where} has {len(self.problems)} problem(s):\n{listed}")


class State(StrEnum):
    """What is known about having an item."""

    IN_STOCK_VERIFIED_QUANTITY = "in_stock_verified_quantity"  # someone counted them
    IN_STOCK_UNKNOWN_QUANTITY = "in_stock_unknown_quantity"  # the team has some of this very product
    COMMONLY_STOCKED = "commonly_stocked"  # the team keeps this kind of thing; check for this exact one
    AVAILABLE_TO_PURCHASE = "available_to_purchase"
    SPECIAL_ORDER = "special_order"  # can be had, but slowly or in bulk
    UNAVAILABLE = "unavailable"
    PROHIBITED = "prohibited"  # the team or the rules do not allow it
    UNKNOWN = "unknown"


class Condition(StrEnum):
    NEW = "new"
    USED = "used"
    DAMAGED = "damaged"  # not counted as usable
    UNKNOWN = "unknown"


class Rank(IntEnum):
    """How easily the team can get enough of an item. Lower is better, so ranks sort directly."""

    IN_STOCK = 0  # counted, and enough are free
    LIKELY = 1  # the team has this product, but nobody has counted it
    COMMON = 2  # the team keeps this kind of thing; the exact item needs checking
    PURCHASE = 3  # must be bought, or there are too few
    SPECIAL_ORDER = 4
    UNKNOWN = 5  # no record at all
    UNAVAILABLE = 6
    PROHIBITED = 7


_RANKS = {
    State.IN_STOCK_UNKNOWN_QUANTITY: Rank.LIKELY,
    State.COMMONLY_STOCKED: Rank.COMMON,
    State.AVAILABLE_TO_PURCHASE: Rank.PURCHASE,
    State.SPECIAL_ORDER: Rank.SPECIAL_ORDER,
    State.UNAVAILABLE: Rank.UNAVAILABLE,
    State.PROHIBITED: Rank.PROHIBITED,
    State.UNKNOWN: Rank.UNKNOWN,
}


class Item(BaseModel):
    """One row of the inventory.

    Quantities count single pieces, not packs: a full 4-pack of wheels is 4. Raw bars and sheets count as
    one each.
    """

    model_config = ConfigDict(extra="forbid", frozen=True, str_strip_whitespace=True)

    component_id: str = ""  # a catalog id, "category:belt", or "stock...." for raw bars; may be empty
    part_number: str = ""  # one row of the component's options; empty covers every option
    variants: tuple[str, ...] = ()  # sizes covered, for items with no part number, such as ("10-32",)
    description: str = ""
    manufacturer: str = ""
    state: State
    quantity: int | None = Field(default=None, ge=0)
    reserved: int = Field(default=0, ge=0)  # promised to something else
    min_spares: int | None = Field(default=None, ge=0)  # keep this many after the robot is built
    location: str = ""
    condition: Condition = Condition.UNKNOWN
    unit_cost: float | None = Field(default=None, ge=0)  # to replace one piece
    currency: str = Field(default="", pattern="^([A-Z]{3})?$")
    supplier: str = ""
    lead_time_days: int | None = Field(default=None, ge=0)
    counted_on: dt.date | None = None
    note: str = ""

    @field_validator("state", mode="before")
    @classmethod
    def _plain_words(cls, value: Any) -> Any:
        """Accept "In stock, verified quantity" as well as ``in_stock_verified_quantity``."""
        return re.sub(r"[^a-z]+", "_", value.lower()).strip("_") if isinstance(value, str) else value

    @field_validator("variants")
    @classmethod
    def _no_separator(cls, value: tuple[str, ...]) -> tuple[str, ...]:
        if any(";" in v or not v.strip() for v in value):
            raise ValueError("a variant may not be empty or contain ';', which separates variants in CSV")
        return tuple(v.strip() for v in value)

    @model_validator(mode="after")
    def _consistent(self) -> Item:
        if not (self.component_id or self.description):
            raise ValueError("give a component_id, or a description for something not in the catalog")
        counted = self.state is State.IN_STOCK_VERIFIED_QUANTITY
        if counted and self.quantity is None:
            raise ValueError(
                "a verified quantity needs a quantity; use in_stock_unknown_quantity without one"
            )
        if not counted and self.quantity is not None:
            raise ValueError(
                f"quantity {self.quantity} needs state in_stock_verified_quantity, not {self.state.value}"
            )
        if (self.unit_cost is None) != (not self.currency):
            raise ValueError("unit_cost and currency go together, such as 12.50 and CAD")
        return self

    @property
    def free(self) -> int | None:
        """Usable pieces that are not reserved. None when nobody has counted them."""
        if self.quantity is None:
            return None
        return 0 if self.condition is Condition.DAMAGED else max(0, self.quantity - self.reserved)

    def __str__(self) -> str:
        return " ".join(filter(None, (self.component_id or self.description, self.part_number)))


@dataclass(frozen=True, slots=True)
class Stock:
    """What the inventory says about one part. ``rows`` is empty when it says nothing."""

    component_id: str
    part_number: str | None
    rows: tuple[Item, ...]
    exact: bool  # the rows name this very part, not just its family

    @property
    def counted(self) -> int | None:
        """Free pieces, or None when nobody has counted this very part. A family's count does not say."""
        if not self.exact:
            return None
        free = [row.free for row in self.rows if row.free is not None]
        return sum(free) if free else None

    @property
    def min_spares(self) -> int | None:
        return max((r.min_spares for r in self.rows if r.min_spares is not None), default=None)

    def rank(self, quantity: int = 1) -> Rank:
        """How easily the team can get this many pieces."""
        ranks = [_RANKS[row.state] for row in self.rows if row.state in _RANKS and not _broken(row)]
        if Rank.PROHIBITED in ranks:
            return Rank.PROHIBITED
        if self.counted is not None:
            ranks.append(Rank.IN_STOCK if self.counted >= quantity else Rank.PURCHASE)
        elif any(row.free for row in self.rows):
            ranks.append(Rank.COMMON)  # some of the family are here, but maybe not this one
        return min(ranks, default=Rank.UNKNOWN)

    def explain(self, quantity: int = 1) -> str:
        """One plain sentence for a report."""
        rank = self.rank(quantity)
        notes = "; ".join(dict.fromkeys(r.note for r in self.rows if r.note))
        said = {
            Rank.IN_STOCK: f"{self.counted} free, {quantity} needed",
            Rank.LIKELY: "in stock, but nobody has counted them",
            Rank.COMMON: "the team keeps this kind of part; check that it has this exact one",
            Rank.PURCHASE: "must be bought"
            if self.counted is None
            else f"only {self.counted} free, {quantity} needed",
            Rank.SPECIAL_ORDER: "special order, so allow extra time",
            Rank.UNKNOWN: "no inventory record; look for it before ordering",
            Rank.UNAVAILABLE: "marked unavailable; choose another part",
            Rank.PROHIBITED: "marked prohibited; choose another part",
        }[rank]
        return f"{said} ({notes})" if notes else said


def _broken(row: Item) -> bool:
    return row.condition is Condition.DAMAGED and _RANKS.get(row.state, Rank.UNKNOWN) <= Rank.COMMON


class Inventory:
    """Every row, with lookup by component and part number. Rows keep the order of the file."""

    def __init__(self, items: Iterable[Item] = ()) -> None:
        self.items = tuple(items)
        self._by_component: dict[str, list[Item]] = {}
        self._by_number: dict[str, list[Item]] = {}
        seen: dict[tuple[Any, ...], int] = {}
        repeats = []
        for n, item in enumerate(self.items, 1):
            what = item.component_id or item.description
            key = (what.lower(), plain_number(item.part_number), item.variants, item.location, item.condition)
            if key in seen:
                repeats.append(f"row {n} ({item}) repeats row {seen[key]}; merge them or give a location")
            seen.setdefault(key, n)
            self._by_component.setdefault(item.component_id.lower(), []).append(item)
            if item.part_number:
                self._by_number.setdefault(plain_number(item.part_number), []).append(item)
        if repeats:
            raise InventoryError("the inventory", repeats)

    def __len__(self) -> int:
        return len(self.items)

    def __iter__(self) -> Iterator[Item]:
        return iter(self.items)

    def look_up(self, component_id: str, part_number: str | None = None, *, variant: str = "") -> Stock:
        """What the team has of one part.

        The most specific rows win: this part number, then the whole component, then its category.
        ``variant`` describes a size that has no part number, such as ``"10-32 x 1 in"``. A row that lists
        variants answers only for those.
        """
        category, only, has_options = _catalog_facts(component_id)
        rows = self._by_component.get(component_id.lower(), [])
        wanted = plain_number(part_number or ("" if has_options else only))
        family = [r for r in rows if not r.part_number and _covers(r, f"{variant} {part_number or ''}")]
        exact = [r for r in rows if r.part_number and plain_number(r.part_number) == wanted]
        if not exact and wanted:  # the same product may be filed under another component
            exact = self._by_number.get(wanted, [])
        if exact:
            banned = [r for r in family if r.state is State.PROHIBITED]
            return Stock(component_id, part_number, (*exact, *banned), True)
        if family:
            named = any(variant.strip().lower() == v.lower() for r in family for v in r.variants)
            return Stock(component_id, part_number, tuple(family), named or not has_options)
        kind = self._by_component.get(CATEGORY + category, []) if category else []
        kind = [r for r in kind if _covers(r, variant)]
        return Stock(component_id, part_number, tuple(kind), False)

    def problems(self) -> list[str]:
        """Rows that can never match a part, or that promise more than there is."""
        import difflib

        from frccad.catalog.registry import catalog
        from frccad.catalog.schema import CATEGORIES

        known, out = catalog(), []
        for n, item in enumerate(self.items, 1):
            where = f"row {n} ({item})"
            if item.component_id.startswith(CATEGORY):
                if item.component_id.removeprefix(CATEGORY) not in CATEGORIES:
                    out.append(f"{where}: no such category; use one of {', '.join(sorted(CATEGORIES))}")
            elif item.component_id and not item.component_id.startswith(RAW_STOCK):
                found = known.get(item.component_id)
                if found is None:
                    near = difflib.get_close_matches(item.component_id, known, n=1, cutoff=0.6)
                    hint = f"; did you mean {near[0]}?" if near else "; leave it empty and use description"
                    out.append(f"{where}: the catalog has no {item.component_id!r}{hint}")
                    continue
                numbers = {str(o["part_number"]) for o in found.record.options if o.get("part_number")}
                numbers |= {found.record.part_number} if found.record.part_number else set()
                plain = {plain_number(number) for number in numbers}
                if item.part_number and plain and plain_number(item.part_number) not in plain:
                    out.append(f"{where}: {item.component_id} has no part number {item.part_number}")
            if item.quantity is not None and item.reserved > item.quantity:
                out.append(f"{where}: {item.reserved} are reserved but only {item.quantity} are in stock")
        return out


def plain_number(part_number: str) -> str:
    """A part number for comparing. "REV-21-2029-PK4" and "REV-21-2029" are the same part, packed two ways."""
    return re.sub(r"-pk\d+$", "", part_number.strip().lower())


def _covers(row: Item, wanted: str) -> bool:
    """Whether a row with variants covers the wanted size. "10-32" matches "10-32 x 1 in", not "110-32"."""
    if not row.variants:
        return True
    return any(
        re.search(rf"(?<![\w./-]){re.escape(v.lower())}(?![\w./-])", wanted.lower()) for v in row.variants
    )


def _catalog_facts(component_id: str) -> tuple[str, str, bool]:
    """(category, the component's own part number, whether it comes in several options)."""
    from frccad.catalog.registry import catalog

    found = catalog().get(component_id)
    if found is None:
        return "", "", False
    return found.category, found.record.part_number or "", len(found.record.options) > 1


def availability(
    component_id: str,
    part_number: str | None = None,
    *,
    variant: str = "",
    quantity: int = 1,
    inventory: Inventory | None = None,
) -> Rank:
    """How easily the team can get a part. **Lower is better**: 0 is in stock, 7 is prohibited.

    Uses ``team/inventory.csv`` unless ``inventory`` is given.
    """
    if inventory is None:
        from frccad.inventory.files import team_inventory

        inventory = team_inventory()
    return inventory.look_up(component_id, part_number, variant=variant).rank(quantity)
