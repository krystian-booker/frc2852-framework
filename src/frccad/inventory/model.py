"""Inventory rows, and what they say about one part."""

from __future__ import annotations

import datetime as dt
import re
from collections.abc import Iterable, Iterator, Mapping
from dataclasses import dataclass
from enum import IntEnum, StrEnum
from typing import Any

from pydantic import BaseModel, ConfigDict, Field, field_validator, model_validator

from frccad.inventory.sizes import RAW_STOCK, facts, includes, stock_key, stock_problem, variant_problem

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
    variants: tuple[str, ...] = ()  # sizes covered, for items with no part number: ("10-32 x 1 in",)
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
    def at_most(self) -> int | None:
        """The most there can be of this part: every free piece of its family. None unless all are counted."""
        free = [row.free for row in self.rows]
        return None if not free or None in free else sum(n or 0 for n in free)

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
        elif not self.exact:  # some of the family are here, but maybe not this one
            ranks = [Rank.COMMON if rank is Rank.LIKELY else rank for rank in ranks]
            if any(row.free is not None for row in self.rows):
                enough = self.at_most is None or self.at_most >= quantity
                ranks.append(Rank.COMMON if enough else Rank.PURCHASE)
        return min(ranks, default=Rank.UNKNOWN)

    def explain(self, quantity: int | None = 1) -> str:
        """One plain sentence for a report. ``None`` means that the number of pieces needed is not known."""
        rank = self.rank(quantity or 1)
        notes = "; ".join(dict.fromkeys(r.note for r in self.rows if r.note))
        needed = "" if quantity is None else f", {quantity} needed"
        family = f"{self.at_most} of this kind counted{needed}; check that they are this exact one"
        said = {
            Rank.IN_STOCK: f"{self.counted} free{needed}",
            Rank.LIKELY: "in stock, but nobody has counted them",
            Rank.COMMON: "the team keeps this kind of part; check that it has this exact one"
            if self.at_most is None
            else family,
            Rank.PURCHASE: "must be bought"
            if self.at_most is None
            else f"{'only' if self.exact else 'at most'} {self.at_most} free{needed}",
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
            what = stock_key(item.component_id) or item.description.lower()
            sizes = tuple(sorted(str(sorted(facts(v).items())) for v in item.variants))
            key = (what, plain_number(item.part_number), sizes, item.location, item.condition)
            if key in seen:
                repeats.append(f"row {n} ({item}) repeats row {seen[key]}; merge them or give a location")
            seen.setdefault(key, n)
            self._by_component.setdefault(stock_key(item.component_id), []).append(item)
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

        The most specific rows win: this part number, then this size, then the whole component, then its
        category. ``variant`` is the size of a part that has no number of its own, such as
        ``"10-32 x 1 in"``. A row that lists variants answers only for those.
        """
        kind = _kind(component_id)
        own = kind.number if kind.is_one_product(kind.number) else ""
        wanted = plain_number(part_number or own)
        if wanted and not kind.is_shared(wanted) and part_number:
            variant = ""  # the number says it all
        rows = self._by_component.get(stock_key(component_id), [])
        numbered = [r for r in rows if r.part_number and plain_number(r.part_number) == wanted]
        if not numbered and wanted:  # the same product may be filed under another component
            numbered = self._by_number.get(wanted, [])
        general = [r for r in rows if not r.part_number]

        def names(row: Item) -> bool:
            """Whether the row can only mean this very part."""
            if row.variants:
                return len(row.variants) == 1 and _is_size(row.variants[0], variant, wanted)
            if variant:
                return False
            return bool(row.part_number) or kind.is_one_product(wanted)

        # A design may not say which version it needs. Then a row for any version may be the right one.
        open_question = not variant and wanted in {"", kind.number} - kind.numbers
        open_question = open_question and not kind.is_one_product(wanted)

        def covers(row: Item) -> bool:
            return open_question or _covers(row, variant, wanted)

        sized = [r for r in general if r.variants]
        whole = [r for r in general if not r.variants]
        for tier in (numbered, sized, whole):
            if exact := [r for r in tier if names(r)]:
                banned = [r for r in general if r.state is State.PROHIBITED and covers(r)]
                return Stock(component_id, part_number, tuple(dict.fromkeys([*exact, *banned])), True)
        # A count of a whole component with its own number is a count of that product, not of its extras.
        other = kind.is_one_product(kind.number) and wanted not in {"", kind.number}
        family = [
            r
            for r in (rows if open_question else (*numbered, *general))
            if covers(r) and not (other and r.quantity is not None and not r.variants)
        ]
        if family:
            return Stock(component_id, part_number, tuple(family), False)
        same_kind = self._by_component.get(CATEGORY + kind.category, []) if kind.category else []
        same_kind = [r for r in same_kind if _covers(r, variant, wanted)]
        return Stock(component_id, part_number, tuple(same_kind), False)

    def problems(self) -> list[str]:
        """Rows that can never match a part, counts that cannot be used, and too many reserved."""
        out = []
        for n, item in enumerate(self.items, 1):
            out += [f"row {n} ({item}): {problem}" for problem in _problems(item)]
            if item.quantity is not None and item.reserved > item.quantity:
                out.append(
                    f"row {n} ({item}): {item.reserved} are reserved but only {item.quantity} are in stock"
                )
        return out


def _problems(item: Item) -> Iterator[str]:
    """What is wrong with the way a row names its part."""
    import difflib

    from frccad.catalog.registry import catalog
    from frccad.catalog.schema import CATEGORIES

    id, counted = item.component_id, item.quantity is not None
    if not id:
        return
    if id.startswith(CATEGORY):
        if id.removeprefix(CATEGORY) not in CATEGORIES:
            yield f"no such category; use one of {', '.join(sorted(CATEGORIES))}"
        elif counted:
            yield "a count for a whole category says nothing about one part; count each part in its own row"
        return
    if id.startswith(RAW_STOCK):
        if problem := stock_problem(id):
            yield problem
        return
    found = catalog().get(id)
    if found is None:
        near = difflib.get_close_matches(id, catalog(), n=1, cutoff=0.6)
        hint = f"; did you mean {near[0]}?" if near else "; leave it empty and use description"
        yield f"the catalog has no {id!r}{hint}"
        return
    kind = _kind(id)
    number = plain_number(item.part_number)
    numbers = kind.numbers | ({kind.number} if kind.number else set())
    if number and numbers and number not in numbers:
        yield f"{id} has no part number {item.part_number}"
    for variant in item.variants:
        if plain_number(variant) not in numbers and (
            problem := variant_problem(variant, found.record, counted=counted)
        ):
            yield problem
    if counted:
        yield from _count_problems(item, kind, found.record.options)


def _count_problems(item: Item, kind: _Kind, options: Iterable[Mapping[str, Any]]) -> Iterator[str]:
    """Why a count cannot be used: it does not say which version was counted."""
    number = plain_number(item.part_number)
    if len(item.variants) > 1:
        yield "one count cannot be shared by several sizes; give each size its own row"
    unclear = kind.is_shared(number) if number else not kind.is_one_product(kind.number)
    if item.variants or not unclear:
        return
    names = [str(row["name"]) for row in options if row.get("name")]
    if kind.numbers:
        what = "part_number"
    elif names and not kind.measured:
        what = f"one you counted in variants, such as {names[0]!r}"
    else:
        what = "size in variants, as the procurement report prints it"
    yield f"this was counted, but {item.component_id} comes in {kind.sizes} versions; give the {what}"


def plain_number(part_number: str) -> str:
    """A part number for comparing. "REV-21-2029-PK4" and "REV-21-2029" are the same part, packed two ways."""
    return re.sub(r"-pk\d+$", "", part_number.strip().lower())


def _covers(row: Item, variant: str, number: str) -> bool:
    """Whether a row with variants covers the wanted size. "10-32" covers "10-32 x 1 in", not "110-32"."""
    return not row.variants or any(
        includes(variant, v) or (number and plain_number(v) == number) for v in row.variants
    )


def _is_size(written: str, variant: str, number: str) -> bool:
    if variant:
        return facts(written) == facts(variant)
    return bool(number) and plain_number(written) == number


# Option rows with one of these describe ways to set up one product, not products to choose from.
_SETUPS = frozenset({"configuration", "stages", "cartridges_including_brake"})


@dataclass(frozen=True, slots=True)
class _Kind:
    """What the catalog says about telling the products of one component apart."""

    category: str = ""
    number: str = ""  # the component's own part number
    numbers: frozenset[str] = frozenset()  # the part numbers of its options
    sizes: int = 0  # how many options there are
    measured: bool = False  # the options have sizes, and not only names

    def is_one_product(self, number: str) -> bool:
        """Whether a row for the whole component can only mean the part with this number."""
        extras = bool(self.numbers) and number not in self.numbers  # such as the shafts sold for a motor
        return self.sizes <= 1 or (bool(number) and number == self.number and extras)

    def is_shared(self, number: str) -> bool:
        """Whether several sizes, such as belts of any length, are sold under this one number."""
        return self.measured and self.sizes > 1 and not self.numbers and number == self.number


def _kind(component_id: str) -> _Kind:
    from frccad.catalog.registry import catalog

    found = catalog().get(component_id)
    if found is None:
        return _Kind()
    rows = [row for row in found.record.options if not _SETUPS & set(row)]
    numbers = frozenset(plain_number(str(row["part_number"])) for row in rows if row.get("part_number"))
    number = plain_number(found.record.part_number or (next(iter(numbers), "") if len(rows) == 1 else ""))
    measured = any(set(row) - {"name", "status", "source", "note"} for row in rows)
    return _Kind(found.category, number, numbers, len(rows), measured)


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
