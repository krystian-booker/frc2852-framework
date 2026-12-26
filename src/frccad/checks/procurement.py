"""Can the bought parts still be had? The catalog knows what is sold, and the inventory what the shop has.

    from frccad.checks.suite import summary, validate

    print(summary(validate(robot, only=["procurement"])))

This only names the parts that can stop the build. ``frc-cad bom`` writes the whole buying list.
"""

from __future__ import annotations

from collections import defaultdict
from collections.abc import Iterator

from frccad.checks.context import Context
from frccad.checks.findings import Finding, Method, check, error, unresolved
from frccad.checks.structure import plain
from frccad.core.assembly import Placed
from frccad.core.part import Origin
from frccad.export.bom import price_of, supply_warning, variant_of
from frccad.inventory import Inventory, Rank
from frccad.inventory.files import team_inventory
from frccad.parts.bought import BoughtPart


@check(
    "procurement.supply",
    "Every bought part can be bought, or is in the shop",
    Method.EXACT,
    assumes=["a part is for sale unless the catalog says that it is discontinued or out of stock"],
    limits=[
        "the catalog's word is as old as the day it was read; look at the shop's page before you order",
        "does not know what other robots and projects need from the same shelf",
        "the tube, sheet, bar and filament that parts are made from are judged by manufacturing.stock",
    ],
)
def supply(ctx: Context) -> Iterator[Finding]:
    try:
        inventory = team_inventory()
    except FileNotFoundError:
        inventory = Inventory()
    same: dict[tuple[str, str | None, str], list[Placed]] = defaultdict(list)
    for p in ctx.examine(p for p in ctx.parts if p.part.origin is Origin.BOUGHT and not p.part.comes_with):
        part = plain(p.part)
        if isinstance(part, BoughtPart):
            same[part.component_id, part.order_number, variant_of(part)].append(p)
    for (id, number, variant), found in same.items():
        part = plain(found[0].part)
        assert isinstance(part, BoughtPart)
        stock, needed = inventory.look_up(id, number, variant=variant), len(found)
        name = f"{part.description} ({' '.join(filter(None, (number or id, variant)))}), {needed} used"
        shelf, paths = stock.explain(needed), [p.path for p in found]
        if stock.rank(needed) in (Rank.UNAVAILABLE, Rank.PROHIBITED):
            yield error(
                f"{name}: {shelf}", *paths,
                fix="use another part, or correct its row in team/inventory.csv",
            )  # fmt: skip
            continue
        warned = supply_warning(id, part.option, price_of(id, number, row=part.option))
        if warned and stock.rank(needed) is not Rank.IN_STOCK:
            yield unresolved(
                f"{name}, may not be for sale: {warned}. Inventory: {shelf}", *paths,
                fix="count what the shop has and write it in team/inventory.csv. If that is too few, find "
                "out when it can be had, or design with another part",
                measured=stock.counted, limit=needed,
            )  # fmt: skip
