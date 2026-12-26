"""What the team owns, kept apart from what the catalog lists.

The catalog says a part exists. The inventory says whether the team has one. Neither implies the other.

Example::

    from frccad.inventory import Rank, availability, load_inventory

    availability("rev.maxplanetary-base-kit")  # Rank.LIKELY: on the shelf, not counted
    availability("rev.maxplanetary-cartridge", "REV-21-2103")  # Rank.COMMON: some ratios, maybe not 5:1
    availability("rev.linear-actuator-12in")  # Rank.UNKNOWN: nobody has recorded one

    inventory = load_inventory()  # team/inventory.csv
    inventory.look_up("unbrako.socket-head-cap-screw-inch", variant="10-32 x 1 in").explain()

A lower rank is easier to get, so ``sorted(options, key=lambda o: availability(...))`` puts what the team
already has first. Nothing in this package buys, reserves or changes stock.
"""

from frccad.inventory.files import find_inventory, load_inventory, save_inventory
from frccad.inventory.model import (
    Condition,
    Inventory,
    InventoryError,
    Item,
    Rank,
    State,
    Stock,
    availability,
)
from frccad.inventory.sources import FileSource, InventorySource, inventory_from_rows

__all__ = [
    "Condition",
    "FileSource",
    "Inventory",
    "InventoryError",
    "InventorySource",
    "Item",
    "Rank",
    "State",
    "Stock",
    "availability",
    "find_inventory",
    "inventory_from_rows",
    "load_inventory",
    "save_inventory",
]
