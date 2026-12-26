"""Connecting an outside inventory system.

frccad needs one thing from any system: its rows. Write a class with a ``read`` method that returns an
:class:`~frccad.inventory.model.Inventory`, and pass the result wherever ``inventory=`` is accepted::

    class ShopApp:
        name = "team shop app"

        def read(self) -> Inventory:
            rows = fetch_from_the_app()  # your code
            return inventory_from_rows(
                {"component_id": r["sku"], "state": "in_stock_verified_quantity", "quantity": r["count"]}
                for r in rows
            )

    report = procurement_report(robot, inventory=ShopApp().read())

There is no write method on purpose. frccad never reserves or buys anything, so it only ever reads.
"""

from __future__ import annotations

from collections.abc import Iterable, Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Protocol, runtime_checkable

from frccad.inventory.files import checked, load_inventory
from frccad.inventory.model import Inventory


@runtime_checkable
class InventorySource(Protocol):
    """Anything that can list what the team has. ``name`` appears in error messages."""

    @property
    def name(self) -> str: ...

    def read(self) -> Inventory:
        """Every row, now. Raise ``InventoryError`` when the system returns rows that make no sense."""
        ...


@dataclass(frozen=True, slots=True)
class FileSource:
    """The CSV or JSON file as a source: the one used today, and the example to copy."""

    path: Path

    @property
    def name(self) -> str:
        return self.path.name

    def read(self) -> Inventory:
        return load_inventory(self.path)


def inventory_from_rows(rows: Iterable[Mapping[str, Any]], name: str = "the inventory source") -> Inventory:
    """Rows of field names and values as an inventory, with every bad row reported by its number.

    The fields are those of :class:`~frccad.inventory.model.Item`.
    """
    return checked(((f"row {n}", row) for n, row in enumerate(rows, 1)), name)
