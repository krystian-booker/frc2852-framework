"""Change catalog files from a script, without disturbing the rest of the file.

    from frccad.catalog.editing import editing

    with editing() as parts:
        rail = parts["rev.example"]
        rail["values"]["mass"] = {"value": 23.0, "unit": "g", "status": "provisional", "source": "s1"}

``parts`` maps each id to its plain data. Files are written only when the block ends without an error and
every record still passes the catalog's own rules. ``parts.add(record, like="rev.pdh")`` adds a component
to the file that holds another one. Give every number a source: see ``docs/guides/catalog.md``.
"""

from __future__ import annotations

from collections.abc import Iterator
from contextlib import contextmanager
from pathlib import Path
from typing import Any

import yaml

from frccad.catalog import registry
from frccad.catalog.schema import CatalogFile

HEADER = "# Catalog data. Values are in the source's own unit. Research notes: docs/research/\n"


class _Style(yaml.SafeDumper):
    """Small mappings on one line, larger ones spread out, as in the existing files."""

    def ignore_aliases(self, data: Any) -> bool:
        return True


def _mapping(dumper: yaml.SafeDumper, data: dict[Any, Any]) -> yaml.Node:
    leaf = all(not isinstance(v, dict) for v in data.values()) and "id" not in data
    return dumper.represent_mapping("tag:yaml.org,2002:map", data.items(), flow_style=leaf)


def _sequence(dumper: yaml.SafeDumper, data: list[Any]) -> yaml.Node:
    leaf = all(not isinstance(v, (dict, list)) for v in data)
    return dumper.represent_sequence("tag:yaml.org,2002:seq", data, flow_style=leaf)


_Style.add_representer(dict, _mapping)
_Style.add_representer(list, _sequence)


def to_text(components: list[dict[str, Any]]) -> str:
    body = yaml.dump(
        {"components": components}, Dumper=_Style, sort_keys=False, width=130, allow_unicode=True
    )
    return HEADER + body


class Parts(dict[str, dict[str, Any]]):
    """Every component's plain data by id, and the file each one belongs to."""

    def __init__(self, folder: Path) -> None:
        super().__init__()
        paths = sorted(folder.glob("*.yaml"))
        self.files = {p: yaml.safe_load(p.read_text("utf-8"))["components"] for p in paths}
        for records in self.files.values():
            self.update({r["id"]: r for r in records})

    def add(self, record: dict[str, Any], *, like: str) -> None:
        if record["id"] in self:
            raise registry.CatalogError(f"{record['id']} is already in the catalog")
        next(r for r in self.files.values() if any(c["id"] == like for c in r)).append(record)
        self[record["id"]] = record


@contextmanager
def editing(folder: Path = registry.DATA) -> Iterator[Parts]:
    """Read the catalog, let the block change it, check it, and write the files that changed."""
    parts = Parts(folder)
    yield parts
    texts = {path: to_text(records) for path, records in parts.files.items()}
    for path, text in texts.items():
        try:
            CatalogFile.model_validate(yaml.safe_load(text))
        except ValueError as problem:
            raise registry.CatalogError(f"{path.name} was not changed: {problem}") from problem
    for path, text in texts.items():
        if path.read_text("utf-8") != text:
            path.write_text(text, "utf-8", newline="\n")
    registry.catalog.cache_clear()
