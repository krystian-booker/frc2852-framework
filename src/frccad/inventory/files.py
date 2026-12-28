"""Inventory files: CSV for students and spreadsheets, JSON for programs. Both hold the same rows."""

from __future__ import annotations

import csv
import io
import json
import re
from collections.abc import Iterable, Mapping
from functools import cache
from pathlib import Path
from typing import Any

from pydantic import ValidationError

from frccad.inventory.model import Inventory, InventoryError, Item

FIELDS = tuple(Item.model_fields)


def find_inventory(start: Path | None = None) -> Path:
    """``team/inventory.csv`` in this folder or the nearest folder above it."""
    here = (start or Path.cwd()).resolve()
    for folder in (here, *here.parents):
        candidate = folder / "team" / "inventory.csv"
        if candidate.exists():
            return candidate
    raise FileNotFoundError(
        f"no team/inventory.csv in {here} or any folder above it; "
        f"pass inventory=Inventory() to work without one"
    )


def load_inventory(path: Path | None = None) -> Inventory:
    """Read a ``.csv`` or ``.json`` inventory. Bad rows raise one error that lists them all by line."""
    path = path or find_inventory()
    text = _text(path)
    rows = _json_rows(text, path.name) if _is_json(path) else _csv_rows(text, path.name)
    return checked(rows, path.name)


def _text(path: Path) -> str:
    data = path.read_bytes()
    try:
        return data.decode("utf-8-sig")  # spreadsheets add a byte order mark
    except UnicodeDecodeError as bad:
        line = data.count(b"\n", 0, bad.start) + 1
        problem = "this is not UTF-8 text; in the spreadsheet, save it again as 'CSV UTF-8 (comma delimited)'"
        raise InventoryError(path.name, [f"line {line}: {problem}"]) from None


@cache
def _load_once(path: Path, changed: int) -> Inventory:
    return load_inventory(path)


def team_inventory() -> Inventory:
    """The team's inventory, read again only when the file changes."""
    path = find_inventory()
    return _load_once(path, path.stat().st_mtime_ns)


def save_inventory(inventory: Inventory, path: Path) -> Path:
    """Write every row to a ``.csv`` or ``.json`` file. Loading it gives the same rows back."""
    rows = [item.model_dump(mode="json") for item in inventory]
    if _is_json(path):
        lines = ",\n".join("    " + json.dumps(_filled(row), ensure_ascii=False) for row in rows)
        text = f'{{\n  "version": 1,\n  "items": [\n{lines}\n  ]\n}}\n'
    else:
        out = io.StringIO()
        writer = csv.DictWriter(out, FIELDS, lineterminator="\n")
        writer.writeheader()
        for row in rows:
            writer.writerow({**_filled(row), "variants": ";".join(row["variants"])})
        text = out.getvalue()
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8", newline="")
    return path


def checked(rows: Iterable[tuple[str, Mapping[str, Any]]], where: str) -> Inventory:
    """Rows as an inventory. ``rows`` gives each row's place, such as ``"line 12"``, and its fields."""
    items, places, problems = [], [], []
    for place, row in rows:
        try:
            items.append(Item.model_validate(dict(row)))
            places.append(place)
        except ValidationError as bad:
            problems += [f"{place}: {_explain(e)}" for e in bad.errors()]
    if not problems:
        try:
            return Inventory(items)
        except InventoryError as repeated:
            # The model counts rows; the reader wants the line in the file.
            problems = [_with_places(p, places) for p in repeated.problems]
    raise InventoryError(where, problems)


def _is_json(path: Path) -> bool:
    if path.suffix.lower() not in {".csv", ".json"}:
        raise ValueError(f"{path.name}: use a .csv or .json file")
    return path.suffix.lower() == ".json"


def _filled(row: Mapping[str, Any]) -> dict[str, Any]:
    """The row without fields that only repeat their default."""
    default = {k: f.default for k, f in Item.model_fields.items() if k not in {"component_id", "state"}}
    return {k: v for k, v in row.items() if k not in default or v not in (None, "", [], default[k])}


def _csv_rows(text: str, name: str) -> list[tuple[str, dict[str, Any]]]:
    reader = csv.reader(io.StringIO(text, newline=""), strict=True)
    header = [h.strip().lower() for h in next(reader, [])]
    if len(header) == 1 and (other := re.search(r"[;\t|]", header[0])):
        mark = "tabs" if other[0] == "\t" else repr(other[0])
        raise InventoryError(name, [f"line 1: the columns are split by {mark}; save it again with commas"])
    problems = [f"line 1: unknown column {h!r}; use {', '.join(FIELDS)}" for h in header if h not in FIELDS]
    if "state" not in header:
        problems.append("line 1: there is no 'state' column")
    if len(set(header)) != len(header):
        problems.append("line 1: a column appears twice")
    if problems:
        raise InventoryError(name, problems)
    out: list[tuple[str, dict[str, Any]]] = []
    line = reader.line_num + 1
    try:
        for cells in reader:
            if any(c.strip() for c in cells):
                if any(c.strip() for c in cells[len(header) :]):
                    problems.append(
                        f"line {line}: more cells than columns; put quotes around text with commas"
                    )
                row: dict[str, Any] = {h: c for h, c in zip(header, cells, strict=False) if c.strip()}
                if "variants" in row:
                    row["variants"] = [v for v in row["variants"].split(";") if v.strip()]
                out.append((f"line {line}", row))
            line = reader.line_num + 1
    except csv.Error as bad:
        problems.append(f"line {line}: {bad}")
    if problems:
        raise InventoryError(name, problems)
    return out


def _json_rows(text: str, name: str) -> list[tuple[str, dict[str, Any]]]:
    try:
        data = json.loads(text)
    except json.JSONDecodeError as bad:
        raise InventoryError(name, [f"line {bad.lineno}: {bad.msg}"]) from None
    if not isinstance(data, dict) or data.get("version") != 1 or not isinstance(data.get("items"), list):
        raise InventoryError(name, ['line 1: expected {"version": 1, "items": [...]}'])
    out: list[tuple[str, dict[str, Any]]] = []
    for line, item in zip(_item_lines(text), data["items"], strict=True):
        if not isinstance(item, dict):
            raise InventoryError(name, [f"line {line}: each item must be an object, not {item!r}"])
        out.append((f"line {line}", item))
    return out


def _item_lines(text: str) -> list[int]:
    """The line on which each entry of the top-level "items" list starts."""
    decoder = json.JSONDecoder()
    at = text.index("{") + 1
    while True:  # step over the top-level keys until "items"
        at = _skip(text, at, ", \t\r\n")
        key, at = decoder.raw_decode(text, at)
        at = _skip(text, at, ": \t\r\n")
        if key == "items":
            break
        _, at = decoder.raw_decode(text, at)
    out = []
    at = _skip(text, at + 1, ", \t\r\n")
    while text[at] != "]":
        out.append(text.count("\n", 0, at) + 1)
        _, at = decoder.raw_decode(text, at)
        at = _skip(text, at, ", \t\r\n")
    return out


def _skip(text: str, at: int, characters: str) -> int:
    while text[at] in characters:
        at += 1
    return at


def _explain(error: Any) -> str:
    field = ".".join(str(part) for part in error["loc"])
    message = str(error["msg"]).removeprefix("Value error, ")
    given = "" if not field or error["type"] == "missing" else f" (got {error['input']!r})"
    return f"{field}: {message}{given}" if field else message


def _with_places(problem: str, places: list[str]) -> str:
    return re.sub(r"\brow (\d+)", lambda m: places[int(m[1]) - 1], problem)
