"""Manufacturer CAD on this computer.

Vendor files are never stored in the repository. ``vendor_cad/index.json`` records what was downloaded,
and how each file's coordinates map onto the part's own.
"""

from __future__ import annotations

import json
import os
from dataclasses import dataclass
from functools import cache
from pathlib import Path

from frccad.core.frames import Frame


@dataclass(frozen=True, slots=True)
class LocalCad:
    path: Path
    sha256: str
    to_part: Frame  # moves the vendor's coordinates onto the part's


def asset_dir() -> Path:
    """``$FRCCAD_VENDOR_CAD``, or ``vendor_cad`` in the working directory."""
    return Path(os.environ.get("FRCCAD_VENDOR_CAD", "vendor_cad"))


@cache
def _index(folder: Path) -> dict[str, dict]:
    path = folder / "index.json"
    return json.loads(path.read_text()) if path.exists() else {}


def local_cad(component_id: str) -> LocalCad | None:
    """The downloaded CAD for a component, or None when it is not here."""
    folder = asset_dir()
    entry = _index(folder).get(component_id)
    if entry is None or not (folder / entry["file"]).exists():
        return None
    to_part = (
        Frame.looking(entry["origin"], entry["z"], entry["x"]) if "origin" in entry else Frame.identity()
    )
    return LocalCad(folder / entry["file"], entry["sha256"], to_part)
