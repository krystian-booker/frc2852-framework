"""Manufacturer CAD on this computer.

Vendor files are never stored in the repository. ``vendor_cad/index.json`` records what was downloaded,
and how each file's coordinates map onto the part's own. ``frccad.catalog.download`` fetches the files.

    from frccad.catalog.assets import check_assets, measure

    for asset in check_assets(["limelight.systemcore"]):
        print(asset.state, asset.message)   # ok, missing, lost, damaged, changed or unverified
    print(measure("limelight.systemcore").message)
"""

from __future__ import annotations

import hashlib
import json
import os
import tempfile
from collections.abc import Iterable, Sequence
from dataclasses import dataclass
from enum import StrEnum
from functools import cache
from io import BytesIO
from pathlib import Path
from typing import TYPE_CHECKING, Any, cast

from frccad.core import sources
from frccad.core.frames import Frame, Vec3
from frccad.core.kept import keep, kept

if TYPE_CHECKING:
    from build123d.topology import Compound, Solid

    Body = Solid | Compound

LICENCE_NOTE = (
    "These CAD files belong to their manufacturers. No permission to pass them on was found, so keep them on "
    "this computer: do not commit, publish or share them. Anyone else can run the same download."
)

FINEST_TOLERANCE = 1e-5  # mm


class AssetError(RuntimeError):
    """A CAD file could not be fetched, checked or used. The message says what to do next."""


@dataclass(frozen=True, slots=True)
class LocalCad:
    path: Path
    sha256: str
    to_part: Frame  # moves the vendor's coordinates onto the part's

    @property
    def fingerprint(self) -> str:
        """Changes with the file, and with how it lies on the part."""
        return hashlib.sha256(repr((self.sha256, self.to_part.rounded())).encode()).hexdigest()

    def body(self) -> Body:
        """The vendor's shape in the part's own coordinates. The STEP file is converted only once."""
        return cast("Body", _converted(self.path, self.sha256).moved(self.to_part.to_location()))

    def labelled_bodies(self) -> list[tuple[str, Body]]:
        """Every named piece in the file, in part coordinates. Slow: this reads the STEP file again."""
        from build123d import import_step

        def leaves(node: Any, above: Any) -> Iterable[tuple[str, Any]]:
            if not node.children:
                yield node.label, node.moved(above)  # a piece is stored relative to the group it is in
            for child in node.children:
                yield from leaves(child, above * node.location)

        return list(leaves(import_step(self.path), self.to_part.to_location()))


def asset_dir() -> Path:
    """``$FRCCAD_VENDOR_CAD``, or ``vendor_cad`` in the working directory."""
    return Path(os.environ.get("FRCCAD_VENDOR_CAD", "vendor_cad"))


# Where each file sits on its part ------------------------------------------------------------------------


_PLACEMENTS: dict[str, Frame] = {}


def place_cad(
    component_id: str,
    *,
    origin: Sequence[float] = (0, 0, 0),
    z: Sequence[float] | str = "+Z",
    x: Sequence[float] | str = "+X",
) -> None:
    """Say how a manufacturer's file lies on our part. Call it beside the part's class.

    ``origin`` is where the file's origin lands in part coordinates, and ``z`` and ``x`` are the
    directions its Z and X axes take there. Without a call the file is used as it comes.
    """
    _PLACEMENTS[component_id] = Frame.looking(origin, z, x)


def _placement(component_id: str, entry: dict[str, Any]) -> Frame:
    if component_id in _PLACEMENTS:
        return _PLACEMENTS[component_id]
    return Frame.looking(entry["origin"], entry["z"], entry["x"]) if "origin" in entry else Frame.identity()


# The index -----------------------------------------------------------------------------------------------


@cache
def _index(folder: Path) -> dict[str, dict]:
    path = folder / "index.json"
    return json.loads(path.read_text("utf-8")) if path.exists() else {}


def record_asset(component_id: str, entry: dict[str, Any]) -> None:
    """Add or replace one entry in ``index.json``, with the part's placement if it is known."""
    folder = asset_dir()
    _index.cache_clear()
    placed = _PLACEMENTS.get(component_id)
    if placed is not None:
        entry = {**entry, "origin": placed.origin, "z": placed.z_axis, "x": placed.x_axis}
    index = {**_index(folder), component_id: entry}
    text = json.dumps(dict(sorted(index.items())), indent=2) + "\n"
    _replace(folder / "index.json", text.encode())
    _index.cache_clear()


def _replace(path: Path, data: bytes) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as handle:
        handle.write(data)
    Path(handle.name).replace(path)


def _file_of(folder: Path, entry: dict[str, Any]) -> Path:
    path = (folder / entry["file"]).resolve()
    if not path.is_relative_to(folder.resolve()):
        raise AssetError(f"index.json points outside {folder}: {entry['file']!r}. Delete that entry")
    return path


def local_cad(component_id: str) -> LocalCad | None:
    """The downloaded CAD for a component, or None when it is not here."""
    folder = asset_dir()
    entry = _index(folder).get(component_id)
    if entry is None:
        return None
    path = _file_of(folder, entry)
    return LocalCad(path, entry["sha256"], _placement(component_id, entry)) if path.exists() else None


# Checking ------------------------------------------------------------------------------------------------


class AssetState(StrEnum):
    OK = "ok"  # here, undamaged, and the same file the catalog describes
    UNVERIFIED = "unverified"  # here and undamaged, but the catalog has no checksum to compare with
    CHANGED = "changed"  # here and undamaged, but not the file the catalog describes
    DAMAGED = "damaged"  # the bytes differ from what was downloaded
    LOST = "lost"  # in the index, but the file is gone
    MISSING = "missing"  # never downloaded


@dataclass(frozen=True, slots=True)
class Asset:
    component_id: str
    state: AssetState
    message: str


def sha256_of(path: Path) -> str:
    with path.open("rb") as handle:
        return hashlib.file_digest(handle, "sha256").hexdigest()


def check_assets(component_ids: Iterable[str] | None = None) -> list[Asset]:
    """The state of every CAD file the catalog offers, or of the components listed."""
    from frccad.catalog.download import cad_sources
    from frccad.catalog.registry import catalog

    folder = asset_dir()
    _index.cache_clear()
    index = _index(folder)
    wanted = list(component_ids) if component_ids is not None else sorted({*catalog(), *index})
    out = []
    for id in wanted:
        sources = cad_sources(id)
        if id in index or sources:
            out.append(_state(id, index.get(id), {s.sha256 for s in sources if s.sha256}, folder))
        elif component_ids is not None:
            out.append(Asset(id, AssetState.MISSING, f"{id}: the catalog has no STEP link for it"))
    return out


def _state(id: str, entry: dict[str, Any] | None, expected: set[str], folder: Path) -> Asset:
    fetch = f'run download("{id}")'
    if entry is None:
        return Asset(id, AssetState.MISSING, f"{id}: not downloaded; {fetch}")
    path = _file_of(folder, entry)
    if not path.exists():
        return Asset(id, AssetState.LOST, f"{id}: {path} is gone; {fetch}")
    if sha256_of(path) != entry["sha256"]:
        return Asset(id, AssetState.DAMAGED, f"{id}: {path} was altered; {fetch[:-1]}, replace=True)")
    original = entry.get("download_sha256", entry["sha256"])
    if not expected:
        note = f"add bytes: {entry.get('download_bytes')} and sha256: {original} to its cad_files"
        return Asset(id, AssetState.UNVERIFIED, f"{id}: the catalog has no checksum; {note}")
    if original not in expected:
        return Asset(
            id, AssetState.CHANGED, f"{id}: not the file the catalog describes; measure it, then update one"
        )
    return Asset(id, AssetState.OK, f"{id}: verified")


# Using ---------------------------------------------------------------------------------------------------


def _converted(path: Path, sha256: str) -> Any:
    """The shape in the vendor's coordinates, from a BREP copy named by the STEP file's checksum."""
    from build123d import Compound, import_brep, import_step

    ours = sources.read({Path(__file__).resolve(): "assets.py"})  # nothing else here decides the shape
    fast = asset_dir() / "brep" / f"{sha256[:24]}-{ours.name}.brep"
    if data := kept(fast):
        try:
            return import_brep(BytesIO(data))
        except Exception:  # whatever is wrong with the copy, it is made again
            pass
    try:
        shape = import_step(path)
    except Exception as problem:
        raise AssetError(f"{path} could not be read as STEP: {problem}") from problem
    if not shape.solids():
        raise AssetError(f"{path} holds no solid shapes")
    if sha256_of(path) != sha256:
        raise AssetError(f"{path} was altered after the download; download it again with replace=True")
    data = _brep(shape)
    copy = import_brep(BytesIO(data))
    if not copy.is_valid:
        # A piece can be sound in the STEP file and faulty in the saved copy, which is what everyone uses.
        copy = Compound(children=[s if s.is_valid else _mended(s) for s in copy.solids()])
        data = _brep(copy)
    if ours.holds():
        for old in fast.parent.glob(f"{sha256[:24]}*"):
            old.unlink(missing_ok=True)
        keep(fast, data)
    return copy


def _brep(shape: Any) -> bytes:
    from build123d import export_brep

    data = BytesIO()
    export_brep(shape, data)
    return data.getvalue()


def _mended(piece: Solid) -> Solid:
    """The same piece with its tolerances no finer than a saved copy can hold."""
    from nanocct.ShapeFix import ShapeFix_ShapeTolerance  # build123d's own geometry kernel

    fixed = piece.fix()
    ShapeFix_ShapeTolerance().LimitTolerance(fixed.wrapped, FINEST_TOLERANCE)
    return fixed


@dataclass(frozen=True, slots=True)
class Measured:
    """A vendor file's bounding box beside the catalog's length, width and height. All in mm."""

    component_id: str
    low: Vec3
    high: Vec3
    size: Vec3
    catalog_size: Vec3 | None  # largest first; None when the catalog does not give all three
    agrees: bool | None  # None when there is nothing to compare with
    message: str


def measure(component_id: str, tolerance: float = 1.0) -> Measured:
    """Compare a downloaded file's bounding box with the catalog. Sides are matched largest to largest."""
    from frccad.catalog.registry import component

    vendor = local_cad(component_id)
    if vendor is None:
        raise AssetError(f'{component_id} is not downloaded; run download("{component_id}") first')
    box = vendor.body().bounding_box()
    low, high = (box.min.X, box.min.Y, box.min.Z), (box.max.X, box.max.Y, box.max.Z)
    size = (high[0] - low[0], high[1] - low[1], high[2] - low[2])
    known = [component(component_id).value(name).value for name in ("length", "width", "height")]
    if any(v is None for v in known):
        note = f"{component_id}: the catalog has no length, width and height to compare with"
        return Measured(component_id, low, high, size, None, None, note)
    a, b, c = sorted((v for v in known if v is not None), reverse=True)
    gaps = [found - listed for found, listed in zip(sorted(size, reverse=True), (a, b, c), strict=True)]
    agrees = all(abs(g) <= tolerance for g in gaps)
    shown = " x ".join(f"{s:.1f}" for s in sorted(size, reverse=True))
    note = f"{component_id}: CAD box {shown} mm, catalog {a:.1f} x {b:.1f} x {c:.1f} mm"
    if not agrees:
        note += "; differs by " + ", ".join(f"{g:+.1f}" for g in gaps)
        note += " mm. Look for wires or plugs in the file, or a wrong catalog value"
    return Measured(component_id, low, high, size, (a, b, c), agrees, note)
