"""Fetching manufacturer CAD from the links in the catalog.

Only STEP files, only over http(s), and only from hosts the catalog names. Every file is checked against
the size and SHA-256 recorded in the catalog before it is used, and nothing is ever committed.

    from frccad.catalog.download import download, use_file

    download("limelight.systemcore")                       # into vendor_cad/, recorded in index.json
    use_file("rev.pdh", Path("~/Downloads/PDH.STEP"))      # when a site refuses automatic downloads
"""

from __future__ import annotations

import datetime as dt
import re
import tempfile
import urllib.error
import urllib.request
import zipfile
from collections.abc import Iterable, Iterator
from contextlib import contextmanager
from dataclasses import dataclass
from functools import cache
from pathlib import Path
from typing import IO, Any
from urllib.parse import parse_qs, urlsplit

from frccad.catalog.assets import (
    LICENCE_NOTE,
    AssetError,
    AssetState,
    LocalCad,
    asset_dir,
    check_assets,
    local_cad,
    record_asset,
    sha256_of,
)

MAX_BYTES = 400_000_000  # the largest file in the catalog is about 70 MB
TIMEOUT_S = 60
_CHUNK = 1 << 20
# Google Drive hands downloads over to this host. It is the only host used that the catalog does not name.
_HANDOVER = {"drive.google.com": "drive.usercontent.google.com"}


@dataclass(frozen=True, slots=True)
class CadSource:
    """One STEP link. ``bytes`` and ``sha256`` are None when nobody has recorded them yet."""

    component_id: str
    name: str
    url: str
    bytes: int | None = None
    sha256: str | None = None


def cad_sources(component_id: str) -> list[CadSource]:
    """The STEP links for a component, best recorded first. Drawings and other formats are left out."""
    from frccad.catalog.registry import component

    record = component(component_id).record
    out = [
        CadSource(component_id, f.name, f.url, f.bytes, f.sha256)
        for f in record.cad_files
        if re.match(r"(?i)\s*(step|stp)\b", f.format)
    ]
    # cad_files also lists drawings and files our kernel cannot read. A cad_url that repeats one is skipped.
    listed = {f.url for f in record.cad_files}
    if record.cad_url and record.cad_url not in listed:
        name = Path(urlsplit(record.cad_url).path).name or component_id
        out.append(CadSource(component_id, name, record.cad_url))
    return out


@cache
def allowed_hosts() -> frozenset[str]:
    """Every host the catalog's CAD links use, plus Google Drive's download host."""
    from frccad.catalog.registry import catalog

    urls = [u for c in catalog().values() for u in (c.record.cad_url, *(f.url for f in c.record.cad_files))]
    hosts = {(urlsplit(u).hostname or "").lower() for u in urls if u}
    return frozenset(hosts | {_HANDOVER[h] for h in hosts if h in _HANDOVER}) - {""}


def require_allowed(url: str) -> None:
    parts = urlsplit(url)
    if parts.scheme not in {"http", "https"}:
        raise AssetError(f"refused {url!r}: only http and https links are used")
    if parts.username or parts.password:
        raise AssetError(f"refused {url!r}: the link carries a user name or password")
    if (parts.hostname or "").lower() not in allowed_hosts():
        raise AssetError(
            f"refused {parts.hostname}: no catalog entry names that host. Download the file by hand and call "
            f"use_file(), or add the link to the catalog"
        )


def direct_link(url: str) -> str:
    """A Google Drive page or share link turned into the link that sends the file. Others pass through."""
    parts = urlsplit(url)
    if parts.hostname not in _HANDOVER:
        return url
    found = re.search(r"/d/([\w-]+)", parts.path)
    id = found[1] if found else parse_qs(parts.query).get("id", [""])[0]
    if not re.fullmatch(r"[\w-]{10,}", id):
        raise AssetError(f"no Google Drive file id in {url!r}; use a link to one file, not to a folder")
    # confirm=t answers the "file too large to scan for viruses" page.
    return f"https://{_HANDOVER[parts.hostname]}/download?id={id}&export=download&confirm=t"


class _CheckedRedirects(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        require_allowed(newurl)
        return super().redirect_request(req, fp, code, msg, headers, newurl)


def _open(url: str) -> Any:
    require_allowed(url)
    request = urllib.request.Request(url, headers={"User-Agent": "Mozilla/5.0 (compatible; CAD downloader)"})
    return urllib.request.build_opener(_CheckedRedirects()).open(request, timeout=TIMEOUT_S)


def download(
    component_id: str, *, file: str | None = None, replace: bool = False, accept_changed: bool = False
) -> LocalCad:
    """Fetch, check and record a component's STEP file. Does nothing when a good copy is already here.

    ``file`` picks one of several by name, or one file inside a zip. ``replace`` fetches again.
    ``accept_changed`` keeps a file that differs from the catalog, for looking at a new revision.
    """
    have = local_cad(component_id)
    if have is not None and not replace and _usable(component_id):
        return have
    source, inside = _choose(component_id, file)
    with _scratch() as folder:
        fetched = folder / "download"
        try:
            with _open(direct_link(source.url)) as response, fetched.open("wb") as out:
                _copy(response, out, source)
        except (urllib.error.URLError, TimeoutError, ConnectionError) as problem:
            raise AssetError(
                f"{component_id}: could not download {source.url} ({problem}). Open the link in a browser, "
                f'then call use_file("{component_id}", path)'
            ) from problem
        return _install(source, fetched, inside, accept_changed)


def use_file(
    component_id: str, path: Path, *, inside: str | None = None, accept_changed: bool = False
) -> LocalCad:
    """Record a STEP or zip file you downloaded yourself. It is checked in the same way, and copied."""
    path = Path(path).expanduser()
    if not path.is_file():
        raise AssetError(f"no file at {path}")
    if path.stat().st_size > MAX_BYTES:
        raise AssetError(f"{path} is larger than {MAX_BYTES / 1e6:.0f} MB, so it is not a usable part file")
    sources = cad_sources(component_id)
    size = path.stat().st_size
    match = next((s for s in sources if s.bytes == size), None)
    source = match or (sources[0] if sources else CadSource(component_id, path.name, path.name))
    return _install(source, path, inside, accept_changed)


def download_all(component_ids: Iterable[str] | None = None) -> tuple[list[str], dict[str, str]]:
    """Fetch every component listed, or every STEP link in the catalog. Returns (fetched, problems)."""
    from frccad.catalog.registry import catalog

    wanted = component_ids if component_ids is not None else [i for i in catalog() if cad_sources(i)]
    fetched: list[str] = []
    problems: dict[str, str] = {}
    for id in wanted:
        try:
            download(id)
            fetched.append(id)
        except AssetError as problem:
            problems[id] = str(problem)
    return fetched, problems


def _usable(component_id: str) -> bool:
    return check_assets([component_id])[0].state in {AssetState.OK, AssetState.UNVERIFIED}


def _choose(component_id: str, file: str | None) -> tuple[CadSource, str | None]:
    """The source to fetch, and the name to look for inside it when it is a zip."""
    sources = cad_sources(component_id)
    if not sources:
        raise AssetError(f"the catalog has no STEP link for {component_id}. Its simplified shape is used")
    named = [s for s in sources if s.name == file]
    if named:
        return named[0], None
    if file is None or len(sources) == 1:
        return sources[0], file
    raise AssetError(f"{component_id} has no file {file!r}; it has: {', '.join(s.name for s in sources)}")


@contextmanager
def _scratch() -> Iterator[Path]:
    asset_dir().mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=asset_dir(), prefix=".incoming-") as folder:
        yield Path(folder)


def _copy(source: Any, out: IO[bytes], expected: CadSource) -> None:
    limit = MAX_BYTES if expected.bytes is None else min(MAX_BYTES, expected.bytes * 2)
    total = 0
    while block := source.read(_CHUNK):
        total += len(block)
        if total > limit:
            raise AssetError(f"{expected.component_id}: stopped at {limit / 1e6:.0f} MB, far over what it is")
        out.write(block)


def _install(source: CadSource, fetched: Path, inside: str | None, accept_changed: bool) -> LocalCad:
    size, digest = fetched.stat().st_size, sha256_of(fetched)
    changed = (source.sha256 and digest != source.sha256) or (source.bytes and size != source.bytes)
    if _is_web_page(fetched):
        raise AssetError(
            f"{source.component_id}: {source.url} sent a web page, not a file. Open it in a browser, "
            f"download the file, then call use_file()"
        )
    if changed and not accept_changed:
        raise AssetError(
            f"{source.component_id}: this is not the file the catalog describes. It has {size} bytes and "
            f"SHA-256 {digest[:12]}..., the catalog says {source.bytes} and {(source.sha256 or '?')[:12]}... "
            f"The manufacturer may have issued a new revision: pass accept_changed=True to look at it, "
            f"measure it, then update the catalog"
        )
    folder = asset_dir()
    target = folder / source.component_id / f"{_plain_name(source.name)}.step"
    target.parent.mkdir(parents=True, exist_ok=True)
    with _scratch() as work:
        step = work / "part.step"
        if zipfile.is_zipfile(fetched):
            _unzip_one(fetched, inside, step)
        else:
            with fetched.open("rb") as src, step.open("wb") as out:
                while block := src.read(_CHUNK):
                    out.write(block)
        _require_step(step, source)
        final = sha256_of(step)
        step.replace(target)
    record_asset(
        source.component_id,
        {
            "file": target.relative_to(folder).as_posix(),
            "sha256": final,
            "bytes": target.stat().st_size,
            "url": source.url,
            "name": source.name,
            "download_sha256": digest,
            "download_bytes": size,
            "matches_catalog": None if source.sha256 is None else not changed,
            "retrieved": dt.date.today().isoformat(),
            "licence": LICENCE_NOTE,
        },
    )
    found = local_cad(source.component_id)
    assert found is not None
    return found


def _plain_name(name: str) -> str:
    """A file name with nothing in it that could reach another folder."""
    stem = re.sub(r"(?i)\.(step|stp|zip)$", "", name.strip())
    return re.sub(r"[^A-Za-z0-9_-]+", "-", stem).strip("-")[:80] or "part"


def _is_web_page(path: Path) -> bool:
    with path.open("rb") as handle:
        start = handle.read(512).lstrip().lower()
    return start.startswith((b"<!doctype html", b"<html"))


def _require_step(path: Path, source: CadSource) -> None:
    with path.open("rb") as handle:
        start = handle.read(4096)
        handle.seek(max(0, path.stat().st_size - 4096))
        end = handle.read()
    if b"ISO-10303-21" not in start:
        raise AssetError(f"{source.component_id}: {source.name} is not a STEP file")
    if b"END-ISO-10303-21" not in end:
        raise AssetError(f"{source.component_id}: {source.name} is cut short; download it again")


def _unzip_one(archive: Path, wanted: str | None, target: Path) -> None:
    """Copy one STEP file out of a zip. Names inside the zip never become paths on this computer."""
    with zipfile.ZipFile(archive) as z:
        items = [i for i in z.infolist() if i.filename.lower().endswith((".step", ".stp"))]
        for i in items:
            if i.filename.startswith(("/", "\\")) or ".." in Path(i.filename.replace("\\", "/")).parts:
                raise AssetError(f"refused the zip file: {i.filename!r} tries to reach outside its folder")
        names = {Path(i.filename).name: i for i in items if not Path(i.filename).name.startswith("._")}
        if wanted is not None and wanted not in names:
            raise AssetError(f"no {wanted!r} in the zip file; it has: {', '.join(names) or 'no STEP files'}")
        if wanted is None and len(names) != 1:
            listing = ", ".join(names) or "none"
            raise AssetError(f"the zip file has {len(names)} STEP files ({listing}); pick one with file=...")
        item = names[wanted] if wanted is not None else next(iter(names.values()))
        if item.file_size > MAX_BYTES:
            raise AssetError(f"{item.filename} would unpack to {item.file_size / 1e6:.0f} MB; refused")
        total = 0
        with z.open(item) as src, target.open("wb") as out:
            while block := src.read(_CHUNK):
                total += len(block)
                if total > MAX_BYTES:  # the size written in a zip can be false
                    raise AssetError(f"{item.filename} unpacks to more than it claims; refused")
                out.write(block)
