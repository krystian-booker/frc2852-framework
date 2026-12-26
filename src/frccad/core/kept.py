"""Files that save work for the next time: finished shapes, meshes and converted CAD files.

Each file starts with a checksum of the rest. The geometry kernel can read a damaged file as a wrong shape, or
crash the whole program on it, so nothing is given to it that is not exactly what was written.
"""

from __future__ import annotations

import contextlib
import hashlib
import os
import tempfile
from pathlib import Path

_SUM = hashlib.sha256().digest_size


def cache_dir() -> Path:
    """``$FRCCAD_CACHE``, or ``.frccad-cache`` in the working directory. Anybody may delete it at any time."""
    return Path(os.environ.get("FRCCAD_CACHE", ".frccad-cache"))


def keep(path: Path, data: bytes) -> None:
    """Write beside the target and rename, so that nobody reads half a file.

    A disk that is full, or a file that another program holds, costs time later and nothing else.
    """
    with contextlib.suppress(OSError):
        path.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as handle:
            temporary = Path(handle.name)
            try:
                handle.write(hashlib.sha256(data).digest() + data)
                handle.close()
                temporary.replace(path)
            finally:
                temporary.unlink(missing_ok=True)


def kept(path: Path) -> bytes | None:
    """What :func:`keep` wrote there. None when it is not there, or when any part of it has changed."""
    try:
        found = path.read_bytes()
    except OSError:
        return None
    data = found[_SUM:]
    return data if hashlib.sha256(data).digest() == found[:_SUM] else None
