"""Every run of the tests has a cache of its own, which starts empty and is gone afterwards.

With the developer's cache a test could pass on a shape that the code no longer makes, and a test that changes
the catalog could leave a wrong shape there.
"""

import os
import shutil
import tempfile
import time
from collections.abc import Iterator

import pytest

from frccad.core import sources


def pytest_configure(config: pytest.Config) -> None:
    if hasattr(config, "workerinput"):
        return  # one of several processes: they share the cache of the first
    folder = tempfile.mkdtemp(prefix="frccad-tests-")
    os.environ["FRCCAD_CACHE"] = folder
    config.add_cleanup(lambda: shutil.rmtree(folder, ignore_errors=True))


@pytest.fixture
def saved_long_ago(monkeypatch: pytest.MonkeyPatch) -> Iterator[None]:
    """For tests of what is kept: as if this process had started after the last file was saved.

    Nothing is kept any more once a design has changed after it was loaded, and other tests do that.
    """
    monkeypatch.setattr(sources, "START", time.time_ns() + 3600 * 10**9)
    monkeypatch.setattr(sources, "_FIRST", {})
    monkeypatch.setattr(sources, "_HAD_OLD_BYTECODE", set())
    sources._version.cache_clear()
    yield
    sources._version.cache_clear()
