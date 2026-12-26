"""Engineering checks. See ``findings`` for the contract every check follows.

Any module in this package that uses ``@check`` is found by :func:`load_all`; there is no list to edit.
"""

from __future__ import annotations

import importlib
import pkgutil


def load_all() -> None:
    """Import every check module, which registers its checks."""
    for module in pkgutil.iter_modules(__path__):
        importlib.import_module(f"{__name__}.{module.name}")
