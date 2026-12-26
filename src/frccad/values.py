"""Engineering values that remember where they came from.

A number without a source is a guess. Catalog values are therefore stored as :class:`Sourced`, which
carries a :class:`Status` and the source it was read from. A value nobody could find is stored as
unknown, and asking for it raises :class:`MissingDataError`. Validation turns that error into an
"unresolved" finding, so missing data can never pass a check silently.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import StrEnum


class Status(StrEnum):
    """How far a value can be trusted, strongest first."""

    MANUFACTURER_VERIFIED = "manufacturer_verified"
    MEASURED_FROM_CAD = "measured_from_cad"
    CALCULATED = "calculated"
    ESTIMATED = "estimated"
    PROVISIONAL = "provisional"
    UNKNOWN = "unknown"

    @property
    def rank(self) -> int:
        """0 is the most trustworthy."""
        return list(Status).index(self)

    @property
    def is_firm(self) -> bool:
        """True when the value comes from the manufacturer's own data, CAD, or a calculation on it."""
        return self.rank <= Status.CALCULATED.rank


class MissingDataError(LookupError):
    """A calculation needs a value that is not known. Never replace it with a silent default."""

    def __init__(self, what: str, owner: str = "") -> None:
        self.what = what
        self.owner = owner
        super().__init__(f"{owner + ': ' if owner else ''}{what} is unknown")


@dataclass(frozen=True, slots=True)
class Source:
    """A document or page that a value was read from."""

    url: str
    kind: str = "third_party"
    retrieved: str = ""
    note: str = ""


@dataclass(frozen=True, slots=True)
class Sourced:
    """A number in internal units, with its status and source."""

    value: float | None
    status: Status
    source: Source | None = None
    note: str = ""
    dimension: str = field(default="", compare=False)

    def __post_init__(self) -> None:
        if (self.value is None) != (self.status is Status.UNKNOWN):
            raise ValueError("a value must be None exactly when its status is 'unknown'")

    @classmethod
    def unknown(cls, note: str = "") -> Sourced:
        return cls(None, Status.UNKNOWN, note=note)

    @classmethod
    def calculated(cls, value: float, note: str) -> Sourced:
        return cls(value, Status.CALCULATED, note=note)

    @classmethod
    def estimated(cls, value: float, note: str) -> Sourced:
        """An estimate must say what it is based on."""
        if not note:
            raise ValueError("an estimate needs a note that states its basis")
        return cls(value, Status.ESTIMATED, note=note)

    @property
    def known(self) -> bool:
        return self.value is not None

    def require(self, what: str, owner: str = "") -> float:
        """The number, or :class:`MissingDataError` when it is unknown."""
        if self.value is None:
            raise MissingDataError(what, owner)
        return self.value


def weakest(*values: Sourced) -> Status:
    """The status of a result computed from several inputs: no better than its weakest input."""
    return max((v.status for v in values), key=lambda s: s.rank, default=Status.UNKNOWN)
