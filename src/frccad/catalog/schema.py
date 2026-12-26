"""The shape of a catalog file, checked when it is loaded.

Data files keep numbers in the unit the source used, so a reader can compare them with the datasheet.
They are converted to internal units here. A value with no source, or a number marked unknown, is
rejected, so mistakes in the data show up in the tests and not in a robot.
"""

from __future__ import annotations

import datetime as dt
import re
from typing import Any

from pydantic import BaseModel, ConfigDict, Field, field_validator, model_validator

from frccad.units import to_internal, unit_dimension
from frccad.values import Source, Sourced, Status

CATEGORIES = frozenset(
    [
        "motor",
        "motor_controller",
        "gearbox",
        "gear_stage",
        "swerve_module",
        "bearing",
        "shaft",
        "tube",
        "sheet",
        "gusset",
        "wheel",
        "flywheel",
        "roller",
        "pulley",
        "belt",
        "sprocket",
        "chain",
        "gear",
        "hub",
        "collar",
        "spacer",
        "fastener",
        "nut",
        "washer",
        "insert",
        "encoder",
        "sensor",
        "electrical",
        "battery",
        "spring",
        "rope",
        "pulley_block",
        "linear_motion",
        "tool",
        "material",
        "misc",
    ]
)
_ID = re.compile(r"^[a-z0-9]+(?:[.-][a-z0-9]+)+$")


class Strict(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True)


class SourceRecord(Strict):
    url: str
    kind: str = "third_party"
    retrieved: dt.date
    note: str = ""

    @field_validator("url")
    @classmethod
    def _looks_like_a_link(cls, url: str) -> str:
        if not url.startswith(("https://", "http://", "file:", "repo:")):
            raise ValueError(f"source url {url!r} is not a link")
        return url


class ValueRecord(Strict):
    """One value. Lists and tables keep the unit for every number in them, such as hole positions."""

    value: float | str | bool | list[Any] | dict[Any, Any] | None = None
    unit: str = ""
    status: Status
    source: str | None = None
    note: str = ""

    @model_validator(mode="after")
    def _consistent(self) -> ValueRecord:
        if (self.value is None) != (self.status is Status.UNKNOWN):
            raise ValueError("a value must be empty exactly when its status is 'unknown'")
        if self.status in {Status.CALCULATED, Status.ESTIMATED} and not (self.note or self.source):
            raise ValueError(f"a value marked {self.status} must explain its basis in 'note'")
        if self.status in {Status.MANUFACTURER_VERIFIED, Status.MEASURED_FROM_CAD} and not self.source:
            raise ValueError(f"a value marked {self.status} must name its source")
        unit_dimension(self.unit)
        return self


class InterfaceRecord(Strict):
    name: str
    kind: str
    values: dict[str, ValueRecord] = Field(default_factory=dict)
    count: int | None = None
    hole: str | None = None
    position: str | None = None
    cable_exit: str | None = None
    note: str = ""


class CadFile(Strict):
    """A manufacturer CAD file. The file itself is never stored in this repository."""

    name: str
    url: str
    format: str = "step"
    bytes: int | None = None
    sha256: str | None = Field(default=None, pattern="^[0-9a-f]{64}$")
    retrieved: dt.date | None = None
    note: str = ""


class PriceRecord(Strict):
    """``value`` is the lowest price when the page gives a range, and ``high`` the highest."""

    value: float
    high: float | None = None
    currency: str = Field(pattern="^[A-Z]{3}$")
    source: str | None = None
    retrieved: dt.date | None = None
    note: str = ""


class ComponentRecord(Strict):
    id: str
    category: str
    name: str
    manufacturer: str
    part_number: str | None = None
    product_url: str | None = None
    cad_url: str | None = None
    cad_files: list[CadFile] = Field(default_factory=list)
    datasheet_url: str | None = None
    revision: str | None = None
    sources: dict[str, SourceRecord] = Field(default_factory=dict)
    values: dict[str, ValueRecord] = Field(default_factory=dict)
    interfaces: list[InterfaceRecord] = Field(default_factory=list)
    options: list[dict[str, Any]] = Field(default_factory=list)
    options_complete: bool | None = None  # False when the vendor sells sizes that are not listed here
    prices: list[PriceRecord] = Field(default_factory=list)
    compatible_with: list[str] = Field(default_factory=list)
    unknown: list[str] = Field(default_factory=list)
    license: str | None = None
    notes: str = ""

    @model_validator(mode="after")
    def _references_resolve(self) -> ComponentRecord:
        if not _ID.match(self.id):
            raise ValueError(f"id {self.id!r} must look like 'vendor.part-name', in lower case")
        if self.category not in CATEGORIES:
            raise ValueError(f"category {self.category!r} is not one of {', '.join(sorted(CATEGORIES))}")
        names = [i.name for i in self.interfaces]
        if twice := sorted({n for n in names if names.count(n) > 1}):
            raise ValueError(f"interface {', '.join(twice)} is listed twice, so one of them would be ignored")
        records = dict(self.values)
        for interface in self.interfaces:
            records |= {f"{interface.name}.{k}": v for k, v in interface.values.items()}
        for name, record in records.items():
            if record.source is not None and record.source not in self.sources:
                raise ValueError(
                    f"{name} cites source {record.source!r}, which is not listed under 'sources'"
                )
        if both := set(self.unknown) & {k for k, v in self.values.items() if v.value is not None}:
            raise ValueError(f"{', '.join(sorted(both))} is given a value and also listed as unknown")
        return self

    def sourced(self, record: ValueRecord) -> Sourced:
        """A numeric record converted to internal units, with its source attached."""
        if record.value is None:
            return Sourced.unknown(record.note)
        if isinstance(record.value, (str, bool, list, dict)):
            raise TypeError(f"{self.id}: {record.value!r} is not a single number")
        cited = self.sources.get(record.source) if record.source else None
        source = Source(cited.url, cited.kind, cited.retrieved.isoformat(), cited.note) if cited else None
        number = to_internal(record.value, record.unit)
        return Sourced(number, record.status, source, record.note, unit_dimension(record.unit))


class CatalogFile(Strict):
    components: list[ComponentRecord]
