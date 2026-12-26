"""The shape of a season package, checked when it is loaded.

A package is a folder of plain YAML files, ``seasons/<year>/``. Numbers stay in the unit the manual used,
so a reader can compare them with the page. ``docs/guides/season-updates.md`` shows how to edit one.

A limit is always one of three things, and they are never confused:

* a number: ``{value: 110.0, unit: in}``
* no limit this season: ``{no_limit: true, unit: in}``
* not known: ``{unknown: true, unit: in}``. A check that needs it is unresolved, never passed.
"""

from __future__ import annotations

import datetime as dt
from enum import StrEnum
from typing import Any, Literal

from pydantic import BaseModel, ConfigDict, Field, model_validator

from frccad.core.frames import Frame
from frccad.units import to_internal, unit_dimension
from frccad.values import Status


class Strict(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True)


class Standing(StrEnum):
    """How official a rule is. Reports print this next to every result that is not ``official``."""

    OFFICIAL = "official"  # read in the released game manual
    ANNOUNCED = "announced"  # published by FIRST before the manual; may still change
    ESTIMATE = "estimate"  # our own planning value, NOT a rule


class How(StrEnum):
    AUTOMATIC = "automatic"  # the program decides
    PARTIAL = "partial"  # the program finds some violations; a person must check the rest
    MANUAL = "manual"  # only a person can decide


# Units with no conversion here. The number is kept as written.
KEPT_UNITS = frozenset({"USD", "cfm", "min", "W*h"})


def convert(value: float, unit: str) -> float:
    """``value`` in internal units, or as written for a unit that has no conversion."""
    return value if unit in KEPT_UNITS else to_internal(value, unit)


def _check_unit(unit: str) -> None:
    if unit not in KEPT_UNITS:
        unit_dimension(unit)


class SourceDoc(Strict):
    title: str
    url: str
    revision: str = ""
    last_modified: dt.date | None = None
    sha256: str | None = Field(default=None, pattern="^[0-9a-f]{64}$")
    retrieved: dt.date


class Parameter(Strict):
    """One limit or list. ``checklist`` is the limit on the inspection sheet, tolerance already applied."""

    value: float | list[float] | None = None
    unit: str = ""
    checklist: float | None = None
    items: list[str] | None = None  # part numbers or catalog ids
    text: str | None = None
    no_limit: bool = False
    unknown: bool = False
    note: str = ""

    @model_validator(mode="after")
    def _one_kind(self) -> Parameter:
        given = [self.value is not None, self.items is not None, self.text is not None]
        if sum([*given, self.no_limit, self.unknown]) != 1:
            raise ValueError("give exactly one of: value, items, text, no_limit, unknown")
        if self.checklist is not None and not isinstance(self.value, float):
            raise ValueError("a checklist value needs a single nominal value beside it")
        _check_unit(self.unit)
        return self


class RuleRecord(Strict):
    """One rule. ``checks`` names the evaluators that judge it, and which parameters each one gets."""

    id: str
    title: str
    topic: str
    evergreen: bool = False
    standing: Standing = Standing.OFFICIAL
    quote: str = ""
    source: str = "manual"  # a key of the season's ``sources``
    page: str = ""
    interpretation: str
    parameters: dict[str, Parameter] = Field(default_factory=dict)
    how: How
    checks: list[dict[str, Any]] = Field(default_factory=list)
    person: str = ""  # what a person must do; required unless ``how`` is automatic
    limitations: list[str] = Field(default_factory=list)
    qa: list[str] = Field(default_factory=list)  # Q&A numbers that explain the rule
    stands_in_for: str = ""  # the earlier rule an announcement or estimate relates to

    @model_validator(mode="before")
    @classmethod
    def _page_as_text(cls, data: Any) -> Any:
        if isinstance(data, dict) and isinstance(data.get("page"), int):
            return {**data, "page": str(data["page"])}
        return data

    @model_validator(mode="after")
    def _honest(self) -> RuleRecord:
        if self.how is How.MANUAL and self.checks:
            raise ValueError("a manual rule cannot list checks; use 'partial' when a program does some of it")
        if self.how is not How.MANUAL and not self.checks:
            raise ValueError("nothing checks this rule, so it must be 'manual'")
        if self.how is not How.AUTOMATIC and not self.person:
            raise ValueError("say in 'person' what a person must check")
        if self.standing is not Standing.ESTIMATE and not self.quote:
            raise ValueError("give the controlling phrase in 'quote'")
        if self.standing is Standing.ESTIMATE and not self.stands_in_for:
            raise ValueError("an estimate must say in 'stands_in_for' which earlier rules it is based on")
        if any("evaluator" not in c for c in self.checks):
            raise ValueError("every entry in 'checks' needs an 'evaluator'")
        return self


class Review(Strict):
    """A person's approval of one changed rule."""

    by: str = Field(min_length=2)
    on: dt.date
    note: str = ""


class Update(Strict):
    """One Team Update, and the rules it changed."""

    id: str
    date: dt.date
    rules: list[str]
    note: str = ""
    reviews: dict[str, Review] = Field(default_factory=dict)

    @model_validator(mode="after")
    def _reviews_match(self) -> Update:
        if extra := set(self.reviews) - set(self.rules):
            raise ValueError(
                f"{self.id} reviews {', '.join(sorted(extra))}, which it does not list as changed"
            )
        if early := [id for id, r in self.reviews.items() if r.on < self.date]:
            raise ValueError(f"the review of {', '.join(early)} is dated before {self.id} came out")
        return self


class Baseline(Strict):
    """The manual that the package was first written from. It already contains the updates up to its date."""

    revision: str
    manual_date: dt.date
    transcribed_by: str
    transcribed_on: dt.date
    review: Review | None = None  # filled in when a person has compared the package with the manual


class Amendments(Strict):
    baseline: Baseline | None = None
    updates: list[Update] = Field(default_factory=list)


class PerimeterDefinition(Strict):
    """Which parameters define the robot perimeter, written as ``RULE.parameter``."""

    zone_bottom: str
    zone_top: str
    minor_protrusion: str


class Measure(Strict):
    """A measured fact about the field or a game piece."""

    value: float | list[float] | None = None
    unit: str = ""
    tolerance: float | None = None
    status: Status = Status.MANUFACTURER_VERIFIED
    source: str = "manual"
    page: str = ""
    note: str = ""

    @model_validator(mode="before")
    @classmethod
    def _page_as_text(cls, data: Any) -> Any:
        if isinstance(data, dict) and isinstance(data.get("page"), int):
            return {**data, "page": str(data["page"])}
        return data

    @model_validator(mode="after")
    def _consistent(self) -> Measure:
        if (self.value is None) != (self.status is Status.UNKNOWN):
            raise ValueError("a value must be empty exactly when its status is 'unknown'")
        if self.status in {Status.CALCULATED, Status.ESTIMATED} and not self.note:
            raise ValueError(f"a value marked {self.status} must explain its basis in 'note'")
        _check_unit(self.unit)
        return self


Vec = tuple[float, float, float]


class SolidRecord(Strict):
    """One simple solid. ``box`` is X, Y, Z size; a ``prism`` is a polygon extruded along its axis.

    A prism along Z has (x, y) points. A prism along Y has (x, z) points. ``at`` is the centre.
    """

    box: Vec | None = None
    cylinder: tuple[float, float] | None = None  # diameter, length
    prism: list[tuple[float, float]] | None = None
    length: float | None = None  # of a prism
    along: Literal["X", "Y", "Z"] = "Z"
    at: Vec = (0, 0, 0)
    cut: bool = False  # removed from the solids before it
    note: str = ""

    @model_validator(mode="after")
    def _one_shape(self) -> SolidRecord:
        if sum(s is not None for s in (self.box, self.cylinder, self.prism)) != 1:
            raise ValueError("give exactly one of: box, cylinder, prism")
        if (self.prism is None) != (self.length is None):
            raise ValueError("a prism needs a length, and only a prism has one")
        if self.prism is not None and self.along == "X":
            raise ValueError("a prism runs along Y or Z")
        return self


class ElementRecord(Strict):
    """A field element. Origin: carpet level, middle of its footprint, X along the field's length."""

    id: str
    title: str
    values: dict[str, Measure]
    solids: list[SolidRecord] = Field(default_factory=list)
    solids_unit: str = "in"
    note: str = ""


class PieceRecord(Strict):
    id: str
    shape: Literal["sphere", "pipe"] | None = None
    part_numbers: list[str] = Field(default_factory=list)
    values: dict[str, Measure]
    material: str = ""
    color: str = ""
    note: str = ""


class CadRecord(Strict):
    """A field CAD file. It is never stored in this repository."""

    format: str
    url: str
    file: str = ""  # the name to save it under in vendor_cad/fields/
    sha256: str | None = Field(default=None, pattern="^[0-9a-f]{64}$")  # of that file, after unzipping
    # Which way the file's axes point in the field frame, such as {x: "-X", y: "+Z", z: "+Y"}.
    axes: dict[Literal["x", "y", "z"], str] | None = None
    note: str = ""


class TagLayout(Strict):
    url: str
    origin: Literal["field centre", "blue right corner"]


class TagRecord(Strict):
    family: str | None = None
    values: dict[str, Measure] = Field(default_factory=dict)
    layouts: list[TagLayout] = Field(default_factory=list)
    note: str = ""


class FieldRecord(Strict):
    values: dict[str, Measure] = Field(default_factory=dict)
    surface: str = ""
    elements: list[ElementRecord] = Field(default_factory=list)
    cad: list[CadRecord] = Field(default_factory=list)
    apriltags: TagRecord = Field(default_factory=TagRecord)
    possession: str = ""  # how many game pieces a robot may hold
    game_pieces: list[PieceRecord] = Field(default_factory=list)


class Announcement(Strict):
    """Something FIRST has said about the season that sets no limit a design can break."""

    quote: str
    meaning: str
    source: str


class SeasonInfo(Strict):
    """``season.yaml``: what the package is and where it came from."""

    season: int
    game: str
    provisional: bool = False
    warning: str = ""  # shown at the top of every report; required while provisional
    manual_revision: str
    sources: dict[str, SourceDoc]
    tolerance_note: str = ""
    perimeter: PerimeterDefinition
    announcements: list[Announcement] = Field(default_factory=list)
    # Rules of the manual with no entry here. While provisional: last year's rules that nothing replaces.
    not_covered: dict[str, str] = Field(default_factory=dict)
    ignored_sources: dict[str, str] = Field(default_factory=dict)  # unofficial pages, and why not to use them

    @model_validator(mode="after")
    def _provisional_says_so(self) -> SeasonInfo:
        if self.provisional and not self.warning:
            raise ValueError("a provisional season needs a 'warning' that every report will show")
        if not self.provisional and ("manual" not in self.sources or self.sources["manual"].sha256 is None):
            raise ValueError("a season that is not provisional needs a 'manual' source with its sha256")
        return self


def axes_frame(axes: dict[Literal["x", "y", "z"], str]) -> Frame:
    """The turn that takes a CAD file's own axes onto the field's."""
    return Frame.looking((0, 0, 0), axes["z"], axes["x"])
