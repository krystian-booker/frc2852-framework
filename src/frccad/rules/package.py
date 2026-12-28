"""Loading a season package.

season = load_season(2026)
season.rule("R104").quote
season.limit("R104.perimeter_max").value   # mm
"""

from __future__ import annotations

from functools import lru_cache
from pathlib import Path
from typing import Any

import yaml
from pydantic import BaseModel, ValidationError

from frccad.rules.limits import Limit
from frccad.rules.registry import Bound, SeasonDataError, bind, lookup
from frccad.rules.schema import Amendments, FieldRecord, How, RuleRecord, SeasonInfo, Standing, Update
from frccad.values import Status

WRITE_IT = (
    "compare it with this year's manual, correct it in rules.yaml, and add its number to written_so_far in "
    "amendments.yaml"
)
RULE_FILES = ("rules.yaml", "planning.yaml")  # planning.yaml holds estimates only, and is deleted at Kickoff


class Season:
    """One season's rules, field and history of changes."""

    def __init__(
        self,
        info: SeasonInfo,
        rules: list[RuleRecord],
        field: FieldRecord,
        amendments: Amendments,
        origin: str = "",
    ) -> None:
        self.info = info
        self.field = field
        self.amendments = amendments
        self.origin = origin  # the folder or git revision it was read from
        self.rules: dict[str, RuleRecord] = {}
        for rule in rules:
            if rule.id in self.rules:
                raise SeasonDataError(f"{origin}: {rule.id} appears twice")
            self.rules[rule.id] = rule
        baseline = amendments.baseline
        if baseline is not None and baseline.written_so_far is not None:
            if unknown := [id for id in baseline.written_so_far if id not in self.rules]:
                raise SeasonDataError(
                    f"{origin}: written_so_far in amendments.yaml names {', '.join(unknown)}, which "
                    "rules.yaml does not have"
                )
            for id in self.rules.keys() - set(baseline.written_so_far):
                self.rules[id] = self.rules[id].model_copy(update={"standing": Standing.COPIED})
        self._validate()

    @property
    def year(self) -> int:
        return self.info.season

    @property
    def provisional(self) -> bool:
        return self.info.provisional

    @property
    def label(self) -> str:
        """``"2026 REBUILT, manual TU22"``, with PROVISIONAL when it is."""
        text = f"{self.year} {self.info.game}, manual {self.info.manual_revision}"
        return f"{text} (PROVISIONAL)" if self.provisional else text

    def rule(self, id: str) -> RuleRecord:
        if id not in self.rules:
            raise KeyError(f"the {self.year} package has no rule {id}; it has: {', '.join(self.rules)}")
        return self.rules[id]

    def limit(self, name: str) -> Limit:
        """A limit by its full name, such as ``"R104.perimeter_max"``."""
        return Limit(*lookup(name, None, self.rules))

    def checks(self, id: str) -> list[Bound]:
        return bind(self.rule(id), self.rules)

    @property
    def copied(self) -> list[str]:
        """The rules that are still last year's, because nobody has compared them with this manual."""
        return [id for id, r in self.rules.items() if r.standing is Standing.COPIED]

    def updates_for(self, id: str) -> list[Update]:
        """The Team Updates that changed a rule, oldest first."""
        return [u for u in self.amendments.updates if id in u.rules]

    def cite(self, rule: RuleRecord) -> str:
        """Where a rule was read: the document, its revision and the page."""
        doc = self.info.sources[rule.source]
        return f"{doc.title}{f', {rule.place}' if rule.place else ''} ({doc.where})"

    def _validate(self) -> None:
        where = self.origin or str(self.year)
        ids = set(self.info.sources)
        for rule in self.rules.values():
            if rule.source not in ids:
                raise SeasonDataError(
                    f"{where}: {rule.id} cites source {rule.source!r}, not listed in season.yaml"
                )
            if self.provisional and rule.standing is Standing.OFFICIAL:
                raise SeasonDataError(f"{where}: {rule.id} is marked official, but there is no manual yet")
            if not self.provisional and rule.standing not in {Standing.OFFICIAL, Standing.COPIED}:
                raise SeasonDataError(f"{where}: {rule.id} is only {rule.standing}, but the manual is out")
            if not self.provisional and not rule.place:
                raise SeasonDataError(f"{where}: {rule.id} gives no page, and no section either")
            bind(rule, self.rules)
        measures = [m for e in self.field.elements for m in e.values.values()]
        measures += [m for p in self.field.game_pieces for m in p.values.values()]
        measures += [*self.field.values.values(), *self.field.apriltags.values.values()]
        for measure in measures:
            if measure.status is not Status.UNKNOWN and measure.source not in ids:
                raise SeasonDataError(
                    f"{where}: field.yaml cites source {measure.source!r}, not in season.yaml"
                )
        for name in ("zone_bottom", "zone_top", "minor_protrusion"):
            self.limit(getattr(self.info.perimeter, name))
        dates = [u.date for u in self.amendments.updates]
        if dates != sorted(dates):
            raise SeasonDataError(f"{where}: amendments.yaml must list the updates oldest first")

    def __repr__(self) -> str:
        return f"Season({self.label})"


def seasons_dir(start: Path | None = None) -> Path:
    """The ``seasons`` folder here or in the nearest folder above, else the one beside this source tree."""
    here = (start or Path.cwd()).resolve()
    for folder in (here, *here.parents, Path(__file__).resolve().parents[3]):
        if any((folder / "seasons").glob("*/season.yaml")):
            return folder / "seasons"
    raise FileNotFoundError(f"no seasons/<year>/season.yaml in {here} or any folder above it")


def available_seasons() -> list[int]:
    return sorted(int(p.parent.name) for p in seasons_dir().glob("[0-9]*/season.yaml"))


def load_season(season: int | Path) -> Season:
    """A season by year, or from a folder. The files are read each time, and worked out again when edited."""
    folder = season if isinstance(season, Path) else seasons_dir() / str(season)
    if not (folder / "season.yaml").exists():
        known = ", ".join(map(str, available_seasons()))
        raise FileNotFoundError(f"no season package at {folder}; there are packages for: {known}")
    return _parsed(
        tuple((p.name, p.read_text(encoding="utf-8")) for p in sorted(folder.glob("*.yaml"))), str(folder)
    )


@lru_cache(maxsize=16)
def _parsed(files: tuple[tuple[str, str], ...], origin: str) -> Season:
    return parse_season(dict(files), origin)


def parse_season(files: dict[str, str], origin: str) -> Season:
    """A season from the text of its files. Git revisions are read this way."""
    from frccad.rules import evaluators  # registers every evaluator, so the data can be checked

    assert evaluators
    info = _read(SeasonInfo, files, "season.yaml", origin)
    rules: list[RuleRecord] = []
    for name in RULE_FILES:
        if name in files:
            for entry in _yaml(files, name, origin)["rules"]:
                rules.append(
                    _model(RuleRecord, entry, f"{origin}/{name}, {entry.get('id', 'a rule with no id')}")
                )
    field = _read(FieldRecord, files, "field.yaml", origin) if "field.yaml" in files else FieldRecord()
    if "amendments.yaml" in files:
        amendments = _read(Amendments, files, "amendments.yaml", origin)
    else:
        amendments = Amendments()
    return Season(info, rules, field, amendments, origin)


class _Loader(yaml.SafeLoader):
    """Reads only true and false as booleans. YAML 1.1 also takes yes, no and the ``on:`` of a review."""


_Loader.yaml_implicit_resolvers = {
    first: [(tag, pattern) for tag, pattern in found if first in "tTfF" or not tag.endswith(":bool")]
    for first, found in yaml.SafeLoader.yaml_implicit_resolvers.items()
}


def _yaml(files: dict[str, str], name: str, origin: str) -> Any:
    try:
        return yaml.load(files[name], _Loader)
    except KeyError:
        raise SeasonDataError(f"{origin} has no {name}") from None
    except yaml.YAMLError as problem:
        raise SeasonDataError(f"{origin}/{name} is not valid YAML: {problem}") from problem


def _read[M: BaseModel](kind: type[M], files: dict[str, str], name: str, origin: str) -> M:
    return _model(kind, _yaml(files, name, origin), f"{origin}/{name}")


def _model[M: BaseModel](kind: type[M], data: Any, where: str) -> M:
    try:
        return kind.model_validate(data)
    except ValidationError as problem:
        lines = [f"  {' > '.join(map(str, e['loc'])) or 'entry'}: {e['msg']}" for e in problem.errors()]
        raise SeasonDataError(f"{where}:\n" + "\n".join(lines)) from None


def manual_rules(season: Season) -> list[RuleRecord]:
    """Rules that only a person can judge."""
    return [r for r in season.rules.values() if r.how is How.MANUAL]
