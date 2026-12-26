"""Team Updates: what changed, which rules it touches, and whether a person has looked at each one.

    diff_seasons(load_season(2025), load_season(2026))     # rule by rule
    compare_manuals("TU21.pdf", "TU22.pdf")                # rules whose text changed in the manual
    check_manual(load_season(2026), "2026GameManual.pdf")  # is the package still right for this file?
    waiting_for_review(load_season(2026))                  # updates that nobody has approved

``docs/guides/season-updates.md`` gives the steps in order.
"""

from __future__ import annotations

import difflib
import hashlib
import re
import subprocess
from collections.abc import Iterator
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from frccad.rules.package import WRITE_IT, Season, parse_season
from frccad.rules.schema import RuleRecord, Standing, Update


@dataclass(frozen=True, slots=True)
class Change:
    """One difference between two packages. ``kind`` is added, removed, limit, text or handling."""

    where: str  # a rule id, or "season.yaml" and the like
    kind: str
    message: str


def diff_seasons(old: Season, new: Season) -> list[Change]:
    """Every rule that was added or removed, and every limit, list, text or check that changed."""
    out = []
    for name in ("manual_revision", "provisional"):
        a, b = getattr(old.info, name), getattr(new.info, name)
        if a != b:
            out.append(Change("season.yaml", "text", f"{name}: {a} -> {b}"))
    a, b = (s.info.sources.get("manual") for s in (old, new))
    if (a and a.sha256) != (b and b.sha256):
        out.append(Change("season.yaml", "text", "the manual file is a different one (sha256)"))
    if old.info.perimeter != new.info.perimeter:
        out.append(Change("season.yaml", "text", "the limits that define the robot perimeter are other ones"))
    for id, rule in new.rules.items():
        if id not in old.rules:
            limits = ", ".join(f"{n} {show_parameter(p)}" for n, p in rule.parameters.items())
            out.append(Change(id, "added", f"{rule.title}" + (f" ({limits})" if limits else "")))
    for id, rule in old.rules.items():
        if id not in new.rules:
            out.append(Change(id, "removed", rule.title))
        else:
            out += _rule_changes(rule, new.rules[id])
    if old.field != new.field:
        out.append(Change("field.yaml", "text", "field, game piece or AprilTag data differs"))
    return out


def _rule_changes(a: RuleRecord, b: RuleRecord) -> Iterator[Change]:
    for name in dict.fromkeys([*a.parameters, *b.parameters]):
        x, y = a.parameters.get(name), b.parameters.get(name)
        if x is None:
            yield Change(a.id, "limit", f"{name} is new: {show_parameter(y)}")
        elif y is None:
            yield Change(a.id, "limit", f"{name} is gone (was {show_parameter(x)})")
        elif x.items is not None and y.items is not None:
            gone, came = [i for i in x.items if i not in y.items], [i for i in y.items if i not in x.items]
            text = [f"added {', '.join(came)}"] * bool(came) + [f"removed {', '.join(gone)}"] * bool(gone)
            if text:
                yield Change(a.id, "limit", f"{name}: {'; '.join(text)}")
        elif show_parameter(x) != show_parameter(y):
            yield Change(a.id, "limit", f"{name}: {show_parameter(x)} -> {show_parameter(y)}")
    if _plain(a.quote) != _plain(b.quote):
        yield Change(a.id, "text", f'"{a.quote}" -> "{b.quote}"')
    for name in ("title", "standing", "how", "checks"):
        x, y = getattr(a, name), getattr(b, name)
        if x != y:
            yield Change(a.id, "handling", f"{name}: {x} -> {y}")


def show_parameter(p: Any) -> str:
    if p.no_limit:
        return "no limit"
    if p.unknown:
        return "unknown"
    if p.items is not None:
        return f"{len(p.items)} listed"
    if p.text is not None:
        return p.text
    sheet = f" ({p.checklist:g} at inspection)" if p.checklist is not None else ""
    number = ", ".join(f"{v:g}" for v in p.value) if isinstance(p.value, list) else f"{p.value:g}"
    return f"{number} {p.unit}{sheet}".strip()


def diff_text(old: Season, new: Season) -> str:
    """The differences as plain text, limits first."""
    changes = diff_seasons(old, new)
    lines = [f"{old.label} ({old.origin})", f"  -> {new.label} ({new.origin})"]
    for kind, title in {
        "limit": "Limits",
        "added": "Added rules",
        "removed": "Removed rules",
        "text": "Text",
        "handling": "Checking",
    }.items():
        group = [c for c in changes if c.kind == kind]
        if group:
            lines += ["", title, *(f"  {c.where}: {c.message}" for c in group)]
    return "\n".join([*lines, *([] if changes else ["", "No differences."])]) + "\n"


def season_at(year: int, revision: str, repository: Path) -> Season:
    """The package as it was at a git revision, such as ``"main"``. Reads git; changes nothing."""

    def git(*args: str) -> str:
        done = subprocess.run(
            ["git", "-C", str(repository), *args], capture_output=True, encoding="utf-8", check=False
        )
        if done.returncode:
            raise ValueError(f"cannot read seasons/{year} at {revision}: {done.stderr.strip()}")
        return done.stdout

    if revision.startswith("-"):
        raise ValueError(f"{revision!r} is not a git revision")
    names = git("ls-tree", "--name-only", revision, f"seasons/{year}/").split()
    files = {Path(n).name: git("show", f"{revision}:{n}") for n in names if n.endswith(".yaml")}
    if not files:
        raise ValueError(f"there is no seasons/{year} at {revision}")
    return parse_season(files, f"seasons/{year}@{revision}")


# Reviews --------------------------------------------------------------------------------------------


def waiting_for_review(season: Season) -> list[Update]:
    """Updates issued after the package's baseline that still have a rule nobody has approved.

    The baseline manual already contains the earlier updates, so those need no review of their own.
    """
    baseline = season.amendments.baseline
    return [
        u
        for u in season.amendments.updates
        if (baseline is None or u.date > baseline.manual_date) and set(u.rules) - set(u.reviews)
    ]


def review_problems(season: Season) -> list[str]:
    """Everything a person still has to review, as sentences. Empty when all is reviewed."""
    out = []
    baseline = season.amendments.baseline
    if baseline is None and not season.provisional:
        out.append("amendments.yaml has no baseline, so nobody can tell which updates the package contains")
    if left := season.copied:
        out.append(
            f"{len(left)} of the {len(season.rules)} rules are still last year's: {', '.join(left)}. For "
            f"each, {WRITE_IT}"
        )
    if baseline is not None and baseline.review is None:
        out.append(
            f"the package itself, written from {baseline.revision}, has not been compared with the manual"
        )
    for u in waiting_for_review(season):
        for id in u.rules:
            if id not in u.reviews:
                gone = "" if id in season.rules else " (not in the package: check whether it should be)"
                out.append(f"{u.id} of {u.date} changed {id}{gone}")
    return out


def package_problems(old: Season, new: Season) -> list[str]:
    """Edits between two revisions of one season's package that nobody would be asked to review."""
    if old.provisional:
        return []  # everything is new, and the whole package waits for baseline.review
    before, after = _entries(old), _entries(new)
    explained = {id for (_, id), review in after.items() if (_, id) not in before or before[_, id] != review}
    explained |= {*old.copied, *new.copied}
    explained |= {id for u in waiting_for_review(new) for id in set(u.rules) - set(u.reviews)}
    kinds = {"limit", "added", "removed", "text"}
    changed = dict.fromkeys(
        c.where for c in diff_seasons(old, new) if c.kind in kinds and c.where in {*old.rules, *new.rules}
    )
    was, now = old.amendments.baseline, new.amendments.baseline
    if was and now and now.review and now.review != was.review:
        explained |= set(changed)  # a person has just compared the whole package with the manual
    out = [
        f"{id} changed, but amendments.yaml has no new entry or new review for it"
        for id in changed
        if id not in explained
    ]
    out += [
        f"{update} no longer lists {id} in amendments.yaml; put it back"
        for update, id in before
        if (update, id) not in after
    ]
    if was and (now is None or now.manual_date != was.manual_date):
        out.append(
            f"the baseline moved from {was.revision} of {was.manual_date}, so earlier updates would need no "
            "review; put it back"
        )
    elif was:
        known = {u.id for u in old.amendments.updates}
        out += [
            f"{u.id} is dated {u.date}, not after the baseline of {was.manual_date}, so nobody would be "
            "asked to review it; correct the date"
            for u in new.amendments.updates
            if u.id not in known and u.date <= was.manual_date
        ]
    return out


def _entries(season: Season) -> dict[tuple[str, str], Any]:
    """Every rule that an update lists, with its review."""
    return {(u.id, id): u.reviews.get(id) for u in season.amendments.updates for id in u.rules}


# The manual file ------------------------------------------------------------------------------------

FOOTER = re.compile(r"(TU|V)(\d+)\s+\d+ of \d+\s*$")
RULE_START = re.compile(r"^ {0,3}([GRIEHT]\d{3})\s+\*?\s*(\S.*)$")
TEXT_RULE = re.compile(
    r"^ {0,3}(?:[-*] +)?\**([A-Z]\d{1,3})\b[.:]?\**[.:]?\s+(\S.*)$"
)  # "- **R1** At the start"
HEADING = re.compile(r"^(?:#+ *)?(\d+(?:\.\d+)*)\.?\s+[A-Z]")
TEXT_FILES = {".md", ".txt"}


@dataclass(frozen=True)
class ManualText:
    """A game manual as text, one entry per page. A text file has no pages, so it is one entry."""

    path: Path
    sha256: str
    pages: list[str]

    @property
    def is_text(self) -> bool:
        return self.path.suffix.lower() in TEXT_FILES

    @property
    def version(self) -> str:
        """The newest revision in the page footers. The file can change while this stays the same."""
        found = [(int(m[2]), m[1] + m[2]) for p in self.pages if (m := FOOTER.search(p.rstrip()))]
        return max(found)[1] if found else "unknown"

    def rules(self) -> dict[str, str]:
        """The full text of every numbered rule, with its blue boxes."""
        out: dict[str, list[str]] = {}
        current: list[str] | None = None
        for page in self.pages:
            for line in page.splitlines():
                if FOOTER.search(line.rstrip()):
                    continue
                if (m := (TEXT_RULE if self.is_text else RULE_START).match(line)) and m.group(1) not in out:
                    current = out.setdefault(m.group(1), [])
                if HEADING.match(line):  # a section heading ends a rule
                    current = None
                if current is not None:
                    current.append(line)
        return {id: " ".join(" ".join(lines).split()) for id, lines in out.items()}

    def sections(self) -> dict[str, str]:
        """The text under each numbered heading, without that of the headings below it."""
        out: dict[str, list[str]] = {}
        current: list[str] = []
        for line in "\n".join(self.pages).splitlines():
            if m := HEADING.match(line):
                current = out.setdefault(m.group(1), [])
            current.append(line)
        return {number: "\n".join(lines) for number, lines in out.items()}


def read_manual(path: str | Path) -> ManualText:
    """Read a manual: a PDF with ``pdftotext`` (part of poppler), or a text file (.md or .txt)."""
    path = Path(path)
    data = path.read_bytes()
    if path.suffix.lower() in TEXT_FILES:
        return ManualText(path, hashlib.sha256(data).hexdigest(), [data.decode("utf-8", errors="replace")])
    try:
        done = subprocess.run(
            ["pdftotext", "-layout", str(path.resolve()), "-"], capture_output=True, check=True
        )
    except FileNotFoundError:
        raise RuntimeError("pdftotext is not installed; on a Mac run: brew install poppler") from None
    except subprocess.CalledProcessError as problem:
        why = problem.stderr.decode(errors="replace").strip().partition("\n")[0]
        raise ValueError(
            f"{path} is not a readable PDF ({why}). A download that stopped half-way looks like this, so "
            "fetch it again. A manual can also be a text file, with a name that ends in .txt or .md"
        ) from None
    pages = done.stdout.decode("utf-8", errors="replace").split("\f")
    return ManualText(path, hashlib.sha256(data).hexdigest(), pages)


@dataclass(frozen=True)
class ManualCheck:
    """Whether a season package still matches a manual file."""

    same_file: bool
    version: str
    moved: dict[str, str] = field(default_factory=dict)  # quote found, but in another rule or on another page
    missing: dict[str, str] = field(default_factory=dict)  # quote not found: read this rule again
    unlisted: tuple[str, ...] = ()  # robot rules that neither the package nor its not_covered list mentions
    numbered: int = 0  # how many numbered rules the file has

    @property
    def ok(self) -> bool:
        return self.same_file and self.numbered > 0 and not (self.moved or self.missing or self.unlisted)

    def text(self) -> str:
        lines = [
            f"manual version in the footer: {self.version}",
            "this is the exact file the package was written from"
            if self.same_file
            else "this is NOT the file the package was written from (other sha256): treat it as an update",
        ]
        lines += [
            f"{id}: the quote is no longer in the manual; read the rule again: {q}"
            for id, q in self.missing.items()
        ]
        lines += [f"{id}: {message}" for id, message in self.moved.items()]
        lines += [
            f"{id}: the package does not mention this rule; add it, or list it in not_covered"
            for id in self.unlisted
        ]
        if not self.numbered:
            lines.append(
                "no line of this file starts with a rule number such as R101, so nothing can say which rules "
                "the package forgets: go through the manual by hand"
            )
        if not self.moved and not self.missing:
            lines.append("every quote is where the package says")
        return "\n".join(lines) + "\n"


def check_manual(season: Season, path: str | Path) -> ManualCheck:
    """Compare the package with a manual file: the same file, and every quote in its place?"""
    manual = read_manual(path)
    source = season.info.sources.get("manual")
    if source is None:
        raise ValueError(
            f"the {season.year} package has no source called 'manual'; add it to sources in season.yaml"
        )
    pages = [_plain(p) for p in manual.pages]
    sections = {number: _plain(text) for number, text in manual.sections().items()}
    texts = {id: _plain(text) for id, text in manual.rules().items()}
    moved, missing = {}, {}
    for rule in season.rules.values():
        if rule.source != "manual" or rule.standing not in {Standing.OFFICIAL, Standing.COPIED}:
            continue
        quote = _plain(rule.quote)
        holders = [id for id, text in texts.items() if quote in text]
        if holders and rule.id not in holders:
            moved[rule.id] = f"the quote is in {holders[0]} now; give this rule its new number and page"
            continue
        if not rule.page:
            found = [number for number, text in sections.items() if quote in text]
            if not found:
                missing[rule.id] = rule.quote
            elif not any(f"{number}.".startswith(f"{rule.section}.") for number in found):
                moved[rule.id] = (
                    f"the quote is in section {found[0]}, not {rule.section or 'named in the package'}"
                )
            continue
        first, _, last = rule.page.partition("-")
        cited = range(int(first) - 1, int(last or first))
        if any(quote in pages[i] for i in cited if i < len(pages)) or quote in "".join(
            pages[i] for i in cited if i < len(pages)
        ):
            continue
        elsewhere = [i + 1 for i, text in enumerate(pages) if quote in text]
        if elsewhere:
            moved[rule.id] = f"the quote is on page {elsewhere[0]}, not {rule.page}"
        else:
            missing[rule.id] = rule.quote
    known = {*season.rules, *season.info.not_covered}
    unlisted = tuple(id for id in texts if id.startswith("R") and id not in known)
    same = manual.sha256 == source.sha256
    return ManualCheck(same, manual.version, moved, missing, unlisted, len(texts))


def _plain(text: str) -> str:
    """Letters and digits only: line breaks, quotation marks and spacing differ between PDF readers."""
    return re.sub(r"[^a-z0-9]+", "", text.lower())


def compare_manuals(old: str | Path, new: str | Path) -> dict[str, str]:
    """Rules whose text differs between two manual files, with the changed words.

    A Team Update PDF marks deletions with strikethrough, which text extraction loses. Comparing the whole
    manual before and after is therefore the reliable way to find every change.
    """
    before, after = read_manual(old).rules(), read_manual(new).rules()
    out = {}
    for id in sorted({*before, *after}):
        if id not in before:
            out[id] = f"new rule: {after[id][:200]}"
        elif id not in after:
            out[id] = f"removed: {before[id][:200]}"
        elif _plain(before[id]) != _plain(after[id]):
            out[id] = _word_changes(before[id].split(), after[id].split())
    return out


def _word_changes(a: list[str], b: list[str]) -> str:
    parts = []
    for op, i1, i2, j1, j2 in difflib.SequenceMatcher(None, a, b, autojunk=False).get_opcodes():
        if op == "equal":
            continue
        lead = " ".join(a[max(0, i1 - 4) : i1])
        parts.append(f"...{lead} [-{' '.join(a[i1:i2])}-] [+{' '.join(b[j1:j2])}+]")
    return " ".join(parts)
