"""Documents that are written from the code, so that they cannot go out of date.

``frc-cad docs`` writes the API reference, the list of what the checks cover and the list of what the catalog
holds. A test fails when one of them no longer matches the code.
"""

from __future__ import annotations

import ast
from collections import Counter
from collections.abc import Callable, Iterator
from pathlib import Path

SOURCE = Path(__file__).parent
NOTE = "<!-- Written by `uv run frc-cad docs`. Do not edit; change the code or the catalog. -->"

# What a designer calls, in the order it is needed. Modules left out are internal.
API = {
    "Building": [
        "core.assembly", "core.frames", "core.interfaces", "core.part", "core.features", "design", "units",
    ],
    "Generators": ["generators.*"],
    "Choosing parts": ["select.*", "catalog.registry", "catalog.materials", "inventory.*"],
    "Parts": ["parts.*"],
    "Calculations": ["calc.*"],
    "Simulation": ["sim.*"],
    "Rules and contracts": ["rules.robot", "rules.field", "rules.engine", "rules.limits", "core.contracts"],
    "Checking": ["checks.suite", "checks.context", "checks.findings", "checks.interference", "core.geometry"],
    "Files for the shop": ["export.*", "fab.*"],
}  # fmt: skip


def documents() -> dict[str, Callable[[], str]]:
    """Each generated file, by its path in the repository, and the function that writes its text."""
    return {
        "docs/api.md": api_reference,
        "VALIDATION_COVERAGE.md": validation_coverage,
        "COMPONENT_COVERAGE.md": component_coverage,
    }


# API ----------------------------------------------------------------------------------------------------


def api_reference() -> str:
    """Every public function and class with a docstring: its parameters and the first sentence."""
    lines = [
        "# API reference", "", NOTE, "",
        "One line for each function and class. This page is long, so search it. `*` means that what follows "
        "is given by name, and `=` that it may be left out. The docstring has the units, the sources of "
        "the formulas, and examples.", "",
    ]  # fmt: skip
    for title, patterns in API.items():
        lines += [f"## {title}", ""]
        for module in _modules(patterns):
            path = SOURCE / f"{module.replace('.', '/')}.py"
            tree = ast.parse(path.read_text("utf-8"))
            entries = list(_entries(tree))
            if entries:
                about = _first_sentence(ast.get_docstring(tree))
                lines += [f"### `frccad.{module}`", "", about, "", *entries, ""]
    return "\n".join(lines).rstrip() + "\n"


def _modules(patterns: list[str]) -> Iterator[str]:
    for pattern in patterns:
        if not pattern.endswith(".*"):
            yield pattern
            continue
        folder = SOURCE / pattern[:-2]
        for path in sorted(folder.glob("*.py")):
            if not path.name.startswith("_"):
                yield f"{pattern[:-2]}.{path.stem}"


def _entries(tree: ast.Module) -> Iterator[str]:
    for node in tree.body:
        if not isinstance(node, ast.FunctionDef | ast.ClassDef) or node.name.startswith("_"):
            continue
        if not (doc := ast.get_docstring(node)):
            continue
        yield f"- `{node.name}{_parameters(node)}`: {_first_sentence(doc)}"
        if isinstance(node, ast.ClassDef):
            for method in node.body:
                if (
                    isinstance(method, ast.FunctionDef)
                    and not method.name.startswith("_")
                    and (doc := ast.get_docstring(method))
                ):
                    is_property = any(ast.unparse(d).endswith("property") for d in method.decorator_list)
                    shown = "" if is_property else _parameters(method)
                    yield f"  - `.{method.name}{shown}`: {_first_sentence(doc)}"


def _parameters(node: ast.FunctionDef | ast.ClassDef) -> str:
    if isinstance(node, ast.ClassDef):
        if not any("dataclass" in ast.unparse(d) for d in node.decorator_list):
            return ""
        fields = [
            f"{n.target.id}{'=' if n.value else ''}"
            for n in node.body
            if isinstance(n, ast.AnnAssign)
            and isinstance(n.target, ast.Name)
            and not n.target.id.startswith("_")
            and "ClassVar" not in ast.unparse(n.annotation)
            and "init=False" not in (ast.unparse(n.value) if n.value else "")
        ]
        return f"({', '.join(fields)})"
    a = node.args
    positional = [*a.posonlyargs, *a.args]
    needed = len(positional) - len(a.defaults)
    names = [
        f"{p.arg}{'=' if i >= needed else ''}"
        for i, p in enumerate(positional)
        if p.arg not in ("self", "cls")
    ]
    if a.vararg:
        names.append(f"*{a.vararg.arg}")
    elif a.kwonlyargs:
        names.append("*")
    names += [f"{p.arg}{'=' if d else ''}" for p, d in zip(a.kwonlyargs, a.kw_defaults, strict=True)]
    if a.kwarg:
        names.append(f"**{a.kwarg.arg}")
    return f"({', '.join(names)})"


def _first_sentence(doc: str | None) -> str:
    paragraph = " ".join((doc or "").split("\n\n")[0].split()).replace("``", "`")
    paragraph = paragraph.removesuffix("::")
    head, stop, _ = paragraph.partition(". ")
    return head + "." if stop else paragraph


# Checks -------------------------------------------------------------------------------------------------


def validation_coverage() -> str:
    """Every check with how it works, what it takes for granted and what it cannot see."""
    from frccad.checks import load_all
    from frccad.checks.findings import REGISTRY
    from frccad.fab import validate  # registers the checks of drill guides
    from frccad.rules import available_seasons, load_season

    assert validate
    load_all()
    rules = [r for year in available_seasons() for r in load_season(year).rules.values()]
    by_hand = {f"rules.{r.topic}" for r in rules} - {f"rules.{r.topic}" for r in rules if r.checks}
    checks = sorted(REGISTRY.values(), key=lambda c: c.id)
    methods = Counter(c.method.value for c in checks)
    lines = [
        "# Validation coverage", "", NOTE, "",
        f"{len(checks)} checks: {', '.join(f'{n} {m}' for m, n in methods.most_common())}. "
        "`docs/guides/validation.md` explains how to read a report, and lists what no check covers.", "",
        "- **exact**: compares numbers or exact shapes.",
        "- **mesh**: measures finely faceted shapes, good to about 0.05 mm.",
        "- **calculation**: a published formula with stated inputs.",
        "- **heuristic**: a rule of thumb. It can be wrong in both directions.", "",
    ]  # fmt: skip
    category = ""
    for c in checks:
        if c.category != category:
            category = c.category
            lines += [f"## {category}", ""]
        lines += [f"### `{c.id}`", "", f"{c.title}. *{c.method.value.capitalize()}.*", ""]
        lines += [f"- Takes for granted: {text}" for text in c.assumptions]
        lines += [f"- Does not see: {text}" for text in c.limitations]
        if c.id in by_hand:
            lines.append(
                "- **It judges nothing today.** Every rule of this topic is for a person: see `rules.person`."
            )
        lines.append("")
    return "\n".join(lines).rstrip() + "\n"


# Catalog ------------------------------------------------------------------------------------------------


def component_coverage() -> str:
    """What the catalog holds in each category, how sure its numbers are, and what is still missing."""
    from frccad.catalog.registry import catalog
    from frccad.values import Status

    parts = catalog()
    by_category: dict[str, list[str]] = {}
    for key in sorted(parts):
        by_category.setdefault(parts[key].category, []).append(key)
    sizes = sum(max(1, len(parts[key].record.options)) for key in parts)
    order = [s.value for s in Status]
    statuses = " | ".join(order).replace("_", " ")
    lines = [
        "# Component coverage", "", NOTE, "",
        f"{len(parts)} components in {len(by_category)} categories, with {sizes} sizes and versions. "
        "`uv run frc-cad components show <id>` prints every number of one, with its source.", "",
        "The status is that of the least certain number that the whole entry shares. *Unknown* means that "
        "the entry has no such number: its sizes are in the table of versions, each with a status. A check "
        "that needs a missing number says that it is not known.", "",
        f"| Category | Components | Sizes | {statuses} | CAD | Price |",
        "|---|---|---|" + "---|" * (len(order) + 2),
    ]  # fmt: skip
    for category, keys in sorted(by_category.items()):
        found = Counter(parts[key].weakest_status().value for key in keys)
        rows = sum(max(1, len(parts[key].record.options)) for key in keys)
        cad = sum(bool(parts[key].record.cad_files or parts[key].record.cad_url) for key in keys)
        priced = sum(bool(parts[key].record.prices) for key in keys)
        counts = " | ".join(str(found[s] or "") for s in order)
        lines.append(f"| {category.replace('_', ' ')} | {len(keys)} | {rows} | {counts} | {cad} | {priced} |")
    lines += ["", "## What is not known", ""]
    lines += ["Numbers that a maker does not publish, or that nobody has found yet.", ""]
    for category, keys in sorted(by_category.items()):
        missing = [(key, parts[key].record.unknown) for key in keys if parts[key].record.unknown]
        if missing:
            lines += [f"### {category.replace('_', ' ').capitalize()}", ""]
            lines += [f"- `{key}`: {', '.join(names).replace('_', ' ')}" for key, names in missing]
            lines.append("")
    return "\n".join(lines).rstrip() + "\n"
