"""Comparing sizes that people write down, such as ``10-32 x 1 in``, and the ids of raw stock."""

from __future__ import annotations

import difflib
import re
from collections import Counter
from collections.abc import Mapping
from fractions import Fraction
from typing import Any

RAW_STOCK = "stock."  # ids for uncut bars and sheets, such as "stock.tube-1x2x0.125-6061-t6"
STOCK_FORMS = {"tube": 3, "hex": 1, "rounded-hex": 1, "round-bar": 1, "sheet": 1}  # sizes in each id
STOCK_EXAMPLE = "stock.tube-1x2x0.125-6061-t6 or stock.sheet-0.125-polycarbonate"

_NUMBER = r"(?:\d+-)?\d+/\d+|\d*\.?\d+"
_LENGTH = re.compile(rf"(.*?)\s*({_NUMBER})\s*(in|mm)")
_THREAD = re.compile(r"(?:\d+|\d+/\d+)-\d+|m\d+(?:\.\d+)?")
_STOCK = re.compile(r"stock\.([a-z-]+?)-([\d./x]+)-(.+)")
_MONTH = "(?:jan|feb|mar|apr|may|jun|jul|aug|sep|oct|nov|dec)"
_DATE = re.compile(rf"{_MONTH}-\d+|\d+-{_MONTH}|\d{{4}}-\d+-\d+|\d+[/-]\d+[/-]\d{{4}}")


def facts(size: str) -> Counter[str]:
    """The separate facts in a size, so that ``10-32 x 1/2 in`` equals ``10-32x0.5"``.

    Lengths are compared in mm. In ``0.75 x 0.625 in`` the unit belongs to both numbers.
    """
    text = " ".join(size.lower().replace("×", "x").split())
    text = re.sub(r'\s*(?:"|″|(?<![a-z])inch(?:es)?\b)', " in", text)
    out: Counter[str] = Counter()
    for group in text.split(","):
        unit = ""
        for piece in reversed(re.split(r"(?<=[\d\s])x(?=[\s\d.#])", group)):
            fact = piece.strip().removeprefix("#")
            if unit and re.fullmatch(_NUMBER, fact):
                fact = f"{fact} {unit}"
            if found := _LENGTH.fullmatch(fact):
                label, number, unit = found.groups()
                fact = f"{label} {_value(number) * (25.4 if unit == 'in' else 1.0):.2f} mm".strip()
            if fact:
                out[fact] += 1
    return out


def includes(size: str, written: str) -> bool:
    """Whether everything written is true of a size: ``10-32`` and ``L2`` fit ``10-32 x 1 in, ratio L2``."""
    known = facts(size)
    return all(any(fact in _without_label(k) for k in known) for fact in facts(written) - known)


def _value(number: str) -> float:
    whole, _, rest = number.rpartition("-")
    return float(Fraction(rest)) + (float(whole) if whole else 0.0)


def stock_key(component_id: str) -> str:
    """An id for comparing: ``stock.tube-2x1x.125-6061-t6`` is the bar ``stock.tube-1x2x0.125-6061-t6``."""
    text = component_id.strip().lower()
    found = _STOCK.fullmatch(text)
    if found is None:
        return text
    form, sizes, material = found.groups()
    try:
        numbers = [float(Fraction(n)) for n in sizes.split("x")]
    except (ValueError, ZeroDivisionError):
        return text
    if form == "tube":
        numbers[:2] = sorted(numbers[:2])
    return f"{RAW_STOCK}{form}-{'x'.join(f'{round(n, 4):g}' for n in numbers)}-{material}"


def stock_problem(component_id: str) -> str:
    """Why no part can match this raw-stock id, or an empty text when it looks right."""
    found = _STOCK.fullmatch(stock_key(component_id))
    if found is None:
        return f"give the form, the sizes in inches and the material, such as {STOCK_EXAMPLE}"
    form, sizes, material = found.groups()
    if form not in STOCK_FORMS:
        near = difflib.get_close_matches(form, STOCK_FORMS, n=1)
        hint = f"did you mean {near[0]}?" if near else "compare it with stock_id in the cut list"
        return f"{form!r} is not a stock form that frccad knows, so this row cannot be checked; {hint}"
    if len(sizes.split("x")) != STOCK_FORMS[form]:
        what = "width, height and wall" if form == "tube" else "one size"
        return f"a {form} needs {what} in inches, such as {STOCK_EXAMPLE}"
    if re.fullmatch(r"\d{4}", material):
        return f"add the temper to {material}, such as {material}-t6"
    return ""


def variant_problem(variant: str, record: Any, *, counted: bool) -> str:  # noqa: PLR0911 - one per problem
    """Why no part of this catalog record can match a variant, or an empty text when it looks right.

    ``counted`` asks for the length of a screw as well, because a count for every length says nothing.
    """
    wanted = facts(variant)
    if any(_DATE.fullmatch(fact) for fact in wanted):
        return (
            f"{variant!r} looks like a date; a spreadsheet does this to sizes such as 10-32, so format the "
            f"column as text and type the size again"
        )
    if not record.options:
        return f"the catalog lists one product here, so leave variants empty instead of {variant!r}"
    threads = [fact for fact in wanted if _THREAD.fullmatch(fact)]
    lengths = {fact for fact in wanted if re.fullmatch(r"[\d.]+ mm", fact)}
    if threads:
        rows = [row for row in record.options if _is_thread(row, threads[0])]
        if not rows and any(_threads(row) for row in record.options):
            sizes = ", ".join(dict.fromkeys(_threads(row)[0] for row in record.options if _threads(row)))
            return f"there is no size {threads[0]}; the sizes are {sizes}"
        listed = [text for row in rows for text in _stocked(row)]
        if listed and counted and not lengths:
            return f"say which length was counted, such as '{threads[0]} x {listed[0]}'"
        if listed and lengths and not lengths <= set(sum((facts(text) for text in listed), Counter())):
            return f"{threads[0]} is not listed in that length; the lengths are {', '.join(listed)}"
        return ""
    known = {fact for row in record.options for value in row.values() for fact in _said(value)}
    known |= {fact for name in ("durometers", "tread_widths") for fact in _said(record.values.get(name))}
    known |= {f"{row['teeth']} teeth" for row in record.options if row.get("teeth")}
    if any(fact in known or _without_label(fact) & known for fact in wanted):
        return ""
    some = next((str(row[k]) for row in record.options for k in ("name", "size", "key") if row.get(k)), "")
    return f"no size of this part is called {variant!r}" + (f"; one of them is {some!r}" if some else "")


def _threads(row: Mapping[str, Any]) -> list[str]:
    names = ("thread", "size", "thread_inch", "thread_metric")
    return [str(row[n]).lower() for n in names if row.get(n)]


def _is_thread(row: Mapping[str, Any], thread: str) -> bool:
    """Some tables give only the diameter: ``1/4`` for 1/4-20, or 10 for 10-32."""
    return bool({thread, thread.partition("-")[0]} & set(_threads(row)))


def _stocked(row: Mapping[str, Any]) -> list[str]:
    return [f"{v:g} {unit}" for unit in ("in", "mm") for v in row.get(f"stocked_lengths_{unit}") or ()]


def _said(value: Any) -> set[str]:
    """The facts in one catalog value, which may be text, a number with a unit, or a list of them."""
    if hasattr(value, "model_dump"):
        value = value.model_dump()
    if isinstance(value, Mapping):
        inner = value.get("value")
        unit = str(value.get("unit") or "")
        return {f for v in (inner if isinstance(inner, list) else [inner]) for f in facts(f"{v} {unit}")}
    return set(facts(value)) if isinstance(value, str) else set()


def _without_label(fact: str) -> set[str]:
    """``ratio l2`` and ``outside diameter 28.57 mm`` as the values alone."""
    words = fact.split()
    return {" ".join(words[i:]) for i in range(1, len(words))}
