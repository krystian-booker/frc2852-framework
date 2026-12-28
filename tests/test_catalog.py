import re
from fractions import Fraction

import pytest

from frccad.catalog.editing import editing
from frccad.catalog.registry import DATA, CatalogError, catalog, read_file
from frccad.values import MissingDataError, Status

GOOD = """
components:
  - id: test.motor
    category: motor
    name: Test motor
    manufacturer: Test
    sources: {s1: {url: "https://example.com/a", kind: datasheet, retrieved: 2026-12-25}}
    values:
      mass: {value: 1.0, unit: lb, status: manufacturer_verified, source: s1}
      inertia: {status: unknown, note: not published}
    options: [{teeth: 24, width_mm: 9, part_number: A-1}, {teeth: 36, width_mm: 9, part_number: A-2}]
"""


def load(tmp_path, text):
    path = tmp_path / "t.yaml"
    path.write_text(text)
    return read_file(path)


def test_values_convert_and_keep_their_source(tmp_path) -> None:
    (c,) = load(tmp_path, GOOD)
    mass = c.value("mass")
    assert mass.value == pytest.approx(0.45359237)
    assert mass.source is not None
    assert (mass.source.url, mass.dimension) == ("https://example.com/a", "mass")
    assert c.value("inertia").status is Status.UNKNOWN
    with pytest.raises(MissingDataError, match=r"test\.motor: torque is unknown"):
        c.get("torque")
    assert c.option(teeth=36)["part_number"] == "A-2"
    with pytest.raises(CatalogError, match="2 options"):
        c.option(width_mm=9)


@pytest.mark.parametrize(
    ("old", "new", "message"),
    [
        ("source: s1}", "source: s9}", "not listed under 'sources'"),
        (", source: s1}", "}", "must name its source"),
        ("unit: lb", "unit: stone", "unknown unit"),
        ("status: unknown, note: not published", "value: 3, status: unknown", "exactly when"),
        ("status: unknown, note: not published", "value: 3, status: estimated", "explain its basis"),
        ("category: motor", "category: engine", "is not one of"),
        ("name: Test motor", "name: Test motor\n    colour: red", "colour"),
        ("id: test.motor", "id: Test Motor", "lower case"),
        (
            "    options:",
            "    interfaces: [{name: mount, kind: face}, {name: mount, kind: bolt_circle}]\n    options:",
            "mount is listed twice",
        ),
    ],
)
def test_bad_data_is_refused_with_a_clear_message(tmp_path, old, new, message) -> None:
    assert old in GOOD
    with pytest.raises(CatalogError, match=message):
        load(tmp_path, GOOD.replace(old, new))


def test_every_catalog_file_loads_and_numbers_convert() -> None:
    assert len(catalog()) > 300
    for c in catalog().values():
        for name, record in c.record.values.items():
            if isinstance(record.value, (int, float)) and not isinstance(record.value, bool):
                assert c.value(name).value is not None
            elif isinstance(record.value, (list, dict)):
                c.table(name)


def test_permitted_hardware_is_in_the_catalog() -> None:
    from frccad.team.profile import load_profile

    team = load_profile()
    wanted = [*team.motors.allowed, *team.controllers.allowed, team.drivetrain.module]
    assert [w for w in wanted if w not in catalog()] == []


# Typed in from Fastenal's chart of decimal equivalents. Only drills that the catalog names are here.
# https://crafter.fastenal.com/static-assets/pdfs/FMT_Decimal_Equivalents_Chart.pdf
DRILLS_IN = {
    "#43": 0.0890, "#36": 0.1065, "#32": 0.1160, "#30": 0.1285, "#29": 0.1360, "#27": 0.1440, "#25": 0.1495,
    "#23": 0.1540, "#21": 0.1590, "#20": 0.1610, "#18": 0.1695, "#16": 0.1770, "#15": 0.1800, "#11": 0.1910,
    "#10": 0.1935, "#9": 0.1960, "#7": 0.2010, "#5": 0.2055, "#3": 0.2130, "#2": 0.2210, "F": 0.2570,
    "H": 0.2660, "P": 0.3230, "Q": 0.3320, "W": 0.3860, "X": 0.3970,
}  # fmt: skip


def test_every_drill_has_the_size_that_its_number_or_letter_stands_for() -> None:
    seen = 0
    for c in catalog().values():
        for row in c.record.options:
            for key, name in row.items():
                named = key.startswith(("drill", "tap_drill", "clearance_")) and isinstance(name, str)
                if not named or not re.fullmatch(r"#\d+|[A-Z]|\d+/\d+", name):
                    continue
                right = float(Fraction(name)) if "/" in name else DRILLS_IN[name]
                size = next((row[k] for k in (f"{key}_in", "bore_in", "diameter_in") if k in row), None)
                if size is not None:  # makers print 11/32 = 0.34375 as 0.3437 or 0.3438
                    assert size == pytest.approx(right, abs=6e-5), (c.id, key, name)
                else:  # a rivet has a range of holes, and Marson's starts 0.0005 in above its #30 drill
                    assert row["hole_min_in"] - 0.0011 <= right <= row["hole_max_in"], (c.id, name)
                seen += 1
    assert seen > 100


# Typed in from the two tables of jobber drills on page tTTE-305 of AutomationDirect's catalog, the columns
# "Flute Length" and "Overall Length":
# https://cdn.automationdirect.com/static/specs/oldspec/jobberdrillbits_2026_11_04.pdf
JOBBER_DRILLS = {
    "5/64": ("1", "2"), "3/32": ("1 1/4", "2 1/4"), "7/64": ("1 1/2", "2 5/8"), "1/8": ("1 5/8", "2 3/4"),
    "9/64": ("1 3/4", "2 7/8"), "5/32": ("2", "3 1/8"), "11/64": ("2 1/8", "3 1/4"),
    "3/16": ("2 5/16", "3 1/2"), "13/64": ("2 7/16", "3 5/8"), "7/32": ("2 1/2", "3 3/4"),
    "1/4": ("2 3/4", "4"), "17/64": ("2 7/8", "4 1/8"), "9/32": ("2 15/16", "4 1/4"),
    "5/16": ("3 3/16", "4 1/2"), "11/32": ("3 7/16", "4 3/4"), "3/8": ("3 5/8", "5"),
    "25/64": ("3 3/4", "5 1/8"), "7/16": ("4 1/16", "5 1/2"), "1/2": ("4 1/2", "6"),
    "#7": ("2", "3 3/8"), "#21": ("1 5/8", "2 15/16"), "#25": ("1 5/8", "2 15/16"),
    "#29": ("1 9/16", "2 7/8"), "#36": ("1 1/4", "2 3/8"), "F": ("2 3/8", "4"),
}  # fmt: skip


def test_every_jobber_drill_is_as_long_as_its_maker_says() -> None:
    """The overall length decides whether a drill gets through a part with a guide on it."""
    rows = [r for c in catalog().values() for r in c.record.options if "flute_length_in" in r]
    assert len(rows) == len(JOBBER_DRILLS) == 25
    found = {r["drill"]: (r["flute_length_in"], r["overall_length_in"]) for r in rows}
    assert found == {
        name: tuple(float(sum(map(Fraction, size.split()))) for size in sizes)
        for name, sizes in JOBBER_DRILLS.items()
    }


def test_a_size_in_inches_and_in_millimetres_is_one_size() -> None:
    pairs = [
        (c.id, key, value * 25.4, row[f"{key[:-3]}_mm"])
        for c in catalog().values()
        for row in c.record.options
        for key, value in row.items()
        if key.endswith("_in") and isinstance(value, (int, float)) and f"{key[:-3]}_mm" in row
    ]
    assert len(pairs) > 20
    assert [p for p in pairs if abs(p[2] - p[3]) > 0.02] == []  # Spirol prints 0.157 in as 3.99 mm


def test_every_data_file_in_the_repository_parses() -> None:
    from pathlib import Path

    import yaml

    root = Path(__file__).resolve().parent.parent
    files = [p for d in ("docs", "seasons", "src/frccad", "team") for p in (root / d).rglob("*.yaml")]
    assert files
    for path in files:
        assert yaml.safe_load(path.read_text("utf-8")) is not None, path


def test_editing_a_catalog_file_changes_only_what_was_asked(tmp_path) -> None:
    for path in DATA.glob("*.yaml"):
        (tmp_path / path.name).write_bytes(path.read_bytes())
    with editing(tmp_path):
        pass
    for path in DATA.glob("*.yaml"):
        assert (tmp_path / path.name).read_bytes() == path.read_bytes(), path.name
    with editing(tmp_path) as parts:
        parts["rev.pdh"]["values"]["mass"]["value"] = 1.2
        parts.add({"id": "x.new", "category": "misc", "name": "New", "manufacturer": "X"}, like="rev.pdh")
    changed = [p.name for p in DATA.glob("*.yaml") if (tmp_path / p.name).read_bytes() != p.read_bytes()]
    assert changed == ["control-system.yaml"]
    with pytest.raises(CatalogError, match="was not changed"), editing(tmp_path) as parts:
        parts["rev.pdh"]["values"]["mass"]["status"] = "sure"
    assert "status: sure" not in (tmp_path / "control-system.yaml").read_text()
