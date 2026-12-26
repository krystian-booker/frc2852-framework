import pytest

from frccad.catalog.editing import editing
from frccad.catalog.registry import DATA, CatalogError, read_file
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
    from frccad.catalog.registry import catalog

    assert len(catalog()) > 300
    for c in catalog().values():
        for name, record in c.record.values.items():
            if isinstance(record.value, (int, float)) and not isinstance(record.value, bool):
                assert c.value(name).value is not None
            elif isinstance(record.value, (list, dict)):
                c.table(name)


def test_permitted_hardware_is_in_the_catalog() -> None:
    from frccad.catalog.registry import catalog
    from frccad.team.profile import load_profile

    team = load_profile()
    wanted = [*team.motors.allowed, *team.controllers.allowed, team.drivetrain.module]
    assert [w for w in wanted if w not in catalog()] == []


def test_every_data_file_in_the_repository_parses() -> None:
    from pathlib import Path

    import yaml

    root = Path(__file__).resolve().parent.parent
    files = [p for d in ("docs", "seasons", "src/frccad", "team") for p in (root / d).rglob("*.yaml")]
    assert files
    for path in files:
        assert yaml.safe_load(path.read_text()) is not None, path


def test_editing_a_catalog_file_changes_only_what_was_asked(tmp_path) -> None:
    for path in DATA.glob("*.yaml"):
        (tmp_path / path.name).write_text(path.read_text())
    with editing(tmp_path):
        pass
    for path in DATA.glob("*.yaml"):
        assert (tmp_path / path.name).read_text() == path.read_text(), path.name
    with editing(tmp_path) as parts:
        parts["rev.pdh"]["values"]["mass"]["value"] = 1.2
        parts.add({"id": "x.new", "category": "misc", "name": "New", "manufacturer": "X"}, like="rev.pdh")
    changed = [p.name for p in DATA.glob("*.yaml") if (tmp_path / p.name).read_text() != p.read_text()]
    assert changed == ["control-system.yaml"]
    with pytest.raises(CatalogError, match="was not changed"), editing(tmp_path) as parts:
        parts["rev.pdh"]["values"]["mass"]["status"] = "sure"
    assert "status: sure" not in (tmp_path / "control-system.yaml").read_text()
