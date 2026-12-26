import pytest
import yaml
from pydantic import ValidationError

from frccad.core.features import Process
from frccad.team.profile import TeamProfile, find_profile, load_profile
from frccad.units import inch


def test_profile_matches_the_brief() -> None:
    p = load_profile()
    assert p.motors.allowed == ["rev.neo-vortex", "rev.neo-v1-1", "rev.neo-2-0", "rev.neo-550"]
    for process in ("cnc_mill", "cnc_router", "laser", "waterjet", "bend", "weld"):
        assert p.can(Process(process)).can == "no"
    for process in ("saw_straight", "drill", "lathe_turn", "tap", "print_3d"):
        assert p.can(Process(process)).can == "yes"
    assert p.fasteners.primary_thread == "10-32"


def test_stock_lookup_ignores_orientation() -> None:
    p = load_profile()
    assert p.tube_stock(inch(2), inch(1), inch(0.125)) is p.tube_stock(inch(1), inch(2), inch(0.125))
    assert p.tube_stock(inch(1), inch(3), inch(0.125)) is None


def test_unconfirmed_values_are_listed_as_assumptions() -> None:
    listed = "\n".join(load_profile().assumptions())
    for word in ("stock.tube", "stock.hex_shaft", "printer default", "accuracy.hand_layout"):
        assert word in listed


def test_profile_must_cover_every_process() -> None:
    raw = yaml.safe_load(find_profile().read_text())
    del raw["processes"]["weld"]
    with pytest.raises(ValidationError, match="weld"):
        TeamProfile.model_validate(raw)
