"""Springs, rope, drums and tipping against docs/research/09 section 5 and hand sums."""

import math

import pytest

from frccad.calc.rope import Drum, Pulley, Rope, Tackle, line_pull_n, line_speed_m_s, route
from frccad.calc.springs import (
    CompressionSpring,
    ConstantForceSpring,
    ExtensionSpring,
    GasSpring,
    coil_rate,
    coil_stress_mpa,
)
from frccad.calc.stability import Stance, centre_of_mass, max_centre_height, tipping
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.parts.stock import HexShaft, Plate
from frccad.parts.wheels import Wheel
from frccad.units import inch, lbf, psi
from frccad.values import MissingDataError, Sourced, Status


def test_coil_rate_and_stress_match_the_worked_example():
    k = coil_rate(
        wire_diameter=inch(0.0625), mean_diameter=inch(0.5), active_coils=20, shear_modulus_mpa=psi(11.5e6)
    ).require("rate")
    assert k * inch(1) / lbf(1) == pytest.approx(8.774, rel=1e-3)
    tau = coil_stress_mpa(force_n=lbf(17.55), wire_diameter=inch(0.0625), mean_diameter=inch(0.5))
    assert tau / psi(1) == pytest.approx(108_354, rel=1e-3)


def test_compression_spring_limits():
    s = CompressionSpring(rate=2, free_length=60, solid_length=25, max_load_n=50)
    assert s.force_at(50) == -20
    assert s.energy_j(50) == pytest.approx(0.1)
    with pytest.raises(ValueError, match="bind"):
        s.force_at(24)
    said = " ".join(s.problems(shortest=27, longest=65, bind_clearance=3))
    assert "coils bind" in said
    assert "loose" in said
    assert "past its limit" in said
    assert not s.problems(shortest=40, longest=55, bind_clearance=3)


def test_extension_spring_preload_and_unknown_limit():
    s = ExtensionSpring(rate=1.5, free_length=100, initial_tension_n=8)
    assert s.force_at(99) == 0
    assert s.force_at(120) == pytest.approx(38)
    assert s.length_for(38) == pytest.approx(120)
    # Area under the force line: 8 x 20 + 1.5 x 20^2 / 2 = 460 N-mm.
    assert s.energy_j(120) == pytest.approx(0.46)
    assert "not known" in s.problems(longest=120)[0]


def test_constant_force_and_gas_springs():
    spring = ConstantForceSpring(Sourced.calculated(26, "test"), Sourced.calculated(700, "test"))
    assert spring.energy_j(500).require("energy") == pytest.approx(13)
    assert spring.problems(longest=701)
    assert not spring.problems(longest=699)
    strut = GasSpring(extended_length=300, stroke=100, force_extended_n=100, force_compressed_n=140)
    assert strut.force_at(300) == -100
    assert strut.force_at(250) == pytest.approx(-120)
    assert strut.energy_j(200) == pytest.approx(12)
    with pytest.raises(ValueError, match="outside"):
        strut.force_at(190)


@pytest.mark.parametrize(
    ("spring", "inside", "outside"),
    [
        (ExtensionSpring(rate=1.5, free_length=100, initial_tension_n=8, max_length=230), 230, 231),
        (ConstantForceSpring(Sourced.calculated(26, "test"), Sourced.calculated(700, "test")), 700, 701),
        (CompressionSpring(rate=2, free_length=60, solid_length=25, max_load_n=50), 35, 34),  # 52 N
        (CompressionSpring(rate=2, free_length=60, solid_length=25), 25, 24),
        (GasSpring(extended_length=300, stroke=100, force_extended_n=100, force_compressed_n=140), 200, 199),
    ],
)
def test_no_spring_gives_a_force_or_an_energy_past_its_limit(spring, inside, outside):
    assert spring.force_at(inside) != 0
    spring.energy_j(inside)
    for ask in (spring.force_at, spring.energy_j):
        with pytest.raises(ValueError, match=r"limit|solid length|range"):
            ask(outside)


def test_a_preload_past_the_spring_limit_is_refused():
    s = ExtensionSpring(rate=1.5, free_length=100, initial_tension_n=8, max_length=230)
    assert s.length_for(8 + 1.5 * 130) == pytest.approx(230)
    with pytest.raises(ValueError, match="past its limit"):
        s.length_for(300)


# Rope -------------------------------------------------------------------------------------------------


def test_drum_matches_the_worked_example():
    drum = Drum(barrel=inch(1), flange=inch(2), width=inch(1.5), rope=inch(1 / 8))
    assert (drum.turns_per_layer, drum.layers) == (12, 4)
    assert drum.capacity / inch(12) == pytest.approx(18.85, abs=0.005)
    assert drum.length_on(1) / inch(12) == pytest.approx(3.53, abs=0.01)


def test_pull_falls_and_speed_grows_with_each_layer():
    drum = Drum(barrel=25, flange=50, width=30, rope=3)
    assert line_pull_n(10, drum.diameter_at(1)) == pytest.approx(10 / 0.014)
    assert line_pull_n(10, drum.diameter_at(2)) < line_pull_n(10, drum.diameter_at(1))
    assert line_speed_m_s(60, 1000 / math.pi) == pytest.approx(1.0)


def test_tackle():
    ideal, real = Tackle(4, 1.0), Tackle(4, 0.95)
    assert ideal.pull_n(400) == pytest.approx(100)
    assert real.pull_n(400) > 100
    assert ideal.rope_travel(250) == 1000


def test_rope_strength_drops_at_knots_and_tight_bends():
    cord = Rope("cord", 3.0, Sourced(3000.0, Status.MANUFACTURER_VERIFIED))
    straight = cord.working_load_n(end="splice", bend_diameter=None, safety_factor=1)
    knotted = cord.working_load_n(end="knot", bend_diameter=None, safety_factor=1)
    tight = cord.working_load_n(end="splice", bend_diameter=3, safety_factor=1)
    assert knotted.require("n") < straight.require("n") <= 3000
    assert tight.require("n") < straight.require("n")
    assert knotted.status.rank >= Status.ESTIMATED.rank
    with pytest.raises(MissingDataError):
        cord.working_load_n(end="knot", bend_diameter=2, safety_factor=3)


def test_catalog_rope_can_be_read():
    cord = Rope.of("rev.uhmwpe-cord", "REV-29-1244")
    assert cord.diameter > 0


def test_open_belt_round_two_equal_pulleys():
    """Out over a pulley and back: a 180 degree wrap, two straight runs and half a circumference."""
    path = route([Pulley(0, -20), Pulley(200, 0, 40), Pulley(0, 20)])
    assert path.wraps_deg == pytest.approx((0, 180, 0), abs=1e-6)
    assert path.length == pytest.approx(400 + math.pi * 20)
    assert path.pulley_loads_n(50)[1] == pytest.approx(100)


def test_a_wrong_turn_shows_up_as_a_huge_wrap():
    path = route([Pulley(0, -20), Pulley(200, 0, 40, "cw"), Pulley(0, 20)])
    assert path.wraps_deg[1] > 150
    assert path.length != pytest.approx(400 + math.pi * 20, rel=0.01)


# Stability --------------------------------------------------------------------------------------------


@pytest.mark.parametrize(("height", "limit", "slope"), [(350, 0.857, 40.6), (700, 0.429, 23.2)])
def test_tipping_matches_the_worked_example(height, limit, slope):
    contacts = Stance.rectangle(length=600, width=800, grip=1.1).contacts
    r = tipping((0, 0, height), contacts=contacts)
    assert r.limit_g == pytest.approx(limit, abs=0.001)
    assert r.slope_deg == pytest.approx(slope, abs=0.05)
    assert r.margin == pytest.approx(300)


def test_tipping_uses_the_nearest_side_whatever_the_order():
    square = [(-300, 300), (300, -300), (300, 300), (-300, -300), (0, 0)]
    r = tipping((200, 0, 200), contacts=square)
    assert r.margin == pytest.approx(100)
    assert {p[0] for p in r.over} == {300}
    assert tipping((350, 0, 200), contacts=square).limit_g < 0


def test_centre_height_rule():
    """Research 07: a 21 in wheel base and grip of 1.1 to 1.3 gives 8.1 to 9.5 in."""
    assert max_centre_height(margin=10.5, grip=1.3) == pytest.approx(8.1, abs=0.05)
    assert max_centre_height(margin=10.5, grip=1.1) == pytest.approx(9.5, abs=0.05)


def test_centre_of_mass_weighs_parts_and_names_the_unknown():
    a = Assembly("a")
    plate = Plate(size=(100, 100), thickness=6, material="aluminum-6061-t6")
    a.add(plate, "low", at=Frame.identity())
    a.add(plate, "high", at=Frame.at(z=100))
    c = centre_of_mass(a.parts())
    one = plate.mass_properties()
    assert c.mass.require("mass") == pytest.approx(2 * one.mass.require("mass"))
    assert c.centre is not None
    assert c.centre[2] == pytest.approx(one.center[2] + 50)
    a.add(
        Wheel(component_id="wcp.flex-wheels", size="Solid core 2 in narrow", durometer="45A"),
        "wheel",
        at=Frame.identity(),
    )
    c = centre_of_mass(a.parts())
    assert not c.mass.known
    assert c.missing == ("wheel",)


def test_shaft_mass_centre_is_at_mid_length():
    a = Assembly("a")
    a.add(HexShaft(length=300, material="aluminum-6061-t6"), "shaft", at=Frame.at(x=10))
    assert centre_of_mass(a.parts()).centre == pytest.approx((10, 0, 150), abs=1e-6)
