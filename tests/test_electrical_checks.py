"""The electrical checks, each on a good design and on the same design with one fault planted in it."""

from collections.abc import Sequence
from copy import copy
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace

import pytest

from frccad.checks import electrical
from frccad.checks.context import Context
from frccad.checks.findings import CheckResult, Severity, run_checks
from frccad.core.assembly import Assembly, Joint, Node, Ref
from frccad.core.frames import Frame, Vec3
from frccad.core.interfaces import Face, Interface
from frccad.core.part import LOD, Mirrored, Origin, Part
from frccad.generators.electronics import cable, wire_runs
from frccad.generators.sensor_mounts import beam_break
from frccad.parts.battery import Battery, BatteryStrap
from frccad.parts.bought import BoughtPart
from frccad.parts.controllers import SparkMax
from frccad.parts.electrical import (
    PDH,
    BatteryConnector,
    Connector,
    MainBreaker,
    Radio,
    Systemcore,
    Wire,
    device,
)
from frccad.parts.motors import motor
from frccad.parts.stock import Plate
from frccad.parts.swerve import MK4iBody, mk4i
from frccad.rules import Circuit, load_season
from frccad.rules.package import parse_season, seasons_dir
from frccad.team.profile import load_profile
from frccad.values import MissingDataError

NEO, VORTEX = "rev.neo-v1-1", "rev.neo-vortex"


def run(design: Assembly, name: str, *, team=None, season=None, poses=None, **options) -> CheckResult:
    context = Context(design, team=team, season=season, poses=poses, options=options)
    [result] = run_checks(context, only=[f"electrical.{name}"]).results
    return result


def texts(result: CheckResult, severity: Severity) -> str:
    return "\n".join(f.message for f in result.findings if f.severity is severity)


def outcome(result: CheckResult) -> str:
    return str(result.outcome)


def bench(motors: Sequence[str], controllers: int = 0) -> Assembly:
    """Motors in one row and SPARK MAXes in another."""
    asm = Assembly("bench")
    for i, id in enumerate(motors):
        asm.add(motor(id), f"motor_{i}", at=Frame.at(150 * i, 0, 0))
    for i in range(controllers):
        asm.add(SparkMax(), f"spark_{i}", at=Frame.at(150 * i, 300, 0))
    return asm


# Motors and controllers -----------------------------------------------------------------------------------


def test_neo_with_a_spark_max_and_docked_vortex_are_good():
    good = run(bench([NEO, VORTEX, NEO], controllers=2), "motor-controller", team=load_profile())
    assert outcome(good) == "pass"
    assert good.examined == 3
    assert good.findings == ()


def test_a_motor_without_a_controller_is_found():
    short = run(bench([NEO, NEO], controllers=1), "motor-controller")
    assert "no controller is left for 1 x" in texts(short, Severity.ERROR)
    none = run(bench([NEO, NEO]), "motor-controller")
    assert outcome(none) == "unresolved"
    assert "no motor controllers" in texts(none, Severity.UNRESOLVED)


def test_a_spare_controller_is_mentioned():
    assert "without a motor" in texts(run(bench([NEO], controllers=2), "motor-controller"), Severity.INFO)


def test_declared_wiring_is_believed_over_a_pairing_that_would_work():
    """Two motors and two controllers match one to one, but the wires cross to the wrong types."""
    asm = bench([NEO, VORTEX], controllers=1)
    swapped = [
        Circuit(feeds={"spark_0": ["motor_1/motor"]}, breaker_a=40),
        Circuit(feeds={"motor_1/controller": ["motor_0"]}, breaker_a=40),
    ]
    text = texts(run(asm, "motor-controller", circuits=swapped), Severity.ERROR)
    assert "Solo Adapter" in text
    assert "Dock" in text


def test_a_controller_that_cannot_run_the_motor_is_an_error():
    @dataclass(eq=False, kw_only=True)
    class Lite(BoughtPart):
        component_id: str = "rev.spark-lite"

        def interfaces(self):
            return {"mount": Interface("mount", Frame.looking((0, 0, 0), "-Z", "+X"), Face())}

        def model(self):
            from build123d import Box, Pos

            return Pos(0, 0, 5) * Box(30, 30, 10)

    asm = bench([NEO])
    asm.add(Lite(), "lite", at=Frame.at(0, 300, 0))
    wired = run(asm, "motor-controller", circuits=[Circuit(feeds={"lite": ["motor_0"]}, breaker_a=20)])
    assert "cannot drive motor_0" in texts(wired, Severity.ERROR)


def test_wiring_that_names_a_missing_part_is_reported():
    result = run(bench([NEO], 1), "motor-controller", circuits=[Circuit(feeds={"spark_9": ["motor_0"]})])
    assert "spark_9" in texts(result, Severity.UNRESOLVED)


def test_a_motor_the_team_does_not_use_is_an_error():
    team = load_profile()
    assert "rev.neo-2-0" not in team.motors.allowed
    result = run(bench(["rev.neo-2-0"], 1), "motor-controller", team=team)
    assert "the team does not use" in texts(result, Severity.ERROR)


def _wired(asm: Assembly, *circuits: dict[str, list[str]]) -> str:
    """The errors, when the design is wired like this."""
    declared = [Circuit(feeds=feeds, breaker_a=40, wire_awg=12) for feeds in circuits]
    return texts(run(asm, "motor-controller", circuits=declared), Severity.ERROR)


def test_a_controller_drives_one_motor_however_it_is_declared():
    """A brushless motor needs its own controller. A spare one on the robot does not excuse the wiring."""
    for spare in (0, 1):
        asm = bench([NEO, NEO], controllers=1 + spare)
        shared = _wired(asm, {"spark_0": ["motor_0", "motor_1"]})
        assert "spark_0 feeds 2 motors (motor_0, motor_1), and a controller drives one" in shared
        assert "a controller drives one" in _wired(asm, {"spark_0": ["motor_0"]}, {"spark_0": ["motor_1"]})
    good = bench([NEO, NEO], controllers=2)
    assert _wired(good, {"spark_0": ["motor_0"]}, {"spark_1": ["motor_1"]}) == ""


def test_a_motor_on_two_controllers_or_on_none_is_an_error():
    asm = bench([NEO], controllers=2)
    twice = _wired(asm, {"spark_0": ["motor_0"]}, {"spark_1": ["motor_0"]})
    assert "motor_0 is fed by 2 parts (spark_0, spark_1)" in twice
    asm.add(PDH(), "hub", at=Frame.at(0, 600, 0))
    assert "from hub, which is not a motor controller" in _wired(asm, {"hub": ["motor_0"]})


# Counting --------------------------------------------------------------------------------------------------


def test_motor_limit_comes_from_the_caller_or_the_season():
    asm = bench([NEO] * 3)
    assert outcome(run(asm, "motor-count", motor_limit=3)) == "pass"
    over = run(asm, "motor-count", motor_limit=2)
    [finding] = over.findings
    assert (finding.severity, finding.measured, finding.limit) == (Severity.ERROR, 3, 2)
    assert outcome(run(asm, "motor-count")) == "unresolved"
    # 2026 has no limit on the number of motors, only on their type and on power: R501 and R609
    free = run(asm, "motor-count", season=load_season(2026))
    assert outcome(free) == "pass"
    assert "sets no limit" in texts(free, Severity.INFO)


def test_2027_allows_18_motors():
    """FIRST announced before the season that teams will be limited to a maximum of 18 motors."""
    season = load_season(Path(__file__).parent / "data" / "provisional_2027")
    assert outcome(run(bench([NEO] * 18), "motor-count", season=season)) == "pass"
    assert "19 motors, but only 18" in texts(
        run(bench([NEO] * 19), "motor-count", season=season), Severity.ERROR
    )


def test_limits_that_were_copied_from_last_year_do_not_count_yet():
    """A new season starts from last year's rules. Neither its motors nor its main wire are known then."""
    texts_of = {p.name: p.read_text(encoding="utf-8") for p in (seasons_dir() / "2026").glob("*.yaml")}
    line = "  review:"
    assert texts_of["amendments.yaml"].count(line) == 1
    start, _, _ = texts_of["amendments.yaml"].partition(line)
    baseline = start + "  written_so_far: [R622]\nupdates: []\n"
    copied = parse_season(texts_of | {"amendments.yaml": baseline}, "copied")
    told = texts(run(bench([NEO] * 3), "motor-count", season=copied), Severity.UNRESOLVED)
    assert "R501 is still last year's rule" in told
    asm, circuits = wired()
    told = texts(run(asm, "wire-sizes", circuits=circuits, season=copied), Severity.UNRESOLVED)
    assert "the size of 1 main wire was not checked" in told


def test_a_limit_nobody_knows_yet_stays_unknown(monkeypatch):
    nobody = SimpleNamespace(none=False, unknown=True)
    monkeypatch.setattr(electrical, "_season_motor_limit", lambda season: ("X1", nobody))
    assert outcome(run(bench([NEO]), "motor-count", season=2030)) == "unresolved"


def test_circuits_without_a_season_say_that_the_wires_were_not_checked():
    asm = bench([], controllers=2)
    wires = [Circuit(breaker_a=40, wire_awg=14, feeds={f"spark_{n}": []}) for n in range(2)]
    result = run(asm, "wire-sizes", circuits=wires)
    [found] = result.findings
    assert (outcome(result), result.examined, found.parts) == ("unresolved", 2, ("spark_0", "spark_1"))
    assert "not checked for 2 circuits, because no season is named" in found.message
    assert "season=2026" in found.fix


def test_a_season_with_a_table_of_wire_sizes_judges_the_wires_itself():
    asm, wires = bench([], controllers=1), [Circuit(breaker_a=40, wire_awg=14, feeds={"spark_0": []})]
    assert run(asm, "wire-sizes", circuits=wires, season=2026).findings == ()
    assert run(asm, "wire-sizes").findings == ()  # no circuits, so there is nothing to judge
    bare = copy(load_season(2026))
    bare.rules = {id: rule for id, rule in bare.rules.items() if id != "R622"}
    told = texts(run(asm, "wire-sizes", circuits=wires, season=bare), Severity.UNRESOLVED)
    assert "no table of wire sizes" in told
    [found] = run(asm, "wire-sizes", circuits=wires, season=bare).findings
    assert "copy the rule that has the table from last year's package" in (found.fix or "")
    assert "season=2026" not in (found.fix or "")  # that would bring in all the other rules of 2026


def wired(
    *, motor_awg: int = 12, main_awg: int = 6, said: float | None = 12
) -> tuple[Assembly, list[Circuit]]:
    """A hub that feeds one docked controller, which is one level down, and a breaker that feeds the hub."""
    asm, drive = Assembly("wired"), Assembly("drive")
    drive.expose("leads", drive.add(SparkMax(), "spark", at=Frame.identity())["leads_a"])
    hub = asm.add(PDH(), "hub", at=Frame.identity())
    module = asm.add(drive, "drive", at=Frame.at(0, 400))
    breaker = asm.add(MainBreaker(), "breaker", at=Frame.at(-500, 0))
    cable(
        asm, hub["wires_left"], module["leads"], gauge_awg=motor_awg, conductors=2, name="drive_power",
        via=[(200, 300, 60)],
    )  # fmt: skip
    cable(
        asm,
        breaker["load_stud"],
        hub["battery_input"],
        gauge_awg=main_awg,
        name="main",
        via=[(-300, 100, 60)],
    )
    return asm, [Circuit(breaker_a=40, wire_awg=said, feeds={"drive/spark": []})]


def judged(asm: Assembly, circuits: list[Circuit]) -> tuple[str, str]:
    """What R622 of 2026 says of the circuits: the outcome, and every message."""
    from frccad.rules import judge

    [result] = [r for r in judge(asm, 2026, circuits=circuits).results if r.rule.id == "R622"]
    return str(result.outcome), " / ".join(f.message for f in result.findings)


def test_a_wire_knows_what_it_joins_through_the_assemblies_that_expose_it():
    asm, _ = wired()
    ends = {run.path: sorted(run.ends.values()) for run in wire_runs(asm)}
    assert ends == {
        "drive_power": [("drive/spark", "leads_a"), ("hub", "wires_left")],
        "main": [("breaker", "load_stud"), ("hub", "battery_input")],
    }


def test_a_wire_that_is_drawn_is_judged_by_its_own_gauge():
    """The Circuit said 12 AWG, the model and the shopping list 22, and the rule passed."""
    asm, circuits = wired()
    outcome_, said = judged(asm, circuits)
    assert outcome_ == "pass"
    assert "no wire is drawn" not in said
    assert texts(run(asm, "wire-sizes", circuits=circuits, season=2026), Severity.ERROR) == ""

    thin, circuits = wired(motor_awg=22)
    outcome_, said = judged(thin, circuits)
    assert outcome_ == "fail"
    assert "as drawn in drive_power, uses 22 AWG wire on a 40 A breaker, which needs 12 AWG" in said
    told = texts(run(thin, "wire-sizes", circuits=circuits), Severity.ERROR)  # also without a season
    assert "drive_power is drawn, and will be bought, as 22 AWG, but its circuit says 12 AWG" in told


def test_a_thicker_wire_than_described_is_only_a_warning():
    asm, circuits = wired(motor_awg=10)
    assert judged(asm, circuits)[0] == "pass"
    result = run(asm, "wire-sizes", circuits=circuits, season=2026)
    assert "as 10 AWG, but its circuit says 12 AWG" in texts(result, Severity.WARNING)


def test_a_drawn_wire_is_enough_when_its_circuit_gives_no_size():
    asm, circuits = wired(said=None)
    assert judged(asm, circuits)[0] == "pass"
    asm, circuits = wired(motor_awg=14, said=None)
    assert "uses 14 AWG wire on a 40 A breaker" in judged(asm, circuits)[1]


def test_a_wire_that_is_not_drawn_is_judged_by_its_circuit_and_that_is_said():
    asm = bench([], controllers=1)
    circuits = [Circuit(breaker_a=40, wire_awg=12, feeds={"spark_0": []})]
    outcome_, said = judged(asm, circuits)
    assert outcome_ == "pass"
    assert "For 1 of them no wire is drawn that comes from the power hub, so only what the Circuit" in said


SPARK = Circuit(breaker_a=40, wire_awg=12, feeds={"spark": []})


def hub_and_spark() -> tuple[Assembly, Node, Node]:
    asm = Assembly("wired")
    hub = asm.add(PDH(), "hub", at=Frame.identity())
    return asm, hub, asm.add(SparkMax(), "spark", at=Frame.at(0, 500))


def lead(asm: Assembly, start: Ref, end: Ref, awg: int, name: str, *via: Vec3) -> Node:
    return cable(asm, start, end, gauge_awg=awg, conductors=2, name=name, via=via)


def test_a_thin_wire_is_found_wherever_on_the_hub_it_starts():
    """It started on the hub's top face, and the rule said that no wire was drawn."""
    asm, hub, spark = hub_and_spark()
    lead(asm, hub["top"].shifted(y=50), spark["leads_a"], 22, "power", (150, 50, 200), (150, 500, 60))
    outcome_, said = judged(asm, [SPARK])
    assert outcome_ == "fail"
    assert "as drawn in power, uses 22 AWG wire on a 40 A breaker, which needs 12 AWG" in said
    told = texts(run(asm, "wire-sizes", circuits=[SPARK]), Severity.ERROR)
    assert "power is drawn, and will be bought, as 22 AWG, but its circuit says 12 AWG" in told


@pytest.mark.parametrize("port", ["power_in", "rio", "ports_end_a"])
def test_a_wire_from_a_channel_of_the_hub_carries_power_whatever_it_ends_on(port):
    asm = Assembly("wired")
    hub = asm.add(PDH(), "hub", at=Frame.identity())
    radio = asm.add(Radio(), "radio", at=Frame.at(0, 700))
    ends = hub["wires_left"], radio[port]
    (a, up), (b, back) = ((f.origin, f.z_axis) for f in (asm.locate(r.node) @ r.frame for r in ends))
    p, q = ([o + 90 * z for o, z in zip(*x, strict=True)] for x in ((a, up), (b, back)))
    lead(asm, *ends, 22, "thin", tuple(p), (p[0], p[1], p[2] + 200), (q[0], q[1], q[2] + 200), tuple(q))
    circuits = [Circuit(breaker_a=10, wire_awg=18, feeds={"radio": []})]
    outcome_, said = judged(asm, circuits)
    assert outcome_ == "fail"
    assert "as drawn in thin, uses 22 AWG wire on a 10 A breaker, which needs 18 AWG" in said
    told = texts(run(asm, "wire-sizes", circuits=circuits), Severity.WARNING)
    assert ("thin brings power from the hub to a port of radio that is for data" in told) is (
        port != "power_in"
    )


def test_a_thin_wire_beside_a_thick_one_is_not_left_out():
    asm, hub, spark = hub_and_spark()
    lead(asm, hub["wires_left"], spark["leads_a"], 12, "red", (150, 200, 60), (150, 500, 60))
    lead(asm, hub["top"].shifted(y=50), spark["leads_a"], 22, "black", (150, 50, 200), (150, 500, 60))
    outcome_, said = judged(asm, [SPARK])
    assert outcome_ == "unresolved"
    assert "has black drawn on it, and nothing says where that comes from" in said


def test_a_thin_wire_from_a_module_that_passes_power_on_is_found():
    asm = Assembly("wired")
    hub = asm.add(PDH(), "hub", at=Frame.at(0, -500))
    module = asm.add(device("rev.mini-power-module"), "module", at=Frame.identity())
    radio = asm.add(Radio(), "radio", at=Frame.at(0, 500))
    lead(asm, module["top"], radio["power_in"], 22, "power", (150, 0, 200), (150, 500, 100))
    lead(asm, hub["wires_left"], module["top"].shifted(y=-15), 14, "supply", (0, -15, 120))
    circuits = [
        Circuit(breaker_a=10, wire_awg=18, feeds={"radio": []}),
        Circuit(breaker_a=20, wire_awg=14, feeds={"module": []}),
    ]
    outcome_, said = judged(asm, circuits)
    assert outcome_ == "fail"
    assert said.count("AWG wire on a") == 1  # the thin wire counts for the radio, not for the module
    assert "the circuit of radio, as drawn in power, uses 22 AWG wire on a 10 A breaker" in said
    told = texts(run(asm, "wire-sizes", circuits=circuits[1:], season=2026), Severity.UNRESOLVED)
    assert told.startswith("no Circuit names what is at the other end of power, so")


def test_a_thin_extension_of_a_thick_wire_is_found():
    asm, hub, spark = hub_and_spark()
    first = asm.add(Wire(gauge_awg=12, path=((0, 100, 40), (0, 250, 40))), "first", at=Frame.identity())
    asm.mount(first["start"], hub["wires_left"], contact="clear")
    lead(asm, first["end"], spark["leads_a"], 22, "extension", (150, 300, 60))
    outcome_, said = judged(asm, [SPARK])
    assert outcome_ == "fail"
    assert "as drawn in extension, uses 22 AWG wire" in said
    assert texts(run(asm, "wire-sizes", circuits=[SPARK], season=2026), Severity.UNRESOLVED) == ""


def test_a_wire_on_a_fed_device_that_comes_from_nothing_we_know_is_not_passed():
    """It could be the power wire, so the rule may not say that none is drawn."""
    asm, _, spark = hub_and_spark()
    block = asm.add(Plate(thickness=5, size=(40, 40)), "terminal_block", at=Frame.at(0, 250))
    lead(asm, block["top"], spark["leads_a"], 22, "mystery", (150, 250, 100), (150, 500, 60))
    outcome_, said = judged(asm, [SPARK])
    assert outcome_ == "unresolved"
    assert "has mystery drawn on it, and nothing says where that comes from" in said


def test_signal_wires_are_not_taken_for_power_wires():
    """CAN runs from Systemcore to a controller, and from there to the next one, in 22 AWG."""
    asm, hub, spark = hub_and_spark()
    other = asm.add(SparkMax(), "other", at=Frame.at(300, 500))
    brain = asm.add(Systemcore(), "brain", at=Frame.at(300, 0))
    lead(asm, hub["wires_left"], spark["leads_a"], 12, "power", (150, 200, 60), (150, 500, 60))
    lead(asm, brain["can_s0"], spark["leads_b"], 22, "can_1", (300, 0, 200), (-150, 500, 200))
    lead(asm, spark["leads_b"], other["leads_b"], 22, "can_2", (-150, 500, 200), (150, 500, 200))
    lead(asm, hub["top"], spark["leads_b"], 22, "can_3", (0, 0, 300), (-150, 500, 300))
    outcome_, said = judged(asm, [SPARK, Circuit(breaker_a=40, wire_awg=12, feeds={"other": []})])
    assert outcome_ == "pass"
    assert "For 1 of them no wire is drawn that comes from the power hub" in said


def test_wires_between_battery_and_hub_need_the_size_of_the_main_path():
    """R609 of 2026 asks for 6 AWG. No Circuit describes these wires, so nothing looked at them."""
    asm, circuits = wired()
    good = run(asm, "wire-sizes", circuits=circuits, season=2026)
    assert "1 main wire of 6 AWG or thicker, as R609 asks" in texts(good, Severity.INFO)
    thin, circuits = wired(main_awg=12)
    told = texts(run(thin, "wire-sizes", circuits=circuits, season=2026), Severity.ERROR)
    assert "main carries the current of the whole robot in 12 AWG wire. R609 asks for 6 AWG" in told
    nobody = texts(run(thin, "wire-sizes"), Severity.UNRESOLVED)
    assert "the size of 1 main wire was not checked (main), because no season is named" in nobody


def test_a_wire_that_no_circuit_explains_is_not_passed():
    asm, _ = wired()
    other = [Circuit(breaker_a=10, wire_awg=18, feeds={"breaker": []})]
    told = texts(run(asm, "wire-sizes", circuits=other, season=2026), Severity.UNRESOLVED)
    assert "no Circuit names what is at the other end of drive_power" in told
    asm.add(Wire(gauge_awg=12, path=((0, 0, 200), (100, 0, 200))), "stray", at=Frame.identity())
    told = texts(run(asm, "wire-sizes", circuits=other, season=2026), Severity.UNRESOLVED)
    assert "nobody says what stray joins" in told


def test_a_21st_controller_does_not_fit_a_hub_with_20_channels():
    full = bench([], controllers=20)
    full.add(PDH(), "hub", at=Frame.at(0, 600, 0))
    assert outcome(run(full, "channels")) == "pass"
    full.add(SparkMax(), "one_more", at=Frame.at(0, 900, 0))
    [finding] = [f for f in run(full, "channels").findings if f.severity is Severity.ERROR]
    assert (finding.measured, finding.limit) == (21, 20)


def test_small_circuits_use_small_channels_first():
    """3 low-current channels and 1 switched one: a fifth small circuit takes a large channel."""
    asm = bench([], controllers=20)
    asm.add(PDH(), "hub", at=Frame.at(0, 600, 0))
    asm.add(Radio(), "radio", at=Frame.at(0, 900, 0))
    large = [Circuit(feeds={f"spark_{i}": []}, breaker_a=40, wire_awg=12) for i in range(20)]
    small = [Circuit(feeds={"radio": []}, breaker_a=10, wire_awg=18)]
    assert outcome(run(asm, "channels", circuits=large + small * 4)) == "pass"
    over = run(asm, "channels", circuits=large + small * 5)
    assert "need 21 high-current channels" in texts(over, Severity.ERROR)
    forgot = run(asm, "channels", circuits=large[:-1])
    assert "no circuit feeds spark_19" in texts(forgot, Severity.ERROR)


def test_controllers_without_a_hub_are_unresolved():
    assert outcome(run(bench([], 2), "channels")) == "unresolved"
    assert outcome(run(bench([NEO]), "channels")) == "not_applicable"


# Connectors and views -------------------------------------------------------------------------------------


def _wall(size=(60, 60), thickness=5.0) -> Plate:
    return Plate(thickness=thickness, size=size)


def test_a_wall_in_front_of_a_connector_is_found():
    asm = Assembly("hub")
    hub = asm.add(PDH(port_room=30), "hub", at=Frame.identity())
    port = asm.locate(hub) @ hub.item.interface("battery_input").frame
    assert outcome(run(asm, "ports")) == "pass"
    clear = asm.add(_wall(), "wall", at=port.shifted(0, 0, 31))
    assert outcome(run(asm, "ports")) == "pass"
    clear.fixed_at = port.shifted(0, 0, 25)
    result = run(asm, "ports")
    assert "wall is in the way of hub[battery_input], which needs 30 mm" in texts(result, Severity.ERROR)


def _blocked(device: Part, port: str, x: float, y: float) -> bool:
    """Whether a 10 mm cube, 4 mm in front of a connector on an end of a device, is seen.

    ``x`` is -1 or 1 for the end, and ``y`` is the middle of the cube across it.
    """
    asm = Assembly("bench")
    asm.add(device, "device", at=Frame.identity())
    at = device.interface(port).frame.origin
    cube = Plate(thickness=10, size=(10, 10))
    asm.add(cube, "cube", at=Frame.at(at[0] + 9 * x, y, at[2] - 5))
    text = texts(run(asm, "ports"), Severity.ERROR)
    assert not text or f"cube is in the way of device[{port}]" in text
    return bool(text)


def test_every_socket_of_a_row_is_tested_and_not_only_the_middle():
    """REV's PDH file: the two battery terminals are 10 mm wide, at y = -32.9 and -17.9 mm.

    VH-109's file, on end A: two jacks from y = -15.8 to 15.8. On end B: two jacks from y = -22.0 to 9.6, and
    the power terminal from 9.95 to 17.65. An SB50 is 35 mm wide.
    """
    for y in (-32.9, -25.4, -17.9):
        assert _blocked(PDH(), "battery_input", -1, y), y
    radio = Radio(port_room=40)
    for y in (-15, -9, 0, 9, 15):
        assert _blocked(radio, "ports_end_a", -1, y), y
    for y in (-20, -9, 0, 9, 15):
        assert _blocked(radio, "ports_end_b", 1, y), y
    for y in (-15, 0, 15):
        assert _blocked(BatteryConnector(), "cable", -1, y), y
        assert _blocked(BatteryConnector(), "plug", 1, y), y
    # Beside the sockets there is room for a bracket.
    assert not _blocked(PDH(), "battery_input", -1, 0)
    assert not _blocked(radio, "ports_end_a", -1, 25)
    assert not _blocked(radio, "ports_end_b", 1, 25)


@pytest.mark.parametrize(
    ("port", "x", "y"),
    [("usb_a_x4", 8, -24), ("usb_a_x4", 42, -24), ("smart_io", -47, -27.5), ("smart_io", -10, -27.5),
     ("ethernet", 46, 6), ("ethernet", 61, 6), ("can_s0", -4.9, 28.5)],
)  # fmt: skip
def test_a_post_over_any_socket_of_systemcore_is_found(port, x, y):
    """The maker's file: USB from x = 5 to 45 mm, SmartIO from -50 to -7, Ethernet from 43 to 64."""
    asm = Assembly("brain")
    asm.add(Systemcore(plug_height=12), "brain", at=Frame.identity())
    top = Systemcore().bounds()[1][2]
    asm.add(Plate(thickness=10, size=(3, 3)), "post", at=Frame.at(x, y, top + 3))
    assert f"post is in the way of brain[{port}]" in texts(run(asm, "ports"), Severity.ERROR)


def test_a_connector_of_unknown_width_or_place_is_unresolved():
    @dataclass(eq=False, kw_only=True)
    class Box(Ball):
        def interfaces(self):
            seat = Frame.looking((0, 0, 0), "+X", "+Y")
            return {"plug": Interface("plug", seat.shifted(0, 0, 60), Connector("mystery plug", 30))}

    asm = Assembly("bench")
    asm.add(Box(), "box", at=Frame.identity())
    result = run(asm, "ports")
    assert outcome(result) == "unresolved"
    assert "how wide the connectors" in texts(result, Severity.UNRESOLVED)
    asm.add(_wall(), "wall", at=Frame.looking((70, 0, 0), "+X", "+Y"))
    assert "wall is in the way of box[plug]" in texts(run(asm, "ports"), Severity.ERROR)

    small = Assembly("bench")
    small.add(device("rev.mini-power-module"), "module", at=Frame.identity())
    result = run(small, "ports")
    assert outcome(result) == "unresolved"
    assert "where the connectors of" in texts(result, Severity.UNRESOLVED)


def test_a_wire_does_not_block_its_own_connector_but_an_unknown_plug_is_unresolved():
    asm = Assembly("hub")
    hub = asm.add(PDH(port_room=30), "hub", at=Frame.identity())
    x, y, z = hub.item.interface("battery_input").frame.origin
    asm.add(Wire(gauge_awg=6, path=((x, y, z), (x - 200, y, z))), "feed", at=Frame.identity())
    assert outcome(run(asm, "ports")) == "pass"
    asm.add(Radio(), "radio", at=Frame.at(0, 300, 0))
    result = run(asm, "ports")
    assert "how much room" in texts(result, Severity.UNRESOLVED)


def test_a_lid_too_close_above_systemcore_blocks_its_plugs():
    asm = Assembly("brain")
    asm.add(Systemcore(plug_height=12), "brain", at=Frame.identity())
    top = Systemcore().bounds()[1][2]
    lid = asm.add(_wall((200, 200)), "lid", at=Frame.at(z=top + 100))
    assert outcome(run(asm, "ports")) == "pass"
    lid.fixed_at = Frame.at(z=top + 5)
    assert "lid is in the way of brain[" in texts(run(asm, "ports"), Severity.ERROR)


@dataclass(eq=False, kw_only=True)
class Ball(Part):
    default_origin = Origin.REFERENCE

    def interfaces(self):
        return {}

    def build(self, lod: LOD):
        from build123d import Sphere

        return Sphere(60)


def _gate() -> Assembly:
    asm = Assembly("intake")
    asm.add(beam_break(gap=300, diameter=8, length=20, height=80), "gate", at=Frame.identity())
    return asm


def test_a_plate_across_a_beam_is_an_error_and_a_ball_is_not():
    asm = _gate()
    asm.add(Ball(), "ball", at=Frame.at(0, 0, 80))
    clear = run(asm, "beams")
    assert outcome(clear) == "pass"
    assert clear.examined == 1
    asm.add(_wall(), "plate", at=Frame.looking((40, 0, 80), "+X", "+Y"))
    [finding] = run(asm, "beams").findings
    assert finding.severity is Severity.ERROR
    assert "gate/sender" in finding.parts
    assert "plate" in finding.parts
    assert finding.at == pytest.approx((42.5, 0, 80), abs=1)


def test_a_part_beside_a_beam_does_not_block_it():
    asm = _gate()
    asm.add(_wall(), "plate", at=Frame.looking((40, 2.5 + 30.1, 80), "+X", "+Y"))
    assert outcome(run(asm, "beams")) == "pass"


def test_a_part_that_crosses_a_beam_in_one_pose_is_a_warning_that_names_the_pose():
    """A plate hangs 75 mm above the beam and slides down 80 mm in the pose called low."""
    asm = _gate()
    roof = asm.add(_wall(), "roof", at=Frame.at(z=160))
    gate = asm.add(_wall(), "gate_plate")
    asm.mount(gate["top"], roof["bottom"], joint=Joint("drop", "prismatic", 0, 200))
    assert outcome(run(asm, "beams")) == "pass"
    [finding] = run(asm, "beams", poses={"half": {"drop": 40.0}, "low": {"drop": 80.0}}).findings
    assert finding.severity is Severity.WARNING
    assert "gate_plate is in the beam" in finding.message
    assert "in low" in finding.message
    assert "half" not in finding.message


def test_a_part_with_a_missing_number_does_not_hide_the_others():
    @dataclass(eq=False, kw_only=True)
    class Mystery(Ball):
        def interfaces(self):
            raise MissingDataError("field of view", "a sensor nobody measured")

    asm = _gate()
    asm.add(Mystery(), "mystery", at=Frame.at(0, 0, 400))
    asm.add(_wall(), "plate", at=Frame.looking((40, 0, 80), "+X", "+Y"))
    result = run(asm, "beams", poses={"again": {}})
    assert "plate is in the beam" in texts(result, Severity.ERROR)
    assert texts(result, Severity.UNRESOLVED).count("cannot judge mystery") == 1
    assert "field of view" in texts(run(asm, "ports"), Severity.UNRESOLVED)


# Battery and wires ----------------------------------------------------------------------------------------


def test_battery_comes_out_past_its_strap_but_not_through_a_plate():
    asm = Assembly("power")
    cell = Battery()
    asm.add(cell, "battery", at=Frame.identity())
    strap = asm.add(BatteryStrap(battery=cell), "strap", at=Frame.identity(), tags={"removable"})
    assert outcome(run(asm, "battery-removal")) == "pass"
    strap.tags = frozenset()  # pyright: ignore[reportAttributeAccessIssue]
    assert "strap is above battery" in texts(run(asm, "battery-removal"), Severity.ERROR)
    strap.tags = frozenset({"removable"})  # pyright: ignore[reportAttributeAccessIssue]
    top = cell.size()[2]
    lid = asm.add(_wall((50, 50)), "shelf", at=Frame.at(60, 0, top + 150))
    assert "shelf is above battery" in texts(run(asm, "battery-removal"), Severity.ERROR)
    lid.fixed_at = Frame.at(60, 0, top + 25.4 * 8 + 1)  # above the 8 in it is lifted
    assert outcome(run(asm, "battery-removal")) == "pass"


def test_a_battery_under_an_arm_is_fine_when_one_pose_clears_it():
    asm = Assembly("power")
    cell = Battery()
    base = asm.add(cell, "battery", at=Frame.identity())
    arm = asm.add(_wall((40, 40)), "arm")
    slide = Joint("slide", "prismatic", 0, 500)
    asm.mount(arm["bottom"], base["top"], joint=slide)
    assert "arm is above battery" in texts(run(asm, "battery-removal"), Severity.ERROR)
    result = run(asm, "battery-removal", poses={"service": {"slide": 400.0}})
    assert outcome(result) == "pass"
    assert "'service'" in texts(result, Severity.INFO)


def test_a_clip_on_a_straight_wire_does_not_make_its_bend_too_tight():
    asm = Assembly("loom")
    path = ((0, 0, 0), (40, 0, 0), (100, 0, 0), (100, 100, 0))
    asm.add(Wire(gauge_awg=6, path=path), "feed", at=Frame.identity())
    assert outcome(run(asm, "bend-radius")) == "pass"


def test_a_wire_bent_too_tightly_is_found_at_its_corner():
    asm = Assembly("loom")
    asm.add(Wire(gauge_awg=6, path=((0, 0, 0), (200, 0, 0), (200, 200, 0))), "good", at=Frame.identity())
    assert outcome(run(asm, "bend-radius")) == "pass"
    path = ((0, 0, 0), (200, 0, 0), (200, 200, 0))
    asm.add(Wire(gauge_awg=6, path=path, bend_radius=10), "sharp", at=Frame.at(0, 0, 100))
    [finding] = run(asm, "bend-radius").findings
    assert finding.parts == ("sharp",)
    assert finding.measured == pytest.approx(10)
    assert finding.at == pytest.approx((200, 0, 100))


# Swerve builds ----------------------------------------------------------------------------------------------


def _robot(**kinds) -> Assembly:
    asm = Assembly("robot")
    for i, (name, item) in enumerate(kinds.items()):
        asm.add(item, name, at=Frame.at(400 * i))
    return asm


def test_a_documented_neo_module_has_nothing_to_say():
    result = run(_robot(a=mk4i(ratio="L2", motor=NEO), b=mk4i(ratio="L2", motor=NEO)), "swerve-build")
    assert (outcome(result), result.examined, result.findings) == ("pass", 2, ())


def test_vortex_screws_are_flagged_because_they_reach_past_revs_limit():
    text = texts(run(_robot(a=mk4i(ratio="L2", motor=VORTEX)), "swerve-build"), Severity.WARNING)
    # 0.2525 in of screw, and REV allows 0.25 in
    assert "6.41 mm" in text
    assert "6.35 mm" in text


def test_undocumented_and_mixed_motors_are_flagged():
    odd = mk4i(ratio="L2", motor="rev.neo-2-0", allow_undocumented=True)
    assert outcome(run(_robot(a=odd), "swerve-build")) == "unresolved"
    mixed = run(_robot(a=mk4i(ratio="L2", motor=VORTEX, steer_motor=NEO)), "swerve-build")
    assert len([f for f in mixed.findings if f.severity is Severity.WARNING]) == 2


def test_a_mirrored_module_a_turned_motor_and_uneven_modules_are_errors():
    asm = Assembly("robot")
    asm.add(Mirrored(base=MK4iBody()), "left", at=Frame.identity())
    assert "does not make" in texts(run(asm, "swerve-build"), Severity.ERROR)

    unit = mk4i(ratio="L2", motor=NEO)
    drive = unit.find("drive")
    frame = unit.locate(drive)
    drive.placed_by, drive.fixed_at = None, frame.turned(20)
    assert "meets no tapped hole" in texts(run(_robot(a=unit), "swerve-build"), Severity.ERROR)

    asm = Assembly("robot")
    asm.add(mk4i(ratio="L2", motor=NEO), "a", at=Frame.identity())
    asm.add(mk4i(ratio="L2", motor=NEO), "b", at=Frame.at(400, 0, 3))
    assert "same height" in texts(run(asm, "swerve-build"), Severity.ERROR)
