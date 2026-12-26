"""The electrical checks, each on a good design and on the same design with one fault planted in it."""

from collections.abc import Sequence
from dataclasses import dataclass
from types import SimpleNamespace

import pytest

from frccad.checks import electrical
from frccad.checks.context import Context
from frccad.checks.findings import CheckResult, Severity, run_checks
from frccad.core.assembly import Assembly, Joint
from frccad.core.frames import Frame
from frccad.core.interfaces import Face, Interface
from frccad.core.part import LOD, Mirrored, Origin, Part
from frccad.generators.sensor_mounts import beam_break
from frccad.parts.battery import Battery, BatteryStrap
from frccad.parts.bought import BoughtPart
from frccad.parts.controllers import SparkMax
from frccad.parts.electrical import PDH, Radio, Systemcore, Wire
from frccad.parts.motors import motor
from frccad.parts.stock import Plate
from frccad.parts.swerve import MK4iBody, mk4i
from frccad.rules import Circuit, load_season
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
    season = load_season(2027)
    assert outcome(run(bench([NEO] * 18), "motor-count", season=season)) == "pass"
    assert "19 motors, but only 18" in texts(
        run(bench([NEO] * 19), "motor-count", season=season), Severity.ERROR
    )


def test_a_limit_nobody_knows_yet_stays_unknown(monkeypatch):
    nobody = SimpleNamespace(none=False, unknown=True)
    monkeypatch.setattr(electrical, "_season_motor_limit", lambda season: ("X1", nobody))
    assert outcome(run(bench([NEO]), "motor-count", season=2030)) == "unresolved"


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
