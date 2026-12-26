"""Real designs with one fault each: the right check must find it, and nothing else may complain.

The faults are in ``designs/defects``. The table says which check must report each one, and what it must say.
"""

import re
from dataclasses import dataclass

import pytest

from frccad.checks.findings import Severity
from frccad.design import Design, available, load_design, project_root
from frccad.export.reports import procurement_report
from frccad.units import inch

# These give no error, so they are not in the table. Each has its own test below that says what is reported.
NO_ERROR = {"discontinued_part", "not_fastened"}


@dataclass(frozen=True)
class Fault:
    """``about`` is in the name of a part, and every error that the report gives must name such a part.

    ``also`` lists checks that report another result of the same fault, such as the overlap it makes.
    """

    name: str
    check: str
    says: str  # in the message of the finding
    fix: str  # in its advice
    about: str
    also: tuple[str, ...] = ()


FAULTS = [
    Fault("misaligned_bearings", "structure.bearing-holes",
          "roller/end_bearing is 0.80 mm from the centre of its hole in left_plate",
          "drill the hole where the bearing is", "end_bearing", ("geometry.interference",)),
    Fault("unsupported_shaft", "power.shaft-support", "output_shaft is held by 1 fixed bearing",
          "put a bearing in a plate near each end", "drive_gearbox/output_shaft", ("power.retention",)),
    Fault("impossible_belt", "power.belt-length",
          "too short: the path is 390.00 mm and the belt is 375.00 mm", "97.50 mm (3.839 in) apart",
          "drive_belt"),
    Fault("wrong_bolt_circle", "structure.hole-alignment", "1.59 mm out of line",
          "drill both holes from the same reference", "left_plate",
          ("fastening.holes", "geometry.interference")),
    Fault("intersecting_parts", "geometry.interference", "roller/wheel1 and front_brace share space",
          "move or resize one of them", "front_brace"),
    Fault("inaccessible_battery", "robot.access", "upright_brace is in the way at every pose",
          "move what is in the way", "upright_brace", ("electrical.battery-removal",)),
    Fault("too_little_thread", "fastening.engagement", "3.0 threads in drive_gearbox/base_kit",
          "use a longer screw", "drive_gearbox_mount_screw"),
    Fault("mid_travel_collision", "motion.travel", "upright_brace hits arm/arm_plate_left during travel",
          "move or trim one part", "upright_brace"),
    Fault("cnc_pocket", "manufacturing.process", "needs cnc mill, which the team cannot do",
          "redesign it for saw, drill, lathe or printer", "plate"),
    Fault("print_too_large", "manufacturing.print-size", "315 x 140 x 13 mm, too big to print",
          "split it into pieces", "tray"),
    Fault("hole_near_edge", "manufacturing.hole-edge", "0.150 in (3.81 mm) from its centre to the edge",
          "move it to at least 0.492 in", "plate"),
    Fault("missing_hard_stop", "motion.hard-stops", "nothing stops deploy at its upper limit",
          "add a hard stop on the frame", "arm/"),
    Fault("thin_wire", "rules.power", "uses 14 AWG wire on a 40 A breaker, which needs 12 AWG",
          "use 12 AWG wire", "drive_gearbox/motor/controller"),
    Fault("too_many_motors", "rules.motors", "the number of motors is 19; the maximum is 18",
          "combine or remove mechanisms", "motor", ("electrical.motor-count",)),
    Fault("over_extension", "rules.extension", "is 13.22 in; the maximum is 12.00 in",
          "shorten the mechanism or limit its travel", "arm/"),
    Fault("gearbox_over_torque", "power.planetary-torque", "output shaft; it may carry 71 N-m",
          "set the current limit to 53 A", "deploy_drive_gearbox"),
    Fault("not_in_stock", "manufacturing.stock", "this sheet is not on the rack",
          "use one of: 0.0625, 0.125, 0.25 in polycarbonate", "shelf"),
    Fault("not_sold", "power.belt-length", "is not sold with 130 teeth", "use one of 85, 105, 120, 145",
          "drive_belt"),
]  # fmt: skip

# Without their faults, the designs in one row are the same design, so it is checked once.
SAME = [
    ["misaligned_bearings", "unsupported_shaft", "impossible_belt", "wrong_bolt_circle", "too_little_thread",
     "not_sold"],
    ["inaccessible_battery", "mid_travel_collision", "over_extension"],
    ["missing_hard_stop", "gearbox_over_torque"],
    ["intersecting_parts"], ["cnc_pocket"], ["print_too_large"], ["hole_near_edge"], ["thin_wire"],
    ["too_many_motors"], ["not_in_stock"],
]  # fmt: skip


def spoiled(name: str, **settings: str) -> Design:
    return load_design(f"defects/{name}", settings)


def good(name: str) -> Design:
    return spoiled(name, fault="false")


def errors(design: Design, check: str) -> list[str]:
    return [f.message for f in design.validate(only=[check]).findings(Severity.ERROR)]


def places(design: Design) -> list[tuple]:
    return [(p.path, p.part.key, p.frame.origin, p.frame.z_axis) for p in design.assembly.parts()]


def test_every_fault_is_in_the_table_and_in_the_guide() -> None:
    files = {name.removeprefix("defects/") for name in available() if name.startswith("defects/")}
    assert files == {f.name for f in FAULTS} | NO_ERROR
    assert sorted(n for names in SAME for n in names) == sorted(f.name for f in FAULTS)
    guide = (project_root() / "docs/guides/defective-designs.md").read_text()
    assert [name for name in sorted(files) if f"`{name}`" not in guide] == []


@pytest.mark.parametrize("case", FAULTS, ids=lambda f: f.name)
def test_the_right_check_finds_the_fault_and_nothing_else_complains(case: Fault) -> None:
    found = spoiled(case.name).validate().findings(Severity.ERROR)
    told = [f for f in found if f.check == case.check and case.says in f.message]
    assert told, [str(f) for f in found]
    assert case.fix in told[0].fix
    assert {f.check for f in found} == {case.check, *case.also}
    assert [f.message for f in found if case.about and not any(case.about in p for p in f.parts)] == []


@pytest.mark.parametrize("names", SAME, ids=lambda n: n[0])
def test_the_same_design_without_the_fault_is_clean(names: list[str]) -> None:
    first, *others = (good(name) for name in names)
    assert all(places(design) == places(first) for design in others)
    report = first.validate()
    assert [str(f) for f in report.findings(Severity.ERROR)] == []
    examined = {r.id: r.examined for r in report.results}
    for case in FAULTS:
        if case.name in names:
            assert examined[case.check], f"{case.check} looked at nothing, so its silence proves nothing"


# Following the advice cures the fault ---------------------------------------------------------------------


def test_the_advised_current_limit_is_right_to_the_ampere() -> None:
    check = "power.planetary-torque"
    assert errors(spoiled("gearbox_over_torque", current_limit_a="53"), check) == []
    assert errors(spoiled("gearbox_over_torque", current_limit_a="54"), check) != []


def test_the_advised_distance_from_the_edge_is_enough() -> None:
    assert errors(spoiled("hole_near_edge", edge="12.5"), "manufacturing.hole-edge") == []


def test_the_next_longer_screw_is_long_enough() -> None:
    assert errors(spoiled("too_little_thread", length="0.5in"), "fastening") == []


# The faults that are hard to see --------------------------------------------------------------------------


def test_the_arm_is_clear_at_both_ends_and_hits_only_in_between() -> None:
    found = spoiled("mid_travel_collision").validate(only=["motion.travel"]).findings(Severity.ERROR)
    ranges = [re.search(r"arm_angle ([\d.]+) to ([\d.]+) deg", f.message) for f in found]
    angles = [float(a) for r in ranges if r for a in r.groups()]
    assert angles
    assert 0 < min(angles) < max(angles) < 90


def test_the_good_arm_does_its_job() -> None:
    """It carries its bar from inside the frame to a place in front of the bumper, and above it."""
    robot = good("over_extension").assembly
    front, bumper_top = inch(27.5) / 2, inch(6.63)

    def bar(pose: str) -> tuple[float, float]:
        (part,) = (p for p in robot.parts(pose) if p.path == "arm/bar")
        return part.frame.origin[0], part.frame.origin[2]

    assert bar("starting")[0] < front - inch(1)
    x, z = bar("extended")
    assert x > front + inch(3.5) + inch(4)
    assert z > bumper_top + inch(1)


# Faults that are questions, or that are not caught --------------------------------------------------------


def test_a_discontinued_part_is_a_question_in_the_report_and_in_the_buying_list() -> None:
    """It is no error, because the shop may still have one."""
    design = spoiled("discontinued_part")
    assert "discontinued; replaced by NEO 2.0" in procurement_report(design.assembly).to_text()
    [found] = [f for f in design.validate().findings() if "discontinued" in f.message]
    assert (found.check, found.severity) == ("procurement.supply", Severity.UNRESOLVED)
    assert found.parts == ("drive_gearbox/motor/motor",)
    assert "discontinued" not in " ".join(f.message for f in good("discontinued_part").validate().findings())


@pytest.mark.xfail(strict=True, reason="a part that touches another counts as held, fastened or not")
def test_a_part_that_nothing_fastens_is_reported() -> None:
    found = [f for f in spoiled("not_fastened").validate().findings() if f.severity is not Severity.INFO]
    assert [f.message for f in found if "plate" in f.parts]


def test_a_thin_wire_is_reported_without_a_season() -> None:
    design = spoiled("thin_wire")
    design.season = None
    [found] = [f for f in design.validate().findings() if f.check == "electrical.wire-sizes"]
    assert found.severity is Severity.UNRESOLVED
    assert "not checked for 1 circuit, because no season is named" in found.message


def test_an_arm_may_not_pass_the_limit_between_two_named_poses() -> None:
    """Level, this arm reaches 11.99 in. A few degrees higher its corner is 12.05 in out, on the way there."""
    [found] = errors(spoiled("over_extension", reach="438.9"), "rules.extension")
    assert "is 12.05 in; the maximum is 12.00 in" in found
    assert "It has to pass here between 'starting' and 'extended'" in found
    assert errors(spoiled("over_extension", reach="430"), "rules.extension") == []
