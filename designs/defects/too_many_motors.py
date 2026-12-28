"""A wall of 19 powered rollers, one motor each, for 2027. Its rules allow 18 motors on the whole robot."""

from designs.demo_roller import THICK
from frccad.calc.rollers import rpm_for_surface_speed
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.design import Design
from frccad.generators.rollers import hang, plan_drive, roller
from frccad.generators.structure import brace
from frccad.inventory import availability
from frccad.parts.stock import Plate
from frccad.parts.wheels import Wheel
from frccad.units import inch

GAP, COLUMNS, STEP = inch(10), 5, (205.0, 125.0)


def design(fault: bool = True) -> Design:
    """The roller and drive of demonstration B, many times over between one pair of plates."""
    wheel = Wheel(component_id="rev.compliant-wheels", part_number="REV-21-2029-PK4")
    drive = plan_drive(
        speed_rpm=rpm_for_surface_speed(diameter=wheel.diameter, speed_m_s=3), torque_nm=1,
        motor_at=(-110, 0), kinds=["belt"], availability=availability,
    )  # fmt: skip
    wall = Assembly("roller wall")
    lie = Frame.looking((0, 0, inch(4)), "+Y", "+X")
    outline = ((-205, -70), (960, -70), (960, 445), (-205, 445))

    def side(name: str) -> Plate:
        return Plate(thickness=THICK, outline=outline, material="polycarbonate", name=f"{name} side plate")

    right = wall.add(side("Right"), "right_plate", at=lie.shifted(z=-THICK - GAP / 2))
    left = wall.add(side("Left"), "left_plate", at=lie.shifted(z=GAP / 2))
    for name, x in (("rear", -182), ("front", 938)):
        brace(wall, right["top"].shifted(x=x, y=190), left["bottom"], name=f"{name}_brace")
    for i in range(19 if fault else 18):
        unit = wall.add(roller(gap=GAP, carries=[wheel] * 2, outboard=drive.width), f"roller_{i + 1}")
        spot = right["top"].shifted(x=STEP[0] * (i % COLUMNS), y=STEP[1] * (i // COLUMNS))
        hang(wall, unit, spot, left["bottom"])
        drive.install(wall, unit, left["bottom"], name=f"drive_{i + 1}")
    return Design(wall, season=2027)
