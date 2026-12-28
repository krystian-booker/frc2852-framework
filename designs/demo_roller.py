"""Demonstration B: a roller between two plates, driven through a MAXPlanetary and a belt."""

from frccad.calc.rollers import rpm_for_surface_speed
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.design import Design
from frccad.generators.rollers import hang, plan_drive, roller
from frccad.generators.structure import brace
from frccad.inventory import availability
from frccad.parts.stock import Plate
from frccad.parts.wheels import Wheel
from frccad.rules.robot import Circuit
from frccad.units import inch

THICK = inch(0.25)


def design(
    gap: float = inch(14), wheels: int = 4, surface_speed_m_s: float = 3.0, grip_n: float = 40.0
) -> Design:
    """``gap`` is the clear width between the plates. ``grip_n`` is the pull at the wheels' surface."""
    wheel = Wheel(component_id="rev.compliant-wheels", part_number="REV-21-2029-PK4")
    drive = plan_drive(
        speed_rpm=rpm_for_surface_speed(diameter=wheel.diameter, speed_m_s=surface_speed_m_s),
        torque_nm=grip_n * wheel.diameter / 2000,
        motor_at=(-120, 0),
        kinds=["belt"],
        idler=-1,
        availability=availability,
    )

    unit = Assembly("roller demo")
    lie = Frame.looking((0, 0, inch(6)), "+Y", "+X")  # upright plates, and a roller that runs side to side
    size = (inch(11), inch(5))

    def side(name: str, number: str) -> Plate:
        return Plate(thickness=THICK, size=size, material="polycarbonate", name=name, part_id=number)

    # +Y is the robot's left, and the roller's +Z points along it, so the drive is on the left.
    right = unit.add(side("Right side plate", "DMB-001"), "right_plate", at=lie.shifted(z=-THICK - gap / 2))
    left = unit.add(side("Left side plate", "DMB-002"), "left_plate", at=lie.shifted(z=gap / 2))
    front = unit.add(roller(gap=gap, carries=[wheel] * wheels, outboard=drive.width), "roller")
    hang(unit, front, right["top"].shifted(x=inch(4)), left["bottom"])
    drive.install(unit, front, left["bottom"])
    brace(unit, right["top"].shifted(x=-inch(4.5)), left["bottom"], name="rear_brace")

    motor = "drive_gearbox/motor"
    wiring = [Circuit(feeds={f"{motor}/controller": [f"{motor}/motor"]}, breaker_a=40, wire_awg=12)]
    return Design(unit, circuits=wiring)
