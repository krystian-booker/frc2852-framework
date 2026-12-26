# Mechanisms

What is ready to use, and how to make something new from the same pieces. Nothing here is a finished robot. Every
generator adds real parts to *your* assembly, and most are made of smaller functions that you can use alone.

`docs/guides/conventions.md` explains frames and joins. `docs/guides/designing.md` says what this team makes well.

## Pick a starting point

Look at one before you write your own: `uv run frc-cad viewer demo_roller` opens it in a browser.

| It must | Start from | Generator |
|---|---|---|
| Hold things together | `demo_structure` | `structure`: `gusset_joint`, `brace` |
| Turn a roller | `demo_roller` | `rollers`: `roller`, `hang`, `plan_drive` |
| Swing an arm or an intake | `demo_intake` | `pivots`: `plan_pivot_drive`, `pivot`, `stop_block` |
| Move pieces through the robot | `demo_indexer` | `conveyor`: `roller_row`, `wall`, `hopper` |
| Shoot | `demo_shooter` | `shooter`: `HoodPath`, `plan_belt`, `fit_hood` or `swinging_hood`, `forecast` |
| Lift straight up | `demo_elevator` | `elevator`: `elevator`, or its parts `stage`, `bearing_blocks`, `chain_loop` |
| Lift and keep level, or fold flat | `demo_linkage` | `linkage`: `FourBar`, `linkage`, `drive_linkage` |
| Pull with rope, or climb | `demo_linkage:winch` | `winch`: `plan_winch` |
| Be a whole robot | `demo_robot` | `docs/guides/integration.md` |
| Drive | `demo_drivetrain`, `drive_base` | `drivetrain`: `swerve_drivetrain`, and `bumpers` |
| Carry electronics and sensors | `demo_drivetrain` | `electronics`, `sensor_mounts` |

Each generator starts with a worked example. Read it with `python -c "import frccad.generators.conveyor as m; help(m)"`.

## The pattern

Every powered mechanism here is made in the same order:

1. **Plan.** `plan_...` takes the job (speed, load, time) and chooses the motor, gearbox, belt or chain from real
   parts. It needs `motor_at`, because belts and chains only come in certain lengths.
2. **Place** what stays still: side plates, uprights, tubes.
3. **Hang** what moves. This drills the bearing holes in both plates.
4. **Install** the drive. This bolts the gearbox on and runs the belt.
5. **Brace** the plates so that they stay parallel.
6. **Stop** it. Every joint needs something solid at both ends of its travel.
7. **Name the poses**: `robot.configure("starting", deploy=0)`. The checks try each one, and everything between.

```python
from frccad.calc.rollers import rpm_for_surface_speed
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.generators.rollers import hang, plan_drive, roller
from frccad.generators.structure import brace
from frccad.inventory import availability
from frccad.parts.stock import Plate
from frccad.parts.wheels import Wheel
from frccad.units import inch


def design(gap: float = inch(12)) -> Assembly:
    """Three wheels on a roller between two plates, turned by one motor. ``gap`` is between the plates."""
    wheel = Wheel(component_id="rev.compliant-wheels", part_number="REV-21-2029-PK4")
    drive = plan_drive(
        speed_rpm=rpm_for_surface_speed(diameter=wheel.diameter, speed_m_s=3.0),
        torque_nm=1.0,  # pull at the wheels in newtons, times their radius in metres
        motor_at=(-110, 0),  # from the roller's axis, on the plate
        kinds=["belt"],
        availability=availability,  # prefers what the team has
    )
    unit = Assembly("feeder")
    unit.notes.append(drive.text())  # what was chosen, and what to watch

    thick, size = inch(0.25), (inch(11), inch(5))
    upright = Frame.looking((0, 0, inch(6)), "+Y", "+X")  # its x is forward, and its z points left

    def side(name: str, number: str) -> Plate:  # two parts, because the drive's holes are in one of them
        return Plate(thickness=thick, size=size, material="polycarbonate", name=name, part_id=number)

    right = unit.add(side("Right plate", "FD-001"), "right_plate", at=upright.shifted(z=-thick - gap / 2))
    left = unit.add(side("Left plate", "FD-002"), "left_plate", at=upright.shifted(z=gap / 2))
    front = unit.add(roller(gap=gap, carries=[wheel] * 3, outboard=drive.width), "roller")
    hang(unit, front, right["top"].shifted(x=inch(4)), left["bottom"])
    drive.install(unit, front, left["bottom"])
    brace(unit, right["top"].shifted(x=-inch(4.5)), left["bottom"])
    return unit
```

## Before you size it

- **Direction.** Work out which way each roller must turn to move the piece the right way. Belts and chains keep the
  direction, and gears and touching rollers reverse it. No check knows which way you want the piece to go.
- **A ball between a roller and a still wall moves at half the wheels' surface speed.** Between two rollers it moves at
  the average of both.
- **Pieces per second can never be more than the piece's speed divided by its length.** `piece_flow` gives that limit.
  A real indexer is slower, because pieces jam, slip and rub on each other.
- **Squeeze is not known until you try it.** Neither is grip. Make it adjustable, or plan to print spacers.
- **`plan_...` uses the motor at its current limit.** If it says that nothing fits, change the time, the load or the
  distance to the motor before you look for a bigger motor.

## Prove that it does its job

A report without errors says that parts fit, turn and hold. It does not say that the mechanism is any use. So write a
test that moves the mechanism, with the game piece in it:

- **Put the piece in the design**: `frccad.rules.field.game_piece(2026, "FUEL")`. It is drawn, and never counted as part
  of the robot.
- **Carry it along its whole path in small steps.** At each step something driven must touch it, and nothing may block
  it. `walk` and `trouble` in `frccad.generators.conveyor` do this for rows of rollers. `tests/test_conveyor.py` and
  `tests/test_designs.py` have examples.
- **Look at a section**: `uv run frc-cad render demo_indexer --section y --view left` shows the way through.
- **Simulate it** when touching is not enough: `docs/guides/simulation.md`. A simulation needs measured grip and squash,
  or its numbers mean nothing.

## Bolt it to the robot

`docs/guides/integration.md` shows how, with the whole of demonstration E. Three things tell a design about the drivetrain
without reading its source: `uv run frc-cad inspect drive_base`, `drive.describe()`, and `drive.free("left_top")`, which
gives the stretches of a rail where nothing is in the way.

## Make something new

1. Copy the closest demonstration to a new file in `designs/`, and make it smaller before you make it bigger.
2. Reuse the pieces: `hang` puts any shaft between any two plates, `fasten` bolts any flat faces together, and a `Joint`
   lets any part turn or slide.
3. Keep one mechanism in one function that returns an `Assembly`. Give the faces where it bolts on a name with `expose`.
4. When a function is useful to a second mechanism, move it to `src/frccad/generators/`, with tests against a sum that
   you did by hand.

## What these generators do not know

- Losses in belts, chains and bearings, beyond the gearbox efficiency in the team profile.
- How much a frame bends, how strong plates and printed parts are, or what a crash does.
- Jams, wear, and how a mechanism feels to drive.

`KNOWN_ISSUES.md` and the notes that `uv run frc-cad validate` prints have more.
