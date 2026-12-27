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
| Swing an arm and keep its claw level | the example below | `level`: `keep_level` |
| Move pieces through the robot | `demo_indexer` | `conveyor`: `roller_row`, `wall`, `floor_rollers`, `front_rollers`, `driven_hopper` |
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

## An arm that keeps its claw level

This is the most common FRC arm. One motor swings it, and a second chain along the arm turns the claw back exactly as
far as the arm turns. One sprocket of that chain is bolted to the upright and never turns. The other is bolted to the
claw. Teams call it a virtual four-bar.

```python
from frccad.core.assembly import Assembly, Joint, Node
from frccad.core.frames import Frame
from frccad.generators.level import ears_apart, keep_level, level_gap, level_length
from frccad.generators.pivots import pivot, plan_pivot_drive, stop_block, uprights_apart
from frccad.generators.structure import brace
from frccad.inventory import availability
from frccad.parts.stock import Plate
from frccad.units import inch

THICK, WIDE = inch(0.25), inch(8)  # of every plate, and over the arm's two plates
LONG = level_length(inch(20))  # from pivot to wrist: the nearest length that is whole links of chain
UP, DOWN = 60, 40  # degrees that the arm swings from level
ALONG = Frame.looking((0, 0, 0), "+Y", "+X")  # a plate that stands along the robot. Its y points down


def pair(unit: Assembly, name: str, size: tuple[float, float], x: float, y: float) -> tuple[Node, Node]:
    """A right and a left plate, ``y`` mm between them. The middle of each is ``x`` forward of the origin."""
    right, left = (
        Plate(thickness=THICK, size=size, material="polycarbonate", name=f"{name} {side}")
        for side in ("right", "left")
    )
    near, far = ALONG.shifted(x=x, z=-THICK), ALONG.shifted(x=x, z=y)
    return unit.add(right, "right", at=near), unit.add(left, "left", at=far)


def arm() -> Assembly:
    unit = Assembly("arm")
    right, left = pair(unit, "Arm plate", (LONG + 80, 76), LONG / 2, WIDE - 2 * THICK)
    for i, x in enumerate((-100, 160)):
        brace(unit, right["top"].shifted(x=x), left["bottom"], title="Arm cross tube", name=f"tube{i}")
    for name, x in (("pivot", -LONG / 2), ("wrist", LONG / 2)):  # the outer faces, where the axles go
        unit.expose(f"{name}_right", right["bottom"].shifted(x=x))
        unit.expose(f"{name}_left", left["top"].shifted(x=x))
    return unit


def claw() -> Assembly:
    unit = Assembly("claw")
    right, left = pair(unit, "Claw ear", (200, 80), 60, ears_apart(WIDE))
    brace(unit, right["top"].shifted(x=70), left["bottom"], title="Claw cross tube", name="tube")
    unit.expose("ear_right", right["top"].shifted(x=-60))  # the inside faces, at the wrist
    unit.expose("ear_left", left["bottom"].shifted(x=-60))
    return unit


def design() -> Assembly:
    """An arm that carries a claw up and down and keeps it level, with one motor."""
    robot = Assembly("level arm")
    apart = uprights_apart(WIDE, level_gap())  # room for the level chain, and for the drive opposite it
    right, left = pair(robot, "Upright", (300, 400), 0, apart)
    turning = pivot(
        robot, robot.add(arm(), "arm"), start=right["top"], end=left["bottom"], arm_start="pivot_right",
        arm_end="pivot_left", joint=Joint("swing", "revolute", -UP, DOWN), start_gap=level_gap(),
    )  # fmt: skip
    drive = plan_pivot_drive(  # the claw and its load count as if all of it were at the wrist
        mass_kg=4.5, reach=400, travel_deg=UP + DOWN, seconds=1.2, motor_at=(-60, 130),
        availability=availability,
    )  # fmt: skip
    drive.install(robot, turning, left["top"], cam=1)  # 1: the weight turns the arm to positive angles
    keep_level(
        robot, turning, robot.add(claw(), "claw"), arm_faces=("wrist_right", "wrist_left"),
        ears=("ear_right", "ear_left"), mass_kg=3, reach=120,
    )  # fmt: skip
    for name, angle, side in (("low_stop", DOWN + 1, 1), ("high_stop", -UP - 1, -1)):
        stop_block(
            robot, turning, angle=angle, edge=(150, 38 * side), facing=90 * side, on=left["bottom"], name=name
        )
    robot.configure("floor", swing=DOWN)
    robot.configure("high", swing=-UP)
    return robot
```

- **Take the length of the arm from `level_length`.** Both sprockets are bolted down, so neither can turn to let the
  chain fit. Whole links have to go from the teeth of the one to the teeth of the other, or the claw hangs up to
  3.75 degrees off level. Drill both hole circles with the drill guides. `power.chain-teeth` checks the drawing.
- **As the chain wears it gets longer, and the claw sinks**, by about 1.2 degrees for each mm. The turnbuckle cannot
  correct that, because it is in the loose run. Fit a new chain when it matters.
- **The level chain sweeps the whole right side here.** So the hard stops stand on the left upright, with `on=`.
- **It is one piece with a turnbuckle between its ends**, because its sprockets never turn all the way round. The notes
  that `uv run frc-cad validate` prints say how long to cut it.
- For a chain or belt of your own along something that moves, give `chain_around` or `belt_around` the part of the robot
  that it moves with: `carried_by=robot.nodes["arm"]`. Without it the chain stays behind, and `structure.claims`
  reports it.

## Make every belt and chain fit

Holes that you drill by hand are never exact. One printed guide for the holes of both shafts puts them within 0.6 or
0.7 mm of the right distance, and two marks made by hand within 1.6 mm. A belt allows 0.08 mm too far apart and 0.51 mm
too close, and a chain 0.46 mm and 1.52 mm. So a belt needs an idler, and a chain needs its two shafts close together:

| Belt or chain | What makes it fit |
|---|---|
| A belt from a motor or a gearbox | an idler: `idler=1` or `idler=-1` in `plan_drive` and `plan_belt` |
| A belt from roller to roller | an idler: `idler=1` or `idler=-1` in `plan_link`, and `plate=` in `link_rollers`, as in `designs/demo_intake.py`. `roller_row` needs only the first |
| A chain from a gearbox to a roller, or from roller to roller | nothing. The generators draw it 0.5 mm closer than exact, so it may be 1.0 mm off either way. Keep both shafts in one plate, near enough for one printed guide: about 7.5 in. If they are further apart, put a third shaft between them, with a chain to each |
| A chain from a gearbox to an arm or a linkage | `cam=1` or `cam=-1`: a printed cam that presses on the loose run |
| Along an arm, with `keep_level` | a turnbuckle, always |
| On an elevator | a turnbuckle, always |

- **The belt idler** is a short tube on two bearings that presses on the back of the belt. Its screw goes through a wide
  hole: push it against the belt, and tighten the nut. It belongs on the loose run. That is `idler=1` when the first
  pulley turns clockwise, seen from the side of the plate that the belt is on. No check moves it, so look in the
  pictures whether its square pads can go 4 mm (0.16 in) both ways.
- **With this idler the two shafts can be about 2.5 to 7.5 in (65 to 190 mm) apart.** Belts come in fixed lengths. Far
  apart, the next longer one is so long that its two runs would touch before the idler makes it tight. The generators
  move the shafts a few mm, to where the idler reaches. If no belt works, the error names a distance that does.
  Beside a motor or a gearbox start at about 5 in (125 mm): nearer than that the pads of the idler can hit it.
  `validate` sees that only where the idler is drawn, and `package` does not see it.
- **An idler or a cam reaches only so far.** The notes of the design say how far, and `power.loop-fit` and the job card
  compare that with the holes. When it is not enough, they say what to change. If a belt or a chain is too tight with its
  idler or cam moved all the way back, take the idler or the cam off. The numbers count on that. If you make an idler of
  your own, tell the checks how far it moves, in mm: `declare(robot, Adjuster(pulley["axis"], travel=3))`, from
  `frccad.calc.shafts` and `frccad.calc.transmission`.
- **`chain_cam`** in `frccad.generators.cams` puts a cam beside any chain of two sprockets. It makes up for holes marked
  by hand up to about 10 in between two sprockets with 12 teeth, and 18 in with 16 teeth or more, if you draw them 1 to
  2 mm closer than exact. Nobody has tried one on a chain that turns all the time, and the chain slides on it.
- **A chain gets longer as it wears.** One without an adjuster cannot be tightened then. Fit a new one when it hangs loose.

If the holes may be further off than the belt or the chain allows, the job card of the plate says "Do not make this
part yet".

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
test that moves the mechanism, with the game piece in it.

To see what a game piece touches on its way through a mechanism, use `frccad.rules.carry`: see
[A game piece of any shape](season-updates.md#a-game-piece-of-any-shape).

Here is a complete one. It is for `demo_indexer`, and it carries a ball from the hopper to the top. Put yours in
`tests/test_<name>.py` and run it with `uv run frc-cad test tests/test_<name>.py`:

```python
"""The indexer carries a ball from the hopper to the top, and this test notices when it cannot."""

from importlib import import_module

import pytest

from frccad.checks.interference import find_overlaps
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.core.part import Origin
from frccad.design import load_design
from frccad.parts.stock import RectTube
from frccad.rules.field import game_piece
from frccad.units import inch

SETTINGS = {"lanes": 2, "most_per_second": 16.0, "grip_n": 60.0, "height": inch(20)}


@pytest.fixture(scope="module")
def source():
    load_design("demo_indexer")  # always first: it puts the designs folder where Python finds it
    return import_module("designs.demo_indexer")


def touching(robot: Assembly, piece, at: Frame, **pose: float) -> set[str]:
    """The parts of the robot that a piece touches when its middle is ``at``, with the joints at ``pose``."""
    field = Assembly("field")
    field.add(piece, "piece", at=at)
    things = field.parts() + [p for p in robot.parts(pose) if p.part.origin is not Origin.REFERENCE]
    found = find_overlaps(things, pairs=[(0, i) for i in range(1, len(things))])
    return {o.a if o.b == "piece" else o.b for o in found}


def trouble(robot: Assembly, channel, hopper) -> list[str]:
    """What goes wrong while a ball goes from the hopper to the top, in steps of 8 mm."""
    ball, plate, out = game_piece(2026, "FUEL"), robot.nodes["left_side"], []
    for x, y in channel.path(before=hopper.rest, after=40, step=8):
        middle = robot.locate(plate) @ channel.row.spot(x, y).frame.shifted(z=80)  # 80 mm from the left plate
        parts = touching(robot, ball, middle)
        wheels = {p for p in parts if "/wheel" in p}
        if not wheels:
            out.append(f"nothing drives it at ({x:.0f}, {y:.0f})")
        out += [f"{p} is in its way at ({x:.0f}, {y:.0f})" for p in sorted(parts - wheels)]
    return out


def test_a_ball_is_driven_the_whole_way_and_nothing_stops_it(source) -> None:
    assert trouble(*source.indexer(**SETTINGS)) == []


def test_a_tube_through_the_channel_is_found(source) -> None:
    """The planted fault. Without it nobody knows whether the test above can fail."""
    robot, channel, hopper = source.indexer(**SETTINGS)
    x, y = channel.path()[40]
    spot = robot.locate(robot.nodes["left_side"]) @ channel.row.spot(x, y).frame
    robot.add(RectTube(length=100), "tube", at=spot.turned(-90, "+Y"))
    assert any(problem.startswith("tube is in its way") for problem in trouble(robot, channel, hopper))
```

- **`load_design` comes first.** `from designs import demo_indexer` at the top of a test file fails, because Python does
  not know the folder yet.
- **Plant a fault, and see the test fail.** A test that cannot fail proves nothing. Put a tube in the way, take a roller
  out, or move the claw by an inch.
- **For an arm, do the same at every angle.** `touching(robot, piece, at, swing=angle)` looks with the arm there. Move
  the piece with the claw, over the edge of whatever it goes on, and let go of it.
- **Put the piece in the design**: `frccad.rules.field.game_piece(2026, "FUEL")`. It is drawn, and never counted as part
  of the robot.
- **Carry it along its whole path in small steps.** At each step something driven must touch it, and nothing may block
  it. `walk` and `trouble` in `frccad.generators.conveyor` do this faster for rows of rollers.
- **Look at a section**: `uv run frc-cad render demo_indexer --section y --view left` shows the way through.
- **Ask what keeps the piece in.** No check does. A claw with a wheel that no motor turns can let the piece roll out when it
  tilts, and nothing in the report says so. Think of the claw tilted, shaken, and with its motors off, and try it with
  a real piece and scrap before you cut anything else.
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
- Wear, and how a mechanism feels to drive. For jams, try a heap of balls in the simulation: see "A hopper of
  your own" in [simulation.md](simulation.md).

`KNOWN_ISSUES.md` and the notes that `uv run frc-cad validate` prints have more.
