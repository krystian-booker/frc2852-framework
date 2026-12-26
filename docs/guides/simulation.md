# Simulation

This puts a design into a physics engine, turns its rollers and arms, and drops game pieces in. It uses
[MuJoCo](https://mujoco.org), which is free (Apache 2.0). `uv sync` installs it with the other development tools.
Everything else in the framework works without it.

Start with `uv run frc-cad simulate demo_intake`. It prints the links, joints and motors that it found, names what is
missing, and writes files for MuJoCo and AdvantageScope. `--speed`, `--volts`, `--mass` and `--seconds` run it. The rest
of this page does the same from Python, with game pieces.

## What to believe

**It does not tell you how many balls a second your robot will move.** Nobody can, without measuring the real
ball on the real wheels, and even then only a test on the real mechanism settles it.

| Good for | Not good for |
|---|---|
| Finding places where nothing touches the ball | A promised number of balls per second |
| Finding places where balls jam against each other | Shot distance or accuracy |
| Which of two layouts is better, when the difference is large and stays for several starts | Small differences between two layouts |
| Whether a motor gets an arm or roller up to speed | Exact spin-up time: REV does not publish the inertia of its rotors |
| Seeing which number matters most: change one and run again | Wear, heat, dirt, or a ball that has been used for a season |

What the model leaves out:

- Foam gets stiffer as it is squashed. Here it is an even spring. A run says so when a ball was squashed much
  further than you measured.
- A squeezed ball rolls slightly slow, by up to a few percent. The engine puts the point of contact in the middle
  of the overlap.
- Belts and chains do not move anything that touches them. A belt that carries balls is not modelled.
- Bearings and belts have no drag. A ball on carpet rolls for ever.
- Parts of the robot do not hit each other. Use `frc-cad validate` for that.
- Parts do not bend. Hollows less than about 30 mm wide are filled in.
- Swerve modules are not driven yet, and a rope or a rack needs its motor added by hand (`with_actuators`).

The arithmetic itself was compared with sums done by hand, in `tests/test_sim.py`:

| Test | Agrees within |
|---|---|
| A ball falls for 0.8 s | 0.1 % |
| The period of a pendulum, at 2 and 60 degrees | 0.01 % |
| A ball rolls or slides down a slope | 0.5 % |
| A ball squashed between two boards, as measured | 0.2 % |
| A dropped ball bounces as high as measured | 1 cm in 1 m |
| A ball between two walls slips when its weight beats the grip | 2 % |
| A ball between a roller and a wall moves at half the surface speed | 1.5 % |
| A NEO speeds up a flywheel, against `frccad.calc.flywheel` | 1 % |

That shows that the engine does what the numbers say. It does not show that your numbers are right, and nothing
here has been compared with a real robot.

## Measure the ball

The answer depends on grip and squash, and no supplier publishes them. So they have no defaults. You need a
luggage scale, two flat boards, a ruler, tape and a heavy bag of books. Do each test three times, with three
different balls, and use the middle result. One kilogram on the scale is 9.8 newtons (N).

**1. Squash between two boards.** Put the ball on a table and a board on top. Measure the height of the board at
two corners. Weigh the bag with the luggage scale, put it on the board, and steady it with your fingers. Measure
again. Choose a bag that squashes the ball about as far as your robot will.
`squash=Squash(force_n=9.8 * kg, mm=how much lower)`

**2. Squash on a wheel.** Do the same with the ball on *one* wheel, with the shaft held between two blocks and the
board on top of the ball. Use the same bag. The number must be larger than in test 1, because the wheel gives
way too. `Surface(..., squash=Squash(...))`

**3. Grip.** Friction is the pull that keeps something sliding, divided by the weight that presses it down. A ball
that rolls gives a useless answer, so tape three balls together in a triangle, with no tape where they touch
the surface. Put a board and the bag on them. Weigh all of it. Pull it sideways with the scale at a slow, steady
speed and read the scale.
`friction = pull / weight`

Do this on each surface: the wall or floor of your mechanism, the carpet, and the wheels. For wheels, lay two
rollers side by side, fix them so that they cannot turn, and pull along them.

**4. Ball on ball.** Stand one ball in a mug that is held down, so that it cannot roll. Put another in a second mug,
upside down on top of the first ball, with a weight on it. Pull the top mug sideways until it slips.

**5. Bounce.** Tape a ruler to a wall. Drop a ball so that its underside falls exactly 1 m to a hard floor. Film
it in slow motion. `bounce = height of the underside after the bounce / 1 m`

Write down who measured, how and when. That text goes into `measured_by` and is printed with every result.

## The first example: rollers and a wall

```sh
uv run --extra sim python -m frccad.sim.lane --help
```

It pushes 2026 FUEL along a wall with a row of rollers, and counts the balls that come out. You must give the
measured numbers. To try it before you have any, make some up and write `--measured-by "NOT MEASURED"`. The
result then says `TRIAL`.

It runs three times with slightly different starts. If those disagree a lot, the layout is touchy.

## Your own design

```python
from pathlib import Path

from frccad.core.frames import Frame
from frccad.design import load_design
from frccad.rules.field import game_piece
from frccad.sim.lane import count, feed
from frccad.sim.mechanism import mechanism
from frccad.sim.run import simulate
from frccad.sim.scene import NOT_MEASURED, Feel, Scene, Squash, Surface
from frccad.sim.shapes import Box
from frccad.viewer import contact_sheet

robot = load_design("demo_intake").assembly
model = mechanism(robot)
print(model.describe())  # what moves, what drives it, and what is not known

feel = Feel(  # made-up numbers: measure yours
    squash=Squash(force_n=30, mm=12),
    bounce=0.3,
    friction=0.5,
    surfaces={
        "arm/*roller/*_sleeve": Surface(friction=1.0, squash=Squash(force_n=30, mm=18)),
        "*": Surface(friction=0.4),  # everything else
    },
    measured_by=NOT_MEASURED,
)
scene = Scene(
    mechanism=model,
    feel=feel,
    pose="extended",
    speeds={"arm/roller/shaft": -1300},
    pieces=feed(game_piece(2026, "FUEL"), at=(320, 0, 76), speed_m_s=(-1, 0, 0), count=3, every_s=0.5),
    obstacles={"floor": Box(Frame.at(0, 0, -50), (900, 700, 100))},
    exit=Frame.looking((90, 0, 76), "-X"),
)
run = simulate(scene, seconds=2)
print(count(run))
contact_sheet(run.picture(robot, every=0.03), Path("out/intake_run.png"))
contact_sheet(run.picture(), Path("out/intake_shapes.png"))
```

This leaves the bumper out. Add it to `obstacles` to see whether a ball gets over it.

**Always look at both pictures.** The first shows the ball every 0.03 s. The second shows the plain shapes that
the engine used in place of your parts. If a shape there fills a space that a ball should enter, the result is wrong.

- **Which way does a roller turn?** Plus is right-handed about the joint's Z axis:
  `model.place("extended")["arm/roller/shaft"].z_axis`. If the balls go the wrong way, change the sign.
- **`exit`** is a flat gate. A ball that goes through it towards its +Z is counted and taken away.
- **Joints that you do not name** are held still in `pose`.
- **`speeds`** turns a roller at that speed whatever happens. **`volts`** uses the real motor, gearbox and current
  limit instead, with a number or `hold_speed(actuator, rpm)`. It needs the mass of everything that it moves.
- **"Not known"** lists parts with no published mass. Weigh them and pass
  `mechanism(robot, masses={"arm/belt1": 0.03})`, in kg. Nothing is filled in for you.

To compare two layouts, run both with several `feed(..., seed=...)` values, and again with each friction 30 % lower
and higher. Trust the winner only if it wins every time.

## Other programs

**MuJoCo's own viewer** shows the forces. Balls that `feed` sends later never appear in it, and a contact with a
part that moves under load is a little too soft, because only `simulate` handles those. Write the file, then
open it and load the key frame `start`:

```python
from frccad.sim.mjcf import to_mjcf

Path("out/intake.xml").write_text(to_mjcf(scene))
```

```sh
uv run --with mujoco python -m mujoco.viewer --mjcf out/intake.xml
```

**AdvantageScope** draws the robot from the poses that your robot code publishes:

```python
from frccad.sim.advantagescope import component_poses, write_robot

write_robot(robot, Path("out"), name="Intake")
print(component_poses(robot, "extended"))
```

Copy `out/Robot_Intake` into the folder that *App > Show Assets Folder* opens. `components.txt` in it says which
component is which joint, and what the robot code must publish for each. `component_poses` gives the right
answer for any pose, so use it to check that code.
