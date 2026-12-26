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
- Parts do not bend.
- Parts are replaced by simple shapes. A curved sheet is followed within 0.2 mm. In other parts, a hollow or notch
  less than about 30 mm wide may be filled in. Wherever a ball touched a part, the run compares the simple shape
  with the real one. It prints `the simple shape of ... stood 4.1 mm further out than the real part` when they are
  more than 1 mm apart. Without that line, the shapes that mattered were right.
- Flat parts of one frame or one shaft that lie side by side push back as one: a ball on the seam between two plates
  sinks in as far as on one plate. This holds up to about 25 degrees between them.
- Every wheel on a shaft pushes back with a spring of its own, as if each had been measured alone. A ball that rests on
  two wheels sinks in about half as far. If the ball always touches two narrow wheels at once, do test 2 below on such
  a pair. Then give each wheel twice the `mm` that you found, less half of the `mm` of test 1.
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
| A ball pressed on a part that is cut into several shapes, against one shape | 1 %, or 5 % on a curve |
| A hard ball leaves the demonstration shooter at the angle it was drawn for | 1.5 degrees |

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

Write down who measured, how, and on which day. All three are printed with every result:

`measured_by=Measured(who="Ana and Ben", how="luggage scale, 3 balls", on=date(2027, 1, 12))`

`Measured` is in `frccad.sim.scene`, and `date` is in Python's own `datetime`. A line of text is refused, and so is a day
that is still to come. With `measured_by=NOT_MEASURED` every result says `TRIAL`. The program cannot know whether you
really measured, so use `NOT_MEASURED` for every number that you looked up, assumed or made up.

## The first example: rollers and a wall

```sh
uv run --extra sim python -m frccad.sim.lane --help
```

It pushes 2026 FUEL along a wall with a row of rollers, and counts the balls that come out. You must give the
measured numbers, and say who measured them, how and when: `--measured-by "Ana and Ben" "luggage scale" 2027-01-12`. To
try it before you have any, make some up and write `--not-measured`. The result then says `TRIAL`.

It runs three times with slightly different starts. If those disagree a lot, the layout is touchy. `--picture lane.png`
draws the balls of each run, in `lane-1.png` to `lane-3.png`.

## Your own design

```python
from pathlib import Path

from frccad.core.frames import Frame
from frccad.design import load_design
from frccad.rules.field import game_piece
from frccad.sim.flow import count
from frccad.sim.lane import feed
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
print(scene.grips())  # which parts got which grip: read it once for each design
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
- **`exit`** is a flat gate. A ball that crosses it towards its +Z is counted and taken away. Give `exit_radius`, about
  half the width of the way out, when balls can also be beyond it somewhere else, such as in a hopper that is
  higher than the exit.
- **Names of parts** in `surfaces` are whole paths, so a wheel is `"*/wheel*"` and not `"wheel*"`. A name that finds
  nothing is an error. The first one that fits wins, so put `"*"` last.
- **Joints that you do not name** are held still in `pose`.
- **`speeds`** turns a roller at that speed whatever happens. **`volts`** uses the real motor, gearbox and current
  limit instead, with a number or `hold_speed(actuator, rpm)`. It needs the mass of everything that it moves.
- **"Not known"** lists parts with no published mass. Weigh them and pass
  `mechanism(robot, masses={"arm/belt1": 0.03})`, in kg. Nothing is filled in for you.

To compare two layouts, run both with several `feed(..., seed=...)` values, and again with each friction 30 % lower
and higher. Trust the winner only if it wins every time.

## A hopper of your own

Balls that arrive one by one show little. Most indexers stop for another reason: **an arch**. Balls in a heap lean
on each other from wall to wall above the entrance, like the stones of a bridge, and nothing moves any more. To
find that, start with a heap. This drops 16 balls into the demonstration indexer:

```python
from pathlib import Path

from frccad.core.frames import Frame
from frccad.design import load_design
from frccad.rules.field import game_piece
from frccad.sim.flow import count
from frccad.sim.lane import fence, heap
from frccad.sim.mechanism import mechanism
from frccad.sim.run import simulate
from frccad.sim.scene import NOT_MEASURED, Feel, Scene, Squash, Surface
from frccad.viewer import contact_sheet

indexer = load_design("demo_indexer").assembly
model = mechanism(indexer)
grippy = Surface(friction=1.0, squash=Squash(force_n=30, mm=13))
feel = Feel(  # made-up numbers again
    squash=Squash(force_n=30, mm=10),
    bounce=0.4,
    friction=0.4,
    surfaces={"*/wheel*": grippy, "floor*/drum*": grippy, "*": Surface(friction=0.35)},
    measured_by=NOT_MEASURED,
)
low, high = (-540, -160, 560), (-90, 160, 1300)  # two corners of a box in the air over the hopper
for floor_rpm in (-1300, 0):  # as designed, and with the floor rollers standing still
    for seed in (1, 2, 3):
        scene = Scene(
            mechanism=model,
            feel=feel,
            pieces=heap(game_piece(2026, "FUEL"), low=low, high=high, count=16, seed=seed),
            obstacles=fence(low, high),  # walls round that box, so that no ball falls beside the hopper
            speeds={"roller2/shaft": 900, "floor3/shaft": floor_rpm},
            exit=Frame.looking((226, 0, 378), "+Z"),
            exit_radius=180,
        )
        run = simulate(scene, seconds=6)
        print(count(run))
for at in (0.3, 0.8, 1.5, 6):
    picture = run.picture(indexer, at=at)
    contact_sheet(picture, Path(f"out/heap_{at}.png"), views=["left"], section="y")
```

For your own hopper, change these things:

1. **`low` and `high`**: read them from `uv run frc-cad render <name> --section y --view left`, which has a scale. The
   box must be free of parts. It lies between the hopper's walls and starts a little below their top, so that no ball
   finds a gap between a wall and the fence.
2. **`speeds`**: `print(model.describe())` lists what turns. Rollers under the balls turn the other way from rollers
   above them, or they carry the balls back.
3. **`exit`**: a point on the middle of the way out, and the direction the balls go.
4. **`surfaces`**: one line for each kind of thing that grips. Check them with `print(scene.grips())`.

Then change one thing at a time in the *mechanism*, and run all the starts again. Do not change the grip until it
works: the real balls will not follow.

### Slow, stopping or jammed?

These are three different faults, and each needs another repair. So the result starts with one of these words, and then
says why:

| First words | What happened | What to look at |
|---|---|---|
| `JAMMED` | The next ball got nowhere at all, for 1 s or longer, until the end | What holds that ball: an arch, a still wall, or a roller that slips on it |
| `STOPS AND STARTS` | The next ball stood still for 1 s or longer, and then came loose. Or it was pushed on by the ball behind it | The place where it stood. On a robot it may not come loose |
| `SLOW BUT STEADY` | The balls came more than 1 s apart, but the next one was always moving | The speed and the grip of the rollers. There is no arch |
| `NOT FINISHED` | Balls were still coming when the time was over | Give `simulate` more seconds |
| Only `16 of 16 pieces came through` | They all came, with no stop | The rate, against that of another layout |

"Standing still" is moving less than 5 % of the ball's size in half a second.

**A jam** looks like this. The newtons tell you which part is pressed the hardest:

```text
@@JAM@@
```

Read it from the top:

1. **Where.** The first piece in the list has the least way to go, so the others wait for it. Draw the picture that it
   asks for. `x`, `y` and `z` are robot coordinates in mm.
2. **What moves against it.** With a roller there, the roller slips: it needs more grip, more squeeze, or less that
   holds the ball back. With `No moving part touched it`, the ball lies in a place that no roller reaches.
3. **What it presses on.** A still wall with many newtons holds it back.
4. **The hardest row.** In an arch the balls press on each other in a row, from one still part to another, and there is
   an empty space below them. The row that is named presses the hardest. It may also lie along the way instead of
   across it, so look at the picture before you change anything.

**Slow but steady** looks like this. No ball stands still anywhere, so looking for a jam would waste your time:

```text
SLOW BUT STEADY: 3 of 12 pieces came through, one every 2.1 s, when the 8 s were over. 3 in 8 s is 0.4 a second. Run it for longer
left behind: 9 inside
nothing stopped: whenever nothing came out, the next piece kept moving, at 0.07 m/s. So look at the speed and the grip of the rollers, not for an arch
```

Compare that speed with what the rollers should give. A ball between a roller and a still wall gets on at half the speed
of the roller's surface, so at `3.14 x diameter in mm x rpm / 120000` metres a second:

- **About the same**: the rollers turn too slowly. This is the case above: 50.8 mm wheels at 60 rpm give 0.08 m/s.
  Balls that touch each other then come out at that speed divided by the size of the ball, so one every 1.9 s.
- **Much less**: the rollers slip. Give them more grip or squeeze, or put them closer together.
- **The balls come with wide gaps between them**: the place where they enter is slow, not the channel. Look at the
  pictures there.

**To find out which of the three your real robot does**, film it from the side in slow motion and look at the ball that
is next to come out. A counter of balls per second cannot tell you: one ball every 2 s can be any of them.

Other words to look for:

| It says | It means |
|---|---|
| `JAMMED: 0 of 16` | Nothing ever came out. Look at the direction of the rollers and of `exit` first |
| `15 of 16` | The last ball has nothing behind it to push it. Look for a place where no roller touches it |
| `the motor could not turn roller2` | With `volts`, the load was too much for the motor and its current limit |
| `THE FEEDER SET THIS PACE` | The balls did not arrive any faster. The mechanism may do more: use `heap` |
| `fell or flew out somewhere else: piece 4 was gone at 1.0 s` | A ball left through a gap or over a wall. It says what the ball touched last, when, and where. The ball is taken away at once, and the run goes on without it |
| `a piece was squashed 23 mm on one side` | Real foam gets stiffer than that, so such a ball may slip through a gap here that would hold it on a robot |
| `TRIAL` | The grip and squash were made up. The rate is not a promise |

In your own code, `count(run)` gives the same as data: `verdict`, `jammed`, `stops`, `stuck`, `arch`, `lost`, `every_s`.
`run.touching(4, 2.0, 3.0)` says what piece 4 pressed on from 2 to 3 s, and how hard.

### What helps against an arch

This is what the demonstration indexer did, 16 balls at a time, with its rollers at 900 rpm and the floor at 1300.
**The grip and squash were made up**, and nobody has built it. The first row is for twelve sets of numbers. The rows
that say "of 40" are for the four hardest of them, for which the unchanged design jammed 3 times in 160. So 5 in 40 or
fewer may be luck. Only the big differences mean something.

| Change | Heaps that jammed |
|---|---|
| None | 5 of 240 |
| The floor rollers stand still | 20 of 24 |
| Two floor rollers in place of three | 36 of 40 |
| The floor slopes 34 degrees in place of 29 | 11 of 40 |
| The floor slopes 24 degrees | 4 of 40 |
| The front wall leans 25 degrees over the heap in place of 15 | 5 of 40 |
| The front wall stands upright | 3 of 40 |
| Hopper 80 mm shorter, or 80 mm longer | 0 of 40 each |
| All rollers at half the speed | 2 of 40 |
| All rollers at 1.7 times the speed | 0 of 40 |
| One lane and 8 balls | 1 of 40 |
| Three lanes and 24 balls | 0 of 24 |

- **Drive the floor** under the entrance. This matters most by far. The balls that hold up an arch must stand on
  something still, and here they do not.
- **A steeper floor is not better.** It pushes the balls harder into the narrow place.
- **Let the last ball touch a wheel everywhere.** With three wheels close together in the middle of each lane, a ball
  between two lanes stopped in the channel. `longest_spacing(..., beside=...)` allows for that.
- **A still wall must grip too.** `grip_needed(...)` gives the friction that the wall needs, or a ball spins on the spot
  between two rollers. Rollers closer together need less of it.
- **Plan a way out of a jam** in the robot's program. Five of the jams were run again, with all rollers turning back for
  0.3 s each time that no ball had come out for 0.8 s. Four came loose and one did not. This was a separate trial:
  `Scene` cannot turn rollers back.

The first row holds for a grip of the wheels from 0.4 to 1.4, of the walls from 0.15 to 0.6, between balls from 0.15 to
0.8, and a squash of 5 to 20 mm at 30 N. The balls came out at 4 to 12 a second, most often near 9. Outside that range
it was worse: 11 of 54 heaps jammed, and 5 of 6 when the balls were very soft, 30 mm at 30 N. So
**measure the squash and the grip first**: they decide whether this layout suits your balls.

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
