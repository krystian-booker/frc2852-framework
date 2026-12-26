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
- Two wheels on a shaft push back as one while less than about 4 mm of air is between them. From about 10 mm of air on,
  each pushes back with a spring of its own, as if each had been measured alone, and a 150 mm ball that rests on both
  sinks in about half as far. If your ball always touches two such wheels at once, do test 2 below on a pair of them.
  Then give each wheel twice the `mm` that you found, less half of the `mm` of test 1.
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

`Measured` is in `frccad.sim.scene`, and `date` is in Python's own `datetime`. A line of text is refused, and so is a
day that is still to come. With `measured_by=NOT_MEASURED` every result says `TRIAL`. The program cannot know whether
you really measured, so use `NOT_MEASURED` for every number that you looked up, assumed or made up.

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
  higher than the exit. The gate may stand clear of the parts: put it where a goal is, and a shot through it counts.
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
    surfaces={"*/wheel*": grippy, "*/drum*": grippy, "*": Surface(friction=0.35)},
    measured_by=NOT_MEASURED,
)
low, high = (-540, -160, 560), (-90, 160, 1300)  # two corners of a box in the air over the hopper
for floor_rpm in (-1300, 0):  # as designed, and with the floor and the front wall standing still
    for seed in (1, 2, 3):
        scene = Scene(
            mechanism=model,
            feel=feel,
            pieces=heap(game_piece(2026, "FUEL"), low=low, high=high, count=16, seed=seed),
            obstacles=fence(low, high),  # walls round that box, so that no ball falls beside the hopper
            speeds={"roller2/shaft": 900, "floor6/shaft": floor_rpm},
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
2. **`speeds`**: `print(model.describe())` lists what turns, and what follows what. Rollers under the balls turn the
   other way from rollers above them, or they carry the balls back.
3. **`exit`**: a point on the middle of the way out, and the direction the balls go.
4. **`surfaces`**: one line for each kind of thing that grips. Check them with `print(scene.grips())`.

**Use at least as many balls as the hopper will really hold.** The first version of this design emptied 38 of 40 heaps
of 16 balls, and its notes said so. With 32 balls only 26 of 40 did, and nobody had tried. This hopper holds only about
16: the fence kept the others above its edge. So 32 is a harder test than the robot will ever see, and not a number of
balls that it carries. To see how many yours holds, draw a run with all rollers standing still, and count the balls
below the edge.

Then change one thing at a time in the *mechanism*, and run all the starts again. Do not change the grip until it
works: the real balls will not follow.

### Slow or jammed?

A ball that stands still and a ball between slow rollers need different repairs. Both cost the same thing, which is
time: the next ball in the row can come only when the one before it has got on by its own size. So the simulation
measures one time for every ball at every place: **how long it needed there to get on by its own size, while no other
ball was in its way**. It then lists the places that took the most time.

The result starts with one of these:

| First words | What happened | What to look at |
|---|---|---|
| `JAMMED` | A ball got nowhere until the end, and nothing else got on | What holds that ball: an arch, a still wall, or a roller that slips on it |
| `SLOW IN PLACES` | At some place a ball needed 1 s or more | The list of places |
| `NOT FINISHED` | Balls were still coming when the time was over | Give `simulate` more seconds |
| Only `16 of 16 pieces came through` | They all came, and no ball needed 1 s anywhere | The rate, against that of another layout |

**How it chooses them.** It says `JAMMED` when a ball with nothing before it got nowhere until the end, and no other ball
got on or came out. It says `SLOW IN PLACES` when any ball needed 1 s or more at any place, whether it stood there or
only crept. Otherwise it says `NOT FINISHED` or no word at all, and still tells you how long the slowest place took.

**Slow in places** looks like this. In this lane one roller is missing in the middle, so each ball stands there until the
next one pushes it on:

```text
SLOW IN PLACES: 5 of 7 pieces came through when the 17 s were over. 5 in 17 s is 0.3 a second. Run it for longer
left behind: 2 inside
where pieces needed the longest to get on by their own size with nothing before them. First all that time, shared by the pieces that came so far:
  2.3 s a piece: 5 of 6 stood at x=97, y=0, z=115 and needed 3.0 s each. Piece 5, from 13.4 to 15.4 s: roller2 (under 1 N) moved against it; it pressed on wall (4 N)
  0.21 s a piece: 1 of 5 crept from x=-74, y=0, z=53 to x=392, y=0, z=216 and needed 1.1 s. Piece 0, from 1.3 to 2.3 s at x=164, y=0, z=132: roller3 (38 N) moved against it; it pressed on wall (61 N)
longest wait for the next one: 3.00 s, from 8.5 to 11.5 s
look at the first place: contact_sheet(run.picture(robot, at=15.3), Path("out/jam.png"), section="y")
```

Read each line of the list from the left:

1. **`2.3 s a piece`** is all the time that balls needed at this place, shared by the balls that came this far. The list
   is in the order of this number. One ball that stands for 8 s while 15 others roll past costs 0.5 s a piece. Slow
   rollers that hold up every ball for 1.1 s cost 1.1 s a piece.
2. **`5 of 6 stood`**: they spent most of that time on one spot. `crept` means that they kept moving, and `went` that at
   least half of them needed less than 1 s. `kept coming back` is a ball that left the place and returned, as when balls
   go round and round before the entrance.
3. **Where.** `x`, `y` and `z` are robot coordinates in mm. For balls that kept moving, it is the whole stretch on which
   they were so slow.
4. **`needed 3.0 s each`**: while it is so, each row of balls gives at most one ball in that time. If the ball stood until
   the next one pushed it on, as here, the time comes from the feeder: feed faster to see what the place can do. It is a
   fault all the same, because the last ball stays there.
5. **What the slowest of them touched.** `No moving part touched it` means that no roller reached it there.

In the next lane no ball stands still anywhere, so looking for a jam would waste your time:

```text
SLOW IN PLACES: 3 of 12 pieces came through when the 10.5 s were over. 3 in 10.5 s is 0.3 a second. Run it for longer
left behind: 2 inside, and 7 never found room to start
where pieces needed the longest to get on by their own size with nothing before them. First all that time, shared by the pieces that came so far:
  2.1 s a piece: 3 of 3 crept from x=-21, y=1, z=76 to x=303, y=1, z=75 and needed 2.1 s each. Piece 0, from 1.3 to 3.4 s at x=143, y=1, z=70: roller3 (14 N) moved against it; it pressed on wall (28 N)
longest wait for the next one: 2.14 s, from 4.7 to 6.8 s
look at the first place: contact_sheet(run.picture(robot, at=3.3), Path("out/jam.png"), section="y")
```

Compare the time with what the rollers should give. A ball between a roller and a still wall gets on at half the speed of
the roller's surface, so it needs `120 x ball diameter / (3.14 x wheel diameter x rpm)` seconds for its own size:

- **About the same**: the rollers turn too slowly. This is the case above: a 150 mm ball on 50.8 mm wheels at 60 rpm needs
  1.9 s.
- **Much longer**: the rollers slip. Give them more grip or squeeze, or put them closer together.

Then compare it with the `longest wait for the next one`. If that is much longer than any time in the list, the balls had
to wait for something that is not one place. They may go round and round before the entrance, or come too late from
the feeder. Look at pictures of that time.

**To find out what your real robot does**, film it from the side in slow motion. Look along the whole way for a ball that
stands or creeps with nothing before it, and not only at the one that is next to come out. A counter of balls per second
cannot tell you where the time goes.

What it cannot tell:

- **How much you gain.** The list says where time goes. A slow place in the hopper costs nothing while the balls before it
  still queue at a slower one. Change one thing, and run it again.
- **Which slow place matters.** Read how many balls it names. One ball of 32 that needed 1.1 s is a warning about that
  place. It is not the reason why an indexer gives one ball every 2 s, and its first number is small.
- **What happens after the end.** A ball that then gets on by less than a tenth of its size in a second looks the same as
  one that is stuck, and a stuck one may come loose later. It counts as jammed only when it needed at least 1.5 times as
  long as the others did at the same place. In doubt, give `simulate` more seconds.
- The limit of 1 s is our choice. A place where every ball needs 0.9 s gives no word, but it is in the list.
- Of two slow places less than a ball and a quarter apart, it may name only the slower one.
- It was tried with balls only. Long pieces that lie side by side may count as being in each other's way.

**A jam** looks like this, in the indexer below. Three balls are wedged between its two side plates:

```text
JAMMED: 20 of 32 pieces came through, and then nothing for the last 6.6 s. 20 in 9.8 s is 2.0 a second
left behind: 12 inside (12 of them got nowhere)
piece 15 stood still for 7.9 s, with its middle at x=-88, y=92, z=311. roller1/wheel2 (18 N), front1/drum1_sleeve (5 N), roller1/wheel1 (2 N) moved against it; it pressed on piece 22 (32 N), left_side (21 N), piece 23 (3 N)
piece 22 stood still for 7.7 s, with its middle at x=-193, y=28, z=273. floor3/drum1_sleeve (9 N) moved against it; it pressed on piece 15 (32 N), piece 24 (19 N), piece 18 (6 N)
piece 24 stood still for 7.5 s, with its middle at x=-256, y=-90, z=306. floor5/drum1_sleeve (9 N), floor4/drum1_sleeve (8 N) moved against it; it pressed on piece 22 (19 N), right_side (14 N), piece 29 (5 N)
the hardest row: left_side > piece 15 > piece 22 > piece 24 > right_side, each pressing with 14 N or more. Its two ends stand still. Where it lies across the way it is an arch: make one end move, or the way wider
look where they stopped: contact_sheet(run.picture(robot, at=9.8), Path("out/jam.png"), section="y")
```

Read it from the top:

1. **Where.** The first piece in the list has the least way to go, so the others wait for it. Draw the picture that the
   text asks for. `x`, `y` and `z` are robot coordinates in mm.
2. **What moves against it.** With a roller there, the roller slips: it needs more grip, more squeeze, or less that
   holds the ball back. With `No moving part touched it`, the ball lies in a place that no roller reaches.
3. **What it presses on.** A still wall with many newtons holds it back.
4. **The hardest row.** In an arch the balls press on each other in a row, from one still part to another, and there is
   an empty space below them. The row that is named presses the hardest. It may also lie along the way instead of
   across it, so look at the picture before you change anything.

The newtons hold only for the grip and squash that went in. With made-up numbers, use the places and the order.

Other words to look for:

| It says | It means |
|---|---|
| `nothing ever came out` | Look at the direction of the rollers and of `exit` first. If those are right, go to the places in the list |
| `15 of 16` | The last ball has nothing behind it to push it. Look for a place where no roller touches it |
| `That was at the end, while others still got on` | A ball was stuck, but in another row or behind it balls still moved. A longer run shows whether they stop too |
| `nothing came out for the last 5.1 s, but the pieces still moved` | They may go round and round, and then a longer run does not help. Look at the pictures |
| `the motor could not turn roller2` | With `volts`, the load was too much for the motor and its current limit |
| `THE FEEDER SET THIS PACE` | The balls did not arrive any faster. The mechanism may do more: use `heap` |
| `fell or flew out somewhere else: piece 4 was gone at 1.0 s` | A ball left through a gap or over a wall. It says what the ball touched last, when, and where. The ball is taken away at once, and the run goes on without it |
| `a piece was squashed 23 mm on one side` | Real foam gets stiffer than that, so such a ball may slip through a gap here that would hold it on a robot |
| `TRIAL` | The grip and squash were made up. The rate is not a promise |

In your own code, `count(run)` gives the same as data: `verdict`, `jammed`, `places`, `stuck`, `arch`, `lost`,
`longest_wait_s`. `slow` holds only those `places` where a ball needed 1 s or more. Each place has a `share_s`, a
`usual_s` and its `steps`, one for each ball: `needed_s`, `stood`, `at`, `touching`. `journeys(run)` in
`frccad.sim.journey` gives what each ball did, moment by moment. `run.touching(4, 2.0, 3.0)` says what piece 4 pressed on
from 2 to 3 s, and how hard.

### What helps against an arch

This is what the demonstration indexer did with two lanes, its channel at 900 rpm and its floor at 1300. **The grip and
squash were made up**, and nobody has built it. Each number is how many heaps did *not* come out completely, because
they jammed, lost a ball, or were not done after 6, 8 and 10 s. "Of 40" is five sets of made-up numbers with eight
starts each. A few heaps more or less may be luck: only a big difference in a row means something.

The first row is this design as it is. All others were run with the first floor roller 6 mm nearer to the channel, and
the first front roller 11 mm higher. In that layout the first row was 0 of 40, 0 of 120 and 2 of 120.

This hopper holds about 16 balls, of which some stick out over the edge. The heaps of 24 and 32 stood between walls that
only the simulation has, as a harder test. **It does not carry 32 balls.**

| Two lanes, hopper 20 in high | 16 balls | 24 balls | 32 balls |
|---|---|---|---|
| **As it is now**: six floor rollers 2.5 in apart, and three in the front wall that move up | **0 of 40** | **1 of 120** | **0 of 120** |
| The first version: three floor rollers 3.1 in apart, still front wall | 2 of 40 | 5 of 40 | 14 of 40 |
| Six floor rollers 2.5 in apart, still front wall | 0 of 40 | 1 of 40 | 4 of 40 |
| Three floor rollers in place of six | 0 of 40 | 3 of 40 | 4 of 40 |
| Two rollers in the front wall in place of three | 0 of 40 | 1 of 120 | 6 of 120 |
| The front rollers stand still, the floor turns | 0 of 40 | not run | 3 of 40 |
| The floor stands still, the front rollers turn | 2 of 40 | not run | 14 of 40 |
| Both stand still | 40 of 40 | not run | 40 of 40 |
| The front rollers turn the other way, so they press the heap down | 29 of 40 | not run | 33 of 40 |
| Five floor rollers 3.1 in apart in place of six at 2.5 in | 1 of 40 | not run | 6 of 40 |
| The floor slopes 34 degrees in place of 29 | 0 of 40 | not run | 6 of 40 |
| The floor slopes 24 degrees | 0 of 40 | not run | 1 of 40 |
| The front wall leans 25 degrees over the heap in place of 15 | 0 of 40 | not run | 5 of 40 |
| Hopper 80 mm longer | 0 of 40 | not run | 1 of 40 |
| All rollers at half the speed | 4 of 40 | not run | 6 of 40 |
| All rollers at 1.7 times the speed | 0 of 40 | not run | 3 of 40 |

| As it is now, in another size | It holds about | Heaps that did not come out |
|---|---|---|
| Hopper 28 in high in place of 20 in | 26 balls | 0 of 40 with 32 balls, 1 of 40 with 40 balls |
| One lane | 8 balls | 0 of 40 with 8 balls, 1 of 40 with 12, 1 of 40 with 16 |
| Three lanes | 24 balls | 0 of 40 with 24 balls, 0 of 40 with 36 |

"It holds" counts the balls that lie with their middle below the top edge of the side plates, when all rollers stand
still. Up to a quarter of them stick out over it.

- **Drive the floor**, all the way under the heap and not only at the entrance. This matters most by far. An arch must
  stand on something still.
- **Drive the front wall too, upward.** It keeps the flow even: of the heaps that emptied, 0 in 279 had a wait of over
  1 s between two balls, against 8 in 115 with a still wall. Check the direction before the first test. The other way
  is far worse than no rollers at all.
- **Keep the rollers close together.** At 3.1 in apart, 7 balls in 80 heaps were drawn through between two of them. Real
  foam gets stiffer than the model, so on a robot such a ball may stick there instead.
- **A steeper floor is not better.** It pushes the balls harder into the narrow place.
- **What is left are the side plates.** They stand still, and now and then three balls wedge between them, as in the jam
  above. With three lanes that did not happen in 80 heaps.
- **Let the last ball touch a wheel everywhere.** With three wheels close together in the middle of each lane, a ball
  between two lanes stopped in the channel. `longest_spacing(..., beside=...)` allows for that.
- **A still wall must grip too.** `grip_needed(...)` gives the friction that the wall needs, or a ball spins on the spot
  between two rollers. Rollers closer together need less of it.
- **Plan a way out of a jam** in the robot's program. Five jams of the first version were run again, with all rollers
  turning back for 0.3 s each time that no ball had come out for 0.8 s. Four came loose and one did not. This was a
  separate trial: `Scene` cannot turn rollers back.

The five sets of numbers have a grip of the wheels from 0.4 to 1.4, of the walls from 0.15 to 0.6, between balls from
0.15 to 0.8, and a squash of 10 or 20 mm at 30 N. The balls came out at 6 to 12 a second, most often near 9.5. Five
more sets lay outside that range: wheels at 0.25, walls at 0.8, balls at 1.0, and a squash of 5 or 30 mm. With those,
0 of 40 heaps of 16 and 1 of 40 heaps of 32 did not come out. That is a good sign for this layout, and no promise for
yours: **measure the squash and the grip first**.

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
