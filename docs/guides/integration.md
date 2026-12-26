# Putting a robot together

How to bolt a mechanism to the swerve drivetrain, and how several people or agents design one robot without
waiting for each other. The example is demonstration E, in `designs/demo_robot.py`: the drivetrain, an intake
that swings over the bumper, and a hopper for one row of balls.

```sh
uv run frc-cad validate demo_robot --set season=2026
uv run frc-cad render demo_robot --set season=2026 --pose extended --view iso
uv run frc-cad viewer demo_robot
```

## The order of work

1. **Write the contract**, before any part. It is one YAML file: `designs/demo_robot_contract.yaml`.
2. **Check it against itself.** `load_contract(path).conflicts()` finds spaces that overlap, a CAN id that is given
   twice, and budgets that add up to too much. This costs nothing yet.
3. **Design each subsystem alone**, as a function that returns an `Assembly` in its own file or section.
4. **Join them** in one more `Assembly`, and pass `Design(robot, contract=contract)`. Now every check looks at the
   whole robot, and the contract is measured on it.
5. **When a subsystem does not fit, change the contract first**, and tell the owners of the others. Then change the
   design. In the example, three boxes grew by a few millimetres after the first check. Later the frame became
   1/4 in shorter, so that it stays legal when the saw is a little off, and three boxes had to grow again.

## The contract

Give each subsystem a box for each pose, a mass, a current and its motors. Give each place where two of them meet
one exact frame and one hole pattern:

```yaml
mounts:
  intake_right:
    host: drivetrain            # Z points out of the host's material
    guest: intake
    at: [-0.125 in, -12.75 in, 2.75 in] # robot coordinates
    z: +Y
    x: +Z
    holes: {points: [[-10, -56], [-10, 56], [10, -56], [10, 56]], screw: 10-32}
```

- **Put the frame on the host's metal**, not on the guest. The host is what everybody can measure.
- **Read shared numbers from the contract** (`contract.value("frame_width")`), and place the mounts from it. In the
  example, `agreed(...)` exposes each mount where the contract puts it, so nobody types a position twice.
- **Use the names of the poses that the rules know**: `starting`, `driving` and `extended`.
- **Add a `keep_out` for hands and wires.** Here it is the place where the battery is unplugged. A keep-out counts at
  every pose. Only the boxes of `space` can have `poses`.

## Where there is room on the drivetrain

Measured on the frame of demonstration D, 27.25 in long and 27.5 in wide. X is forward, and the numbers are mm.

| Place | Interface | Free | What is next to it |
|---|---|---|---|
| Inside faces of the side rails | `right_inside`, `left_inside` | x from -69 to 69, the whole 2 in height | Gussets on top from x = 74. Bumper bolts at x = 90 |
| Top of the front rail | `front_top` | y from -125 to 125 | Bumper bolts cross the tube at y = 137. Modules from y = 159 |
| Top of the front crossmember | `crossmember_front_top` | y from 175 to 280, and the same on the right | The power panel between them, gussets outside |
| Front of the back crossmember | none: use the node's `left` face | y from -126 to -75 | The motors' wires on both sides |

Over the frame, the modules reach z = 173 and the battery z = 219. The battery's leads reach x = 166. Keep 200 mm
free above the battery, or make sure that what is there moves away.

Nothing can go on the outside of the rails: the bumpers are 6 mm away.

The power panel, Systemcore and the main wires do not have to be designed again. `generators.drive_wiring` puts them
on this drivetrain, also on a frame of another size, and `hub_channel(...)` is where the wire of your mechanism goes
into the hub.

## How large the frame can be

The rules limit the length of a string round the frame, and the number changes from year to year. In 2026 it was
110 in. Stay a little below it, because a saw and a drill guide are not perfect. `largest_frame` leaves 0.22 in free
for that and gives a size in steps of 1/4 in:

```python
from frccad.generators.drivetrain import largest_frame
from frccad.units import inch

length, width = largest_frame(inch(108))  # in mm: these are 26.75 in and 27 in
```

| Largest perimeter | Frame to build, length x width | Its string, with 0.22 in for the saw | Frame, belly pan, battery tray, bumpers | Power panel, Systemcore, main wires |
|---|---|---|---|---|
| 120 in | 29.75 x 30 in | 119.72 in | 0 errors | 0 errors |
| 116 in | 28.75 x 29 in | 115.72 in | 0 errors | 0 errors |
| 112 in | 27.75 x 28 in | 111.72 in | 0 errors | 0 errors |
| 110 in | 27.25 x 27.5 in | 109.72 in | 0 errors | 0 errors |
| 108 in | 26.75 x 27 in | 107.72 in | 0 errors | 0 errors |
| 106 in | 26.75 x 26 in | 105.72 in | 0 errors | 0 errors |
| 104 in | 26.75 x 25 in | 103.72 in | 0 errors | 0 errors |
| 100 in | 24.75 x 25 in | 99.72 in | 0 errors | does not fit |
| 96 in | 23.75 x 24 in | 95.72 in | 0 errors | does not fit |

`uv run python tests/test_frame_sizes.py` builds every frame again, runs all checks and prints the table. It takes about
a minute. It uses the rules of 2026 with this perimeter, and without R701, which asks for a roboRIO. "0 errors" does not
mean that there are no warnings, or that everything could be checked: validate your own robot.

- **Why 26.75 in long.** The battery lies along the robot, between the two crossmembers. That needs a frame 26.6 in
  long. So below 108 in the frame gets narrower, and not shorter.
- **Why not under 101.25 in.** From 23.75 in wide, the hub fits between the modules. That and 26.75 in of length make
  101 in. A smaller frame needs a plate and cables of your own, from `generators.electronics`. The hub still fits
  behind the back crossmember, but the battery lies across the robot, and its two leads may be 12 in long at most.
- **Longer than wide**, such as 30 x 24 in: everything fits, up to 36 in long. In a long frame the panel hangs free
  between the crossmembers: 11 in at 30 in, and 17 in at 36 in. Nobody has calculated how much it bends there, so
  press on it before you trust it.
- **Wider than long**, such as 24 x 30 in: the battery has no room along the robot, and `power_panel` refuses. Make the
  drivetrain 30 x 24 in and turn all of it, because a swerve drives the same in every direction:
  `robot.add(drive, "drive", at=Frame.identity().turned(90))`. That gives 0 errors too. The names turn with it: the
  `front` rail is then on the left of the robot, and `fl` is the module at the back left.
- **The CAN wires of demonstration D** need a frame 27.5 in wide or more. In a narrower one, take the panel and the
  main wires from `generators.drive_wiring`, and find a way of your own for the CAN wires.
- **Look at your battery first.** The drawing has both terminals at one end. EnerSys shows one at each end of a long
  side, and then one lead is about 13 in long, where 12 in is the most. This is so for every frame in the table. Lay
  the plug and both leads out on a real battery before you rivet the panel down.

## The holes for the swerve modules

SDS's own CAD file of the MK4i has 0.201 in holes for the six screws that hold a module. For the tube SDS gives no
number: it only says "10-32 clearance". We drill the rails 7/32 in. The screws go into threads in the module, so each
hole has to be right by itself. A 0.201 in hole may be 0.14 mm off, and a printed guide is good to 0.30 mm. A 7/32 in
hole may be 0.37 mm off.

- The screw heads do not touch the tube. They sit in the module's bottom plate. A spacer inside the tube, 3/8 in wide,
  covers the hole all round. `DECISIONS.md`, 11, has the numbers.
- A module can sit 0.37 mm to one side. So put a string round the real frame before the bumpers go on.
- 0.201 in would need holes that are drilled through the module's own bottom plate. SDS's CAD file shows no threads in
  it, but nobody on this team has tried that, or looked at a real one. Never drill through the threads of the main plate.

## Bolting it on

This is the whole idea, on a smaller part. A plate stands inside the right rail, on four screws into rivet nuts, so
it comes off with one hex key and no hand inside the tube.

```python
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.generators.drivetrain import swerve_drivetrain
from frccad.generators.fastening import fasten
from frccad.parts.stock import Plate
from frccad.units import inch

FLANGE = 0.7  # mm. A rivet nut's flange holds the plate off the tube. Estimated: measure one


def design() -> Assembly:
    robot = Assembly("a plate on a drivetrain")
    swerve = swerve_drivetrain(length=inch(27.25), width=inch(27.25), ratio="L2", motor="rev.neo-vortex")
    base = robot.add(swerve, "drivetrain", at=Frame.identity())

    arm = Assembly("camera arm")
    plate = Plate(thickness=inch(0.25), size=(inch(6), inch(5)), material="polycarbonate", part_id="EX-001")
    arm.expose("mount", arm.add(plate, "plate", at=Frame.identity())["bottom"].shifted(x=-inch(2)))
    guest = robot.add(arm, "camera_arm")

    # The middle of the rail: x of this interface runs back from the rail's front end, and up is its y.
    rail = base["right_inside"].shifted(x=inch(9.375))
    robot.mount(guest["mount"], rail, gap=FLANGE, turn=90)
    screws = [(-10, -40), (-10, 40), (10, -40), (10, 40)]
    fasten(robot, guest["mount"], [rail], points=screws, into="rivet_nut")
    return robot
```

Four things in it are easy to get wrong:

- **`fasten` works at the level where both sides can be seen.** Give it faces that each subsystem exposes, and not
  parts from the inside of one.
- **A screw goes through everything that you name in `through`.** A face, such as `base["right_inside"]`, names only
  the tube that it is on. The node of the whole drivetrain names every part of it that is in line.
- **Rivet nuts need the gap.** `fasten` refuses a plate that lies flat on the tube.
- **Each rail must be its own object.** `swerve_drivetrain` takes care of that. If two nodes share one `RectTube`,
  drilling one drills both.

`robot.mount` for the second side does not move anything. It is a claim that gets checked, so it finds a frame that
is not as wide as the intake.

## Poses

A joint inside a subsystem gets a longer name, so the robot repeats the poses:

```python
for pose, joints in intake.item.configurations.items():
    robot.configure(pose, **{f"intake/{joint}": angle for joint, angle in joints.items()})
```

The limits of the rules count at every moment, and not only in the named poses. The widest reach of an arm can be
half-way. `tests/test_demo_robot.py` steps through the swing for that reason.

The contract is checked on the way between poses too. A box with `poses: [moving]` is the space for the way, and not for
the named poses at its ends: list those as well, or leave `poses` out for a box that always counts.

## What came out

With `season=2026`:

| | Starting | Driving | Extended |
|---|---|---|---|
| Centre of gravity, mm (x, z) | 16, 188 | 76, 148 | 76, 146 |
| Tips over when braking at | 1.41 g | 1.39 g | 1.41 g |
| Height | 28.6 in | 28.6 in | 28.6 in |

- **Perimeter**: 109.5 in, where the rule allows 110. The rest is for saw cuts: see `perimeter_margin` in
  `generators.drivetrain`.
- **Mass**: at least 44.7 kg (98.5 lb), with bumpers and battery. 36 parts have no known mass, so the real robot is
  heavier.
- **Tipping**: with the arm half-way it tips at 1.25 g, and the wheels may brake at 1.3 g. Limit the acceleration in
  code while the arm moves.
- **One rule is broken, and we know why**: R701 of 2026 asks for a roboRIO, and this robot has Systemcore, which
  replaces it from 2027.
- **The ball**: a roller presses on it at every step from the floor to the inside of the frame. In the simulator,
  balls came to rest in the hopper for every grip, squash and speed that was tried. Nobody has measured those
  numbers on real FUEL.

## What we learned

- **Look for what is already there before you choose a place.** The mast of demonstration D stood where the intake
  folds. It moved behind the battery, and that was the largest change.
- **Fold it sideways in your head too.** The first arm was 7 mm wider than the frame when it was folded, because of
  the end of one shaft. A chain takes less room than the belt that was strong enough.
- **A gearbox can stand inside the plate that holds the shaft.** `drive.install(robot, turning, left["bottom"])` puts it
  there, and nothing sticks out towards the bumper.
- **Let a thing do two jobs.** The arm's side plates are also the sides of the hopper. The price is that the hopper
  is open while the arm is folded, so the robot starts with it empty.
- **Put it together in this order**: drivetrain, hopper, intake. The pivot's axle covers screws of the hopper.

## What is missing, and who can find out

| What | Who | How |
|---|---|---|
| Grip and squash of FUEL, and how hard a full row drags on the rollers | Students | A luggage scale and two boards: `docs/guides/simulation.md` |
| Height and squash of the real bumper, with its cloth on | Students | A ruler. More than 4 mm lower than drawn, and the rollers must come down too |
| Mass of the sleeves, pulleys, belts, rivet nuts, breaker, battery plug and strap | Anyone | A kitchen scale, then the catalog |
| Thickness of a rivet nut's flange | Anyone | Calipers. It is `FLANGE` in `designs/demo_intake.py` |
| Whether we can get silicone sleeve, and which round tube we have | Mentor | `team/profile.yaml` |
| Room for the plugs of the SPARK Flex and the radio | Students | Measure a plug with its wire |
| The way of the wires to the moving arm | Whoever wires it | A loop at the pivot, long enough at every angle. It is not drawn |
| Whether the season file says what the manual says | A person | Rule by rule, beside the manual: `docs/guides/season-updates.md` |

There is no indexer and no shooter on this robot. The hopper holds one row of three balls, and only the intake can
take them out again. `designs/demo_indexer.py` and `designs/demo_shooter.py` need the place where the battery is.
