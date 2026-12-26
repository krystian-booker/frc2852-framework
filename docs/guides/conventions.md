# Conventions

## Units and axes

Everything inside is **mm, kg, N, N-m, degrees, rpm and seconds**. Write inches as `inch(1.5)` and pounds as
`lb(12)`, from `frccad.units`. A parameter in any other unit has the unit in its name, as in `speed_m_s`.

Robot axes: **+X forward, +Y left, +Z up**. The origin is on the floor under the middle of the frame. Put the
lowest point of the wheels at z = 0, because the rules and the stability checks measure from there.

## Frames

A `Frame` is a place and a direction. `Frame.at(x, y, z)` moves without turning. `Frame.looking(origin, "+Y", "+X")`
points its Z axis along +Y and its X axis along +X. `.shifted(x=, y=, z=)` moves along the frame's own axes, and
`.turned(deg)` spins it about its own Z axis.

## Parts and interfaces

A part has named **interfaces**: places where something can join it. `print(part.interfaces().keys())` lists
them, and `frc-cad inspect <design> <part>` shows them with sizes.

- A **face** (`top`, `bottom`, `mount`) points its Z axis out of the material.
- A **shaft or bore** (`axis`, `bore`, `output`) runs along Z. `start` and `end` are the ends.
- `RectTube` lies along +X from x = 0, centred on the X axis. `Plate` lies from z = 0 to its thickness.
- Points on a plate are the same X on both faces. Y reads mirrored on `bottom`.

## Joining parts

```python
from frccad.core.assembly import Assembly, Joint
from frccad.core.frames import Frame
from frccad.parts.bearings import half_hex_bearing
from frccad.parts.stock import HexShaft, Plate

unit = Assembly("example")
plate = Plate(thickness=6.35, size=(80, 80))
bearing = half_hex_bearing()
plate.drill("top", 0, 0, bearing.housing_hole(), reason="bearing")
side = unit.add(plate, "side", at=Frame.identity())  # the first part gets a fixed place
seat = unit.add(bearing, "bearing")
unit.mount(seat["mount"], side["top"])  # two faces meet, looking at each other
shaft = unit.add(HexShaft(length=120), "shaft")
unit.on_shaft(shaft["axis"], seat["bore"], at=-60, joint=Joint("spin", "revolute", 0, 360))  # on one line
```

**The first join places a part. Every later join on it is a claim that gets checked.** Nothing is moved to make
a claim true, so a bearing drilled 0.5 mm off is reported and not hidden. Join both bearings of a shaft.

`contact` says what happens where two parts meet:

| Value | Meaning |
|---|---|
| `"touch"` | The faces meet. This is the default. |
| `"press"`, `"thread"`, `"mesh"`, `"compress"` | A small overlap is intended: a press fit, a thread, gear teeth, soft material. |
| `"clear"` | They do **not** touch. The join gives a position only. |

## Things that move

`Joint(name, "revolute", lower, upper)` turns in degrees; `"prismatic"` slides in mm. Put the joint on the join
that places the moving part. For a turning shaft that is the join with its first bearing. A joint inside a
subassembly is called `"arm/wrist"`.

Name the poses that matter: `robot.configure("starting", deploy=0)`. The checks look at every named pose, and
the motion checks look between them. Three names have a meaning to the season rules: `starting`, `driving` and
`extended`. `home` is every joint at its own home value and cannot be redefined.

## Tags

`assembly.add(part, name, tags={...})`: `load` is what a motor is meant to turn, `idle` is a wheel that carries no
power, `dead-axle` is a shaft that does not turn, `removable` is something people take out in the pit, such as the
battery, and `retained` is held in a way that the checks cannot see. Say what holds it after a colon:
`tags={"retained: two cable ties"}`. The report repeats it, so that somebody looks at it on the robot.
The tag ties that one part to the thing it was put on, and nothing else. On an assembly it speaks only for the part by
which the assembly is mounted.

A hole whose reason starts with "open" is empty on purpose: `plate.drill("top", 0, 0, 5, reason="open: zip tie")`.

## Shared parts and names

Two nodes that use one part object are one drawing, made twice. A hole drilled in one appears in both. Give
every part the team makes a `part_id`, such as `INT-003`: it names the drawing, the job card and the QR code.
