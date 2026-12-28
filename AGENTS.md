# Start here

This repository lets you design FRC robots as Python code, from parts that are really for sale, and check them
the way an engineer would. It then writes the drawings, drill guides and lists that students build from.
People will cut metal from your output. A wrong part costs them days, so an honest "not known" is always better
than a guess.

## Set up

```sh
uv sync                      # Python 3.12 to 3.14 and all libraries
uv run frc-cad doctor        # checks this computer, and lists what we still only assume about the team
uv run frc-cad designs       # the designs in designs/, with their parameters
```

## The loop

1. **Read** `team/profile.yaml` (tools, stock, permitted motors) and, for a season, `seasons/<year>/`.
2. **Write** `designs/<name>.py` with a function `design(...)`. Start from the nearest demonstration, or from
   `uv run frc-cad new <name>`. Say what each mechanism carries, or nobody can judge its motor:
   `declare(robot, Carries(...))`, explained in `docs/guides/validation.md`.
3. **Check**: `uv run frc-cad validate <name>`. Fix what it says, and run it again.
4. **Look**: `uv run frc-cad render <name>`, then open the PNG. Do this every time. Checks cannot see that a
   mechanism is pointless, upside down, or does not reach the game piece.
5. **Prove that it does its job.** Write a test that moves the mechanism and puts the game piece in it.
6. **Deliver**: `uv run frc-cad bom <name>`, `uv run frc-cad package <name>`, `uv run frc-cad export <name>`.

Files go to `out/<name>/`, which Git ignores. Add `--json` to any command except `viewer` for data. Exit codes: 0 clear,
1 problems found, 2 the request was wrong, 3 nothing wrong was found but something could not be checked.

## Rules that do not bend

- **Never invent** a dimension, rating, part number or price. If the catalog does not have it, find a source
  and add it (`docs/guides/catalog.md`), or leave it unknown.
- **"Not checked" is not a pass.** Tell the person what is missing and who can find out.
- **Never quiet a check** by loosening it, deleting it, or writing `contact="clear"` on parts that touch.
- **Only the team's motors**: REV NEO Vortex, NEO and NEO 550, on SPARK Flex or SPARK MAX.
- **Only the team's tools**: saws, drills, a lathe and 3D printers. No CNC, laser, water jet, welding or bending.
- **Do not buy or reserve anything**, and do not edit counts in `team/inventory.csv` without being asked.
- **Do not commit manufacturer CAD.** `frc-cad components download` fetches it from the maker into `vendor_cad/`.

## A first design

```python
from frccad.core.assembly import Assembly
from frccad.core.frames import Frame
from frccad.generators.fastening import fasten
from frccad.parts.stock import Plate, RectTube
from frccad.units import inch


def design(length: float = inch(20)) -> Assembly:
    """A tube with a plate bolted on top."""
    robot = Assembly("first design")
    rail = robot.add(RectTube(length=length, name="Rail", part_id="X-001"), "rail", at=Frame.at(z=inch(3)))
    plate = Plate(thickness=inch(0.25), size=(inch(6), inch(3)), material="polycarbonate", part_id="X-002")
    top = robot.add(plate, "plate")
    robot.mount(top["bottom"], rail["top"].shifted(x=length / 2))  # places the plate
    holes = [(-inch(2), 0), (inch(2), 0)]
    fasten(robot, top["top"], [rail], points=holes, crush="sleeve")  # drills and bolts
    return robot
```

`fasten` looked through both parts, drilled them, and chose real screws, nuts, washers and sleeves.

## Where things are

| You want to | Look in |
|---|---|
| Copy a working mechanism | `designs/demo_*.py`, and `docs/guides/mechanisms.md` |
| Bolt a mechanism to the robot, or design one robot together | `docs/guides/integration.md` |
| Understand frames, joins, joints and names | `docs/guides/conventions.md` |
| Know what this team can make well | `docs/guides/designing.md` |
| Find a part, or add one | `uv run frc-cad components search <words>`, `docs/guides/catalog.md` |
| Know what the checks cover, and what they do not | `docs/guides/validation.md`, `VALIDATION_COVERAGE.md` |
| Use the command line | `docs/guides/command-line.md` |
| See what a real fault looks like in a report | `designs/defects/`, `docs/guides/defective-designs.md` |
| Simulate a mechanism with game pieces | `docs/guides/simulation.md` |
| Get unstuck | `docs/guides/troubleshooting.md`, `KNOWN_ISSUES.md` |
| Load a new season's rules | `docs/guides/season-updates.md` |
| Find a class or function | `docs/api.md` |
| Change the framework itself | `ARCHITECTURE.md`, `docs/guides/writing-code.md`, `DECISIONS.md` |

## Working with other agents

Several agents can design one robot at the same time. Agree on a contract first: one YAML file that gives each
subsystem its space, mass, motors and current, and the exact frame where it bolts to its neighbour. Then each
agent works in its own design file and checks it alone. See the example at the top of
`src/frccad/core/contracts.py`, and pass `Design(..., contract=..., subsystem=...)`.

## Before you say it is done

- `uv run frc-cad validate <name>` has no errors, and you can explain every warning and every "not checked".
- You have looked at pictures of every pose.
- `uv run frc-cad test`, `uv run ruff check .`, `uv run ruff format --check .` and `uv run pyright` are clean if
  you changed code.
- You have told the person what is assumed, what is unknown, and what they should measure.
