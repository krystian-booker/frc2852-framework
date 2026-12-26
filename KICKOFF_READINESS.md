# Kickoff readiness

**Answer today, 2026-12-26: not ready yet.** Most of it works, but the whole robot and the test with a new agent are missing.

The brief says that the framework is ready when an agent that knows nothing about this project can do everything in the
first table. A row is *shown* only when a new agent has really done it. *Works* means that our own tests or demonstrations
do it, which is less.

## Must work at Kickoff

| An agent must be able to | State | How we know |
|---|---|---|
| Understand what this team can make | Works | `team/profile.yaml`, `docs/guides/designing.md`, and checks that refuse other methods |
| Find real parts | Works | `frc-cad components search`; 335 components, each number with source and status |
| Make a complete MK4i drivetrain | Partly | `drive_base` works. Demonstration D is being finished |
| Design a new powered mechanism | Works | `demo_roller` and `demo_intake`. More examples are being written |
| Join the mechanism to the drivetrain | **Not shown** | Demonstration E is not started |
| Look at the robot | Works | `frc-cad render`, `frc-cad viewer` |
| Check it, and learn something from the result | Works | 97 checks. 90 of them find a planted fault in our tests. The other 7 only give information, or list what a person must judge |
| Correct what the checks find | Works | Done many times while the demonstrations were made |
| Write a complete list of parts to buy and cut | Works for one mechanism | `frc-cad bom` |
| Write the shop documents | Works for one mechanism | `frc-cad package`: job card, drawing, template, drill guides |
| Export STEP | Works | `frc-cad export`; the file is read back and compared |
| Open the robot in the viewer | Works for one mechanism | `frc-cad viewer` |
| Load a new season's rules and field | Works for 2025 and 2026 | `docs/guides/season-updates.md`. A person has not compared them with the manual |

## Also needed at Kickoff, from section 25 of the brief

| What | State |
|---|---|
| Choose parts with the team's inventory in mind | Works |
| Set up a MAXPlanetary, with its load limits | Works |
| Choose belts and pulleys | Works |
| Choose fasteners | Works |
| Rollers from parameters | Works |
| Drill guides | Works on the computer. **None has been printed** |
| Paper templates | Works. Not yet printed and measured |
| Packages that a student can follow | Works. **No student has tried one** |

## May continue in the season

- Judging designs in simulation. Until it has been compared with a real mechanism, it can compare two designs at most.
- More mechanisms, more parts, better numbers.
- Strength of plates, tubes and printed parts.
- Nicer pictures and a richer viewer.

## What people must do

1. **Before January 9, 2027 at noon Eastern: make the repository public**, finished or not. Rule R303 allows earlier
   work only if it was published before Kickoff.
2. Print one drill guide, drill scrap and measure it.
3. Answer what `uv run frc-cad doctor` lists.
4. At Kickoff: follow `docs/guides/season-updates.md`, with a second person comparing every number.
