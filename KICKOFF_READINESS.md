# Kickoff readiness

**Answer today, 2026-12-26: ready to design with. Not yet proven in the shop.** Twice an agent that knew nothing about
this project got an invented game as a manual. Both times it designed a new mechanism on the team's drivetrain, checked
it, and wrote the shop papers. No part has been cut from those papers yet, so a mentor must read them before a student does.

A row in the first table is *shown* when one of those agents did it. *Works* means that our own tests or demonstrations
do it, which is less.

## Must work at Kickoff

| An agent must be able to | State | How we know |
|---|---|---|
| Understand what this team can make | Shown | It used only the team's motors, stock and tools. Checks refuse other methods |
| Find real parts | Shown | `frc-cad components search`; 337 components, each number with source and status |
| Make a complete MK4i drivetrain | Shown | `drive_base`, and `demo_drivetrain` with battery, wiring and bumpers |
| Design a new powered mechanism | Shown | An arm with a driven claw that hangs hoops on two heights of peg, from no example of its kind |
| Join the mechanism to the drivetrain | Shown | The same robot, with a contract between arm and drivetrain. Also `demo_robot` |
| Look at the robot | Shown | `frc-cad render`, `frc-cad viewer`. Measure in the viewer checks a drawing. Drill from the drill guide |
| Check it, and learn something from the result | Shown | 107 checks. `designs/defects/` has 20 designs with a planted fault |
| Correct what the checks find | Shown | Its robot ended with 0 errors, and it explained each warning |
| Write a complete list of parts to buy and cut | Shown | `frc-cad bom` |
| Write the shop documents | Shown | `frc-cad package`: job cards, drawings, templates, drill guides, assembly sheets |
| Export STEP | Shown | `frc-cad export`; the file is read back and compared |
| Open the robot in the viewer | Shown | `frc-cad viewer` |
| Load a new season's rules and field | Shown with invented games | `docs/guides/season-updates.md`. The real manual will be longer and less tidy |

## Also needed at Kickoff, from section 25 of the brief

| What | State |
|---|---|
| Choose parts with the team's inventory in mind | Works. The inventory file holds only what the team has told us |
| Set up a MAXPlanetary, with its load limits | Works |
| Choose belts and pulleys | Works, also for holes that are drilled by hand. Nobody has built the idler that tightens a belt |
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
