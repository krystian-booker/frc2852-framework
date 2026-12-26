# Known issues and limits

What to keep in mind before you trust a result. `VALIDATION_COVERAGE.md` has the limits of each check, and
`uv run frc-cad doctor` lists what is assumed about the team's tools.

## Nothing has been compared with metal yet

Every test compares code with published numbers, with hand calculations or with other code. **No part from this
framework has been made.** Drill scrap with the first drill guide and measure it. Print one bearing hole before
printing ten. Compare the first assembled mechanism with its report, and write the differences here.

Everything has run on one computer, a Mac. GitHub is set up to run the tests on Linux, macOS and Windows, but nobody
has looked at those results yet.

## Season rules

- **2026**: written from the manual and its Team Updates, but no person has compared the package with the manual. Reports
  say so, and stay "not checked", until somebody signs `baseline.review` in `seasons/2026/amendments.yaml`.
- **2027**: only our planning estimates. They are not rules. Do not cut bumpers or frames from them.
  `docs/guides/season-updates.md` says what to do at Kickoff.

## Parts and numbers

- **REV publishes no rotor inertia** for its motors, so times to speed up are too short, and reports say so.
- **Gears have no load rating here, and RT25 belts have none from their maker.** Checks say "not checked".
- **A NEO in a MAXPlanetary without the input cartridge** needs its shaft cut to about 22 mm. That length is an estimate.
  Measure the depth before you cut, because a long shaft ruins the motor.
- **A Vortex on the SDS 16-tooth adapter**: the kit's screws reach 0.2525 in, and REV allows 0.25 in. Measure them, and
  check where the wires leave the adapter.
- **Two SPARK MAX behind one adapter board** cannot be judged yet. The rules allow only named boards.
- **Signal light**: it wants 12 V within 10 %, and SystemCore gives 10 V. Test the real pair.
- **Order numbers**: some West Coast Products pulleys and belts, and some The Thrifty Bot pulleys, have none in the
  catalog. The buying list says so. Look them up on the page before ordering.
- **Prices** were read in December 2026, and some are for clearance. SPARK Flex was out of stock on 2026-12-25.
- **Thirteen sources are copies on archive.org**, because the maker's page was gone or would not open.
- Sizes that nobody publishes, such as connector widths, are guesses in the drawing and are listed by `robot.representation`.

## Geometry and checks

- Many limits are our own estimates, such as the room a hand needs. The report calls those checks *heuristic*.
- Collisions that need two joints to move at once are warnings, not errors, because the software may prevent them.
  The warning gives the range of each joint, so that a programmer can write the interlock.
- `procurement.supply` knows only what the catalog said on the day that it was read.
- Bought parts are simple shapes. A clash of less than about 0.5 mm with one may not be real, and a missing bump may be.
- Plates, tubes and printed parts have no strength check.
- In the drivetrain the screws of the battery tray are the lowest thing on the robot.

## Drill guides

- A guide holds about 0.3 mm (assumed). A #10 clearance hole forgives 0.15 mm. The card warns where that matters.
- Some hole sizes have no drill bushing in the catalog. The card then says to mark those by hand.
- Print the card, drawing, template and guide of one part together. Do not mix them with older prints.
