# Known issues and limits

What to keep in mind before you trust a result. `VALIDATION_COVERAGE.md` has the limits of each check, and
`uv run frc-cad doctor` lists what is assumed about the team's tools.

## Nothing has been compared with metal yet

Every test compares code with published numbers, with hand calculations or with other code. **No part from this
framework has been made.** Drill scrap with the first drill guide and measure it. Print one bearing hole before
printing ten. Compare the first assembled mechanism with its report, and write the differences here.

Everything has run on one computer, a Mac. GitHub is set up to run the tests on Linux, macOS and Windows, but nobody
has seen a result yet, so take Windows and Linux as not tried. Look at the first run on the repository's Actions page.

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
- **REV does not publish where the screw holes of its roller hub and drum hub are.** Hold the hub on the tube and mark
  the holes through it. The job cards say this.
- **Not weighed**: silicone sleeves, most belts and pulleys, the straps of the battery, the main breaker and the SB50
  plug. A check that needs one of them says "not checked", or counts it as solid steel. A kitchen scale solves this.
- **The teeth of a sprocket**: a level arm needs its bolt holes in line with a tooth gap. All 14 REV #25 sprockets that we
  measured in REV's CAD have that. Hold a real one against the drawing before you drill.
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
- Plates, tubes and printed parts have no strength check. `power.*` checks judge motors, gearboxes, belts, chains and
  shafts, but only for a mechanism whose design says what it carries (`Carries`).
- Several numbers are our own choice and wait for somebody to confirm them: 0.22 in between the frame and the largest
  perimeter that the rules allow, how straight the saw cuts, and how well a guide holds a drill.
- A jam loads the chain of `demo_linkage` to 99 % of what it may carry, that of `demo_intake` to 96 %, and the belt of
  `demo_roller` to 91 %. Copy the method, not the margin.
- Nobody has built the printed cam for a chain (`ChainCam`) or the idler for a belt (`frccad.generators.idlers`). The
  cam will wear. How tight a belt has to be is not in the catalog.
- **Screws that shake loose**: lock washers are not shown to work (NASA RP-1228), and threadlocker cracks polycarbonate. The
  warning beside polycarbonate cannot be cleared with a part that the catalog has. Draw a line across each head and
  look at the lines before every match.
- `demo_robot` tips at about 1.2 g with its arm half-way. It carries one row of balls and has no indexer or shooter. The
  wires to the intake's motors are named in its notes and not drawn.
- A manual that is a text file and not a PDF is read only for rule numbers of one to three digits.
- **Nothing says how far an arm bends or twists.** An arm that is driven on one side twists, and a long plate sags. Drive
  both sides, or join them with a stiff tube, and try it with the load on.
- **No check asks whether a claw keeps its game piece** when it tilts or loses power. `docs/guides/mechanisms.md` has more.
- **Play is not compared with tolerance.** A pivot with 0.5 mm of play between parts that may each be 0.8 mm off can pass
  every inspection and still bind. Keep a shim in hand, and turn the end faces of shafts and spacers on the lathe.
- `fastening.access` asks whether a tool reaches a screw on the finished robot, not whether it did when the screw went in.
- The viewer counts every finding, and `validate` counts groups of equal ones, so the viewer's numbers are higher.
- **What the viewer does not do**: it cannot load the field, and it shows game pieces only when the design contains them.
  It measures distances and no angles. Some parts have the colour of their material and others a colour of their own, so
  a colour does not tell the material. Its exploded view moves parts away from the middle and does not follow the
  assembly order.
- **Where Measure takes something else than you may mean**: on the head of a screw that lies on a plate it can take a
  corner of the socket, and in the exploded view, now and then, a plain point in a hole. Isolate the part with the hole.
  The lines under the number always say what it took.
- `plan_drive` and `plan_pivot_drive` choose each drive by itself. Two equal drives can get #25 and #35 chain. For an arm
  that has to stay up, pass `current_limit_a=40`: without it, the first answer may need more current than a motor can take
  for long. They know only a drive on one side.
- There is no generator for a gripper. `tests/test_carry.py` and `docs/guides/mechanisms.md` show how to test one.
- In the drivetrain the screws of the battery tray are the lowest thing on the robot.
- **The battery's terminals are drawn in the wrong place.** The standard power panel has both at one end of the battery.
  EnerSys shows one at each end of a long side, without a dimension. Then one lead is about 13 in long, and WPILib allows
  12 in. Lay the plug and both leads out on a real battery before you rivet the panel down.

## Simulation

- **The grip and the squash of every game piece are invented** until somebody measures them. A simulated rate or number of
  jams compares two designs at most. It does not predict a robot.
- Nothing in it has been compared with a real mechanism. Last year's indexer will be the first.
- A flat belt that carries balls cannot be simulated. Rollers and wheels can.
- Heaps of balls can still jam now and then in `demo_indexer`. `docs/guides/simulation.md` has the counts.

## Shop papers

- **The demonstrations number their parts in the order of assembly**, so one more part moves the numbers after it. `package`
  moves the cards of numbers that are gone to `OLD-DO-NOT-MAKE`, and says when a number now has another part. It cannot
  collect paper from the shop. For a real robot, write a fixed `part_id` for each part once the first one is cut.
- Wires are listed with their size and way. No paper says which terminal goes on them, or which end is plus.

## Drill guides

- A guide holds about 0.3 mm (assumed). A #10 clearance hole forgives 0.15 mm. The card warns where that matters.
- A bolt pattern far from the edges of a plate is right in itself, but may be 0.8 to 1.4 mm from its place. Laying its
  guide on the line by eye adds more, which nobody has measured. Each card says how much a small slip moves the last hole.
- **No belt between two fixed shafts surely fits**: it allows 0.59 mm in all, and even one guide can put the shafts 0.6 to
  0.7 mm off. It needs an idler, and with ours the shafts can be up to about 7.5 in (190 mm) apart. Beside a motor or a
  gearbox start at about 5 in (125 mm), or the idler's pads can hit it: `package` does not notice that, and `validate`
  only where the idler is drawn. A chain fits if one guide drills the holes for both shafts, because the generators draw
  it 0.5 mm closer than exact, and it may then be 1.0 mm off either way. Of that, how close is too close is our estimate.
- **There is no idler for a chain that turns all the time**: the catalog has no sprocket that is known to turn on a bearing
  of its own. So a chain that is longer than one guide, or that has worn, has only a printed cam, on which it slides. Far
  apart the cam does not reach far enough either, and it needs a third shaft.
- **How near two shafts must be for one guide is only about right**: 7.5 in for a gearbox and a bearing in a row along a
  plate. Turned to the other side, or far from the edges of a large plate, it can be less. Only `frc-cad package` knows.
- In a long row of rollers each guide starts from a hole of the one before. Neighbours are right to 0.7 mm, but the last
  roller may be 2 mm from its place.
- No check looks at the drill chuck or the press head. Bring the drill down beside the clamps before you switch on.
- How far a clamp reaches is a number from a shop's page for one clamp (`clamp_reach_mm` in `team/profile.yaml`).
- Print the card, drawing, template and guide of one part together. Do not mix them with older prints.

## Assembly sheets

- `ASSEMBLY.pdf` finds an order in which each part can get to its place. It does not know what is easiest for a person,
  and nobody has put a mechanism together with it yet. Write on the sheet what you did in another order.
- Two rollers with rubber sleeves on one shaft: the sheet puts both sleeves on in one step, and one of them then has to
  go over the other roller. Put each sleeve on its own tube before the tubes go on the shaft.
- The sleeves for the bumper screws are listed on the bench, long before they are needed. They go in through the inside
  wall of the frame, so put them in when you put the bumpers on.
