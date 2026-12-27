# Making the parts

`frccad.fab` turns a part that you make (cut tube, plate, hex shaft, roller tube, spacer or sleeve) into what the
shop needs: printed drill guides, 1:1 paper templates, a dimensioned drawing, and a job card that a new student
can follow.

```python
from pathlib import Path
from frccad.core.interfaces import Hole
from frccad.fab import part_package
from frccad.parts.stock import RectTube
from frccad.units import inch

rail = RectTube(length=inch(18), part_id="INT-003", name="Intake support")
for x in (1, 2, 16):
    rail.drill("top", inch(x), 0, Hole(inch(0.257), for_fastener="10-32"), through="wall", reason="gusset")

package = part_package(rail, Path("out/parts"), quantity=2)
print(package.index)  # out/parts/INT-003/INT-003.pdf, the job card
print(package.notes)  # what is wrong, tight or not checked: read these
```

Run it inside the repository, so that the team profile is found.

## A whole design

`frc-cad package <design>` does this for every made part and writes to `out/<design>/shop/`. In Python it is
`part_packages(robot, Path("out/parts"), workers=4)`. Print two papers first:

| Paper | What it answers |
|---|---|
| `READ-FIRST.pdf` | Every part with its picture, number, quantity and machines, and which part must be finished before it. Then the current limits to set in the robot code, what the design says to do, and the parts that nobody should make yet |
| `ASSEMBLY.pdf` | How the robot goes together: what to collect, then pictures of each step with shop numbers, screws and reasons |

- The software finds the order of assembly itself: it takes the robot apart with straight pulls, and turns that
  round. **Nobody has tried it with real parts.** A mentor should read it before students start. Where no order
  was found, the sheet says so and shows those parts together.
- A sentence is on the sheet only when the solids prove it: what a screw goes through in order, the end from which
  a part slides on, what a part touches when it goes on. Left, right, front and back are those of the robot.
  Where the software cannot know, the sheet says "ask a mentor". A test measures every sentence of every
  demonstration again.
- A sentence proves that the parts fit that way, not that the way is easy. Loose sleeves and the plugs of a tube
  are put into it on the bench, before it goes on.
- "Not fastened to the rest" at the end of a step lists what no screw or rivet joins to the main piece yet. Hold it
  or put something under it. The list is only about that step: it does not say when the part gets its screws.
- "No screw or rivet holds arm" stands in the step in which a whole subassembly goes on that only sits on something, such
  as an arm on its axle. Smaller parts of that kind, such as a wheel on its shaft, are not named, and can slide off too.
- The order knows rigid parts only. A belt or a wire that you must bend, and a tool that must reach a screw, are
  yours to think about.
- Changed settings, such as `length=12in`, are printed on the cards, on both papers and on every list.
- Cards are made in several processes at once, and the terminal says how far it is. A second run is quick when
  nothing changed.

Some rules for the parts:

- A mirrored part gets its own package, such as `INT-003-M`. Do not make it from the drawing of the other hand.
- Bought and printed parts get none. Write the STL files of printed parts with `frc-cad export --to stl`.
- A part that fails does not stop the others. At the end `PackagesError` says what is wrong with each part that
  has no package (`.failed`), and holds the packages that were written (`.packages`).
- A part whose size is only an estimate gets no card. Its class has a field `estimate=True`, as `BumperBoard`
  does, or its name says `DO NOT CUT`. `READ-FIRST.pdf` and the cut list name it as a part to settle first.
- A made part can have lines for its own card, under "What the designer says about this part". Give its class a method:
  `def shop_notes(self) -> list[str]`. For a whole design use `robot.notes.append("...")`.
- An electrical part is never a drill template. Mark its holes with a pen, take it away, and then drill.
- The hubs of a roller tube are screwed through holes that no maker gives a place for. So the card says to mark
  them from the hubs, and with which screws. In a winch drum these are shorter than those in the hub's kit.

## One part

| In the folder | What it is |
|---|---|
| `INT-003.pdf` | The job card: where the part sits, stock, tools, steps with pictures, checklist, safety, QR code, and a hole table that says what each hole is for |
| `INT-003-drawing.pdf` | Views, dimensions from the datum end, hole table, what the shop can hold |
| `INT-003-template.pdf` | Full-size paper template on Letter. Round parts have none |
| `INT-003-top-start.stl` | A drill guide, already turned the way it should be printed |
| `package.json` | What the package was made from. Do not edit it |

Calling it again is quick when nothing changed. When the part changes, the revision letter goes up, the old
files are replaced, and files that you added yourself are left alone. A guide that fails its own checks is never
written: a note says which check, and the card tells the student to mark those holes by hand. If the part itself
has a fault, the card says "Do not make this part yet" at the top, and why. `frc-cad package` prints the same after
`DO NOT MAKE` and ends with exit code 1, `--json` and `package.json` have it under `stop`, and `READ-FIRST.pdf` names
the part. Packages of parts that the design no longer has are moved to `OLD-DO-NOT-MAKE`. Give each part a number
that it keeps: when numbers move from one part to another, printed cards in the shop become wrong.

The QR code holds a relative path unless you pass `base_url="https://..."`. A phone can show a relative path but
cannot open it.

### Which of two parts is drilled first

A printed guide is good to 0.3 mm, and a 10-32 screw in a #9 hole has only 0.15 mm of room. So two parts that
share more than one such screw do not both get a guide. `READ-FIRST.pdf` and the cards give one plan:

1. One of the two is drilled first, with its guide or template.
2. The other is pinned to it at one hole, turned to a measured distance, clamped, and drilled *through* it.

Its card says which part to have beside you, and which holes to leave until then. The holes of a bought part, such
as a bracket, are used in the same way. All this needs the whole design: `part_package` alone does not know the
neighbours.

### Holes that meet threads somebody else has cut

Nothing can be drilled through the threads of a gearbox, a swerve module or a tube plug. So these holes have to be
right by themselves, and what counts is where they are **beside each other**. The threads do not give way. So each
hole may be off by the gap round its screw, which is half of what the hole and the screw differ:

| Hole for a 10-32 screw | Each hole may be off by |
|---|---|
| #9, 0.196 in: our usual size | 0.08 mm |
| #7, 0.201 in | 0.14 mm |
| 0.2055 in: the close fit of ASME B18.3 | 0.20 mm |
| 7/32 in: a hair under the normal fit of ASME B18.3, 0.221 in | 0.37 mm |

- `fasten` gives 7/32 in where several screws go into such threads. The standard means its normal fit for this
  (Unbrako Engineering Guide, page 82). The head of the screw still covers the hole. Holes with a nut, single
  screws and printed parts keep their size. `fit="close"` or `fit="roomy"` asks for one or the other.
- Other screws get a larger hole in the same way, if the catalog has a drill bushing to start it with: #25 for M3, #9
  for M4 and 8-32. Where it has none, as for M2, the hole keeps its close fit.
- A printed guide is good to 0.30 mm, so it is good enough for a 7/32 in hole. A hand mark, at 0.80 mm, never is.
- **Far from every edge** a plate gets a small guide marked LINE for each such group. All first holes are marked in
  one step, with the paper template taped on once. For each guide the student drills one hole from its mark, puts
  a second drill through the guide into it, turns the guide to a line drawn on the plate and clamps it. Then that
  drill **comes out again**, because the drill chuck needs its room, and the rest is drilled. The holes are then
  within 0.35 mm beside each other. All of them together are as far off as that first mark, and a little more at the
  end of the guide: the card gives the number. How well the guide lies on the line is not counted, because nobody
  has measured it. The card says how much a slip moves the last hole.
- **Clamps must reach the guide.** Such a guide is made longer until two clamps reach it from an edge, side by side.
  `clamp_reach_mm` in the team profile says how far a clamp reaches: 87 mm, or 3-1/2 in, for a common 6 in C-clamp.
  Measure yours. The card says how far they have to reach. Where no such guide can be printed, the card says stop.
- A group that is 0.8 mm off as a whole does no harm to its own screws. A tube between two plates leans by up to
  1.6 mm from end to end, so put in all its screws before you tighten any.
- **A gearbox with an outer plate**: the holes for the posts of that plate go into the same guide as the gearbox, if
  one can be printed. The card also says to turn the shaft by hand in the outer bearing before any screw is tight.
- If no guide can hold such a group, the first page says "Do not make this part yet", and why.
- The last steps of the card try the bought part on. A REV tube plug is open at the back, because its holes are
  "10-32 UNF THRU ALL" (REV drawing REV-21-3612-DR). So a pen from behind shows which way a hole is off, as long as
  the plug is not in its tube yet. A mark like that is a way to find a mistake. It is not good enough to drill from.
- The holes for SDS MK4i modules are 7/32 in too. SDS's CAD file shows 0.201 in, which leaves less room than a
  guide needs. See `DECISIONS.md`, 11.

### The two shafts of a belt or a chain

The shafts of a belt may be 0.08 mm too far apart or 0.51 mm too close, and those of a chain 0.46 or 1.52 mm: these are
the limits of `power.belt-length` and `power.chain-length`. An idler, a cam or a turnbuckle adds to that, and says how
much. One guide can put two holes 0.6 mm from their distance, or 0.7 mm where the guide starts from a hole. Two hand
marks can be 1.6 mm off. So the software compares the two for every belt and chain:

- It drills the holes for both shafts with one guide, where one can be printed. For the shaft of a gearbox these are the
  holes of its screws, and for a hood those of the printed journal that it turns on.
- A row of rollers that is longer than one guide gets several. Each is put on a hole of the one before, with the drill
  through the bushing marked PIN. So that hole must keep its pilot size until all guides are done.
- If the worst holes would still not fit, the first page says "Do not make this part yet", with the numbers, and what the
  designer can do: at what distance an idler or a cam reaches far enough, or how near one guide needs the shafts. See
  [mechanisms.md](mechanisms.md#make-every-belt-and-chain-fit).
- The checklist gives the distance to measure. A gearbox can be pushed 0.37 mm in its 7/32 in holes. Where the chain
  needs that room, the checklist says to set the distance before the screws are tight.
- The tube of a belt's idler turns between two bearings. Its checklist gives the largest length that it may have, and it
  is less than 0.1 mm more than the drawn length. So cut it a little shorter, or file it.

`power.loop-fit` compares the same numbers in `uv run frc-cad validate`. It does not try whether one guide can be made.

### Two lengths for the lathe

A part that the lathe faces is sawn 1/16 in longer than it will be. The card and the cut list give the same two
numbers: "saw to" and "finished". 1/16 in is our own choice.

### What everything is measured from

A tube is measured from its START end and one side. A plate is measured from the two edges of one square corner,
and the drawing, the card, the template and the guide all name the same two, such as RIGHT EDGE and LOWER EDGE.
A plate with no square corner is measured from the edges of its rectangular blank. Its
guide sits on those edges, so drill it before you cut the outline.

A sheet that its screws hold in a curve is drawn, drilled and exported flat. TOP is the side that becomes the inside.

A shaped plate is drilled first, while it is still a rectangle, and its outline is cut last. The drawing lists
every corner, and the template has the outline at full size.

## Drill guides

A guide is a printed block with hardened steel bushings. It sits on the part, and the drill follows the bushing.

**It does not rely on a close fit.** Real 1 x 2 tube may be 0.018 to 0.035 in off its nominal size. So the guide
touches the top, *one* side wall (the datum) and *one* end stop, and screws on the other side push it there.
There is a gap on the clamp side on purpose. Always push the engraved side and the stop home before you tighten.

```python
from frccad.fab import check_guides, drill_guides

guides = drill_guides(rail)
report = check_guides(rail, guides)
for f in report.findings():
    print(f.severity.value, f.message)
guides[0].write_stl(Path("out/guide.stl"))
print(guides[0].hardware())  # bushings with part numbers, screws and nuts to buy
```

| `style` for tube | Use it for |
|---|---|
| `"clip_on"` | The normal choice. Open below, so it fits anywhere along the tube |
| `"slip_on"` | Holes through both walls of a short tube. Must slide on from an end |
| `"corner"` | A top and one side, with no screws. Fits any tube, and needs two shop clamps |

A package uses `"corner"` by itself when the catalog does not say how far off its size a tube may be.

**Holes through both walls.** When the drill is long enough, one guide drills right through both walls, and the
card says "right through BOTH walls". Otherwise each wall is drilled from its own side with its own guide, and the
card says "through this wall only". The length comes from the jobber drills in the catalog. A drill that is not
listed counts as too short.

- `faces=["top"]` limits the work to some faces. `together=True` puts several faces on one guide.
- `skip=["A5"]` leaves out a hole, by its label in `hole_table(part)`.
- A long part gets a guide for each end, and one that moves along. That one is located by a pin through a hole
  you already drilled. The pin is the drill that made the hole, so it fits. The error grows with each move, so
  the moves stop where the paper template is more accurate.
- A hole with no bushing of its size gets a smaller pilot bushing. Open the hole up after the guide is off.
- Plates get a guide with two fences. Hex shaft gets a V-block that closes round the shaft.
- `group_guides(plate, [["A1", "A2", "A3"]])` from `frccad.fab.planning` makes the guides marked LINE for groups
  far from the edges. The packages of a whole design do it by themselves.

Every guide is engraved with the part number, a version code, the face, the end and the drill. **The code on
the guide must match the code on the card.** If it does not, scrap the guide.

### Before the first one

1. Print a `PocketCoupon` with the bushing you bought, on the printer and in the material you will use. No
   source gives a press fit for a steel bushing in printed plastic, so the default clearance is a guess.
2. Set the clearance that worked in the team profile (`clearance_press_mm`).
3. Drill scrap with the first guide and measure it. Put what you measure in the profile. Its accuracy numbers
   have not been confirmed by the team, and every warning about accuracy depends on them.

### How accurate it is

The profile says that a printed guide places a hole within 0.3 mm (0.012 in). A #9 hole leaves a 10-32 screw
only 0.15 mm (0.006 in) of room. So you will often see this warning, and it is right:

> holes may be 0.30 mm from their place (guide 0.30), and the tightest needs 0.15 mm

Do one of these: use a larger clearance hole in one of the two parts, or drill the second part through the first.
The cards of a whole design already say to do the second.

**Guide or paper?** A hole marked from the paper template and center punched is within 0.8 mm. So a hole gets a
guide only when the guide does better, in the worst case:

| How the hole is placed | Within |
|---|---|
| Guide in a corner or on an end | 0.30 mm |
| Guide moved along once with a pin: 0.30 for the first guide, 0.30 for this one, 0.10 of play | 0.70 mm |
| Paper template | 0.80 mm |
| Guide moved along twice, so it is not used | 1.10 mm |
| Guide marked LINE, each hole beside the others | 0.35 mm |
| Guide marked LINE, all of them together: more for a longer guide | 0.8 to 1.4 mm |

A guide on the far end of a tube is right to 0.30 mm from *that* end. From the start end it is also off by the
error in the cut length, so the card asks you to measure the tube first. Every step on the card says how far off
its holes may be. Set your own numbers in `accuracy` in `team/profile.yaml`, and the choice follows them.

### What to buy for the guides

`frc-cad bom <design>` lists the bushings, clamp screws and nuts for its guides, as "making the parts". The number
of each is the most that one guide holds, because they can move to the next guide. The line also says how many
all the guides hold together, for when several students drill at once. `guide_tools(robot)` gives the same list.

## What is checked

`check_guides` puts each guide on the part and compares solids.

| Check | Question |
|---|---|
| `fixture.revision` | Was the guide made for this version of the part? |
| `fixture.holes` | Is every bushing over its hole and square to it, and is every wall drilled? |
| `fixture.pins` | Does each pin fit its hole, and is that hole drilled before the pin goes in? |
| `fixture.marks` | Do punch templates and miter guides mark the right place? |
| `fixture.fit`, `.seating` | Does it fit the largest tube, and touch the face, datum and stop? |
| `fixture.pocket-walls` | Is there enough plastic round each bushing? |
| `fixture.drill-path`, `.drill-reach` | Does the drill miss the plastic, and is it long enough for every wall? |
| `fixture.removal`, `.clamps` | Can it come off, and do the clamps and screws press on the part, not on air? |
| `fixture.printer` | Does it fit a printer? |
| `fixture.accuracy` | Do the errors add up to more than the hole allows? |

The `manufacturing.*` checks judge the part itself, and also run on a whole robot: a process the team does not
have, stock that is not on the rack, holes too near an edge or each other, plates too large, prints too big or
too thin, drills too short, threads in thin walls, and holes that need more accuracy than the shop has.
`manufacturing.hole-size` compares each hole with what goes in it: a tapped hole must have the size of its tap
drill, a screw must go through its hole, and a rivet nut needs the drill that its maker says. Mirrored parts are
judged as the part that you will really make.

They do not see a warped print, a worn bushing, a bent tube, or how well someone clamps. "Unresolved" means that
a number is missing and nobody checked. It does not mean that the part is fine.

## Paper templates

`paper_template(part, Path("template.pdf"))` works for every part with flat faces, and is the way to mark a hole
that no guide can reach. Print at 100 %, never "Fit". Then **measure both check bars**. Each must be 6.000 in
long, give or take 0.015 in. Line up the heavy edges and center punch through the crosses. Do not drill through
paper.

A part that needs many pages starts with a small map of them. Each page says how far it is from the two edges.
Measure every page from those edges, never from the page beside it, or the small errors add up.

Paper does not lie flat on a round tube. Its card says how to scribe a line along it and measure from START.

## Other printed tools

| Tool | Why it is worth printing |
|---|---|
| `miter_guide(part, "end")` | Marks an angled cut at the right length, and shows a saw set to the wrong side |
| `punch_template(part, "top")` | Marks a pattern without buying bushings. Less exact than a guide |
| `SquaringCorner()` | Holds two tubes square. Still compare the diagonals of the frame |
| `BearingPressTool(bearing=..., ring=...)` | Pushes on the outer ring only. Measure the ring's width first |
| `SpacingGauge.between_rollers(...)` | Go and no-go gauge for the gap between two rollers |
| `PocketCoupon(bushing=..., clearances=...)` | Finds the press fit before you print a whole guide |

A miter guide is for scribing the line only. Set the saw to the line. **The blade must never touch a print.**

There is no guide for square cuts, because a stop block on the saw is better. There is no printed belt gauge or
bearing remover either.

## Limits

- Drill lengths are those of jobber drills. A shorter drill may not reach through the guide and both walls. Hold it
  beside the guide and the part before you start.
- A hole such as 1/8 in, which no drill bushing in the catalog suits, is left out of the guide. A note says so,
  and the card tells the student to mark it.
- Time on the job card is a rough guess, not a measurement.
- Clamp screws and nuts are listed to buy, but are not drawn in the assembly.
- Holes that run into the next hole, or that an angled end cuts away, are refused with a message.
- With `together=True` the guide may rest on a different side than the hole table measures from. Trust the
  guide's engraving for fitting, and the table for measuring.
- A big robot has groups of parts for which no order of assembly was found. The sheet says to ask a mentor.
- The cut list keeps 1 in of every bar that several pieces share, for a bar that is a little short or a cut that
  goes wrong. That is our own choice, not a measured one.
