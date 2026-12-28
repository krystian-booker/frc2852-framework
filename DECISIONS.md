# Decisions

Each entry says what was decided, why, and what would change our mind. Newest at the bottom.

## 1. build123d with its default `nanocct` kernel binding

build123d 0.15.0 (December 2026) depends on `nanocct`, not `cadquery-ocp`. Measured here on an Apple
Silicon Mac: warm import 0.6 s, a 24-hole tube built in 0.11 s, STEP round trip with a relative volume
error of 2e-15, 1,000 instances written to STEP in 0.03 s. Older examples that import `OCP` will not run
as they are.

*Revisit if* a library we need requires `cadquery-ocp`.

## 2. Our own assembly tree, not build123d joints

build123d joints move shapes, so they need geometry in memory. We need to place, pose and check thousands
of parts without building any of it, keep unverified claims, and carry joint limits and contact types. The
tree is about 400 lines of matrix maths and converts to build123d when exporting.

*Revisit if* build123d gains lazy, geometry-free assemblies.

## 3. The first join places a part and later joins are checked

A constraint solver would hide mistakes by moving parts until everything fits. Real errors, such as a
bearing drilled 0.5 mm off, are what we want to see. Closed linkages are solved by the generator that makes
them.

## 4. Content-addressed cache with no manual version numbers

A kept shape is named after everything that could have made it: all of `frccad` except the command line and the
viewer, the numbers of the team and the season, Python and the installed libraries. For a class that a design
defines, the whole project counts too (without `out/`, `tests/`, `docs/`, hidden folders and `.md` files), and every
file that was imported from anywhere else. Job cards and `ASSEMBLY.pdf` follow the same rule.

Nothing is kept when one of these files was saved after the program started, because nobody can say which text it
ran. Each kept file has a checksum, and a damaged one is made again.

This rebuilds more than strictly needed after an edit. In exchange, only two things can bring back an old shape: a
`build()` that reads a file outside the project without naming it in `geometry_inputs`, and a design that replaces
something inside `frccad` while it runs.

## 5. No units library

`pint` and similar libraries add cost to every operation and make NumPy and kernel calls awkward. Fixed
internal units, explicit conversion and unit suffixes on parameter names give most of the safety.

## 6. Catalog in YAML, checked by pydantic

Students can read and edit it, comments are allowed, and diffs are clear. Values stay in the datasheet's
unit so they can be compared by eye. A value without a source fails to load.

## 7. Overlap judged by thickness, not volume

A long shaft in a long bore has a large sliver volume but no real overlap. Mean thickness separates the two
cases at any size.

## 8. Python 3.12 to 3.14, developed on 3.13

build123d needs 3.12 or later.

## 9. Headless rendering drives an installed browser, with no Playwright

The viewer page and the renderer share the same three.js scene code, so an agent sees what a student sees.
The renderer finds Chrome, Chromium or Edge and talks to it over the DevTools protocol. This avoids a
second browser download. A small supervisor process removes the browser even if Python is killed. Measured
on an M5 Pro: 1.2 s for the first image, then 0.01 to 0.03 s each.

*Revisit if* team laptops turn out not to have a Chromium-based browser.

## 10. MIT licence, and public before Kickoff

FRC rule R303 (2026 manual, marked evergreen) allows designs and software made before Kickoff only if their
source files were public before Kickoff. The 2027 Kickoff is January 9, 2027 at noon Eastern. The team chose
the MIT licence on 2026-12-25. Work added after Kickoff is not affected, but anything written before it must
be in the public repository by then to be used on the robot.

*Revisit when* the 2027 manual is released: check that R303 still says this.

## 11. The rails have 7/32 in holes for the swerve modules, and not 0.201 in

SDS's CAD file of the MK4i (`SDS MK4i Swerve Module, 10-32, NEOs.STEP`, 2023-08-16) has 0.201 in holes for the six
frame screws in the module's bottom plate. For the tube SDS says only "10-32 clearance". The screws go into threads in
the main plate, so nothing averages out: a 0.201 in hole may be 0.14 mm from its place, and a printed guide is good to
0.30 mm. In a 7/32 in hole it may be 0.37 mm off.

What the larger hole costs, for the 1 x 2 x 1/8 in rail:

- The heads sit in the bottom plate and never touch the tube. The tube is squeezed between that plate and a 3/8 in
  spacer round each screw. The spacer covers the hole with 2.0 mm all round, or 1.6 mm when the hole is as far off as it
  may be. They touch on 47 mm2 instead of 51 mm2.
- The first hole is 0.25 in from the end of the rail, where the module puts it. The metal left there goes from 3.8 mm to
  3.6 mm.
- A module may sit 0.37 mm to one side, instead of 0.14 mm. Round the whole frame that can add 2.9 mm to the string.

*Revisit when* the team has measured how good its guides are, or has a real module in hand: rails could be drilled
through its bottom plate at 0.201 in if that plate really has no threads.
