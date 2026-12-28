# Season rules and Team Updates

The rules of each season are data in `seasons/<year>/`. The code in `src/frccad/rules/` contains no season's
numbers. The game manual always decides; a package is a summary of it.

| File | Contents |
|---|---|
| `season.yaml` | game, manual revision, sources with their SHA-256, how the perimeter is defined, rules that are not covered |
| `rules.yaml` | one entry per rule: quote, page, our reading of it, limits, and how it is checked |
| `field.yaml` | field sizes, simple shapes, game pieces, AprilTags, links to the official CAD |
| `amendments.yaml` | which Team Update changed which rule, and who has reviewed it |
| `planning.yaml` | 2027 only: our estimates until the manual is out |

`uv run frc-cad rules show 2026` prints the rules, the game piece and the field. Add a rule or a game piece to see all
of it: `rules show 2026 R104`, `rules show 2026 FUEL`.

## Judging a robot

```python
from frccad.rules import Circuit, judge

report = judge(
    robot,
    season=2026,
    circuits=[
        Circuit(breaker_a=40, wire_awg=12, feeds={"drive/fl/spark": ["drive/fl/motor"]}),
        Circuit(breaker_a=10, fuse=True, wire_awg=22, feeds={"electronics/camera": []}),
    ],
    confirmed={"R202": "Ana, 2027-02-14: all edges filed"},
)
print(report.text())  # text(details=True) adds quotes and what each check cannot see
report.outcome("R104")
```

What the design must provide:

- the robot standing on z = 0, with +X forward
- the configurations `starting`, `driving` and `extended`, and any other pose used in a match
- tags that say what a part is for, such as `propulsion` and `bumper_padding`; `frccad.rules.TAGS` lists them
- the wiring, one `Circuit` for each breaker or fuse: `fuse=True` for a fuse, and `adapter_board="WCP-1903"` when a
  motor controller and a sensor share a breaker through such a board

| Outcome | Meaning |
|---|---|
| fail | a limit is broken |
| unresolved | something is missing from the design or the catalog, or a rule change is not reviewed |
| person must check | the program does not judge this rule |
| warn | legal as drawn, but close enough to need a person's attention |
| passes in part | what the program checks is fine; the report says what a person must still do |
| fits our estimate | there is no rule yet; 2027 only |
| confirmed | a person checked it and their note is in `confirmed` |
| pass | the program checked the whole rule, within the limits it states |

A rule checked only by people is never a pass. `report.ok` is true only when nothing is left to do, which includes
the reviews of the package itself.

A note in `confirmed` is about the robot, so it needs a date. When a Team Update changes the rule after that date,
the rule is unresolved again, and somebody must check the robot by the new text and write a new note.

The same rules run in the check suite: `validate(robot, season=2026, only=["rules"], confirmed={...})`. In a design
file, give `season`, `circuits` and `confirmed` to `Design(...)`, and `frc-cad validate` uses them. To draw the limits,
see `frccad.rules.overlays`.

## When a Team Update comes out

Plan for this every Tuesday and Friday of the build season. The numbers must be reviewed by a person: an agent may
do steps 1 to 4, but not step 5.

1. **Download** the new full manual, on a new branch. Keep the previous one: the site has only the newest.

   ```sh
   git switch -c tu05 main
   mv build/2027GameManual.pdf build/2027GameManual-old.pdf
   curl -fL -o build/2027GameManual.pdf https://firstfrc.blob.core.windows.net/frc2027/Manual/2027GameManual.pdf
   shasum -a 256 build/2027GameManual.pdf
   ```
2. **Find every change.** Read the update, then compare the two manuals. Text extraction loses strikethrough, so
   the comparison finds deletions that the update's own text does not show.

   ```sh
   uv run python -m frccad.rules compare build/2027GameManual-old.pdf build/2027GameManual.pdf
   uv run python -m frccad.rules manual 2027 build/2027GameManual.pdf
   ```

   The second command lists quotes that are gone, on another page or in another rule, and rules that the package never
   mentions.
3. **Edit the package.**
   - `rules.yaml`: limits, quote, page and interpretation of each changed rule. Add or delete whole rules as needed.
   - `season.yaml`: `manual_revision`, and `sha256` and `retrieved` of the manual.
   - `amendments.yaml`: one entry for the update, below the older ones, with every rule it changed and no reviews yet.
     (This example is invented.)

   ```yaml
   updates:
   - id: TU05
     date: 2027-01-26
     rules: [R104, R107]
     note: starting height lowered to 28 in
   ```
4. **Compare the package with the last version.** A line that starts with `PROBLEM` names an edit that nobody would be
   asked to review, such as a rule that changed without a new entry in `amendments.yaml`. The command then exits
   with 1.

   ```sh
   uv run python -m frccad.rules diff 2027@main 2027
   uv run pytest tests/test_rules_packages.py
   ```
5. **A person reviews each changed rule** beside the manual and signs it. Until then, that rule is unresolved for
   every robot.

   ```yaml
   - id: TU05
     date: 2027-01-26
     rules: [R104, R107]
     note: starting height lowered to 28 in
     reviews:
       R104: {by: Ana, on: 2027-01-26}
       R107: {by: Ana, on: 2027-01-26}
   ```

   `uv run python -m frccad.rules reviews 2027` lists what is left, and exits with 1 until it is done.
6. **Judge the robot again**, and look at rules whose outcome changed.

Do not rewrite `baseline` for an update. It names the manual that the whole package was written from. Fill in
`baseline.review` once somebody has compared every rule with that manual. **Nobody has done this for 2025 or 2026
yet**, so every report on those seasons is unresolved.

When you correct a mistake of ours and no update is involved, `diff` still prints `PROBLEM`. Have a person compare the
rule with the manual, and give `baseline.review` the new name and date.

## A new season at Kickoff

An agent may do steps 1 to 9. Step 10 needs a person. The steps are written for 2027, and
`tests/test_rules_kickoff.py` carries out steps 3 to 6 from this page, so they work as printed.

**On the first evening** do steps 1 to 6. Then a drivetrain can be checked by the new rules, although most rules are
not written yet. Each rule that nobody has compared with the new manual is "not checked" for every robot, so last
year's numbers cannot pass as this year's.

1. **Download the manual**, and last year's to compare it with. If the first address does not work, take the link
   from [the season materials page](https://www.firstinspires.org/resources/library/frc/season-materials).

   ```sh
   git switch -c kickoff-2027
   mkdir -p build
   curl -fL -o build/2027GameManual.pdf https://firstfrc.blob.core.windows.net/frc2027/Manual/2027GameManual.pdf
   curl -fL -o build/2026GameManual.pdf https://firstfrc.blob.core.windows.net/frc2026/Manual/2026GameManual.pdf
   shasum -a 256 build/2027GameManual.pdf
   ```
2. **List what changed since last year.** Keep this file open for steps 6 and 7. If the command says that `pdftotext`
   is missing, run `brew install poppler` first. If it says that a file is not a readable PDF, the download stopped
   half-way: do it again.

   ```sh
   uv run python -m frccad.rules compare build/2026GameManual.pdf build/2027GameManual.pdf > build/changes.txt
   ```
3. **Start from last year's rules, and delete our estimates.** Most rules stay the same from year to year.

   ```sh
   cp seasons/2026/rules.yaml seasons/2027/rules.yaml
   rm seasons/2027/planning.yaml
   ```
4. **Replace all of `season.yaml`** with this. Fill in the SHA-256 and the date from step 1. The revision is in the
   footer of the manual's pages.

   ```yaml
   # seasons/2027/season.yaml
   season: 2027
   game: BIOCORE
   manual_revision: V0
   sources:
     manual:
       title: 2027 FRC Game Manual (BIOCORE)
       url: https://firstfrc.blob.core.windows.net/frc2027/Manual/2027GameManual.pdf
       sha256: "0000000000000000000000000000000000000000000000000000000000000000"
       retrieved: 2027-01-09
   perimeter:
     zone_bottom: R405.zone_bottom
     zone_top: R405.zone_top
     minor_protrusion: R101.minor_protrusion_max
   ```

   Then add last year's list of rules that we leave out. Step 7 corrects it.

   ```sh
   sed -n '/^not_covered:/,$p' seasons/2026/season.yaml >> seasons/2027/season.yaml
   ```
5. **Replace `amendments.yaml` and `field.yaml`** with these. The manual of Kickoff day already contains Team Update 00.
   `written_so_far` lists the rules that already say what the new manual says. It starts empty.

   ```yaml
   # seasons/2027/amendments.yaml
   baseline:
     revision: V0
     manual_date: 2027-01-09
     transcribed_by: Claude (an AI agent)
     transcribed_on: 2027-01-09
     written_so_far: []
     review: null
   updates: []
   ```

   ```yaml
   # seasons/2027/field.yaml
   values:
     length: {unit: in, status: unknown}
     width: {unit: in, status: unknown}
   game_pieces: []
   ```

   Now `uv run python -m frccad.rules show 2027` must print `2027 BIOCORE, manual V0` and last year's limits, each
   marked `[last year's]`. If it names a mistake in a file instead, correct that first.
6. **Write the rules for a drivetrain first**, in this order. For each one, read it in the manual, with its tables and
   blue boxes. Correct its limits, `quote`, `page` and `interpretation` in `rules.yaml`. Then add it to
   `written_so_far`.

   | Rules of 2026 | What they decide | What waits for them |
   |---|---|---|
   | R101, R405 | what the robot perimeter is, and how high the bumper zone | every size, reach and bumper rule |
   | R102, R104, R103 | size at the start, and weight | the length and width of the frame |
   | R401 to R404, R406, R408 | bumpers | the boards, which are marked DO NOT CUT until then |
   | R501, R502, R504, R505 | motors and their controllers | which motors to order, and how many |
   | R601, R609, R610, R621, R622 | battery, breakers and wire sizes | the wiring |
   | R701, R702, R709 | Systemcore, radio and signal light | the electronics plate |

   When the largest perimeter is not the 110 in of 2026, `docs/guides/integration.md` has a table of the frame to build.

   `git show main:seasons/2027/rules.yaml` shows what FIRST announced before Kickoff, such as 18 motors, no relays, and
   Systemcore in place of the roboRIO. Find each of those in the manual.

   At the end the list looks like this. Use the new number when a rule has one.

   ```yaml
     written_so_far: [R101, R405, R102, R104, R103, R401, R402, R403, R404, R406, R408, R501, R502, R504, R505, R601,
       R609, R610, R621, R622, R701, R702, R709]
   ```

   Check a drivetrain, also when only some of these are done:

   ```sh
   uv run frc-cad validate drive_base --set season=2027
   ```

   The report judges the robot by the rules that are written, and lists the others as "not checked". When the manual
   does not give a number that a rule needs, write `{unknown: true, unit: in, note: the manual does not say}`, and keep
   the line under `checks` that uses it: without a check, nobody is told that the number is missing. The
   drivetrain is then drawn with last year's number and marked as an estimate, and the rule stays "not checked".

   For the first mechanism, continue with R105 to R107, how far and how high the robot may reach, and with the rule
   about how many game pieces it may hold.
7. **Go through every other rule** in the same way. These two lists show where to look:

   ```sh
   uv run python -m frccad.rules manual 2027 build/2027GameManual.pdf
   grep -n "qa:\|Q&A" seasons/2027/rules.yaml
   ```

   - The first names each quote that is gone, on another page or in another rule, and each robot rule that the package
     never mentions. Repeat it until it says `every quote is where the package says` and names no rule.
   - It compares quotes only. A limit can change while the quote stays the same, so read the entry of every rule in
     `build/changes.txt` too, and its tables in the manual.
   - The second names the Q&A answers of last year. Delete them, and what the text says because of them.
   - Add new rules, also to `written_so_far`, and delete rules that are gone. Write `{no_limit: true}` only when the
     manual says that there is no limit. Compare the bumper tolerance with the `checklist` numbers.
   - If a rule has a new number, change `perimeter:` in `season.yaml` and references such as `R504.motor_controllers`
     too. An unknown name stops the package from loading, and the message says which one.
   - In `not_covered`, delete the rules that are gone and add new ones that a design does not decide.
   - When `uv run python -m frccad.rules reviews 2027` no longer says that a rule is still last year's, delete the
     whole `written_so_far` line.
8. **Fill in `field.yaml`** like `seasons/2026/field.yaml`: field size, game piece, elements, AprilTags. Do the game
   piece first, because every mechanism waits for it: see [A game piece of any shape](#a-game-piece-of-any-shape).
   Every number names its page. A document other than the manual needs an entry in `sources` of `season.yaml`. Leave
   what you do not know as `status: unknown`.
9. **Check and commit.** Read the whole `diff`. It must show each change that you found, and no other.

   ```sh
   uv run python -m frccad.rules manual 2027 build/2027GameManual.pdf
   uv run python -m frccad.rules diff 2026 2027
   uv run pytest -n auto
   git add seasons && git commit -m "Write the 2027 rules from the manual"
   ```

   Merge this branch before the first Team Update, so that `2027@main` is the version to compare with.
10. **A person compares every rule with the manual**, and signs in `amendments.yaml`:
    `review: {by: Ana, on: 2027-01-10}`. Until then every report on 2027 is unresolved, and
    `uv run python -m frccad.rules reviews 2027` exits with 1.
11. **Move the designs to the new season.** Change `season: int = 2026` to 2027 in `designs/drive_base.py` and any other
    design, and check them again: `uv run frc-cad validate drive_base`.

A manual without page numbers, such as a web page or a text file, works too. Write `section: "4.2"` in place of `page`,
and give the source a `file` name and its `sha256` in place of a `url`. `frccad.rules manual` reads `.md` and `.txt`.
To practise all this before Kickoff, look at `tests/data/practice_2099`: an invented game with its manual, whose game
piece is a cube. Copy it into `seasons/` under the name `2099`, run `uv run frc-cad validate drive_base --set
season=2099`, and delete the copy again.

## Writing a rule

```yaml
- id: R104
  title: Starting configuration maximum size
  topic: size
  page: 79
  quote: may not have a ROBOT PERIMETER greater than 110.0in
  interpretation: The perimeter is the length of the taut string of R101, not the sum of the frame rails.
  parameters:
    perimeter_max: {value: 110.0, unit: in}
  how: automatic          # partial or manual also need "person": what a person must check
  checks: [{evaluator: perimeter, limit: perimeter_max}]
```

- `checklist` beside `value` is the number on the inspection sheet when it is looser. A design between the two gets a
  warning, because that tolerance is meant for building errors.
- `{no_limit: true}` means the season sets no limit. `{unknown: true}` means nobody knows it, and the rule is
  unresolved.
- `topic` is one of size, extension, weight, bumpers, motors, power, control, fabrication, safety, pneumatics and play.
- `uv run python -m frccad.rules evaluators` lists the checks a rule can use. Only a new kind of measurement needs
  code: a function with `@evaluator` in `src/frccad/rules/evaluators/`. It must not mention a season.
- Use `automatic` only when a program can judge the whole rule.

## Field, game pieces and AprilTags

```python
from frccad.rules.field import apriltag_frames, field_cad, field_element, game_piece

scene.add(game_piece(2026, "FUEL"), "fuel", at=Frame.at(z=300))
scene.add(field_element(2026, "TRENCH"), "trench", at=Frame.at(x=2000))
field_element(2026, "TRENCH").value("passage_height")  # in mm, with its source
```

These parts have the origin `REFERENCE`, so they never count as robot. The simple shapes use the manual's sizes. For
exact shapes, download the CAD file named in `field.yaml` into `vendor_cad/fields/`, which Git ignores, and use
`field_cad(2026, "GE-26500: Tower", only=1, centred=True)`. The same folder holds the AprilTag layout files.

A real field differs from the drawings. Read the acceptance tolerance before relying on a small clearance.

### A game piece of any shape

A game piece is a few plain solids, like a field element. This one is invented:

```yaml
game_pieces:
- id: CONE              # the manual's name for it
  values:
    height: {value: 12.0, tolerance: 0.25, unit: in, page: 45}
    foot: {value: 8.0, unit: in, page: 45}
    mass: {value: 1.4, unit: lb, page: 45}
    stiffness: {unit: N/mm, status: unknown, note: not in the manual. Press one on a scale}
  solids:               # in inches, from the middle of the piece
  - {cone: [6, 2, height], at: [0, 0, 0.25]}
  - {box: [foot, foot, 0.5], at: [0, 0, -6]}
  note: The rounded edges are not drawn.
```

| Solid | Its sizes |
|---|---|
| `box` | along X, Y and Z |
| `sphere` | diameter |
| `cylinder` | diameter and length |
| `cone` | diameter where it starts, diameter where it ends, and length |
| `ring` | outer and inner diameter of a round bar bent to a circle |
| `rod` | diameter of a straight round bar that points any way, such as a peg that rises. Give its `ends: [[2, 0, 18], [11, 0, 21.3]]` in place of `at` and `along` |
| `prism` | the corners of a flat shape, and `length: 10` for how far it is pushed out |

`along: X` turns a solid, and `cut: true` removes it from those above it. Use the name of a value as a size, as
`height` does here. Then `game_piece(2027, "CONE", size="largest")` has the largest size that the manual allows. A
value can also have a `range: [1.0, 2.0]`. What the manual does not say is `status: unknown`, with a note on how to
find out.

`uv run frc-cad rules show 2027 CONE` prints what is known. Look at a picture before you use it: put it in a design
beside the robot, and run `frc-cad render`.

**Carry it through the mechanism.** `carry` moves the piece and the joints together in small steps, and tells what the
piece touches on the way. This is the first question to ask of any claw, intake or lift:

```python
from frccad.rules.carry import Stop, carry, story

way = [
    Stop("pickup", at=Frame.at(inch(29), 0, inch(6.25))),  # on the floor, in front of the robot
    Stop("pickup", at=Frame.at(inch(23), 0, inch(6.25))),  # straight in to here
    Stop("score", held_by="lift/claw/back_plate"),  # then wherever that part takes it
]
print(story(carry(robot, game_piece(2027, "CONE", size="largest"), way)))
```

It compares shapes only. Whether wheels grip the piece is a question for [the simulation](simulation.md), which knows
balls best, or for a real piece in a real claw.
