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

An agent may do steps 1 to 8. Step 9 needs a person. The steps are written for 2027, and
`tests/test_rules_kickoff.py` carries out steps 3 to 5 from this page, so they work as printed.

1. **Download the manual**, and last year's to compare it with. If the first address does not work, take the link
   from [the season materials page](https://www.firstinspires.org/resources/library/frc/season-materials).

   ```sh
   git switch -c kickoff-2027
   mkdir -p build
   curl -fL -o build/2027GameManual.pdf https://firstfrc.blob.core.windows.net/frc2027/Manual/2027GameManual.pdf
   curl -fL -o build/2026GameManual.pdf https://firstfrc.blob.core.windows.net/frc2026/Manual/2026GameManual.pdf
   shasum -a 256 build/2027GameManual.pdf
   ```
2. **List what changed since last year.** Keep this file open for step 6. If the command says that `pdftotext` is
   missing, run `brew install poppler` first.

   ```sh
   uv run python -m frccad.rules compare build/2026GameManual.pdf build/2027GameManual.pdf > build/changes.txt
   ```
3. **Start from last year's rules, and delete our estimates.** From here to the end of step 6 the package claims last
   year's numbers for this year, so do not judge a robot with it yet.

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

   Then add last year's list of rules that we leave out. Step 6 corrects it.

   ```sh
   sed -n '/^not_covered:/,$p' seasons/2026/season.yaml >> seasons/2027/season.yaml
   ```
5. **Replace `amendments.yaml` and `field.yaml`** with these. The manual of Kickoff day already contains Team Update 00.

   ```yaml
   # seasons/2027/amendments.yaml
   baseline:
     revision: V0
     manual_date: 2027-01-09
     transcribed_by: Claude (an AI agent)
     transcribed_on: 2027-01-09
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

   Now `uv run python -m frccad.rules show 2027` must print `2027 BIOCORE, manual V0` and last year's limits. If it
   names a mistake in a file instead, correct that first.
6. **Go through every rule** beside the manual. These two lists show where to look:

   ```sh
   uv run python -m frccad.rules manual 2027 build/2027GameManual.pdf
   grep -n "qa:\|Q&A" seasons/2027/rules.yaml
   ```

   - The first names each quote that is gone, on another page or in another rule, and each robot rule that the package
     never mentions. Repeat it until it says `every quote is on its page` and names no rule.
   - It compares quotes only. A limit can change while the quote stays the same, so read the entry of every rule in
     `build/changes.txt` too, and its tables in the manual.
   - The second names the Q&A answers of last year. Delete them, and what the text says because of them.
   - Correct the limits, `quote`, `page` and `interpretation`. Add new rules and delete rules that are gone. Write
     `{no_limit: true}` only when the manual says that there is no limit. Compare the bumper tolerance with the
     `checklist` numbers.
   - If a rule has a new number, change `perimeter:` in `season.yaml` and references such as `R504.motor_controllers`
     too. An unknown name stops the package from loading, and the message says which one.
   - R701 must become Systemcore. `git show main:seasons/2027/rules.yaml` shows what FIRST announced before Kickoff,
     such as 18 motors and no relays. Find each of those in the manual.
   - In `not_covered`, delete the rules that are gone and add new ones that a design does not decide.
7. **Fill in `field.yaml`** like `seasons/2026/field.yaml`: field size, game piece, elements, AprilTags. Every number
   names its page. A document other than the manual needs an entry in `sources` of `season.yaml`. Leave what you do not
   know as `status: unknown`.
8. **Check and commit.** Read the whole `diff`. It must show each change that you found, and no other.

   ```sh
   uv run python -m frccad.rules manual 2027 build/2027GameManual.pdf
   uv run python -m frccad.rules diff 2026 2027
   uv run pytest -n auto
   git add seasons && git commit -m "Write the 2027 rules from the manual"
   ```

   Merge this branch before the first Team Update, so that `2027@main` is the version to compare with.
9. **A person compares every rule with the manual**, and signs in `amendments.yaml`:
   `review: {by: Ana, on: 2027-01-10}`. Until then every report on 2027 is unresolved, and
   `uv run python -m frccad.rules reviews 2027` exits with 1.
10. **Move the designs to the new season.** Change `season: int = 2026` to 2027 in `designs/drive_base.py` and any other
    design, and check them again: `uv run frc-cad validate drive_base`.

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
