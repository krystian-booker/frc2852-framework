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
    circuits=[Circuit(breaker_a=40, wire_awg=12, feeds={"drive/fl/spark": ["drive/fl/motor"]})],
    confirmed={"R202": "Ana, 2027-02-14: all edges filed"},
)
print(report.text())  # text(details=True) adds quotes and what each check cannot see
report.outcome("R104")
```

What the design must provide:

- the robot standing on z = 0, with +X forward
- the configurations `starting`, `driving` and `extended`, and any other pose used in a match
- tags that say what a part is for, such as `propulsion` and `bumper_padding`; `frccad.rules.TAGS` lists them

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

A rule checked only by people is never a pass. `report.ok` is true only when nothing is left to do.

The same rules run in the check suite: `validate(robot, season=2026, only=["rules"])`. To draw the limits, see
`frccad.rules.overlays`.

## When a Team Update comes out

Plan for this every Tuesday and Friday of the build season. The numbers must be reviewed by a person: an agent may
do steps 1 to 4, but not step 5.

1. **Download** the new full manual and the update into `build/`. Keep the previous manual.
2. **Find every change.** Read the update, then compare the two manuals. Text extraction loses strikethrough, so
   the comparison finds deletions that the update's own text does not show.

   ```sh
   uv run python -m frccad.rules compare build/manual-old.pdf build/manual-new.pdf
   uv run python -m frccad.rules manual 2027 build/manual-new.pdf
   ```

   The second command lists quotes that are gone or on another page, and rules the package never mentions.
3. **Edit the package.**
   - `rules.yaml`: limits, quote, page and interpretation of each changed rule. Add or delete whole rules as needed.
   - `season.yaml`: `manual_revision`, and `sha256` and `retrieved` of the manual.
   - `amendments.yaml`: one entry for the update, with every rule it changed and no reviews yet. (This example is
     invented.)

   ```yaml
   - id: TU05
     date: 2027-01-26
     rules: [R104, R107]
     note: starting height lowered to 28 in
   ```
4. **Compare the package with the last version.** This also names rules that changed without an entry in
   `amendments.yaml`.

   ```sh
   uv run python -m frccad.rules diff 2027@main 2027
   uv run pytest tests/test_rules_packages.py
   ```
5. **A person reviews each changed rule** beside the manual and signs it. Until then, that rule is unresolved for
   every robot.

   ```yaml
     reviews:
       R104: {by: Ana, on: 2027-01-26}
       R107: {by: Ana, on: 2027-01-26}
   ```

   `uv run python -m frccad.rules reviews 2027` lists what is left, and exits with 1 until it is done.
6. **Judge the robot again**, and look at rules whose outcome changed.

Do not rewrite `baseline` for an update. It names the manual that the whole package was written from. Fill in
`baseline.review` once somebody has compared every rule with that manual. **Nobody has done this for 2025 or 2026
yet**, and each report says so.

## A new season at Kickoff

1. Download the manual, note its SHA-256 (`shasum -a 256 file.pdf`), and read chapters on the robot and on inspection.
2. Start `rules.yaml` from last year's. Go through every rule: change it, delete it, or add it. A limit that no
   longer exists is `{no_limit: true}` when the manual says so, and the rule is deleted when the rule is gone.
3. In `season.yaml`, set `provisional: false`, remove the warning, and list the rules left out in `not_covered`.
4. **Delete `planning.yaml`.** The package refuses estimates once it is no longer provisional.
5. Replace `field.yaml`. Set `amendments.yaml` to a new baseline with `review: null`.
6. Run `manual`, `diff 2026 2027` and the tests. Then have a person review the whole package.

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
