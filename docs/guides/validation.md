# Checking a design

```sh
uv run frc-cad validate demo_roller                      # everything
uv run frc-cad validate demo_roller --only power         # one category, or one check such as power.wrap
uv run frc-cad validate demo_roller --season 2026        # also judge it by that season's rules
uv run frc-cad validate demo_roller --json               # every finding, with numbers and part names
```

## Reading the report

| Word | Meaning | What to do |
|---|---|---|
| ERROR | It will not fit, work, or be allowed | Fix it |
| NOT CHECKED | A number is missing, so nobody knows | Find the number, or tell the person who can. It is never a pass |
| WARNING | It may be fine, and it may bite | Decide, and write down why it is fine |
| info | Something worth knowing | Read it once |

Exit codes: 0 clear, 1 errors, 2 the request was wrong, 3 no errors but something was not checked. Warnings do not
change the exit code.

Each finding names the parts, what was measured, the limit, and usually a fix. Work from the top. One wrong position
causes many findings, so fix the errors in `structure` first and run it again.

## When you think a finding is wrong

1. **Look at it.** `uv run frc-cad render <design> --problems 5` draws close-ups of the five worst findings.
2. **Measure it.** `uv run frc-cad inspect <design> <part> --to <other part>` gives the gap.
3. **Read what the check cannot see**, in `VALIDATION_COVERAGE.md`.
4. If the design says something untrue, correct the design: the right `contact`, a missing tag, a hole's reason.
   `docs/guides/conventions.md` lists them.
5. If the check itself is wrong, fix the check and add a test that shows both cases. Do not work round it in the design.

## What no check covers

A clear report does not mean that the robot works. Nothing here checks:

- whether the mechanism does its job, or how many game pieces it handles in a second;
- bending or breaking of plates, tubes, printed parts, welds and joints. Only shafts, screws, bearings, belts, chain and
  MAXPlanetary gearboxes have strength checks;
- fatigue, shock from a collision, vibration, and heat, except the current limits of motors;
- how wires run, unless you declare their paths, and whether the robot's software works;
- the order of assembly, step by step. `fastening.access` says only that a covered screw can go in first, in some
  order, and not that the order is easy;
- the rules marked "a person must check", which every season report lists.

Test on scrap, measure the first part, and let a mentor look at anything that lifts, launches or stores energy.

## In Python

```python
from frccad.checks.findings import Severity
from frccad.checks.suite import validate
from frccad.design import load_design

report = load_design("demo_structure").validate(only=["structure"])
for finding in report.findings(Severity.ERROR, Severity.UNRESOLVED):
    print(finding.check, finding.message, finding.parts, finding.fix)
assert validate  # the same function for an Assembly that is not in designs/
```

## Pictures are part of checking

`uv run frc-cad render <design>` makes one sheet. Also use `--pose deployed`, `--travel arm/deploy`, `--section y=25`,
`--isolate roller` and `--explode 0.5`. See `docs/guides/viewer-and-rendering.md`.
