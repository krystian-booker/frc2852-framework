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

## What moves: say what it carries

`power.motor-strength` weighs the parts that are drawn. It moves each joint that a motor drives through its travel,
finds the worst pose, and compares what the joint needs there with two things: what the motor gives at its current
limit, through the real ratios, and what the brake holds. It uses the finished design and not the numbers that you
gave the gearbox chooser, so a mechanism that grew too heavy is found.

It cannot know what the mechanism will pick up. Say so once, at the place where the weight sits:

```python
from frccad.calc.loads import Carries
from frccad.calc.shafts import declare
from frccad.checks.suite import summary, validate
from frccad.design import load_design

elevator = load_design("demo_elevator").assembly
declare(elevator, Carries(elevator.nodes["tray"]["front"], mass_kg=2.5, what="a test weight"))
print(summary(validate(elevator, only=["power.motor-strength"])))
```

Write `mass_kg=0` for a mechanism that carries nothing. Several loads on one mechanism add up. A game piece that is
drawn in the subassembly that moves counts by itself.

A winch is judged with the mass that `plan_winch` was given, until you declare a load at the end of its rope or draw
what the rope pulls. For a climber that you draw, declare the whole robot at the hook.

| The motor gives | Report |
|---|---|
| less than the load needs | ERROR |
| up to 1.25 times as much | WARNING. It lifts slowly, and a tired battery or a tight bearing can stop it |
| more | info, with both numbers |
| enough for what was weighed, but parts without a mass could change that | NOT CHECKED, with their names |

The 1.25 is our own choice, and the same number below which the gearbox chooser says "tight". A gearbox is taken to lose
10% in each planetary stage. Chains, belts and single gears are taken to lose nothing, so the real margin is a
little less.

## Other checks on things that move

- **`power.limits-to-set`** lists the current limit of every motor in one line. Copy it into the robot code. A
  gearbox or chain that is safe at 24 A can break at 40 A.
- **`power.belt-load`** compares the pull on each belt and chain with its rating, when the motor jams at that limit. The
  chain that keeps a claw level is judged by the weight behind it, and by what happens when the claw hits something.
- **`power.follower-ratio`** finds a joint that says `follows=..., ratio=...` when its chain turns it another way. Then the
  pictures of every pose are wrong too.
- **`power.chain-teeth`** finds a chain between two sprockets that are both bolted down, such as the one that keeps a
  claw level, when whole links do not fit from the teeth of the one to the teeth of the other.
- **`power.chain-adjuster`** warns of a chain that runs more than 18 in and has no turnbuckle or idler.
- **`power.loop-fit`** says how far the shafts of each belt and chain may be from where they are drawn, and warns when
  drilled holes are surely not good enough for that. "It fits if one printed guide drills the holes of both shafts" is
  no pass: `uv run frc-cad package` finds out whether one can.
- **`motion.hard-stops`** warns when a motor drives a joint into something that is not called a stop. If the part is
  made for that, put the word "stop" in its name.
- **The size rules of a season** warn when a height or reach is inside the limit by less than two hand-made joins can be
  out: 0.19 in with the numbers in `team/profile.yaml`.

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
