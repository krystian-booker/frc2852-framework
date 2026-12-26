# Progress

Last updated 2026-12-26. `ROADMAP.md` says what each phase must pass. `KICKOFF_READINESS.md` answers one question:
can an agent that has never seen this project use it?

## Where each phase stands

*Reviewed* means that somebody who did not write the code tried to break it, and that every fault found was fixed and
then checked again by running the reviewer's own example.

| Phase | State | Reviewed |
|---|---|---|
| 0 Research and architecture | Done | Sources are kept in `docs/research/` |
| 1 Geometry, units, assembly | Done | Yes, together with the checks |
| 2 Catalog and makers' CAD | Done, and never complete: more parts can always be added | Partly: transmission parts, fasteners, motors and batteries |
| 3 Structure and fasteners | Done: Demonstration A | Yes |
| 4 Motors, bearings, power transmission | Done | Yes |
| 5 Interfaces and generators | Demonstrations B and C work, and so do an indexer, a shooter, an elevator, a linkage and a winch. The intake cannot get a ball over the bumper yet: being fixed | **Being reviewed now** |
| 6 Checks and calculations | Done. `designs/defects/` has 20 designs with a planted fault: 18 are caught. The other 2, and variants of 2 more, are gaps that are being closed | Yes |
| 7 Viewer and pictures | Done | Used daily, but **not reviewed** on its own |
| 8 Electrical and drivetrain | Demonstration D is built | The first version yes, the finished one is **being reviewed now** |
| 9 Shop documents and exports | Done | Yes, except guides for plates larger than the printer, added on 2026-12-26 |
| 10 Whole robot | **Being built now** | |
| 11 Speed and regression tests | `frc-cad benchmark` times the main work and compares it with saved times from the same computer | **Not yet** |
| 12 Simulation | The groundwork is done: `docs/guides/simulation.md`. No result has been compared with a real robot | **Being reviewed now** |
| 13 Documents and readiness | Guides written. The test with a new agent is **not done** | |

## Being worked on now

Five pieces of work, each on its own branch `fix/<name>`: fastening, shop documents, checks, wiring and command line, and
the whole robot with a better intake. At the same time, three reviewers test the new generators.

## Still to do before Kickoff

1. Merge those five, and look at pictures of every design and pose.
2. Fix what the reviewers find.
3. Give the repository to an agent that knows nothing about it, and fix whatever stops it.
4. Put the work on `main`, push it, and make the repository public **before January 9, 2027 at noon Eastern** (rule R303).

## Waiting for a person

| What | Who | What it holds up |
|---|---|---|
| Measure the tools and stock that `uv run frc-cad doctor` lists | Anyone in the shop | Those numbers are assumed. Results that use them say so |
| Say which round bar and round tube the team has | Anyone in the shop | Parts turned from it are "not checked" |
| Print one drill guide, drill scrap, and measure the holes | Anyone in the shop | Nothing has been compared with metal yet |
| Compare `seasons/2026/` with the manual and sign it | A person who knows the rules | Every 2026 rule result says "not checked by a person" |
| The 2027 manual | FIRST, on January 9 | `seasons/2027/` holds only estimates until then |
| Last year's indexer, from Onshape | The team, once the simulation works | Comparing the simulation with something real |

## Test results

| When | What | Result |
|---|---|---|
| 2026-12-26 | Whole test suite at commit 5a26895 | 1,916 passed, 2 failed: both looked for guides that were not written yet |
| 2026-12-26 | The 117 faults from the reviews, run again | All fixed |
| 2026-12-26 | Whole test suite after merging the second wave of work | 2,347 passed. 7 failed, and pass since they were fixed. 4 more are marked as known gaps |
| 2026-12-26 | Drill guides on every plate of `demo_intake` | Every hole is reached, and every guide passes its own checks |

Everything ran on one Mac. GitHub is set up to test Linux, macOS and Windows; nobody has looked at those results.

## Technical debt

- Bought parts are simple shapes. Real CAD can be downloaded for 64 of them, and is not used by default.
- `demo_intake` gives dozens of warnings that a person must read through. Most are harmless, which hides the ones that matter.
- Two joints that collide only when both move are a warning, not an error.
- Plates, tubes and printed parts have no strength check.
- Browser tests can time out when the computer is busy. Run `tests/test_viewer.py` alone before believing a failure.
- `KNOWN_ISSUES.md` lists the numbers that are missing or doubtful.
