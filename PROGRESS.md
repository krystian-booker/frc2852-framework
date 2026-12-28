# Progress

Last updated 2026-12-26. `ROADMAP.md` says what each phase must pass. `KICKOFF_READINESS.md` answers one question:
can an agent that has never seen this project use it?

## Where each phase stands

*Reviewed* means that somebody who did not write the code tried to break it. Every serious fault that they found was fixed,
and then checked again by running the reviewer's own example. Small ones that are left are in `KNOWN_ISSUES.md`.

| Phase | State | Reviewed |
|---|---|---|
| 0 Research and architecture | Done | Sources are kept in `docs/research/` |
| 1 Geometry, units, assembly | Done | Yes, together with the checks |
| 2 Catalog and makers' CAD | Done, and never complete: more parts can always be added | Partly: transmission parts, fasteners, motors and batteries |
| 3 Structure and fasteners | Done: Demonstration A | Yes |
| 4 Motors, bearings, power transmission | Done | Yes. The last repair, of the advice for belts beside a gearbox, was checked like that of Measure below |
| 5 Interfaces and generators | Done: Demonstrations B and C, an indexer, a shooter, an elevator, a linkage, a winch and a level arm | Yes |
| 6 Checks and calculations | Done: 107 checks, and 20 designs with a planted fault in `designs/defects/` | Yes |
| 7 Viewer and pictures | Done | Yes. The Measure tool took four rounds. The last repair was checked with the reviewer's own scenes, but not by the reviewer |
| 8 Electrical and drivetrain | Done: Demonstration D, also on smaller frames | Yes |
| 9 Shop documents and exports | Done: job cards, drawings, templates, drill guides, assembly sheets | Yes, on the computer. Nothing has been printed |
| 10 Whole robot | Done: Demonstration E | Yes |
| 11 Speed and regression tests | `frc-cad benchmark` times the main work and compares it with saved times from the same computer. Shapes are kept between runs | Yes |
| 12 Simulation | Works with invented grip. No result has been compared with a real robot | Yes |
| 13 Documents and readiness | Done. Two agents without background went from a manual to a robot | The two rehearsals were the review |

## The two rehearsals

An agent that had never seen this project got an invented game and worked alone.

1. **STOCKROOM**, given as text: a lift that puts crates on two shelves. It is on the branch `rehearse/kickoff`.
2. **RINGWORKS**, given as a PDF: an arm that hangs hoops on pegs. It is on the branch `rehearse/kickoff-2`.

Both reached a robot without errors, with a test that carries the game piece all the way, and all shop papers. What would
have led to a wrong part was fixed. The rest is in `KNOWN_ISSUES.md`. The crate robot is a record: it uses functions that
have moved since, so it works only with the framework on its own branch. The hoop robot was checked again with the
framework of commit 4024b08: no errors, all shop papers, and its 8 tests pass.

## Still to do before Kickoff

1. Put the work on `main`, push it, and make the repository public **before January 9, 2027 at noon Eastern** (rule R303).

## Waiting for a person

| What | Who | What it holds up |
|---|---|---|
| Measure the tools and stock that `uv run frc-cad doctor` lists | Anyone in the shop | Those numbers are assumed. Results that use them say so |
| Say which round bar and round tube the team has | Anyone in the shop | Parts turned from it are "not checked" |
| Print one drill guide, drill scrap, and measure the holes | Anyone in the shop | Nothing has been compared with metal yet |
| Compare `seasons/2026/` with the manual and sign it | A person who knows the rules | Every 2026 rule result says "not checked by a person" |
| The 2027 manual | FIRST, on January 9 | `seasons/2027/` holds only estimates until then |
| Last year's indexer, from Onshape | The team, when it has time | Comparing the simulation with something real |

## Test results

| When | What | Result |
|---|---|---|
| 2026-12-26 | Whole test suite at commit 5a26895 | 1,916 passed, 2 failed: both looked for guides that were not written yet |
| 2026-12-26 | The 117 faults from the reviews, run again | All fixed |
| 2026-12-26 | Whole test suite after merging the second wave of work | 2,347 passed. 7 failed, and pass since they were fixed. 4 more are marked as known gaps |
| 2026-12-26 | Drill guides on every plate of `demo_intake` | Every hole is reached, and every guide passes its own checks |
| 2026-12-26 | Whole test suite at commit 1661724 | 3,328 passed, 0 failed |
| 2026-12-26 | Whole test suite at commit b4ca522 | 3,584 passed. 1 failed, because an earlier test had left something behind. It passes since |
| 2026-12-26 | Whole test suite at commit 4024b08 | 3,658 passed, 0 failed |
| 2026-12-26 | `validate` and `package` for the ten designs at commit 4024b08 | No errors, and no card says "Do not make this part yet". Each design has 1 to 20 things that were "not checked" |

Everything ran on one Mac. GitHub is set up to test Linux, macOS and Windows; nobody has looked at those results.

## Technical debt

- Bought parts are simple shapes. Real CAD can be downloaded for 64 of them, and is not used by default.
- `demo_intake` gives dozens of warnings that a person must read through. Most are harmless, which hides the ones that matter.
- Two joints that collide only when both move are a warning, not an error.
- Plates, tubes and printed parts have no strength check.
- Browser tests can time out when the computer is busy. Run `tests/test_viewer.py` alone before believing a failure.
- `KNOWN_ISSUES.md` lists the numbers that are missing or doubtful.
