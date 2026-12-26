# Roadmap

Each phase is finished when its test is passed, and not before. `PROGRESS.md` says where each one stands.

| Phase | What | It is finished when |
|---|---|---|
| 0 | Research and architecture | The decisions are written down, with sources |
| 1 | Geometry, units, assembly | A part is built once and used many times. Wrong units, wrong joins and wrong keys are refused by tests |
| 2 | Catalog and makers' CAD | Every number has a source and a status. No maker's file is in the repository |
| 3 | Structure and fasteners | Demonstration A: a tube frame with gussets, bolts and rivets passes every check |
| 4 | Motors, bearings, power transmission | Belts, chain, gears and gearboxes are chosen from real products, and hand calculations agree |
| 5 | Interfaces and generators | Demonstration B, a powered roller, and C, a pivoting intake. Each does its job in a test |
| 6 | Checks and calculations | Every check finds a planted fault, and defective designs are caught |
| 7 | Viewer and pictures | An agent can look at any design, pose and problem without opening a window |
| 8 | Electrical and drivetrain | Demonstration D: a complete MK4i drivetrain with battery, electronics and bumpers |
| 9 | Shop documents and exports | A student can make a part from its job card alone. STEP opens in other programs |
| 10 | Whole robot | Demonstration E: drivetrain and mechanism together, moving, checked and exported |
| 11 | Speed and regression tests | An edit is checked again in seconds, and slow-downs are noticed |
| 12 | Simulation | A design can be run in a physics engine, with measured properties, and compared with a real robot |
| 13 | Documents and readiness | An agent that knows nothing about this project designs, checks and delivers a mechanism alone |

## Must be done before Kickoff, January 9, 2027 at noon Eastern

Phases 0 to 11 and 13. Also: **the repository is public**, because rule R303 lets a team use earlier work only if it was
published before Kickoff.

## May continue in the season

- Phase 12: judging designs in simulation. It needs measured balls, wheels and a known mechanism to compare with.
- More mechanisms, as the game asks for them.
- Better numbers for everything that is still assumed.

## At Kickoff

`docs/guides/season-updates.md` has the steps. In short: write the season package from the manual, have a second person
compare every number with it, change the season in the designs, and run every check again.
