# Research

Done on 2026-12-25, before the framework was written. Each document names its sources, and says for each number
whether the maker published it, we measured it in the maker's CAD, or somebody said it on a forum. The numbers
themselves live in `src/frccad/catalog/data/`, where the code reads them.

| Document | What it settled |
|---|---|
| [01 Prior art](docs/research/01-prior-art.md) | Agents do better with calculated checks than with pictures alone. "Not checked" must be its own answer. A command line is enough, so there is no MCP server. Nobody we found generates drill guides |
| [02 CAD kernel and tools](docs/research/02-cad-kernel-and-tooling.md) | build123d for shapes, our own assembly tree, meshes for finding clashes, our own STEP and GLB writers, three.js for pictures |
| [03 Swerve and motors](docs/research/03-swerve-and-motors.md) | How the MK4i bolts to a frame, which motor parts it needs, what each NEO and Vortex can do |
| [04 MAXPlanetary and transmission](docs/research/04-maxplanetary-and-transmission.md) | Which gearbox stacks REV allows, what breaks first, and how belts, chain and gears are spaced |
| [05 Control system 2027](docs/research/05-control-system-2027.md) | SystemCore, power distribution, radio, sensors: sizes, plugs, holes, and what is still unknown |
| [06 Wheels, structure, suppliers](docs/research/06-wheels-structure-suppliers.md) | What REV, WCP, AndyMark, The Thrifty Bot and others sell, and what their sites publish |
| [07 FRC design practice](docs/research/07-frc-design-practice.md) | What strong teams build, with sizes and ratios, and which habits fail |
| [08 Season rules](docs/research/08-season-rules.md) | How the 2026 rules work and change, and what is announced for 2027 |
| [09 Manufacturing data](docs/research/09-manufacturing-and-engineering-data.md) | Drill sizes, screw strength, material data, printing fits, jigs, and shop safety |

## Still open

- The 2027 game and its rules, on January 9, 2027.
- How real game pieces squash and grip. No source has numbers that a simulation could trust, so measure them.
- What `KNOWN_ISSUES.md` and `COMPONENT_COVERAGE.md` list as unknown.
