# 01 Prior art: AI-agent CAD and FRC CAD automation

Research date: 2026-12-25. Scope: other people's agent-built CAD, FRC part libraries and calculators, build123d and CadQuery libraries, MCP servers for CAD, and published lessons about agents checking their own CAD.

How to read the numbers here. A figure given with a link is what that source says about itself. Nobody has checked it for us, so treat it as `provisional`. A figure marked **(my count)** was counted from the downloaded source or data file, so treat it as `calculated`. Nothing in this report is `manufacturer_verified`. No code from any of these projects was run.

## Summary: what matters for our design

1. **Place parts by named interface, not by world coordinate.** The BeforeCore robot, the closest match to our project, places everything by hand in world coordinates. Nothing in it links a hole to the part the hole is for, so a stray hole got through. A declared connection would show that at once. FRCDesign's newest tools go the other way: a part *declares* what belongs on it, on a named connector.
2. **Calculated checks help agents far more than pictures do.** Cadsense measured this on a real FRC assembly with eight known faults. A small model found 0.8 of 8 when it had pictures and an unsorted list of overlaps. It found about 6 of 8 once the tool worked out gear spacing, belt ends and missing bearings, sorted the overlaps, and gave it clear review steps. Pictures still matter, but for shape and layout, not for size or fit.
3. **Never print one big "all good".** In build123d-mcp, a check that answered `conforms: true` made results *worse*, because the agent took it as permission to stop. Report findings, what was examined, and what was not checked.
4. **"Not checked" must be its own result with its own exit code.** text-to-cad uses 0 for OK, 1 for failed, 2 for refused and 3 for not checked, "never a pass".
5. **Fasteners must be in the checks.** BeforeCore leaves 104 of its 325 part calls out of the collision test, mostly screws **(my count)**.
6. **Tell the agent what the shop can do, in a file.** A repeated complaint in the long Chief Delphi threads is CAD that looks fine and cannot be built.
7. **Do the layout first and ask for a go/no-go.** BeforeCore's first full design was called "pretty bad" by its author. Research plus a rough mockup before detail fixed it.
8. **A CLI with JSON output and a short instruction file is enough. An MCP server is not needed for Claude Code or Codex.** The studies disagree on cost, but none shows a real gain in success for a local tool. See [the verdict](#is-an-mcp-server-worth-it).
9. **I found nobody generating jigs or drill guides.** A text search of the project repositories below found none, apart from guides that vendors sell. Expect to design and test that part ourselves.

## Comparison table

| Project | What it is | How parts are placed | Checks | Rendering | Licence |
|---|---|---|---|---|---|
| [BeforeCore robot](https://github.com/edanliahovetsky/opus-5-6-beforecore-2027-robot) | Whole robot, build123d, 751 parts in the published data **(my count)** | World coordinates from one shared numbers file | Mesh collision with swept joints, empty holes, weight, 41 rule rows | Own web viewer, plus a render command that uses the viewer | **None found.** Read it, do not copy it |
| [Astra robot](https://www.chiefdelphi.com/t/astra-a-new-paradigm-for-frc-vibecading/523880) | Whole robot in Inventor, driven by scripts | A "primary geometry" part, then assemblies | Not described in detail | Inventor views | Not stated |
| [CadCove-FRC](https://github.com/gfleming1992/CadCove-FRC) | CadQuery plus simulator, 1,958 placed parts | Coordinates, with optional mates in each part's own frame | Solid validity, mate error, physics | WebGPU view in VS Code, capture command | MIT for its own code |
| [Cadsense](https://github.com/johari-dev/cadsense) | Reviews existing CAD, makes no CAD | Reads placements only | Drive train, solid overlap, duplicates, travel, compression | Headless browser, comments pinned to parts | MIT |
| [text-to-cad](https://github.com/earthtojake/text-to-cad) | General build123d agent tool | Coordinates or build123d joints | Exact overlap by pose, manufacturability by process | `snapshot` command, same picture as the viewer | MIT |
| [build123d-mcp](https://github.com/pzfreo/build123d-mcp) | MCP server that runs build123d | build123d code | Validity, measurements, export re-check | PNG in a separate process | Apache-2.0 |
| [CAD/CAE Copilot](https://github.com/armpro24-blip/cad-cae-copilot) | MCP server, build123d plus stress analysis | build123d code | CalculiX stress, coarse and fine mesh | Browser workbench | MIT |
| [CadQuery MCP server](https://github.com/CadQuery/cadquery-contrib/tree/master/mcp-server) | MCP server that runs CadQuery | CadQuery code | Volume, size, counts | PNG or line drawing | MIT |
| [ipt-mcp](https://github.com/bimwright/ipt-mcp) | MCP server for Inventor, 155 tools | Inventor constraints | Interference, freedom, BOM | Inventor | Apache-2.0 |
| [onshape-mcp](https://github.com/altendky/onshape-mcp) | MCP server for Onshape, early stage | Onshape API | None found | Screenshots | MIT or Apache-2.0 |
| [FRCDesignApp](https://github.com/frcdesign/FRCDesignApp) | FRC parts library app for Onshape | Mate connectors, with parts declared by features | Refuses parts that do not fit the hole | Onshape | MIT |
| [ReCalc](https://github.com/tervay/recalc) | FRC calculators, vendor data, MCP server | Not CAD | Tested maths | Web page | MIT |
| [bd_warehouse](https://github.com/gumyr/bd_warehouse) | Standard parts for build123d | build123d joints named `a` and `b` | None | None | Apache-2.0 |

## Findings

### 1. BeforeCore robot (build123d, one agent run)

Sources: [repository](https://github.com/edanliahovetsky/opus-5-6-beforecore-2027-robot) and [author's thread](https://www.chiefdelphi.com/t/climbing-the-agentic-cad-exponential-a-step-change-in-vibecading/527436).

**Structure.** One file, [`robot/params.py`](https://github.com/edanliahovetsky/opus-5-6-beforecore-2027-robot/blob/main/robot/params.py), holds every key dimension and loads no CAD. Belt centre distances are solved from tooth counts there, so belts fit by construction. Each subsystem is one module that adds parts to a shared model.

**Placement.** The `add` function in [`robot/lib.py`](https://github.com/edanliahovetsky/opus-5-6-beforecore-2027-robot/blob/main/robot/lib.py) says "Everything is placed in WORLD coordinates at the zero pose of its group". There are no joints or named faces. Moving parts belong to a group with an axis and a range, set out in [`robot/kinematics.py`](https://github.com/edanliahovetsky/opus-5-6-beforecore-2027-robot/blob/main/robot/kinematics.py), and named poses such as `start` and `climbed` are stored as data.

**Checks.**

- Collision: [`robot/interference.py`](https://github.com/edanliahovetsky/opus-5-6-beforecore-2027-robot/blob/main/robot/interference.py) uses triangle meshes, and samples each joint in steps through its travel. It tests the game piece path and the wires too. It exits with code 1 on any hit.
- 104 of 325 part calls in the ten subsystem modules pass `collide=False`, and 168 pass `fits=`, a list of name fragments that are allowed to touch **(my count)**. A name fragment allows more than the author meant, and it records no reason.
- Empty holes: `robot/holes.py` finds every round hole in custom parts that has nothing in it. Exceptions need a written reason. This is the most useful idea in the repository for us.
- Rules: `robot/checks.py` gives 41 rows, all marked OK in the published data **(my count)**. Several compare one parameter with another rather than measuring the model, so they cannot fail in an informative way.
- No drawings, drill templates, tolerance checks, tool-access checks or assembly-order checks were found in the repository.

**Rendering.** A command-line preview uses the web viewer's own drawing code, with named views, hide and show, joint settings, zoom and explode. The export is one GLB with a node per part plus a `manifest.json` holding parts, groups, poses, bill of materials and check results. Subsystems are rebuilt only when their own code, or code they import, changes.

**What went wrong, according to the author** ([thread](https://www.chiefdelphi.com/t/climbing-the-agentic-cad-exponential-a-step-change-in-vibecading/527436) and [README](https://github.com/edanliahovetsky/opus-5-6-beforecore-2027-robot#readme)):

- The first full design was "pretty bad", with wrong proportions and a high centre of mass. The fix was to research real robots, then make a mockup for a go/no-go.
- A roller would have rubbed a held game piece until it burned.
- There was a hole with no purpose.
- The belly pan could not come off. When asked for a removable cover, the lead agent told its helpers to avoid tools, so they never used ordinary screws. The result was ten quarter-turn fasteners.
- The first film showed parts going together in the wrong order.
- The author says they "purposely did not thoroughly QA everything".

These faults were found by a person. The agents had already run collision and rule scripts and looked at about 800 pictures. As far as I can see, none of those checks asked "can this come apart?", "does this roller rub?" or "what is this hole for?".

The README states that "Nothing here has been built or tested". The design notes include a good section titled ["Not proven, test these first"](https://github.com/edanliahovetsky/opus-5-6-beforecore-2027-robot/blob/main/docs/design.md).

**Not usable for our team as designed.** It uses [Kraken motors](https://github.com/edanliahovetsky/opus-5-6-beforecore-2027-robot#readme), and one axle plug is described as "welded in" ([`robot/intake.py`](https://github.com/edanliahovetsky/opus-5-6-beforecore-2027-robot/blob/main/robot/intake.py)).

### 2. Chief Delphi threads: what people say goes wrong

**Astra robot** ([129-post thread](https://www.chiefdelphi.com/t/astra-a-new-paradigm-for-frc-vibecading/523880)). The author began with an MCP server for Inventor and then found that the agent "ended up doing most of the modeling through scripts calling Inventor's API directly". Reported faults include parts in the wrong order on shafts and bolts facing the wrong way. Reviewers pointed out:

- Build steps with false precision, such as a "36.86990-degree bend" ([post 96](https://www.chiefdelphi.com/t/523880/96)). A person cannot make that.
- A bill of materials with no product links ([post 96](https://www.chiefdelphi.com/t/523880/96)).
- Bumpers that were added although the prompt said not to ([post 96](https://www.chiefdelphi.com/t/523880/96)).
- Far too many dimensions, each its own parameter ([post 34](https://www.chiefdelphi.com/t/523880/34)).
- No thought for tolerance, fastener access or assembly order ([post 104](https://www.chiefdelphi.com/t/523880/104)).

**Build123d clock thread** ([100-post thread](https://www.chiefdelphi.com/t/527078)). The author moved from a graphical CAD program to build123d because the model was "effectively CADDING BLIND" ([post 1](https://www.chiefdelphi.com/t/527078/1)). Useful points:

- Early parts could not be made because the agent had "no idea what your fabrication capabilities are" ([post 5](https://www.chiefdelphi.com/t/527078/5)). A written list of machines and materials, plus small test coupons for cut width and fit, fixed it ([post 13](https://www.chiefdelphi.com/t/527078/13)).
- One reader thought prompting saves time when building an assembly but "feels like a horrible workflow" for maintaining it ([post 24](https://www.chiefdelphi.com/t/527078/24)). Moving work back and forth between agent CAD and human CAD is the "roughest part right now" ([post 20](https://www.chiefdelphi.com/t/527078/20)).
- A student spent about 500,000 tokens on a turret ring and cable chain. The parts did not mate correctly, and the student remade it by hand ([post 31](https://www.chiefdelphi.com/t/527078/31)).

**Opinion thread** ([522564](https://www.chiefdelphi.com/t/522564)). A 31-part intake made from one prompt had "Lots of issues", and its motor had no gear reduction modelled ([post 15](https://www.chiefdelphi.com/t/522564/15)). Another user found the Fusion MCP good for finding loose sketches and default names, but "Not so great" at "does this subsystem work" or "does this collide with something else" ([post 14](https://www.chiefdelphi.com/t/522564/14)). One team shared its [rule list for an automatic CAD review](https://www.chiefdelphi.com/t/522564/40): default names, no material, material not on the approved list, features in error. Another wants fast mockups at kickoff more than finished CAD ([post 47](https://www.chiefdelphi.com/t/522564/47)).

### 3. Cadsense: the best evidence on what helps an agent

[Cadsense](https://github.com/johari-dev/cadsense) reviews finished FRC CAD. It is worth copying ideas from because its author keeps a [test with an answer key](https://github.com/johari-dev/cadsense/blob/main/apps/server/src/cad/CadReviewEvaluation.md): a real 2013-style transfer with eight confirmed faults.

| Model | Before | After the calculated checks and review steps |
|---|---|---|
| Small model (GPT-6-Luna) | 0.83 of 8 (3 runs) | 6.33 of 8 (3 runs) |
| Strong model (Opus 5.5) | 6.50 of 8 (2 runs) | 7.83 of 8 (3 runs) |

The author warns that this is a spot check, not a benchmark. The scores before and after for the small model come from two rounds of the same test.

Lessons from its documents:

- **The [drive-train check](https://github.com/johari-dev/cadsense/blob/main/apps/server/src/cad/CadDrivetrain.md)** tests gear centre distance, belt and chain length, belts with a bare end, shafts with no bearing, and the power path from each motor. It has to guess roles from part names such as `70T 5M 9mm Wide Belt`. Our framework knows the roles already, so ours can be exact.
- **An unsorted list is ignored.** On an 88-part assembly, box overlap gave 312 leads and exact overlap still gave 65. The small model dismissed the whole list. [Sorting it and adding a plain-language reading](https://github.com/johari-dev/cadsense/blob/main/apps/server/src/cad/CadChecks.md) to each row put the real faults at the top.
- **Bad meshes are reported as unknown, never as clear** ([same page](https://github.com/johari-dev/cadsense/blob/main/apps/server/src/cad/CadChecks.md)).
- **Long ids get copied wrongly.** Agents swapped characters in 64-character ids. Short ids removed the errors.
- **Speed.** Exact mesh overlap on an 807-part, 4.6-million-triangle chassis takes about 15 s. A 1,208-part robot with detailed screw threads filled 4 GB of memory until each pair was freed after use ([same page](https://github.com/johari-dev/cadsense/blob/main/apps/server/src/cad/CadChecks.md)).
- **A short [design brief](https://github.com/johari-dev/cadsense/blob/main/apps/server/src/cad/CadDesignBrief.md)** answers three questions: what is it, what moves, and what is missing or a stand-in. The agent may suggest edits but may not write it.

### 4. text-to-cad: the best command-line design

[text-to-cad](https://github.com/earthtojake/text-to-cad) is build123d scripts, a `cad` command and [agent instructions](https://github.com/earthtojake/text-to-cad/blob/main/skills/cad/SKILL.md). Ideas to copy:

- **Exit codes:** 0 OK, 1 failed, 2 refused, and 3 not checked: "something was not judged, never a pass". Each finding carries the part, the value and the limit.
- **Overlap is exact and poses are listed.** The [interference command](https://github.com/earthtojake/text-to-cad/blob/main/skills/cad/references/inspection-and-validation.md#interference) uses meshes only to rule pairs out, then measures the true solids. "A fit is named, never inferred." It says what it could not see, such as the travel between two poses.
- **Exact checks are slow the first time.** Its own figure is ten minutes for a 700-part humanoid on four cores, mostly from eight pairs of large curved surfaces. Answers are kept, so later runs measure only what changed.
- **Test the test.** "Trust a check you wrote only once you have seen it fail on a planted fault."
- **Review from the inside out:** a part alone, then the parts that move together, then both ends of travel, then the whole.
- **A floating part is a fault.** A part that should touch another must measure zero distance to it.
- **[Pitfalls of build123d joints](https://github.com/earthtojake/text-to-cad/blob/main/skills/cad/references/kinematics.md):** a part moved after it was joined does not carry the join with it, `connect_to` cannot place a part inside a nested assembly, and `LinearJoint` can turn a part on end with no warning.
- **The hand-off** must say which checks ran, what no check covered, and every assumption.

### 5. build123d-mcp: lessons paid for by a benchmark

The [changelog](https://github.com/pzfreo/build123d-mcp/blob/main/CHANGELOG.md) records results from repeated benchmark runs. The project claims a score rise from 0.360 to 0.457 and valid solids from 88% to 100% ([README](https://github.com/pzfreo/build123d-mcp#readme)). That is its own claim.

- **The stop signal (#362).** Runs that used `verify_spec` scored worse on average. A `conforms: true` answer "appears to read to an autonomous agent as a stop signal", even when the agent had just named a fault. It is now off by default.
- **Say where, not just what.** Agents "repair blind" when told only that a solid is invalid. It cost 50 to 70 calls per part in about 29 of 81 runs. A tool that gives coordinates was added.
- **A silent pass (#381).** On large shapes the check ran out of time and fell back to a method that always reported zero open edges.
- **Check the written file.** Some solids passed in memory and were broken in the STEP file. The export now reads the file back and checks that.
- **Rendering killed the session** in about 17 of 81 runs, because one kernel call could not be stopped. Rendering moved to its own process.
- **A vague warning is worthless.** None of 14 "brittle" flags was a real problem until the tool gave reasons.
- **Too many tools (#367).** A list of 35 to 40 tools makes clients hide them behind a search step. A [later proposal](https://github.com/pzfreo/build123d-mcp/blob/main/docs/tool-surface-consolidation-proposal.md) cuts the list and requires unknown fields to fail.
- **[Evidence levels](https://github.com/pzfreo/build123d-mcp/blob/main/docs/design-conformance-proposal.md):** measured, structural, recognised, robust, asserted, unverified. "UNVERIFIED requirements are NOT met."

### 6. CadCove-FRC

[CadCove-FRC](https://github.com/gfleming1992/CadCove-FRC) pairs CadQuery with a robot simulator. "The primary agent interface is files plus command-line tools", with [MCP as an extra for editors](https://github.com/gfleming1992/CadCove-FRC#readme).

- **Size and speed.** The example robot has [1,958 placed parts from 429 different shapes](https://github.com/gfleming1992/CadCove-FRC/blob/main/docs/NATIVE-CADQUERY-PROFILE.md). A cold build took 97 s and an unchanged rebuild 7 s, on one computer and one run each. Sharing shapes is what makes that possible.
- **Seasons are data.** The 2026 package holds links to the manual, not its text, because FIRST asks that its files not be re-hosted ([workflow page](https://github.com/gfleming1992/CadCove-FRC/blob/main/docs/FRC-AGENT-WORKFLOW.md)). An [unknown season never falls back](https://github.com/gfleming1992/CadCove-FRC/blob/main/docs/SEASON-PLUGINS.md) to an older one.
- **The viewer keeps the last good model** when a build fails ([test page](https://github.com/gfleming1992/CadCove-FRC/blob/main/docs/WINDOWS-CHECK.md)).
- **One instruction file, three pointers.** `AGENTS.md`, `CLAUDE.md` and the Copilot file all [point to one shared file](https://github.com/gfleming1992/CadCove-FRC/blob/main/docs/AGENT-QUICKSTART.md).
- Commenters on its [thread](https://www.chiefdelphi.com/t/525377) asked what problem it solves, who it is for, and how its output was checked. Our README should answer those first.

### 7. FRC part libraries and Onshape tools

- **MKCad** is a library of ready-made FRC parts for Onshape, with [weights, part numbers and four generators](https://milkenknights.com/resources) for chain paths, shafts, hole-patterned tube and VersaPlanetary gearboxes. I found no licence for the CAD.
- **FRCDesignApp and its library** ([repository](https://github.com/frcdesign/FRCDesignApp)). The [auto-assembly design](https://github.com/robot-education/robot-code/blob/main/docs/auto-assembly.md) is the best placement idea I found. When a feature cuts a bearing hole, it also records which part belongs there, on a named connector with a fixed direction. The app then inserts the real part on that connector. If the part does not fit the cut, it is refused with a reason. A simple block can stand in and be swapped later on the same mates. Status: built, but mostly untried in Onshape.
- **Its warning about library data:** the models "are a team's, not the vendor's". One tube with a 0.093 in wall is named as 0.0625 in ([COTS notes](https://github.com/robot-education/robot-code/blob/main/docs/cots-research.md)). Check every dimension against the vendor.
- **[FRCDesign.org assembly practice](https://www.frcdesign.org/best-practices/assembly-setup/):** fix each rigid subassembly to one "origin cube", put one connector on the layout sketch for each moving joint, and use simplified vendor models. The [layout sketch page](https://www.frcdesign.org/best-practices/master-sketch-setup/) says to start with drive train, bumpers and extension limits, then draw every state of each mechanism.
- **FeatureScripts.** A [community list](https://github.com/dcowden/featurescript) has 95 entries, such as lap joints, kerf compensation and lightening pockets.
- **Onshape's limits.** Student, free and standard accounts get [2,500 API calls per user per year](https://onshape-public.github.io/docs/auth/limits/). One user reported that a basic gearbox made through the API would use about 10 to 15% of that ([post 100](https://www.chiefdelphi.com/t/527078/100)). Do not make our core depend on it.

### 8. Calculators

- **[ReCalc](https://github.com/tervay/recalc)** (MIT) covers arms, belts, chains, flywheels, gears, intakes, elevators, motors and ratios. It keeps vendor data as YAML and has [an MCP server](https://reca.lc/mcp) with one tool per calculator. Its rule: "a wrong number is worse than a missing feature" ([AGENTS.md](https://github.com/tervay/recalc/blob/main/AGENTS.md)). When a setup cannot be solved, the tool returns an [error instead of zeros](https://github.com/tervay/recalc/blob/main/app/lib/mcp/tool.ts), because an agent could read a zero as a real size.
- **[AMB Robotics Calculator](https://ambcalc.netlify.app/mechanism)** covers ratios, trajectory, drive trains and beam strength. FIRST [lists both it and ReCalc](https://www.firstinspires.org/resources/library/frc/technical-resources).
- **JVN Design Calculator** is the long-standing spreadsheet, [first made for FRC](https://game-manual-0.readthedocs.io/en/stable/docs/motor-guide/jvn-calculator.html). Its [original page](https://johnvneun.com/calc) returned 404 on the research date.

These are good for cross-checking our maths. Record a few worked examples as tests.

### 9. build123d and CadQuery libraries

- **Large assemblies.** The [build123d guide](https://github.com/gumyr/build123d/blob/dev/docs/how_to/assemblies.rst) builds an assembly as a tree of labelled compounds. Shared copies matter: 100 screws take 550 KB and about 1/4 s, against 51,938 KB and about 5 s with full copies.
- **Motion.** [`sweep(part, path)`](https://github.com/gumyr/build123d/blob/dev/docs/how_to/motion_interference.rst) gives the exact space a part passes through on a straight move. Turns are approximate.
- **Joints.** A [build123d joint](https://github.com/gumyr/build123d/blob/dev/docs/how_to/joints.rst) is a named frame with one kind of movement. It does not know what it fits. I joined a 1/2 in shaft to a 3/8 in bore in build123d 0.15.0 and got no error, only 704 mm³ of overlap (`calculated`). We need our own typed layer on top. In 0.15.0 `connect_to` also gives a deprecation warning and says to use `attach`.
- **Examples.** The examples folder holds single parts and small models. I found no large machine there. BeforeCore is the largest build123d robot I found.
- **[bd_warehouse](https://github.com/gumyr/bd_warehouse)** has bearings, bushings, fasteners, gears, sprockets, threads and hole types, including 10-32 screw data. Many parts carry joints named `a` and `b`. I found no timing belts or pulleys, no hex-bore bearings and no FRC parts in it. [cq_warehouse](https://github.com/gumyr/cq_warehouse) is the CadQuery version, and [cq_gears](https://github.com/meadiode/cq_gears) makes gears.
- **CadQuery's solver** places parts by [minimising the error in a set of constraints](https://cadquery.readthedocs.io/en/latest/assy.html). With too few constraints a part may not move, or may settle in an unintended place. A direct "this face to that face" join has one answer, so it is safer for agents.

### 10. Published evidence on agents that check their own renders

- **[CADSmith](https://arxiv.org/html/2603.26512v1)** (100 test parts) gave a judge both exact measurements and three rendered views. Taking the pictures away made no real difference on easy and medium parts. On hard parts the mean shape error rose from 1.42 to 49.68. So pictures catch gross errors in complicated shapes.
- **The same paper shows the limit.** A quadcopter frame had small gaps between its arms and its hub. It passed the measurements *and* the visual judge. Only a check that asks "do these two parts touch?" would have caught it.
- **[Hephaestus-CCX](https://arxiv.org/html/2605.17448v2)** (50 engineering briefs) used 21 fixed views. The effect was mixed: one model went from 19.4% to 29.3% of requirements met, and another barely moved. Seven views were sometimes as good as 21. Across 400 first attempts, none met every requirement.
- **[AADvark](https://arxiv.org/abs/2604.15184)** targets assemblies that move. Its abstract says earlier systems could not build them, and that adding a constraint solver gave the agent a strong check.

## Is an MCP server worth it?

**No, not as the main interface. Build the CLI first.** Consider a small MCP server only if one of the cases below turns up.

What the tests say:

| Source | Test | Result |
|---|---|---|
| [Scale](https://labs.scale.com/blog/mcp-vs-cli) | 50 long tasks, 4 models | Newest models do equally well with either. "CLI is not a better tool interface than MCP by default." The CLI took more turns. MCP was cheaper for one model and the CLI for another |
| [70-run test](https://hackernoon.com/mcp-vs-cli-for-ai-agents-what-70-claude-code-runs-actually-showed) | Claude Code, 5 tasks | 100% success for both. 49 idle tools cost 596 tokens with tool search on, and 7,185 with it off. When the MCP server failed, every run that had a CLI to fall back on finished, and every run without one failed |
| [120-run test](https://mariozechner.at/posts/2025-08-15-mcp-vs-cli/) | Claude Code, 3 tasks | 100% for both. MCP 23% faster. "The protocol is just plumbing" |
| [Checkly](https://www.checklyhq.com/blog/mcp-vs-cli-token-efficiency/) | Claude Code, 1 task, 3 runs each | About the same number of tokens |

Why the CLI fits this project:

1. **Both agents have a shell and can read files,** and a render is just a PNG on disk. text-to-cad, CadCove and BeforeCore all work this way.
2. **The same command serves a student, an agent and CI.** An MCP tool mainly serves the agent.
3. **CAD jobs are long.** Codex stops an MCP tool after [60 s by default](https://developers.openai.com/codex/mcp), and Cadsense had to [work around that limit](https://github.com/johari-dev/cadsense/blob/main/apps/server/src/cadMcp/CadMcp.md).
4. **The best argument for MCP is a warm session,** since the CAD kernel is slow to start. A CLI can have that too: text-to-cad uses a background server and CadCove a `cad-session` command.
5. **Agents drift to scripts anyway,** as the Astra author found.

The old claim that MCP "eats the context" is no longer a good reason against it in Claude Code, where [tool search is on by default](https://code.claude.com/docs/en/mcp).

An MCP server would earn its place for a chat app that has no shell, or for showing a model to a person inside the app (text-to-cad ships one such tool, `cad_show`). If we add one, make it a thin wrapper over the CLI's own functions, with fewer than ten tools and no logic of its own.

## Ideas to adopt, ranked

1. **Typed, named interfaces.** Each has a fixed axis direction and a statement of what it fits. Joining a wrong pair is an error with a reason. *(FRCDesign auto-assembly)*
2. **Findings, never a verdict.** Each has the part, value, limit, place and fix. State how many things were examined. Give "not checked" its own exit code. *(text-to-cad, build123d-mcp)*
3. **Power-path checks from declared roles:** gear centres, belt and chain length, both ends of each belt, bearings on each shaft, motor to roller. *(Cadsense)*
4. **A shop file** listing machines, stock, fasteners and approved materials, checked against every made part. *(Chief Delphi threads)*
5. **Every hole has a job, every part is held.** Report holes with nothing in them and parts that touch nothing. *(BeforeCore, CADSmith's missed gap)*
6. **Three-stage overlap:** boxes, then meshes, then exact solids. Keep answers between runs. Include the screws. Declare each intended overlap on the join, with its kind. *(text-to-cad, Cadsense)*
7. **A layout stage with a go/no-go** before detail: drive train, bumpers, extension limits, game piece path, every pose. *(BeforeCore, FRCDesign.org)*
8. **One numbers file with derived values,** such as belt centre distances from tooth counts. *(BeforeCore)*
9. **Joint travel sampled, with the gaps between samples stated.** Use exact sweeps for straight moves. *(BeforeCore, build123d)*
10. **A source and status on every value,** and an error rather than a zero when something cannot be solved. *(ReCalc, build123d-mcp)*
11. **A render command that matches the viewer,** with named views, isolate, section, pose and explode, run in its own process. Start with about seven views. *(text-to-cad, BeforeCore, Hephaestus)*
12. **Read exported STEP files back** and check solids, names and volume. *(build123d-mcp)*
13. **A planted-fault test for every check.** *(text-to-cad)*
14. **Our own answer-key test:** a small assembly with known faults, run against agents now and then to see whether our tools help. *(Cadsense)*
15. **A short design brief** per project: what it is, what moves, what is a stand-in. *(Cadsense)*
16. **Share repeated shapes** and cache by content. *(build123d, CadCove, BeforeCore)*
17. **Season rules as replaceable data** that link to the manual. *(CadCove)*
18. **A viewer that keeps the last good model.** *(CadCove)*
19. **A hand-off section, "Not proven, test these first".** *(BeforeCore, text-to-cad)*

## Mistakes to avoid, ranked

1. A single "passes everything" message. Agents stop there.
2. A check that runs out of time, or meets a bad mesh, and reports clear.
3. Leaving screws out of the collision test because they are noisy.
4. Allowing overlaps by matching part names.
5. Checks that compare a parameter with itself instead of measuring the model.
6. Judging size or fit from a picture.
7. Long unsorted lists of findings.
8. Trusting a community model's dimensions or part number without checking the vendor.
9. Fallbacks that hide failure. BeforeCore has [several](https://github.com/edanliahovetsky/opus-5-6-beforecore-2027-robot/blob/main/robot/lib.py) `try` blocks that catch any exception.
10. Orders to helper agents with no reason given. "Avoid tools" became ten quarter-turn fasteners.
11. Build steps with more decimals than a drill press can hold. Round to what the shop can measure and say how to measure it.
12. Rendering or meshing in the same process as the session.
13. Making Onshape's API part of the core.
14. Long ids that agents must copy by hand.
15. Extra features nobody asked for.

## Implications for the framework

The core that exists in `src/frccad` today already has typed interfaces, fits declared on joins, an `unresolved` outcome that is never a pass, a three-stage overlap check and content-based caching. The evidence above supports those choices. What it adds:

- **CLI exit codes.** Use 0 clear, 1 problems found, 2 bad request, 3 nothing wrong found but something was not checked. Keep `--json` output stable and documented.
- **End every check run with what it did not cover,** and avoid the words "all checks passed".
- **Sort findings by consequence** and put one plain sentence on each. Cap the printed list and say how many more there are.
- **Write these checks early,** since they are close to what helped agents in the Cadsense test: power path, belt and chain ends and length, gear centres, unsupported shafts, duplicate parts. Add floating parts and empty holes, which got past the agents in CADSmith and BeforeCore.
- **Every new check ships with a test containing a planted fault.**
- **Compare the shop file with every made part,** and stop with an error when a part needs a process the team does not have.
- **Tool access and assembly order need our own design.** I found no working example of wrench clearance or shaft loading order to copy, only complaints that they are missing.
- **I found no drill-guide or jig generator to copy.** Derive ours from the same hole list as the part, so they cannot disagree.
- **Belts, pulleys, hex bearings and MAXPlanetary parts** must be written by us. Fasteners and round bearings can start from bd_warehouse data after comparison with vendor drawings.
- **Keep `AGENTS.md` and `CLAUDE.md` as short pointers** to one shared guide.
- **When work is split between agents,** give each one its interface frames and limits as data, plus the reason for each constraint.
- **Licences.** Do not copy code from the BeforeCore repository. MIT and Apache-2.0 projects can be reused if their notices are kept.

## Conflicts between sources

- **MCP or CLI?** The four tests disagree on speed and cost. The three that measured success agree that it is about equal with current models. Scale also found that older models did better with one or the other, depending on the task. I trust the Scale study most because it has the most tasks and models. None of the four tested CAD.
- **Do pictures help?** CADSmith shows a large gain on hard parts. Hephaestus-CCX shows gains for some models and none for others. Both used measurements as well. I conclude: measure first, then look.
- **How exact must overlap be?** BeforeCore and Cadsense use meshes for speed. text-to-cad insists on true solids and pays minutes for it. Using meshes to rule pairs out and solids to decide gives both.
- **Is an empty hole a fault?** BeforeCore says yes unless excused. Cadsense's guidance says ["An empty hole alone does not prove a missing screw"](https://github.com/johari-dev/cadsense/blob/main/apps/server/src/provider/CadReviewInstructions.ts). Cadsense only sees finished CAD. We know each hole's purpose, so we can follow BeforeCore, with a stated reason for each exception.
- **World layout or interfaces?** FRCDesign.org keeps parts where the layout sketch put them. Its newer tools place parts by connector. These fit together: the layout sets each subsystem's main axes, and interfaces place everything inside it.
- **Do calculated checks help or hurt?** Cadsense's helped, and build123d-mcp's `verify_spec` hurt. The difference is the form of the answer. Cadsense lists faults. `verify_spec` gave a pass stamp.
- **BeforeCore's part count.** The README says 710 and the data file holds 751. The other 41 are 40 field parts and one game piece **(my count)**, so they agree.
- **Onshape's call limit.** The official page says 2,500 per user per year for student and free accounts. FRCDesign's [notes](https://github.com/frcdesign/FRCDesignApp/blob/main/docs/ONSHAPE.md) say calls from a public App Store app do not count, on the word of Onshape staff. That does not help a private script.

## Unknown / could not verify

- Whether the BeforeCore or Astra designs would work. Neither had been built.
- Whether 41 passing rule rows in BeforeCore mean the robot is legal. The rules are partly from a mock game and the 2026 manual.
- build123d-mcp's benchmark gains. The claim is the project's own.
- Cadsense's results on other robots. The key covers one assembly, with one to five runs per setup.
- The licence or terms for the CAD models in MKCad and the FRCDesign library, and the licence and source of the AMB calculator.
- A published [case study on driving Onshape with an agent](https://claude.ai/artifact/1jzP1TaBWV8pqNuuyqD439), linked in [post 8](https://www.chiefdelphi.com/t/527078/8) of the clock thread. The page loads its text in the browser, and I could not read it.
- The full text of the Hephaestus-CCX and AADvark papers. I read parts of the first and only the abstract of the second.
- Whether bd_warehouse fastener and bearing sizes match the brands our team buys.
- How well an agent would do with *our* CLI compared with an MCP version. I found no test of this for CAD. An answer-key test would tell us.
