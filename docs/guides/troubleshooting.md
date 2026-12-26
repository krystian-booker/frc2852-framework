# When something goes wrong

## Working quickly

A whole robot takes several times as long to check as one mechanism, and you will check dozens of times.

1. **Design the mechanism alone, on a small stand**: the few tubes that it will bolt to, in their real places.
   `designs/demo_intake.py` does this. `_stand` makes the stand, and `demo_robot.py` uses the same intake without
   it. Keep the frame that it bolts to in the contract (`docs/guides/integration.md`), so that it fits later.
2. **While you change something, run only the checks that can see it**: `frc-cad validate <design> --only structure
   --only geometry`. A category, such as `fastening`, or one check, such as `fastening.held`. Everything else is
   listed under "Not asked for": it was **not** checked.
3. **Look after each change** with `frc-cad render`. It needs seconds.
4. **Run the full report, without `--only`, before you say that it is done**: first of the mechanism, then of the
   whole robot. What you changed can break a check that you left out.

`validate` uses three processes for a design of 300 parts or more. If the computer is busy, wait for one report
before you start another. Measured on an Apple M5 Pro that was busy with other work:

| Command | Time |
|---|---|
| `validate demo_robot`, 651 parts | 35 to 55 s |
| `validate demo_robot --only structure --only geometry` | 18 s |
| `validate demo_intake`, the intake of that robot on a stand | 13 s |
| `validate demo_intake --only structure --only geometry` | 8 s |
| `render demo_intake` | 6 s |

Finished shapes are kept in `.frccad-cache`, so the second run is quicker. Each change of `frccad` makes new ones, and
nothing removes the old ones, so the folder can grow to several gigabytes. **You can delete it at any time.** The next
run takes a little longer. If you ever think that you see an old shape, delete the folder, run again, and report it.

## Building a design

| What you see | Why, and what to do |
|---|---|
| `MissingDataError: ... is unknown` | The catalog has no such number. Find it and add it (`docs/guides/catalog.md`), pick another part, or give the value yourself and say where it is from |
| `CatalogError: 2 rows match ... Add chain:` | Two products fit your words. Add the field that it names |
| `FastenError: no hole of ... passes through ...` | A bought part has no hole there, or the part is somewhere else. Render it, and check the first join |
| `FastenError: ... pulls through the hole` | The hole is wider than the nut or washer. Pass `washers="auto"`, or drill a smaller hole |
| `LoopError: the belt ... would run into wheel` | A belt touches each wheel on one side only. Move a wheel, or use two belts |
| `NoGearboxError: no MAXPlanetary does this` | It names the nearest one. Ask for less torque there, and add a chain or belt step after the gearbox |
| `AssemblyError: ... is moved by its own joint` | Place a subassembly by a side that stays still, and join the moving side later |
| A part is in the wrong place | The **first** join places it. Later joins only check. `frc-cad inspect <design> <part>` shows them all |
| A part points the wrong way | Faces meet nose to nose. Add `turn=180` to `mount`, or `flip=True` to `on_shaft` |

## Checking

| What you see | Why, and what to do |
|---|---|
| Hundreds of findings | One part is misplaced. Fix the first `structure` error and run it again |
| `structure.fits`: play, so this bore does not locate the shaft | True for a spacer. Write `contact="clear"` only when the shaft really just passes through |
| `fastening.held` | Nothing but contact holds that part. `fasten()` or `rivet()` it, or tag it `"retained: two cable ties"` when something that is not drawn holds it |
| `structure.empty-holes` | Fill it, remove it, or give it a reason that starts with "open" |
| `power.torque-path`: nothing is turned | Tag the part that the motor is meant to turn with `load` |
| `power.retention` | Add a collar, a retaining ring or a shaft-end screw on both sides |
| `motion.travel` near the end of travel | The stop and the arm meet there. Look at `--travel <joint>` |
| `the check itself failed` | A fault in the framework. The JSON output has the place under `data.trace` |

## Tools

| What you see | What to do |
|---|---|
| The viewer's page says `This page could not start` | Press `Load it again`. If it says so again, and names a file, stop the viewer and start it once more. If it names WebGL, use another browser |
| The viewer's page says `Build failed` | It shows the message and the line of your design. Repair that and save. Until then you see the version before |
| The viewer's page says `Not checked` or `Only 1 of ... checks ran` | It is no pass. Start `frc-cad viewer` without `--no-check` |
| `WARNING: deploy is at 980 deg, but its limits are ...` | The pose is one that the robot cannot reach. Correct `--pose` |
| `joint ...: give finite limits` | A joint cannot be endless. For a shaft that keeps turning, write `Joint("spin", "revolute", 0, 360)` |
| `maker CAD is here for 0 of ... bought parts` | `frc-cad components download --design <design>` gets what the makers offer |
| No browser was found | Install Chrome, Edge or Chromium. Checks and exports work without it |
| Viewer tests time out | The computer is busy. Run `uv run frc-cad test tests/test_viewer.py` alone |
| The first command is very slow | Python compiles the CAD kernel once. Later runs are fast |
| Old files in `out/` | You can delete all but the `shop` folders. A `shop` folder remembers each part's revision letter. Without it the letters start at A again, and an old drawing looks like the new one |
| Examples from the internet use `import OCP` | Our build123d uses another package for its kernel. Use build123d's own functions |
| `test_generated_documents_are_current` fails | Run `uv run frc-cad docs` |

## Finding out more

- `uv run frc-cad inspect <design>` prints the tree, with every path that other commands accept.
- `uv run frc-cad inspect <design> <part> --to <part>` measures a gap.
- `uv run frc-cad render <design> --isolate <part> --section y=0` shows the inside.
- `docs/api.md` has every function. Search it for a word.
