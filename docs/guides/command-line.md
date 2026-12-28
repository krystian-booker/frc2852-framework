# The `frc-cad` command

Run every command from the repository, with `uv run` in front. Add `--help` to a command to see its options.

| Command | What it does |
|---|---|
| `designs` | Lists the designs, with their parameters and normal values |
| `new <name>` | Writes `designs/<name>.py`, a small design that passes its checks, to change into your own |
| `build <design>` | Makes every part's shape, and a model for the viewer. Only parts that changed are made again |
| `validate <design>` | Runs the checks. See `docs/guides/validation.md` |
| `render <design>` | Writes pictures without opening a window. It refuses a number that is not finite, and a cut that misses everything that is shown |
| `inspect <design> [part]` | The tree of parts; or one part's sizes, interfaces, holes and joins; or a gap, with `--to` |
| `viewer <design>` | Opens the model in a browser and follows your changes as you save. See `docs/guides/viewer-and-rendering.md` |
| `export <design> --to step` | CAD files: `step`, `glb`, `parts`, `stl`, `3mf` or `dxf` |
| `bom <design>` | Parts list, cut list, print list, hardware with bushings and guide screws, and what to buy after looking at the inventory |
| `package <design>` | What students build from. They start with `READ-FIRST.pdf`; then job cards, drill guides, 1:1 templates, drawings, and `ASSEMBLY.pdf` for putting it together |
| `simulate <design>` | Links, joints and motors, with files for MuJoCo and AdvantageScope. Nothing is compared with a real robot |
| `components search <words>` | Finds parts. Without words it lists the categories |
| `components show <id>` | Everything known about one part, with the source of each number |
| `components verify` | Checks the catalog's data and the downloaded CAD |
| `components download --design <design>` | Gets the makers' own CAD for the parts in a design |
| `rules show <year>` | What a season's rules say. `rules --help` lists more. See `docs/guides/season-updates.md` |
| `docs` | Rewrites the API reference and the coverage lists from the code |
| `doctor` | Checks this computer, and lists what the team profile only assumes |
| `test` | Runs the tests. Anything extra goes to pytest: `frc-cad test tests/test_rollers.py` |
| `benchmark` | Times the slow work, and compares it with the times that `benchmark --save` kept on this computer. Exit code 3: there is nothing to compare with, or the computer was busy when the times were saved. `--save` does not replace a good time by a much slower one |

## Naming a design

- `demo_roller` is `designs/demo_roller.py`.
- `path/to/file.py` works too, and so does `path/to/file.py:my_function`.
- `--set width=16in --set wheels=6` changes the parameters of the function. Lengths may have a unit. A value
  that does not fit the parameter, such as `wheels=4.9`, is refused. Every answer, picture and viewer page names
  the settings that were changed.

## Naming a pose

`--pose deployed` uses a named configuration. `--pose arm/deploy=45,roller/spin=10` gives joint values in degrees or
mm. Joints that are not named stay at home, and `--pose home` puts all of them there. A value outside a joint's
limits is used as you wrote it, with a warning.

`render --travel arm/deploy` shows six positions of one joint in one picture, and what stands still is pale. It
looks along the axis of a joint that turns, and from the side of one that slides, or from the side that shows the
movement best when other parts are in the way. `--view bottom` chooses another side.

## Reading `inspect`

The holes of a part that you cut and drill are measured as on its job card: the same letters, and from the same
end and edge. The column `X, Y` is the place on the face in the design's own coordinates, to compare with code.
A mirrored part has its own number, which ends in `-M`, and its own holes.

## For programs

Add `--json` for one JSON object on standard output. Every command has it except `viewer`, which runs until it is
stopped. The exit code says what happened: 0 clear, 1 problems found, 2 the request was wrong, 3 nothing wrong was
found but something was not checked. For `package`, a part whose card says "Do not make this part yet" is a problem too:
the text says `DO NOT MAKE` and why, and its row in `packages` has the reasons under `stop`.

| Key | When it is there |
|---|---|
| `error` | The request was wrong: `message`, and `where` with the file and line of your design if it is known |
| `design`, `settings` | The answer is about a design. `settings` holds what `--set` changed |
| `warnings` | The answer may not mean what you asked: a pose outside a joint's limits, a part without its maker's CAD after `--maker-cad`, or a close-up that `render --problems` could not draw as you asked |
| `files` | Files were written |
| `exit_code` | Always, except with `error`, where it is 2 |

## Where files go

Everything goes to `out/<design>/`, which Git ignores. `--out <folder>` changes it. Keep a copy of the `shop` folder: it
remembers the revision letter of each part. A design outside `designs/` gets a folder such as `mech-arm-1293c2`,
because another folder may hold a design with the same name. Another function of a file, `claw:lift`, gets
`claw@lift`. So two designs never share a folder, and never each other's revision letters.

| Path | What |
|---|---|
| `shop/READ-FIRST.pdf` | What the design says to whoever builds it, such as how long to cut each chain and rope |
| `shop/<part>/<part>.pdf` | The job card. Start here to make a part |
| `shop/<part>/*.stl` | Drill guides to print |
| `lists/` | Parts, cut, print, hardware and buying lists |
| `<name>.png` | The sheet of pictures from `render` |
| `<name>.step`, `<name>.glb` | The whole assembly for another CAD program, and for the viewer |
| `validation.json` | Every finding of the last check |
