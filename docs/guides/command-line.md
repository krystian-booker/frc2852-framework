# The `frc-cad` command

Run every command from the repository, with `uv run` in front. Add `--help` to a command to see its options.

| Command | What it does |
|---|---|
| `designs` | Lists the designs, with their parameters and normal values |
| `new <name>` | Writes `designs/<name>.py`, a small design that passes its checks, to change into your own |
| `build <design>` | Makes every part's shape, and a model for the viewer. Only parts that changed are made again |
| `validate <design>` | Runs the checks. See `docs/guides/validation.md` |
| `render <design>` | Writes pictures without opening a window |
| `inspect <design> [part]` | The tree of parts; or one part's sizes, interfaces, holes and joins; or a gap, with `--to` |
| `viewer <design>` | Opens the model in a browser and follows your changes as you save |
| `export <design> --to step` | CAD files: `step`, `glb`, `parts`, `stl`, `3mf` or `dxf` |
| `bom <design>` | Parts list, cut list, print list, hardware, and what to buy after looking at the inventory |
| `package <design>` | What students build from: job cards, drill guides, 1:1 templates, drawings |
| `simulate <design>` | Links, joints and motors, with files for MuJoCo and AdvantageScope. Nothing is compared with a real robot |
| `components search <words>` | Finds parts. Without words it lists the categories |
| `components show <id>` | Everything known about one part, with the source of each number |
| `components verify` | Checks the catalog's data and the downloaded CAD |
| `components download --design <design>` | Gets the makers' own CAD for the parts in a design |
| `rules show <year>` | What a season's rules say. See `docs/guides/season-updates.md` |
| `docs` | Rewrites the API reference and the coverage lists from the code |
| `doctor` | Checks this computer, and lists what the team profile only assumes |
| `test` | Runs the tests. Anything extra goes to pytest: `frc-cad test tests/test_rollers.py` |
| `benchmark` | Times the slow work, and compares it with the last run on this computer |

## Naming a design

- `demo_roller` is `designs/demo_roller.py`.
- `path/to/file.py` works too, and so does `path/to/file.py:my_function`.
- `--set width=16in --set wheels=6` changes the parameters of the function. Lengths may have a unit.

## Naming a pose

`--pose deployed` uses a named configuration. `--pose arm/deploy=45,roller/spin=10` gives joint values in degrees or
mm. Joints that are not named stay at home.

## For programs

Add `--json` for one JSON object on standard output. The exit code says what happened: 0 clear, 1 problems found,
2 the request was wrong, 3 nothing wrong was found but something was not checked.

## Where files go

Everything goes to `out/<design>/`, which Git ignores. `--out <folder>` changes it. Keep a copy of the `shop` folder: it
remembers the revision letter of each part.

| Path | What |
|---|---|
| `shop/<part>/<part>.pdf` | The job card. Start here to make a part |
| `shop/<part>/*.stl` | Drill guides to print |
| `lists/` | Parts, cut, print, hardware and buying lists |
| `<name>.png` | The sheet of pictures from `render` |
| `<name>.step`, `<name>.glb` | The whole assembly for another CAD program, and for the viewer |
| `validation.json` | Every finding of the last check |
