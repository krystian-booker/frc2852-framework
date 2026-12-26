"""The ``frc-cad`` command.

    frc-cad designs                          # what can be built here
    frc-cad new hook                         # write designs/hook.py, a small design to change
    frc-cad build roller --set width=16in    # make the geometry, and a model for the viewer
    frc-cad validate roller                  # run every check
    frc-cad render roller --view iso --view right
    frc-cad inspect roller rail_left         # one part: sizes, interfaces, holes, joins

Every command except ``viewer`` takes ``--json``. ``docs/guides/command-line.md`` explains them all.
"""

from __future__ import annotations

import contextlib
import importlib.util
import json
import math
import os
import re
import signal
import subprocess
import sys
import tempfile
import time
from collections import Counter
from collections.abc import Sequence
from pathlib import Path
from typing import Annotated, Any

import typer

from frccad.cli.output import Answer, Commands, Json, note_data, note_lines, plain, respond, table

app = typer.Typer(
    cls=Commands,
    help="Design, check and build FRC robots from code. Add --json to any command for JSON output.",
    no_args_is_help=True, pretty_exceptions_enable=False, add_completion=False,
)  # fmt: skip
components = typer.Typer(help="Search the parts catalog, and fetch maker CAD.", no_args_is_help=True)
app.add_typer(components, name="components")

Target = Annotated[
    str, typer.Argument(help="a design: its name, file.py, file.py:function or module:function")
]
Settings = Annotated[
    list[str] | None,
    typer.Option("--set", metavar="NAME=VALUE", help="a design parameter, such as width=16in"),
]
Out = Annotated[Path | None, typer.Option("--out", help="folder for the files; default out/<design>")]
Pose = Annotated[str | None, typer.Option("--pose", help="home, a configuration, or joint=value,joint=value")]
MakerCad = Annotated[bool, typer.Option("--maker-cad", help="use downloaded maker CAD")]
Year = Annotated[int | None, typer.Option("--season", help="judge by this season's rules, such as 2026")]


# Reading the request -------------------------------------------------------------------------------------


def _design(target: str, settings: Sequence[str] | None) -> Any:
    from frccad.design import DesignError, load_design

    pairs = [s.partition("=") for s in settings or ()]
    if wrong := [name for name, equals, _ in pairs if not equals]:
        raise DesignError(f"write --set {wrong[0]}=value")
    return load_design(target, {name: value for name, _, value in pairs})


def _pose(text: str | None) -> str | dict[str, float] | None:
    if text is None or "=" not in text:
        return text
    return _numbers("--pose", text.split(","), "joint=value,joint=value, in degrees or mm")


def _numbers(option: str, pairs: Sequence[str] | None, how: str) -> dict[str, float]:
    """``name=number`` pairs. ``how`` says how to write them."""
    from frccad.design import DesignError

    out = {}
    for name, _, value in (p.partition("=") for p in pairs or ()):
        with contextlib.suppress(ValueError):
            out[name.strip()] = float(value)
        if not math.isfinite(out.get(name.strip(), math.nan)):
            raise DesignError(f"cannot read {option} {name}={value}; write {option} {how}")
    return out


def _about(d: Any) -> dict[str, Any]:
    """Which design an answer is about, and what was changed in it."""
    return {"design": d.name, "settings": d.settings}


def _boxes(d: Any, season: int | None = None) -> list[Any]:
    """What the viewer draws round a design: its keep-out zones, and the size limits of its season."""
    from frccad.rules.overlays import season_overlays
    from frccad.rules.registry import SeasonDataError
    from frccad.values import MissingDataError
    from frccad.viewer.overlays import zones

    year = d.season if season is None else season
    limits = []
    if year is not None and d.subsystem is None:
        # What does not stand on the floor has no limits to draw. The checks say so, and why.
        with contextlib.suppress(MissingDataError, SeasonDataError, FileNotFoundError):
            limits = season_overlays(d.assembly, year)
    return [*zones(d.assembly), *limits]


def _without_maker_cad(d: Any, target: str) -> list[str]:
    """What to say after ``--maker-cad`` when some bought parts still have the simplified shape."""
    from frccad.core.part import LOD, Origin, Representation

    bought = [p.part for p in d.assembly.parts() if p.part.origin is Origin.BOUGHT]
    used = sum(part.representation(LOD.DETAILED) is Representation.VENDOR_CAD for part in bought)
    if used == len(bought):
        return []
    return [
        f"maker CAD is here for {used} of {len(bought)} bought parts. The others keep their simplified "
        f"shapes. To get what the makers offer: frc-cad components download --design {target}"
    ]


def _folder(out: Path | None, target: str) -> Path:
    from frccad.design import DesignError, output_folder

    folder = out or output_folder(target)
    try:
        folder.mkdir(parents=True, exist_ok=True)
    except OSError as problem:
        raise DesignError(f"cannot write to {folder}: {problem.strerror}. Choose another --out") from None
    return folder


# Designs ------------------------------------------------------------------------------------------------


@app.command()
def designs(as_json: Json = False) -> None:
    """List the designs in the designs folder, with their parameters."""

    def work() -> Answer:
        import inspect

        from frccad.design import FAULTY, available, find_function, how_to_start, project_root

        rows = []
        for name in available():
            try:
                f = find_function(name)
                about = inspect.getdoc(inspect.getmodule(f)) or inspect.getdoc(f) or ""
                rows.append(
                    {
                        "name": name,
                        "parameters": re.sub(  # 609.5999999999999 is 609.6
                            r"\d+\.\d{6,}",
                            lambda m: f"{float(m[0]):.6g}",
                            str(inspect.signature(f)).partition(" ->")[0],
                        ),
                        "about": " ".join(about.partition("\n\n")[0].split()),
                    }
                )
            except Exception as problem:  # one broken design must not hide the others
                rows.append({"name": name, "parameters": "", "about": f"DOES NOT LOAD: {problem}"})
        good = [r for r in rows if not r["name"].startswith(FAULTY)]
        faulty = [r for r in rows if r not in good]
        lines = [f"{r['name']}{r['parameters']}\n    {r['about']}" for r in good]
        if not good:
            lines = [how_to_start(project_root())]
        if faulty:
            lines += ["", "Wrong on purpose, to test the checks. Do not build or copy these:"]
            lines += [f"  {r['name']}: {r['about']}" for r in faulty]
        return Answer({"designs": good, "wrong_on_purpose": faulty}, "\n".join(lines))

    respond(as_json, work)


@app.command()
def new(
    name: Annotated[str, typer.Argument(help="letters, numbers and _, such as climber_hook")],
    as_json: Json = False,
) -> None:
    """Write designs/<name>.py: a small design that passes its checks, to change into your own."""

    def work() -> Answer:
        from frccad.cli.starting import start_design

        path = start_design(name)
        text = (
            f"{path.stem}: a plate bolted on a tube. Change it into what you need, then run\n"
            f"  frc-cad validate {path.stem}   and fix what it reports\n"
            f"  frc-cad render {path.stem}     and look at the picture\n"
            "docs/guides/mechanisms.md shows larger designs to copy from. The file:"
        )
        return Answer({"design": path.stem}, text, files=[path])

    respond(as_json, work)


@app.command()
def build(target: Target = "", settings: Settings = None, out: Out = None, as_json: Json = False) -> None:
    """Make every part's geometry and a model for the viewer. Only parts that changed are made again."""

    def work() -> Answer:
        from frccad.core import geometry
        from frccad.core.part import LOD
        from frccad.export.glb import write_glb
        from frccad.viewer.overlays import viewer_extras

        start = time.perf_counter()
        d = _design(target, settings)
        parts = d.assembly.parts()
        path = write_glb(
            d.assembly,
            _folder(out, target) / f"{d.name}.glb",
            extras=viewer_extras(overlays=_boxes(d), settings=d.settings, design=d.target),
        )
        shapes = Counter(p.part.representation(LOD.MECHANICAL).value for p in parts)
        guesses = {p.part.description: g for p in parts if (g := list(getattr(p.part, "guesses", list)()))}
        data = {
            **_about(d), "parts": len(parts), "different_parts": len({p.part.key for p in parts}),
            "shapes": dict(shapes), "estimated_dimensions": guesses, "built_now": geometry.stats["built"],
            "seconds": round(time.perf_counter() - start, 2), "notes": note_data(d.assembly),
        }  # fmt: skip
        text = (
            f"{d.name}: {len(parts)} parts, {data['different_parts']} different, "
            f"{data['built_now']} made now, {data['seconds']} s\n"
            f"  shapes: {', '.join(f'{n} {k}' for k, n in shapes.items())}"
        )
        if guesses:
            text += "\n  some sizes are estimates because no source gives them:"
            text += "".join(f"\n    {name}: {'; '.join(g)}" for name, g in guesses.items())
        return Answer(data, "\n".join([text, *note_lines(d.assembly)]), files=[path])

    respond(as_json, work)


@app.command()
def validate(
    target: Target = "",
    settings: Settings = None,
    only: Annotated[
        list[str] | None, typer.Option("--only", help="a check id or category; repeatable")
    ] = None,
    season: Year = None,
    most: Annotated[int, typer.Option("--most", help="how many kinds of finding to print")] = 25,
    out: Out = None,
    as_json: Json = False,
) -> None:
    """Run every check. Exit code 0: clear, 1: problems, 2: bad request, 3: something was not checked."""

    def work() -> Answer:
        from frccad.checks import parallel
        from frccad.checks.suite import exit_code, summary, to_dict
        from frccad.export.glb import write_glb, write_whole
        from frccad.viewer.overlays import viewer_extras

        d = _design(target, settings)
        report = parallel.validate(d, only=only or (), season=season)
        data = {**to_dict(report), "settings": d.settings, "design_notes": note_data(d.assembly)}
        folder = _folder(out, target)
        words = json.dumps(data, indent=2, default=plain, allow_nan=False) + "\n"
        saved = write_whole(folder / "validation.json", words.encode())
        extras = viewer_extras(report, _boxes(d, season), settings=d.settings, design=d.target)
        model = write_glb(d.assembly, folder / f"{d.name}.glb", extras=extras)
        text = summary(report, most=most)
        if said := note_lines(d.assembly):
            text = "\n".join([text, "", "What the design itself says", *said])
        return Answer(data, text, exit_code(report), [saved, model])

    respond(as_json, work)


@app.command()
def render(
    target: Target = "",
    settings: Settings = None,
    view: Annotated[
        list[str] | None,
        typer.Option("--view", help="iso, iso_back, front, back, left, right, top, bottom; repeatable"),
    ] = None,
    pose: Pose = None,
    section: Annotated[str | None, typer.Option("--section", help="cut open, such as y=25 or x")] = None,
    isolate: Annotated[list[str] | None, typer.Option("--isolate", help="show only these parts")] = None,
    hide: Annotated[list[str] | None, typer.Option("--hide", help="leave these parts out")] = None,
    explode: Annotated[float, typer.Option("--explode", min=0, help="0 is assembled, 1 is far apart")] = 0.0,
    travel: Annotated[str | None, typer.Option("--travel", help="show this joint in six places")] = None,
    problems: Annotated[int, typer.Option("--problems", min=0, help="close-ups of the N worst findings")] = 0,
    maker_cad: MakerCad = False,
    out: Out = None,
    as_json: Json = False,
) -> None:
    """Write pictures without opening a window: one sheet of views, or --view for separate files.

    With --travel, --view says from which side to look at the joint. Otherwise its axis decides.
    """

    def work() -> Answer:
        from frccad.checks import parallel
        from frccad.checks.findings import Severity
        from frccad.checks.suite import ranked
        from frccad.core.part import LOD
        from frccad.viewer import headless

        d = _design(target, settings)
        folder, at = _folder(out, target), _pose(pose)
        warnings = d.assembly.beyond_limits(at)
        look: Any = {"pose": at, "section": section, "explode": explode, "about": d.label}
        if isolate:
            look["isolate"] = isolate
        if hide:
            look["hide"] = hide
        if maker_cad:
            look["lod"] = LOD.DETAILED
            warnings += _without_maker_cad(d, target)
        files = []
        if travel:
            name = f"travel-{travel.replace('/', '-')}"
            for side in view or [None]:
                file = folder / (f"{name}-{side}.png" if len(view or ()) > 1 else f"{name}.png")
                files.append(headless.travel(d.assembly, travel, file, view=side, **look))
        if problems:
            found = [f for f in ranked(parallel.validate(d)) if f.severity is not Severity.INFO and f.parts]
            # The finding decides the pose and the cuts of its own pictures.
            own = {"pose", "section", "explode"}
            if ignored := [f"--{k}" for k in look if k in own and look[k]]:
                warnings.append(f"close-ups have a pose and cuts of their own, without {', '.join(ignored)}")
            near = {k: v for k, v in look.items() if k not in own}
            for n, f in enumerate(found[:problems], 1):
                file = folder / f"problem-{n}-{f.check}.png"
                try:
                    files.append(headless.close_up(d.assembly, f, file, **near))
                except headless.NotShownError as why:
                    warnings.append(f"no picture of problem {n} with this --isolate and --hide: {why}")
        if view and not travel:
            files += headless.render(d.assembly, view, folder, **look)
        elif not files:
            files.append(headless.contact_sheet(d.assembly, folder / f"{d.name}.png", **look))
        text = f"{d.name}: {len(files)} pictures" if len(files) > 1 else d.name
        return Answer(_about(d), text, files=files, warnings=warnings)

    respond(as_json, work)


@app.command()
def inspect(
    target: Target = "",
    part: Annotated[str | None, typer.Argument(help="a part's path, or enough of it")] = None,
    to: Annotated[str | None, typer.Option("--to", help="measure the gap to this part")] = None,
    settings: Settings = None,
    pose: Pose = None,
    as_json: Json = False,
) -> None:
    """The parts tree; or one part's sizes, interfaces, holes and joins; or the gap between two parts."""

    def work() -> Answer:
        from frccad.cli.inspecting import between, one_part, whole

        d, at = _design(target, settings), _pose(pose)
        if part is None:
            answer = whole(d, at)
        else:
            answer = one_part(d, part, at) if to is None else between(d, part, to, at)
        answer.data = {**_about(d), **answer.data}
        answer.warnings += d.assembly.beyond_limits(at)
        return answer

    respond(as_json, work)


@app.command()
def viewer(
    target: Target = "",
    settings: Settings = None,
    port: Annotated[int, typer.Option("--port", min=0, max=65535, help="0 takes any free one")] = 2852,
    browser: Annotated[bool, typer.Option("--browser/--no-browser", help="open a browser window")] = True,
    check: Annotated[bool, typer.Option("--check/--no-check", help="show the findings in the model")] = True,
) -> None:
    """Open the design in a browser. The page follows the files: save a change and it updates."""
    from frccad.cli.watching import described, watch
    from frccad.viewer.server import keep_open, start

    try:
        respond(False, lambda: Answer({}, f"{_design(target, settings).name}: preparing the model"))
    except typer.Exit as done:
        if done.exit_code:
            raise
    with tempfile.TemporaryDirectory(prefix="frccad-viewer-") as folder:
        server = start(Path(folder) / "model.glb", port)
        # A program stops it with a signal of its own. It ends in the same way as with Ctrl+C.
        signal.signal(signal.SIGTERM, lambda *_: server.stopping.set())
        building = watch(server, target, settings or (), check=check)
        keep_open(server, described(target, settings or ()), open_browser=browser)
        building.join()


@app.command()
def simulate(
    target: Target = "",
    settings: Settings = None,
    pose: Pose = None,
    speed: Annotated[
        list[str] | None, typer.Option("--speed", metavar="JOINT=RPM", help="turn a joint at this speed")
    ] = None,
    volts: Annotated[
        list[str] | None, typer.Option("--volts", metavar="JOINT=VOLTS", help="drive it with its real motor")
    ] = None,
    mass: Annotated[
        list[str] | None, typer.Option("--mass", metavar="PART=KG", help="a part that you weighed")
    ] = None,
    seconds: Annotated[
        float | None, typer.Option("--seconds", help="run it for this long; needs MuJoCo")
    ] = None,
    out: Out = None,
    as_json: Json = False,
) -> None:
    """A design as links, joints and motors, with files for MuJoCo and AdvantageScope. It proves nothing."""

    def work() -> Answer:
        from frccad.cli.simulating import Request, simulated

        want = Request(
            _pose(pose), _numbers("--speed", speed, "joint=rpm"), _numbers("--volts", volts, "joint=volts"),
            _numbers("--mass", mass, "part=kg"), seconds,
        )  # fmt: skip
        d = _design(target, settings)
        answer = simulated(d, want, _folder(out, target) / "simulation")
        answer.data = {**_about(d), **answer.data}
        answer.warnings += d.assembly.beyond_limits(want.pose)
        return answer

    respond(as_json, work)


# Files for others --------------------------------------------------------------------------------------


@app.command()
def export(
    target: Target = "",
    to: Annotated[str, typer.Option("--to", help="any of step, glb, parts, stl, 3mf, dxf")] = "step",
    settings: Settings = None,
    pose: Pose = None,
    maker_cad: MakerCad = False,
    out: Out = None,
    as_json: Json = False,
) -> None:
    """Write CAD files. ``step`` is the whole assembly; ``parts`` is one STEP for each part you make."""

    def work() -> Answer:
        from frccad.core.part import LOD
        from frccad.design import DesignError
        from frccad.export.glb import write_glb
        from frccad.export.reports import write_part_files
        from frccad.export.step import shape_notes, write_step
        from frccad.viewer.overlays import viewer_extras, zones

        wanted = {w.strip().lower() for w in to.split(",") if w.strip()}
        if wrong := wanted - {"step", "glb", "parts", "stl", "3mf", "dxf"}:
            raise DesignError(f"no format {', '.join(sorted(wrong))}; use step, glb, parts, stl, 3mf or dxf")
        d = _design(target, settings)
        folder, lod = _folder(out, target), LOD.DETAILED if maker_cad else LOD.MECHANICAL
        files, notes, at = [], [], _pose(pose)
        warnings = d.assembly.beyond_limits(at) + (_without_maker_cad(d, target) if maker_cad else [])
        if "step" in wanted:
            done = write_step(d.assembly, folder / f"{d.name}.step", pose=at, lod=lod)
            files.append(done.path)
            notes += [*done.lost, *done.notes]
        if "glb" in wanted:
            extras = viewer_extras(overlays=zones(d.assembly), settings=d.settings, design=d.target)
            files.append(write_glb(d.assembly, folder / f"{d.name}.glb", pose=at, lod=lod, extras=extras))
            notes += shape_notes((p.part for p in d.assembly.parts()), lod)
        if per_part := {"parts": "step"}.keys() & wanted | wanted & {"stl", "3mf", "dxf"}:
            formats = {"step" if w == "parts" else w for w in per_part}
            for done in write_part_files(d.assembly, folder / "parts", formats=formats):
                files.append(done.path)
                notes += done.notes
        notes = list(dict.fromkeys(notes))
        return Answer(
            {**_about(d), "notes": notes},
            "\n".join([d.name, *(f"  note: {n}" for n in notes)]),
            files=files,
            warnings=warnings,
        )

    respond(as_json, work)


@app.command()
def bom(
    target: Target = "",
    settings: Settings = None,
    robots: Annotated[int, typer.Option("--robots", help="how many to build")] = 1,
    out: Out = None,
    as_json: Json = False,
) -> None:
    """Parts, cut, print and hardware lists, and what to buy after looking at the inventory."""

    def work() -> Answer:
        from frccad.export.bom import SET_LIMITS, build_bom, limit_lines
        from frccad.export.reports import procurement_report, write_reports
        from frccad.fab import guide_tools

        d = _design(target, settings)
        tools = guide_tools(d.assembly)
        report = procurement_report(d.assembly, robots=robots, settings=d.changed, tools=tools)
        folder = _folder(out, target) / "lists"
        files = write_reports(d.assembly, folder, robots=robots, settings=d.changed, tools=tools)
        parts = build_bom(d.assembly, settings=d.changed)
        data = {**_about(d), "bom": parts.to_dict(), "procurement": report.to_dict(),
                "notes": note_data(d.assembly)}  # fmt: skip
        lines = [report.to_text()]
        if limits := limit_lines(parts.current_limits, parts.no_limit):
            lines += [f"{SET_LIMITS}:", *(f"  {line}" for line in limits), ""]
        return Answer(data, "\n".join([*lines, *note_lines(d.assembly)]), files=files)

    respond(as_json, work)


def _workers() -> int:
    """How many processes share a long piece of work. Each needs about half a gigabyte."""
    return max(1, min(8, (os.cpu_count() or 2) // 2))


@app.command()
def package(
    target: Target = "",
    settings: Settings = None,
    url: Annotated[
        str, typer.Option("--url", help="where the folder will be reachable, for the QR codes")
    ] = "",
    pictures: Annotated[bool, typer.Option("--pictures/--no-pictures")] = True,
    out: Out = None,
    as_json: Json = False,
) -> None:
    """Student build packages: job cards, drill guides, 1:1 templates and drawings for every made part."""

    def work() -> Answer:
        from frccad.core.part import Origin
        from frccad.fab import PackagesError, part_packages
        from frccad.fab.assembly_sheets import ASSEMBLY
        from frccad.fab.index import READ_FIRST

        d = _design(target, settings)
        folder = _folder(out, target) / "shop"
        failed: dict[str, str] = {}
        try:
            made = part_packages(
                d.assembly, folder, base_url=url, pictures=pictures, settings=d.changed, workers=_workers(),
                told=lambda words: None if as_json else typer.echo(f"  {words}", err=True),
            )  # fmt: skip
        except PackagesError as problem:
            made, failed = problem.packages, {str(k): str(v) for k, v in problem.failed.items()}
        printed = len({p.part.key for p in d.assembly.parts() if p.part.origin is Origin.PRINTED})
        rows = [
            {"folder": str(p.folder), "job_card": str(p.index), "revision": p.revision, "rebuilt": p.rebuilt,
             "files": p.files, "stop": p.stop, "notes": p.notes, "was": p.was} for p in made
        ]  # fmt: skip
        lines = [f"{d.name}: {len(made)} made parts, {sum(p.rebuilt for p in made)} packages written now"]
        papers = {
            READ_FIRST: "every part with a picture, and what the design says to whoever builds it",
            ASSEMBLY: "how the parts go together",
        }
        lines += [f"  {folder / name}  {words}" for name, words in papers.items() if (folder / name).exists()]
        for p in made:
            lines.append(
                f"  {p.index}  revision {p.revision}" + (f"  ({len(p.notes)} notes)" if p.notes else "")
            )
        lines += [
            f"  NUMBER REUSED {p.folder.name} was {p.was!r} until now. If that was another part, collect its "
            "printed cards and any part with that number" for p in made if p.was
        ]  # fmt: skip
        lines += [f"  DO NOT MAKE {p.folder.name} YET: {why}" for p in made for why in p.stop]
        lines += [f"  NOT MADE {name}: {reason}" for name, reason in failed.items()]
        if printed:
            lines.append(f"  {printed} printed parts: frc-cad export {target} --to stl")
        data = {**_about(d), "packages": rows, "failed": failed, "printed_parts": printed,
                "notes": note_data(d.assembly)}  # fmt: skip
        wrong = bool(failed) or any(p.stop for p in made)
        return Answer(data, "\n".join([*lines, *note_lines(d.assembly)]), int(wrong))

    respond(as_json, work)


# The framework itself --------------------------------------------------------------------------------------


@app.command("test", context_settings={"allow_extra_args": True, "ignore_unknown_options": True})
def run_tests(context: typer.Context, as_json: Json = False) -> None:
    """Run the automated tests in parallel. Anything extra is passed on to pytest."""

    def work() -> Answer:
        from frccad.design import DesignError, project_root

        if not (project_root() / "tests").is_dir():
            raise DesignError(f"there is no tests folder in {project_root()}. Go to the repository first")
        fast = ["-n", "auto", "--maxprocesses=6"] if importlib.util.find_spec("xdist") else []
        command = [sys.executable, "-m", "pytest", *fast, *context.args]
        done = subprocess.run(command, cwd=project_root(), capture_output=as_json, text=True, check=False)
        text = (done.stdout or "").strip().splitlines()
        failed = [line for line in text if line.startswith(("FAILED", "ERROR"))]
        code = min(done.returncode, 1) if done.returncode in (0, 1) else 2
        return Answer(
            {"passed": done.returncode == 0, "summary": text[-1:] or [""], "failed": failed}, "", code
        )

    respond(as_json, work)


@app.command()
def benchmark(
    save: Annotated[bool, typer.Option("--save", help="keep these times to compare with later")] = False,
    as_json: Json = False,
) -> None:
    """Time the work that matters, and compare with the times that --save kept on this computer."""

    def work() -> Answer:
        from frccad.cli.benchmarks import run

        return run(save=save)

    respond(as_json, work)


@app.command()
def doctor(as_json: Json = False) -> None:
    """Check this computer, and list what the team profile still only assumes."""

    def work() -> Answer:
        import platform
        from importlib.metadata import version

        from frccad.catalog.assets import AssetState, check_assets
        from frccad.catalog.registry import catalog
        from frccad.design import project_root
        from frccad.rules.package import available_seasons
        from frccad.team.profile import load_profile
        from frccad.viewer.browser import BrowserNotFoundError, find_browser

        try:
            chrome, trouble = str(find_browser()), []
        except BrowserNotFoundError as problem:
            chrome, trouble = "", [str(problem)]
        states = Counter(a.state for a in check_assets())
        here = sum(states[s] for s in (AssetState.OK, AssetState.UNVERIFIED))
        data = {
            "python": platform.python_version(), "system": f"{platform.system()} {platform.machine()}",
            "build123d": version("build123d"), "project": str(project_root()), "browser": chrome,
            "components": len(catalog()), "maker_cad_here": here, "maker_cad_offered": sum(states.values()),
            "seasons": available_seasons(), "profile_assumptions": load_profile().assumptions(),
            "problems": trouble,
        }  # fmt: skip
        rows = [
            (f"  {k.replace('_', ' ')}", v)
            for k, v in data.items()
            if not isinstance(v, list) or k == "seasons"
        ]
        lines = [table(rows), *(f"PROBLEM: {t}" for t in trouble)]
        lines += ["", "The team profile assumes these. Measure or confirm them in team/profile.yaml:"]
        lines += [f"  {a}" for a in data["profile_assumptions"]]
        return Answer(data, "\n".join(lines), 1 if trouble else 0)

    respond(as_json, work)


@app.command()
def docs(
    check: Annotated[bool, typer.Option("--check", help="only say what is out of date")] = False,
    as_json: Json = False,
) -> None:
    """Write the documents that come from the code: the API reference and both coverage lists."""

    def work() -> Answer:
        from frccad.design import project_root
        from frccad.reference import documents

        old = []
        for name, text in documents().items():
            path, now = project_root() / name, text()
            if path.is_file() and path.read_text("utf-8") == now:
                continue
            old.append(name)
            if not check:
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(now, "utf-8")
        said = f"{'out of date' if check else 'wrote'}: {', '.join(old)}" if old else "all up to date"
        return Answer({"changed": old, "written": not check}, said, 1 if check and old else 0)

    respond(as_json, work)


# Components --------------------------------------------------------------------------------------------


@components.command("search")
def search_components(
    words: Annotated[list[str] | None, typer.Argument(help="all of these must appear")] = None,
    category: Annotated[str | None, typer.Option("--category")] = None,
    maker: Annotated[str | None, typer.Option("--maker")] = None,
    as_json: Json = False,
) -> None:
    """Find parts by name, part number, maker or notes. Without words, list the categories."""

    def work() -> Answer:
        from frccad.catalog.registry import catalog, search
        from frccad.design import DesignError

        kinds = Counter(c.category for c in catalog().values())
        if category and category not in kinds:
            raise DesignError(f"no category {category!r}; use one of: {', '.join(sorted(kinds))}")
        if not words and not category and not maker:
            return Answer({"categories": dict(sorted(kinds.items()))}, table(sorted(kinds.items())))
        found = search(" ".join(words or ()), category=category, manufacturer=maker)
        rows = [
            {"id": c.id, "name": c.name, "category": c.category, "maker": c.record.manufacturer,
             "options": len(c.record.options), "data": c.weakest_status().value} for c in found
        ]  # fmt: skip
        text = table(
            [
                (r["id"], r["name"][:60], f"{r['options']} sizes" if r["options"] else "", r["data"])
                for r in rows
            ]
        )
        return Answer(
            {"components": rows},
            text or "Nothing matches all of those words. Use fewer, or none to see the categories.",
        )

    respond(as_json, work)


@components.command("show")
def show_component(id: Annotated[str, typer.Argument()], as_json: Json = False) -> None:
    """Everything the catalog knows about one part, with the source of each number."""

    def work() -> Answer:
        from frccad.catalog.registry import component

        c = component(id)
        r = c.record
        data = json.loads(r.model_dump_json(exclude_none=True))
        lines = [f"{c.id}: {c.name} ({r.manufacturer}, {c.category})"]
        lines += [f"  order number {r.part_number}"] if r.part_number else []
        values = [
            (f"  {n}", v.value, v.unit, v.status.value, v.source or "", (v.note or "")[:90])
            for n, v in r.values.items()
        ]
        lines += ["\nValues", table(values)] if values else []
        for i in r.interfaces:
            inside = "; ".join(f"{n} {v.value} {v.unit}" for n, v in i.values.items())
            lines.append(f"\nInterface {i.name} ({i.kind}): {inside}")
        if r.options:
            lines.append(
                f"\n{len(r.options)} sizes" + ("" if r.options_complete is not False else ", not all of them")
            )
            lines += [
                "  " + ", ".join(f"{k}={_short(v)}" for k, v in o.items() if not k.endswith("_url"))
                for o in r.options
            ]
        lines += [f"\nNot known: {', '.join(r.unknown)}"] if r.unknown else []
        lines += [f"\n{r.notes}"] if r.notes else []
        lines += ["\nSources", *(f"  {k}: {s.url}" for k, s in r.sources.items())]
        return Answer(data, "\n".join(lines))

    respond(as_json, work)


def _short(value: Any) -> str:
    return (
        f"{value['value']} {value.get('unit', '')}".strip()
        if isinstance(value, dict) and "value" in value
        else str(value)
    )


@components.command("verify")
def verify_components(
    ids: Annotated[list[str] | None, typer.Argument(help="only these")] = None, as_json: Json = False
) -> None:
    """Check the catalog's data and the downloaded CAD files. Lists numbers no maker has confirmed."""

    def work() -> Answer:
        from frccad.catalog.assets import AssetState, check_assets
        from frccad.catalog.registry import catalog, component, unverified

        chosen = [component(i) for i in ids] if ids else list(catalog().values())
        soft = [{"component": c, "value": v, "status": s.value} for c, v, s in unverified(chosen)]
        assets = check_assets([c.id for c in chosen] if ids else None)
        bad = [a for a in assets if a.state in (AssetState.DAMAGED, AssetState.LOST, AssetState.CHANGED)]
        states = Counter(a.state.value for a in assets)
        data = {"components": len(chosen), "not_from_the_maker": soft, "cad_files": dict(states),
                "cad_problems": [a.message for a in bad]}  # fmt: skip
        lines = [
            f"{len(chosen)} components read without errors",
            f"CAD files: {', '.join(f'{n} {k}' for k, n in states.items())}",
        ]
        lines += [f"  PROBLEM {a.message}" for a in bad]
        lines.append(
            f"{len(soft)} values do not come from the maker"
            + (":" if ids else "; name components to list them")
        )
        if ids:
            lines.append(table([(f"  {s['component']}", s["value"], s["status"]) for s in soft]))
        return Answer(data, "\n".join(lines), 1 if bad else 0)

    respond(as_json, work)


@components.command("download")
def download_components(
    ids: Annotated[list[str] | None, typer.Argument(help="component ids")] = None,
    design: Annotated[str | None, typer.Option("--design", help="everything this design uses")] = None,
    file: Annotated[Path | None, typer.Option("--file", help="use a file you downloaded yourself")] = None,
    as_json: Json = False,
) -> None:
    """Fetch maker CAD from the maker's own site into vendor_cad/, which Git ignores."""

    def work() -> Answer:
        from frccad.catalog.download import cad_sources, download_all, use_file
        from frccad.design import DesignError

        wanted = list(ids or ())
        if file is not None:
            if len(wanted) != 1:
                raise DesignError("--file needs exactly one component id")
            kept = use_file(wanted[0], file)
            return Answer({"fetched": wanted}, f"{wanted[0]}: kept", files=[kept.path])
        if design is not None:
            used = {p.part.catalog_id for p in _design(design, None).assembly.parts() if p.part.catalog_id}
            wanted += sorted(i for i in used if cad_sources(i))
        if not wanted:
            raise DesignError("name the components, or give --design")
        fetched, problems = download_all(dict.fromkeys(wanted))
        lines = [*(f"{i}: ready" for i in fetched), *(f"{i}: {why}" for i, why in problems.items())]
        return Answer({"fetched": fetched, "problems": problems}, "\n".join(lines), 1 if problems else 0)

    respond(as_json, work)


def main() -> None:
    from frccad.rules.__main__ import app as rules

    app.add_typer(rules, name="rules")
    # A program that stops this one gets the same tidy end as Ctrl+C: helpers stop, and temporary files go.
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(128 + signal.SIGTERM))
    app()


if __name__ == "__main__":
    main()
