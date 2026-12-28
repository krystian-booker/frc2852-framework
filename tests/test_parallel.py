"""Checks in several processes: the same report, whoever does what, and never from other files."""

import shutil
import threading
import time
from pathlib import Path

import pytest

from frccad.checks import findings, parallel
from frccad.checks.findings import Method, Report, check, info
from frccad.checks.suite import to_dict
from frccad.design import Design, load_design, stamp

REPO = Path(__file__).resolve().parents[1]


@pytest.fixture
def project(tmp_path: Path, monkeypatch) -> Path:
    """A copy of the project's own files, which a test may change."""
    for name in ("designs", "team", "seasons"):
        shutil.copytree(REPO / name, tmp_path / name)
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(parallel, "ENOUGH", 0)
    return tmp_path


@pytest.fixture
def here(monkeypatch) -> list[str]:
    """The checks that this process did itself. It begins when every helper has said what it read."""
    done: list[str] = []
    answered = threading.Semaphore(0)
    ask, each = parallel._Helper._ask, parallel.run_each

    def listen(self, what):
        try:
            return ask(self, what)
        finally:
            answered.release()

    def run(context, ids):
        for _ in range(0 if done else parallel.HELPERS):
            assert answered.acquire(timeout=120)
        time.sleep(0 if done else 0.5)  # so that the helpers are certain to take something
        done.extend(ids)
        return each(context, ids)

    monkeypatch.setattr(parallel._Helper, "_ask", listen)
    monkeypatch.setattr(parallel, "run_each", run)
    return done


def said(report: Report) -> dict:
    """Everything in the report but the time. One check names the parts of a note in any order."""
    out = to_dict(report)
    for row in out["checks"]:
        del row["seconds"]
    for f in out["findings"]:
        f["parts"] = sorted(f["parts"])
    return out


@pytest.mark.parametrize("name", ["demo_roller", "defects/intersecting_parts"])
def test_helpers_change_nothing_in_the_report(project, here, name: str) -> None:
    shared, alone = parallel.validate(load_design(name)), load_design(name).validate()
    assert said(shared) == said(alone)
    everything = {r.id for r in alone.results}
    assert 0 < len(here) < len(everything)  # both this process and the helpers had a part in it


def test_the_order_of_the_checks_changes_nothing(project) -> None:
    def backwards(context, ids):
        return findings.run_each(context, ids[::-1])[::-1]

    first = load_design("demo_roller")
    assert said(first.validate(run=backwards)) == said(load_design("demo_roller").validate())


@pytest.mark.parametrize(
    "file",
    ["designs/demo_roller.py", "designs/demo_structure.py", "team/profile.yaml", "seasons/2026/rules.yaml"],
)
def test_a_helper_that_read_a_newer_file_is_not_used(project, here, file: str) -> None:
    design = load_design("demo_roller")
    with (project / file).open("a") as f:
        f.write("\n# saved again\n")
    report = parallel.validate(design)
    assert sorted(here) == sorted(r.id for r in report.results)


def test_a_design_that_is_different_each_time_is_checked_by_one_process(project, here) -> None:
    (project / "designs" / "dice.py").write_text(
        "import time\n\nfrom designs import demo_roller\n\n\n"
        "def design():\n    return demo_roller.design(gap=350 + time.time() % 50)\n"
    )
    report = parallel.validate(load_design("dice"))
    assert sorted(here) == sorted(r.id for r in report.results)


def test_every_file_that_the_checks_read_is_in_the_stamp(project) -> None:
    files = {f.resolve() for f in stamp("demo_roller")}
    for folder in (project / "designs", project / "team", project / "seasons", REPO / "src" / "frccad"):
        wanted = {f.resolve() for kind in ("*.py", "*.yaml", "*.csv") for f in folder.rglob(kind)}
        assert wanted
        assert wanted <= files


def test_files_beside_a_design_outside_designs_are_in_the_stamp(project) -> None:
    folder = project / "mech"
    (folder / "deeper").mkdir(parents=True)
    beside = [folder / "arm.py", folder / "sizes.csv", folder / "deeper" / "contract.yaml"]
    for file in beside:
        file.write_text("")
    assert {f.resolve() for f in beside} <= {f.resolve() for f in stamp("mech/arm.py")}


def test_settings_and_season_reach_the_helpers(project, here) -> None:
    a = said(parallel.validate(load_design("drive_base", {"length": "26in"}), season=2025))
    b = said(load_design("drive_base", {"length": "26in"}).validate(season=2025))
    assert a == b
    assert len(here) < len(b["checks"])


def test_what_a_helper_cannot_do_is_done_here(project, here) -> None:
    try:

        @check("test.only-here", "A check that no helper has", Method.EXACT, limits=["a test"])
        def lonely(ctx):
            for _ in ctx.examine([1]):
                yield info("looked")

        report = parallel.validate(load_design("demo_roller"))
        assert [f.message for f in report.findings() if f.check == "test.only-here"] == ["looked"]
        assert "test.only-here" in here
    finally:
        findings.REGISTRY.pop("test.only-here", None)


def test_no_helper_is_left(project, here, monkeypatch) -> None:
    made: list[parallel._Helper] = []
    real = parallel._Helper
    monkeypatch.setattr(parallel, "_Helper", lambda *a: made.append(real(*a)) or made[-1])
    parallel.validate(load_design("demo_roller"))
    assert len(made) == parallel.HELPERS
    assert all(h.process.poll() is not None and not h.is_alive() for h in made)


def test_a_small_design_and_one_made_by_hand_get_no_helper(project, monkeypatch) -> None:
    def never(*_):
        raise AssertionError("a helper was started")

    monkeypatch.setattr(parallel, "_Helper", never)
    roller = load_design("demo_roller")
    parallel.validate(Design(roller.assembly), only=["structure", "power"])  # nobody can load it again
    monkeypatch.setattr(parallel, "ENOUGH", 300)
    parallel.validate(roller, only=["structure", "power"])


def test_each_check_is_in_one_group(project) -> None:
    ids = sorted(findings.REGISTRY)
    made = parallel.groups(ids)
    assert sorted(i for group in made for i in group) == ids
    assert made[0] == ["fastening.access"]
    assert [group[0].partition(".")[0] for group in made[1:4]] == ["motion", "fastening", "contract"]
