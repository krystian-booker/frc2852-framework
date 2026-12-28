from collections.abc import Callable
from typing import Any

import pytest

from frccad.checks import findings as f
from frccad.checks.context import Context
from frccad.core.assembly import Assembly
from frccad.values import MissingDataError


@pytest.fixture
def registry(monkeypatch):
    monkeypatch.setattr(f, "REGISTRY", {})


def result(body):
    f.check("t.one", "One", f.Method.EXACT, limits=["test only"])(body)
    return f.run_checks(Context(Assembly("x")))


@pytest.mark.usefixtures("registry")
class TestOutcomes:
    def test_missing_data_is_never_a_pass(self) -> None:
        def body(ctx):
            for _ in ctx.examine([1]):
                raise MissingDataError("mass", "rev.neo")
            yield

        report = result(body)
        assert report.results[0].outcome == "unresolved"
        assert not report.ok

    def test_a_crashing_check_is_unresolved(self) -> None:
        def body(ctx):
            yield from ()
            raise ZeroDivisionError

        assert result(body).results[0].outcome == "unresolved"

    def test_findings_before_a_crash_are_kept(self) -> None:
        def body(ctx):
            yield f.error("broken", "a/b")
            raise RuntimeError

        report = result(body)
        assert report.results[0].outcome == "fail"
        assert [x.check for x in report.findings()] == ["t.one", "t.one"]

    def test_looking_at_nothing_is_not_a_pass(self) -> None:
        report = result(lambda ctx: iter(()))
        assert report.results[0].outcome == "not_applicable"
        assert report.counts()["pass"] == 0

    def test_clean_pass_counts_what_it_saw(self) -> None:
        def body(ctx):
            for _ in ctx.examine(range(14)):
                yield from ()

        report = result(body)
        assert (report.results[0].outcome, report.results[0].examined) == ("pass", 14)
        assert report.ok

    def test_every_check_must_state_a_limitation(self) -> None:
        with pytest.raises(ValueError, match="limitation"):
            f.check("t.two", "Two", f.Method.EXACT, limits=[])

    def test_unknown_filter_is_an_error(self) -> None:
        with pytest.raises(KeyError, match="nope"):
            f.run_checks(Context(Assembly("x")), only=["nope"])


@pytest.mark.usefixtures("registry")
class TestRepeats:
    """A fault that two checks find is listed once, and never not at all."""

    def report(self, exact: Callable[[], list[f.Finding]] | None, second: f.Finding, *only: str) -> f.Report:
        def add(name: str, body: Any) -> None:
            f.check(name, name, f.Method.EXACT, limits=["test only"])(body)

        if exact:
            add("t.exact", lambda ctx: iter([*ctx.examine(exact())]))
        add("t.rough", lambda ctx: iter([*ctx.examine([second])]))
        return f.run_checks(Context(Assembly("x")), only)

    def test_listed_once_and_kept_with_its_own_check(self) -> None:
        again = f.unresolved("no mass for a or b", "a", "b", repeats=("t.exact", "a", "b"))
        report = self.report(lambda: [f.unresolved("not weighed", "a", "b", "c")], again)
        assert [x.check for x in report.findings()] == ["t.exact"]
        assert [x.message for x in report.repeats()] == ["no mass for a or b"]
        assert [r.outcome for r in report.results] == ["unresolved", "unresolved"]  # not a pass
        assert not report.ok

    @pytest.mark.parametrize(
        "exact",
        [
            None,  # there is no such check
            list,  # it found nothing
            lambda: [f.error("hole", "a")],  # it named only one of the two parts
            lambda: [f.warning("hole", "a", "b")],  # it called the fault milder
            lambda: [f.info("hole", "a", "b")],
            lambda: [f.unresolved("hole", "a", "b")],
            lambda: [f.error("hole", "a", "b", repeats=("t.rough", "a", "b"))],  # each points at the other
        ],
    )
    def test_kept_when_the_other_check_does_not_say_it(self, exact) -> None:
        report = self.report(exact, f.error("hole", "a", "b", repeats=("t.exact", "a", "b")))
        assert "t.rough" in [x.check for x in report.findings(f.Severity.ERROR)]

    @pytest.mark.parametrize(("told", "times"), [(["left x=1", "left x=5"], 1), (["left x=1"], 2), ([], 2)])
    def test_kept_when_the_other_check_means_other_holes(self, told: list[str], times: int) -> None:
        holes = {"holes": [["a", "left x=5"]]}
        again = f.warning("hole", "a", data=holes, repeats=("t.exact", "a"))
        exact = f.warning("hole", "a", data={"holes": [["a", name] for name in told]})
        assert len(self.report(lambda: [exact], again).findings()) == times

    @pytest.mark.parametrize(("pose", "times"), [({"lift": 9.0}, 1), (None, 2)])
    def test_kept_when_the_other_check_is_not_about_a_pose(self, pose, times: int) -> None:
        again = f.error("falls over", pose={"lift": 9.0}, repeats=("t.exact",))
        assert len(self.report(lambda: [f.error("x", pose=pose)], again).findings()) == times

    def test_kept_when_the_other_check_was_not_asked_for(self) -> None:
        again = f.error("hole", "a", repeats=("t.exact", "a"))
        report = self.report(lambda: [f.error("hole", "a")], again, "t.rough")
        assert [x.message for x in report.findings()] == ["hole"]
        assert not report.repeats()
