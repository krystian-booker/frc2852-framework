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
