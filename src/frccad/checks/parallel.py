"""The checks of a large design in several processes, because one alone needs a minute for a whole robot.

Two helpers load the same design from the same files, and take groups of checks until none is left. This
process does so too. A helper that is late, dies, or has read other files is not used, and what it had not
answered is done here. So the report is the same as from :meth:`~frccad.design.Design.validate`, only sooner.
Nothing is kept for the next time: an old answer that looks new is worse than a slow one.
"""

from __future__ import annotations

import hashlib
import os
import pickle
import subprocess
import sys
import threading
from collections import defaultdict, deque
from collections.abc import Iterable
from functools import partial
from typing import TYPE_CHECKING, Any

from frccad.checks.context import Context
from frccad.checks.findings import REGISTRY, CheckResult, Report, run_each

if TYPE_CHECKING:
    from frccad.design import Design

HELPERS = 2
ENOUGH = 300  # parts. A smaller design is done before a helper has started.
LONGEST = "fastening.access"  # half of the time. It goes first, and alone
SLOW = (
    LONGEST,
    "motion",
    "fastening",
    "suite",
    "season",
)  # what to begin with, so that nobody waits at the end


def validate(design: Design, *, only: Iterable[str] = (), season: int | None = None) -> Report:
    """What ``design.validate`` says, sooner. For a design that nobody changed after ``load_design``."""
    return design.validate(only=only, season=season, run=partial(_share, design, season))


def groups(ids: Iterable[str]) -> list[list[str]]:
    """The checks by module, the slow ones first. The checks of one module use the same preparation."""
    found: dict[str, list[str]] = defaultdict(list)
    for i in ids:
        found[i if i == LONGEST else REGISTRY[i].run.__module__.rpartition(".")[2]].append(i)
    rank = {name: n for n, name in enumerate(SLOW)}
    return [found[name] for name in sorted(found, key=lambda name: rank.get(name, len(rank)))]


def fingerprint(design: Design) -> str:
    """The files that a design was read from, and every part in its place."""
    parts = [(p.path, p.part.key, p.frame.matrix.tolist()) for p in design.assembly.parts()]
    return hashlib.sha256(repr((design.files, parts)).encode()).hexdigest()


def _share(design: Design, season: int | None, context: Context, ids: list[str]) -> list[CheckResult]:
    waiting = deque(groups(ids))
    few = len(context.parts) < ENOUGH or len(waiting) < 2 or (os.cpu_count() or 1) < 4
    if few or not design.target:
        return run_each(context, ids)
    done: dict[str, CheckResult] = {}
    question, same = (design.target, dict(design.settings), season), fingerprint(design)
    helpers = [_Helper(question, same, waiting, done) for _ in range(HELPERS)]
    try:
        while waiting or any(h.is_alive() for h in helpers):
            while (group := _next(waiting)) is not None:
                done.update((r.id, r) for r in run_each(context, group))
            for h in helpers:
                if h.group is None:
                    h.process.kill()  # it has nothing to do any more
                h.join()
    finally:
        for h in helpers:
            h.process.kill()
    return [done[i] for i in ids]


def _next(waiting: deque[list[str]]) -> list[str] | None:
    try:
        return waiting.popleft()
    except IndexError:
        return None


class _Helper(threading.Thread):
    """Another process, and the thread that gives it one group of checks after another."""

    def __init__(
        self, question: Any, expected: str, waiting: deque[list[str]], done: dict[str, CheckResult]
    ) -> None:
        super().__init__(daemon=True)
        self.question, self.expected, self.waiting, self.done = question, expected, waiting, done
        self.group: list[str] | None = None  # what it is doing now
        places = os.pathsep.join(place or os.getcwd() for place in sys.path)
        self.process = subprocess.Popen(
            [sys.executable, "-P", "-m", __spec__.name], env={**os.environ, "PYTHONPATH": places},
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
        )  # fmt: skip
        self.start()

    def run(self) -> None:
        try:
            if self._ask(self.question) != self.expected:
                return
            while (group := _next(self.waiting)) is not None:
                self.group = group
                self.done.update((r.id, r) for r in self._ask(group))
                self.group = None
        except Exception:  # whatever it is, this process does those checks itself, and says what is wrong
            if self.group is not None:
                self.waiting.append(self.group)
        finally:
            self.process.kill()
            self.process.communicate()

    def _ask(self, what: Any) -> Any:
        assert self.process.stdin
        assert self.process.stdout
        pickle.dump(what, self.process.stdin)
        self.process.stdin.flush()
        return pickle.load(self.process.stdout)


def _help() -> None:
    """What a helper does: load the design, say what it has read, and answer until the questions end."""
    from frccad.design import load_design

    questions, answers = sys.stdin.buffer, sys.stdout.buffer
    sys.stdout = sys.stderr  # a design may print, and that is no answer

    def answer(what: Any) -> None:
        answers.write(pickle.dumps(what))
        answers.flush()

    target, settings, season = pickle.load(questions)
    design = load_design(target, settings)

    def run(context: Context, _: list[str]) -> list[CheckResult]:
        answer(fingerprint(design))
        while True:
            answer(run_each(context, pickle.load(questions)))

    design.validate(season=season, run=run)


if __name__ == "__main__":
    _help()
