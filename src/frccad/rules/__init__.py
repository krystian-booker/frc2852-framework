"""Season rules: judge a robot by a year's game manual.

    from frccad.rules import Circuit, judge

    robot.add(drive_motor, "fl_drive", tags={"propulsion"})     # tags tell the rules what a part is for
    robot.add(foam, "front_foam", tags={"bumper_padding"})      # frccad.rules.TAGS lists them all
    robot.configure("starting", pivot=0)                        # name the poses a rule asks about
    robot.configure("extended", pivot=95)

    report = judge(robot, season=2026, circuits=[
        Circuit(breaker_a=40, wire_awg=12, feeds={"fl_spark": ["fl_drive"]}),
    ])
    print(report.text())
    report.outcome("R104")                                      # Outcome.PASS, FAIL, UNRESOLVED, ...

The numbers live in ``seasons/<year>/*.yaml``. The code here knows no season. Rules that only a person can
judge are listed as "a person must check this" and never count as passed.
"""

from frccad.rules.engine import Outcome, RuleResult, SeasonReport, judge, judge_rule, view_of
from frccad.rules.package import Season, available_seasons, load_season
from frccad.rules.registry import SeasonDataError
from frccad.rules.robot import TAGS, CannotJudgeError, Circuit, RobotView
from frccad.rules.updates import check_manual, compare_manuals, diff_seasons, diff_text, review_problems

__all__ = [
    "TAGS", "CannotJudgeError", "Circuit", "Outcome", "RobotView", "RuleResult", "Season", "SeasonDataError",
    "SeasonReport", "available_seasons", "check_manual", "compare_manuals", "diff_seasons", "diff_text",
    "judge", "judge_rule", "load_season", "review_problems", "view_of",
]  # fmt: skip
