"""Rules about which parts are on the robot, and what they cost."""

from __future__ import annotations

from collections.abc import Iterator

from frccad.catalog.registry import component
from frccad.checks.findings import Finding, Method, error, info, unresolved
from frccad.rules.limits import Items, Limit
from frccad.rules.registry import evaluator
from frccad.rules.robot import RobotView, order_number, paths

LISTED = "It compares catalog ids and order numbers with the rule's list, so an unlisted part goes unnoticed."


@evaluator("required_part", Method.EXACT, limits=[LISTED])
def required_part(
    robot: RobotView, *, what: str, allowed: Items, count: Limit, instead: Items | None = None
) -> Iterator[Finding]:
    """The robot has the right number of one kind of part. ``instead`` lists wrong choices."""
    wrong = [p for p in robot.parts if instead and instead.match(p.part.catalog_id, order_number(p.part))]
    for p in wrong:
        yield error(
            f"{p.path} ({order_number(p.part) or p.part.catalog_id}) may not be used in place of a {what}",
            p.path,
            fix=f"use one of: {allowed}",
        )
    found = [p for p in robot.parts if allowed.match(p.part.catalog_id, order_number(p.part))]
    least, most = count.values if isinstance(count.record.value, list) else (count.value, count.value)
    wanted = f"{most:.0f}" if least == most else f"{least:.0f} to {most:.0f}"
    if not found and not wrong:
        yield unresolved(
            f"there is no {what} in the model; the rule needs {wanted}",
            fix=f"add one of: {allowed}",
            measured=0,
        )
    elif len(found) > most:
        yield error(
            f"there are {len(found)} of the {what} in the model; the rule allows {wanted}",
            *paths(found),
            measured=len(found),
            limit=most,
        )
    elif found and len(found) < least:
        yield unresolved(f"there are only {len(found)} of the {what} in the model; the rule needs {wanted}")
    elif found:
        yield info(f"{what}: {', '.join(paths(found))}", *paths(found), measured=len(found), limit=most)


@evaluator("forbidden_parts", Method.EXACT, limits=[LISTED])
def forbidden_parts(robot: RobotView, *, forbidden: Items, why: str) -> Iterator[Finding]:
    """None of the listed parts is on the robot."""
    found = [p for p in robot.parts if forbidden.match(p.part.catalog_id, order_number(p.part))]
    for p in found:
        yield error(f"{p.path} ({order_number(p.part) or p.part.catalog_id}) is not allowed: {why}", p.path)
    if not found:
        yield info(f"none of these is on the robot: {forbidden}")


@evaluator(
    "item_cost",
    Method.EXACT,
    limits=[
        "It compares the catalog's lowest listed price in US dollars, before tax and "
        "shipping. Kit of Parts items "
        "are exempt from the rule, and the program does not know which parts came in the kit.",
        "Parts the team makes are not priced. Their material and bought labour count too.",
    ],
)
def item_cost(robot: RobotView, *, limit: Limit) -> Iterator[Finding]:
    """No bought item costs more than the limit."""
    bought: dict[str, list[str]] = {}
    for p in robot.parts:
        if p.part.catalog_id:
            bought.setdefault(p.part.catalog_id, []).append(p.path)
    if not bought:
        yield unresolved("no part in the model comes from the catalog, so no price can be compared")
        return
    dearest, missing = 0.0, []
    for name, where in bought.items():
        prices = [r.value for r in component(name).record.prices if r.currency == limit.record.unit]
        if not prices:
            missing.append(name)
            continue
        dearest = max(dearest, min(prices))
        if min(prices) > limit.value:
            yield error(
                f"{name} costs {min(prices):.2f} {limit.record.unit}, over the {limit.value:.0f} limit "
                "for one item",
                *where,
                fix="choose a cheaper part, or show that it came in the Kit of Parts",
                measured=min(prices),
                limit=limit.value,
                unit=limit.record.unit,
            )
    priced = len(bought) - len(missing)
    if priced:
        yield info(f"the dearest of {priced} priced items costs {dearest:.2f} {limit.record.unit}")
    if missing:
        shown = ", ".join(missing[:8]) + (f" and {len(missing) - 8} more" if len(missing) > 8 else "")
        yield unresolved(
            f"{len(missing)} of {len(bought)} bought items have no {limit.record.unit} price in "
            f"the catalog: {shown}",
            fix="add their prices to the catalog with a source",
        )
