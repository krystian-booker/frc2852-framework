"""Shop output: drill guides, fixtures, templates, drawings and part packages.

::

    from pathlib import Path
    from frccad.fab import check_guides, drill_guides, part_package

    guides = drill_guides(tube)                    # printed guides, made from the tube's own holes
    for finding in check_guides(tube, guides).findings():  # measured on the solids
        print(finding.severity.value, finding.message)
    part_package(tube, Path("out/parts"))          # job card, drawing, template and STL files

The guide for users is ``docs/guides/manufacturing-packages.md``.
"""

from frccad.fab.drawings import drawing
from frccad.fab.fixtures import (
    BearingPressTool,
    MiterGuide,
    PocketCoupon,
    PunchTemplate,
    SpacingGauge,
    SquaringCorner,
    miter_guide,
    punch_template,
)
from frccad.fab.guides import DrillGuide, PlateGuide, Setup, ShaftGuide, Station, TubeGuide
from frccad.fab.packages import PackagesError, PartPackage, guide_tools, part_package, part_packages
from frccad.fab.planning import drill_guides
from frccad.fab.printed import PrintedTool
from frccad.fab.shop import DrillBushing, FabError, HoleRow, HolesTooCloseError, hole_table, stamp
from frccad.fab.templates import paper_template
from frccad.fab.validate import check_guides, put_on

__all__ = [
    "BearingPressTool", "DrillBushing", "DrillGuide", "FabError", "HoleRow", "HolesTooCloseError",
    "MiterGuide", "PackagesError", "PartPackage", "PlateGuide", "PocketCoupon", "PrintedTool",
    "PunchTemplate", "Setup", "ShaftGuide", "SpacingGauge", "SquaringCorner", "Station", "TubeGuide",
    "check_guides", "drawing", "drill_guides", "guide_tools", "hole_table", "miter_guide", "paper_template",
    "part_package", "part_packages", "punch_template", "put_on", "stamp",
]  # fmt: skip
